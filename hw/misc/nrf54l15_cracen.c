/*
 * nRF54L15 CRACEN
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/guest-random.h"
#include "crypto/aes.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/nrf54l15_cracen.h"
#include "migration/vmstate.h"

#define REG(off) ((off) / 4)

#define EVENTS_BASE          0x100
#define EVENTS_END           0x10c
#define EVENTS_CRYPTOMASTER  0x100
#define INTEN                0x300
#define INTENSET             0x304
#define INTENCLR             0x308
#define INTPEND              0x30c

#define CM_FETCHADDRLSB      0x000
#define CM_PUSHADDRLSB       0x010
#define CM_INTEN             0x01c
#define CM_INTENSET          0x020
#define CM_INTENCLR          0x024
#define CM_INTSTATRAW        0x028
#define CM_INTSTAT           0x02c
#define CM_INTSTATCLR        0x030
#define CM_CONFIG            0x034
#define CM_START             0x038
#define CM_STATUS            0x03c
#define CM_HWCFG             0x400
#define CM_HWCFG_END         0x41c
#define RNG_CONTROL          0x1000
#define RNG_FIFOLEVEL        0x1004
#define RNG_FIFOTHRESHOLD    0x1008
#define RNG_FIFODEPTH        0x100c
#define RNG_REPEATTHRESHOLD  0x1024
#define RNG_PROPTHRESHOLD    0x1028
#define RNG_STATUS           0x1030
#define RNG_INITWAITVAL      0x1034
#define RNG_SWOFFTMRVAL      0x1040
#define RNG_AIS31CONF0       0x1048
#define RNG_AIS31CONF1       0x104c
#define RNG_AIS31CONF2       0x1050
#define RNG_HWCONFIG         0x1058
#define RNG_FIFO             0x1080
#define RNG_FIFO_END         0x10c0
#define PK_COMMAND           0x2004
#define PK_HWCONFIG          0x2018
#define PK_OPSIZE            0x201c
#define PK_RAMERRORINJECT    0x2040
#define IKG_RESEEDINTERVALLSB 0x3014
#define IKG_HWCONFIG         0x302c

#define CM_CONFIG_FETCH_INDIRECT (1u << 0)
#define CM_CONFIG_PUSH_INDIRECT  (1u << 1)
#define CM_CONFIG_SOFTRST        (1u << 4)
#define CM_INT_FETCHERSTOPPED    (1u << 1)
#define CM_INT_FETCHERERROR      (1u << 2)
#define CM_INT_PUSHERSTOPPED     (1u << 4)
#define CM_INT_PUSHERERROR       (1u << 5)

#define RNG_CONTROL_ENABLE       (1u << 0)
#define RNG_CONTROL_SOFTRST      (1u << 8)
#define RNG_STATE_SHIFT          1
#define RNG_STATE_RESET          0
#define RNG_STATE_IDLERON        2
#define RNG_FIFO_WORDS           16

#define DESC_STOP                1u
#define DESC_LENGTH_MASK         0x0fffffff
#define DESC_MAX                 64
#define TAG_ENGINE_MASK          0xf
#define TAG_CONFIG               0x10
#define TAG_ENGINE_AES           0x1
#define TAG_ENGINE_BYPASS        0xf
#define AES_REG_CONFIG           0x0
#define AES_REG_KEY              0x8
#define AES_CONFIG_DECRYPT       (1u << 0)
#define AES_CONFIG_MODE_SHIFT    8
#define AES_CONFIG_MODE_ECB      0x001
#define AES_BLOCK                16
#define PAYLOAD_MAX              4096

static void nrf54l15_cracen_update(NRF54L15CracenState *s)
{
    uint32_t pending = 0;

    s->regs[REG(EVENTS_CRYPTOMASTER)] |=
        (s->core_regs[REG(CM_INTSTATRAW)] & s->core_regs[REG(CM_INTEN)]) != 0;
    for (int n = 0; n < (EVENTS_END - EVENTS_BASE) / 4; n++) {
        if (s->regs[REG(EVENTS_BASE) + n]) {
            pending |= 1u << n;
        }
    }
    qemu_set_irq(s->irq, (pending & s->regs[REG(INTEN)]) != 0);
}

static bool nrf54l15_cracen_read_desc(NRF54L15CracenState *s, uint32_t addr,
                                      uint32_t desc[4])
{
    if (address_space_read(&s->dma_as, addr, MEMTXATTRS_UNSPECIFIED, desc,
                           16) != MEMTX_OK) {
        return false;
    }
    for (int i = 0; i < 4; i++) {
        desc[i] = le32_to_cpu(desc[i]);
    }
    return true;
}

static void nrf54l15_cracen_aes(NRF54L15CracenState *s, uint8_t *data,
                                uint32_t len)
{
    uint32_t config = ldl_le_p(&s->aes[AES_REG_CONFIG]);
    uint32_t mode = (config >> AES_CONFIG_MODE_SHIFT) & 0x1ff;
    AES_KEY key;

    if (mode != AES_CONFIG_MODE_ECB) {
        qemu_log_mask(LOG_UNIMP, "%s: AES mode 0x%x\n", __func__, mode);
        return;
    }
    if (config & AES_CONFIG_DECRYPT) {
        AES_set_decrypt_key(&s->aes[AES_REG_KEY], s->aes_key_len * 8, &key);
    } else {
        AES_set_encrypt_key(&s->aes[AES_REG_KEY], s->aes_key_len * 8, &key);
    }
    for (uint32_t off = 0; off + AES_BLOCK <= len; off += AES_BLOCK) {
        if (config & AES_CONFIG_DECRYPT) {
            AES_decrypt(data + off, data + off, &key);
        } else {
            AES_encrypt(data + off, data + off, &key);
        }
    }
}

static void nrf54l15_cracen_run(NRF54L15CracenState *s)
{
    uint32_t config = s->core_regs[REG(CM_CONFIG)];
    g_autofree uint8_t *payload = g_malloc0(PAYLOAD_MAX);
    uint32_t payload_len = 0;
    uint32_t engine = 0;
    uint32_t addr, desc[4];
    int n;

    if (!(config & CM_CONFIG_FETCH_INDIRECT) ||
        !(config & CM_CONFIG_PUSH_INDIRECT)) {
        qemu_log_mask(LOG_UNIMP, "%s: direct DMA mode\n", __func__);
        return;
    }

    addr = s->core_regs[REG(CM_FETCHADDRLSB)];
    for (n = 0; n < DESC_MAX && !(addr & DESC_STOP); n++) {
        uint32_t len, tag;

        if (!nrf54l15_cracen_read_desc(s, addr, desc)) {
            s->core_regs[REG(CM_INTSTATRAW)] |= CM_INT_FETCHERERROR;
            return;
        }
        len = desc[2] & DESC_LENGTH_MASK;
        tag = desc[3];
        if (tag & TAG_CONFIG) {
            uint32_t off = (tag >> 8) & 0xff;

            if ((tag & TAG_ENGINE_MASK) == TAG_ENGINE_AES &&
                off + len <= sizeof(s->aes)) {
                address_space_read(&s->dma_as, desc[0], MEMTXATTRS_UNSPECIFIED,
                                   &s->aes[off], len);
                if (off == AES_REG_KEY) {
                    s->aes_key_len = len;
                }
            }
        } else if (payload_len + len <= PAYLOAD_MAX) {
            engine = tag & TAG_ENGINE_MASK;
            address_space_read(&s->dma_as, desc[0], MEMTXATTRS_UNSPECIFIED,
                               payload + payload_len, len);
            payload_len += len;
        }
        addr = desc[1];
    }
    s->core_regs[REG(CM_INTSTATRAW)] |= CM_INT_FETCHERSTOPPED;

    if (engine == TAG_ENGINE_AES) {
        nrf54l15_cracen_aes(s, payload, payload_len);
    } else if (engine != TAG_ENGINE_BYPASS && payload_len) {
        qemu_log_mask(LOG_UNIMP, "%s: engine 0x%x\n", __func__, engine);
    }

    addr = s->core_regs[REG(CM_PUSHADDRLSB)];
    for (n = 0, payload_len = 0; n < DESC_MAX && !(addr & DESC_STOP); n++) {
        uint32_t len;

        if (!nrf54l15_cracen_read_desc(s, addr, desc)) {
            s->core_regs[REG(CM_INTSTATRAW)] |= CM_INT_PUSHERERROR;
            return;
        }
        len = desc[2] & DESC_LENGTH_MASK;
        if (payload_len + len <= PAYLOAD_MAX) {
            address_space_write(&s->dma_as, desc[0], MEMTXATTRS_UNSPECIFIED,
                                payload + payload_len, len);
            payload_len += len;
        }
        addr = desc[1];
    }
    s->core_regs[REG(CM_INTSTATRAW)] |= CM_INT_PUSHERSTOPPED;
}

static uint64_t nrf54l15_cracen_read(void *opaque, hwaddr addr, unsigned size)
{
    NRF54L15CracenState *s = opaque;
    uint32_t pending = 0;

    if (addr == INTPEND) {
        for (int n = 0; n < (EVENTS_END - EVENTS_BASE) / 4; n++) {
            if (s->regs[REG(EVENTS_BASE) + n]) {
                pending |= 1u << n;
            }
        }
        return pending & s->regs[REG(INTEN)];
    }
    if (addr == INTENSET || addr == INTENCLR) {
        return s->regs[REG(INTEN)];
    }
    return s->regs[REG(addr)];
}

static void nrf54l15_cracen_write(void *opaque, hwaddr addr, uint64_t value,
                                  unsigned size)
{
    NRF54L15CracenState *s = opaque;

    switch (addr) {
    case INTEN:
        s->regs[REG(INTEN)] = value;
        break;
    case INTENSET:
        s->regs[REG(INTEN)] |= value;
        break;
    case INTENCLR:
        s->regs[REG(INTEN)] &= ~value;
        break;
    case INTPEND:
        break;
    default:
        s->regs[REG(addr)] = value;
        break;
    }
    nrf54l15_cracen_update(s);
}

static uint64_t nrf54l15_cracen_core_read(void *opaque, hwaddr addr,
                                          unsigned size)
{
    NRF54L15CracenState *s = opaque;
    bool enabled = s->core_regs[REG(RNG_CONTROL)] & RNG_CONTROL_ENABLE;
    uint32_t word;

    switch (addr) {
    case CM_INTSTAT:
        return s->core_regs[REG(CM_INTSTATRAW)] & s->core_regs[REG(CM_INTEN)];
    case CM_INTENSET:
    case CM_INTENCLR:
        return s->core_regs[REG(CM_INTEN)];
    case CM_STATUS:
        return 0;
    case RNG_FIFOLEVEL:
        return enabled ? RNG_FIFO_WORDS : 0;
    case RNG_STATUS:
        return (enabled ? RNG_STATE_IDLERON : RNG_STATE_RESET)
               << RNG_STATE_SHIFT;
    }
    if (addr >= RNG_FIFO && addr < RNG_FIFO_END) {
        if (!enabled) {
            return 0;
        }
        qemu_guest_getrandom_nofail(&word, sizeof(word));
        return word;
    }
    return s->core_regs[REG(addr)];
}

static void nrf54l15_cracen_core_write(void *opaque, hwaddr addr,
                                       uint64_t value, unsigned size)
{
    NRF54L15CracenState *s = opaque;

    switch (addr) {
    case CM_INTEN:
        s->core_regs[REG(CM_INTEN)] = value;
        break;
    case CM_INTENSET:
        s->core_regs[REG(CM_INTEN)] |= value;
        break;
    case CM_INTENCLR:
        s->core_regs[REG(CM_INTEN)] &= ~value;
        break;
    case CM_INTSTATCLR:
        s->core_regs[REG(CM_INTSTATRAW)] &= ~value;
        break;
    case CM_CONFIG:
        if (value & CM_CONFIG_SOFTRST) {
            s->core_regs[REG(CM_INTSTATRAW)] = 0;
        }
        s->core_regs[REG(CM_CONFIG)] = value;
        break;
    case CM_START:
        if (value) {
            nrf54l15_cracen_run(s);
        }
        break;
    case CM_INTSTATRAW:
    case CM_INTSTAT:
    case CM_STATUS:
    case RNG_FIFOLEVEL:
    case RNG_FIFODEPTH:
    case RNG_STATUS:
    case RNG_HWCONFIG:
        break;
    case RNG_CONTROL:
        if (value & RNG_CONTROL_SOFTRST) {
            value &= ~(RNG_CONTROL_SOFTRST | RNG_CONTROL_ENABLE);
        }
        s->core_regs[REG(RNG_CONTROL)] = value;
        break;
    default:
        if ((addr >= CM_HWCFG && addr < CM_HWCFG_END) ||
            (addr >= RNG_FIFO && addr < RNG_FIFO_END)) {
            break;
        }
        s->core_regs[REG(addr)] = value;
        break;
    }
    nrf54l15_cracen_update(s);
}

static const MemoryRegionOps nrf54l15_cracen_ops = {
    .read = nrf54l15_cracen_read,
    .write = nrf54l15_cracen_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static const MemoryRegionOps nrf54l15_cracen_core_ops = {
    .read = nrf54l15_cracen_core_read,
    .write = nrf54l15_cracen_core_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static void nrf54l15_cracen_reset(DeviceState *dev)
{
    NRF54L15CracenState *s = NRF54L15_CRACEN(dev);

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->core_regs, 0, sizeof(s->core_regs));
    memset(s->aes, 0, sizeof(s->aes));
    s->aes_key_len = 16;
    s->core_regs[REG(CM_HWCFG)] = 0x00000771;
    s->core_regs[REG(CM_HWCFG + 0x4)] = 0x070301ff;
    s->core_regs[REG(CM_HWCFG + 0x8)] = 0x00000080;
    s->core_regs[REG(CM_HWCFG + 0xc)] = 0x0003003f;
    s->core_regs[REG(CM_HWCFG + 0x10)] = 0x00000001;
    s->core_regs[REG(CM_HWCFG + 0x14)] = 0x000201ff;
    s->core_regs[REG(CM_HWCFG + 0x18)] = 0x0000017f;
    s->core_regs[REG(RNG_CONTROL)] = 0x00040000;
    s->core_regs[REG(RNG_FIFOTHRESHOLD)] = 0x3;
    s->core_regs[REG(RNG_FIFODEPTH)] = RNG_FIFO_WORDS;
    s->core_regs[REG(RNG_REPEATTHRESHOLD)] = 0x29;
    s->core_regs[REG(RNG_PROPTHRESHOLD)] = 0x319;
    s->core_regs[REG(RNG_INITWAITVAL)] = 0xffff;
    s->core_regs[REG(RNG_SWOFFTMRVAL)] = 0xffff;
    s->core_regs[REG(RNG_AIS31CONF0)] = 0x43401040;
    s->core_regs[REG(RNG_AIS31CONF1)] = 0x03c00680;
    s->core_regs[REG(RNG_AIS31CONF2)] = 0x04400340;
    s->core_regs[REG(RNG_HWCONFIG)] = 0x337;
    s->core_regs[REG(PK_COMMAND)] = 0xf;
    s->core_regs[REG(PK_HWCONFIG)] = 0x01f72200;
    s->core_regs[REG(PK_OPSIZE)] = 0x1000;
    s->core_regs[REG(PK_RAMERRORINJECT)] = 0x03ff03ff;
    s->core_regs[REG(IKG_RESEEDINTERVALLSB)] = 0x80000000;
    s->core_regs[REG(IKG_HWCONFIG)] = 0xcc4c8312;
}

static void nrf54l15_cracen_realize(DeviceState *dev, Error **errp)
{
    NRF54L15CracenState *s = NRF54L15_CRACEN(dev);

    if (!s->downstream) {
        error_setg(errp, "downstream property was not set");
        return;
    }
    address_space_init(&s->dma_as, s->downstream, "nrf54l15-cracen-dma");
}

static void nrf54l15_cracen_init(Object *obj)
{
    NRF54L15CracenState *s = NRF54L15_CRACEN(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &nrf54l15_cracen_ops, s,
                          TYPE_NRF54L15_CRACEN, NRF54L15_CRACEN_SIZE);
    memory_region_init_io(&s->core, obj, &nrf54l15_cracen_core_ops, s,
                          TYPE_NRF54L15_CRACEN ".core",
                          NRF54L15_CRACENCORE_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_mmio(sbd, &s->core);
    sysbus_init_irq(sbd, &s->irq);
}

static const Property nrf54l15_cracen_properties[] = {
    DEFINE_PROP_LINK("downstream", NRF54L15CracenState, downstream,
                     TYPE_MEMORY_REGION, MemoryRegion *),
};

static const VMStateDescription nrf54l15_cracen_vmstate = {
    .name = TYPE_NRF54L15_CRACEN,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, NRF54L15CracenState,
                             NRF54L15_CRACEN_SIZE / 4),
        VMSTATE_UINT32_ARRAY(core_regs, NRF54L15CracenState,
                             NRF54L15_CRACENCORE_SIZE / 4),
        VMSTATE_UINT8_ARRAY(aes, NRF54L15CracenState,
                            NRF54L15_CRACEN_AES_REGS),
        VMSTATE_UINT32(aes_key_len, NRF54L15CracenState),
        VMSTATE_END_OF_LIST()
    }
};

static void nrf54l15_cracen_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = nrf54l15_cracen_realize;
    device_class_set_legacy_reset(dc, nrf54l15_cracen_reset);
    device_class_set_props(dc, nrf54l15_cracen_properties);
    dc->vmsd = &nrf54l15_cracen_vmstate;
}

static const TypeInfo nrf54l15_cracen_info = {
    .name = TYPE_NRF54L15_CRACEN,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(NRF54L15CracenState),
    .instance_init = nrf54l15_cracen_init,
    .class_init = nrf54l15_cracen_class_init,
};

static void nrf54l15_cracen_register_types(void)
{
    type_register_static(&nrf54l15_cracen_info);
}

type_init(nrf54l15_cracen_register_types)
