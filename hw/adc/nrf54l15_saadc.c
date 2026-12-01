/*
 * nRF54L15 SAADC
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/adc/nrf54l15_saadc.h"
#include "migration/vmstate.h"
#include "trace.h"

#define REG(off) ((off) / 4)

#define TASKS_START          0x000
#define TASKS_SAMPLE         0x004
#define TASKS_STOP           0x008
#define TASKS_CALIBRATE      0x00c
#define SUBSCRIBE_BASE       0x080
#define EVENTS_BASE          0x100
#define EVENTS_STARTED       0x100
#define EVENTS_END           0x104
#define EVENTS_DONE          0x108
#define EVENTS_RESULTDONE    0x10c
#define EVENTS_CALIBRATEDONE 0x110
#define EVENTS_STOPPED       0x114
#define EVENTS_LIMITH        0x118
#define EVENTS_LIMITL        0x11c
#define EVENTS_END_ALL       0x158
#define SHORTS               0x200
#define INTEN                0x300
#define INTENSET             0x304
#define INTENCLR             0x308
#define STATUS               0x400
#define ENABLE               0x500
#define CH_PSELP             0x510
#define CH_PSELN             0x514
#define CH_CONFIG            0x518
#define CH_LIMIT             0x51c
#define CH_STRIDE            0x10
#define RESOLUTION           0x5f0
#define SAMPLERATE           0x5f8
#define RESULT_PTR           0x62c
#define RESULT_MAXCNT        0x630
#define RESULT_AMOUNT        0x634

#define PUBLISH(event)       ((event) + 0x80)

#define SHORT_DONE_SAMPLE    (1u << 0)
#define SHORT_END_START      (1u << 1)

#define PSEL_CONNECT_ANALOG   1
#define PSEL_CONNECT_INTERNAL 2
#define PSEL_INTERNAL_VDD     2
#define CONFIG_GAIN_SHIFT     8
#define CONFIG_REFSEL         (1u << 12)
#define CONFIG_MODE_DIFF      (1u << 15)
#define SAMPLERATE_TIMERS     (1u << 12)

#define CONVERSION_NS        2000
#define INTERNAL_MV          900
#define EXTERNAL_REF_MV      1200

static const uint8_t nrf54l15_saadc_ain_pin[NRF54L15_SAADC_INPUTS] = {
    4, 5, 6, 7, 11, 12, 13, 14,
};

static const uint8_t nrf54l15_saadc_gain_num[8] = { 2, 1, 2, 2, 2, 2, 2, 2 };
static const uint8_t nrf54l15_saadc_gain_den[8] = { 1, 1, 3, 4, 5, 6, 7, 8 };

static uint32_t nrf54l15_saadc_ch(NRF54L15SAADCState *s, int n, hwaddr reg)
{
    return s->regs[REG(reg + n * CH_STRIDE)];
}

static bool nrf54l15_saadc_ch_enabled(NRF54L15SAADCState *s, int n)
{
    return (nrf54l15_saadc_ch(s, n, CH_PSELP) >> 30) != 0;
}

static int nrf54l15_saadc_channels(NRF54L15SAADCState *s)
{
    int count = 0;

    for (int n = 0; n < NRF54L15_SAADC_CHANNELS; n++) {
        count += nrf54l15_saadc_ch_enabled(s, n);
    }
    return count;
}

static void nrf54l15_saadc_update(NRF54L15SAADCState *s)
{
    uint32_t pending = 0;

    for (int n = 0; n < (EVENTS_END_ALL - EVENTS_BASE) / 4; n++) {
        if (s->regs[REG(EVENTS_BASE) + n]) {
            pending |= 1u << n;
        }
    }
    qemu_set_irq(s->irq, (pending & s->regs[REG(INTEN)]) != 0);
}

static void nrf54l15_saadc_event(NRF54L15SAADCState *s, hwaddr event)
{
    s->regs[REG(event)] = 1;
    nrf54l15_dppic_publish(s->dppic, s->regs[REG(PUBLISH(event))]);
}

static int64_t nrf54l15_saadc_mv(NRF54L15SAADCState *s, uint32_t psel)
{
    uint32_t pin = psel & 0x1f;
    uint32_t port = (psel >> 8) & 0xf;

    switch (psel >> 30) {
    case PSEL_CONNECT_ANALOG:
        for (int i = 0; i < NRF54L15_SAADC_INPUTS; i++) {
            if (port == 1 && pin == nrf54l15_saadc_ain_pin[i]) {
                s->conversions[i]++;
                return s->ain[i];
            }
        }
        return 0;
    case PSEL_CONNECT_INTERNAL:
        return ((psel >> 12) & 3) == PSEL_INTERNAL_VDD ? s->vdd : INTERNAL_MV;
    }
    return 0;
}

static int16_t nrf54l15_saadc_convert(NRF54L15SAADCState *s, int n)
{
    uint32_t config = nrf54l15_saadc_ch(s, n, CH_CONFIG);
    uint32_t gain = (config >> CONFIG_GAIN_SHIFT) & 7;
    bool diff = config & CONFIG_MODE_DIFF;
    int bits = 8 + 2 * (s->regs[REG(RESOLUTION)] & 3) - diff;
    int64_t ref = (config & CONFIG_REFSEL) ? EXTERNAL_REF_MV : INTERNAL_MV;
    int64_t mv = nrf54l15_saadc_mv(s, nrf54l15_saadc_ch(s, n, CH_PSELP));
    int64_t value;

    if (diff) {
        mv -= nrf54l15_saadc_mv(s, nrf54l15_saadc_ch(s, n, CH_PSELN));
    }
    value = mv * nrf54l15_saadc_gain_num[gain] * (1 << bits) /
            (nrf54l15_saadc_gain_den[gain] * ref);
    value = MIN(MAX(value, -(1 << bits)), (1 << bits) - 1);
    trace_nrf54l15_saadc_sample(n, mv, value);
    return value;
}

static void nrf54l15_saadc_start(NRF54L15SAADCState *s)
{
    s->started = true;
    s->regs[REG(RESULT_AMOUNT)] = 0;
    nrf54l15_saadc_event(s, EVENTS_STARTED);
}

static void nrf54l15_saadc_schedule(NRF54L15SAADCState *s, int64_t delay)
{
    s->busy = true;
    timer_mod_ns(&s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + delay);
}

static void nrf54l15_saadc_sample(NRF54L15SAADCState *s)
{
    if (s->busy || !(s->regs[REG(ENABLE)] & 1)) {
        return;
    }
    nrf54l15_saadc_schedule(s,
                            MAX(nrf54l15_saadc_channels(s), 1) * CONVERSION_NS);
}

static void nrf54l15_saadc_convert_all(void *opaque)
{
    NRF54L15SAADCState *s = opaque;
    uint32_t samplerate = s->regs[REG(SAMPLERATE)];

    s->busy = false;
    for (int n = 0; n < NRF54L15_SAADC_CHANNELS; n++) {
        uint32_t limit = nrf54l15_saadc_ch(s, n, CH_LIMIT);
        uint32_t amount = s->regs[REG(RESULT_AMOUNT)];
        int16_t value;

        if (!nrf54l15_saadc_ch_enabled(s, n)) {
            continue;
        }
        value = nrf54l15_saadc_convert(s, n);
        nrf54l15_saadc_event(s, EVENTS_DONE);
        if (value > (int16_t)(limit >> 16)) {
            nrf54l15_saadc_event(s, EVENTS_LIMITH + n * 8);
        }
        if (value < (int16_t)(limit & 0xffff)) {
            nrf54l15_saadc_event(s, EVENTS_LIMITL + n * 8);
        }
        if (s->started && amount + 2 <= s->regs[REG(RESULT_MAXCNT)]) {
            uint16_t le = cpu_to_le16(value);

            address_space_write(&s->dma_as, s->regs[REG(RESULT_PTR)] + amount,
                                MEMTXATTRS_UNSPECIFIED, &le, 2);
            s->regs[REG(RESULT_AMOUNT)] = amount + 2;
            nrf54l15_saadc_event(s, EVENTS_RESULTDONE);
        }
    }
    if (s->started &&
        s->regs[REG(RESULT_AMOUNT)] + 2 > s->regs[REG(RESULT_MAXCNT)]) {
        s->started = false;
        nrf54l15_saadc_event(s, EVENTS_END);
        if (s->regs[REG(SHORTS)] & SHORT_END_START) {
            nrf54l15_saadc_start(s);
        }
    }
    if (s->regs[REG(SHORTS)] & SHORT_DONE_SAMPLE) {
        nrf54l15_saadc_sample(s);
    } else if ((samplerate & SAMPLERATE_TIMERS) && s->started) {
        nrf54l15_saadc_schedule(s, MAX(samplerate & 0x7ff, 8) * 1000 / 16);
    }
    nrf54l15_saadc_update(s);
}

static void nrf54l15_saadc_task(void *opaque, hwaddr task)
{
    NRF54L15SAADCState *s = opaque;

    switch (task) {
    case TASKS_START:
        if (s->regs[REG(ENABLE)] & 1) {
            nrf54l15_saadc_start(s);
        }
        break;
    case TASKS_SAMPLE:
        nrf54l15_saadc_sample(s);
        break;
    case TASKS_STOP:
        timer_del(&s->timer);
        s->busy = false;
        s->started = false;
        nrf54l15_saadc_event(s, EVENTS_STOPPED);
        break;
    case TASKS_CALIBRATE:
        nrf54l15_saadc_event(s, EVENTS_CALIBRATEDONE);
        break;
    }
    nrf54l15_saadc_update(s);
}

static void nrf54l15_saadc_channel(void *opaque, int channel)
{
    NRF54L15SAADCState *s = opaque;

    nrf54l15_dppi_subscribed(s->regs, SUBSCRIBE_BASE, EVENTS_BASE, 0x80,
                             channel, nrf54l15_saadc_task, s);
}

static uint64_t nrf54l15_saadc_read(void *opaque, hwaddr addr, unsigned size)
{
    NRF54L15SAADCState *s = opaque;

    if (addr < SUBSCRIBE_BASE) {
        return 0;
    }
    if (addr == STATUS) {
        return s->busy;
    }
    if (addr == INTENSET || addr == INTENCLR) {
        return s->regs[REG(INTEN)];
    }
    return s->regs[REG(addr)];
}

static void nrf54l15_saadc_write(void *opaque, hwaddr addr, uint64_t value,
                                 unsigned size)
{
    NRF54L15SAADCState *s = opaque;

    if (addr < SUBSCRIBE_BASE) {
        if (value & 1) {
            nrf54l15_saadc_task(s, addr);
        }
        return;
    }
    switch (addr) {
    case INTENSET:
        s->regs[REG(INTEN)] |= value;
        break;
    case INTENCLR:
        s->regs[REG(INTEN)] &= ~value;
        break;
    case STATUS:
    case RESULT_AMOUNT:
        break;
    default:
        s->regs[REG(addr)] = value;
        break;
    }
    nrf54l15_saadc_update(s);
}

static const MemoryRegionOps nrf54l15_saadc_ops = {
    .read = nrf54l15_saadc_read,
    .write = nrf54l15_saadc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static void nrf54l15_saadc_reset(DeviceState *dev)
{
    NRF54L15SAADCState *s = NRF54L15_SAADC(dev);

    timer_del(&s->timer);
    memset(s->regs, 0, sizeof(s->regs));
    for (int n = 0; n < NRF54L15_SAADC_CHANNELS; n++) {
        s->regs[REG(CH_CONFIG + n * CH_STRIDE)] = 0x00020000;
        s->regs[REG(CH_LIMIT + n * CH_STRIDE)] = 0x7fff8000;
    }
    s->regs[REG(RESOLUTION)] = 1;
    s->started = false;
    s->busy = false;
    memset(s->conversions, 0, sizeof(s->conversions));
}

static void nrf54l15_saadc_realize(DeviceState *dev, Error **errp)
{
    NRF54L15SAADCState *s = NRF54L15_SAADC(dev);

    if (!s->downstream) {
        error_setg(errp, "downstream property was not set");
        return;
    }
    address_space_init(&s->dma_as, s->downstream, "nrf54l15-saadc-dma");
    if (s->dppic) {
        nrf54l15_dppic_add_peer(s->dppic, nrf54l15_saadc_channel, s);
    }
}

static void nrf54l15_saadc_init(Object *obj)
{
    NRF54L15SAADCState *s = NRF54L15_SAADC(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &nrf54l15_saadc_ops, s,
                          TYPE_NRF54L15_SAADC, NRF54L15_SAADC_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    timer_init_ns(&s->timer, QEMU_CLOCK_VIRTUAL, nrf54l15_saadc_convert_all, s);
    for (int i = 0; i < NRF54L15_SAADC_INPUTS; i++) {
        g_autofree char *name = g_strdup_printf("ain%d", i);

        object_property_add_uint32_ptr(obj, name, &s->ain[i],
                                       OBJ_PROP_FLAG_READWRITE);
    }
    s->vdd = 3000;
    object_property_add_uint32_ptr(obj, "vdd", &s->vdd,
                                   OBJ_PROP_FLAG_READWRITE);
}

static const Property nrf54l15_saadc_properties[] = {
    DEFINE_PROP_LINK("dppic", NRF54L15SAADCState, dppic, TYPE_NRF54L15_DPPIC,
                     NRF54L15DPPICState *),
    DEFINE_PROP_LINK("downstream", NRF54L15SAADCState, downstream,
                     TYPE_MEMORY_REGION, MemoryRegion *),
};

static const VMStateDescription nrf54l15_saadc_vmstate = {
    .name = TYPE_NRF54L15_SAADC,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, NRF54L15SAADCState,
                             NRF54L15_SAADC_SIZE / 4),
        VMSTATE_BOOL(started, NRF54L15SAADCState),
        VMSTATE_BOOL(busy, NRF54L15SAADCState),
        VMSTATE_TIMER(timer, NRF54L15SAADCState),
        VMSTATE_UINT32_ARRAY(ain, NRF54L15SAADCState, NRF54L15_SAADC_INPUTS),
        VMSTATE_UINT32(vdd, NRF54L15SAADCState),
        VMSTATE_UINT32_ARRAY(conversions, NRF54L15SAADCState,
                             NRF54L15_SAADC_INPUTS),
        VMSTATE_END_OF_LIST()
    }
};

static void nrf54l15_saadc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = nrf54l15_saadc_realize;
    device_class_set_legacy_reset(dc, nrf54l15_saadc_reset);
    device_class_set_props(dc, nrf54l15_saadc_properties);
    dc->vmsd = &nrf54l15_saadc_vmstate;
}

static const TypeInfo nrf54l15_saadc_info = {
    .name = TYPE_NRF54L15_SAADC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(NRF54L15SAADCState),
    .instance_init = nrf54l15_saadc_init,
    .class_init = nrf54l15_saadc_class_init,
};

static void nrf54l15_saadc_register_types(void)
{
    type_register_static(&nrf54l15_saadc_info);
}

type_init(nrf54l15_saadc_register_types)
