/*
 * nRF54L15 GRTC
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/timer/nrf54l15_grtc.h"
#include "migration/vmstate.h"

#define REG(off) ((off) / 4)

#define TASKS_CAPTURE   0x000
#define TASKS_START     0x060
#define TASKS_STOP      0x064
#define TASKS_CLEAR     0x068
#define SUBSCRIBE_BASE  0x080
#define EVENTS_BASE     0x100
#define EVENTS_END      0x180
#define EVENTS_COMPARE  0x100
#define INTEN_BASE      0x300
#define INTEN_END       0x340
#define MODE            0x510
#define CC_BASE         0x520
#define CC_END          (CC_BASE + NRF54L15_GRTC_CC_NUM * 0x10)
#define CCL             0x0
#define CCH             0x4
#define CCADD           0x8
#define CCEN            0xc
#define WAKETIME        0x6ac
#define STATUS_LFTIMER  0x6b0
#define STATUS_PWM      0x6b4
#define STATUS_CLKOUT   0x6b8
#define CLKCFG          0x718
#define SYSCOUNTER_BASE 0x720
#define SYSCOUNTER_END  (SYSCOUNTER_BASE + NRF54L15_GRTC_SYSCOUNTER_NUM * 0x10)
#define SYSCOUNTERL     0x0
#define SYSCOUNTERH     0x4

#define MODE_SYSCOUNTEREN (1u << 1)
#define CCH_MASK          0xfffff
#define CCADD_VALUE_MASK  0x7fffffff
#define CCADD_REFERENCE   (1u << 31)
#define COUNTER_MASK      ((1ull << 52) - 1)

static bool nrf54l15_grtc_running(NRF54L15GRTCState *s)
{
    return s->started && (s->regs[REG(MODE)] & MODE_SYSCOUNTEREN);
}

static uint64_t nrf54l15_grtc_count(NRF54L15GRTCState *s)
{
    int64_t now;

    if (!nrf54l15_grtc_running(s)) {
        return s->base_count;
    }
    now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    return (s->base_count + (now - s->base_ns) / 1000) & COUNTER_MASK;
}

static void nrf54l15_grtc_freeze(NRF54L15GRTCState *s)
{
    s->base_count = nrf54l15_grtc_count(s);
    s->base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
}

static uint32_t nrf54l15_grtc_events(NRF54L15GRTCState *s)
{
    uint32_t events = 0;

    for (int n = 0; n < (EVENTS_END - EVENTS_BASE) / 4; n++) {
        if (s->regs[REG(EVENTS_BASE) + n]) {
            events |= 1u << n;
        }
    }
    return events;
}

static void nrf54l15_grtc_update_irq(NRF54L15GRTCState *s)
{
    uint32_t events = nrf54l15_grtc_events(s);

    for (int g = 0; g < NRF54L15_GRTC_IRQ_NUM; g++) {
        qemu_set_irq(s->irq[g],
                     (events & s->regs[REG(INTEN_BASE + g * 0x10)]) != 0);
    }
}

static bool nrf54l15_grtc_cc_enabled(NRF54L15GRTCState *s, int n)
{
    return s->regs[REG(CC_BASE + n * 0x10 + CCEN)] & 1;
}

static void nrf54l15_grtc_check(NRF54L15GRTCState *s)
{
    uint64_t count = nrf54l15_grtc_count(s);
    uint64_t next = UINT64_MAX;

    for (int n = 0; n < NRF54L15_GRTC_CC_NUM; n++) {
        if (!nrf54l15_grtc_cc_enabled(s, n)) {
            continue;
        }
        if (s->cc[n] <= count) {
            s->regs[REG(EVENTS_COMPARE) + n] = 1;
            s->regs[REG(CC_BASE + n * 0x10 + CCEN)] = 0;
            nrf54l15_dppic_publish(s->dppic,
                                   s->regs[REG(EVENTS_COMPARE + 0x80) + n]);
        } else if (s->cc[n] < next) {
            next = s->cc[n];
        }
    }
    if (next != UINT64_MAX && nrf54l15_grtc_running(s)) {
        timer_mod_ns(&s->timer,
                     s->base_ns + (int64_t)(next - s->base_count) * 1000);
    } else {
        timer_del(&s->timer);
    }
    nrf54l15_grtc_update_irq(s);
}

static void nrf54l15_grtc_tick(void *opaque)
{
    nrf54l15_grtc_check(opaque);
}

static uint64_t nrf54l15_grtc_read(void *opaque, hwaddr addr, unsigned size)
{
    NRF54L15GRTCState *s = opaque;
    uint64_t count;
    int n;

    if (addr >= CC_BASE && addr < CC_END) {
        n = (addr - CC_BASE) / 0x10;
        switch (addr & 0xf) {
        case CCL:
            return (uint32_t)s->cc[n];
        case CCH:
            return (s->cc[n] >> 32) & CCH_MASK;
        default:
            return s->regs[REG(addr)];
        }
    }
    if (addr >= SYSCOUNTER_BASE && addr < SYSCOUNTER_END) {
        n = (addr - SYSCOUNTER_BASE) / 0x10;
        switch (addr & 0xf) {
        case SYSCOUNTERL:
            count = nrf54l15_grtc_count(s);
            s->high[n] = (count >> 32) & CCH_MASK;
            return (uint32_t)count;
        case SYSCOUNTERH:
            return s->high[n];
        default:
            return s->regs[REG(addr)];
        }
    }
    if (addr >= INTEN_BASE && addr < INTEN_END && (addr & 0xf) == 0xc) {
        return nrf54l15_grtc_events(s) & s->regs[REG(addr & ~0xf)];
    }
    if (addr >= INTEN_BASE && addr < INTEN_END && (addr & 0xf) != 0) {
        return s->regs[REG(addr & ~0xf)];
    }
    if (addr < SUBSCRIBE_BASE) {
        return 0;
    }
    return s->regs[REG(addr)];
}

static void nrf54l15_grtc_write(void *opaque, hwaddr addr, uint64_t value,
                                unsigned size);

static void nrf54l15_grtc_task(void *opaque, hwaddr task)
{
    nrf54l15_grtc_write(opaque, task, 1, 4);
}

static void nrf54l15_grtc_channel(void *opaque, int channel)
{
    NRF54L15GRTCState *s = opaque;

    nrf54l15_dppi_subscribed(s->regs, SUBSCRIBE_BASE, EVENTS_BASE, 0x80,
                             channel, nrf54l15_grtc_task, s);
}

static void nrf54l15_grtc_write(void *opaque, hwaddr addr, uint64_t value,
                                unsigned size)
{
    NRF54L15GRTCState *s = opaque;
    hwaddr inten;
    int n;

    if (addr < TASKS_START) {
        n = (addr - TASKS_CAPTURE) / 4;
        if (n < NRF54L15_GRTC_CC_NUM && (value & 1)) {
            s->cc[n] = nrf54l15_grtc_count(s);
        }
    } else if (addr == TASKS_START) {
        if (value & 1) {
            nrf54l15_grtc_freeze(s);
            s->started = true;
        }
    } else if (addr == TASKS_STOP) {
        if (value & 1) {
            nrf54l15_grtc_freeze(s);
            s->started = false;
        }
    } else if (addr == TASKS_CLEAR) {
        if (value & 1) {
            nrf54l15_grtc_freeze(s);
            s->base_count = 0;
        }
    } else if (addr >= INTEN_BASE && addr < INTEN_END) {
        inten = REG(addr & ~0xf);
        switch (addr & 0xf) {
        case 0x0:
            s->regs[inten] = value;
            break;
        case 0x4:
            s->regs[inten] |= value;
            break;
        case 0x8:
            s->regs[inten] &= ~value;
            break;
        }
    } else if (addr == MODE) {
        nrf54l15_grtc_freeze(s);
        s->regs[REG(MODE)] = value;
    } else if (addr >= CC_BASE && addr < CC_END) {
        n = (addr - CC_BASE) / 0x10;
        switch (addr & 0xf) {
        case CCL:
            s->cc[n] = (s->cc[n] & ~0xffffffffull) | (uint32_t)value;
            s->regs[REG(CC_BASE + n * 0x10 + CCEN)] = 0;
            break;
        case CCH:
            s->cc[n] = (s->cc[n] & 0xffffffffull) |
                       ((uint64_t)(value & CCH_MASK) << 32);
            s->regs[REG(CC_BASE + n * 0x10 + CCEN)] = 1;
            break;
        case CCADD:
            s->cc[n] = ((value & CCADD_REFERENCE) ? s->cc[n]
                                                 : nrf54l15_grtc_count(s)) +
                       (value & CCADD_VALUE_MASK);
            s->regs[REG(CC_BASE + n * 0x10 + CCEN)] = 1;
            break;
        case CCEN:
            s->regs[REG(addr)] = value & 1;
            break;
        }
    } else if (addr >= SYSCOUNTER_BASE && addr < SYSCOUNTER_END) {
        if ((addr & 0xf) == 0x8) {
            s->regs[REG(addr)] = value;
        }
    } else if (addr == STATUS_LFTIMER || addr == STATUS_PWM ||
               addr == STATUS_CLKOUT || addr < EVENTS_BASE) {
        if (addr >= SUBSCRIBE_BASE && addr < EVENTS_BASE) {
            s->regs[REG(addr)] = value;
        }
    } else if (addr >= EVENTS_BASE) {
        s->regs[REG(addr)] = value;
    }
    nrf54l15_grtc_check(s);
}

static const MemoryRegionOps nrf54l15_grtc_ops = {
    .read = nrf54l15_grtc_read,
    .write = nrf54l15_grtc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static void nrf54l15_grtc_reset(DeviceState *dev)
{
    NRF54L15GRTCState *s = NRF54L15_GRTC(dev);

    timer_del(&s->timer);
    memset(s->regs, 0, sizeof(s->regs));
    memset(s->cc, 0, sizeof(s->cc));
    memset(s->high, 0, sizeof(s->high));
    s->regs[REG(WAKETIME)] = 1;
    s->regs[REG(STATUS_LFTIMER)] = 1;
    s->regs[REG(STATUS_PWM)] = 1;
    s->regs[REG(STATUS_CLKOUT)] = 1;
    s->regs[REG(CLKCFG)] = 0x00010001;
    s->started = false;
    s->base_count = 0;
    s->base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
}

static void nrf54l15_grtc_realize(DeviceState *dev, Error **errp)
{
    NRF54L15GRTCState *s = NRF54L15_GRTC(dev);

    if (s->dppic) {
        nrf54l15_dppic_add_peer(s->dppic, nrf54l15_grtc_channel, s);
    }
}

static const Property nrf54l15_grtc_properties[] = {
    DEFINE_PROP_LINK("dppic", NRF54L15GRTCState, dppic, TYPE_NRF54L15_DPPIC,
                     NRF54L15DPPICState *),
};

static void nrf54l15_grtc_init(Object *obj)
{
    NRF54L15GRTCState *s = NRF54L15_GRTC(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &nrf54l15_grtc_ops, s,
                          TYPE_NRF54L15_GRTC, NRF54L15_GRTC_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    for (int g = 0; g < NRF54L15_GRTC_IRQ_NUM; g++) {
        sysbus_init_irq(sbd, &s->irq[g]);
    }
    timer_init_ns(&s->timer, QEMU_CLOCK_VIRTUAL, nrf54l15_grtc_tick, s);
}

static const VMStateDescription nrf54l15_grtc_vmstate = {
    .name = TYPE_NRF54L15_GRTC,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_TIMER(timer, NRF54L15GRTCState),
        VMSTATE_UINT32_ARRAY(regs, NRF54L15GRTCState, NRF54L15_GRTC_SIZE / 4),
        VMSTATE_UINT64_ARRAY(cc, NRF54L15GRTCState, NRF54L15_GRTC_CC_NUM),
        VMSTATE_UINT32_ARRAY(high, NRF54L15GRTCState,
                             NRF54L15_GRTC_SYSCOUNTER_NUM),
        VMSTATE_BOOL(started, NRF54L15GRTCState),
        VMSTATE_INT64(base_ns, NRF54L15GRTCState),
        VMSTATE_UINT64(base_count, NRF54L15GRTCState),
        VMSTATE_END_OF_LIST()
    }
};

static void nrf54l15_grtc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = nrf54l15_grtc_realize;
    device_class_set_legacy_reset(dc, nrf54l15_grtc_reset);
    device_class_set_props(dc, nrf54l15_grtc_properties);
    dc->vmsd = &nrf54l15_grtc_vmstate;
}

static const TypeInfo nrf54l15_grtc_info = {
    .name = TYPE_NRF54L15_GRTC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(NRF54L15GRTCState),
    .instance_init = nrf54l15_grtc_init,
    .class_init = nrf54l15_grtc_class_init,
};

static void nrf54l15_grtc_register_types(void)
{
    type_register_static(&nrf54l15_grtc_info);
}

type_init(nrf54l15_grtc_register_types)
