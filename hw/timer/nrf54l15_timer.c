/*
 * nRF54L15 TIMER
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/timer/nrf54l15_timer.h"
#include "migration/vmstate.h"

#define REG(off) ((off) / 4)

#define TASKS_START      0x000
#define TASKS_STOP       0x004
#define TASKS_COUNT      0x008
#define TASKS_CLEAR      0x00c
#define TASKS_SHUTDOWN   0x010
#define TASKS_CAPTURE    0x040
#define SUBSCRIBE_BASE   0x080
#define EVENTS_BASE      0x100
#define EVENTS_COMPARE   0x140
#define EVENTS_END       0x160
#define SHORTS           0x200
#define INTEN            0x300
#define INTENSET         0x304
#define INTENCLR         0x308
#define MODE             0x504
#define BITMODE          0x508
#define PRESCALER        0x510
#define CC               0x540
#define ONESHOTEN        0x580

#define PUBLISH(event)   ((event) + 0x80)

static uint64_t nrf54l15_timer_mask(NRF54L15TimerState *s)
{
    static const int bits[] = { 16, 8, 24, 32 };

    return (1ull << bits[s->regs[REG(BITMODE)] & 3]) - 1;
}

static int64_t nrf54l15_timer_tick_ns(NRF54L15TimerState *s)
{
    uint32_t prescaler = s->regs[REG(PRESCALER)] & 0xf;

    return MAX(1, (NANOSECONDS_PER_SECOND << prescaler) / s->freq);
}

static uint64_t nrf54l15_timer_count(NRF54L15TimerState *s)
{
    int64_t now;

    if (!s->running) {
        return s->base_count;
    }
    now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    return (s->base_count + (now - s->base_ns) / nrf54l15_timer_tick_ns(s)) &
           nrf54l15_timer_mask(s);
}

static void nrf54l15_timer_freeze(NRF54L15TimerState *s)
{
    s->base_count = nrf54l15_timer_count(s);
    s->base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
}

static void nrf54l15_timer_update_irq(NRF54L15TimerState *s)
{
    uint32_t pending = 0;

    for (int n = 0; n < (EVENTS_END - EVENTS_BASE) / 4; n++) {
        if (s->regs[REG(EVENTS_BASE) + n]) {
            pending |= 1u << n;
        }
    }
    qemu_set_irq(s->irq, (pending & s->regs[REG(INTEN)]) != 0);
}

static void nrf54l15_timer_schedule(NRF54L15TimerState *s)
{
    uint64_t mask = nrf54l15_timer_mask(s);
    uint64_t count = nrf54l15_timer_count(s);
    uint64_t best = UINT64_MAX;

    if (!s->running) {
        timer_del(&s->timer);
        return;
    }
    for (int n = 0; n < NRF54L15_TIMER_CC_NUM; n++) {
        uint64_t cc = s->regs[REG(CC) + n] & mask;
        uint64_t delta = (cc - count) & mask;

        if (s->fired & (1u << n)) {
            continue;
        }
        if (delta == 0) {
            delta = mask + 1;
        }
        best = MIN(best, delta);
    }
    if (best == UINT64_MAX) {
        timer_del(&s->timer);
        return;
    }
    s->sched_count = count;
    s->sched_delta = best;
    timer_mod_ns(&s->timer, s->base_ns +
                 ((qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - s->base_ns) /
                  nrf54l15_timer_tick_ns(s) + (int64_t)best) *
                 nrf54l15_timer_tick_ns(s));
}

static void nrf54l15_timer_task(void *opaque, hwaddr task);

static void nrf54l15_timer_compare(NRF54L15TimerState *s, int n)
{
    uint32_t shorts = s->regs[REG(SHORTS)];

    s->regs[REG(EVENTS_COMPARE) + n] = 1;
    if (s->regs[REG(ONESHOTEN) + n]) {
        s->fired |= 1u << n;
    }
    if (shorts & (1u << n)) {
        nrf54l15_timer_task(s, TASKS_CLEAR);
    }
    if (shorts & (1u << (n + 16))) {
        nrf54l15_timer_task(s, TASKS_STOP);
    }
    nrf54l15_dppic_publish(s->dppic,
                           s->regs[REG(PUBLISH(EVENTS_COMPARE)) + n]);
}

static void nrf54l15_timer_tick(void *opaque)
{
    NRF54L15TimerState *s = opaque;
    uint64_t mask = nrf54l15_timer_mask(s);

    for (int n = 0; n < NRF54L15_TIMER_CC_NUM; n++) {
        uint64_t delta = (s->regs[REG(CC) + n] - s->sched_count) & mask;

        if (delta == 0) {
            delta = mask + 1;
        }
        if (!(s->fired & (1u << n)) && delta == s->sched_delta) {
            nrf54l15_timer_compare(s, n);
        }
    }
    nrf54l15_timer_schedule(s);
    nrf54l15_timer_update_irq(s);
}

static void nrf54l15_timer_task(void *opaque, hwaddr task)
{
    NRF54L15TimerState *s = opaque;

    switch (task) {
    case TASKS_START:
        if (!s->running) {
            nrf54l15_timer_freeze(s);
            s->running = true;
        }
        break;
    case TASKS_STOP:
    case TASKS_SHUTDOWN:
        nrf54l15_timer_freeze(s);
        s->running = false;
        if (task == TASKS_SHUTDOWN) {
            s->base_count = 0;
        }
        break;
    case TASKS_COUNT:
        s->base_count = (nrf54l15_timer_count(s) + 1) &
                        nrf54l15_timer_mask(s);
        s->base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        break;
    case TASKS_CLEAR:
        s->base_count = 0;
        s->base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        break;
    default:
        if (task >= TASKS_CAPTURE &&
            task < TASKS_CAPTURE + NRF54L15_TIMER_CC_NUM * 4) {
            s->regs[REG(CC) + (task - TASKS_CAPTURE) / 4] =
                nrf54l15_timer_count(s);
        }
        break;
    }
    nrf54l15_timer_schedule(s);
    nrf54l15_timer_update_irq(s);
}

static void nrf54l15_timer_channel(void *opaque, int channel)
{
    NRF54L15TimerState *s = opaque;

    nrf54l15_dppi_subscribed(s->regs, SUBSCRIBE_BASE, EVENTS_BASE, 0x80,
                             channel, nrf54l15_timer_task, s);
}

static uint64_t nrf54l15_timer_read(void *opaque, hwaddr addr, unsigned size)
{
    NRF54L15TimerState *s = opaque;

    if (addr < SUBSCRIBE_BASE) {
        return 0;
    }
    if (addr == INTENSET || addr == INTENCLR) {
        return s->regs[REG(INTEN)];
    }
    return s->regs[REG(addr)];
}

static void nrf54l15_timer_write(void *opaque, hwaddr addr, uint64_t value,
                                 unsigned size)
{
    NRF54L15TimerState *s = opaque;

    if (addr < SUBSCRIBE_BASE) {
        if (value & 1) {
            nrf54l15_timer_task(s, addr);
        }
        return;
    }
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
    case PRESCALER:
    case BITMODE:
        nrf54l15_timer_freeze(s);
        s->regs[REG(addr)] = value;
        break;
    default:
        if (addr >= CC && addr < CC + NRF54L15_TIMER_CC_NUM * 4) {
            s->fired &= ~(1u << ((addr - CC) / 4));
        }
        s->regs[REG(addr)] = value;
        break;
    }
    nrf54l15_timer_schedule(s);
    nrf54l15_timer_update_irq(s);
}

static const MemoryRegionOps nrf54l15_timer_ops = {
    .read = nrf54l15_timer_read,
    .write = nrf54l15_timer_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static void nrf54l15_timer_reset(DeviceState *dev)
{
    NRF54L15TimerState *s = NRF54L15_TIMER(dev);

    timer_del(&s->timer);
    memset(s->regs, 0, sizeof(s->regs));
    s->regs[REG(PRESCALER)] = 4;
    s->fired = 0;
    s->running = false;
    s->base_count = 0;
    s->base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
}

static void nrf54l15_timer_realize(DeviceState *dev, Error **errp)
{
    NRF54L15TimerState *s = NRF54L15_TIMER(dev);

    if (s->dppic) {
        nrf54l15_dppic_add_peer(s->dppic, nrf54l15_timer_channel, s);
    }
}

static void nrf54l15_timer_init(Object *obj)
{
    NRF54L15TimerState *s = NRF54L15_TIMER(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &nrf54l15_timer_ops, s,
                          TYPE_NRF54L15_TIMER, NRF54L15_TIMER_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    timer_init_ns(&s->timer, QEMU_CLOCK_VIRTUAL, nrf54l15_timer_tick, s);
}

static const Property nrf54l15_timer_properties[] = {
    DEFINE_PROP_UINT32("freq", NRF54L15TimerState, freq, 16000000),
    DEFINE_PROP_LINK("dppic", NRF54L15TimerState, dppic, TYPE_NRF54L15_DPPIC,
                     NRF54L15DPPICState *),
};

static const VMStateDescription nrf54l15_timer_vmstate = {
    .name = TYPE_NRF54L15_TIMER,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_TIMER(timer, NRF54L15TimerState),
        VMSTATE_UINT32_ARRAY(regs, NRF54L15TimerState,
                             NRF54L15_TIMER_SIZE / 4),
        VMSTATE_UINT8(fired, NRF54L15TimerState),
        VMSTATE_BOOL(running, NRF54L15TimerState),
        VMSTATE_INT64(base_ns, NRF54L15TimerState),
        VMSTATE_UINT64(base_count, NRF54L15TimerState),
        VMSTATE_UINT64(sched_count, NRF54L15TimerState),
        VMSTATE_UINT64(sched_delta, NRF54L15TimerState),
        VMSTATE_END_OF_LIST()
    }
};

static void nrf54l15_timer_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = nrf54l15_timer_realize;
    device_class_set_legacy_reset(dc, nrf54l15_timer_reset);
    device_class_set_props(dc, nrf54l15_timer_properties);
    dc->vmsd = &nrf54l15_timer_vmstate;
}

static const TypeInfo nrf54l15_timer_info = {
    .name = TYPE_NRF54L15_TIMER,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(NRF54L15TimerState),
    .instance_init = nrf54l15_timer_init,
    .class_init = nrf54l15_timer_class_init,
};

static void nrf54l15_timer_register_types(void)
{
    type_register_static(&nrf54l15_timer_info);
}

type_init(nrf54l15_timer_register_types)
