/*
 * nRF54L15 PWM
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/nrf54l15_pwm.h"
#include "migration/vmstate.h"
#include "trace.h"

#define REG(off) ((off) / 4)

#define TASKS_STOP          0x004
#define TASKS_NEXTSTEP      0x008
#define TASKS_SEQSTART      0x010
#define TASKS_SEQ_STRIDE    0x008
#define SUBSCRIBE_BASE      0x080
#define EVENTS_BASE         0x100
#define EVENTS_STOPPED      0x104
#define EVENTS_SEQSTARTED   0x108
#define EVENTS_SEQEND       0x110
#define EVENTS_LOOPSDONE    0x11c
#define EVENTS_DMA_END      0x124
#define EVENTS_DMA_READY    0x128
#define EVENTS_DMA_STRIDE   0x00c
#define EVENTS_END          0x14c
#define SHORTS              0x200
#define INTEN               0x300
#define INTENSET            0x304
#define INTENCLR            0x308
#define INTPEND             0x30c
#define ENABLE              0x500
#define MODE                0x504
#define COUNTERTOP          0x508
#define PRESCALER           0x50c
#define DECODER             0x510
#define LOOP                0x514
#define SEQ_REFRESH         0x528
#define SEQ_ENDDELAY        0x52c
#define SEQ_STRIDE          0x020
#define PSEL_OUT            0x560
#define DMA_PTR             0x704
#define DMA_MAXCNT          0x708
#define DMA_AMOUNT          0x70c
#define DMA_STRIDE          0x024

#define PUBLISH(event)      ((event) + 0x80)

#define SHORT_SEQEND0_STOP     (1u << 0)
#define SHORT_LOOPSDONE_SEQ0   (1u << 2)
#define SHORT_LOOPSDONE_SEQ1   (1u << 3)
#define SHORT_LOOPSDONE_STOP   (1u << 4)

#define DECODER_LOAD_COMMON    0
#define DECODER_LOAD_GROUPED   1
#define DECODER_LOAD_WAVEFORM  3

#define VALUES_MAX          0x8000

static void nrf54l15_pwm_update(NRF54L15PWMState *s)
{
    uint32_t pending = 0;

    for (int n = 0; n < (EVENTS_END - EVENTS_BASE) / 4; n++) {
        if (s->regs[REG(EVENTS_BASE) + n]) {
            pending |= 1u << n;
        }
    }
    qemu_set_irq(s->irq, (pending & s->regs[REG(INTEN)]) != 0);
}

static void nrf54l15_pwm_event(NRF54L15PWMState *s, hwaddr event)
{
    s->regs[REG(event)] = 1;
    nrf54l15_dppic_publish(s->dppic, s->regs[REG(PUBLISH(event))]);
}

uint64_t nrf54l15_pwm_period_ns(NRF54L15PWMState *s)
{
    uint64_t ticks = (uint64_t)MAX(s->top, 3) << (s->regs[REG(MODE)] & 1);

    return (ticks << (s->regs[REG(PRESCALER)] & 7)) * 1000 / 16;
}

int nrf54l15_pwm_pin(NRF54L15PWMState *s, int channel)
{
    uint32_t psel = s->regs[REG(PSEL_OUT) + channel];

    if (psel & (1u << 31)) {
        return -1;
    }
    return ((psel >> 5) & 7) * 32 + (psel & 0x1f);
}

static void nrf54l15_pwm_report(NRF54L15PWMState *s)
{
    uint64_t hz = NANOSECONDS_PER_SECOND / nrf54l15_pwm_period_ns(s);

    for (int n = 0; n < NRF54L15_PWM_CHANNELS; n++) {
        uint32_t psel = s->regs[REG(PSEL_OUT) + n];
        uint32_t value = s->compare[n] & 0x7fff;
        uint32_t permille = MIN(value, s->top) * 1000 / MAX(s->top, 1);

        if (psel & (1u << 31)) {
            qemu_set_irq(s->duty[n], -1);
            continue;
        }
        if (!(s->compare[n] & 0x8000)) {
            permille = 1000 - permille;
        }
        trace_nrf54l15_pwm_out((psel >> 5) & 7, psel & 0x1f,
                               s->running ? permille : 0, s->running ? hz : 0);
        qemu_set_irq(s->duty[n], s->running ? permille : -1);
    }
}

static void nrf54l15_pwm_stop(NRF54L15PWMState *s)
{
    timer_del(&s->timer);
    s->running = false;
    nrf54l15_pwm_event(s, EVENTS_STOPPED);
    nrf54l15_pwm_report(s);
}

static void nrf54l15_pwm_start(NRF54L15PWMState *s, uint32_t seq)
{
    uint32_t load = s->regs[REG(DECODER)] & 3;
    uint32_t per_step = load == DECODER_LOAD_COMMON ? 1 :
                        load == DECODER_LOAD_GROUPED ? 2 : 4;
    uint32_t count = MIN(s->regs[REG(DMA_MAXCNT + seq * DMA_STRIDE)] / 2,
                         VALUES_MAX);
    uint32_t steps = count / per_step;
    uint64_t periods;

    if (!(s->regs[REG(ENABLE)] & 1)) {
        return;
    }
    s->running = true;
    s->seq = seq;
    s->top = s->regs[REG(COUNTERTOP)] & 0x7fff;
    nrf54l15_pwm_event(s, EVENTS_SEQSTARTED + seq * 4);
    nrf54l15_pwm_event(s, EVENTS_DMA_READY + seq * EVENTS_DMA_STRIDE);
    if (steps) {
        uint16_t last[4];

        address_space_read(&s->dma_as,
                           s->regs[REG(DMA_PTR + seq * DMA_STRIDE)] +
                           (steps - 1) * per_step * 2,
                           MEMTXATTRS_UNSPECIFIED, last, per_step * 2);
        for (int n = 0; n < NRF54L15_PWM_CHANNELS; n++) {
            uint32_t i = load == DECODER_LOAD_COMMON ? 0 :
                         load == DECODER_LOAD_GROUPED ? n / 2 : n;

            s->compare[n] = le16_to_cpu(last[i]);
        }
        if (load == DECODER_LOAD_WAVEFORM) {
            s->top = le16_to_cpu(last[3]) & 0x7fff;
        }
    }
    s->regs[REG(DMA_AMOUNT + seq * DMA_STRIDE)] = steps * per_step * 2;
    nrf54l15_pwm_event(s, EVENTS_DMA_END + seq * EVENTS_DMA_STRIDE);
    nrf54l15_pwm_report(s);

    periods = (uint64_t)steps *
              (s->regs[REG(SEQ_REFRESH + seq * SEQ_STRIDE)] + 1) +
              s->regs[REG(SEQ_ENDDELAY + seq * SEQ_STRIDE)];
    timer_mod_ns(&s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                 MAX(periods, 1) * nrf54l15_pwm_period_ns(s));
}

static void nrf54l15_pwm_seqend(void *opaque)
{
    NRF54L15PWMState *s = opaque;
    uint32_t shorts = s->regs[REG(SHORTS)];

    nrf54l15_pwm_event(s, EVENTS_SEQEND + s->seq * 4);
    if (shorts & (SHORT_SEQEND0_STOP << s->seq)) {
        nrf54l15_pwm_stop(s);
    } else if (s->loops) {
        if (s->seq == 0) {
            nrf54l15_pwm_start(s, 1);
        } else if (--s->loops) {
            nrf54l15_pwm_start(s, 0);
        } else {
            nrf54l15_pwm_event(s, EVENTS_LOOPSDONE);
            if (shorts & (SHORT_LOOPSDONE_SEQ0 | SHORT_LOOPSDONE_SEQ1)) {
                s->loops = s->regs[REG(LOOP)] & 0xffff;
                nrf54l15_pwm_start(s, !(shorts & SHORT_LOOPSDONE_SEQ0));
            } else if (shorts & SHORT_LOOPSDONE_STOP) {
                nrf54l15_pwm_stop(s);
            }
        }
    }
    nrf54l15_pwm_update(s);
}

static void nrf54l15_pwm_task(void *opaque, hwaddr task)
{
    NRF54L15PWMState *s = opaque;

    switch (task) {
    case TASKS_STOP:
        if (s->running) {
            nrf54l15_pwm_stop(s);
        }
        break;
    case TASKS_SEQSTART:
    case TASKS_SEQSTART + TASKS_SEQ_STRIDE:
        timer_del(&s->timer);
        s->loops = s->regs[REG(LOOP)] & 0xffff;
        nrf54l15_pwm_start(s, (task - TASKS_SEQSTART) / TASKS_SEQ_STRIDE);
        break;
    }
    nrf54l15_pwm_update(s);
}

static void nrf54l15_pwm_channel(void *opaque, int channel)
{
    NRF54L15PWMState *s = opaque;

    nrf54l15_dppi_subscribed(s->regs, SUBSCRIBE_BASE, EVENTS_BASE, 0x80,
                             channel, nrf54l15_pwm_task, s);
}

static uint64_t nrf54l15_pwm_read(void *opaque, hwaddr addr, unsigned size)
{
    NRF54L15PWMState *s = opaque;

    if (addr < SUBSCRIBE_BASE) {
        return 0;
    }
    if (addr == INTPEND) {
        uint32_t pending = 0;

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

static void nrf54l15_pwm_write(void *opaque, hwaddr addr, uint64_t value,
                               unsigned size)
{
    NRF54L15PWMState *s = opaque;

    if (addr < SUBSCRIBE_BASE) {
        if (value & 1) {
            nrf54l15_pwm_task(s, addr);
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
    case INTPEND:
        break;
    case ENABLE:
        s->regs[REG(ENABLE)] = value;
        if (!(value & 1) && s->running) {
            timer_del(&s->timer);
            s->running = false;
            nrf54l15_pwm_report(s);
        }
        break;
    default:
        s->regs[REG(addr)] = value;
        break;
    }
    nrf54l15_pwm_update(s);
}

static const MemoryRegionOps nrf54l15_pwm_ops = {
    .read = nrf54l15_pwm_read,
    .write = nrf54l15_pwm_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static void nrf54l15_pwm_reset(DeviceState *dev)
{
    NRF54L15PWMState *s = NRF54L15_PWM(dev);

    timer_del(&s->timer);
    memset(s->regs, 0, sizeof(s->regs));
    s->regs[REG(COUNTERTOP)] = 0x3ff;
    for (int n = 0; n < 2; n++) {
        s->regs[REG(SEQ_REFRESH + n * SEQ_STRIDE)] = 1;
    }
    for (int n = 0; n < NRF54L15_PWM_CHANNELS; n++) {
        s->regs[REG(PSEL_OUT) + n] = 0xffffffff;
        s->compare[n] = 0;
    }
    s->running = false;
    s->seq = 0;
    s->loops = 0;
    s->top = 0x3ff;
}

static void nrf54l15_pwm_realize(DeviceState *dev, Error **errp)
{
    NRF54L15PWMState *s = NRF54L15_PWM(dev);

    if (!s->downstream) {
        error_setg(errp, "downstream property was not set");
        return;
    }
    address_space_init(&s->dma_as, s->downstream, "nrf54l15-pwm-dma");
    if (s->dppic) {
        nrf54l15_dppic_add_peer(s->dppic, nrf54l15_pwm_channel, s);
    }
}

static void nrf54l15_pwm_init(Object *obj)
{
    NRF54L15PWMState *s = NRF54L15_PWM(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &nrf54l15_pwm_ops, s,
                          TYPE_NRF54L15_PWM, NRF54L15_PWM_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    timer_init_ns(&s->timer, QEMU_CLOCK_VIRTUAL, nrf54l15_pwm_seqend, s);
    qdev_init_gpio_out_named(DEVICE(obj), s->duty, "duty",
                             NRF54L15_PWM_CHANNELS);
}

static const Property nrf54l15_pwm_properties[] = {
    DEFINE_PROP_LINK("dppic", NRF54L15PWMState, dppic, TYPE_NRF54L15_DPPIC,
                     NRF54L15DPPICState *),
    DEFINE_PROP_LINK("downstream", NRF54L15PWMState, downstream,
                     TYPE_MEMORY_REGION, MemoryRegion *),
};

static const VMStateDescription nrf54l15_pwm_vmstate = {
    .name = TYPE_NRF54L15_PWM,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, NRF54L15PWMState, NRF54L15_PWM_SIZE / 4),
        VMSTATE_BOOL(running, NRF54L15PWMState),
        VMSTATE_UINT32(seq, NRF54L15PWMState),
        VMSTATE_UINT32(loops, NRF54L15PWMState),
        VMSTATE_UINT32(top, NRF54L15PWMState),
        VMSTATE_UINT16_ARRAY(compare, NRF54L15PWMState,
                             NRF54L15_PWM_CHANNELS),
        VMSTATE_TIMER(timer, NRF54L15PWMState),
        VMSTATE_END_OF_LIST()
    }
};

static void nrf54l15_pwm_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = nrf54l15_pwm_realize;
    device_class_set_legacy_reset(dc, nrf54l15_pwm_reset);
    device_class_set_props(dc, nrf54l15_pwm_properties);
    dc->vmsd = &nrf54l15_pwm_vmstate;
}

static const TypeInfo nrf54l15_pwm_info = {
    .name = TYPE_NRF54L15_PWM,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(NRF54L15PWMState),
    .instance_init = nrf54l15_pwm_init,
    .class_init = nrf54l15_pwm_class_init,
};

static void nrf54l15_pwm_register_types(void)
{
    type_register_static(&nrf54l15_pwm_info);
}

type_init(nrf54l15_pwm_register_types)
