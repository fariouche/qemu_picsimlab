/*
 * nRF54L15 RADIO
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/nrf54l15_radio.h"
#include "migration/vmstate.h"
#include "trace.h"

#define REG(off) ((off) / 4)

#define TASKS_TXEN        0x000
#define TASKS_RXEN        0x004
#define TASKS_START       0x008
#define TASKS_STOP        0x00c
#define TASKS_DISABLE     0x010
#define TASKS_EDSTART     0x020
#define TASKS_CCASTART    0x028
#define TASKS_SOFTRESET   0x0a4
#define SUBSCRIBE_BASE    0x100
#define EVENTS_BASE       0x200
#define EVENTS_END        0x280
#define EVENTS_READY      0x200
#define EVENTS_TXREADY    0x204
#define EVENTS_RXREADY    0x208
#define EVENTS_ADDRESS    0x20c
#define EVENTS_FRAMESTART 0x210
#define EVENTS_PAYLOAD    0x214
#define EVENTS_END_       0x218
#define EVENTS_PHYEND     0x21c
#define EVENTS_DISABLED   0x220
#define EVENTS_EDEND      0x23c
#define EVENTS_CCAIDLE    0x244
#define SHORTS            0x400
#define INTENSET00        0x488
#define INTENCLR00        0x490
#define INTENSET10        0x4a8
#define INTENCLR10        0x4b0
#define MODE              0x500
#define STATE             0x520
#define TIMING            0x704
#define FREQUENCY         0x708
#define PCNF0             0xe20
#define PCNF1             0xe28
#define PACKETPTR         0xed0

#define PUBLISH(event)    ((event) + 0x100)

#define SHORT_READY_START      (1u << 0)
#define SHORT_DISABLED_TXEN    (1u << 2)
#define SHORT_DISABLED_RXEN    (1u << 3)
#define SHORT_END_START        (1u << 5)
#define SHORT_TXREADY_START    (1u << 17)
#define SHORT_RXREADY_START    (1u << 18)
#define SHORT_PHYEND_DISABLE   (1u << 19)
#define SHORT_PHYEND_START     (1u << 20)

enum {
    STATE_DISABLED = 0x0,
    STATE_RXRU = 0x1,
    STATE_RXIDLE = 0x2,
    STATE_RX = 0x3,
    STATE_RXDISABLE = 0x4,
    STATE_TXRU = 0x9,
    STATE_TXIDLE = 0xa,
    STATE_TX = 0xb,
    STATE_TXDISABLE = 0xc,
};

enum {
    STAGE_NONE,
    STAGE_READY,
    STAGE_ADDRESS,
    STAGE_PAYLOAD,
    STAGE_END,
    STAGE_DISABLED,
};

#define RAMP_FAST_US     40
#define RAMP_LEGACY_US   140
#define RAMP_DOWN_US     1

static void nrf54l15_radio_task(void *opaque, hwaddr task);

static uint32_t nrf54l15_radio_state(NRF54L15RadioState *s)
{
    return s->regs[REG(STATE)];
}

static void nrf54l15_radio_update_irq(NRF54L15RadioState *s)
{
    uint32_t pending = 0;

    for (int n = 0; n < (EVENTS_END - EVENTS_BASE) / 4; n++) {
        if (s->regs[REG(EVENTS_BASE) + n]) {
            pending |= 1u << n;
        }
    }
    qemu_set_irq(s->irq[0], (pending & s->inten[0]) != 0);
    qemu_set_irq(s->irq[1], (pending & s->inten[1]) != 0);
}

static void nrf54l15_radio_event(NRF54L15RadioState *s, hwaddr event)
{
    trace_nrf54l15_radio_event(event);
    s->regs[REG(event)] = 1;
    nrf54l15_dppic_publish(s->dppic, s->regs[REG(PUBLISH(event))]);
}

static void nrf54l15_radio_after(NRF54L15RadioState *s, uint32_t stage,
                                 int64_t us)
{
    s->stage = stage;
    timer_mod_ns(&s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                 us * SCALE_US);
}

static uint32_t nrf54l15_radio_byte_us(NRF54L15RadioState *s)
{
    switch (s->regs[REG(MODE)] & 0xf) {
    case 1:
    case 4:
        return 4;
    case 5:
        return 64;
    case 6:
        return 16;
    case 15:
        return 32;
    default:
        return 8;
    }
}

static void nrf54l15_radio_packet(NRF54L15RadioState *s)
{
    uint32_t pcnf0 = s->regs[REG(PCNF0)];
    uint32_t pcnf1 = s->regs[REG(PCNF1)];
    uint32_t lflen = pcnf0 & 0xf;
    uint32_t s0len = (pcnf0 >> 8) & 1;
    uint32_t s1len = (pcnf0 >> 16) & 0xf;
    uint32_t maxlen = pcnf1 & 0xff;
    uint32_t balen = (pcnf1 >> 16) & 0x7;
    uint32_t byte_us = nrf54l15_radio_byte_us(s);
    uint32_t preamble = byte_us == 4 ? 2 : 1;
    uint8_t length = 0;

    if (lflen) {
        address_space_read(&s->dma_as, s->regs[REG(PACKETPTR)] + s0len,
                           MEMTXATTRS_UNSPECIFIED, &length, 1);
        length &= (1u << MIN(lflen, 8)) - 1;
    }
    if (maxlen) {
        length = MIN(length, maxlen);
    }
    s->header_us = (preamble + balen + 1) * byte_us;
    s->payload_us = (s0len + DIV_ROUND_UP(lflen + s1len, 8) + length) *
                    byte_us;
    s->crc_us = 3 * byte_us;
    if (s->sent && nrf54l15_radio_state(s) == STATE_TX) {
        uint32_t frequency = s->regs[REG(FREQUENCY)];
        uint32_t size = s0len + DIV_ROUND_UP(lflen + s1len, 8) + length;
        uint8_t pdu[258];

        size = MIN(size, sizeof(pdu));
        address_space_read(&s->dma_as, s->regs[REG(PACKETPTR)],
                           MEMTXATTRS_UNSPECIFIED, pdu, size);
        s->sent(s->sent_opaque,
                (frequency & (1u << 8) ? 2360 : 2400) + (frequency & 0x7f),
                pdu, size);
    }
}

static void nrf54l15_radio_ready(NRF54L15RadioState *s)
{
    uint32_t shorts = s->regs[REG(SHORTS)];
    bool tx = nrf54l15_radio_state(s) == STATE_TXRU;

    s->regs[REG(STATE)] = tx ? STATE_TXIDLE : STATE_RXIDLE;
    nrf54l15_radio_event(s, EVENTS_READY);
    nrf54l15_radio_event(s, tx ? EVENTS_TXREADY : EVENTS_RXREADY);
    if ((shorts & SHORT_READY_START) ||
        (tx && (shorts & SHORT_TXREADY_START)) ||
        (!tx && (shorts & SHORT_RXREADY_START))) {
        nrf54l15_radio_task(s, TASKS_START);
    }
}

static void nrf54l15_radio_end(NRF54L15RadioState *s)
{
    uint32_t shorts = s->regs[REG(SHORTS)];

    s->regs[REG(STATE)] = STATE_TXIDLE;
    s->stage = STAGE_NONE;
    nrf54l15_radio_event(s, EVENTS_END_);
    nrf54l15_radio_event(s, EVENTS_PHYEND);
    if (shorts & SHORT_PHYEND_DISABLE) {
        nrf54l15_radio_task(s, TASKS_DISABLE);
    } else if (shorts & (SHORT_END_START | SHORT_PHYEND_START)) {
        nrf54l15_radio_task(s, TASKS_START);
    }
}

static void nrf54l15_radio_disabled(NRF54L15RadioState *s)
{
    uint32_t shorts = s->regs[REG(SHORTS)];

    s->regs[REG(STATE)] = STATE_DISABLED;
    s->stage = STAGE_NONE;
    nrf54l15_radio_event(s, EVENTS_DISABLED);
    if (shorts & SHORT_DISABLED_TXEN) {
        nrf54l15_radio_task(s, TASKS_TXEN);
    } else if (shorts & SHORT_DISABLED_RXEN) {
        nrf54l15_radio_task(s, TASKS_RXEN);
    }
}

static void nrf54l15_radio_tick(void *opaque)
{
    NRF54L15RadioState *s = opaque;

    switch (s->stage) {
    case STAGE_READY:
        s->stage = STAGE_NONE;
        nrf54l15_radio_ready(s);
        break;
    case STAGE_ADDRESS:
        nrf54l15_radio_event(s, EVENTS_FRAMESTART);
        nrf54l15_radio_event(s, EVENTS_ADDRESS);
        nrf54l15_radio_after(s, STAGE_PAYLOAD, s->payload_us);
        break;
    case STAGE_PAYLOAD:
        nrf54l15_radio_event(s, EVENTS_PAYLOAD);
        nrf54l15_radio_after(s, STAGE_END, s->crc_us);
        break;
    case STAGE_END:
        nrf54l15_radio_end(s);
        break;
    case STAGE_DISABLED:
        nrf54l15_radio_disabled(s);
        break;
    }
    nrf54l15_radio_update_irq(s);
}

static void nrf54l15_radio_reset_regs(NRF54L15RadioState *s)
{
    timer_del(&s->timer);
    memset(s->regs, 0, sizeof(s->regs));
    s->inten[0] = 0;
    s->inten[1] = 0;
    s->stage = STAGE_NONE;
    s->regs[REG(TIMING)] = 1;
    s->regs[REG(FREQUENCY)] = 2;
}

static void nrf54l15_radio_task(void *opaque, hwaddr task)
{
    NRF54L15RadioState *s = opaque;
    uint32_t state = nrf54l15_radio_state(s);
    uint32_t ramp = (s->regs[REG(TIMING)] & 1) ? RAMP_FAST_US : RAMP_LEGACY_US;

    trace_nrf54l15_radio_task(task, state);
    switch (task) {
    case TASKS_TXEN:
    case TASKS_RXEN:
        if (state == STATE_DISABLED) {
            s->regs[REG(STATE)] = task == TASKS_TXEN ? STATE_TXRU : STATE_RXRU;
            nrf54l15_radio_after(s, STAGE_READY, ramp);
        }
        break;
    case TASKS_START:
        if (state == STATE_TXIDLE) {
            s->regs[REG(STATE)] = STATE_TX;
            nrf54l15_radio_packet(s);
            nrf54l15_radio_after(s, STAGE_ADDRESS, s->header_us);
        } else if (state == STATE_RXIDLE) {
            s->regs[REG(STATE)] = STATE_RX;
        }
        break;
    case TASKS_STOP:
        if (state == STATE_TX || state == STATE_RX) {
            timer_del(&s->timer);
            s->stage = STAGE_NONE;
            s->regs[REG(STATE)] = state == STATE_TX ? STATE_TXIDLE
                                                    : STATE_RXIDLE;
        }
        break;
    case TASKS_DISABLE:
        if (state == STATE_DISABLED) {
            nrf54l15_radio_event(s, EVENTS_DISABLED);
        } else {
            s->regs[REG(STATE)] = state >= STATE_TXRU ? STATE_TXDISABLE
                                                      : STATE_RXDISABLE;
            nrf54l15_radio_after(s, STAGE_DISABLED, RAMP_DOWN_US);
        }
        break;
    case TASKS_EDSTART:
        nrf54l15_radio_event(s, EVENTS_EDEND);
        break;
    case TASKS_CCASTART:
        nrf54l15_radio_event(s, EVENTS_CCAIDLE);
        break;
    case TASKS_SOFTRESET:
        nrf54l15_radio_reset_regs(s);
        break;
    }
    nrf54l15_radio_update_irq(s);
}

static void nrf54l15_radio_channel(void *opaque, int channel)
{
    NRF54L15RadioState *s = opaque;

    nrf54l15_dppi_subscribed(s->regs, SUBSCRIBE_BASE, EVENTS_BASE, 0x100,
                             channel, nrf54l15_radio_task, s);
}

static uint64_t nrf54l15_radio_read(void *opaque, hwaddr addr, unsigned size)
{
    NRF54L15RadioState *s = opaque;

    switch (addr) {
    case INTENSET00:
    case INTENCLR00:
        return s->inten[0];
    case INTENSET10:
    case INTENCLR10:
        return s->inten[1];
    }
    if (addr < SUBSCRIBE_BASE) {
        return 0;
    }
    return s->regs[REG(addr)];
}

static void nrf54l15_radio_write(void *opaque, hwaddr addr, uint64_t value,
                                 unsigned size)
{
    NRF54L15RadioState *s = opaque;

    if (addr < SUBSCRIBE_BASE) {
        if (value & 1) {
            nrf54l15_radio_task(s, addr);
        }
        return;
    }
    switch (addr) {
    case INTENSET00:
        s->inten[0] |= value;
        break;
    case INTENCLR00:
        s->inten[0] &= ~value;
        break;
    case INTENSET10:
        s->inten[1] |= value;
        break;
    case INTENCLR10:
        s->inten[1] &= ~value;
        break;
    case STATE:
        break;
    default:
        s->regs[REG(addr)] = value;
        break;
    }
    nrf54l15_radio_update_irq(s);
}

static const MemoryRegionOps nrf54l15_radio_ops = {
    .read = nrf54l15_radio_read,
    .write = nrf54l15_radio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static void nrf54l15_radio_reset(DeviceState *dev)
{
    nrf54l15_radio_reset_regs(NRF54L15_RADIO(dev));
}

static void nrf54l15_radio_realize(DeviceState *dev, Error **errp)
{
    NRF54L15RadioState *s = NRF54L15_RADIO(dev);

    if (!s->downstream) {
        error_setg(errp, "downstream property was not set");
        return;
    }
    address_space_init(&s->dma_as, s->downstream, "nrf54l15-radio-dma");
    if (s->dppic) {
        nrf54l15_dppic_add_peer(s->dppic, nrf54l15_radio_channel, s);
    }
}

static void nrf54l15_radio_init(Object *obj)
{
    NRF54L15RadioState *s = NRF54L15_RADIO(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &nrf54l15_radio_ops, s,
                          TYPE_NRF54L15_RADIO, NRF54L15_RADIO_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq[0]);
    sysbus_init_irq(sbd, &s->irq[1]);
    timer_init_ns(&s->timer, QEMU_CLOCK_VIRTUAL, nrf54l15_radio_tick, s);
}

static const Property nrf54l15_radio_properties[] = {
    DEFINE_PROP_LINK("dppic", NRF54L15RadioState, dppic, TYPE_NRF54L15_DPPIC,
                     NRF54L15DPPICState *),
    DEFINE_PROP_LINK("downstream", NRF54L15RadioState, downstream,
                     TYPE_MEMORY_REGION, MemoryRegion *),
};

static const VMStateDescription nrf54l15_radio_vmstate = {
    .name = TYPE_NRF54L15_RADIO,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_TIMER(timer, NRF54L15RadioState),
        VMSTATE_UINT32_ARRAY(regs, NRF54L15RadioState,
                             NRF54L15_RADIO_SIZE / 4),
        VMSTATE_UINT32_ARRAY(inten, NRF54L15RadioState, 2),
        VMSTATE_UINT32(stage, NRF54L15RadioState),
        VMSTATE_UINT32(header_us, NRF54L15RadioState),
        VMSTATE_UINT32(payload_us, NRF54L15RadioState),
        VMSTATE_UINT32(crc_us, NRF54L15RadioState),
        VMSTATE_END_OF_LIST()
    }
};

static void nrf54l15_radio_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = nrf54l15_radio_realize;
    device_class_set_legacy_reset(dc, nrf54l15_radio_reset);
    device_class_set_props(dc, nrf54l15_radio_properties);
    dc->vmsd = &nrf54l15_radio_vmstate;
}

static const TypeInfo nrf54l15_radio_info = {
    .name = TYPE_NRF54L15_RADIO,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(NRF54L15RadioState),
    .instance_init = nrf54l15_radio_init,
    .class_init = nrf54l15_radio_class_init,
};

static void nrf54l15_radio_register_types(void)
{
    type_register_static(&nrf54l15_radio_info);
}

type_init(nrf54l15_radio_register_types)
