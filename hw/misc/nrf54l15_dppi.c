/*
 * nRF54L15 DPPIC and PPIB
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/nrf54l15_dppi.h"
#include "migration/vmstate.h"

#define REG(off) ((off) / 4)

#define DPPIC_TASKS_CHG      0x000
#define DPPIC_SUBSCRIBE_CHG  0x080
#define DPPIC_GROUPS         6
#define DPPIC_CHEN           0x500
#define DPPIC_CHENSET        0x504
#define DPPIC_CHENCLR        0x508
#define DPPIC_CHG            0x800

#define PPIB_LINES           32
#define PPIB_TASKS_SEND      0x000
#define PPIB_SUBSCRIBE_SEND  0x080
#define PPIB_EVENTS_RECEIVE  0x100
#define PPIB_PUBLISH_RECEIVE 0x180

void nrf54l15_dppic_add_peer(NRF54L15DPPICState *s, NRF54L15DPPIHandler fn,
                             void *opaque)
{
    assert(s->npeers < NRF54L15_DPPI_PEERS);
    s->peers[s->npeers].handler = fn;
    s->peers[s->npeers].opaque = opaque;
    s->npeers++;
}

void nrf54l15_dppic_publish(NRF54L15DPPICState *s, uint32_t publish)
{
    int channel = publish & NRF54L15_DPPI_CHIDX;

    if (!s || !(publish & NRF54L15_DPPI_EN) || channel >= 32 ||
        !(s->regs[REG(DPPIC_CHEN)] & (1u << channel))) {
        return;
    }
    if (s->depth >= NRF54L15_DPPI_DEPTH) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: channel %d loops\n", __func__,
                      channel);
        return;
    }
    s->depth++;
    for (int i = 0; i < s->npeers; i++) {
        s->peers[i].handler(s->peers[i].opaque, channel);
    }
    s->depth--;
}

void nrf54l15_dppi_subscribed(const uint32_t *regs, hwaddr from, hwaddr to,
                              hwaddr stride, int channel,
                              void (*task)(void *opaque, hwaddr task),
                              void *opaque)
{
    for (hwaddr off = from; off < to; off += 4) {
        uint32_t sub = regs[REG(off)];

        if ((sub & NRF54L15_DPPI_EN) &&
            (sub & NRF54L15_DPPI_CHIDX) == channel) {
            task(opaque, off - stride);
        }
    }
}

static void nrf54l15_dppic_task(void *opaque, hwaddr task)
{
    NRF54L15DPPICState *s = opaque;
    int group = task / 8;
    uint32_t mask = s->regs[REG(DPPIC_CHG + group * 4)];

    if (group >= DPPIC_GROUPS) {
        return;
    }
    if (task & 4) {
        s->regs[REG(DPPIC_CHEN)] &= ~mask;
    } else {
        s->regs[REG(DPPIC_CHEN)] |= mask;
    }
}

static void nrf54l15_dppic_channel(void *opaque, int channel)
{
    NRF54L15DPPICState *s = opaque;

    nrf54l15_dppi_subscribed(s->regs, DPPIC_SUBSCRIBE_CHG,
                             DPPIC_SUBSCRIBE_CHG + DPPIC_GROUPS * 8, 0x80,
                             channel,
                             nrf54l15_dppic_task, s);
}

static uint64_t nrf54l15_dppic_read(void *opaque, hwaddr addr, unsigned size)
{
    NRF54L15DPPICState *s = opaque;

    if (addr < DPPIC_SUBSCRIBE_CHG) {
        return 0;
    }
    return s->regs[REG(addr)];
}

static void nrf54l15_dppic_write(void *opaque, hwaddr addr, uint64_t value,
                                 unsigned size)
{
    NRF54L15DPPICState *s = opaque;

    if (addr < DPPIC_SUBSCRIBE_CHG) {
        if (value & 1) {
            nrf54l15_dppic_task(s, addr);
        }
        return;
    }
    switch (addr) {
    case DPPIC_CHENSET:
        s->regs[REG(DPPIC_CHEN)] |= value;
        break;
    case DPPIC_CHENCLR:
        s->regs[REG(DPPIC_CHEN)] &= ~value;
        break;
    default:
        s->regs[REG(addr)] = value;
        break;
    }
}

static const MemoryRegionOps nrf54l15_dppic_ops = {
    .read = nrf54l15_dppic_read,
    .write = nrf54l15_dppic_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static void nrf54l15_dppic_reset(DeviceState *dev)
{
    NRF54L15DPPICState *s = NRF54L15_DPPIC(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->depth = 0;
}

static void nrf54l15_dppic_init(Object *obj)
{
    NRF54L15DPPICState *s = NRF54L15_DPPIC(obj);

    memory_region_init_io(&s->iomem, obj, &nrf54l15_dppic_ops, s,
                          TYPE_NRF54L15_DPPIC, NRF54L15_DPPI_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    nrf54l15_dppic_add_peer(s, nrf54l15_dppic_channel, s);
}

static const VMStateDescription nrf54l15_dppic_vmstate = {
    .name = TYPE_NRF54L15_DPPIC,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, NRF54L15DPPICState, NRF54L15_DPPI_SIZE / 4),
        VMSTATE_END_OF_LIST()
    }
};

static void nrf54l15_dppic_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, nrf54l15_dppic_reset);
    dc->vmsd = &nrf54l15_dppic_vmstate;
}

static void nrf54l15_ppib_receive(NRF54L15PPIBState *s, int line)
{
    s->regs[REG(PPIB_EVENTS_RECEIVE + line * 4)] = 1;
    nrf54l15_dppic_publish(s->dppic,
                           s->regs[REG(PPIB_PUBLISH_RECEIVE + line * 4)]);
}

static void nrf54l15_ppib_task(void *opaque, hwaddr task)
{
    NRF54L15PPIBState *s = opaque;
    int line = task / 4;

    if (line < PPIB_LINES && s->partner) {
        nrf54l15_ppib_receive(s->partner, line);
    }
}

static void nrf54l15_ppib_channel(void *opaque, int channel)
{
    NRF54L15PPIBState *s = opaque;

    nrf54l15_dppi_subscribed(s->regs, PPIB_SUBSCRIBE_SEND,
                             PPIB_SUBSCRIBE_SEND + PPIB_LINES * 4, 0x80,
                             channel,
                             nrf54l15_ppib_task, s);
}

static uint64_t nrf54l15_ppib_read(void *opaque, hwaddr addr, unsigned size)
{
    NRF54L15PPIBState *s = opaque;

    if (addr < PPIB_SUBSCRIBE_SEND) {
        return 0;
    }
    return s->regs[REG(addr)];
}

static void nrf54l15_ppib_write(void *opaque, hwaddr addr, uint64_t value,
                                unsigned size)
{
    NRF54L15PPIBState *s = opaque;

    if (addr < PPIB_SUBSCRIBE_SEND) {
        if (value & 1) {
            nrf54l15_ppib_task(s, addr);
        }
        return;
    }
    s->regs[REG(addr)] = value;
}

static const MemoryRegionOps nrf54l15_ppib_ops = {
    .read = nrf54l15_ppib_read,
    .write = nrf54l15_ppib_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static void nrf54l15_ppib_reset(DeviceState *dev)
{
    NRF54L15PPIBState *s = NRF54L15_PPIB(dev);

    memset(s->regs, 0, sizeof(s->regs));
}

static void nrf54l15_ppib_realize(DeviceState *dev, Error **errp)
{
    NRF54L15PPIBState *s = NRF54L15_PPIB(dev);

    if (s->dppic) {
        nrf54l15_dppic_add_peer(s->dppic, nrf54l15_ppib_channel, s);
    }
}

static void nrf54l15_ppib_init(Object *obj)
{
    NRF54L15PPIBState *s = NRF54L15_PPIB(obj);

    memory_region_init_io(&s->iomem, obj, &nrf54l15_ppib_ops, s,
                          TYPE_NRF54L15_PPIB, NRF54L15_DPPI_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
}

static const Property nrf54l15_ppib_properties[] = {
    DEFINE_PROP_LINK("dppic", NRF54L15PPIBState, dppic, TYPE_NRF54L15_DPPIC,
                     NRF54L15DPPICState *),
    DEFINE_PROP_LINK("partner", NRF54L15PPIBState, partner,
                     TYPE_NRF54L15_PPIB, NRF54L15PPIBState *),
};

static const VMStateDescription nrf54l15_ppib_vmstate = {
    .name = TYPE_NRF54L15_PPIB,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, NRF54L15PPIBState, NRF54L15_DPPI_SIZE / 4),
        VMSTATE_END_OF_LIST()
    }
};

static void nrf54l15_ppib_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = nrf54l15_ppib_realize;
    device_class_set_legacy_reset(dc, nrf54l15_ppib_reset);
    device_class_set_props(dc, nrf54l15_ppib_properties);
    dc->vmsd = &nrf54l15_ppib_vmstate;
}

static const TypeInfo nrf54l15_dppi_types[] = {
    {
        .name = TYPE_NRF54L15_DPPIC,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(NRF54L15DPPICState),
        .instance_init = nrf54l15_dppic_init,
        .class_init = nrf54l15_dppic_class_init,
    },
    {
        .name = TYPE_NRF54L15_PPIB,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(NRF54L15PPIBState),
        .instance_init = nrf54l15_ppib_init,
        .class_init = nrf54l15_ppib_class_init,
    },
};

DEFINE_TYPES(nrf54l15_dppi_types)
