/*
 * nRF54L15 CLOCK, POWER and RESET
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/misc/nrf54l15_clock.h"
#include "migration/vmstate.h"

#define REG(off) ((off) / 4)

#define TASKS_XOSTART       0x000
#define TASKS_XOSTOP        0x004
#define TASKS_PLLSTART      0x008
#define TASKS_PLLSTOP       0x00c
#define TASKS_LFCLKSTART    0x010
#define TASKS_LFCLKSTOP     0x014
#define TASKS_CAL           0x018
#define TASKS_XOTUNE        0x01c
#define TASKS_CONSTLAT      0x030
#define TASKS_LOWPWR        0x034
#define EVENTS_BASE         0x100
#define EVENTS_END          0x180
#define EVENTS_XOSTARTED    0x100
#define EVENTS_PLLSTARTED   0x104
#define EVENTS_LFCLKSTARTED 0x108
#define EVENTS_DONE         0x10c
#define EVENTS_XOTUNED      0x110
#define INTEN               0x300
#define INTENSET            0x304
#define INTENCLR            0x308
#define INTPEND             0x30c
#define XO_RUN              0x408
#define XO_STAT             0x40c
#define PLL_RUN             0x428
#define PLL_STAT            0x42c
#define LFCLK_SRC           0x440
#define LFCLK_RUN           0x448
#define LFCLK_STAT          0x44c
#define LFCLK_SRCCOPY       0x450
#define CONSTLATSTAT        0x520
#define RESETREAS           0x600

#define STAT_RUNNING (1u << 16)

static uint32_t nrf54l15_clock_pending(NRF54L15ClockState *s)
{
    uint32_t pending = 0;

    for (int n = 0; n < (EVENTS_END - EVENTS_BASE) / 4; n++) {
        if (s->regs[REG(EVENTS_BASE) + n]) {
            pending |= 1u << n;
        }
    }
    return pending & s->regs[REG(INTEN)];
}

static void nrf54l15_clock_update(NRF54L15ClockState *s)
{
    qemu_set_irq(s->irq, nrf54l15_clock_pending(s) != 0);
}

static uint64_t nrf54l15_clock_read(void *opaque, hwaddr addr, unsigned size)
{
    NRF54L15ClockState *s = opaque;

    if (addr == INTPEND) {
        return nrf54l15_clock_pending(s);
    }
    if (addr == INTENSET || addr == INTENCLR) {
        return s->regs[REG(INTEN)];
    }
    if (addr < EVENTS_BASE) {
        return 0;
    }
    return s->regs[REG(addr)];
}

static void nrf54l15_clock_write(void *opaque, hwaddr addr, uint64_t value,
                                 unsigned size)
{
    NRF54L15ClockState *s = opaque;
    uint32_t src;

    switch (addr) {
    case TASKS_XOSTART:
        s->regs[REG(XO_RUN)] = 1;
        s->regs[REG(XO_STAT)] = STAT_RUNNING;
        s->regs[REG(EVENTS_XOSTARTED)] = 1;
        break;
    case TASKS_XOSTOP:
        s->regs[REG(XO_RUN)] = 0;
        s->regs[REG(XO_STAT)] = 0;
        break;
    case TASKS_PLLSTART:
        s->regs[REG(PLL_RUN)] = 1;
        s->regs[REG(PLL_STAT)] = STAT_RUNNING;
        s->regs[REG(EVENTS_PLLSTARTED)] = 1;
        break;
    case TASKS_PLLSTOP:
        s->regs[REG(PLL_RUN)] = 0;
        s->regs[REG(PLL_STAT)] = 0;
        break;
    case TASKS_LFCLKSTART:
        src = s->regs[REG(LFCLK_SRC)] & 3;
        s->regs[REG(LFCLK_RUN)] = 1;
        s->regs[REG(LFCLK_STAT)] = src | STAT_RUNNING;
        s->regs[REG(LFCLK_SRCCOPY)] = src;
        s->regs[REG(EVENTS_LFCLKSTARTED)] = 1;
        break;
    case TASKS_LFCLKSTOP:
        s->regs[REG(LFCLK_RUN)] = 0;
        s->regs[REG(LFCLK_STAT)] = 0;
        break;
    case TASKS_CAL:
        s->regs[REG(EVENTS_DONE)] = 1;
        break;
    case TASKS_XOTUNE:
        s->regs[REG(EVENTS_XOTUNED)] = 1;
        break;
    case TASKS_CONSTLAT:
        s->regs[REG(CONSTLATSTAT)] = 1;
        break;
    case TASKS_LOWPWR:
        s->regs[REG(CONSTLATSTAT)] = 0;
        break;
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
    case XO_STAT:
    case PLL_STAT:
    case LFCLK_STAT:
    case LFCLK_SRCCOPY:
    case CONSTLATSTAT:
        break;
    case RESETREAS:
        s->regs[REG(RESETREAS)] &= ~value;
        break;
    default:
        if (addr >= EVENTS_BASE) {
            s->regs[REG(addr)] = value;
        }
        break;
    }
    nrf54l15_clock_update(s);
}

static const MemoryRegionOps nrf54l15_clock_ops = {
    .read = nrf54l15_clock_read,
    .write = nrf54l15_clock_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static void nrf54l15_clock_reset(DeviceState *dev)
{
    NRF54L15ClockState *s = NRF54L15_CLOCK(dev);

    memset(s->regs, 0, sizeof(s->regs));
}

static void nrf54l15_clock_init(Object *obj)
{
    NRF54L15ClockState *s = NRF54L15_CLOCK(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &nrf54l15_clock_ops, s,
                          TYPE_NRF54L15_CLOCK, NRF54L15_CLOCK_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
}

static const VMStateDescription nrf54l15_clock_vmstate = {
    .name = TYPE_NRF54L15_CLOCK,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, NRF54L15ClockState,
                             NRF54L15_CLOCK_SIZE / 4),
        VMSTATE_END_OF_LIST()
    }
};

static void nrf54l15_clock_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, nrf54l15_clock_reset);
    dc->vmsd = &nrf54l15_clock_vmstate;
}

static const TypeInfo nrf54l15_clock_info = {
    .name = TYPE_NRF54L15_CLOCK,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(NRF54L15ClockState),
    .instance_init = nrf54l15_clock_init,
    .class_init = nrf54l15_clock_class_init,
};

static void nrf54l15_clock_register_types(void)
{
    type_register_static(&nrf54l15_clock_info);
}

type_init(nrf54l15_clock_register_types)
