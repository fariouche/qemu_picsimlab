/*
 * nRF54L15 CLOCK, POWER and RESET
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_NRF54L15_CLOCK_H
#define HW_MISC_NRF54L15_CLOCK_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_NRF54L15_CLOCK "nrf54l15-clock"
OBJECT_DECLARE_SIMPLE_TYPE(NRF54L15ClockState, NRF54L15_CLOCK)

#define NRF54L15_CLOCK_SIZE 0x1000

struct NRF54L15ClockState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;

    uint32_t regs[NRF54L15_CLOCK_SIZE / 4];
};

#endif
