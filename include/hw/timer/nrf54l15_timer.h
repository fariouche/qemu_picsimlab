/*
 * nRF54L15 TIMER
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_TIMER_NRF54L15_TIMER_H
#define HW_TIMER_NRF54L15_TIMER_H

#include "hw/core/sysbus.h"
#include "hw/misc/nrf54l15_dppi.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_NRF54L15_TIMER "nrf54l15-timer"
OBJECT_DECLARE_SIMPLE_TYPE(NRF54L15TimerState, NRF54L15_TIMER)

#define NRF54L15_TIMER_SIZE 0x1000
#define NRF54L15_TIMER_CC_NUM 8

struct NRF54L15TimerState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer timer;
    NRF54L15DPPICState *dppic;
    uint32_t freq;

    uint32_t regs[NRF54L15_TIMER_SIZE / 4];
    uint8_t fired;
    bool running;
    int64_t base_ns;
    uint64_t base_count;
    uint64_t sched_count;
    uint64_t sched_delta;
};

#endif
