/*
 * nRF54L15 GRTC
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_TIMER_NRF54L15_GRTC_H
#define HW_TIMER_NRF54L15_GRTC_H

#include "hw/core/sysbus.h"
#include "hw/misc/nrf54l15_dppi.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_NRF54L15_GRTC "nrf54l15-grtc"
OBJECT_DECLARE_SIMPLE_TYPE(NRF54L15GRTCState, NRF54L15_GRTC)

#define NRF54L15_GRTC_SIZE 0x1000
#define NRF54L15_GRTC_CC_NUM 12
#define NRF54L15_GRTC_IRQ_NUM 4
#define NRF54L15_GRTC_SYSCOUNTER_NUM 4

struct NRF54L15GRTCState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq[NRF54L15_GRTC_IRQ_NUM];
    QEMUTimer timer;
    NRF54L15DPPICState *dppic;

    uint32_t regs[NRF54L15_GRTC_SIZE / 4];
    uint64_t cc[NRF54L15_GRTC_CC_NUM];
    uint32_t high[NRF54L15_GRTC_SYSCOUNTER_NUM];
    bool started;
    int64_t base_ns;
    uint64_t base_count;
};

#endif
