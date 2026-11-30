/*
 * nRF54L15 PWM
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_NRF54L15_PWM_H
#define HW_MISC_NRF54L15_PWM_H

#include "hw/core/sysbus.h"
#include "hw/misc/nrf54l15_dppi.h"
#include "qemu/timer.h"
#include "system/memory.h"
#include "qom/object.h"

#define TYPE_NRF54L15_PWM "nrf54l15-pwm"
OBJECT_DECLARE_SIMPLE_TYPE(NRF54L15PWMState, NRF54L15_PWM)

#define NRF54L15_PWM_SIZE     0x1000
#define NRF54L15_PWM_CHANNELS 4

struct NRF54L15PWMState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer timer;
    qemu_irq duty[NRF54L15_PWM_CHANNELS];
    NRF54L15DPPICState *dppic;
    MemoryRegion *downstream;
    AddressSpace dma_as;

    uint32_t regs[NRF54L15_PWM_SIZE / 4];
    bool running;
    uint32_t seq;
    uint32_t loops;
    uint32_t top;
    uint16_t compare[NRF54L15_PWM_CHANNELS];
};

uint64_t nrf54l15_pwm_period_ns(NRF54L15PWMState *s);
int nrf54l15_pwm_pin(NRF54L15PWMState *s, int channel);

#endif
