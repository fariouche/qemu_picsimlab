/*
 * nRF54L15 SAADC
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ADC_NRF54L15_SAADC_H
#define HW_ADC_NRF54L15_SAADC_H

#include "hw/core/sysbus.h"
#include "hw/misc/nrf54l15_dppi.h"
#include "qemu/timer.h"
#include "system/memory.h"
#include "qom/object.h"

#define TYPE_NRF54L15_SAADC "nrf54l15-saadc"
OBJECT_DECLARE_SIMPLE_TYPE(NRF54L15SAADCState, NRF54L15_SAADC)

#define NRF54L15_SAADC_SIZE     0x1000
#define NRF54L15_SAADC_CHANNELS 8
#define NRF54L15_SAADC_INPUTS   8

struct NRF54L15SAADCState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer timer;
    NRF54L15DPPICState *dppic;
    MemoryRegion *downstream;
    AddressSpace dma_as;

    uint32_t regs[NRF54L15_SAADC_SIZE / 4];
    bool started;
    bool busy;
    uint32_t ain[NRF54L15_SAADC_INPUTS];
    uint32_t conversions[NRF54L15_SAADC_INPUTS];
    uint32_t vdd;
};

#endif
