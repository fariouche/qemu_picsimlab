/*
 * nRF54L15 serial box: UARTE, TWIM and SPIM
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_NRF54L15_SERIAL_H
#define HW_MISC_NRF54L15_SERIAL_H

#include "hw/core/sysbus.h"
#include "hw/misc/nrf54l15_dppi.h"
#include "chardev/char-fe.h"
#include "system/memory.h"
#include "qom/object.h"

#define TYPE_NRF54L15_SERIAL "nrf54l15-serial"
OBJECT_DECLARE_SIMPLE_TYPE(NRF54L15SerialState, NRF54L15_SERIAL)

#define NRF54L15_SERIAL_SIZE 0x1000

struct NRF54L15SerialState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    CharFrontend chr;
    I2CBus *i2c;
    SSIBus *spi;
    NRF54L15DPPICState *dppic;
    MemoryRegion *downstream;
    AddressSpace dma_as;
    bool has_twim;

    uint32_t regs[NRF54L15_SERIAL_SIZE / 4];
    bool rx_started;
    bool i2c_busy;
};

#endif
