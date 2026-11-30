/*
 * nRF54L15 UARTE
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_CHAR_NRF54L15_UARTE_H
#define HW_CHAR_NRF54L15_UARTE_H

#include "hw/core/sysbus.h"
#include "chardev/char-fe.h"
#include "system/memory.h"
#include "qom/object.h"

#define TYPE_NRF54L15_UARTE "nrf54l15-uarte"
OBJECT_DECLARE_SIMPLE_TYPE(NRF54L15UARTEState, NRF54L15_UARTE)

#define NRF54L15_UARTE_SIZE 0x1000

struct NRF54L15UARTEState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    CharFrontend chr;
    MemoryRegion *downstream;
    AddressSpace dma_as;

    uint32_t regs[NRF54L15_UARTE_SIZE / 4];
    bool rx_started;
};

#endif
