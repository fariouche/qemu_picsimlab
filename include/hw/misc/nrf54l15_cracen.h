/*
 * nRF54L15 CRACEN
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_NRF54L15_CRACEN_H
#define HW_MISC_NRF54L15_CRACEN_H

#include "hw/core/sysbus.h"
#include "system/memory.h"
#include "qom/object.h"

#define TYPE_NRF54L15_CRACEN "nrf54l15-cracen"
OBJECT_DECLARE_SIMPLE_TYPE(NRF54L15CracenState, NRF54L15_CRACEN)

#define NRF54L15_CRACEN_SIZE 0x1000
#define NRF54L15_CRACENCORE_SIZE 0x4000
#define NRF54L15_CRACEN_AES_REGS 0x80

struct NRF54L15CracenState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    MemoryRegion core;
    qemu_irq irq;
    MemoryRegion *downstream;
    AddressSpace dma_as;

    uint32_t regs[NRF54L15_CRACEN_SIZE / 4];
    uint32_t core_regs[NRF54L15_CRACENCORE_SIZE / 4];
    uint8_t aes[NRF54L15_CRACEN_AES_REGS];
    uint32_t aes_key_len;
};

#endif
