/*
 * nRF54L15 RADIO
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_NRF54L15_RADIO_H
#define HW_MISC_NRF54L15_RADIO_H

#include "hw/core/sysbus.h"
#include "hw/misc/nrf54l15_dppi.h"
#include "system/memory.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_NRF54L15_RADIO "nrf54l15-radio"
OBJECT_DECLARE_SIMPLE_TYPE(NRF54L15RadioState, NRF54L15_RADIO)

#define NRF54L15_RADIO_SIZE 0x2000

struct NRF54L15RadioState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq[2];
    QEMUTimer timer;
    NRF54L15DPPICState *dppic;
    MemoryRegion *downstream;
    AddressSpace dma_as;

    uint32_t regs[NRF54L15_RADIO_SIZE / 4];
    uint32_t inten[2];
    uint32_t stage;
    int64_t packet_start_ns;
    uint32_t header_us;
    uint32_t payload_us;
    uint32_t crc_us;

    void (*sent)(void *opaque, uint32_t mhz, const uint8_t *pdu,
                 uint32_t length);
    void *sent_opaque;
};

#endif
