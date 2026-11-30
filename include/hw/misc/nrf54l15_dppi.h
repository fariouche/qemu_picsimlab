/*
 * nRF54L15 DPPIC and PPIB
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_NRF54L15_DPPI_H
#define HW_MISC_NRF54L15_DPPI_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_NRF54L15_DPPIC "nrf54l15-dppic"
OBJECT_DECLARE_SIMPLE_TYPE(NRF54L15DPPICState, NRF54L15_DPPIC)

#define TYPE_NRF54L15_PPIB "nrf54l15-ppib"
OBJECT_DECLARE_SIMPLE_TYPE(NRF54L15PPIBState, NRF54L15_PPIB)

#define NRF54L15_DPPI_SIZE 0x1000
#define NRF54L15_DPPI_PEERS 32
#define NRF54L15_DPPI_DEPTH 16
#define NRF54L15_DPPI_EN (1u << 31)
#define NRF54L15_DPPI_CHIDX 0xff

typedef void (*NRF54L15DPPIHandler)(void *opaque, int channel);

typedef struct NRF54L15DPPIPeer {
    NRF54L15DPPIHandler handler;
    void *opaque;
} NRF54L15DPPIPeer;

struct NRF54L15DPPICState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    uint32_t regs[NRF54L15_DPPI_SIZE / 4];
    NRF54L15DPPIPeer peers[NRF54L15_DPPI_PEERS];
    int npeers;
    int depth;
};

struct NRF54L15PPIBState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    uint32_t regs[NRF54L15_DPPI_SIZE / 4];
    NRF54L15DPPICState *dppic;
    NRF54L15PPIBState *partner;
};

void nrf54l15_dppic_add_peer(NRF54L15DPPICState *s, NRF54L15DPPIHandler fn,
                             void *opaque);
void nrf54l15_dppic_publish(NRF54L15DPPICState *s, uint32_t publish);
void nrf54l15_dppi_subscribed(const uint32_t *regs, hwaddr from, hwaddr to,
                              hwaddr stride, int channel,
                              void (*task)(void *opaque, hwaddr task),
                              void *opaque);

#endif
