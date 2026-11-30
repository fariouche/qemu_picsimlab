/*
 * nRF54L15 GPIO and GPIOTE
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_GPIO_NRF54L15_GPIO_H
#define HW_GPIO_NRF54L15_GPIO_H

#include "hw/core/sysbus.h"
#include "hw/misc/nrf54l15_dppi.h"
#include "qom/object.h"

#define TYPE_NRF54L15_GPIO "nrf54l15-gpio"
OBJECT_DECLARE_SIMPLE_TYPE(NRF54L15GPIOState, NRF54L15_GPIO)

#define TYPE_NRF54L15_GPIOTE "nrf54l15-gpiote"
OBJECT_DECLARE_SIMPLE_TYPE(NRF54L15GPIOTEState, NRF54L15_GPIOTE)

#define NRF54L15_GPIO_SIZE 0x300
#define NRF54L15_GPIO_PINS 32
#define NRF54L15_GPIOTE_SIZE 0x1000
#define NRF54L15_GPIOTE_CHANNELS 8

struct NRF54L15GPIOState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq output[NRF54L15_GPIO_PINS];
    NRF54L15GPIOTEState *gpiote;
    uint32_t port;

    uint32_t regs[NRF54L15_GPIO_SIZE / 4];
    uint32_t ext_level;
    uint32_t ext_driven;
    uint32_t task_mask;
    uint32_t task_level;
    uint32_t in;
    uint32_t driven;
    uint32_t out;
    bool detect;
};

struct NRF54L15GPIOTEState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq[2];
    NRF54L15DPPICState *dppic;
    NRF54L15GPIOState *gpio;
    uint32_t port;

    uint32_t regs[NRF54L15_GPIOTE_SIZE / 4];
    uint32_t inten[2];
};

void nrf54l15_gpio_update(NRF54L15GPIOState *s);
void nrf54l15_gpiote_pin(NRF54L15GPIOTEState *s, int pin, bool level);
void nrf54l15_gpiote_port(NRF54L15GPIOTEState *s);

#endif
