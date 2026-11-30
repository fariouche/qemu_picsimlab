/*
 * nRF54L15 SoC
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_NRF54L15_SOC_H
#define HW_ARM_NRF54L15_SOC_H

#include "qemu/units.h"
#include "hw/core/sysbus.h"
#include "hw/adc/nrf54l15_saadc.h"
#include "hw/arm/armv7m.h"
#include "hw/gpio/nrf54l15_gpio.h"
#include "hw/misc/nrf54l15_clock.h"
#include "hw/misc/nrf54l15_cracen.h"
#include "hw/misc/nrf54l15_dppi.h"
#include "hw/misc/nrf54l15_pwm.h"
#include "hw/misc/nrf54l15_radio.h"
#include "hw/misc/nrf54l15_serial.h"
#include "hw/timer/nrf54l15_grtc.h"
#include "hw/timer/nrf54l15_timer.h"
#include "hw/core/clock.h"
#include "qom/object.h"

#define TYPE_NRF54L15_SOC "nrf54l15-soc"
OBJECT_DECLARE_SIMPLE_TYPE(NRF54L15State, NRF54L15_SOC)

#define NRF54L15_RRAM_BASE    0x00000000
#define NRF54L15_RRAM_SIZE    (1524 * KiB)
#define NRF54L15_FICR_BASE    0x00ffc000
#define NRF54L15_UICR_BASE    0x00ffd000
#define NRF54L15_SICR_BASE    0x00ffe000
#define NRF54L15_INFO_SIZE    0x1000
#define NRF54L15_SRAM_BASE    0x20000000
#define NRF54L15_SRAM_SIZE    (256 * KiB)
#define NRF54L15_PERIPH_BASE  0x40000000
#define NRF54L15_PERIPH_SIZE  0x20000000
#define NRF54L15_CRACEN_BASE  0x50048000
#define NRF54L15_GRTC_BASE    0x500e2000
#define NRF54L15_CLOCK_BASE   0x5010e000
#define NRF54L15_CRACENCORE_BASE 0x51800000

#define NRF54L15_NUM_IRQ      271
#define NRF54L15_CRACEN_IRQ   72
#define NRF54L15_GRTC_IRQ     226
#define NRF54L15_CLOCK_IRQ    261

#define NRF54L15_CPU_HZ       128000000

#define NRF54L15_NUM_DPPIC    4
#define NRF54L15_NUM_PPIB     8
#define NRF54L15_NUM_TIMER    7
#define NRF54L15_NUM_GPIO     3
#define NRF54L15_NUM_GPIOTE   2
#define NRF54L15_NUM_SERIAL   5
#define NRF54L15_NUM_PWM      3
#define NRF54L15_SAADC_BASE   0x500d5000
#define NRF54L15_SAADC_IRQ    213
#define NRF54L15_RADIO_BASE   0x5008a000
#define NRF54L15_RADIO_IRQ    138

struct NRF54L15State {
    SysBusDevice parent_obj;

    ARMv7MState armv7m;
    NRF54L15ClockState clock;
    NRF54L15CracenState cracen;
    NRF54L15GRTCState grtc;
    NRF54L15SerialState serial[NRF54L15_NUM_SERIAL];
    NRF54L15SAADCState saadc;
    NRF54L15PWMState pwm[NRF54L15_NUM_PWM];
    NRF54L15DPPICState dppic[NRF54L15_NUM_DPPIC];
    NRF54L15PPIBState ppib[NRF54L15_NUM_PPIB];
    NRF54L15TimerState timer[NRF54L15_NUM_TIMER];
    NRF54L15RadioState radio;
    NRF54L15GPIOState gpio[NRF54L15_NUM_GPIO];
    NRF54L15GPIOTEState gpiote[NRF54L15_NUM_GPIOTE];

    MemoryRegion container;
    MemoryRegion rram;
    MemoryRegion sram;
    MemoryRegion ficr;
    MemoryRegion uicr;
    MemoryRegion sicr;
    MemoryRegion *board_memory;

    Clock *sysclk;
    Clock *refclk;
};

#endif
