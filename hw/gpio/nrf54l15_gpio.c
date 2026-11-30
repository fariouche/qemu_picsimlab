/*
 * nRF54L15 GPIO
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/gpio/nrf54l15_gpio.h"
#include "migration/vmstate.h"
#include "trace.h"

#define REG(off) ((off) / 4)

#define OUT        0x000
#define OUTSET     0x004
#define OUTCLR     0x008
#define IN         0x00c
#define DIR        0x010
#define DIRSET     0x014
#define DIRCLR     0x018
#define LATCH      0x020
#define DETECTMODE 0x024
#define PIN_CNF    0x080
#define PIN_CNF_END (PIN_CNF + NRF54L15_GPIO_PINS * 4)

#define CNF_DIR          (1u << 0)
#define CNF_DISCONNECT   (1u << 1)
#define CNF_PULL_SHIFT   2
#define CNF_PULL_UP      3
#define CNF_SENSE_SHIFT  16
#define CNF_SENSE_HIGH   2
#define CNF_SENSE_LOW    3

static uint32_t nrf54l15_gpio_cnf(NRF54L15GPIOState *s, int pin)
{
    return s->regs[REG(PIN_CNF) + pin];
}

static uint32_t nrf54l15_gpio_out_level(NRF54L15GPIOState *s)
{
    return (s->regs[REG(OUT)] & ~s->task_mask) |
           (s->task_level & s->task_mask);
}

void nrf54l15_gpio_update(NRF54L15GPIOState *s)
{
    uint32_t dir = s->regs[REG(DIR)] | s->task_mask;
    uint32_t out = nrf54l15_gpio_out_level(s);
    uint32_t in = 0, latch = 0, changed;
    bool sensed = false, detect;

    for (int pin = 0; pin < NRF54L15_GPIO_PINS; pin++) {
        uint32_t cnf = nrf54l15_gpio_cnf(s, pin);
        uint32_t bit = 1u << pin;
        uint32_t sense = (cnf >> CNF_SENSE_SHIFT) & 3;
        bool level;

        if (dir & bit) {
            level = out & bit;
        } else if (s->ext_driven & bit) {
            level = s->ext_level & bit;
        } else {
            level = ((cnf >> CNF_PULL_SHIFT) & 3) == CNF_PULL_UP;
        }
        if (!(dir & bit) && (cnf & CNF_DISCONNECT)) {
            level = false;
        }
        if (level) {
            in |= bit;
        }
        if ((sense == CNF_SENSE_HIGH && level) ||
            (sense == CNF_SENSE_LOW && !level)) {
            latch |= bit;
            sensed = true;
        }
    }

    changed = (dir ^ s->driven) | ((out ^ s->out) & dir);
    for (int pin = 0; pin < NRF54L15_GPIO_PINS; pin++) {
        if (changed & (1u << pin)) {
            trace_nrf54l15_gpio_out(s->port, pin, !!(dir & (1u << pin)),
                                    !!(out & (1u << pin)));
            qemu_set_irq(s->output[pin], (dir & (1u << pin)) ?
                         !!(out & (1u << pin)) : -1);
        }
    }
    s->driven = dir;
    s->out = out;

    changed = in ^ s->in;
    s->in = in;
    s->regs[REG(LATCH)] |= latch;
    detect = (s->regs[REG(DETECTMODE)] & 1) ? s->regs[REG(LATCH)] != 0
                                             : sensed;
    if (s->gpiote) {
        for (int pin = 0; pin < NRF54L15_GPIO_PINS; pin++) {
            if (changed & (1u << pin)) {
                nrf54l15_gpiote_pin(s->gpiote, pin, in & (1u << pin));
            }
        }
        if (detect && !s->detect) {
            nrf54l15_gpiote_port(s->gpiote);
        }
    }
    s->detect = detect;
}

static void nrf54l15_gpio_set(void *opaque, int pin, int level)
{
    NRF54L15GPIOState *s = opaque;
    uint32_t bit = 1u << pin;

    if (level < 0) {
        s->ext_driven &= ~bit;
    } else {
        s->ext_driven |= bit;
        s->ext_level = level ? s->ext_level | bit : s->ext_level & ~bit;
    }
    nrf54l15_gpio_update(s);
}

static uint64_t nrf54l15_gpio_read(void *opaque, hwaddr addr, unsigned size)
{
    NRF54L15GPIOState *s = opaque;

    switch (addr) {
    case OUTSET:
    case OUTCLR:
        return s->regs[REG(OUT)];
    case IN:
        return s->in;
    case DIRSET:
    case DIRCLR:
        return s->regs[REG(DIR)];
    }
    if (addr >= PIN_CNF && addr < PIN_CNF_END) {
        int pin = (addr - PIN_CNF) / 4;

        return (nrf54l15_gpio_cnf(s, pin) & ~CNF_DIR) |
               ((s->regs[REG(DIR)] >> pin) & 1);
    }
    return s->regs[REG(addr)];
}

static void nrf54l15_gpio_write(void *opaque, hwaddr addr, uint64_t value,
                                unsigned size)
{
    NRF54L15GPIOState *s = opaque;

    switch (addr) {
    case OUTSET:
        s->regs[REG(OUT)] |= value;
        break;
    case OUTCLR:
        s->regs[REG(OUT)] &= ~value;
        break;
    case IN:
        break;
    case DIRSET:
        s->regs[REG(DIR)] |= value;
        break;
    case DIRCLR:
        s->regs[REG(DIR)] &= ~value;
        break;
    case LATCH:
        s->regs[REG(LATCH)] &= ~value;
        break;
    default:
        if (addr >= PIN_CNF && addr < PIN_CNF_END) {
            int pin = (addr - PIN_CNF) / 4;

            s->regs[REG(DIR)] = (s->regs[REG(DIR)] & ~(1u << pin)) |
                                ((value & CNF_DIR) << pin);
        }
        s->regs[REG(addr)] = value;
        break;
    }
    nrf54l15_gpio_update(s);
}

static const MemoryRegionOps nrf54l15_gpio_ops = {
    .read = nrf54l15_gpio_read,
    .write = nrf54l15_gpio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static void nrf54l15_gpio_reset(DeviceState *dev)
{
    NRF54L15GPIOState *s = NRF54L15_GPIO(dev);

    memset(s->regs, 0, sizeof(s->regs));
    for (int pin = 0; pin < NRF54L15_GPIO_PINS; pin++) {
        s->regs[REG(PIN_CNF) + pin] = CNF_DISCONNECT;
    }
    s->task_mask = 0;
    s->task_level = 0;
    s->in = 0;
    s->driven = 0;
    s->out = 0;
    s->detect = false;
}

static void nrf54l15_gpio_init(Object *obj)
{
    NRF54L15GPIOState *s = NRF54L15_GPIO(obj);
    DeviceState *dev = DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &nrf54l15_gpio_ops, s,
                          TYPE_NRF54L15_GPIO, NRF54L15_GPIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    qdev_init_gpio_in(dev, nrf54l15_gpio_set, NRF54L15_GPIO_PINS);
    qdev_init_gpio_out(dev, s->output, NRF54L15_GPIO_PINS);
}

static const Property nrf54l15_gpio_properties[] = {
    DEFINE_PROP_UINT32("port", NRF54L15GPIOState, port, 0),
    DEFINE_PROP_LINK("gpiote", NRF54L15GPIOState, gpiote,
                     TYPE_NRF54L15_GPIOTE, NRF54L15GPIOTEState *),
};

static const VMStateDescription nrf54l15_gpio_vmstate = {
    .name = TYPE_NRF54L15_GPIO,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, NRF54L15GPIOState, NRF54L15_GPIO_SIZE / 4),
        VMSTATE_UINT32(ext_level, NRF54L15GPIOState),
        VMSTATE_UINT32(ext_driven, NRF54L15GPIOState),
        VMSTATE_UINT32(task_mask, NRF54L15GPIOState),
        VMSTATE_UINT32(task_level, NRF54L15GPIOState),
        VMSTATE_UINT32(in, NRF54L15GPIOState),
        VMSTATE_UINT32(driven, NRF54L15GPIOState),
        VMSTATE_UINT32(out, NRF54L15GPIOState),
        VMSTATE_BOOL(detect, NRF54L15GPIOState),
        VMSTATE_END_OF_LIST()
    }
};

static void nrf54l15_gpio_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, nrf54l15_gpio_reset);
    device_class_set_props(dc, nrf54l15_gpio_properties);
    dc->vmsd = &nrf54l15_gpio_vmstate;
}

static const TypeInfo nrf54l15_gpio_info = {
    .name = TYPE_NRF54L15_GPIO,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(NRF54L15GPIOState),
    .instance_init = nrf54l15_gpio_init,
    .class_init = nrf54l15_gpio_class_init,
};

static void nrf54l15_gpio_register_types(void)
{
    type_register_static(&nrf54l15_gpio_info);
}

type_init(nrf54l15_gpio_register_types)
