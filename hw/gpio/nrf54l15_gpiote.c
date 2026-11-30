/*
 * nRF54L15 GPIOTE
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/gpio/nrf54l15_gpio.h"
#include "migration/vmstate.h"

#define REG(off) ((off) / 4)

#define TASKS_OUT        0x000
#define TASKS_SET        0x030
#define TASKS_CLR        0x060
#define SUBSCRIBE_BASE   0x080
#define EVENTS_BASE      0x100
#define EVENTS_IN        0x100
#define EVENTS_PORT_SEC  0x144
#define EVENTS_END       0x150
#define INTENSET0        0x304
#define INTENCLR0        0x308
#define INTENSET1        0x314
#define INTENCLR1        0x318
#define CONFIG           0x510

#define PUBLISH(event)   ((event) + 0x80)

#define CONFIG_MODE_EVENT   1
#define CONFIG_MODE_TASK    3
#define CONFIG_PSEL_SHIFT   4
#define CONFIG_PORT_SHIFT   9
#define CONFIG_POLARITY_SHIFT 16
#define CONFIG_OUTINIT      (1u << 20)
#define POLARITY_LOTOHI     1
#define POLARITY_HITOLO     2
#define POLARITY_TOGGLE     3

static uint32_t nrf54l15_gpiote_config(NRF54L15GPIOTEState *s, int n)
{
    return s->regs[REG(CONFIG) + n];
}

static int nrf54l15_gpiote_config_pin(uint32_t config)
{
    return (config >> CONFIG_PSEL_SHIFT) & 0x1f;
}

static uint32_t nrf54l15_gpiote_config_port(uint32_t config)
{
    return (config >> CONFIG_PORT_SHIFT) & 0xf;
}

static void nrf54l15_gpiote_update_irq(NRF54L15GPIOTEState *s)
{
    uint32_t pending = 0;

    for (int n = 0; n < (EVENTS_END - EVENTS_BASE) / 4; n++) {
        if (s->regs[REG(EVENTS_BASE) + n]) {
            pending |= 1u << n;
        }
    }
    qemu_set_irq(s->irq[0], (pending & s->inten[0]) != 0);
    qemu_set_irq(s->irq[1], (pending & s->inten[1]) != 0);
}

static void nrf54l15_gpiote_event(NRF54L15GPIOTEState *s, hwaddr event)
{
    s->regs[REG(event)] = 1;
    nrf54l15_dppic_publish(s->dppic, s->regs[REG(PUBLISH(event))]);
    nrf54l15_gpiote_update_irq(s);
}

void nrf54l15_gpiote_pin(NRF54L15GPIOTEState *s, int pin, bool level)
{
    for (int n = 0; n < NRF54L15_GPIOTE_CHANNELS; n++) {
        uint32_t config = nrf54l15_gpiote_config(s, n);
        uint32_t polarity = (config >> CONFIG_POLARITY_SHIFT) & 3;

        if ((config & 3) != CONFIG_MODE_EVENT ||
            nrf54l15_gpiote_config_pin(config) != pin ||
            nrf54l15_gpiote_config_port(config) != s->port) {
            continue;
        }
        if (polarity == POLARITY_TOGGLE ||
            (polarity == POLARITY_LOTOHI && level) ||
            (polarity == POLARITY_HITOLO && !level)) {
            nrf54l15_gpiote_event(s, EVENTS_IN + n * 4);
        }
    }
}

void nrf54l15_gpiote_port(NRF54L15GPIOTEState *s)
{
    nrf54l15_gpiote_event(s, EVENTS_PORT_SEC);
}

static void nrf54l15_gpiote_drive(NRF54L15GPIOTEState *s)
{
    uint32_t mask = 0, level = 0;

    if (!s->gpio) {
        return;
    }
    for (int n = 0; n < NRF54L15_GPIOTE_CHANNELS; n++) {
        uint32_t config = nrf54l15_gpiote_config(s, n);
        uint32_t bit = 1u << nrf54l15_gpiote_config_pin(config);

        if ((config & 3) == CONFIG_MODE_TASK &&
            nrf54l15_gpiote_config_port(config) == s->port) {
            mask |= bit;
            if (config & CONFIG_OUTINIT) {
                level |= bit;
            }
        }
    }
    s->gpio->task_mask = mask;
    s->gpio->task_level = level;
    nrf54l15_gpio_update(s->gpio);
}

static void nrf54l15_gpiote_task(void *opaque, hwaddr task)
{
    NRF54L15GPIOTEState *s = opaque;
    int n = (task % 0x30) / 4;
    uint32_t config;

    if (task >= SUBSCRIBE_BASE || n >= NRF54L15_GPIOTE_CHANNELS) {
        return;
    }
    config = nrf54l15_gpiote_config(s, n);
    if ((config & 3) != CONFIG_MODE_TASK) {
        return;
    }
    if (task < TASKS_SET) {
        config ^= CONFIG_OUTINIT;
    } else if (task < TASKS_CLR) {
        config |= CONFIG_OUTINIT;
    } else {
        config &= ~CONFIG_OUTINIT;
    }
    s->regs[REG(CONFIG) + n] = config;
    nrf54l15_gpiote_drive(s);
}

static void nrf54l15_gpiote_channel(void *opaque, int channel)
{
    NRF54L15GPIOTEState *s = opaque;

    nrf54l15_dppi_subscribed(s->regs, SUBSCRIBE_BASE, EVENTS_BASE, 0x80,
                             channel, nrf54l15_gpiote_task, s);
}

static uint64_t nrf54l15_gpiote_read(void *opaque, hwaddr addr, unsigned size)
{
    NRF54L15GPIOTEState *s = opaque;

    switch (addr) {
    case INTENSET0:
    case INTENCLR0:
        return s->inten[0];
    case INTENSET1:
    case INTENCLR1:
        return s->inten[1];
    }
    if (addr < SUBSCRIBE_BASE) {
        return 0;
    }
    return s->regs[REG(addr)];
}

static void nrf54l15_gpiote_write(void *opaque, hwaddr addr, uint64_t value,
                                  unsigned size)
{
    NRF54L15GPIOTEState *s = opaque;

    if (addr < SUBSCRIBE_BASE) {
        if (value & 1) {
            nrf54l15_gpiote_task(s, addr);
        }
        return;
    }
    switch (addr) {
    case INTENSET0:
        s->inten[0] |= value;
        break;
    case INTENCLR0:
        s->inten[0] &= ~value;
        break;
    case INTENSET1:
        s->inten[1] |= value;
        break;
    case INTENCLR1:
        s->inten[1] &= ~value;
        break;
    default:
        s->regs[REG(addr)] = value;
        if (addr >= CONFIG &&
            addr < CONFIG + NRF54L15_GPIOTE_CHANNELS * 4) {
            nrf54l15_gpiote_drive(s);
        }
        break;
    }
    nrf54l15_gpiote_update_irq(s);
}

static const MemoryRegionOps nrf54l15_gpiote_ops = {
    .read = nrf54l15_gpiote_read,
    .write = nrf54l15_gpiote_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static void nrf54l15_gpiote_reset(DeviceState *dev)
{
    NRF54L15GPIOTEState *s = NRF54L15_GPIOTE(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->inten[0] = 0;
    s->inten[1] = 0;
}

static void nrf54l15_gpiote_realize(DeviceState *dev, Error **errp)
{
    NRF54L15GPIOTEState *s = NRF54L15_GPIOTE(dev);

    if (s->dppic) {
        nrf54l15_dppic_add_peer(s->dppic, nrf54l15_gpiote_channel, s);
    }
}

static void nrf54l15_gpiote_init(Object *obj)
{
    NRF54L15GPIOTEState *s = NRF54L15_GPIOTE(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &nrf54l15_gpiote_ops, s,
                          TYPE_NRF54L15_GPIOTE, NRF54L15_GPIOTE_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq[0]);
    sysbus_init_irq(sbd, &s->irq[1]);
}

static const Property nrf54l15_gpiote_properties[] = {
    DEFINE_PROP_UINT32("port", NRF54L15GPIOTEState, port, 0),
    DEFINE_PROP_LINK("dppic", NRF54L15GPIOTEState, dppic, TYPE_NRF54L15_DPPIC,
                     NRF54L15DPPICState *),
    DEFINE_PROP_LINK("gpio", NRF54L15GPIOTEState, gpio, TYPE_NRF54L15_GPIO,
                     NRF54L15GPIOState *),
};

static const VMStateDescription nrf54l15_gpiote_vmstate = {
    .name = TYPE_NRF54L15_GPIOTE,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, NRF54L15GPIOTEState,
                             NRF54L15_GPIOTE_SIZE / 4),
        VMSTATE_UINT32_ARRAY(inten, NRF54L15GPIOTEState, 2),
        VMSTATE_END_OF_LIST()
    }
};

static void nrf54l15_gpiote_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = nrf54l15_gpiote_realize;
    device_class_set_legacy_reset(dc, nrf54l15_gpiote_reset);
    device_class_set_props(dc, nrf54l15_gpiote_properties);
    dc->vmsd = &nrf54l15_gpiote_vmstate;
}

static const TypeInfo nrf54l15_gpiote_info = {
    .name = TYPE_NRF54L15_GPIOTE,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(NRF54L15GPIOTEState),
    .instance_init = nrf54l15_gpiote_init,
    .class_init = nrf54l15_gpiote_class_init,
};

static void nrf54l15_gpiote_register_types(void)
{
    type_register_static(&nrf54l15_gpiote_info);
}

type_init(nrf54l15_gpiote_register_types)
