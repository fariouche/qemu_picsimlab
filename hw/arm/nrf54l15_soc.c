/*
 * nRF54L15 SoC
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/module.h"
#include "hw/arm/nrf54l15_soc.h"
#include "hw/core/qdev-clock.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/unimp.h"
#include "target/arm/tcg/idau.h"

enum {
    DOMAIN_MCU,
    DOMAIN_RADIO,
    DOMAIN_PERI,
    DOMAIN_LP,
};

static const hwaddr nrf54l15_dppic_base[NRF54L15_NUM_DPPIC] = {
    0x50042000, 0x50082000, 0x500c2000, 0x50102000,
};

static const struct {
    hwaddr base;
    int domain;
    int partner;
} nrf54l15_ppib[NRF54L15_NUM_PPIB] = {
    { 0x50043000, DOMAIN_MCU, 2 },
    { 0x50044000, DOMAIN_MCU, 4 },
    { 0x50083000, DOMAIN_RADIO, 0 },
    { 0x50084000, DOMAIN_RADIO, 5 },
    { 0x500c3000, DOMAIN_PERI, 1 },
    { 0x500c4000, DOMAIN_PERI, 3 },
    { 0x500c5000, DOMAIN_PERI, 7 },
    { 0x50103000, DOMAIN_LP, 6 },
};

static const struct {
    hwaddr base;
    int irq;
    uint32_t freq;
    int domain;
} nrf54l15_timer[NRF54L15_NUM_TIMER] = {
    { 0x50055000, 85, 128000000, DOMAIN_MCU },
    { 0x50085000, 133, 32000000, DOMAIN_RADIO },
    { 0x500ca000, 202, 16000000, DOMAIN_PERI },
    { 0x500cb000, 203, 16000000, DOMAIN_PERI },
    { 0x500cc000, 204, 16000000, DOMAIN_PERI },
    { 0x500cd000, 205, 16000000, DOMAIN_PERI },
    { 0x500ce000, 206, 16000000, DOMAIN_PERI },
};

static const hwaddr nrf54l15_gpio_base[NRF54L15_NUM_GPIO] = {
    0x5010a000, 0x500d8200, 0x50050400,
};

static const struct {
    hwaddr base;
    int irq;
    int domain;
    int port;
} nrf54l15_gpiote[NRF54L15_NUM_GPIOTE] = {
    { 0x500da000, 218, DOMAIN_PERI, 1 },
    { 0x5010c000, 268, DOMAIN_LP, 0 },
};

static const struct {
    const char *name;
    hwaddr base;
    int irq;
    int domain;
    bool twim;
} nrf54l15_serial[NRF54L15_NUM_SERIAL] = {
    { "serial00", 0x5004a000, 74, DOMAIN_MCU, false },
    { "serial20", 0x500c6000, 198, DOMAIN_PERI, true },
    { "serial21", 0x500c7000, 199, DOMAIN_PERI, true },
    { "serial22", 0x500c8000, 200, DOMAIN_PERI, true },
    { "serial30", 0x50104000, 260, DOMAIN_LP, true },
};

static const struct {
    hwaddr base;
    int irq;
} nrf54l15_pwm[NRF54L15_NUM_PWM] = {
    { 0x500d2000, 210 },
    { 0x500d3000, 211 },
    { 0x500d4000, 212 },
};

static bool nrf54l15_map(NRF54L15State *s, SysBusDevice *sbd, hwaddr base,
                         Error **errp)
{
    if (!sysbus_realize(sbd, errp)) {
        return false;
    }
    memory_region_add_subregion(&s->container, base,
                                sysbus_mmio_get_region(sbd, 0));
    return true;
}

static void nrf54l15_idau_check(IDAUInterface *ii, uint32_t address,
                                int *iregion, bool *exempt, bool *ns,
                                bool *nsc)
{
    int region = extract32(address, 28, 4);

    *ns = region == 4;
    *nsc = false;
    *exempt = (address & 0xeff00000) == 0xe0000000;
    *iregion = region;
}

static bool nrf54l15_init_info(NRF54L15State *s, MemoryRegion *mr,
                               const char *name, hwaddr base, Error **errp)
{
    if (!memory_region_init_ram(mr, OBJECT(s), name, NRF54L15_INFO_SIZE,
                                errp)) {
        return false;
    }
    memset(memory_region_get_ram_ptr(mr), 0xff, NRF54L15_INFO_SIZE);
    memory_region_add_subregion(&s->container, base, mr);
    return true;
}

static void nrf54l15_soc_realize(DeviceState *dev_soc, Error **errp)
{
    NRF54L15State *s = NRF54L15_SOC(dev_soc);
    DeviceState *armv7m = DEVICE(&s->armv7m);
    SysBusDevice *sbd;

    if (!s->board_memory) {
        error_setg(errp, "memory property was not set");
        return;
    }

    clock_set_hz(s->sysclk, NRF54L15_CPU_HZ);
    qdev_connect_clock_in(armv7m, "cpuclk", s->sysclk);
    clock_set_hz(s->refclk, 1000000);
    qdev_connect_clock_in(armv7m, "refclk", s->refclk);

    object_property_set_link(OBJECT(&s->armv7m), "memory",
                             OBJECT(&s->container), &error_abort);
    object_property_set_link(OBJECT(&s->armv7m), "idau", OBJECT(s),
                             &error_abort);
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->armv7m), errp)) {
        return;
    }

    memory_region_add_subregion_overlap(&s->container, 0, s->board_memory, -1);

    if (!memory_region_init_ram(&s->rram, OBJECT(s), "nrf54l15.rram",
                                NRF54L15_RRAM_SIZE, errp)) {
        return;
    }
    memory_region_add_subregion(&s->container, NRF54L15_RRAM_BASE, &s->rram);

    if (!memory_region_init_ram(&s->sram, OBJECT(s), "nrf54l15.sram",
                                NRF54L15_SRAM_SIZE, errp)) {
        return;
    }
    memory_region_add_subregion(&s->container, NRF54L15_SRAM_BASE, &s->sram);

    if (!nrf54l15_init_info(s, &s->ficr, "nrf54l15.ficr", NRF54L15_FICR_BASE,
                            errp) ||
        !nrf54l15_init_info(s, &s->uicr, "nrf54l15.uicr", NRF54L15_UICR_BASE,
                            errp) ||
        !nrf54l15_init_info(s, &s->sicr, "nrf54l15.sicr", NRF54L15_SICR_BASE,
                            errp)) {
        return;
    }

    for (int i = 0; i < NRF54L15_NUM_DPPIC; i++) {
        if (!nrf54l15_map(s, SYS_BUS_DEVICE(&s->dppic[i]),
                          nrf54l15_dppic_base[i], errp)) {
            return;
        }
    }
    for (int i = 0; i < NRF54L15_NUM_PPIB; i++) {
        object_property_set_link(OBJECT(&s->ppib[i]), "dppic",
                                 OBJECT(&s->dppic[nrf54l15_ppib[i].domain]),
                                 &error_abort);
        object_property_set_link(OBJECT(&s->ppib[i]), "partner",
                                 OBJECT(&s->ppib[nrf54l15_ppib[i].partner]),
                                 &error_abort);
        if (!nrf54l15_map(s, SYS_BUS_DEVICE(&s->ppib[i]),
                          nrf54l15_ppib[i].base, errp)) {
            return;
        }
    }
    for (int i = 0; i < NRF54L15_NUM_TIMER; i++) {
        qdev_prop_set_uint32(DEVICE(&s->timer[i]), "freq",
                             nrf54l15_timer[i].freq);
        object_property_set_link(OBJECT(&s->timer[i]), "dppic",
                                 OBJECT(&s->dppic[nrf54l15_timer[i].domain]),
                                 &error_abort);
        sbd = SYS_BUS_DEVICE(&s->timer[i]);
        if (!nrf54l15_map(s, sbd, nrf54l15_timer[i].base, errp)) {
            return;
        }
        sysbus_connect_irq(sbd, 0,
                           qdev_get_gpio_in(armv7m, nrf54l15_timer[i].irq));
    }

    for (int i = 0; i < NRF54L15_NUM_GPIOTE; i++) {
        NRF54L15GPIOState *gpio = &s->gpio[nrf54l15_gpiote[i].port];

        qdev_prop_set_uint32(DEVICE(&s->gpiote[i]), "port",
                             nrf54l15_gpiote[i].port);
        object_property_set_link(OBJECT(&s->gpiote[i]), "dppic",
                                 OBJECT(&s->dppic[nrf54l15_gpiote[i].domain]),
                                 &error_abort);
        object_property_set_link(OBJECT(&s->gpiote[i]), "gpio", OBJECT(gpio),
                                 &error_abort);
        object_property_set_link(OBJECT(gpio), "gpiote",
                                 OBJECT(&s->gpiote[i]), &error_abort);
        sbd = SYS_BUS_DEVICE(&s->gpiote[i]);
        if (!nrf54l15_map(s, sbd, nrf54l15_gpiote[i].base, errp)) {
            return;
        }
        sysbus_connect_irq(sbd, 0,
                           qdev_get_gpio_in(armv7m, nrf54l15_gpiote[i].irq));
        sysbus_connect_irq(sbd, 1, qdev_get_gpio_in(armv7m,
                                                    nrf54l15_gpiote[i].irq + 1));
    }
    for (int i = 0; i < NRF54L15_NUM_GPIO; i++) {
        qdev_prop_set_uint32(DEVICE(&s->gpio[i]), "port", i);
        if (!nrf54l15_map(s, SYS_BUS_DEVICE(&s->gpio[i]),
                          nrf54l15_gpio_base[i], errp)) {
            return;
        }
    }

    object_property_set_link(OBJECT(&s->radio), "dppic",
                             OBJECT(&s->dppic[DOMAIN_RADIO]), &error_abort);
    object_property_set_link(OBJECT(&s->radio), "downstream",
                             OBJECT(&s->container), &error_abort);
    sbd = SYS_BUS_DEVICE(&s->radio);
    if (!nrf54l15_map(s, sbd, NRF54L15_RADIO_BASE, errp)) {
        return;
    }
    sysbus_connect_irq(sbd, 0, qdev_get_gpio_in(armv7m, NRF54L15_RADIO_IRQ));
    sysbus_connect_irq(sbd, 1,
                       qdev_get_gpio_in(armv7m, NRF54L15_RADIO_IRQ + 1));

    sbd = SYS_BUS_DEVICE(&s->clock);
    if (!sysbus_realize(sbd, errp)) {
        return;
    }
    memory_region_add_subregion(&s->container, NRF54L15_CLOCK_BASE,
                                sysbus_mmio_get_region(sbd, 0));
    sysbus_connect_irq(sbd, 0, qdev_get_gpio_in(armv7m, NRF54L15_CLOCK_IRQ));

    object_property_set_link(OBJECT(&s->grtc), "dppic",
                             OBJECT(&s->dppic[DOMAIN_PERI]), &error_abort);
    sbd = SYS_BUS_DEVICE(&s->grtc);
    if (!sysbus_realize(sbd, errp)) {
        return;
    }
    memory_region_add_subregion(&s->container, NRF54L15_GRTC_BASE,
                                sysbus_mmio_get_region(sbd, 0));
    for (int g = 0; g < NRF54L15_GRTC_IRQ_NUM; g++) {
        sysbus_connect_irq(sbd, g,
                           qdev_get_gpio_in(armv7m, NRF54L15_GRTC_IRQ + g));
    }

    object_property_set_link(OBJECT(&s->cracen), "downstream",
                             OBJECT(&s->container), &error_abort);
    sbd = SYS_BUS_DEVICE(&s->cracen);
    if (!sysbus_realize(sbd, errp)) {
        return;
    }
    memory_region_add_subregion(&s->container, NRF54L15_CRACEN_BASE,
                                sysbus_mmio_get_region(sbd, 0));
    memory_region_add_subregion(&s->container, NRF54L15_CRACENCORE_BASE,
                                sysbus_mmio_get_region(sbd, 1));
    sysbus_connect_irq(sbd, 0, qdev_get_gpio_in(armv7m, NRF54L15_CRACEN_IRQ));

    for (int i = 0; i < NRF54L15_NUM_SERIAL; i++) {
        qdev_prop_set_bit(DEVICE(&s->serial[i]), "twim",
                          nrf54l15_serial[i].twim);
        object_property_set_link(OBJECT(&s->serial[i]), "dppic",
                                 OBJECT(&s->dppic[nrf54l15_serial[i].domain]),
                                 &error_abort);
        object_property_set_link(OBJECT(&s->serial[i]), "downstream",
                                 OBJECT(&s->container), &error_abort);
        sbd = SYS_BUS_DEVICE(&s->serial[i]);
        if (!nrf54l15_map(s, sbd, nrf54l15_serial[i].base, errp)) {
            return;
        }
        sysbus_connect_irq(sbd, 0,
                           qdev_get_gpio_in(armv7m, nrf54l15_serial[i].irq));
    }

    object_property_set_link(OBJECT(&s->saadc), "dppic",
                             OBJECT(&s->dppic[DOMAIN_PERI]), &error_abort);
    object_property_set_link(OBJECT(&s->saadc), "downstream",
                             OBJECT(&s->container), &error_abort);
    sbd = SYS_BUS_DEVICE(&s->saadc);
    if (!nrf54l15_map(s, sbd, NRF54L15_SAADC_BASE, errp)) {
        return;
    }
    sysbus_connect_irq(sbd, 0, qdev_get_gpio_in(armv7m, NRF54L15_SAADC_IRQ));

    for (int i = 0; i < NRF54L15_NUM_PWM; i++) {
        object_property_set_link(OBJECT(&s->pwm[i]), "dppic",
                                 OBJECT(&s->dppic[DOMAIN_PERI]), &error_abort);
        object_property_set_link(OBJECT(&s->pwm[i]), "downstream",
                                 OBJECT(&s->container), &error_abort);
        sbd = SYS_BUS_DEVICE(&s->pwm[i]);
        if (!nrf54l15_map(s, sbd, nrf54l15_pwm[i].base, errp)) {
            return;
        }
        sysbus_connect_irq(sbd, 0,
                           qdev_get_gpio_in(armv7m, nrf54l15_pwm[i].irq));
    }

    create_unimplemented_device("nrf54l15.peripherals", NRF54L15_PERIPH_BASE,
                                NRF54L15_PERIPH_SIZE);
}

static void nrf54l15_soc_init(Object *obj)
{
    NRF54L15State *s = NRF54L15_SOC(obj);

    memory_region_init(&s->container, obj, "nrf54l15-container", UINT64_MAX);

    object_initialize_child(obj, "armv8m", &s->armv7m, TYPE_ARMV7M);
    qdev_prop_set_string(DEVICE(&s->armv7m), "cpu-type",
                         ARM_CPU_TYPE_NAME("cortex-m33"));
    qdev_prop_set_uint32(DEVICE(&s->armv7m), "num-irq", NRF54L15_NUM_IRQ);
    qdev_prop_set_bit(DEVICE(&s->armv7m), "enable-bitband", false);

    object_initialize_child(obj, "clock", &s->clock, TYPE_NRF54L15_CLOCK);
    object_initialize_child(obj, "cracen", &s->cracen, TYPE_NRF54L15_CRACEN);
    object_initialize_child(obj, "grtc", &s->grtc, TYPE_NRF54L15_GRTC);
    for (int i = 0; i < NRF54L15_NUM_SERIAL; i++) {
        object_initialize_child(obj, nrf54l15_serial[i].name, &s->serial[i],
                                TYPE_NRF54L15_SERIAL);
    }
    object_property_add_alias(obj, "serial0", OBJECT(&s->serial[1]),
                              "chardev");
    object_initialize_child(obj, "saadc", &s->saadc, TYPE_NRF54L15_SAADC);
    for (int i = 0; i < NRF54L15_NUM_PWM; i++) {
        object_initialize_child(obj, "pwm[*]", &s->pwm[i], TYPE_NRF54L15_PWM);
    }
    for (int i = 0; i < NRF54L15_NUM_DPPIC; i++) {
        object_initialize_child(obj, "dppic[*]", &s->dppic[i],
                                TYPE_NRF54L15_DPPIC);
    }
    for (int i = 0; i < NRF54L15_NUM_PPIB; i++) {
        object_initialize_child(obj, "ppib[*]", &s->ppib[i],
                                TYPE_NRF54L15_PPIB);
    }
    for (int i = 0; i < NRF54L15_NUM_TIMER; i++) {
        object_initialize_child(obj, "timer[*]", &s->timer[i],
                                TYPE_NRF54L15_TIMER);
    }
    object_initialize_child(obj, "radio", &s->radio, TYPE_NRF54L15_RADIO);
    for (int i = 0; i < NRF54L15_NUM_GPIO; i++) {
        object_initialize_child(obj, "gpio[*]", &s->gpio[i],
                                TYPE_NRF54L15_GPIO);
    }
    for (int i = 0; i < NRF54L15_NUM_GPIOTE; i++) {
        object_initialize_child(obj, "gpiote[*]", &s->gpiote[i],
                                TYPE_NRF54L15_GPIOTE);
    }

    s->sysclk = qdev_init_clock_in(DEVICE(s), "sysclk", NULL, NULL, 0);
    s->refclk = qdev_init_clock_in(DEVICE(s), "refclk", NULL, NULL, 0);
}

static const Property nrf54l15_soc_properties[] = {
    DEFINE_PROP_LINK("memory", NRF54L15State, board_memory, TYPE_MEMORY_REGION,
                     MemoryRegion *),
};

static void nrf54l15_soc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    IDAUInterfaceClass *iic = IDAU_INTERFACE_CLASS(klass);

    dc->realize = nrf54l15_soc_realize;
    device_class_set_props(dc, nrf54l15_soc_properties);
    iic->check = nrf54l15_idau_check;
}

static const TypeInfo nrf54l15_soc_info = {
    .name = TYPE_NRF54L15_SOC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(NRF54L15State),
    .instance_init = nrf54l15_soc_init,
    .class_init = nrf54l15_soc_class_init,
    .interfaces = (const InterfaceInfo[]) {
        { TYPE_IDAU_INTERFACE },
        { }
    }
};

static void nrf54l15_soc_register_types(void)
{
    type_register_static(&nrf54l15_soc_info);
}

type_init(nrf54l15_soc_register_types)
