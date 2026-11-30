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

    sbd = SYS_BUS_DEVICE(&s->clock);
    if (!sysbus_realize(sbd, errp)) {
        return;
    }
    memory_region_add_subregion(&s->container, NRF54L15_CLOCK_BASE,
                                sysbus_mmio_get_region(sbd, 0));
    sysbus_connect_irq(sbd, 0, qdev_get_gpio_in(armv7m, NRF54L15_CLOCK_IRQ));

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

    object_property_set_link(OBJECT(&s->uarte20), "downstream",
                             OBJECT(&s->container), &error_abort);
    sbd = SYS_BUS_DEVICE(&s->uarte20);
    if (!sysbus_realize(sbd, errp)) {
        return;
    }
    memory_region_add_subregion(&s->container, NRF54L15_UARTE20_BASE,
                                sysbus_mmio_get_region(sbd, 0));
    sysbus_connect_irq(sbd, 0, qdev_get_gpio_in(armv7m, NRF54L15_UARTE20_IRQ));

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
    object_initialize_child(obj, "uarte20", &s->uarte20, TYPE_NRF54L15_UARTE);
    object_property_add_alias(obj, "serial0", OBJECT(&s->uarte20), "chardev");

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
