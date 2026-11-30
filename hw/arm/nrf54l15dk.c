/*
 * Nordic nRF54L15 DK
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "hw/core/boards.h"
#include "hw/arm/boot.h"
#include "hw/arm/machines-qom.h"
#include "hw/arm/nrf54l15_soc.h"
#include "hw/core/qdev-properties.h"
#include "hw/block/flash.h"
#include "hw/ssi/ssi.h"
#include "system/system.h"
#include "system/address-spaces.h"
#include "qom/object.h"

struct NRF54L15DKMachineState {
    MachineState parent;

    NRF54L15State soc;
};

#define TYPE_NRF54L15DK_MACHINE MACHINE_TYPE_NAME("nrf54l15dk")

OBJECT_DECLARE_SIMPLE_TYPE(NRF54L15DKMachineState, NRF54L15DK_MACHINE)

static void nrf54l15dk_init(MachineState *machine)
{
    NRF54L15DKMachineState *s = NRF54L15DK_MACHINE(machine);
    DeviceState *flash;

    object_initialize_child(OBJECT(machine), "soc", &s->soc,
                            TYPE_NRF54L15_SOC);
    qdev_prop_set_chr(DEVICE(&s->soc), "serial0", serial_hd(0));
    object_property_set_link(OBJECT(&s->soc), "memory",
                             OBJECT(get_system_memory()), &error_fatal);
    sysbus_realize(SYS_BUS_DEVICE(&s->soc), &error_fatal);

    flash = qdev_new("mx25r6435f");
    qdev_realize_and_unref(flash, BUS(s->soc.serial[0].spi), &error_fatal);
    qdev_connect_gpio_out(DEVICE(&s->soc.gpio[2]), 5,
                          qdev_get_gpio_in_named(flash, SSI_GPIO_CS, 0));

    armv7m_load_kernel(s->soc.armv7m.cpu, machine->kernel_filename,
                       NRF54L15_RRAM_BASE, NRF54L15_RRAM_SIZE);
}

static void nrf54l15dk_machine_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->desc = "Nordic nRF54L15 DK (Cortex-M33)";
    mc->init = nrf54l15dk_init;
    mc->max_cpus = 1;
}

static const TypeInfo nrf54l15dk_info = {
    .name = TYPE_NRF54L15DK_MACHINE,
    .parent = TYPE_MACHINE,
    .instance_size = sizeof(NRF54L15DKMachineState),
    .class_init = nrf54l15dk_machine_class_init,
    .interfaces = arm_machine_interfaces,
};

static void nrf54l15dk_machine_init(void)
{
    type_register_static(&nrf54l15dk_info);
}

type_init(nrf54l15dk_machine_init);
