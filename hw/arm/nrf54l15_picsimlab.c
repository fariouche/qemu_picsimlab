/*
 * nRF54L15 for PICSimLab
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "hw/core/boards.h"
#include "hw/arm/boot.h"
#include "hw/arm/machines-qom.h"
#include "hw/arm/nrf54l15_picsimlab.h"
#include "hw/arm/nrf54l15_soc.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/i2c/i2c.h"
#include "hw/ssi/ssi.h"
#include "chardev/char.h"
#include "system/system.h"
#include "system/address-spaces.h"
#include "qom/object.h"

#define NRF54L15_PICSIMLAB_GPIOS  (NRF54L15_NUM_GPIO * NRF54L15_GPIO_PINS)
#define NRF54L15_PICSIMLAB_PWMS   (NRF54L15_NUM_PWM * NRF54L15_PWM_CHANNELS)

#define QEMU_INTERNAL_ADC_CONVERSIONS 10
#define QEMU_INTERNAL_PWM_PIN         11
#define QEMU_INTERNAL_PWM_HZ          12
#define QEMU_INTERNAL_PWM_DUTY        13
#define QEMU_INTERNAL_SERIAL_REGS     20
#define QEMU_INTERNAL_GPIO_REGS       30
#define QEMU_INTERNAL_RADIO_PACKETS   40

#define RADIO_PACKETS 16

#define SYNC_PWM 0x5000

typedef struct {
    void (*picsimlab_write_pin)(int pin, int value);
    void (*picsimlab_dir_pin)(int pin, int value);
    int (*picsimlab_i2c_event)(const uint8_t id, const uint8_t addr,
                               const uint16_t event);
    uint8_t (*picsimlab_spi_event)(const uint8_t id, const uint16_t event);
    void (*picsimlab_uart_tx_event)(const uint8_t id, const uint8_t value);
    const short int *pinmap;
    void (*picsimlab_rmt_event)(const uint8_t channel, const uint32_t config0,
                                const uint32_t value);
} callbacks_t;

struct NRF54L15PicsimlabMachineState {
    MachineState parent;

    NRF54L15State soc;
};

#define TYPE_NRF54L15_PICSIMLAB_MACHINE MACHINE_TYPE_NAME("nrf54l15-picsimlab")

OBJECT_DECLARE_SIMPLE_TYPE(NRF54L15PicsimlabMachineState,
                           NRF54L15_PICSIMLAB_MACHINE)

#define TYPE_CHARDEV_PICSIMLAB "chardev-picsimlab"

typedef struct {
    Chardev parent;
    int id;
    GByteArray *rx;
    bool flushing;
} PicsimlabChardev;

DECLARE_INSTANCE_CHECKER(PicsimlabChardev, CHARDEV_PICSIMLAB,
                         TYPE_CHARDEV_PICSIMLAB)

static void place_holder(int pin, int value)
{
}

static int place_holder2(const uint8_t id, const uint8_t addr,
                         const uint16_t event)
{
    return 0;
}

static uint8_t place_holder3(const uint8_t id, const uint16_t event)
{
    return 0;
}

static void place_holder4(const uint8_t id, const uint8_t value)
{
}

static void (*picsimlab_write_pin)(int pin, int value) = place_holder;
static void (*picsimlab_dir_pin)(int pin, int value) = place_holder;
int (*picsimlab_i2c_event)(const uint8_t id, const uint8_t addr,
                           const uint16_t event) = place_holder2;
uint8_t (*picsimlab_spi_event)(const uint8_t id,
                               const uint16_t event) = place_holder3;
static void (*picsimlab_uart_tx_event)(const uint8_t id,
                                       const uint8_t value) = place_holder4;
static const short int *pinmap;

static NRF54L15PicsimlabMachineState *global_s;
static qemu_irq pin_in[NRF54L15_PICSIMLAB_GPIOS + 1];
static int8_t pin_dir[NRF54L15_PICSIMLAB_GPIOS + 1];
static Chardev *uart[NRF54L15_NUM_SERIAL];
static uint32_t pwm_pin[NRF54L15_PICSIMLAB_PWMS];
static uint32_t pwm_hz[NRF54L15_PICSIMLAB_PWMS];
static uint32_t pwm_duty[NRF54L15_PICSIMLAB_PWMS];

static struct {
    uint32_t count;
    struct {
        uint32_t mhz;
        uint32_t length;
        uint8_t pdu[260];
    } packets[RADIO_PACKETS];
} radio_packets;

void qemu_picsimlab_register_callbacks(void *arg)
{
    const callbacks_t *callbacks = arg;

    picsimlab_write_pin = callbacks->picsimlab_write_pin;
    picsimlab_dir_pin = callbacks->picsimlab_dir_pin;
    picsimlab_i2c_event = callbacks->picsimlab_i2c_event;
    picsimlab_spi_event = callbacks->picsimlab_spi_event;
    picsimlab_uart_tx_event = callbacks->picsimlab_uart_tx_event;
    pinmap = callbacks->pinmap;
}

void qemu_picsimlab_set_pin(int pin, int value)
{
    if (pin > 0 && pin <= NRF54L15_PICSIMLAB_GPIOS && pin_in[pin]) {
        qemu_set_irq(pin_in[pin], value);
    }
}

void qemu_picsimlab_set_apin(int chn, int value)
{
    if (global_s && chn >= 0 && chn < NRF54L15_SAADC_INPUTS) {
        global_s->soc.saadc.ain[chn] = value;
    }
}

static void picsimlab_chr_flush(Chardev *chr)
{
    PicsimlabChardev *p = CHARDEV_PICSIMLAB(chr);
    g_autofree uint8_t *chunk = NULL;

    if (p->flushing) {
        return;
    }
    p->flushing = true;
    while (p->rx->len) {
        int n = MIN(qemu_chr_be_can_write(chr), p->rx->len);

        if (n <= 0) {
            break;
        }
        chunk = g_memdup2(p->rx->data, n);
        g_byte_array_remove_range(p->rx, 0, n);
        qemu_chr_be_write(chr, chunk, n);
        g_clear_pointer(&chunk, g_free);
    }
    p->flushing = false;
}

void qemu_picsimlab_uart_receive(const int id, const uint8_t *buf, int size)
{
    if (id >= 0 && id < NRF54L15_NUM_SERIAL && uart[id]) {
        g_byte_array_append(CHARDEV_PICSIMLAB(uart[id])->rx, buf, size);
        picsimlab_chr_flush(uart[id]);
    }
}

uint32_t *qemu_picsimlab_get_internals(int cfg)
{
    if (!global_s) {
        return NULL;
    }
    if (cfg >= QEMU_INTERNAL_SERIAL_REGS &&
        cfg < QEMU_INTERNAL_SERIAL_REGS + NRF54L15_NUM_SERIAL) {
        return global_s->soc.serial[cfg - QEMU_INTERNAL_SERIAL_REGS].regs;
    }
    if (cfg >= QEMU_INTERNAL_GPIO_REGS &&
        cfg < QEMU_INTERNAL_GPIO_REGS + NRF54L15_NUM_GPIO) {
        return global_s->soc.gpio[cfg - QEMU_INTERNAL_GPIO_REGS].regs;
    }
    switch (cfg) {
    case QEMU_INTERNAL_ADC_CONVERSIONS:
        return global_s->soc.saadc.conversions;
    case QEMU_INTERNAL_PWM_PIN:
        return pwm_pin;
    case QEMU_INTERNAL_PWM_HZ:
        return pwm_hz;
    case QEMU_INTERNAL_PWM_DUTY:
        return pwm_duty;
    case QEMU_INTERNAL_RADIO_PACKETS:
        return &radio_packets.count;
    }
    return NULL;
}

static int picsimlab_chr_write(Chardev *chr, const uint8_t *buf, int len)
{
    PicsimlabChardev *p = CHARDEV_PICSIMLAB(chr);

    for (int i = 0; i < len; i++) {
        picsimlab_uart_tx_event(p->id, buf[i]);
    }
    return len;
}

static void picsimlab_chr_init(Object *obj)
{
    CHARDEV_PICSIMLAB(obj)->rx = g_byte_array_new();
}

static void picsimlab_chr_finalize(Object *obj)
{
    g_byte_array_unref(CHARDEV_PICSIMLAB(obj)->rx);
}

static void picsimlab_chr_class_init(ObjectClass *oc, const void *data)
{
    ChardevClass *cc = CHARDEV_CLASS(oc);

    cc->chr_write = picsimlab_chr_write;
    cc->chr_accept_input = picsimlab_chr_flush;
}

static const TypeInfo picsimlab_chr_info = {
    .name = TYPE_CHARDEV_PICSIMLAB,
    .parent = TYPE_CHARDEV,
    .instance_size = sizeof(PicsimlabChardev),
    .instance_init = picsimlab_chr_init,
    .instance_finalize = picsimlab_chr_finalize,
    .class_init = picsimlab_chr_class_init,
};

static void nrf54l15_picsimlab_pin_out(void *opaque, int pin, int level)
{
    int8_t dir = level >= 0;

    if (dir != pin_dir[pin]) {
        pin_dir[pin] = dir;
        picsimlab_dir_pin(pin, dir);
    }
    if (dir) {
        picsimlab_write_pin(pin, level);
    }
}

static void nrf54l15_picsimlab_pwm(void *opaque, int n, int level)
{
    NRF54L15PWMState *pwm = &global_s->soc.pwm[n / NRF54L15_PWM_CHANNELS];

    pwm_pin[n] = nrf54l15_pwm_pin(pwm, n % NRF54L15_PWM_CHANNELS);
    pwm_duty[n] = MAX(level, 0);
    pwm_hz[n] = level < 0 ? 0 :
                NANOSECONDS_PER_SECOND / nrf54l15_pwm_period_ns(pwm);
    picsimlab_dir_pin(-1, SYNC_PWM | (n << 8));
}

static void nrf54l15_picsimlab_radio_sent(void *opaque, uint32_t mhz,
                                          const uint8_t *pdu, uint32_t length)
{
    uint32_t n = radio_packets.count % RADIO_PACKETS;

    radio_packets.packets[n].mhz = mhz;
    radio_packets.packets[n].length = MIN(length,
                                          sizeof(radio_packets.packets[n].pdu));
    memcpy(radio_packets.packets[n].pdu, pdu, radio_packets.packets[n].length);
    radio_packets.count++;
}

static void nrf54l15_picsimlab_init(MachineState *machine)
{
    NRF54L15PicsimlabMachineState *s = NRF54L15_PICSIMLAB_MACHINE(machine);
    qemu_irq *out, *pwm;

    global_s = s;
    object_initialize_child(OBJECT(machine), "soc", &s->soc,
                            TYPE_NRF54L15_SOC);
    for (int i = 0; i < NRF54L15_NUM_SERIAL; i++) {
        g_autofree char *id = g_strdup_printf("picsimlab-uart%d", i);

        uart[i] = qemu_chardev_new(id, TYPE_CHARDEV_PICSIMLAB, NULL, NULL,
                                   &error_fatal);
        CHARDEV_PICSIMLAB(uart[i])->id = i;
        qdev_prop_set_chr(DEVICE(&s->soc.serial[i]), "chardev", uart[i]);
    }
    object_property_set_link(OBJECT(&s->soc), "memory",
                             OBJECT(get_system_memory()), &error_fatal);
    sysbus_realize(SYS_BUS_DEVICE(&s->soc), &error_fatal);
    radio_packets.count = 0;
    s->soc.radio.sent = nrf54l15_picsimlab_radio_sent;

    for (int i = 0; i < NRF54L15_NUM_SERIAL; i++) {
        i2c_slave_create_simple(s->soc.serial[i].i2c, "picsimlab_i2c", 0);
        ssi_create_peripheral(s->soc.serial[i].spi, "picsimlab_spi");
    }

    pwm = qemu_allocate_irqs(nrf54l15_picsimlab_pwm, NULL,
                             NRF54L15_PICSIMLAB_PWMS);
    for (int n = 0; n < NRF54L15_PICSIMLAB_PWMS; n++) {
        pwm_pin[n] = UINT32_MAX;
        qdev_connect_gpio_out_named(
            DEVICE(&s->soc.pwm[n / NRF54L15_PWM_CHANNELS]), "duty",
            n % NRF54L15_PWM_CHANNELS, pwm[n]);
    }

    if (pinmap) {
        int pins = MIN(pinmap[0], NRF54L15_PICSIMLAB_GPIOS);

        out = qemu_allocate_irqs(nrf54l15_picsimlab_pin_out, NULL, pins + 1);
        for (int pin = 1; pin <= pins; pin++) {
            int gpio = pinmap[pin];
            DeviceState *port;

            pin_dir[pin] = -1;
            if (gpio < 0 || gpio >= NRF54L15_PICSIMLAB_GPIOS) {
                continue;
            }
            port = DEVICE(&s->soc.gpio[gpio / NRF54L15_GPIO_PINS]);
            qdev_connect_gpio_out(port, gpio % NRF54L15_GPIO_PINS, out[pin]);
            pin_in[pin] = qdev_get_gpio_in(port, gpio % NRF54L15_GPIO_PINS);
        }
    }

    armv7m_load_kernel(s->soc.armv7m.cpu, machine->kernel_filename,
                       NRF54L15_RRAM_BASE, NRF54L15_RRAM_SIZE);
}

static void nrf54l15_picsimlab_machine_class_init(ObjectClass *oc,
                                                  const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->desc = "Nordic nRF54L15 for PICSimLab (Cortex-M33)";
    mc->init = nrf54l15_picsimlab_init;
    mc->max_cpus = 1;
}

static const TypeInfo nrf54l15_picsimlab_info = {
    .name = TYPE_NRF54L15_PICSIMLAB_MACHINE,
    .parent = TYPE_MACHINE,
    .instance_size = sizeof(NRF54L15PicsimlabMachineState),
    .class_init = nrf54l15_picsimlab_machine_class_init,
    .interfaces = arm_machine_interfaces,
};

static void nrf54l15_picsimlab_machine_init(void)
{
    type_register_static(&picsimlab_chr_info);
    type_register_static(&nrf54l15_picsimlab_info);
}

type_init(nrf54l15_picsimlab_machine_init);
