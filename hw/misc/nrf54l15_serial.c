/*
 * nRF54L15 serial box: UARTE, TWIM and SPIM
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/i2c/i2c.h"
#include "hw/ssi/ssi.h"
#include "hw/misc/nrf54l15_serial.h"
#include "migration/vmstate.h"
#include "trace.h"

#define REG(off) ((off) / 4)

#define TASKS_SPIM_START      0x000
#define TASKS_STOP            0x004
#define TASKS_SUSPEND         0x00c
#define TASKS_RESUME          0x010
#define TASKS_FLUSHRX         0x01c
#define TASKS_DMA_RX_START    0x028
#define TASKS_DMA_RX_STOP     0x02c
#define TASKS_DMA_TX_START    0x050
#define TASKS_DMA_TX_STOP     0x054
#define SUBSCRIBE_BASE        0x080
#define EVENTS_BASE           0x100
#define EVENTS_END            0x180
#define EVENTS_SPIM_STARTED   0x100
#define EVENTS_STOPPED        0x104
#define EVENTS_SPIM_END       0x108
#define EVENTS_TXDRDY         0x10c
#define EVENTS_RXDRDY         0x110
#define EVENTS_ERROR          0x114
#define EVENTS_RXTO           0x124
#define EVENTS_SUSPENDED      0x128
#define EVENTS_TXSTOPPED      0x130
#define EVENTS_LASTRX         0x134
#define EVENTS_LASTTX         0x138
#define EVENTS_DMA_RX_END     0x14c
#define EVENTS_DMA_RX_READY   0x150
#define EVENTS_DMA_TX_END     0x168
#define EVENTS_DMA_TX_READY   0x16c
#define SHORTS                0x200
#define INTEN                 0x300
#define INTENSET              0x304
#define INTENCLR              0x308
#define UARTE_ERRORSRC        0x480
#define TWIM_ERRORSRC         0x4c4
#define ENABLE                0x500
#define BAUDRATE              0x524
#define SPIM_PRESCALER        0x52c
#define UARTE_CONFIG          0x56c
#define UARTE_FRAMETIMEOUT    0x578
#define TWIM_ADDRESS          0x588
#define SPIM_ORC              0x5c0
#define IFTIMING_RXDELAY      0x5ac
#define IFTIMING_CSNDUR       0x5b0
#define PSEL_BASE             0x600
#define PSEL_END              0x614
#define DMA_RX_PTR            0x704
#define DMA_RX_MAXCNT         0x708
#define DMA_RX_AMOUNT         0x70c
#define DMA_TX_PTR            0x73c
#define DMA_TX_MAXCNT         0x740
#define DMA_TX_AMOUNT         0x744

#define PUBLISH(event)        ((event) + 0x80)

#define ENABLE_TWIM           6
#define ENABLE_SPIM           7
#define ENABLE_UARTE          8

#define UARTE_SHORT_DMA_RX_END_DMA_RX_START (1u << 5)
#define UARTE_SHORT_DMA_RX_END_DMA_RX_STOP  (1u << 6)
#define UARTE_SHORT_DMA_TX_END_DMA_TX_STOP  (1u << 18)
#define TWIM_SHORT_LASTTX_DMA_RX_START      (1u << 7)
#define TWIM_SHORT_LASTTX_SUSPEND           (1u << 8)
#define TWIM_SHORT_LASTTX_STOP              (1u << 9)
#define TWIM_SHORT_LASTRX_DMA_TX_START      (1u << 10)
#define TWIM_SHORT_LASTRX_STOP              (1u << 12)
#define SPIM_SHORT_END_START                (1u << 17)

#define TWIM_ERRORSRC_ANACK   (1u << 1)
#define TWIM_ERRORSRC_DNACK   (1u << 2)

#define DMA_MAX               0x10000

static void nrf54l15_serial_task(void *opaque, hwaddr task);

static uint32_t nrf54l15_serial_mode(NRF54L15SerialState *s)
{
    return s->regs[REG(ENABLE)] & 0xf;
}

static void nrf54l15_serial_update(NRF54L15SerialState *s)
{
    uint32_t pending = 0;

    for (int n = 0; n < (EVENTS_END - EVENTS_BASE) / 4; n++) {
        if (s->regs[REG(EVENTS_BASE) + n]) {
            pending |= 1u << n;
        }
    }
    qemu_set_irq(s->irq, (pending & s->regs[REG(INTEN)]) != 0);
}

static void nrf54l15_serial_event(NRF54L15SerialState *s, hwaddr event)
{
    s->regs[REG(event)] = 1;
    nrf54l15_dppic_publish(s->dppic, s->regs[REG(PUBLISH(event))]);
}

static uint32_t nrf54l15_serial_count(NRF54L15SerialState *s, hwaddr maxcnt)
{
    return MIN(s->regs[REG(maxcnt)], DMA_MAX);
}

static void nrf54l15_uarte_rx_start(NRF54L15SerialState *s)
{
    s->rx_started = true;
    s->regs[REG(DMA_RX_AMOUNT)] = 0;
    nrf54l15_serial_event(s, EVENTS_DMA_RX_READY);
    qemu_chr_fe_accept_input(&s->chr);
}

static void nrf54l15_uarte_rx_end(NRF54L15SerialState *s)
{
    s->rx_started = false;
    nrf54l15_serial_event(s, EVENTS_DMA_RX_END);
    if (s->regs[REG(SHORTS)] & UARTE_SHORT_DMA_RX_END_DMA_RX_START) {
        nrf54l15_uarte_rx_start(s);
    } else if (s->regs[REG(SHORTS)] & UARTE_SHORT_DMA_RX_END_DMA_RX_STOP) {
        nrf54l15_serial_event(s, EVENTS_RXTO);
    }
}

static void nrf54l15_uarte_tx(NRF54L15SerialState *s)
{
    uint32_t count = nrf54l15_serial_count(s, DMA_TX_MAXCNT);
    g_autofree uint8_t *buf = g_malloc(count ? count : 1);

    nrf54l15_serial_event(s, EVENTS_DMA_TX_READY);
    if (count) {
        address_space_read(&s->dma_as, s->regs[REG(DMA_TX_PTR)],
                           MEMTXATTRS_UNSPECIFIED, buf, count);
        qemu_chr_fe_write_all(&s->chr, buf, count);
        nrf54l15_serial_event(s, EVENTS_TXDRDY);
    }
    s->regs[REG(DMA_TX_AMOUNT)] = count;
    nrf54l15_serial_event(s, EVENTS_DMA_TX_END);
    if (s->regs[REG(SHORTS)] & UARTE_SHORT_DMA_TX_END_DMA_TX_STOP) {
        nrf54l15_serial_event(s, EVENTS_TXSTOPPED);
    }
}

static int nrf54l15_uarte_can_receive(void *opaque)
{
    NRF54L15SerialState *s = opaque;

    if (nrf54l15_serial_mode(s) != ENABLE_UARTE || !s->rx_started ||
        s->regs[REG(DMA_RX_AMOUNT)] >= s->regs[REG(DMA_RX_MAXCNT)]) {
        return 0;
    }
    return s->regs[REG(DMA_RX_MAXCNT)] - s->regs[REG(DMA_RX_AMOUNT)];
}

static void nrf54l15_uarte_receive(void *opaque, const uint8_t *buf, int size)
{
    NRF54L15SerialState *s = opaque;

    for (int i = 0; i < size && s->rx_started; i++) {
        uint32_t amount = s->regs[REG(DMA_RX_AMOUNT)];

        address_space_write(&s->dma_as, s->regs[REG(DMA_RX_PTR)] + amount,
                            MEMTXATTRS_UNSPECIFIED, &buf[i], 1);
        s->regs[REG(DMA_RX_AMOUNT)] = amount + 1;
        nrf54l15_serial_event(s, EVENTS_RXDRDY);
        if (amount + 1 >= s->regs[REG(DMA_RX_MAXCNT)]) {
            nrf54l15_uarte_rx_end(s);
        }
    }
    nrf54l15_serial_update(s);
}

static void nrf54l15_uarte_task(NRF54L15SerialState *s, hwaddr task)
{
    switch (task) {
    case TASKS_FLUSHRX:
        s->regs[REG(DMA_RX_AMOUNT)] = 0;
        nrf54l15_serial_event(s, EVENTS_DMA_RX_END);
        break;
    case TASKS_DMA_RX_START:
        nrf54l15_uarte_rx_start(s);
        break;
    case TASKS_DMA_RX_STOP:
        if (s->rx_started) {
            s->rx_started = false;
            nrf54l15_serial_event(s, EVENTS_DMA_RX_END);
            nrf54l15_serial_event(s, EVENTS_RXTO);
        }
        break;
    case TASKS_DMA_TX_START:
        nrf54l15_uarte_tx(s);
        break;
    case TASKS_DMA_TX_STOP:
        nrf54l15_serial_event(s, EVENTS_TXSTOPPED);
        break;
    }
}

static bool nrf54l15_twim_start(NRF54L15SerialState *s, bool recv)
{
    uint8_t address = s->regs[REG(TWIM_ADDRESS)] & 0x7f;

    trace_nrf54l15_twim_start(address, recv);
    if (i2c_start_transfer(s->i2c, address, recv)) {
        i2c_end_transfer(s->i2c);
        s->i2c_busy = false;
        s->regs[REG(TWIM_ERRORSRC)] |= TWIM_ERRORSRC_ANACK;
        nrf54l15_serial_event(s, EVENTS_ERROR);
        return false;
    }
    s->i2c_busy = true;
    return true;
}

static void nrf54l15_twim_stop(NRF54L15SerialState *s)
{
    if (s->i2c_busy) {
        i2c_end_transfer(s->i2c);
        s->i2c_busy = false;
    }
    nrf54l15_serial_event(s, EVENTS_STOPPED);
}

static void nrf54l15_twim_tx(NRF54L15SerialState *s)
{
    uint32_t count = nrf54l15_serial_count(s, DMA_TX_MAXCNT);
    g_autofree uint8_t *buf = g_malloc(count ? count : 1);
    uint32_t sent = 0;

    nrf54l15_serial_event(s, EVENTS_DMA_TX_READY);
    address_space_read(&s->dma_as, s->regs[REG(DMA_TX_PTR)],
                       MEMTXATTRS_UNSPECIFIED, buf, count);
    if (nrf54l15_twim_start(s, false)) {
        for (; sent < count; sent++) {
            if (i2c_send(s->i2c, buf[sent])) {
                s->regs[REG(TWIM_ERRORSRC)] |= TWIM_ERRORSRC_DNACK;
                nrf54l15_serial_event(s, EVENTS_ERROR);
                break;
            }
        }
    }
    s->regs[REG(DMA_TX_AMOUNT)] = sent;
    nrf54l15_serial_event(s, EVENTS_LASTTX);
    nrf54l15_serial_event(s, EVENTS_DMA_TX_END);
    if (s->regs[REG(SHORTS)] & TWIM_SHORT_LASTTX_DMA_RX_START) {
        nrf54l15_serial_task(s, TASKS_DMA_RX_START);
    } else if (s->regs[REG(SHORTS)] & TWIM_SHORT_LASTTX_SUSPEND) {
        nrf54l15_serial_event(s, EVENTS_SUSPENDED);
    } else if (s->regs[REG(SHORTS)] & TWIM_SHORT_LASTTX_STOP) {
        nrf54l15_twim_stop(s);
    }
}

static void nrf54l15_twim_rx(NRF54L15SerialState *s)
{
    uint32_t count = nrf54l15_serial_count(s, DMA_RX_MAXCNT);
    g_autofree uint8_t *buf = g_malloc0(count ? count : 1);
    uint32_t received = 0;

    nrf54l15_serial_event(s, EVENTS_DMA_RX_READY);
    if (nrf54l15_twim_start(s, true)) {
        for (; received < count; received++) {
            buf[received] = i2c_recv(s->i2c);
        }
        if (count) {
            i2c_nack(s->i2c);
        }
        address_space_write(&s->dma_as, s->regs[REG(DMA_RX_PTR)],
                            MEMTXATTRS_UNSPECIFIED, buf, received);
    }
    s->regs[REG(DMA_RX_AMOUNT)] = received;
    nrf54l15_serial_event(s, EVENTS_LASTRX);
    nrf54l15_serial_event(s, EVENTS_DMA_RX_END);
    if (s->regs[REG(SHORTS)] & TWIM_SHORT_LASTRX_DMA_TX_START) {
        nrf54l15_serial_task(s, TASKS_DMA_TX_START);
    } else if (s->regs[REG(SHORTS)] & TWIM_SHORT_LASTRX_STOP) {
        nrf54l15_twim_stop(s);
    }
}

static void nrf54l15_twim_task(NRF54L15SerialState *s, hwaddr task)
{
    switch (task) {
    case TASKS_STOP:
        nrf54l15_twim_stop(s);
        break;
    case TASKS_SUSPEND:
        nrf54l15_serial_event(s, EVENTS_SUSPENDED);
        break;
    case TASKS_DMA_RX_START:
        nrf54l15_twim_rx(s);
        break;
    case TASKS_DMA_TX_START:
        nrf54l15_twim_tx(s);
        break;
    }
}

static void nrf54l15_spim_transfer(NRF54L15SerialState *s)
{
    uint32_t tx_count = nrf54l15_serial_count(s, DMA_TX_MAXCNT);
    uint32_t rx_count = nrf54l15_serial_count(s, DMA_RX_MAXCNT);
    uint32_t count = MAX(tx_count, rx_count);
    g_autofree uint8_t *tx = g_malloc0(count ? count : 1);
    g_autofree uint8_t *rx = g_malloc0(count ? count : 1);
    uint8_t orc = s->regs[REG(SPIM_ORC)];

    nrf54l15_serial_event(s, EVENTS_SPIM_STARTED);
    nrf54l15_serial_event(s, EVENTS_DMA_TX_READY);
    nrf54l15_serial_event(s, EVENTS_DMA_RX_READY);
    address_space_read(&s->dma_as, s->regs[REG(DMA_TX_PTR)],
                       MEMTXATTRS_UNSPECIFIED, tx, tx_count);
    for (uint32_t i = 0; i < count; i++) {
        rx[i] = ssi_transfer(s->spi, i < tx_count ? tx[i] : orc);
    }
    address_space_write(&s->dma_as, s->regs[REG(DMA_RX_PTR)],
                        MEMTXATTRS_UNSPECIFIED, rx, rx_count);
    trace_nrf54l15_spim_transfer(tx_count, rx_count);
    s->regs[REG(DMA_TX_AMOUNT)] = tx_count;
    s->regs[REG(DMA_RX_AMOUNT)] = rx_count;
    nrf54l15_serial_event(s, EVENTS_DMA_TX_END);
    nrf54l15_serial_event(s, EVENTS_DMA_RX_END);
    nrf54l15_serial_event(s, EVENTS_SPIM_END);
}

static void nrf54l15_spim_task(NRF54L15SerialState *s, hwaddr task)
{
    switch (task) {
    case TASKS_SPIM_START:
        nrf54l15_spim_transfer(s);
        break;
    case TASKS_STOP:
        nrf54l15_serial_event(s, EVENTS_STOPPED);
        break;
    case TASKS_SUSPEND:
        nrf54l15_serial_event(s, EVENTS_SUSPENDED);
        break;
    }
}

static void nrf54l15_serial_task(void *opaque, hwaddr task)
{
    NRF54L15SerialState *s = opaque;

    switch (nrf54l15_serial_mode(s)) {
    case ENABLE_UARTE:
        nrf54l15_uarte_task(s, task);
        break;
    case ENABLE_TWIM:
        if (s->has_twim) {
            nrf54l15_twim_task(s, task);
        }
        break;
    case ENABLE_SPIM:
        nrf54l15_spim_task(s, task);
        break;
    }
    nrf54l15_serial_update(s);
}

static void nrf54l15_serial_channel(void *opaque, int channel)
{
    NRF54L15SerialState *s = opaque;

    nrf54l15_dppi_subscribed(s->regs, SUBSCRIBE_BASE, EVENTS_BASE, 0x80,
                             channel, nrf54l15_serial_task, s);
}

static uint64_t nrf54l15_serial_read(void *opaque, hwaddr addr, unsigned size)
{
    NRF54L15SerialState *s = opaque;

    if (addr < SUBSCRIBE_BASE) {
        return 0;
    }
    if (addr == INTENSET || addr == INTENCLR) {
        return s->regs[REG(INTEN)];
    }
    return s->regs[REG(addr)];
}

static void nrf54l15_serial_write(void *opaque, hwaddr addr, uint64_t value,
                                  unsigned size)
{
    NRF54L15SerialState *s = opaque;

    if (addr < SUBSCRIBE_BASE) {
        if (value & 1) {
            nrf54l15_serial_task(s, addr);
        }
        return;
    }
    switch (addr) {
    case INTEN:
        s->regs[REG(INTEN)] = value;
        break;
    case INTENSET:
        s->regs[REG(INTEN)] |= value;
        break;
    case INTENCLR:
        s->regs[REG(INTEN)] &= ~value;
        break;
    case UARTE_ERRORSRC:
    case TWIM_ERRORSRC:
        s->regs[REG(addr)] &= ~value;
        break;
    default:
        s->regs[REG(addr)] = value;
        break;
    }
    nrf54l15_serial_update(s);
}

static const MemoryRegionOps nrf54l15_serial_ops = {
    .read = nrf54l15_serial_read,
    .write = nrf54l15_serial_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static void nrf54l15_serial_reset(DeviceState *dev)
{
    NRF54L15SerialState *s = NRF54L15_SERIAL(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->regs[REG(BAUDRATE)] = 0x04000000;
    s->regs[REG(SPIM_PRESCALER)] = 0x40;
    s->regs[REG(UARTE_CONFIG)] = 0x00001000;
    s->regs[REG(UARTE_FRAMETIMEOUT)] = 0x10;
    s->regs[REG(IFTIMING_RXDELAY)] = 2;
    s->regs[REG(IFTIMING_CSNDUR)] = 2;
    for (hwaddr off = PSEL_BASE; off < PSEL_END; off += 4) {
        s->regs[REG(off)] = 0xffffffff;
    }
    s->regs[REG(DMA_RX_PTR)] = 0x20000000;
    s->regs[REG(DMA_TX_PTR)] = 0x20000000;
    s->rx_started = false;
    s->i2c_busy = false;
}

static void nrf54l15_serial_realize(DeviceState *dev, Error **errp)
{
    NRF54L15SerialState *s = NRF54L15_SERIAL(dev);

    if (!s->downstream) {
        error_setg(errp, "downstream property was not set");
        return;
    }
    address_space_init(&s->dma_as, s->downstream, "nrf54l15-serial-dma");
    g_autofree char *i2c = g_strdup_printf(
        "%s.i2c", object_get_canonical_path_component(OBJECT(dev)));
    g_autofree char *spi = g_strdup_printf(
        "%s.spi", object_get_canonical_path_component(OBJECT(dev)));

    s->i2c = i2c_init_bus(dev, i2c);
    s->spi = ssi_create_bus(dev, spi);
    qemu_chr_fe_set_handlers(&s->chr, nrf54l15_uarte_can_receive,
                             nrf54l15_uarte_receive, NULL, NULL, s, NULL,
                             true);
    if (s->dppic) {
        nrf54l15_dppic_add_peer(s->dppic, nrf54l15_serial_channel, s);
    }
}

static void nrf54l15_serial_init(Object *obj)
{
    NRF54L15SerialState *s = NRF54L15_SERIAL(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &nrf54l15_serial_ops, s,
                          TYPE_NRF54L15_SERIAL, NRF54L15_SERIAL_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
}

static const Property nrf54l15_serial_properties[] = {
    DEFINE_PROP_CHR("chardev", NRF54L15SerialState, chr),
    DEFINE_PROP_BOOL("twim", NRF54L15SerialState, has_twim, true),
    DEFINE_PROP_LINK("dppic", NRF54L15SerialState, dppic, TYPE_NRF54L15_DPPIC,
                     NRF54L15DPPICState *),
    DEFINE_PROP_LINK("downstream", NRF54L15SerialState, downstream,
                     TYPE_MEMORY_REGION, MemoryRegion *),
};

static const VMStateDescription nrf54l15_serial_vmstate = {
    .name = TYPE_NRF54L15_SERIAL,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, NRF54L15SerialState,
                             NRF54L15_SERIAL_SIZE / 4),
        VMSTATE_BOOL(rx_started, NRF54L15SerialState),
        VMSTATE_BOOL(i2c_busy, NRF54L15SerialState),
        VMSTATE_END_OF_LIST()
    }
};

static void nrf54l15_serial_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = nrf54l15_serial_realize;
    device_class_set_legacy_reset(dc, nrf54l15_serial_reset);
    device_class_set_props(dc, nrf54l15_serial_properties);
    dc->vmsd = &nrf54l15_serial_vmstate;
}

static const TypeInfo nrf54l15_serial_info = {
    .name = TYPE_NRF54L15_SERIAL,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(NRF54L15SerialState),
    .instance_init = nrf54l15_serial_init,
    .class_init = nrf54l15_serial_class_init,
};

static void nrf54l15_serial_register_types(void)
{
    type_register_static(&nrf54l15_serial_info);
}

type_init(nrf54l15_serial_register_types)
