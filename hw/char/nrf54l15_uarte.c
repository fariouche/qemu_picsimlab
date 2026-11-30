/*
 * nRF54L15 UARTE
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/char/nrf54l15_uarte.h"
#include "migration/vmstate.h"

#define REG(off) ((off) / 4)

#define TASKS_FLUSHRX         0x01c
#define TASKS_DMA_RX_START    0x028
#define TASKS_DMA_RX_STOP     0x02c
#define TASKS_DMA_TX_START    0x050
#define TASKS_DMA_TX_STOP     0x054
#define EVENTS_BASE           0x100
#define EVENTS_END            0x180
#define EVENTS_TXDRDY         0x10c
#define EVENTS_RXDRDY         0x110
#define EVENTS_RXTO           0x124
#define EVENTS_TXSTOPPED      0x130
#define EVENTS_DMA_RX_END     0x14c
#define EVENTS_DMA_RX_READY   0x150
#define EVENTS_DMA_TX_END     0x168
#define EVENTS_DMA_TX_READY   0x16c
#define SHORTS                0x200
#define INTEN                 0x300
#define INTENSET              0x304
#define INTENCLR              0x308
#define ERRORSRC              0x480
#define ENABLE                0x500
#define BAUDRATE              0x524
#define CONFIG                0x56c
#define FRAMETIMEOUT          0x578
#define PSEL_TXD              0x604
#define PSEL_CTS              0x608
#define PSEL_RXD              0x60c
#define PSEL_RTS              0x610
#define DMA_RX_PTR            0x704
#define DMA_RX_MAXCNT         0x708
#define DMA_RX_AMOUNT         0x70c
#define DMA_TX_PTR            0x73c
#define DMA_TX_MAXCNT         0x740
#define DMA_TX_AMOUNT         0x744

#define SHORTS_DMA_RX_END_DMA_RX_START (1u << 5)
#define SHORTS_DMA_RX_END_DMA_RX_STOP  (1u << 6)
#define SHORTS_DMA_TX_END_DMA_TX_STOP  (1u << 18)

#define ENABLE_ENABLED 8

static void nrf54l15_uarte_update(NRF54L15UARTEState *s)
{
    uint32_t pending = 0;

    for (int n = 0; n < (EVENTS_END - EVENTS_BASE) / 4; n++) {
        if (s->regs[REG(EVENTS_BASE) + n]) {
            pending |= 1u << n;
        }
    }
    qemu_set_irq(s->irq, (pending & s->regs[REG(INTEN)]) != 0);
}

static void nrf54l15_uarte_rx_start(NRF54L15UARTEState *s)
{
    s->rx_started = true;
    s->regs[REG(DMA_RX_AMOUNT)] = 0;
    s->regs[REG(EVENTS_DMA_RX_READY)] = 1;
    qemu_chr_fe_accept_input(&s->chr);
}

static void nrf54l15_uarte_rx_end(NRF54L15UARTEState *s)
{
    s->rx_started = false;
    s->regs[REG(EVENTS_DMA_RX_END)] = 1;
    if (s->regs[REG(SHORTS)] & SHORTS_DMA_RX_END_DMA_RX_START) {
        nrf54l15_uarte_rx_start(s);
    } else if (s->regs[REG(SHORTS)] & SHORTS_DMA_RX_END_DMA_RX_STOP) {
        s->regs[REG(EVENTS_RXTO)] = 1;
    }
}

static void nrf54l15_uarte_tx(NRF54L15UARTEState *s)
{
    uint32_t count = s->regs[REG(DMA_TX_MAXCNT)];
    g_autofree uint8_t *buf = g_malloc(count ? count : 1);

    s->regs[REG(EVENTS_DMA_TX_READY)] = 1;
    if (count) {
        address_space_read(&s->dma_as, s->regs[REG(DMA_TX_PTR)],
                           MEMTXATTRS_UNSPECIFIED, buf, count);
        qemu_chr_fe_write_all(&s->chr, buf, count);
        s->regs[REG(EVENTS_TXDRDY)] = 1;
    }
    s->regs[REG(DMA_TX_AMOUNT)] = count;
    s->regs[REG(EVENTS_DMA_TX_END)] = 1;
    if (s->regs[REG(SHORTS)] & SHORTS_DMA_TX_END_DMA_TX_STOP) {
        s->regs[REG(EVENTS_TXSTOPPED)] = 1;
    }
}

static int nrf54l15_uarte_can_receive(void *opaque)
{
    NRF54L15UARTEState *s = opaque;

    if (!s->rx_started ||
        s->regs[REG(DMA_RX_AMOUNT)] >= s->regs[REG(DMA_RX_MAXCNT)]) {
        return 0;
    }
    return s->regs[REG(DMA_RX_MAXCNT)] - s->regs[REG(DMA_RX_AMOUNT)];
}

static void nrf54l15_uarte_receive(void *opaque, const uint8_t *buf, int size)
{
    NRF54L15UARTEState *s = opaque;

    for (int i = 0; i < size && s->rx_started; i++) {
        uint32_t amount = s->regs[REG(DMA_RX_AMOUNT)];

        address_space_write(&s->dma_as, s->regs[REG(DMA_RX_PTR)] + amount,
                            MEMTXATTRS_UNSPECIFIED, &buf[i], 1);
        s->regs[REG(DMA_RX_AMOUNT)] = amount + 1;
        s->regs[REG(EVENTS_RXDRDY)] = 1;
        if (amount + 1 >= s->regs[REG(DMA_RX_MAXCNT)]) {
            nrf54l15_uarte_rx_end(s);
        }
    }
    nrf54l15_uarte_update(s);
}

static uint64_t nrf54l15_uarte_read(void *opaque, hwaddr addr, unsigned size)
{
    NRF54L15UARTEState *s = opaque;

    if (addr < EVENTS_BASE) {
        return 0;
    }
    return s->regs[REG(addr)];
}

static void nrf54l15_uarte_write(void *opaque, hwaddr addr, uint64_t value,
                                 unsigned size)
{
    NRF54L15UARTEState *s = opaque;

    switch (addr) {
    case TASKS_FLUSHRX:
        if (value & 1) {
            s->regs[REG(DMA_RX_AMOUNT)] = 0;
            s->regs[REG(EVENTS_DMA_RX_END)] = 1;
        }
        break;
    case TASKS_DMA_RX_START:
        if (value & 1) {
            nrf54l15_uarte_rx_start(s);
        }
        break;
    case TASKS_DMA_RX_STOP:
        if ((value & 1) && s->rx_started) {
            s->rx_started = false;
            s->regs[REG(EVENTS_DMA_RX_END)] = 1;
            s->regs[REG(EVENTS_RXTO)] = 1;
        }
        break;
    case TASKS_DMA_TX_START:
        if ((value & 1) && s->regs[REG(ENABLE)] == ENABLE_ENABLED) {
            nrf54l15_uarte_tx(s);
        }
        break;
    case TASKS_DMA_TX_STOP:
        if (value & 1) {
            s->regs[REG(EVENTS_TXSTOPPED)] = 1;
        }
        break;
    case INTEN:
        s->regs[REG(INTEN)] = value;
        break;
    case INTENSET:
        s->regs[REG(INTEN)] |= value;
        break;
    case INTENCLR:
        s->regs[REG(INTEN)] &= ~value;
        break;
    case ERRORSRC:
        s->regs[REG(ERRORSRC)] &= ~value;
        break;
    default:
        if (addr >= EVENTS_BASE) {
            s->regs[REG(addr)] = value;
        }
        break;
    }
    nrf54l15_uarte_update(s);
}

static const MemoryRegionOps nrf54l15_uarte_ops = {
    .read = nrf54l15_uarte_read,
    .write = nrf54l15_uarte_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static void nrf54l15_uarte_reset(DeviceState *dev)
{
    NRF54L15UARTEState *s = NRF54L15_UARTE(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->regs[REG(BAUDRATE)] = 0x04000000;
    s->regs[REG(CONFIG)] = 0x00001000;
    s->regs[REG(FRAMETIMEOUT)] = 0x10;
    s->regs[REG(PSEL_TXD)] = 0xffffffff;
    s->regs[REG(PSEL_CTS)] = 0xffffffff;
    s->regs[REG(PSEL_RXD)] = 0xffffffff;
    s->regs[REG(PSEL_RTS)] = 0xffffffff;
    s->regs[REG(DMA_RX_PTR)] = 0x20000000;
    s->regs[REG(DMA_TX_PTR)] = 0x20000000;
    s->rx_started = false;
}

static void nrf54l15_uarte_realize(DeviceState *dev, Error **errp)
{
    NRF54L15UARTEState *s = NRF54L15_UARTE(dev);

    if (!s->downstream) {
        error_setg(errp, "downstream property was not set");
        return;
    }
    address_space_init(&s->dma_as, s->downstream, "nrf54l15-uarte-dma");
    qemu_chr_fe_set_handlers(&s->chr, nrf54l15_uarte_can_receive,
                             nrf54l15_uarte_receive, NULL, NULL, s, NULL,
                             true);
}

static void nrf54l15_uarte_init(Object *obj)
{
    NRF54L15UARTEState *s = NRF54L15_UARTE(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &nrf54l15_uarte_ops, s,
                          TYPE_NRF54L15_UARTE, NRF54L15_UARTE_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
}

static const Property nrf54l15_uarte_properties[] = {
    DEFINE_PROP_CHR("chardev", NRF54L15UARTEState, chr),
    DEFINE_PROP_LINK("downstream", NRF54L15UARTEState, downstream,
                     TYPE_MEMORY_REGION, MemoryRegion *),
};

static const VMStateDescription nrf54l15_uarte_vmstate = {
    .name = TYPE_NRF54L15_UARTE,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, NRF54L15UARTEState,
                             NRF54L15_UARTE_SIZE / 4),
        VMSTATE_BOOL(rx_started, NRF54L15UARTEState),
        VMSTATE_END_OF_LIST()
    }
};

static void nrf54l15_uarte_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = nrf54l15_uarte_realize;
    device_class_set_legacy_reset(dc, nrf54l15_uarte_reset);
    device_class_set_props(dc, nrf54l15_uarte_properties);
    dc->vmsd = &nrf54l15_uarte_vmstate;
}

static const TypeInfo nrf54l15_uarte_info = {
    .name = TYPE_NRF54L15_UARTE,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(NRF54L15UARTEState),
    .instance_init = nrf54l15_uarte_init,
    .class_init = nrf54l15_uarte_class_init,
};

static void nrf54l15_uarte_register_types(void)
{
    type_register_static(&nrf54l15_uarte_info);
}

type_init(nrf54l15_uarte_register_types)
