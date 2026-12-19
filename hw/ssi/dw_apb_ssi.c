/*
 * Synopsys DesignWare APB SSI (DW_apb_ssi 4.02a) SPI master model
 *
 * Models the SPI master instances of the Raspberry Pi RP1 south bridge
 * ("snps,dw-apb-ssi", SPI0-3, 5, 6, 8) as driven by Linux
 * drivers/spi/spi-dw-core.c / spi-dw-mmio.c / spi-dw-dma.c and Circle:
 * 32-bit data frame size field (CTRLR0.DFS_32), 64 entry FIFOs, polling,
 * interrupt and DMA (TX/RX handshake outputs) operation, transmit-and-
 * receive, transmit-only, receive-only and EEPROM-read transfer modes,
 * shift register loopback (CTRLR0.SRL, SPI_LOOP) and native chip selects.
 *
 * Frames are shifted out instantaneously when data is available, the
 * controller is enabled and a slave is selected in SER.  Frames are passed
 * to the QEMU SSI bus byte by byte (MSB first) when the frame size is a
 * multiple of 8 bits, otherwise as a single ssi_transfer() call.
 * Peripherals on the bus see chip-select through their SSI_GPIO_CS input,
 * which can be wired to this controller's "cs" outputs (asserted, i.e.
 * low, while SSIENR=1 and the corresponding SER bit is set) or to a GPIO
 * controller (Linux on the Pi 5 uses cs-gpios).
 *
 * Copyright (c) 2026 QEMU raspi5b contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/ssi/dw_apb_ssi.h"
#include "migration/vmstate.h"
#include "trace.h"

#define CTRLR0          0x00
#define CTRLR1          0x04
#define SSIENR          0x08
#define MWCR            0x0c
#define SER             0x10
#define BAUDR           0x14
#define TXFTLR          0x18
#define RXFTLR          0x1c
#define TXFLR           0x20
#define RXFLR           0x24
#define SR              0x28
#define IMR             0x2c
#define ISR             0x30
#define RISR            0x34
#define TXOICR          0x38
#define RXOICR          0x3c
#define RXUICR          0x40
#define MSTICR          0x44
#define ICR             0x48
#define DMACR           0x4c
#define DMATDLR         0x50
#define DMARDLR         0x54
#define IDR             0x58
#define SSI_VERSION_ID  0x5c
#define DR0             0x60
#define DR_END          0xec
#define RX_SAMPLE_DLY   0xf0
#define SPI_CTRLR0      0xf4

#define SSI_VERSION     0x3430322a      /* "402*" */

#define CTRLR0_SRL      BIT(11)
#define TMOD(c)         extract32((c), 8, 2)
#define TMOD_TR         0
#define TMOD_TO         1
#define TMOD_RO         2
#define TMOD_EEPROM     3

#define SR_BUSY         BIT(0)
#define SR_TFNF         BIT(1)
#define SR_TFE          BIT(2)
#define SR_RFNE         BIT(3)
#define SR_RFF          BIT(4)

#define INT_TXEI        BIT(0)
#define INT_TXOI        BIT(1)
#define INT_RXUI        BIT(2)
#define INT_RXOI        BIT(3)
#define INT_RXFI        BIT(4)
#define INT_MSTI        BIT(5)

#define DMACR_RDMAE     BIT(0)
#define DMACR_TDMAE     BIT(1)

static unsigned ssi_dfs(DWApbSSIState *s)
{
    if (s->dfs32) {
        return extract32(s->ctrlr0, 16, 5) + 1;
    }
    return MAX(extract32(s->ctrlr0, 0, 4) + 1, 4);
}

static uint32_t ssi_level_mask(DWApbSSIState *s)
{
    return s->fifo_depth - 1;
}

static uint32_t ssi_risr(DWApbSSIState *s)
{
    uint32_t v = s->risr_sticky;

    if (!s->ssienr) {
        return 0;
    }
    if (s->tx_count <= s->txftlr) {
        v |= INT_TXEI;
    }
    if (s->rx_count > s->rxftlr) {
        v |= INT_RXFI;
    }
    return v;
}

static void ssi_update(DWApbSSIState *s)
{
    bool irq = (ssi_risr(s) & s->imr) != 0;
    bool txreq = s->ssienr && (s->dmacr & DMACR_TDMAE) &&
                 s->tx_count <= s->dmatdlr;
    bool rxreq = s->ssienr && (s->dmacr & DMACR_RDMAE) &&
                 s->rx_count >= s->dmardlr + 1;
    uint32_t cs = s->ssienr ? s->ser & MAKE_64BIT_MASK(0, s->num_cs) : 0;

    if (cs != s->cs_state) {
        uint32_t changed = cs ^ s->cs_state;

        s->cs_state = cs;
        /* deassert first, then assert */
        for (unsigned pass = 0; pass < 2; pass++) {
            for (unsigned i = 0; i < s->num_cs; i++) {
                bool on = cs & BIT(i);

                if ((changed & BIT(i)) && on == (pass == 1)) {
                    trace_dw_apb_ssi_cs(i, on);
                    qemu_set_irq(s->cs[i], !on);
                }
            }
        }
    }
    if (irq != s->irq_level) {
        s->irq_level = irq;
        qemu_set_irq(s->irq, irq);
    }
    if (txreq != s->tx_req_level) {
        s->tx_req_level = txreq;
        qemu_set_irq(s->dma_tx_req, txreq);
    }
    if (rxreq != s->rx_req_level) {
        s->rx_req_level = rxreq;
        qemu_set_irq(s->dma_rx_req, rxreq);
    }
}

static void ssi_flush(DWApbSSIState *s)
{
    s->tx_head = s->tx_count = 0;
    s->rx_head = s->rx_count = 0;
    s->rx_pending = 0;
    s->eeprom_cmd = false;
}

static uint32_t ssi_pop_tx(DWApbSSIState *s)
{
    uint32_t v = s->tx_fifo[s->tx_head];

    s->tx_head = (s->tx_head + 1) % s->fifo_depth;
    s->tx_count--;
    return v;
}

static void ssi_push_rx(DWApbSSIState *s, uint32_t v)
{
    if (s->rx_count >= s->fifo_depth) {
        s->risr_sticky |= INT_RXOI;
        return;
    }
    s->rx_fifo[(s->rx_head + s->rx_count) % s->fifo_depth] = v;
    s->rx_count++;
}

static uint32_t ssi_shift(DWApbSSIState *s, uint32_t tx)
{
    unsigned bits = ssi_dfs(s);
    uint32_t mask = MAKE_64BIT_MASK(0, bits);
    uint32_t rx = 0;

    tx &= mask;
    if (s->ctrlr0 & CTRLR0_SRL) {
        rx = tx;
    } else if (bits > 8 && (bits % 8) == 0) {
        for (int sh = bits - 8; sh >= 0; sh -= 8) {
            rx = (rx << 8) | (ssi_transfer(s->bus, (tx >> sh) & 0xff) & 0xff);
        }
    } else {
        rx = ssi_transfer(s->bus, tx) & mask;
    }
    trace_dw_apb_ssi_xfer(tx, rx);
    return rx;
}

/* Shift as many frames as the current mode and FIFO levels allow */
static void ssi_run(DWApbSSIState *s)
{
    if (!s->ssienr || !s->ser) {
        return;
    }

    switch (TMOD(s->ctrlr0)) {
    case TMOD_TR:
        /* hold off instead of overflowing RX, keeps DMA/PIO in lock step */
        while (s->tx_count && s->rx_count < s->fifo_depth) {
            ssi_push_rx(s, ssi_shift(s, ssi_pop_tx(s)));
        }
        break;
    case TMOD_TO:
        while (s->tx_count) {
            ssi_shift(s, ssi_pop_tx(s));
        }
        break;
    case TMOD_RO:
        while (s->rx_pending && s->rx_count < s->fifo_depth) {
            ssi_push_rx(s, ssi_shift(s, 0));
            s->rx_pending--;
        }
        break;
    case TMOD_EEPROM:
        while (s->tx_count) {
            ssi_shift(s, ssi_pop_tx(s));
            s->eeprom_cmd = true;
        }
        if (s->eeprom_cmd) {
            s->eeprom_cmd = false;
            s->rx_pending = (s->ctrlr1 & 0xffff) + 1;
        }
        while (s->rx_pending && s->rx_count < s->fifo_depth) {
            ssi_push_rx(s, ssi_shift(s, 0));
            s->rx_pending--;
        }
        break;
    }
}

static void ssi_dr_write(DWApbSSIState *s, uint32_t v)
{
    if (!s->ssienr) {
        return;
    }
    if (TMOD(s->ctrlr0) == TMOD_RO) {
        /* a (dummy) write starts the reception of CTRLR1.NDF + 1 frames */
        if (!s->rx_pending) {
            s->rx_pending = (s->ctrlr1 & 0xffff) + 1;
        }
    } else if (s->tx_count >= s->fifo_depth) {
        s->risr_sticky |= INT_TXOI;
    } else {
        s->tx_fifo[(s->tx_head + s->tx_count) % s->fifo_depth] = v;
        s->tx_count++;
    }
    ssi_run(s);
}

static uint32_t ssi_dr_read(DWApbSSIState *s)
{
    uint32_t v;

    if (!s->rx_count) {
        if (s->ssienr) {
            s->risr_sticky |= INT_RXUI;
        }
        return 0;
    }
    v = s->rx_fifo[s->rx_head];
    s->rx_head = (s->rx_head + 1) % s->fifo_depth;
    s->rx_count--;
    ssi_run(s);
    return v;
}

static uint64_t ssi_read(void *opaque, hwaddr addr, unsigned size)
{
    DWApbSSIState *s = opaque;
    hwaddr reg = addr & ~3ULL;
    uint32_t v = 0;

    if (reg >= DR0 && reg <= DR_END) {
        v = ssi_dr_read(s);
    } else {
        switch (reg) {
        case CTRLR0:
            v = s->ctrlr0;
            break;
        case CTRLR1:
            v = s->ctrlr1;
            break;
        case SSIENR:
            v = s->ssienr;
            break;
        case MWCR:
            v = s->mwcr;
            break;
        case SER:
            v = s->ser;
            break;
        case BAUDR:
            v = s->baudr;
            break;
        case TXFTLR:
            v = s->txftlr;
            break;
        case RXFTLR:
            v = s->rxftlr;
            break;
        case TXFLR:
            v = s->tx_count;
            break;
        case RXFLR:
            v = s->rx_count;
            break;
        case SR:
            v = (s->tx_count < s->fifo_depth ? SR_TFNF : 0) |
                (s->tx_count == 0 ? SR_TFE : 0) |
                (s->rx_count ? SR_RFNE : 0) |
                (s->rx_count == s->fifo_depth ? SR_RFF : 0) |
                (s->ssienr && s->ser && (s->tx_count || s->rx_pending) ?
                 SR_BUSY : 0);
            break;
        case IMR:
            v = s->imr;
            break;
        case ISR:
            v = ssi_risr(s) & s->imr;
            break;
        case RISR:
            v = ssi_risr(s);
            break;
        case TXOICR:
            v = !!(s->risr_sticky & INT_TXOI);
            s->risr_sticky &= ~INT_TXOI;
            break;
        case RXOICR:
            v = !!(s->risr_sticky & INT_RXOI);
            s->risr_sticky &= ~INT_RXOI;
            break;
        case RXUICR:
            v = !!(s->risr_sticky & INT_RXUI);
            s->risr_sticky &= ~INT_RXUI;
            break;
        case MSTICR:
            v = !!(s->risr_sticky & INT_MSTI);
            s->risr_sticky &= ~INT_MSTI;
            break;
        case ICR:
            v = !!(s->risr_sticky & (INT_TXOI | INT_RXOI | INT_RXUI |
                                     INT_MSTI));
            s->risr_sticky = 0;
            break;
        case DMACR:
            v = s->dmacr;
            break;
        case DMATDLR:
            v = s->dmatdlr;
            break;
        case DMARDLR:
            v = s->dmardlr;
            break;
        case IDR:
            v = s->ssi_id;
            break;
        case SSI_VERSION_ID:
            v = SSI_VERSION;
            break;
        case RX_SAMPLE_DLY:
            v = s->rx_sample_dly;
            break;
        case SPI_CTRLR0:
            v = s->spi_ctrlr0;
            break;
        default:
            qemu_log_mask(LOG_GUEST_ERROR, "dw-apb-ssi: read of unknown "
                          "register 0x%" HWADDR_PRIx "\n", addr);
            break;
        }
    }
    ssi_update(s);

    v >>= (addr & 3) * 8;
    if (size < 4) {
        v &= MAKE_64BIT_MASK(0, size * 8);
    }
    trace_dw_apb_ssi_read(addr, v);
    return v;
}

static void ssi_write(void *opaque, hwaddr addr, uint64_t val64,
                      unsigned size)
{
    DWApbSSIState *s = opaque;
    hwaddr reg = addr & ~3ULL;
    uint32_t v = val64;

    trace_dw_apb_ssi_write(addr, v);

    if (reg >= DR0 && reg <= DR_END) {
        ssi_dr_write(s, v);
        ssi_update(s);
        return;
    }

    switch (reg) {
    case CTRLR0:
        /*
         * with SSI_MAX_XFER_SIZE=32 the low DFS field is read-only zero;
         * FRF (bits 4-5) is read-only Motorola SPI on RP1, as read on a Pi 5
         */
        s->ctrlr0 = v & (s->dfs32 ? 0x01ffffc0 : 0x01ffffcf);
        break;
    case CTRLR1:
        s->ctrlr1 = v & 0xffff;
        break;
    case SSIENR:
        s->ssienr = v & 1;
        if (!s->ssienr) {
            ssi_flush(s);
            s->risr_sticky = 0;
        }
        break;
    case MWCR:
        s->mwcr = v & 7;
        break;
    case SER:
        s->ser = v & MAKE_64BIT_MASK(0, s->num_cs);
        break;
    case BAUDR:
        s->baudr = v & 0xfffe;
        break;
    case TXFTLR:
        s->txftlr = v & ssi_level_mask(s);
        break;
    case RXFTLR:
        s->rxftlr = v & ssi_level_mask(s);
        break;
    case IMR:
        s->imr = v & 0x3f;
        break;
    case DMACR:
        s->dmacr = v & 3;
        break;
    case DMATDLR:
        s->dmatdlr = v & ssi_level_mask(s);
        break;
    case DMARDLR:
        s->dmardlr = v & ssi_level_mask(s);
        break;
    case RX_SAMPLE_DLY:
        s->rx_sample_dly = v & 0xff;
        break;
    case SPI_CTRLR0:
        s->spi_ctrlr0 = v;
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "dw-apb-ssi: write to unknown or "
                      "read-only register 0x%" HWADDR_PRIx "\n", addr);
        break;
    }
    ssi_update(s);          /* chip-select changes before data moves */
    ssi_run(s);
    ssi_update(s);
}

static const MemoryRegionOps ssi_ops = {
    .read = ssi_read,
    .write = ssi_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 8,         /* split in two, as RP1 accepts */
    },
    .impl = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
};

static void ssi_reset_hold(Object *obj, ResetType type)
{
    DWApbSSIState *s = DW_APB_SSI(obj);

    s->ctrlr0 = s->dfs32 ? 0x00070000 : 0x7;
    s->ctrlr1 = 0;
    s->ssienr = 0;
    s->mwcr = 0;
    s->ser = 0;
    s->baudr = 0;
    s->txftlr = s->rxftlr = 0;
    s->imr = 0x3f;
    s->risr_sticky = 0;
    s->dmacr = 0;
    s->dmatdlr = s->dmardlr = 0;
    s->rx_sample_dly = 0;
    s->spi_ctrlr0 = 0;
    ssi_flush(s);
    /* all native chip selects idle (high) */
    s->cs_state = 0;
    for (unsigned i = 0; i < s->num_cs; i++) {
        qemu_set_irq(s->cs[i], 1);
    }
    ssi_update(s);
}

static void ssi_realize(DeviceState *dev, Error **errp)
{
    DWApbSSIState *s = DW_APB_SSI(dev);

    if (s->num_cs < 1 || s->num_cs > DW_APB_SSI_MAX_CS) {
        error_setg(errp, "dw-apb-ssi: num-cs must be 1..%d",
                   DW_APB_SSI_MAX_CS);
        return;
    }
    if (s->fifo_depth < 2 || s->fifo_depth > DW_APB_SSI_MAX_FIFO_DEPTH ||
        !is_power_of_2(s->fifo_depth)) {
        error_setg(errp, "dw-apb-ssi: fifo-depth must be a power of 2 in "
                   "2..%d", DW_APB_SSI_MAX_FIFO_DEPTH);
        return;
    }
    s->bus = ssi_create_bus(dev, s->bus_name);
    qdev_init_gpio_out_named(dev, s->cs, DW_APB_SSI_CS, s->num_cs);
    /* all chip selects idle (high) */
    s->cs_state = 0;
}

static void ssi_init(Object *obj)
{
    DWApbSSIState *s = DW_APB_SSI(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &ssi_ops, s, TYPE_DW_APB_SSI,
                          DW_APB_SSI_MMIO_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    qdev_init_gpio_out_named(DEVICE(obj), &s->dma_tx_req,
                             DW_APB_SSI_DMA_TX_REQ, 1);
    qdev_init_gpio_out_named(DEVICE(obj), &s->dma_rx_req,
                             DW_APB_SSI_DMA_RX_REQ, 1);
}

static const VMStateDescription vmstate_dw_apb_ssi = {
    .name = TYPE_DW_APB_SSI,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(ctrlr0, DWApbSSIState),
        VMSTATE_UINT32(ctrlr1, DWApbSSIState),
        VMSTATE_UINT32(ssienr, DWApbSSIState),
        VMSTATE_UINT32(mwcr, DWApbSSIState),
        VMSTATE_UINT32(ser, DWApbSSIState),
        VMSTATE_UINT32(baudr, DWApbSSIState),
        VMSTATE_UINT32(txftlr, DWApbSSIState),
        VMSTATE_UINT32(rxftlr, DWApbSSIState),
        VMSTATE_UINT32(imr, DWApbSSIState),
        VMSTATE_UINT32(risr_sticky, DWApbSSIState),
        VMSTATE_UINT32(dmacr, DWApbSSIState),
        VMSTATE_UINT32(dmatdlr, DWApbSSIState),
        VMSTATE_UINT32(dmardlr, DWApbSSIState),
        VMSTATE_UINT32(rx_sample_dly, DWApbSSIState),
        VMSTATE_UINT32(spi_ctrlr0, DWApbSSIState),
        VMSTATE_UINT32_ARRAY(tx_fifo, DWApbSSIState,
                             DW_APB_SSI_MAX_FIFO_DEPTH),
        VMSTATE_UINT32(tx_head, DWApbSSIState),
        VMSTATE_UINT32(tx_count, DWApbSSIState),
        VMSTATE_UINT32_ARRAY(rx_fifo, DWApbSSIState,
                             DW_APB_SSI_MAX_FIFO_DEPTH),
        VMSTATE_UINT32(rx_head, DWApbSSIState),
        VMSTATE_UINT32(rx_count, DWApbSSIState),
        VMSTATE_UINT32(rx_pending, DWApbSSIState),
        VMSTATE_BOOL(eeprom_cmd, DWApbSSIState),
        VMSTATE_BOOL(irq_level, DWApbSSIState),
        VMSTATE_BOOL(tx_req_level, DWApbSSIState),
        VMSTATE_BOOL(rx_req_level, DWApbSSIState),
        VMSTATE_UINT32(cs_state, DWApbSSIState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property ssi_properties[] = {
    DEFINE_PROP_UINT32("num-cs", DWApbSSIState, num_cs, 4),
    DEFINE_PROP_UINT32("fifo-depth", DWApbSSIState, fifo_depth, 64),
    DEFINE_PROP_BOOL("dfs32", DWApbSSIState, dfs32, true),
    DEFINE_PROP_UINT32("ssi-id", DWApbSSIState, ssi_id, 0),
    DEFINE_PROP_STRING("bus-name", DWApbSSIState, bus_name),
};

static void ssi_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "Synopsys DesignWare APB SSI (SPI master)";
    dc->realize = ssi_realize;
    dc->vmsd = &vmstate_dw_apb_ssi;
    rc->phases.hold = ssi_reset_hold;
    device_class_set_props(dc, ssi_properties);
}

static const TypeInfo ssi_info = {
    .name = TYPE_DW_APB_SSI,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(DWApbSSIState),
    .instance_init = ssi_init,
    .class_init = ssi_class_init,
};

static void ssi_register_types(void)
{
    type_register_static(&ssi_info);
}

type_init(ssi_register_types)
