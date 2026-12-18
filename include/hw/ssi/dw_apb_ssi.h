/*
 * Synopsys DesignWare APB SSI (DW_apb_ssi) SPI master model
 *
 * Copyright (c) 2026 QEMU raspi5b contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_SSI_DW_APB_SSI_H
#define HW_SSI_DW_APB_SSI_H

#include "hw/core/sysbus.h"
#include "hw/ssi/ssi.h"
#include "qom/object.h"

#define TYPE_DW_APB_SSI "dw-apb-ssi"
OBJECT_DECLARE_SIMPLE_TYPE(DWApbSSIState, DW_APB_SSI)

#define DW_APB_SSI_MAX_CS           16
#define DW_APB_SSI_MAX_FIFO_DEPTH   256
#define DW_APB_SSI_MMIO_SIZE        0x1000

/* Named GPIO outputs */
#define DW_APB_SSI_CS               "cs"            /* active low, num-cs */
#define DW_APB_SSI_DMA_TX_REQ       "dma-tx-req"
#define DW_APB_SSI_DMA_RX_REQ       "dma-rx-req"

struct DWApbSSIState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    qemu_irq cs[DW_APB_SSI_MAX_CS];
    qemu_irq dma_tx_req;
    qemu_irq dma_rx_req;
    SSIBus *bus;

    /* properties */
    uint32_t num_cs;
    uint32_t fifo_depth;
    bool dfs32;
    uint32_t ssi_id;
    char *bus_name;

    /* registers */
    uint32_t ctrlr0;
    uint32_t ctrlr1;
    uint32_t ssienr;
    uint32_t mwcr;
    uint32_t ser;
    uint32_t baudr;
    uint32_t txftlr;
    uint32_t rxftlr;
    uint32_t imr;
    uint32_t risr_sticky;
    uint32_t dmacr;
    uint32_t dmatdlr;
    uint32_t dmardlr;
    uint32_t rx_sample_dly;
    uint32_t spi_ctrlr0;

    /* FIFOs */
    uint32_t tx_fifo[DW_APB_SSI_MAX_FIFO_DEPTH];
    uint32_t tx_head;
    uint32_t tx_count;
    uint32_t rx_fifo[DW_APB_SSI_MAX_FIFO_DEPTH];
    uint32_t rx_head;
    uint32_t rx_count;

    /* receive-only / EEPROM-read frame counter */
    uint32_t rx_pending;
    bool eeprom_cmd;

    bool irq_level;
    bool tx_req_level;
    bool rx_req_level;
    uint32_t cs_state;          /* bit n = CS n asserted */
};

#endif
