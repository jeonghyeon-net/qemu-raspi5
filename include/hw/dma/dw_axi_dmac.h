/*
 * Synopsys DesignWare AXI DMA Controller (DW_axi_dmac) model
 *
 * Copyright (c) 2026 QEMU raspi5b contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_DMA_DW_AXI_DMAC_H
#define HW_DMA_DW_AXI_DMAC_H

#include "hw/core/sysbus.h"
#include "system/memory.h"
#include "qom/object.h"

#define TYPE_DW_AXI_DMAC "dw-axi-dmac"
OBJECT_DECLARE_SIMPLE_TYPE(DWAxiDMACState, DW_AXI_DMAC)

#define DW_AXI_DMAC_MAX_CHANNELS    8
#define DW_AXI_DMAC_MAX_HS          64
#define DW_AXI_DMAC_MMIO_SIZE       0x1000

/*
 * Named GPIO inputs: hardware handshake request lines, one per handshake
 * interface number (RP1: see include/dt-bindings/mfd/rp1.h RP1_DMA_*).
 * Level sensitive; a peripheral keeps its line high while its FIFO needs
 * service ("dma_req").  The controller samples the level between bursts.
 */
#define DW_AXI_DMAC_DREQ "dreq"

/*
 * Named GPIO inputs: single-transfer requests ("dma_single"), one per
 * handshake interface.  When less than a burst is left in a block (the
 * "single transaction region") the controller serves either request line
 * one item at a time: a peripheral whose burst request needs a full burst
 * worth of FIFO data or space (e.g. RP1 PIO) raises dma_single as soon as
 * one item can move.  Peripherals that leave it unconnected get the tail
 * moved in one go on their burst request, as before.
 */
#define DW_AXI_DMAC_DREQ_SINGLE "dreq-single"

typedef struct DWAxiDMAChannel {
    /* architectural registers */
    uint64_t sar;
    uint64_t dar;
    uint64_t block_ts;
    uint64_t ctl;
    uint64_t cfg;
    uint64_t llp;
    uint64_t status;
    uint64_t swhssrc;
    uint64_t swhsdst;
    uint64_t axi_id;
    uint64_t axi_qos;
    uint64_t sstat;
    uint64_t dstat;
    uint64_t sstatar;
    uint64_t dstatar;
    uint32_t intstatus_ena;
    uint32_t intstatus;
    uint32_t intsignal_ena;

    /* channel enable / suspend state (from DMAC_CHEN) */
    bool enabled;
    bool susp_req;

    /* internal engine state */
    bool block_active;      /* a block has been loaded */
    bool susp_reported;
    uint64_t cur_lli;       /* address of the LLI being executed */
    uint64_t block_bytes;   /* total bytes in the current block */
    uint64_t bytes_done;    /* bytes moved so far in the current block */
} DWAxiDMAChannel;

struct DWAxiDMACState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUBH *bh;

    /* properties */
    MemoryRegion *dma_mr;
    uint32_t num_channels;
    uint32_t num_hs;
    uint32_t max_block_ts;

    AddressSpace dma_as;

    /* common registers */
    uint64_t cfg;
    uint64_t common_intstatus_ena;
    uint64_t common_intsignal_ena;
    uint64_t common_intstatus;

    /* hardware handshake request levels, bit n = handshake n */
    uint64_t dreq;
    uint64_t dreq_single;

    bool running;
    DWAxiDMAChannel ch[DW_AXI_DMAC_MAX_CHANNELS];
};

/*
 * Convenience wrapper: set the level of hardware handshake request @hs.
 * Equivalent to qemu_set_irq(qdev_get_gpio_in_named(dev, "dreq", hs), level).
 *
 * Safe to call from any context, including a peripheral's own MMIO handler:
 * when the controller is idle the transfer is deferred to a bottom half, so
 * the controller never re-enters the requesting peripheral.  While the
 * controller is running (i.e. the call comes from a peripheral access made
 * by the DMAC itself) the new level is picked up before the next burst.
 */
void dw_axi_dmac_request(DWAxiDMACState *s, unsigned hs, bool level);

#endif
