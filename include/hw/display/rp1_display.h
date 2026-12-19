/*
 * Raspberry Pi RP1 display outputs: MIPI DSI (x2), DPI and composite (VEC)
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_DISPLAY_RP1_DISPLAY_H
#define HW_DISPLAY_RP1_DISPLAY_H

#include "hw/core/sysbus.h"
#include "qemu/timer.h"
#include "ui/console.h"
#include "qom/object.h"

#define TYPE_RP1_DSI "rp1-dsi"
OBJECT_DECLARE_SIMPLE_TYPE(RP1DSIState, RP1_DSI)
#define TYPE_RP1_DPI "rp1-dpi"
OBJECT_DECLARE_SIMPLE_TYPE(RP1DPIState, RP1_DPI)
#define TYPE_RP1_VEC "rp1-vec"
OBJECT_DECLARE_SIMPLE_TYPE(RP1VECState, RP1_VEC)

/* Offsets in RP1's peripheral BAR (bcm2712-rpi-5-b.dts) */
#define RP1_MIPI_DMA_BASE(n)    (0x118000 + (n) * 0x18000)
#define RP1_MIPI_DSI_BASE(n)    (0x11c000 + (n) * 0x18000)
#define RP1_VIDEO_OUT_CFG_BASE  0x140000
#define RP1_VEC_BASE            0x144000
#define RP1_DPI_BASE            0x148000
#define RP1_INT_VIDEO_OUT       49

#define RP1_DISPLAY_REGS_SIZE   0x1000

/*
 * The scan-out engine shared by DPI, DSI (whose "DPI DMA" is the same
 * block) and, with another register layout, the VEC front end
 */
typedef enum RP1ScanoutKind {
    RP1_SCANOUT_DPI,            /* DPI and DSI DMA */
    RP1_SCANOUT_VEC,
} RP1ScanoutKind;

typedef struct RP1Scanout {
    RP1ScanoutKind kind;
    MemoryRegion iomem;
    QemuConsole *con;
    QEMUTimer *frame_timer;
    AddressSpace *dma_as;
    qemu_irq irq;               /* level: IRQ_FLAGS & IRQ_EN */
    void (*irq_changed)(void *opaque);
    void *opaque;
    const char *name;

    uint32_t regs[0x100 / 4];
    bool running;
    bool pending;               /* a DMA address was written */
    uint64_t pending_addr;
    uint64_t cur_addr;          /* frame being scanned out */
    uint32_t cur_stride;
    uint64_t prev_addr;         /* the field before it (interlace) */
    bool field_odd;
    bool blanked;               /* surface shows black */
    uint32_t brightness;        /* 0..255, the panel's backlight */
    bool hflip, vflip;          /* the panel mirrors the image */
} RP1Scanout;

/*
 * Synopsys DesignWare MIPI DSI host + RP1 DSI DMA.  The scan-out irq is the
 * DSI DMA interrupt; it goes to the MIPI block's MIPICFG, which rp1-cfe
 * models (RP1_CFE_DSI_DMA_IRQ).
 */
#define RP1_DSI_FIFO_WORDS      64

struct RP1DSIState {
    SysBusDevice parent_obj;

    MemoryRegion dsi_mr;
    RP1Scanout scanout;

    uint32_t dsi[0x200 / 4];
    uint32_t tx_fifo[RP1_DSI_FIFO_WORDS];
    uint32_t tx_len;
    uint8_t rx_fifo[RP1_DSI_FIFO_WORDS * 4];
    uint32_t rx_len, rx_pos;
    uint16_t max_return;

    /* properties */
    uint32_t index;
    MemoryRegion *dma_mr;
    Object *panel;              /* TYPE_MIPI_DSI_PERIPHERAL or NULL */
    bool lanes_warned;
};

/* DPI + the VIDEO_OUT_CFG block it shares with the VEC */
struct RP1DPIState {
    SysBusDevice parent_obj;

    MemoryRegion cfg_mr;
    RP1Scanout scanout;
    qemu_irq irq;
    uint32_t cfg[0x40 / 4];
    bool vec_irq;

    MemoryRegion *dma_mr;
};

struct RP1VECState {
    SysBusDevice parent_obj;

    RP1Scanout scanout;         /* its irq is the VEC's interrupt line */

    MemoryRegion *dma_mr;
};

/* Named GPIO inputs */
#define RP1_DPI_VEC_IRQ         "vec-irq"       /* RP1DPIState, 1 line */

/*
 * Raspberry Pi 7" Touch Display ATTINY88 MCU (regulator/backlight).  It
 * stands for the display on the DSI link (TYPE_MIPI_DSI_PERIPHERAL): the
 * TC358762 bridge it powers only needs its writes accepted.
 */
#define TYPE_RPI_TS_MCU "rpi-ts-mcu"

/* FocalTech FT5406 touch controller of the same display */
#define TYPE_FT5406 "ft5406"

#endif /* HW_DISPLAY_RP1_DISPLAY_H */
