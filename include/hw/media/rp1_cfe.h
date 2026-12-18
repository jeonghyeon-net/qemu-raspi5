/*
 * Raspberry Pi RP1 Camera Front End ("raspberrypi,rp1-cfe"): MIPI CSI-2
 * receiver (DW CSI-2 host + D-PHY), CSI2 DMA and the PiSP Front End
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MEDIA_RP1_CFE_H
#define HW_MEDIA_RP1_CFE_H

#include "hw/core/sysbus.h"
#include "hw/media/csi2.h"
#include "hw/media/pisp.h"
#include "qom/object.h"

#define TYPE_RP1_CFE "rp1-cfe"
OBJECT_DECLARE_SIMPLE_TYPE(RP1CFEState, RP1_CFE)

/* Offsets of the register blocks in the device's region */
#define RP1_CFE_CSI2_OFFSET     0x00000     /* CSI2 DMA */
#define RP1_CFE_DPHY_OFFSET     0x04000     /* DW CSI-2 host + D-PHY */
#define RP1_CFE_MIPICFG_OFFSET  0x10000     /* MIPI block config */
#define RP1_CFE_FE_OFFSET       0x14000     /* PiSP Front End */
#define RP1_CFE_SIZE            0x18000

/*
 * GPIO input (1 line): the DSI DMA interrupt of the DSI host sharing this
 * MIPI block (MIPICFG INTR bit 1)
 */
#define RP1_CFE_DSI_DMA_IRQ     "dsi-dma-irq"

#define RP1_CFE_NUM_CHANNELS    4
#define RP1_CFE_CSI2_REGS       (0x200 / 4)
#define RP1_CFE_DPHY_REGS       (0x200 / 4)
#define RP1_CFE_MIPICFG_REGS    (0x100 / 4)
#define RP1_CFE_FE_REGS         (0x40 / 4)

typedef struct RP1CFEChannel {
    bool armed;                 /* ADDR0 written since the last frame */
    uint64_t addr;              /* latched buffer */
    uint32_t stride;
    uint32_t length;
    uint32_t frames;
} RP1CFEChannel;

struct RP1CFEState {
    /*< private >*/
    SysBusDevice parent_obj;

    /*< public >*/
    MemoryRegion container;
    MemoryRegion csi2_mr;
    MemoryRegion dphy_mr;
    MemoryRegion mipicfg_mr;
    MemoryRegion fe_mr;
    MemoryRegion *dma_mr;
    AddressSpace dma_as;
    qemu_irq irq;

    uint32_t csi2[RP1_CFE_CSI2_REGS];
    RP1CFEChannel ch[RP1_CFE_NUM_CHANNELS];
    uint32_t dphy[RP1_CFE_DPHY_REGS];
    uint32_t mipicfg[RP1_CFE_MIPICFG_REGS];
    bool dsi_dma_irq;           /* input level, MIPICFG INTR bit 1 */

    /* PiSP FE */
    uint32_t fe[RP1_CFE_FE_REGS];
    PispFeConfig fe_cfg;        /* the registers at 0x40 */
    PispFeConfig fe_queued;
    bool fe_queued_valid;
    uint32_t fe_frames;

    /* scratch */
    uint16_t *img;
    size_t img_size;
    uint16_t *out;
    size_t out_size;
    uint8_t *line;
    size_t line_size;
};

/* Feed this receiver with the frames of CSI-2 source @sensor */
void rp1_cfe_connect_sensor(RP1CFEState *s, Object *sensor);

#endif /* HW_MEDIA_RP1_CFE_H */
