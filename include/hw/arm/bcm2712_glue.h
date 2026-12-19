/*
 * BCM2712 (Raspberry Pi 5) SoC glue: GPIO, pinctrl, L2 interrupt
 * controllers, IOMMU register stubs, legacy DMA and the board wiring of
 * the SoC's own GPIOs (SD card detect/power, ACT LED, power button,
 * RP1_RUN).
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_BCM2712_GLUE_H
#define HW_ARM_BCM2712_GLUE_H

#include "hw/core/sysbus.h"
#include "hw/gpio/brcmstb_gpio.h"
#include "hw/intc/brcmstb_l2_intc.h"
#include "hw/dma/bcm2835_dma.h"
#include "qemu/notify.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_BCM2712_GLUE "bcm2712-glue"
OBJECT_DECLARE_SIMPLE_TYPE(BCM2712GlueState, BCM2712_GLUE)

/* Window the glue's container covers: the whole 4 GiB "axi"+"soc" space */
#define BCM2712_GLUE_BASE           0x1000000000ULL
#define BCM2712_GLUE_SIZE           0x100000000ULL

#define BCM2712_GLUE_NUM_L2         7
/* Indices into l2[] of the controllers other SoC devices feed */
#define BCM2712_GLUE_L2_BSC         1       /* bsc-irq: ddc0/ddc1 */
#define BCM2712_GLUE_L2_AON_INTR    5       /* aon-intr: HDMI HPD/CEC */
#define BCM2712_GLUE_L2_DISP_INTR   6       /* disp-intr: HVS, MOP(LET) */
#define BCM2712_GLUE_IOMMU_SLOTS    32      /* 0x80-byte slots in 4 KiB */
#define BCM2712_GLUE_IOMMU_REGS     32
#define BCM2712_GLUE_PINCTRL_REGS   16
#define BCM2712_GLUE_NUM_XLAT       3       /* translating IOMMUs */
#define BCM2712_GLUE_DMA32_CHANS    6

/* Board wiring of the SoC GPIOs (Raspberry Pi 5 Model B) */
#define BCM2712_GIO_PWR_BUTTON      20      /* gio, active low */
#define BCM2712_AON_RP1_RUN         2       /* gio_aon */
#define BCM2712_AON_SD_IOVDD_SEL    3       /* gio_aon: 1 = 1.8 V */
#define BCM2712_AON_SD_PWR_ON       4       /* gio_aon */
#define BCM2712_AON_SD_CDET_N       5       /* gio_aon, active low */
#define BCM2712_AON_SD_FLG_N        6       /* gio_aon, active low */
#define BCM2712_AON_STAT_LED        9       /* gio_aon, ACT LED, active low */
#define BCM2712_AON_PMIC_INT        12      /* gio_aon, active low */

/*
 * A VideoCore-style IOMMU (iommu2/4/5, slot = (address & 0xfff) / 0x80)
 * as its clients see it: "view" is the address space they master, in
 * which the IOMMU translates through its page tables in RAM.
 */
typedef struct BCM2712GlueXlat {
    IOMMUMemoryRegion iommu;    /* DRAM addresses: translated */
    MemoryRegion sys_alias;     /* the rest (e.g. MSIs to the MIP) */
    MemoryRegion view;
    struct BCM2712GlueState *glue;
    unsigned slot;
} BCM2712GlueXlat;

#define TYPE_BCM2712_IOMMU_MEMORY_REGION "bcm2712-iommu-memory-region"

struct BCM2712GlueState {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/

    MemoryRegion container;

    BrcmstbGpioState gio;
    BrcmstbGpioState gio_aon;
    BrcmstbL2IntcState l2[BCM2712_GLUE_NUM_L2];

    MemoryRegion pinctrl_mr[2];
    uint32_t pinctrl_regs[2][BCM2712_GLUE_PINCTRL_REGS];

    MemoryRegion iommu_mr;
    uint32_t iommu_regs[BCM2712_GLUE_IOMMU_SLOTS][BCM2712_GLUE_IOMMU_REGS];
    BCM2712GlueXlat xlat[BCM2712_GLUE_NUM_XLAT];

    BCM2835DMAState dma32;
    MemoryRegion dma32_regs;    /* channels 0-5 of the legacy DMA block */
    MemoryRegion dma_view;      /* the 32-bit DMA masters' view of RAM */
    MemoryRegion dma_ram;
    MemoryRegion dma_alias[3];

    qemu_irq rp1_run;
    qemu_irq act_led_out;
    qemu_irq pwr_led_out;
    QEMUTimer *pwr_button_timer;
    Notifier powerdown;
    bool act_led;
    bool pwr_led;
    bool sd_power;
    bool sd_1v8;

    /* properties */
    uint32_t stepping;          /* 0xc1 or 0xd0 */
    bool sd_card_present;
    MemoryRegion *ram;
    DeviceState *gic;
};

/*
 * The address space a bus master behind IOMMU @slot (2: iommu2 at
 * 0x1000005100, the ISP back end and HEVC decoder; 4: iommu4, the HVS
 * and V3D;
 * 5: iommu5, RP1's masters behind PCIe2) masters; NULL for other slots.
 */
MemoryRegion *bcm2712_glue_iommu_dma_mr(BCM2712GlueState *s, unsigned slot);

#endif /* HW_ARM_BCM2712_GLUE_H */
