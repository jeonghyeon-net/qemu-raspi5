/*
 * BCM2712 SoC (Raspberry Pi 5) emulation
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_BCM2712_H
#define HW_ARM_BCM2712_H

#include "hw/core/sysbus.h"
#include "target/arm/cpu.h"
#include "hw/intc/arm_gic.h"
#include "hw/char/pl011.h"
#include "hw/timer/bcm2835_systmr.h"
#include "hw/misc/bcm2835_mbox.h"
#include "hw/misc/bcm2712_firmware.h"         /* fw */
#include "hw/arm/bcm2712_glue.h"             /* fw */
#include "hw/display/bcm2835_fb.h"
#include "hw/display/bcm2712_hdmi.h"
#include "hw/display/bcm2712_hvs.h"
#include "hw/i2c/brcmstb_i2c.h"
#include "hw/dma/bcm2712_dma40.h"
#include "hw/nvram/bcm2835_otp.h"
#include "hw/misc/bcm2838_rng200.h"
#include "hw/misc/bcm2835_powermgt.h"
#include "hw/misc/bcm2838_thermal.h"
#include "hw/sd/sdhci.h"
#include "hw/char/serial-mm.h"
#include "hw/core/split-irq.h"
#include "hw/misc/unimp.h"
#include "hw/pci-host/brcmstb_pcie.h"
#include "hw/intc/bcm2712_mip.h"
#include "hw/misc/brcmstb_reset.h"
#include "hw/display/bcm2712_v3d.h"
#include "hw/misc/rp1.h"
#include "hw/media/rp1_cfe.h"
#include "hw/media/pisp_be.h"
#include "hw/misc/bcm2712_hevc.h"
#include "qom/object.h"

#define TYPE_BCM2712 "bcm2712"
OBJECT_DECLARE_SIMPLE_TYPE(BCM2712State, BCM2712)

#define BCM2712_NCPUS           4

/* CPU physical address map (40-bit) */
#define BCM2712_AXI_BASE        0x1000000000ULL /* "axi" peripherals */
#define BCM2712_SOC_BASE        0x107c000000ULL /* "soc" peripherals */
#define BCM2712_SOC_CHILD(a)    (BCM2712_AXI_BASE + (a)) /* soc ranges */

#define BCM2712_GIC_BASE        0x107fff8000ULL
#define BCM2712_UART10_BASE     0x107d001000ULL
#define BCM2712_SYSTMR_BASE     0x107c003000ULL
#define BCM2712_MBOX_BASE       0x107c013800ULL /* regs at +0x80 */
#define BCM2712_PM_BASE         0x107d200000ULL
#define BCM2712_RNG_BASE        0x107d208000ULL
#define BCM2712_AVS_BASE        0x107d542000ULL
#define BCM2712_SDIO1_BASE      0x1000fff000ULL
#define BCM2712_SDIO1_CFG       0x1000fff400ULL
#define BCM2712_SDIO2_BASE      0x1001100000ULL
#define BCM2712_SDIO2_CFG       0x1001100400ULL
#define BCM2712_STEPPING_REG    0x1001504004ULL
#define BCM2712_HEVC_BASE       0x1000800000ULL /* "hevc" */
#define BCM2712_HEVC_INTC       0x1000840000ULL /* "intc" */
#define BCM2712_HEVC_IOMMU_SLOT 2               /* iommu2 @ 0x10_0000_5100 */
#define BCM2712_UARTA_BASE      0x107d50c000ULL /* BT UART (8250, bcm7271) */
#define BCM2712_PISPBE_BASE     0x1000880000ULL /* ISP back end */

/* PCIe root complexes: registers, and their outbound apertures */
#define BCM2712_NUM_PCIE        3
#define BCM2712_PCIE_BASE(n)    (0x1000100000ULL + (n) * 0x10000)
#define BCM2712_PCIE_MEM(n)     (0x1400000000ULL + (n) * 0x400000000ULL)
#define BCM2712_PCIE_MEM_SIZE   0x400000000ULL  /* 16 GiB */
#define BCM2712_PCIE_RESCAL     0x1000119500ULL
#define BCM2712_NUM_MIP         2
#define BCM2712_MIP_BASE(n)     (0x1000130000ULL + (n) * 0x1000)
#define BCM2712_RESET_BASE      0x1001504318ULL
#define BCM2712_V3D_HUB_BASE    0x1002000000ULL /* "hub" */
#define BCM2712_V3D_CORE_BASE   0x1002008000ULL /* "core0" */
#define BCM2712_V3D_SMS_BASE    0x1002030800ULL /* "sms" */
#define BCM2712_SPI_V3D_CORE    249
#define BCM2712_SPI_V3D_HUB     250
#define BCM2712_RESET_SIZE      0x30
/* brcmstb-reset lines of the PCIe bridges ("bridge" resets in the DT) */
#define BCM2712_RESET_PCIE_BRIDGE(n) (42 + (n))

/* GIC-400: 32 internal + SPIs. Highest SPI used by the DT is 276. */
#define BCM2712_GIC_NUM_SPIS    320

/* SPI numbers (GIC "interrupts = <0 N 4>") */
#define BCM2712_SPI_PMU(n)      (16 + (n))
#define BCM2712_SPI_MBOX        33
#define BCM2712_SPI_SYSTMR(n)   (64 + (n))
#define BCM2712_SPI_UART10_D0   120
#define BCM2712_SPI_UART10_C1   121
#define BCM2712_SPI_HEVC        98
#define BCM2712_SPI_SDIO1       273
#define BCM2712_SPI_SDIO2       274
#define BCM2712_SPI_MIP0_BASE   128     /* 128..191: MSIs from PCIe2 */
#define BCM2712_SPI_MIP1_BASE   247     /* + vector 8..15: from PCIe1 */
#define BCM2712_MIP1_FIRST_VECTOR 8
/* PCIe n: INTA..INTD, then "pcie" and "msi" */
#define BCM2712_SPI_PCIE_INTA(n) (209 + (n) * 10)
#define BCM2712_SPI_PCIE(n)     (213 + (n) * 10)
#define BCM2712_SPI_PCIE_MSI(n) (214 + (n) * 10)
#define BCM2712_SPI_UARTA       276
#define BCM2712_SPI_PISPBE      72

/* PPIs */
#define BCM2712_PPI_MAINT       9
#define BCM2712_PPI_HYPTIMER    10
#define BCM2712_PPI_VIRTTIMER   11
#define BCM2712_PPI_SECTIMER    13
#define BCM2712_PPI_PHYSTIMER   14

struct BCM2712State {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/

    ARMCPU cpu[BCM2712_NCPUS];
    GICState gic;

    PL011State uart10;
    SplitIRQ uart10_irq_split;
    BCM2835SystemTimerState systmr;
    BCM2835MboxState mbox;
    BCM2712FirmwareState property;  /* fw: Pi 5 firmware property channel */
    BCM2835FBState fb;
    BCM2835OTPState otp;
    BCM2838Rng200State rng;
    BCM2835PowerMgtState powermgt;
    Bcm2838ThermalState thermal;
    SDHCIState sdio1;
    SDHCIState sdio2;
    MemoryRegion sdhci_cqe[2];      /* their command queue engines */
    MemoryRegion sdhci_preset[2];   /* their Preset Value registers */
    BCM2712GlueState glue;          /* fw: GPIO/pinctrl/L2 intc/IOMMU/DMA */
    BrcmstbPCIeHostState pcie[BCM2712_NUM_PCIE];
    BCM2712MIPState mip[BCM2712_NUM_MIP];
    BrcmstbResetState reset;
    BrcmstbRescalState rescal;
    RP1State *rp1;             /* the south bridge, on PCIe2's bus */
    SerialMM uarta;            /* Bluetooth HCI UART */
    RP1CFEState cfe[2];        /* RP1 csi0/csi1 (CSI-2 + PiSP FE) */
    PispBeState pispbe;        /* ISP back end */
    BCM2712HVSState hvs;       /* HVS, pixel valves, MOP/MOPLET */
    BCM2712HDMIState hdmi[2];
    BCM2712HDMIHDState hdmi_hd;
    BrcmstbI2CState ddc[2];    /* HDMI DDC buses */
    BCM2712DMA40State dma40;   /* DMA channels 6-11 (HDMI audio) */
    BCM2712V3DState v3d;       /* V3D 7.1 GPU */
    BCM2712HevcState hevc;     /* HEVC decoder */

    MemoryRegion gpu_bus_mr;   /* VideoCore view of the bus (for mbox) */
    MemoryRegion mbox_mr;      /* mailbox channels */
    MemoryRegion ram_alias[4];
    MemoryRegion gpu_bus_alias;     /* fw: 0xC0000000 alias of the 1st GiB */
    MemoryRegion stepping_mr;

    /* properties */
    uint32_t enabled_cpus;
    uint32_t board_rev;
    uint32_t stepping;         /* 0xC1 or 0xD0 */
    char *command_line;
    uint32_t vcram_base;
    uint32_t vcram_size;
    bool rp1_preinit;          /* PCIe2 + RP1 as the firmware leaves them */
    char *audiodev;            /* audio backend of RP1's I2S blocks */
};

#endif /* HW_ARM_BCM2712_H */
