/*
 * Raspberry Pi RP1 south bridge (PCIe endpoint behind BCM2712 PCIe2)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_RP1_H
#define HW_MISC_RP1_H

#include "hw/pci/pci_device.h"
#include "hw/char/pl011.h"
#include "hw/net/cadence_gem.h"
#include "hw/i2c/designware_i2c.h"
#include "hw/usb/hcd-dwc3.h"
#include "hw/gpio/rp1_gpio.h"
#include "hw/dma/dw_axi_dmac.h"
#include "hw/audio/dw_i2s.h"
#include "hw/ssi/dw_apb_ssi.h"
#include "hw/misc/rp1_pio.h"
#include "hw/misc/rp1_pwm.h"
#include "hw/misc/unimp.h"
#include "qom/object.h"

#define TYPE_RP1 "rp1"
OBJECT_DECLARE_SIMPLE_TYPE(RP1State, RP1)

#define RP1_VENDOR_ID           0x1de4
#define RP1_DEVICE_ID           0x0001
#define RP1_REVISION            0           /* "rev 00" on C0 silicon */
#define RP1_C0_CHIP_ID          0x20001927

#define RP1_NUM_IRQS            61          /* RP1_INT_END, MSI-X vectors */
#define RP1_NUM_UARTS           6
#define RP1_NUM_I2C             7
#define RP1_NUM_USB             2
#define RP1_NUM_I2S             3
#define RP1_NUM_SPI             9           /* SPI0..8; SPI4/7 are slaves */

#define RP1_BAR0_SIZE           0x4000      /* MSI-X table + PBA */
#define RP1_BAR1_SIZE           0x400000    /* peripherals */
#define RP1_BAR2_SIZE           0x10000     /* shared SRAM */

/* Peripheral offsets inside BAR1 (include/dt-bindings/mfd/rp1.h) */
#define RP1_SYSINFO_BASE        0x000000
#define RP1_SYSCFG_BASE         0x008000
#define RP1_RESETS_BASE         0x014000
#define RP1_CLOCKS_BASE         0x018000
#define RP1_CLOCKS_SIZE         0x10038
#define RP1_UART_BASE(n)        (0x030000 + (n) * 0x4000)
#define RP1_SPI8_BASE           0x04c000
#define RP1_SPI_BASE(n)         (0x050000 + (n) * 0x4000) /* SPI0..7 */
#define RP1_I2C_BASE(n)         (0x070000 + (n) * 0x4000)
#define RP1_AUDIO_IN_BASE       0x090000
#define RP1_AUDIO_OUT_BASE      0x094000
#define RP1_PWM0_BASE           0x098000
#define RP1_PWM1_BASE           0x09c000
#define RP1_I2S_BASE(n)         (0x0a0000 + (n) * 0x4000)
#define RP1_ADC_BASE            0x0c8000
#define RP1_PIO_BASE            0x178000
#define RP1_IO_BANK_BASE        0x0d0000
#define RP1_SYS_RIO_BASE        0x0e0000
#define RP1_PADS_BASE           0x0f0000
#define RP1_ETH_BASE            0x100000
#define RP1_ETH_CFG_BASE        0x104000
#define RP1_PCIE_APBS_BASE      0x108000
#define RP1_CSI0_BASE           0x110000    /* MIPI0: CSI-2 + PiSP FE */
#define RP1_CSI1_BASE           0x128000    /* MIPI1 */
#define RP1_XOSC_BASE           0x150000
#define RP1_DMA_BASE            0x188000
#define RP1_USB_BASE(n)         (0x200000 + (n) * 0x100000)

/* RP1 interrupt sources (include/dt-bindings/mfd/rp1.h) */
#define RP1_INT_IO_BANK(n)      (n)
#define RP1_INT_AUDIO_IN        3
#define RP1_INT_AUDIO_OUT       4
#define RP1_INT_PWM0            5
#define RP1_INT_ETH             6
#define RP1_INT_I2C(n)          (7 + (n))
#define RP1_INT_I2S(n)          (14 + (n))
#define RP1_INT_SPI0_5(n)       (19 + (n))  /* SPI0..SPI5 */
#define RP1_INT_UART0           25
#define RP1_INT_USBHOST0_0      31
#define RP1_INT_USBHOST1_0      36
#define RP1_INT_DMA             40
#define RP1_INT_PWM1            41
#define RP1_INT_UART(n)         ((n) ? 41 + (n) : RP1_INT_UART0)
#define RP1_INT_MIPI0           47
#define RP1_INT_MIPI1           48
#define RP1_INT_PIO(n)          (50 + (n))
#define RP1_INT_ADC_FIFO        52
#define RP1_INT_SPI6            54
#define RP1_INT_SPI7            55
#define RP1_INT_SPI8            56
#define RP1_INT_SYSCFG          58

/*
 * RP1's own bus-master (DMA) view, a 40-bit address space:
 *   0x00_0000_0000 .. 0x7f_ffff_ffff  PCIe outbound, direct mapped (the
 *                                     host's RAM is at PCIe 0x10_xxxx_xxxx)
 *   0xc0_2000_0000                    shared SRAM (64 KiB)
 *   0xc0_4000_0000                    peripherals (BAR1 layout, 4 MiB)
 *   0xc0_4040_0000                    shared SRAM again (as the DT expects)
 */
#define RP1_DMA_PCIE_SIZE       0x8000000000ULL
#define RP1_DMA_SRAM_BASE       0xc020000000ULL
#define RP1_DMA_PERIPH_BASE     0xc040000000ULL
#define RP1_DMA_SPACE_SIZE      (1ULL << 40)

#define RP1_FW_SHMEM_OFFSET     0xff00      /* in SRAM */
#define RP1_FW_SHMEM_SIZE       0x100

#define RP1_SPI_MAX_CS          4

/*
 * Chip select k of SPI n as seen by a device on bus "rp1-spiN": the
 * header pin's level, or the controller's own CSn[k] while the pin is
 * switched to that SPI function (see rp1_spi_cs_update())
 */
typedef struct RP1SPIChipSelect {
    struct RP1State *rp1;
    int pin;                    /* GPIO carrying CSn[k], -1 if none */
    uint8_t funcsel;            /* its SPI function number */
    bool native;                /* the controller's CSn[k] output */
    bool pad;                   /* the pin's level */
    bool pad_connected;
    bool level;
    qemu_irq out;               /* the device's chip select input */
} RP1SPIChipSelect;

struct RP1State {
    /*< private >*/
    PCIDevice parent_obj;

    /*< public >*/
    MemoryRegion bar0;          /* MSI-X */
    MemoryRegion bar1;          /* peripheral container */
    MemoryRegion sram;          /* BAR2 */
    MemoryRegion dma_root;      /* RP1 bus-master view */
    MemoryRegion dma_pcie;      /* alias: outbound to PCIe */
    MemoryRegion dma_periph;    /* alias: own peripherals */
    MemoryRegion dma_sram[2];   /* aliases: shared SRAM */
    AddressSpace dma_as;

    MemoryRegion sysinfo_mr;
    MemoryRegion syscfg_mr;
    MemoryRegion clocks_mr;
    MemoryRegion apbs_mr;
    MemoryRegion adc_mr;
    MemoryRegion xosc_mr;
    MemoryRegion storage_mr[4]; /* RESETS, ETH_CFG */

    UnimplementedDeviceState periph;
    PL011State uart[RP1_NUM_UARTS];
    CadenceGEMState gem;
    DesignWareI2CState i2c[RP1_NUM_I2C];
    USBDWC3 usb[RP1_NUM_USB];
    RP1GPIOState gpio;
    DWAxiDMACState dmac;
    DWI2SState i2s[RP1_NUM_I2S];
    DWApbSSIState spi[RP1_NUM_SPI];     /* master instances only */
    RP1PIOState pio;
    RP1PWMState pwm[2];

    RP1SPIChipSelect spi_cs[RP1_NUM_SPI][RP1_SPI_MAX_CS];
    Notifier machine_done;

    char *audiodev;             /* for the I2S blocks */
    uint64_t i2s_sclk;          /* clk_i2s rate last given to I2S0 */

    QEMUBH *fw_bh;
    bool fw_busy;               /* a request is waiting for the PIO */

    /*
     * The Raspberry Pi 5 fan connector: PWM on GPIO45 (PWM1 channel 3),
     * tachometer on GPIO29 (two pulses a turn). The RP1 firmware counts
     * the tach pulses and leaves the speed in PWM1's CHAN2_PHASE, where
     * pwm-fan reads it (rpm-regmap/rpm-offset in the DT).
     */
    uint32_t fan_max_rpm;       /* property, 0 = no fan */
    uint32_t fan_rpm;           /* current speed of the rotor */
    uint32_t fan_measured_rpm;  /* what the firmware last measured */
    uint32_t fan_drive_avg;     /* the drive, averaged over some 15 s */
    uint32_t fan_pulses;        /* tach pulses in this window */
    bool fan_tach;              /* tach line level */
    int64_t fan_window_start;
    int64_t tach_next;
    QEMUTimer *fan_timer;       /* speed / measurement, every 100 ms */
    QEMUTimer *tach_timer;      /* tach edges */

    /* interrupt sources / MSI-X configuration (PCIE_APBS) */
    uint32_t msix_cfg[RP1_NUM_IRQS];
    bool level[RP1_NUM_IRQS];
    bool held[RP1_NUM_IRQS];
    bool intx;

    /* SYSCFG mailbox */
    uint32_t syscfg[0x40];
    /* register files */
    uint32_t clk[RP1_CLOCKS_SIZE / 4];
    uint32_t adc_cs;
    uint32_t adc_result;
    uint32_t adc_regs[0x30 / 4];
    uint32_t xosc[0x20 / 4];
    uint32_t storage[4][0x100 / 4];
};

/*
 * Map @mr at @bar1_offset in RP1's peripheral BAR (and so in RP1's own
 * DMA view at 0xc0_4000_0000 + @bar1_offset). The built-in placeholders
 * use priority 0 (the RAZ/WI background is at -1000): pass @priority >= 1
 * to replace one of them.
 */
void rp1_map_peripheral(RP1State *s, hwaddr bar1_offset, MemoryRegion *mr,
                        int priority);

/* Input line for RP1 interrupt source @source (0..60), level sensitive */
qemu_irq rp1_get_source_irq(RP1State *s, int source);

/* Root of RP1's bus-master address space, for a device's "dma" link */
MemoryRegion *rp1_get_dma_mr(RP1State *s);

/* SPI instance @n (0..8) if it is a modelled master, else NULL */
DWApbSSIState *rp1_get_spi(RP1State *s, int n);

/* GPIO pins 0..53: qdev named GPIOs on the RP1 device */
#define RP1_GPIO_IN_NAME        "rp1-gpio-in"
#define RP1_GPIO_OUT_NAME       "rp1-gpio-out"
qemu_irq rp1_gpio_in(RP1State *s, int pin);
void rp1_gpio_connect_out(RP1State *s, int pin, qemu_irq irq);

#endif /* HW_MISC_RP1_H */
