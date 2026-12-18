/*
 * Raspberry Pi RP1 south bridge
 *
 * Copyright (c) 2026 A7om (MSI-X configuration and clock reset values,
 *                          after qemu-pi5 hw/misc/rp1.c)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * RP1 is a PCIe 2.0 x4 endpoint (1de4:0001, revision 2 = C0 silicon,
 * class 0x020000) behind the BCM2712's PCIe2 root complex. The PCI face
 * follows a capture from real hardware: PM at 0x40, PCIe endpoint at 0x70,
 * MSI-X at 0xb0 with 61 vectors (table at BAR0+0, PBA at BAR0+0x2000),
 * AER at 0x100, interrupt pin A. BAR0 is 16 KiB, BAR1 holds the 4 MiB of
 * peripherals and BAR2 the 64 KiB of shared SRAM.
 *
 * Peripherals in BAR1 (offsets as in include/dt-bindings/mfd/rp1.h):
 *   0x000000 SYSINFO      CHIP_ID 0x20001927, PLATFORM = ASIC
 *   0x008000 SYSCFG       doorbells to/from the RP1 firmware (rp1-mbox),
 *                         and the firmware itself: it answers requests in
 *                         the shared buffer at SRAM+0xff00 (rp1-fw)
 *   0x014000 RESETS       read/write storage
 *   0x018000 CLOCKS       clock manager + PLLs (clk-rp1): register file
 *                         seeded with the values the firmware leaves, PLLs
 *                         lock at once, the frequency counter is done
 *   0x030000 UART0..5     PL011
 *   0x070000 I2C0..6      DesignWare I2C
 *   0x098000 PWM0/1       read/write storage
 *   0x0c8000 ADC          rp1-adc: four inputs and the temperature sensor
 *   0x0d0000 GPIO         IO_BANK0..2, SYS_RIO0..2, PADS_BANK0..2
 *   0x100000 ETH          Cadence GEM, PHY at MDIO address 1
 *   0x104000 ETH_CFG      read/write storage
 *   0x108000 PCIE_APBS    per-source MSI-X configuration
 *   0x150000 XOSC         reports a stable crystal
 *   0x188000 DMA          DesignWare AXI DMAC placeholder: registers kept,
 *                         reset self-clears, channels never run
 *   0x200000 USBHOST0     DWC3 / xHCI
 *   0x300000 USBHOST1     DWC3 / xHCI
 *   the rest              RAZ/WI, logged with -d unimp
 *
 * The APB peripherals have atomic register aliases: +0x1000 XOR,
 * +0x2000 SET, +0x3000 CLR within each 16 KiB block. PCIE_APBS has its
 * set/clear views at +0x800/+0xc00 instead, as Linux and Circle use it.
 *
 * Interrupts: each of the 61 sources is a level. With MSI-X enabled, an
 * enabled source (MSIX_CFG.ENABLE) sends its vector when it rises; with
 * IACK_EN set it is then held off until software writes IACK, and sent
 * again if still asserted. With MSI-X disabled, INTA is the OR of the
 * enabled, asserted sources (bare-metal code such as Circle uses this).
 *
 * RP1's own bus masters (GEM, xHCI, DMA) see a 40-bit space: PCIe
 * outbound direct mapped from 0 (the host's RAM is at PCIe
 * 0x10_0000_0000 through the root complex's inbound window), shared SRAM
 * at 0xc0_2000_0000 and the peripherals at 0xc0_4000_0000.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/units.h"
#include "qemu/main-loop.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/rp1.h"
#include "hw/pci/msix.h"
#include "hw/pci/pcie.h"
#include "hw/pci/pci_ids.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "trace.h"
#include "rp1_clocks_reset.h"

#define RP1_MSIX_CAP            0xb0
#define RP1_PM_CAP              0x40
#define RP1_EXP_CAP             0x70
#define RP1_AER_CAP             0x100
#define RP1_MSIX_PBA            0x2000

/* PCIE_APBS */
#define APBS_MSIX_CFG(n)        (0x8 + 4 * (n))
#define APBS_INTSTATL           0x108
#define APBS_INTSTATH           0x10c
#define MSIX_CFG_ENABLE         BIT(0)
#define MSIX_CFG_TEST           BIT(1)
#define MSIX_CFG_IACK           BIT(2)
#define MSIX_CFG_IACK_EN        BIT(3)
#define MSIX_CFG_MASK           (MSIX_CFG_ENABLE | MSIX_CFG_TEST | \
                                 MSIX_CFG_IACK_EN)

/* SYSINFO */
#define SYSINFO_CHIP_ID         0x0
#define SYSINFO_PLATFORM        0x4
#define RP1_PLATFORM_ASIC       BIT(1)

/* SYSCFG (rp1-mailbox.c) */
#define SYSCFG_PROC_EVENTS      0x08
#define SYSCFG_HOST_EVENTS      0x0c
#define SYSCFG_HOST_EVENT_IRQ_EN 0x10
#define SYSCFG_HOST_EVENT_IRQ   0x14

/* RP1 firmware protocol (rp1-fw.c) */
#define RP1_FW_GET_FIRMWARE_VERSION 0x0001
#define RP1_FW_GET_FEATURE      0x0002
#define RP1_FW_EOPNOTSUPP       95

/* CLOCKS (clk-rp1.c), offsets from the clock manager's base */
#define CLK_PLL_SYS_CS          0x08000
#define CLK_PLL_AUDIO_CS        0x0c000
#define CLK_PLL_VIDEO_CS        0x10000
#define PLL_CS_LOCK             BIT(31)
#define PLL_PWR_PD              BIT(0)
#define CLK_FC0_STATUS          0x00234
#define CLK_FC0_RESULT          0x00238
#define FC0_STATUS_DONE         BIT(4)

/* ADC (rp1-adc.c) */
#define ADC_CS                  0x00
#define ADC_RESULT              0x04
#define ADC_FCS                 0x08
#define ADC_CS_EN               BIT(0)
#define ADC_CS_TS_EN            BIT(1)
#define ADC_CS_START_ONCE       BIT(2)
#define ADC_CS_START_MANY       BIT(3)
#define ADC_CS_READY            BIT(8)
#define ADC_CS_ERR              BIT(9)
#define ADC_CS_AINSEL_SHIFT     12
#define ADC_CS_AINSEL_MASK      (7 << ADC_CS_AINSEL_SHIFT)
#define ADC_FCS_EMPTY           BIT(8)

/* XOSC */
#define XOSC_STATUS             0x04
#define XOSC_STATUS_STABLE      BIT(31)
#define XOSC_STATUS_ENABLED     BIT(12)

/* DW AXI DMAC */
#define DMAC_CHEN               0x18
#define DMAC_CHEN_HI            0x1c
#define DMAC_RESET              0x58

/* Atomic register access types, by address bits 13:12 */
enum {
    RP1_RW_NORMAL,
    RP1_RW_XOR,
    RP1_RW_SET,
    RP1_RW_CLR,
};

static uint32_t rp1_atomic(uint32_t old, uint32_t value, unsigned type)
{
    switch (type) {
    case RP1_RW_XOR:
        return old ^ value;
    case RP1_RW_SET:
        return old | value;
    case RP1_RW_CLR:
        return old & ~value;
    default:
        return value;
    }
}

/*
 * Interrupt sources
 */

static bool rp1_source_active(RP1State *s, unsigned src)
{
    return s->level[src] || (s->msix_cfg[src] & MSIX_CFG_TEST);
}

static void rp1_update_intx(RP1State *s)
{
    PCIDevice *pdev = PCI_DEVICE(s);
    bool level = false;

    if (!msix_enabled(pdev)) {
        for (unsigned i = 0; i < RP1_NUM_IRQS; i++) {
            if ((s->msix_cfg[i] & MSIX_CFG_ENABLE) && rp1_source_active(s, i)) {
                level = true;
                break;
            }
        }
    }
    if (level != s->intx) {
        s->intx = level;
        trace_rp1_intx(level);
        pci_set_irq(pdev, level);
    }
}

static void rp1_send(RP1State *s, unsigned src)
{
    PCIDevice *pdev = PCI_DEVICE(s);

    if (!msix_enabled(pdev)) {
        return;
    }
    trace_rp1_msix(src, rp1_source_active(s, src), s->msix_cfg[src]);
    msix_notify(pdev, src);
    if (s->msix_cfg[src] & MSIX_CFG_IACK_EN) {
        s->held[src] = true;
    }
}

static void rp1_source_changed(RP1State *s, unsigned src, bool was_active)
{
    bool active = rp1_source_active(s, src);

    if (active && !was_active && (s->msix_cfg[src] & MSIX_CFG_ENABLE) &&
        !s->held[src]) {
        rp1_send(s, src);
    }
    rp1_update_intx(s);
}

static void rp1_set_source(void *opaque, int src, int level)
{
    RP1State *s = RP1(opaque);
    bool was_active = rp1_source_active(s, src);

    trace_rp1_source(src, level);
    s->level[src] = level;
    rp1_source_changed(s, src, was_active);
}

static void rp1_msix_cfg_write(RP1State *s, unsigned src, uint32_t value,
                               unsigned type)
{
    bool was_active = rp1_source_active(s, src);
    uint32_t old = s->msix_cfg[src];

    s->msix_cfg[src] = rp1_atomic(old, value & MSIX_CFG_MASK, type) &
                       MSIX_CFG_MASK;
    trace_rp1_cfg(src, s->msix_cfg[src]);

    if (type != RP1_RW_CLR && (value & MSIX_CFG_IACK)) {
        s->held[src] = false;
        if (rp1_source_active(s, src) &&
            (s->msix_cfg[src] & MSIX_CFG_ENABLE)) {
            rp1_send(s, src);
        }
    } else if (!(old & MSIX_CFG_ENABLE) &&
               (s->msix_cfg[src] & MSIX_CFG_ENABLE) &&
               rp1_source_active(s, src) && !s->held[src]) {
        rp1_send(s, src);
        was_active = true;
    }
    rp1_source_changed(s, src, was_active);
}

static uint64_t rp1_apbs_read(void *opaque, hwaddr addr, unsigned size)
{
    RP1State *s = RP1(opaque);
    hwaddr reg = addr & 0x3ff;
    uint64_t stat = 0;

    if (reg >= APBS_MSIX_CFG(0) && reg < APBS_MSIX_CFG(RP1_NUM_IRQS)) {
        return s->msix_cfg[(reg - APBS_MSIX_CFG(0)) / 4];
    }
    if (reg == APBS_INTSTATL || reg == APBS_INTSTATH) {
        for (unsigned i = 0; i < RP1_NUM_IRQS; i++) {
            if (rp1_source_active(s, i)) {
                stat |= BIT_ULL(i);
            }
        }
        return reg == APBS_INTSTATL ? (uint32_t)stat : stat >> 32;
    }
    qemu_log_mask(LOG_UNIMP, "rp1-pcie-apbs: read 0x%" HWADDR_PRIx "\n",
                  addr);
    return 0;
}

static void rp1_apbs_write(void *opaque, hwaddr addr, uint64_t value,
                           unsigned size)
{
    RP1State *s = RP1(opaque);
    hwaddr reg = addr & 0x3ff;
    unsigned type;

    /* +0x800 SET, +0xc00 CLR (Linux, Circle), or the usual APB aliases */
    switch (addr & 0x3c00) {
    case 0x0000:
        type = RP1_RW_NORMAL;
        break;
    case 0x0800:
    case 0x2000:
        type = RP1_RW_SET;
        break;
    case 0x0c00:
    case 0x3000:
        type = RP1_RW_CLR;
        break;
    case 0x1000:
        type = RP1_RW_XOR;
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "rp1-pcie-apbs: write to reserved "
                      "0x%" HWADDR_PRIx "\n", addr);
        return;
    }
    if (reg >= APBS_MSIX_CFG(0) && reg < APBS_MSIX_CFG(RP1_NUM_IRQS)) {
        rp1_msix_cfg_write(s, (reg - APBS_MSIX_CFG(0)) / 4, value, type);
        return;
    }
    qemu_log_mask(LOG_UNIMP, "rp1-pcie-apbs: write 0x%" HWADDR_PRIx
                  " = 0x%" PRIx64 "\n", addr, value);
}

static const MemoryRegionOps rp1_apbs_ops = {
    .read = rp1_apbs_read,
    .write = rp1_apbs_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/*
 * SYSINFO
 */

static uint64_t rp1_sysinfo_read(void *opaque, hwaddr addr, unsigned size)
{
    switch (addr & 0xfff) {
    case SYSINFO_CHIP_ID:
        return RP1_C0_CHIP_ID;
    case SYSINFO_PLATFORM:
        return RP1_PLATFORM_ASIC;
    }
    return 0;
}

static void rp1_sysinfo_write(void *opaque, hwaddr addr, uint64_t v,
                              unsigned size)
{
    qemu_log_mask(LOG_GUEST_ERROR, "rp1-sysinfo: write to read-only 0x%"
                  HWADDR_PRIx "\n", addr);
}

static const MemoryRegionOps rp1_sysinfo_ops = {
    .read = rp1_sysinfo_read,
    .write = rp1_sysinfo_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/*
 * SYSCFG: the host <-> RP1 firmware doorbells, and the firmware
 */

static void rp1_syscfg_update(RP1State *s)
{
    uint32_t pending = s->syscfg[SYSCFG_HOST_EVENTS / 4] &
                       s->syscfg[SYSCFG_HOST_EVENT_IRQ_EN / 4];

    rp1_set_source(s, RP1_INT_SYSCFG, pending != 0);
}

static void rp1_fw_bh(void *opaque)
{
    RP1State *s = RP1(opaque);
    uint8_t *shmem = memory_region_get_ram_ptr(&s->sram) + RP1_FW_SHMEM_OFFSET;
    uint32_t events = s->syscfg[SYSCFG_PROC_EVENTS / 4];
    uint32_t hdr, op, len, resp_len = 0;
    uint32_t resp[RP1_FW_SHMEM_SIZE / 4 - 1] = { 0 };

    if (!events) {
        return;
    }
    s->syscfg[SYSCFG_PROC_EVENTS / 4] = 0;

    /* Channel 0 (doorbell bit 0) is the firmware's */
    if (events & 1) {
        hdr = ldl_le_p(shmem);
        op = hdr >> 16;
        len = hdr & 0xffff;
        trace_rp1_mbox(hdr, op);

        switch (op) {
        case RP1_FW_GET_FIRMWARE_VERSION:
            /* A 160-bit build hash: "QEMU" and the chip id */
            resp[0] = 0x51454d55;
            resp[1] = RP1_C0_CHIP_ID;
            resp[2] = 0;
            resp[3] = 0;
            resp[4] = 0x00000001;
            resp_len = 20;
            break;
        case RP1_FW_GET_FEATURE:
            /*
             * No firmware features (PIO, ...) are emulated: op_base 0
             * tells the client the feature is not supported.
             */
            if (len < 4) {
                resp_len = (uint32_t)-EINVAL;
                break;
            }
            resp[0] = 0;
            resp[1] = 0;
            resp_len = 8;
            break;
        default:
            qemu_log_mask(LOG_UNIMP, "rp1-fw: unsupported op 0x%x\n", op);
            resp_len = (uint32_t)-RP1_FW_EOPNOTSUPP;
            break;
        }
        stl_le_p(shmem, resp_len);
        if (!(resp_len & 0x80000000)) {
            memcpy(shmem + 4, resp, resp_len);
        }
    }

    /* Ring the host's doorbell(s) back */
    s->syscfg[SYSCFG_HOST_EVENTS / 4] |= events;
    rp1_syscfg_update(s);
}

static uint64_t rp1_syscfg_read(void *opaque, hwaddr addr, unsigned size)
{
    RP1State *s = RP1(opaque);
    hwaddr reg = addr & 0xfff;

    if (reg == SYSCFG_HOST_EVENT_IRQ) {
        return s->syscfg[SYSCFG_HOST_EVENTS / 4] &
               s->syscfg[SYSCFG_HOST_EVENT_IRQ_EN / 4];
    }
    if (reg < sizeof(s->syscfg)) {
        return s->syscfg[reg / 4];
    }
    return 0;
}

static void rp1_syscfg_write(void *opaque, hwaddr addr, uint64_t value,
                             unsigned size)
{
    RP1State *s = RP1(opaque);
    hwaddr reg = addr & 0xfff;
    unsigned type = (addr >> 12) & 3;

    if (reg == SYSCFG_HOST_EVENT_IRQ || reg >= sizeof(s->syscfg)) {
        return;
    }
    s->syscfg[reg / 4] = rp1_atomic(s->syscfg[reg / 4], value, type);
    switch (reg) {
    case SYSCFG_PROC_EVENTS:
        if (s->syscfg[reg / 4]) {
            qemu_bh_schedule(s->fw_bh);
        }
        break;
    case SYSCFG_HOST_EVENTS:
    case SYSCFG_HOST_EVENT_IRQ_EN:
        rp1_syscfg_update(s);
        break;
    }
}

static const MemoryRegionOps rp1_syscfg_ops = {
    .read = rp1_syscfg_read,
    .write = rp1_syscfg_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/*
 * CLOCKS: clocks_main, clocks_video and the three PLLs, each a 16 KiB
 * block with atomic aliases
 */

static hwaddr rp1_clk_reg(hwaddr addr)
{
    return addr & ~(hwaddr)0x3000;
}

static uint64_t rp1_clk_read(void *opaque, hwaddr addr, unsigned size)
{
    RP1State *s = RP1(opaque);
    hwaddr reg = rp1_clk_reg(addr);
    uint32_t v;

    if (reg >= RP1_CLOCKS_SIZE) {
        return 0;
    }
    v = s->clk[reg / 4];
    switch (reg) {
    case CLK_PLL_SYS_CS:
    case CLK_PLL_AUDIO_CS:
    case CLK_PLL_VIDEO_CS:
        /* Locks at once while powered */
        v &= ~PLL_CS_LOCK;
        if (!(s->clk[reg / 4 + 1] & PLL_PWR_PD)) {
            v |= PLL_CS_LOCK;
        }
        break;
    case CLK_FC0_STATUS:
        v = FC0_STATUS_DONE;
        break;
    }
    return v;
}

static void rp1_clk_write(void *opaque, hwaddr addr, uint64_t value,
                          unsigned size)
{
    RP1State *s = RP1(opaque);
    hwaddr reg = rp1_clk_reg(addr);

    if (reg >= RP1_CLOCKS_SIZE) {
        return;
    }
    s->clk[reg / 4] = rp1_atomic(s->clk[reg / 4], value, (addr >> 12) & 3);
}

static const MemoryRegionOps rp1_clk_ops = {
    .read = rp1_clk_read,
    .write = rp1_clk_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/*
 * ADC: single conversions complete at once. Inputs 0-3 read ~0 V
 * (nothing on the fan connector's tach etc.), input 4 is the
 * temperature sensor: 0x340 is ~45 C with the 3.3 V reference.
 */

static uint32_t rp1_adc_sample(unsigned ch)
{
    static const uint16_t value[8] = { 0, 0, 0, 0, 0x340, 0, 0, 0 };

    return value[ch & 7];
}

static uint64_t rp1_adc_read(void *opaque, hwaddr addr, unsigned size)
{
    RP1State *s = RP1(opaque);
    hwaddr reg = addr & 0xfff;

    switch (reg) {
    case ADC_CS:
        return s->adc_cs | ADC_CS_READY;
    case ADC_RESULT:
        return s->adc_result;
    case ADC_FCS:
        return s->adc_regs[reg / 4] | ADC_FCS_EMPTY;
    }
    if (reg < sizeof(s->adc_regs)) {
        return s->adc_regs[reg / 4];
    }
    return 0;
}

static void rp1_adc_write(void *opaque, hwaddr addr, uint64_t value,
                          unsigned size)
{
    RP1State *s = RP1(opaque);
    hwaddr reg = addr & 0xfff;
    unsigned type = (addr >> 12) & 3;

    switch (reg) {
    case ADC_CS:
        s->adc_cs = rp1_atomic(s->adc_cs, value, type) & ~ADC_CS_READY;
        if (s->adc_cs & (ADC_CS_START_ONCE | ADC_CS_START_MANY)) {
            s->adc_result = rp1_adc_sample(
                (s->adc_cs & ADC_CS_AINSEL_MASK) >> ADC_CS_AINSEL_SHIFT);
            s->adc_cs &= ~(ADC_CS_START_ONCE | ADC_CS_ERR);
        }
        return;
    case ADC_RESULT:
        return;
    }
    if (reg < sizeof(s->adc_regs)) {
        s->adc_regs[reg / 4] = rp1_atomic(s->adc_regs[reg / 4], value, type);
    }
}

static const MemoryRegionOps rp1_adc_ops = {
    .read = rp1_adc_read,
    .write = rp1_adc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/*
 * XOSC: the crystal oscillator is enabled and stable
 */

static uint64_t rp1_xosc_read(void *opaque, hwaddr addr, unsigned size)
{
    RP1State *s = RP1(opaque);
    hwaddr reg = addr & 0xfff;

    if (reg == XOSC_STATUS) {
        return XOSC_STATUS_STABLE | XOSC_STATUS_ENABLED;
    }
    return reg < sizeof(s->xosc) ? s->xosc[reg / 4] : 0;
}

static void rp1_xosc_write(void *opaque, hwaddr addr, uint64_t value,
                           unsigned size)
{
    RP1State *s = RP1(opaque);
    hwaddr reg = addr & 0xfff;

    if (reg < sizeof(s->xosc)) {
        s->xosc[reg / 4] = rp1_atomic(s->xosc[reg / 4], value,
                                      (addr >> 12) & 3);
    }
}

static const MemoryRegionOps rp1_xosc_ops = {
    .read = rp1_xosc_read,
    .write = rp1_xosc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/*
 * DW AXI DMAC placeholder: the registers keep what is written, a
 * DMAC_RESET clears them and self-clears, and channels are never seen
 * enabled. A real model can replace it with rp1_map_peripheral().
 */

static uint64_t rp1_dma_read(void *opaque, hwaddr addr, unsigned size)
{
    RP1State *s = RP1(opaque);

    switch (addr) {
    case DMAC_CHEN:
    case DMAC_CHEN_HI:
    case DMAC_RESET:
        return 0;
    }
    return addr < sizeof(s->dma_regs) ? s->dma_regs[addr / 4] : 0;
}

static void rp1_dma_write(void *opaque, hwaddr addr, uint64_t value,
                          unsigned size)
{
    RP1State *s = RP1(opaque);

    if (addr == DMAC_RESET) {
        if (value & 1) {
            memset(s->dma_regs, 0, sizeof(s->dma_regs));
        }
        return;
    }
    if (addr < sizeof(s->dma_regs)) {
        s->dma_regs[addr / 4] = value;
    }
}

static const MemoryRegionOps rp1_dma_ops = {
    .read = rp1_dma_read,
    .write = rp1_dma_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

/*
 * Plain read/write storage with atomic aliases (RESETS, PWM, ETH_CFG)
 */

static uint64_t rp1_storage_read(void *opaque, hwaddr addr, unsigned size)
{
    uint32_t *regs = opaque;
    hwaddr reg = addr & 0xfff;

    return reg < 0x100 ? regs[reg / 4] : 0;
}

static void rp1_storage_write(void *opaque, hwaddr addr, uint64_t value,
                              unsigned size)
{
    uint32_t *regs = opaque;
    hwaddr reg = addr & 0xfff;

    if (reg < 0x100) {
        regs[reg / 4] = rp1_atomic(regs[reg / 4], value, (addr >> 12) & 3);
    }
}

static const MemoryRegionOps rp1_storage_ops = {
    .read = rp1_storage_read,
    .write = rp1_storage_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static const struct {
    const char *name;
    hwaddr base;
} rp1_storage_blocks[4] = {
    { "rp1-resets", RP1_RESETS_BASE },
    { "rp1-pwm0", RP1_PWM0_BASE },
    { "rp1-pwm1", RP1_PWM1_BASE },
    { "rp1-eth-cfg", RP1_ETH_CFG_BASE },
};

/*
 * Public interface
 */

void rp1_map_peripheral(RP1State *s, hwaddr bar1_offset, MemoryRegion *mr,
                        int priority)
{
    memory_region_add_subregion_overlap(&s->bar1, bar1_offset, mr, priority);
}

qemu_irq rp1_get_source_irq(RP1State *s, int source)
{
    assert(source >= 0 && source < RP1_NUM_IRQS);
    return qdev_get_gpio_in_named(DEVICE(s), "rp1-irq", source);
}

MemoryRegion *rp1_get_dma_mr(RP1State *s)
{
    return &s->dma_root;
}

qemu_irq rp1_gpio_in(RP1State *s, int pin)
{
    return qdev_get_gpio_in_named(DEVICE(s), RP1_GPIO_IN_NAME, pin);
}

void rp1_gpio_connect_out(RP1State *s, int pin, qemu_irq irq)
{
    qdev_connect_gpio_out_named(DEVICE(s), RP1_GPIO_OUT_NAME, pin, irq);
}

/*
 * PCI
 */

/*
 * Bare-metal code (Circle) may leave BAR0 and BAR1 at the same address:
 * the peripherals must win, so BAR0 stops decoding while they overlap.
 */
static void rp1_update_bar_overlap(RP1State *s)
{
    PCIDevice *pdev = PCI_DEVICE(s);
    pcibus_t b0 = pdev->io_regions[0].addr;
    pcibus_t b1 = pdev->io_regions[1].addr;
    bool overlap = b0 != PCI_BAR_UNMAPPED && b1 != PCI_BAR_UNMAPPED &&
                   b0 < b1 + RP1_BAR1_SIZE && b1 < b0 + RP1_BAR0_SIZE;

    memory_region_set_enabled(&s->bar0, !overlap);
}

static void rp1_write_config(PCIDevice *pdev, uint32_t addr, uint32_t val,
                             int len)
{
    RP1State *s = RP1(pdev);

    pci_default_write_config(pdev, addr, val, len);
    rp1_update_bar_overlap(s);
    rp1_update_intx(s);
}

static bool rp1_realize_children(RP1State *s, Error **errp)
{
    DeviceState *gem = DEVICE(&s->gem);
    SysBusDevice *sbd;
    int i;

    /* Background: everything not modelled reads as zero */
    qdev_prop_set_string(DEVICE(&s->periph), "name", "rp1-periph");
    qdev_prop_set_uint64(DEVICE(&s->periph), "size", RP1_BAR1_SIZE);
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->periph), errp)) {
        return false;
    }
    memory_region_add_subregion_overlap(&s->bar1, 0,
        sysbus_mmio_get_region(SYS_BUS_DEVICE(&s->periph), 0), -1000);

    for (i = 0; i < RP1_NUM_UARTS; i++) {
        sbd = SYS_BUS_DEVICE(&s->uart[i]);
        if (!sysbus_realize(sbd, errp)) {
            return false;
        }
        rp1_map_peripheral(s, RP1_UART_BASE(i),
                           sysbus_mmio_get_region(sbd, 0), 0);
        sysbus_connect_irq(sbd, 0, rp1_get_source_irq(s, RP1_INT_UART(i)));
    }

    for (i = 0; i < RP1_NUM_I2C; i++) {
        sbd = SYS_BUS_DEVICE(&s->i2c[i]);
        if (!sysbus_realize(sbd, errp)) {
            return false;
        }
        rp1_map_peripheral(s, RP1_I2C_BASE(i),
                           sysbus_mmio_get_region(sbd, 0), 0);
        sysbus_connect_irq(sbd, 0, rp1_get_source_irq(s, RP1_INT_I2C(i)));
        /*
         * designware-i2c names every bus "i2c-bus"; give them unique,
         * predictable names so that -device ...,bus=rp1-i2cN works.
         */
        g_free(BUS(s->i2c[i].bus)->name);
        BUS(s->i2c[i].bus)->name = g_strdup_printf("rp1-i2c%d", i);
    }

    /* Ethernet: a BCM54213PE at MDIO address 1 on the real board */
    qdev_prop_set_uint8(gem, "phy-addr", 1);
    object_property_set_link(OBJECT(gem), "dma", OBJECT(&s->dma_root),
                             &error_abort);
    sbd = SYS_BUS_DEVICE(gem);
    if (!sysbus_realize(sbd, errp)) {
        return false;
    }
    rp1_map_peripheral(s, RP1_ETH_BASE, sysbus_mmio_get_region(sbd, 0), 0);
    sysbus_connect_irq(sbd, 0, rp1_get_source_irq(s, RP1_INT_ETH));

    /* USB: two DWC3 controllers in host mode */
    for (i = 0; i < RP1_NUM_USB; i++) {
        Object *usb = OBJECT(&s->usb[i]);

        object_property_set_link(OBJECT(&s->usb[i].sysbus_xhci), "dma",
                                 OBJECT(&s->dma_root), &error_abort);
        qdev_prop_set_uint32(DEVICE(&s->usb[i].sysbus_xhci), "p2", 4);
        qdev_prop_set_uint32(DEVICE(&s->usb[i].sysbus_xhci), "p3", 4);
        /* must be set explicitly: the sysbus-xhci defaults do not stick */
        qdev_prop_set_uint32(DEVICE(&s->usb[i].sysbus_xhci), "intrs", 1);
        qdev_prop_set_uint32(DEVICE(&s->usb[i].sysbus_xhci), "slots", 32);
        /* DWC3 latches ERSTBA on the low write; Linux writes it hi-then-lo */
        qdev_prop_set_bit(DEVICE(&s->usb[i].sysbus_xhci), "erstba-lo-latch",
                          true);
        if (!sysbus_realize(SYS_BUS_DEVICE(usb), errp)) {
            return false;
        }
        rp1_map_peripheral(s, RP1_USB_BASE(i),
                           sysbus_mmio_get_region(SYS_BUS_DEVICE(usb), 0), 0);
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->usb[i].sysbus_xhci), 0,
                           rp1_get_source_irq(s, i ? RP1_INT_USBHOST1_0
                                                   : RP1_INT_USBHOST0_0));
    }

    /* GPIO */
    sbd = SYS_BUS_DEVICE(&s->gpio);
    if (!sysbus_realize(sbd, errp)) {
        return false;
    }
    rp1_map_peripheral(s, RP1_IO_BANK_BASE, sysbus_mmio_get_region(sbd, 0), 0);
    rp1_map_peripheral(s, RP1_SYS_RIO_BASE, sysbus_mmio_get_region(sbd, 1), 0);
    rp1_map_peripheral(s, RP1_PADS_BASE, sysbus_mmio_get_region(sbd, 2), 0);
    for (i = 0; i < RP1_GPIO_NUM_BANKS; i++) {
        sysbus_connect_irq(sbd, i, rp1_get_source_irq(s, RP1_INT_IO_BANK(i)));
    }
    return true;
}

static void rp1_realize(PCIDevice *pdev, Error **errp)
{
    RP1State *s = RP1(pdev);
    Object *obj = OBJECT(s);
    int i;

    pci_config_set_interrupt_pin(pdev->config, 1);

    memory_region_init(&s->bar0, obj, "rp1-bar0", RP1_BAR0_SIZE);
    memory_region_init(&s->bar1, obj, "rp1-bar1", RP1_BAR1_SIZE);
    if (!memory_region_init_ram(&s->sram, obj, "rp1-sram", RP1_BAR2_SIZE,
                                errp)) {
        return;
    }

    if (pci_pm_init(pdev, RP1_PM_CAP, errp) < 0) {
        return;
    }
    if (pcie_endpoint_cap_init(pdev, RP1_EXP_CAP) < 0) {
        error_setg(errp, "rp1: failed to add the PCIe capability");
        return;
    }
    pcie_cap_fill_link_ep_usp(pdev, QEMU_PCI_EXP_LNK_X4,
                              QEMU_PCI_EXP_LNK_5GT, false);
    if (msix_init(pdev, RP1_NUM_IRQS, &s->bar0, 0, 0, &s->bar0, 0,
                  RP1_MSIX_PBA, RP1_MSIX_CAP, errp) < 0) {
        return;
    }
    for (i = 0; i < RP1_NUM_IRQS; i++) {
        msix_vector_use(pdev, i);
    }
    if (pcie_aer_init(pdev, PCI_ERR_VER, RP1_AER_CAP, PCI_ERR_SIZEOF,
                      errp) < 0) {
        return;
    }

    /* Register blocks */
    memory_region_init_io(&s->sysinfo_mr, obj, &rp1_sysinfo_ops, s,
                          "rp1-sysinfo", 0x4000);
    rp1_map_peripheral(s, RP1_SYSINFO_BASE, &s->sysinfo_mr, 0);
    memory_region_init_io(&s->syscfg_mr, obj, &rp1_syscfg_ops, s,
                          "rp1-syscfg", 0x4000);
    rp1_map_peripheral(s, RP1_SYSCFG_BASE, &s->syscfg_mr, 0);
    memory_region_init_io(&s->clocks_mr, obj, &rp1_clk_ops, s,
                          "rp1-clocks", 0x14000);
    rp1_map_peripheral(s, RP1_CLOCKS_BASE, &s->clocks_mr, 0);
    memory_region_init_io(&s->apbs_mr, obj, &rp1_apbs_ops, s,
                          "rp1-pcie-apbs", 0x4000);
    rp1_map_peripheral(s, RP1_PCIE_APBS_BASE, &s->apbs_mr, 0);
    memory_region_init_io(&s->adc_mr, obj, &rp1_adc_ops, s, "rp1-adc",
                          0x4000);
    rp1_map_peripheral(s, RP1_ADC_BASE, &s->adc_mr, 0);
    memory_region_init_io(&s->xosc_mr, obj, &rp1_xosc_ops, s, "rp1-xosc",
                          0x4000);
    rp1_map_peripheral(s, RP1_XOSC_BASE, &s->xosc_mr, 0);
    memory_region_init_io(&s->dma_stub_mr, obj, &rp1_dma_ops, s,
                          "rp1-dma-stub", 0x1000);
    rp1_map_peripheral(s, RP1_DMA_BASE, &s->dma_stub_mr, 0);
    for (i = 0; i < ARRAY_SIZE(rp1_storage_blocks); i++) {
        memory_region_init_io(&s->storage_mr[i], obj, &rp1_storage_ops,
                              s->storage[i], rp1_storage_blocks[i].name,
                              0x4000);
        rp1_map_peripheral(s, rp1_storage_blocks[i].base, &s->storage_mr[i],
                           0);
    }

    /* RP1's own bus-master view */
    memory_region_init(&s->dma_root, obj, "rp1-dma", RP1_DMA_SPACE_SIZE);
    memory_region_init_alias(&s->dma_pcie, obj, "rp1-dma-pcie",
                             &pdev->bus_master_container_region, 0,
                             RP1_DMA_PCIE_SIZE);
    memory_region_add_subregion(&s->dma_root, 0, &s->dma_pcie);
    memory_region_init_alias(&s->dma_periph, obj, "rp1-dma-periph",
                             &s->bar1, 0, RP1_BAR1_SIZE);
    memory_region_add_subregion(&s->dma_root, RP1_DMA_PERIPH_BASE,
                                &s->dma_periph);
    memory_region_init_alias(&s->dma_sram[0], obj, "rp1-dma-sram",
                             &s->sram, 0, RP1_BAR2_SIZE);
    memory_region_add_subregion(&s->dma_root, RP1_DMA_SRAM_BASE,
                                &s->dma_sram[0]);
    memory_region_init_alias(&s->dma_sram[1], obj, "rp1-dma-sram-hi",
                             &s->sram, 0, RP1_BAR2_SIZE);
    memory_region_add_subregion(&s->dma_root,
                                RP1_DMA_PERIPH_BASE + RP1_BAR1_SIZE,
                                &s->dma_sram[1]);
    address_space_init(&s->dma_as, &s->dma_root, "rp1-dma");

    s->fw_bh = qemu_bh_new_guarded(rp1_fw_bh, s,
                                   &DEVICE(s)->mem_reentrancy_guard);

    if (!rp1_realize_children(s, errp)) {
        return;
    }

    pci_register_bar(pdev, 0, PCI_BASE_ADDRESS_SPACE_MEMORY, &s->bar0);
    pci_register_bar(pdev, 1, PCI_BASE_ADDRESS_SPACE_MEMORY, &s->bar1);
    pci_register_bar(pdev, 2, PCI_BASE_ADDRESS_SPACE_MEMORY, &s->sram);
}

static void rp1_exit(PCIDevice *pdev)
{
    RP1State *s = RP1(pdev);

    qemu_bh_delete(s->fw_bh);
    msix_uninit(pdev, &s->bar0, &s->bar0);
}

static void rp1_reset_hold(Object *obj, ResetType type)
{
    RP1State *s = RP1(obj);

    memset(s->clk, 0, sizeof(s->clk));
    for (unsigned i = 0; i < ARRAY_SIZE(rp1_clocks_reset); i++) {
        s->clk[rp1_clocks_reset[i].offset / 4] = rp1_clocks_reset[i].value;
    }
    memset(s->msix_cfg, 0, sizeof(s->msix_cfg));
    memset(s->held, 0, sizeof(s->held));
    memset(s->syscfg, 0, sizeof(s->syscfg));
    memset(s->xosc, 0, sizeof(s->xosc));
    memset(s->dma_regs, 0, sizeof(s->dma_regs));
    memset(s->storage, 0, sizeof(s->storage));
    memset(s->adc_regs, 0, sizeof(s->adc_regs));
    s->adc_cs = 0;
    s->adc_result = 0;
    memory_region_set_enabled(&s->bar0, true);
    s->intx = false;
    pci_set_irq(PCI_DEVICE(s), 0);
}

static void rp1_init(Object *obj)
{
    RP1State *s = RP1(obj);
    int i;

    object_initialize_child(obj, "periph", &s->periph,
                            TYPE_UNIMPLEMENTED_DEVICE);
    for (i = 0; i < RP1_NUM_UARTS; i++) {
        g_autofree char *name = g_strdup_printf("uart%d", i);

        object_initialize_child(obj, name, &s->uart[i], TYPE_PL011);
    }
    for (i = 0; i < RP1_NUM_I2C; i++) {
        g_autofree char *name = g_strdup_printf("i2c%d", i);

        object_initialize_child(obj, name, &s->i2c[i], TYPE_DESIGNWARE_I2C);
    }
    object_initialize_child(obj, "eth", &s->gem, TYPE_CADENCE_GEM);
    for (i = 0; i < RP1_NUM_USB; i++) {
        g_autofree char *name = g_strdup_printf("usb%d", i);

        object_initialize_child(obj, name, &s->usb[i], TYPE_USB_DWC3);
    }
    object_initialize_child(obj, "gpio", &s->gpio, TYPE_RP1_GPIO);

    qdev_init_gpio_in_named(DEVICE(s), rp1_set_source, "rp1-irq",
                            RP1_NUM_IRQS);
    qdev_pass_gpios(DEVICE(&s->gpio), DEVICE(s), RP1_GPIO_IN_NAME);
    qdev_pass_gpios(DEVICE(&s->gpio), DEVICE(s), RP1_GPIO_OUT_NAME);
}

static int rp1_post_load(void *opaque, int version_id)
{
    rp1_update_bar_overlap(RP1(opaque));
    return 0;
}

static const VMStateDescription vmstate_rp1 = {
    .name = TYPE_RP1,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = rp1_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_PCI_DEVICE(parent_obj, RP1State),
        VMSTATE_MSIX(parent_obj, RP1State),
        VMSTATE_UINT32_ARRAY(msix_cfg, RP1State, RP1_NUM_IRQS),
        VMSTATE_BOOL_ARRAY(level, RP1State, RP1_NUM_IRQS),
        VMSTATE_BOOL_ARRAY(held, RP1State, RP1_NUM_IRQS),
        VMSTATE_BOOL(intx, RP1State),
        VMSTATE_UINT32_ARRAY(syscfg, RP1State, 0x40),
        VMSTATE_UINT32_ARRAY(clk, RP1State, RP1_CLOCKS_SIZE / 4),
        VMSTATE_UINT32(adc_cs, RP1State),
        VMSTATE_UINT32(adc_result, RP1State),
        VMSTATE_UINT32_ARRAY(adc_regs, RP1State, 0x30 / 4),
        VMSTATE_UINT32_ARRAY(xosc, RP1State, 0x20 / 4),
        VMSTATE_UINT32_ARRAY(dma_regs, RP1State, 0x1000 / 4),
        VMSTATE_UINT32_2DARRAY(storage, RP1State, 4, 0x100 / 4),
        VMSTATE_END_OF_LIST()
    },
};

static void rp1_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    k->realize = rp1_realize;
    k->exit = rp1_exit;
    k->config_write = rp1_write_config;
    k->vendor_id = RP1_VENDOR_ID;
    k->device_id = RP1_DEVICE_ID;
    k->revision = RP1_REVISION;
    k->class_id = PCI_CLASS_NETWORK_ETHERNET;
    rc->phases.hold = rp1_reset_hold;
    dc->desc = "Raspberry Pi RP1 south bridge";
    dc->vmsd = &vmstate_rp1;
    /* Reason: wired up by the BCM2712 SoC (chardevs, NIC, GPIO lines) */
    dc->user_creatable = false;
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
}

static const TypeInfo rp1_types[] = {
    {
        .name           = TYPE_RP1,
        .parent         = TYPE_PCI_DEVICE,
        .instance_size  = sizeof(RP1State),
        .instance_init  = rp1_init,
        .class_init     = rp1_class_init,
        .interfaces     = (const InterfaceInfo[]) {
            { INTERFACE_PCIE_DEVICE },
            { }
        },
    },
};

DEFINE_TYPES(rp1_types)
