/*
 * BCM2712 SoC (Raspberry Pi 5) emulation
 *
 * The BCM2712 has four Cortex-A76 cores, a GIC-400, a "soc" peripheral
 * block at 0x10_7c00_0000 and an "axi" block at 0x10_0000_0000. Most
 * board I/O lives on the RP1 south bridge behind PCIe2.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "hw/arm/bcm2712.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/bcm2835_mbox_defs.h"
#include "hw/arm/raspi_platform.h"
#include "target/arm/gtimer.h"
#include "system/system.h"
#include "system/address-spaces.h"
#include "hw/pci/pci_bridge.h"
#include "net/net.h"

#define GIC_DIST_OFS            0x1000
#define GIC_CPU_OFS             0x2000
#define GIC_VIFACE_THIS_OFS     0x4000
#define GIC_VIFACE_OTHER_OFS(c) (0x5000 + (c) * 0x200)
#define GIC_VCPU_OFS            0x6000

#define VIRTUAL_PMU_IRQ         7

/*
 * SDHCI v3, 200 MHz base clock, SDMA + ADMA2, 64-bit system bus,
 * 3.3V/1.8V, high speed and the UHS-I modes SDR50, SDR104 and DDR50
 * (Linux takes the UHS-I modes from the device tree instead)
 */
#define BCM2712_SDHC_CAPAREG    0x000000071569c8b4ULL
/* The command queue engine (CQHCI 5.10) at host + 0x200 */
#define BCM2712_SDHC_CQE_OFFSET 0x200
#define BCM2712_SDHC_CQE_SIZE   0x60
#define BCM2712_SDHC_CQE_VERSION 0x510

#define PPI(cpu, irq) (BCM2712_GIC_NUM_SPIS + (cpu) * GIC_INTERNAL + \
                       GIC_NR_SGIS + (irq))
#define SPI(n)        (n)

static void bcm2712_init(Object *obj)
{
    BCM2712State *s = BCM2712(obj);
    int n;

    for (n = 0; n < BCM2712_NCPUS; n++) {
        object_initialize_child(obj, "cpu[*]", &s->cpu[n],
                                ARM_CPU_TYPE_NAME("cortex-a76"));
    }
    object_initialize_child(obj, "gic", &s->gic, TYPE_ARM_GIC);

    object_initialize_child(obj, "uart10", &s->uart10, TYPE_PL011);
    object_initialize_child(obj, "uart10-irq-split", &s->uart10_irq_split,
                            TYPE_SPLIT_IRQ);
    object_initialize_child(obj, "systimer", &s->systmr,
                            TYPE_BCM2835_SYSTIMER);

    memory_region_init(&s->gpu_bus_mr, obj, "bcm2712-gpu-bus",
                       (uint64_t)1 << 40);
    memory_region_init(&s->mbox_mr, obj, "bcm2712-mbox",
                       MBOX_CHAN_COUNT << MBOX_AS_CHAN_SHIFT);

    object_initialize_child(obj, "mbox", &s->mbox, TYPE_BCM2835_MBOX);
    object_property_add_const_link(OBJECT(&s->mbox), "mbox-mr",
                                   OBJECT(&s->mbox_mr));

    object_initialize_child(obj, "fb", &s->fb, TYPE_BCM2835_FB);
    object_property_add_const_link(OBJECT(&s->fb), "dma-mr",
                                   OBJECT(&s->gpu_bus_mr));

    object_initialize_child(obj, "otp", &s->otp, TYPE_BCM2835_OTP);

    object_initialize_child(obj, "property", &s->property,
                            TYPE_BCM2712_FIRMWARE);
    object_property_add_const_link(OBJECT(&s->property), "fb",
                                   OBJECT(&s->fb));
    object_property_add_const_link(OBJECT(&s->property), "dma-mr",
                                   OBJECT(&s->gpu_bus_mr));
    object_property_add_const_link(OBJECT(&s->property), "otp",
                                   OBJECT(&s->otp));

    object_initialize_child(obj, "rng", &s->rng, TYPE_BCM2838_RNG200);
    object_initialize_child(obj, "powermgt", &s->powermgt,
                            TYPE_BCM2835_POWERMGT);
    object_initialize_child(obj, "thermal", &s->thermal, TYPE_BCM2838_THERMAL);
    object_initialize_child(obj, "sdio1", &s->sdio1, TYPE_SYSBUS_SDHCI);
    object_initialize_child(obj, "sdio2", &s->sdio2, TYPE_SYSBUS_SDHCI);
    object_initialize_child(obj, "uarta", &s->uarta, TYPE_SERIAL_MM);
    object_initialize_child(obj, "v3d", &s->v3d, TYPE_BCM2712_V3D);

    object_property_add_alias(obj, "sd-bus", OBJECT(&s->sdio1), "sd-bus");

    /* fw: BCM2712 GPIO, pinctrl, L2 intcs, IOMMU stubs, legacy DMA */
    object_initialize_child(obj, "glue", &s->glue, TYPE_BCM2712_GLUE);
    object_initialize_child(obj, "csi0", &s->cfe[0], TYPE_RP1_CFE);
    object_initialize_child(obj, "csi1", &s->cfe[1], TYPE_RP1_CFE);
    object_initialize_child(obj, "pispbe", &s->pispbe, TYPE_PISP_BE);
    object_initialize_child(obj, "hevc", &s->hevc, TYPE_BCM2712_HEVC);

    /* Display pipeline */
    object_initialize_child(obj, "hvs", &s->hvs, TYPE_BCM2712_HVS);
    for (n = 0; n < 2; n++) {
        g_autofree char *hdmi = g_strdup_printf("hdmi%d", n);
        g_autofree char *ddc = g_strdup_printf("ddc%d", n);

        object_initialize_child(obj, hdmi, &s->hdmi[n], TYPE_BCM2712_HDMI);
        object_initialize_child(obj, ddc, &s->ddc[n], TYPE_BRCMSTB_I2C);
    }
    object_initialize_child(obj, "hdmi-hd", &s->hdmi_hd, TYPE_BCM2712_HDMI_HD);
    object_initialize_child(obj, "dma40", &s->dma40, TYPE_BCM2712_DMA40);

    object_initialize_child(obj, "reset", &s->reset, TYPE_BRCMSTB_RESET);
    object_initialize_child(obj, "pcie-rescal", &s->rescal,
                            TYPE_BRCMSTB_RESCAL);
    for (n = 0; n < BCM2712_NUM_MIP; n++) {
        g_autofree char *name = g_strdup_printf("mip%d", n);

        object_initialize_child(obj, name, &s->mip[n], TYPE_BCM2712_MIP);
    }
    for (n = 0; n < BCM2712_NUM_PCIE; n++) {
        g_autofree char *name = g_strdup_printf("pcie%d", n);

        object_initialize_child(obj, name, &s->pcie[n],
                                TYPE_BRCMSTB_PCIE_HOST);
    }
}

static uint64_t bcm2712_stepping_read(void *opaque, hwaddr addr, unsigned sz)
{
    BCM2712State *s = opaque;

    /*
     * fw: SUN_TOP_CTRL product id / revision at BCM2712_STEPPING_REG
     * (offset 4 here): 0x2712_00xx with the stepping as major (A=0, B=1,
     * C=2, D=3) and minor nibble: C1 0x21, D0 0x30
     */
    return addr == 4 ? (0x27120000 | (((s->stepping >> 4) - 0xa) << 4) |
                        (s->stepping & 0xf)) : 0;
}

static void bcm2712_stepping_write(void *opaque, hwaddr addr, uint64_t v,
                                   unsigned sz)
{
}

static const MemoryRegionOps bcm2712_stepping_ops = {
    .read = bcm2712_stepping_read,
    .write = bcm2712_stepping_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

/*
 * The CQHCI registers: Linux reads the version and capabilities; command
 * queueing is only used with eMMC, which is not modelled.
 */
static uint64_t bcm2712_cqe_read(void *opaque, hwaddr addr, unsigned sz)
{
    return addr == 0 ? BCM2712_SDHC_CQE_VERSION : 0;
}

static void bcm2712_cqe_write(void *opaque, hwaddr addr, uint64_t v,
                              unsigned sz)
{
}

static const MemoryRegionOps bcm2712_cqe_ops = {
    .read = bcm2712_cqe_read,
    .write = bcm2712_cqe_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

/*
 * The Preset Value registers (SDHCI 3.00, 0x60..0x6f), which Linux uses for
 * the UHS-I timings: SDCLK divisors of the 200 MHz base clock for 400 kHz
 * (initialisation), 25 MHz (default speed, SDR12), 50 MHz (high speed,
 * SDR25, DDR50), 100 MHz (SDR50) and 200 MHz (SDR104), driver type B.
 */
#define BCM2712_SDHC_PRESET_OFFSET 0x60
static const uint16_t bcm2712_sdhci_preset[8] = {
    250, 4, 2, 4, 2, 1, 0, 2,
};

static uint64_t bcm2712_preset_read(void *opaque, hwaddr addr, unsigned sz)
{
    uint64_t v = 0;

    for (unsigned i = 0; i < sz; i++) {
        v |= (uint64_t)extract16(bcm2712_sdhci_preset[(addr + i) / 2],
                                 ((addr + i) & 1) * 8, 8) << (i * 8);
    }
    return v;
}

static void bcm2712_preset_write(void *opaque, hwaddr addr, uint64_t v,
                                 unsigned sz)
{
}

static const MemoryRegionOps bcm2712_preset_ops = {
    .read = bcm2712_preset_read,
    .write = bcm2712_preset_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static void map_unimp(const char *name, hwaddr base, uint64_t size)
{
    create_unimplemented_device(name, base, size);
}

static bool bcm2712_realize_cpus(BCM2712State *s, Error **errp)
{
    DeviceState *gicdev = DEVICE(&s->gic);
    SysBusDevice *gicsbd = SYS_BUS_DEVICE(&s->gic);
    int n;

    for (n = 0; n < BCM2712_NCPUS; n++) {
        Object *cpu = OBJECT(&s->cpu[n]);

        object_property_set_int(cpu, "mp-affinity", n << 8, &error_abort);
        object_property_set_bool(cpu, "has_el3", false, &error_abort);
        object_property_set_bool(cpu, "has_el2", true, &error_abort);
        object_property_set_uint(cpu, "cntfrq", 54000000, &error_abort);
        object_property_set_bool(cpu, "start-powered-off",
                                 n >= s->enabled_cpus, &error_abort);
        if (!qdev_realize(DEVICE(cpu), NULL, errp)) {
            return false;
        }
    }

    object_property_set_uint(OBJECT(&s->gic), "revision", 2, &error_abort);
    object_property_set_uint(OBJECT(&s->gic), "num-cpu", BCM2712_NCPUS,
                             &error_abort);
    object_property_set_uint(OBJECT(&s->gic), "num-irq",
                             BCM2712_GIC_NUM_SPIS + GIC_INTERNAL,
                             &error_abort);
    object_property_set_bool(OBJECT(&s->gic), "has-virtualization-extensions",
                             true, &error_abort);
    if (!sysbus_realize(gicsbd, errp)) {
        return false;
    }
    sysbus_mmio_map(gicsbd, 0, BCM2712_GIC_BASE + GIC_DIST_OFS);
    sysbus_mmio_map(gicsbd, 1, BCM2712_GIC_BASE + GIC_CPU_OFS);
    sysbus_mmio_map(gicsbd, 2, BCM2712_GIC_BASE + GIC_VIFACE_THIS_OFS);
    sysbus_mmio_map(gicsbd, 3, BCM2712_GIC_BASE + GIC_VCPU_OFS);
    for (n = 0; n < BCM2712_NCPUS; n++) {
        sysbus_mmio_map(gicsbd, 4 + n,
                        BCM2712_GIC_BASE + GIC_VIFACE_OTHER_OFS(n));
    }

    for (n = 0; n < BCM2712_NCPUS; n++) {
        DeviceState *cpudev = DEVICE(&s->cpu[n]);

        sysbus_connect_irq(gicsbd, n, qdev_get_gpio_in(cpudev, ARM_CPU_IRQ));
        sysbus_connect_irq(gicsbd, n + BCM2712_NCPUS,
                           qdev_get_gpio_in(cpudev, ARM_CPU_FIQ));
        sysbus_connect_irq(gicsbd, n + 2 * BCM2712_NCPUS,
                           qdev_get_gpio_in(cpudev, ARM_CPU_VIRQ));
        sysbus_connect_irq(gicsbd, n + 3 * BCM2712_NCPUS,
                           qdev_get_gpio_in(cpudev, ARM_CPU_VFIQ));
        sysbus_connect_irq(gicsbd, n + 4 * BCM2712_NCPUS,
                           qdev_get_gpio_in(gicdev, PPI(n, BCM2712_PPI_MAINT)));

        qdev_connect_gpio_out(cpudev, GTIMER_PHYS,
            qdev_get_gpio_in(gicdev, PPI(n, BCM2712_PPI_PHYSTIMER)));
        qdev_connect_gpio_out(cpudev, GTIMER_VIRT,
            qdev_get_gpio_in(gicdev, PPI(n, BCM2712_PPI_VIRTTIMER)));
        qdev_connect_gpio_out(cpudev, GTIMER_HYP,
            qdev_get_gpio_in(gicdev, PPI(n, BCM2712_PPI_HYPTIMER)));
        qdev_connect_gpio_out(cpudev, GTIMER_SEC,
            qdev_get_gpio_in(gicdev, PPI(n, BCM2712_PPI_SECTIMER)));
        /* The Pi 5 DT routes the A76 PMU to SPIs 16..19 */
        qdev_connect_gpio_out_named(cpudev, "pmu-interrupt", 0,
            qdev_get_gpio_in(gicdev, SPI(BCM2712_SPI_PMU(n))));
    }
    return true;
}

static bool bcm2712_realize_sdhci(SDHCIState *sd, hwaddr base, int spi,
                                  DeviceState *gicdev, Error **errp)
{
    object_property_set_uint(OBJECT(sd), "sd-spec-version", 3, &error_abort);
    object_property_set_uint(OBJECT(sd), "capareg", BCM2712_SDHC_CAPAREG,
                             &error_abort);
    /* 1.8 V signalling: Host Control 2 switches the card over */
    object_property_set_uint(OBJECT(sd), "uhs", UHS_I, &error_abort);
    object_property_set_bool(OBJECT(sd), "pending-insert-quirk", true,
                             &error_abort);
    if (!sysbus_realize(SYS_BUS_DEVICE(sd), errp)) {
        return false;
    }
    sysbus_mmio_map(SYS_BUS_DEVICE(sd), 0, base);
    sysbus_connect_irq(SYS_BUS_DEVICE(sd), 0, qdev_get_gpio_in(gicdev, spi));
    return true;
}

/*
 * The MSI controllers: an MSI from PCIe2 (MIP0) or PCIe1 (MIP1) is a write
 * of the vector number to INT_RAISE, which raises SPI base + vector.
 */
static bool bcm2712_realize_mips(BCM2712State *s, DeviceState *gicdev,
                                 Error **errp)
{
    int i, n;

    for (i = 0; i < BCM2712_NUM_MIP; i++) {
        if (!sysbus_realize(SYS_BUS_DEVICE(&s->mip[i]), errp)) {
            return false;
        }
        sysbus_mmio_map(SYS_BUS_DEVICE(&s->mip[i]), 0, BCM2712_MIP_BASE(i));
    }
    for (n = 0; n < BCM2712_MIP_NUM_IRQS; n++) {
        qdev_connect_gpio_out(DEVICE(&s->mip[0]), n,
                              qdev_get_gpio_in(gicdev,
                                               BCM2712_SPI_MIP0_BASE + n));
    }
    for (n = BCM2712_MIP1_FIRST_VECTOR; n < 16; n++) {
        qdev_connect_gpio_out(DEVICE(&s->mip[1]), n,
                              qdev_get_gpio_in(gicdev,
                                               BCM2712_SPI_MIP1_BASE + n));
    }
    return true;
}

/*
 * The three PCIe root complexes, with the reset controller that drives
 * their bridge resets and the PHY calibration. Each root port's secondary
 * bus is "pcie<n>.0". PCIe1 is the FPC connector (empty unless a device
 * is put on pcie1.0), PCIe2 is RP1's x4 link.
 */
static bool bcm2712_realize_pcie(BCM2712State *s, DeviceState *gicdev,
                                 Error **errp)
{
    static const struct {
        uint32_t lanes;
        bool aspm_l0s;
        bool l1ss;
    } cfg[BCM2712_NUM_PCIE] = {
        { 1, true, false },
        { 1, true, false },
        { 4, false, true },
    };
    SysBusDevice *reset = SYS_BUS_DEVICE(&s->reset);
    MemoryRegion *dma;
    int i, n;

    qdev_prop_set_uint32(DEVICE(reset), "num-banks",
                         BCM2712_RESET_SIZE / BRCMSTB_RESET_BANK_SIZE);
    if (!sysbus_realize(reset, errp) ||
        !sysbus_realize(SYS_BUS_DEVICE(&s->rescal), errp)) {
        return false;
    }
    sysbus_mmio_map(reset, 0, BCM2712_RESET_BASE);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->rescal), 0, BCM2712_PCIE_RESCAL);

    for (i = 0; i < BCM2712_NUM_PCIE; i++) {
        SysBusDevice *sbd = SYS_BUS_DEVICE(&s->pcie[i]);
        DeviceState *dev = DEVICE(sbd);
        g_autofree char *bus_name = g_strdup_printf("pcie%d.0", i);

        qdev_prop_set_uint32(dev, "domain", i);
        qdev_prop_set_string(dev, "bus-name", bus_name);
        qdev_prop_set_uint64(dev, "outbound-base", BCM2712_PCIE_MEM(i));
        qdev_prop_set_uint64(dev, "outbound-size", BCM2712_PCIE_MEM_SIZE);
        qdev_prop_set_uint32(dev, "num-lanes", cfg[i].lanes);
        qdev_prop_set_uint32(dev, "max-link-speed", 2);
        qdev_prop_set_bit(dev, "aspm-l0s", cfg[i].aspm_l0s);
        qdev_prop_set_bit(dev, "l1ss", cfg[i].l1ss);
        qdev_prop_set_uint8(dev, "rp-revision",
                            s->stepping >= 0xd0 ? 0x30 : 0x21);
        /*
         * The firmware resets PCIe2 before it starts the OS, holding RP1
         * in reset, unless config.txt says pciex4_reset=0
         */
        qdev_prop_set_bit(dev, "preinit", i == 2 && s->rp1_preinit &&
                          !bcm2712_firmware_setting(&s->property,
                                                    "pciex4_reset", 1));
        /* RP1's masters reach memory through iommu5 (CFE, DSI, ...) */
        dma = i == 2 ? bcm2712_glue_iommu_dma_mr(&s->glue, 5) :
                       get_system_memory();
        object_property_set_link(OBJECT(dev), "dma-memory", OBJECT(dma),
                                 &error_abort);
        if (!sysbus_realize(sbd, errp)) {
            return false;
        }
        sysbus_mmio_map(sbd, 0, BCM2712_PCIE_BASE(i));
        sysbus_mmio_map(sbd, 1, BCM2712_PCIE_MEM(i));
        for (n = 0; n < BRCMSTB_PCIE_NUM_INTX; n++) {
            sysbus_connect_irq(sbd, BRCMSTB_PCIE_IRQ_INTA + n,
                               qdev_get_gpio_in(gicdev,
                                                BCM2712_SPI_PCIE_INTA(i) + n));
        }
        sysbus_connect_irq(sbd, BRCMSTB_PCIE_IRQ_PCIE,
                           qdev_get_gpio_in(gicdev, BCM2712_SPI_PCIE(i)));
        sysbus_connect_irq(sbd, BRCMSTB_PCIE_IRQ_MSI,
                           qdev_get_gpio_in(gicdev, BCM2712_SPI_PCIE_MSI(i)));
        qdev_connect_gpio_out_named(DEVICE(reset), "reset",
                                    BCM2712_RESET_PCIE_BRIDGE(i),
                                    qdev_get_gpio_in_named(dev,
                                                           "bridge-reset", 0));
    }
    return true;
}

/*
 * RP1 at 0000:01:00.0 of PCIe2 (domain 2). Its UARTs take the serial
 * ports after the BCM2712's debug UART, its Ethernet the first NIC.
 */
static bool bcm2712_realize_rp1(BCM2712State *s, Error **errp)
{
    PCIBus *bus = pci_bridge_get_sec_bus(PCI_BRIDGE(&s->pcie[2].root));
    PCIDevice *pdev = pci_new(PCI_DEVFN(0, 0), TYPE_RP1);
    int i;

    s->rp1 = RP1(pdev);
    object_property_add_child(OBJECT(s), "rp1", OBJECT(pdev));
    for (i = 0; i < RP1_NUM_UARTS; i++) {
        qdev_prop_set_chr(DEVICE(&s->rp1->uart[i]), "chardev",
                          serial_hd(1 + i));
    }
    qemu_configure_nic_device(DEVICE(&s->rp1->gem), true, "rp1-gem");
    if (s->audiodev) {
        qdev_prop_set_string(DEVICE(pdev), "audiodev", s->audiodev);
    }
    if (!pci_realize_and_unref(pdev, bus, errp)) {
        return false;
    }
    /* GPIO44: RP1_STAT_LED, the red PWR LED */
    rp1_gpio_connect_out(s->rp1, 44,
                         qdev_get_gpio_in_named(DEVICE(&s->glue),
                                                "pwr-led-in", 0));

    /* csi@110000, csi@128000: the camera receivers */
    for (i = 0; i < 2; i++) {
        SysBusDevice *sbd = SYS_BUS_DEVICE(&s->cfe[i]);

        object_property_set_link(OBJECT(sbd), "dma",
                                 OBJECT(rp1_get_dma_mr(s->rp1)), &error_abort);
        if (!sysbus_realize(sbd, errp)) {
            return false;
        }
        rp1_map_peripheral(s->rp1, i ? RP1_CSI1_BASE : RP1_CSI0_BASE,
                           sysbus_mmio_get_region(sbd, 0), 1);
        sysbus_connect_irq(sbd, 0,
                           rp1_get_source_irq(s->rp1, i ? RP1_INT_MIPI1 :
                                                          RP1_INT_MIPI0));
    }
    return true;
}

/* soc bus addresses of the display blocks (DT: bcm2712-ds.dtsi) */
static const hwaddr bcm2712_hdmi_regs[2][BCM2712_HDMI_NUM_MR] = {
    { 0x7c701400, 0x7c701000, 0x7c701d00, 0x7c702000, 0x7c703800,
      0x7c704000, 0x7c700100, 0x7d510800 },
    { 0x7c706400, 0x7c706000, 0x7c706d00, 0x7c707000, 0x7c708800,
      0x7c709000, 0x7c700180, 0x7d511000 },
};
static const int bcm2712_hdmi_aon_irq[2][BCM2712_HDMI_NUM_IRQ] = {
    { 1, 2, 3, 7, 8 },
    { 11, 12, 13, 14, 15 },
};
#define BCM2712_HVS_ADDR        0x7c580000
#define BCM2712_PV0_ADDR        0x7c410000
#define BCM2712_PV1_ADDR        0x7c411000
#define BCM2712_MOP_ADDR        0x7c500000
#define BCM2712_MOPLET_ADDR     0x7c501000
#define BCM2712_HDMI_HD_ADDR    0x7c720000
#define BCM2712_DVP_ADDR        0x7c700000
#define BCM2712_DDC0_ADDR       0x7d508200
#define BCM2712_DDC1_ADDR       0x7d508280
#define BCM2712_SPI_PV0         101
#define BCM2712_SPI_PV1         110
#define BCM2712_DMA40_BASE      0x1000010600ULL /* channels 6-11 */
#define BCM2712_SPI_DMA6        86
#define BCM2712_DREQ_HDMI0      12              /* dmas = <&dma40 0x..0c> */

static void bcm2712_soc_map(SysBusDevice *sbd, int n, hwaddr soc_addr)
{
    sysbus_mmio_map_overlap(sbd, n, BCM2712_SOC_BASE - 0x7c000000 + soc_addr,
                            1);
}

static bool bcm2712_realize_display(BCM2712State *s, DeviceState *gicdev,
                                    Error **errp)
{
    DeviceState *disp = DEVICE(&s->glue.l2[BCM2712_GLUE_L2_DISP_INTR]);
    DeviceState *aon = DEVICE(&s->glue.l2[BCM2712_GLUE_L2_AON_INTR]);
    DeviceState *bsc = DEVICE(&s->glue.l2[BCM2712_GLUE_L2_BSC]);
    SysBusDevice *hvs = SYS_BUS_DEVICE(&s->hvs);
    static const int hvs_disp_irq[] = {
        [BCM2712_HVS_IRQ_EOF0] = 2, [BCM2712_HVS_IRQ_EOF1] = 9,
        [BCM2712_HVS_IRQ_EOF2] = 16, [BCM2712_HVS_IRQ_MOP] = 1,
        [BCM2712_HVS_IRQ_MOPLET] = 0,
    };

    /* 40-bit DMA channels: the HDMI MAI FIFOs are their DREQ sources */
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->dma40), errp)) {
        return false;
    }
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(&s->dma40), 0, BCM2712_DMA40_BASE,
                            2);
    for (int i = 0; i < BCM2712_DMA40_NCHANS; i++) {
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->dma40), i,
                           qdev_get_gpio_in(gicdev, BCM2712_SPI_DMA6 + i));
    }

    for (int n = 0; n < 2; n++) {
        SysBusDevice *sbd = SYS_BUS_DEVICE(&s->hdmi[n]);

        /* DDC: brcm,brcmstb-i2c on bsc_irq bits 1 and 2 */
        if (!sysbus_realize(SYS_BUS_DEVICE(&s->ddc[n]), errp)) {
            return false;
        }
        bcm2712_soc_map(SYS_BUS_DEVICE(&s->ddc[n]), 0,
                        n ? BCM2712_DDC1_ADDR : BCM2712_DDC0_ADDR);
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->ddc[n]), 0,
                           qdev_get_gpio_in(bsc, 1 + n));

        qdev_prop_set_uint32(DEVICE(sbd), "port", n);
        if (s->audiodev &&
            !object_property_set_str(OBJECT(sbd), "audiodev", s->audiodev,
                                     errp)) {
            return false;
        }
        if (!sysbus_realize(sbd, errp)) {
            return false;
        }
        for (int i = 0; i < BCM2712_HDMI_NUM_MR; i++) {
            bcm2712_soc_map(sbd, i, bcm2712_hdmi_regs[n][i]);
        }
        for (int i = 0; i < BCM2712_HDMI_NUM_IRQ; i++) {
            qdev_connect_gpio_out_named(DEVICE(sbd), "irq", i,
                qdev_get_gpio_in(aon, bcm2712_hdmi_aon_irq[n][i]));
        }
        bcm2712_hdmi_attach_ddc(&s->hdmi[n], s->ddc[n].bus);
        qdev_connect_gpio_out_named(DEVICE(sbd), "dreq", 0,
            qdev_get_gpio_in_named(DEVICE(&s->dma40), "dreq",
                                   BCM2712_DREQ_HDMI0 + n));
    }

    object_property_set_link(OBJECT(&s->hdmi_hd), "hdmi0",
                             OBJECT(&s->hdmi[0]), &error_abort);
    object_property_set_link(OBJECT(&s->hdmi_hd), "hdmi1",
                             OBJECT(&s->hdmi[1]), &error_abort);
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->hdmi_hd), errp)) {
        return false;
    }
    bcm2712_soc_map(SYS_BUS_DEVICE(&s->hdmi_hd), 0, BCM2712_HDMI_HD_ADDR);
    bcm2712_soc_map(SYS_BUS_DEVICE(&s->hdmi_hd), 1, BCM2712_DVP_ADDR);

    object_property_set_uint(OBJECT(hvs), "stepping", s->stepping,
                             &error_abort);
    object_property_set_link(OBJECT(hvs), "hdmi0", OBJECT(&s->hdmi[0]),
                             &error_abort);
    object_property_set_link(OBJECT(hvs), "hdmi1", OBJECT(&s->hdmi[1]),
                             &error_abort);
    object_property_set_link(OBJECT(hvs), "fb", OBJECT(&s->fb),
                             &error_abort);
    /* The HVS fetches through iommu4 */
    object_property_set_link(OBJECT(hvs), "dma-mr",
                             OBJECT(bcm2712_glue_iommu_dma_mr(&s->glue, 4)),
                             &error_abort);
    /* An id, so "screendump -d hvs -p 1" can pick the HDMI1 console */
    DEVICE(hvs)->id = g_strdup("hvs");
    if (!sysbus_realize(hvs, errp)) {
        return false;
    }
    bcm2712_soc_map(hvs, BCM2712_HVS_MMIO_HVS, BCM2712_HVS_ADDR);
    bcm2712_soc_map(hvs, BCM2712_HVS_MMIO_PV0, BCM2712_PV0_ADDR);
    bcm2712_soc_map(hvs, BCM2712_HVS_MMIO_PV1, BCM2712_PV1_ADDR);
    bcm2712_soc_map(hvs, BCM2712_HVS_MMIO_MOP, BCM2712_MOP_ADDR);
    bcm2712_soc_map(hvs, BCM2712_HVS_MMIO_MOPLET, BCM2712_MOPLET_ADDR);
    sysbus_connect_irq(hvs, BCM2712_HVS_IRQ_PV0,
                       qdev_get_gpio_in(gicdev, BCM2712_SPI_PV0));
    sysbus_connect_irq(hvs, BCM2712_HVS_IRQ_PV1,
                       qdev_get_gpio_in(gicdev, BCM2712_SPI_PV1));
    for (int i = BCM2712_HVS_IRQ_EOF0; i < BCM2712_HVS_NUM_IRQ; i++) {
        sysbus_connect_irq(hvs, i, qdev_get_gpio_in(disp, hvs_disp_irq[i]));
    }
    return true;
}

static void bcm2712_realize(DeviceState *dev, Error **errp)
{
    BCM2712State *s = BCM2712(dev);
    MemoryRegion *sysmem = get_system_memory();
    DeviceState *gicdev = DEVICE(&s->gic);
    MemoryRegion *ram;
    uint64_t ram_size, vcram_base;
    Object *obj;
    int n;

    obj = object_property_get_link(OBJECT(dev), "ram", &error_abort);
    ram = MEMORY_REGION(obj);
    ram_size = memory_region_size(ram);

    if (!bcm2712_realize_cpus(s, errp)) {
        return;
    }

    /*
     * VideoCore bus view used by the mailbox property interface.
     * The firmware (and Linux) hand the VPU addresses in the low 1 GiB,
     * optionally with the 0xC0000000 "uncached" alias bits set.
     */
    /* Pi 5: the "soc" node has no dma-ranges, so bus address == phys */
    memory_region_init_alias(&s->ram_alias[0], OBJECT(s),
                             "bcm2712-gpu-ram-alias", ram, 0, ram_size);
    memory_region_add_subregion(&s->gpu_bus_mr, 0, &s->ram_alias[0]);
    /*
     * fw: bare-metal code (Circle, U-Boot) hands the VPU first-GiB
     * addresses with the 0xC0000000 alias bits set.  Where RAM itself
     * reaches 3 GiB the firmware device decides per buffer instead.
     */
    if (ram_size <= 3 * GiB) {
        memory_region_init_alias(&s->gpu_bus_alias, OBJECT(s),
                                 "bcm2712-gpu-ram-uncached", ram, 0,
                                 MIN(ram_size, 1 * GiB));
        memory_region_add_subregion_overlap(&s->gpu_bus_mr, 0xc0000000,
                                            &s->gpu_bus_alias, 1);
    }

    /* Catch-all for every BCM2712 peripheral we do not model */
    map_unimp("bcm2712-axi", BCM2712_AXI_BASE, 0x7c000000);
    map_unimp("bcm2712-soc", BCM2712_SOC_BASE, 0x04000000);

    memory_region_init_io(&s->stepping_mr, OBJECT(s), &bcm2712_stepping_ops,
                          s, "bcm2712-sun-top-ctrl", 0x10);
    memory_region_add_subregion(sysmem, BCM2712_STEPPING_REG - 4,
                                &s->stepping_mr);

    /* UART10 (PL011 debug UART). IRQ is 121 on C1 and 120 on D0. */
    qdev_prop_set_chr(DEVICE(&s->uart10), "chardev", serial_hd(0));
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->uart10), errp)) {
        return;
    }
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->uart10), 0, BCM2712_UART10_BASE);
    qdev_prop_set_uint32(DEVICE(&s->uart10_irq_split), "num-lines", 2);
    if (!qdev_realize(DEVICE(&s->uart10_irq_split), NULL, errp)) {
        return;
    }
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->uart10), 0,
                       qdev_get_gpio_in(DEVICE(&s->uart10_irq_split), 0));
    qdev_connect_gpio_out(DEVICE(&s->uart10_irq_split), 0,
                          qdev_get_gpio_in(gicdev, BCM2712_SPI_UART10_C1));
    qdev_connect_gpio_out(DEVICE(&s->uart10_irq_split), 1,
                          qdev_get_gpio_in(gicdev, BCM2712_SPI_UART10_D0));

    /* Legacy 1 MHz system timer */
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->systmr), errp)) {
        return;
    }
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->systmr), 0, BCM2712_SYSTMR_BASE);
    for (n = 0; n < BCM2835_SYSTIMER_COUNT; n++) {
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->systmr), n,
                           qdev_get_gpio_in(gicdev, BCM2712_SPI_SYSTMR(n)));
    }

    /* VideoCore mailbox + framebuffer + property channel */
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->mbox), errp)) {
        return;
    }
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->mbox), 0, BCM2712_MBOX_BASE);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->mbox), 0,
                       qdev_get_gpio_in(gicdev, BCM2712_SPI_MBOX));

    vcram_base = s->vcram_base;
    if (vcram_base == 0) {
        vcram_base = MIN(ram_size, 1 * GiB) - s->vcram_size;
    }
    object_property_set_uint(OBJECT(&s->fb), "vcram-base", vcram_base,
                             &error_abort);
    object_property_set_uint(OBJECT(&s->fb), "vcram-size", s->vcram_size,
                             &error_abort);
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->fb), errp)) {
        return;
    }
    memory_region_add_subregion(&s->mbox_mr,
                                MBOX_CHAN_FB << MBOX_AS_CHAN_SHIFT,
                                sysbus_mmio_get_region(SYS_BUS_DEVICE(&s->fb),
                                                       0));
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->fb), 0,
                       qdev_get_gpio_in(DEVICE(&s->mbox), MBOX_CHAN_FB));

    if (!sysbus_realize(SYS_BUS_DEVICE(&s->otp), errp)) {
        return;
    }

    object_property_set_uint(OBJECT(&s->property), "board-rev", s->board_rev,
                             &error_abort);
    /* fw: the firmware reads the die temperature from the AVS monitor */
    object_property_set_uint(OBJECT(&s->property), "ram-size", ram_size,
                             &error_abort);
    object_property_set_link(OBJECT(&s->property), "thermal",
                             OBJECT(&s->thermal), &error_abort);
    object_property_set_link(OBJECT(&s->property), "hvs", OBJECT(&s->hvs),
                             &error_abort);
    object_property_set_link(OBJECT(&s->property), "powermgt",
                             OBJECT(&s->powermgt), &error_abort);
    object_property_set_str(OBJECT(&s->property), "command-line",
                            s->command_line, &error_abort);
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->property), errp)) {
        return;
    }
    memory_region_add_subregion(&s->mbox_mr,
                MBOX_CHAN_PROPERTY << MBOX_AS_CHAN_SHIFT,
                sysbus_mmio_get_region(SYS_BUS_DEVICE(&s->property), 0));
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->property), 0,
                       qdev_get_gpio_in(DEVICE(&s->mbox), MBOX_CHAN_PROPERTY));

    /* RNG200 */
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->rng), errp)) {
        return;
    }
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(&s->rng), 0, BCM2712_RNG_BASE, 1);

    /* PM / watchdog */
    object_property_set_bool(OBJECT(&s->powermgt), "keep-por", true,
                             &error_abort);
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->powermgt), errp)) {
        return;
    }
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(&s->powermgt), 0, BCM2712_PM_BASE,
                            1);

    /* AVS monitor / thermal sensor (fw: BCM2712 DT calibration) */
    object_property_set_int(OBJECT(&s->thermal), "slope", -550, &error_abort);
    object_property_set_int(OBJECT(&s->thermal), "offset", 450000,
                            &error_abort);
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->thermal), errp)) {
        return;
    }
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(&s->thermal), 0, BCM2712_AVS_BASE,
                            1);

    /* SD card (sdio1) and the Wi-Fi SDIO host (sdio2) */
    if (!bcm2712_realize_sdhci(&s->sdio1, BCM2712_SDIO1_BASE,
                               BCM2712_SPI_SDIO1, gicdev, errp)) {
        return;
    }
    if (!bcm2712_realize_sdhci(&s->sdio2, BCM2712_SDIO2_BASE,
                               BCM2712_SPI_SDIO2, gicdev, errp)) {
        return;
    }
    for (int i = 0; i < 2; i++) {
        memory_region_init_io(&s->sdhci_cqe[i], OBJECT(s), &bcm2712_cqe_ops,
                              s, "bcm2712-sdhci-cqe", BCM2712_SDHC_CQE_SIZE);
        memory_region_add_subregion(get_system_memory(),
                                    (i ? BCM2712_SDIO2_BASE :
                                     BCM2712_SDIO1_BASE) +
                                    BCM2712_SDHC_CQE_OFFSET,
                                    &s->sdhci_cqe[i]);
        memory_region_init_io(&s->sdhci_preset[i], OBJECT(s),
                              &bcm2712_preset_ops, s, "bcm2712-sdhci-preset",
                              sizeof(bcm2712_sdhci_preset));
        memory_region_add_subregion_overlap(get_system_memory(),
                                            (i ? BCM2712_SDIO2_BASE :
                                             BCM2712_SDIO1_BASE) +
                                            BCM2712_SDHC_PRESET_OFFSET,
                                            &s->sdhci_preset[i], 1);
    }

    /* fw: GPIO, pinctrl, L2 interrupt controllers, IOMMU stubs, DMA */
    object_property_set_uint(OBJECT(&s->glue), "stepping", s->stepping,
                             &error_abort);
    object_property_set_link(OBJECT(&s->glue), "ram", OBJECT(ram),
                             &error_abort);
    object_property_set_link(OBJECT(&s->glue), "gic", OBJECT(gicdev),
                             &error_abort);
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->glue), errp)) {
        return;
    }
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(&s->glue), 0, BCM2712_GLUE_BASE,
                            1);

    /* HVS, pixel valves, HDMI and their DDC buses */
    if (!bcm2712_realize_display(s, gicdev, errp)) {
        return;
    }

    /* HEVC decoder, mastering through iommu2 */
    object_property_set_link(OBJECT(&s->hevc), "dma",
                             OBJECT(bcm2712_glue_iommu_dma_mr(&s->glue,
                                                    BCM2712_HEVC_IOMMU_SLOT)),
                             &error_abort);
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->hevc), errp)) {
        return;
    }
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(&s->hevc), 0, BCM2712_HEVC_BASE, 2);
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(&s->hevc), 1, BCM2712_HEVC_INTC, 2);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->hevc), 0,
                       qdev_get_gpio_in(gicdev, BCM2712_SPI_HEVC));

    /* PCIe, the MSI controllers and RP1 */
    if (!bcm2712_realize_mips(s, gicdev, errp) ||
        !bcm2712_realize_pcie(s, gicdev, errp) ||
        !bcm2712_realize_rp1(s, errp)) {
        return;
    }

    /* ISP back end, behind iommu2 */
    object_property_set_link(OBJECT(&s->pispbe), "dma",
                             OBJECT(bcm2712_glue_iommu_dma_mr(&s->glue, 2)),
                             &error_abort);
    qdev_prop_set_uint32(DEVICE(&s->pispbe), "version",
                         s->stepping >= 0xd0 ? 0x02252701 : 0x02252700);
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->pispbe), errp)) {
        return;
    }
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(&s->pispbe), 0,
                            BCM2712_PISPBE_BASE, 2);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->pispbe), 0,
                       qdev_get_gpio_in(gicdev, BCM2712_SPI_PISPBE));

    /*
     * V3D 7.1 GPU: hub, core0 and SMS windows; hub and core0 interrupts.
     * Its bus master sits behind iommu4, like the HVS (the kernel leaves
     * it in bypass: V3D has its own MMU).
     */
    object_property_set_link(OBJECT(&s->v3d), "dma-mr",
                             OBJECT(bcm2712_glue_iommu_dma_mr(&s->glue, 4)),
                             &error_abort);
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->v3d), errp)) {
        return;
    }
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(&s->v3d), 0, BCM2712_V3D_HUB_BASE, 1);
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(&s->v3d), 1, BCM2712_V3D_CORE_BASE,
                            1);
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(&s->v3d), 2, BCM2712_V3D_SMS_BASE, 1);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->v3d), 0,
                       qdev_get_gpio_in(gicdev, SPI(BCM2712_SPI_V3D_HUB)));
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->v3d), 1,
                       qdev_get_gpio_in(gicdev, SPI(BCM2712_SPI_V3D_CORE)));

    /* uarta: 8250 (brcm,bcm7271-uart) for Bluetooth, 32-bit spaced regs */
    qdev_prop_set_uint8(DEVICE(&s->uarta), "regshift", 2);
    qdev_prop_set_uint32(DEVICE(&s->uarta), "baudbase", 96000000 / 16);
    qdev_prop_set_uint8(DEVICE(&s->uarta), "endianness", DEVICE_LITTLE_ENDIAN);
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->uarta), errp)) {
        return;
    }
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(&s->uarta), 0, BCM2712_UARTA_BASE,
                            1);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->uarta), 0,
                       qdev_get_gpio_in(gicdev, BCM2712_SPI_UARTA));
}

static const Property bcm2712_props[] = {
    DEFINE_PROP_UINT32("enabled-cpus", BCM2712State, enabled_cpus,
                       BCM2712_NCPUS),
    DEFINE_PROP_UINT32("board-rev", BCM2712State, board_rev, 0),
    DEFINE_PROP_UINT32("stepping", BCM2712State, stepping, 0xd0),
    DEFINE_PROP_STRING("command-line", BCM2712State, command_line),
    DEFINE_PROP_UINT32("vcram-base", BCM2712State, vcram_base, 0),
    DEFINE_PROP_UINT32("vcram-size", BCM2712State, vcram_size, 8 * MiB),
    DEFINE_PROP_BOOL("rp1-preinit", BCM2712State, rp1_preinit, true),
    DEFINE_PROP_STRING("audiodev", BCM2712State, audiodev),
};

static void bcm2712_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = bcm2712_realize;
    device_class_set_props(dc, bcm2712_props);
    /* Reason: uses serial_hd() and get_system_memory() */
    dc->user_creatable = false;
}

static const TypeInfo bcm2712_type_info = {
    .name = TYPE_BCM2712,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(BCM2712State),
    .instance_init = bcm2712_init,
    .class_init = bcm2712_class_init,
};

static void bcm2712_register_types(void)
{
    type_register_static(&bcm2712_type_info);
}

type_init(bcm2712_register_types)
