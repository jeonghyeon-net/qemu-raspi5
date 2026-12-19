/*
 * BCM2712 (Raspberry Pi 5) SoC glue
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Everything on the BCM2712 side between the CPU cluster and the RP1 that
 * Linux probes at boot and that is not a big IP block of its own:
 *
 *  - the brcmstb GPIO blocks "gio" (0x107d508500) and "gio_aon"
 *    (0x107d517c00), with the Pi 5 board wiring of their lines;
 *  - the brcmstb level 2 interrupt controllers (main_irq, bsc_irq,
 *    main_aon_irq, aon_intr, cpu_l2_irq, disp_intr and the one at
 *    0x107d517000), each wired to its GIC SPI;
 *  - the two pin-control register files (0x107d504100, 0x107d510700),
 *    which pinctrl-bcm2712 and the raspi-utils "pinctrl" tool (through
 *    /dev/gpiomem3/4) program;
 *  - the VideoCore-style IOMMUs and the IOMMU cache at 0x1000005000:
 *    registers answering DEBUG_INFO as the hardware does so bcm2712-iommu
 *    probes, and for iommu2/4/5 the translation itself (two-level 4 KiB
 *    tables in RAM, bypass below the aperture), which the masters wired
 *    through bcm2712_glue_iommu_dma_mr() see;
 *  - the "dma32" legacy DMA channels 0-5 (0x1000010000), which bcm2708_fb
 *    uses to scroll the console; they see the first GiB of RAM at 0, and
 *    again through the VideoCore aliases at 0x40000000 and 0xc0000000.
 *
 * Board wiring (Raspberry Pi 5 Model B schematic / DT line names):
 *  gio 20       PWR_GPIO: the power button, active low.  QEMU's
 *               system_powerdown presses it for 200 ms, so a guest running
 *               gpio-keys + logind shuts down cleanly.
 *  gio_aon 2    RP1_RUN, exported as GPIO output "rp1-run"
 *  gio_aon 3    SD_IOVDD_SEL (traced), 4 SD_PWR_ON (traced)
 *  gio_aon 5    SD_CDET_N: low while a card is present ("sd-card-present")
 *  gio_aon 6    SD_FLG_N, 12 PMIC_INT: inactive (high)
 *  gio_aon 9    2712_STAT_LED: the green ACT LED, active low; traced
 *               (bcm2712_glue_led) and readable as QOM property "act-led",
 *               exported as GPIO output "act-led" (1 = lit)
 *  RP1 GPIO44   RP1_STAT_LED: the red PWR LED, active low (input
 *               "pwr-led-in", wired by the SoC); likewise traced, QOM
 *               property and GPIO output "pwr-led"
 * Every other input floats high, as the pads' pull-ups make them.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "qobject/qlist.h"
#include "hw/arm/bcm2712_glue.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "system/runstate.h"
#include "trace.h"

/* Offsets in the glue's window (CPU address - 0x10_0000_0000) */
#define OFS_IOMMU           0x00005000
#define OFS_DMA32           0x00010000
/*
 * The "soc" bus (0x10_7c00_0000) starts at offset 0x7c000000, so the
 * offset of a soc peripheral is its soc bus address.
 */
#define OFS_GIO             0x7d508500
#define OFS_GIO_AON         0x7d517c00
#define OFS_PINCTRL         0x7d504100
#define OFS_PINCTRL_AON     0x7d510700

static const struct {
    const char *name;
    hwaddr ofs;                 /* soc bus address */
    int spi;
    bool edge;
    bool bcm2711;
    uint32_t latch;             /* inputs that are pulses */
} bcm2712_glue_l2[BCM2712_GLUE_NUM_L2] = {
    { "main-irq",     0x7d508400, 244, false, false },
    { "bsc-irq",      0x7d508380, 242, false, false },
    { "main-aon-irq", 0x7d517ac0, 245, false, false },
    { "aon-l2-irq",   0x7d517000, 247, false, false },
    { "cpu-l2-irq",   0x7d503000, 238, true,  false },
    /* HDMI CEC and hot-plug events */
    { "aon-intr",     0x7d510600, 239, false, true, 0xffffffff },
    /* HVS end of frame, MOP/MOPLET done */
    { "disp-intr",    0x7c502000, 97,  false, true, 0xffffffff },
};
#define L2_MAIN_IRQ     0

#define DMA32_SPI_BASE  80

/* ---------------------------------------------------------------------- */
/* Pin control: plain register files (mux and pad pull fields) */

static uint32_t bcm2712_glue_pinctrl_size(BCM2712GlueState *s, int aon)
{
    if (s->stepping == 0xc1) {
        return aon ? 0x20 : 0x30;
    }
    return aon ? 0x1c : 0x20;
}

static uint64_t bcm2712_glue_pinctrl_read(void *opaque, hwaddr addr,
                                          unsigned size, int aon)
{
    BCM2712GlueState *s = opaque;

    if (addr >= bcm2712_glue_pinctrl_size(s, aon)) {
        return 0;
    }
    return s->pinctrl_regs[aon][addr >> 2];
}

static void bcm2712_glue_pinctrl_write(void *opaque, hwaddr addr,
                                       uint64_t value, unsigned size, int aon)
{
    BCM2712GlueState *s = opaque;

    if (addr >= bcm2712_glue_pinctrl_size(s, aon)) {
        qemu_log_mask(LOG_GUEST_ERROR, "bcm2712 pinctrl%s: write beyond "
                      "the registers at 0x%" HWADDR_PRIx "\n",
                      aon ? "-aon" : "", addr);
        return;
    }
    s->pinctrl_regs[aon][addr >> 2] = value;
}

static uint64_t pinctrl_main_read(void *o, hwaddr a, unsigned sz)
{
    return bcm2712_glue_pinctrl_read(o, a, sz, 0);
}

static void pinctrl_main_write(void *o, hwaddr a, uint64_t v, unsigned sz)
{
    bcm2712_glue_pinctrl_write(o, a, v, sz, 0);
}

static uint64_t pinctrl_aon_read(void *o, hwaddr a, unsigned sz)
{
    return bcm2712_glue_pinctrl_read(o, a, sz, 1);
}

static void pinctrl_aon_write(void *o, hwaddr a, uint64_t v, unsigned sz)
{
    bcm2712_glue_pinctrl_write(o, a, v, sz, 1);
}

static const MemoryRegionOps bcm2712_glue_pinctrl_ops[2] = {
    {
        .read = pinctrl_main_read,
        .write = pinctrl_main_write,
        .endianness = DEVICE_LITTLE_ENDIAN,
        .valid.min_access_size = 4,
        .valid.max_access_size = 4,
    }, {
        .read = pinctrl_aon_read,
        .write = pinctrl_aon_write,
        .endianness = DEVICE_LITTLE_ENDIAN,
        .valid.min_access_size = 4,
        .valid.max_access_size = 4,
    },
};

/* ---------------------------------------------------------------------- */
/* IOMMU / IOMMU cache register stubs (drivers/iommu/bcm2712-iommu*.c) */

#define MMMU_CTRL               0x00
#define MMMU_CTRL_SELF_CLEARING (BIT(2) | BIT(3) | BIT(7))
#define MMMU_CTRL_STICKY        (BIT(12) | BIT(20) | BIT(27))
#define MMMU_HIT                0x08
#define MMMU_MISS               0x0c
#define MMMU_STALL              0x10
#define MMMU_SHOOT_DOWN         0x18
#define MMMU_SHOOT_DOWN_BUSY    (BIT(30) | BIT(31))
#define MMMU_DEBUG_INFO         0x38
/*
 * Version 4, 37-bit VA/PA, 64 KiB big pages, 1 MiB super pages, bypass:
 * the value the BCM2712's IOMMUs report ("DEBUG_INFO = 0x20804774").
 */
#define MMMU_DEBUG_INFO_VALUE   0x20804774
#define IOMMUC_SLOT             (0xb00 / 0x80)
#define IOMMUC_FLUSH            (BIT(1) | BIT(2))

static uint64_t bcm2712_glue_iommu_read(void *opaque, hwaddr addr,
                                        unsigned size)
{
    BCM2712GlueState *s = opaque;
    unsigned slot = addr / 0x80, reg = (addr % 0x80) / 4;

    if (slot == IOMMUC_SLOT) {
        return s->iommu_regs[slot][reg];
    }
    switch (addr % 0x80) {
    case MMMU_DEBUG_INFO:
        return MMMU_DEBUG_INFO_VALUE;
    case MMMU_HIT:
    case MMMU_MISS:
    case MMMU_STALL:
        return 0;
    }
    return s->iommu_regs[slot][reg];
}

static void bcm2712_glue_iommu_write(void *opaque, hwaddr addr,
                                     uint64_t value, unsigned size)
{
    BCM2712GlueState *s = opaque;
    unsigned slot = addr / 0x80, reg = (addr % 0x80) / 4;

    if (slot == IOMMUC_SLOT) {
        /* Flushes complete at once */
        s->iommu_regs[slot][reg] = reg == 0 ? value & ~IOMMUC_FLUSH : value;
        return;
    }
    switch (addr % 0x80) {
    case MMMU_CTRL:
        /* TLB clear completes at once; sticky error flags are W1C */
        value = (value & ~(MMMU_CTRL_SELF_CLEARING | MMMU_CTRL_STICKY)) |
                (s->iommu_regs[slot][reg] & MMMU_CTRL_STICKY & ~value);
        break;
    case MMMU_SHOOT_DOWN:
        value &= ~MMMU_SHOOT_DOWN_BUSY;
        break;
    case MMMU_DEBUG_INFO:
    case MMMU_HIT:
    case MMMU_MISS:
    case MMMU_STALL:
        return;
    }
    s->iommu_regs[slot][reg] = value;
}

/* Translation */
#define MMMU_CTRL_ENABLE        BIT(0)
#define MMMU_CTRL_BYPASS        BIT(8)
#define MMMU_CTRL_PT_INVALID    BIT(20)
#define MMMU_CTRL_WRITE_VIOL    BIT(12)
#define MMMU_CTRL_CAP_EXCEEDED  BIT(27)
#define MMMU_PT_PA_BASE         0x04
#define MMMU_ADDR_CAP           0x14
#define MMMU_BYPASS_START       0x1c
#define MMMU_BYPASS_END         0x20
#define MMMU_ILLEGAL_ADR        0x30
#define MMMU_REG_ENABLE         BIT(31)
#define MMMU_PTE_VALID          BIT(28)
#define MMMU_PTE_WRITEABLE      BIT(29)
#define MMMU_PTE_PAGE_MASK      0x0fffffffu
#define MMMU_PAGE_SHIFT         12
#define MMMU_BYPASS_SHIFT       28          /* DEBUG_INFO has no BYPASS_4M */
#define MMMU_VA_SIZE            (1ULL << 40)
#define MMMU_DRAM_SPAN          (64ULL << 30)   /* below the "axi" space */

static const unsigned bcm2712_glue_xlat_slot[BCM2712_GLUE_NUM_XLAT] = {
    2, 4, 5
};

static IOMMUTLBEntry bcm2712_glue_iommu_translate(IOMMUMemoryRegion *iommu,
                                                  hwaddr addr,
                                                  IOMMUAccessFlags flag,
                                                  int iommu_idx)
{
    BCM2712GlueXlat *x = container_of(iommu, BCM2712GlueXlat, iommu);
    uint32_t *r = x->glue->iommu_regs[x->slot];
    uint32_t ctrl = r[0], l1, pte, err = 0;
    hwaddr page = addr & ~((hwaddr)(1 << MMMU_PAGE_SHIFT) - 1), pa;
    IOMMUTLBEntry e = {
        .target_as = &address_space_memory,
        .iova = page,
        .translated_addr = page,
        .addr_mask = (1 << MMMU_PAGE_SHIFT) - 1,
        .perm = IOMMU_RW,
    };
    uint32_t cap = r[MMMU_ADDR_CAP / 4];
    uint32_t byp_s = r[MMMU_BYPASS_START / 4], byp_e = r[MMMU_BYPASS_END / 4];

    /* Disabled, bypassed, or below the aperture: addresses pass through */
    if (!(ctrl & MMMU_CTRL_ENABLE) || (ctrl & MMMU_CTRL_BYPASS) ||
        ((byp_e & MMMU_REG_ENABLE) &&
         addr < ((hwaddr)(byp_e & ~MMMU_REG_ENABLE) << MMMU_BYPASS_SHIFT) &&
         addr >= ((byp_s & MMMU_REG_ENABLE) ?
                  (hwaddr)(byp_s & 0xfffffff) << MMMU_BYPASS_SHIFT : 0))) {
        e.iova = e.translated_addr = addr & ~((1ULL << MMMU_BYPASS_SHIFT) - 1);
        e.addr_mask = (1ULL << MMMU_BYPASS_SHIFT) - 1;
        return e;
    }
    if ((cap & MMMU_REG_ENABLE) &&
        addr >= ((hwaddr)((cap & 0xffff) + 1) << MMMU_BYPASS_SHIFT)) {
        err = MMMU_CTRL_CAP_EXCEEDED;
    } else {
        hwaddr l1a = ((hwaddr)r[MMMU_PT_PA_BASE / 4] << MMMU_PAGE_SHIFT) +
                     (addr >> 22) * 4;

        l1 = address_space_ldl_le(&address_space_memory, l1a,
                                  MEMTXATTRS_UNSPECIFIED, NULL);
        if (!(l1 & MMMU_PTE_VALID)) {
            err = MMMU_CTRL_PT_INVALID;
        } else {
            hwaddr l2a = ((hwaddr)(l1 & MMMU_PTE_PAGE_MASK) << MMMU_PAGE_SHIFT)
                         + ((addr >> MMMU_PAGE_SHIFT) & 1023) * 4;

            pte = address_space_ldl_le(&address_space_memory, l2a,
                                       MEMTXATTRS_UNSPECIFIED, NULL);
            if (!(pte & MMMU_PTE_VALID)) {
                err = MMMU_CTRL_PT_INVALID;
            } else {
                pa = (hwaddr)(pte & MMMU_PTE_PAGE_MASK) << MMMU_PAGE_SHIFT;
                e.translated_addr = pa;
                if (!(pte & MMMU_PTE_WRITEABLE)) {
                    e.perm = IOMMU_RO;
                    if (flag & IOMMU_WO) {
                        err = MMMU_CTRL_WRITE_VIOL;
                    }
                }
            }
        }
    }
    if (err) {
        /* Faults are redirected to the "illegal address" default page */
        qemu_log_mask(LOG_GUEST_ERROR,
                      "bcm2712-iommu%u: fault 0x%x at 0x%" HWADDR_PRIx "\n",
                      x->slot, err, addr);
        r[0] |= err;
        e.perm = IOMMU_RW;
        if (r[MMMU_ILLEGAL_ADR / 4] & MMMU_REG_ENABLE) {
            e.translated_addr = (hwaddr)(r[MMMU_ILLEGAL_ADR / 4] &
                                         MMMU_PTE_PAGE_MASK) << MMMU_PAGE_SHIFT;
        } else {
            e.perm = IOMMU_NONE;
        }
    }
    return e;
}

MemoryRegion *bcm2712_glue_iommu_dma_mr(BCM2712GlueState *s, unsigned slot)
{
    for (int i = 0; i < BCM2712_GLUE_NUM_XLAT; i++) {
        if (s->xlat[i].slot == slot) {
            return &s->xlat[i].view;
        }
    }
    return NULL;
}

static const MemoryRegionOps bcm2712_glue_iommu_ops = {
    .read = bcm2712_glue_iommu_read,
    .write = bcm2712_glue_iommu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

/* ---------------------------------------------------------------------- */
/* Board wiring */

static void bcm2712_glue_act_led(void *opaque, int n, int level)
{
    BCM2712GlueState *s = opaque;
    bool on = !level;           /* active low */

    if (on != s->act_led) {
        s->act_led = on;
        trace_bcm2712_glue_led("ACT", on);
        qemu_set_irq(s->act_led_out, on);
    }
}

static void bcm2712_glue_pwr_led(void *opaque, int n, int level)
{
    BCM2712GlueState *s = opaque;
    bool on = !level;           /* active low */

    if (on != s->pwr_led) {
        s->pwr_led = on;
        trace_bcm2712_glue_led("PWR", on);
        qemu_set_irq(s->pwr_led_out, on);
    }
}

static void bcm2712_glue_rp1_run(void *opaque, int n, int level)
{
    BCM2712GlueState *s = opaque;

    trace_bcm2712_glue_gpio("RP1_RUN", level);
    qemu_set_irq(s->rp1_run, level);
}

static void bcm2712_glue_sd_power(void *opaque, int n, int level)
{
    BCM2712GlueState *s = opaque;

    if (n == 0) {
        s->sd_power = level;
        trace_bcm2712_glue_gpio("SD_PWR_ON", level);
    } else {
        s->sd_1v8 = level;
        trace_bcm2712_glue_gpio("SD_IOVDD_SEL", level);
    }
}

static void bcm2712_glue_release_button(void *opaque)
{
    BCM2712GlueState *s = opaque;

    trace_bcm2712_glue_power_button(0);
    qemu_set_irq(qdev_get_gpio_in(DEVICE(&s->gio), BCM2712_GIO_PWR_BUTTON),
                 1);
}

static void bcm2712_glue_powerdown(Notifier *n, void *opaque)
{
    BCM2712GlueState *s = container_of(n, BCM2712GlueState, powerdown);

    trace_bcm2712_glue_power_button(1);
    qemu_set_irq(qdev_get_gpio_in(DEVICE(&s->gio), BCM2712_GIO_PWR_BUTTON),
                 0);
    timer_mod(s->pwr_button_timer,
              qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 200);
}

static void bcm2712_glue_get_led(Object *obj, Visitor *v, const char *name,
                                 void *opaque, Error **errp)
{
    bool on = *(bool *)opaque;

    visit_type_bool(v, name, &on, errp);
}

/* ---------------------------------------------------------------------- */

static void bcm2712_glue_init(Object *obj)
{
    BCM2712GlueState *s = BCM2712_GLUE(obj);

    object_initialize_child(obj, "gio", &s->gio, TYPE_BRCMSTB_GPIO);
    object_initialize_child(obj, "gio-aon", &s->gio_aon, TYPE_BRCMSTB_GPIO);
    for (int i = 0; i < BCM2712_GLUE_NUM_L2; i++) {
        object_initialize_child(obj, bcm2712_glue_l2[i].name, &s->l2[i],
                                TYPE_BRCMSTB_L2_INTC);
    }
    object_initialize_child(obj, "dma32", &s->dma32, TYPE_BCM2835_DMA);

    memory_region_init(&s->container, obj, "bcm2712-glue",
                       BCM2712_GLUE_SIZE);

    for (int i = 0; i < BCM2712_GLUE_NUM_XLAT; i++) {
        BCM2712GlueXlat *x = &s->xlat[i];
        g_autofree char *name = g_strdup_printf("bcm2712-iommu%u",
                                                bcm2712_glue_xlat_slot[i]);
        g_autofree char *vname = g_strdup_printf("bcm2712-iommu%u-view",
                                                 bcm2712_glue_xlat_slot[i]);

        x->glue = s;
        x->slot = bcm2712_glue_xlat_slot[i];
        /*
         * The MMU sits on the path to memory (the low 64 GiB): bus
         * addresses above, such as the MSI controller's, pass by it.
         */
        memory_region_init_iommu(&x->iommu, sizeof(x->iommu),
                                 TYPE_BCM2712_IOMMU_MEMORY_REGION, obj,
                                 name, MMMU_DRAM_SPAN);
        memory_region_init_alias(&x->sys_alias, obj, vname,
                                 get_system_memory(), 0, MMMU_VA_SIZE);
        memory_region_init(&x->view, obj, vname, MMMU_VA_SIZE);
        memory_region_add_subregion_overlap(&x->view, 0, &x->sys_alias, 0);
        memory_region_add_subregion_overlap(&x->view, 0,
                                            MEMORY_REGION(&x->iommu), 1);
    }
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->container);

    qdev_init_gpio_out_named(DEVICE(obj), &s->rp1_run, "rp1-run", 1);
    qdev_init_gpio_out_named(DEVICE(obj), &s->act_led_out, "act-led", 1);
    qdev_init_gpio_out_named(DEVICE(obj), &s->pwr_led_out, "pwr-led", 1);
    qdev_init_gpio_in_named(DEVICE(obj), bcm2712_glue_act_led,
                            "stat-led-in", 1);
    qdev_init_gpio_in_named(DEVICE(obj), bcm2712_glue_pwr_led,
                            "pwr-led-in", 1);
    qdev_init_gpio_in_named(DEVICE(obj), bcm2712_glue_rp1_run,
                            "rp1-run-in", 1);
    qdev_init_gpio_in_named(DEVICE(obj), bcm2712_glue_sd_power,
                            "sd-power-in", 2);

    object_property_add(obj, "act-led", "bool", NULL, bcm2712_glue_get_led,
                        NULL, NULL, &s->act_led);
    object_property_set_description(obj, "act-led",
                                    "The green ACT LED is lit");
    object_property_add(obj, "pwr-led", "bool", NULL, bcm2712_glue_get_led,
                        NULL, NULL, &s->pwr_led);
    object_property_set_description(obj, "pwr-led",
                                    "The red PWR LED is lit");
    s->pwr_button_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL,
                                       bcm2712_glue_release_button, s);
}

static bool bcm2712_glue_realize_gpio(BCM2712GlueState *s,
                                      BrcmstbGpioState *g, hwaddr ofs,
                                      uint32_t w0, uint32_t w1, Error **errp)
{
    DeviceState *dev = DEVICE(g);
    QList *widths = qlist_new();

    qlist_append_int(widths, w0);
    qlist_append_int(widths, w1);
    qdev_prop_set_array(dev, "bank-widths", widths);
    if (!sysbus_realize(SYS_BUS_DEVICE(g), errp)) {
        return false;
    }
    memory_region_add_subregion(&s->container, ofs,
                                sysbus_mmio_get_region(SYS_BUS_DEVICE(g), 0));
    return true;
}

static void bcm2712_glue_realize(DeviceState *dev, Error **errp)
{
    BCM2712GlueState *s = BCM2712_GLUE(dev);
    DeviceState *gio = DEVICE(&s->gio), *aon = DEVICE(&s->gio_aon);
    bool c1 = s->stepping == 0xc1;
    uint64_t low;

    if (!s->gic || !s->ram) {
        error_setg(errp, "bcm2712-glue: 'gic' and 'ram' links are required");
        return;
    }

    /* L2 interrupt controllers */
    for (int i = 0; i < BCM2712_GLUE_NUM_L2; i++) {
        object_property_set_bool(OBJECT(&s->l2[i]), "edge",
                                 bcm2712_glue_l2[i].edge, &error_abort);
        object_property_set_bool(OBJECT(&s->l2[i]), "bcm2711",
                                 bcm2712_glue_l2[i].bcm2711, &error_abort);
        object_property_set_uint(OBJECT(&s->l2[i]), "latch-mask",
                                 bcm2712_glue_l2[i].latch, &error_abort);
        if (!sysbus_realize(SYS_BUS_DEVICE(&s->l2[i]), errp)) {
            return;
        }
        memory_region_add_subregion(&s->container, bcm2712_glue_l2[i].ofs,
            sysbus_mmio_get_region(SYS_BUS_DEVICE(&s->l2[i]), 0));
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->l2[i]), 0,
                           qdev_get_gpio_in(s->gic, bcm2712_glue_l2[i].spi));
    }

    /* GPIO: hardware bank widths of the stepping */
    if (!bcm2712_glue_realize_gpio(s, &s->gio, OFS_GIO, 32, c1 ? 22 : 4,
                                   errp) ||
        !bcm2712_glue_realize_gpio(s, &s->gio_aon, OFS_GIO_AON,
                                   c1 ? 17 : 15, 6, errp)) {
        return;
    }
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->gio), 0,
                       qdev_get_gpio_in(DEVICE(&s->l2[L2_MAIN_IRQ]), 0));

    /* Inputs float high (pull-ups) unless the board drives them */
    for (int i = 0; i < 32 + (c1 ? 22 : 4); i++) {
        qemu_set_irq(qdev_get_gpio_in(gio, i), 1);
    }
    for (int i = 0; i < (c1 ? 17 : 15); i++) {
        qemu_set_irq(qdev_get_gpio_in(aon, i), 1);
    }
    qemu_set_irq(qdev_get_gpio_in(aon, BCM2712_AON_SD_CDET_N),
                 !s->sd_card_present);
    qdev_connect_gpio_out(aon, BCM2712_AON_STAT_LED,
                          qdev_get_gpio_in_named(dev, "stat-led-in", 0));
    qdev_connect_gpio_out(aon, BCM2712_AON_RP1_RUN,
                          qdev_get_gpio_in_named(dev, "rp1-run-in", 0));
    qdev_connect_gpio_out(aon, BCM2712_AON_SD_PWR_ON,
                          qdev_get_gpio_in_named(dev, "sd-power-in", 0));
    qdev_connect_gpio_out(aon, BCM2712_AON_SD_IOVDD_SEL,
                          qdev_get_gpio_in_named(dev, "sd-power-in", 1));
    s->powerdown.notify = bcm2712_glue_powerdown;
    qemu_register_powerdown_notifier(&s->powerdown);

    /* Pin control register files */
    memory_region_init_io(&s->pinctrl_mr[0], OBJECT(s),
                          &bcm2712_glue_pinctrl_ops[0], s,
                          "bcm2712-pinctrl", 0x40);
    memory_region_add_subregion(&s->container, OFS_PINCTRL,
                                &s->pinctrl_mr[0]);
    memory_region_init_io(&s->pinctrl_mr[1], OBJECT(s),
                          &bcm2712_glue_pinctrl_ops[1], s,
                          "bcm2712-pinctrl-aon", 0x20);
    memory_region_add_subregion(&s->container, OFS_PINCTRL_AON,
                                &s->pinctrl_mr[1]);

    /* IOMMUs and IOMMU cache */
    memory_region_init_io(&s->iommu_mr, OBJECT(s), &bcm2712_glue_iommu_ops,
                          s, "bcm2712-iommu", 0x1000);
    memory_region_add_subregion(&s->container, OFS_IOMMU, &s->iommu_mr);

    /*
     * Legacy DMA: RAM as the 32-bit masters see it.  The first GiB at 0
     * and through the 0x40000000 and 0xc0000000 VideoCore aliases (which
     * hide the RAM behind them from these masters), the rest of the low
     * 4 GiB at its own address.
     */
    low = MIN(memory_region_size(s->ram), 1 * GiB);
    memory_region_init(&s->dma_view, OBJECT(s), "bcm2712-dma32-view",
                       4 * GiB);
    memory_region_init_alias(&s->dma_ram, OBJECT(s), "bcm2712-dma32-ram",
                             s->ram, 0,
                             MIN(memory_region_size(s->ram), 4 * GiB));
    memory_region_add_subregion(&s->dma_view, 0, &s->dma_ram);
    for (int i = 0; i < 3; i++) {
        static const hwaddr base[3] = { 0, 0x40000000, 0xc0000000 };

        memory_region_init_alias(&s->dma_alias[i], OBJECT(s),
                                 "bcm2712-dma32-alias", s->ram, 0, low);
        memory_region_add_subregion_overlap(&s->dma_view, base[i],
                                            &s->dma_alias[i], 1);
    }
    object_property_add_const_link(OBJECT(&s->dma32), "dma-mr",
                                   OBJECT(&s->dma_view));
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->dma32), errp)) {
        return;
    }
    memory_region_init_alias(&s->dma32_regs, OBJECT(s), "bcm2712-dma32",
                             sysbus_mmio_get_region(SYS_BUS_DEVICE(&s->dma32),
                                                    0),
                             0, BCM2712_GLUE_DMA32_CHANS * 0x100);
    memory_region_add_subregion(&s->container, OFS_DMA32, &s->dma32_regs);
    for (int i = 0; i < BCM2712_GLUE_DMA32_CHANS; i++) {
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->dma32), i,
                           qdev_get_gpio_in(s->gic, DMA32_SPI_BASE + i));
    }
}

static void bcm2712_glue_reset_hold(Object *obj, ResetType type)
{
    BCM2712GlueState *s = BCM2712_GLUE(obj);

    memset(s->pinctrl_regs, 0, sizeof(s->pinctrl_regs));
    memset(s->iommu_regs, 0, sizeof(s->iommu_regs));
    timer_del(s->pwr_button_timer);
    qemu_set_irq(qdev_get_gpio_in(DEVICE(&s->gio), BCM2712_GIO_PWR_BUTTON),
                 1);
}

static const VMStateDescription vmstate_bcm2712_glue = {
    .name = TYPE_BCM2712_GLUE,
    .version_id = 2,
    .minimum_version_id = 2,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_2DARRAY(pinctrl_regs, BCM2712GlueState, 2,
                               BCM2712_GLUE_PINCTRL_REGS),
        VMSTATE_UINT32_2DARRAY(iommu_regs, BCM2712GlueState,
                               BCM2712_GLUE_IOMMU_SLOTS,
                               BCM2712_GLUE_IOMMU_REGS),
        VMSTATE_TIMER_PTR(pwr_button_timer, BCM2712GlueState),
        VMSTATE_BOOL(act_led, BCM2712GlueState),
        VMSTATE_BOOL(pwr_led, BCM2712GlueState),
        VMSTATE_BOOL(sd_power, BCM2712GlueState),
        VMSTATE_BOOL(sd_1v8, BCM2712GlueState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property bcm2712_glue_props[] = {
    DEFINE_PROP_UINT32("stepping", BCM2712GlueState, stepping, 0xd0),
    DEFINE_PROP_BOOL("sd-card-present", BCM2712GlueState, sd_card_present,
                     true),
    DEFINE_PROP_LINK("ram", BCM2712GlueState, ram, TYPE_MEMORY_REGION,
                     MemoryRegion *),
    DEFINE_PROP_LINK("gic", BCM2712GlueState, gic, TYPE_DEVICE,
                     DeviceState *),
};

static void bcm2712_glue_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->realize = bcm2712_glue_realize;
    dc->vmsd = &vmstate_bcm2712_glue;
    dc->desc = "BCM2712 GPIO/pinctrl/L2-intc/IOMMU/DMA glue";
    dc->user_creatable = false;
    rc->phases.hold = bcm2712_glue_reset_hold;
    device_class_set_props(dc, bcm2712_glue_props);
}

static void bcm2712_glue_iommu_mr_class_init(ObjectClass *oc,
                                             const void *data)
{
    IOMMUMemoryRegionClass *imrc = IOMMU_MEMORY_REGION_CLASS(oc);

    imrc->translate = bcm2712_glue_iommu_translate;
}

static const TypeInfo bcm2712_glue_types[] = {
    {
        .name = TYPE_BCM2712_IOMMU_MEMORY_REGION,
        .parent = TYPE_IOMMU_MEMORY_REGION,
        .class_init = bcm2712_glue_iommu_mr_class_init,
    },
    {
        .name = TYPE_BCM2712_GLUE,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(BCM2712GlueState),
        .instance_init = bcm2712_glue_init,
        .class_init = bcm2712_glue_class_init,
    },
};

DEFINE_TYPES(bcm2712_glue_types)
