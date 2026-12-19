/*
 * Raspberry Pi 5 Model B machine
 *
 * Boots the way the Pi 5 EEPROM firmware hands over to the OS:
 *   - all cores in AArch64 EL2 (TF-A BL31 is replaced by QEMU's PSCI over SMC)
 *   - x0 = DTB, kernel_2712.img (Linux Image, gzip, ELF or raw binary)
 *   - raw binaries load at 0x80000, Linux Images at their text_offset
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qemu/cutils.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "hw/core/boards.h"
#include "hw/core/qdev-properties.h"
#include "hw/arm/boot.h"
#include "hw/arm/bcm2712.h"
#include "hw/arm/raspi5_fw.h"
#include "hw/arm/raspi5_thermal.h"
#include "hw/audio/pisound.h"
#include "hw/display/rp1_display.h"
#include "hw/display/rpi_touch_display2.h"
#include "hw/i2c/i2c.h"
#include "hw/media/dw9807.h"
#include "hw/media/rp1_cfe.h"
#include "hw/media/sony_ccs.h"
#include "hw/misc/rp2040_gpio_bridge.h"
#include "hw/misc/rpi_poe_hat.h"
#include "hw/nvram/eeprom_at24c.h"
#include "chardev/char.h"
#include "hw/sd/sd.h"
#include "hw/char/bcm43xx_bt.h"
#include "hw/net/bcm43455.h"
#include "system/system.h"
#include "system/blockdev.h"
#include "system/block-backend.h"
#include "system/device_tree.h"
#include "system/reset.h"
#include "qom/object.h"
#include <libfdt.h>

#define TYPE_RASPI5B_MACHINE MACHINE_TYPE_NAME("raspi5b")
OBJECT_DECLARE_SIMPLE_TYPE(Raspi5bMachineState, RASPI5B_MACHINE)

struct Raspi5bMachineState {
    MachineState parent_obj;

    BCM2712State soc;
    struct arm_boot_info binfo;
    char *stepping;
    uint64_t serial;

    /* fw: firmware-provided display, memory split and sensors */
    Raspi5FwDtInfo fw;
    uint32_t fb_width;
    uint32_t fb_height;
    uint32_t fb_bpp;
    uint32_t temperature;       /* m°C */
    bool temperature_set;       /* ...pinned there */
    int32_t ambient;            /* m°C, the room around the board */
    Raspi5ThermalState thermal; /* SoC, Active Cooler and board */
    bool kms_fallback;
    bool hdmi1;                 /* a monitor on HDMI1 too */
    uint32_t boot_mode;         /* device the boot loader booted from */
    uint32_t reset_status;      /* PM_RSTS of this start, 0: power-on */
    char *hat;                  /* HAT on the 40-pin header */
    char *hat_eeprom;           /* image of its ID EEPROM */
    char *midi;                 /* chardev id for the HAT's MIDI port */
    char *bt_audiodev;          /* what the virtual BT speaker plays to */
    char *bt_wav;               /* ...and the WAV file it writes */
    char *bt_codecs;            /* the A2DP codecs it offers */
    char *bt_mic;               /* its microphone (HFP, duplex codecs) */
    char *bt_hfp_wav;           /* the WAV its hands-free unit writes */
    char *bt_bond_file;         /* where the virtual BT devices keep bonds */
    char *bt_io_cap;            /* ...and what they can show/input */
    char *cam[2];               /* camera module on the CAM/DISP 0/1 port */
    char *cam_image;            /* PPM scene for the camera(s) */
    char *dsi_panel[2];         /* what is on the DISP0/DISP1 connectors */
};

#define RASPI5_HAT_EEPROM_SIZE  4096

/* New-style revision code, see Raspberry Pi docs "Revision codes" */
static uint32_t raspi5_board_rev(uint64_t ram_size, bool d0)
{
    int memcode;

    switch (ram_size) {
    case 1 * GiB:
        memcode = 2;
        break;
    case 2 * GiB:
        memcode = 3;
        break;
    case 4 * GiB:
        memcode = 4;
        break;
    case 8 * GiB:
        memcode = 5;
        break;
    case 16 * GiB:
        memcode = 6;
        break;
    default:
        return 0;
    }
    return (1u << 23)          /* new style */
         | (memcode << 20)
         | (0 << 16)           /* manufacturer: Sony UK */
         | (4 << 12)           /* processor: BCM2712 */
         | (0x17 << 4)         /* type: 5B */
         | (d0 ? 1 : 0);       /* revision */
}

static void raspi5_modify_dtb(const struct arm_boot_info *info, void *fdt)
{
    Raspi5bMachineState *s = container_of(info, Raspi5bMachineState, binfo);
    uint32_t rev = s->soc.board_rev;
    int off;

    /* What the Pi firmware adds before handing over the DT */
    off = fdt_path_offset(fdt, "/system");
    if (off < 0) {
        off = fdt_add_subnode(fdt, 0, "system");
    }
    if (off >= 0) {
        uint64_t serial = cpu_to_fdt64(s->serial);

        fdt_setprop_u32(fdt, off, "linux,revision", rev);
        fdt_setprop(fdt, off, "linux,serial", &serial, sizeof(serial));
    }

    off = fdt_path_offset(fdt, "/chosen");
    if (off >= 0) {
        g_autofree char *serial = g_strdup_printf("%016" PRIx64, s->serial);

        fdt_setprop_u32(fdt, off, "rpi-boardrev-ext", 0);
        fdt_setprop_u32(fdt, off, "rpi-min-boot-ver", 0);
        fdt_setprop_string(fdt, off, "rpi-serial64", serial);
    }

    /* fw: memory split, firmware /chosen nodes, display fallback */
    s->fw.mac = s->soc.property.macaddr.a;
    raspi5_fw_fixup_fdt(fdt, &s->fw);
    raspi5_fw_register_boot_state(info->dtb_start, &s->fw, &s->soc.property,
                                  &s->soc.powermgt);
}

/*
 * HATs: Pisound on SPI0 (chip select = GPIO8 as with the Pi 5's
 * cs-gpios; GPIO8 idles high through its reset pull-up) clocking I2S1.
 * A HAT's ID EEPROM (a 24C32 at 0x50 on the ID pins, GPIO0/1: RP1
 * I2C0) holds "hat-eeprom", an eepmake image.
 */
static void raspi5_attach_hat_eeprom(Raspi5bMachineState *s)
{
    g_autofree gchar *data = NULL;
    g_autoptr(GError) err = NULL;
    gsize len;

    if (!s->hat_eeprom) {
        return;
    }
    if (!g_file_get_contents(s->hat_eeprom, &data, &len, &err)) {
        error_report("raspi5b: hat-eeprom: %s", err->message);
        exit(1);
    }
    if (len > RASPI5_HAT_EEPROM_SIZE) {
        error_report("raspi5b: hat-eeprom: %s is larger than the %d bytes "
                     "of a 24C32", s->hat_eeprom, RASPI5_HAT_EEPROM_SIZE);
        exit(1);
    }
    at24c_eeprom_init_rom(s->soc.rp1->i2c[0].bus, 0x50,
                          RASPI5_HAT_EEPROM_SIZE, (uint8_t *)data, len);
}

static void raspi5_attach_hat(Raspi5bMachineState *s)
{
    RP1State *rp1 = s->soc.rp1;
    Chardev *chr = NULL;

    raspi5_attach_hat_eeprom(s);

    if (s->midi) {
        chr = qemu_chr_find(s->midi);
        if (!chr) {
            error_report("raspi5b: midi: chardev '%s' not found", s->midi);
            exit(1);
        }
    }
    if (!s->hat || !strcmp(s->hat, "none")) {
        if (chr) {
            warn_report("raspi5b: midi= has no effect without a HAT");
        }
        return;
    }
    if (!strcmp(s->hat, "pisound")) {
        DeviceState *dev = pisound_attach(rp1_get_spi(rp1, 0)->bus, NULL,
                                          &rp1->i2s[1], chr, &error_fatal);

        /* chip select: RP1 connects SPI0 CS0 (GPIO8) at machine done */
        pisound_connect_gpios(dev, DEVICE(rp1), RP1_GPIO_IN_NAME,
                              RP1_GPIO_OUT_NAME, -1);
        return;
    }
    if (!strcmp(s->hat, "poe-plus")) {
        /* its MCU on the ID pins' bus, which the firmware talks to */
        I2CSlave *hat = i2c_slave_new(TYPE_RPI_POE_HAT, 0x51);

        object_property_add_child(OBJECT(s), "poe-hat", OBJECT(hat));
        i2c_slave_realize_and_unref(hat, rp1->i2c[0].bus, &error_fatal);
        s->soc.property.poe_hat = RPI_POE_HAT(hat);
        s->thermal.poe_hat = RPI_POE_HAT(hat);
        return;
    }
    g_assert_not_reached();
}

/*
 * Camera modules on the two CAM/DISP connectors: CAM1 (the overlays'
 * default) is wired to RP1 I2C4 and csi1, CAM0 to I2C6 and csi0.  The
 * Camera Module 3 (imx708) has its lens's focus motor next to the sensor
 * on the same I2C bus, the AI Camera (imx500) its RP2040 bridge.
 */
static const struct {
    const char *name;
    const char *type;
    uint8_t addr;
    bool wide, noir, mono;
    bool vcm;                   /* DW9817 focus motor at 0x0c */
    bool bridge;                /* RP2040 GPIO/SPI bridge at 0x40 */
} raspi5_cameras[] = {
    { "imx219", "imx219", 0x10 },
    { "imx708", TYPE_IMX708, 0x1a, .vcm = true },
    { "imx708-wide", TYPE_IMX708, 0x1a, .wide = true, .vcm = true },
    { "imx708-noir", TYPE_IMX708, 0x1a, .noir = true, .vcm = true },
    { "imx708-wide-noir", TYPE_IMX708, 0x1a, .wide = true, .noir = true,
      .vcm = true },
    { "imx477", TYPE_IMX477, 0x1a },
    { "imx296", "imx296", 0x1a },
    { "imx296-mono", "imx296", 0x1a, .mono = true },
    { "imx500", TYPE_IMX500, 0x1a, .bridge = true },
};

static void raspi5_attach_cameras(Raspi5bMachineState *s)
{
    static const int i2c_bus[2] = { 6, 4 };
    RP1State *rp1 = s->soc.rp1;

    for (int i = 0; i < 2; i++) {
        I2CBus *bus = rp1->i2c[i2c_bus[i]].bus;
        I2CSlave *sensor;
        int m = -1;

        if (!s->cam[i] || !strcmp(s->cam[i], "none")) {
            continue;
        }
        for (int j = 0; j < ARRAY_SIZE(raspi5_cameras); j++) {
            if (!strcmp(s->cam[i], raspi5_cameras[j].name)) {
                m = j;
            }
        }
        if (m < 0) {
            g_autoptr(GString) names = g_string_new("none");

            for (int j = 0; j < ARRAY_SIZE(raspi5_cameras); j++) {
                g_string_append_printf(names, ", %s", raspi5_cameras[j].name);
            }
            error_report("raspi5b: cam%d: unknown camera '%s' (supported: "
                         "%s)", i, s->cam[i], names->str);
            exit(1);
        }
        sensor = i2c_slave_new(raspi5_cameras[m].type, raspi5_cameras[m].addr);
        if (s->cam_image) {
            qdev_prop_set_string(DEVICE(sensor), "image", s->cam_image);
        }
        if (raspi5_cameras[m].wide) {
            qdev_prop_set_bit(DEVICE(sensor), "wide", true);
        }
        if (raspi5_cameras[m].noir) {
            qdev_prop_set_bit(DEVICE(sensor), "noir", true);
        }
        if (raspi5_cameras[m].mono) {
            qdev_prop_set_bit(DEVICE(sensor), "mono", true);
        }
        if (raspi5_cameras[m].vcm) {
            I2CSlave *vcm = i2c_slave_new(TYPE_DW9807, 0x0c);

            object_property_add_child(OBJECT(s), i ? "camera1-vcm" :
                                      "camera0-vcm", OBJECT(vcm));
            i2c_slave_realize_and_unref(vcm, bus, &error_fatal);
            object_property_set_link(OBJECT(sensor), "vcm", OBJECT(vcm),
                                     &error_abort);
        }
        if (raspi5_cameras[m].bridge) {
            I2CSlave *bridge = i2c_slave_new(TYPE_RP2040_GPIO_BRIDGE, 0x40);

            object_property_add_child(OBJECT(s), i ? "camera1-bridge" :
                                      "camera0-bridge", OBJECT(bridge));
            i2c_slave_realize_and_unref(bridge, bus, &error_fatal);
        }
        object_property_add_child(OBJECT(s), i ? "camera1" : "camera0",
                                  OBJECT(sensor));
        i2c_slave_realize_and_unref(sensor, bus, &error_fatal);
        rp1_cfe_connect_sensor(&s->soc.cfe[i], OBJECT(sensor));
    }
}

/*
 * RP1's display outputs, each with its own graphic console (after the
 * firmware frame buffer's console 0): DSI0, DSI1, DPI, composite.  The
 * qdev ids make them addressable by QMP screendump/input-send-event.
 * A Raspberry Pi Touch Display can be connected to either DSI port, its
 * I2C side on the port's "i2c_csi_dsi" bus (DISP0: i2c6, DISP1: i2c4):
 *  - "7inch", the original 800x480 one: TC358762 bridge + ATTINY88 MCU
 *    at 0x45 + FT5406 touch at 0x38;
 *  - "touch2-7inch"/"touch2-5inch", Touch Display 2 (720x1280): ILI9881C
 *    DSI panel + panel MCU at 0x45 + Goodix GT911 touch at 0x5d;
 *  - "touch2-10inch", the 10.1" Touch Display 2 (1200x1920): ILI79600A
 *    DSI panel + the same MCU + its touch controller at 0x41/0x4f.
 * The connectors are CAM/DISP ports: a camera (cam0/cam1) and a panel
 * cannot share one.  No panel is connected unless asked for.
 */
/* Touch Display 2 variants: DSI panel and touch controller */
static const struct {
    const char *name;
    const char *lcd, *ts;
    uint8_t ts_addr;
    const char *ts_power;       /* its GPIO input the MCU drives */
} raspi5_touch2[] = {
    { "touch2-7inch", TYPE_ILI9881C, TYPE_GT911, 0x5d, "power" },
    { "touch2-5inch", TYPE_ILI9881C, TYPE_GT911, 0x5d, "power" },
    { "touch2-10inch", TYPE_ILI79600A, TYPE_ILI79600A_TS, 0x41, "reset-n" },
};

static DeviceState *raspi5_rp1_display(Raspi5bMachineState *s,
                                       const char *type, const char *id)
{
    DeviceState *dev = qdev_new(type);

    dev->id = g_strdup(id);
    object_property_add_child(OBJECT(s), id, OBJECT(dev));
    object_property_set_link(OBJECT(dev), "dma",
                             OBJECT(rp1_get_dma_mr(s->soc.rp1)),
                             &error_abort);
    return dev;
}

static void raspi5_attach_displays(Raspi5bMachineState *s)
{
    RP1State *rp1 = s->soc.rp1;
    SysBusDevice *sbd;
    DeviceState *dpi, *vec;

    for (int i = 0; i < 2; i++) {
        bool cam = s->cam[i] && strcmp(s->cam[i], "none");
        const char *panel = s->dsi_panel[i] ?: "none";
        int touch2 = -1;
        I2CBus *bus = rp1->i2c[i ? 4 : 6].bus;
        DeviceState *dev = raspi5_rp1_display(s, TYPE_RP1_DSI,
                                              i ? "rp1-dsi1" : "rp1-dsi0");
        DeviceState *mcu = NULL, *lcd = NULL;
        I2CSlave *ts = NULL;

        for (int j = 0; j < ARRAY_SIZE(raspi5_touch2); j++) {
            if (!strcmp(panel, raspi5_touch2[j].name)) {
                touch2 = j;
            }
        }
        if (strcmp(panel, "none") && strcmp(panel, "7inch") && touch2 < 0) {
            error_report("raspi5b: unknown dsi%d-panel '%s' (supported: "
                         "none, 7inch, touch2-7inch, touch2-5inch, "
                         "touch2-10inch)", i, panel);
            exit(1);
        }
        if (strcmp(panel, "none") && cam) {
            error_report("raspi5b: CAM/DISP %d has a camera (cam%d) and "
                         "a display (dsi%d-panel)", i, i, i);
            exit(1);
        }
        if (!strcmp(panel, "7inch")) {
            mcu = DEVICE(i2c_slave_create_simple(bus, TYPE_RPI_TS_MCU, 0x45));
            object_property_set_link(OBJECT(dev), "panel", OBJECT(mcu),
                                     &error_abort);
            ts = i2c_slave_new(TYPE_FT5406, 0x38);
        } else if (touch2 >= 0) {
            mcu = DEVICE(i2c_slave_create_simple(bus, TYPE_RPI_PANEL_V2_MCU,
                                                 0x45));
            lcd = qdev_new(raspi5_touch2[touch2].lcd);
            object_property_add_child(OBJECT(s), i ? "dsi1-lcd" : "dsi0-lcd",
                                      OBJECT(lcd));
            object_property_set_link(OBJECT(lcd), "mcu", OBJECT(mcu),
                                     &error_abort);
            qdev_realize_and_unref(lcd, NULL, &error_fatal);
            qdev_connect_gpio_out_named(mcu, "lcd-reset-n", 0,
                qdev_get_gpio_in_named(lcd, "reset-n", 0));
            object_property_set_link(OBJECT(dev), "panel", OBJECT(lcd),
                                     &error_abort);
            ts = i2c_slave_new(raspi5_touch2[touch2].ts,
                               raspi5_touch2[touch2].ts_addr);
        }
        qdev_prop_set_uint32(dev, "index", i);
        sbd = SYS_BUS_DEVICE(dev);
        sysbus_realize_and_unref(sbd, &error_fatal);
        rp1_map_peripheral(rp1, RP1_MIPI_DMA_BASE(i),
                           sysbus_mmio_get_region(sbd, 0), 1);
        rp1_map_peripheral(rp1, RP1_MIPI_DSI_BASE(i),
                           sysbus_mmio_get_region(sbd, 1), 1);
        /* MIPICFG (and so the MIPIn interrupt) is csi0/1's, see rp1_cfe.c */
        sysbus_connect_irq(sbd, 0, qdev_get_gpio_in_named(
                               DEVICE(&s->soc.cfe[i]), RP1_CFE_DSI_DMA_IRQ, 0));
        if (ts) {
            object_property_set_link(OBJECT(ts), "display", OBJECT(dev),
                                     &error_abort);
            i2c_slave_realize_and_unref(ts, bus, &error_fatal);
        }
        if (touch2 >= 0) {
            /* The DISP connectors have no touch interrupt: it is polled */
            qdev_connect_gpio_out_named(mcu, "touch-power", 0,
                qdev_get_gpio_in_named(DEVICE(ts),
                                       raspi5_touch2[touch2].ts_power, 0));
        }
    }

    dpi = raspi5_rp1_display(s, TYPE_RP1_DPI, "rp1-dpi");
    sbd = SYS_BUS_DEVICE(dpi);
    sysbus_realize_and_unref(sbd, &error_fatal);
    rp1_map_peripheral(rp1, RP1_DPI_BASE, sysbus_mmio_get_region(sbd, 0), 1);
    rp1_map_peripheral(rp1, RP1_VIDEO_OUT_CFG_BASE,
                       sysbus_mmio_get_region(sbd, 1), 1);
    sysbus_connect_irq(sbd, 0, rp1_get_source_irq(rp1, RP1_INT_VIDEO_OUT));

    vec = raspi5_rp1_display(s, TYPE_RP1_VEC, "rp1-vec");
    sbd = SYS_BUS_DEVICE(vec);
    sysbus_realize_and_unref(sbd, &error_fatal);
    rp1_map_peripheral(rp1, RP1_VEC_BASE, sysbus_mmio_get_region(sbd, 0), 1);
    sysbus_connect_irq(sbd, 0,
                       qdev_get_gpio_in_named(dpi, RP1_DPI_VEC_IRQ, 0));
}

/*
 * The microSD card's CID: a generic Phison-controller card as sold under
 * many brands (MID 0x27, OID "PH"), named after its size like those
 * ("SD32G"), product revision 3.0, a fixed serial number, made 06/2024
 */
static char *raspi5_sd_cid(int64_t size)
{
    int64_t gib = MAX(size, 0) >> 30;
    g_autofree char *pnm = gib < 100 ?
        g_strdup_printf("SD%02" PRId64 "G", gib) :
        g_strdup_printf("SD%03" PRId64, MIN(gib, 999));
    GString *cid = g_string_new("27");

    g_string_append_printf(cid, "%02x%02x", 'P', 'H');
    for (int i = 0; i < 5; i++) {
        g_string_append_printf(cid, "%02x", (uint8_t)pnm[i]);
    }
    g_string_append(cid, "30");             /* PRV */
    g_string_append(cid, "1c5e8a35");       /* PSN */
    g_string_append_printf(cid, "%03x%x", 2024 - 2000, 6);  /* MDT */
    return g_string_free(cid, false);
}

static void raspi5_init(MachineState *machine)
{
    Raspi5bMachineState *s = RASPI5B_MACHINE(machine);
    MachineClass *mc = MACHINE_GET_CLASS(machine);
    bool d0 = true;
    uint32_t rev;
    DriveInfo *di;
    BlockBackend *blk;
    BusState *bus;
    DeviceState *carddev;
    Chardev *bt;

    if (s->stepping) {
        if (!strcasecmp(s->stepping, "c1")) {
            d0 = false;
        } else if (strcasecmp(s->stepping, "d0")) {
            error_report("raspi5b: stepping must be c1 or d0");
            exit(1);
        }
    }

    rev = raspi5_board_rev(machine->ram_size, d0);
    if (!rev) {
        error_report("raspi5b: RAM size must be 1G, 2G, 4G, 8G or 16G");
        exit(1);
    }

    memory_region_add_subregion_overlap(get_system_memory(), 0,
                                        machine->ram, 0);

    object_initialize_child(OBJECT(machine), "soc", &s->soc, TYPE_BCM2712);
    object_property_add_const_link(OBJECT(&s->soc), "ram",
                                   OBJECT(machine->ram));
    object_property_set_uint(OBJECT(&s->soc), "board-rev", rev, &error_abort);
    object_property_set_uint(OBJECT(&s->soc), "stepping", d0 ? 0xd0 : 0xc1,
                             &error_abort);
    object_property_set_uint(OBJECT(&s->soc), "enabled-cpus", machine->smp.cpus,
                             &error_abort);
    object_property_set_str(OBJECT(&s->soc), "command-line",
                            machine->kernel_cmdline, &error_abort);

    /*
     * fw: the VideoCore keeps the top 4 MiB of the first GiB; with a
     * monitor the firmware frame buffer (the boot console) is just below
     * it, at a MiB boundary, and Linux gets the RAM below that
     */
    {
        uint64_t fb_size = ROUND_UP((uint64_t)s->fb_width * s->fb_height *
                                    (s->fb_bpp / 8), 1 * MiB);
        uint32_t vc_base = 1 * GiB - RASPI5_FW_VC_SIZE;
        uint32_t fb_base = vc_base - fb_size;

        if (s->fb_bpp != 16 && s->fb_bpp != 32) {
            error_report("raspi5b: fb-bpp must be 16 or 32");
            exit(1);
        }
        if (fb_size > 256 * MiB) {
            error_report("raspi5b: fb-width x fb-height too large");
            exit(1);
        }
        object_property_set_uint(OBJECT(&s->soc), "vcram-base", vc_base,
                                 &error_abort);
        object_property_set_uint(OBJECT(&s->soc), "vcram-size",
                                 RASPI5_FW_VC_SIZE, &error_abort);
        object_property_set_uint(OBJECT(&s->soc.fb), "fb-base", fb_base,
                                 &error_abort);
        object_property_set_uint(OBJECT(&s->soc.fb), "xres", s->fb_width,
                                 &error_abort);
        /* The monitors prefer the frame buffer's size */
        for (int i = 0; i < 2; i++) {
            object_property_set_uint(OBJECT(&s->soc.hdmi[i]), "xres",
                                     s->fb_width, &error_abort);
            object_property_set_uint(OBJECT(&s->soc.hdmi[i]), "yres",
                                     s->fb_height, &error_abort);
        }
        object_property_set_bool(OBJECT(&s->soc.hdmi[1]), "connected",
                                 s->hdmi1, &error_abort);
        object_property_set_uint(OBJECT(&s->soc.fb), "yres", s->fb_height,
                                 &error_abort);
        object_property_set_uint(OBJECT(&s->soc.fb), "bpp", s->fb_bpp,
                                 &error_abort);
        object_property_set_uint(OBJECT(&s->soc.property), "serial",
                                 s->serial, &error_abort);
        object_property_set_int(OBJECT(&s->soc.thermal), "temperature",
                                s->temperature, &error_abort);

        s->fw.ram_size = machine->ram_size;
        s->fw.vc_base = vc_base;
        s->fw.serial = s->serial;
        s->fw.board_rev = rev;
        s->fw.fb_base = fb_base;
        s->fw.fb_width = s->fb_width;
        s->fw.fb_height = s->fb_height;
        s->fw.fb_bpp = s->fb_bpp;
        s->fw.kms_fallback = s->kms_fallback;
    }

    /*
     * CYW43455 Bluetooth behind uarta: emulated, unless an 8th -serial is
     * given (0 is UART10, 1..6 are RP1 UART0..5)
     */
    bt = serial_hd(1 + RP1_NUM_UARTS);
    if (!bt) {
        bt = bcm43xx_bt_chardev_new("bcm43455-bt", &error_fatal);
        if (s->bt_audiodev || machine->audiodev) {
            object_property_set_str(OBJECT(bt), "a2dp-audiodev",
                                    s->bt_audiodev ?: machine->audiodev,
                                    &error_fatal);
        }
        if (s->bt_io_cap) {
            object_property_set_str(OBJECT(bt), "io-cap", s->bt_io_cap,
                                    &error_fatal);
        }
        if (s->bt_bond_file) {
            object_property_set_str(OBJECT(bt), "bond-file",
                                    s->bt_bond_file, &error_fatal);
        }
        if (s->bt_wav) {
            object_property_set_str(OBJECT(bt), "a2dp-wav", s->bt_wav,
                                    &error_fatal);
        }
        if (s->bt_codecs) {
            object_property_set_str(OBJECT(bt), "a2dp-codecs", s->bt_codecs,
                                    &error_fatal);
        }
        if (s->bt_mic) {
            object_property_set_str(OBJECT(bt), "mic", s->bt_mic,
                                    &error_fatal);
        }
        if (s->bt_hfp_wav) {
            object_property_set_str(OBJECT(bt), "hfp-wav", s->bt_hfp_wav,
                                    &error_fatal);
        }
    }
    qdev_prop_set_chr(DEVICE(&s->soc.uarta), "chardev", bt);

    if (machine->audiodev) {
        object_property_set_str(OBJECT(&s->soc), "audiodev",
                                machine->audiodev, &error_abort);
    }
    object_property_set_uint(OBJECT(&s->soc.powermgt), "reset-status",
                             s->reset_status, &error_abort);
    sysbus_realize(SYS_BUS_DEVICE(&s->soc), &error_fatal);
    s->fw.cooling_fan = s->soc.rp1 && s->soc.rp1->fan_max_rpm;

    /* the SoC warms with its work and the fan cools it */
    object_initialize_child(OBJECT(machine), "thermal", &s->thermal,
                            TYPE_RASPI5_THERMAL);
    for (int i = 0; i < MIN(machine->smp.cpus, RASPI5_THERMAL_NCPUS); i++) {
        g_autofree char *name = g_strdup_printf("cpu%d", i);

        object_property_set_link(OBJECT(&s->thermal), name,
                                 OBJECT(&s->soc.cpu[i]), &error_abort);
    }
    object_property_set_link(OBJECT(&s->thermal), "firmware",
                             OBJECT(&s->soc.property), &error_abort);
    object_property_set_link(OBJECT(&s->thermal), "sensor",
                             OBJECT(&s->soc.thermal), &error_abort);
    if (s->soc.rp1) {
        object_property_set_link(OBJECT(&s->thermal), "rp1",
                                 OBJECT(s->soc.rp1), &error_abort);
    }
    qdev_prop_set_int32(DEVICE(&s->thermal), "ambient", s->ambient);
    qdev_prop_set_bit(DEVICE(&s->thermal), "pinned", s->temperature_set);
    qdev_realize(DEVICE(&s->thermal), NULL, &error_fatal);
    raspi5_attach_hat(s);
    raspi5_attach_cameras(s);
    raspi5_attach_displays(s);
    s->fw.bootloader_timestamp = s->soc.property.bootloader_timestamp;
    s->fw.bootloader_update_time =
        s->soc.property.bootloader_update_time ?: s->fw.bootloader_timestamp;
    s->fw.boot_mode = s->boot_mode;
    bcm2712_firmware_duid(&s->soc.property, s->fw.duid);
    bcm2712_firmware_bootloader_hash(s->fw.bootloader_version);
    s->fw.bootloader_config =
        bcm2712_firmware_bootloader_config(&s->soc.property);

    /* microSD card on sdio1 */
    di = drive_get(IF_SD, 0, 0);
    blk = di ? blk_by_legacy_dinfo(di) : NULL;
    bus = qdev_get_child_bus(DEVICE(&s->soc.sdio1), "sd-bus");
    if (!bus) {
        error_report("raspi5b: no SD bus");
        exit(1);
    }
    carddev = qdev_new(TYPE_SD_CARD);
    qdev_prop_set_drive_err(carddev, "drive", blk, &error_fatal);
    /* a UHS-I card, which Linux runs at SDR104 as on a Pi 5 */
    qdev_prop_set_uint8(carddev, "uhs", UHS_I);
    if (blk) {
        g_autofree char *cid = raspi5_sd_cid(blk_getlength(blk));

        qdev_prop_set_string(carddev, "cid", cid);
    }
    qdev_realize_and_unref(carddev, bus, &error_fatal);

    /* CYW43455 Wi-Fi on sdio2 (uplink: -nic <backend>,model=bcm43455) */
    bcm43455_wlan_create(qdev_get_child_bus(DEVICE(&s->soc.sdio2), "sd-bus"),
                         &error_fatal);

    /* fw: Linux gets the RAM below the VideoCore carve-out first */
    s->binfo.ram_size = raspi5_fw_first_bank(&s->fw);
    s->binfo.loader_start = 0;
    s->binfo.board_id = 0xffffffff;
    s->binfo.psci_conduit = QEMU_PSCI_CONDUIT_SMC;
    s->binfo.modify_dtb = raspi5_modify_dtb;
    s->binfo.gic_cpu_if_addr = BCM2712_GIC_BASE + 0x2000;
    (void)mc;

    arm_load_kernel(&s->soc.cpu[0], machine, &s->binfo);
}

static char *raspi5_get_stepping(Object *obj, Error **errp)
{
    return g_strdup(RASPI5B_MACHINE(obj)->stepping ?: "d0");
}

static void raspi5_set_stepping(Object *obj, const char *v, Error **errp)
{
    Raspi5bMachineState *s = RASPI5B_MACHINE(obj);

    g_free(s->stepping);
    s->stepping = g_strdup(v);
}

static bool raspi5_get_kms_fallback(Object *obj, Error **errp)
{
    return RASPI5B_MACHINE(obj)->kms_fallback;
}

static void raspi5_set_kms_fallback(Object *obj, bool v, Error **errp)
{
    RASPI5B_MACHINE(obj)->kms_fallback = v;
}

static bool raspi5_get_hdmi1(Object *obj, Error **errp)
{
    return RASPI5B_MACHINE(obj)->hdmi1;
}

static void raspi5_set_hdmi1(Object *obj, bool v, Error **errp)
{
    RASPI5B_MACHINE(obj)->hdmi1 = v;
}

/* BOOT_ORDER's numbers for the boot devices */
static const char *const raspi5_boot_modes[] = {
    [1] = "sd", [4] = "usb", [6] = "nvme",
};

static void raspi5_get_reset_status(Object *obj, Visitor *v,
                                    const char *name, void *opaque,
                                    Error **errp)
{
    visit_type_uint32(v, name, &RASPI5B_MACHINE(obj)->reset_status, errp);
}

static void raspi5_set_reset_status(Object *obj, Visitor *v,
                                    const char *name, void *opaque,
                                    Error **errp)
{
    visit_type_uint32(v, name, &RASPI5B_MACHINE(obj)->reset_status, errp);
}

static char *raspi5_get_boot_mode(Object *obj, Error **errp)
{
    return g_strdup(raspi5_boot_modes[RASPI5B_MACHINE(obj)->boot_mode]);
}

static void raspi5_set_boot_mode(Object *obj, const char *v, Error **errp)
{
    for (int i = 0; i < ARRAY_SIZE(raspi5_boot_modes); i++) {
        if (raspi5_boot_modes[i] && !strcmp(v, raspi5_boot_modes[i])) {
            RASPI5B_MACHINE(obj)->boot_mode = i;
            return;
        }
    }
    error_setg(errp, "unknown boot-mode '%s' (supported: sd, usb, nvme)", v);
}

static char *raspi5_get_hat(Object *obj, Error **errp)
{
    return g_strdup(RASPI5B_MACHINE(obj)->hat ?: "none");
}

static void raspi5_set_hat(Object *obj, const char *v, Error **errp)
{
    Raspi5bMachineState *s = RASPI5B_MACHINE(obj);

    if (strcmp(v, "none") && strcmp(v, "pisound") && strcmp(v, "poe-plus")) {
        error_setg(errp, "unknown HAT '%s' (supported: none, pisound, "
                   "poe-plus)", v);
        return;
    }
    g_free(s->hat);
    s->hat = g_strdup(v);
}

static char *raspi5_get_hat_eeprom(Object *obj, Error **errp)
{
    return g_strdup(RASPI5B_MACHINE(obj)->hat_eeprom);
}

static void raspi5_set_hat_eeprom(Object *obj, const char *v, Error **errp)
{
    Raspi5bMachineState *s = RASPI5B_MACHINE(obj);

    g_free(s->hat_eeprom);
    s->hat_eeprom = g_strdup(v);
}

static char *raspi5_get_midi(Object *obj, Error **errp)
{
    return g_strdup(RASPI5B_MACHINE(obj)->midi);
}

static void raspi5_set_midi(Object *obj, const char *v, Error **errp)
{
    Raspi5bMachineState *s = RASPI5B_MACHINE(obj);

    g_free(s->midi);
    s->midi = g_strdup(v);
}

static char *raspi5_get_bt_audiodev(Object *obj, Error **errp)
{
    return g_strdup(RASPI5B_MACHINE(obj)->bt_audiodev);
}

static void raspi5_set_bt_audiodev(Object *obj, const char *v, Error **errp)
{
    Raspi5bMachineState *s = RASPI5B_MACHINE(obj);

    g_free(s->bt_audiodev);
    s->bt_audiodev = g_strdup(v);
}

static char *raspi5_get_bt_io_cap(Object *obj, Error **errp)
{
    return g_strdup(RASPI5B_MACHINE(obj)->bt_io_cap);
}

static void raspi5_set_bt_io_cap(Object *obj, const char *v, Error **errp)
{
    Raspi5bMachineState *s = RASPI5B_MACHINE(obj);

    g_free(s->bt_io_cap);
    s->bt_io_cap = g_strdup(v);
}

static char *raspi5_get_bt_bond_file(Object *obj, Error **errp)
{
    return g_strdup(RASPI5B_MACHINE(obj)->bt_bond_file);
}

static void raspi5_set_bt_bond_file(Object *obj, const char *v, Error **errp)
{
    Raspi5bMachineState *s = RASPI5B_MACHINE(obj);

    g_free(s->bt_bond_file);
    s->bt_bond_file = g_strdup(v);
}

static char *raspi5_get_bt_wav(Object *obj, Error **errp)
{
    return g_strdup(RASPI5B_MACHINE(obj)->bt_wav);
}

static void raspi5_set_bt_wav(Object *obj, const char *v, Error **errp)
{
    Raspi5bMachineState *s = RASPI5B_MACHINE(obj);

    g_free(s->bt_wav);
    s->bt_wav = g_strdup(v);
}

static char *raspi5_get_bt_codecs(Object *obj, Error **errp)
{
    return g_strdup(RASPI5B_MACHINE(obj)->bt_codecs);
}

static void raspi5_set_bt_codecs(Object *obj, const char *v, Error **errp)
{
    Raspi5bMachineState *s = RASPI5B_MACHINE(obj);

    g_free(s->bt_codecs);
    s->bt_codecs = g_strdup(v);
}

static char *raspi5_get_bt_mic(Object *obj, Error **errp)
{
    return g_strdup(RASPI5B_MACHINE(obj)->bt_mic);
}

static void raspi5_set_bt_mic(Object *obj, const char *v, Error **errp)
{
    Raspi5bMachineState *s = RASPI5B_MACHINE(obj);

    g_free(s->bt_mic);
    s->bt_mic = g_strdup(v);
}

static char *raspi5_get_bt_hfp_wav(Object *obj, Error **errp)
{
    return g_strdup(RASPI5B_MACHINE(obj)->bt_hfp_wav);
}

static void raspi5_set_bt_hfp_wav(Object *obj, const char *v, Error **errp)
{
    Raspi5bMachineState *s = RASPI5B_MACHINE(obj);

    g_free(s->bt_hfp_wav);
    s->bt_hfp_wav = g_strdup(v);
}

static char *raspi5_get_cam(Raspi5bMachineState *s, int i)
{
    return g_strdup(s->cam[i] ?: "none");
}

static void raspi5_set_cam(Raspi5bMachineState *s, int i, const char *v)
{
    g_free(s->cam[i]);
    s->cam[i] = g_strdup(v);
}

static char *raspi5_get_cam0(Object *obj, Error **errp)
{
    return raspi5_get_cam(RASPI5B_MACHINE(obj), 0);
}

static void raspi5_set_cam0(Object *obj, const char *v, Error **errp)
{
    raspi5_set_cam(RASPI5B_MACHINE(obj), 0, v);
}

static char *raspi5_get_cam1(Object *obj, Error **errp)
{
    return raspi5_get_cam(RASPI5B_MACHINE(obj), 1);
}

static void raspi5_set_cam1(Object *obj, const char *v, Error **errp)
{
    raspi5_set_cam(RASPI5B_MACHINE(obj), 1, v);
}

static char *raspi5_get_cam_image(Object *obj, Error **errp)
{
    return g_strdup(RASPI5B_MACHINE(obj)->cam_image);
}

static void raspi5_set_cam_image(Object *obj, const char *v, Error **errp)
{
    Raspi5bMachineState *s = RASPI5B_MACHINE(obj);

    g_free(s->cam_image);
    s->cam_image = g_strdup(v);
}

/* Whether a device embedded in the machine is initialized and realized */
static bool raspi5_dev_realized(void *dev)
{
    return OBJECT(dev)->class && DEVICE(dev)->realized;
}

/* What the sensor reads now */
static void raspi5_get_temperature(Object *obj, Visitor *v,
                                   const char *name, void *opaque,
                                   Error **errp)
{
    Raspi5bMachineState *s = RASPI5B_MACHINE(obj);
    uint32_t t = s->temperature;

    if (raspi5_dev_realized(&s->soc.thermal)) {
        t = MAX(s->soc.thermal.temperature, 0);
    }
    visit_type_uint32(v, name, &t, errp);
}

/* Settable at run time: the thermal sensor stays there from then on */
static void raspi5_set_temperature(Object *obj, Visitor *v,
                                   const char *name, void *opaque,
                                   Error **errp)
{
    Raspi5bMachineState *s = RASPI5B_MACHINE(obj);
    uint32_t t;

    if (!visit_type_uint32(v, name, &t, errp)) {
        return;
    }
    if (t > 150000) {
        error_setg(errp, "temperature must be at most 150000 (150 C)");
        return;
    }
    s->temperature = t;
    s->temperature_set = true;
    if (raspi5_dev_realized(&s->thermal)) {
        raspi5_thermal_pin(&s->thermal, t);
    }
}

static void raspi5_get_ambient(Object *obj, Visitor *v, const char *name,
                               void *opaque, Error **errp)
{
    visit_type_int32(v, name, &RASPI5B_MACHINE(obj)->ambient, errp);
}

/* Settable at run time: the board then warms or cools towards it */
static void raspi5_set_ambient(Object *obj, Visitor *v, const char *name,
                               void *opaque, Error **errp)
{
    Raspi5bMachineState *s = RASPI5B_MACHINE(obj);
    int32_t t;

    if (!visit_type_int32(v, name, &t, errp)) {
        return;
    }
    if (t < -40000 || t > 85000) {
        error_setg(errp, "ambient must be -40000 to 85000 (-40 to 85 C)");
        return;
    }
    s->ambient = t;
    if (raspi5_dev_realized(&s->thermal)) {
        s->thermal.ambient = t;
    }
}

static char *raspi5_get_dsi0_panel(Object *obj, Error **errp)
{
    return g_strdup(RASPI5B_MACHINE(obj)->dsi_panel[0] ?: "none");
}

static void raspi5_set_dsi0_panel(Object *obj, const char *v, Error **errp)
{
    Raspi5bMachineState *s = RASPI5B_MACHINE(obj);

    g_free(s->dsi_panel[0]);
    s->dsi_panel[0] = g_strdup(v);
}

static char *raspi5_get_dsi1_panel(Object *obj, Error **errp)
{
    return g_strdup(RASPI5B_MACHINE(obj)->dsi_panel[1] ?: "none");
}

static void raspi5_set_dsi1_panel(Object *obj, const char *v, Error **errp)
{
    Raspi5bMachineState *s = RASPI5B_MACHINE(obj);

    g_free(s->dsi_panel[1]);
    s->dsi_panel[1] = g_strdup(v);
}

static void raspi5_instance_init(Object *obj)
{
    Raspi5bMachineState *s = RASPI5B_MACHINE(obj);

    s->serial = 0x5c3e91a7e5a1c0deULL;   /* 64 bits, as on a Pi 5 */

    /* fw: display, sensors */
    s->fb_width = 1920;
    s->fb_height = 1080;
    s->fb_bpp = 16;      /* framebuffer_depth's default */
    s->temperature = 45000;
    s->ambient = 25000;
    s->kms_fallback = false;
    s->boot_mode = 1;
    object_property_add_uint64_ptr(obj, "serial", &s->serial,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_set_description(obj, "serial",
        "Board serial number (OTP rows 31 and 35, DT serial-number)");
    object_property_add_uint32_ptr(obj, "fb-width", &s->fb_width,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_set_description(obj, "fb-width",
        "Firmware frame buffer width (default 1920)");
    object_property_add_uint32_ptr(obj, "fb-height", &s->fb_height,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_set_description(obj, "fb-height",
        "Firmware frame buffer height (default 1080)");
    object_property_add_uint32_ptr(obj, "fb-bpp", &s->fb_bpp,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_set_description(obj, "fb-bpp",
        "Firmware frame buffer depth, 16 or 32 (default 16)");
    object_property_add(obj, "temperature", "uint32", NULL,
                        raspi5_get_temperature, raspi5_set_temperature,
                        NULL, NULL);
    object_property_set_description(obj, "temperature",
        "SoC temperature in millidegrees Celsius: reads what the sensor "
        "reads; set, it pins the sensor there instead of the thermal "
        "model's die temperature, also at run time (qom-set /machine "
        "temperature 70000). The model starts at 45000 (-global "
        "raspi5-thermal.initial=...).");
    object_property_add(obj, "ambient", "int32", NULL, raspi5_get_ambient,
                        raspi5_set_ambient, NULL, NULL);
    object_property_set_description(obj, "ambient",
        "Room temperature for the thermal model, millidegrees Celsius "
        "(default 25000); can be changed at run time");
    object_property_add_bool(obj, "kms-fallback", raspi5_get_kms_fallback,
                             raspi5_set_kms_fallback);
    object_property_set_description(obj, "kms-fallback",
        "With vc4-kms-v3d in the DT, disable the KMS nodes and use a "
        "simple-framebuffer instead of the HVS/HDMI models (default off)");
    object_property_add_bool(obj, "hdmi1", raspi5_get_hdmi1,
                             raspi5_set_hdmi1);
    object_property_set_description(obj, "hdmi1",
        "A monitor on HDMI1 as well as HDMI0 (default off; hot-plug at run "
        "time with qom-set /machine/soc/hdmi1 connected)");
}

static void raspi5_machine_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->desc = "Raspberry Pi 5 Model B (BCM2712)";
    mc->init = raspi5_init;
    mc->block_default_type = IF_SD;
    mc->no_parallel = 1;
    mc->no_floppy = 1;
    mc->no_cdrom = 1;
    mc->min_cpus = 1;
    mc->default_cpus = mc->max_cpus = BCM2712_NCPUS;
    mc->default_ram_size = 1 * GiB;
    mc->default_ram_id = "ram";
    mc->auto_create_sdcard = true;
    /* Linux puts RP1's peripheral BAR at PCIe address 0 */
    mc->pci_allow_0_address = true;

    object_class_property_add_str(oc, "stepping", raspi5_get_stepping,
                                  raspi5_set_stepping);
    object_class_property_set_description(oc, "stepping",
        "BCM2712 stepping: c1 or d0 (default d0)");
    object_class_property_add_str(oc, "boot-mode", raspi5_get_boot_mode,
                                  raspi5_set_boot_mode);
    object_class_property_set_description(oc, "boot-mode",
        "Device the EEPROM boot loader loaded the OS from: sd (default), "
        "usb or nvme (/chosen/bootloader/boot-mode)");
    object_class_property_add(oc, "reset-status", "uint32", NULL,
                              raspi5_get_reset_status,
                              raspi5_set_reset_status, NULL, NULL);
    object_class_property_set_description(oc, "reset-status",
        "PM_RSTS this start finds (vcgencmd get_rsts), for a boot loop that "
        "restarts QEMU on a reboot: 0 (default) power-on, else the "
        "previous run's /machine/soc/powermgt next-reset-status");
    object_class_property_add_str(oc, "hat", raspi5_get_hat, raspi5_set_hat);
    object_class_property_set_description(oc, "hat",
        "HAT on the GPIO header: none (default), pisound (SPI0 CE0 + "
        "I2S1; use with dtoverlay=pisound) or poe-plus (PoE+ HAT: fan and "
        "power supply through the firmware or I2C0 0x51; use with "
        "dtoverlay=rpi-poe-plus)");
    object_class_property_add_str(oc, "hat-eeprom", raspi5_get_hat_eeprom,
                                  raspi5_set_hat_eeprom);
    object_class_property_set_description(oc, "hat-eeprom",
        "Image (eepmake output) of the HAT's ID EEPROM, a 24C32 at 0x50 on "
        "the ID pins' I2C (RP1 I2C0, GPIO0/1)");
    object_class_property_add_str(oc, "midi", raspi5_get_midi,
                                  raspi5_set_midi);
    object_class_property_set_description(oc, "midi",
        "Chardev id for the HAT's MIDI port (raw MIDI bytes)");
    object_class_property_add_str(oc, "bt-audiodev", raspi5_get_bt_audiodev,
                                  raspi5_set_bt_audiodev);
    object_class_property_set_description(oc, "bt-audiodev",
        "Audiodev the virtual Bluetooth speaker (A2DP sink) plays to "
        "(default: the machine's audiodev)");
    object_class_property_add_str(oc, "bt-io-cap", raspi5_get_bt_io_cap,
                                  raspi5_set_bt_io_cap);
    object_class_property_set_description(oc, "bt-io-cap",
        "IO capability of the virtual Bluetooth devices for pairing (none, "
        "display, display-yesno, keyboard, keyboard-display; or "
        "keyboard=CAP,beacon=CAP,speaker=CAP,mouse=CAP)");
    object_class_property_add_str(oc, "bt-bond-file", raspi5_get_bt_bond_file,
                                  raspi5_set_bt_bond_file);
    object_class_property_set_description(oc, "bt-bond-file",
        "File the virtual Bluetooth devices keep their bonds (keys) in, "
        "so that they survive QEMU restarts like the guest's");
    object_class_property_add_str(oc, "bt-wav", raspi5_get_bt_wav,
                                  raspi5_set_bt_wav);
    object_class_property_set_description(oc, "bt-wav",
        "Also write what the virtual Bluetooth speaker receives to this WAV "
        "file (decoded, not paced by an audio clock)");
    object_class_property_add_str(oc, "bt-codecs", raspi5_get_bt_codecs,
                                  raspi5_set_bt_codecs);
    object_class_property_set_description(oc, "bt-codecs",
        "A2DP codecs the virtual Bluetooth speaker offers: comma separated "
        "sbc, aptx, aptx_hd, aptx_ll, faststream, ldac, opus_05, opus_g; "
        "default: all it decodes (all but ldac); all");
    object_class_property_add_str(oc, "bt-mic", raspi5_get_bt_mic,
                                  raspi5_set_bt_mic);
    object_class_property_set_description(oc, "bt-mic",
        "Microphone of the virtual Bluetooth headset: tone[:FREQ[:DBFS]] "
        "(default tone:1000:-12), wav:FILE (looped) or silence");
    object_class_property_add_str(oc, "bt-hfp-wav", raspi5_get_bt_hfp_wav,
                                  raspi5_set_bt_hfp_wav);
    object_class_property_set_description(oc, "bt-hfp-wav",
        "Write what the virtual Bluetooth headset receives as a hands-free "
        "unit (calls: CVSD 8 kHz or mSBC 16 kHz) to this WAV file");
    object_class_property_add_str(oc, "cam0", raspi5_get_cam0,
                                  raspi5_set_cam0);
    object_class_property_set_description(oc, "cam0",
        "Camera on CAM/DISP 0 (I2C6, csi0): none (default), imx219 "
        "(Camera Module 2), imx708[-wide][-noir] (Camera Module 3), imx477 "
        "(HQ Camera), imx296[-mono] (Global Shutter Camera), imx500 (AI "
        "Camera, image only); use with "
        "camera_auto_detect=1 or the sensor's overlay and ,cam0");
    object_class_property_add_str(oc, "cam1", raspi5_get_cam1,
                                  raspi5_set_cam1);
    object_class_property_set_description(oc, "cam1",
        "Camera on CAM/DISP 1 (I2C4, csi1): as cam0; use with "
        "camera_auto_detect=1 or the sensor's overlay");
    object_class_property_add_str(oc, "cam-image", raspi5_get_cam_image,
                                  raspi5_set_cam_image);
    object_class_property_set_description(oc, "cam-image",
        "Binary PPM (P6) image the cameras see instead of the built-in "
        "test scene");
    object_class_property_add_str(oc, "dsi0-panel", raspi5_get_dsi0_panel,
                                  raspi5_set_dsi0_panel);
    object_class_property_set_description(oc, "dsi0-panel",
        "Display on the DISP0 connector: none (default), 7inch (Raspberry "
        "Pi Touch Display; dtoverlay=vc4-kms-dsi-7inch,dsi0), touch2-7inch "
        "or touch2-5inch (Touch Display 2; "
        "dtoverlay=vc4-kms-dsi-ili9881-7inch,dsi0 / -5inch,dsi0), "
        "touch2-10inch (dtoverlay=vc4-kms-dsi-ili79600-10-1inch,dsi0)");
    object_class_property_add_str(oc, "dsi1-panel", raspi5_get_dsi1_panel,
                                  raspi5_set_dsi1_panel);
    object_class_property_set_description(oc, "dsi1-panel",
        "Display on the DISP1 connector: none (default), 7inch (Raspberry "
        "Pi Touch Display; dtoverlay=vc4-kms-dsi-7inch), touch2-7inch or "
        "touch2-5inch (Touch Display 2; dtoverlay=vc4-kms-dsi-ili9881-7inch "
        "/ -5inch) or touch2-10inch "
        "(dtoverlay=vc4-kms-dsi-ili79600-10-1inch)");
    /* audio backend for RP1's I2S blocks and the HAT */
    machine_add_audiodev_property(mc);
}

static const TypeInfo raspi5_machine_type = {
    .name = TYPE_RASPI5B_MACHINE,
    .parent = TYPE_MACHINE,
    .instance_size = sizeof(Raspi5bMachineState),
    .instance_init = raspi5_instance_init,
    .class_init = raspi5_machine_class_init,
};

static void raspi5_machine_register_types(void)
{
    type_register_static(&raspi5_machine_type);
}

type_init(raspi5_machine_register_types)
