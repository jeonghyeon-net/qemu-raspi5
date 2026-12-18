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
#include "hw/core/boards.h"
#include "hw/core/qdev-properties.h"
#include "hw/arm/boot.h"
#include "hw/arm/bcm2712.h"
#include "hw/sd/sd.h"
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
};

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
        fdt_setprop_string(fdt, off, "rpi-serial64", serial);
        fdt_setprop_string(fdt, off, "rpi-country-code", "");
        /* "booted from SD" for the rpi-eeprom tooling */
        fdt_setprop_u32(fdt, off, "rpi-boot-mode", 1);
    }

    /* Report the real stepping so the kernel picks the matching quirks */
    off = fdt_path_offset(fdt, "/");
    if (off >= 0 && s->soc.stepping == 0xc1) {
        /* nothing to do: bcm2712-rpi-5-b.dtb is the C1 tree */
    }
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
    sysbus_realize(SYS_BUS_DEVICE(&s->soc), &error_fatal);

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
    qdev_realize_and_unref(carddev, bus, &error_fatal);

    s->binfo.ram_size = machine->ram_size;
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

static void raspi5_instance_init(Object *obj)
{
    Raspi5bMachineState *s = RASPI5B_MACHINE(obj);

    s->serial = 0x00000000e5a1c0deULL;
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

    object_class_property_add_str(oc, "stepping", raspi5_get_stepping,
                                  raspi5_set_stepping);
    object_class_property_set_description(oc, "stepping",
        "BCM2712 stepping: c1 or d0 (default d0)");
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
