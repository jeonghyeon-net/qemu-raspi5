/*
 * Raspberry Pi 5: what the EEPROM bootloader/VideoCore firmware does to
 * the device tree before it starts the OS
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * - /memory: the first GiB minus the VideoCore carve-out at its top, then
 *   the rest of the RAM, in as many entries as #size-cells needs (the
 *   6.12-era DTBs have #size-cells = <1>);
 * - reserved-memory "size"/"reg" written with one size cell where the
 *   tree says two (the fixup the kernel calls "firmware out-of-date");
 * - model, serial-number, /chosen properties (rpi-serial64, rpi-machine-id,
 *   rpi-sdram-size-gbit, kaslr-seed, rng-seed), /chosen/bootloader and
 *   /chosen/power;
 * - the Ethernet MAC (local-mac-address) and Bluetooth address of the
 *   board;
 * - with dtoverlay=vc4-kms-v3d, the KMS nodes left to vc4 (the HVS, pixel
 *   valves, HDMI and DDC are modelled) but for the unmodelled V3D and
 *   VEC; or, with Raspi5FwDtInfo.kms_fallback, all KMS nodes disabled and
 *   a simple-framebuffer in /chosen instead;
 * - the HEVC decoder, which is not
 *   modelled, disabled;
 * - the fan (pwm-fan "cooling_fan") enabled when one is connected, which
 *   the firmware does on its own ("enabled automatically by the
 *   firmware", overlays/README).
 */

#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qemu/bswap.h"
#include "qemu/guest-random.h"
#include "qemu/log.h"
#include "hw/core/loader.h"
#include "hw/core/boards.h"
#include "system/address-spaces.h"
#include "system/reset.h"
#include "hw/core/resettable.h"
#include "hw/core/qdev.h"
#include "hw/arm/raspi5_fw.h"
#include <libfdt.h>

static void raspi5_fw_set_status(void *fdt, int off, const char *status)
{
    if (off >= 0) {
        fdt_setprop_string(fdt, off, "status", status);
    }
}

static bool raspi5_fw_node_enabled(void *fdt, int off)
{
    const char *st = fdt_getprop(fdt, off, "status", NULL);

    return off >= 0 && (!st || !strcmp(st, "okay") || !strcmp(st, "ok"));
}

/* First node with @compat, or -1 */
static int raspi5_fw_find(void *fdt, const char *compat)
{
    return fdt_node_offset_by_compatible(fdt, -1, compat);
}

/* Node a label of __symbols__ (or an alias) points at, or -1 */
static int raspi5_fw_symbol(void *fdt, const char *label)
{
    const char *path = NULL;
    int off = fdt_path_offset(fdt, "/__symbols__");

    if (off >= 0) {
        path = fdt_getprop(fdt, off, label, NULL);
    }
    if (!path) {
        path = fdt_get_alias(fdt, label);
    }
    return path ? fdt_path_offset(fdt, path) : -1;
}

static int raspi5_fw_subnode(void *fdt, int parent, const char *name)
{
    int off = fdt_subnode_offset(fdt, parent, name);

    return off >= 0 ? off : fdt_add_subnode(fdt, parent, name);
}

static void raspi5_fw_put_cells(GByteArray *b, int cells, uint64_t v)
{
    if (cells == 2) {
        uint32_t hi = cpu_to_fdt32(v >> 32);

        g_byte_array_append(b, (uint8_t *)&hi, 4);
    }
    {
        uint32_t lo = cpu_to_fdt32((uint32_t)v);

        g_byte_array_append(b, (uint8_t *)&lo, 4);
    }
}

static void raspi5_fw_add_range(GByteArray *b, int ac, int sc,
                                uint64_t base, uint64_t len)
{
    while (len) {
        uint64_t chunk = sc >= 2 ? len : MIN(len, 2 * GiB);

        raspi5_fw_put_cells(b, ac, base);
        raspi5_fw_put_cells(b, sc, chunk);
        base += chunk;
        len -= chunk;
    }
}

static void raspi5_fw_memory(void *fdt, const Raspi5FwDtInfo *fi)
{
    int ac = fdt_address_cells(fdt, 0), sc = fdt_size_cells(fdt, 0);
    g_autoptr(GByteArray) reg = g_byte_array_new();
    int off;

    raspi5_fw_add_range(reg, ac, sc, 0, fi->vc_base);
    if (fi->ram_size > 1 * GiB) {
        raspi5_fw_add_range(reg, ac, sc, 1 * GiB, fi->ram_size - 1 * GiB);
    }
    off = fdt_path_offset(fdt, "/memory@0");
    if (off < 0) {
        off = fdt_node_offset_by_prop_value(fdt, -1, "device_type",
                                            "memory", sizeof("memory"));
    }
    if (off < 0) {
        off = fdt_add_subnode(fdt, 0, "memory@0");
        fdt_setprop_string(fdt, off, "device_type", "memory");
    }
    fdt_setprop(fdt, off, "reg", reg->data, reg->len);
}

static void raspi5_fw_reserved_memory(void *fdt)
{
    int rm = fdt_path_offset(fdt, "/reserved-memory");
    int child, ac, sc;

    if (rm < 0) {
        return;
    }
    ac = fdt_address_cells(fdt, rm);
    sc = fdt_size_cells(fdt, rm);
    if (sc != 2) {
        return;
    }
    fdt_for_each_subnode(child, fdt, rm) {
        const fdt32_t *p;
        int len;

        p = fdt_getprop(fdt, child, "size", &len);
        if (p && len == 4) {
            fdt64_t v = cpu_to_fdt64(fdt32_to_cpu(*p));

            fdt_setprop(fdt, child, "size", &v, sizeof(v));
        }
        p = fdt_getprop(fdt, child, "reg", &len);
        if (p && len == (ac + 1) * 4) {
            g_autoptr(GByteArray) b = g_byte_array_new();

            g_byte_array_append(b, (const uint8_t *)p, ac * 4);
            raspi5_fw_put_cells(b, 2, fdt32_to_cpu(p[ac]));
            fdt_setprop(fdt, child, "reg", b->data, b->len);
        }
    }
}

static void raspi5_fw_chosen(void *fdt, const Raspi5FwDtInfo *fi)
{
    int chosen = raspi5_fw_subnode(fdt, 0, "chosen");
    int bl, pw;
    uint8_t seed[64];
    uint64_t kaslr;
    g_autofree char *serial = g_strdup_printf("%016" PRIx64, fi->serial);
    g_autofree char *mid = NULL;
    g_autoptr(GChecksum) ck = g_checksum_new(G_CHECKSUM_SHA256);

    fdt_setprop_string(fdt, chosen, "rpi-serial64", serial);
    /* 128-bit machine id from a hash of serial number and MAC */
    g_checksum_update(ck, (const guchar *)serial, strlen(serial));
    g_checksum_update(ck, fi->mac, 6);
    mid = g_strndup(g_checksum_get_string(ck), 32);
    fdt_setprop_string(fdt, chosen, "rpi-machine-id", mid);
    {
        fdt32_t log[2] = { cpu_to_fdt32(fi->vc_base),
                           cpu_to_fdt32(RASPI5_FW_LOG_SIZE) };

        fdt_setprop(fdt, chosen, "log", log, sizeof(log));
    }
    fdt_setprop_u32(fdt, chosen, "rpi-sdram-size-gbit",
                    fi->ram_size * 8 / GiB);
    if (!fdt_getprop(fdt, chosen, "os_prefix", NULL)) {
        fdt_setprop_string(fdt, chosen, "os_prefix", "");
    }
    if (!fdt_getprop(fdt, chosen, "overlay_prefix", NULL)) {
        fdt_setprop_string(fdt, chosen, "overlay_prefix", "overlays/");
    }
    /* Randomised again on every reset by qemu_fdt_randomize_seeds() */
    qemu_guest_getrandom_nofail(seed, sizeof(seed));
    fdt_setprop(fdt, chosen, "rng-seed", seed, sizeof(seed));
    qemu_guest_getrandom_nofail(&kaslr, sizeof(kaslr));
    fdt_setprop_u64(fdt, chosen, "kaslr-seed", kaslr);

    bl = raspi5_fw_subnode(fdt, raspi5_fw_subnode(fdt, 0, "chosen"),
                           "bootloader");
    fdt_setprop_u32(fdt, bl, "boot-mode", 1);          /* SD card */
    fdt_setprop_u32(fdt, bl, "partition", 0);
    fdt_setprop_u32(fdt, bl, "pm_rsts", 0x1000);
    fdt_setprop_u32(fdt, bl, "tryboot", 0);
    fdt_setprop_u32(fdt, bl, "arg1", 0);
    fdt_setprop_u32(fdt, bl, "count", 0);
    fdt_setprop_u32(fdt, bl, "build-timestamp", fi->bootloader_timestamp);
    fdt_setprop_u32(fdt, bl, "update-timestamp", fi->bootloader_timestamp);
    fdt_setprop_u32(fdt, bl, "capabilities", 0x7f);
    fdt_setprop_u32(fdt, bl, "signed", 0);
    fdt_setprop_u32(fdt, bl, "rsts", 0x1000);

    pw = raspi5_fw_subnode(fdt, fdt_path_offset(fdt, "/chosen"), "power");
    fdt_setprop_u32(fdt, pw, "max_current", 5000);
    fdt_setprop_u32(fdt, pw, "power_reset", 0);
    fdt_setprop_u32(fdt, pw, "usb_max_current_enable", 1);
    fdt_setprop_u32(fdt, pw, "usb_over_current_detected", 0);
}

static void raspi5_fw_addresses(void *fdt, const Raspi5FwDtInfo *fi)
{
    int off = raspi5_fw_symbol(fdt, "ethernet0");
    uint8_t bd[6];

    if (off >= 0) {
        fdt_setprop(fdt, off, "local-mac-address", fi->mac, 6);
    }
    /* Bluetooth: MAC + 2 (the OTP's BT entry), little-endian */
    off = raspi5_fw_symbol(fdt, "bluetooth");
    if (off >= 0) {
        for (int i = 0; i < 6; i++) {
            bd[i] = fi->mac[5 - i];
        }
        bd[0] += 2;
        fdt_setprop(fdt, off, "local-bd-address", bd, 6);
    }
}

/*
 * The nodes vc4-kms-v3d enables whose hardware is not modelled.  V3D
 * (brcm,2712-v3d, the render-only GPU) is: it stays enabled.
 */
static const char *const raspi5_fw_kms_unmodelled[] = {
    "brcm,bcm2712-vec",
};

/* All the nodes vc4-kms-v3d enables (disabled for kms_fallback) */
static const char *const raspi5_fw_kms_compat[] = {
    "brcm,bcm2712-vc6", "brcm,bcm2712-hvs", "brcm,bcm2712-hdmi0",
    "brcm,bcm2712-hdmi1", "brcm,bcm2712-pixelvalve0",
    "brcm,bcm2712-pixelvalve1", "brcm,bcm2712-mop", "brcm,bcm2712-moplet",
    "brcm,bcm2712-vec",
};
static const char *const raspi5_fw_kms_labels[] = { "ddc0", "ddc1" };

static void raspi5_fw_disable_compat(void *fdt, const char *compat)
{
    for (int node = raspi5_fw_find(fdt, compat); node >= 0;
         node = fdt_node_offset_by_compatible(fdt, node, compat)) {
        raspi5_fw_set_status(fdt, node, "disabled");
    }
}

static bool raspi5_fw_display(void *fdt, const Raspi5FwDtInfo *fi)
{
    int fb = raspi5_fw_find(fdt, "brcm,bcm2708-fb");
    int vc4 = raspi5_fw_find(fdt, "brcm,bcm2712-vc6");
    int chosen, node;
    g_autofree char *name = NULL;

    if (raspi5_fw_node_enabled(fdt, fb) || !fi->fb_width) {
        /* bcm2708_fb drives the display through the mailbox */
        return false;
    }
    if (raspi5_fw_node_enabled(fdt, vc4) && fi->kms_fallback) {
        for (int i = 0; i < ARRAY_SIZE(raspi5_fw_kms_compat); i++) {
            raspi5_fw_disable_compat(fdt, raspi5_fw_kms_compat[i]);
        }
        for (int i = 0; i < ARRAY_SIZE(raspi5_fw_kms_labels); i++) {
            raspi5_fw_set_status(fdt,
                                 raspi5_fw_symbol(fdt,
                                                  raspi5_fw_kms_labels[i]),
                                 "disabled");
        }
    } else if (raspi5_fw_node_enabled(fdt, vc4)) {
        /* vc4 will own the display: no firmware frame buffer */
        for (int i = 0; i < ARRAY_SIZE(raspi5_fw_kms_unmodelled); i++) {
            raspi5_fw_disable_compat(fdt, raspi5_fw_kms_unmodelled[i]);
        }
        return false;
    }

    /*
     * As the firmware does: /chosen becomes a bus with the root's cells
     * and an identity "ranges", so the framebuffer's "reg" translates
     */
    chosen = raspi5_fw_subnode(fdt, 0, "chosen");
    if (!fdt_getprop(fdt, chosen, "#address-cells", NULL)) {
        fdt_setprop_u32(fdt, chosen, "#address-cells", 2);
        fdt_setprop_u32(fdt, chosen, "#size-cells", 2);
    }
    if (!fdt_getprop(fdt, chosen, "ranges", NULL)) {
        fdt_setprop(fdt, chosen, "ranges", NULL, 0);
    }
    chosen = fdt_path_offset(fdt, "/chosen");
    name = g_strdup_printf("framebuffer@%x", fi->fb_base);
    node = fdt_add_subnode(fdt, chosen, name);
    if (node < 0) {
        return false;
    }
    {
        g_autoptr(GByteArray) r = g_byte_array_new();

        raspi5_fw_put_cells(r, fdt_address_cells(fdt, chosen), fi->fb_base);
        raspi5_fw_put_cells(r, fdt_size_cells(fdt, chosen),
                            (uint64_t)fi->fb_width * fi->fb_height *
                            (fi->fb_bpp / 8));
        fdt_setprop_string(fdt, node, "compatible", "simple-framebuffer");
        fdt_setprop(fdt, node, "reg", r->data, r->len);
    }
    fdt_setprop_u32(fdt, node, "width", fi->fb_width);
    fdt_setprop_u32(fdt, node, "height", fi->fb_height);
    fdt_setprop_u32(fdt, node, "stride", fi->fb_width * (fi->fb_bpp / 8));
    fdt_setprop_string(fdt, node, "format",
                       fi->fb_bpp == 16 ? "r5g6b5" : "x8b8g8r8");
    fdt_setprop_string(fdt, node, "status", "okay");
    return true;
}

/*
 * Devices of the board that QEMU does not model and whose drivers would
 * fail noisily: the HEVC decoder (probe checks its version register).
 */
static const char *const raspi5_fw_absent_compat[] = {
    "raspberrypi,hevc-dec",
};

static void raspi5_fw_absent(void *fdt)
{
    for (int i = 0; i < ARRAY_SIZE(raspi5_fw_absent_compat); i++) {
        int node = raspi5_fw_find(fdt, raspi5_fw_absent_compat[i]);

        for (; node >= 0;
             node = fdt_node_offset_by_compatible(fdt, node,
                                            raspi5_fw_absent_compat[i])) {
            raspi5_fw_set_status(fdt, node, "disabled");
        }
    }
}

bool raspi5_fw_fixup_fdt(void *fdt, const Raspi5FwDtInfo *fi)
{
    int root = 0;
    g_autofree char *model = g_strdup_printf("Raspberry Pi 5 Model B Rev 1.%u",
                                             fi->board_rev & 0xf);
    g_autofree char *serial = g_strdup_printf("%016" PRIx64, fi->serial);

    /* simple-framebuffer uses 2 address and 2 size cells (the root's) */
    raspi5_fw_memory(fdt, fi);
    raspi5_fw_reserved_memory(fdt);
    fdt_setprop_string(fdt, root, "model", model);
    fdt_setprop_string(fdt, root, "serial-number", serial);
    raspi5_fw_chosen(fdt, fi);
    raspi5_fw_addresses(fdt, fi);
    raspi5_fw_absent(fdt);
    if (fi->cooling_fan) {
        int fan = raspi5_fw_symbol(fdt, "fan");

        /* as dtparam=cooling_fan: the fan and its PWM (rp1_pwm1) */
        if (fan >= 0 && fdt_node_check_compatible(fdt, fan, "pwm-fan") == 0) {
            raspi5_fw_set_status(fdt, fan, "okay");
            raspi5_fw_set_status(fdt, raspi5_fw_symbol(fdt, "rp1_pwm1"),
                                 "okay");
        }
    }
    return raspi5_fw_display(fdt, fi);
}

/* ---------------------------------------------------------------------- */

/*
 * The per-boot /chosen/bootloader properties.  Patched in the reset exit
 * phase, i.e. after every device has reset (the firmware has moved its
 * tryboot request into the boot flags, PM_RSTS holds the partition) and
 * after the ROM images, the DTB among them, are back in guest memory.
 */
#define TYPE_RASPI5_FW_BOOT_STATE "raspi5-fw-boot-state"
OBJECT_DECLARE_SIMPLE_TYPE(Raspi5FwBootState, RASPI5_FW_BOOT_STATE)

struct Raspi5FwBootState {
    Object parent;
    ResettableState reset_state;
    hwaddr dtb_addr;
    const Raspi5FwDtInfo *info;
    BCM2712FirmwareState *fw;
    BCM2835PowerMgtState *pm;
};

OBJECT_DEFINE_SIMPLE_TYPE_WITH_INTERFACES(Raspi5FwBootState,
                                          raspi5_fw_boot_state,
                                          RASPI5_FW_BOOT_STATE, OBJECT,
                                          { TYPE_RESETTABLE_INTERFACE }, { })

static void raspi5_fw_patch_u32(void *fdt, int node, const char *name,
                                uint32_t v)
{
    if (node >= 0) {
        fdt_setprop_inplace_u32(fdt, node, name, v);
    }
}

static ResettableState *raspi5_fw_boot_state_get_state(Object *obj)
{
    return &RASPI5_FW_BOOT_STATE(obj)->reset_state;
}

/*
 * The VideoCore log as vclog(1) reads it: a table of contents (starting
 * with "GOLV"), then for each log a header {id, start, end, write, read}
 * over a ring of messages {u32 time_ms, u16 seq, u16 size, u32 level,
 * text}.
 */
#define VCLOG_LOG_ID        0x564c4f47
#define VCLOG_MSG_ID        0x5353454d
#define VCLOG_ASSERT_ID     0x54525341
#define VCLOG_MSG_HDR       0x100
#define VCLOG_ASSERT_HDR    0x140
#define VCLOG_ASSERT_RING   0x200
#define VCLOG_MSG_RING      0x400

static void raspi5_fw_vclog_put(GByteArray *ring, uint32_t ms, uint16_t seq,
                                const char *fmt, ...) G_GNUC_PRINTF(4, 5);

static void raspi5_fw_vclog_put(GByteArray *ring, uint32_t ms, uint16_t seq,
                                const char *fmt, ...)
{
    g_autofree char *text = NULL;
    uint32_t hdr[3];
    va_list ap;

    va_start(ap, fmt);
    text = g_strdup_vprintf(fmt, ap);
    va_end(ap);
    hdr[0] = cpu_to_le32(ms);
    hdr[1] = cpu_to_le32(seq | ((12 + strlen(text)) << 16));
    hdr[2] = 0;
    g_byte_array_append(ring, (uint8_t *)hdr, sizeof(hdr));
    g_byte_array_append(ring, (uint8_t *)text, strlen(text));
}

static void raspi5_fw_vclog(Raspi5FwBootState *b)
{
    const Raspi5FwDtInfo *fi = b->info;
    uint32_t base = fi->vc_base;
    g_autoptr(GByteArray) ring = g_byte_array_new();
    uint32_t toc[14] = { 0 }, hdr[5];
    uint32_t fw = b->fw->fw_revision;
    g_autofree char *date = NULL;
    GDateTime *dt = g_date_time_new_from_unix_utc(fw);
    uint16_t seq = 0;
    uint32_t ms = 1200;

    date = g_date_time_format(dt, "%Y/%m/%d %H:%M:%S");
    g_date_time_unref(dt);
    raspi5_fw_vclog_put(ring, ms, seq++,
                        "RPi: BOOTSYS release VERSION:%08x DATE: %.10s TIME: "
                        "%s (QEMU raspi5b)", fw, date, date + 11);
    raspi5_fw_vclog_put(ring, ms, seq++, "BOOTMODE: 0x06 partition 0 "
                        "build-ts BUILD_TIMESTAMP=%u serial %016" PRIx64
                        " boardrev %x stc %u", fi->bootloader_timestamp,
                        fi->serial, fi->board_rev, 1200000);
    raspi5_fw_vclog_put(ring, ms += 4, seq++, "AON_RESET: %08x PM_RSTS %08x",
                        3, b->pm->rsts);
    raspi5_fw_vclog_put(ring, ms += 2, seq++, "SDRAM %u MB, ARM %u MB, "
                        "GPU %u MB", (unsigned)(fi->ram_size >> 20),
                        fi->vc_base >> 20, (1024 - (fi->vc_base >> 20)));
    raspi5_fw_vclog_put(ring, ms += 31, seq++, "Read config.txt bytes 1230 "
                        "hnd 0x0");
    raspi5_fw_vclog_put(ring, ms += 5, seq++, "tryboot %u boot count %u",
                        bcm2712_firmware_boot_flags(b->fw) & 1,
                        b->fw->boot_count);
    raspi5_fw_vclog_put(ring, ms += 52, seq++, "Loaded 'kernel_2712.img' "
                        "(supplied to QEMU with -kernel)");
    raspi5_fw_vclog_put(ring, ms += 8, seq++, "Loaded device tree (supplied "
                        "to QEMU with -dtb)");
    if (fi->fb_width) {
        raspi5_fw_vclog_put(ring, ms += 3, seq++, "Framebuffer %ux%u %ubpp "
                            "at 0x%08x", fi->fb_width, fi->fb_height,
                            fi->fb_bpp, fi->fb_base);
    }
    raspi5_fw_vclog_put(ring, ms += 1, seq++, "Starting OS at 0x0");

    toc[0] = cpu_to_le32(VCLOG_LOG_ID);
    toc[9] = cpu_to_le32(base + VCLOG_ASSERT_HDR);
    toc[11] = cpu_to_le32(base + VCLOG_MSG_HDR);
    address_space_write(&address_space_memory, base, MEMTXATTRS_UNSPECIFIED,
                        toc, sizeof(toc));
    hdr[0] = cpu_to_le32(VCLOG_MSG_ID);
    hdr[1] = cpu_to_le32(base + VCLOG_MSG_RING);
    hdr[2] = cpu_to_le32(base + RASPI5_FW_LOG_SIZE);
    hdr[3] = cpu_to_le32(base + VCLOG_MSG_RING + ring->len);
    hdr[4] = cpu_to_le32(base + VCLOG_MSG_RING);
    address_space_write(&address_space_memory, base + VCLOG_MSG_HDR,
                        MEMTXATTRS_UNSPECIFIED, hdr, sizeof(hdr));
    address_space_write(&address_space_memory, base + VCLOG_MSG_RING,
                        MEMTXATTRS_UNSPECIFIED, ring->data, ring->len);
    hdr[0] = cpu_to_le32(VCLOG_ASSERT_ID);
    hdr[1] = cpu_to_le32(base + VCLOG_ASSERT_RING);
    hdr[2] = cpu_to_le32(base + VCLOG_MSG_RING);
    hdr[3] = hdr[4] = hdr[1];
    address_space_write(&address_space_memory, base + VCLOG_ASSERT_HDR,
                        MEMTXATTRS_UNSPECIFIED, hdr, sizeof(hdr));
}

static void raspi5_fw_boot_state_exit(Object *obj, ResetType type)
{
    Raspi5FwBootState *b = RASPI5_FW_BOOT_STATE(obj);
    MachineState *ms = MACHINE(qdev_get_machine());
    void *fdt;
    size_t size;
    int bl;
    uint32_t rsts = b->pm->rsts, part = 0;

    if (type == RESET_TYPE_SNAPSHOT_LOAD) {
        return;
    }
    raspi5_fw_vclog(b);
    if (!ms->fdt) {
        return;
    }
    size = fdt_totalsize(ms->fdt);
    /* Patch the ROM copy, so it stays the same across resets */
    fdt = rom_ptr_for_as(&address_space_memory, b->dtb_addr, size);
    if (!fdt || fdt_check_header(fdt)) {
        return;
    }
    bl = fdt_path_offset(fdt, "/chosen/bootloader");
    /* The partition number is spread over the even bits of PM_RSTS */
    for (int i = 0; i < 6; i++) {
        part |= ((rsts >> (2 * i)) & 1) << i;
    }
    raspi5_fw_patch_u32(fdt, bl, "pm_rsts", rsts);
    raspi5_fw_patch_u32(fdt, bl, "rsts", rsts);
    raspi5_fw_patch_u32(fdt, bl, "partition", part == 63 ? 0 : part);
    raspi5_fw_patch_u32(fdt, bl, "tryboot",
                        bcm2712_firmware_boot_flags(b->fw) & 1);
    raspi5_fw_patch_u32(fdt, bl, "count", b->fw->boot_count);
    raspi5_fw_patch_u32(fdt, bl, "arg1", b->fw->reboot_arg);
    address_space_write_rom(&address_space_memory, b->dtb_addr,
                            MEMTXATTRS_UNSPECIFIED, fdt, size);
}

static void raspi5_fw_boot_state_init(Object *obj)
{
}

static void raspi5_fw_boot_state_finalize(Object *obj)
{
}

static void raspi5_fw_boot_state_class_init(ObjectClass *oc, const void *data)
{
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    rc->get_state = raspi5_fw_boot_state_get_state;
    rc->phases.exit = raspi5_fw_boot_state_exit;
}

void raspi5_fw_register_boot_state(hwaddr dtb_addr,
                                   const Raspi5FwDtInfo *info,
                                   BCM2712FirmwareState *fw,
                                   BCM2835PowerMgtState *pm)
{
    Raspi5FwBootState *b = RASPI5_FW_BOOT_STATE(
        object_new(TYPE_RASPI5_FW_BOOT_STATE));

    b->dtb_addr = dtb_addr;
    b->info = info;
    b->fw = fw;
    b->pm = pm;
    qemu_register_resettable(OBJECT(b));
}
