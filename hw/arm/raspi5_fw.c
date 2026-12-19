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
 *   rpi-duid, rpi-sdram-size-gbit, kaslr-seed, rng-seed),
 *   /chosen/bootloader and /chosen/power;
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

    raspi5_fw_add_range(reg, ac, sc, 0, raspi5_fw_first_bank(fi));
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

    /* What Linux must keep off (the firmware shows it as a property) */
    {
        fdt32_t mr[2] = { cpu_to_fdt32(raspi5_fw_first_bank(fi)),
                          cpu_to_fdt32(1 * GiB - raspi5_fw_first_bank(fi)) };

        fdt_setprop(fdt, 0, "memreserve", mr, sizeof(mr));
    }
}

static void raspi5_fw_reserved_memory(void *fdt, const Raspi5FwDtInfo *fi)
{
    int rm = fdt_path_offset(fdt, "/reserved-memory");
    int child, ac, sc, bl;

    if (rm < 0) {
        return;
    }
    /* The bootloader config the EEPROM booted with, as nvmem "blconfig" */
    bl = raspi5_fw_symbol(fdt, "blconfig");
    if (bl >= 0 && fi->bootloader_config) {
        g_autoptr(GByteArray) r = g_byte_array_new();

        raspi5_fw_put_cells(r, 2, fi->vc_base + RASPI5_FW_BLCONFIG_OFFSET);
        raspi5_fw_put_cells(r, 2, strlen(fi->bootloader_config));
        fdt_setprop(fdt, bl, "reg", r->data, r->len);
        raspi5_fw_set_status(fdt, bl, "okay");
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
    /* (32 hex digits and a newline, no NUL, like /etc/machine-id) */
    mid = g_strdup_printf("%.32s\n", g_checksum_get_string(ck));
    fdt_setprop(fdt, chosen, "rpi-machine-id", mid, strlen(mid));
    /* the board's QR code (rpi-manufacture-info) */
    if (fi->duid[0]) {
        fdt_setprop_string(fdt, chosen, "rpi-duid", fi->duid);
    }
    {
        fdt32_t log[2] = {
            cpu_to_fdt32(fi->vc_base + RASPI5_FW_LOG_OFFSET),
            cpu_to_fdt32(RASPI5_FW_LOG_SIZE)
        };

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
    fdt_setprop_u32(fdt, bl, "boot-mode", fi->boot_mode ?: 1);
    fdt_setprop_u32(fdt, bl, "partition", 0);
    fdt_setprop_u32(fdt, bl, "tryboot", 0);
    fdt_setprop_u32(fdt, bl, "arg1", 0);
    fdt_setprop_u32(fdt, bl, "count", 0);
    fdt_setprop_u32(fdt, bl, "build-timestamp", fi->bootloader_timestamp);
    fdt_setprop_u32(fdt, bl, "update-timestamp", fi->bootloader_update_time);
    fdt_setprop_u32(fdt, bl, "capabilities", 0x7f);
    fdt_setprop_u32(fdt, bl, "rsts", 0x1000);
    fdt_setprop_u32(fdt, bl, "suspend-to-ram", 1);
    fdt_setprop_string(fdt, bl, "version", fi->bootloader_version);

    pw = raspi5_fw_subnode(fdt, fdt_path_offset(fdt, "/chosen"), "power");
    fdt_setprop_u32(fdt, pw, "max_current", 5000);
    fdt_setprop_u32(fdt, pw, "power_reset", 0);
    fdt_setprop_u32(fdt, pw, "usb_max_current_enable", 1);
    fdt_setprop_u32(fdt, pw, "usb_over_current_detected", 0);
    fdt_setprop_u32(fdt, pw, "sd_overcurrent", 0);
    {
        /*
         * USB-PD source capabilities of the supply: the official 27 W one
         * (5.1 V 5 A, 9 V 3 A, 12 V 2.25 A, 15 V 1.8 A), as a Pi 5 sees it
         */
        static const uint32_t pdo[7] = {
            0x080191f4, 0x0002d12c, 0x0003c0e1, 0x0004b0b4, 0, 0, 0,
        };
        fdt32_t v[7];

        for (int i = 0; i < 7; i++) {
            v[i] = cpu_to_fdt32(pdo[i]);
        }
        fdt_setprop(fdt, pw, "usbpd_power_data_objects", v, sizeof(v));
    }
}

void raspi5_fw_mac_plus(const uint8_t *mac, unsigned n, uint8_t out[6])
{
    uint32_t nic = (mac[3] << 16 | mac[4] << 8 | mac[5]) + n;

    memcpy(out, mac, 3);
    out[3] = nic >> 16;
    out[4] = nic >> 8;
    out[5] = nic;
}

static void raspi5_fw_addresses(void *fdt, const Raspi5FwDtInfo *fi)
{
    int off = raspi5_fw_symbol(fdt, "ethernet0");
    uint8_t m[6], bd[6];

    if (off >= 0) {
        fdt_setprop(fdt, off, "local-mac-address", fi->mac, 6);
    }
    /* Wi-Fi: MAC + 1 */
    off = raspi5_fw_symbol(fdt, "wifi0");
    if (off >= 0) {
        raspi5_fw_mac_plus(fi->mac, 1, m);
        fdt_setprop(fdt, off, "local-mac-address", m, 6);
    }
    /* Bluetooth: MAC + 2 (the OTP's BT entry), little-endian */
    off = raspi5_fw_symbol(fdt, "bluetooth");
    if (off >= 0) {
        raspi5_fw_mac_plus(fi->mac, 2, m);
        for (int i = 0; i < 6; i++) {
            bd[i] = m[5 - i];
        }
        fdt_setprop(fdt, off, "local-bd-address", bd, 6);
    }
}

/*
 * Clocks, DMA channels and nodes the firmware sets: the PL011s' real
 * reference clock, the DMA channels it keeps for itself, /axi/vc_mem, and
 * the PSCI node as the stock tree has it (QEMU's boot code adds the
 * PSCI 0.1 function IDs)
 */
static void raspi5_fw_platform(void *fdt, const Raspi5FwDtInfo *fi)
{
    int off = raspi5_fw_symbol(fdt, "clk_uart");

    if (off >= 0) {
        fdt_setprop_u32(fdt, off, "clock-frequency", 44236800);
    }
    off = raspi5_fw_symbol(fdt, "dma40");
    if (off >= 0) {
        fdt_setprop_u32(fdt, off, "dma-channel-mask", 0xf80);
        fdt_setprop_u32(fdt, off, "brcm,dma-channel-mask", 0xf80);
    }
    off = fdt_path_offset(fdt, "/axi");
    if (off >= 0) {
        fdt32_t r[3] = { cpu_to_fdt32(fi->vc_base), cpu_to_fdt32(1 * GiB),
                         cpu_to_fdt32(3 * GiB) };

        off = raspi5_fw_subnode(fdt, off, "vc_mem");
        fdt_setprop(fdt, off, "reg", r, sizeof(r));
    }
    off = fdt_path_offset(fdt, "/psci");
    if (off >= 0) {
        static const char compat[] = "arm,psci-1.0\0arm,psci-0.2";

        fdt_setprop(fdt, off, "compatible", compat, sizeof(compat));
        fdt_delprop(fdt, off, "cpu_on");
        fdt_delprop(fdt, off, "cpu_off");
        fdt_delprop(fdt, off, "cpu_suspend");
        fdt_delprop(fdt, off, "migrate");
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
        /*
         * vc4 takes the display over from the boot console's
         * simple-framebuffer, as on a Pi 5 with a monitor
         */
        for (int i = 0; i < ARRAY_SIZE(raspi5_fw_kms_unmodelled); i++) {
            raspi5_fw_disable_compat(fdt, raspi5_fw_kms_unmodelled[i]);
        }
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

bool raspi5_fw_fixup_fdt(void *fdt, const Raspi5FwDtInfo *fi)
{
    int root = 0;
    g_autofree char *model = g_strdup_printf("Raspberry Pi 5 Model B Rev 1.%u",
                                             fi->board_rev & 0xf);
    g_autofree char *serial = g_strdup_printf("%016" PRIx64, fi->serial);

    /* simple-framebuffer uses 2 address and 2 size cells (the root's) */
    raspi5_fw_memory(fdt, fi);
    raspi5_fw_reserved_memory(fdt, fi);
    fdt_setprop_string(fdt, root, "model", model);
    fdt_setprop_string(fdt, root, "serial-number", serial);
    raspi5_fw_chosen(fdt, fi);
    raspi5_fw_addresses(fdt, fi);
    raspi5_fw_platform(fdt, fi);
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
    BCM2712FirmwareState *fw = b->fw;
    uint32_t base = fi->vc_base + RASPI5_FW_LOG_OFFSET;
    g_autoptr(GByteArray) ring = g_byte_array_new();
    uint32_t toc[14] = { 0 }, hdr[5];
    g_autofree char *date = NULL;
    GDateTime *dt = g_date_time_new_from_unix_utc(fw->bootloader_timestamp);
    uint16_t seq = 0;
    uint32_t us = 5421489;              /* the log restarts at ~5.4 s */
    uint32_t rev = fi->board_rev;
    uint32_t vpred = BCM2712_FW_AVS_VPRED;
    MachineState *ms = MACHINE(qdev_get_machine());
    uint32_t dtb_size = ms->fdt ? fdt_totalsize(ms->fdt) : 0, os_ms;
    char hash[41];

#define LOG(step, ...) \
    raspi5_fw_vclog_put(ring, us += (step), seq++, __VA_ARGS__)

    bcm2712_firmware_bootloader_hash(hash);
    date = g_date_time_format(dt, "%Y/%m/%d %H:%M:%S");
    g_date_time_unref(dt);
    /* What the bootloader left in the log, then the firmware's messages */
    LOG(0, "AB: P:N C:1");
    LOG(7, "PCI2 init");
    LOG(9, "PCI2 reset");
    LOG(7, "PCIe scan 00001de4:00000001");
    LOG(9, "RP1_CHIP_INFO 20001927");
    LOG(10, "RPi: BOOTLOADER release VERSION:%.8s DATE: %.10s TIME: %s",
        hash, date, date + 11);
    LOG(11, "MFG_VER: 2");
    LOG(11, "BOOTMODE: 0x06 partition 0 build-ts BUILD_TIMESTAMP=%u serial "
        "%08x boardrev %06x stc %u", fw->bootloader_timestamp,
        (uint32_t)fi->serial, rev, 4391598);
    LOG(13, "EEPROM ID 0xef4015");
    LOG(10, "SFDP v1.5 Param v1.5 Capacity 2048KB");
    LOG(10, "PCIEx1: PWR 0 DET_WAKE 0");
    LOG(9, " state 03");
    LOG(9, "usb_pd_init status 3");
    LOG(8, "USB_PD CONFIG 0 41");
    for (int i = 0; i < 2; i++) {
        LOG(8, "XHCI-STOP");
        LOG(8, "xHC%d ver: 272 HCS: 03000440 140000f1 07ff000a HCC: "
            "0240fe6d", i);
        LOG(11, "USBSTS 1");
        LOG(8, "xHC%d ver: 272 HCS: 03000440 140000f1 07ff000a HCC: "
            "0240fe6d", i);
        LOG(8, "xHC%d ports 3 slots 64 intrs 4", i);
    }
    LOG(9, "SD_OC: 0");
    {
        static const uint32_t pdo[] = {
            0x080191f4, 0x0002d12c, 0x0003c0e1, 0x0004b0b4,
        };

        for (int i = 0; i < ARRAY_SIZE(pdo); i++) {
            LOG(8, "USB-PD: src-cap PDO object%d 0x%08x", i + 1, pdo[i]);
            LOG(7, "Current %u mA", (pdo[i] & 0x3ff) * 10);
            LOG(8, "Voltage %u mV", ((pdo[i] >> 10) & 0x3ff) * 50);
        }
    }
    LOG(11, "[sdcard] autoboot.txt not found");
    LOG(8, "Select partition rsts 0 C(boot_partition) 0 EEPROM config 0 "
        "result 1");
    LOG(21, "[sdcard] pieeprom.upd not found");
    LOG(9, "dt-match: compatible: raspberrypi,5-model-b match: brcm,bcm2712");
    LOG(12, "dt-match: compatible: brcm,bcm2712 match: brcm,bcm2712");
    LOG(43, "*** Restart logging");
    LOG(6804, "board: boardrev %06x otp %06x", rev, rev);
    LOG(13640, "Initial voltage 800000 temp %d",
        bcm2712_firmware_boot_temp(fw, false));
    LOG(200347, "avs_2712: AVS pred %u %u temp %d", vpred, vpred * 100,
        bcm2712_firmware_boot_temp(fw, true));
    LOG(3610, "vpred %u mV +0", vpred / 10);
    LOG(4197, "over-voltage idle: %" PRId64 " avs: %u delta: %" PRId64
        " (0x00000000)", bcm2712_firmware_setting(fw, "over_voltage_idle", 0),
        vpred * 100 - 760000,
        bcm2712_firmware_setting(fw, "over_voltage_delta", 0));
    if (fi->fb_width) {
        LOG(11195, "FB framebuffer_swap 1");
        LOG(14448, "Select resolution HDMI0/2 hotplug 1 max_mode 2");
        LOG(4042, "Select resolution HDMI1/2 hotplug 0 max_mode 2");
        LOG(6894, "FB0 disp 1 max-fb 1 %ux%u stride %u base 0x%08x",
            fi->fb_width, fi->fb_height, fi->fb_width * (fi->fb_bpp / 8),
            fi->fb_base);
    }
    /* config.txt, overlays, command line: as the boot loader reported */
    if (fw->boot_log) {
        g_auto(GStrv) lines = g_strsplit(fw->boot_log, "\n", -1);

        for (int i = 0; lines[i]; i++) {
            if (*lines[i]) {
                LOG(i ? 6000 : 8000, "%s", lines[i]);
            }
        }
    }
    LOG(115059, "RPM 0, max RPM 0");
    LOG(1350831, "Device tree loaded to 0x%08x (size 0x%x)",
        (uint32_t)b->dtb_addr, dtb_size);
    LOG(67744, "Watchdog stopped");
    os_ms = (us + 1423) / 1000;
    LOG(1423, "Starting OS %u ms", os_ms);
    LOG(9043, "00000040: -> 00000480");
    for (int i = 0; i < 4; i++) {
        LOG(4713, "%08x: -> 00100080", 0x30 + 4 * i);
    }
    LOG(112001, "sdram: sdram refresh 2081->4162 (2)");
#undef LOG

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
    if (b->info->bootloader_config) {
        address_space_write(&address_space_memory,
                            b->info->vc_base + RASPI5_FW_BLCONFIG_OFFSET,
                            MEMTXATTRS_UNSPECIFIED,
                            b->info->bootloader_config,
                            strlen(b->info->bootloader_config));
    }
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
