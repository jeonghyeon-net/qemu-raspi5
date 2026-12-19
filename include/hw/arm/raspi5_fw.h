/*
 * Raspberry Pi 5: what the EEPROM bootloader/VideoCore firmware does to
 * the device tree before it starts the OS
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_RASPI5_FW_H
#define HW_ARM_RASPI5_FW_H

#include "qemu/units.h"
#include "hw/misc/bcm2712_firmware.h"
#include "hw/misc/bcm2835_powermgt.h"

typedef struct Raspi5FwDtInfo {
    uint64_t ram_size;
    uint32_t vc_base;           /* VideoCore carve-out: [vc_base, 1 GiB) */
    const char *bootloader_config;  /* EEPROM config, for nvram@0 */
    char bootloader_version[41];    /* EEPROM build hash, 40 hex digits */
    uint64_t serial;
    uint32_t board_rev;
    const uint8_t *mac;         /* Ethernet MAC (6 bytes) */
    uint32_t bootloader_timestamp;
    uint32_t bootloader_update_time;
    char duid[BCM2712_DUID_MAX];  /* /chosen/rpi-duid, from OTP */
    uint32_t boot_mode;         /* /chosen/bootloader/boot-mode: 1 SD... */
    /*
     * The firmware frame buffer (a monitor on HDMI at boot): just below the
     * carve-out, and simple-framebuffer for the boot console
     */
    uint32_t fb_base;
    uint32_t fb_width;
    uint32_t fb_height;
    uint32_t fb_bpp;
    /*
     * With dtoverlay=vc4-kms-v3d applied (vc4 enabled, bcm2708-fb
     * disabled) and no HVS/HDMI model, disable the KMS display nodes so
     * that vc4 does not take over (and switch off) the simple-framebuffer
     * console, as the firmware's fallback for a headless KMS boot.
     */
    bool kms_fallback;
    /* a fan on the fan connector: enable /cooling_fan as the firmware does */
    bool cooling_fan;
} Raspi5FwDtInfo;

/* The VideoCore carve-out: the top 4 MiB of the first GiB */
#define RASPI5_FW_VC_SIZE       (4 * MiB)
/* VideoCore log ("vclog -m"): /chosen/log, where a Pi 5's firmware has it */
#define RASPI5_FW_LOG_OFFSET    0x331000
#define RASPI5_FW_LOG_SIZE      0x80000
/* The EEPROM config the bootloader passes on (nvmem "blconfig") */
#define RASPI5_FW_BLCONFIG_OFFSET 0x11b634

/* @mac + @n over its NIC-specific (lower three) bytes */
void raspi5_fw_mac_plus(const uint8_t *mac, unsigned n, uint8_t out[6]);

/* Patch @fdt as the firmware does; returns true if simplefb was added */
bool raspi5_fw_fixup_fdt(void *fdt, const Raspi5FwDtInfo *info);

/* Memory size the boot code should describe for the first RAM bank */
static inline uint64_t raspi5_fw_first_bank(const Raspi5FwDtInfo *info)
{
    return info->fb_width ? info->fb_base : info->vc_base;
}

/*
 * Keep the per-boot /chosen/bootloader properties (tryboot, pm_rsts,
 * partition, count) of the DTB in guest memory up to date across
 * guest-initiated reboots, and write the VideoCore message log (vclog)
 * and the bootloader config into the carve-out.
 */
void raspi5_fw_register_boot_state(hwaddr dtb_addr,
                                   const Raspi5FwDtInfo *info,
                                   BCM2712FirmwareState *fw,
                                   BCM2835PowerMgtState *pm);

#endif /* HW_ARM_RASPI5_FW_H */
