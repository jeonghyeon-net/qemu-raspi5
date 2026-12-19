/*
 * Raspberry Pi 5 (BCM2712) VideoCore firmware: mailbox property channel
 *
 * Copyright (c) 2026 A7om (clock table, RTC and gencmd design, from
 *                         rpi5_machine bcm2712_property.c)
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_BCM2712_FIRMWARE_H
#define HW_MISC_BCM2712_FIRMWARE_H

#include "hw/core/sysbus.h"
#include "net/net.h"
#include "hw/display/bcm2835_fb.h"
#include "hw/misc/bcm2838_thermal.h"
#include "hw/misc/bcm2835_powermgt.h"
#include "hw/display/bcm2712_hvs.h"
#include "qom/object.h"

#define TYPE_BCM2712_FIRMWARE "bcm2712-firmware"
OBJECT_DECLARE_SIMPLE_TYPE(BCM2712FirmwareState, BCM2712_FIRMWARE)

#define BCM2712_FW_NUM_CLOCKS   17      /* clock ids 0..16 (16 = DISP) */
#define BCM2712_FW_NUM_DOMAINS  24      /* power domains 0..23 */
#define BCM2712_FW_NUM_DEVICES  9       /* legacy power devices */
#define BCM2712_FW_NUM_GPIOS    8       /* firmware ("expander") GPIOs */
#define BCM2712_FW_PMIC_REGS    16      /* PMIC registers pmicwr can set */

/* OTP as the BCM2712 firmware exposes it (GET/SET_USER_OTP blocks) */
#define BCM2712_OTP_ROWS        192     /* block 0: raw OTP */
#define BCM2712_OTP_ROW_SERIAL  31
#define BCM2712_OTP_ROW_SERIAL_HI 35
#define BCM2712_OTP_ROW_REV     32
#define BCM2712_OTP_ROW_BOARDREV_EXT 33
#define BCM2712_OTP_ROW_CUST    77      /* block 1: customer, 8 rows */
#define BCM2712_OTP_ROW_MAC     50      /* eth, wifi, bt MAC: 2 rows each */
#define BCM2712_OTP_ROW_DUID    109     /* factory QR code, C40, 6 rows */
#define BCM2712_OTP_DUID_ROWS   6
#define BCM2712_DUID_MAX        (BCM2712_OTP_DUID_ROWS * 6 + 1)
#define BCM2712_OTP_CUST_ROWS   8
#define BCM2712_OTP_MAC_ROWS    6       /* block 2: eth/wifi/bt MAC */
#define BCM2712_OTP_PRIV_ROWS   16      /* block 3: device private key */

struct BCM2712FirmwareState {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/

    MemoryRegion iomem;
    qemu_irq mbox_irq;
    MemoryRegion *dma_mr;
    AddressSpace dma_as;
    BCM2835FBState *fbdev;
    Bcm2838ThermalState *thermal;
    BCM2712HVSState *hvs;       /* pixel clock for "measure_clock pixel" */
    BCM2835PowerMgtState *powermgt;     /* PM_RSTS for "get_rsts" */
    struct RPiPoEHatState *poe_hat;     /* GET/SET_POE_HAT_VAL */
    QEMUTimer *rtc_timer;

    /* properties */
    uint32_t board_rev;
    char *command_line;
    uint64_t serial;
    uint64_t ram_size;
    uint32_t fw_revision;
    uint32_t bootloader_timestamp;
    uint32_t bootloader_update_time;
    char *bootloader_config;
    char *boot_log;             /* the boot loader's messages, for vclog */
    char *config;
    MACAddr macaddr;
    GPtrArray *settings;        /* "config" as key, value, key, value... */

    /* mailbox */
    uint32_t addr;
    bool pending;

    /* firmware state (survives a guest reboot unless noted) */
    uint32_t clk_rate[BCM2712_FW_NUM_CLOCKS];
    uint32_t clk_on;
    uint32_t domain_on;
    uint32_t device_on;
    uint32_t turbo;
    uint32_t display_num;
    uint32_t reboot_flags;      /* as set by SET_REBOOT_FLAGS, for next boot */
    uint32_t boot_flags;        /* reboot flags of the current boot */
    uint32_t boot_count;
    uint32_t reboot_arg;
    uint32_t gpio_state[BCM2712_FW_NUM_GPIOS];
    uint32_t gpio_config[BCM2712_FW_NUM_GPIOS];

    /* RTC (PMIC) */
    int64_t rtc_offset;         /* seconds: RTC time - rtc_clock */
    uint32_t rtc_alarm;
    bool rtc_alarm_enabled;
    bool rtc_alarm_pending;
    uint32_t rtc_charge_uv;
    uint32_t rtc_battery_uv;    /* "rtc-battery": 0 when none is fitted */

    /* PMIC registers written with "vcgencmd pmicwr" (others read 0) */
    uint32_t pmic_nregs;
    uint16_t pmic_addr[BCM2712_FW_PMIC_REGS];
    uint8_t pmic_val[BCM2712_FW_PMIC_REGS];

    /* AVS monitor code at boot, 0 until read (bcm2712_firmware_boot_temp) */
    uint32_t boot_temp_code;

    /* thermal throttling (bcm2712_firmware_thermal_update) */
    uint32_t arm_cap;           /* Hz the ARM may run at */
    uint32_t throttled;         /* GET_THROTTLED flags */
    uint32_t arm_load_uw;       /* the cores' power at work */

    /* OTP */
    uint32_t otp[BCM2712_OTP_ROWS];
    uint32_t otp_mac[BCM2712_OTP_MAC_ROWS];
    uint32_t otp_priv[BCM2712_OTP_PRIV_ROWS];
};

/*
 * The AVS prediction, 0.1 mV ("vcgencmd get_config vpred"): what the
 * reference board, a Pi 5 rev 1.1 (D0), predicted on two boots out of
 * three (9014 on the other one)
 */
#define BCM2712_FW_AVS_VPRED    8974

/* The EEPROM's bootconf.txt when none was given */
#define BCM2712_FW_DEFAULT_BOOTCONF \
    "[all]\nBOOT_UART=1\nPOWER_OFF_ON_HALT=0\nBOOT_ORDER=0xf461\n"

/* The bootloader build hash, 40 hex digits */
void bcm2712_firmware_bootloader_hash(char buf[41]);

/* The bootloader config ("vcgencmd bootloader_config", nvmem blconfig) */
const char *bcm2712_firmware_bootloader_config(BCM2712FirmwareState *s);

/* The QR code in OTP, as the firmware exports it in /chosen/rpi-duid */
void bcm2712_firmware_duid(BCM2712FirmwareState *s,
                           char buf[BCM2712_DUID_MAX]);

/*
 * The temperature (millidegrees) the firmware took at boot: the first
 * reading, or with @avs the AVS prediction's (get_config avs_temp)
 */
int32_t bcm2712_firmware_boot_temp(BCM2712FirmwareState *s, bool avs);

/* A config.txt integer setting as the firmware read it, or @dflt */
int64_t bcm2712_firmware_setting(BCM2712FirmwareState *s, const char *key,
                                 int64_t dflt);

/*
 * The ARM clock the cores run at (the rate set, capped when the firmware
 * throttles them) and VDD_CORE (microvolts) at it
 */
uint32_t bcm2712_firmware_arm_hz(BCM2712FirmwareState *s);
uint32_t bcm2712_firmware_vcore(BCM2712FirmwareState *s);

/*
 * For the board's thermal model, every 100 ms or so: the firmware rereads
 * the temperature and throttles; @arm_load_uw is what the ARM cores draw
 * above idle (PMIC current)
 */
void bcm2712_firmware_thermal_update(BCM2712FirmwareState *s,
                                     uint32_t arm_load_uw);

/* Tryboot flag of the boot in progress (for /chosen/bootloader/tryboot) */
uint32_t bcm2712_firmware_boot_flags(BCM2712FirmwareState *s);

#endif /* HW_MISC_BCM2712_FIRMWARE_H */
