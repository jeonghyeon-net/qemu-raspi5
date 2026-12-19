/*
 * Raspberry Pi 5 (BCM2712) VideoCore firmware: mailbox property channel
 *
 * Copyright (c) 2012 Gregory Estrade (bcm2835_property.c framebuffer tags)
 * Copyright (c) 2026 A7om (clock table, RTC and gencmd design, from
 *                         rpi5_machine bcm2712_property.c)
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The Pi 5 has no start.elf: the VideoCore firmware is loaded from the SPI
 * EEPROM and keeps running after the ARM boots, answering the mailbox
 * property interface ("tags", channel 8) as the older Pis' firmware does,
 * with the BCM2712's own clocks, OTP layout, RTC (in the PMIC) and
 * vcgencmd command set.  This device replaces bcm2835-property for the
 * raspi5b machine.  It is a drop-in for bcm2835-property: same MMIO
 * interface towards bcm2835-mbox, same "fb"/"dma-mr" links and
 * "board-rev"/"command-line" properties.
 *
 * Semantics follow the real firmware:
 *  - a tag the firmware does not know is skipped and its response bit is
 *    left clear; the buffer still completes with 0x80000000;
 *  - a response longer than the tag's value buffer is truncated but the
 *    full length is reported;
 *  - request buffers may be given as ARM physical addresses (Linux: the
 *    "soc" bus has no dma-ranges, bus == phys) or with the legacy
 *    0xC0000000 "uncached alias" bits (Circle, U-Boot), see
 *    bcm2712_fw_bus_to_phys().
 *
 * Values marked "recorded" were captured on Pi 5-family hardware with
 * vcmailbox; the others follow the Raspberry Pi documentation.
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/cutils.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "qapi/qapi-events-misc.h"
#include "hw/misc/bcm2712_firmware.h"
#include "hw/misc/bcm2835_mbox_defs.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "system/dma.h"
#include "system/rtc.h"
#include "system/system.h"
#include "system/runstate.h"
#include "trace.h"

/* Tags, include/soc/bcm2835/raspberrypi-firmware.h and vcio.c */
enum {
    TAG_END                         = 0x00000000,
    TAG_GET_FIRMWARE_REVISION       = 0x00000001,
    TAG_GET_FIRMWARE_VARIANT        = 0x00000002,
    TAG_GET_FIRMWARE_HASH           = 0x00000003,
    TAG_SET_CURSOR_INFO             = 0x00008010,
    TAG_SET_CURSOR_STATE            = 0x00008011,
    TAG_GET_BOARD_MODEL             = 0x00010001,
    TAG_GET_BOARD_REVISION          = 0x00010002,
    TAG_GET_BOARD_MAC_ADDRESS       = 0x00010003,
    TAG_GET_BOARD_SERIAL            = 0x00010004,
    TAG_GET_ARM_MEMORY              = 0x00010005,
    TAG_GET_VC_MEMORY               = 0x00010006,
    TAG_GET_CLOCKS                  = 0x00010007,
    TAG_GET_POWER_STATE             = 0x00020001,
    TAG_GET_TIMING                  = 0x00020002,
    TAG_SET_POWER_STATE             = 0x00028001,
    TAG_GET_CLOCK_STATE             = 0x00030001,
    TAG_GET_CLOCK_RATE              = 0x00030002,
    TAG_GET_VOLTAGE                 = 0x00030003,
    TAG_GET_MAX_CLOCK_RATE          = 0x00030004,
    TAG_GET_MAX_VOLTAGE             = 0x00030005,
    TAG_GET_TEMPERATURE             = 0x00030006,
    TAG_GET_MIN_CLOCK_RATE          = 0x00030007,
    TAG_GET_MIN_VOLTAGE             = 0x00030008,
    TAG_GET_TURBO                   = 0x00030009,
    TAG_GET_MAX_TEMPERATURE         = 0x0003000a,
    TAG_GET_STC                     = 0x0003000b,
    TAG_GET_EDID_BLOCK              = 0x00030020,
    TAG_GET_CUSTOMER_OTP            = 0x00030021,
    TAG_GET_EDID_BLOCK_DISPLAY      = 0x00030023,
    TAG_GET_USER_OTP                = 0x00030024,
    TAG_GET_DOMAIN_STATE            = 0x00030030,
    TAG_GET_GPIO_STATE              = 0x00030041,
    TAG_GET_GPIO_CONFIG             = 0x00030043,
    TAG_GET_THROTTLED               = 0x00030046,
    TAG_GET_CLOCK_MEASURED          = 0x00030047,
    TAG_NOTIFY_REBOOT               = 0x00030048,
    TAG_NOTIFY_XHCI_RESET           = 0x00030058,
    TAG_GET_REBOOT_FLAGS            = 0x00030064,
    TAG_NOTIFY_DISPLAY_DONE         = 0x00030066,
    TAG_GET_GENCMD_RESULT           = 0x00030080,
    TAG_GET_PRIVATE_KEY             = 0x00030081,
    TAG_GET_RTC_REG                 = 0x00030087,
    TAG_GET_REBOOT_ARG              = 0x0003008c,
    TAG_GET_BOOT_COUNT              = 0x0003008d,
    TAG_GET_EEPROM_UPDATE_STATUS    = 0x00030097,
    TAG_SET_CLOCK_STATE             = 0x00038001,
    TAG_SET_CLOCK_RATE              = 0x00038002,
    TAG_SET_VOLTAGE                 = 0x00038003,
    TAG_SET_TURBO                   = 0x00038009,
    TAG_SET_CUSTOMER_OTP            = 0x00038021,
    TAG_SET_USER_OTP                = 0x00038024,
    TAG_SET_DOMAIN_STATE            = 0x00038030,
    TAG_SET_GPIO_STATE              = 0x00038041,
    TAG_SET_SDHOST_CLOCK            = 0x00038042,
    TAG_SET_GPIO_CONFIG             = 0x00038043,
    TAG_SET_REBOOT_FLAGS            = 0x00038064,
    TAG_SET_PRIVATE_KEY             = 0x00038081,
    TAG_SET_RTC_REG                 = 0x00038087,
    TAG_SET_REBOOT_ARG              = 0x0003808c,
    TAG_SET_BOOT_COUNT              = 0x0003808d,

    TAG_FB_ALLOCATE                 = 0x00040001,
    TAG_FB_BLANK                    = 0x00040002,
    TAG_FB_GET_PHYSICAL_WH          = 0x00040003,
    TAG_FB_GET_VIRTUAL_WH           = 0x00040004,
    TAG_FB_GET_DEPTH                = 0x00040005,
    TAG_FB_GET_PIXEL_ORDER          = 0x00040006,
    TAG_FB_GET_ALPHA_MODE           = 0x00040007,
    TAG_FB_GET_PITCH                = 0x00040008,
    TAG_FB_GET_VIRTUAL_OFFSET       = 0x00040009,
    TAG_FB_GET_OVERSCAN             = 0x0004000a,
    TAG_FB_GET_PALETTE              = 0x0004000b,
    TAG_FB_GET_LAYER                = 0x0004000c,
    TAG_FB_GET_TRANSFORM            = 0x0004000d,
    TAG_FB_GET_VSYNC                = 0x0004000e,
    TAG_FB_GET_TOUCHBUF             = 0x0004000f,
    TAG_FB_GET_GPIOVIRTBUF          = 0x00040010,
    TAG_FB_GET_NUM_DISPLAYS         = 0x00040013,
    TAG_FB_GET_DISPLAY_SETTINGS     = 0x00040014,
    TAG_FB_GET_DISPLAY_ID           = 0x00040016,
    TAG_FB_TEST_PHYSICAL_WH         = 0x00044003,
    TAG_FB_TEST_VIRTUAL_WH          = 0x00044004,
    TAG_FB_TEST_DEPTH               = 0x00044005,
    TAG_FB_TEST_PIXEL_ORDER         = 0x00044006,
    TAG_FB_TEST_ALPHA_MODE          = 0x00044007,
    TAG_FB_TEST_VIRTUAL_OFFSET      = 0x00044009,
    TAG_FB_TEST_OVERSCAN            = 0x0004400a,
    TAG_FB_TEST_PALETTE             = 0x0004400b,
    TAG_FB_TEST_LAYER               = 0x0004400c,
    TAG_FB_TEST_TRANSFORM           = 0x0004400d,
    TAG_FB_TEST_VSYNC               = 0x0004400e,
    TAG_FB_RELEASE                  = 0x00048001,
    TAG_FB_SET_PHYSICAL_WH          = 0x00048003,
    TAG_FB_SET_VIRTUAL_WH           = 0x00048004,
    TAG_FB_SET_DEPTH                = 0x00048005,
    TAG_FB_SET_PIXEL_ORDER          = 0x00048006,
    TAG_FB_SET_ALPHA_MODE           = 0x00048007,
    TAG_FB_SET_PITCH                = 0x00048008,
    TAG_FB_SET_VIRTUAL_OFFSET       = 0x00048009,
    TAG_FB_SET_OVERSCAN             = 0x0004800a,
    TAG_FB_SET_PALETTE              = 0x0004800b,
    TAG_FB_SET_LAYER                = 0x0004800c,
    TAG_FB_SET_TRANSFORM            = 0x0004800d,
    TAG_FB_SET_VSYNC                = 0x0004800e,
    TAG_FB_SET_BACKLIGHT            = 0x0004800f,
    TAG_FB_SET_DISPLAY_NUM          = 0x00048013,
    TAG_FB_SET_TOUCHBUF             = 0x0004801f,
    TAG_FB_SET_GPIOVIRTBUF          = 0x00048020,

    TAG_GET_COMMAND_LINE            = 0x00050001,
    TAG_GET_DMA_CHANNELS            = 0x00060001,
};

/* Clock ids */
enum {
    CLK_EMMC = 1, CLK_UART, CLK_ARM, CLK_CORE, CLK_V3D, CLK_H264, CLK_ISP,
    CLK_SDRAM, CLK_PIXEL, CLK_PWM, CLK_HEVC, CLK_EMMC2, CLK_M2MC,
    CLK_PIXEL_BVB, CLK_VEC, CLK_DISP,
};

#define MHZ(x)                  ((x) * 1000000u)

/*
 * The clocks GET_CLOCKS lists, with the state and rate the firmware boots
 * them in and their limits.  States, the display clocks and EMMC are as
 * recorded on a Pi 5-family board (vcmailbox); ARM/CORE/V3D/ISP/HEVC
 * limits are the documented config.txt defaults of the Pi 5 (arm_freq
 * 2400/1500, core_freq 910/500, v3d_freq 960/500, isp/hevc 910/500).
 * UART is the 9.216 MHz the DT's clk-uart fixed clock describes.
 */
static const struct {
    const char *name;           /* vcgencmd measure_clock name */
    bool on;
    uint32_t rate, max, min;
} bcm2712_fw_clocks[BCM2712_FW_NUM_CLOCKS] = {
    [CLK_EMMC]      = { "emmc",     true,  MHZ(200), MHZ(200), MHZ(200) },
    [CLK_UART]      = { "uart",     true,  9216000,  9216000,  9216000 },
    [CLK_ARM]       = { "arm",      true,  MHZ(2400), MHZ(2400), MHZ(1500) },
    [CLK_CORE]      = { "core",     true,  MHZ(910), MHZ(910), MHZ(500) },
    [CLK_V3D]       = { "v3d",      true,  MHZ(960), MHZ(960), MHZ(500) },
    [CLK_H264]      = { "h264",     false, 0,        MHZ(500), MHZ(500) },
    [CLK_ISP]       = { "isp",      true,  MHZ(910), MHZ(910), MHZ(500) },
    [CLK_SDRAM]     = { "sdram",    true,  MHZ(400), MHZ(400), MHZ(400) },
    [CLK_PIXEL]     = { "pixel",    true,  0,        MHZ(2400), 0 },
    [CLK_PWM]       = { "pwm",      false, 0,        MHZ(500), 0 },
    [CLK_HEVC]      = { "hevc",     true,  MHZ(910), MHZ(910), MHZ(500) },
    [CLK_EMMC2]     = { "emmc2",    false, 0,        MHZ(500), 0 },
    [CLK_M2MC]      = { "m2mc",     true,  MHZ(120), MHZ(648), MHZ(120) },
    [CLK_PIXEL_BVB] = { "pixel_bvb", true, MHZ(324), MHZ(324), MHZ(324) },
    [CLK_VEC]       = { "vec",      true,  0,        MHZ(108), 0 },
    [CLK_DISP]      = { "disp",     true,  MHZ(648), MHZ(648), MHZ(648) },
};

/* Clock/power state words */
#define STATE_ON                BIT(0)
#define STATE_NO_DEVICE         BIT(1)

/* Power domains (raspberrypi-power binding numbering) */
#define DOMAIN_ARM              23

/* Voltages, GET_VOLTAGE ids (microvolts): core as recorded */
static const uint32_t bcm2712_fw_volts[] = {
    [0] = 0,
    [1] = 873200,       /* core */
    [2] = 600000,       /* sdram_c */
    [3] = 1100000,      /* sdram_p */
    [4] = 600000,       /* sdram_i */
};

#define TEMP_LIMIT              85000   /* config.txt temp_limit default */

/* Firmware identity: variant 4 ("start_cd" in Linux's table) as recorded */
#define FW_VARIANT              4
/* SHA-1 style build hash reported by GET_FIRMWARE_HASH and "version" */
static const uint32_t bcm2712_fw_hash[5] = {
    0x3c6f1be5, 0x9e0a7c41, 0x58d2b9f0, 0x1a4e66c3, 0x0d7b2e95,
};

/* rtc-rpi register numbers */
enum {
    RTC_TIME,
    RTC_ALARM,
    RTC_ALARM_PENDING,
    RTC_ALARM_ENABLE,
    RTC_BBAT_CHG_VOLTS,
    RTC_BBAT_CHG_VOLTS_MIN,
    RTC_BBAT_CHG_VOLTS_MAX,
    RTC_BBAT_VOLTS,
};
#define RTC_CHARGE_MIN_UV       1300000
#define RTC_CHARGE_MAX_UV       4400000

#define GENCMD_MAX              4096

/* ---------------------------------------------------------------------- */

typedef struct TagCtx {
    BCM2712FirmwareState *s;
    hwaddr value;               /* address of the value buffer */
    uint32_t bufsize;
} TagCtx;

static uint32_t get32(TagCtx *t, uint32_t off)
{
    if (off + 4 > t->bufsize) {
        return 0;
    }
    return ldl_le_phys(&t->s->dma_as, t->value + off);
}

static void put32(TagCtx *t, uint32_t off, uint32_t v)
{
    if (off + 4 <= t->bufsize) {
        stl_le_phys(&t->s->dma_as, t->value + off, v);
    }
}

static void put_bytes(TagCtx *t, uint32_t off, const void *buf, uint32_t len)
{
    if (off >= t->bufsize) {
        return;
    }
    len = MIN(len, t->bufsize - off);
    dma_memory_write(&t->s->dma_as, t->value + off, buf, len,
                     MEMTXATTRS_UNSPECIFIED);
}

/*
 * The ARM hands the VPU bus addresses.  Linux on the Pi 5 uses physical
 * addresses (bus == phys); Circle and U-Boot set the legacy 0xC0000000
 * alias bits on an address in the first GiB.  Both are accepted: on a
 * board with more than 3 GiB, where 0xC0000000+ is also real RAM, the
 * header of a property buffer (size, request code 0) decides.
 */
static hwaddr bcm2712_fw_bus_to_phys(BCM2712FirmwareState *s, uint32_t a)
{
    if (a >= 0xc0000000u) {
        if (s->ram_size > 3 * GiB) {
            uint32_t size = ldl_le_phys(&s->dma_as, a);
            uint32_t code = ldl_le_phys(&s->dma_as, (hwaddr)a + 4);

            if (code == 0 && size >= 12 && size < 1 * MiB) {
                return a;
            }
        }
        return a & 0x3fffffffu;
    }
    return a;
}

static int bcm2712_fw_clock(uint32_t id)
{
    return (id > 0 && id < BCM2712_FW_NUM_CLOCKS &&
            bcm2712_fw_clocks[id].name) ? id : -1;
}

static uint32_t bcm2712_fw_clock_measured(BCM2712FirmwareState *s, int clk)
{
    if (clk < 0 || !(s->clk_on & BIT(clk))) {
        return 0;
    }
    return s->clk_rate[clk];
}

static int32_t bcm2712_fw_temperature(BCM2712FirmwareState *s)
{
    return s->thermal ? bcm2838_thermal_get_temperature(s->thermal) : 45000;
}

/* ---------------------------------------------------------------------- */
/* RTC */

static uint32_t bcm2712_fw_rtc_now(BCM2712FirmwareState *s)
{
    return s->rtc_offset + qemu_clock_get_ns(rtc_clock) /
                           NANOSECONDS_PER_SECOND;
}

static void bcm2712_fw_rtc_alarm(void *opaque)
{
    BCM2712FirmwareState *s = opaque;

    s->rtc_alarm_pending = true;
    trace_bcm2712_fw_rtc_alarm(s->rtc_alarm);
}

static void bcm2712_fw_rtc_schedule(BCM2712FirmwareState *s)
{
    int64_t now = qemu_clock_get_ns(rtc_clock) / NANOSECONDS_PER_SECOND;
    uint32_t ticks = s->rtc_alarm - (uint32_t)(s->rtc_offset + now);

    if (!s->rtc_alarm_enabled) {
        timer_del(s->rtc_timer);
    } else if (ticks == 0) {
        timer_del(s->rtc_timer);
        bcm2712_fw_rtc_alarm(s);
    } else {
        timer_mod(s->rtc_timer, (now + ticks) * NANOSECONDS_PER_SECOND);
    }
}

static bool bcm2712_fw_rtc(BCM2712FirmwareState *s, uint32_t reg, bool write,
                           uint32_t value, uint32_t *out)
{
    if (write) {
        trace_bcm2712_fw_rtc(reg, value);
    }
    switch (reg) {
    case RTC_TIME:
        if (write) {
            g_autofree char *path = object_get_canonical_path(OBJECT(s));
            time_t t = value;
            struct tm tm;

            s->rtc_offset += (int64_t)value - bcm2712_fw_rtc_now(s);
            gmtime_r(&t, &tm);
            qapi_event_send_rtc_change(qemu_timedate_diff(&tm), path);
            bcm2712_fw_rtc_schedule(s);
        }
        *out = bcm2712_fw_rtc_now(s);
        return true;
    case RTC_ALARM:
        if (write) {
            s->rtc_alarm = value;
            bcm2712_fw_rtc_schedule(s);
        }
        *out = s->rtc_alarm;
        return true;
    case RTC_ALARM_PENDING:
        if (write && (value & 1)) {
            s->rtc_alarm_pending = false;
        }
        *out = s->rtc_alarm_pending;
        return true;
    case RTC_ALARM_ENABLE:
        if (write) {
            s->rtc_alarm_enabled = value & 1;
            bcm2712_fw_rtc_schedule(s);
        }
        *out = s->rtc_alarm_enabled;
        return true;
    case RTC_BBAT_CHG_VOLTS:
        if (write) {
            s->rtc_charge_uv = value ? MIN(MAX(value, RTC_CHARGE_MIN_UV),
                                           RTC_CHARGE_MAX_UV) : 0;
        }
        *out = s->rtc_charge_uv;
        return true;
    case RTC_BBAT_CHG_VOLTS_MIN:
        *out = RTC_CHARGE_MIN_UV;
        return true;
    case RTC_BBAT_CHG_VOLTS_MAX:
        *out = RTC_CHARGE_MAX_UV;
        return true;
    case RTC_BBAT_VOLTS:
        *out = 0;               /* no battery fitted */
        return true;
    }
    return false;
}

/* ---------------------------------------------------------------------- */
/* OTP */

static uint32_t *bcm2712_fw_otp_block(BCM2712FirmwareState *s, uint32_t block,
                                      uint32_t *rows)
{
    switch (block) {
    case 0:
        *rows = BCM2712_OTP_ROWS;
        return s->otp;
    case 1:
        *rows = BCM2712_OTP_CUST_ROWS;
        return &s->otp[BCM2712_OTP_ROW_CUST];
    case 2:
        *rows = BCM2712_OTP_MAC_ROWS;
        return s->otp_mac;
    case 3:
        *rows = BCM2712_OTP_PRIV_ROWS;
        return s->otp_priv;
    }
    return NULL;
}

/*
 * GET/SET_USER_OTP: block, start row, count, rows...  The older
 * GET/SET_CUSTOMER_OTP and GET/SET_PRIVATE_KEY tags have no block word.
 * OTP bits can only be set: a write ORs into the row.  Writing the lock
 * pattern (start 0xffffffff, count 0xaffe0000) locks the rows.
 */
static uint32_t bcm2712_fw_otp(TagCtx *t, bool write, int fixed_block)
{
    BCM2712FirmwareState *s = t->s;
    uint32_t hdr = fixed_block < 0 ? 12 : 8;
    uint32_t block = fixed_block < 0 ? get32(t, 0) : fixed_block;
    uint32_t start = get32(t, hdr - 8);
    uint32_t count = get32(t, hdr - 4);
    uint32_t rows, *otp = bcm2712_fw_otp_block(s, block, &rows);

    if (fixed_block >= 0 && write && start == 0xffffffff &&
        count == 0xaffe0000) {
        return 8;                           /* lock: nothing more to do */
    }
    if (!otp || start >= rows || count > rows - start) {
        /* invalid request: the firmware answers with the error bit */
        put32(t, hdr - 4, 0);
        return hdr;
    }
    for (uint32_t i = 0; i < count; i++) {
        if (write) {
            otp[start + i] |= get32(t, hdr + 4 * i);
        }
        put32(t, hdr + 4 * i, otp[start + i]);
    }
    trace_bcm2712_fw_otp(block, start, count, write);
    return hdr + 4 * count;
}

static void bcm2712_fw_init_otp(BCM2712FirmwareState *s)
{
    const uint8_t *m = s->macaddr.a;

    memset(s->otp, 0, sizeof(s->otp));
    s->otp[BCM2712_OTP_ROW_SERIAL] = (uint32_t)s->serial;
    s->otp[BCM2712_OTP_ROW_SERIAL_HI] = s->serial >> 32;
    s->otp[BCM2712_OTP_ROW_REV] = s->board_rev;
    s->otp[BCM2712_OTP_ROW_BOARDREV_EXT] = 0;
    /* Ethernet MAC: high 4 bytes in the second row, low 2 in the first */
    s->otp_mac[0] = (m[4] << 24) | (m[5] << 16);
    s->otp_mac[1] = ldl_be_p(m);
    /* Wi-Fi and Bluetooth MACs follow the Ethernet one */
    s->otp_mac[2] = (m[4] << 24) | ((m[5] + 1) & 0xff) << 16;
    s->otp_mac[3] = ldl_be_p(m);
    s->otp_mac[4] = (m[4] << 24) | ((m[5] + 2) & 0xff) << 16;
    s->otp_mac[5] = ldl_be_p(m);
    memset(s->otp_priv, 0, sizeof(s->otp_priv));
}

/* ---------------------------------------------------------------------- */
/* vcgencmd */

static void bcm2712_fw_fmt_fixed(GString *out, int64_t v, int div, int digits)
{
    /* v / div printed with @digits decimals, rounded */
    int64_t scale = 1;

    for (int i = 0; i < digits; i++) {
        scale *= 10;
    }
    v = (v * scale + (v >= 0 ? div / 2 : -div / 2)) / div;
    g_string_append_printf(out, "%s%" PRId64 ".%0*" PRId64,
                           v < 0 ? "-" : "", ABS(v) / scale, digits,
                           ABS(v) % scale);
}

static uint32_t bcm2712_fw_total_mem_mb(BCM2712FirmwareState *s)
{
    return s->ram_size / MiB;
}

/*
 * config.txt as the boot loader evaluated it (the "config" property, one
 * key=value per line; dtoverlay/dtparam lines are not settings): the last
 * value of @name, or NULL.
 */
static const char *bcm2712_fw_setting(BCM2712FirmwareState *s,
                                      const char *name)
{
    for (gint i = s->settings ? (gint)s->settings->len - 2 : -1; i >= 0;
         i -= 2) {
        if (!strcmp(g_ptr_array_index(s->settings, i), name)) {
            return g_ptr_array_index(s->settings, i + 1);
        }
    }
    return NULL;
}

static bool bcm2712_fw_setting_int(const char *v, int64_t *n)
{
    return qemu_strtoi64(v, NULL, 0, n) == 0;
}

static void bcm2712_fw_parse_settings(BCM2712FirmwareState *s)
{
    g_auto(GStrv) lines = NULL;

    if (!s->config) {
        return;
    }
    s->settings = g_ptr_array_new_with_free_func(g_free);
    lines = g_strsplit(s->config, "\n", -1);
    for (int i = 0; lines[i]; i++) {
        char *eq = strchr(lines[i], '=');
        g_autofree char *key = NULL;

        if (!eq) {
            continue;
        }
        key = g_strstrip(g_strndup(lines[i], eq - lines[i]));
        if (!*key || !strcmp(key, "dtoverlay") || !strcmp(key, "dtparam")) {
            continue;
        }
        g_ptr_array_add(s->settings, g_steal_pointer(&key));
        g_ptr_array_add(s->settings, g_strstrip(g_strdup(eq + 1)));
    }
}

static void bcm2712_fw_config(BCM2712FirmwareState *s, GString *out,
                              const char *name)
{
    BCM2835FBState *fb = s->fbdev;
    struct {
        const char *name;
        uint32_t value;
    } ints[] = {
        { "arm_64bit", 1 },
        { "arm_boost", 1 },
        { "arm_freq", bcm2712_fw_clocks[CLK_ARM].max / MHZ(1) },
        { "arm_freq_min", bcm2712_fw_clocks[CLK_ARM].min / MHZ(1) },
        { "arm_peri_high", 1 },
        { "audio_pwm_mode", 2 },
        { "camera_auto_detect", 1 },
        { "core_freq", bcm2712_fw_clocks[CLK_CORE].max / MHZ(1) },
        { "core_freq_min", bcm2712_fw_clocks[CLK_CORE].min / MHZ(1) },
        { "disable_commandline_tags", 2 },
        { "disable_fw_kms_setup", 1 },
        { "disable_l2cache", 1 },
        { "disable_overscan", 1 },
        { "display_auto_detect", 1 },
        { "display_hdmi_rotate", -1 },
        { "display_lcd_rotate", -1 },
        { "dvfs", 4 },
        { "enable_gic", 1 },
        { "enable_uart", 0 },
        { "force_eeprom_read", 1 },
        { "force_pwm_open", 1 },
        { "framebuffer_depth", fb->initial_config.bpp },
        { "framebuffer_height", fb->initial_config.yres },
        { "framebuffer_ignore_alpha", 1 },
        { "framebuffer_swap", 1 },
        { "framebuffer_width", fb->initial_config.xres },
        { "gpu_freq_min", 500 },
        { "hdmi_enable_4kp60", 0 },
        { "hevc_freq", bcm2712_fw_clocks[CLK_HEVC].max / MHZ(1) },
        { "hevc_freq_min", bcm2712_fw_clocks[CLK_HEVC].min / MHZ(1) },
        { "ignore_lcd", 1 },
        { "init_uart_clock", bcm2712_fw_clocks[CLK_UART].rate },
        { "isp_freq", bcm2712_fw_clocks[CLK_ISP].max / MHZ(1) },
        { "isp_freq_min", bcm2712_fw_clocks[CLK_ISP].min / MHZ(1) },
        { "mask_gpu_interrupt1", 16418 },
        { "max_framebuffers", 2 },
        { "over_voltage_avs", 0 },
        { "pause_burst_frames", 1 },
        { "program_serial_random", 1 },
        { "sdram_freq", bcm2712_fw_clocks[CLK_SDRAM].max / MHZ(1) },
        { "temp_limit", TEMP_LIMIT / 1000 },
        { "total_mem", bcm2712_fw_total_mem_mb(s) },
        { "usb_max_current_enable", 1 },
        { "v3d_freq", bcm2712_fw_clocks[CLK_V3D].max / MHZ(1) },
        { "v3d_freq_min", bcm2712_fw_clocks[CLK_V3D].min / MHZ(1) },
    };
    static const struct {
        const char *name, *value;
    } strs[] = {
        { "device_tree", "-" },
        { "os_prefix", "" },
        { "overlay_prefix", "overlays/" },
    };
    /* String settings that are only reported when asked for */
    static const struct {
        const char *name, *value;
    } str_defaults[] = {
        { "cmdline", "cmdline.txt" },
        { "kernel", "kernel_2712.img" },
    };
    const char *v;
    int64_t n;

    if (!strcmp(name, "int") || !strcmp(name, "str")) {
        bool want_int = !strcmp(name, "int");
        const char *sep = "";

        if (want_int) {
            for (int i = 0; i < ARRAY_SIZE(ints); i++) {
                v = bcm2712_fw_setting(s, ints[i].name);
                g_string_append_printf(out, "%s%s=%d", sep, ints[i].name,
                                       v && bcm2712_fw_setting_int(v, &n) ?
                                       (int)n : (int)ints[i].value);
                sep = "\n";
            }
        } else {
            for (int i = 0; i < ARRAY_SIZE(strs); i++) {
                v = bcm2712_fw_setting(s, strs[i].name);
                g_string_append_printf(out, "%s%s=%s", sep, strs[i].name,
                                       v ? v : strs[i].value);
                sep = "\n";
            }
        }
        /* config.txt settings the tables above do not have */
        for (guint i = 0; s->settings && i < s->settings->len; i += 2) {
            const char *key = g_ptr_array_index(s->settings, i);
            bool known = false;

            v = bcm2712_fw_setting(s, key);
            if (v != g_ptr_array_index(s->settings, i + 1) ||
                bcm2712_fw_setting_int(v, &n) != want_int) {
                continue;               /* not its last value, other kind */
            }
            for (int j = 0; j < ARRAY_SIZE(ints) && !known; j++) {
                known = !strcmp(key, ints[j].name);
            }
            for (int j = 0; j < ARRAY_SIZE(strs) && !known; j++) {
                known = !strcmp(key, strs[j].name);
            }
            if (!known) {
                g_string_append_printf(out, "%s%s=%s", sep, key, v);
                sep = "\n";
            }
        }
        return;
    }
    v = bcm2712_fw_setting(s, name);
    if (v) {
        if (bcm2712_fw_setting_int(v, &n)) {
            g_string_append_printf(out, "%s=%d", name, (int)n);
        } else {
            g_string_append_printf(out, "%s=%s", name, v);
        }
        return;
    }
    for (int i = 0; i < ARRAY_SIZE(ints); i++) {
        if (!strcmp(name, ints[i].name)) {
            g_string_append_printf(out, "%s=%d", name, (int)ints[i].value);
            return;
        }
    }
    for (int i = 0; i < ARRAY_SIZE(strs); i++) {
        if (!strcmp(name, strs[i].name)) {
            g_string_append_printf(out, "%s=%s", name, strs[i].value);
            return;
        }
    }
    for (int i = 0; i < ARRAY_SIZE(str_defaults); i++) {
        if (!strcmp(name, str_defaults[i].name)) {
            g_string_append_printf(out, "%s=%s", name, str_defaults[i].value);
            return;
        }
    }
    /* Unknown settings read as 0, as on hardware */
    g_string_append_printf(out, "%s=0", name);
}

/* PMIC ADC channels as "vcgencmd pmic_read_adc" lists them (Pi 5) */
static const struct {
    const char *name;
    bool volt;
    int chan;
    uint32_t micro;             /* microamps or microvolts */
} bcm2712_fw_pmic_adc[] = {
    { "3V7_WL_SW_A", false, 0,  94665 },
    { "3V3_SYS_A",   false, 1,  54652 },
    { "1V8_SYS_A",   false, 2,  160052 },
    { "DDR_VDD2_A",  false, 3,  24419 },
    { "DDR_VDDQ_A",  false, 4,  0 },
    { "1V1_SYS_A",   false, 5,  175667 },
    { "0V8_SW_A",    false, 6,  268380 },
    { "VDD_CORE_A",  false, 7,  517940 },
    { "3V3_DAC_A",   false, 17, 0 },
    { "3V3_ADC_A",   false, 18, 488 },
    { "0V8_AON_A",   false, 16, 2930 },
    { "HDMI_A",      false, 22, 25763 },
    { "3V7_WL_SW_V", true,  8,  3706272 },
    { "3V3_SYS_V",   true,  9,  3311889 },
    { "1V8_SYS_V",   true,  10, 1802684 },
    { "DDR_VDD2_V",  true,  11, 1113552 },
    { "DDR_VDDQ_V",  true,  12, 605493 },
    { "1V1_SYS_V",   true,  13, 1110255 },
    { "0V8_SW_V",    true,  14, 804028 },
    { "VDD_CORE_V",  true,  15, 873200 },
    { "3V3_DAC_V",   true,  20, 3314099 },
    { "3V3_ADC_V",   true,  21, 3307689 },
    { "0V8_AON_V",   true,  19, 801464 },
    { "HDMI_V",      true,  23, 5066540 },
    { "EXT5V_V",     true,  24, 5067880 },
    { "BATT_V",      true,  25, 854 },
};

static void bcm2712_fw_pmic_line(GString *out, int i)
{
    g_string_append_printf(out, "%s%12s %s(%d)=", out->len ? "\n" : "",
                           bcm2712_fw_pmic_adc[i].name,
                           bcm2712_fw_pmic_adc[i].volt ? "volt" : "current",
                           bcm2712_fw_pmic_adc[i].chan);
    bcm2712_fw_fmt_fixed(out, bcm2712_fw_pmic_adc[i].micro, 1000000, 8);
    g_string_append_c(out, bcm2712_fw_pmic_adc[i].volt ? 'V' : 'A');
}

static void bcm2712_fw_version_string(BCM2712FirmwareState *s, GString *out)
{
    time_t t = s->fw_revision;
    struct tm tm;
    char date[32];

    gmtime_r(&t, &tm);
    strftime(date, sizeof(date), "%Y/%m/%d %H:%M:%S", &tm);
    g_string_append_printf(out, "%s \nCopyright (c) 2012 Broadcom\n"
                           "version %08x%08x%08x%08x%08x (release) (embedded)",
                           date, bcm2712_fw_hash[0], bcm2712_fw_hash[1],
                           bcm2712_fw_hash[2], bcm2712_fw_hash[3],
                           bcm2712_fw_hash[4]);
}

static const char *const bcm2712_fw_commands[] = {
    "commands", "vcos", "version", "measure_temp", "measure_clock",
    "measure_volts", "get_throttled", "get_config", "otp_dump", "get_mem",
    "pmic_read_adc", "bootloader_version", "bootloader_config",
    "read_ring_osc", "get_rsts", "codec_enabled", "display_power",
    "get_camera", "get_lcd_info", "hdmi_status_show", "mem_oom",
    "scaling_kernel", "cache_flush", "power_monitor", "set_logging",
};

/* Returns the error code; @out gets the answer text */
static int32_t bcm2712_fw_gencmd(BCM2712FirmwareState *s, GString *out,
                                 int argc, char **argv)
{
    const char *cmd = argc ? argv[0] : "";
    const char *arg = argc > 1 ? argv[1] : "";

    if (!strcmp(cmd, "commands")) {
        g_string_append(out, "commands=\"");
        for (int i = 0; i < ARRAY_SIZE(bcm2712_fw_commands); i++) {
            g_string_append_printf(out, "%s%s", i ? ", " : "",
                                   bcm2712_fw_commands[i]);
        }
        g_string_append_c(out, '"');
    } else if (!strcmp(cmd, "version") ||
               (!strcmp(cmd, "vcos") && !strcmp(arg, "version"))) {
        bcm2712_fw_version_string(s, out);
    } else if (!strcmp(cmd, "vcos") && !strcmp(arg, "log")) {
        g_string_append(out, "arm_loader                       info\n"
                        "default                          warn\n"
                        "hdmi                             warn");
    } else if (!strcmp(cmd, "measure_temp")) {
        int32_t mc = !strcmp(arg, "pmic") ?
                     bcm2712_fw_temperature(s) - 2700 :
                     bcm2712_fw_temperature(s);

        g_string_append(out, "temp=");
        bcm2712_fw_fmt_fixed(out, mc, 1000, 1);
        g_string_append(out, "'C");
    } else if (!strcmp(cmd, "measure_clock")) {
        uint32_t hz = 0;

        for (int i = 1; i < BCM2712_FW_NUM_CLOCKS; i++) {
            if (bcm2712_fw_clocks[i].name &&
                !strcmp(arg, bcm2712_fw_clocks[i].name)) {
                hz = bcm2712_fw_clock_measured(s, i);
            }
        }
        if (!strcmp(arg, "hdmi")) {
            hz = bcm2712_fw_clock_measured(s, CLK_DISP);
        }
        g_string_append_printf(out, "frequency(0)=%u", hz);
    } else if (!strcmp(cmd, "measure_volts")) {
        uint32_t id = !strcmp(arg, "sdram_c") ? 2 :
                      !strcmp(arg, "sdram_p") ? 3 :
                      !strcmp(arg, "sdram_i") ? 4 : 1;

        g_string_append(out, "volt=");
        bcm2712_fw_fmt_fixed(out, bcm2712_fw_volts[id], 1000000, 4);
        g_string_append_c(out, 'V');
    } else if (!strcmp(cmd, "get_throttled")) {
        g_string_append(out, "throttled=0x0");
    } else if (!strcmp(cmd, "get_config") && argc > 1) {
        bcm2712_fw_config(s, out, arg);
    } else if (!strcmp(cmd, "otp_dump")) {
        for (int i = 8; i < BCM2712_OTP_ROWS; i++) {
            g_string_append_printf(out, "%s%02d:%08x", i > 8 ? "\n" : "", i,
                                   s->otp[i]);
        }
    } else if (!strcmp(cmd, "get_mem")) {
        uint32_t gpu = s->fbdev->vcram_size / MiB;

        if (!strcmp(arg, "gpu")) {
            g_string_append_printf(out, "gpu=%uM", gpu);
        } else if (!strcmp(arg, "arm")) {
            g_string_append_printf(out, "arm=%uM",
                (uint32_t)(MIN(s->ram_size, 1 * GiB) / MiB) - gpu);
        } else {
            g_string_append(out, "error=1 error_msg=\"Invalid arguments\"");
            return 1;
        }
    } else if (!strcmp(cmd, "pmic_read_adc")) {
        int found = -1;

        for (int i = 0; i < ARRAY_SIZE(bcm2712_fw_pmic_adc); i++) {
            if (!strcmp(arg, bcm2712_fw_pmic_adc[i].name)) {
                found = i;
            }
        }
        if (found >= 0) {
            bcm2712_fw_pmic_line(out, found);
        } else {
            for (int i = 0; i < ARRAY_SIZE(bcm2712_fw_pmic_adc); i++) {
                bcm2712_fw_pmic_line(out, i);
            }
        }
    } else if (!strcmp(cmd, "bootloader_version")) {
        time_t t = s->bootloader_timestamp;
        struct tm tm;
        char date[32];

        gmtime_r(&t, &tm);
        strftime(date, sizeof(date), "%Y/%m/%d %H:%M:%S", &tm);
        g_string_append_printf(out, "%s\nversion %08x%08x (release)\n"
                               "timestamp %u\nupdate-time %u\n"
                               "capabilities 0x0000007f",
                               date, bcm2712_fw_hash[1], bcm2712_fw_hash[2],
                               s->bootloader_timestamp,
                               s->bootloader_timestamp);
    } else if (!strcmp(cmd, "bootloader_config")) {
        g_autofree char *cfg = g_strdup(s->bootloader_config ?:
                                        "[all]\nBOOT_UART=1\n"
                                        "POWER_OFF_ON_HALT=0\n"
                                        "BOOT_ORDER=0xf461");

        g_string_append(out, g_strchomp(cfg));
    } else if (!strcmp(cmd, "read_ring_osc")) {
        g_string_append(out, "ring_osc(1)=10.520MHz (@");
        bcm2712_fw_fmt_fixed(out, bcm2712_fw_volts[1], 1000000, 4);
        g_string_append(out, "V) (");
        bcm2712_fw_fmt_fixed(out, bcm2712_fw_temperature(s), 1000, 1);
        g_string_append(out, "'C)");
    } else if (!strcmp(cmd, "get_rsts")) {
        g_string_append(out, "1000");
    } else if (!strcmp(cmd, "codec_enabled")) {
        g_string_append_printf(out, "%s=disabled", arg);
    } else if (!strcmp(cmd, "display_power")) {
        g_string_append(out, "display_power=1");
    } else if (!strcmp(cmd, "get_camera")) {
        g_string_append(out, "supported=0 detected=0, "
                        "libcamera interfaces=0");
    } else if (!strcmp(cmd, "get_lcd_info")) {
        g_string_append_printf(out, "%u %u %u",
                               s->fbdev->initial_config.xres,
                               s->fbdev->initial_config.yres,
                               s->fbdev->initial_config.bpp);
    } else if (!strcmp(cmd, "hdmi_status_show")) {
        g_string_append(out, "state 0xa [HDMI CUSTOM RGB lim 16:9], "
                        "1920x1080 @ 60.00Hz, progressive");
    } else if (!strcmp(cmd, "mem_oom") || !strcmp(cmd, "mem_reloc_stats")) {
        g_string_append(out, "error=2 error_msg=\"Command not registered\"");
        return 2;
    } else if (!strcmp(cmd, "scaling_kernel")) {
        g_string_append(out, "scaling_kernel=0");
    } else if (!strcmp(cmd, "cache_flush") || !strcmp(cmd, "set_logging") ||
               !strcmp(cmd, "power_monitor")) {
        /* accepted, nothing to report */
    } else {
        qemu_log_mask(LOG_UNIMP, "bcm2712-firmware: vcgencmd '%s' not "
                      "implemented\n", cmd);
        g_string_append(out, "error=2 error_msg=\"Command not registered\"");
        return 2;
    }
    return 0;
}

static uint32_t bcm2712_fw_gencmd_tag(TagCtx *t)
{
    BCM2712FirmwareState *s = t->s;
    uint32_t textsize = t->bufsize < 4 ? 0 :
                        MIN(t->bufsize - 4, GENCMD_MAX - 1);
    g_autofree char *text = g_malloc0(textsize + 1);
    g_autoptr(GString) out = g_string_new(NULL);
    g_autoptr(GPtrArray) argv = g_ptr_array_new();
    char *saveptr;
    int32_t err;

    dma_memory_read(&s->dma_as, t->value + 4, text, textsize,
                    MEMTXATTRS_UNSPECIFIED);
    for (char *w = strtok_r(text, " \t\n", &saveptr); w;
         w = strtok_r(NULL, " \t\n", &saveptr)) {
        g_ptr_array_add(argv, w);
    }
    err = bcm2712_fw_gencmd(s, out, argv->len, (char **)argv->pdata);
    trace_bcm2712_fw_gencmd(argv->len ? (char *)argv->pdata[0] : "", err);

    put32(t, 0, err);
    if (textsize) {
        size_t len = MIN(out->len, textsize - 1);

        put_bytes(t, 4, out->str, len);
        put_bytes(t, 4 + len, "", 1);
    }
    return 4 + out->len + 1;
}

/* ---------------------------------------------------------------------- */
/* The tags */

/*
 * Process one tag.  Returns the response length or -1 if the firmware
 * does not know the tag.  @fb is the framebuffer configuration being
 * built up by this buffer.
 */
static int bcm2712_fw_tag(BCM2712FirmwareState *s, uint32_t tag, TagCtx *t,
                          BCM2835FBConfig *fb, bool *fb_updated)
{
    uint32_t id = get32(t, 0);
    uint32_t arg = get32(t, 4);
    int clk = bcm2712_fw_clock(id);
    uint32_t answer;

    switch (tag) {
    case TAG_GET_FIRMWARE_REVISION:
        put32(t, 0, s->fw_revision);
        return 4;
    case TAG_GET_FIRMWARE_VARIANT:
        put32(t, 0, FW_VARIANT);
        return 4;
    case TAG_GET_FIRMWARE_HASH:
        for (int i = 0; i < 5; i++) {
            put32(t, 4 * i, bcm2712_fw_hash[i]);
        }
        return 20;

    case TAG_GET_BOARD_MODEL:
        put32(t, 0, 0);
        return 4;
    case TAG_GET_BOARD_REVISION:
        put32(t, 0, s->board_rev);
        return 4;
    case TAG_GET_BOARD_MAC_ADDRESS:
        put_bytes(t, 0, s->macaddr.a, 6);
        return 6;
    case TAG_GET_BOARD_SERIAL:
        put32(t, 0, (uint32_t)s->serial);
        put32(t, 4, s->serial >> 32);
        return 8;
    case TAG_GET_ARM_MEMORY:
        put32(t, 0, 0);
        put32(t, 4, s->fbdev->vcram_base);
        return 8;
    case TAG_GET_VC_MEMORY:
        put32(t, 0, s->fbdev->vcram_base);
        put32(t, 4, s->fbdev->vcram_size);
        return 8;

    case TAG_GET_CLOCKS: {
        uint32_t n = 0;

        for (int i = 1; i < BCM2712_FW_NUM_CLOCKS; i++) {
            if (bcm2712_fw_clocks[i].name) {
                put32(t, 8 * n, 0);         /* parent: none */
                put32(t, 8 * n + 4, i);
                n++;
            }
        }
        return 8 * n;
    }
    case TAG_SET_CLOCK_STATE:
        if (clk >= 0) {
            s->clk_on = deposit32(s->clk_on, clk, 1, arg & STATE_ON);
            trace_bcm2712_fw_clock(id, s->clk_rate[clk], arg & STATE_ON);
        }
        /* fall through */
    case TAG_GET_CLOCK_STATE:
        answer = clk < 0 ? STATE_NO_DEVICE :
                 (s->clk_on & BIT(clk)) ? STATE_ON : 0;
        break;
    case TAG_SET_CLOCK_RATE:
        if (clk >= 0) {
            uint32_t max = bcm2712_fw_clocks[clk].max;
            uint32_t min = bcm2712_fw_clocks[clk].min;

            s->clk_rate[clk] = arg ? MIN(MAX(arg, min), max) : 0;
            trace_bcm2712_fw_clock(id, s->clk_rate[clk],
                                   !!(s->clk_on & BIT(clk)));
        }
        /* fall through */
    case TAG_GET_CLOCK_RATE:
        answer = clk < 0 ? 0 : s->clk_rate[clk];
        break;
    case TAG_GET_CLOCK_MEASURED:
        answer = bcm2712_fw_clock_measured(s, clk);
        break;
    case TAG_GET_MAX_CLOCK_RATE:
        answer = clk < 0 ? 0 : bcm2712_fw_clocks[clk].max;
        break;
    case TAG_GET_MIN_CLOCK_RATE:
        answer = clk < 0 ? 0 : bcm2712_fw_clocks[clk].min;
        break;
    case TAG_SET_SDHOST_CLOCK:
        /* Pi 5 has no sdhost: acknowledge, report no change */
        put32(t, 4, 0);
        put32(t, 8, 0);
        return 12;

    case TAG_SET_VOLTAGE:
    case TAG_GET_VOLTAGE:
    case TAG_GET_MAX_VOLTAGE:
    case TAG_GET_MIN_VOLTAGE:
        answer = id < ARRAY_SIZE(bcm2712_fw_volts) ? bcm2712_fw_volts[id] :
                 0x80000000;
        break;
    case TAG_SET_TURBO:
        if (id == 0) {
            s->turbo = arg & 1;
        }
        /* fall through */
    case TAG_GET_TURBO:
        answer = s->turbo;
        break;
    case TAG_GET_TEMPERATURE:
        answer = bcm2712_fw_temperature(s);
        break;
    case TAG_GET_MAX_TEMPERATURE:
        answer = TEMP_LIMIT;
        break;
    case TAG_GET_STC: {
        uint64_t us = qemu_clock_get_us(QEMU_CLOCK_VIRTUAL);

        put32(t, 0, (uint32_t)us);
        put32(t, 4, us >> 32);
        return 8;
    }
    case TAG_GET_THROTTLED:
        put32(t, 0, 0);
        return 4;

    case TAG_SET_POWER_STATE:
        if (id < BCM2712_FW_NUM_DEVICES) {
            s->device_on = deposit32(s->device_on, id, 1, arg & STATE_ON);
            trace_bcm2712_fw_power(id, arg & STATE_ON);
        }
        /* fall through */
    case TAG_GET_POWER_STATE:
        answer = id >= BCM2712_FW_NUM_DEVICES ? STATE_NO_DEVICE :
                 (s->device_on & BIT(id)) ? STATE_ON : 0;
        break;
    case TAG_GET_TIMING:
        answer = 0;             /* no power-up wait needed */
        break;
    case TAG_SET_DOMAIN_STATE:
        if (id < BCM2712_FW_NUM_DOMAINS) {
            s->domain_on = deposit32(s->domain_on, id, 1, arg & 1);
            trace_bcm2712_fw_domain(id, arg & 1);
        }
        /* fall through */
    case TAG_GET_DOMAIN_STATE:
        answer = id < BCM2712_FW_NUM_DOMAINS && (s->domain_on & BIT(id));
        break;

    case TAG_SET_GPIO_STATE:
    case TAG_GET_GPIO_STATE:
    case TAG_SET_GPIO_CONFIG:
    case TAG_GET_GPIO_CONFIG: {
        /* Firmware GPIOs are numbered from 128 */
        uint32_t n = id - 128;

        if (n >= BCM2712_FW_NUM_GPIOS) {
            put32(t, 4, 0x80000000);
            return 8;
        }
        if (tag == TAG_SET_GPIO_STATE) {
            s->gpio_state[n] = arg & 1;
        } else if (tag == TAG_SET_GPIO_CONFIG) {
            s->gpio_config[n] = arg;
            return 8;
        } else if (tag == TAG_GET_GPIO_CONFIG) {
            put32(t, 4, s->gpio_config[n]);
            return 8;
        }
        put32(t, 4, s->gpio_state[n]);
        return 8;
    }

    case TAG_GET_RTC_REG:
    case TAG_SET_RTC_REG:
        if (!bcm2712_fw_rtc(s, id, tag == TAG_SET_RTC_REG, arg, &answer)) {
            put32(t, 4, 0);
            return 8;
        }
        break;

    case TAG_NOTIFY_REBOOT:
        trace_bcm2712_fw_notify_reboot(s->reboot_flags);
        return 0;
    case TAG_NOTIFY_XHCI_RESET:
    case TAG_NOTIFY_DISPLAY_DONE:
        return 0;
    case TAG_SET_REBOOT_FLAGS:
        s->reboot_flags = id;
        trace_bcm2712_fw_reboot_flags(id);
        /* fall through */
    case TAG_GET_REBOOT_FLAGS:
        put32(t, 0, s->reboot_flags);
        return 4;
    case TAG_SET_REBOOT_ARG:
        s->reboot_arg = id;
        /* fall through */
    case TAG_GET_REBOOT_ARG:
        put32(t, 0, s->reboot_arg);
        return 4;
    case TAG_SET_BOOT_COUNT:
        s->boot_count = id & 0xff;
        /* fall through */
    case TAG_GET_BOOT_COUNT:
        put32(t, 0, s->boot_count);
        return 4;
    case TAG_GET_EEPROM_UPDATE_STATUS:
        /* No EEPROM update pending or failed */
        put32(t, 0, 0);
        return 4;

    case TAG_GET_CUSTOMER_OTP:
    case TAG_SET_CUSTOMER_OTP:
        return bcm2712_fw_otp(t, tag == TAG_SET_CUSTOMER_OTP, 1);
    case TAG_GET_PRIVATE_KEY:
    case TAG_SET_PRIVATE_KEY:
        return bcm2712_fw_otp(t, tag == TAG_SET_PRIVATE_KEY, 3);
    case TAG_GET_USER_OTP:
    case TAG_SET_USER_OTP:
        return bcm2712_fw_otp(t, tag == TAG_SET_USER_OTP, -1);

    case TAG_GET_GENCMD_RESULT:
        return bcm2712_fw_gencmd_tag(t);

    case TAG_GET_EDID_BLOCK:
    case TAG_GET_EDID_BLOCK_DISPLAY:
        /* No EDID: [display,] block number, then status 1 (failure) */
        put32(t, tag == TAG_GET_EDID_BLOCK ? 4 : 8, 1);
        return tag == TAG_GET_EDID_BLOCK ? 136 : 140;

    case TAG_GET_COMMAND_LINE: {
        uint32_t len = s->command_line ? strlen(s->command_line) : 0;

        /* No NUL; nothing copied if the buffer is too short */
        if (t->bufsize >= len && len) {
            put_bytes(t, 0, s->command_line, len);
        }
        return len;
    }
    case TAG_GET_DMA_CHANNELS:
        put32(t, 0, 0x37f5);     /* channels the ARM may use */
        return 4;

    /* Cursor: accepted, nothing drawn */
    case TAG_SET_CURSOR_INFO:
    case TAG_SET_CURSOR_STATE:
        put32(t, 0, 0);
        return 4;

    /* Frame buffer */
    case TAG_FB_ALLOCATE:
        /*
         * The modern firmware accepts a buffer the ARM allocated itself
         * (bcm2708_fb passes its dma address and size); otherwise it
         * hands out its own in the VideoCore carve-out.
         */
        if (id != 0 && arg >= bcm2835_fb_get_size(fb)) {
            fb->base = bcm2712_fw_bus_to_phys(s, id);
        } else {
            fb->base = s->fbdev->vcram_base + 0x100000;
        }
        *fb_updated = true;
        put32(t, 0, fb->base);
        put32(t, 4, bcm2835_fb_get_size(fb));
        return 8;
    case TAG_FB_RELEASE:
        return 0;
    case TAG_FB_BLANK:
        put32(t, 0, 0);
        return 4;
    case TAG_FB_TEST_PHYSICAL_WH:
    case TAG_FB_TEST_VIRTUAL_WH:
        return 8;
    case TAG_FB_SET_PHYSICAL_WH:
        fb->xres = id;
        fb->yres = arg;
        bcm2835_fb_validate_config(fb);
        *fb_updated = true;
        /* fall through */
    case TAG_FB_GET_PHYSICAL_WH:
        put32(t, 0, fb->xres);
        put32(t, 4, fb->yres);
        return 8;
    case TAG_FB_SET_VIRTUAL_WH:
        fb->xres_virtual = id;
        fb->yres_virtual = arg;
        bcm2835_fb_validate_config(fb);
        *fb_updated = true;
        /* fall through */
    case TAG_FB_GET_VIRTUAL_WH:
        put32(t, 0, fb->xres_virtual);
        put32(t, 4, fb->yres_virtual);
        return 8;
    case TAG_FB_TEST_DEPTH:
        return 4;
    case TAG_FB_SET_DEPTH:
        fb->bpp = id;
        bcm2835_fb_validate_config(fb);
        *fb_updated = true;
        /* fall through */
    case TAG_FB_GET_DEPTH:
        put32(t, 0, fb->bpp);
        return 4;
    case TAG_FB_TEST_PIXEL_ORDER:
        return 4;
    case TAG_FB_SET_PIXEL_ORDER:
        fb->pixo = id;
        bcm2835_fb_validate_config(fb);
        *fb_updated = true;
        /* fall through */
    case TAG_FB_GET_PIXEL_ORDER:
        put32(t, 0, fb->pixo);
        return 4;
    case TAG_FB_TEST_ALPHA_MODE:
        return 4;
    case TAG_FB_SET_ALPHA_MODE:
        fb->alpha = id;
        bcm2835_fb_validate_config(fb);
        *fb_updated = true;
        /* fall through */
    case TAG_FB_GET_ALPHA_MODE:
        put32(t, 0, fb->alpha);
        return 4;
    case TAG_FB_SET_PITCH:
        /* The pitch follows from width and depth; report it back */
    case TAG_FB_GET_PITCH:
        put32(t, 0, bcm2835_fb_get_pitch(fb));
        return 4;
    case TAG_FB_TEST_VIRTUAL_OFFSET:
        return 8;
    case TAG_FB_SET_VIRTUAL_OFFSET:
        fb->xoffset = id;
        fb->yoffset = arg;
        bcm2835_fb_validate_config(fb);
        *fb_updated = true;
        /* fall through */
    case TAG_FB_GET_VIRTUAL_OFFSET:
        put32(t, 0, fb->xoffset);
        put32(t, 4, fb->yoffset);
        return 8;
    case TAG_FB_GET_OVERSCAN:
    case TAG_FB_TEST_OVERSCAN:
    case TAG_FB_SET_OVERSCAN:
        for (int i = 0; i < 4; i++) {
            put32(t, 4 * i, 0);
        }
        return 16;
    case TAG_FB_TEST_PALETTE:
    case TAG_FB_SET_PALETTE: {
        uint32_t offset = id, length = arg;

        if (offset > 255 || length < 1 || length > 256 - offset) {
            put32(t, 0, 1);
            return 4;
        }
        if (tag == TAG_FB_SET_PALETTE) {
            for (uint32_t e = 0; e < length; e++) {
                stl_le_phys(&s->dma_as,
                            s->fbdev->vcram_base + ((offset + e) << 2),
                            get32(t, 8 + 4 * e));
            }
        }
        put32(t, 0, 0);
        return 4;
    }
    case TAG_FB_GET_PALETTE:
        for (int e = 0; e < 256; e++) {
            put32(t, 4 * e, ldl_le_phys(&s->dma_as,
                                        s->fbdev->vcram_base + (e << 2)));
        }
        return 1024;
    case TAG_FB_GET_LAYER:
    case TAG_FB_TEST_LAYER:
    case TAG_FB_SET_LAYER:
    case TAG_FB_GET_TRANSFORM:
    case TAG_FB_TEST_TRANSFORM:
    case TAG_FB_SET_TRANSFORM:
        put32(t, 0, 0);
        return 4;
    case TAG_FB_GET_VSYNC:
    case TAG_FB_TEST_VSYNC:
    case TAG_FB_SET_VSYNC:
    case TAG_FB_SET_BACKLIGHT:
        put32(t, 0, 0);
        return 4;
    case TAG_FB_GET_TOUCHBUF:
    case TAG_FB_GET_GPIOVIRTBUF:
        put32(t, 0, 0);         /* none */
        return 4;
    case TAG_FB_SET_TOUCHBUF:
    case TAG_FB_SET_GPIOVIRTBUF:
        put32(t, 0, 1);         /* not supported */
        return 4;
    case TAG_FB_GET_NUM_DISPLAYS:
        put32(t, 0, 1);
        return 4;
    case TAG_FB_SET_DISPLAY_NUM:
        s->display_num = id;
        put32(t, 0, id == 0 ? 0 : 1);
        return 4;
    case TAG_FB_GET_DISPLAY_ID:
        put32(t, 0, 2);         /* HDMI0 */
        return 4;
    case TAG_FB_GET_DISPLAY_SETTINGS:
        /* struct vc4_display_settings_t of bcm2708_fb.c */
        put32(t, 0, s->display_num);
        put32(t, 4, fb->xres);
        put32(t, 8, fb->yres);
        put32(t, 12, fb->bpp);
        put32(t, 16, bcm2835_fb_get_pitch(fb));
        put32(t, 20, fb->xres_virtual);
        put32(t, 24, fb->yres_virtual);
        put32(t, 28, fb->xoffset);
        put32(t, 32, fb->yoffset);
        put32(t, 36, 0);
        put32(t, 40, fb->base);
        put32(t, 44, 0);
        return 48;

    default:
        return -1;
    }

    /* Most tags: id stays, the answer follows it */
    put32(t, 4, answer);
    return 8;
}

static void bcm2712_fw_mbox_push(BCM2712FirmwareState *s, uint32_t value)
{
    BCM2835FBConfig fbconfig = s->fbdev->config;
    bool fb_updated = false;
    hwaddr buf, p, end;
    uint32_t tot_len;

    s->addr = value & ~0xf;
    buf = bcm2712_fw_bus_to_phys(s, s->addr);
    tot_len = ldl_le_phys(&s->dma_as, buf);
    if (tot_len < 12 || tot_len >= 1 * MiB) {
        qemu_log_mask(LOG_GUEST_ERROR, "bcm2712-firmware: bad buffer size "
                      "%u at 0x%08x\n", tot_len, s->addr);
        stl_le_phys(&s->dma_as, buf + 4, 0x80000001);
        return;
    }
    end = buf + tot_len;

    for (p = buf + 8; p + 12 <= end; ) {
        uint32_t tag = ldl_le_phys(&s->dma_as, p);
        TagCtx t = {
            .s = s,
            .value = p + 12,
            .bufsize = ldl_le_phys(&s->dma_as, p + 4),
        };
        int resp;

        if (tag == TAG_END) {
            break;
        }
        if (t.bufsize > end - (p + 12)) {
            t.bufsize = end - (p + 12);
        }
        resp = bcm2712_fw_tag(s, tag, &t, &fbconfig, &fb_updated);
        trace_bcm2712_fw_tag(tag, t.bufsize, resp);
        if (resp >= 0) {
            stl_le_phys(&s->dma_as, p + 8, 0x80000000u | resp);
        } else {
            qemu_log_mask(LOG_UNIMP, "bcm2712-firmware: unknown tag "
                          "0x%08x\n", tag);
        }
        p += 12 + ROUND_UP(t.bufsize, 4);
    }

    if (fb_updated) {
        bcm2835_fb_reconfigure(s->fbdev, &fbconfig);
    }
    stl_le_phys(&s->dma_as, buf + 4, 0x80000000u);
}

static uint64_t bcm2712_fw_read(void *opaque, hwaddr offset, unsigned size)
{
    BCM2712FirmwareState *s = opaque;

    switch (offset) {
    case MBOX_AS_DATA:
        s->pending = false;
        qemu_set_irq(s->mbox_irq, 0);
        return MBOX_CHAN_PROPERTY | s->addr;
    case MBOX_AS_PENDING:
        return s->pending;
    }
    qemu_log_mask(LOG_GUEST_ERROR, "%s: bad offset 0x%" HWADDR_PRIx "\n",
                  __func__, offset);
    return 0;
}

static void bcm2712_fw_write(void *opaque, hwaddr offset, uint64_t value,
                             unsigned size)
{
    BCM2712FirmwareState *s = opaque;

    if (offset != MBOX_AS_DATA) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad offset 0x%" HWADDR_PRIx "\n",
                      __func__, offset);
        return;
    }
    /* bcm2835_mbox checks our pending status before pushing */
    assert(!s->pending);
    s->pending = true;
    bcm2712_fw_mbox_push(s, value);
    qemu_set_irq(s->mbox_irq, 1);
}

static const MemoryRegionOps bcm2712_fw_ops = {
    .read = bcm2712_fw_read,
    .write = bcm2712_fw_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

uint32_t bcm2712_firmware_boot_flags(BCM2712FirmwareState *s)
{
    return s->boot_flags;
}

/*
 * A system reset is the firmware rebooting the board: the clocks and power
 * domains return to their boot state, a pending tryboot request becomes
 * the flag of the new boot and is consumed, the boot count goes up.  The
 * RTC, OTP and reboot argument live in the PMIC/OTP and survive.
 */
static void bcm2712_fw_reset_hold(Object *obj, ResetType type)
{
    BCM2712FirmwareState *s = BCM2712_FIRMWARE(obj);

    s->pending = false;
    s->addr = 0;
    for (int i = 0; i < BCM2712_FW_NUM_CLOCKS; i++) {
        s->clk_rate[i] = bcm2712_fw_clocks[i].rate;
        s->clk_on = deposit32(s->clk_on, i, 1, bcm2712_fw_clocks[i].on);
    }
    s->domain_on = BIT(DOMAIN_ARM);
    s->device_on = 0;
    s->turbo = 1;
    s->display_num = 0;
    s->boot_flags = s->reboot_flags;
    s->reboot_flags = 0;
    s->boot_count = (s->boot_count + 1) & 0xff;
    memset(s->gpio_state, 0, sizeof(s->gpio_state));
    memset(s->gpio_config, 0, sizeof(s->gpio_config));
}

static int bcm2712_fw_post_load(void *opaque, int version_id)
{
    bcm2712_fw_rtc_schedule(opaque);
    return 0;
}

static const VMStateDescription vmstate_bcm2712_fw = {
    .name = TYPE_BCM2712_FIRMWARE,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = bcm2712_fw_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(addr, BCM2712FirmwareState),
        VMSTATE_BOOL(pending, BCM2712FirmwareState),
        VMSTATE_UINT32_ARRAY(clk_rate, BCM2712FirmwareState,
                             BCM2712_FW_NUM_CLOCKS),
        VMSTATE_UINT32(clk_on, BCM2712FirmwareState),
        VMSTATE_UINT32(domain_on, BCM2712FirmwareState),
        VMSTATE_UINT32(device_on, BCM2712FirmwareState),
        VMSTATE_UINT32(turbo, BCM2712FirmwareState),
        VMSTATE_UINT32(display_num, BCM2712FirmwareState),
        VMSTATE_UINT32(reboot_flags, BCM2712FirmwareState),
        VMSTATE_UINT32(boot_flags, BCM2712FirmwareState),
        VMSTATE_UINT32(boot_count, BCM2712FirmwareState),
        VMSTATE_UINT32(reboot_arg, BCM2712FirmwareState),
        VMSTATE_UINT32_ARRAY(gpio_state, BCM2712FirmwareState,
                             BCM2712_FW_NUM_GPIOS),
        VMSTATE_UINT32_ARRAY(gpio_config, BCM2712FirmwareState,
                             BCM2712_FW_NUM_GPIOS),
        VMSTATE_INT64(rtc_offset, BCM2712FirmwareState),
        VMSTATE_UINT32(rtc_alarm, BCM2712FirmwareState),
        VMSTATE_BOOL(rtc_alarm_enabled, BCM2712FirmwareState),
        VMSTATE_BOOL(rtc_alarm_pending, BCM2712FirmwareState),
        VMSTATE_UINT32(rtc_charge_uv, BCM2712FirmwareState),
        VMSTATE_UINT32_ARRAY(otp, BCM2712FirmwareState, BCM2712_OTP_ROWS),
        VMSTATE_UINT32_ARRAY(otp_mac, BCM2712FirmwareState,
                             BCM2712_OTP_MAC_ROWS),
        VMSTATE_UINT32_ARRAY(otp_priv, BCM2712FirmwareState,
                             BCM2712_OTP_PRIV_ROWS),
        VMSTATE_END_OF_LIST()
    }
};

static void bcm2712_fw_init(Object *obj)
{
    BCM2712FirmwareState *s = BCM2712_FIRMWARE(obj);

    memory_region_init_io(&s->iomem, obj, &bcm2712_fw_ops, s,
                          TYPE_BCM2712_FIRMWARE, 0x10);
    /* Our ops call into bcm2835_mbox, which reads back from iomem */
    s->iomem.disable_reentrancy_guard = true;
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(s), &s->mbox_irq);
    s->rtc_timer = timer_new_ns(rtc_clock, bcm2712_fw_rtc_alarm, s);
    /* for an external boot loop (-action reboot=shutdown): tryboot etc. */
    object_property_add_uint32_ptr(obj, "reboot-flags", &s->reboot_flags,
                                   OBJ_PROP_FLAG_READ);
}

static void bcm2712_fw_finalize(Object *obj)
{
    BCM2712FirmwareState *s = BCM2712_FIRMWARE(obj);

    timer_free(s->rtc_timer);
}

static void bcm2712_fw_realize(DeviceState *dev, Error **errp)
{
    BCM2712FirmwareState *s = BCM2712_FIRMWARE(dev);
    Object *obj;
    struct tm tm;

    obj = object_property_get_link(OBJECT(dev), "fb", &error_abort);
    s->fbdev = BCM2835_FB(obj);
    obj = object_property_get_link(OBJECT(dev), "dma-mr", &error_abort);
    s->dma_mr = MEMORY_REGION(obj);
    address_space_init(&s->dma_as, s->dma_mr, TYPE_BCM2712_FIRMWARE "-dma");

    if (!s->ram_size) {
        s->ram_size = (uint64_t)s->fbdev->vcram_base + s->fbdev->vcram_size;
    }
    /* A Raspberry Pi Ltd OUI, the rest from the serial number */
    if (s->macaddr.a[0] == 0 && s->macaddr.a[1] == 0 &&
        s->macaddr.a[2] == 0) {
        s->macaddr.a[0] = 0x2c;
        s->macaddr.a[1] = 0xcf;
        s->macaddr.a[2] = 0x67;
        s->macaddr.a[3] = s->serial >> 16;
        s->macaddr.a[4] = s->serial >> 8;
        s->macaddr.a[5] = s->serial;
    }
    bcm2712_fw_init_otp(s);
    bcm2712_fw_parse_settings(s);

    /* The PMIC RTC starts as QEMU's RTC (-rtc base=...) */
    qemu_get_timedate(&tm, 0);
    s->rtc_offset = mktimegm(&tm) -
                    qemu_clock_get_ns(rtc_clock) / NANOSECONDS_PER_SECOND;
    s->reboot_flags = 0;
    s->boot_count = 0xff;       /* first reset makes it 0 */
}

static const Property bcm2712_fw_props[] = {
    DEFINE_PROP_UINT32("board-rev", BCM2712FirmwareState, board_rev, 0),
    DEFINE_PROP_STRING("command-line", BCM2712FirmwareState, command_line),
    DEFINE_PROP_UINT64("serial", BCM2712FirmwareState, serial, 0),
    DEFINE_PROP_SIZE("ram-size", BCM2712FirmwareState, ram_size, 0),
    /* 2026-11-26 14:07:21 UTC */
    DEFINE_PROP_UINT32("fw-revision", BCM2712FirmwareState, fw_revision,
                       0x6b083d19),
    /* EEPROM bootloader build time: 2026-11-12 10:42:05 UTC */
    DEFINE_PROP_UINT32("bootloader-timestamp", BCM2712FirmwareState,
                       bootloader_timestamp, 0x6af597fd),
    /* The EEPROM's bootconf.txt ("vcgencmd bootloader_config") */
    DEFINE_PROP_STRING("bootloader-config", BCM2712FirmwareState,
                       bootloader_config),
    /* config.txt settings, key=value per line ("vcgencmd get_config") */
    DEFINE_PROP_STRING("config", BCM2712FirmwareState, config),
    DEFINE_PROP_MACADDR("mac", BCM2712FirmwareState, macaddr),
    DEFINE_PROP_LINK("thermal", BCM2712FirmwareState, thermal,
                     TYPE_BCM2838_THERMAL, Bcm2838ThermalState *),
};

static void bcm2712_fw_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->realize = bcm2712_fw_realize;
    dc->vmsd = &vmstate_bcm2712_fw;
    dc->desc = "Raspberry Pi 5 firmware property interface";
    rc->phases.hold = bcm2712_fw_reset_hold;
    device_class_set_props(dc, bcm2712_fw_props);
}

static const TypeInfo bcm2712_fw_types[] = {
    {
        .name = TYPE_BCM2712_FIRMWARE,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(BCM2712FirmwareState),
        .instance_init = bcm2712_fw_init,
        .instance_finalize = bcm2712_fw_finalize,
        .class_init = bcm2712_fw_class_init,
    },
};

DEFINE_TYPES(bcm2712_fw_types)
