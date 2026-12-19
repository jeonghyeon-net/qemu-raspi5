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
#include "hw/misc/rpi_poe_hat.h"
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
    TAG_GET_POE_HAT_VAL             = 0x00030049,
    TAG_SET_POE_HAT_VAL_OLD         = 0x00030050,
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
    TAG_SET_POE_HAT_VAL             = 0x00038049,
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
 * UART is the 44 MHz a Pi 5 measures (rpi-eeprom#936).
 */
static const struct {
    const char *name;           /* vcgencmd measure_clock name */
    bool on;
    uint32_t rate, max, min;
} bcm2712_fw_clocks[BCM2712_FW_NUM_CLOCKS] = {
    [CLK_EMMC]      = { "emmc",     true,  MHZ(200), MHZ(200), MHZ(200) },
    [CLK_UART]      = { "uart",     true,  MHZ(44), MHZ(44), MHZ(44) },
    [CLK_ARM]       = { "arm",      true,  MHZ(2400), MHZ(2400), MHZ(1500) },
    [CLK_CORE]      = { "core",     true,  MHZ(500), MHZ(910), MHZ(500) },
    [CLK_V3D]       = { "v3d",      true,  MHZ(960), MHZ(960), MHZ(500) },
    [CLK_H264]      = { "h264",     false, 0,        MHZ(500), MHZ(500) },
    [CLK_ISP]       = { "isp",      true,  MHZ(500), MHZ(910), MHZ(500) },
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

/* Voltages, GET_VOLTAGE ids (microvolts); core follows DVFS */
static const uint32_t bcm2712_fw_volts[] = {
    [0] = 0,
    [1] = 0,            /* core: bcm2712_fw_vcore() */
    [2] = 600000,       /* sdram_c */
    [3] = 1100000,      /* sdram_p */
    [4] = 600000,       /* sdram_i */
};

#define TEMP_LIMIT              85000   /* config.txt temp_limit default */

/*
 * Thermal throttling, as a Pi 5 with arm_freq 2400 did it under a 4-core
 * load with the fan stopped: GET_THROTTLED 0x80000 once it read 80 'C,
 * 0x80008 with the ARM measured at 2366, 2311, 2256 MHz while it read
 * 82.3-82.9 'C and back to 0x80000 and 2400 MHz at 81.3-82.3 'C. So the
 * ARM loses about 100 MHz per degree above 82 'C, down to arm_freq_min.
 * At temp_limit (85 'C, the most it may be) the documentation has the
 * ARM and the GPU throttled back: they run at their lowest clock, which
 * GET_THROTTLED reports as capped and throttled (not seen on a board).
 */
#define TEMP_SOFT_LIMIT         80000
#define TEMP_SOFT_THROTTLE      82000
#define SOFT_HZ_PER_MILLIDEGREE 100000

#define THROTTLED_CAPPED        BIT(1)
#define THROTTLED_NOW           BIT(2)
#define THROTTLED_SOFT_LIMIT    BIT(3)
#define THROTTLED_OCCURRED(f)   ((f) << 16)

/* Firmware identity: variant 4 ("start_cd" in Linux's table) as recorded */
#define FW_VARIANT              4
/*
 * The EEPROM release modelled: 2026/09/25 15:59:09, build hash 1accd665...
 * (timestamp 1790351949), the bootloader and firmware of a Pi 5 bought in
 * late 2026.  GET_FIRMWARE_HASH reports only its first word, as a Pi 5
 * does; "vcgencmd bootloader_version" and /chosen/bootloader/version the
 * whole hash.
 */
static const uint32_t bcm2712_fw_hash[5] = {
    0x1accd665, 0x9983613c, 0xd104973c, 0xe2432da1, 0x4f1a7682,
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

/*
 * What the firmware's frequency counters read: 0 for a clock that is off;
 * the pixel clock is the one of the mode the first running pixel valve
 * sends (148.5 MHz for 1080p60, firmware#2028).  The core, ISP and V3D
 * clocks run at their top rate whatever Linux was told: an idle Pi 5
 * measures core 910010752 while clk_summary shows 500 MHz, and with the
 * 2026/09/25 firmware v3d 1150011520 while Linux has V3D runtime-suspended
 * and its clock disabled at 500 MHz (older firmware read 0 then,
 * linux#7348).  The counters, timed by the crystal, read about 12 ppm
 * high (arm 2400028xxx, uart 44000244 on real boards).
 */
static uint32_t bcm2712_fw_clock_max(BCM2712FirmwareState *s, int clk);

static uint32_t bcm2712_fw_clock_measured(BCM2712FirmwareState *s, int clk)
{
    uint64_t rate;

    if (clk == CLK_CORE || clk == CLK_ISP || clk == CLK_V3D) {
        rate = bcm2712_fw_clock_max(s, clk);
        if (clk == CLK_V3D && (s->throttled & THROTTLED_NOW)) {
            rate = bcm2712_fw_clocks[clk].min;  /* the hard limit */
        }
        return rate + rate / 85000;
    }
    if (clk < 0 || !(s->clk_on & BIT(clk))) {
        return 0;
    }
    if (clk == CLK_ARM) {
        rate = bcm2712_firmware_arm_hz(s);
        return rate + rate / 85000;
    }
    if (clk == CLK_PIXEL) {
        BCM2712HVSMode m;

        for (int n = 0; s->hvs && n < BCM2712_HVS_OUTPUTS; n++) {
            if (bcm2712_hvs_output_mode(s->hvs, n, &m)) {
                return MIN(m.pixel_rate, UINT32_MAX);
            }
        }
        return s->clk_rate[clk];
    }
    rate = s->clk_rate[clk];
    return MIN(rate + rate / 85000, UINT32_MAX);
}

/*
 * The firmware converts the AVS monitor's ADC code with a calibration of
 * its own, not the DT "coefficients" Linux uses (-550, 450000): every
 * avs_temp of the 36 public Pi 5 get_config dumps (20793 ... 59262) is
 * round(450002.87 - 549.56457 * code), and a Pi 5 prints temp=51.0'C
 * while Linux reads 50700 (code 726), 50.5'C for 50150 (727).
 */
static int32_t bcm2712_fw_temp_of_code(int64_t code)
{
    return (45000287000LL - 54956457LL * code + 50000) / 100000;
}

static int64_t bcm2712_fw_temp_code(BCM2712FirmwareState *s)
{
    Bcm2838ThermalState *t = s->thermal;

    if (!t || !t->slope) {
        return 736;             /* 45.2 'C to Linux */
    }
    return (bcm2838_thermal_get_temperature(t) - t->offset) / t->slope;
}

static int32_t bcm2712_fw_temperature(BCM2712FirmwareState *s)
{
    return bcm2712_fw_temp_of_code(bcm2712_fw_temp_code(s));
}

/*
 * The boot's temperatures, taken once per boot: the firmware logs
 * "Initial voltage 800000 temp T" and 200 ms later, for the AVS
 * prediction, "AVS pred ... temp A" with A, avs_temp, a code warmer
 * (45523 then 46073 on a Pi 5 rev 1.1).
 */
int32_t bcm2712_firmware_boot_temp(BCM2712FirmwareState *s, bool avs)
{
    if (!s->boot_temp_code) {
        s->boot_temp_code = bcm2712_fw_temp_code(s);
    }
    return bcm2712_fw_temp_of_code(s->boot_temp_code - avs);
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
        *out = s->rtc_battery_uv;       /* 0: no battery on J5 */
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

/*
 * The QR code printed on the board, programmed in the factory into OTP rows
 * 109-114 C40-encoded (Data Matrix: 3 = space, 4-13 = 0-9, 14-39 = A-Z;
 * three characters per 16-bit word, 1600 * c1 + 40 * c2 + c3 + 1), two
 * words per row, the first in the low half, left-padded with '0' to whole
 * words.  A Pi 5's rows 19a519a6 19ab520e 26522da9 0 0 0 decode to
 * "001000911006384215" (rpi-eeprom#797), and its QrCode prints as 16
 * digits starting 10009110 (utils#230).  Here: 10009110 and the low 8
 * decimal digits of the serial number.
 */
static void bcm2712_fw_init_duid(BCM2712FirmwareState *s)
{
    /* 16 digits, padded to 18 */
    g_autofree char *qr = g_strdup_printf("0010009110%08u",
                                          (uint32_t)(s->serial % 100000000));
    size_t n = strlen(qr) / 3;

    memset(&s->otp[BCM2712_OTP_ROW_DUID], 0,
           BCM2712_OTP_DUID_ROWS * sizeof(uint32_t));
    for (size_t w = 0; w < n && w < 2 * BCM2712_OTP_DUID_ROWS; w++) {
        uint32_t v = 1;

        for (int i = 0; i < 3; i++) {
            char c = qr[3 * w + i];

            v += (c == ' ' ? 3 : g_ascii_isdigit(c) ? c - '0' + 4 :
                  c - 'A' + 14) * (i == 0 ? 1600 : i == 1 ? 40 : 1);
        }
        s->otp[BCM2712_OTP_ROW_DUID + w / 2] |= v << (w & 1 ? 16 : 0);
    }
}

void bcm2712_firmware_bootloader_hash(char buf[41])
{
    for (int i = 0; i < ARRAY_SIZE(bcm2712_fw_hash); i++) {
        snprintf(buf + 8 * i, 9, "%08x", bcm2712_fw_hash[i]);
    }
}

const char *bcm2712_firmware_bootloader_config(BCM2712FirmwareState *s)
{
    return s->bootloader_config ?: BCM2712_FW_DEFAULT_BOOTCONF;
}

void bcm2712_firmware_duid(BCM2712FirmwareState *s,
                           char buf[BCM2712_DUID_MAX])
{
    size_t len = 0, skip;

    for (int w = 0; w < 2 * BCM2712_OTP_DUID_ROWS; w++) {
        uint32_t v = extract32(s->otp[BCM2712_OTP_ROW_DUID + w / 2],
                               w & 1 ? 16 : 0, 16);

        if (!v) {
            break;
        }
        v--;
        for (int i = 0; i < 3; i++) {
            uint32_t c = i == 0 ? v / 1600 : i == 1 ? v / 40 % 40 : v % 40;

            buf[len++] = c == 3 ? ' ' : c >= 4 && c <= 13 ? '0' + c - 4 :
                         c >= 14 && c <= 39 ? 'A' + c - 14 : '?';
        }
    }
    buf[len] = 0;
    /* without the padding */
    skip = strspn(buf, "0");
    memmove(buf, buf + skip, len - skip + 1);
}

static void bcm2712_fw_init_otp(BCM2712FirmwareState *s)
{
    const uint8_t *m = s->macaddr.a;

    memset(s->otp, 0, sizeof(s->otp));
    s->otp[BCM2712_OTP_ROW_SERIAL] = (uint32_t)s->serial;
    s->otp[BCM2712_OTP_ROW_SERIAL_HI] = s->serial >> 32;
    s->otp[BCM2712_OTP_ROW_REV] = s->board_rev;
    s->otp[BCM2712_OTP_ROW_BOARDREV_EXT] = 0;
    /* rows a Pi 5 has programmed (rpi-eeprom#797) */
    s->otp[22] = s->otp[23] = 0x0000000a;
    s->otp[29] = 0x00009400;
    s->otp[30] = 0x0000b900;
    s->otp[36] = 0x00000007;
    /* Ethernet MAC: high 4 bytes in the second row, low 2 in the first */
    s->otp_mac[0] = (m[4] << 24) | (m[5] << 16);
    s->otp_mac[1] = ldl_be_p(m);
    /* Wi-Fi and Bluetooth MACs follow the Ethernet one */
    s->otp_mac[2] = (m[4] << 24) | ((m[5] + 1) & 0xff) << 16;
    s->otp_mac[3] = ldl_be_p(m);
    s->otp_mac[4] = (m[4] << 24) | ((m[5] + 2) & 0xff) << 16;
    s->otp_mac[5] = ldl_be_p(m);
    memcpy(&s->otp[BCM2712_OTP_ROW_MAC], s->otp_mac, sizeof(s->otp_mac));
    bcm2712_fw_init_duid(s);
    memset(s->otp_priv, 0, sizeof(s->otp_priv));
}

/* ---------------------------------------------------------------------- */
/* vcgencmd */

/*
 * The answers follow what Pi 5 boards print (vcgencmd output pasted in
 * raspberrypi/{linux,firmware,rpi-eeprom,utils,documentation} issues and
 * the forums); where no capture is known the format is the closest one
 * of an older Pi or of the tool that parses it, as noted per command.
 */

/*
 * A command the firmware has no handler for, or bad arguments: the Pi 5
 * firmware answers -1 in the status word (vcgencmd prints
 * "vc_gencmd_read_response returned -1" and exits with 255).
 */
#define GENCMD_ERROR            (-1)

static int32_t bcm2712_fw_gencmd_error(GString *out, int code,
                                       const char *msg)
{
    g_string_truncate(out, 0);
    g_string_append_printf(out, "error=%d error_msg=\"%s\"", code, msg);
    return GENCMD_ERROR;
}

static int32_t bcm2712_fw_bad_args(GString *out)
{
    return bcm2712_fw_gencmd_error(out, 2, "Invalid arguments");
}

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

/* A board revision 1.1 or later (the D0 boards and the 16 GB one) */
static bool bcm2712_fw_rev_1_1(BCM2712FirmwareState *s)
{
    return (s->board_rev & 0xf) >= 1;
}

/*
 * A number as the firmware's gencmd handlers read one: strtoul(str, NULL,
 * 0) with a 32-bit long, given back with %d ("abc" is 0, "4abc" 4, "010"
 * 8, "-1" and anything above 0xffffffff -1), as a Pi 5 answers
 * "read_ring_osc abc" / "readmr 4294967301".
 */
static int32_t bcm2712_fw_atoi(const char *str)
{
    const char *end;
    unsigned int v;

    qemu_strtoui(str, &end, 0, &v);
    return (int32_t)v;
}

int64_t bcm2712_firmware_setting(BCM2712FirmwareState *s, const char *key,
                                 int64_t dflt)
{
    for (gint i = s->settings ? s->settings->len - 2 : -1; i >= 0; i -= 2) {
        if (!strcmp(g_ptr_array_index(s->settings, i), key)) {
            return bcm2712_fw_atoi(g_ptr_array_index(s->settings, i + 1));
        }
    }
    return dflt;
}

/* A config.txt setting in MHz, within what the firmware accepts */
static uint32_t bcm2712_fw_setting_mhz(BCM2712FirmwareState *s,
                                       const char *key, uint32_t dflt)
{
    int64_t n = bcm2712_firmware_setting(s, key, -1);

    return n >= 100 && n <= 4000 ? MHZ(n) : dflt;
}

/*
 * The clock's top rate: the 2026 firmware lets V3D run at 1150 MHz on
 * revision 1.1 boards ("v3d_freq=1150" in their get_config dumps); the
 * ARM's follows arm_freq, which is how a Pi 5 is overclocked (cpufreq
 * then offers up to 2.8 GHz with arm_freq=2800).
 */
static uint32_t bcm2712_fw_clock_max(BCM2712FirmwareState *s, int clk)
{
    if (clk == CLK_V3D && bcm2712_fw_rev_1_1(s)) {
        return MHZ(1150);
    }
    if (clk == CLK_ARM) {
        return MAX(bcm2712_fw_setting_mhz(s, "arm_freq",
                                          bcm2712_fw_clocks[clk].max),
                   bcm2712_fw_clocks[clk].min);
    }
    return bcm2712_fw_clocks[clk].max;
}

/*
 * AVS, as a Pi 5 logs it ("avs_2712: AVS pred 8974 897400 temp 46073",
 * "over-voltage idle: 0 avs: 137400 delta: 50000"): vpred is the core
 * voltage, in 0.1 mV, the chip's ring oscillators predict it needs at the
 * 2.4 GHz turbo clock, over_voltage_avs that voltage above 760 mV (true of
 * all 36 public get_config dumps).
 */
#define AVS_VPRED               BCM2712_FW_AVS_VPRED
#define AVS_BASE_UV             760000
#define AVS_TURBO_MHZ           2400

static int32_t bcm2712_fw_avs_offset(void)
{
    return AVS_VPRED * 100 - AVS_BASE_UV;
}

/*
 * VDD_CORE follows the ARM clock (DVFS): the predicted voltage at 2.4 GHz
 * plus over_voltage_delta, 14.7 mV more per 100 MHz above that (less
 * below), not under the 0.75 V idle voltage (plus over_voltage_idle) nor
 * over the 1.0 V the firmware allows.  An idle 2026 Pi 5 reads 0.7500 V
 * at 1.5 GHz and 0.8663 V at 2.4 GHz (firmware#2028); one predicting
 * 9348 read 0.8021 V at 1.5 GHz (DietPi#6676), which gives the slope;
 * arm_freq=2800 with over_voltage_delta=50000 reads 1.0000 V on the
 * reference board, as arm_freq=3200 with 500000 does (firmware#1876).
 */
#define VCORE_UV_PER_MHZ        147
#define VCORE_IDLE_UV           750000
#define VCORE_MAX_UV            1000000

static uint32_t bcm2712_fw_vcore_at(BCM2712FirmwareState *s, uint64_t hz)
{
    int64_t uv = AVS_VPRED * 100 +
                 bcm2712_firmware_setting(s, "over_voltage_delta", 0) +
                 ((int64_t)(hz / MHZ(1)) - AVS_TURBO_MHZ) * VCORE_UV_PER_MHZ;

    uv = MAX(uv, VCORE_IDLE_UV +
                 bcm2712_firmware_setting(s, "over_voltage_idle", 0));
    return MIN(MAX(uv, 0), VCORE_MAX_UV);
}

static uint32_t bcm2712_fw_vcore(BCM2712FirmwareState *s)
{
    return bcm2712_fw_vcore_at(s, bcm2712_firmware_arm_hz(s));
}

uint32_t bcm2712_firmware_vcore(BCM2712FirmwareState *s)
{
    return bcm2712_fw_vcore(s);
}

/*
 * VDD_CORE current, microamps: a floor plus a part following voltage
 * times clock, through an idle Pi 5 at 0.72 V and 1.5 GHz drawing
 * 0.714 A (pmic_read_adc gist) and the reference board at 1.0 V and
 * 2.8 GHz drawing 1.09-1.18 A.
 */
static uint32_t bcm2712_fw_vcore_ua(BCM2712FirmwareState *s)
{
    return 440000 + (uint64_t)bcm2712_fw_vcore(s) *
                    (bcm2712_firmware_arm_hz(s) / MHZ(1)) * 2535 / 10000000;
}

/* ...and with what the cores draw at work, as the board model has it */
static uint32_t bcm2712_fw_vcore_load_ua(BCM2712FirmwareState *s)
{
    return bcm2712_fw_vcore_ua(s) +
           (uint64_t)s->arm_load_uw * 1000000 / MAX(bcm2712_fw_vcore(s), 1);
}

/*
 * The ARM clock as the cores run it: the rate set, unless the firmware
 * throttles them below it
 */
uint32_t bcm2712_firmware_arm_hz(BCM2712FirmwareState *s)
{
    return MIN(s->clk_rate[CLK_ARM], s->arm_cap);
}

/*
 * The firmware watches the temperature, which it reads on its own scale,
 * as the board model updates it: soft limit and temp_limit as above.
 * Bits 0-3 of GET_THROTTLED are the state now, 16-19 what has happened
 * since the board booted.
 */
void bcm2712_firmware_thermal_update(BCM2712FirmwareState *s,
                                     uint32_t arm_load_uw)
{
    int64_t t = bcm2712_fw_temperature(s);
    int64_t limit = MIN(bcm2712_firmware_setting(s, "temp_limit",
                                                 TEMP_LIMIT / 1000), 85) * 1000;
    int64_t max = bcm2712_fw_clock_max(s, CLK_ARM);
    int64_t min = bcm2712_fw_clocks[CLK_ARM].min;
    int64_t cap = max;
    uint32_t now = 0;

    s->arm_load_uw = arm_load_uw;
    if (t > TEMP_SOFT_THROTTLE) {
        cap = MAX(max - (t - TEMP_SOFT_THROTTLE) * SOFT_HZ_PER_MILLIDEGREE,
                  min);
        now |= THROTTLED_SOFT_LIMIT;
    }
    if (t >= limit) {
        cap = min;
        now |= THROTTLED_CAPPED | THROTTLED_NOW;
    }
    if (cap != s->arm_cap) {
        trace_bcm2712_fw_throttle(t, cap);
    }
    s->arm_cap = cap;
    s->throttled = (s->throttled & THROTTLED_OCCURRED(0xf)) | now |
                   THROTTLED_OCCURRED(now);
    if (t >= TEMP_SOFT_LIMIT) {
        s->throttled |= THROTTLED_OCCURRED(THROTTLED_SOFT_LIMIT);
    }
}

/*
 * config.txt as the boot loader evaluated it: the "config" property, one
 * key=value per line (dtoverlay/dtparam lines are not settings), parsed
 * into key, value, key, value...; a later line overrides an earlier one.
 */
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

/*
 * The settings the Pi 5 firmware knows, as "vcgencmd get_config NAME"
 * answers for each name of the Pi 4 firmware's table (start4.elf) and of
 * the Pi 5 documentation on a Pi 5 with the 2026/09/25 EEPROM: any other
 * name "is unknown" and its config.txt line is ignored (gpu_mem*,
 * initramfs, start_file, psu_max_current, dtoverlay...).
 */
static const char *const bcm2712_fw_int_names[] = {
    "arm_64bit", "arm_boost", "arm_control", "arm_freq", "arm_freq_min",
    "arm_peri_high", "audio_pwm_mode", "auto_initramfs", "avoid_warnings",
    "avs_disable", "avs_temp", "awb_auto_is_greyworld", "boot_delay",
    "boot_delay_ms", "boot_partition", "boot_signing_key0",
    "boot_signing_key1", "boot_signing_key2", "boot_signing_key3", "bootvar0",
    "camera_auto_detect", "config_hdmi_boost", "config_hdmi_preemphasis",
    "core_freq", "core_freq_fixed", "core_freq_min", "desired_osc_freq",
    "desired_osc_freq2", "desired_osc_freq_boost", "device_tree_address",
    "device_tree_end", "disable_audio_dither", "disable_auto_turbo",
    "disable_camera_led", "disable_commandline_tags", "disable_fw_kms_setup",
    "disable_l2cache", "disable_overscan", "disable_poe_fan",
    "disable_splash", "disable_touchscreen", "display_auto_detect",
    "display_default_lcd", "display_hdmi_rotate", "display_lcd_rotate",
    "display_rotate", "dispmanx_lbm_max", "dispmanx_offline", "dphy_params",
    "dphy_params_current", "dpi_group", "dpi_mode", "dpi_output_format",
    "dtdebug", "dvfs", "enable_audio_dither", "enable_dpi_lcd", "enable_gic",
    "enable_hdmi_status", "enable_jtag_gpio", "enable_l2cache_writealloc",
    "enable_rp1_uart", "enable_tvout", "enable_uart",
    "extra_transpose_buffer", "fake_vsync_isr", "force_board_rev",
    "force_board_rev_ext", "force_core", "force_eeprom_read",
    "force_ethernet_phy_address", "force_hdmi_open", "force_pvt",
    "force_pwm_open", "force_serial_number", "force_turbo",
    "framebuffer_align", "framebuffer_aspect", "framebuffer_depth",
    "framebuffer_height", "framebuffer_ignore_alpha", "framebuffer_priority",
    "framebuffer_swap", "framebuffer_width", "gpu_freq", "gpu_freq_min",
    "h264_freq", "h264_freq_min", "hdmi_audio_config", "hdmi_blanking",
    "hdmi_channel_map", "hdmi_clock_change_limit", "hdmi_clock_change_rate",
    "hdmi_dma_waits", "hdmi_enable_4kp60", "hdmi_force_edid_3d",
    "hdmi_force_rb2", "hdmi_ignore_cec", "hdmi_ignore_edid_3d",
    "hdmi_preferred_port", "hdmi_safe", "hdmi_samples_limit",
    "hdmi_stream_channels", "hdmi_test", "hdmi_wifi_pixel_freq_adj",
    "hevc_freq", "hevc_freq_min", "hvs_gamma_test", "hvs_priority",
    "hvs_set_dither", "hvs_swap_red_blue", "ignore_lcd",
    "imx477_fstrobe_cont_trig", "imx477_fstrobe_delay",
    "imx477_fstrobe_enable", "imx477_fstrobe_stills_only",
    "imx477_fstrobe_width", "imx477_hsync_polarity", "imx477_hsync_width",
    "imx477_hv_sync_enable", "imx477_vsync_polarity", "imx477_vsync_width",
    "init_uart_baud", "init_uart_clock", "initial_turbo", "isp_freq",
    "isp_freq_min", "isp_use_vpu0", "kernel_address", "kernel_old",
    "kernel_watchdog_partition", "kernel_watchdog_timeout", "lcd_framerate",
    "lcd_rotate", "legacy_mapping", "lock_device_key_write",
    "lock_device_private_key", "logging_level", "mask_gpu_interrupt0",
    "mask_gpu_interrupt1", "max_clock_drift", "max_clock_drift_rate",
    "max_framebuffer_height", "max_framebuffer_width", "max_framebuffers",
    "max_pll_freq", "min_core_voltage", "never_over_voltage",
    "num_stream_blocks", "osc_debug", "otg_mode", "ov5647_acls",
    "over_voltage", "over_voltage_avs", "over_voltage_avs_boost",
    "over_voltage_delta", "over_voltage_idle", "over_voltage_min",
    "over_voltage_sdram", "over_voltage_sdram_c", "over_voltage_sdram_c_min",
    "over_voltage_sdram_i", "over_voltage_sdram_i_min",
    "over_voltage_sdram_min", "over_voltage_sdram_p",
    "over_voltage_sdram_p_min", "overscan_bottom", "overscan_left",
    "overscan_right", "overscan_scale", "overscan_top", "pause_burst_frames",
    "pciex4_reset", "pmic_override", "pmic_turbo_threshold",
    "power_force_3v3_pwm", "program_batch_num", "program_board_rev",
    "program_emmc_boot", "program_gpio_bootmode", "program_mfgtest_fail",
    "program_rpiboot_gpio", "program_sdhost_use_dma", "program_serial_number",
    "program_serial_random", "program_usb_boot_mode",
    "program_usb_boot_timeout", "pwm_mode_pwm", "pwm_sample_bits",
    "ramfsaddr", "recovery_mode", "reduced_axi", "refresh_change",
    "remote_gpu_mem", "safe_mode_gpio", "scaling_kernel", "sdram_freq",
    "sdram_freq_min", "sdram_schmoo", "sdtv_aspect",
    "sdtv_disable_colourburst", "sdtv_mode", "second_boot", "sha256",
    "temp_limit", "temp_soft_limit", "test_mode", "total_mem",
    "upstream_kernel", "usb_max_current_enable", "usb_mdio", "v3d_freq",
    "v3d_freq_min", "v3d_limiter", "vd_isp_disable", "vd_min_images",
    "vd_use_vpu0", "vl805_no_spi", "vpred", "vpred_max", "xosc_bias"
};

static const char *const bcm2712_fw_str_names[] = {
    "cec_osd_name", "cmdline", "decode_0001", "decode_DDP", "decode_DTS",
    "decode_MPG2", "decode_WVC1", "device_tree", "dpi_timings",
    "force_mac_address", "kernel", "os_prefix", "overlay_prefix", "pin_test",
    "program_mac_address", "ramfsfile", "vcos_logging_level",
    "vl805_hub2_file", "vl805_mcu_file"
};

/*
 * Per HDMI port: "name:0" and "name:1" (a bare name in config.txt sets
 * port 0); not readable one by one ("hdmi_group:0 is unknown")
 */
#define BCM2712_FW_HDMI_PORTS   2

static const char *const bcm2712_fw_hdmi_int_names[] = {
    "avoid_edid_fuzzy_match", "edid_content_type", "hdmi_deep_color",
    "hdmi_drive", "hdmi_edid_file", "hdmi_force_cec_address",
    "hdmi_force_edid_audio", "hdmi_force_hotplug", "hdmi_force_mode",
    "hdmi_group", "hdmi_ignore_cec_init", "hdmi_ignore_edid",
    "hdmi_ignore_edid_audio", "hdmi_ignore_hotplug", "hdmi_mai_thresh",
    "hdmi_mode", "hdmi_muting", "hdmi_pixel_clock_type",
    "hdmi_pixel_encoding", "hdmi_pixel_freq_limit",
    "hdmi_pixel_freq_limit_min", "imx477_trigger_mode"
};

static const char *const bcm2712_fw_hdmi_str_names[] = {
    "hdmi_cvt", "hdmi_edid_filename", "hdmi_timings"
};

typedef enum {
    SETTING_UNKNOWN,
    SETTING_INT,
    SETTING_STR,
} SettingKind;

static bool bcm2712_fw_name_in(const char *const *names, size_t n,
                               const char *name, size_t len)
{
    for (size_t i = 0; i < n; i++) {
        if (!strncmp(names[i], name, len) && !names[i][len]) {
            return true;
        }
    }
    return false;
}

/*
 * The kind of config.txt key @key, and in @name the name it is listed
 * under ("hdmi_group" -> "hdmi_group:0")
 */
static SettingKind bcm2712_fw_setting_kind(const char *key, char **name)
{
    const char *colon = strchr(key, ':');
    size_t len = colon ? colon - key : strlen(key);
    int port = 0;

    if (!colon &&
        bcm2712_fw_name_in(bcm2712_fw_int_names,
                           ARRAY_SIZE(bcm2712_fw_int_names), key, len)) {
        *name = g_strdup(key);
        return SETTING_INT;
    }
    if (!colon &&
        bcm2712_fw_name_in(bcm2712_fw_str_names,
                           ARRAY_SIZE(bcm2712_fw_str_names), key, len)) {
        *name = g_strdup(key);
        return SETTING_STR;
    }
    if (colon && (qemu_strtoi(colon + 1, NULL, 10, &port) ||
                  port < 0 || port >= BCM2712_FW_HDMI_PORTS)) {
        return SETTING_UNKNOWN;
    }
    *name = g_strdup_printf("%.*s:%d", (int)len, key, port);
    if (bcm2712_fw_name_in(bcm2712_fw_hdmi_int_names,
                           ARRAY_SIZE(bcm2712_fw_hdmi_int_names), key, len)) {
        return SETTING_INT;
    }
    if (bcm2712_fw_name_in(bcm2712_fw_hdmi_str_names,
                           ARRAY_SIZE(bcm2712_fw_hdmi_str_names), key, len)) {
        return SETTING_STR;
    }
    g_free(*name);
    *name = NULL;
    return SETTING_UNKNOWN;
}

/* Integer settings: values above 0xffff are printed in hex */
static char *bcm2712_fw_fmt_int(int64_t v)
{
    return v > 0xffff ? g_strdup_printf("0x%" PRIx64, v) :
                        g_strdup_printf("%" PRId64, v);
}

/*
 * The integer settings that are not 0 without a config.txt line, as Pi 5
 * firmware 2024-2026 lists them (raspinfo dumps in raspberrypi/linux#6035,
 * #7688, PiGPIO.jl#24; the reference board)
 */
static void bcm2712_fw_int_defaults(BCM2712FirmwareState *s, GTree *t)
{
    const struct {
        const char *name;
        int64_t value;
    } ints[] = {
        { "arm_64bit", 1 },
        { "arm_freq", bcm2712_fw_clock_max(s, CLK_ARM) / MHZ(1) },
        { "arm_freq_min", bcm2712_fw_clocks[CLK_ARM].min / MHZ(1) },
        { "arm_peri_high", 1 },
        { "audio_pwm_mode", 2 },
        /* the AVS monitor's temperature reading at boot */
        { "avs_temp", bcm2712_firmware_boot_temp(s, true) },
        { "camera_auto_detect", -1 },
        { "core_freq", bcm2712_fw_clocks[CLK_CORE].max / MHZ(1) },
        { "core_freq_min", bcm2712_fw_clocks[CLK_CORE].min / MHZ(1) },
        { "disable_commandline_tags", 2 },
        { "disable_l2cache", 1 },
        { "display_default_lcd", -1 },
        { "display_hdmi_rotate", -1 },
        { "display_lcd_rotate", -1 },
        { "dvfs", 4 },
        { "enable_gic", 1 },
        { "force_eeprom_read", 1 },
        { "force_ethernet_phy_address", -1 },
        { "force_pwm_open", 1 },
        { "framebuffer_depth", 16 },
        { "framebuffer_ignore_alpha", 1 },
        { "framebuffer_swap", 1 },
        { "gpu_freq_min", 500 },
        { "hdmi_enable_4kp60", 1 },
        { "hevc_freq", bcm2712_fw_clocks[CLK_HEVC].max / MHZ(1) },
        { "hevc_freq_min", bcm2712_fw_clocks[CLK_HEVC].min / MHZ(1) },
        { "ignore_lcd", -1 },
        { "init_uart_clock", 48000000 },
        { "initial_turbo", 60 },
        { "isp_freq", bcm2712_fw_clocks[CLK_ISP].max / MHZ(1) },
        { "isp_freq_min", bcm2712_fw_clocks[CLK_ISP].min / MHZ(1) },
        { "mask_gpu_interrupt1", 16418 },
        { "max_framebuffers", 1 },
        { "over_voltage_avs", bcm2712_fw_avs_offset() },
        { "pause_burst_frames", 1 },
        { "pciex4_reset", 1 },
        /* 1500 on revision 1.1 boards, 600 on the first ones */
        { "pmic_turbo_threshold", bcm2712_fw_rev_1_1(s) ? 1500 : 600 },
        { "program_serial_random", 1 },
        { "total_mem", bcm2712_fw_total_mem_mb(s) },
        /* the 5 A supply's USB-PD offer lifts the USB current limit */
        { "usb_max_current_enable", 1 },
        { "v3d_freq", bcm2712_fw_clock_max(s, CLK_V3D) / MHZ(1) },
        { "v3d_freq_min", bcm2712_fw_clocks[CLK_V3D].min / MHZ(1) },
        { "vpred", AVS_VPRED },
        { "vpred_max", AVS_VPRED },
    };

    for (int i = 0; i < ARRAY_SIZE(ints); i++) {
        g_tree_insert(t, g_strdup(ints[i].name),
                      bcm2712_fw_fmt_int(ints[i].value));
    }
}

static void bcm2712_fw_str_defaults(GTree *t)
{
    static const char *const strs[][2] = {
        { "device_tree", "-" },
        { "overlay_prefix", "overlays/" },
    };

    for (int i = 0; i < ARRAY_SIZE(strs); i++) {
        g_tree_insert(t, g_strdup(strs[i][0]), g_strdup(strs[i][1]));
    }
}

typedef struct ConfigPrint {
    GString *out;
    bool ints;
    bool hdmi;                  /* this pass prints the "name:N" ones */
} ConfigPrint;

/*
 * "get_config int" lists the integers that are not 0, "get_config str"
 * the strings that are not empty and every per-port one; each sorted by
 * name (strcmp), the per-port ones after the others.
 */
static gboolean bcm2712_fw_config_line(gpointer key, gpointer value,
                                       gpointer opaque)
{
    ConfigPrint *p = opaque;
    bool hdmi = strchr(key, ':');

    if (hdmi == p->hdmi &&
        (p->ints ? strcmp(value, "0") : hdmi || *(char *)value)) {
        g_string_append_printf(p->out, "%s%s=%s", p->out->len ? "\n" : "",
                               (char *)key, (char *)value);
    }
    return false;
}

/*
 * "get_config int|str|NAME": with no name, the usage; an unknown or
 * per-port name "is unknown"
 */
static int32_t bcm2712_fw_config(BCM2712FirmwareState *s, GString *out,
                                 int argc, char **argv)
{
    g_autoptr(GTree) ints = g_tree_new_full((GCompareDataFunc)strcmp, NULL,
                                            g_free, g_free);
    g_autoptr(GTree) strs = g_tree_new_full((GCompareDataFunc)strcmp, NULL,
                                            g_free, g_free);
    const char *name = argc > 1 ? argv[1] : NULL;
    const char *v;

    if (!name) {
        g_string_append(out, "get_config [config|int|str]");
        return 0;
    }
    bcm2712_fw_int_defaults(s, ints);
    bcm2712_fw_str_defaults(strs);
    for (int i = 0; i < BCM2712_FW_HDMI_PORTS; i++) {
        for (int j = 0; j < ARRAY_SIZE(bcm2712_fw_hdmi_str_names); j++) {
            g_tree_insert(strs, g_strdup_printf("%s:%d",
                                                bcm2712_fw_hdmi_str_names[j],
                                                i), g_strdup(""));
        }
        g_tree_insert(ints, g_strdup_printf("hdmi_force_cec_address:%d", i),
                      g_strdup("65535"));
    }
    /* config.txt overrides the defaults, by kind of setting */
    for (guint i = 0; s->settings && i < s->settings->len; i += 2) {
        char *key = NULL;

        v = g_ptr_array_index(s->settings, i + 1);
        switch (bcm2712_fw_setting_kind(g_ptr_array_index(s->settings, i),
                                        &key)) {
        case SETTING_INT:
            g_tree_insert(ints, key, bcm2712_fw_fmt_int(bcm2712_fw_atoi(v)));
            break;
        case SETTING_STR:
            g_tree_insert(strs, key, g_strdup(v));
            break;
        default:
            break;
        }
    }
    if (!strcmp(name, "int") || !strcmp(name, "str")) {
        ConfigPrint p = { .out = out, .ints = !strcmp(name, "int") };
        GTree *t = p.ints ? ints : strs;

        g_tree_foreach(t, bcm2712_fw_config_line, &p);
        p.hdmi = true;
        g_tree_foreach(t, bcm2712_fw_config_line, &p);
        return 0;
    }
    if (bcm2712_fw_name_in(bcm2712_fw_int_names,
                           ARRAY_SIZE(bcm2712_fw_int_names),
                           name, strlen(name))) {
        v = g_tree_lookup(ints, name) ?: "0";
    } else if (bcm2712_fw_name_in(bcm2712_fw_str_names,
                                  ARRAY_SIZE(bcm2712_fw_str_names),
                                  name, strlen(name))) {
        v = g_tree_lookup(strs, name) ?: "";
    } else {
        g_string_append_printf(out, "%s is unknown", name);
        return 0;
    }
    g_string_append_printf(out, "%s=%s", name, v);
    return 0;
}

/*
 * PMIC ADC channels as "vcgencmd pmic_read_adc" lists them (Pi 5 doc),
 * in units of 10 nA / 10 nV as it prints them, read on the reference
 * board idle; VDD_CORE follows the model above.
 */
enum { ADC_VDD_CORE_A = 7, ADC_VDD_CORE_V = 19 };
static const struct {
    const char *name;
    bool volt;
    int chan;
    uint32_t value;
} bcm2712_fw_pmic_adc[] = {
    { "3V7_WL_SW_A", false, 0,  10540040 },
    { "3V3_SYS_A",   false, 1,  10832820 },
    { "1V8_SYS_A",   false, 2,  15419700 },
    { "DDR_VDD2_A",  false, 3,  487965 },
    { "DDR_VDDQ_A",  false, 4,  0 },
    { "1V1_SYS_A",   false, 5,  18445080 },
    { "0V8_SW_A",    false, 6,  27228450 },
    { "VDD_CORE_A",  false, 7,  0 },
    { "3V3_DAC_A",   false, 17, 97680 },
    { "3V3_ADC_A",   false, 18, 61050 },
    { "0V8_AON_A",   false, 16, 366300 },
    { "HDMI_A",      false, 22, 1758240 },
    { "3V7_WL_SW_V", true,  8,  370348800 },
    { "3V3_SYS_V",   true,  9,  331931300 },
    { "1V8_SYS_V",   true,  10, 182124300 },
    { "DDR_VDD2_V",  true,  11, 110805800 },
    { "DDR_VDDQ_V",  true,  12, 60769170 },
    { "1V1_SYS_V",   true,  13, 110476100 },
    { "0V8_SW_V",    true,  14, 79963290 },
    { "VDD_CORE_V",  true,  15, 0 },
    { "3V3_DAC_V",   true,  20, 331501500 },
    { "3V3_ADC_V",   true,  21, 331501500 },
    { "0V8_AON_V",   true,  19, 80117140 },
    { "HDMI_V",      true,  23, 509200000 },
    { "EXT5V_V",     true,  24, 509200000 },
    { "BATT_V",      true,  25, 598290 },
};

/*
 * VDD_CORE as the ADC reads it: a little above the set point (1.0006 to
 * 1.0020 V for 1.0 V), in steps of 268.6203 uV (1.00061, 1.00087800...),
 * its current in steps of 8.93 mA (1.08946, 1.12518 A...).
 */
static uint64_t bcm2712_fw_adc_step(uint64_t v, uint64_t step, uint64_t div)
{
    return (v * div + step / 2) / step * step / div;
}

static void bcm2712_fw_pmic_line(BCM2712FirmwareState *s, GString *out, int i)
{
    uint64_t v = bcm2712_fw_pmic_adc[i].value;

    if (i == ADC_VDD_CORE_V) {
        v = bcm2712_fw_adc_step(bcm2712_fw_vcore(s) + 1330, 2686203, 10000) *
            100;
    } else if (i == ADC_VDD_CORE_A) {
        v = bcm2712_fw_adc_step(bcm2712_fw_vcore_load_ua(s), 8930, 1) * 100;
    }
    g_string_append_printf(out, "%s%12s %s(%d)=", out->len ? "\n" : "",
                           bcm2712_fw_pmic_adc[i].name,
                           bcm2712_fw_pmic_adc[i].volt ? "volt" : "current",
                           bcm2712_fw_pmic_adc[i].chan);
    bcm2712_fw_fmt_fixed(out, v, 100000000, 8);
    g_string_append_c(out, bcm2712_fw_pmic_adc[i].volt ? 'V' : 'A');
}

static void bcm2712_fw_date(GString *out, uint32_t when)
{
    time_t t = when;
    struct tm tm;
    char date[32];

    gmtime_r(&t, &tm);
    strftime(date, sizeof(date), "%Y/%m/%d %H:%M:%S", &tm);
    g_string_append(out, date);
}

/* ---------------------------------------------------------------------- */
/* The commands "vcgencmd commands" lists on a Pi 5 */

typedef int32_t GencmdFn(BCM2712FirmwareState *s, GString *out,
                         int argc, char **argv);

static int32_t gencmd_commands(BCM2712FirmwareState *s, GString *out,
                               int argc, char **argv);

/*
 * "vcgencmd version": the Pi 5 firmware is in the EEPROM with the boot
 * loader, so it has the boot loader's date and the first 8 digits of its
 * hash (the date line ends in a space).
 */
static int32_t gencmd_version(BCM2712FirmwareState *s, GString *out,
                              int argc, char **argv)
{
    bcm2712_fw_date(out, s->fw_revision);
    g_string_append_c(out, ' ');
    g_string_append_printf(out, "\nCopyright (c) 2012 Broadcom\n"
                           "version %08x (release) (embedded)",
                           bcm2712_fw_hash[0]);
    return 0;
}

/* rpi-eeprom#930 */
static int32_t gencmd_bootloader_version(BCM2712FirmwareState *s,
                                         GString *out, int argc, char **argv)
{
    bcm2712_fw_date(out, s->bootloader_timestamp);
    g_string_append(out, "\nversion ");
    for (int i = 0; i < ARRAY_SIZE(bcm2712_fw_hash); i++) {
        g_string_append_printf(out, "%08x", bcm2712_fw_hash[i]);
    }
    g_string_append_printf(out, " (release)\ntimestamp %u\nupdate-time %u\n"
                           "capabilities 0x0000007f\n",
                           s->bootloader_timestamp,
                           s->bootloader_update_time ?:
                           s->bootloader_timestamp);
    return 0;
}

static int32_t gencmd_bootloader_config(BCM2712FirmwareState *s,
                                        GString *out, int argc, char **argv)
{
    g_autofree char *cfg = g_strdup(bcm2712_firmware_bootloader_config(s));

    /* ends with an empty line, as a Pi 5's */
    g_string_append(out, g_strchomp(cfg));
    g_string_append_c(out, '\n');
    return 0;
}

/* Accepted, no output (no Pi 5 capture of these) */
static int32_t gencmd_nothing(BCM2712FirmwareState *s, GString *out,
                              int argc, char **argv)
{
    return 0;
}

/*
 * The VideoCore has no codecs on the Pi 5 (HEVC is a separate block
 * Linux drives): every name, even an unknown one, reads "NAME=disabled"
 * (forum t=361671).
 */
static int32_t gencmd_codec_enabled(BCM2712FirmwareState *s, GString *out,
                                    int argc, char **argv)
{
    g_string_append_printf(out, "%s=disabled", argc > 1 ? argv[1] : "");
    return 0;
}

/*
 * "arm" is the first GiB minus what the firmware keeps (linux#6424:
 * arm=1020M gpu=4M on a stock Pi 5)
 */
static int32_t gencmd_get_mem(BCM2712FirmwareState *s, GString *out,
                              int argc, char **argv)
{
    uint32_t gpu = s->fbdev->vcram_size / MiB;
    const char *arg = argc > 1 ? argv[1] : "";

    if (!strcmp(arg, "gpu")) {
        g_string_append_printf(out, "gpu=%uM", gpu);
    } else if (!strcmp(arg, "arm")) {
        g_string_append_printf(out, "arm=%uM",
            (uint32_t)(MIN(s->ram_size, 1 * GiB) / MiB) - gpu);
    } else {
        g_string_append_printf(out, "%s=0M", arg);  /* as a Pi 5 does */
    }
    return 0;
}

/* PM_RSTS as the boot loader found it: 0x1000 power-on, 0x20 watchdog */
static int32_t gencmd_get_rsts(BCM2712FirmwareState *s, GString *out,
                               int argc, char **argv)
{
    g_string_append_printf(out, "get_rsts=%x",
                           s->powermgt ? s->powermgt->rsts : 0x1000);
    return 0;
}

static int bcm2712_fw_clock_by_name(const char *name)
{
    if (!strcmp(name, "hdmi")) {
        return CLK_DISP;        /* the HDMI core clock (648 MHz recorded) */
    }
    for (int i = 1; i < BCM2712_FW_NUM_CLOCKS; i++) {
        if (bcm2712_fw_clocks[i].name &&
            !strcmp(name, bcm2712_fw_clocks[i].name)) {
            return i;
        }
    }
    return -1;
}

/*
 * One "frequency(0)=Hz" line per clock named (the index is always 0 on
 * the Pi 5); a clock that is off, or that the VideoCore does not drive
 * (dpi, ...), reads 0.  firmware#2028, batocera#13887.
 */
static int32_t gencmd_measure_clock(BCM2712FirmwareState *s, GString *out,
                                    int argc, char **argv)
{
    for (int i = 1; i < MAX(argc, 2); i++) {
        int clk = i < argc ? bcm2712_fw_clock_by_name(argv[i]) : -1;

        g_string_append_printf(out, "%sfrequency(0)=%u", i > 1 ? "\n" : "",
                               bcm2712_fw_clock_measured(s, clk));
    }
    return 0;
}

static int32_t gencmd_measure_temp(BCM2712FirmwareState *s, GString *out,
                                   int argc, char **argv)
{
    int32_t mc = bcm2712_fw_temperature(s);

    if (argc > 1 && strcmp(argv[1], "pmic")) {
        g_string_append(out, "bad argument");
        return 0;
    }
    if (argc > 1) {
        /*
         * The PMIC warms with the VDD_CORE power it converts: 1.6 'C below
         * the SoC on an idle stock Pi 5 (utils#220, about 0.54 W), 3.5 to
         * 4.2 'C above it on the reference board at 1.0 V, 1.15 A.
         */
        uint64_t uw = (uint64_t)bcm2712_fw_vcore(s) *
                      bcm2712_fw_vcore_ua(s) / 1000000;

        mc += (int64_t)uw * 8756 / 1000000 - 6363;
    }
    g_string_append(out, "temp=");
    bcm2712_fw_fmt_fixed(out, mc, 1000, 1);
    g_string_append(out, "'C");
    return 0;
}

/*
 * kepler#1831: core (the default), sdram_c/_i 0.6 V, sdram_p 1.1 V;
 * another name is a "bad argument" (a Pi 5, case-sensitive)
 */
static int32_t gencmd_measure_volts(BCM2712FirmwareState *s, GString *out,
                                    int argc, char **argv)
{
    static const char *const names[] = {
        "core", "core", "sdram_c", "sdram_p", "sdram_i",
    };
    const char *arg = argc > 1 ? argv[1] : "core";
    uint32_t uv;
    int id;

    for (id = 1; id < ARRAY_SIZE(names) && strcmp(arg, names[id]); id++) {
        /* find the GET_VOLTAGE id */
    }
    if (id == ARRAY_SIZE(names)) {
        g_string_append(out, "bad argument");
        return 0;
    }
    uv = id == 1 ? bcm2712_fw_vcore(s) : bcm2712_fw_volts[id];
    g_string_append(out, "volt=");
    bcm2712_fw_fmt_fixed(out, uv, 1000000, 4);
    g_string_append_c(out, 'V');
    return 0;
}

/* No HVS asserts recorded; the "hvs_asserts=N" form of a Pi 3 */
static int32_t gencmd_get_hvs_asserts(BCM2712FirmwareState *s, GString *out,
                                      int argc, char **argv)
{
    g_string_append(out, "hvs_asserts=0");
    return 0;
}

static int32_t gencmd_get_throttled(BCM2712FirmwareState *s, GString *out,
                                    int argc, char **argv)
{
    g_string_append_printf(out, "throttled=0x%x", s->throttled);
    return 0;
}

/*
 * The PMIC (Renesas DA9091) registers, 16-bit addresses: rpi-pmic parses
 * "[3018] = 00" (the EVT register).  Nothing is latched in the emulated
 * PMIC: registers read 0 unless pmicwr set them.
 */
static bool bcm2712_fw_parse_u32(const char *str, uint32_t *v, uint32_t max)
{
    uint64_t n;

    if (qemu_strtou64(str, NULL, 0, &n) || n > max) {
        return false;
    }
    *v = n;
    return true;
}

static int bcm2712_fw_pmic_find(BCM2712FirmwareState *s, uint32_t addr)
{
    for (int i = 0; i < s->pmic_nregs; i++) {
        if (s->pmic_addr[i] == addr) {
            return i;
        }
    }
    return -1;
}

static int32_t gencmd_pmicrd(BCM2712FirmwareState *s, GString *out,
                             int argc, char **argv)
{
    uint32_t addr;
    int i;

    if (argc < 2 || !bcm2712_fw_parse_u32(argv[1], &addr, 0xffff)) {
        return bcm2712_fw_bad_args(out);
    }
    i = bcm2712_fw_pmic_find(s, addr);
    g_string_append_printf(out, "[%04x] = %02x", addr,
                           i < 0 ? 0 : s->pmic_val[i]);
    return 0;
}

static int32_t gencmd_pmicwr(BCM2712FirmwareState *s, GString *out,
                             int argc, char **argv)
{
    uint32_t addr, val;
    int i;

    if (argc < 3 || !bcm2712_fw_parse_u32(argv[1], &addr, 0xffff) ||
        !bcm2712_fw_parse_u32(argv[2], &val, 0xff)) {
        return bcm2712_fw_bad_args(out);
    }
    i = bcm2712_fw_pmic_find(s, addr);
    if (i < 0 && s->pmic_nregs < BCM2712_FW_PMIC_REGS) {
        i = s->pmic_nregs++;
        s->pmic_addr[i] = addr;
    }
    if (i >= 0) {
        s->pmic_val[i] = val;
    }
    g_string_append_printf(out, "[%04x] = %02x", addr, val);
    return 0;
}

/*
 * The SoC's 34 ring oscillators, kHz at 1.0 V and about 51 'C, as the
 * reference board reads them (+-7 kHz from one reading to the next);
 * their speed follows the core voltage.  Others read 0.
 */
static const uint16_t bcm2712_fw_ring_osc_khz[] = {
    1569, 8010, 10600, 10429, 8491, 7805, 7179, 5827, 5346, 4687,
    4291, 4179, 3639, 9163, 8537, 7436, 6909, 6559, 5887, 10363,
    8234, 10027, 9453, 7265, 8359, 6335, 7871, 6704, 6210, 698,
    441, 4258, 3520, 3124,
};

/* "read_ring_osc(N)=F MHz (@V) (T)", N 2 by default */
static int32_t gencmd_read_ring_osc(BCM2712FirmwareState *s, GString *out,
                                    int argc, char **argv)
{
    int32_t n = argc > 1 ? bcm2712_fw_atoi(argv[1]) : 2;
    uint32_t uv = bcm2712_fw_vcore(s), khz = 0;

    if (n >= 0 && n < ARRAY_SIZE(bcm2712_fw_ring_osc_khz)) {
        khz = bcm2712_fw_ring_osc_khz[n];
    }
    g_string_append_printf(out, "read_ring_osc(%d)=", n);
    bcm2712_fw_fmt_fixed(out, (uint64_t)uv * khz / 1000000, 1000, 3);
    g_string_append(out, "MHz (@");
    bcm2712_fw_fmt_fixed(out, uv, 1000000, 4);
    g_string_append(out, "V) (");
    bcm2712_fw_fmt_fixed(out, bcm2712_fw_temperature(s), 1000, 1);
    g_string_append(out, "'C)");
    return 0;
}

/*
 * "readmr [MR [DEVICE [CHANNEL]]]": an LPDDR4X mode register, MR4 by
 * default.  A Pi 5 answers only MR4-8 ("Bad address: N" for others) and
 * echoes device and channel without checking them; as read on the
 * reference board (8 GB):
 *  - MR4 2: refresh rate field (OP[2:0]) at its ~50 'C;
 *  - MR5 255 (0xff): manufacturer ID, Micron;
 *  - MR6 7, MR7 0: revision IDs;
 *  - MR8 24: x16 channels (OP[7:6] 0), S16 (OP[1:0] 0), density OP[5:2]
 *    6, 32 Gb a die (JESD209-4: 0 4 Gb, 2 8 Gb, 4 16 Gb, 6 32 Gb): two
 *    ranks of it make 8 GB.  Other sizes are assumed two ranks too; 16 GB
 *    would need a code JESD209-4 does not have, 32 Gb is kept.
 */
static int32_t gencmd_readmr(BCM2712FirmwareState *s, GString *out,
                             int argc, char **argv)
{
    int32_t mr = argc > 1 ? bcm2712_fw_atoi(argv[1]) : 4;
    int32_t dev = argc > 2 ? bcm2712_fw_atoi(argv[2]) : 0;
    int32_t ch = argc > 3 ? bcm2712_fw_atoi(argv[3]) : 0;
    uint32_t val, gbit = bcm2712_fw_total_mem_mb(s) * 8 / 1024 / 2;

    switch (mr) {
    case 4:
        val = 2;
        break;
    case 5:
        val = 0xff;
        break;
    case 6:
        val = 7;
        break;
    case 7:
        val = 0;
        break;
    case 8:
        val = (gbit <= 4 ? 0 : gbit <= 8 ? 2 : gbit <= 16 ? 4 : 6) << 2;
        break;
    default:
        g_string_append_printf(out, "Bad address: %d", mr);
        return 0;
    }
    g_string_append_printf(out, "SD: MR addr: %d device: %d channel: %d "
                           "data: %u", mr, dev, ch, val);
    return 0;
}

/*
 * The BCM2712 OTP rows the firmware dumps: 00-60, 77-92 (customer),
 * 109-114 (QR code) (rpi-eeprom#797, utils#219).
 */
static int32_t gencmd_otp_dump(BCM2712FirmwareState *s, GString *out,
                               int argc, char **argv)
{
    static const int ranges[][2] = { { 0, 60 }, { 77, 92 }, { 109, 114 } };

    for (int r = 0; r < ARRAY_SIZE(ranges); r++) {
        for (int i = ranges[r][0]; i <= ranges[r][1]; i++) {
            g_string_append_printf(out, "%02d:%08x\n", i, s->otp[i]);
        }
    }
    return 0;
}

/*
 * The channels named, in the order given and in any case; every channel
 * if none is (documentation, and a Pi 5 with "foo VDD_CORE_V")
 */
static int32_t gencmd_pmic_read_adc(BCM2712FirmwareState *s, GString *out,
                                    int argc, char **argv)
{
    for (int a = 1; a < argc; a++) {
        for (int i = 0; i < ARRAY_SIZE(bcm2712_fw_pmic_adc); i++) {
            if (!g_ascii_strcasecmp(argv[a], bcm2712_fw_pmic_adc[i].name)) {
                bcm2712_fw_pmic_line(s, out, i);
            }
        }
    }
    if (out->len) {
        return 0;
    }
    for (int i = 0; i < ARRAY_SIZE(bcm2712_fw_pmic_adc); i++) {
        bcm2712_fw_pmic_line(s, out, i);
    }
    return 0;
}

/*
 * "power_monitor TRACE start|stop CHANNEL...": traces the PMIC ADC into
 * the firmware log; nothing is traced here.  Otherwise: the error and
 * the example a Pi 5 prints (for none, one or two arguments, "a b").
 */
static int32_t gencmd_power_monitor(BCM2712FirmwareState *s, GString *out,
                                    int argc, char **argv)
{
    if (argc < 3 || (strcmp(argv[2], "start") && strcmp(argv[2], "stop"))) {
        /* not an error to vcgencmd: it exits 0 */
        g_string_append(out, "Bad/missing arguments.\nExample: vcgencmd "
                        "power_monitor tracename start/stop VDD_CORE_V "
                        "VDD_CORE_A");
    }
    return 0;
}

/*
 * With the number of arguments each takes, more or fewer being "Invalid
 * arguments" (error 2), as a Pi 5 answers ("version x", "measure_volts
 * core sdram_p", "readmr 5 1 1 1", "codec_enabled"...); -1: no limit
 */
static const struct {
    const char *name;
    GencmdFn *fn;
    int min_args, max_args;
} bcm2712_fw_gencmds[] = {
    /* in the order the Pi 5 firmware lists them */
    { "commands", gencmd_commands, 0, 0 },
    { "set_logging", gencmd_nothing, 1, -1 },
    { "bootloader_config", gencmd_bootloader_config, 0, 0 },
    { "bootloader_version", gencmd_bootloader_version, 0, 0 },
    { "cache_flush", gencmd_nothing, 0, -1 },
    { "codec_enabled", gencmd_codec_enabled, 1, 1 },
    { "get_mem", gencmd_get_mem, 1, 1 },
    { "get_rsts", gencmd_get_rsts, 0, 0 },
    { "measure_clock", gencmd_measure_clock, 1, -1 },
    { "measure_temp", gencmd_measure_temp, 0, 2 },
    { "measure_volts", gencmd_measure_volts, 0, 1 },
    { "get_hvs_asserts", gencmd_get_hvs_asserts, 0, 1 },
    { "get_config", bcm2712_fw_config, 0, -1 },
    { "get_throttled", gencmd_get_throttled, 0, 1 },
    { "pmicrd", gencmd_pmicrd, 0, -1 },
    { "pmicwr", gencmd_pmicwr, 0, -1 },
    { "read_ring_osc", gencmd_read_ring_osc, 0, 1 },
    { "version", gencmd_version, 0, 0 },
    { "readmr", gencmd_readmr, 0, 3 },
    { "otp_dump", gencmd_otp_dump, 0, 0 },
    { "pmic_read_adc", gencmd_pmic_read_adc, 0, -1 },
    { "power_monitor", gencmd_power_monitor, 0, -1 },
};

static int32_t gencmd_commands(BCM2712FirmwareState *s, GString *out,
                               int argc, char **argv)
{
    g_string_append(out, "commands=\"");
    for (int i = 0; i < ARRAY_SIZE(bcm2712_fw_gencmds); i++) {
        g_string_append_printf(out, "%s%s", i ? ", " : "",
                               bcm2712_fw_gencmds[i].name);
    }
    g_string_append_c(out, '"');
    return 0;
}

static int bcm2712_fw_gencmd_find(const char *name)
{
    for (int i = 0; i < ARRAY_SIZE(bcm2712_fw_gencmds); i++) {
        if (!strcmp(name, bcm2712_fw_gencmds[i].name)) {
            return i;
        }
    }
    return -1;
}

/*
 * Returns the status word; @out gets the answer text.  The commands of
 * start.elf (Pi 0-4) that are not in the list above - vcos, display_power,
 * get_camera, get_lcd_info, hdmi_*, mem_oom, mem_reloc_stats, scaling_*,
 * memtest... - are not registered on a Pi 5 (bookworm-feedback#193,
 * utils#137, utils#220, raspinfo dumps).
 */
static int32_t bcm2712_fw_gencmd(BCM2712FirmwareState *s, GString *out,
                                 int argc, char **argv)
{
    int i = argc ? bcm2712_fw_gencmd_find(argv[0]) : -1;

    if (i < 0) {
        return bcm2712_fw_gencmd_error(out, 1, "Command not registered");
    }
    if (argc - 1 < bcm2712_fw_gencmds[i].min_args ||
        (bcm2712_fw_gencmds[i].max_args >= 0 &&
         argc - 1 > bcm2712_fw_gencmds[i].max_args)) {
        return bcm2712_fw_bad_args(out);
    }
    return bcm2712_fw_gencmds[i].fn(s, out, argc, argv);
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
            put32(t, 4 * i, i ? 0 : bcm2712_fw_hash[i]);
        }
        return 20;

    case TAG_GET_BOARD_MODEL:
        put32(t, 0, 0);
        return 4;

    case TAG_GET_POE_HAT_VAL:
    case TAG_SET_POE_HAT_VAL:
    case TAG_SET_POE_HAT_VAL_OLD:
        /*
         * { reg, val, ret }: the firmware talks to the PoE HAT's MCU on
         * the ID pins' I2C; ret is not 0 when nothing answers there
         */
        if (!s->poe_hat) {
            put32(t, 8, 1);
        } else if (tag == TAG_GET_POE_HAT_VAL) {
            put32(t, 4, rpi_poe_hat_fw_get(s->poe_hat, id));
            put32(t, 8, 0);
        } else {
            rpi_poe_hat_fw_set(s->poe_hat, id, arg);
            put32(t, 8, 0);
        }
        trace_bcm2712_fw_poe_hat(tag, id, get32(t, 4), get32(t, 8));
        return 12;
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
            uint32_t max = bcm2712_fw_clock_max(s, clk);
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
        answer = clk < 0 ? 0 : bcm2712_fw_clock_max(s, clk);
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
        answer = id >= ARRAY_SIZE(bcm2712_fw_volts) ? 0x80000000 :
                 id != 1 ? bcm2712_fw_volts[id] :
                 tag == TAG_GET_MIN_VOLTAGE ?
                 bcm2712_fw_vcore_at(s, bcm2712_fw_clocks[CLK_ARM].min) :
                 tag == TAG_GET_MAX_VOLTAGE ?
                 bcm2712_fw_vcore_at(s, bcm2712_fw_clock_max(s, CLK_ARM)) :
                 bcm2712_fw_vcore(s);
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
        put32(t, 0, s->throttled);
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
            fb->base = bcm2835_fb_alloc_base(s->fbdev);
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
        if (i == CLK_ARM) {         /* it boots at arm_freq */
            s->clk_rate[i] = bcm2712_fw_clock_max(s, i);
        }
        s->clk_on = deposit32(s->clk_on, i, 1, bcm2712_fw_clocks[i].on);
    }
    s->domain_on = BIT(DOMAIN_ARM);
    s->device_on = 0;
    s->turbo = 1;
    s->arm_cap = UINT32_MAX;    /* the new firmware has not throttled yet */
    s->throttled = 0;
    s->display_num = 0;
    s->boot_flags = s->reboot_flags;
    s->reboot_flags = 0;
    s->boot_count = (s->boot_count + 1) & 0xff;
    s->boot_temp_code = 0;
    memset(s->gpio_state, 0, sizeof(s->gpio_state));
    memset(s->gpio_config, 0, sizeof(s->gpio_config));
}

static int bcm2712_fw_post_load(void *opaque, int version_id)
{
    BCM2712FirmwareState *s = opaque;

    if (s->pmic_nregs > BCM2712_FW_PMIC_REGS) {
        return -EINVAL;
    }
    bcm2712_fw_rtc_schedule(opaque);
    return 0;
}

static const VMStateDescription vmstate_bcm2712_fw = {
    .name = TYPE_BCM2712_FIRMWARE,
    .version_id = 4,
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
        VMSTATE_UINT32_V(pmic_nregs, BCM2712FirmwareState, 2),
        VMSTATE_UINT16_ARRAY_V(pmic_addr, BCM2712FirmwareState,
                               BCM2712_FW_PMIC_REGS, 2),
        VMSTATE_UINT8_ARRAY_V(pmic_val, BCM2712FirmwareState,
                              BCM2712_FW_PMIC_REGS, 2),
        VMSTATE_UINT32_V(boot_temp_code, BCM2712FirmwareState, 3),
        VMSTATE_UINT32_V(arm_cap, BCM2712FirmwareState, 4),
        VMSTATE_UINT32_V(throttled, BCM2712FirmwareState, 4),
        VMSTATE_UINT32_V(arm_load_uw, BCM2712FirmwareState, 4),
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
    /* the RTC battery (J5) the PMIC measures, in uV; 0 when none */
    object_property_add_uint32_ptr(obj, "rtc-battery", &s->rtc_battery_uv,
                                   OBJ_PROP_FLAG_READWRITE);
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
    if (!s->fw_revision) {
        s->fw_revision = s->bootloader_timestamp;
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
    /*
     * The firmware build time; 0: the boot loader's, as on a Pi 5, where
     * both are one EEPROM image
     */
    DEFINE_PROP_UINT32("fw-revision", BCM2712FirmwareState, fw_revision, 0),
    /* EEPROM bootloader build time: 2026-09-25 15:59:09 UTC */
    DEFINE_PROP_UINT32("bootloader-timestamp", BCM2712FirmwareState,
                       bootloader_timestamp, 1790351949),
    /* When the EEPROM was last written; 0: at its build time */
    DEFINE_PROP_UINT32("bootloader-update-time", BCM2712FirmwareState,
                       bootloader_update_time, 0),
    /* The EEPROM's bootconf.txt ("vcgencmd bootloader_config") */
    DEFINE_PROP_STRING("bootloader-config", BCM2712FirmwareState,
                       bootloader_config),
    /*
     * What the boot loader logged about config.txt, the device tree and
     * the command line (one message per line), for "vclog --msg"
     */
    DEFINE_PROP_STRING("boot-log", BCM2712FirmwareState, boot_log),
    /* config.txt settings, key=value per line ("vcgencmd get_config") */
    DEFINE_PROP_STRING("config", BCM2712FirmwareState, config),
    DEFINE_PROP_MACADDR("mac", BCM2712FirmwareState, macaddr),
    DEFINE_PROP_LINK("thermal", BCM2712FirmwareState, thermal,
                     TYPE_BCM2838_THERMAL, Bcm2838ThermalState *),
    DEFINE_PROP_LINK("hvs", BCM2712FirmwareState, hvs,
                     TYPE_BCM2712_HVS, BCM2712HVSState *),
    DEFINE_PROP_LINK("powermgt", BCM2712FirmwareState, powermgt,
                     TYPE_BCM2835_POWERMGT, BCM2835PowerMgtState *),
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
