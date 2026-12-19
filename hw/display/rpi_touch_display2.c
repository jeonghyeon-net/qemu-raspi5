/*
 * Raspberry Pi Touch Display 2 (5" and 7", 720x1280)
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The display (overlays vc4-kms-dsi-ili9881-7inch / -5inch) is an Ilitek
 * ILI9881C panel driven directly over DSI, a Goodix GT911 touch
 * controller and a small MCU that switches the panel and touch supplies
 * and drives the backlight.  The MCU and the GT911 sit on the display
 * connector's I2C bus:
 *
 *  - rpi-panel-v2-mcu, 0x45 (drivers/regulator/rpi-panel-v2-regulator.c,
 *    "raspberrypi,touchscreen-panel-regulator-v2"): register 1 is an ID
 *    (Linux does not read it), 2 POWERON (bit 0: LCD out of reset, bit 1:
 *    touch controller powered; exported as GPIOs 0 and 1) and 3 PWM
 *    (bit 7 enable, bits 4:0 duty 0..31, the backlight).  POWERON drives
 *    the "lcd-reset-n" and "touch-power" GPIO outputs.
 *  - gt911, 0x5d (drivers/input/touchscreen/goodix.c, "goodix,gt911"):
 *    16-bit big-endian register addresses, product ID "911" at 0x8140,
 *    firmware version at 0x8144, the 186-byte configuration at 0x8047
 *    (resolution, touch count, interrupt trigger), the point buffer at
 *    0x814e (status: bit 7 buffer ready, bits 3:0 point count; then
 *    8-byte point records; the host writes 0 to 0x814e to free it).  It
 *    answers only while powered ("power" GPIO input).  The DISP
 *    connectors carry no touch interrupt, so the stock overlay polls it;
 *    the "int" GPIO output signals new reports with the configured
 *    trigger for boards that wire it.  Touches come from the absolute
 *    pointer (button 1 = one finger) and from multi-touch events of the
 *    console it is bound to ("display" link).
 *
 * ili9881c is the panel on the DSI link (TYPE_MIPI_DSI_PERIPHERAL): it
 * takes the vendor initialisation sequence (page switches FF 98 81 nn and
 * register writes, kept per page), the DCS sleep in/out, display on/off,
 * tearing effect and address mode commands, and answers DCS reads (power
 * mode, address mode, pixel format, IDs 0xda-0xdc).  It shows the video
 * stream only out of reset (the MCU's LCD bit), awake and with its
 * display on, dimmed by the MCU's backlight; address mode bits 1 and 0
 * mirror it horizontally and vertically (the overlay's rotation=180).
 * It listens on the number of data lanes the driver uses (2).
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/bswap.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/i2c/i2c.h"
#include "hw/core/qdev-properties.h"
#include "hw/display/mipi_dsi.h"
#include "hw/display/rpi_touch_display2.h"
#include "migration/vmstate.h"
#include "ui/input.h"
#include "trace.h"

/* ---------------------------------------------------------------------- */
/* Panel MCU */

#define V2_REG_ID           0x01
#define V2_REG_POWERON      0x02
#define V2_REG_PWM          0x03
#define V2_NREGS            4

#define V2_POWERON_LCD      BIT(0)
#define V2_POWERON_CTP      BIT(1)
#define V2_PWM_ENABLE       BIT(7)
#define V2_PWM_DUTY         0x1f

OBJECT_DECLARE_SIMPLE_TYPE(RPiPanelV2MCUState, RPI_PANEL_V2_MCU)

struct RPiPanelV2MCUState {
    I2CSlave parent_obj;

    uint8_t regs[V2_NREGS];
    uint8_t ptr;
    bool have_ptr;
    qemu_irq out[2];            /* lcd-reset-n, touch-power */

    uint8_t id;
};

uint32_t rpi_panel_v2_mcu_backlight(Object *obj)
{
    RPiPanelV2MCUState *s = RPI_PANEL_V2_MCU(obj);
    uint8_t pwm = s->regs[V2_REG_PWM];

    if (!(pwm & V2_PWM_ENABLE)) {
        return 0;
    }
    return (pwm & V2_PWM_DUTY) * 255 / V2_PWM_DUTY;
}

static void rpi_panel_v2_mcu_update(RPiPanelV2MCUState *s)
{
    qemu_set_irq(s->out[0], !!(s->regs[V2_REG_POWERON] & V2_POWERON_LCD));
    qemu_set_irq(s->out[1], !!(s->regs[V2_REG_POWERON] & V2_POWERON_CTP));
}

static int rpi_panel_v2_mcu_event(I2CSlave *i2c, enum i2c_event event)
{
    RPiPanelV2MCUState *s = RPI_PANEL_V2_MCU(i2c);

    if (event == I2C_START_SEND) {
        s->have_ptr = false;
    }
    return 0;
}

static int rpi_panel_v2_mcu_send(I2CSlave *i2c, uint8_t data)
{
    RPiPanelV2MCUState *s = RPI_PANEL_V2_MCU(i2c);

    if (!s->have_ptr) {
        s->ptr = data;
        s->have_ptr = true;
        return 0;
    }
    trace_rpi_panel_v2_mcu_write(s->ptr, data);
    if (s->ptr == V2_REG_POWERON || s->ptr == V2_REG_PWM) {
        s->regs[s->ptr] = data;
        rpi_panel_v2_mcu_update(s);
    } else {
        qemu_log_mask(LOG_GUEST_ERROR, "rpi-panel-v2-mcu: write 0x%02x to "
                      "register 0x%02x\n", data, s->ptr);
    }
    s->ptr++;
    return 0;
}

static uint8_t rpi_panel_v2_mcu_recv(I2CSlave *i2c)
{
    RPiPanelV2MCUState *s = RPI_PANEL_V2_MCU(i2c);
    uint8_t v = 0;

    if (s->ptr == V2_REG_ID) {
        v = s->id;
    } else if (s->ptr < V2_NREGS) {
        v = s->regs[s->ptr];
    }
    s->ptr++;
    return v;
}

static void rpi_panel_v2_mcu_reset(DeviceState *dev)
{
    RPiPanelV2MCUState *s = RPI_PANEL_V2_MCU(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->ptr = 0;
    s->have_ptr = false;
    rpi_panel_v2_mcu_update(s);
}

static void rpi_panel_v2_mcu_init(Object *obj)
{
    RPiPanelV2MCUState *s = RPI_PANEL_V2_MCU(obj);

    qdev_init_gpio_out_named(DEVICE(obj), &s->out[0], "lcd-reset-n", 1);
    qdev_init_gpio_out_named(DEVICE(obj), &s->out[1], "touch-power", 1);
}

static int rpi_panel_v2_mcu_post_load(void *opaque, int version_id)
{
    rpi_panel_v2_mcu_update(opaque);
    return 0;
}

static const VMStateDescription vmstate_rpi_panel_v2_mcu = {
    .name = TYPE_RPI_PANEL_V2_MCU,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = rpi_panel_v2_mcu_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, RPiPanelV2MCUState),
        VMSTATE_UINT8_ARRAY(regs, RPiPanelV2MCUState, V2_NREGS),
        VMSTATE_UINT8(ptr, RPiPanelV2MCUState),
        VMSTATE_BOOL(have_ptr, RPiPanelV2MCUState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property rpi_panel_v2_mcu_props[] = {
    /* What register 1 reads; Linux does not look at it */
    DEFINE_PROP_UINT8("id", RPiPanelV2MCUState, id, 0x02),
};

static void rpi_panel_v2_mcu_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(oc);

    k->event = rpi_panel_v2_mcu_event;
    k->send = rpi_panel_v2_mcu_send;
    k->recv = rpi_panel_v2_mcu_recv;
    device_class_set_legacy_reset(dc, rpi_panel_v2_mcu_reset);
    dc->vmsd = &vmstate_rpi_panel_v2_mcu;
    dc->desc = "Raspberry Pi Touch Display 2 power/backlight MCU";
    device_class_set_props(dc, rpi_panel_v2_mcu_props);
}

/* ---------------------------------------------------------------------- */
/* ILI9881C panel */

#define ILI_PAGES           32

#define DCS_SOFT_RESET      0x01
#define DCS_GET_POWER_MODE  0x0a
#define DCS_GET_ADDR_MODE   0x0b
#define DCS_GET_PIXEL_FMT   0x0c
#define DCS_GET_SIGNAL_MODE 0x0e
#define DCS_ENTER_SLEEP     0x10
#define DCS_EXIT_SLEEP      0x11
#define DCS_DISPLAY_OFF     0x28
#define DCS_DISPLAY_ON      0x29
#define DCS_TEAR_OFF        0x34
#define DCS_TEAR_ON         0x35
#define DCS_SET_ADDR_MODE   0x36
#define DCS_SET_PIXEL_FMT   0x3a
#define DCS_READ_ID1        0xda
#define DCS_READ_ID2        0xdb
#define DCS_READ_ID3        0xdc
#define ILI_SET_PAGE        0xff

#define ADDR_MODE_HFLIP     BIT(1)
#define ADDR_MODE_VFLIP     BIT(0)

static const uint8_t ili9881c_id[3] = { 0x98, 0x81, 0x0c };
static const uint8_t ili79600a_id[3];   /* not known */

OBJECT_DECLARE_SIMPLE_TYPE(ILI9881CState, ILI9881C)

struct ILI9881CState {
    DeviceState parent_obj;

    bool reset_n;               /* out of reset */
    uint8_t page_key[2];        /* FF <key> <page> switches pages */
    const uint8_t *id;          /* DCS 0xda-0xdc */
    uint8_t page;
    uint8_t regs[ILI_PAGES][256];
    bool awake, display_on, tear_on;
    uint8_t addr_mode, pixel_fmt;

    /* properties */
    Object *mcu;
    uint32_t lanes;
};

static void ili9881c_power_on_reset(ILI9881CState *s)
{
    s->page = 0;
    memset(s->regs, 0, sizeof(s->regs));
    s->awake = s->display_on = s->tear_on = false;
    s->addr_mode = 0;
    s->pixel_fmt = 0x77;
}

static void ili9881c_reset_in(void *opaque, int n, int level)
{
    ILI9881CState *s = opaque;

    if (!level) {
        ili9881c_power_on_reset(s);
    }
    s->reset_n = level;
}

static void ili9881c_dcs(ILI9881CState *s, uint8_t cmd, const uint8_t *p,
                         size_t n)
{
    trace_ili9881c_cmd(s->page, cmd, n ? p[0] : 0, n);
    if (cmd == ILI_SET_PAGE) {
        if (n >= 3 && p[0] == s->page_key[0] && p[1] == s->page_key[1]) {
            s->page = p[2] % ILI_PAGES;
        } else {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: bad page switch\n",
                          object_get_typename(OBJECT(s)));
        }
        return;
    }
    if (n) {
        s->regs[s->page][cmd] = p[0];
    }
    if (s->page) {
        return;
    }
    switch (cmd) {
    case DCS_SOFT_RESET:
        ili9881c_power_on_reset(s);
        break;
    case DCS_ENTER_SLEEP:
        s->awake = false;
        break;
    case DCS_EXIT_SLEEP:
        s->awake = true;
        break;
    case DCS_DISPLAY_OFF:
        s->display_on = false;
        break;
    case DCS_DISPLAY_ON:
        s->display_on = true;
        break;
    case DCS_TEAR_OFF:
        s->tear_on = false;
        break;
    case DCS_TEAR_ON:
        s->tear_on = true;
        break;
    case DCS_SET_ADDR_MODE:
        s->addr_mode = n ? p[0] : 0;
        break;
    case DCS_SET_PIXEL_FMT:
        s->pixel_fmt = n ? p[0] : 0;
        break;
    }
}

static uint8_t ili9881c_read(ILI9881CState *s, uint8_t cmd)
{
    if (s->page) {
        return s->regs[s->page][cmd];
    }
    switch (cmd) {
    case DCS_GET_POWER_MODE:
        /* booster on, sleep out, normal mode, display on */
        return (s->awake ? BIT(7) | BIT(4) : 0) | BIT(3) |
               (s->display_on ? BIT(2) : 0);
    case DCS_GET_ADDR_MODE:
        return s->addr_mode;
    case DCS_GET_PIXEL_FMT:
        return s->pixel_fmt;
    case DCS_GET_SIGNAL_MODE:
        return s->tear_on ? BIT(7) : 0;
    case DCS_READ_ID1:
    case DCS_READ_ID2:
    case DCS_READ_ID3:
        return s->id[cmd - DCS_READ_ID1];
    }
    return s->regs[0][cmd];
}

static int ili9881c_transfer(MIPIDSIPeripheral *p, uint8_t dt,
                             const uint8_t *tx, size_t len, uint8_t *rx,
                             size_t rx_max)
{
    ILI9881CState *s = ILI9881C(p);

    if (!s->reset_n) {
        return -1;              /* held in reset: no acknowledge */
    }
    switch (dt) {
    case MIPI_DSI_DCS_SHORT_WRITE:
    case MIPI_DSI_DCS_SHORT_WRITE_PARAM:
    case MIPI_DSI_DCS_LONG_WRITE:
    case MIPI_DSI_GENERIC_SHORT_WRITE_1:
    case MIPI_DSI_GENERIC_SHORT_WRITE_2:
    case MIPI_DSI_GENERIC_LONG_WRITE:
        if (len) {
            ili9881c_dcs(s, tx[0], tx + 1, len - 1);
        }
        return 0;
    case MIPI_DSI_DCS_READ:
    case MIPI_DSI_GENERIC_READ_1:
    case MIPI_DSI_GENERIC_READ_2:
        if (!len || !rx_max) {
            return 0;
        }
        rx[0] = ili9881c_read(s, tx[0]);
        trace_ili9881c_read(s->page, tx[0], rx[0]);
        return 1;
    case MIPI_DSI_SET_MAX_RETURN_SIZE:
        return 0;
    }
    qemu_log_mask(LOG_UNIMP, "ili9881c: DSI packet type 0x%02x\n", dt);
    return 0;
}

static void ili9881c_video_state(MIPIDSIPeripheral *p, MIPIDSIVideoState *vs)
{
    ILI9881CState *s = ILI9881C(p);

    vs->lanes = s->lanes;
    vs->hflip = s->addr_mode & ADDR_MODE_HFLIP;
    vs->vflip = s->addr_mode & ADDR_MODE_VFLIP;
    if (!s->reset_n || !s->awake || !s->display_on) {
        vs->brightness = 0;
    } else {
        vs->brightness = s->mcu ? rpi_panel_v2_mcu_backlight(s->mcu) : 255;
    }
}

static void ili9881c_init(Object *obj)
{
    ILI9881CState *s = ILI9881C(obj);

    qdev_init_gpio_in_named(DEVICE(obj), ili9881c_reset_in, "reset-n", 1);
    /* Unconnected, the reset line is high */
    s->reset_n = true;
    s->page_key[0] = 0x98;
    s->page_key[1] = 0x81;
    s->id = ili9881c_id;
    ili9881c_power_on_reset(s);
}

/*
 * The ILI79600A of the 10.1" display (1200x1920, 4 lanes)
 * takes the same kind of commands, its pages switched by FF 5A A5 nn.
 * Without a reset line of its own, its "reset-n" input is its supply.
 */
static void ili79600a_class_init(ObjectClass *oc, const void *data)
{
    DEVICE_CLASS(oc)->desc = "Ilitek ILI79600A MIPI DSI panel (1200x1920)";
}

static void ili79600a_init(Object *obj)
{
    ILI9881CState *s = ILI9881C(obj);

    s->page_key[0] = 0x5a;
    s->page_key[1] = 0xa5;
    s->id = ili79600a_id;
    s->lanes = 4;
}

static void ili9881c_reset(DeviceState *dev)
{
    ILI9881CState *s = ILI9881C(dev);

    /* reset_n follows its input line */
    ili9881c_power_on_reset(s);
}

static const VMStateDescription vmstate_ili9881c = {
    .name = TYPE_ILI9881C,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(reset_n, ILI9881CState),
        VMSTATE_UINT8(page, ILI9881CState),
        VMSTATE_UINT8_2DARRAY(regs, ILI9881CState, ILI_PAGES, 256),
        VMSTATE_BOOL(awake, ILI9881CState),
        VMSTATE_BOOL(display_on, ILI9881CState),
        VMSTATE_BOOL(tear_on, ILI9881CState),
        VMSTATE_UINT8(addr_mode, ILI9881CState),
        VMSTATE_UINT8(pixel_fmt, ILI9881CState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property ili9881c_props[] = {
    DEFINE_PROP_LINK("mcu", ILI9881CState, mcu, TYPE_RPI_PANEL_V2_MCU,
                     Object *),
    DEFINE_PROP_UINT32("lanes", ILI9881CState, lanes, 2),
};

static void ili9881c_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    MIPIDSIPeripheralClass *pc = MIPI_DSI_PERIPHERAL_CLASS(oc);

    device_class_set_legacy_reset(dc, ili9881c_reset);
    dc->vmsd = &vmstate_ili9881c;
    dc->desc = "Ilitek ILI9881C MIPI DSI panel (720x1280)";
    dc->user_creatable = false;
    set_bit(DEVICE_CATEGORY_DISPLAY, dc->categories);
    device_class_set_props(dc, ili9881c_props);
    pc->transfer = ili9881c_transfer;
    pc->video_state = ili9881c_video_state;
}

/* ---------------------------------------------------------------------- */
/* GT911 touch controller */

#define GT_REG_COMMAND      0x8040
#define GT_REG_CONFIG       0x8047
#define GT_CONFIG_LEN       186
#define GT_REG_PRODUCT_ID   0x8140
#define GT_REG_FW_VERSION   0x8144
#define GT_REG_X_RES        0x8146
#define GT_REG_Y_RES        0x8148
#define GT_REG_VENDOR_ID    0x814a
#define GT_REG_STATUS       0x814e
#define GT_REG_POINTS       0x814f
#define GT_POINT_SIZE       8
#define GT_MAX_POINTS       10
#define GT_REG_BASE         0x8040
#define GT_REG_END          (GT_REG_POINTS + GT_MAX_POINTS * GT_POINT_SIZE + 1)

#define GT_CFG_X_MAX        1       /* config byte offsets */
#define GT_CFG_Y_MAX        3
#define GT_CFG_TOUCH_NUM    5
#define GT_CFG_MODULE_SW1   6
#define GT_CFG_CHECKSUM     184
#define GT_CFG_FRESH        185

#define GT_STATUS_READY     BIT(7)
#define GT_FW_VERSION       0x1060

typedef struct GT911Report {
    uint8_t count;
    uint8_t id[GT_MAX_POINTS];
    uint16_t x[GT_MAX_POINTS], y[GT_MAX_POINTS];
} GT911Report;

OBJECT_DECLARE_SIMPLE_TYPE(GT911State, GT911)

struct GT911State {
    I2CSlave parent_obj;

    uint8_t mem[GT_REG_END - GT_REG_BASE];      /* 0x8040.. */
    uint16_t addr;
    uint8_t addr_bytes;
    bool powered;
    qemu_irq irq;
    QemuInputHandlerState *hs;

    /* fingers, as the console reports them (0..INPUT_EVENT_ABS_MAX) */
    int32_t ptr_x, ptr_y;
    bool button;
    int32_t mt_x[GT_MAX_POINTS], mt_y[GT_MAX_POINTS];
    bool mt_down[GT_MAX_POINTS];
    int32_t mt_slot;

    /* buffer at 0x814e: shown, read by the host, and acknowledged */
    GT911Report cur, shown, read, acked;
    bool ready;

    /* properties */
    DeviceState *display;
    uint32_t width, height;
};

static uint16_t gt911_cfg16(GT911State *s, unsigned off)
{
    return lduw_le_p(&s->mem[GT_REG_CONFIG - GT_REG_BASE + off]);
}

static unsigned gt911_trigger(GT911State *s)
{
    return s->mem[GT_REG_CONFIG - GT_REG_BASE + GT_CFG_MODULE_SW1] & 3;
}

/* INT idles low for rising-edge/high-level triggers, high for the others */
static bool gt911_int_idle(GT911State *s)
{
    unsigned t = gt911_trigger(s);

    return t == 1 || t == 2;
}

static void gt911_update_int(GT911State *s, bool new_report)
{
    bool idle = gt911_int_idle(s);

    if (gt911_trigger(s) >= 2) {
        qemu_set_irq(s->irq, s->ready ? !idle : idle);
    } else if (new_report) {
        qemu_set_irq(s->irq, !idle);
        qemu_set_irq(s->irq, idle);
    }
}

/* Put a report in the point buffer */
static void gt911_show(GT911State *s, const GT911Report *r)
{
    uint8_t *p = &s->mem[GT_REG_POINTS - GT_REG_BASE];

    s->shown = *r;
    memset(p, 0, GT_MAX_POINTS * GT_POINT_SIZE + 1);
    for (unsigned i = 0; i < r->count; i++, p += GT_POINT_SIZE) {
        p[0] = r->id[i];
        stw_le_p(p + 1, r->x[i]);
        stw_le_p(p + 3, r->y[i]);
        stw_le_p(p + 5, 0x20);          /* contact size */
    }
    s->ready = true;
    gt911_update_int(s, true);
}

static bool gt911_report_equal(const GT911Report *a, const GT911Report *b)
{
    if (a->count != b->count) {
        return false;
    }
    for (unsigned i = 0; i < a->count; i++) {
        if (a->id[i] != b->id[i] || a->x[i] != b->x[i] ||
            a->y[i] != b->y[i]) {
            return false;
        }
    }
    return true;
}

static uint8_t gt911_read_byte(GT911State *s, uint16_t addr)
{
    if (addr >= GT_REG_PRODUCT_ID && addr < GT_REG_PRODUCT_ID + 4) {
        return "911"[addr - GT_REG_PRODUCT_ID];
    }
    switch (addr) {
    case GT_REG_FW_VERSION:
        return GT_FW_VERSION & 0xff;
    case GT_REG_FW_VERSION + 1:
        return GT_FW_VERSION >> 8;
    case GT_REG_X_RES:
    case GT_REG_X_RES + 1:
        return gt911_cfg16(s, GT_CFG_X_MAX) >> (8 * (addr - GT_REG_X_RES));
    case GT_REG_Y_RES:
    case GT_REG_Y_RES + 1:
        return gt911_cfg16(s, GT_CFG_Y_MAX) >> (8 * (addr - GT_REG_Y_RES));
    case GT_REG_VENDOR_ID:
        return 0;
    case GT_REG_STATUS:
        if (s->ready) {
            s->read = s->shown;
            return GT_STATUS_READY | s->shown.count;
        }
        return 0;
    }
    if (addr >= GT_REG_BASE && addr < GT_REG_END) {
        return s->mem[addr - GT_REG_BASE];
    }
    return 0;
}

static void gt911_write_byte(GT911State *s, uint16_t addr, uint8_t v)
{
    if (addr == GT_REG_STATUS) {
        /* The host is done with the buffer */
        s->ready = false;
        s->acked = s->read;
        if (!gt911_report_equal(&s->cur, &s->acked)) {
            gt911_show(s, &s->cur);
        } else {
            gt911_update_int(s, false);
        }
        return;
    }
    if (addr >= GT_REG_COMMAND && addr < GT_REG_PRODUCT_ID) {
        s->mem[addr - GT_REG_BASE] = v;
        return;
    }
    qemu_log_mask(LOG_GUEST_ERROR, "gt911: write 0x%02x to 0x%04x\n", v, addr);
}

static int gt911_event(I2CSlave *i2c, enum i2c_event event)
{
    GT911State *s = GT911(i2c);

    if (!s->powered) {
        return -1;              /* no acknowledge */
    }
    if (event == I2C_START_SEND) {
        s->addr_bytes = 0;
    }
    return 0;
}

static int gt911_send(I2CSlave *i2c, uint8_t data)
{
    GT911State *s = GT911(i2c);

    if (s->addr_bytes < 2) {
        s->addr = s->addr << 8 | data;
        s->addr_bytes++;
        return 0;
    }
    gt911_write_byte(s, s->addr++, data);
    return 0;
}

static uint8_t gt911_recv(I2CSlave *i2c)
{
    GT911State *s = GT911(i2c);

    return gt911_read_byte(s, s->addr++);
}

static void gt911_input_event(DeviceState *dev, QemuConsole *src,
                              QemuInputEvent *evt)
{
    GT911State *s = GT911(dev);
    InputMultiTouchEvent *mtt;

    switch (evt->type) {
    case INPUT_EVENT_KIND_ABS:
        if (evt->abs.axis == INPUT_AXIS_X) {
            s->ptr_x = evt->abs.value;
        } else if (evt->abs.axis == INPUT_AXIS_Y) {
            s->ptr_y = evt->abs.value;
        }
        break;
    case INPUT_EVENT_KIND_BTN:
        if (evt->btn.button == INPUT_BUTTON_LEFT) {
            s->button = evt->btn.down;
        }
        break;
    case INPUT_EVENT_KIND_MTT:
        mtt = &evt->mtt;
        if (mtt->slot < 0 || mtt->slot >= GT_MAX_POINTS) {
            break;
        }
        switch (mtt->type) {
        case INPUT_MULTI_TOUCH_TYPE_BEGIN:
        case INPUT_MULTI_TOUCH_TYPE_UPDATE:
            s->mt_down[mtt->slot] = true;
            break;
        case INPUT_MULTI_TOUCH_TYPE_END:
        case INPUT_MULTI_TOUCH_TYPE_CANCEL:
            s->mt_down[mtt->slot] = false;
            break;
        case INPUT_MULTI_TOUCH_TYPE_DATA:
            if (mtt->axis == INPUT_AXIS_X) {
                s->mt_x[mtt->slot] = mtt->value;
            } else if (mtt->axis == INPUT_AXIS_Y) {
                s->mt_y[mtt->slot] = mtt->value;
            }
            break;
        default:
            break;
        }
        break;
    default:
        break;
    }
}

static void gt911_add_point(GT911State *s, GT911Report *r, unsigned max,
                            uint8_t id, int32_t x, int32_t y)
{
    uint16_t xmax = gt911_cfg16(s, GT_CFG_X_MAX) ?: s->width;
    uint16_t ymax = gt911_cfg16(s, GT_CFG_Y_MAX) ?: s->height;

    if (r->count >= max) {
        return;
    }
    r->id[r->count] = id;
    r->x[r->count] = qemu_input_scale_axis(x, INPUT_EVENT_ABS_MIN,
                                           INPUT_EVENT_ABS_MAX, 0, xmax - 1);
    r->y[r->count] = qemu_input_scale_axis(y, INPUT_EVENT_ABS_MIN,
                                           INPUT_EVENT_ABS_MAX, 0, ymax - 1);
    trace_gt911_touch(id, r->x[r->count], r->y[r->count]);
    r->count++;
}

static void gt911_input_sync(DeviceState *dev)
{
    GT911State *s = GT911(dev);
    unsigned max = s->mem[GT_REG_CONFIG - GT_REG_BASE + GT_CFG_TOUCH_NUM] &
                   0x0f;
    GT911Report r = { 0 };
    bool mt = false;

    max = MIN(MAX(max, 1), GT_MAX_POINTS);
    for (unsigned i = 0; i < GT_MAX_POINTS; i++) {
        if (s->mt_down[i]) {
            gt911_add_point(s, &r, max, i, s->mt_x[i], s->mt_y[i]);
            mt = true;
        }
    }
    if (!mt && s->button) {
        gt911_add_point(s, &r, max, 0, s->ptr_x, s->ptr_y);
    }
    s->cur = r;
    /* A new report while touching, and one more once all are lifted */
    if (s->powered && (r.count || !gt911_report_equal(&r, &s->acked))) {
        if (!s->ready || !gt911_report_equal(&r, &s->shown)) {
            gt911_show(s, &r);
        }
    }
}

static const QemuInputHandler gt911_handler = {
    .name  = "GT911 touchscreen",
    .mask  = INPUT_EVENT_MASK_BTN | INPUT_EVENT_MASK_ABS |
             INPUT_EVENT_MASK_MTT,
    .event = gt911_input_event,
    .sync  = gt911_input_sync,
};

static void gt911_power_on_reset(GT911State *s)
{
    uint8_t *cfg = &s->mem[GT_REG_CONFIG - GT_REG_BASE];
    uint8_t sum = 0;

    memset(s->mem, 0, sizeof(s->mem));
    cfg[0] = 0x41;                              /* config version 'A' */
    stw_le_p(&cfg[GT_CFG_X_MAX], s->width);
    stw_le_p(&cfg[GT_CFG_Y_MAX], s->height);
    cfg[GT_CFG_TOUCH_NUM] = 5;
    cfg[GT_CFG_MODULE_SW1] = 0x0d;              /* falling-edge INT */
    for (unsigned i = 0; i < GT_CFG_CHECKSUM; i++) {
        sum += cfg[i];
    }
    cfg[GT_CFG_CHECKSUM] = -sum;
    cfg[GT_CFG_FRESH] = 1;
    s->addr = 0;
    s->addr_bytes = 0;
    memset(&s->cur, 0, sizeof(s->cur));
    s->shown = s->read = s->acked = s->cur;
    s->ready = false;
    qemu_set_irq(s->irq, gt911_int_idle(s));
}

static void gt911_power_in(void *opaque, int n, int level)
{
    GT911State *s = opaque;

    if (level && !s->powered) {
        gt911_power_on_reset(s);
    }
    s->powered = level;
}

static void gt911_init(Object *obj)
{
    GT911State *s = GT911(obj);

    qdev_init_gpio_in_named(DEVICE(obj), gt911_power_in, "power", 1);
    qdev_init_gpio_out_named(DEVICE(obj), &s->irq, "int", 1);
    /* Unconnected, the controller is powered */
    s->powered = true;
}

static void gt911_realize(DeviceState *dev, Error **errp)
{
    GT911State *s = GT911(dev);

    if (!s->width || !s->height || s->width > 4096 || s->height > 4096) {
        error_setg(errp, "gt911: width and height must be 1..4096");
        return;
    }
    s->hs = qemu_input_handler_register(dev, &gt911_handler);
    /* Only the pointer on the display's own console touches the panel */
    if (s->display && s->display->id) {
        qemu_input_handler_bind(s->hs, s->display->id, 0, errp);
    }
}

static void gt911_reset(DeviceState *dev)
{
    GT911State *s = GT911(dev);

    gt911_power_on_reset(s);
    s->button = false;
    memset(s->mt_down, 0, sizeof(s->mt_down));
}

static const VMStateDescription vmstate_gt911_report = {
    .name = "gt911-report",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8(count, GT911Report),
        VMSTATE_UINT8_ARRAY(id, GT911Report, GT_MAX_POINTS),
        VMSTATE_UINT16_ARRAY(x, GT911Report, GT_MAX_POINTS),
        VMSTATE_UINT16_ARRAY(y, GT911Report, GT_MAX_POINTS),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_gt911 = {
    .name = TYPE_GT911,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, GT911State),
        VMSTATE_UINT8_ARRAY(mem, GT911State, GT_REG_END - GT_REG_BASE),
        VMSTATE_UINT16(addr, GT911State),
        VMSTATE_UINT8(addr_bytes, GT911State),
        VMSTATE_BOOL(powered, GT911State),
        VMSTATE_INT32(ptr_x, GT911State),
        VMSTATE_INT32(ptr_y, GT911State),
        VMSTATE_BOOL(button, GT911State),
        VMSTATE_INT32_ARRAY(mt_x, GT911State, GT_MAX_POINTS),
        VMSTATE_INT32_ARRAY(mt_y, GT911State, GT_MAX_POINTS),
        VMSTATE_BOOL_ARRAY(mt_down, GT911State, GT_MAX_POINTS),
        VMSTATE_STRUCT(cur, GT911State, 1, vmstate_gt911_report, GT911Report),
        VMSTATE_STRUCT(shown, GT911State, 1, vmstate_gt911_report,
                       GT911Report),
        VMSTATE_STRUCT(read, GT911State, 1, vmstate_gt911_report, GT911Report),
        VMSTATE_STRUCT(acked, GT911State, 1, vmstate_gt911_report,
                       GT911Report),
        VMSTATE_BOOL(ready, GT911State),
        VMSTATE_END_OF_LIST()
    }
};

static const Property gt911_props[] = {
    DEFINE_PROP_LINK("display", GT911State, display, TYPE_DEVICE,
                     DeviceState *),
    DEFINE_PROP_UINT32("width", GT911State, width, 720),
    DEFINE_PROP_UINT32("height", GT911State, height, 1280),
};

static void gt911_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(oc);

    k->event = gt911_event;
    k->send = gt911_send;
    k->recv = gt911_recv;
    dc->realize = gt911_realize;
    device_class_set_legacy_reset(dc, gt911_reset);
    dc->vmsd = &vmstate_gt911;
    dc->desc = "Goodix GT911 touch controller";
    set_bit(DEVICE_CATEGORY_INPUT, dc->categories);
    device_class_set_props(dc, gt911_props);
}

/* ---------------------------------------------------------------------- */
/* ILI79600A touch controller (ilitek_v3_ts_i2c.c) */

#define ILV3_CMD_REG            0x25    /* 3-byte address [+ 4-byte value] */
#define ILV3_CMD_READ_CTRL      0xf6
#define ILV3_CMD_PROTOCOL       0x22
#define ILV3_CMD_ALL_INFO       0x2f
#define ILV3_CMD_PANEL_INFO     0x29
#define ILV3_CMD_GESTURE        0x01    /* 01 0a 02: gesture (sleep) mode */
#define ILV3_TOUCH_ID           0x5b
#define ILV3_TOUCH_LEN          72
#define ILV3_GESTURE_ID         0xaa
#define ILV3_GESTURE_LEN        221
#define ILV3_INFO_LEN           97
#define ILV3_MAX_POINTS         10
#define ILV3_SCRATCH_REG        0x051024

OBJECT_DECLARE_SIMPLE_TYPE(ILI79600ATSState, ILI79600A_TS)

struct ILI79600ATSState {
    I2CSlave parent_obj;

    QemuInputHandlerState *hs;
    bool reset_n;
    bool to_secondary;          /* this transfer is for the 0x4f address */
    uint8_t cmd[16];
    uint8_t cmd_len;
    uint8_t resp[ILV3_GESTURE_LEN];
    uint8_t resp_len, resp_pos;
    bool have_resp;             /* the next read answers a command */
    bool asleep;
    uint32_t scratch;

    int32_t ptr_x, ptr_y;
    bool button;
    int32_t mt_x[ILV3_MAX_POINTS], mt_y[ILV3_MAX_POINTS];
    bool mt_down[ILV3_MAX_POINTS];

    /* properties */
    DeviceState *display;
    uint32_t width, height;
    uint8_t secondary;
};

static void ili79600a_ts_finish_packet(uint8_t *buf, unsigned len)
{
    uint8_t sum = 0;

    for (unsigned i = 0; i < len - 1; i++) {
        sum += buf[i];
    }
    buf[len - 1] = -sum;
}

static void ili79600a_ts_point(ILI79600ATSState *s, uint8_t *p, int32_t x,
                               int32_t y)
{
    unsigned px = qemu_input_scale_axis(x, INPUT_EVENT_ABS_MIN,
                                        INPUT_EVENT_ABS_MAX, 0, s->width - 1);
    unsigned py = qemu_input_scale_axis(y, INPUT_EVENT_ABS_MIN,
                                        INPUT_EVENT_ABS_MAX, 0, s->height - 1);

    p[1] = px >> 8;
    p[2] = px;
    p[3] = py >> 8;
    p[4] = py;
}

/* What a read without a command gets: the current touch (or gesture) */
static void ili79600a_ts_report(ILI79600ATSState *s)
{
    bool mt = false;

    memset(s->resp, 0, sizeof(s->resp));
    for (unsigned i = 0; i < ILV3_MAX_POINTS; i++) {
        mt |= s->mt_down[i];
    }
    if (s->asleep) {
        /* In gesture mode, a touch reports a wake-up gesture */
        s->resp_len = ILV3_GESTURE_LEN;
        if (mt || s->button) {
            s->resp[0] = ILV3_GESTURE_ID;
            s->resp[3] = ILV3_GESTURE_LEN;
            ili79600a_ts_finish_packet(s->resp, ILV3_GESTURE_LEN);
        }
        return;
    }
    s->resp_len = ILV3_TOUCH_LEN;
    s->resp[0] = ILV3_TOUCH_ID;
    s->resp[2] = ILV3_TOUCH_LEN;
    for (unsigned i = 0; i < ILV3_MAX_POINTS; i++) {
        uint8_t *p = &s->resp[3 + 5 * i];

        /* Multi-touch slots if any are down, else the pointer */
        if (mt ? s->mt_down[i] : (i == 0 && s->button)) {
            ili79600a_ts_point(s, p, mt ? s->mt_x[i] : s->ptr_x,
                               mt ? s->mt_y[i] : s->ptr_y);
        } else {
            memset(p + 1, 0xff, 4);
        }
    }
    ili79600a_ts_finish_packet(s->resp, ILV3_TOUCH_LEN);
}

static uint32_t ili79600a_ts_reg(ILI79600ATSState *s, uint32_t addr)
{
    switch (addr) {
    case ILV3_SCRATCH_REG:
        return s->scratch;
    case 0x4009c:               /* product ID */
        return 0x79600a00;
    default:
        return 0;
    }
}

/* A complete write message */
static void ili79600a_ts_command(ILI79600ATSState *s)
{
    uint8_t *c = s->cmd;
    uint32_t addr;

    if (!s->cmd_len) {
        return;
    }
    s->have_resp = false;
    s->resp_pos = 0;
    switch (c[0]) {
    case ILV3_CMD_REG:
        if (s->cmd_len < 4) {
            break;
        }
        addr = c[1] | c[2] << 8 | c[3] << 16;
        if (s->cmd_len >= 8) {
            if (addr == ILV3_SCRATCH_REG && !s->to_secondary) {
                s->scratch = ldl_le_p(&c[4]);
            }
        } else if (s->cmd_len == 4) {
            stl_le_p(s->resp, ili79600a_ts_reg(s, addr));
            s->resp_len = 4;
            s->have_resp = true;
        }
        break;
    case ILV3_CMD_PROTOCOL:
        memset(s->resp, 0, 4);
        s->resp[0] = ILV3_CMD_PROTOCOL;
        s->resp[1] = 0x01;
        s->resp[2] = 0x08;
        s->resp_len = 4;
        s->have_resp = true;
        break;
    case ILV3_CMD_ALL_INFO:
        memset(s->resp, 0, ILV3_INFO_LEN);
        s->resp[0] = ILV3_CMD_ALL_INFO;
        stw_le_p(&s->resp[4], s->width - 1);
        stw_le_p(&s->resp[6], s->height - 1);
        s->resp[16] = 140;          /* firmware 140.0.6.0 */
        s->resp[18] = 6;
        s->resp[46] = ILV3_CMD_PANEL_INFO;
        s->resp[47] = s->width >> 8;
        s->resp[48] = s->width;
        s->resp[49] = s->height >> 8;
        s->resp[50] = s->height;
        s->resp_len = ILV3_INFO_LEN;
        s->have_resp = true;
        break;
    case ILV3_CMD_GESTURE:
        if (s->cmd_len == 3 && c[1] == 0x0a && c[2] == 0x02) {
            s->asleep = true;
        }
        break;
    default:
        /* stop/open/slave mode/data format: nothing to do */
        break;
    }
}

static bool ili79600a_ts_match(I2CSlave *candidate, uint8_t address,
                               bool broadcast, I2CNodeList *current_devs)
{
    ILI79600ATSState *s = ILI79600A_TS(candidate);
    I2CNode *node;

    if (address != candidate->address && address != s->secondary &&
        !broadcast) {
        return false;
    }
    s->to_secondary = address == s->secondary;
    node = g_new(struct I2CNode, 1);
    node->elt = candidate;
    QLIST_INSERT_HEAD(current_devs, node, next);
    return true;
}

static int ili79600a_ts_event(I2CSlave *i2c, enum i2c_event event)
{
    ILI79600ATSState *s = ILI79600A_TS(i2c);

    if (!s->reset_n) {
        return -1;
    }
    switch (event) {
    case I2C_START_SEND:
        s->cmd_len = 0;
        break;
    case I2C_START_RECV:
        if (!s->have_resp) {
            ili79600a_ts_report(s);
        }
        s->resp_pos = 0;
        break;
    case I2C_FINISH:
        if (s->cmd_len) {
            ili79600a_ts_command(s);
            s->cmd_len = 0;
        } else if (s->resp_pos) {
            s->have_resp = false;   /* a response is read once */
        }
        break;
    default:
        break;
    }
    return 0;
}

static int ili79600a_ts_send(I2CSlave *i2c, uint8_t data)
{
    ILI79600ATSState *s = ILI79600A_TS(i2c);

    if (s->cmd_len < sizeof(s->cmd)) {
        s->cmd[s->cmd_len++] = data;
    }
    return 0;
}

static uint8_t ili79600a_ts_recv(I2CSlave *i2c)
{
    ILI79600ATSState *s = ILI79600A_TS(i2c);

    return s->resp_pos < s->resp_len ? s->resp[s->resp_pos++] : 0;
}

static void ili79600a_ts_input_event(DeviceState *dev, QemuConsole *src,
                                     QemuInputEvent *evt)
{
    ILI79600ATSState *s = ILI79600A_TS(dev);
    InputMultiTouchEvent *mtt;

    switch (evt->type) {
    case INPUT_EVENT_KIND_ABS:
        if (evt->abs.axis == INPUT_AXIS_X) {
            s->ptr_x = evt->abs.value;
        } else if (evt->abs.axis == INPUT_AXIS_Y) {
            s->ptr_y = evt->abs.value;
        }
        break;
    case INPUT_EVENT_KIND_BTN:
        if (evt->btn.button == INPUT_BUTTON_LEFT) {
            s->button = evt->btn.down;
        }
        break;
    case INPUT_EVENT_KIND_MTT:
        mtt = &evt->mtt;
        if (mtt->slot < 0 || mtt->slot >= ILV3_MAX_POINTS) {
            break;
        }
        if (mtt->type == INPUT_MULTI_TOUCH_TYPE_BEGIN ||
            mtt->type == INPUT_MULTI_TOUCH_TYPE_UPDATE) {
            s->mt_down[mtt->slot] = true;
        } else if (mtt->type == INPUT_MULTI_TOUCH_TYPE_END ||
                   mtt->type == INPUT_MULTI_TOUCH_TYPE_CANCEL) {
            s->mt_down[mtt->slot] = false;
        } else if (mtt->axis == INPUT_AXIS_X) {
            s->mt_x[mtt->slot] = mtt->value;
        } else if (mtt->axis == INPUT_AXIS_Y) {
            s->mt_y[mtt->slot] = mtt->value;
        }
        break;
    default:
        break;
    }
}

static const QemuInputHandler ili79600a_ts_handler = {
    .name  = "ILI79600A touchscreen",
    .mask  = INPUT_EVENT_MASK_BTN | INPUT_EVENT_MASK_ABS |
             INPUT_EVENT_MASK_MTT,
    .event = ili79600a_ts_input_event,
};

static void ili79600a_ts_power_on_reset(ILI79600ATSState *s)
{
    s->cmd_len = 0;
    s->resp_len = s->resp_pos = 0;
    s->have_resp = false;
    s->asleep = false;
    s->scratch = 0;
}

static void ili79600a_ts_reset_in(void *opaque, int n, int level)
{
    ILI79600ATSState *s = opaque;

    if (!level) {
        ili79600a_ts_power_on_reset(s);
    }
    s->reset_n = level;
}

static void ili79600a_ts_init(Object *obj)
{
    ILI79600ATSState *s = ILI79600A_TS(obj);

    qdev_init_gpio_in_named(DEVICE(obj), ili79600a_ts_reset_in, "reset-n", 1);
    s->reset_n = true;
}

static void ili79600a_ts_realize(DeviceState *dev, Error **errp)
{
    ILI79600ATSState *s = ILI79600A_TS(dev);

    if (!s->width || !s->height || s->width > 4096 || s->height > 4096) {
        error_setg(errp, "ili79600a-ts: width and height must be 1..4096");
        return;
    }
    s->hs = qemu_input_handler_register(dev, &ili79600a_ts_handler);
    if (s->display && s->display->id) {
        qemu_input_handler_bind(s->hs, s->display->id, 0, errp);
    }
}

static void ili79600a_ts_reset(DeviceState *dev)
{
    ILI79600ATSState *s = ILI79600A_TS(dev);

    ili79600a_ts_power_on_reset(s);
    s->button = false;
    memset(s->mt_down, 0, sizeof(s->mt_down));
}

static const VMStateDescription vmstate_ili79600a_ts = {
    .name = TYPE_ILI79600A_TS,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, ILI79600ATSState),
        VMSTATE_BOOL(reset_n, ILI79600ATSState),
        VMSTATE_BOOL(to_secondary, ILI79600ATSState),
        VMSTATE_UINT8_ARRAY(cmd, ILI79600ATSState, 16),
        VMSTATE_UINT8(cmd_len, ILI79600ATSState),
        VMSTATE_UINT8_ARRAY(resp, ILI79600ATSState, ILV3_GESTURE_LEN),
        VMSTATE_UINT8(resp_len, ILI79600ATSState),
        VMSTATE_UINT8(resp_pos, ILI79600ATSState),
        VMSTATE_BOOL(have_resp, ILI79600ATSState),
        VMSTATE_BOOL(asleep, ILI79600ATSState),
        VMSTATE_UINT32(scratch, ILI79600ATSState),
        VMSTATE_INT32(ptr_x, ILI79600ATSState),
        VMSTATE_INT32(ptr_y, ILI79600ATSState),
        VMSTATE_BOOL(button, ILI79600ATSState),
        VMSTATE_INT32_ARRAY(mt_x, ILI79600ATSState, ILV3_MAX_POINTS),
        VMSTATE_INT32_ARRAY(mt_y, ILI79600ATSState, ILV3_MAX_POINTS),
        VMSTATE_BOOL_ARRAY(mt_down, ILI79600ATSState, ILV3_MAX_POINTS),
        VMSTATE_END_OF_LIST()
    }
};

static const Property ili79600a_ts_props[] = {
    DEFINE_PROP_LINK("display", ILI79600ATSState, display, TYPE_DEVICE,
                     DeviceState *),
    DEFINE_PROP_UINT32("width", ILI79600ATSState, width, 1200),
    DEFINE_PROP_UINT32("height", ILI79600ATSState, height, 1920),
    DEFINE_PROP_UINT8("secondary-address", ILI79600ATSState, secondary, 0x4f),
};

static void ili79600a_ts_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(oc);

    k->event = ili79600a_ts_event;
    k->send = ili79600a_ts_send;
    k->recv = ili79600a_ts_recv;
    k->match_and_add = ili79600a_ts_match;
    dc->realize = ili79600a_ts_realize;
    device_class_set_legacy_reset(dc, ili79600a_ts_reset);
    dc->vmsd = &vmstate_ili79600a_ts;
    dc->desc = "Ilitek ILI79600A touch controller";
    set_bit(DEVICE_CATEGORY_INPUT, dc->categories);
    device_class_set_props(dc, ili79600a_ts_props);
}

static const TypeInfo rpi_touch_display2_types[] = {
    {
        .name = TYPE_RPI_PANEL_V2_MCU,
        .parent = TYPE_I2C_SLAVE,
        .instance_size = sizeof(RPiPanelV2MCUState),
        .instance_init = rpi_panel_v2_mcu_init,
        .class_init = rpi_panel_v2_mcu_class_init,
    },
    {
        .name = TYPE_ILI9881C,
        .parent = TYPE_DEVICE,
        .instance_size = sizeof(ILI9881CState),
        .instance_init = ili9881c_init,
        .class_init = ili9881c_class_init,
        .interfaces = (const InterfaceInfo[]) {
            { TYPE_MIPI_DSI_PERIPHERAL },
            { }
        },
    },
    {
        .name = TYPE_ILI79600A,
        .parent = TYPE_ILI9881C,
        .instance_init = ili79600a_init,
        .class_init = ili79600a_class_init,
    },
    {
        .name = TYPE_ILI79600A_TS,
        .parent = TYPE_I2C_SLAVE,
        .instance_size = sizeof(ILI79600ATSState),
        .instance_init = ili79600a_ts_init,
        .class_init = ili79600a_ts_class_init,
    },
    {
        .name = TYPE_GT911,
        .parent = TYPE_I2C_SLAVE,
        .instance_size = sizeof(GT911State),
        .instance_init = gt911_init,
        .class_init = gt911_class_init,
    },
};

DEFINE_TYPES(rpi_touch_display2_types)
