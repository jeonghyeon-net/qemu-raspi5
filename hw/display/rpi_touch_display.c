/*
 * Raspberry Pi 7" Touch Display: the I2C side
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The display's DSI input goes to a Toshiba TC358762 DSI-to-DPI bridge
 * (configured over DSI by the host, see rp1_display.c).  On the display
 * connector's I2C bus (DT "i2c_csi_dsi") sit:
 *
 *  - rpi-ts-mcu, 0x45: the ATTINY88 that powers the panel and bridge,
 *    drives their resets and the backlight PWM
 *    (drivers/regulator/rpi-panel-attiny-regulator.c: a regulator, a
 *    2-line GPIO controller and /sys/class/backlight/<bus>-0045).
 *    Registers 0x80..0x91: ID (reads 0xde), PORTA/B/C, POWERON, PWM, ...
 *  - ft5406, 0x38: the FocalTech FT5406 touch controller, in the generic
 *    FT5x06 register layout that edt-ft5x06 ("edt,edt-ft5506") reads by
 *    polling: TD_STATUS at 0x02 and 6-byte touch records from 0x03.  It
 *    takes absolute pointer events of the console of the display it is
 *    bound to ("display" link) and reports button 1 as a finger.  As on
 *    the real display, its axes run opposite to the panel's, which the
 *    overlay's default touchscreen-inverted-x/y undo; invert-x/invert-y
 *    can be cleared for use with the invx/invy overlay parameters.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/i2c/i2c.h"
#include "hw/core/qdev-properties.h"
#include "hw/display/rp1_display.h"
#include "hw/display/mipi_dsi.h"
#include "migration/vmstate.h"
#include "ui/input.h"
#include "trace.h"

/* ---------------------------------------------------------------------- */
/* ATTINY88 panel MCU */

#define MCU_REG_ID          0x80
#define MCU_REG_PORTA       0x81
#define MCU_REG_PORTB       0x82
#define MCU_REG_PORTC       0x83
#define MCU_REG_POWERON     0x85
#define MCU_REG_PWM         0x86
#define MCU_ID              0xde

#define PB_LCD_MAIN         BIT(7)
#define PC_LED_EN           BIT(0)
#define PC_RST_LCD_N        BIT(2)

OBJECT_DECLARE_SIMPLE_TYPE(RPiTSMCUState, RPI_TS_MCU)

struct RPiTSMCUState {
    I2CSlave parent_obj;

    uint8_t regs[0x20];         /* 0x80.. */
    uint8_t ptr;
    bool have_ptr;
};

/* What the display shows: dark unless powered, lit and out of reset */
static void rpi_ts_mcu_video_state(MIPIDSIPeripheral *p, MIPIDSIVideoState *vs)
{
    RPiTSMCUState *s = RPI_TS_MCU(p);
    uint8_t pb = s->regs[MCU_REG_PORTB - 0x80];
    uint8_t pc = s->regs[MCU_REG_PORTC - 0x80];

    /* Panel supply on, LED enabled, LCD out of reset */
    if (!(pb & PB_LCD_MAIN) || !(pc & PC_LED_EN) || !(pc & PC_RST_LCD_N)) {
        vs->brightness = 0;
    } else {
        vs->brightness = s->regs[MCU_REG_PWM - 0x80];
    }
}

/* The TC358762 bridge takes its configuration writes; reads give zeros */
static int rpi_ts_mcu_dsi_transfer(MIPIDSIPeripheral *p, uint8_t dt,
                                   const uint8_t *tx, size_t len,
                                   uint8_t *rx, size_t rx_max)
{
    switch (dt) {
    case MIPI_DSI_GENERIC_READ_0:
    case MIPI_DSI_GENERIC_READ_1:
    case MIPI_DSI_GENERIC_READ_2:
    case MIPI_DSI_DCS_READ:
        memset(rx, 0, rx_max);
        return rx_max;
    }
    return 0;
}

static int rpi_ts_mcu_event(I2CSlave *i2c, enum i2c_event event)
{
    RPiTSMCUState *s = RPI_TS_MCU(i2c);

    if (event == I2C_START_SEND) {
        s->have_ptr = false;
    }
    return 0;
}

static int rpi_ts_mcu_send(I2CSlave *i2c, uint8_t data)
{
    RPiTSMCUState *s = RPI_TS_MCU(i2c);

    if (!s->have_ptr) {
        s->ptr = data;
        s->have_ptr = true;
        return 0;
    }
    trace_rpi_ts_mcu_write(s->ptr, data);
    if (s->ptr >= 0x80 && s->ptr < 0x80 + sizeof(s->regs) &&
        s->ptr != MCU_REG_ID) {
        s->regs[s->ptr - 0x80] = data;
    }
    s->ptr++;
    return 0;
}

static uint8_t rpi_ts_mcu_recv(I2CSlave *i2c)
{
    RPiTSMCUState *s = RPI_TS_MCU(i2c);
    uint8_t v = 0;

    if (s->ptr == MCU_REG_ID) {
        v = MCU_ID;
    } else if (s->ptr >= 0x80 && s->ptr < 0x80 + sizeof(s->regs)) {
        v = s->regs[s->ptr - 0x80];
    }
    s->ptr++;
    return v;
}

static void rpi_ts_mcu_reset(DeviceState *dev)
{
    RPiTSMCUState *s = RPI_TS_MCU(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->ptr = 0;
    s->have_ptr = false;
}

static const VMStateDescription vmstate_rpi_ts_mcu = {
    .name = TYPE_RPI_TS_MCU,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, RPiTSMCUState),
        VMSTATE_UINT8_ARRAY(regs, RPiTSMCUState, 0x20),
        VMSTATE_UINT8(ptr, RPiTSMCUState),
        VMSTATE_BOOL(have_ptr, RPiTSMCUState),
        VMSTATE_END_OF_LIST()
    }
};

static void rpi_ts_mcu_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(oc);
    MIPIDSIPeripheralClass *pc = MIPI_DSI_PERIPHERAL_CLASS(oc);

    k->event = rpi_ts_mcu_event;
    k->send = rpi_ts_mcu_send;
    k->recv = rpi_ts_mcu_recv;
    device_class_set_legacy_reset(dc, rpi_ts_mcu_reset);
    dc->vmsd = &vmstate_rpi_ts_mcu;
    dc->desc = "Raspberry Pi 7\" Touch Display power/backlight MCU";
    pc->transfer = rpi_ts_mcu_dsi_transfer;
    pc->video_state = rpi_ts_mcu_video_state;
}

/* ---------------------------------------------------------------------- */
/* FT5406 touch controller */

#define FT_TD_STATUS        0x02
#define FT_TOUCH1           0x03
#define FT_ID_G_FIRMID      0xa6
#define FT_ID_G_FOCALTECH   0xa8
#define FT_ID_G_CHIP        0xa3
#define FT_EVENT_CONTACT    2

OBJECT_DECLARE_SIMPLE_TYPE(FT5406State, FT5406)

struct FT5406State {
    I2CSlave parent_obj;

    uint8_t regs[256];          /* writable configuration registers */
    uint8_t ptr;
    bool have_ptr;
    QemuInputHandlerState *hs;

    /* pointer state from the console, in panel pixels */
    int32_t abs_x, abs_y;
    bool button;
    /* what the touch registers report (latched at input sync) */
    bool touching;
    uint16_t touch_x, touch_y;

    /* properties */
    DeviceState *display;
    uint32_t width, height;
    bool invert_x, invert_y;
};

static uint8_t ft5406_reg(FT5406State *s, uint8_t reg)
{
    if (reg == FT_TD_STATUS) {
        return s->touching ? 1 : 0;
    }
    if (reg >= FT_TOUCH1 && reg < FT_TOUCH1 + 6) {
        if (!s->touching) {
            return 0xff;
        }
        switch (reg - FT_TOUCH1) {
        case 0:
            return FT_EVENT_CONTACT << 6 | (s->touch_x >> 8);
        case 1:
            return s->touch_x;
        case 2:
            return 0 << 4 | (s->touch_y >> 8);    /* touch id 0 */
        case 3:
            return s->touch_y;
        default:
            return 0;
        }
    }
    if (reg > FT_TOUCH1 && reg < FT_TOUCH1 + 6 * 10) {
        return 0xff;
    }
    switch (reg) {
    case FT_ID_G_CHIP:
        return 0x54;
    case FT_ID_G_FIRMID:
        return 0x10;
    case FT_ID_G_FOCALTECH:
        return 0x51;            /* not an EDT M09 vendor code: generic */
    }
    return s->regs[reg];
}

static int ft5406_event(I2CSlave *i2c, enum i2c_event event)
{
    FT5406State *s = FT5406(i2c);

    if (event == I2C_START_SEND) {
        s->have_ptr = false;
    }
    return 0;
}

static int ft5406_send(I2CSlave *i2c, uint8_t data)
{
    FT5406State *s = FT5406(i2c);

    if (!s->have_ptr) {
        s->ptr = data;
        s->have_ptr = true;
        return 0;
    }
    s->regs[s->ptr++] = data;
    return 0;
}

static uint8_t ft5406_recv(I2CSlave *i2c)
{
    FT5406State *s = FT5406(i2c);

    return ft5406_reg(s, s->ptr++);
}

static void ft5406_input_event(DeviceState *dev, QemuConsole *src,
                               QemuInputEvent *evt)
{
    FT5406State *s = FT5406(dev);

    switch (evt->type) {
    case INPUT_EVENT_KIND_ABS:
        if (evt->abs.axis == INPUT_AXIS_X) {
            s->abs_x = qemu_input_scale_axis(evt->abs.value,
                                             INPUT_EVENT_ABS_MIN,
                                             INPUT_EVENT_ABS_MAX,
                                             0, s->width - 1);
        } else if (evt->abs.axis == INPUT_AXIS_Y) {
            s->abs_y = qemu_input_scale_axis(evt->abs.value,
                                             INPUT_EVENT_ABS_MIN,
                                             INPUT_EVENT_ABS_MAX,
                                             0, s->height - 1);
        }
        break;
    case INPUT_EVENT_KIND_BTN:
        if (evt->btn.button == INPUT_BUTTON_LEFT) {
            s->button = evt->btn.down;
        }
        break;
    default:
        break;
    }
}

static void ft5406_input_sync(DeviceState *dev)
{
    FT5406State *s = FT5406(dev);
    int x = MIN(MAX(s->abs_x, 0), (int)s->width - 1);
    int y = MIN(MAX(s->abs_y, 0), (int)s->height - 1);

    s->touching = s->button;
    s->touch_x = s->invert_x ? s->width - 1 - x : x;
    s->touch_y = s->invert_y ? s->height - 1 - y : y;
    trace_ft5406_touch(s->touching, x, y);
}

static const QemuInputHandler ft5406_handler = {
    .name  = "FT5406 touchscreen",
    .mask  = INPUT_EVENT_MASK_BTN | INPUT_EVENT_MASK_ABS,
    .event = ft5406_input_event,
    .sync  = ft5406_input_sync,
};

static void ft5406_realize(DeviceState *dev, Error **errp)
{
    FT5406State *s = FT5406(dev);

    if (!s->width || !s->height || s->width > 4096 || s->height > 4096) {
        error_setg(errp, "ft5406: width and height must be 1..4096");
        return;
    }
    s->hs = qemu_input_handler_register(dev, &ft5406_handler);
    /*
     * Only the pointer on the display's own console touches the panel;
     * unbound, the handler would take absolute events from every console
     */
    if (s->display && s->display->id) {
        qemu_input_handler_bind(s->hs, s->display->id, 0, errp);
    }
}

static void ft5406_reset(DeviceState *dev)
{
    FT5406State *s = FT5406(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->ptr = 0;
    s->have_ptr = false;
    s->touching = s->button = false;
}

static const VMStateDescription vmstate_ft5406 = {
    .name = TYPE_FT5406,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, FT5406State),
        VMSTATE_UINT8_ARRAY(regs, FT5406State, 256),
        VMSTATE_UINT8(ptr, FT5406State),
        VMSTATE_BOOL(have_ptr, FT5406State),
        VMSTATE_INT32(abs_x, FT5406State),
        VMSTATE_INT32(abs_y, FT5406State),
        VMSTATE_BOOL(button, FT5406State),
        VMSTATE_BOOL(touching, FT5406State),
        VMSTATE_UINT16(touch_x, FT5406State),
        VMSTATE_UINT16(touch_y, FT5406State),
        VMSTATE_END_OF_LIST()
    }
};

static const Property ft5406_props[] = {
    DEFINE_PROP_LINK("display", FT5406State, display, TYPE_DEVICE,
                     DeviceState *),
    DEFINE_PROP_UINT32("width", FT5406State, width, 800),
    DEFINE_PROP_UINT32("height", FT5406State, height, 480),
    DEFINE_PROP_BOOL("invert-x", FT5406State, invert_x, true),
    DEFINE_PROP_BOOL("invert-y", FT5406State, invert_y, true),
};

static void ft5406_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(oc);

    k->event = ft5406_event;
    k->send = ft5406_send;
    k->recv = ft5406_recv;
    dc->realize = ft5406_realize;
    device_class_set_legacy_reset(dc, ft5406_reset);
    dc->vmsd = &vmstate_ft5406;
    dc->desc = "FocalTech FT5406 touch controller (RPi 7\" display)";
    set_bit(DEVICE_CATEGORY_INPUT, dc->categories);
    device_class_set_props(dc, ft5406_props);
}

static const TypeInfo rpi_touch_display_types[] = {
    {
        .name = TYPE_RPI_TS_MCU,
        .parent = TYPE_I2C_SLAVE,
        .instance_size = sizeof(RPiTSMCUState),
        .class_init = rpi_ts_mcu_class_init,
        .interfaces = (const InterfaceInfo[]) {
            { TYPE_MIPI_DSI_PERIPHERAL },
            { }
        },
    },
    {
        .name = TYPE_FT5406,
        .parent = TYPE_I2C_SLAVE,
        .instance_size = sizeof(FT5406State),
        .class_init = ft5406_class_init,
    },
};

DEFINE_TYPES(rpi_touch_display_types)
