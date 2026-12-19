/*
 * Raspberry Pi PoE+ HAT
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The HAT's microcontroller sits at I2C address 0x51 on the ID pins'
 * bus (the Pi 5's RP1 I2C0), with 16-bit (big-endian) register
 * addresses, 8-bit registers and an auto-incrementing register pointer,
 * as Linux's poe-core regmap (the rpi-poe-plus overlay's "i2c" mode) and
 * the firmware's GET/SET_POE_HAT_VAL mailbox tags (its default mode) use
 * them:
 *
 *   0x00f0      fan PWM duty, 0-255 (pwm-raspberrypi-poe)
 *   0x00f2/f3   ADC (16 bits, little-endian): the current the HAT
 *               supplies, 9821 counts per 3.3 A (rpi-poe-power-supply)
 *   0x00f4      flags: bit 0 the switch negotiated 802.3at (PoE+, 5 A
 *               on the 5 V side; else 802.3af, 2.5 A), bit 1 over-
 *               current, write 1 to clear
 *
 * The fan's speed follows the duty ("fan-rpm", which the board's thermal
 * model takes as airflow over the SoC); "current" (mA), "at" and
 * "overcurrent" set what the HAT reports.
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "hw/i2c/i2c.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/rpi_poe_hat.h"
#include "migration/vmstate.h"
#include "trace.h"

#define POE_REG_PWM             0xf0
#define POE_REG_ADC             0xf2
#define POE_REG_FLAGS           0xf4
#define  POE_FLAG_AT            BIT(0)
#define  POE_FLAG_OC            BIT(1)

/* the fan's speed at full duty (no tachometer the Pi could read) */
#define POE_FAN_MAX_RPM         7000

struct RPiPoEHatState {
    I2CSlave parent_obj;

    uint16_t ptr;
    uint8_t ptr_bytes;          /* of the register address received */
    uint8_t duty;
    bool overcurrent;

    /* what the HAT reports */
    uint32_t current_ma;
    bool at;
};

static uint8_t poe_read(RPiPoEHatState *s, uint16_t reg)
{
    uint32_t adc = MIN((uint64_t)s->current_ma * 9821 / 3300, 0xffff);

    switch (reg) {
    case POE_REG_PWM:
        return s->duty;
    case POE_REG_ADC:
        return adc;
    case POE_REG_ADC + 1:
        return adc >> 8;
    case POE_REG_FLAGS:
        return (s->at ? POE_FLAG_AT : 0) | (s->overcurrent ? POE_FLAG_OC : 0);
    default:
        return 0;
    }
}

static void poe_write(RPiPoEHatState *s, uint16_t reg, uint8_t val)
{
    trace_rpi_poe_hat_write(reg, val);
    switch (reg) {
    case POE_REG_PWM:
        if (val != s->duty) {
            s->duty = val;
            trace_rpi_poe_hat_fan(val, rpi_poe_hat_fan_rpm(s));
        }
        break;
    case POE_REG_FLAGS:
        if (val & POE_FLAG_OC) {
            s->overcurrent = false;
        }
        break;
    }
}

uint32_t rpi_poe_hat_fan_rpm(RPiPoEHatState *s)
{
    return s->duty * POE_FAN_MAX_RPM / 255;
}

/* The firmware's registers are the HAT's from 0xf0, read 16 bits wide */
uint32_t rpi_poe_hat_fw_get(RPiPoEHatState *s, uint32_t reg)
{
    uint16_t r = POE_REG_PWM + reg;

    return poe_read(s, r) | poe_read(s, r + 1) << 8;
}

void rpi_poe_hat_fw_set(RPiPoEHatState *s, uint32_t reg, uint32_t val)
{
    poe_write(s, POE_REG_PWM + reg, val);
}

static int poe_event(I2CSlave *i2c, enum i2c_event event)
{
    RPiPoEHatState *s = RPI_POE_HAT(i2c);

    if (event == I2C_START_SEND) {
        s->ptr_bytes = 0;
    }
    return 0;
}

static int poe_send(I2CSlave *i2c, uint8_t data)
{
    RPiPoEHatState *s = RPI_POE_HAT(i2c);

    if (s->ptr_bytes < 2) {
        s->ptr = s->ptr << 8 | data;
        s->ptr_bytes++;
    } else {
        poe_write(s, s->ptr++, data);
    }
    return 0;
}

static uint8_t poe_recv(I2CSlave *i2c)
{
    RPiPoEHatState *s = RPI_POE_HAT(i2c);

    return poe_read(s, s->ptr++);
}

static void poe_get_rpm(Object *obj, Visitor *v, const char *name,
                        void *opaque, Error **errp)
{
    uint32_t rpm = rpi_poe_hat_fan_rpm(RPI_POE_HAT(obj));

    visit_type_uint32(v, name, &rpm, errp);
}

static void poe_get_bool(Object *obj, Visitor *v, const char *name,
                         void *opaque, Error **errp)
{
    visit_type_bool(v, name, opaque, errp);
}

static void poe_set_bool(Object *obj, Visitor *v, const char *name,
                         void *opaque, Error **errp)
{
    bool val;

    if (visit_type_bool(v, name, &val, errp)) {
        *(bool *)opaque = val;
    }
}

static void poe_reset(DeviceState *dev)
{
    RPiPoEHatState *s = RPI_POE_HAT(dev);

    s->ptr = 0;
    s->ptr_bytes = 0;
    s->duty = 0;
}

static void poe_init(Object *obj)
{
    RPiPoEHatState *s = RPI_POE_HAT(obj);

    object_property_add_uint8_ptr(obj, "fan-duty", &s->duty,
                                  OBJ_PROP_FLAG_READ);
    object_property_add(obj, "fan-rpm", "uint32", NULL, poe_get_rpm, NULL,
                        NULL, NULL);
    object_property_add(obj, "overcurrent", "bool", NULL, poe_get_bool,
                        poe_set_bool, NULL, &s->overcurrent);
    object_property_add(obj, "at", "bool", NULL, poe_get_bool, poe_set_bool,
                        NULL, &s->at);
    object_property_add_uint32_ptr(obj, "current", &s->current_ma,
                                   OBJ_PROP_FLAG_READWRITE);
    /* a Pi 5 at moderate load, as the HAT's 5 V side sees it */
    s->current_ma = 900;
    s->at = true;
}

static const VMStateDescription vmstate_poe = {
    .name = TYPE_RPI_POE_HAT,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, RPiPoEHatState),
        VMSTATE_UINT16(ptr, RPiPoEHatState),
        VMSTATE_UINT8(ptr_bytes, RPiPoEHatState),
        VMSTATE_UINT8(duty, RPiPoEHatState),
        VMSTATE_BOOL(overcurrent, RPiPoEHatState),
        VMSTATE_UINT32(current_ma, RPiPoEHatState),
        VMSTATE_BOOL(at, RPiPoEHatState),
        VMSTATE_END_OF_LIST()
    }
};

static void poe_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(oc);

    dc->desc = "Raspberry Pi PoE+ HAT";
    dc->vmsd = &vmstate_poe;
    device_class_set_legacy_reset(dc, poe_reset);
    k->event = poe_event;
    k->send = poe_send;
    k->recv = poe_recv;
}

static const TypeInfo poe_info = {
    .name = TYPE_RPI_POE_HAT,
    .parent = TYPE_I2C_SLAVE,
    .instance_size = sizeof(RPiPoEHatState),
    .instance_init = poe_init,
    .class_init = poe_class_init,
};

static void poe_register_types(void)
{
    type_register_static(&poe_info);
}

type_init(poe_register_types)
