/*
 * Dongwoon DW9807/DW9817 voice coil motor (lens focus) driver
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The focus actuator of the Raspberry Pi Camera Module 3 (a DW9817 at
 * I2C address 0x0c next to the IMX708), as Linux's dw9807-vcm driver
 * uses it: an 8-bit register pointer, then data with auto-increment.
 *
 *   0x02  control: bit 0 power down
 *   0x03  position, bits 9:8
 *   0x04  position, bits 7:0 (the move takes effect on this write)
 *   0x05  status: bit 0 busy (never: the lens moves at once)
 *
 * The lens position is the "position" property; powered down, the
 * spring returns the lens to 0 (infinity end).
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "hw/i2c/i2c.h"
#include "hw/media/dw9807.h"
#include "migration/vmstate.h"
#include "trace.h"

#define DW9807_REGS     8
#define R_CTL           0x02
#define  CTL_PD         BIT(0)
#define R_MSB           0x03
#define R_LSB           0x04
#define R_STATUS        0x05

struct DW9807State {
    I2CSlave parent_obj;

    uint8_t regs[DW9807_REGS];
    uint8_t ptr;
    bool have_ptr;
    uint16_t position;
};

unsigned dw9807_position(DW9807State *s)
{
    return (s->regs[R_CTL] & CTL_PD) ? 0 : s->position;
}

static int dw9807_event(I2CSlave *i2c, enum i2c_event event)
{
    DW9807State *s = DW9807(i2c);

    if (event == I2C_START_SEND) {
        s->have_ptr = false;
    }
    return 0;
}

static int dw9807_send(I2CSlave *i2c, uint8_t data)
{
    DW9807State *s = DW9807(i2c);

    if (!s->have_ptr) {
        s->ptr = data;
        s->have_ptr = true;
        return 0;
    }
    if (s->ptr < DW9807_REGS && s->ptr != R_STATUS) {
        s->regs[s->ptr] = data;
        if (s->ptr == R_LSB) {
            s->position = (s->regs[R_MSB] & 3) << 8 | data;
            trace_dw9807_position(s->position);
        } else if (s->ptr == R_CTL) {
            trace_dw9807_control(data);
        }
    }
    s->ptr++;
    return 0;
}

static uint8_t dw9807_recv(I2CSlave *i2c)
{
    DW9807State *s = DW9807(i2c);
    uint8_t v = s->ptr < DW9807_REGS ? s->regs[s->ptr] : 0;

    s->ptr++;
    return v;
}

static void dw9807_reset(DeviceState *dev)
{
    DW9807State *s = DW9807(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->ptr = 0;
    s->have_ptr = false;
    s->position = 0;
}

static void dw9807_get_position(Object *obj, Visitor *v, const char *name,
                                void *opaque, Error **errp)
{
    uint32_t pos = dw9807_position(DW9807(obj));

    visit_type_uint32(v, name, &pos, errp);
}

static const VMStateDescription vmstate_dw9807 = {
    .name = TYPE_DW9807,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, DW9807State),
        VMSTATE_UINT8_ARRAY(regs, DW9807State, DW9807_REGS),
        VMSTATE_UINT8(ptr, DW9807State),
        VMSTATE_BOOL(have_ptr, DW9807State),
        VMSTATE_UINT16(position, DW9807State),
        VMSTATE_END_OF_LIST()
    }
};

static void dw9807_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(oc);

    dc->desc = "Dongwoon DW9807/DW9817 lens voice coil motor driver";
    dc->vmsd = &vmstate_dw9807;
    device_class_set_legacy_reset(dc, dw9807_reset);
    k->event = dw9807_event;
    k->send = dw9807_send;
    k->recv = dw9807_recv;
    object_class_property_add(oc, "position", "uint32", NULL,
                              dw9807_get_position,
                              NULL, NULL, NULL);
    object_class_property_set_description(oc, "position",
        "Lens position, 0 (infinity end) to 1023");
}

static const TypeInfo dw9807_info = {
    .name = TYPE_DW9807,
    .parent = TYPE_I2C_SLAVE,
    .instance_size = sizeof(DW9807State),
    .class_init = dw9807_class_init,
};

static void dw9807_register_types(void)
{
    type_register_static(&dw9807_info);
}

type_init(dw9807_register_types)
