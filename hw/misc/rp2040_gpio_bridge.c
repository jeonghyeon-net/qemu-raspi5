/*
 * RP2040 GPIO/SPI bridge of the Raspberry Pi AI Camera
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The AI Camera's RP2040 sits at I2C address 0x40 next to the IMX500
 * ("raspberrypi,rp2040-gpio-bridge", Linux's spi-rp2040-gpio-bridge
 * driver).  It drives the sensor's reset (GPIO 20), clock gate (21) and
 * LED (19), and forwards firmware to the sensor's SPI port from a flash
 * cache.  What is modelled:
 *
 *  - a read returns its 32-byte device info: status (bit 0 busy, bits
 *    8..31 the GPIO levels), MD5 of the transfer buffer, firmware version
 *    and a 64-bit id, all little-endian;
 *  - the 10-byte commands (0x81 cmd addr32 len32) GPIO_ST_CL (set/clear
 *    the levels) and GPIO_OE (the output enables);
 *  - the direct chip select command (0x00 0x07 level).
 *
 * The data path (0x80/0x82 buffer writes, the cache and the SPI
 * transfers that load the IMX500's network firmware) is accepted and
 * dropped: the sensor model runs in image-only mode.  The GPIO levels
 * are the "gpio-levels" property and the "gpio-out" lines.
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qapi/error.h"
#include "hw/i2c/i2c.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/rp2040_gpio_bridge.h"
#include "migration/vmstate.h"
#include "trace.h"

#define BRIDGE_NUM_GPIO         24
#define BRIDGE_INFO_SIZE        32
#define BRIDGE_CMD_MAX          18

#define DIRECT_PREFIX           0x00
#define DIRECT_CMD_CS           0x07
#define WRITE_DATA_PREFIX       0x80
#define FIXED_SIZE_CMD_PREFIX   0x81
#define WRITE_DATA_UPPER_PREFIX 0x82

#define CMD_GPIO_ST_CL          0x0b
#define CMD_GPIO_OE             0x0c

#define BRIDGE_FW_VERSION       2
#define BRIDGE_ID               0xe6614c311b2a4a2bULL

struct RP2040GpioBridgeState {
    I2CSlave parent_obj;

    uint8_t cmd[BRIDGE_CMD_MAX];
    uint8_t len;
    uint8_t rd;
    uint32_t level;             /* bits 8..31: GPIO 0..23 */
    uint32_t oe;
    bool cs;
    qemu_irq out[BRIDGE_NUM_GPIO];
};

static void bridge_update(RP2040GpioBridgeState *s, uint32_t old)
{
    for (int i = 0; i < BRIDGE_NUM_GPIO; i++) {
        uint32_t bit = 1u << (i + 8);

        if ((old ^ s->level) & bit) {
            qemu_set_irq(s->out[i], !!(s->level & bit));
        }
    }
}

static void bridge_command(RP2040GpioBridgeState *s)
{
    uint32_t a, b, old = s->level;

    if (s->len == 3 && s->cmd[0] == DIRECT_PREFIX &&
        s->cmd[1] == DIRECT_CMD_CS) {
        s->cs = s->cmd[2];
        return;
    }
    if (s->len != 10 || s->cmd[0] != FIXED_SIZE_CMD_PREFIX) {
        return;
    }
    a = ldl_le_p(&s->cmd[2]);
    b = ldl_le_p(&s->cmd[6]);
    switch (s->cmd[1]) {
    case CMD_GPIO_ST_CL:
        s->level = (s->level | a) & ~b & ~0xffu;
        trace_rp2040_bridge_gpio(s->level >> 8, s->oe >> 8);
        bridge_update(s, old);
        break;
    case CMD_GPIO_OE:
        s->oe = a & ~0xffu;
        trace_rp2040_bridge_gpio(s->level >> 8, s->oe >> 8);
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "rp2040-gpio-bridge: command 0x%02x\n",
                      s->cmd[1]);
    }
}

static int bridge_event(I2CSlave *i2c, enum i2c_event event)
{
    RP2040GpioBridgeState *s = RP2040_GPIO_BRIDGE(i2c);

    switch (event) {
    case I2C_START_SEND:
        s->len = 0;
        break;
    case I2C_START_RECV:
        s->rd = 0;
        break;
    case I2C_FINISH:
        if (s->len && s->cmd[0] != WRITE_DATA_PREFIX &&
            s->cmd[0] != WRITE_DATA_UPPER_PREFIX) {
            bridge_command(s);
        }
        s->len = 0;
        break;
    default:
        break;
    }
    return 0;
}

static int bridge_send(I2CSlave *i2c, uint8_t data)
{
    RP2040GpioBridgeState *s = RP2040_GPIO_BRIDGE(i2c);

    /* buffer data (up to 4 KiB per write) is dropped */
    if (s->len < BRIDGE_CMD_MAX) {
        s->cmd[s->len] = data;
    }
    if (s->len < 255) {
        s->len++;
    }
    return 0;
}

static uint8_t bridge_recv(I2CSlave *i2c)
{
    RP2040GpioBridgeState *s = RP2040_GPIO_BRIDGE(i2c);
    uint8_t info[BRIDGE_INFO_SIZE] = { 0 };
    uint8_t v;

    stl_le_p(&info[0], s->level & ~1u);         /* never busy */
    /* info[4..19]: MD5 of an empty buffer cache, zero */
    stl_le_p(&info[20], BRIDGE_FW_VERSION);
    stq_le_p(&info[24], BRIDGE_ID);
    v = s->rd < BRIDGE_INFO_SIZE ? info[s->rd] : 0;
    s->rd++;
    return v;
}

static void bridge_reset(DeviceState *dev)
{
    RP2040GpioBridgeState *s = RP2040_GPIO_BRIDGE(dev);
    uint32_t old = s->level;

    s->len = 0;
    s->rd = 0;
    s->level = 0;
    s->oe = 0;
    s->cs = true;
    bridge_update(s, old);
}

static void bridge_init(Object *obj)
{
    RP2040GpioBridgeState *s = RP2040_GPIO_BRIDGE(obj);

    qdev_init_gpio_out_named(DEVICE(obj), s->out, "gpio-out",
                             BRIDGE_NUM_GPIO);
    object_property_add_uint32_ptr(obj, "gpio-levels", &s->level,
                                   OBJ_PROP_FLAG_READ);
}

static const VMStateDescription vmstate_bridge = {
    .name = TYPE_RP2040_GPIO_BRIDGE,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, RP2040GpioBridgeState),
        VMSTATE_UINT8_ARRAY(cmd, RP2040GpioBridgeState, BRIDGE_CMD_MAX),
        VMSTATE_UINT8(len, RP2040GpioBridgeState),
        VMSTATE_UINT8(rd, RP2040GpioBridgeState),
        VMSTATE_UINT32(level, RP2040GpioBridgeState),
        VMSTATE_UINT32(oe, RP2040GpioBridgeState),
        VMSTATE_BOOL(cs, RP2040GpioBridgeState),
        VMSTATE_END_OF_LIST()
    }
};

static void bridge_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(oc);

    dc->desc = "RP2040 GPIO/SPI bridge (Raspberry Pi AI Camera)";
    dc->vmsd = &vmstate_bridge;
    device_class_set_legacy_reset(dc, bridge_reset);
    k->event = bridge_event;
    k->send = bridge_send;
    k->recv = bridge_recv;
}

static const TypeInfo bridge_info = {
    .name = TYPE_RP2040_GPIO_BRIDGE,
    .parent = TYPE_I2C_SLAVE,
    .instance_size = sizeof(RP2040GpioBridgeState),
    .instance_init = bridge_init,
    .class_init = bridge_class_init,
};

static void bridge_register_types(void)
{
    type_register_static(&bridge_info);
}

type_init(bridge_register_types)
