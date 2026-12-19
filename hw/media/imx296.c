/*
 * Sony IMX296 1.58 MP global shutter image sensor (Raspberry Pi Global
 * Shutter Camera)
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The register map as Linux's imx296 driver programs it (I2C, 16-bit
 * register addresses, auto-increment, little-endian multi-byte values):
 *
 *   0x3000      bit 0 standby
 *   0x300a      bit 0 master stop (XMSTA): streams when both are 0
 *   0x300d      bit 5 horizontal binning, bits 1:0 = 2 vertical binning
 *   0x300e      bit 0 v-flip, bit 1 h-flip (the readout)
 *   0x3010      VMAX: frame length (lines, 24 bits)
 *   0x3014      HMAX: line length (74.25 MHz clocks)
 *   0x301d      bit 0 latch the temperature into 0x301e (TMDOUT, 10 bits,
 *               T = 246.312 - 0.304 * TMDOUT)
 *   0x308d      SHS1: integration starts this many lines into the frame
 *               (exposure = VMAX - SHS1 lines, plus 14.26 us)
 *   0x3148      sensor info: model 296 << 6, bit 15 monochrome (IMX296LL)
 *   0x3204      gain, 0.1 dB steps
 *   0x3238      pattern generator (bit 0 on), 0x3244 its level
 *   0x3254      black level (10 bits)
 *   0x3300      bit 0/1 horizontal/vertical crop (ROI) on, 0x3310..0x3316
 *               its left, top, width, height
 *
 * Frames are RAW10 (Bayer RGGB, or monochrome with "mono"), of the scene
 * in hw/media/camera_scene.c seen through the inverse of the colour
 * matrix of the Raspberry Pi imx296 tuning; a reflectance of 1.0 reaches
 * full scale in 10 ms at unity gain.  The module is mounted upside down,
 * as the overlay's rotation=180 says.
 */

#include "qemu/osdep.h"
#include <math.h>
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "hw/i2c/i2c.h"
#include "hw/core/qdev-properties.h"
#include "hw/media/camera_scene.h"
#include "hw/media/csi2.h"
#include "migration/vmstate.h"
#include "qom/object.h"
#include "trace.h"

#define TYPE_IMX296 "imx296"
OBJECT_DECLARE_SIMPLE_TYPE(IMX296State, IMX296)

#define IMX296_ARRAY_W          1456
#define IMX296_ARRAY_H          1088
#define IMX296_REGS             0x10000
#define IMX296_OPCLK_HZ         74250000.0

#define R_CTRL00                0x3000
#define  CTRL00_STANDBY         BIT(0)
#define R_CTRL0A                0x300a
#define  CTRL0A_XMSTA           BIT(0)
#define R_CTRL0D                0x300d
#define  CTRL0D_HADD            BIT(5)
#define  CTRL0D_WINMODE_MASK    3
#define  CTRL0D_WINMODE_FD_BIN  2
#define R_CTRL0E                0x300e
#define  CTRL0E_VREVERSE        BIT(0)
#define  CTRL0E_HREVERSE        BIT(1)
#define R_VMAX                  0x3010
#define R_HMAX                  0x3014
#define R_TMDCTRL               0x301d
#define  TMDCTRL_LATCH          BIT(0)
#define R_TMDOUT                0x301e
#define R_SHS1                  0x308d
#define R_SENSOR_INFO           0x3148
#define R_GAIN                  0x3204
#define R_PGCTRL                0x3238
#define  PGCTRL_REGEN           BIT(0)
#define R_PGDATA1               0x3244
#define R_BLKLEVEL              0x3254
#define R_FID0_ROI              0x3300
#define  ROI_H_ON               BIT(0)
#define  ROI_V_ON               BIT(1)
#define R_ROIPH1                0x3310
#define R_ROIPV1                0x3312
#define R_ROIWH1                0x3314
#define R_ROIWV1                0x3316

struct IMX296State {
    I2CSlave parent_obj;

    uint8_t regs[IMX296_REGS];
    uint16_t addr;
    uint8_t nbytes;
    bool streaming;
    uint32_t sequence;
    int64_t next_frame;
    QEMUTimer *timer;

    CameraScene scene;
    uint16_t *frame;
    size_t frame_size;

    CSI2FrameHandler *handler;
    void *handler_opaque;

    /* properties */
    char *image;
    uint32_t rotation;
    bool moving;
    bool noise;
    bool shading;
    bool mono;
    int32_t temperature;
};

static unsigned imx296_r(IMX296State *s, unsigned a, unsigned n)
{
    unsigned v = 0;

    for (unsigned i = 0; i < n; i++) {
        v |= s->regs[a + i] << (8 * i);
    }
    return v;
}

static void imx296_w(IMX296State *s, unsigned a, unsigned n, unsigned v)
{
    for (unsigned i = 0; i < n; i++) {
        s->regs[a + i] = v >> (8 * i);
    }
}

static double imx296_line_s(IMX296State *s)
{
    return MAX(imx296_r(s, R_HMAX, 2), 100) / IMX296_OPCLK_HZ;
}

static int64_t imx296_frame_ns(IMX296State *s)
{
    unsigned vmax = MAX(imx296_r(s, R_VMAX, 3) & 0xfffff, 16);

    return (int64_t)(vmax * imx296_line_s(s) * 1e9);
}

static void imx296_frame(void *opaque)
{
    IMX296State *s = opaque;
    bool roi_h = s->regs[R_FID0_ROI] & ROI_H_ON;
    bool roi_v = s->regs[R_FID0_ROI] & ROI_V_ON;
    unsigned x0 = roi_h ? MIN(imx296_r(s, R_ROIPH1, 2), IMX296_ARRAY_W - 96)
                        : 0;
    unsigned y0 = roi_v ? MIN(imx296_r(s, R_ROIPV1, 2), IMX296_ARRAY_H - 88)
                        : 0;
    unsigned cw = roi_h ? imx296_r(s, R_ROIWH1, 2) : IMX296_ARRAY_W;
    unsigned ch = roi_v ? imx296_r(s, R_ROIWV1, 2) : IMX296_ARRAY_H;
    unsigned binh = (s->regs[R_CTRL0D] & CTRL0D_HADD) ? 2 : 1;
    unsigned binv = (s->regs[R_CTRL0D] & CTRL0D_WINMODE_MASK) ==
                    CTRL0D_WINMODE_FD_BIN ? 2 : 1;
    bool vflip = s->regs[R_CTRL0E] & CTRL0E_VREVERSE;
    bool hflip = s->regs[R_CTRL0E] & CTRL0E_HREVERSE;
    unsigned vmax = imx296_r(s, R_VMAX, 3) & 0xfffff;
    unsigned shs = imx296_r(s, R_SHS1, 3) & 0xfffff;
    double gain = pow(10.0, MIN(imx296_r(s, R_GAIN, 2), 480) / 200.0);
    double exposure = (vmax > shs ? vmax - shs : 1) * imx296_line_s(s) +
                      0.00001426;
    unsigned black = MIN(imx296_r(s, R_BLKLEVEL, 2), 1023);
    uint32_t scale = MIN(exposure / 0.010 * gain * (1023 - black) / 16384 *
                         65536, (double)UINT32_MAX);
    bool pattern = s->regs[R_PGCTRL] & PGCTRL_REGEN;
    unsigned w, h, x1, y1;
    CSI2Frame f;

    if (!s->streaming) {
        return;
    }
    s->next_frame += imx296_frame_ns(s);
    timer_mod(s->timer, s->next_frame);

    cw = MIN(MAX(cw, 2), IMX296_ARRAY_W - x0) & ~1;
    ch = MIN(MAX(ch, 2), IMX296_ARRAY_H - y0) & ~1;
    x1 = x0 + cw - 1;
    y1 = y0 + ch - 1;
    w = cw / binh;
    h = ch / binv;
    if ((size_t)w * h > s->frame_size) {
        s->frame_size = (size_t)w * h;
        s->frame = g_renew(uint16_t, s->frame, s->frame_size);
    }

    for (unsigned y = 0; y < h; y++) {
        unsigned wy = (y >> 1) * 2 * binv + (y & 1);
        unsigned py = vflip ? y1 - wy : y0 + wy;
        uint16_t *out = s->frame + (size_t)y * w;

        for (unsigned x = 0; x < w; x++) {
            unsigned wx = (x >> 1) * 2 * binh + (x & 1);
            unsigned px = hflip ? x1 - wx : x0 + wx;
            uint64_t v;

            if (pattern) {
                unsigned c = s->mono ? 1 : camera_cfa_colour(px, py);

                out[x] = camera_colour_bar(x, w, c) ?
                         MIN(imx296_r(s, R_PGDATA1, 2), 1023) : black;
                continue;
            }
            v = ((uint64_t)camera_scene_pixel(&s->scene, px, py,
                                              s->sequence) * scale) >> 16;
            if (s->noise) {
                uint32_t r = camera_hash32(px * 2654435761u ^ py * 40503u ^
                                           s->sequence * 2246822519u);

                v += ((r & 0xff) + (r >> 8 & 0xff) + (r >> 16 & 0xff)) / 192;
            }
            out[x] = MIN(v + black, 1023);
        }
    }

    f.width = w;
    f.height = h;
    f.bits = 10;
    f.vc = 0;
    f.dt = CSI2_DT_RAW10;
    f.sequence = s->sequence;
    f.pixels = s->frame;
    trace_imx296_frame(s->sequence, w, h, exposure * 1e6, gain * 1000);
    s->sequence++;
    if (s->handler) {
        s->handler(s->handler_opaque, &f);
    }
}

static void imx296_update_streaming(IMX296State *s)
{
    bool on = !(s->regs[R_CTRL00] & CTRL00_STANDBY) &&
              !(s->regs[R_CTRL0A] & CTRL0A_XMSTA);

    if (on == s->streaming) {
        return;
    }
    s->streaming = on;
    trace_imx296_streaming(on, imx296_frame_ns(s) / 1000);
    if (on) {
        s->sequence = 0;
        s->next_frame = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                        imx296_frame_ns(s);
        timer_mod(s->timer, s->next_frame);
    } else {
        timer_del(s->timer);
    }
}

static void imx296_write(IMX296State *s, unsigned a, uint8_t v)
{
    trace_imx296_write(a, v);
    switch (a) {
    case R_SENSOR_INFO ... R_SENSOR_INFO + 1:
    case R_TMDOUT ... R_TMDOUT + 1:
        return;
    case R_TMDCTRL:
        if (v & TMDCTRL_LATCH) {
            imx296_w(s, R_TMDOUT, 2,
                     lround((246.312 - s->temperature) / 0.304) & 0x3ff);
        }
        break;
    }
    s->regs[a] = v;
    if (a == R_CTRL00 || a == R_CTRL0A) {
        imx296_update_streaming(s);
    }
}

static int imx296_event(I2CSlave *i2c, enum i2c_event event)
{
    IMX296State *s = IMX296(i2c);

    if (event == I2C_START_SEND) {
        s->nbytes = 0;
    }
    return 0;
}

static int imx296_send(I2CSlave *i2c, uint8_t data)
{
    IMX296State *s = IMX296(i2c);

    if (s->nbytes < 2) {
        s->addr = s->nbytes ? (s->addr & 0xff00) | data : data << 8;
        s->nbytes++;
        return 0;
    }
    imx296_write(s, s->addr++, data);
    return 0;
}

static uint8_t imx296_recv(I2CSlave *i2c)
{
    IMX296State *s = IMX296(i2c);

    return s->regs[s->addr++];
}

static void imx296_connect(CSI2Source *src, CSI2FrameHandler *handler,
                           void *opaque)
{
    IMX296State *s = IMX296(src);

    s->handler = handler;
    s->handler_opaque = opaque;
}

static void imx296_reset(DeviceState *dev)
{
    IMX296State *s = IMX296(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->regs[R_CTRL00] = CTRL00_STANDBY;
    s->regs[R_CTRL0A] = CTRL0A_XMSTA;
    imx296_update_streaming(s);
    imx296_w(s, R_VMAX, 3, 1125);
    imx296_w(s, R_HMAX, 2, 1100);
    imx296_w(s, R_BLKLEVEL, 2, 0x3c);
    imx296_w(s, R_SENSOR_INFO, 2, 296 << 6 | (s->mono ? 0x8000 : 0));
    s->addr = 0;
    s->nbytes = 0;
}

static void imx296_realize(DeviceState *dev, Error **errp)
{
    IMX296State *s = IMX296(dev);
    /* CCM of the Raspberry Pi imx296 tuning at 4560 K and its grey */
    static const double ccm[3][3] = {
        { 2.15256, -0.84787, -0.30469 },
        { -0.48422, 2.28962, -0.80541 },
        { -0.15113, -0.53014, 1.68127 },
    };
    static const double wb[2] = { 0.3344, 0.5328 };
    /* the tuning's lens shading correction, see camera_scene.h */
    static const double vignetting[10] = {
        1.00228, 0.06951, 0.09960, 0.05232, 0.19591, 0.03299, -0.06732,
        -0.02417, -0.00385, 0.03800,
    };

    s->scene.width = IMX296_ARRAY_W;
    s->scene.height = IMX296_ARRAY_H;
    s->scene.rotation = s->rotation;
    s->scene.moving = s->moving;
    s->scene.mono = s->mono;
    s->scene.vignetting = s->shading ? vignetting : NULL;
    if (!camera_scene_build(&s->scene, s->image, ccm, wb, errp)) {
        return;
    }
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, imx296_frame, s);
}

static void imx296_unrealize(DeviceState *dev)
{
    IMX296State *s = IMX296(dev);

    timer_free(s->timer);
    camera_scene_free(&s->scene);
    g_free(s->frame);
}

static int imx296_post_load(void *opaque, int version_id)
{
    IMX296State *s = opaque;

    if (s->streaming) {
        timer_mod(s->timer, s->next_frame);
    }
    return 0;
}

static const VMStateDescription vmstate_imx296 = {
    .name = TYPE_IMX296,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = imx296_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, IMX296State),
        VMSTATE_UINT8_ARRAY(regs, IMX296State, IMX296_REGS),
        VMSTATE_UINT16(addr, IMX296State),
        VMSTATE_UINT8(nbytes, IMX296State),
        VMSTATE_BOOL(streaming, IMX296State),
        VMSTATE_UINT32(sequence, IMX296State),
        VMSTATE_INT64(next_frame, IMX296State),
        VMSTATE_END_OF_LIST()
    }
};

static const Property imx296_props[] = {
    DEFINE_PROP_STRING("image", IMX296State, image),
    DEFINE_PROP_UINT32("rotation", IMX296State, rotation, 180),
    DEFINE_PROP_BOOL("moving", IMX296State, moving, true),
    DEFINE_PROP_BOOL("noise", IMX296State, noise, true),
    DEFINE_PROP_BOOL("shading", IMX296State, shading, true),
    DEFINE_PROP_BOOL("mono", IMX296State, mono, false),
    DEFINE_PROP_INT32("temperature", IMX296State, temperature, 35),
};

static void imx296_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(oc);
    CSI2SourceClass *cc = CSI2_SOURCE_CLASS(oc);

    dc->desc = "Sony IMX296 global shutter image sensor";
    dc->realize = imx296_realize;
    dc->unrealize = imx296_unrealize;
    dc->vmsd = &vmstate_imx296;
    device_class_set_legacy_reset(dc, imx296_reset);
    device_class_set_props(dc, imx296_props);
    k->event = imx296_event;
    k->send = imx296_send;
    k->recv = imx296_recv;
    cc->connect = imx296_connect;
}

static const TypeInfo imx296_types[] = {
    {
        .name = TYPE_IMX296,
        .parent = TYPE_I2C_SLAVE,
        .instance_size = sizeof(IMX296State),
        .class_init = imx296_class_init,
        .interfaces = (const InterfaceInfo[]) {
            { TYPE_CSI2_SOURCE },
            { }
        },
    },
};

DEFINE_TYPES(imx296_types)
