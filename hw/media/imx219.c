/*
 * Sony IMX219 8 MP image sensor (Raspberry Pi Camera Module 2)
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The CCI (I2C, 16-bit register addresses, auto-increment) register map
 * as Linux's imx219 driver programs it, and a CSI-2 transmitter that
 * streams RAW10/RAW8 Bayer frames to the receiver it is connected to
 * (see hw/media/csi2.h) while MODE_SELECT is 1:
 *
 *   0x0000      model id 0x0219 (read only)
 *   0x0100      mode select: 1 = streaming
 *   0x0114      CSI lane mode (1: 2 lanes, 3: 4 lanes) -> pixel rate
 *   0x0157      analogue gain: 256 / (256 - x)
 *   0x0158      digital gain, 8.8 fixed point
 *   0x015a      coarse integration time (lines)
 *   0x0160      frame length (lines), 0x0162 line length (pixel clocks)
 *   0x0164..    readout window (x/y start/end in the 3280x2464 array)
 *   0x016c      x/y output size
 *   0x0172      orientation: bit 0 h-flip, bit 1 v-flip
 *   0x0174/5    binning (0 none, 1 x2, 3 analogue x2)
 *   0x018c      CSI data format (0x0a0a RAW10, 0x0808 RAW8)
 *   0x0600      test pattern (1 solid, 2 colour bars, 3 grey fade, 4 PN9)
 *   0x0602..    test pattern R, Gr, B, Gb (10 bits)
 *
 * The pixel array (RGGB colour filter) sees a scene (hw/media/
 * camera_scene.c): by default a generated, deterministic one, or a binary
 * PPM image given with the "image" property, its raw response the inverse
 * of the colour matrix of the Raspberry Pi imx219 tuning at 4650 K, so a
 * pipeline using that tuning reproduces it. The level a pixel reaches is
 * proportional to exposure time and gains: a reflectance of 1.0 reaches
 * full scale in 10 ms at unity gain. The lens darkens and tints the
 * corners the way the tuning's lens shading tables expect ("shading"
 * property). The module is mounted upside down, as the Raspberry Pi
 * overlay's rotation=180 says, so with the flips libcamera then applies
 * the image comes out upright.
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

#define TYPE_IMX219 "imx219"
OBJECT_DECLARE_SIMPLE_TYPE(IMX219State, IMX219)

#define IMX219_ARRAY_W          3280
#define IMX219_ARRAY_H          2464
#define IMX219_REGS             0x10000

#define R_MODEL_ID              0x0000
#define R_MODE_SELECT           0x0100
#define R_CSI_LANE_MODE         0x0114
#define R_ANALOG_GAIN           0x0157
#define R_DIGITAL_GAIN          0x0158
#define R_EXPOSURE              0x015a
#define R_FRM_LENGTH            0x0160
#define R_LINE_LENGTH           0x0162
#define R_X_ADD_STA             0x0164
#define R_X_ADD_END             0x0166
#define R_Y_ADD_STA             0x0168
#define R_Y_ADD_END             0x016a
#define R_X_OUTPUT_SIZE         0x016c
#define R_Y_OUTPUT_SIZE         0x016e
#define R_ORIENTATION           0x0172
#define R_BINNING_H             0x0174
#define R_BINNING_V             0x0175
#define R_CSI_DATA_FORMAT       0x018c
#define R_TEST_PATTERN          0x0600
#define R_TESTP_RED             0x0602

struct IMX219State {
    I2CSlave parent_obj;

    uint8_t regs[IMX219_REGS];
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
};

static unsigned imx219_r16(IMX219State *s, unsigned a)
{
    return s->regs[a] << 8 | s->regs[a + 1];
}

/* ---------------------------------------------------------------------- */
/* Scene */

/*
 * Lens shading of the module, at (u, v) in the upright image: log of the
 * relative response, fitted to the Raspberry Pi imx219 tuning's ALSC
 * tables (luminance, and the colour tables at 4650 K) so that the IPA's
 * lens shading correction flattens it out again.
 */
static const float imx219_shading_fit[3][17] = {
    /*
     * terms: 1, X, Y, X2, XY, Y2, X2Y, XY2, X3, Y3, X4, X2Y2, Y4, X4Y2,
     * X2Y4, X6, Y6 (X, Y from -1 to 1 across the image)
     */
    { 0.46687f, 0.02420f, 0.01098f, 0.44288f, -0.00073f, 0.26492f, -0.00264f,
      -0.00970f, -0.02218f, -0.00586f, -0.14755f, -0.15309f, -0.06721f,
      -0.07791f, -0.01241f, -0.03914f, -0.00507f },     /* R / G */
    { -0.00939f, 0.03734f, 0.02059f, 1.38306f, 0.00073f, 0.79513f, -0.00491f,
      -0.00655f, -0.01909f, -0.00989f, -0.64614f, -0.83777f, -0.21893f,
      0.30601f, 0.26543f, 0.13696f, 0.01104f },         /* luminance */
    { 0.50958f, -0.00180f, -0.00318f, -0.10281f, -0.00046f, -0.05732f,
      0.00141f, 0.00010f, 0.00330f, 0.00336f, 0.07652f, 0.10317f, 0.02465f,
      -0.04212f, -0.01787f, -0.00754f, 0.00063f },      /* B / G */
};

static float imx219_shading(float u, float v, unsigned c)
{
    float X = 2 * u - 1, Y = 2 * v - 1;
    float b[17] = {
        1, X, Y, X * X, X * Y, Y * Y, X * X * Y, X * Y * Y, X * X * X,
        Y * Y * Y, X * X * X * X, X * X * Y * Y, Y * Y * Y * Y,
        X * X * X * X * Y * Y, X * X * Y * Y * Y * Y, X * X * X * X * X * X,
        Y * Y * Y * Y * Y * Y,
    };
    float lum = 0, col = 0;

    for (int i = 0; i < 17; i++) {
        lum += imx219_shading_fit[1][i] * b[i];
        if (c != 1) {
            col += imx219_shading_fit[c][i] * b[i];
        }
    }
    if (c != 1) {
        col -= imx219_shading_fit[c][0];
    }
    return expf(-lum - col);
}

/* ---------------------------------------------------------------------- */
/* Frames */

static double imx219_pixel_rate(IMX219State *s)
{
    return s->regs[R_CSI_LANE_MODE] == 3 ? 281.6e6 : 182.4e6;
}

static int64_t imx219_frame_ns(IMX219State *s)
{
    unsigned fll = MAX(imx219_r16(s, R_FRM_LENGTH), 16);
    unsigned llp = MAX(imx219_r16(s, R_LINE_LENGTH), 0xd78);

    return (int64_t)((double)fll * llp / imx219_pixel_rate(s) * 1e9);
}

static uint16_t imx219_test_pattern(IMX219State *s, unsigned tp, unsigned x,
                                    unsigned y, unsigned w, unsigned h,
                                    unsigned c, unsigned site)
{
    switch (tp) {
    case 1:
        /* R, Gr, B, Gb */
        return imx219_r16(s, R_TESTP_RED + 2 * site) & 0x3ff;
    case 2:
        return camera_colour_bar(x, w, c) ? 1023 : 0;
    case 3:
        return camera_colour_bar(x, w, c) ?
               1023 * (h - 1 - y) / MAX(h - 1, 1) : 0;
    default:
        return camera_hash32(y * w + x) & 0x3ff;
    }
}

static void imx219_frame(void *opaque)
{
    IMX219State *s = opaque;
    unsigned w = imx219_r16(s, R_X_OUTPUT_SIZE);
    unsigned h = imx219_r16(s, R_Y_OUTPUT_SIZE);
    unsigned xs = imx219_r16(s, R_X_ADD_STA), xe = imx219_r16(s, R_X_ADD_END);
    unsigned ys = imx219_r16(s, R_Y_ADD_STA), ye = imx219_r16(s, R_Y_ADD_END);
    unsigned binh = s->regs[R_BINNING_H] ? 2 : 1;
    unsigned binv = s->regs[R_BINNING_V] ? 2 : 1;
    bool hflip = s->regs[R_ORIENTATION] & 1, vflip = s->regs[R_ORIENTATION] & 2;
    unsigned bits = s->regs[R_CSI_DATA_FORMAT + 1] == 8 ? 8 : 10;
    unsigned tp = imx219_r16(s, R_TEST_PATTERN);
    double again = 256.0 / (256 - MIN(s->regs[R_ANALOG_GAIN], 232));
    double dgain = MAX(imx219_r16(s, R_DIGITAL_GAIN), 0x100) / 256.0;
    double line_s = MAX(imx219_r16(s, R_LINE_LENGTH), 0xd78) /
                    imx219_pixel_rate(s);
    double exposure = imx219_r16(s, R_EXPOSURE) * line_s;
    /* array value 16384 (reflectance 1) -> 1023 - 64 in 10 ms */
    uint32_t scale = MIN(exposure / 0.010 * again * dgain * 959.0 / 16384 *
                         65536, (double)UINT32_MAX);
    int64_t period = imx219_frame_ns(s);
    CSI2Frame f;

    if (!s->streaming) {
        return;
    }
    s->next_frame += period;
    timer_mod(s->timer, s->next_frame);

    xe = MIN(MAX(xe, xs), IMX219_ARRAY_W - 1);
    ye = MIN(MAX(ye, ys), IMX219_ARRAY_H - 1);
    if (!w || !h || w > IMX219_ARRAY_W || h > IMX219_ARRAY_H) {
        qemu_log_mask(LOG_GUEST_ERROR, "imx219: bad output size %ux%u\n",
                      w, h);
        return;
    }
    if ((size_t)w * h > s->frame_size) {
        s->frame_size = (size_t)w * h;
        s->frame = g_renew(uint16_t, s->frame, s->frame_size);
    }

    for (unsigned y = 0; y < h; y++) {
        unsigned wy = (y >> 1) * 2 * binv + (y & 1);
        unsigned py = vflip ? ye - MIN(wy, ye - ys) : ys + MIN(wy, ye - ys);
        uint16_t *out = s->frame + (size_t)y * w;

        for (unsigned x = 0; x < w; x++) {
            unsigned wx = (x >> 1) * 2 * binh + (x & 1);
            unsigned px = hflip ? xe - MIN(wx, xe - xs) : xs + MIN(wx, xe - xs);
            unsigned c = camera_cfa_colour(px, py);
            uint32_t v, sig;

            if (tp) {
                unsigned site = (px & 1) ? ((py & 1) ? 3 : 1) :
                                           ((py & 1) ? 2 : 0);

                v = imx219_test_pattern(s, tp, x, y, w, h, c, site);
                out[x] = bits == 8 ? v >> 2 : v;
                continue;
            }
            sig = camera_scene_pixel(&s->scene, px, py, s->sequence);
            v = ((uint64_t)sig * scale) >> 16;
            if (s->noise) {
                /* deterministic noise of about one code */
                uint32_t r = camera_hash32(px * 2654435761u ^ py * 40503u ^
                                    s->sequence * 2246822519u);
                v += ((r & 0xff) + (r >> 8 & 0xff) + (r >> 16 & 0xff)) / 192;
            } else {
                v += 2;
            }
            v = MIN(v + 62, 1023);
            out[x] = bits == 8 ? v >> 2 : v;
        }
    }

    f.width = w;
    f.height = h;
    f.bits = bits;
    f.vc = 0;
    f.dt = bits == 8 ? CSI2_DT_RAW8 : CSI2_DT_RAW10;
    f.sequence = s->sequence;
    f.pixels = s->frame;
    trace_imx219_frame(s->sequence, w, h, bits, exposure * 1e6, again, dgain);
    s->sequence++;
    if (s->handler) {
        s->handler(s->handler_opaque, &f);
    }
}

static void imx219_set_streaming(IMX219State *s, bool on)
{
    if (on == s->streaming) {
        return;
    }
    s->streaming = on;
    trace_imx219_streaming(on);
    if (on) {
        s->sequence = 0;
        /* the first frame ends one frame time after streaming starts */
        s->next_frame = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                        imx219_frame_ns(s);
        timer_mod(s->timer, s->next_frame);
    } else {
        timer_del(s->timer);
    }
}

/* ---------------------------------------------------------------------- */
/* CCI */

static void imx219_write(IMX219State *s, unsigned a, uint8_t v)
{
    trace_imx219_write(a, v);
    switch (a) {
    case R_MODEL_ID:
    case R_MODEL_ID + 1:
        return;
    case R_MODE_SELECT:
        s->regs[a] = v & 1;
        imx219_set_streaming(s, v & 1);
        return;
    }
    s->regs[a] = v;
}

static int imx219_event(I2CSlave *i2c, enum i2c_event event)
{
    IMX219State *s = IMX219(i2c);

    if (event == I2C_START_SEND) {
        s->nbytes = 0;
    }
    return 0;
}

static int imx219_send(I2CSlave *i2c, uint8_t data)
{
    IMX219State *s = IMX219(i2c);

    if (s->nbytes < 2) {
        s->addr = s->nbytes ? (s->addr & 0xff00) | data : data << 8;
        s->nbytes++;
        return 0;
    }
    imx219_write(s, s->addr++, data);
    return 0;
}

static uint8_t imx219_recv(I2CSlave *i2c)
{
    IMX219State *s = IMX219(i2c);

    return s->regs[s->addr++];
}

/* ---------------------------------------------------------------------- */

static void imx219_connect(CSI2Source *src, CSI2FrameHandler *handler,
                           void *opaque)
{
    IMX219State *s = IMX219(src);

    s->handler = handler;
    s->handler_opaque = opaque;
}

static void imx219_reset(DeviceState *dev)
{
    IMX219State *s = IMX219(dev);

    imx219_set_streaming(s, false);
    memset(s->regs, 0, sizeof(s->regs));
    s->regs[R_MODEL_ID] = 0x02;
    s->regs[R_MODEL_ID + 1] = 0x19;
    s->regs[R_CSI_LANE_MODE] = 1;
    s->regs[R_ANALOG_GAIN] = 0;
    s->regs[R_DIGITAL_GAIN] = 1;
    s->regs[R_EXPOSURE] = 0x03;
    s->regs[R_EXPOSURE + 1] = 0xe8;
    s->regs[R_FRM_LENGTH] = 0x0a;
    s->regs[R_FRM_LENGTH + 1] = 0xa8;
    s->regs[R_LINE_LENGTH] = 0x0d;
    s->regs[R_LINE_LENGTH + 1] = 0x78;
    s->regs[R_X_ADD_END] = (IMX219_ARRAY_W - 1) >> 8;
    s->regs[R_X_ADD_END + 1] = (IMX219_ARRAY_W - 1) & 0xff;
    s->regs[R_Y_ADD_END] = (IMX219_ARRAY_H - 1) >> 8;
    s->regs[R_Y_ADD_END + 1] = (IMX219_ARRAY_H - 1) & 0xff;
    s->regs[R_X_OUTPUT_SIZE] = IMX219_ARRAY_W >> 8;
    s->regs[R_X_OUTPUT_SIZE + 1] = IMX219_ARRAY_W & 0xff;
    s->regs[R_Y_OUTPUT_SIZE] = IMX219_ARRAY_H >> 8;
    s->regs[R_Y_OUTPUT_SIZE + 1] = IMX219_ARRAY_H & 0xff;
    s->regs[R_CSI_DATA_FORMAT] = 0x0a;
    s->regs[R_CSI_DATA_FORMAT + 1] = 0x0a;
    s->addr = 0;
    s->nbytes = 0;
}

static void imx219_realize(DeviceState *dev, Error **errp)
{
    IMX219State *s = IMX219(dev);
    /* CCM of the Raspberry Pi imx219 tuning at 4650 K and its grey */
    static const double ccm[3][3] = {
        { 2.18174, -0.70887, -0.47287 },
        { -0.70196, 2.76426, -1.06231 },
        { -0.25157, -0.71978, 1.97135 },
    };
    static const double wb[2] = { 0.6756, 0.6433 };     /* R/G, B/G */

    s->scene.width = IMX219_ARRAY_W;
    s->scene.height = IMX219_ARRAY_H;
    s->scene.rotation = s->rotation;
    s->scene.moving = s->moving;
    s->scene.shading = s->shading ? imx219_shading : NULL;
    if (!camera_scene_build(&s->scene, s->image, ccm, wb, errp)) {
        return;
    }
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, imx219_frame, s);
}

static void imx219_unrealize(DeviceState *dev)
{
    IMX219State *s = IMX219(dev);

    timer_free(s->timer);
    camera_scene_free(&s->scene);
    g_free(s->frame);
}

static int imx219_post_load(void *opaque, int version_id)
{
    IMX219State *s = opaque;

    if (s->streaming) {
        timer_mod(s->timer, s->next_frame);
    }
    return 0;
}

static const VMStateDescription vmstate_imx219 = {
    .name = TYPE_IMX219,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = imx219_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, IMX219State),
        VMSTATE_UINT8_ARRAY(regs, IMX219State, IMX219_REGS),
        VMSTATE_UINT16(addr, IMX219State),
        VMSTATE_UINT8(nbytes, IMX219State),
        VMSTATE_BOOL(streaming, IMX219State),
        VMSTATE_UINT32(sequence, IMX219State),
        VMSTATE_INT64(next_frame, IMX219State),
        VMSTATE_END_OF_LIST()
    }
};

static const Property imx219_props[] = {
    DEFINE_PROP_STRING("image", IMX219State, image),
    DEFINE_PROP_UINT32("rotation", IMX219State, rotation, 180),
    DEFINE_PROP_BOOL("moving", IMX219State, moving, true),
    DEFINE_PROP_BOOL("noise", IMX219State, noise, true),
    DEFINE_PROP_BOOL("shading", IMX219State, shading, true),
};

static void imx219_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(oc);
    CSI2SourceClass *cc = CSI2_SOURCE_CLASS(oc);

    dc->desc = "Sony IMX219 image sensor";
    dc->realize = imx219_realize;
    dc->unrealize = imx219_unrealize;
    dc->vmsd = &vmstate_imx219;
    device_class_set_legacy_reset(dc, imx219_reset);
    device_class_set_props(dc, imx219_props);
    k->event = imx219_event;
    k->send = imx219_send;
    k->recv = imx219_recv;
    cc->connect = imx219_connect;
}

static const TypeInfo imx219_types[] = {
    {
        .name = TYPE_IMX219,
        .parent = TYPE_I2C_SLAVE,
        .instance_size = sizeof(IMX219State),
        .class_init = imx219_class_init,
        .interfaces = (const InterfaceInfo[]) {
            { TYPE_CSI2_SOURCE },
            { }
        },
    },
};

DEFINE_TYPES(imx219_types)
