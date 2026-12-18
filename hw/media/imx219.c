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
 * The pixel array (RGGB colour filter) sees a scene: by default a
 * generated, deterministic one (colour checker, grey wedge, hue sweep, a
 * ball that moves from frame to frame and the frame number as a bar
 * code), or a binary PPM image given with the "image" property. Scene
 * colours are linear sRGB, turned into the sensor's raw response with
 * the inverse of the colour matrix of the Raspberry Pi imx219 tuning at
 * 4650 K, so a pipeline using that tuning reproduces them. The level a
 * pixel reaches is proportional to exposure time and gains: a reflectance
 * of 1.0 reaches full scale in 10 ms at unity gain. The lens darkens
 * and tints the corners the way the tuning's lens shading tables expect
 * ("shading" property). The module is
 * mounted upside down, as the Raspberry Pi overlay's rotation=180 says,
 * so with the flips libcamera then applies the image comes out upright.
 */

#include "qemu/osdep.h"
#include <math.h>
#include "qemu/cutils.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "hw/i2c/i2c.h"
#include "hw/core/qdev-properties.h"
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

    uint16_t *array;            /* scene, CFA sampled: 0..32767 = 0..1 */
    uint16_t *frame;
    size_t frame_size;
    float to_raw[3][3];         /* linear sRGB -> raw R, G, B */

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

static float srgb_to_linear(float c)
{
    return c <= 0.04045f ? c / 12.92f : powf((c + 0.055f) / 1.055f, 2.4f);
}

/* The 24 patches of a colour checker, sRGB 0..255 */
static const uint8_t checker[24][3] = {
    { 115, 82, 68 }, { 194, 150, 130 }, { 98, 122, 157 }, { 87, 108, 67 },
    { 133, 128, 177 }, { 103, 189, 170 }, { 214, 126, 44 }, { 80, 91, 166 },
    { 193, 90, 99 }, { 94, 60, 108 }, { 157, 188, 64 }, { 224, 163, 46 },
    { 56, 61, 150 }, { 70, 148, 73 }, { 175, 54, 60 }, { 231, 199, 31 },
    { 187, 86, 149 }, { 8, 133, 161 }, { 243, 243, 242 }, { 200, 200, 200 },
    { 160, 160, 160 }, { 122, 122, 121 }, { 85, 85, 85 }, { 52, 52, 52 },
};

static void hue_rgb(float h, float rgb[3])
{
    float k[3] = { 5, 3, 1 };

    for (int i = 0; i < 3; i++) {
        float t = fmodf(k[i] + h * 6, 6);

        rgb[i] = 1 - MAX(0, MIN(MIN(t, 4 - t), 1));
    }
}

/* Linear sRGB of the built-in scene at (u, v), both in 0..1 */
static void scene_builtin(float u, float v, float rgb[3])
{
    float g = 0.18f;

    rgb[0] = rgb[1] = rgb[2] = g;
    if (v >= 0.06f && v < 0.62f && u >= 0.06f && u < 0.94f) {
        /* colour checker, 6 x 4 */
        float cu = (u - 0.06f) / 0.88f * 6, cv = (v - 0.06f) / 0.56f * 4;
        int ci = cu, cj = cv;
        float fu = cu - ci, fv = cv - cj;

        if (fu > 0.08f && fu < 0.92f && fv > 0.08f && fv < 0.92f) {
            for (int i = 0; i < 3; i++) {
                rgb[i] = srgb_to_linear(checker[cj * 6 + ci][i] / 255.0f);
            }
        } else {
            rgb[0] = rgb[1] = rgb[2] = 0.03f;
        }
    } else if (v >= 0.72f && v < 0.80f) {
        /* grey wedge, 12 steps from black to white */
        int step = MIN(u * 12, 11);

        rgb[0] = rgb[1] = rgb[2] = srgb_to_linear(step / 11.0f);
    } else if (v >= 0.82f && v < 0.90f) {
        hue_rgb(u, rgb);
        for (int i = 0; i < 3; i++) {
            rgb[i] = srgb_to_linear(rgb[i]) * 0.8f;
        }
    } else if (v >= 0.92f && v < 0.97f) {
        /* fine detail: vertical lines getting closer */
        float period = 0.002f + 0.03f * (1 - u);

        rgb[0] = rgb[1] = rgb[2] = fmodf(u, period) < period / 2 ? 0.8f :
                                                                    0.02f;
    }
}

typedef struct PPMImage {
    unsigned w, h;
    float *rgb;
} PPMImage;

static bool ppm_load(const char *path, PPMImage *img, Error **errp)
{
    g_autofree char *data = NULL;
    gsize len;
    unsigned w, h, maxval;
    const char *p;
    float lut[65536];

    if (!g_file_get_contents(path, &data, &len, NULL)) {
        error_setg(errp, "imx219: cannot read image '%s'", path);
        return false;
    }
    /* "P6 w h maxval" then binary, comments allowed in the header */
    {
        unsigned vals[3];
        int nv = 0;

        p = data;
        if (len < 2 || p[0] != 'P' || p[1] != '6') {
            error_setg(errp, "imx219: '%s' is not a binary PPM (P6)", path);
            return false;
        }
        p += 2;
        while (nv < 3 && p < data + len) {
            if (*p == '#') {
                while (p < data + len && *p != '\n') {
                    p++;
                }
            } else if (g_ascii_isdigit(*p)) {
                if (qemu_strtoui(p, &p, 10, &vals[nv++]) < 0) {
                    break;
                }
                continue;
            }
            p++;
        }
        if (nv < 3) {
            error_setg(errp, "imx219: bad PPM header in '%s'", path);
            return false;
        }
        w = vals[0];
        h = vals[1];
        maxval = vals[2];
        /* a single whitespace character ends the header */
        if (p < data + len) {
            p++;
        }
    }
    if (!w || !h || !maxval || maxval > 65535 ||
        (size_t)(data + len - p) < (size_t)w * h * 3 * (maxval > 255 ? 2 : 1)) {
        error_setg(errp, "imx219: truncated or invalid PPM '%s'", path);
        return false;
    }
    for (unsigned i = 0; i <= maxval; i++) {
        lut[i] = srgb_to_linear((float)i / maxval);
    }
    img->w = w;
    img->h = h;
    img->rgb = g_new(float, (size_t)w * h * 3);
    for (size_t i = 0; i < (size_t)w * h * 3; i++) {
        unsigned v = maxval > 255 ? ((uint8_t)p[2 * i] << 8 |
                                     (uint8_t)p[2 * i + 1]) : (uint8_t)p[i];

        img->rgb[i] = lut[MIN(v, maxval)];
    }
    return true;
}

static void scene_image(const PPMImage *img, float u, float v, float rgb[3])
{
    /* the image fills the array, keeping its aspect ratio (centre crop) */
    float ia = (float)img->w / img->h, aa = (float)IMX219_ARRAY_W /
                                            IMX219_ARRAY_H;
    float x, y;

    if (ia > aa) {
        x = 0.5f + (u - 0.5f) * aa / ia;
        y = v;
    } else {
        x = u;
        y = 0.5f + (v - 0.5f) * ia / aa;
    }
    x = MIN(MAX(x, 0.0f), 0.99999f);
    y = MIN(MAX(y, 0.0f), 0.99999f);
    memcpy(rgb, &img->rgb[((size_t)(y * img->h) * img->w +
                           (size_t)(x * img->w)) * 3], 3 * sizeof(float));
}

/* Upright scene coordinates of physical pixel (px, py) */
static void imx219_upright(IMX219State *s, unsigned px, unsigned py,
                           float *u, float *v)
{
    if (s->rotation == 180) {
        px = IMX219_ARRAY_W - 1 - px;
        py = IMX219_ARRAY_H - 1 - py;
    }
    *u = (px + 0.5f) / IMX219_ARRAY_W;
    *v = (py + 0.5f) / IMX219_ARRAY_H;
}

static unsigned cfa_colour(unsigned px, unsigned py)
{
    /* RGGB */
    return (px & 1) + (py & 1);
}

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

static uint16_t imx219_raw(IMX219State *s, const float rgb[3], unsigned c,
                           float u, float v)
{
    float r = s->to_raw[c][0] * rgb[0] + s->to_raw[c][1] * rgb[1] +
              s->to_raw[c][2] * rgb[2];

    if (s->shading) {
        r *= imx219_shading(u, v, c);
    }
    return MIN(MAX(r, 0.0f), 1.99f) * 16384;
}

static void imx219_build_array(IMX219State *s, const PPMImage *img)
{
    /* CCM of the Raspberry Pi imx219 tuning at 4650 K and its grey */
    static const double ccm[3][3] = {
        { 2.18174, -0.70887, -0.47287 },
        { -0.70196, 2.76426, -1.06231 },
        { -0.25157, -0.71978, 1.97135 },
    };
    static const double wb[3] = { 0.6756, 1.0, 0.6433 };   /* R/G, B/G */
    double det, inv[3][3];

    det = ccm[0][0] * (ccm[1][1] * ccm[2][2] - ccm[1][2] * ccm[2][1]) -
          ccm[0][1] * (ccm[1][0] * ccm[2][2] - ccm[1][2] * ccm[2][0]) +
          ccm[0][2] * (ccm[1][0] * ccm[2][1] - ccm[1][1] * ccm[2][0]);
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            int i1 = (j + 1) % 3, i2 = (j + 2) % 3;
            int j1 = (i + 1) % 3, j2 = (i + 2) % 3;

            inv[i][j] = (ccm[i1][j1] * ccm[i2][j2] -
                         ccm[i1][j2] * ccm[i2][j1]) / det;
        }
    }
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            s->to_raw[i][j] = wb[i] * inv[i][j];
        }
    }

    s->array = g_new(uint16_t, IMX219_ARRAY_W * IMX219_ARRAY_H);
    for (unsigned py = 0; py < IMX219_ARRAY_H; py++) {
        for (unsigned px = 0; px < IMX219_ARRAY_W; px++) {
            float u, v, rgb[3];

            imx219_upright(s, px, py, &u, &v);
            if (img) {
                scene_image(img, u, v, rgb);
            } else {
                scene_builtin(u, v, rgb);
            }
            s->array[py * IMX219_ARRAY_W + px] =
                imx219_raw(s, rgb, cfa_colour(px, py), u, v);
        }
    }
}

/* Dynamic part of the built-in scene: the ball and the frame counter */
static bool imx219_overlay(IMX219State *s, float u, float v, float rgb[3])
{
    float bu = 0.5f + 0.4f * sinf(2 * (float)M_PI * (s->sequence % 120) /
                                  120.0f);
    float du = (u - bu) * IMX219_ARRAY_W / IMX219_ARRAY_H, dv = v - 0.665f;

    if (du * du + dv * dv < 0.035f * 0.035f) {
        rgb[0] = 0.9f;
        rgb[1] = 0.45f;
        rgb[2] = 0.05f;
        return true;
    }
    if (v >= 0.975f && v < 0.995f && u >= 0.02f && u < 0.34f) {
        int bit = (u - 0.02f) / 0.02f;      /* 16 bits, LSB on the right */
        bool on = (s->sequence >> (15 - bit)) & 1;
        float f = fmodf((u - 0.02f) / 0.02f, 1);

        rgb[0] = rgb[1] = rgb[2] = (f > 0.1f && f < 0.9f) ?
                                   (on ? 0.9f : 0.01f) : 0.18f;
        return true;
    }
    return false;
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

static uint32_t hash32(uint32_t x)
{
    x ^= x >> 16;
    x *= 0x7feb352d;
    x ^= x >> 15;
    x *= 0x846ca68b;
    x ^= x >> 16;
    return x;
}

static uint16_t imx219_test_pattern(IMX219State *s, unsigned tp, unsigned x,
                                    unsigned y, unsigned w, unsigned h,
                                    unsigned c, unsigned site)
{
    static const uint8_t bars[8][3] = {
        { 1, 1, 1 }, { 1, 1, 0 }, { 0, 1, 1 }, { 0, 1, 0 },
        { 1, 0, 1 }, { 1, 0, 0 }, { 0, 0, 1 }, { 0, 0, 0 },
    };

    switch (tp) {
    case 1:
        /* R, Gr, B, Gb */
        return imx219_r16(s, R_TESTP_RED + 2 * site) & 0x3ff;
    case 2:
        return bars[x * 8 / w][c] ? 1023 : 0;
    case 3:
        return bars[x * 8 / w][c] ? 1023 * (h - 1 - y) / MAX(h - 1, 1) : 0;
    default:
        return hash32(y * w + x) & 0x3ff;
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
            unsigned c = cfa_colour(px, py);
            uint32_t v, sig;

            if (tp) {
                unsigned site = (px & 1) ? ((py & 1) ? 3 : 1) :
                                           ((py & 1) ? 2 : 0);

                v = imx219_test_pattern(s, tp, x, y, w, h, c, site);
                out[x] = bits == 8 ? v >> 2 : v;
                continue;
            }
            sig = s->array[py * IMX219_ARRAY_W + px];
            if (s->moving && !s->image) {
                float u, vv, rgb[3];

                imx219_upright(s, px, py, &u, &vv);
                if ((vv > 0.62f && vv < 0.71f) || vv >= 0.97f) {
                    if (imx219_overlay(s, u, vv, rgb)) {
                        sig = imx219_raw(s, rgb, c, u, vv);
                    }
                }
            }
            v = ((uint64_t)sig * scale) >> 16;
            if (s->noise) {
                /* deterministic noise of about one code */
                uint32_t r = hash32(px * 2654435761u ^ py * 40503u ^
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
    PPMImage img = { 0 };

    if (s->rotation != 0 && s->rotation != 180) {
        error_setg(errp, "imx219: rotation must be 0 or 180");
        return;
    }
    if (s->image && !ppm_load(s->image, &img, errp)) {
        return;
    }
    imx219_build_array(s, s->image ? &img : NULL);
    g_free(img.rgb);
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, imx219_frame, s);
}

static void imx219_unrealize(DeviceState *dev)
{
    IMX219State *s = IMX219(dev);

    timer_free(s->timer);
    g_free(s->array);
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
