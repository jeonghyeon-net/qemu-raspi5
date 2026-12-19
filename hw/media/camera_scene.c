/*
 * What a camera module's pixel array sees
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Scene colours are linear sRGB, turned into the sensor's raw response
 * with the inverse of the colour matrix of its Raspberry Pi tuning, so a
 * pipeline using that tuning reproduces them.  The lens darkens and tints
 * the corners as the sensor's shading function says.
 */

#include "qemu/osdep.h"
#include <math.h>
#include "qemu/cutils.h"
#include "qapi/error.h"
#include "hw/media/camera_scene.h"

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
        error_setg(errp, "camera: cannot read image '%s'", path);
        return false;
    }
    /* "P6 w h maxval" then binary, comments allowed in the header */
    {
        unsigned vals[3];
        int nv = 0;

        p = data;
        if (len < 2 || p[0] != 'P' || p[1] != '6') {
            error_setg(errp, "camera: '%s' is not a binary PPM (P6)", path);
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
            error_setg(errp, "camera: bad PPM header in '%s'", path);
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
        error_setg(errp, "camera: truncated or invalid PPM '%s'", path);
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

static void scene_image(const CameraScene *sc, const PPMImage *img, float u,
                        float v, float rgb[3])
{
    /* the image fills the array, keeping its aspect ratio (centre crop) */
    float ia = (float)img->w / img->h, aa = (float)sc->width / sc->height;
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
static void scene_upright(const CameraScene *sc, unsigned px, unsigned py,
                          float *u, float *v)
{
    if (sc->rotation == 180) {
        px = sc->width - 1 - px;
        py = sc->height - 1 - py;
    }
    *u = (px + 0.5f) / sc->width;
    *v = (py + 0.5f) / sc->height;
}

static uint16_t scene_raw(const CameraScene *sc, const float rgb[3],
                          unsigned c, float u, float v)
{
    float r;

    if (sc->mono) {
        r = 0.2126f * rgb[0] + 0.7152f * rgb[1] + 0.0722f * rgb[2];
        c = 1;
    } else {
        r = sc->to_raw[c][0] * rgb[0] + sc->to_raw[c][1] * rgb[1] +
            sc->to_raw[c][2] * rgb[2];
    }
    if (sc->shading) {
        r *= sc->shading(u, v, c);
    } else if (sc->vignetting) {
        const double *k = sc->vignetting;
        double X2 = (2 * u - 1) * (2 * u - 1), Y2 = (2 * v - 1) * (2 * v - 1);

        r /= k[0] + k[1] * X2 + k[2] * Y2 + k[3] * X2 * Y2 + k[4] * X2 * X2 +
             k[5] * Y2 * Y2 + k[6] * X2 * X2 * X2 + k[7] * Y2 * Y2 * Y2 +
             k[8] * X2 * X2 * Y2 + k[9] * X2 * Y2 * Y2;
    }
    return MIN(MAX(r, 0.0f), 1.99f) * 16384;
}

static unsigned scene_colour(const CameraScene *sc, unsigned px, unsigned py)
{
    return sc->mono ? 1 : camera_cfa_colour(px, py);
}

bool camera_scene_build(CameraScene *sc, const char *image,
                        const double ccm[3][3], const double wb[2],
                        Error **errp)
{
    PPMImage img = { 0 };
    double det, inv[3][3];
    double gain[3] = { wb[0], 1.0, wb[1] };

    if (sc->rotation != 0 && sc->rotation != 180) {
        error_setg(errp, "camera: rotation must be 0 or 180");
        return false;
    }
    if (image && !ppm_load(image, &img, errp)) {
        return false;
    }
    sc->from_image = image;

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
            sc->to_raw[i][j] = gain[i] * inv[i][j];
        }
    }

    sc->array = g_new(uint16_t, (size_t)sc->width * sc->height);
    for (unsigned py = 0; py < sc->height; py++) {
        for (unsigned px = 0; px < sc->width; px++) {
            float u, v, rgb[3];

            scene_upright(sc, px, py, &u, &v);
            if (image) {
                scene_image(sc, &img, u, v, rgb);
            } else {
                scene_builtin(u, v, rgb);
            }
            sc->array[(size_t)py * sc->width + px] =
                scene_raw(sc, rgb, scene_colour(sc, px, py), u, v);
        }
    }
    g_free(img.rgb);
    return true;
}

void camera_scene_free(CameraScene *sc)
{
    g_free(sc->array);
    sc->array = NULL;
}

/* Dynamic part of the built-in scene: the ball and the frame counter */
static bool scene_overlay(const CameraScene *sc, uint32_t sequence, float u,
                          float v, float rgb[3])
{
    float bu = 0.5f + 0.4f * sinf(2 * (float)M_PI * (sequence % 120) /
                                  120.0f);
    float du = (u - bu) * sc->width / sc->height, dv = v - 0.665f;

    if (du * du + dv * dv < 0.035f * 0.035f) {
        rgb[0] = 0.9f;
        rgb[1] = 0.45f;
        rgb[2] = 0.05f;
        return true;
    }
    if (v >= 0.975f && v < 0.995f && u >= 0.02f && u < 0.34f) {
        int bit = (u - 0.02f) / 0.02f;      /* 16 bits, LSB on the right */
        bool on = (sequence >> (15 - bit)) & 1;
        float f = fmodf((u - 0.02f) / 0.02f, 1);

        rgb[0] = rgb[1] = rgb[2] = (f > 0.1f && f < 0.9f) ?
                                   (on ? 0.9f : 0.01f) : 0.18f;
        return true;
    }
    return false;
}

uint32_t camera_scene_pixel(const CameraScene *sc, unsigned px, unsigned py,
                            uint32_t sequence)
{
    uint32_t sig = sc->array[(size_t)py * sc->width + px];

    if (sc->moving && !sc->from_image) {
        float u, v, rgb[3];

        scene_upright(sc, px, py, &u, &v);
        if ((v > 0.62f && v < 0.71f) || v >= 0.97f) {
            if (scene_overlay(sc, sequence, u, v, rgb)) {
                sig = scene_raw(sc, rgb, scene_colour(sc, px, py), u, v);
            }
        }
    }
    return sig;
}

bool camera_colour_bar(unsigned x, unsigned w, unsigned c)
{
    static const uint8_t bars[8][3] = {
        { 1, 1, 1 }, { 1, 1, 0 }, { 0, 1, 1 }, { 0, 1, 0 },
        { 1, 0, 1 }, { 1, 0, 0 }, { 0, 0, 1 }, { 0, 0, 0 },
    };

    return bars[x * 8 / w][c];
}

uint32_t camera_hash32(uint32_t x)
{
    x ^= x >> 16;
    x *= 0x7feb352d;
    x ^= x >> 15;
    x *= 0x846ca68b;
    x ^= x >> 16;
    return x;
}
