/*
 * What a camera module's pixel array sees
 *
 * Shared by the image sensor models: a generated, deterministic scene
 * (colour checker, grey wedge, hue sweep, fine lines, a ball that moves
 * from frame to frame and the frame number as a bar code) or a binary
 * PPM image, sampled through the sensor's colour filter array.
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MEDIA_CAMERA_SCENE_H
#define HW_MEDIA_CAMERA_SCENE_H

/*
 * Relative response of the lens at (u, v) of the upright image (both
 * 0..1) for colour c (0 red, 1 green, 2 blue)
 */
typedef float CameraShadingFn(float u, float v, unsigned c);

typedef struct CameraScene {
    /* set by the sensor before camera_scene_build() */
    unsigned width, height;     /* pixel array */
    unsigned rotation;          /* 0 or 180: how the module is mounted */
    bool mono;                  /* no colour filter array */
    bool moving;                /* animate the built-in scene */
    CameraShadingFn *shading;   /* NULL: none... */
    /*
     * ...or the inverse of a luminance correction the tuning's ALSC
     * applies, fitted as an even polynomial of X, Y (-1..1 across the
     * image): 1, X2, Y2, X2Y2, X4, Y4, X6, Y6, X4Y2, X2Y4
     */
    const double *vignetting;

    /* the array: 16384 is a reflectance of 1.0 */
    uint16_t *array;
    bool from_image;
    float to_raw[3][3];         /* linear sRGB -> raw R, G, B */
} CameraScene;

/*
 * Sample the scene (or the PPM file @image) into the array.  @ccm is
 * the colour matrix of the sensor's Raspberry Pi tuning and @wb its
 * R/G and B/G at that colour temperature: the raw response is their
 * inverse, so a pipeline using the tuning reproduces the scene colours.
 */
bool camera_scene_build(CameraScene *sc, const char *image,
                        const double ccm[3][3], const double wb[2],
                        Error **errp);
void camera_scene_free(CameraScene *sc);

/* RGGB colour of a physical pixel: 0 red, 1 green, 2 blue */
static inline unsigned camera_cfa_colour(unsigned px, unsigned py)
{
    return (px & 1) + (py & 1);
}

/* The signal (16384 = reflectance 1) of physical pixel (px, py) */
uint32_t camera_scene_pixel(const CameraScene *sc, unsigned px, unsigned py,
                            uint32_t sequence);

/* 8 vertical colour bars: is colour c on at x of w? */
bool camera_colour_bar(unsigned x, unsigned w, unsigned c);

uint32_t camera_hash32(uint32_t x);

#endif /* HW_MEDIA_CAMERA_SCENE_H */
