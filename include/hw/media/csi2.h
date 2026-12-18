/*
 * MIPI CSI-2 link between an image sensor model and a receiver model
 *
 * A sensor that streams calls the handler its receiver installed once
 * per frame, with the frame's pixels already unpacked.
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MEDIA_CSI2_H
#define HW_MEDIA_CSI2_H

#include "qom/object.h"

/* CSI-2 data types */
#define CSI2_DT_EMBEDDED        0x12
#define CSI2_DT_RAW8            0x2a
#define CSI2_DT_RAW10           0x2b
#define CSI2_DT_RAW12           0x2c

typedef struct CSI2Frame {
    unsigned width;             /* pixels per line */
    unsigned height;            /* lines */
    unsigned bits;              /* bits per sample: 8, 10, 12 */
    uint8_t vc;                 /* virtual channel */
    uint8_t dt;                 /* data type */
    uint32_t sequence;          /* frame counter */
    const uint16_t *pixels;     /* width * height samples, right aligned */
} CSI2Frame;

typedef void CSI2FrameHandler(void *opaque, const CSI2Frame *frame);

#define TYPE_CSI2_SOURCE "csi2-source"

typedef struct CSI2SourceClass CSI2SourceClass;
DECLARE_CLASS_CHECKERS(CSI2SourceClass, CSI2_SOURCE, TYPE_CSI2_SOURCE)
#define CSI2_SOURCE(obj) INTERFACE_CHECK(CSI2Source, (obj), TYPE_CSI2_SOURCE)

typedef struct CSI2Source CSI2Source;

struct CSI2SourceClass {
    InterfaceClass parent_class;
    /* Install the receiver's frame handler (NULL to disconnect) */
    void (*connect)(CSI2Source *src, CSI2FrameHandler *handler, void *opaque);
};

static inline void csi2_source_connect(Object *src, CSI2FrameHandler *h,
                                       void *opaque)
{
    CSI2_SOURCE_GET_CLASS(src)->connect(CSI2_SOURCE(src), h, opaque);
}

#endif /* HW_MEDIA_CSI2_H */
