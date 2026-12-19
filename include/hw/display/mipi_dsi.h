/*
 * MIPI DSI peripheral interface: what a DSI host model talks to
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * A DSI host passes the command packets it sends (DCS and generic
 * writes and reads) to the peripheral on its link and asks it how the
 * video stream is shown: a panel that is powered off, held in reset,
 * asleep or with its display off shows nothing, its backlight dims the
 * picture, and its memory access settings may mirror the image.
 */

#ifndef HW_DISPLAY_MIPI_DSI_H
#define HW_DISPLAY_MIPI_DSI_H

#include "qom/object.h"

#define TYPE_MIPI_DSI_PERIPHERAL "mipi-dsi-peripheral"

typedef struct MIPIDSIPeripheralClass MIPIDSIPeripheralClass;
DECLARE_CLASS_CHECKERS(MIPIDSIPeripheralClass, MIPI_DSI_PERIPHERAL,
                       TYPE_MIPI_DSI_PERIPHERAL)
#define MIPI_DSI_PERIPHERAL(obj) \
    INTERFACE_CHECK(MIPIDSIPeripheral, (obj), TYPE_MIPI_DSI_PERIPHERAL)

typedef struct MIPIDSIPeripheral MIPIDSIPeripheral;

/* DSI data types (MIPI DSI 1.3, table 16) */
#define MIPI_DSI_GENERIC_SHORT_WRITE_0  0x03
#define MIPI_DSI_GENERIC_SHORT_WRITE_1  0x13
#define MIPI_DSI_GENERIC_SHORT_WRITE_2  0x23
#define MIPI_DSI_GENERIC_READ_0         0x04
#define MIPI_DSI_GENERIC_READ_1         0x14
#define MIPI_DSI_GENERIC_READ_2         0x24
#define MIPI_DSI_DCS_SHORT_WRITE        0x05
#define MIPI_DSI_DCS_SHORT_WRITE_PARAM  0x15
#define MIPI_DSI_DCS_READ               0x06
#define MIPI_DSI_SET_MAX_RETURN_SIZE    0x37
#define MIPI_DSI_GENERIC_LONG_WRITE     0x29
#define MIPI_DSI_DCS_LONG_WRITE         0x39

/* How the peripheral shows the video stream */
typedef struct MIPIDSIVideoState {
    uint32_t brightness;        /* 0 (dark) .. 255 */
    bool hflip, vflip;          /* the panel mirrors the image */
    unsigned lanes;             /* data lanes it needs; 0: any */
} MIPIDSIVideoState;

struct MIPIDSIPeripheralClass {
    InterfaceClass parent_class;

    /*
     * A command packet of data type @dt (virtual channel stripped) with
     * its @len parameter/payload bytes.  For read requests, up to
     * @rx_max response bytes go to @rx.  Returns the number of response
     * bytes, or a negative value if the peripheral does not answer.
     */
    int (*transfer)(MIPIDSIPeripheral *p, uint8_t dt, const uint8_t *tx,
                    size_t len, uint8_t *rx, size_t rx_max);
    void (*video_state)(MIPIDSIPeripheral *p, MIPIDSIVideoState *vs);
};

static inline int mipi_dsi_transfer(Object *obj, uint8_t dt,
                                    const uint8_t *tx, size_t len,
                                    uint8_t *rx, size_t rx_max)
{
    MIPIDSIPeripheralClass *pc = MIPI_DSI_PERIPHERAL_GET_CLASS(obj);

    if (!pc->transfer) {
        return 0;
    }
    return pc->transfer(MIPI_DSI_PERIPHERAL(obj), dt, tx, len, rx, rx_max);
}

static inline void mipi_dsi_video_state(Object *obj, MIPIDSIVideoState *vs)
{
    MIPIDSIPeripheralClass *pc = MIPI_DSI_PERIPHERAL_GET_CLASS(obj);

    *vs = (MIPIDSIVideoState) { .brightness = 255 };
    if (pc->video_state) {
        pc->video_state(MIPI_DSI_PERIPHERAL(obj), vs);
    }
}

#endif /* HW_DISPLAY_MIPI_DSI_H */
