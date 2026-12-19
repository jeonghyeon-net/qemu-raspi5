/*
 * Sony IMX708, IMX477 and IMX500 image sensors
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MEDIA_SONY_CCS_H
#define HW_MEDIA_SONY_CCS_H

#include "qom/object.h"

#define TYPE_SONY_CCS "sony-ccs-sensor"
OBJECT_DECLARE_TYPE(SonyCCSState, SonyCCSClass, SONY_CCS)

#define TYPE_IMX708 "imx708"
#define TYPE_IMX477 "imx477"
#define TYPE_IMX500 "imx500"

#endif /* HW_MEDIA_SONY_CCS_H */
