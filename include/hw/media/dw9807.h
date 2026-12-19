/*
 * Dongwoon DW9807/DW9817 voice coil motor (lens focus) driver
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MEDIA_DW9807_H
#define HW_MEDIA_DW9807_H

#include "qom/object.h"

#define TYPE_DW9807 "dw9807-vcm"
OBJECT_DECLARE_SIMPLE_TYPE(DW9807State, DW9807)

/* Where the lens is: 0..1023 (where the spring leaves it when off) */
unsigned dw9807_position(DW9807State *s);

#endif /* HW_MEDIA_DW9807_H */
