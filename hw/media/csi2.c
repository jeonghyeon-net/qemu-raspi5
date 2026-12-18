/*
 * MIPI CSI-2 sensor -> receiver link interface
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/media/csi2.h"

static const TypeInfo csi2_source_info = {
    .name = TYPE_CSI2_SOURCE,
    .parent = TYPE_INTERFACE,
    .class_size = sizeof(CSI2SourceClass),
};

static void csi2_register_types(void)
{
    type_register_static(&csi2_source_info);
}

type_init(csi2_register_types)
