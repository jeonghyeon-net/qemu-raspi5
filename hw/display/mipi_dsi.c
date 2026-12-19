/*
 * MIPI DSI peripheral interface
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "hw/display/mipi_dsi.h"

static const TypeInfo mipi_dsi_peripheral_info = {
    .name = TYPE_MIPI_DSI_PERIPHERAL,
    .parent = TYPE_INTERFACE,
    .class_size = sizeof(MIPIDSIPeripheralClass),
};

static void mipi_dsi_register_types(void)
{
    type_register_static(&mipi_dsi_peripheral_info);
}

type_init(mipi_dsi_register_types)
