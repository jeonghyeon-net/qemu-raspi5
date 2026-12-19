/*
 * RP2040 GPIO/SPI bridge of the Raspberry Pi AI Camera
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_RP2040_GPIO_BRIDGE_H
#define HW_MISC_RP2040_GPIO_BRIDGE_H

#include "qom/object.h"

#define TYPE_RP2040_GPIO_BRIDGE "rp2040-gpio-bridge"
OBJECT_DECLARE_SIMPLE_TYPE(RP2040GpioBridgeState, RP2040_GPIO_BRIDGE)

#endif /* HW_MISC_RP2040_GPIO_BRIDGE_H */
