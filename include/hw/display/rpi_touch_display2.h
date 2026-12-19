/*
 * Raspberry Pi Touch Display 2: ILI9881C panel, GT911 touch, panel MCU
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_DISPLAY_RPI_TOUCH_DISPLAY2_H
#define HW_DISPLAY_RPI_TOUCH_DISPLAY2_H

#include "qom/object.h"

/*
 * I2C 0x45: supplies and backlight.  GPIO outputs "lcd-reset-n" and
 * "touch-power" follow its POWERON register.
 */
#define TYPE_RPI_PANEL_V2_MCU "rpi-panel-v2-mcu"
/* 0..255: the backlight level */
uint32_t rpi_panel_v2_mcu_backlight(Object *mcu);

/*
 * The DSI panel (a TYPE_MIPI_DSI_PERIPHERAL), "reset-n" GPIO input,
 * "mcu" link for the backlight
 */
#define TYPE_ILI9881C "ili9881c"

/* I2C 0x5d (or 0x14): "power" GPIO input, "int" GPIO output */
#define TYPE_GT911 "gt911"

/* The 10.1" display's panel (an ILI9881C variant) and touch */
#define TYPE_ILI79600A "ili79600a"
/* I2C 0x41 + 0x4f: "reset-n" GPIO input */
#define TYPE_ILI79600A_TS "ili79600a-ts"

#endif /* HW_DISPLAY_RPI_TOUCH_DISPLAY2_H */
