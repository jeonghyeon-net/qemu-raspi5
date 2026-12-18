/*
 * Broadcom/Cypress BCM4345C0 Bluetooth controller (HCI over H4 UART)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_CHAR_BCM43XX_BT_H
#define HW_CHAR_BCM43XX_BT_H

#include "chardev/char.h"

#define TYPE_CHARDEV_BCM43XX_BT "chardev-bcm43xx-bt"

/* Create the emulated controller as a chardev to plug behind a UART */
Chardev *bcm43xx_bt_chardev_new(const char *id, Error **errp);

#endif
