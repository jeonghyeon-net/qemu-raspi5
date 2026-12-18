/*
 * Infineon/Cypress CYW43455 (BCM4345/6) Wi-Fi over SDIO
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_NET_BCM43455_H
#define HW_NET_BCM43455_H

#include "hw/core/qdev.h"

/**
 * bcm43455_wlan_create: plug a CYW43455 Wi-Fi function into an SD bus
 * @sdbus: the SD bus of the host controller the chip is wired to
 * @errp: error object
 *
 * Creates and realizes the SDIO card and the chip model behind it.  The
 * network backend is taken from a "-nic ...,model=bcm43455" option if one
 * is given; otherwise the radio works (scanning, association) but has no
 * uplink.  The virtual access point can be configured with
 * "-global bcm43455-wlan.ssid=..." and "-global bcm43455-wlan.passphrase=..."
 * (empty passphrase: open network).
 *
 * Returns: the chip device, or NULL on error.
 */
DeviceState *bcm43455_wlan_create(BusState *sdbus, Error **errp);

#endif
