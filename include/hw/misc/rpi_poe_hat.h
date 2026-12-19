/*
 * Raspberry Pi PoE+ HAT
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_RPI_POE_HAT_H
#define HW_MISC_RPI_POE_HAT_H

#include "qom/object.h"

#define TYPE_RPI_POE_HAT "rpi-poe-plus-hat"
OBJECT_DECLARE_SIMPLE_TYPE(RPiPoEHatState, RPI_POE_HAT)

/* GET/SET_POE_HAT_VAL: the firmware's register @reg of the HAT */
uint32_t rpi_poe_hat_fw_get(RPiPoEHatState *s, uint32_t reg);
void rpi_poe_hat_fw_set(RPiPoEHatState *s, uint32_t reg, uint32_t val);

/* How fast the HAT's fan turns */
uint32_t rpi_poe_hat_fan_rpm(RPiPoEHatState *s);

#endif /* HW_MISC_RPI_POE_HAT_H */
