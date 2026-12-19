/*
 * Raspberry Pi 5 thermal model: SoC, Active Cooler and board
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_RASPI5_THERMAL_H
#define HW_ARM_RASPI5_THERMAL_H

#include "hw/core/qdev.h"
#include "hw/misc/bcm2712_firmware.h"
#include "hw/misc/bcm2838_thermal.h"
#include "hw/misc/rp1.h"
#include "target/arm/cpu-qom.h"
#include "qom/object.h"

#define TYPE_RASPI5_THERMAL "raspi5-thermal"
OBJECT_DECLARE_SIMPLE_TYPE(Raspi5ThermalState, RASPI5_THERMAL)

#define RASPI5_THERMAL_NCPUS    4

/* The model's nodes */
enum {
    RASPI5_THERMAL_DIE,
    RASPI5_THERMAL_HEATSINK,
    RASPI5_THERMAL_BOARD,
    RASPI5_THERMAL_NODES
};

struct Raspi5ThermalState {
    /*< private >*/
    DeviceState parent_obj;
    /*< public >*/

    /* links */
    ARMCPU *cpu[RASPI5_THERMAL_NCPUS];
    BCM2712FirmwareState *fw;   /* ARM clock, VDD_CORE, throttling */
    Bcm2838ThermalState *sensor;        /* the AVS monitor's sensor */
    RP1State *rp1;              /* the fan */
    struct RPiPoEHatState *poe_hat;     /* ...or a PoE+ HAT's */

    /* properties */
    int32_t ambient;            /* m°C */
    int32_t initial;            /* m°C, the die's at power-on */
    bool pinned;                /* the sensor reads a fixed temperature */

    /* state */
    double temp[RASPI5_THERMAL_NODES];  /* °C */
    int64_t temp_uc[RASPI5_THERMAL_NODES];      /* ...for migration */
    int64_t last_ns;
    int64_t idle_ns[RASPI5_THERMAL_NCPUS];      /* arm_cpu_idle_ns() then */
    uint32_t power_mw;          /* SoC power over the last period */
    QEMUTimer *timer;
};

/*
 * The die temperature, in millidegrees (what the sensor would read
 * unpinned)
 */
int32_t raspi5_thermal_die(Raspi5ThermalState *s);

/* Fix the sensor at @mc millidegrees: the model keeps running */
void raspi5_thermal_pin(Raspi5ThermalState *s, int32_t mc);

#endif /* HW_ARM_RASPI5_THERMAL_H */
