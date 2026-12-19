/*
 * Raspberry Pi 5 thermal model: SoC, Active Cooler and board
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Three heat capacities in a chain to the room: the die, the Active
 * Cooler's heat sink and the board. The SoC's power goes into the die;
 * the die passes it to the heat sink; the heat sink gives it to the air
 * that the fan blows through it, and to the board, which loses it to the
 * still air around it.
 *
 * The SoC draws a fixed power plus, for each core, a part while it is not
 * halted (WFI, WFE, powered off) that follows the ARM clock and the square
 * of VDD_CORE. arm_cpu_idle_ns() counts the time halted, less what TCG
 * takes to wake a core: TamaGo's idle loop, in WFE between event stream
 * ticks, would otherwise keep two of the four cores busy. The heat sink's
 * conductance to the air grows with the fan's speed.
 *
 * The values were fitted to two runs of rpi5-go's example/fan on a Pi 5
 * Rev 1.1 with the Active Cooler in a 25 'C room (assumed): sha256 on four
 * cores at 2.4 GHz with the fan stopped took the SoC from 49 to 74 'C in
 * 120 s, and from 54 to 80 'C in 152 s; the fan at full speed with the
 * cores idle brought it from 74 to 58 'C in 30 s; the same load under the
 * device tree's fan curve held 67.5-68 'C at level 175 (7300 rpm). An idle
 * Pi 5 with the fan at level 75 (3210 rpm) reads 50-51 'C; with the fan
 * stopped it would warm to about 61 'C (assumed: no record of one). The
 * fit's residual is 0.66 'C, about one step of the sensor.
 *
 * The model runs every 100 ms of virtual time. It writes the die's
 * temperature into the AVS monitor's sensor, which Linux, the firmware's
 * GET_TEMPERATURE and vcgencmd read, and lets the firmware throttle.
 */

#include "qemu/osdep.h"
#include <math.h>
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "qemu/timer.h"
#include "hw/core/qdev-properties.h"
#include "hw/arm/raspi5_thermal.h"
#include "hw/misc/rpi_poe_hat.h"
#include "migration/vmstate.h"
#include "target/arm/cpu.h"
#include "trace.h"

#define PERIOD_NS       (100 * SCALE_MS)
#define MAX_STEP_S      0.05

/* Power, W: the SoC idle; one core at work at 2.4 GHz and 0.8974 V */
#define P_IDLE          2.287
#define P_CORE          1.061
#define P_CORE_HZ       2400e6
#define P_CORE_V        0.8974

/* Heat capacities, J/K */
#define C_DIE           0.705
#define C_HEATSINK      26.18
#define C_BOARD         19.80

/* Thermal resistances, K/W, and conductances, W/K */
#define R_DIE_HEATSINK  2.123
#define R_HEATSINK_BOARD 2.806
#define G_BOARD_AIR     0.0903
#define G_HEATSINK_AIR  0.0013
#define G_FAN           0.2164      /* ...more at 9600 rpm */
#define G_FAN_EXP       1.383
#define G_FAN_RPM       9600.0

/* The heat sink's conductance to the air with the fan at @rpm */
static double raspi5_thermal_g_air(double rpm)
{
    return G_HEATSINK_AIR + G_FAN * pow(MAX(rpm, 0) / G_FAN_RPM, G_FAN_EXP);
}

/*
 * A PoE+ HAT's fan blows down onto the board: taken as the Active
 * Cooler's airflow at the same speed (the faster of the two counts)
 */
static double raspi5_thermal_rpm(Raspi5ThermalState *s)
{
    uint32_t rpm = s->rp1 ? s->rp1->fan_rpm : 0;

    if (s->poe_hat) {
        rpm = MAX(rpm, rpi_poe_hat_fan_rpm(s->poe_hat));
    }
    return rpm;
}

/*
 * Start as an idle board with the fan at level 75 (3210 rpm) would be,
 * scaled to the die temperature given
 */
static void raspi5_thermal_init_state(Raspi5ThermalState *s)
{
    double ta = s->ambient / 1000.0, t0 = s->initial / 1000.0;
    double gb = 1.0 / (R_HEATSINK_BOARD + 1.0 / G_BOARD_AIR);
    double hs = P_IDLE / (raspi5_thermal_g_air(3210) + gb);
    double board = hs / G_BOARD_AIR * gb;
    double die = hs + P_IDLE * R_DIE_HEATSINK;
    double k = t0 > ta ? (t0 - ta) / die : 0;

    s->temp[RASPI5_THERMAL_DIE] = ta + k * die;
    s->temp[RASPI5_THERMAL_HEATSINK] = ta + k * hs;
    s->temp[RASPI5_THERMAL_BOARD] = ta + k * board;
    if (t0 <= ta) {
        for (int i = 0; i < RASPI5_THERMAL_NODES; i++) {
            s->temp[i] = t0;
        }
    }
}

int32_t raspi5_thermal_die(Raspi5ThermalState *s)
{
    return lround(s->temp[RASPI5_THERMAL_DIE] * 1000);
}

void raspi5_thermal_pin(Raspi5ThermalState *s, int32_t mc)
{
    s->pinned = true;
    if (s->sensor) {
        s->sensor->temperature = mc;
    }
}

static void raspi5_thermal_tick(void *opaque)
{
    Raspi5ThermalState *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int64_t dt_ns = now - s->last_ns;
    double hz = s->fw ? bcm2712_firmware_arm_hz(s->fw) : P_CORE_HZ;
    double v = s->fw ? bcm2712_firmware_vcore(s->fw) / 1e6 : P_CORE_V;
    double core_w = P_CORE * (hz / P_CORE_HZ) * (v / P_CORE_V) *
                    (v / P_CORE_V);
    double busy = 0, power, g_air, ta = s->ambient / 1000.0;
    double *t = s->temp, dt;
    int steps;

    if (dt_ns <= 0) {
        timer_mod(s->timer, now + PERIOD_NS);
        return;
    }

    /* how long each core was not halted since the last time */
    for (int i = 0; i < RASPI5_THERMAL_NCPUS; i++) {
        int64_t idle;

        if (!s->cpu[i]) {
            continue;
        }
        idle = arm_cpu_idle_ns(s->cpu[i]);
        busy += 1.0 - (double)MIN(MAX(idle - s->idle_ns[i], 0), dt_ns) /
                      dt_ns;
        s->idle_ns[i] = idle;
    }
    power = P_IDLE + busy * core_w;
    g_air = raspi5_thermal_g_air(raspi5_thermal_rpm(s));

    /* a VM stopped for long does not catch up on more than 10 s */
    dt = MIN(dt_ns / 1e9, 10.0);
    steps = (int)ceil(dt / MAX_STEP_S);
    dt /= steps;
    while (steps--) {
        double q_dh = (t[RASPI5_THERMAL_DIE] - t[RASPI5_THERMAL_HEATSINK]) /
                      R_DIE_HEATSINK;
        double q_hb = (t[RASPI5_THERMAL_HEATSINK] - t[RASPI5_THERMAL_BOARD]) /
                      R_HEATSINK_BOARD;
        double q_ha = (t[RASPI5_THERMAL_HEATSINK] - ta) * g_air;
        double q_ba = (t[RASPI5_THERMAL_BOARD] - ta) * G_BOARD_AIR;

        t[RASPI5_THERMAL_DIE] += dt * (power - q_dh) / C_DIE;
        t[RASPI5_THERMAL_HEATSINK] += dt * (q_dh - q_hb - q_ha) / C_HEATSINK;
        t[RASPI5_THERMAL_BOARD] += dt * (q_hb - q_ba) / C_BOARD;
    }
    s->last_ns = now;
    s->power_mw = lround(power * 1000);

    if (s->sensor && !s->pinned) {
        s->sensor->temperature = raspi5_thermal_die(s);
    }
    if (s->fw) {
        bcm2712_firmware_thermal_update(s->fw, lround(busy * core_w * 1e6));
    }
    trace_raspi5_thermal(lround(busy * 1000), s->power_mw,
                         lround(raspi5_thermal_rpm(s)), raspi5_thermal_die(s),
                         lround(t[RASPI5_THERMAL_HEATSINK] * 1000),
                         lround(t[RASPI5_THERMAL_BOARD] * 1000));
    timer_mod(s->timer, now + PERIOD_NS);
}

static void raspi5_thermal_get_node(Object *obj, Visitor *v, const char *name,
                                    void *opaque, Error **errp)
{
    Raspi5ThermalState *s = RASPI5_THERMAL(obj);
    int32_t mc = lround(s->temp[(uintptr_t)opaque] * 1000);

    visit_type_int32(v, name, &mc, errp);
}

static void raspi5_thermal_realize(DeviceState *dev, Error **errp)
{
    Raspi5ThermalState *s = RASPI5_THERMAL(dev);

    raspi5_thermal_init_state(s);
    s->last_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    for (int i = 0; i < RASPI5_THERMAL_NCPUS; i++) {
        s->idle_ns[i] = s->cpu[i] ? arm_cpu_idle_ns(s->cpu[i]) : 0;
    }
    if (s->sensor && !s->pinned) {
        s->sensor->temperature = raspi5_thermal_die(s);
    }
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, raspi5_thermal_tick, s);
    timer_mod(s->timer, s->last_ns + PERIOD_NS);
}

static void raspi5_thermal_unrealize(DeviceState *dev)
{
    Raspi5ThermalState *s = RASPI5_THERMAL(dev);

    timer_free(s->timer);
}

static void raspi5_thermal_init(Object *obj)
{
    static const char *const nodes[RASPI5_THERMAL_NODES] = {
        "die-temperature", "heatsink-temperature", "board-temperature",
    };
    Raspi5ThermalState *s = RASPI5_THERMAL(obj);

    for (uintptr_t i = 0; i < RASPI5_THERMAL_NODES; i++) {
        object_property_add(obj, nodes[i], "int32", NULL,
                            raspi5_thermal_get_node, NULL, NULL, (void *)i);
    }
    object_property_add_uint32_ptr(obj, "power", &s->power_mw,
                                   OBJ_PROP_FLAG_READ);
}

/* The temperatures travel as integers, in micro-degrees */
static int raspi5_thermal_pre_save(void *opaque)
{
    Raspi5ThermalState *s = opaque;

    for (int i = 0; i < RASPI5_THERMAL_NODES; i++) {
        s->temp_uc[i] = llround(s->temp[i] * 1e6);
    }
    return 0;
}

static int raspi5_thermal_post_load(void *opaque, int version_id)
{
    Raspi5ThermalState *s = opaque;

    for (int i = 0; i < RASPI5_THERMAL_NODES; i++) {
        s->temp[i] = s->temp_uc[i] / 1e6;
    }
    /* the CPUs count from where they are now */
    for (int i = 0; i < RASPI5_THERMAL_NCPUS; i++) {
        s->idle_ns[i] = s->cpu[i] ? arm_cpu_idle_ns(s->cpu[i]) : 0;
    }
    return 0;
}

static const VMStateDescription vmstate_raspi5_thermal = {
    .name = TYPE_RASPI5_THERMAL,
    .version_id = 1,
    .minimum_version_id = 1,
    .pre_save = raspi5_thermal_pre_save,
    .post_load = raspi5_thermal_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_INT64_ARRAY(temp_uc, Raspi5ThermalState, RASPI5_THERMAL_NODES),
        VMSTATE_INT64(last_ns, Raspi5ThermalState),
        VMSTATE_BOOL(pinned, Raspi5ThermalState),
        VMSTATE_TIMER_PTR(timer, Raspi5ThermalState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property raspi5_thermal_props[] = {
    DEFINE_PROP_LINK("cpu0", Raspi5ThermalState, cpu[0], TYPE_ARM_CPU,
                     ARMCPU *),
    DEFINE_PROP_LINK("cpu1", Raspi5ThermalState, cpu[1], TYPE_ARM_CPU,
                     ARMCPU *),
    DEFINE_PROP_LINK("cpu2", Raspi5ThermalState, cpu[2], TYPE_ARM_CPU,
                     ARMCPU *),
    DEFINE_PROP_LINK("cpu3", Raspi5ThermalState, cpu[3], TYPE_ARM_CPU,
                     ARMCPU *),
    DEFINE_PROP_LINK("firmware", Raspi5ThermalState, fw,
                     TYPE_BCM2712_FIRMWARE, BCM2712FirmwareState *),
    DEFINE_PROP_LINK("sensor", Raspi5ThermalState, sensor,
                     TYPE_BCM2838_THERMAL, Bcm2838ThermalState *),
    DEFINE_PROP_LINK("rp1", Raspi5ThermalState, rp1, TYPE_RP1, RP1State *),
    DEFINE_PROP_INT32("ambient", Raspi5ThermalState, ambient, 25000),
    DEFINE_PROP_INT32("initial", Raspi5ThermalState, initial, 45000),
    DEFINE_PROP_BOOL("pinned", Raspi5ThermalState, pinned, false),
};

static void raspi5_thermal_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = raspi5_thermal_realize;
    dc->unrealize = raspi5_thermal_unrealize;
    dc->vmsd = &vmstate_raspi5_thermal;
    dc->user_creatable = false;
    device_class_set_props(dc, raspi5_thermal_props);
}

static const TypeInfo raspi5_thermal_info = {
    .name = TYPE_RASPI5_THERMAL,
    .parent = TYPE_DEVICE,
    .instance_size = sizeof(Raspi5ThermalState),
    .instance_init = raspi5_thermal_init,
    .class_init = raspi5_thermal_class_init,
};

static void raspi5_thermal_register_types(void)
{
    type_register_static(&raspi5_thermal_info);
}

type_init(raspi5_thermal_register_types)
