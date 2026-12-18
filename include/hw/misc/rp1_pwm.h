/*
 * Raspberry Pi RP1 PWM controller ("raspberrypi,rp1-pwm")
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_RP1_PWM_H
#define HW_MISC_RP1_PWM_H

#include "hw/core/sysbus.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_RP1_PWM "rp1-pwm"
OBJECT_DECLARE_SIMPLE_TYPE(RP1PWMState, RP1_PWM)

#define RP1_PWM_NUM_CHANNELS    4
#define RP1_PWM_OUT             "pwm-out"   /* named outputs, one a channel */

typedef struct RP1PWMChannel {
    struct RP1PWMState *pwm;
    unsigned index;
    uint32_t ctrl;
    uint32_t range;
    uint32_t phase;
    uint32_t duty;

    /* waveform being generated on the output */
    bool level;
    int64_t high_ns;            /* per emitted period */
    int64_t low_ns;
    int64_t next_ns;            /* next edge */
    QEMUTimer *timer;
} RP1PWMChannel;

struct RP1PWMState {
    /*< private >*/
    SysBusDevice parent_obj;

    /*< public >*/
    MemoryRegion iomem;
    qemu_irq irq;
    qemu_irq out[RP1_PWM_NUM_CHANNELS];

    uint32_t clock_hz;          /* clk_pwm (property) */
    uint32_t global_ctrl;
    uint32_t fifo_ctrl;
    uint32_t common_range;
    uint32_t common_duty;
    uint32_t inte;
    uint32_t intf;
    RP1PWMChannel ch[RP1_PWM_NUM_CHANNELS];
};

/*
 * Fraction of the time channel @ch drives its output high, in 1/65536
 * (0 while disabled; includes CHANx_CTRL.INVERT)
 */
uint32_t rp1_pwm_high_fraction(RP1PWMState *s, unsigned ch);

/* Whether channel @ch is enabled */
bool rp1_pwm_enabled(RP1PWMState *s, unsigned ch);

#endif /* HW_MISC_RP1_PWM_H */
