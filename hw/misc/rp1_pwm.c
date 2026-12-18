/*
 * Raspberry Pi RP1 PWM controller ("raspberrypi,rp1-pwm")
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Register map as in the RP1 peripherals datasheet, section 3.4, with
 * the usual APB atomic aliases (+0x1000 XOR, +0x2000 SET, +0x3000 CLR).
 * Four channels count clk_pwm cycles; each drives its "pwm-out" line
 * with the waveform its MODE, RANGE, DUTY and INVERT describe, in
 * QEMU_CLOCK_VIRTUAL time:
 *   - trailing/leading-edge and phase-correct mark-space modulation:
 *     high for DUTY of every RANGE counts (leading-edge inverted);
 *   - pulse-position: high for one count of every RANGE;
 *   - pulse-density: modelled as mark-space with the same mean;
 *   - serialisers, the sigma-delta modulator and the duty FIFO are not
 *     modelled (the output follows CHANx_DUTY / COMMON_DUTY).
 * Waveforms faster than RP1_PWM_MIN_PERIOD_NS are slowed down to that
 * period, keeping the duty cycle, so the pads see every level they would
 * see without a flood of timer events. rp1_pwm_high_fraction() gives the
 * exact ratio (the Pi 5 fan model uses it).
 *
 * Settings take effect at once rather than at the next SET_UPDATE or
 * counter overflow.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "hw/misc/rp1_pwm.h"
#include "trace.h"

#define RP1_PWM_MIN_PERIOD_NS   100000

#define PWM_GLOBAL_CTRL         0x00
#define PWM_FIFO_CTRL           0x04
#define PWM_COMMON_RANGE        0x08
#define PWM_COMMON_DUTY         0x0c
#define PWM_DUTY_FIFO           0x10
#define PWM_CHAN_BASE           0x14
#define PWM_CHAN_STRIDE         0x10
#define PWM_INTR                0x54
#define PWM_INTE                0x58
#define PWM_INTF                0x5c
#define PWM_INTS                0x60

#define GLOBAL_SET_UPDATE       BIT(31)
#define FIFO_CTRL_FLUSH_DONE    BIT(6)
#define CHAN_CTRL_RESET         0x100
#define CHAN_CTRL_MODE          7
#define CHAN_CTRL_INVERT        BIT(3)
#define CHAN_CTRL_BIND          BIT(4)

enum {
    MODE_ZERO, MODE_TRAILING, MODE_PHASE_CORRECT, MODE_PDM,
    MODE_SER_MSB, MODE_PPM, MODE_LEADING, MODE_SER_LSB,
};

bool rp1_pwm_enabled(RP1PWMState *s, unsigned ch)
{
    return s->global_ctrl & BIT(ch);
}

static uint32_t pwm_range(RP1PWMState *s, RP1PWMChannel *c)
{
    return (c->ctrl & CHAN_CTRL_BIND) ? s->common_range : c->range;
}

static uint32_t pwm_duty(RP1PWMState *s, RP1PWMChannel *c)
{
    return (c->ctrl & CHAN_CTRL_BIND) ? s->common_duty : c->duty;
}

/* Fraction of high time, before INVERT, in 1/65536 */
static uint32_t pwm_raw_fraction(RP1PWMState *s, unsigned ch)
{
    RP1PWMChannel *c = &s->ch[ch];
    uint64_t range = pwm_range(s, c), duty = pwm_duty(s, c);

    if (!rp1_pwm_enabled(s, ch)) {
        return 0;
    }
    switch (c->ctrl & CHAN_CTRL_MODE) {
    case MODE_TRAILING:
    case MODE_PHASE_CORRECT:
    case MODE_PDM:
        if (!range) {
            return 0;
        }
        return MIN(duty, range) * 65536 / range;
    case MODE_LEADING:
        if (!range) {
            return 65536;
        }
        return 65536 - MIN(duty, range) * 65536 / range;
    case MODE_PPM:
        return range && duty < range ? 65536 / range : 0;
    default:
        return 0;
    }
}

uint32_t rp1_pwm_high_fraction(RP1PWMState *s, unsigned ch)
{
    uint32_t f = pwm_raw_fraction(s, ch);

    /*
     * INVERT applies to a disabled channel's (low) output as well: the
     * Pi 5 fan stays off with its inverted channel disabled (pwm-fan at
     * cooling state 0)
     */
    if (s->ch[ch].ctrl & CHAN_CTRL_INVERT) {
        f = 65536 - f;
    }
    return f;
}

/* @ns: the virtual time of the edge */
static void pwm_set_out(RP1PWMState *s, unsigned ch, bool level, int64_t ns)
{
    RP1PWMChannel *c = &s->ch[ch];

    if (c->level != level) {
        c->level = level;
        trace_rp1_pwm_out(ch, ns, level);
        qemu_set_irq(s->out[ch], level);
    }
}

static void pwm_tick(void *opaque);

static void pwm_update_channel(RP1PWMState *s, unsigned ch)
{
    RP1PWMChannel *c = &s->ch[ch];
    uint32_t f = rp1_pwm_high_fraction(s, ch);
    uint64_t range = pwm_range(s, c);
    int64_t period;

    trace_rp1_pwm_channel(ch, rp1_pwm_enabled(s, ch), c->ctrl, range,
                          pwm_duty(s, c), f);
    timer_del(c->timer);
    c->high_ns = c->low_ns = 0;
    if (f == 0 || f >= 65536 || !s->clock_hz) {
        pwm_set_out(s, ch, f >= 65536, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
        return;
    }
    if ((c->ctrl & CHAN_CTRL_MODE) == MODE_PHASE_CORRECT) {
        range *= 2;
    }
    period = muldiv64(range, NANOSECONDS_PER_SECOND, s->clock_hz);
    if (period < RP1_PWM_MIN_PERIOD_NS) {
        period *= DIV_ROUND_UP(RP1_PWM_MIN_PERIOD_NS, MAX(period, 1));
    }
    c->high_ns = MAX((period * f) >> 16, 1);
    c->low_ns = MAX(period - c->high_ns, 1);
    c->next_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    pwm_set_out(s, ch, true, c->next_ns);
    c->next_ns += c->high_ns;
    timer_mod(c->timer, c->next_ns);
}

static void pwm_tick(void *opaque)
{
    RP1PWMChannel *c = opaque;

    if (!c->high_ns) {
        return;
    }
    pwm_set_out(c->pwm, c->index, !c->level, c->next_ns);
    c->next_ns += c->level ? c->high_ns : c->low_ns;
    /* never fall behind by more than a period (e.g. after a pause) */
    c->next_ns = MAX(c->next_ns, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) -
                                 c->high_ns - c->low_ns);
    timer_mod(c->timer, c->next_ns);
}

static void pwm_update_all(RP1PWMState *s)
{
    for (unsigned ch = 0; ch < RP1_PWM_NUM_CHANNELS; ch++) {
        pwm_update_channel(s, ch);
    }
}

static uint64_t rp1_pwm_read(void *opaque, hwaddr addr, unsigned size)
{
    RP1PWMState *s = opaque;
    hwaddr reg = addr & 0xfff;

    if (reg >= PWM_CHAN_BASE && reg < PWM_INTR) {
        RP1PWMChannel *c = &s->ch[(reg - PWM_CHAN_BASE) / PWM_CHAN_STRIDE];

        switch ((reg - PWM_CHAN_BASE) % PWM_CHAN_STRIDE) {
        case 0x0:
            return c->ctrl;
        case 0x4:
            return c->range;
        case 0x8:
            return c->phase;
        default:
            return c->duty;
        }
    }
    switch (reg) {
    case PWM_GLOBAL_CTRL:
        return s->global_ctrl;
    case PWM_FIFO_CTRL:
        return s->fifo_ctrl | FIFO_CTRL_FLUSH_DONE;
    case PWM_COMMON_RANGE:
        return s->common_range;
    case PWM_COMMON_DUTY:
        return s->common_duty;
    case PWM_INTE:
        return s->inte;
    case PWM_INTF:
        return s->intf;
    case PWM_INTS:
        return s->intf;
    }
    return 0;
}

static void rp1_pwm_write(void *opaque, hwaddr addr, uint64_t value,
                          unsigned size)
{
    RP1PWMState *s = opaque;
    hwaddr reg = addr & 0xfff;
    unsigned type = (addr >> 12) & 3;
    uint32_t *r;
    uint32_t v = value;

    if (reg >= PWM_CHAN_BASE && reg < PWM_INTR) {
        RP1PWMChannel *c = &s->ch[(reg - PWM_CHAN_BASE) / PWM_CHAN_STRIDE];
        uint32_t *regs[4] = { &c->ctrl, &c->range, &c->phase, &c->duty };

        r = regs[((reg - PWM_CHAN_BASE) % PWM_CHAN_STRIDE) / 4];
    } else {
        switch (reg) {
        case PWM_GLOBAL_CTRL:
            r = &s->global_ctrl;
            break;
        case PWM_FIFO_CTRL:
            r = &s->fifo_ctrl;
            break;
        case PWM_COMMON_RANGE:
            r = &s->common_range;
            break;
        case PWM_COMMON_DUTY:
            r = &s->common_duty;
            break;
        case PWM_DUTY_FIFO:
            qemu_log_mask(LOG_UNIMP, "rp1-pwm: duty FIFO not modelled\n");
            return;
        case PWM_INTE:
            r = &s->inte;
            break;
        case PWM_INTF:
            r = &s->intf;
            break;
        default:
            return;
        }
    }
    switch (type) {
    case 1:
        v = *r ^ v;
        break;
    case 2:
        v = *r | v;
        break;
    case 3:
        v = *r & ~v;
        break;
    }
    *r = v;
    s->global_ctrl &= ~GLOBAL_SET_UPDATE;   /* self-clearing */
    s->fifo_ctrl &= ~0x1f;
    qemu_set_irq(s->irq, (s->intf & 0xff) != 0);
    pwm_update_all(s);
}

static const MemoryRegionOps rp1_pwm_ops = {
    .read = rp1_pwm_read,
    .write = rp1_pwm_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void rp1_pwm_reset_hold(Object *obj, ResetType type)
{
    RP1PWMState *s = RP1_PWM(obj);

    s->global_ctrl = 0;
    s->fifo_ctrl = 0x00020000;
    s->common_range = s->common_duty = 0;
    s->inte = s->intf = 0;
    for (unsigned ch = 0; ch < RP1_PWM_NUM_CHANNELS; ch++) {
        RP1PWMChannel *c = &s->ch[ch];

        c->ctrl = CHAN_CTRL_RESET;
        c->range = c->phase = c->duty = 0;
    }
    pwm_update_all(s);
}

static void rp1_pwm_realize(DeviceState *dev, Error **errp)
{
    RP1PWMState *s = RP1_PWM(dev);

    for (unsigned ch = 0; ch < RP1_PWM_NUM_CHANNELS; ch++) {
        s->ch[ch].pwm = s;
        s->ch[ch].index = ch;
        s->ch[ch].timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, pwm_tick,
                                       &s->ch[ch]);
    }
}

static void rp1_pwm_init(Object *obj)
{
    RP1PWMState *s = RP1_PWM(obj);

    memory_region_init_io(&s->iomem, obj, &rp1_pwm_ops, s, "rp1-pwm",
                          0x4000);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    qdev_init_gpio_out_named(DEVICE(obj), s->out, RP1_PWM_OUT,
                             RP1_PWM_NUM_CHANNELS);
}

static int rp1_pwm_post_load(void *opaque, int version_id)
{
    pwm_update_all(opaque);
    return 0;
}

static const VMStateDescription vmstate_rp1_pwm_chan = {
    .name = "rp1-pwm-channel",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(ctrl, RP1PWMChannel),
        VMSTATE_UINT32(range, RP1PWMChannel),
        VMSTATE_UINT32(phase, RP1PWMChannel),
        VMSTATE_UINT32(duty, RP1PWMChannel),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription vmstate_rp1_pwm = {
    .name = TYPE_RP1_PWM,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = rp1_pwm_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(global_ctrl, RP1PWMState),
        VMSTATE_UINT32(fifo_ctrl, RP1PWMState),
        VMSTATE_UINT32(common_range, RP1PWMState),
        VMSTATE_UINT32(common_duty, RP1PWMState),
        VMSTATE_UINT32(inte, RP1PWMState),
        VMSTATE_UINT32(intf, RP1PWMState),
        VMSTATE_STRUCT_ARRAY(ch, RP1PWMState, RP1_PWM_NUM_CHANNELS, 1,
                             vmstate_rp1_pwm_chan, RP1PWMChannel),
        VMSTATE_END_OF_LIST()
    },
};

static const Property rp1_pwm_properties[] = {
    DEFINE_PROP_UINT32("clock-hz", RP1PWMState, clock_hz, 50000000),
};

static void rp1_pwm_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->desc = "Raspberry Pi RP1 PWM";
    dc->realize = rp1_pwm_realize;
    dc->vmsd = &vmstate_rp1_pwm;
    device_class_set_props(dc, rp1_pwm_properties);
    rc->phases.hold = rp1_pwm_reset_hold;
    /* Reason: part of RP1 */
    dc->user_creatable = false;
}

static const TypeInfo rp1_pwm_types[] = {
    {
        .name           = TYPE_RP1_PWM,
        .parent         = TYPE_SYS_BUS_DEVICE,
        .instance_size  = sizeof(RP1PWMState),
        .instance_init  = rp1_pwm_init,
        .class_init     = rp1_pwm_class_init,
    },
};

DEFINE_TYPES(rp1_pwm_types)
