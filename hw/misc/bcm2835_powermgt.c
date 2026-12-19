/*
 * BCM2835 Power Management emulation
 *
 * Copyright (C) 2017 Marcin Chojnacki <marcinch7@gmail.com>
 * Copyright (C) 2021 Nolan Leake <nolan@sigbus.net>
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 */

#include "qemu/osdep.h"
#include "qemu/cutils.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/misc/bcm2835_powermgt.h"
#include "hw/core/qdev-properties.h"
#include "qapi/visitor.h"
#include "migration/vmstate.h"
#include "system/runstate.h"

#define PASSWORD 0x5a000000
#define PASSWORD_MASK 0xff000000

#define R_RSTC 0x1c
#define V_RSTC_WRCFG_MASK 0x30
#define V_RSTC_FULL_RESET 0x20
#define R_RSTS 0x20
#define V_RSTS_POWEROFF 0x555 /* Linux uses partition 63 to indicate halt. */
#define V_RSTS_PARTITION 0x555 /* partition number, in the even bits */
#define V_RSTS_HADWRF 0x20 /* had a watchdog full reset */
#define V_RSTS_HADPOR 0x1000 /* had a power-on reset */
#define R_WDOG 0x24
#define V_WDOG_TIME_MASK 0xfffff
#define WDOG_TICKS_PER_SECOND 65536
/*
 * Power domain words (bcm2835-power): PM_IMAGE 0x108, PM_GRAFX 0x10c,
 * PM_PROC 0x110, BCM2712 PM_GRAFX_2712 0x304 (V3D).  POWOK follows POWUP and
 * MRDONE follows MEMREP, so power-up sequences complete at once.
 */
#define R_PD_FIRST 0x100
#define R_PD_LAST 0x3fc
#define V_PD_POWUP 0x1
#define V_PD_POWOK 0x2
#define V_PD_MEMREP 0x8
#define V_PD_MRDONE 0x10

static void bcm2835_powermgt_expire(void *opaque)
{
    BCM2835PowerMgtState *s = opaque;

    if ((s->rsts & 0xfff) == V_RSTS_POWEROFF) {
        qemu_system_shutdown_request(SHUTDOWN_CAUSE_GUEST_SHUTDOWN);
    } else {
        qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
    }
}

static void bcm2835_powermgt_update_wdog(BCM2835PowerMgtState *s)
{
    uint64_t timeout_ns;

    if ((s->rstc & V_RSTC_WRCFG_MASK) != V_RSTC_FULL_RESET ||
        s->wdog == 0) {
        timer_del(s->wdog_timer);
        return;
    }

    timeout_ns = muldiv64(s->wdog, NANOSECONDS_PER_SECOND,
                          WDOG_TICKS_PER_SECOND);
    timer_mod(s->wdog_timer,
              qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + timeout_ns);
}

static uint64_t bcm2835_powermgt_read(void *opaque, hwaddr offset,
                                      unsigned size)
{
    BCM2835PowerMgtState *s = (BCM2835PowerMgtState *)opaque;
    uint32_t res = 0;

    switch (offset) {
    case R_RSTC:
        res = s->rstc;
        break;
    case R_RSTS:
        res = s->rsts;
        break;
    case R_WDOG:
        /* The watchdog counts down while it runs */
        if (timer_pending(s->wdog_timer)) {
            int64_t left = timer_expire_time_ns(s->wdog_timer) -
                           qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

            res = left <= 0 ? 0 :
                  muldiv64(left, WDOG_TICKS_PER_SECOND,
                           NANOSECONDS_PER_SECOND) & V_WDOG_TIME_MASK;
        } else {
            res = s->wdog;
        }
        break;

    case R_PD_FIRST ... R_PD_LAST:
        res = s->pd[offset >> 2];
        res &= ~(V_PD_POWOK | V_PD_MRDONE);
        res |= (res & V_PD_POWUP) ? V_PD_POWOK : 0;
        res |= (res & V_PD_MEMREP) ? V_PD_MRDONE : 0;
        break;

    default:
        qemu_log_mask(LOG_UNIMP,
                      "bcm2835_powermgt_read: Unknown offset 0x%08"HWADDR_PRIx
                      "\n", offset);
        res = 0;
        break;
    }

    return res;
}

static void bcm2835_powermgt_write(void *opaque, hwaddr offset,
                                   uint64_t value, unsigned size)
{
    BCM2835PowerMgtState *s = (BCM2835PowerMgtState *)opaque;

    if ((value & PASSWORD_MASK) != PASSWORD) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "bcm2835_powermgt_write: Bad password 0x%"PRIx64
                      " at offset 0x%08"HWADDR_PRIx"\n",
                      value, offset);
        return;
    }

    value = value & ~PASSWORD_MASK;

    switch (offset) {
    case R_RSTC:
        s->rstc = value;
        bcm2835_powermgt_update_wdog(s);
        break;
    case R_RSTS:
        qemu_log_mask(LOG_UNIMP,
                      "bcm2835_powermgt_write: RSTS\n");
        s->rsts = value;
        break;
    case R_WDOG:
        s->wdog = value & V_WDOG_TIME_MASK;
        bcm2835_powermgt_update_wdog(s);
        break;

    case R_PD_FIRST ... R_PD_LAST:
        s->pd[offset >> 2] = value;
        break;

    default:
        qemu_log_mask(LOG_UNIMP,
                      "bcm2835_powermgt_write: Unknown offset 0x%08"HWADDR_PRIx
                      "\n", offset);
        break;
    }
}

static const MemoryRegionOps bcm2835_powermgt_ops = {
    .read = bcm2835_powermgt_read,
    .write = bcm2835_powermgt_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static bool bcm2835_powermgt_pd_needed(void *opaque)
{
    BCM2835PowerMgtState *s = opaque;

    return !buffer_is_zero(s->pd, sizeof(s->pd));
}

/* The power domain words, zero until the guest writes them */
static const VMStateDescription vmstate_bcm2835_powermgt_pd = {
    .name = TYPE_BCM2835_POWERMGT "/power-domains",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = bcm2835_powermgt_pd_needed,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(pd, BCM2835PowerMgtState, 0x400 / 4),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_bcm2835_powermgt = {
    .name = TYPE_BCM2835_POWERMGT,
    .version_id = 2,
    .minimum_version_id = 2,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(rstc, BCM2835PowerMgtState),
        VMSTATE_UINT32(rsts, BCM2835PowerMgtState),
        VMSTATE_UINT32(wdog, BCM2835PowerMgtState),
        VMSTATE_TIMER_PTR(wdog_timer, BCM2835PowerMgtState),
        VMSTATE_END_OF_LIST()
    },
    .subsections = (const VMStateDescription * const []) {
        &vmstate_bcm2835_powermgt_pd,
        NULL
    }
};

static void bcm2835_powermgt_init(Object *obj)
{
    BCM2835PowerMgtState *s = BCM2835_POWERMGT(obj);

    memory_region_init_io(&s->iomem, obj, &bcm2835_powermgt_ops, s,
                          TYPE_BCM2835_POWERMGT, 0x400);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->iomem);
    s->wdog_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                                 bcm2835_powermgt_expire, s);
}

static void bcm2835_powermgt_finalize(Object *obj)
{
    BCM2835PowerMgtState *s = BCM2835_POWERMGT(obj);

    timer_free(s->wdog_timer);
}

/*
 * RSTS lives in the always-on domain: a reset of the running system (the
 * watchdog, which is how the firmware and Linux reboot - a real watchdog
 * timeout looks the same) keeps the partition the OS asked for (tryboot,
 * halt) and records the watchdog reset; only power-on starts from
 * scratch.  On a Pi 5 the power-on flag is still there after the first
 * reboot: get_rsts reads 1000 after power-on, 1020 after the first
 * reboot and 20 after the next ones (fpgas.online-setup-pi#27).
 */
uint32_t bcm2835_powermgt_rsts_after_reset(BCM2835PowerMgtState *s)
{
    uint32_t rsts = (s->rsts & V_RSTS_PARTITION) | V_RSTS_HADWRF;

    if (s->keep_por && (s->rsts & (V_RSTS_HADPOR | V_RSTS_HADWRF)) ==
        V_RSTS_HADPOR) {
        rsts |= V_RSTS_HADPOR;
    }
    return rsts;
}

static void bcm2835_powermgt_get_next_rsts(Object *obj, Visitor *v,
                                           const char *name, void *opaque,
                                           Error **errp)
{
    uint32_t rsts = bcm2835_powermgt_rsts_after_reset(BCM2835_POWERMGT(obj));

    visit_type_uint32(v, name, &rsts, errp);
}

static void bcm2835_powermgt_reset(DeviceState *dev)
{
    BCM2835PowerMgtState *s = BCM2835_POWERMGT(dev);

    /* https://elinux.org/BCM2835_registers#PM */
    s->rstc = 0x00000102;
    if (s->powered_on) {
        s->rsts = bcm2835_powermgt_rsts_after_reset(s);
    } else {
        /*
         * The first reset of this QEMU: power-on, or what an external
         * boot loop that restarts QEMU on a reboot says the reset was
         */
        s->rsts = s->reset_status ?: V_RSTS_HADPOR;
        s->powered_on = true;
    }
    s->wdog = 0x00000000;
    memset(s->pd, 0, sizeof(s->pd));
    timer_del(s->wdog_timer);
}

static const Property bcm2835_powermgt_props[] = {
    DEFINE_PROP_UINT32("reset-status", BCM2835PowerMgtState, reset_status, 0),
    DEFINE_PROP_BOOL("keep-por", BCM2835PowerMgtState, keep_por, false),
};

static void bcm2835_powermgt_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, bcm2835_powermgt_reset);
    device_class_set_props(dc, bcm2835_powermgt_props);
    /* for an external boot loop: the "reset-status" of the next start */
    object_class_property_add(OBJECT_CLASS(klass), "next-reset-status",
                              "uint32", NULL, bcm2835_powermgt_get_next_rsts,
                              NULL, NULL, NULL);
    dc->vmsd = &vmstate_bcm2835_powermgt;
}

static const TypeInfo bcm2835_powermgt_info = {
    .name          = TYPE_BCM2835_POWERMGT,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(BCM2835PowerMgtState),
    .class_init    = bcm2835_powermgt_class_init,
    .instance_init = bcm2835_powermgt_init,
    .instance_finalize = bcm2835_powermgt_finalize,
};

static void bcm2835_powermgt_register_types(void)
{
    type_register_static(&bcm2835_powermgt_info);
}

type_init(bcm2835_powermgt_register_types)
