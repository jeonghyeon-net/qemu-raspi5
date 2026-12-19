/*
 * Broadcom V3D 7.1 GPU (BCM2712, Raspberry Pi 5): register file, MMU,
 * interrupts and the job worker thread
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The device tree node ("brcm,2712-v3d") has three register windows: the
 * hub (shared units: TFU, MMU, GMP, hub interrupts), core 0 (CLE, PTB, CSD,
 * performance counters, core interrupts) and the SMS power sequencer.  The
 * Linux driver (drivers/gpu/drm/v3d) starts a job by writing its last
 * register: CT0QEA (binning control list), CT1QEA (render control list),
 * CSD QUEUED_CFG0 (compute dispatch) or TFU ICFG (texture formatting unit).
 * Jobs run on one worker thread per unit (binner, renderer, CSD, TFU), in
 * submission order within a unit and concurrently across units as on the
 * hardware, against guest memory through the V3D MMU (one level of 4 KiB
 * PTEs).  The kernel orders dependent jobs itself, and its hang check
 * expects a queued job to progress while another unit is busy.
 * Completion raises FLDONE/FRDONE/CSDDONE on the core interrupt (GIC SPI
 * 249) or TFUC on the hub interrupt (SPI 250) from a bottom half.
 *
 * Identification registers are those of a production BCM2712 (V3D 7.1,
 * one core, 4 slices x 4 QPUs, 64 KiB VPM), see Mesa's drm-shim.
 */

#include "qemu/osdep.h"
#include "qemu/cutils.h"
#include "qemu/log.h"
#include "qemu/main-loop.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "system/address-spaces.h"
#include "system/dma.h"
#include "v3d_int.h"

#define HUB(off)  (s->hub[(off) >> 2])
#define CORE(off) (s->core[(off) >> 2])

static void v3d_update_irq_locked(BCM2712V3DState *s, bool *hub, bool *core)
{
    *hub = (s->hub_int_sts & ~s->hub_int_msk) != 0;
    *core = (s->core_int_sts & ~s->core_int_msk) != 0;
}

static void v3d_update_irq(BCM2712V3DState *s)
{
    bool hub, core;

    qemu_mutex_lock(&s->lock);
    v3d_update_irq_locked(s, &hub, &core);
    qemu_mutex_unlock(&s->lock);
    qemu_set_irq(s->hub_irq, hub);
    qemu_set_irq(s->core_irq, core);
}

static void v3d_irq_bh(void *opaque)
{
    v3d_update_irq(opaque);
}

/* ------------------------------------------------------------------ */
/* Worker thread */

QEMU_BUILD_BUG_ON(V3D_JOB_NTYPES != BCM2712_V3D_UNITS);

static void v3d_queue_job(BCM2712V3DState *s, V3DJob *job)
{
    V3DUnit *u = &s->unit[job->type];

    job->generation = s->generation;
    job->pt_base = HUB(V3D_MMU_PT_PA_BASE);
    job->mmu_enabled = HUB(V3D_MMU_CTL) & V3D_MMU_CTL_ENABLE;
    job->illegal_page = 0;
    if (HUB(V3D_MMU_ILLEGAL_ADDR) & V3D_MMU_ILLEGAL_ADDR_ENABLE) {
        job->illegal_page = HUB(V3D_MMU_ILLEGAL_ADDR) & 0x0fffffff;
    }
    job->next = NULL;
    if (u->queue_tail) {
        u->queue_tail->next = job;
    } else {
        u->queue_head = job;
    }
    u->queue_tail = job;
    qemu_cond_broadcast(&s->cond);
}

bool v3d_job_aborted(BCM2712V3DState *s, const V3DJob *job)
{
    return qatomic_read(&s->generation) != job->generation ||
           qatomic_read(&s->quit);
}

void v3d_report_ct_progress(BCM2712V3DState *s, int ct, uint32_t ca)
{
    qatomic_set(&CORE(V3D_CLE_CT0CA + 4 * ct), ca);
}

/* Signal progress inside a long-running list (the kernel also watches RA) */
void v3d_report_ct_tick(BCM2712V3DState *s, int ct)
{
    qatomic_add(&CORE(V3D_CLE_CT0RA + 4 * ct), 4);
}

void v3d_report_csd_progress(BCM2712V3DState *s, uint32_t batches_left)
{
    qatomic_set(&CORE(V3D_CSD_CURRENT_CFG4), batches_left);
}

static void v3d_job_done(BCM2712V3DState *s, V3DJob *job)
{
    uint32_t v;

    qemu_mutex_lock(&s->lock);
    if (job->generation != s->generation) {
        qemu_mutex_unlock(&s->lock);
        return;
    }
    switch (job->type) {
    case V3D_JOB_BIN:
        CORE(V3D_CLE_CT0CA) = job->r[1];
        CORE(V3D_CLE_CT0CS) &= ~V3D_CLE_CTCS_CTRUN;
        v = CORE(V3D_CLE_BFC);
        CORE(V3D_CLE_BFC) = (v & ~0xff) | ((v + 1) & 0xff);
        s->core_int_sts |= V3D_INT_FLDONE;
        break;
    case V3D_JOB_RENDER:
        CORE(V3D_CLE_CT1CA) = job->r[1];
        CORE(V3D_CLE_CT1CS) &= ~V3D_CLE_CTCS_CTRUN;
        v = CORE(V3D_CLE_RFC);
        CORE(V3D_CLE_RFC) = (v & ~0xff) | ((v + 1) & 0xff);
        s->core_int_sts |= V3D_INT_FRDONE;
        break;
    case V3D_JOB_CSD:
        v = CORE(V3D_CSD_STATUS);
        v = (v & ~0xff0) | ((((v >> 4) + 1) & 0xff) << 4);
        CORE(V3D_CSD_STATUS) = v & ~3u;
        CORE(V3D_CSD_CURRENT_CFG4) = 0;
        s->core_int_sts |= V3D_INT_CSDDONE;
        break;
    case V3D_JOB_TFU:
        v = HUB(V3D_TFU_CS);
        v = (v & ~(0xffu << 16)) | ((((v >> 16) + 1) & 0xff) << 16);
        HUB(V3D_TFU_CS) = v & ~V3D_TFU_CS_BUSY;
        if (job->r[11] & V3D_TFU_ICFG_IOC) {
            s->hub_int_sts |= V3D_HUB_INT_TFUC;
        }
        break;
    default:
        break;
    }
    qemu_mutex_unlock(&s->lock);
    qemu_bh_schedule(s->irq_bh);
}

static void *v3d_worker(void *opaque)
{
    V3DUnit *u = opaque;
    BCM2712V3DState *s = u->s;

    rcu_register_thread();
    qemu_mutex_lock(&s->lock);
    for (;;) {
        V3DJob *job;

        while (!u->queue_head && !s->quit) {
            qemu_cond_wait(&s->cond, &s->lock);
        }
        if (s->quit) {
            break;
        }
        job = u->queue_head;
        u->queue_head = job->next;
        if (!u->queue_head) {
            u->queue_tail = NULL;
        }
        if (job->generation != s->generation) {
            g_free(job);
            continue;
        }
        u->busy = true;
        qemu_mutex_unlock(&s->lock);
        /* jobs see what earlier jobs and the CPU wrote: drop texel caches */
        qatomic_inc(&s->mem_epoch);

        v3d_dbg(s, V3D_DBG_JOBS, "job %d start r0=%08x r1=%08x\n",
                job->type, job->r[0], job->r[1]);
        if (s->exec && !(s->debug & V3D_DBG_NOEXEC)) {
            switch (job->type) {
            case V3D_JOB_BIN:
                v3d_exec_bin(s, job);
                break;
            case V3D_JOB_RENDER:
                v3d_exec_render(s, job);
                break;
            case V3D_JOB_CSD:
                v3d_exec_csd(s, job);
                break;
            case V3D_JOB_TFU:
                v3d_exec_tfu(s, job);
                break;
            default:
                break;
            }
        }
        v3d_dbg(s, V3D_DBG_JOBS, "job %d done\n", job->type);
        v3d_job_done(s, job);
        g_free(job);

        qemu_mutex_lock(&s->lock);
        u->busy = false;
        qemu_cond_broadcast(&s->cond);
    }
    qemu_mutex_unlock(&s->lock);
    rcu_unregister_thread();
    return NULL;
}

/* Drop queued and running jobs (running ones stop at their next check) */
static void v3d_abort_jobs_locked(BCM2712V3DState *s)
{
    bool busy;

    for (int i = 0; i < BCM2712_V3D_UNITS; i++) {
        V3DJob *job = s->unit[i].queue_head;

        while (job) {
            V3DJob *next = job->next;
            g_free(job);
            job = next;
        }
        s->unit[i].queue_head = s->unit[i].queue_tail = NULL;
    }
    qatomic_inc(&s->generation);
    do {
        busy = false;
        for (int i = 0; i < BCM2712_V3D_UNITS; i++) {
            busy |= s->unit[i].busy;
        }
        if (busy) {
            qemu_cond_wait(&s->cond, &s->lock);
        }
    } while (busy);
}

/* ------------------------------------------------------------------ */
/* Register file */

static void v3d_reset_regs_locked(BCM2712V3DState *s)
{
    memset(s->hub, 0, sizeof(s->hub));
    memset(s->core, 0, sizeof(s->core));

    HUB(V3D_HUB_AXICFG) = 0xf;
    HUB(V3D_HUB_UIFCFG) = 0x45;
    HUB(V3D_HUB_IDENT0) = 0x42554856;               /* "VHUB" */
    /* MSO, 1 host, 1 core, revision 7.1 */
    HUB(V3D_HUB_IDENT1) = 0x00081117;
    HUB(V3D_HUB_IDENT2) = 0x00001900;               /* with MMU */
    HUB(V3D_HUB_IDENT3) = (s->compat_rev << 16) | (s->rev << 8);
    /* 32-bit VA, 36-bit PA (PTEs hold 24-bit 4 KiB page numbers) */
    HUB(V3D_MMU_DEBUG_INFO) = (6 << 8) | (2 << 4) | 1;
    HUB(V3D_TFU_CS) = 0x10 << 8;                    /* 16 free input slots */

    CORE(V3D_CTL_IDENT0) = 0x07443356;              /* "V3D", version 7 */
    /* 64 KiB VPM, 1 TMU per slice, 4 QPUs/slice, 4 slices, minor 1 */
    CORE(V3D_CTL_IDENT1) = 0x81001441;
    CORE(V3D_CTL_IDENT2) = 0xc0078101;

    s->hub_int_sts = s->core_int_sts = 0;
    s->hub_int_msk = s->core_int_msk = 0xffffffff;
    s->mmu_vio_addr = s->mmu_vio_id = 0;
    s->pctr_start_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
}

static uint32_t v3d_pctr_read(BCM2712V3DState *s, unsigned n)
{
    uint32_t en = CORE(V3D_PCTR_0_EN);
    uint32_t src = (CORE(V3D_PCTR_0_SRC_0_3 + (n / 4) * 4) >> ((n % 4) * 8)) &
                   0xff;

    if (!(en & (1u << n))) {
        return CORE(V3D_PCTR_0_PCTR0 + 4 * n);
    }
    if (src == 0) {
        /* cycle count at the nominal 960 MHz */
        int64_t ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - s->pctr_start_ns;
        return (uint32_t)(ns * 24 / 25);
    }
    return CORE(V3D_PCTR_0_PCTR0 + 4 * n);
}

static uint64_t v3d_hub_read(void *opaque, hwaddr addr, unsigned size)
{
    BCM2712V3DState *s = opaque;
    uint32_t v;

    qemu_mutex_lock(&s->lock);
    switch (addr) {
    case V3D_HUB_INT_STS:
        v = s->hub_int_sts;
        break;
    case V3D_HUB_INT_MSK_STS:
        v = s->hub_int_msk;
        break;
    case V3D_HUB_INT_SET:
    case V3D_HUB_INT_CLR:
    case V3D_HUB_INT_MSK_SET:
    case V3D_HUB_INT_MSK_CLR:
        v = 0;
        break;
    case V3D_GMP_STATUS:
        v = 0;              /* idle, nothing outstanding */
        break;
    case V3D_MMU_VIO_ADDR:
        v = s->mmu_vio_addr;
        break;
    case V3D_MMU_VIO_ID:
        v = s->mmu_vio_id;
        break;
    default:
        v = qatomic_read(&s->hub[addr >> 2]);
        break;
    }
    qemu_mutex_unlock(&s->lock);
    return v;
}

static void v3d_hub_write(void *opaque, hwaddr addr, uint64_t val64,
                          unsigned size)
{
    BCM2712V3DState *s = opaque;
    uint32_t val = val64;
    V3DJob *job;

    qemu_mutex_lock(&s->lock);
    switch (addr) {
    case V3D_HUB_IDENT0:
    case V3D_HUB_IDENT1:
    case V3D_HUB_IDENT2:
    case V3D_HUB_IDENT3:
    case V3D_HUB_UIFCFG:
    case V3D_MMU_DEBUG_INFO:
    case V3D_GMP_STATUS:
        break;
    case V3D_HUB_INT_SET:
        s->hub_int_sts |= val;
        break;
    case V3D_HUB_INT_CLR:
        s->hub_int_sts &= ~val;
        break;
    case V3D_HUB_INT_MSK_SET:
        s->hub_int_msk |= val;
        break;
    case V3D_HUB_INT_MSK_CLR:
        s->hub_int_msk &= ~val;
        break;
    case V3D_MMUC_CONTROL:
        /* flushes and clears complete at once */
        HUB(addr) = val & ~(V3D_MMUC_CONTROL_FLUSH | V3D_MMUC_CONTROL_FLUSHING |
                            V3D_MMUC_CONTROL_CLEAR);
        break;
    case V3D_MMU_CTL:
        HUB(addr) = (HUB(addr) & V3D_MMU_CTL_STATUS_BITS & ~val) |
                    (val & ~(V3D_MMU_CTL_STATUS_BITS | V3D_MMU_CTL_TLB_CLEAR |
                             V3D_MMU_CTL_TLB_CLEARING | (1u << 3)));
        break;
    case V3D_MMU_SHOOT_DOWN:
        HUB(addr) = val & ~(3u << 28);
        break;
    case V3D_TFU_CS:
        if (val & V3D_TFU_CS_TFURST) {
            /* the TFU job (if any) completes right away anyway */
        }
        break;
    case V3D_TFU_ICFG:
        HUB(addr) = val;
        job = g_new0(V3DJob, 1);
        job->type = V3D_JOB_TFU;
        job->r[0] = HUB(V3D_TFU_IIA);
        job->r[1] = HUB(V3D_TFU_ICA);
        job->r[2] = HUB(V3D_TFU_IIS);
        job->r[3] = HUB(V3D_TFU_IUA);
        job->r[4] = HUB(V3D_TFU_IOC);
        job->r[5] = HUB(V3D_TFU_IOA);
        job->r[6] = HUB(V3D_TFU_IOS);
        for (int i = 0; i < 4; i++) {
            job->r[7 + i] = HUB(V3D_TFU_COEF0 + 4 * i);
            job->r[12 + i] = HUB(V3D_TFU_CCOL0 + 4 * i);
        }
        job->r[11] = val;
        HUB(V3D_TFU_CS) |= V3D_TFU_CS_BUSY;
        v3d_queue_job(s, job);
        break;
    default:
        if (addr < BCM2712_V3D_HUB_SIZE) {
            HUB(addr) = val;
        }
        break;
    }
    qemu_mutex_unlock(&s->lock);
    v3d_update_irq(s);
}

static uint64_t v3d_core_read(void *opaque, hwaddr addr, unsigned size)
{
    BCM2712V3DState *s = opaque;
    uint32_t v;

    qemu_mutex_lock(&s->lock);
    switch (addr) {
    case V3D_CTL_INT_STS:
        v = s->core_int_sts;
        break;
    case V3D_CTL_INT_MSK_STS:
        v = s->core_int_msk;
        break;
    case V3D_CTL_INT_SET:
    case V3D_CTL_INT_CLR:
    case V3D_CTL_INT_MSK_SET:
    case V3D_CTL_INT_MSK_CLR:
        v = 0;
        break;
    case V3D_PCTR_0_PCTR0 ... V3D_PCTR_0_PCTR31:
        v = v3d_pctr_read(s, (addr - V3D_PCTR_0_PCTR0) / 4);
        break;
    default:
        v = qatomic_read(&s->core[addr >> 2]);
        break;
    }
    qemu_mutex_unlock(&s->lock);
    return v;
}

static void v3d_core_write(void *opaque, hwaddr addr, uint64_t val64,
                           unsigned size)
{
    BCM2712V3DState *s = opaque;
    uint32_t val = val64;
    V3DJob *job;

    qemu_mutex_lock(&s->lock);
    switch (addr) {
    case V3D_CTL_IDENT0:
    case V3D_CTL_IDENT1:
    case V3D_CTL_IDENT2:
    case V3D_CSD_STATUS:
        break;
    case V3D_CTL_INT_SET:
        s->core_int_sts |= val;
        break;
    case V3D_CTL_INT_CLR:
        s->core_int_sts &= ~val;
        break;
    case V3D_CTL_INT_MSK_SET:
        s->core_int_msk |= val;
        break;
    case V3D_CTL_INT_MSK_CLR:
        s->core_int_msk &= ~val;
        break;
    case V3D_CTL_L2TCACTL:
        /* cache operations finish at once: everything is write-through */
        CORE(addr) = val & ~(V3D_L2TCACTL_TMUWCF | V3D_L2TCACTL_L2TFLS);
        break;
    case V3D_CTL_L2CACTL:
        CORE(addr) = val & ~(1u << 2);
        break;
    case V3D_CTL_SLCACTL:
        CORE(addr) = 0;
        break;
    case V3D_CLE_CT0QEA:
        CORE(addr) = val;
        job = g_new0(V3DJob, 1);
        job->type = V3D_JOB_BIN;
        job->r[0] = CORE(V3D_CLE_CT0QBA);
        job->r[1] = val;
        job->r[2] = CORE(V3D_CLE_CT0QMA);
        job->r[3] = CORE(V3D_CLE_CT0QMS);
        job->r[4] = CORE(V3D_CLE_CT0QTS);
        CORE(V3D_CLE_CT0CA) = job->r[0];
        CORE(V3D_CLE_CT0EA) = val;
        CORE(V3D_CLE_CT0CS) |= V3D_CLE_CTCS_CTRUN;
        v3d_queue_job(s, job);
        break;
    case V3D_CLE_CT1QEA:
        CORE(addr) = val;
        job = g_new0(V3DJob, 1);
        job->type = V3D_JOB_RENDER;
        job->r[0] = CORE(V3D_CLE_CT1QBA);
        job->r[1] = val;
        CORE(V3D_CLE_CT1CA) = job->r[0];
        CORE(V3D_CLE_CT1EA) = val;
        CORE(V3D_CLE_CT1CS) |= V3D_CLE_CTCS_CTRUN;
        v3d_queue_job(s, job);
        break;
    case V3D_CSD_QUEUED_CFG0:
        CORE(addr) = val;
        job = g_new0(V3DJob, 1);
        job->type = V3D_JOB_CSD;
        for (int i = 0; i < 8; i++) {
            job->r[i] = CORE(V3D_CSD_QUEUED_CFG0 + 4 * i);
            CORE(V3D_CSD_CURRENT_CFG0 + 4 * i) = job->r[i];
        }
        CORE(V3D_CSD_STATUS) |= 2;      /* have current dispatch */
        v3d_queue_job(s, job);
        break;
    case V3D_PCTR_0_CLR:
        for (int i = 0; i < 32; i++) {
            if (val & (1u << i)) {
                CORE(V3D_PCTR_0_PCTR0 + 4 * i) = 0;
            }
        }
        if (val & 1) {
            s->pctr_start_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        }
        break;
    case V3D_PCTR_0_EN:
        /* latch time-based counters when they stop */
        for (int i = 0; i < 32; i++) {
            if ((CORE(addr) & ~val) & (1u << i)) {
                CORE(V3D_PCTR_0_PCTR0 + 4 * i) = v3d_pctr_read(s, i);
            }
        }
        CORE(addr) = val;
        break;
    default:
        if (addr < BCM2712_V3D_CORE_SIZE) {
            CORE(addr) = val;
        }
        break;
    }
    qemu_mutex_unlock(&s->lock);
    v3d_update_irq(s);
}

static uint64_t v3d_sms_read(void *opaque, hwaddr addr, unsigned size)
{
    BCM2712V3DState *s = opaque;

    switch (addr) {
    case V3D_SMS_REE_CS:
        return s->sms_ree;
    case V3D_SMS_TEE_CS:
        return s->sms_tee;
    }
    return 0;
}

static void v3d_sms_write(void *opaque, hwaddr addr, uint64_t val64,
                          unsigned size)
{
    BCM2712V3DState *s = opaque;
    uint32_t val = val64;

    switch (addr) {
    case V3D_SMS_REE_CS:
        if ((val & V3D_SMS_STATE_MASK) == 4) {
            /* reset request: the GPU is reset and back to idle at once */
            qemu_mutex_lock(&s->lock);
            v3d_abort_jobs_locked(s);
            v3d_reset_regs_locked(s);
            qemu_mutex_unlock(&s->lock);
            v3d_update_irq(s);
        }
        s->sms_ree = V3D_SMS_IDLE;
        break;
    case V3D_SMS_TEE_CS:
        if (val & V3D_SMS_POWER_OFF) {
            s->sms_tee = V3D_SMS_POWER_OFF_STATE;
            s->sms_ree = V3D_SMS_POWER_OFF_STATE;
        } else if (val & V3D_SMS_CLEAR_POWER_OFF) {
            s->sms_tee = V3D_SMS_IDLE;
            s->sms_ree = V3D_SMS_IDLE;
        }
        break;
    }
}

static const MemoryRegionOps v3d_hub_ops = {
    .read = v3d_hub_read,
    .write = v3d_hub_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static const MemoryRegionOps v3d_core_ops = {
    .read = v3d_core_read,
    .write = v3d_core_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static const MemoryRegionOps v3d_sms_ops = {
    .read = v3d_sms_read,
    .write = v3d_sms_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

/* ------------------------------------------------------------------ */
/* GPU virtual memory */

typedef struct V3DMapping {
    uint8_t *host;
    hwaddr len;
    bool written;
} V3DMapping;

static void v3d_mapping_free(gpointer p)
{
    g_free(p);
}

void v3d_mem_init(V3DMem *m, BCM2712V3DState *s, const V3DJob *job)
{
    memset(m, 0, sizeof(*m));
    m->s = s;
    m->pt_base = job->pt_base;
    m->mmu_enabled = job->mmu_enabled;
    m->illegal_page = job->illegal_page;
    m->pages = g_hash_table_new_full(g_direct_hash, g_direct_equal, NULL,
                                     v3d_mapping_free);
    m->zero = g_malloc0(8192);
}

void v3d_mem_finish(V3DMem *m)
{
    GHashTableIter it;
    gpointer key, value;

    g_hash_table_iter_init(&it, m->pages);
    while (g_hash_table_iter_next(&it, &key, &value)) {
        V3DMapping *map = value;
        if (map->host) {
            address_space_unmap(m->s->dma_as, map->host, map->len, true,
                                map->written ? map->len : 0);
        }
    }
    g_hash_table_destroy(m->pages);
    if (m->faults) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "v3d: %u MMU faults in job, last at 0x%08x%s\n",
                      m->faults, m->last_fault_va,
                      m->fault_write ? " (write)" : "");
    }
    g_free(m->zero);
}

static void v3d_mem_fault(V3DMem *m, uint32_t va, bool write)
{
    BCM2712V3DState *s = m->s;

    m->faults++;
    m->last_fault_va = va;
    m->fault_write = write;
    if (m->faults == 1) {
        qemu_mutex_lock(&s->lock);
        s->mmu_vio_addr = va;
        s->mmu_vio_id = 0;
        HUB(V3D_MMU_CTL) |= V3D_MMU_CTL_PT_INVALID;
        if (HUB(V3D_MMU_CTL) & V3D_MMU_CTL_PT_INVALID_INT) {
            s->hub_int_sts |= V3D_HUB_INT_MMU_PTI;
        }
        qemu_mutex_unlock(&s->lock);
        qemu_bh_schedule(s->irq_bh);
    }
}

uint8_t *v3d_mem_page(V3DMem *m, uint32_t va, bool write)
{
    uint32_t page = va >> 12;
    unsigned idx = page % V3D_MEM_FAST;
    V3DMapping *map;
    uint64_t pa;

    if (m->fast[idx].tag == page + 1 && (!write || m->fast[idx].written)) {
        return m->fast[idx].host + (va & 0xfff);
    }
    map = g_hash_table_lookup(m->pages, GUINT_TO_POINTER(page));
    if (!map) {
        map = g_new0(V3DMapping, 1);
        if (m->mmu_enabled) {
            uint32_t pte = address_space_ldl_le(m->s->dma_as,
                                                ((uint64_t)m->pt_base << 12) +
                                                page * 4ull,
                                                MEMTXATTRS_UNSPECIFIED, NULL);
            if (!(pte & (1u << 28))) {
                pa = UINT64_MAX;
            } else {
                pa = (uint64_t)(pte & 0xffffff) << 12;
            }
        } else {
            pa = (uint64_t)page << 12;
        }
        if (pa != UINT64_MAX) {
            map->len = 4096;
            map->host = address_space_map(m->s->dma_as, pa, &map->len, true,
                                          MEMTXATTRS_UNSPECIFIED);
            if (map->host && map->len < 4096) {
                address_space_unmap(m->s->dma_as, map->host, map->len, true,
                                    0);
                map->host = NULL;
            }
        }
        g_hash_table_insert(m->pages, GUINT_TO_POINTER(page), map);
    }
    if (!map->host) {
        v3d_mem_fault(m, va, write);
        if (write) {
            /* writes to unmapped pages land in a throw-away page */
            return m->zero + 4096 + (va & 0xfff);
        }
        return m->zero + (va & 0xfff);
    }
    if (write) {
        map->written = true;
    }
    m->fast[idx].tag = page + 1;
    m->fast[idx].written = map->written;
    m->fast[idx].host = map->host;
    return map->host + (va & 0xfff);
}

void v3d_mem_read(V3DMem *m, uint32_t va, void *buf, uint32_t len)
{
    uint8_t *d = buf;

    while (len) {
        uint32_t n = MIN(len, 4096 - (va & 0xfff));
        memcpy(d, v3d_mem_page(m, va, false), n);
        d += n;
        va += n;
        len -= n;
    }
}

void v3d_mem_write(V3DMem *m, uint32_t va, const void *buf, uint32_t len)
{
    const uint8_t *d = buf;

    while (len) {
        uint32_t n = MIN(len, 4096 - (va & 0xfff));
        memcpy(v3d_mem_page(m, va, true), d, n);
        d += n;
        va += n;
        len -= n;
    }
}

/* ------------------------------------------------------------------ */

static void bcm2712_v3d_reset(DeviceState *dev)
{
    BCM2712V3DState *s = BCM2712_V3D(dev);

    qemu_mutex_lock(&s->lock);
    v3d_abort_jobs_locked(s);
    v3d_reset_regs_locked(s);
    qemu_mutex_unlock(&s->lock);
    s->sms_ree = s->sms_tee = V3D_SMS_POWER_OFF_STATE;
    qemu_set_irq(s->hub_irq, 0);
    qemu_set_irq(s->core_irq, 0);
}

static void bcm2712_v3d_init(Object *obj)
{
    BCM2712V3DState *s = BCM2712_V3D(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->hub_mr, obj, &v3d_hub_ops, s, "v3d-hub",
                          BCM2712_V3D_HUB_SIZE);
    memory_region_init_io(&s->core_mr, obj, &v3d_core_ops, s, "v3d-core0",
                          BCM2712_V3D_CORE_SIZE);
    memory_region_init_io(&s->sms_mr, obj, &v3d_sms_ops, s, "v3d-sms",
                          BCM2712_V3D_SMS_SIZE);
    sysbus_init_mmio(sbd, &s->hub_mr);
    sysbus_init_mmio(sbd, &s->core_mr);
    sysbus_init_mmio(sbd, &s->sms_mr);
    sysbus_init_irq(sbd, &s->hub_irq);
    sysbus_init_irq(sbd, &s->core_irq);
    qemu_mutex_init(&s->lock);
    qemu_mutex_init(&s->bins_lock);
    qemu_cond_init(&s->cond);
}

static void bcm2712_v3d_realize(DeviceState *dev, Error **errp)
{
    BCM2712V3DState *s = BCM2712_V3D(dev);
    const char *dbg = getenv("QEMU_V3D_DEBUG");

    if (dbg) {
        qemu_strtoui(dbg, NULL, 0, &s->debug);
    }
    if (s->dma_mr) {
        address_space_init(&s->dma_as_iommu, s->dma_mr, "bcm2712-v3d-dma");
        s->dma_as = &s->dma_as_iommu;
    } else {
        s->dma_as = &address_space_memory;
    }
    s->irq_bh = qemu_bh_new_guarded(v3d_irq_bh, s,
                                    &dev->mem_reentrancy_guard);
    for (int i = 0; i < BCM2712_V3D_UNITS; i++) {
        static const char *const names[BCM2712_V3D_UNITS] = {
            "v3d-bin", "v3d-render", "v3d-csd", "v3d-tfu",
        };
        s->unit[i].s = s;
        qemu_thread_create(&s->unit[i].thread, names[i], v3d_worker,
                           &s->unit[i], QEMU_THREAD_JOINABLE);
    }
    if (!s->render_threads) {
        /*
         * One per host CPU: the vCPUs mostly wait while the GPU renders,
         * and the threads only run while a job is being rendered.
         */
        long n = sysconf(_SC_NPROCESSORS_ONLN);
        s->render_threads = MIN(MAX(n, 1), 32);
    }
    s->tile_pool = v3d_pool_new(s->render_threads - 1);
    s->worker_tile = g_new0(struct V3DTile *,
                            v3d_pool_workers(s->tile_pool));
}

static void bcm2712_v3d_unrealize(DeviceState *dev)
{
    BCM2712V3DState *s = BCM2712_V3D(dev);

    qemu_mutex_lock(&s->lock);
    s->quit = true;
    qemu_cond_broadcast(&s->cond);
    qemu_mutex_unlock(&s->lock);
    for (int i = 0; i < BCM2712_V3D_UNITS; i++) {
        qemu_thread_join(&s->unit[i].thread);
    }
    for (int i = 0; i < v3d_pool_workers(s->tile_pool); i++) {
        g_free(s->worker_tile[i]);
    }
    g_free(s->worker_tile);
    s->worker_tile = NULL;
    v3d_pool_free(s->tile_pool);
    s->tile_pool = NULL;
    qemu_bh_delete(s->irq_bh);
}

static const Property bcm2712_v3d_props[] = {
    DEFINE_PROP_UINT32("rev", BCM2712V3DState, rev, 7),
    DEFINE_PROP_UINT32("compat-rev", BCM2712V3DState, compat_rev, 0),
    DEFINE_PROP_BOOL("exec", BCM2712V3DState, exec, true),
    DEFINE_PROP_UINT32("debug", BCM2712V3DState, debug, 0),
    DEFINE_PROP_UINT32("render-threads", BCM2712V3DState, render_threads, 0),
    DEFINE_PROP_LINK("dma-mr", BCM2712V3DState, dma_mr, TYPE_MEMORY_REGION,
                     MemoryRegion *),
};

static void bcm2712_v3d_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Broadcom V3D 7.1 GPU";
    dc->realize = bcm2712_v3d_realize;
    dc->unrealize = bcm2712_v3d_unrealize;
    device_class_set_legacy_reset(dc, bcm2712_v3d_reset);
    device_class_set_props(dc, bcm2712_v3d_props);
    /* in-flight jobs and the bin hand-over are not migratable */
    dc->user_creatable = false;
}

static const TypeInfo bcm2712_v3d_info = {
    .name = TYPE_BCM2712_V3D,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(BCM2712V3DState),
    .instance_init = bcm2712_v3d_init,
    .class_init = bcm2712_v3d_class_init,
};

static void bcm2712_v3d_register_types(void)
{
    type_register_static(&bcm2712_v3d_info);
}

type_init(bcm2712_v3d_register_types)
