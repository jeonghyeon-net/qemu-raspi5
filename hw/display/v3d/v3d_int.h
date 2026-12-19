/*
 * Broadcom V3D 7.1 GPU: internals shared by the device and its executors
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_DISPLAY_V3D_INT_H
#define HW_DISPLAY_V3D_INT_H

#include "hw/display/bcm2712_v3d.h"

/* Hub registers (byte offsets) */
#define V3D_HUB_AXICFG          0x0000
#define V3D_HUB_UIFCFG          0x0004
#define V3D_HUB_IDENT0          0x0008
#define V3D_HUB_IDENT1          0x000c
#define V3D_HUB_IDENT2          0x0010
#define V3D_HUB_IDENT3          0x0014
#define V3D_HUB_INT_STS         0x0050
#define V3D_HUB_INT_SET         0x0054
#define V3D_HUB_INT_CLR         0x0058
#define V3D_HUB_INT_MSK_STS     0x005c
#define V3D_HUB_INT_MSK_SET     0x0060
#define V3D_HUB_INT_MSK_CLR     0x0064
#define   V3D_HUB_INT_GMPV      (1u << 6)
#define   V3D_HUB_INT_MMU_WRV   (1u << 5)
#define   V3D_HUB_INT_MMU_PTI   (1u << 4)
#define   V3D_HUB_INT_MMU_CAP   (1u << 3)
#define   V3D_HUB_INT_TFUC      (1u << 1)
#define V3D_GMP_STATUS          0x0600
#define V3D_GMP_CFG             0x0604
#define V3D_GMP_VIO_ADDR        0x0608
#define V3D_TFU_CS              0x0700
#define   V3D_TFU_CS_TFURST     (1u << 31)
#define   V3D_TFU_CS_CVTCT_SHIFT 16
#define   V3D_TFU_CS_BUSY       (1u << 0)
#define V3D_TFU_SU              0x0704
#define V3D_TFU_ICFG            0x0708
#define   V3D_TFU_ICFG_IOC      (1u << 0)
#define V3D_TFU_IIA             0x070c
#define V3D_TFU_ICA             0x0710
#define V3D_TFU_IIS             0x0714
#define V3D_TFU_IUA             0x0718
#define V3D_TFU_IOC             0x071c
#define V3D_TFU_IOA             0x0720
#define V3D_TFU_IOS             0x0724
#define V3D_TFU_COEF0           0x0728
#define V3D_TFU_COEF1           0x072c
#define V3D_TFU_COEF2           0x0730
#define V3D_TFU_COEF3           0x0734
#define V3D_TFU_CCOL0           0x0738
#define V3D_MMUC_CONTROL        0x1000
#define   V3D_MMUC_CONTROL_CLEAR    (1u << 11)
#define   V3D_MMUC_CONTROL_FLUSHING (1u << 2)
#define   V3D_MMUC_CONTROL_FLUSH    (1u << 1)
#define   V3D_MMUC_CONTROL_ENABLE   (1u << 0)
#define V3D_MMU_CTL             0x1200
#define   V3D_MMU_CTL_STATUS_BITS ((1u << 27) | (1u << 20) | (1u << 12))
#define   V3D_MMU_CTL_CAP_EXCEEDED      (1u << 27)
#define   V3D_MMU_CTL_PT_INVALID        (1u << 20)
#define   V3D_MMU_CTL_PT_INVALID_ABORT  (1u << 19)
#define   V3D_MMU_CTL_PT_INVALID_INT    (1u << 18)
#define   V3D_MMU_CTL_WRITE_VIOLATION   (1u << 12)
#define   V3D_MMU_CTL_TLB_CLEARING      (1u << 7)
#define   V3D_MMU_CTL_TLB_CLEAR         (1u << 2)
#define   V3D_MMU_CTL_ENABLE            (1u << 0)
#define V3D_MMU_PT_PA_BASE      0x1204
#define V3D_MMU_HIT             0x1208
#define V3D_MMU_MISSES          0x120c
#define V3D_MMU_STALLS          0x1210
#define V3D_MMU_ADDR_CAP        0x1214
#define V3D_MMU_SHOOT_DOWN      0x1218
#define V3D_MMU_BYPASS_START    0x121c
#define V3D_MMU_BYPASS_END      0x1220
#define V3D_MMU_VIO_ID          0x122c
#define V3D_MMU_ILLEGAL_ADDR    0x1230
#define   V3D_MMU_ILLEGAL_ADDR_ENABLE (1u << 31)
#define V3D_MMU_VIO_ADDR        0x1234
#define V3D_MMU_DEBUG_INFO      0x1238

/* Per-core registers */
#define V3D_CTL_IDENT0          0x0000
#define V3D_CTL_IDENT1          0x0004
#define V3D_CTL_IDENT2          0x0008
#define V3D_CTL_MISCCFG         0x0018
#define V3D_CTL_L2CACTL         0x0020
#define V3D_CTL_SLCACTL         0x0024
#define V3D_CTL_L2TCACTL        0x0030
#define   V3D_L2TCACTL_TMUWCF   (1u << 8)
#define   V3D_L2TCACTL_L2TFLS   (1u << 0)
#define V3D_CTL_L2TFLSTA        0x0034
#define V3D_CTL_L2TFLEND        0x0038
#define V3D_CTL_INT_STS         0x0050
#define V3D_CTL_INT_SET         0x0054
#define V3D_CTL_INT_CLR         0x0058
#define V3D_CTL_INT_MSK_STS     0x005c
#define V3D_CTL_INT_MSK_SET     0x0060
#define V3D_CTL_INT_MSK_CLR     0x0064
#define   V3D_INT_CSDDONE       (1u << 6)
#define   V3D_INT_PCTR          (1u << 5)
#define   V3D_INT_OUTOMEM       (1u << 2)
#define   V3D_INT_FLDONE        (1u << 1)
#define   V3D_INT_FRDONE        (1u << 0)
#define V3D_CLE_CT0CS           0x0100
#define V3D_CLE_CT1CS           0x0104
#define   V3D_CLE_CTCS_CTRUN    (1u << 5)
#define V3D_CLE_CT0EA           0x0108
#define V3D_CLE_CT1EA           0x010c
#define V3D_CLE_CT0CA           0x0110
#define V3D_CLE_CT1CA           0x0114
#define V3D_CLE_CT0RA           0x0118
#define V3D_CLE_CT1RA           0x011c
#define V3D_CLE_PCS             0x0130
#define V3D_CLE_BFC             0x0134
#define V3D_CLE_RFC             0x0138
#define V3D_CLE_CT0QTS          0x015c
#define V3D_CLE_CT0QBA          0x0160
#define V3D_CLE_CT1QBA          0x0164
#define V3D_CLE_CT0QEA          0x0168
#define V3D_CLE_CT1QEA          0x016c
#define V3D_CLE_CT0QMA          0x0170
#define V3D_CLE_CT0QMS          0x0174
#define V3D_PTB_BPCA            0x0300
#define V3D_PTB_BPCS            0x0304
#define V3D_PTB_BPOA            0x0308
#define V3D_PTB_BPOS            0x030c
#define V3D_PCTR_0_EN           0x0650
#define V3D_PCTR_0_CLR          0x0654
#define V3D_PCTR_0_OVERFLOW     0x0658
#define V3D_PCTR_0_SRC_0_3      0x0660
#define V3D_PCTR_0_PCTR0        0x0680
#define V3D_PCTR_0_PCTR31       0x06fc
#define V3D_CSD_STATUS          0x0900
#define V3D_CSD_QUEUED_CFG0     0x0930
#define V3D_CSD_QUEUED_CFG7     0x094c
#define V3D_CSD_CURRENT_CFG0    0x0958
#define V3D_CSD_CURRENT_CFG4    0x0968
#define V3D_CSD_CURRENT_ID0     0x0978
#define V3D_CSD_CURRENT_ID1     0x097c
#define V3D_ERR_STAT            0x0f20

/* SMS */
#define V3D_SMS_REE_CS          0x0000
#define V3D_SMS_TEE_CS          0x0400
#define   V3D_SMS_POWER_OFF       (1u << 30)
#define   V3D_SMS_CLEAR_POWER_OFF (1u << 29)
#define   V3D_SMS_STATE_MASK      0xf
#define   V3D_SMS_IDLE            0x0
#define   V3D_SMS_POWER_OFF_STATE 0xd

enum V3DJobType {
    V3D_JOB_BIN,
    V3D_JOB_RENDER,
    V3D_JOB_CSD,
    V3D_JOB_TFU,
    V3D_JOB_NTYPES,
};

struct V3DJob {
    V3DJob *next;
    enum V3DJobType type;
    uint32_t generation;
    uint32_t pt_base;           /* MMU page table (pages) */
    bool mmu_enabled;
    uint32_t illegal_page;      /* scratch page for invalid PTEs (pages) */
    /*
     * bin:    QBA, QEA, QMA, QMS, QTS
     * render: QBA, QEA
     * csd:    CFG0..CFG7
     * tfu:    IIA ICA IIS IUA IOC IOA IOS COEF0..3 ICFG CCOL0..3
     */
    uint32_t r[16];
};

/*
 * GPU virtual memory as seen by a job: V3D MMU translation with a per-job
 * cache of host mappings of the guest pages.
 */
#define V3D_MEM_FAST 512
typedef struct V3DMem {
    BCM2712V3DState *s;
    uint32_t pt_base;
    bool mmu_enabled;
    uint32_t illegal_page;
    GHashTable *pages;          /* va page -> V3DMapping */
    struct {
        uint32_t tag;           /* va page + 1, 0 = empty */
        bool written;           /* writes can take the fast path too */
        uint8_t *host;
    } fast[V3D_MEM_FAST];
    uint8_t *zero;              /* page returned for faulting accesses */
    uint32_t faults;
    uint32_t last_fault_va;
    bool fault_write;
} V3DMem;

void v3d_mem_init(V3DMem *m, BCM2712V3DState *s, const V3DJob *job);
void v3d_mem_finish(V3DMem *m);
/* Host pointer to va; valid up to the end of its 4 KiB page */
uint8_t *v3d_mem_page(V3DMem *m, uint32_t va, bool write);
/* v3d_mem_page() for reading, inline for pages seen before */
static inline const uint8_t *v3d_mem_ro(V3DMem *m, uint32_t va)
{
    unsigned idx = (va >> 12) % V3D_MEM_FAST;

    if (likely(m->fast[idx].tag == (va >> 12) + 1)) {
        return m->fast[idx].host + (va & 0xfff);
    }
    return v3d_mem_page(m, va, false);
}
void v3d_mem_read(V3DMem *m, uint32_t va, void *buf, uint32_t len);
void v3d_mem_write(V3DMem *m, uint32_t va, const void *buf, uint32_t len);

static inline uint32_t v3d_ld32(V3DMem *m, uint32_t va)
{
    uint8_t *p = v3d_mem_page(m, va & ~3u, false);
    return ldl_le_p(p);
}

static inline void v3d_st32(V3DMem *m, uint32_t va, uint32_t v)
{
    uint8_t *p = v3d_mem_page(m, va & ~3u, true);
    stl_le_p(p, v);
}

/* Progress reporting for the kernel's hang detection (thread-safe) */
void v3d_report_ct_progress(BCM2712V3DState *s, int ct, uint32_t ca);
/* Tile rendering thread pool (v3d_pool.c), used by one caller at a time */
typedef void (*V3DPoolFn)(void *opaque, int worker, int item);
V3DPool *v3d_pool_new(int nthreads);
void v3d_pool_free(V3DPool *p);
int v3d_pool_workers(V3DPool *p);
void v3d_pool_run(V3DPool *p, int nitems, V3DPoolFn fn, void *opaque);

void v3d_report_ct_tick(BCM2712V3DState *s, int ct);
void v3d_report_csd_progress(BCM2712V3DState *s, uint32_t batches_left);
bool v3d_job_aborted(BCM2712V3DState *s, const V3DJob *job);

/* Executors (one worker thread per unit) */
void v3d_exec_bin(BCM2712V3DState *s, V3DJob *job);
void v3d_exec_render(BCM2712V3DState *s, V3DJob *job);
void v3d_exec_csd(BCM2712V3DState *s, V3DJob *job);
void v3d_exec_tfu(BCM2712V3DState *s, V3DJob *job);

/* Decode texel (x, y) of a compressed texture block (v3d_texcomp.c) */
void v3d_texcomp_texel(uint32_t type, bool srgb, const uint8_t *blk,
                       unsigned cpp, unsigned bw, unsigned bh,
                       unsigned x, unsigned y, float out[4]);

#define V3D_DBG_JOBS   (1u << 0)
#define V3D_DBG_CL     (1u << 1)
#define V3D_DBG_QPU    (1u << 2)
#define V3D_DBG_TMU    (1u << 3)
#define V3D_DBG_TLB    (1u << 4)
#define V3D_DBG_NOEXEC (1u << 5)
#define V3D_DBG_DUMP   (1u << 6)

#define v3d_dbg(s, flag, ...) do { \
        if ((s)->debug & (flag)) { \
            fprintf(stderr, "v3d: " __VA_ARGS__); \
        } \
    } while (0)

#endif
