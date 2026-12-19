/*
 * Broadcom V3D 7.1 GPU: compute shader dispatch (CSD)
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The dispatch is split the way the hardware does it (see Mesa
 * v3dx_draw.c v3d_launch_grid): workgroups are packed into supergroups of
 * CFG3.WGS_PER_SG workgroups, and each supergroup into batches of 16
 * invocations.  A batch is one QPU thread.  The batches of a supergroup
 * run co-operatively so that TSY barriers (SYNCB) work.
 *
 * Thread payload (V3D 7.x, Mesa nir_to_vir.c):
 *   rf3 = wg_id.x | wg_id.y << 16
 *   rf2 = wg_id.z | wg_in_sg << 16 | local_index << (32 - lii_bits)
 * with lii_bits = log2(next_pow2(max(wg_size, 64))).
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/host-utils.h"
#include "v3d_qpu.h"

#define CSD_BUDGET      (1ull << 28)    /* instructions per batch */

void v3d_exec_csd(BCM2712V3DState *s, V3DJob *job)
{
    uint32_t cnt[3], off[3];
    uint32_t cfg3 = job->r[3];
    uint32_t wg_size = cfg3 & 0xff ? cfg3 & 0xff : 256;
    uint32_t wgs_per_sg = (cfg3 >> 8) & 0xf ? (cfg3 >> 8) & 0xf : 16;
    uint32_t shader = job->r[5] & ~7u;
    bool single_seg = job->r[5] & 2;
    uint32_t unif = job->r[6];
    uint64_t num_wgs;
    uint32_t lii_bits;
    uint32_t batches_total, batches_done = 0;
    V3DMem mem;
    V3DQPU *th;
    unsigned max_batches;

    for (int i = 0; i < 3; i++) {
        cnt[i] = job->r[i] >> 16;
        off[i] = job->r[i] & 0xffff;
    }
    num_wgs = (uint64_t)cnt[0] * cnt[1] * cnt[2];
    if (!num_wgs) {
        return;
    }
    lii_bits = 64 - clz64(pow2ceil(MAX(wg_size, 64)) - 1);
    batches_total = job->r[4];

    v3d_dbg(s, V3D_DBG_JOBS,
            "csd %ux%ux%u wg_size %u wgs/sg %u shader %08x unif %08x "
            "batches %u\n", cnt[0], cnt[1], cnt[2], wg_size, wgs_per_sg,
            shader, unif, batches_total);

    max_batches = DIV_ROUND_UP(wgs_per_sg * wg_size, V3D_LANES);
    th = g_new0(V3DQPU, max_batches);
    v3d_mem_init(&mem, s, job);

    for (uint64_t w0 = 0; w0 < num_wgs; w0 += wgs_per_sg) {
        uint32_t nwg = MIN(wgs_per_sg, num_wgs - w0);
        uint32_t elems = nwg * wg_size;
        uint32_t nb = DIV_ROUND_UP(elems, V3D_LANES);
        bool live;

        if (v3d_job_aborted(s, job)) {
            break;
        }
        for (uint32_t b = 0; b < nb; b++) {
            V3DQPU *q = &th[b];

            v3d_qpu_init(q, s, &mem, V3D_STAGE_CS, shader, unif, single_seg);
            q->tidx = b;
            q->valid = 0;
            for (int l = 0; l < V3D_LANES; l++) {
                uint32_t e = b * V3D_LANES + l;
                uint32_t wg, li;
                uint64_t w;
                uint32_t x, y, z;

                if (e >= elems) {
                    /* keep inactive lanes harmless */
                    e = elems - 1;
                } else {
                    q->valid |= 1u << l;
                    q->msf[l] = 1;
                }
                wg = e / wg_size;
                li = e % wg_size;
                w = w0 + wg;
                x = w % cnt[0] + off[0];
                y = (w / cnt[0]) % cnt[1] + off[1];
                z = w / ((uint64_t)cnt[0] * cnt[1]) + off[2];
                q->rf[3][l] = (x & 0xffff) | (y << 16);
                q->rf[2][l] = (z & 0xffff) | (wg << 16) |
                              (lii_bits ? li << (32 - lii_bits) : 0);
            }
        }

        /* run until every batch has ended, releasing barriers */
        do {
            live = false;
            for (uint32_t b = 0; b < nb; b++) {
                if (!th[b].ended) {
                    v3d_qpu_run(&th[b], CSD_BUDGET);
                    if (th[b].fault) {
                        qemu_log_mask(LOG_GUEST_ERROR,
                                      "v3d: compute batch faulted at %08x\n",
                                      th[b].pc);
                    }
                }
                if (!th[b].ended) {
                    live = true;
                }
            }
            if (live && v3d_job_aborted(s, job)) {
                break;
            }
        } while (live);

        batches_done += nb;
        v3d_report_csd_progress(s, batches_total > batches_done ?
                                   batches_total - batches_done : 0);
    }

    v3d_mem_finish(&mem);
    g_free(th);
}
