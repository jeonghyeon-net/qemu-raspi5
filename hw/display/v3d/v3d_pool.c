/*
 * Broadcom V3D 7.1: host thread pool for rendering tiles in parallel
 *
 * The hardware renders tiles independently of each other; the emulation
 * spreads the tiles of a render job over host threads. The thread that
 * runs a batch takes part in it as worker 0.
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/atomic.h"
#include "qemu/rcu.h"
#include "qemu/thread.h"
#include "v3d_int.h"

struct V3DPool {
    QemuMutex lock;
    QemuCond work_cond;
    QemuCond done_cond;
    QemuThread *threads;
    int nthreads;               /* helper threads (without the caller) */
    bool quit;

    /* the current batch, set under lock */
    uint64_t gen;
    int done;                   /* helpers finished with batch gen */
    V3DPoolFn fn;
    void *opaque;
    int nitems;
    int next;                   /* next item, atomic */
};

typedef struct V3DPoolHelper {
    V3DPool *p;
    int id;
} V3DPoolHelper;

/* Worker number while the thread runs work items, else -1 */
static __thread int pool_worker = -1;

static void pool_work(V3DPool *p, int worker)
{
    pool_worker = worker;
    for (;;) {
        int item = qatomic_fetch_inc(&p->next);
        if (item >= p->nitems) {
            break;
        }
        p->fn(p->opaque, worker, item);
    }
    pool_worker = -1;
}

static void *pool_thread(void *opaque)
{
    V3DPoolHelper *h = opaque;
    V3DPool *p = h->p;
    uint64_t seen = 0;

    rcu_register_thread();
    qemu_mutex_lock(&p->lock);
    for (;;) {
        while (p->gen == seen && !p->quit) {
            qemu_cond_wait(&p->work_cond, &p->lock);
        }
        if (p->quit) {
            break;
        }
        seen = p->gen;
        qemu_mutex_unlock(&p->lock);
        pool_work(p, h->id);
        qemu_mutex_lock(&p->lock);
        if (++p->done == p->nthreads) {
            qemu_cond_signal(&p->done_cond);
        }
    }
    qemu_mutex_unlock(&p->lock);
    rcu_unregister_thread();
    g_free(h);
    return NULL;
}

V3DPool *v3d_pool_new(int nthreads)
{
    V3DPool *p = g_new0(V3DPool, 1);

    qemu_mutex_init(&p->lock);
    qemu_cond_init(&p->work_cond);
    qemu_cond_init(&p->done_cond);
    p->nthreads = MAX(nthreads, 0);
    p->threads = g_new0(QemuThread, MAX(p->nthreads, 1));
    for (int i = 0; i < p->nthreads; i++) {
        V3DPoolHelper *h = g_new(V3DPoolHelper, 1);
        h->p = p;
        h->id = i + 1;
        qemu_thread_create(&p->threads[i], "v3d-tile", pool_thread, h,
                           QEMU_THREAD_JOINABLE);
    }
    return p;
}

void v3d_pool_free(V3DPool *p)
{
    if (!p) {
        return;
    }
    qemu_mutex_lock(&p->lock);
    p->quit = true;
    qemu_cond_broadcast(&p->work_cond);
    qemu_mutex_unlock(&p->lock);
    for (int i = 0; i < p->nthreads; i++) {
        qemu_thread_join(&p->threads[i]);
    }
    qemu_cond_destroy(&p->work_cond);
    qemu_cond_destroy(&p->done_cond);
    qemu_mutex_destroy(&p->lock);
    g_free(p->threads);
    g_free(p);
}

int v3d_pool_workers(V3DPool *p)
{
    return p ? p->nthreads + 1 : 1;
}

/* Run fn(opaque, worker, item) for items 0..nitems-1; returns when done */
void v3d_pool_run(V3DPool *p, int nitems, V3DPoolFn fn, void *opaque)
{
    if (!p || !p->nthreads || nitems <= 1 || pool_worker >= 0) {
        /* inline; a nested batch runs on the worker that started it */
        int w = MAX(pool_worker, 0);
        for (int i = 0; i < nitems; i++) {
            fn(opaque, w, i);
        }
        return;
    }
    qemu_mutex_lock(&p->lock);
    p->fn = fn;
    p->opaque = opaque;
    p->nitems = nitems;
    qatomic_set(&p->next, 0);
    p->done = 0;
    p->gen++;
    qemu_cond_broadcast(&p->work_cond);
    qemu_mutex_unlock(&p->lock);

    pool_work(p, 0);

    qemu_mutex_lock(&p->lock);
    while (p->done < p->nthreads) {
        qemu_cond_wait(&p->done_cond, &p->lock);
    }
    qemu_mutex_unlock(&p->lock);
}
