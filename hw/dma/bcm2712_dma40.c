/*
 * BCM2712 40-bit DMA channels ("DMA4", channels 6-11)
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The "brcm,bcm2712-dma" node at 0x10_0001_0600 ("dma40"): six channels
 * of the BCM2711-style 40-bit DMA engine, as drivers/dma/bcm2835-dma.c
 * runs them (BCM2711_DMA40_* registers, struct bcm2711_dma40_scb control
 * blocks at CB << 5).  Each control block moves LEN bytes (or a 2D
 * XLENGTH x YLENGTH block with strides) between 40-bit physical
 * addresses; with S_DREQ or D_DREQ set the copy advances 32 bits at a
 * time while the PER_MAP DREQ input is high (the HDMI MAI FIFOs on 12 and
 * 13).  At the end of a block, INTEN raises CS.INT (the channel's
 * interrupt) and the channel moves on to NEXT_CB, stopping at 0.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "hw/dma/bcm2712_dma40.h"
#include "hw/core/irq.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "system/dma.h"

#define DMA40_CS            0x00
#define  CS_ACTIVE          BIT(0)
#define  CS_END             BIT(1)
#define  CS_INT             BIT(2)
#define  CS_DREQ            BIT(3)
#define  CS_ABORT           BIT(30)
#define  CS_HALT            BIT(31)
#define DMA40_CB            0x04
#define DMA40_DEBUG         0x0c
#define  DEBUG_RESET        BIT(23)
#define  DEBUG_VERSION      (1u << 28)
#define DMA40_TI            0x10
#define  TI_INTEN           BIT(0)
#define  TI_TDMODE          BIT(1)
#define  TI_PER_MAP(v)      extract32(v, 9, 5)
#define  TI_S_DREQ          BIT(14)
#define  TI_D_DREQ          BIT(15)
#define DMA40_SRC           0x14
#define DMA40_SRCI          0x18
#define DMA40_DEST          0x1c
#define DMA40_DESTI         0x20
#define  XI_ADDR_HI(v)      extract32(v, 0, 8)
#define  XI_INC             BIT(12)
#define  XI_IGNORE          BIT(15)
#define  XI_STRIDE(v)       ((int16_t)extract32(v, 16, 16))
#define DMA40_LEN           0x24
#define DMA40_NEXT_CB       0x28
#define DMA40_DEBUG2        0x2c

#define DMA40_CBS_PER_RUN   64
#define DMA40_BUF           4096

static uint64_t dma40_addr(uint32_t lo, uint32_t hi)
{
    return (uint64_t)XI_ADDR_HI(hi) << 32 | lo;
}

static void dma40_set_addr(uint32_t *lo, uint32_t *hi, uint64_t a)
{
    *lo = a;
    *hi = deposit32(*hi, 0, 8, a >> 32);
}

static void dma40_update_irq(BCM2712DMA40State *s, int n)
{
    qemu_set_irq(s->irq[n], !!(s->chan[n].cs & CS_INT));
}

static void dma40_reset_chan(BCM2712DMA40Chan *c)
{
    memset(c, 0, sizeof(*c));
}

/* Copy @len bytes of the current block; false when paused on DREQ */
static bool dma40_copy(BCM2712DMA40State *s, BCM2712DMA40Chan *c)
{
    bool paced = (c->ti & (TI_S_DREQ | TI_D_DREQ)) && TI_PER_MAP(c->ti);
    uint32_t dreq = BIT(TI_PER_MAP(c->ti));
    uint8_t buf[DMA40_BUF];

    if (c->ti & TI_TDMODE) {
        /* 2D: YLENGTH + 1 rows of XLENGTH bytes, strides after each */
        uint32_t xlen = extract32(c->len, 0, 16);
        uint32_t ylen = extract32(c->len, 16, 14);

        for (;;) {
            uint64_t sa = dma40_addr(c->src, c->srci);
            uint64_t da = dma40_addr(c->dest, c->desti);

            for (uint32_t done = 0; done < xlen;) {
                uint32_t n = MIN(xlen - done, DMA40_BUF);

                if (c->srci & XI_IGNORE) {
                    memset(buf, 0, n);
                } else {
                    dma_memory_read(&address_space_memory, sa + done, buf, n,
                                    MEMTXATTRS_UNSPECIFIED);
                }
                if (!(c->desti & XI_IGNORE)) {
                    dma_memory_write(&address_space_memory, da + done, buf, n,
                                     MEMTXATTRS_UNSPECIFIED);
                }
                done += n;
            }
            sa += ((c->srci & XI_INC) ? xlen : 0) + XI_STRIDE(c->srci);
            da += ((c->desti & XI_INC) ? xlen : 0) + XI_STRIDE(c->desti);
            dma40_set_addr(&c->src, &c->srci, sa);
            dma40_set_addr(&c->dest, &c->desti, da);
            if (!ylen) {
                break;
            }
            ylen--;
            c->len = deposit32(c->len, 16, 14, ylen);
        }
        c->len = 0;
        return true;
    }

    while (c->len) {
        uint64_t sa = dma40_addr(c->src, c->srci);
        uint64_t da = dma40_addr(c->dest, c->desti);
        uint32_t n;

        if (paced) {
            if (!(s->dreq & dreq)) {
                return false;
            }
            n = MIN(c->len, 4);
        } else {
            n = MIN(c->len, DMA40_BUF);
        }
        if (c->srci & XI_IGNORE) {
            memset(buf, 0, n);
        } else {
            dma_memory_read(&address_space_memory, sa, buf, n,
                            MEMTXATTRS_UNSPECIFIED);
        }
        if (!(c->desti & XI_IGNORE)) {
            dma_memory_write(&address_space_memory, da, buf, n,
                             MEMTXATTRS_UNSPECIFIED);
        }
        if (c->srci & XI_INC) {
            dma40_set_addr(&c->src, &c->srci, sa + n);
        }
        if (c->desti & XI_INC) {
            dma40_set_addr(&c->dest, &c->desti, da + n);
        }
        c->len -= n;
    }
    return true;
}

static void dma40_load_cb(BCM2712DMA40Chan *c)
{
    uint32_t scb[8];

    dma_memory_read(&address_space_memory, (uint64_t)c->cb << 5, scb,
                    sizeof(scb), MEMTXATTRS_UNSPECIFIED);
    c->ti = le32_to_cpu(scb[0]);
    c->src = le32_to_cpu(scb[1]);
    c->srci = le32_to_cpu(scb[2]);
    c->dest = le32_to_cpu(scb[3]);
    c->desti = le32_to_cpu(scb[4]);
    c->len = le32_to_cpu(scb[5]);
    c->next_cb = le32_to_cpu(scb[6]);
    c->loaded = true;
}

/* Run channel @n until it stops, waits for DREQ or used its share */
static void dma40_run_chan(BCM2712DMA40State *s, int n)
{
    BCM2712DMA40Chan *c = &s->chan[n];

    for (int cbs = 0; cbs < DMA40_CBS_PER_RUN; cbs++) {
        if (!(c->cs & CS_ACTIVE) || (c->cs & CS_HALT)) {
            return;
        }
        if (!c->loaded) {
            if (!c->cb) {
                c->cs &= ~CS_ACTIVE;
                return;
            }
            dma40_load_cb(c);
        }
        if (!dma40_copy(s, c)) {
            return;
        }
        c->cs |= CS_END;
        if (c->ti & TI_INTEN) {
            c->cs |= CS_INT;
            dma40_update_irq(s, n);
        }
        c->cb = c->next_cb;
        c->loaded = false;
        if (!c->cb) {
            c->cs &= ~CS_ACTIVE;
            return;
        }
    }
    qemu_bh_schedule(s->bh);
}

static void dma40_run(BCM2712DMA40State *s)
{
    if (s->running) {
        return;     /* re-entered from a DREQ change: the loop sees it */
    }
    s->running = true;
    for (int n = 0; n < BCM2712_DMA40_NCHANS; n++) {
        dma40_run_chan(s, n);
    }
    s->running = false;
}

static void dma40_bh(void *opaque)
{
    dma40_run(opaque);
}

static void dma40_set_dreq(void *opaque, int line, int level)
{
    BCM2712DMA40State *s = opaque;
    uint32_t old = s->dreq;

    s->dreq = deposit32(s->dreq, line, 1, !!level);
    if (level && !(old & BIT(line))) {
        dma40_run(s);
    }
}

static uint64_t dma40_read(void *opaque, hwaddr addr, unsigned size)
{
    BCM2712DMA40State *s = opaque;
    BCM2712DMA40Chan *c = &s->chan[addr / BCM2712_DMA40_CHAN_SIZE];

    switch (addr % BCM2712_DMA40_CHAN_SIZE) {
    case DMA40_CS:
        return c->cs | ((s->dreq & BIT(TI_PER_MAP(c->ti))) ? CS_DREQ : 0);
    case DMA40_CB:
        return c->cb;
    case DMA40_DEBUG:
        return c->debug | DEBUG_VERSION;
    case DMA40_TI:
        return c->ti;
    case DMA40_SRC:
        return c->src;
    case DMA40_SRCI:
        return c->srci;
    case DMA40_DEST:
        return c->dest;
    case DMA40_DESTI:
        return c->desti;
    case DMA40_LEN:
        return c->len;
    case DMA40_NEXT_CB:
        return c->next_cb;
    case DMA40_DEBUG2:
        return 0;
    }
    qemu_log_mask(LOG_GUEST_ERROR, "%s: bad offset 0x%" HWADDR_PRIx "\n",
                  __func__, addr);
    return 0;
}

static void dma40_write(void *opaque, hwaddr addr, uint64_t value,
                        unsigned size)
{
    BCM2712DMA40State *s = opaque;
    int n = addr / BCM2712_DMA40_CHAN_SIZE;
    BCM2712DMA40Chan *c = &s->chan[n];

    switch (addr % BCM2712_DMA40_CHAN_SIZE) {
    case DMA40_CS:
        c->cs &= ~(value & (CS_END | CS_INT));
        c->cs = (c->cs & (CS_END | CS_INT)) |
                (value & ~(CS_END | CS_INT | CS_DREQ | CS_ABORT));
        if (value & CS_ABORT) {
            /* Abandon the current block */
            if (c->loaded) {
                c->cb = c->next_cb;
                c->loaded = false;
            }
        }
        dma40_update_irq(s, n);
        if (c->cs & CS_ACTIVE) {
            dma40_run(s);
        }
        return;
    case DMA40_CB:
        c->cb = value;
        c->loaded = false;
        return;
    case DMA40_DEBUG:
        if (value & DEBUG_RESET) {
            dma40_reset_chan(c);
            dma40_update_irq(s, n);
            return;
        }
        c->debug = value & 0x7;
        return;
    case DMA40_TI:
    case DMA40_SRC:
    case DMA40_SRCI:
    case DMA40_DEST:
    case DMA40_DESTI:
    case DMA40_LEN:
    case DMA40_NEXT_CB:
    case DMA40_DEBUG2:
        /* loaded from the control block */
        return;
    }
    qemu_log_mask(LOG_GUEST_ERROR, "%s: bad offset 0x%" HWADDR_PRIx "\n",
                  __func__, addr);
}

static const MemoryRegionOps dma40_ops = {
    .read = dma40_read,
    .write = dma40_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void bcm2712_dma40_reset(DeviceState *dev)
{
    BCM2712DMA40State *s = BCM2712_DMA40(dev);

    for (int n = 0; n < BCM2712_DMA40_NCHANS; n++) {
        dma40_reset_chan(&s->chan[n]);
        dma40_update_irq(s, n);
    }
}

static void bcm2712_dma40_init(Object *obj)
{
    BCM2712DMA40State *s = BCM2712_DMA40(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &dma40_ops, s, TYPE_BCM2712_DMA40,
                          BCM2712_DMA40_NCHANS * BCM2712_DMA40_CHAN_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    for (int n = 0; n < BCM2712_DMA40_NCHANS; n++) {
        sysbus_init_irq(sbd, &s->irq[n]);
    }
    qdev_init_gpio_in_named(DEVICE(obj), dma40_set_dreq, "dreq",
                            BCM2712_DMA40_NDREQ);
    s->bh = qemu_bh_new_guarded(dma40_bh, s,
                                &DEVICE(obj)->mem_reentrancy_guard);
}

static const VMStateDescription vmstate_bcm2712_dma40_chan = {
    .name = "bcm2712-dma40-chan",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(cs, BCM2712DMA40Chan),
        VMSTATE_UINT32(cb, BCM2712DMA40Chan),
        VMSTATE_UINT32(debug, BCM2712DMA40Chan),
        VMSTATE_UINT32(ti, BCM2712DMA40Chan),
        VMSTATE_UINT32(src, BCM2712DMA40Chan),
        VMSTATE_UINT32(srci, BCM2712DMA40Chan),
        VMSTATE_UINT32(dest, BCM2712DMA40Chan),
        VMSTATE_UINT32(desti, BCM2712DMA40Chan),
        VMSTATE_UINT32(len, BCM2712DMA40Chan),
        VMSTATE_UINT32(next_cb, BCM2712DMA40Chan),
        VMSTATE_BOOL(loaded, BCM2712DMA40Chan),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_bcm2712_dma40 = {
    .name = TYPE_BCM2712_DMA40,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT_ARRAY(chan, BCM2712DMA40State, BCM2712_DMA40_NCHANS,
                             1, vmstate_bcm2712_dma40_chan,
                             BCM2712DMA40Chan),
        VMSTATE_UINT32(dreq, BCM2712DMA40State),
        VMSTATE_END_OF_LIST()
    }
};

static void bcm2712_dma40_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    device_class_set_legacy_reset(dc, bcm2712_dma40_reset);
    dc->vmsd = &vmstate_bcm2712_dma40;
    dc->desc = "BCM2712 40-bit DMA channels";
}

static const TypeInfo bcm2712_dma40_info = {
    .name = TYPE_BCM2712_DMA40,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(BCM2712DMA40State),
    .instance_init = bcm2712_dma40_init,
    .class_init = bcm2712_dma40_class_init,
};

static void bcm2712_dma40_register_types(void)
{
    type_register_static(&bcm2712_dma40_info);
}

type_init(bcm2712_dma40_register_types)
