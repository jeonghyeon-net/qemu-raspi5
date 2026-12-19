/*
 * Raspberry Pi RP1 display outputs
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Models, as the Linux drivers in drivers/gpu/drm/rp1 program them:
 *
 *  - rp1-dsi (x2, "raspberrypi,rp1dsi"): the "DPI DMA" scan-out engine
 *    that feeds the DSI host and a Synopsys DesignWare MIPI DSI host
 *    controller (command FIFOs, D-PHY test interface and status).  DSI
 *    command packets (DCS/generic) go to the panel or bridge on the
 *    "panel" link (a TYPE_MIPI_DSI_PERIPHERAL), which also says whether
 *    and how the video stream shows (power, backlight, mirroring, lane
 *    count); without one, writes are accepted and reads answered with
 *    zeros.  The MIPI block's MIPICFG registers, which
 *    turn the DSI DMA interrupt into RP1's MIPIn interrupt, are shared
 *    with the CSI-2 receiver and modelled by rp1-cfe: the device's
 *    interrupt output is the DSI DMA's level, for MIPICFG INTR bit 1.
 *  - rp1-dpi ("raspberrypi,rp1dpi"): the same DPI DMA engine, and the
 *    VIDEO_OUT_CFG block (shared with the VEC) that produces RP1's
 *    VIDEO_OUT interrupt.
 *  - rp1-vec ("raspberrypi,rp1vec"): the composite video encoder's DMA
 *    front end.  The analogue back end (registers 0x80..0xfc) is a plain
 *    register file; only its line count is used, to pick 50 or 60 fields
 *    per second.
 *
 * Each output is a QEMU graphic console showing the visible area of the
 * frame buffer it scans out, converted with the engine's own input pixel
 * format registers (IMASK/SHIFT/RGBSZ).  The engines raise their
 * "DMA ready" (vblank) and frame-start interrupts once per frame from a
 * virtual-clock timer, latch the next buffer address at that point
 * (page flips happen at vblank), and report "FIFO empty"/"done" when a
 * stop (ARM and AUTO_REPEAT cleared) takes effect at the end of a frame.
 * Interlaced DPI/VEC modes (the drivers flip fields from the line-match
 * interrupt) are shown as whole frames, the two fields woven together.
 * The image is fetched from guest memory only when the UI or a
 * screendump asks for it, through RP1's bus-master address space (so
 * through the PCIe inbound windows and the BCM2712's iommu5).
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/display/rp1_display.h"
#include "hw/display/mipi_dsi.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "system/dma.h"
#include "ui/pixel_ops.h"
#include "trace.h"

/* ---------------------------------------------------------------------- */
/* Scan-out engine (DPI DMA and VEC front end) */

/* Registers common to both layouts */
#define SO_CONTROL              0x00
#define SO_CONTROL_ARM          BIT(0)
#define SO_CONTROL_AUTO_REPEAT  BIT(1)
#define SO_IRQ_EN               0x04
#define SO_IRQ_FLAGS            0x08
#define SO_DMA_ADDR_L           0x10
#define SO_DMA_STRIDE           0x14
#define SO_AREA                 0x18    /* VISIBLE_AREA / DMA_AREA */
#define SO_SHIFT                0x28
#define SO_IMASK                0x2c
#define SO_RGBSZ                0x34
#define SO_STATUS               0x3c
#define SO_DMA_ADDR_H           0x40
#define VEC_DAC_BC              0xbc

/* IRQ flag bits: the same for both but for MATCH */
#define SO_IRQ_READY            BIT(0)  /* DMA_READY / DMA: vblank */
#define SO_IRQ_FRAME            BIT(2)  /* FRAME_START / FRAME */
#define SO_IRQ_STOPPED          BIT(3)  /* AFIFO_EMPTY / DONE */
#define DPI_IRQ_MATCH           BIT(6)
#define DPI_IRQ_ALL             0x7f
#define VEC_IRQ_MATCH           BIT(5)
#define VEC_IRQ_ALL             0x3f

#define DPI_STATUS_BUSY         0x1     /* within the driver's 0xf8f */
#define VEC_STATUS_VERSION      0x0d000000

#define RP1_SCANOUT_MAX_W       4096

static uint32_t so_irq_match(RP1Scanout *s)
{
    return s->kind == RP1_SCANOUT_VEC ? VEC_IRQ_MATCH : DPI_IRQ_MATCH;
}

static bool rp1_scanout_irq_level(RP1Scanout *s)
{
    uint32_t all = s->kind == RP1_SCANOUT_VEC ? VEC_IRQ_ALL : DPI_IRQ_ALL;

    return s->regs[SO_IRQ_FLAGS / 4] & s->regs[SO_IRQ_EN / 4] & all;
}

static void rp1_scanout_update_irq(RP1Scanout *s)
{
    qemu_set_irq(s->irq, rp1_scanout_irq_level(s));
    if (s->irq_changed) {
        s->irq_changed(s->opaque);
    }
}

static bool rp1_scanout_interlaced(RP1Scanout *s)
{
    /* The drivers flip fields from the line-match interrupt */
    return s->regs[SO_IRQ_EN / 4] & so_irq_match(s);
}

static int64_t rp1_scanout_period_ns(RP1Scanout *s)
{
    if (s->kind == RP1_SCANOUT_VEC) {
        /* 625 or 624 half lines per field: 50 Hz; 525/524: 60 Hz */
        uint32_t half_lines = s->regs[VEC_DAC_BC / 4] & 0x7ff;

        return half_lines >= 600 ? NANOSECONDS_PER_SECOND / 50 :
                                   NANOSECONDS_PER_SECOND * 1001 / 60000;
    }
    return NANOSECONDS_PER_SECOND / 60;
}

static void rp1_scanout_geometry(RP1Scanout *s, unsigned *w, unsigned *h)
{
    uint32_t area = s->regs[SO_AREA / 4];

    if (s->kind == RP1_SCANOUT_VEC) {
        *w = extract32(area, 16, 10) + 1;
        *h = extract32(area, 0, 10) + 1;
    } else {
        *w = extract32(area, 16, 12) + 1;
        *h = extract32(area, 0, 12) + 1;
    }
}

static void rp1_scanout_start_frame(RP1Scanout *s)
{
    uint32_t ctrl = s->regs[SO_CONTROL / 4];
    uint32_t flags = SO_IRQ_READY | SO_IRQ_FRAME;

    if (s->pending) {
        uint32_t half = s->regs[SO_DMA_STRIDE / 4] / 2;

        s->prev_addr = s->cur_addr;
        s->cur_addr = s->pending_addr;
        s->cur_stride = s->regs[SO_DMA_STRIDE / 4];
        s->pending = false;
        /* Which field of the frame buffer this is, when interlaced */
        if (s->prev_addr && s->cur_addr == s->prev_addr + half) {
            s->field_odd = true;
        } else if (s->prev_addr && s->cur_addr + half == s->prev_addr) {
            s->field_odd = false;
        } else {
            s->field_odd = !s->field_odd;
        }
    } else if (!(ctrl & SO_CONTROL_AUTO_REPEAT)) {
        /* Nothing more to show: the stop the driver asked for is done */
        s->running = false;
        timer_del(s->frame_timer);
        s->regs[SO_IRQ_FLAGS / 4] |= SO_IRQ_STOPPED;
        rp1_scanout_update_irq(s);
        trace_rp1_scanout_stop(s->name);
        return;
    }
    if (rp1_scanout_interlaced(s)) {
        flags |= so_irq_match(s);
    }
    s->regs[SO_IRQ_FLAGS / 4] |= flags;
    rp1_scanout_update_irq(s);
    timer_mod(s->frame_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                              rp1_scanout_period_ns(s));
}

static void rp1_scanout_frame_tick(void *opaque)
{
    RP1Scanout *s = opaque;

    if (s->running) {
        rp1_scanout_start_frame(s);
    }
}

static uint64_t rp1_scanout_read(void *opaque, hwaddr addr, unsigned size)
{
    RP1Scanout *s = opaque;

    switch (addr) {
    case SO_STATUS:
        if (s->kind == RP1_SCANOUT_VEC) {
            return VEC_STATUS_VERSION | (s->running ? 1 : 0);
        }
        return s->running ? DPI_STATUS_BUSY : 0;
    case 0x38:  /* PANICS (DPI) */
        if (s->kind == RP1_SCANOUT_DPI) {
            return 0;
        }
        break;
    }
    return s->regs[addr / 4];
}

static void rp1_scanout_write(void *opaque, hwaddr addr, uint64_t value,
                              unsigned size)
{
    RP1Scanout *s = opaque;

    trace_rp1_scanout_write(s->name, addr, value);
    switch (addr) {
    case SO_IRQ_FLAGS:
        s->regs[SO_IRQ_FLAGS / 4] &= ~value;
        rp1_scanout_update_irq(s);
        return;
    case SO_IRQ_EN:
        s->regs[SO_IRQ_EN / 4] = value;
        rp1_scanout_update_irq(s);
        return;
    case SO_STATUS:
        return;
    case SO_DMA_ADDR_L:
        /* Writing the low half commits the address (H first, then L) */
        s->regs[SO_DMA_ADDR_L / 4] = value;
        s->pending_addr = deposit64(value, 32, 32,
                                    s->regs[SO_DMA_ADDR_H / 4]);
        s->pending = true;
        if (!s->running && (s->regs[SO_CONTROL / 4] & SO_CONTROL_ARM)) {
            s->running = true;
            s->blanked = false;
            trace_rp1_scanout_start(s->name, s->pending_addr);
            rp1_scanout_start_frame(s);
        }
        return;
    }
    s->regs[addr / 4] = value;
}

static const MemoryRegionOps rp1_scanout_ops = {
    .read = rp1_scanout_read,
    .write = rp1_scanout_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/* The input pixel format, as IMASK/SHIFT/RGBSZ describe it */
typedef struct RP1PixFmt {
    unsigned bytes;
    unsigned shift[3];          /* MS bit of R, G, B in the pixel word */
    uint32_t mask[3];           /* 10-bit left-aligned masks */
    unsigned bits[3];           /* significant bits of each component */
    bool rgb565_raw;            /* DPI's RGB565 fb -> RGB565 bus case */
} RP1PixFmt;

static void rp1_scanout_pixfmt(RP1Scanout *s, RP1PixFmt *f)
{
    uint32_t shift = s->regs[SO_SHIFT / 4];
    uint32_t imask = s->regs[SO_IMASK / 4];
    uint32_t rgbsz = s->regs[SO_RGBSZ / 4];

    f->bytes = extract32(rgbsz, 16, 2) + 1;
    if (s->kind == RP1_SCANOUT_VEC) {
        f->shift[0] = extract32(shift, 10, 5);
        f->shift[1] = extract32(shift, 5, 5);
        f->shift[2] = extract32(shift, 0, 5);
        f->mask[0] = extract32(imask, 20, 10);
        f->mask[1] = extract32(imask, 10, 10);
        f->mask[2] = extract32(imask, 0, 10);
    } else {
        f->shift[0] = extract32(shift, 0, 5);
        f->shift[1] = extract32(shift, 5, 5);
        f->shift[2] = extract32(shift, 10, 5);
        f->mask[0] = extract32(imask, 0, 10);
        f->mask[1] = extract32(imask, 10, 10);
        f->mask[2] = extract32(imask, 20, 10);
    }
    /*
     * The RGBSZ scale fields replicate bits to fill the hardware's output
     * bus format; the console shows each component's significant bits
     * (as IMASK selects them) replicated to 8, which is what a panel of
     * that depth shows
     */
    for (int c = 0; c < 3; c++) {
        f->bits[c] = clo32(f->mask[c] << 22);
    }
    /*
     * rp1_dpi_hw.c sends an RGB565 frame buffer to an RGB565 bus as two
     * raw bytes (R = bits 15:8, G = bits 7:0, no B): show the pixels
     */
    f->rgb565_raw = s->kind == RP1_SCANOUT_DPI && f->bytes == 2 &&
                    f->mask[2] == 0;
}

static uint32_t rp1_pixel_rgb(const RP1PixFmt *f, uint32_t w)
{
    unsigned c, rgb[3];

    if (f->rgb565_raw) {
        return rgb_to_pixel32(((w >> 11) & 0x1f) * 255 / 31,
                              ((w >> 5) & 0x3f) * 255 / 63,
                              (w & 0x1f) * 255 / 31);
    }
    for (c = 0; c < 3; c++) {
        uint32_t v;

        v = f->shift[c] >= 9 ? w >> (f->shift[c] - 9) :
                               w << (9 - f->shift[c]);
        v &= f->mask[c];
        if (f->bits[c] && f->bits[c] < 8) {
            v >>= 10 - f->bits[c];
            rgb[c] = v * 255 / ((1u << f->bits[c]) - 1);
        } else {
            rgb[c] = (v & 0x3ff) >> 2;
        }
    }
    return rgb_to_pixel32(rgb[0], rgb[1], rgb[2]);
}

static void rp1_scanout_render_rows(RP1Scanout *s, const RP1PixFmt *f,
                                    DisplaySurface *ds, uint64_t addr,
                                    uint32_t stride, unsigned w, unsigned h,
                                    unsigned first, unsigned step)
{
    g_autofree uint8_t *line = g_malloc(w * f->bytes + 4);
    unsigned x, y;

    for (y = 0; y < h; y++) {
        unsigned row = s->vflip ? h - 1 - y : y;
        uint32_t *dst = (uint32_t *)((uint8_t *)surface_data(ds) +
                                     (first + row * step) * surface_stride(ds));
        const uint8_t *p = line;

        if (first + row * step >= surface_height(ds)) {
            continue;
        }
        if (address_space_read(s->dma_as, addr + (uint64_t)y * stride,
                               MEMTXATTRS_UNSPECIFIED, line,
                               w * f->bytes) != MEMTX_OK) {
            memset(line, 0, w * f->bytes);
        }
        for (x = 0; x < w; x++, p += f->bytes) {
            uint32_t word = p[0];
            uint32_t pix;

            if (f->bytes > 1) {
                word |= p[1] << 8;
            }
            if (f->bytes > 2) {
                word |= p[2] << 16;
            }
            if (f->bytes > 3) {
                word |= (uint32_t)p[3] << 24;
            }
            pix = rp1_pixel_rgb(f, word);
            if (s->brightness < 255) {
                pix = rgb_to_pixel32(((pix >> 16) & 0xff) * s->brightness / 255,
                                     ((pix >> 8) & 0xff) * s->brightness / 255,
                                     (pix & 0xff) * s->brightness / 255);
            }
            dst[s->hflip ? w - 1 - x : x] = pix;
        }
    }
}

static void rp1_scanout_blank(RP1Scanout *s)
{
    DisplaySurface *ds = qemu_console_surface(s->con);

    if (!s->blanked && ds) {
        memset(surface_data(ds), 0, surface_stride(ds) * surface_height(ds));
        qemu_console_update_full(s->con);
        s->blanked = true;
    }
}

/* What the panel shows: the frame (both fields) being scanned out */
static void rp1_scanout_render(RP1Scanout *s, bool lit)
{
    DisplaySurface *ds;
    RP1PixFmt f;
    unsigned w, h, out_h;
    bool interlaced = rp1_scanout_interlaced(s);

    if (!s->running || !s->cur_addr || !lit) {
        rp1_scanout_blank(s);
        return;
    }
    rp1_scanout_geometry(s, &w, &h);
    rp1_scanout_pixfmt(s, &f);
    w = MIN(w, RP1_SCANOUT_MAX_W);
    out_h = interlaced ? 2 * h : h;
    ds = qemu_console_surface(s->con);
    if (!ds || surface_width(ds) != w || surface_height(ds) != out_h) {
        qemu_console_resize(s->con, w, out_h);
        ds = qemu_console_surface(s->con);
    }
    if (!interlaced) {
        rp1_scanout_render_rows(s, &f, ds, s->cur_addr, s->cur_stride, w, h,
                                0, 1);
    } else {
        rp1_scanout_render_rows(s, &f, ds, s->cur_addr, s->cur_stride, w, h,
                                s->field_odd, 2);
        if (s->prev_addr &&
            (s->prev_addr == s->cur_addr + s->cur_stride / 2 ||
             s->prev_addr + s->cur_stride / 2 == s->cur_addr)) {
            rp1_scanout_render_rows(s, &f, ds, s->prev_addr, s->cur_stride,
                                    w, h, !s->field_odd, 2);
        }
    }
    s->blanked = false;
    qemu_console_update(s->con, 0, 0, w, out_h);
}

static void rp1_scanout_init(RP1Scanout *s, Object *owner, RP1ScanoutKind kind,
                             const char *name)
{
    s->kind = kind;
    s->name = name;
    memory_region_init_io(&s->iomem, owner, &rp1_scanout_ops, s, name,
                          RP1_DISPLAY_REGS_SIZE);
}

static void rp1_scanout_realize(RP1Scanout *s, DeviceState *dev,
                                const GraphicHwOps *ops, AddressSpace *as)
{
    s->dma_as = as;
    s->frame_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, rp1_scanout_frame_tick,
                                  s);
    s->con = qemu_graphic_console_create(dev, 0, ops, dev);
    qemu_console_resize(s->con, 640, 480);
}

static void rp1_scanout_reset(RP1Scanout *s)
{
    memset(s->regs, 0, sizeof(s->regs));
    s->running = false;
    s->pending = false;
    s->pending_addr = s->cur_addr = s->prev_addr = 0;
    s->cur_stride = 0;
    s->field_odd = false;
    s->blanked = false;
    s->brightness = 255;
    s->hflip = s->vflip = false;
    if (s->frame_timer) {
        timer_del(s->frame_timer);
    }
}

static const VMStateDescription vmstate_rp1_scanout = {
    .name = "rp1-scanout",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, RP1Scanout, 0x100 / 4),
        VMSTATE_BOOL(running, RP1Scanout),
        VMSTATE_BOOL(pending, RP1Scanout),
        VMSTATE_UINT64(pending_addr, RP1Scanout),
        VMSTATE_UINT64(cur_addr, RP1Scanout),
        VMSTATE_UINT32(cur_stride, RP1Scanout),
        VMSTATE_UINT64(prev_addr, RP1Scanout),
        VMSTATE_BOOL(field_odd, RP1Scanout),
        VMSTATE_TIMER_PTR(frame_timer, RP1Scanout),
        VMSTATE_END_OF_LIST()
    }
};

/* ---------------------------------------------------------------------- */
/* rp1-dsi: DSI DMA + DesignWare MIPI DSI host */

#define DSI_VERSION_CFG         0x000
#define DSI_PWR_UP              0x004
#define DSI_MODE_CFG            0x034   /* 1 = command mode */
#define DSI_GEN_HDR             0x06c
#define DSI_GEN_PLD_DATA        0x070
#define DSI_CMD_PKT_STATUS      0x074
#define DSI_PHYRSTZ             0x0a0
#define DSI_PHY_IF_CFG          0x0a4   /* bits 1:0: data lanes - 1 */
#define DSI_PHY_STATUS          0x0b0
#define DSI_INT_ST0             0x0bc
#define DSI_INT_ST1             0x0c0

#define DSI_VERSION             0x3133302a      /* "130*" */
#define CMD_PKT_GEN_CMD_EMPTY   BIT(0)
#define CMD_PKT_GEN_PLD_W_EMPTY BIT(2)
#define CMD_PKT_GEN_PLD_W_FULL  BIT(3)
#define CMD_PKT_GEN_PLD_R_EMPTY BIT(4)
#define PHYRSTZ_UP              (BIT(0) | BIT(1))       /* shutdownz|rstz */
/* PLL locked; clock and data lanes 0-3 in stop state */
#define PHY_STATUS_READY        (BIT(0) | BIT(2) | BIT(4) | BIT(7) | \
                                 BIT(9) | BIT(11))

/*
 * A command packet from GEN_HDR (+ GEN_PLD_DATA for long ones), passed on
 * to the peripheral.  Without one, writes need no answer and reads get
 * "max return size" zero bytes.
 */
static void rp1_dsi_packet(RP1DSIState *s, uint32_t hdr)
{
    uint8_t di = hdr & 0xff, dt = di & 0x3f;
    uint16_t wc = hdr >> 8;
    bool is_long = (dt & 0x0f) == 0x09 || (dt & 0x0f) == 0x0e ||
                   (dt & 0x0f) == 0x0c || (dt & 0x0f) == 0x0d;
    uint8_t tx[RP1_DSI_FIFO_WORDS * 4];
    size_t len;
    int n;

    if (is_long) {
        len = MIN(wc, s->tx_len * 4);
        for (unsigned i = 0; i < len; i++) {
            tx[i] = s->tx_fifo[i / 4] >> (8 * (i % 4));
        }
        trace_rp1_dsi_long(s->index, dt, wc,
                           len > 0 ? s->tx_fifo[0] : 0,
                           len > 4 ? s->tx_fifo[1] : 0);
    } else {
        /* Short packets: up to two parameter bytes in the word count */
        tx[0] = wc;
        tx[1] = wc >> 8;
        switch (dt) {
        case MIPI_DSI_GENERIC_SHORT_WRITE_0:
        case MIPI_DSI_GENERIC_READ_0:
            len = 0;
            break;
        case MIPI_DSI_GENERIC_SHORT_WRITE_1:
        case MIPI_DSI_GENERIC_READ_1:
        case MIPI_DSI_DCS_SHORT_WRITE:
        case MIPI_DSI_DCS_READ:
            len = 1;
            break;
        default:
            len = 2;
            break;
        }
        trace_rp1_dsi_short(s->index, dt, wc);
    }
    s->tx_len = 0;

    if (dt == MIPI_DSI_SET_MAX_RETURN_SIZE) {
        s->max_return = MAX(1, wc);
    }
    n = s->panel ? mipi_dsi_transfer(s->panel, dt, tx, len, s->rx_fifo,
                                     MIN(s->max_return, sizeof(s->rx_fifo)))
                 : 0;
    switch (dt) {
    case MIPI_DSI_GENERIC_READ_0:
    case MIPI_DSI_GENERIC_READ_1:
    case MIPI_DSI_GENERIC_READ_2:
    case MIPI_DSI_DCS_READ:
        s->rx_pos = 0;
        if (!s->panel) {
            s->rx_len = MIN(s->max_return, sizeof(s->rx_fifo));
            memset(s->rx_fifo, 0, s->rx_len);
        } else {
            /* No answer: the read FIFO stays empty, the driver times out */
            s->rx_len = MAX(n, 0);
        }
        break;
    }
}

static uint64_t rp1_dsi_host_read(void *opaque, hwaddr addr, unsigned size)
{
    RP1DSIState *s = opaque;
    uint32_t v;

    switch (addr) {
    case DSI_VERSION_CFG:
        return DSI_VERSION;
    case DSI_CMD_PKT_STATUS:
        v = CMD_PKT_GEN_CMD_EMPTY;
        if (s->tx_len == 0) {
            v |= CMD_PKT_GEN_PLD_W_EMPTY;
        } else if (s->tx_len == RP1_DSI_FIFO_WORDS) {
            v |= CMD_PKT_GEN_PLD_W_FULL;
        }
        if (s->rx_pos >= s->rx_len) {
            v |= CMD_PKT_GEN_PLD_R_EMPTY;
        }
        return v;
    case DSI_GEN_PLD_DATA:
        v = 0;
        for (int i = 0; i < 4 && s->rx_pos < s->rx_len; i++) {
            v |= s->rx_fifo[s->rx_pos++] << (8 * i);
        }
        return v;
    case DSI_PHY_STATUS:
        return (s->dsi[DSI_PHYRSTZ / 4] & PHYRSTZ_UP) == PHYRSTZ_UP ?
               PHY_STATUS_READY : 0;
    case DSI_INT_ST0:
    case DSI_INT_ST1:
        return 0;
    }
    return s->dsi[addr / 4];
}

static void rp1_dsi_host_write(void *opaque, hwaddr addr, uint64_t value,
                               unsigned size)
{
    RP1DSIState *s = opaque;

    switch (addr) {
    case DSI_VERSION_CFG:
    case DSI_CMD_PKT_STATUS:
    case DSI_PHY_STATUS:
    case DSI_INT_ST0:
    case DSI_INT_ST1:
        return;
    case DSI_GEN_PLD_DATA:
        if (s->tx_len < RP1_DSI_FIFO_WORDS) {
            s->tx_fifo[s->tx_len++] = value;
        } else {
            qemu_log_mask(LOG_GUEST_ERROR, "rp1-dsi%u: payload FIFO full\n",
                          s->index);
        }
        return;
    case DSI_GEN_HDR:
        rp1_dsi_packet(s, value);
        return;
    }
    s->dsi[addr / 4] = value;
}

static const MemoryRegionOps rp1_dsi_host_ops = {
    .read = rp1_dsi_host_read,
    .write = rp1_dsi_host_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static bool rp1_dsi_gfx_update(void *opaque)
{
    RP1DSIState *s = opaque;
    /* Video only flows with the host powered up and in video mode */
    bool lit = (s->dsi[DSI_PWR_UP / 4] & 1) &&
               !(s->dsi[DSI_MODE_CFG / 4] & 1);
    MIPIDSIVideoState vs = { .brightness = 255 };
    unsigned lanes = (s->dsi[DSI_PHY_IF_CFG / 4] & 3) + 1;

    if (s->panel) {
        mipi_dsi_video_state(s->panel, &vs);
    }
    if (lit && vs.lanes && vs.lanes != lanes) {
        /* The panel cannot decode the stream: it shows nothing */
        if (!s->lanes_warned) {
            qemu_log_mask(LOG_GUEST_ERROR, "rp1-dsi%u: %u data lanes "
                          "configured, the panel uses %u\n", s->index, lanes,
                          vs.lanes);
            s->lanes_warned = true;
        }
        lit = false;
    }
    s->scanout.hflip = vs.hflip;
    s->scanout.vflip = vs.vflip;
    s->scanout.brightness = vs.brightness;
    rp1_scanout_render(&s->scanout, lit && s->scanout.brightness);
    return true;
}

static void rp1_dsi_invalidate(void *opaque)
{
    RP1DSIState *s = opaque;

    s->scanout.blanked = false;
}

static const GraphicHwOps rp1_dsi_gfx_ops = {
    .gfx_update = rp1_dsi_gfx_update,
    .invalidate = rp1_dsi_invalidate,
};

static AddressSpace *rp1_display_dma_as(DeviceState *dev, MemoryRegion *mr,
                                        Error **errp)
{
    AddressSpace *as;

    if (!mr) {
        error_setg(errp, "%s: 'dma' link not set", object_get_typename(
                   OBJECT(dev)));
        return NULL;
    }
    as = g_new0(AddressSpace, 1);
    address_space_init(as, mr, object_get_typename(OBJECT(dev)));
    return as;
}

static void rp1_dsi_init(Object *obj)
{
    RP1DSIState *s = RP1_DSI(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    rp1_scanout_init(&s->scanout, obj, RP1_SCANOUT_DPI, "rp1-dsi-dma");
    memory_region_init_io(&s->dsi_mr, obj, &rp1_dsi_host_ops, s,
                          "rp1-dsi-host", RP1_DISPLAY_REGS_SIZE);
    sysbus_init_mmio(sbd, &s->scanout.iomem);
    sysbus_init_mmio(sbd, &s->dsi_mr);
    sysbus_init_irq(sbd, &s->scanout.irq);
}

static void rp1_dsi_realize(DeviceState *dev, Error **errp)
{
    RP1DSIState *s = RP1_DSI(dev);
    AddressSpace *as = rp1_display_dma_as(dev, s->dma_mr, errp);

    if (!as) {
        return;
    }
    s->scanout.name = s->index ? "rp1-dsi1" : "rp1-dsi0";
    rp1_scanout_realize(&s->scanout, dev, &rp1_dsi_gfx_ops, as);
}

static void rp1_dsi_reset_hold(Object *obj, ResetType type)
{
    RP1DSIState *s = RP1_DSI(obj);

    rp1_scanout_reset(&s->scanout);
    memset(s->dsi, 0, sizeof(s->dsi));
    s->dsi[DSI_MODE_CFG / 4] = 1;
    s->tx_len = s->rx_len = s->rx_pos = 0;
    s->max_return = 1;
    s->lanes_warned = false;
    qemu_set_irq(s->scanout.irq, 0);
}

static const VMStateDescription vmstate_rp1_dsi = {
    .name = TYPE_RP1_DSI,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT(scanout, RP1DSIState, 1, vmstate_rp1_scanout,
                       RP1Scanout),
        VMSTATE_UINT32_ARRAY(dsi, RP1DSIState, 0x200 / 4),
        VMSTATE_UINT32_ARRAY(tx_fifo, RP1DSIState, RP1_DSI_FIFO_WORDS),
        VMSTATE_UINT32(tx_len, RP1DSIState),
        VMSTATE_UINT8_ARRAY(rx_fifo, RP1DSIState, RP1_DSI_FIFO_WORDS * 4),
        VMSTATE_UINT32(rx_len, RP1DSIState),
        VMSTATE_UINT32(rx_pos, RP1DSIState),
        VMSTATE_UINT16(max_return, RP1DSIState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property rp1_dsi_props[] = {
    DEFINE_PROP_UINT32("index", RP1DSIState, index, 0),
    DEFINE_PROP_LINK("dma", RP1DSIState, dma_mr, TYPE_MEMORY_REGION,
                     MemoryRegion *),
    DEFINE_PROP_LINK("panel", RP1DSIState, panel, TYPE_MIPI_DSI_PERIPHERAL,
                     Object *),
};

static void rp1_dsi_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->realize = rp1_dsi_realize;
    dc->vmsd = &vmstate_rp1_dsi;
    dc->desc = "RP1 MIPI DSI host and DSI DMA";
    dc->user_creatable = false;
    set_bit(DEVICE_CATEGORY_DISPLAY, dc->categories);
    rc->phases.hold = rp1_dsi_reset_hold;
    device_class_set_props(dc, rp1_dsi_props);
}

/* ---------------------------------------------------------------------- */
/* rp1-dpi: DPI DMA + VIDEO_OUT_CFG */

#define VOC_VDAC_STATUS         0x08
#define VOC_INTR                0x14
#define VOC_INTE                0x18
#define VOC_INTF                0x1c
#define VOC_INTS                0x20
#define VOC_RSTSEQ_DONE         0x3c
#define VOC_INT_VEC             BIT(0)
#define VOC_INT_DPI             BIT(1)

static void rp1_dpi_update_irq(void *opaque)
{
    RP1DPIState *s = opaque;
    uint32_t intr = 0;

    if (rp1_scanout_irq_level(&s->scanout)) {
        intr |= VOC_INT_DPI;
    }
    if (s->vec_irq) {
        intr |= VOC_INT_VEC;
    }
    s->cfg[VOC_INTR / 4] = intr;
    s->cfg[VOC_INTS / 4] = (intr | s->cfg[VOC_INTF / 4]) &
                           s->cfg[VOC_INTE / 4];
    qemu_set_irq(s->irq, s->cfg[VOC_INTS / 4] != 0);
}

static void rp1_dpi_vec_irq(void *opaque, int n, int level)
{
    RP1DPIState *s = opaque;

    s->vec_irq = level;
    rp1_dpi_update_irq(s);
}

static uint64_t rp1_dpi_cfg_read(void *opaque, hwaddr addr, unsigned size)
{
    RP1DPIState *s = opaque;

    switch (addr) {
    case VOC_RSTSEQ_DONE:
        return 0x7;
    case VOC_VDAC_STATUS:
        return 0;               /* a TV is connected to every channel */
    }
    return addr < sizeof(s->cfg) ? s->cfg[addr / 4] : 0;
}

static void rp1_dpi_cfg_write(void *opaque, hwaddr addr, uint64_t value,
                              unsigned size)
{
    RP1DPIState *s = opaque;

    if (addr >= sizeof(s->cfg) || addr == VOC_INTR || addr == VOC_INTS) {
        return;
    }
    s->cfg[addr / 4] = value;
    rp1_dpi_update_irq(s);
}

static const MemoryRegionOps rp1_dpi_cfg_ops = {
    .read = rp1_dpi_cfg_read,
    .write = rp1_dpi_cfg_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static bool rp1_dpi_gfx_update(void *opaque)
{
    RP1DPIState *s = opaque;

    rp1_scanout_render(&s->scanout, true);
    return true;
}

static void rp1_dpi_invalidate(void *opaque)
{
    RP1DPIState *s = opaque;

    s->scanout.blanked = false;
}

static const GraphicHwOps rp1_dpi_gfx_ops = {
    .gfx_update = rp1_dpi_gfx_update,
    .invalidate = rp1_dpi_invalidate,
};

static void rp1_dpi_init(Object *obj)
{
    RP1DPIState *s = RP1_DPI(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    rp1_scanout_init(&s->scanout, obj, RP1_SCANOUT_DPI, "rp1-dpi");
    s->scanout.irq_changed = rp1_dpi_update_irq;
    s->scanout.opaque = s;
    memory_region_init_io(&s->cfg_mr, obj, &rp1_dpi_cfg_ops, s,
                          "rp1-video-out-cfg", RP1_DISPLAY_REGS_SIZE);
    sysbus_init_mmio(sbd, &s->scanout.iomem);
    sysbus_init_mmio(sbd, &s->cfg_mr);
    sysbus_init_irq(sbd, &s->irq);
    qdev_init_gpio_in_named(DEVICE(obj), rp1_dpi_vec_irq, RP1_DPI_VEC_IRQ, 1);
}

static void rp1_dpi_realize(DeviceState *dev, Error **errp)
{
    RP1DPIState *s = RP1_DPI(dev);
    AddressSpace *as = rp1_display_dma_as(dev, s->dma_mr, errp);

    if (as) {
        rp1_scanout_realize(&s->scanout, dev, &rp1_dpi_gfx_ops, as);
    }
}

static void rp1_dpi_reset_hold(Object *obj, ResetType type)
{
    RP1DPIState *s = RP1_DPI(obj);

    rp1_scanout_reset(&s->scanout);
    memset(s->cfg, 0, sizeof(s->cfg));
    s->vec_irq = false;
    qemu_set_irq(s->irq, 0);
}

static const VMStateDescription vmstate_rp1_dpi = {
    .name = TYPE_RP1_DPI,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT(scanout, RP1DPIState, 1, vmstate_rp1_scanout,
                       RP1Scanout),
        VMSTATE_UINT32_ARRAY(cfg, RP1DPIState, 0x40 / 4),
        VMSTATE_BOOL(vec_irq, RP1DPIState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property rp1_dpi_props[] = {
    DEFINE_PROP_LINK("dma", RP1DPIState, dma_mr, TYPE_MEMORY_REGION,
                     MemoryRegion *),
};

static void rp1_dpi_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->realize = rp1_dpi_realize;
    dc->vmsd = &vmstate_rp1_dpi;
    dc->desc = "RP1 DPI and VIDEO_OUT_CFG";
    dc->user_creatable = false;
    set_bit(DEVICE_CATEGORY_DISPLAY, dc->categories);
    rc->phases.hold = rp1_dpi_reset_hold;
    device_class_set_props(dc, rp1_dpi_props);
}

/* ---------------------------------------------------------------------- */
/* rp1-vec: composite video encoder */

static bool rp1_vec_gfx_update(void *opaque)
{
    RP1VECState *s = opaque;

    rp1_scanout_render(&s->scanout, true);
    return true;
}

static void rp1_vec_invalidate(void *opaque)
{
    RP1VECState *s = opaque;

    s->scanout.blanked = false;
}

static const GraphicHwOps rp1_vec_gfx_ops = {
    .gfx_update = rp1_vec_gfx_update,
    .invalidate = rp1_vec_invalidate,
};

static void rp1_vec_init(Object *obj)
{
    RP1VECState *s = RP1_VEC(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    rp1_scanout_init(&s->scanout, obj, RP1_SCANOUT_VEC, "rp1-vec");
    sysbus_init_mmio(sbd, &s->scanout.iomem);
    sysbus_init_irq(sbd, &s->scanout.irq);
}

static void rp1_vec_realize(DeviceState *dev, Error **errp)
{
    RP1VECState *s = RP1_VEC(dev);
    AddressSpace *as = rp1_display_dma_as(dev, s->dma_mr, errp);

    if (as) {
        rp1_scanout_realize(&s->scanout, dev, &rp1_vec_gfx_ops, as);
    }
}

static void rp1_vec_reset_hold(Object *obj, ResetType type)
{
    RP1VECState *s = RP1_VEC(obj);

    rp1_scanout_reset(&s->scanout);
    qemu_set_irq(s->scanout.irq, 0);
}

static const VMStateDescription vmstate_rp1_vec = {
    .name = TYPE_RP1_VEC,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT(scanout, RP1VECState, 1, vmstate_rp1_scanout,
                       RP1Scanout),
        VMSTATE_END_OF_LIST()
    }
};

static const Property rp1_vec_props[] = {
    DEFINE_PROP_LINK("dma", RP1VECState, dma_mr, TYPE_MEMORY_REGION,
                     MemoryRegion *),
};

static void rp1_vec_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->realize = rp1_vec_realize;
    dc->vmsd = &vmstate_rp1_vec;
    dc->desc = "RP1 composite video encoder (VEC)";
    dc->user_creatable = false;
    set_bit(DEVICE_CATEGORY_DISPLAY, dc->categories);
    rc->phases.hold = rp1_vec_reset_hold;
    device_class_set_props(dc, rp1_vec_props);
}

static const TypeInfo rp1_display_types[] = {
    {
        .name = TYPE_RP1_DSI,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(RP1DSIState),
        .instance_init = rp1_dsi_init,
        .class_init = rp1_dsi_class_init,
    },
    {
        .name = TYPE_RP1_DPI,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(RP1DPIState),
        .instance_init = rp1_dpi_init,
        .class_init = rp1_dpi_class_init,
    },
    {
        .name = TYPE_RP1_VEC,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(RP1VECState),
        .instance_init = rp1_vec_init,
        .class_init = rp1_vec_class_init,
    },
};

DEFINE_TYPES(rp1_display_types)
