/*
 * Synopsys DesignWare I2S controller (DW_apb_i2s 1.11a) model
 *
 * Models the three I2S instances of the Raspberry Pi RP1 south bridge
 * ("snps,designware-i2s"): I2S0 is a clock producer (master), I2S1/I2S2
 * are clock consumers (slaves).  Each instance has up to four stereo
 * channel pairs sharing one TX and one RX DMA handshake (the combined
 * TXDMA/RXDMA registers), 16 entry FIFOs and 32-bit maximum resolution.
 *
 * Register interface as used by Linux sound/soc/dwc/dwc-i2s.c:
 * IER, IRER, ITER, CER, CCR, RXFFR, TXFFR, per-channel LRBR/LTHR,
 * RRBR/RTHR, RER, TER, RCR, TCR, ISR, IMR, ROR, TOR, RFCR, TFCR, RFF, TFF,
 * RXDMA/RRXDMA/TXDMA/RTXDMA, COMP_PARAM_1/2, COMP_VERSION, COMP_TYPE,
 * DMACR and the TDM slot registers.
 *
 * Audio: the first enabled channel pair is connected to a QEMU audio
 * backend (S32 stereo at the frame rate given by the I2S clocks).  The
 * FIFOs are drained / filled at the rate the backend consumes / produces
 * samples (callback driven, like the other QEMU sound cards), and the DMA
 * handshake lines follow the FIFO thresholds programmed in TFCR/RFCR.
 *
 * Test bench: with "in-wav" (a 32-bit stereo PCM WAV file) and/or
 * "out-wav" set, the instance uses no audio backend.  The RX wire carries
 * the frames of in-wav (then silence), every frame shifted out of the TX
 * FIFO is written to out-wav (32-bit stereo), and both directions are
 * paced together by the virtual clock: sample exact, for driver tests.
 *
 * Copyright (c) 2026 QEMU raspi5b contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qemu/main-loop.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/audio/dw_i2s.h"
#include "migration/vmstate.h"
#include "trace.h"

#define IER             0x000
#define IRER            0x004
#define ITER            0x008
#define CER             0x00c
#define CCR             0x010
#define RXFFR           0x014
#define TXFFR           0x018
#define CH_BASE         0x020
#define CH_STRIDE       0x040
#define  LRBR_LTHR      0x00
#define  RRBR_RTHR      0x04
#define  RER            0x08
#define  TER            0x0c
#define  RCR            0x10
#define  TCR            0x14
#define  ISR            0x18
#define  IMR            0x1c
#define  ROR            0x20
#define  TOR            0x24
#define  RFCR           0x28
#define  TFCR           0x2c
#define  RFF            0x30
#define  TFF            0x34
#define RXDMA           0x1c0
#define RRXDMA          0x1c4
#define TXDMA           0x1c8
#define RTXDMA          0x1cc
#define COMP_PARAM_2    0x1f0
#define COMP_PARAM_1    0x1f4
#define COMP_VERSION    0x1f8
#define COMP_TYPE       0x1fc
#define DMACR           0x200
#define SLOT_BASE       0x224
#define SLOT_END        (SLOT_BASE + 16 * 4)

#define IER_IEN         BIT(0)
#define ISR_RXDA        BIT(0)
#define ISR_RXFO        BIT(1)
#define ISR_TXFE        BIT(4)
#define ISR_TXFO        BIT(5)
#define DMACR_DMAEN_RX  BIT(16)
#define DMACR_DMAEN_TX  BIT(17)

#define I2S_COMP_VERSION    0x3131312a      /* "111*" */
#define I2S_COMP_TYPE       0x445701a0

#define WORDSIZE_32     4                   /* COMP_PARAM wordsize code */

#define FRAME_BYTES     (2 * sizeof(int32_t))

static const uint8_t wlen_bits[8] = { 32, 12, 16, 20, 24, 32, 32, 32 };

static uint32_t i2s_comp_param_1(DWI2SState *s)
{
    uint32_t v = 0;

    v |= 2;                                     /* APB data width 32 */
    v |= (ctz32(s->fifo_depth) - 1) << 2;       /* FIFO depth */
    v |= s->clock_producer ? BIT(4) : 0;        /* MODE_EN (master) */
    v |= BIT(5) | BIT(6);                       /* TX, RX enabled */
    v |= (s->num_channels - 1) << 7;            /* RX channels */
    v |= (s->num_channels - 1) << 9;            /* TX channels */
    for (int i = 0; i < 4; i++) {
        v |= WORDSIZE_32 << (16 + 3 * i);       /* TX word sizes */
    }
    return v;
}

static uint32_t i2s_comp_param_2(DWI2SState *s)
{
    return WORDSIZE_32 | WORDSIZE_32 << 3 | WORDSIZE_32 << 7 |
           WORDSIZE_32 << 10;                    /* RX word sizes */
}

uint32_t dw_i2s_get_sample_rate(DWI2SState *s)
{
    if (s->clock_producer) {
        if (s->sclk_hz) {
            unsigned wss = 16 + 8 * MIN(extract32(s->ccr, 3, 2), 2);

            return s->sclk_hz / (2 * wss);
        }
        return s->default_rate;
    }
    return s->ext_rate;
}

static bool i2s_clock_running(DWI2SState *s)
{
    if (!(s->ier & IER_IEN)) {
        return false;
    }
    if (s->clock_producer && !(s->cer & 1)) {
        return false;
    }
    return dw_i2s_get_sample_rate(s) != 0;
}

static int i2s_first_tx(DWI2SState *s)
{
    for (unsigned i = 0; i < s->num_channels; i++) {
        if (s->ch[i].ter & 1) {
            return i;
        }
    }
    return -1;
}

static int i2s_first_rx(DWI2SState *s)
{
    for (unsigned i = 0; i < s->num_channels; i++) {
        if (s->ch[i].rer & 1) {
            return i;
        }
    }
    return -1;
}

static uint32_t i2s_ch_isr(DWI2SState *s, DWI2SChannel *c)
{
    uint32_t isr = 0;

    if (c->rx_count >= (c->rfcr & 0xf) + 1) {
        isr |= ISR_RXDA;
    }
    if (c->rxfo) {
        isr |= ISR_RXFO;
    }
    if (c->tx_count <= (c->tfcr & 0xf)) {
        isr |= ISR_TXFE;
    }
    if (c->txfo) {
        isr |= ISR_TXFO;
    }
    return isr;
}

static void i2s_update(DWI2SState *s)
{
    bool irq = false, txreq = false, rxreq = false;

    if (s->ier & IER_IEN) {
        for (unsigned i = 0; i < s->num_channels; i++) {
            DWI2SChannel *c = &s->ch[i];
            uint32_t isr = i2s_ch_isr(s, c);

            if (isr & ~c->imr & 0x33) {
                irq = true;
            }
            if ((c->ter & 1) && (isr & ISR_TXFE)) {
                txreq = true;
            }
            if ((c->rer & 1) && (isr & ISR_RXDA)) {
                rxreq = true;
            }
        }
        txreq &= !!(s->dmacr & DMACR_DMAEN_TX);
        rxreq &= !!(s->dmacr & DMACR_DMAEN_RX);
    }

    if (irq != s->irq_level) {
        s->irq_level = irq;
        qemu_set_irq(s->irq, irq);
    }
    if (txreq != s->tx_req_level) {
        s->tx_req_level = txreq;
        trace_dw_i2s_dreq("tx", txreq);
        qemu_set_irq(s->dma_tx_req, txreq);
    }
    if (rxreq != s->rx_req_level) {
        s->rx_req_level = rxreq;
        trace_dw_i2s_dreq("rx", rxreq);
        qemu_set_irq(s->dma_rx_req, rxreq);
    }
}

/* ---------------------------------------------------------------------- */
/* Audio backend glue                                                     */

static void i2s_wav_write(DWI2SState *s)
{
    uint8_t len[4];

    if (!s->wav_out) {
        static const uint8_t hdr[44] = {
            'R', 'I', 'F', 'F', 0, 0, 0, 0, 'W', 'A', 'V', 'E',
            'f', 'm', 't', ' ', 16, 0, 0, 0, 1, 0, 2, 0,
            0, 0, 0, 0, 0, 0, 0, 0, 8, 0, 32, 0, 'd', 'a', 't', 'a',
        };

        s->wav_out = fopen(s->out_wav, "w+b");
        if (!s->wav_out || fwrite(hdr, sizeof(hdr), 1, s->wav_out) != 1) {
            error_report("dw-i2s: cannot write %s", s->out_wav);
            g_free(s->out_wav);
            s->out_wav = NULL;
            return;
        }
    }
    for (uint32_t i = 0; i < s->out_len * 2; i++) {
        stl_le_p(len, s->outbuf[i]);
        fwrite(len, 4, 1, s->wav_out);
    }
    s->wav_out_frames += s->out_len;
    /* keep the header valid: rate, byte rate, RIFF and data sizes */
    fseek(s->wav_out, 4, SEEK_SET);
    stl_le_p(len, 36 + s->wav_out_frames * FRAME_BYTES);
    fwrite(len, 4, 1, s->wav_out);
    fseek(s->wav_out, 24, SEEK_SET);
    stl_le_p(len, dw_i2s_get_sample_rate(s));
    fwrite(len, 4, 1, s->wav_out);
    stl_le_p(len, dw_i2s_get_sample_rate(s) * FRAME_BYTES);
    fwrite(len, 4, 1, s->wav_out);
    fseek(s->wav_out, 40, SEEK_SET);
    stl_le_p(len, s->wav_out_frames * FRAME_BYTES);
    fwrite(len, 4, 1, s->wav_out);
    fseek(s->wav_out, 0, SEEK_END);
    fflush(s->wav_out);
}

static void i2s_flush_out(DWI2SState *s)
{
    size_t done = 0, total = s->out_len * FRAME_BYTES;

    if (s->out_wav && s->out_len) {
        i2s_wav_write(s);
    }
    if (!s->vo) {
        /* no voice: the frames are shifted out to nowhere */
        s->out_len = 0;
        return;
    }
    if (s->out_len) {
        done = audio_be_write(s->audio_be, s->vo, s->outbuf, total);
    }
    if (done < total) {
        /* should not happen: we never produce more than the backend asked */
        trace_dw_i2s_drop((total - done) / FRAME_BYTES);
    }
    s->out_len = 0;
}

static void i2s_flush_bh(void *opaque)
{
    i2s_flush_out(opaque);
}

static int32_t i2s_tx_sample(uint32_t v, unsigned bits)
{
    if (bits >= 32) {
        return (int32_t)v;
    }
    return (int32_t)(v << (32 - bits));
}

static uint32_t i2s_rx_sample(int32_t v, unsigned bits)
{
    if (bits >= 32) {
        return (uint32_t)v;
    }
    return ((uint32_t)v >> (32 - bits)) & MAKE_64BIT_MASK(0, bits);
}

/* Shift frames out of the TX FIFOs while the backend has room */
static void i2s_tx_pump(DWI2SState *s)
{
    int first = i2s_first_tx(s);

    if (!s->tx_on || first < 0) {
        return;
    }
    while (s->tx_budget && s->ch[first].tx_count) {
        for (unsigned i = first; i < s->num_channels; i++) {
            DWI2SChannel *c = &s->ch[i];

            if (!(c->ter & 1) || !c->tx_count) {
                continue;
            }
            if (i == first) {
                unsigned bits = wlen_bits[c->tcr & 7];

                s->outbuf[s->out_len * 2] = i2s_tx_sample(c->tx_l[c->tx_head],
                                                          bits);
                s->outbuf[s->out_len * 2 + 1] =
                    i2s_tx_sample(c->tx_r[c->tx_head], bits);
                s->out_len++;
            }
            c->tx_head = (c->tx_head + 1) % s->fifo_depth;
            c->tx_count--;
        }
        s->tx_budget--;
        s->frames_out++;
        if (s->out_len == DW_I2S_BUF_FRAMES) {
            i2s_flush_out(s);
        }
    }
    if (s->out_len) {
        qemu_bh_schedule(s->flush_bh);
    }
}

static bool i2s_rx_full(DWI2SState *s)
{
    for (unsigned i = 0; i < s->num_channels; i++) {
        if ((s->ch[i].rer & 1) && s->ch[i].rx_count >= s->fifo_depth) {
            return true;
        }
    }
    return false;
}

/* Shift frames from the backend into the RX FIFOs while there is room */
static void i2s_rx_pump(DWI2SState *s)
{
    int first = i2s_first_rx(s);

    if (!s->rx_on || first < 0) {
        return;
    }
    while (!i2s_rx_full(s)) {
        if (s->in_pos == s->in_len) {
            uint32_t want = MIN(s->rx_budget, DW_I2S_BUF_FRAMES);
            size_t got;

            if (!want) {
                break;
            }
            if (s->wav_in) {
                size_t n = MIN(want, s->wav_in_frames - s->wav_in_pos);

                memcpy(s->inbuf, s->wav_in + s->wav_in_pos * 2,
                       n * FRAME_BYTES);
                memset(s->inbuf + n * 2, 0, (want - n) * FRAME_BYTES);
                s->wav_in_pos += n;
                got = want;
            } else if (s->vi) {
                got = audio_be_read(s->audio_be, s->vi, s->inbuf,
                                    want * FRAME_BYTES) / FRAME_BYTES;
            } else {
                /* no voice: the line input is silent */
                memset(s->inbuf, 0, want * FRAME_BYTES);
                got = want;
            }
            s->rx_budget = got < want ? 0 : s->rx_budget - got;
            if (!got) {
                break;
            }
            s->in_pos = 0;
            s->in_len = got;
        }
        for (unsigned i = first; i < s->num_channels; i++) {
            DWI2SChannel *c = &s->ch[i];
            unsigned bits = wlen_bits[c->rcr & 7];
            unsigned idx;

            if (!(c->rer & 1)) {
                continue;
            }
            idx = (c->rx_head + c->rx_count) % s->fifo_depth;
            if (i == first) {
                c->rx_l[idx] = i2s_rx_sample(s->inbuf[s->in_pos * 2], bits);
                c->rx_r[idx] = i2s_rx_sample(s->inbuf[s->in_pos * 2 + 1],
                                             bits);
            } else {
                c->rx_l[idx] = c->rx_r[idx] = 0;
            }
            c->rx_count++;
        }
        s->in_pos++;
        s->frames_in++;
    }
}

/*
 * Frames the backend asked for at the previous callback but that the
 * FIFO could not supply are an underrun: the real transmitter keeps
 * clocking, so send silence for them.  This keeps the backend's pacing
 * (and so the guest's view of time) right while the guest is late or
 * leaves the transmitter enabled without feeding it.
 */
static void i2s_tx_underrun(DWI2SState *s, uint32_t missed)
{
    int first = i2s_first_tx(s);
    uint32_t n;

    if (first < 0 || s->ch[first].tx_count) {
        return;
    }
    n = MIN(missed, s->tx_budget);
    while (n--) {
        s->outbuf[s->out_len * 2] = 0;
        s->outbuf[s->out_len * 2 + 1] = 0;
        s->out_len++;
        s->tx_budget--;
        s->underrun_frames++;
        if (s->out_len == DW_I2S_BUF_FRAMES) {
            i2s_flush_out(s);
        }
    }
}

static void i2s_out_cb(void *opaque, int avail)
{
    DWI2SState *s = opaque;
    uint32_t frames = avail / FRAME_BYTES;
    uint32_t missed = s->tx_budget;

    if (!s->tx_on) {
        return;
    }
    s->tx_budget = frames > s->out_len ? frames - s->out_len : 0;
    i2s_tx_pump(s);
    i2s_tx_underrun(s, missed);
    i2s_flush_out(s);
    i2s_update(s);
}

/* Clock for a direction whose voice could not be opened */
#define I2S_CLK_PERIOD_NS   (1 * SCALE_MS)
#define I2S_CLK_MAX_BUDGET  4096

static void i2s_clk_timer_cb(void *opaque)
{
    DWI2SState *s = opaque;
    uint32_t rate = dw_i2s_get_sample_rate(s);
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint64_t frames;

    if (!rate || !((s->tx_on && !s->vo) || (s->rx_on && !s->vi))) {
        return;
    }
    frames = muldiv64(now - s->clk_last, rate, NANOSECONDS_PER_SECOND);
    s->clk_last += muldiv64(frames, NANOSECONDS_PER_SECOND, rate);
    if (s->tx_on && !s->vo) {
        s->tx_budget = MIN(s->tx_budget + frames, I2S_CLK_MAX_BUDGET);
        i2s_tx_pump(s);
    }
    if (s->rx_on && !s->vi) {
        s->rx_budget = MIN(s->rx_budget + frames, I2S_CLK_MAX_BUDGET);
        i2s_rx_pump(s);
    }
    i2s_update(s);
    timer_mod(s->clk_timer, now + I2S_CLK_PERIOD_NS);
}

static void i2s_in_cb(void *opaque, int avail)
{
    DWI2SState *s = opaque;

    if (!s->rx_on) {
        return;
    }
    s->rx_budget = avail / FRAME_BYTES;
    i2s_rx_pump(s);
    i2s_update(s);
}

static bool i2s_audio_ready(DWI2SState *s)
{
    if (!s->audio_be) {
        Error *err = NULL;

        if (!audio_be_check(&s->audio_be, &err)) {
            warn_reportf_err(err, "dw-i2s: no audio backend: ");
            return false;
        }
    }
    return true;
}

static void i2s_update_audio(DWI2SState *s)
{
    bool run = i2s_clock_running(s);
    bool tx = run && (s->iter & 1);
    bool rx = run && (s->irer & 1);
    uint32_t rate = dw_i2s_get_sample_rate(s);
    struct audsettings as = {
        .freq = rate,
        .nchannels = 2,
        .fmt = AUDIO_FORMAT_S32,
        .big_endian = HOST_BIG_ENDIAN,
    };

    bool bench = s->in_wav || s->out_wav;

    /* (re)open a voice once per rate; without one, i2s_clk_timer_cb paces */
    if (tx && !bench && s->vo_rate != rate && i2s_audio_ready(s)) {
        if (s->vo && s->out_len) {
            i2s_flush_out(s);
        }
        trace_dw_i2s_open("out", rate);
        s->vo = audio_be_open_out(s->audio_be, s->vo, "dw-i2s.out", s,
                                  i2s_out_cb, &as);
        s->vo_rate = rate;
    }
    if (rx && !bench && s->vi_rate != rate && i2s_audio_ready(s)) {
        trace_dw_i2s_open("in", rate);
        s->vi = audio_be_open_in(s->audio_be, s->vi, "dw-i2s.in", s,
                                 i2s_in_cb, &as);
        s->vi_rate = rate;
        s->in_pos = s->in_len = 0;
    }

    if (tx != s->tx_on) {
        s->tx_on = tx;
        s->tx_budget = 0;
        trace_dw_i2s_active("out", tx);
        if (s->vo) {
            audio_be_set_active_out(s->audio_be, s->vo, tx);
        }
    }
    if (rx != s->rx_on) {
        s->rx_on = rx;
        s->rx_budget = 0;
        s->in_pos = s->in_len = 0;
        trace_dw_i2s_active("in", rx);
        if (s->vi) {
            audio_be_set_active_in(s->audio_be, s->vi, rx);
        }
    }
    if ((tx && !s->vo) || (rx && !s->vi)) {
        if (!timer_pending(s->clk_timer)) {
            s->clk_last = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
            timer_mod(s->clk_timer, s->clk_last + I2S_CLK_PERIOD_NS);
        }
    } else {
        timer_del(s->clk_timer);
    }
}

void dw_i2s_set_sample_rate(DWI2SState *s, uint32_t hz)
{
    trace_dw_i2s_rate(hz);
    s->ext_rate = hz;
    i2s_update_audio(s);
    i2s_update(s);
}

void dw_i2s_set_sclk_freq(DWI2SState *s, uint64_t hz)
{
    s->sclk_hz = hz;
    i2s_update_audio(s);
    i2s_update(s);
}

/* ---------------------------------------------------------------------- */
/* FIFO access                                                            */

static void i2s_tx_push(DWI2SState *s, DWI2SChannel *c, uint32_t l,
                        uint32_t r)
{
    if (c->tx_count >= s->fifo_depth) {
        c->txfo = true;
        return;
    }
    c->tx_l[(c->tx_head + c->tx_count) % s->fifo_depth] = l;
    c->tx_r[(c->tx_head + c->tx_count) % s->fifo_depth] = r;
    c->tx_count++;
}

static void i2s_tx_write(DWI2SState *s, unsigned n, bool right, uint32_t v)
{
    DWI2SChannel *c = &s->ch[n];

    if (!right) {
        c->tx_hold = v;
        return;
    }
    i2s_tx_push(s, c, c->tx_hold, v);
    i2s_tx_pump(s);
}

static uint32_t i2s_rx_read(DWI2SState *s, unsigned n, bool right)
{
    DWI2SChannel *c = &s->ch[n];
    uint32_t v;

    if (!c->rx_count) {
        return 0;
    }
    if (!right) {
        return c->rx_l[c->rx_head];
    }
    v = c->rx_r[c->rx_head];
    c->rx_head = (c->rx_head + 1) % s->fifo_depth;
    c->rx_count--;
    i2s_rx_pump(s);
    return v;
}

static int i2s_nth_enabled(DWI2SState *s, unsigned nth, bool tx)
{
    for (unsigned i = 0; i < s->num_channels; i++) {
        if ((tx ? s->ch[i].ter : s->ch[i].rer) & 1) {
            if (nth-- == 0) {
                return i;
            }
        }
    }
    return -1;
}

static unsigned i2s_num_enabled(DWI2SState *s, bool tx)
{
    unsigned n = 0;

    for (unsigned i = 0; i < s->num_channels; i++) {
        if ((tx ? s->ch[i].ter : s->ch[i].rer) & 1) {
            n++;
        }
    }
    return n;
}

static void i2s_txdma_write(DWI2SState *s, uint32_t v)
{
    unsigned nen = i2s_num_enabled(s, true);
    int ch;

    if (!nen) {
        return;
    }
    s->tx_dma_pos %= 2 * nen;
    ch = i2s_nth_enabled(s, s->tx_dma_pos / 2, true);
    i2s_tx_write(s, ch, s->tx_dma_pos & 1, v);
    s->tx_dma_pos = (s->tx_dma_pos + 1) % (2 * nen);
}

static uint32_t i2s_rxdma_read(DWI2SState *s)
{
    unsigned nen = i2s_num_enabled(s, false);
    uint32_t v;
    int ch;

    if (!nen) {
        return 0;
    }
    s->rx_dma_pos %= 2 * nen;
    ch = i2s_nth_enabled(s, s->rx_dma_pos / 2, false);
    v = i2s_rx_read(s, ch, s->rx_dma_pos & 1);
    s->rx_dma_pos = (s->rx_dma_pos + 1) % (2 * nen);
    return v;
}

static void i2s_flush_tx(DWI2SState *s, DWI2SChannel *c)
{
    c->tx_head = c->tx_count = 0;
}

static void i2s_flush_rx(DWI2SState *s, DWI2SChannel *c)
{
    c->rx_head = c->rx_count = 0;
}

/* ---------------------------------------------------------------------- */
/* Registers                                                              */

static uint32_t i2s_ch_read(DWI2SState *s, unsigned n, hwaddr reg)
{
    DWI2SChannel *c = &s->ch[n];
    uint32_t v;

    switch (reg) {
    case LRBR_LTHR:
        return i2s_rx_read(s, n, false);
    case RRBR_RTHR:
        return i2s_rx_read(s, n, true);
    case RER:
        return c->rer;
    case TER:
        return c->ter;
    case RCR:
        return c->rcr;
    case TCR:
        return c->tcr;
    case ISR:
        return i2s_ch_isr(s, c);
    case IMR:
        return c->imr;
    case ROR:
        v = c->rxfo;
        c->rxfo = false;
        return v;
    case TOR:
        v = c->txfo;
        c->txfo = false;
        return v;
    case RFCR:
        return c->rfcr;
    case TFCR:
        return c->tfcr;
    default:
        return 0;               /* RFF, TFF: write only */
    }
}

static void i2s_ch_write(DWI2SState *s, unsigned n, hwaddr reg, uint32_t v)
{
    DWI2SChannel *c = &s->ch[n];

    switch (reg) {
    case LRBR_LTHR:
        i2s_tx_write(s, n, false, v);
        break;
    case RRBR_RTHR:
        i2s_tx_write(s, n, true, v);
        break;
    case RER:
        c->rer = v & 0xff01;
        break;
    case TER:
        c->ter = v & 0xff01;
        break;
    case RCR:
        c->rcr = v & 7;
        break;
    case TCR:
        c->tcr = v & 7;
        break;
    case IMR:
        c->imr = v & 0x33;
        break;
    case RFCR:
        c->rfcr = v & 0xf;
        break;
    case TFCR:
        c->tfcr = v & 0xf;
        break;
    case RFF:
        if (v & 1) {
            i2s_flush_rx(s, c);
            i2s_rx_pump(s);
        }
        break;
    case TFF:
        if (v & 1) {
            i2s_flush_tx(s, c);
        }
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "dw-i2s: write to read-only channel "
                      "register 0x%" HWADDR_PRIx "\n", reg);
        break;
    }
}

static uint64_t i2s_read(void *opaque, hwaddr addr, unsigned size)
{
    DWI2SState *s = opaque;
    hwaddr reg = addr & ~3ULL;
    uint32_t v = 0;

    if (reg >= CH_BASE && reg < CH_BASE + CH_STRIDE * DW_I2S_MAX_CHANNELS) {
        unsigned n = (reg - CH_BASE) / CH_STRIDE;
        hwaddr r = (reg - CH_BASE) % CH_STRIDE;

        if (n < s->num_channels && r <= TFF) {
            v = i2s_ch_read(s, n, r);
        }
    } else if (reg >= SLOT_BASE && reg < SLOT_END) {
        v = s->slot[(reg - SLOT_BASE) / 4];
    } else {
        switch (reg) {
        case IER:
            v = s->ier;
            break;
        case IRER:
            v = s->irer;
            break;
        case ITER:
            v = s->iter;
            break;
        case CER:
            v = s->cer;
            break;
        case CCR:
            v = s->ccr;
            break;
        case RXDMA:
            v = i2s_rxdma_read(s);
            break;
        case COMP_PARAM_1:
            v = i2s_comp_param_1(s);
            break;
        case COMP_PARAM_2:
            v = i2s_comp_param_2(s);
            break;
        case COMP_VERSION:
            v = I2S_COMP_VERSION;
            break;
        case COMP_TYPE:
            v = I2S_COMP_TYPE;
            break;
        case DMACR:
            v = s->dmacr;
            break;
        default:
            break;
        }
    }
    i2s_update(s);

    v >>= (addr & 3) * 8;
    if (size < 4) {
        v &= MAKE_64BIT_MASK(0, size * 8);
    }
    trace_dw_i2s_read(addr, v);
    return v;
}

static void i2s_write(void *opaque, hwaddr addr, uint64_t val64,
                      unsigned size)
{
    DWI2SState *s = opaque;
    hwaddr reg = addr & ~3ULL;
    uint32_t v = val64;

    trace_dw_i2s_write(addr, v);

    if (reg >= CH_BASE && reg < CH_BASE + CH_STRIDE * DW_I2S_MAX_CHANNELS) {
        unsigned n = (reg - CH_BASE) / CH_STRIDE;
        hwaddr r = (reg - CH_BASE) % CH_STRIDE;

        if (n < s->num_channels && r <= TFF) {
            i2s_ch_write(s, n, r, v);
        }
    } else if (reg >= SLOT_BASE && reg < SLOT_END) {
        s->slot[(reg - SLOT_BASE) / 4] = v;
    } else {
        switch (reg) {
        case IER:
            s->ier = v & 0xffff;
            break;
        case IRER:
            s->irer = v & 1;
            break;
        case ITER:
            s->iter = v & 1;
            break;
        case CER:
            s->cer = v & 1;
            break;
        case CCR:
            s->ccr = v & 0x1f;
            break;
        case RXFFR:
            if (v & 1) {
                for (unsigned i = 0; i < s->num_channels; i++) {
                    i2s_flush_rx(s, &s->ch[i]);
                }
                s->rx_dma_pos = 0;
            }
            break;
        case TXFFR:
            if (v & 1) {
                for (unsigned i = 0; i < s->num_channels; i++) {
                    i2s_flush_tx(s, &s->ch[i]);
                }
                s->tx_dma_pos = 0;
            }
            break;
        case TXDMA:
            i2s_txdma_write(s, v);
            break;
        case RRXDMA:
            if (v & 1) {
                s->rx_dma_pos = 0;
            }
            break;
        case RTXDMA:
            if (v & 1) {
                s->tx_dma_pos = 0;
            }
            break;
        case DMACR:
            s->dmacr = v & 0x30f0f;
            break;
        default:
            qemu_log_mask(LOG_GUEST_ERROR, "dw-i2s: write to unknown/read-only"
                          " register 0x%" HWADDR_PRIx "\n", addr);
            break;
        }
    }

    switch (reg) {
    case IER:
    case IRER:
    case ITER:
    case CER:
    case CCR:
        i2s_update_audio(s);
        i2s_tx_pump(s);
        i2s_rx_pump(s);
        break;
    default:
        break;
    }
    i2s_update(s);
}

static const MemoryRegionOps i2s_ops = {
    .read = i2s_read,
    .write = i2s_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        /* split in two, low word first: a Pi 5 takes LTHR+RTHR as one */
        .max_access_size = 8,
    },
    .impl = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
};

/* ---------------------------------------------------------------------- */

static void i2s_reset_hold(Object *obj, ResetType type)
{
    DWI2SState *s = DW_I2S(obj);

    s->ier = s->irer = s->iter = s->cer = s->ccr = 0;
    s->dmacr = 0;
    s->tx_dma_pos = s->rx_dma_pos = 0;
    memset(s->slot, 0, sizeof(s->slot));
    for (unsigned i = 0; i < DW_I2S_MAX_CHANNELS; i++) {
        DWI2SChannel *c = &s->ch[i];

        memset(c, 0, sizeof(*c));
        c->rer = 1;
        c->ter = 1;
        c->rcr = 2;
        c->tcr = 2;
    }
    s->out_len = 0;
    s->in_pos = s->in_len = 0;
    s->tx_budget = s->rx_budget = 0;
    i2s_update_audio(s);
    i2s_update(s);
}

/* in-wav: a PCM (or extensible PCM) WAV file, 2 channels, 32 bits */
static bool i2s_load_wav(DWI2SState *s, Error **errp)
{
    g_autofree uint8_t *buf = NULL;
    size_t len, pos = 12;
    bool fmt_ok = false;

    if (!g_file_get_contents(s->in_wav, (char **)&buf, &len, NULL) ||
        len < 12 || memcmp(buf, "RIFF", 4) || memcmp(buf + 8, "WAVE", 4)) {
        error_setg(errp, "dw-i2s: in-wav: cannot read WAV file %s",
                   s->in_wav);
        return false;
    }
    while (pos + 8 <= len) {
        uint32_t n = ldl_le_p(buf + pos + 4);

        if (n > len - pos - 8) {
            n = len - pos - 8;
        }
        if (!memcmp(buf + pos, "fmt ", 4) && n >= 16) {
            uint16_t tag = lduw_le_p(buf + pos + 8);

            fmt_ok = (tag == 1 || tag == 0xfffe) &&
                     lduw_le_p(buf + pos + 10) == 2 &&
                     lduw_le_p(buf + pos + 22) == 32;
        } else if (!memcmp(buf + pos, "data", 4) && fmt_ok) {
            s->wav_in_frames = n / FRAME_BYTES;
            s->wav_in = g_new(int32_t, s->wav_in_frames * 2);
            for (size_t i = 0; i < s->wav_in_frames * 2; i++) {
                s->wav_in[i] = ldl_le_p(buf + pos + 8 + i * 4);
            }
            return true;
        }
        pos += 8 + n + (n & 1);
    }
    error_setg(errp, "dw-i2s: in-wav: %s is not 32-bit stereo PCM",
               s->in_wav);
    return false;
}

static void i2s_realize(DeviceState *dev, Error **errp)
{
    DWI2SState *s = DW_I2S(dev);

    if (s->num_channels < 1 || s->num_channels > DW_I2S_MAX_CHANNELS) {
        error_setg(errp, "dw-i2s: channels must be 1..%d",
                   DW_I2S_MAX_CHANNELS);
        return;
    }
    if (s->fifo_depth < 2 || s->fifo_depth > DW_I2S_MAX_FIFO_DEPTH ||
        !is_power_of_2(s->fifo_depth)) {
        error_setg(errp, "dw-i2s: fifo-depth must be 2, 4, 8 or 16");
        return;
    }
    if (s->audio_be && !audio_be_check(&s->audio_be, errp)) {
        return;
    }
    if (s->in_wav && !i2s_load_wav(s, errp)) {
        return;
    }
    s->ext_rate = s->default_rate;
    s->flush_bh = qemu_bh_new(i2s_flush_bh, s);
    s->clk_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, i2s_clk_timer_cb, s);
}

static void i2s_init(Object *obj)
{
    DWI2SState *s = DW_I2S(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &i2s_ops, s, TYPE_DW_I2S,
                          DW_I2S_MMIO_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    qdev_init_gpio_out_named(DEVICE(obj), &s->dma_tx_req, DW_I2S_DMA_TX_REQ, 1);
    qdev_init_gpio_out_named(DEVICE(obj), &s->dma_rx_req, DW_I2S_DMA_RX_REQ, 1);

    object_property_add_uint64_ptr(obj, "frames-out", &s->frames_out,
                                   OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(obj, "frames-in", &s->frames_in,
                                   OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(obj, "underrun-frames",
                                   &s->underrun_frames, OBJ_PROP_FLAG_READ);
}

static int i2s_post_load(void *opaque, int version_id)
{
    DWI2SState *s = opaque;

    s->tx_on = s->rx_on = false;
    s->vo_rate = s->vi_rate = 0;
    i2s_update_audio(s);
    return 0;
}

static const VMStateDescription vmstate_dw_i2s_channel = {
    .name = "dw-i2s-channel",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(rer, DWI2SChannel),
        VMSTATE_UINT32(ter, DWI2SChannel),
        VMSTATE_UINT32(rcr, DWI2SChannel),
        VMSTATE_UINT32(tcr, DWI2SChannel),
        VMSTATE_UINT32(imr, DWI2SChannel),
        VMSTATE_UINT32(rfcr, DWI2SChannel),
        VMSTATE_UINT32(tfcr, DWI2SChannel),
        VMSTATE_BOOL(rxfo, DWI2SChannel),
        VMSTATE_BOOL(txfo, DWI2SChannel),
        VMSTATE_UINT32_ARRAY(tx_l, DWI2SChannel, DW_I2S_MAX_FIFO_DEPTH),
        VMSTATE_UINT32_ARRAY(tx_r, DWI2SChannel, DW_I2S_MAX_FIFO_DEPTH),
        VMSTATE_UINT32(tx_head, DWI2SChannel),
        VMSTATE_UINT32(tx_count, DWI2SChannel),
        VMSTATE_UINT32(tx_hold, DWI2SChannel),
        VMSTATE_UINT32_ARRAY(rx_l, DWI2SChannel, DW_I2S_MAX_FIFO_DEPTH),
        VMSTATE_UINT32_ARRAY(rx_r, DWI2SChannel, DW_I2S_MAX_FIFO_DEPTH),
        VMSTATE_UINT32(rx_head, DWI2SChannel),
        VMSTATE_UINT32(rx_count, DWI2SChannel),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_dw_i2s = {
    .name = TYPE_DW_I2S,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = i2s_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(ier, DWI2SState),
        VMSTATE_UINT32(irer, DWI2SState),
        VMSTATE_UINT32(iter, DWI2SState),
        VMSTATE_UINT32(cer, DWI2SState),
        VMSTATE_UINT32(ccr, DWI2SState),
        VMSTATE_UINT32(dmacr, DWI2SState),
        VMSTATE_UINT32_ARRAY(slot, DWI2SState, 16),
        VMSTATE_UINT32(tx_dma_pos, DWI2SState),
        VMSTATE_UINT32(rx_dma_pos, DWI2SState),
        VMSTATE_UINT64(sclk_hz, DWI2SState),
        VMSTATE_UINT32(ext_rate, DWI2SState),
        VMSTATE_STRUCT_ARRAY(ch, DWI2SState, DW_I2S_MAX_CHANNELS, 1,
                             vmstate_dw_i2s_channel, DWI2SChannel),
        VMSTATE_END_OF_LIST()
    }
};

static const Property i2s_properties[] = {
    DEFINE_AUDIO_PROPERTIES(DWI2SState, audio_be),
    DEFINE_PROP_UINT32("channels", DWI2SState, num_channels, 4),
    DEFINE_PROP_UINT32("fifo-depth", DWI2SState, fifo_depth, 16),
    DEFINE_PROP_UINT32("sample-rate", DWI2SState, default_rate, 48000),
    DEFINE_PROP_BOOL("clock-producer", DWI2SState, clock_producer, false),
    DEFINE_PROP_STRING("in-wav", DWI2SState, in_wav),
    DEFINE_PROP_STRING("out-wav", DWI2SState, out_wav),
};

static void i2s_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "Synopsys DesignWare I2S controller";
    dc->realize = i2s_realize;
    dc->vmsd = &vmstate_dw_i2s;
    rc->phases.hold = i2s_reset_hold;
    device_class_set_props(dc, i2s_properties);
    set_bit(DEVICE_CATEGORY_SOUND, dc->categories);
}

static const TypeInfo i2s_info = {
    .name = TYPE_DW_I2S,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(DWI2SState),
    .instance_init = i2s_init,
    .class_init = i2s_class_init,
};

static void i2s_register_types(void)
{
    type_register_static(&i2s_info);
}

type_init(i2s_register_types)
