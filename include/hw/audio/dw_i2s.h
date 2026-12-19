/*
 * Synopsys DesignWare I2S controller (DW_apb_i2s) model
 *
 * Copyright (c) 2026 QEMU raspi5b contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_AUDIO_DW_I2S_H
#define HW_AUDIO_DW_I2S_H

#include "hw/core/sysbus.h"
#include "qemu/timer.h"
#include "qemu/audio.h"
#include "qom/object.h"

#define TYPE_DW_I2S "dw-i2s"
OBJECT_DECLARE_SIMPLE_TYPE(DWI2SState, DW_I2S)

#define DW_I2S_MAX_CHANNELS     4       /* stereo channel pairs */
#define DW_I2S_MAX_FIFO_DEPTH   16
#define DW_I2S_MMIO_SIZE        0x1000

/* Named GPIO outputs: DMA handshake requests (level, active high) */
#define DW_I2S_DMA_TX_REQ       "dma-tx-req"
#define DW_I2S_DMA_RX_REQ       "dma-rx-req"

typedef struct DWI2SChannel {
    uint32_t rer;
    uint32_t ter;
    uint32_t rcr;
    uint32_t tcr;
    uint32_t imr;
    uint32_t rfcr;
    uint32_t tfcr;
    bool rxfo;
    bool txfo;

    uint32_t tx_l[DW_I2S_MAX_FIFO_DEPTH];
    uint32_t tx_r[DW_I2S_MAX_FIFO_DEPTH];
    uint32_t tx_head;
    uint32_t tx_count;
    uint32_t tx_hold;           /* left sample written to LTHR */

    uint32_t rx_l[DW_I2S_MAX_FIFO_DEPTH];
    uint32_t rx_r[DW_I2S_MAX_FIFO_DEPTH];
    uint32_t rx_head;
    uint32_t rx_count;
} DWI2SChannel;

#define DW_I2S_BUF_FRAMES       1024

struct DWI2SState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    qemu_irq dma_tx_req;
    qemu_irq dma_rx_req;

    /* properties */
    AudioBackend *audio_be;
    uint32_t num_channels;
    uint32_t fifo_depth;
    uint32_t default_rate;
    bool clock_producer;
    char *in_wav;               /* test bench: the RX wire, 32-bit stereo */
    char *out_wav;              /* test bench: the TX wire is written here */

    /* registers */
    uint32_t ier;
    uint32_t irer;
    uint32_t iter;
    uint32_t cer;
    uint32_t ccr;
    uint32_t dmacr;
    uint32_t slot[16];
    uint32_t tx_dma_pos;
    uint32_t rx_dma_pos;
    DWI2SChannel ch[DW_I2S_MAX_CHANNELS];

    /* clocks */
    uint64_t sclk_hz;           /* producer: bit clock, 0 = use default */
    uint32_t ext_rate;          /* consumer: frame rate, 0 = clock stopped */

    /* audio backend state */
    SWVoiceOut *vo;
    SWVoiceIn *vi;
    uint32_t vo_rate;
    uint32_t vi_rate;
    bool tx_on;
    bool rx_on;
    uint32_t tx_budget;
    uint32_t rx_budget;
    int32_t outbuf[DW_I2S_BUF_FRAMES * 2];
    uint32_t out_len;
    int32_t inbuf[DW_I2S_BUF_FRAMES * 2];
    uint32_t in_pos;
    uint32_t in_len;
    QEMUBH *flush_bh;
    QEMUTimer *clk_timer;       /* paces a direction without a voice */
    int64_t clk_last;
    int32_t *wav_in;            /* in_wav frames, interleaved */
    size_t wav_in_frames;
    size_t wav_in_pos;
    FILE *wav_out;
    uint64_t wav_out_frames;

    bool irq_level;
    bool tx_req_level;
    bool rx_req_level;

    /* statistics (visible via QOM for debugging/tests) */
    uint64_t frames_out;
    uint64_t frames_in;
    uint64_t underrun_frames;   /* silence sent while the TX FIFO was empty */
};

/*
 * Clock consumer instances (RP1 I2S1/I2S2): the external codec drives
 * BCLK/LRCLK.  Set the frame (sample) rate, or 0 when the external clocks
 * are stopped (no data is shifted then).
 */
void dw_i2s_set_sample_rate(DWI2SState *s, uint32_t hz);

/*
 * Clock producer instance (RP1 I2S0): set the I2S bit clock (RP1
 * clk_i2s after the divider chosen by the driver).  The frame rate becomes
 * sclk / (2 * word-select size from CCR.WSS).  0 = unknown, use the
 * "sample-rate" property.
 */
void dw_i2s_set_sclk_freq(DWI2SState *s, uint64_t hz);

/* Current effective frame rate (0 if no clock) */
uint32_t dw_i2s_get_sample_rate(DWI2SState *s);

#endif
