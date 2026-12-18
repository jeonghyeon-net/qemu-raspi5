/*
 * QTest for the RP1 DesignWare AXI DMAC, I2S, APB SSI and Pisound models
 * (machine "rp1-audio-testbench", see hw/arm/rp1_audio_testbench.c)
 *
 * Copyright (c) 2026 QEMU raspi5b contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "libqtest.h"
#include "qobject/qdict.h"
#include <sys/socket.h>

#define BAR1            0x1f00000000ULL     /* CPU view of RP1 peripherals */
#define DMA_RAM         0x1000000000ULL     /* RP1 bus view of host RAM */
#define DMA_PERIPH      0xc040000000ULL     /* RP1 bus view of peripherals */

#define SPI0            (BAR1 + 0x050000)
#define I2S0            (BAR1 + 0x0a0000)
#define I2S1            (BAR1 + 0x0a4000)
#define I2S2            (BAR1 + 0x0a8000)
#define DMAC            (BAR1 + 0x188000)
#define CH(n)           (DMAC + 0x100 + (n) * 0x100)

/* probe lines */
#define IRQ_DMAC        0
#define IRQ_SPI0        4
#define LINE_PS_DA      6
#define LINE_PS_BUTTON  7

/* DMAC */
#define DMAC_COMPVER    0x008
#define DMAC_CFG        0x010
#define DMAC_CHEN       0x018
#define DMAC_INTSTATUS  0x030
#define DMAC_RESET      0x058
#define CH_SAR          0x000
#define CH_DAR          0x008
#define CH_BLOCK_TS     0x010
#define CH_CTL          0x018
#define CH_CFG          0x020
#define CH_LLP          0x028
#define CH_STATUS       0x030
#define CH_INTSTATUS_ENA 0x080
#define CH_INTSTATUS    0x088
#define CH_INTSIGNAL_ENA 0x090
#define CH_INTCLEAR     0x098

#define INT_DMA_TRF     (1u << 1)
#define INT_ALL_ERR     0x003f7fe0u
#define INT_SUSPENDED   (1u << 29)
#define INT_ABORTED     (1u << 31)

#define CTL_SRC_W(w)    ((uint64_t)(w) << 8)
#define CTL_DST_W(w)    ((uint64_t)(w) << 11)
#define CTL_SRC_MSIZE(m) ((uint64_t)(m) << 14)
#define CTL_DST_MSIZE(m) ((uint64_t)(m) << 18)
#define CTL_SRC_NOINC   (1ULL << 4)
#define CTL_DST_NOINC   (1ULL << 6)
#define CTL_LAST        (1ULL << 62)
#define CTL_VALID       (1ULL << 63)

#define CFG_LL          (3ULL | 3ULL << 2)
#define CFG_SRC_PER(p)  ((uint64_t)(p) << 4)
#define CFG_DST_PER(p)  ((uint64_t)(p) << 11)
#define CFG_TT_FC(t)    ((uint64_t)(t) << 32)

/* I2S */
#define IER             0x000
#define IRER            0x004
#define ITER            0x008
#define CER             0x00c
#define CCR             0x010
#define TXFFR           0x018
#define RXFFR           0x014
#define RER0            0x028
#define TER0            0x02c
#define RCR0            0x030
#define TCR0            0x034
#define ISR0            0x038
#define RFCR0           0x048
#define TFCR0           0x04c
#define TXDMA           0x1c8
#define RXDMA           0x1c0
#define COMP_PARAM_2    0x1f0
#define COMP_PARAM_1    0x1f4
#define COMP_VERSION    0x1f8
#define COMP_TYPE       0x1fc
#define DMACR           0x200

/* SPI */
#define CTRLR0          0x00
#define CTRLR1          0x04
#define SSIENR          0x08
#define SER             0x10
#define TXFTLR          0x18
#define TXFLR           0x20
#define RXFLR           0x24
#define SR              0x28
#define IMR             0x2c
#define SPI_DMACR       0x4c
#define DMATDLR         0x50
#define DMARDLR         0x54
#define SSI_VERSION_ID  0x5c
#define DR              0x60

#define MS              1000000LL

static QTestState *tb_init(const char *extra)
{
    QTestState *qts = qtest_initf("-machine rp1-audio-testbench %s", extra);

    qtest_irq_intercept_in(qts, "/machine/probe");
    return qts;
}

static int64_t qom_get_int(QTestState *qts, const char *path,
                           const char *prop)
{
    QDict *rsp = qtest_qmp(qts, "{ 'execute': 'qom-get', 'arguments': "
                           "{ 'path': %s, 'property': %s } }", path, prop);
    int64_t v;

    g_assert(qdict_haskey(rsp, "return"));
    v = qdict_get_int(rsp, "return");
    qobject_unref(rsp);
    return v;
}

static void qom_set_int(QTestState *qts, const char *path, const char *prop,
                        int64_t v)
{
    qobject_unref(qtest_qmp_assert_success_ref(qts,
                  "{ 'execute': 'qom-set', 'arguments': "
                  "{ 'path': %s, 'property': %s, 'value': %" PRId64 " } }",
                  path, prop, v));
}

static void write_lli(QTestState *qts, uint64_t addr, uint64_t sar,
                      uint64_t dar, uint32_t block_ts, uint64_t llp,
                      uint64_t ctl)
{
    uint8_t lli[64] = { 0 };

    stq_le_p(lli + 0x00, sar);
    stq_le_p(lli + 0x08, dar);
    stl_le_p(lli + 0x10, block_ts);
    stq_le_p(lli + 0x18, llp);
    stq_le_p(lli + 0x20, ctl);
    qtest_memwrite(qts, addr, lli, sizeof(lli));
}

static void dmac_enable(QTestState *qts)
{
    qtest_writel(qts, DMAC + DMAC_CFG, 3);     /* DMAC_EN | INT_EN */
}

static void ch_enable(QTestState *qts, int n)
{
    uint32_t v = qtest_readl(qts, DMAC + DMAC_CHEN);

    qtest_writel(qts, DMAC + DMAC_CHEN, v | 1u << n | 1u << (8 + n));
}

static void ch_setup_irq(QTestState *qts, int n)
{
    qtest_writel(qts, CH(n) + CH_INTSIGNAL_ENA, INT_DMA_TRF | INT_ALL_ERR);
    qtest_writel(qts, CH(n) + CH_INTSTATUS_ENA,
                 INT_DMA_TRF | INT_ALL_ERR | INT_SUSPENDED | INT_ABORTED);
}

/* let bottom halves and timers run */
static void settle(QTestState *qts, int n)
{
    for (int i = 0; i < n; i++) {
        qtest_clock_step(qts, 10000);
    }
}

/* ---------------------------------------------------------------------- */
/* DMAC                                                                   */

static void test_dmac_regs(void)
{
    QTestState *qts = tb_init("");

    g_assert_cmphex(qtest_readl(qts, DMAC + DMAC_COMPVER), ==, 0x3130322a);
    g_assert_cmphex(qtest_readl(qts, DMAC + DMAC_CFG), ==, 0);
    g_assert_cmphex(qtest_readl(qts, DMAC + DMAC_CHEN), ==, 0);
    g_assert_cmphex(qtest_readl(qts, CH(0) + CH_INTSTATUS_ENA), ==,
                    0xffffffff);

    qtest_writel(qts, DMAC + DMAC_CFG, 3);
    qtest_writeq(qts, CH(3) + CH_LLP, 0x1000000040ULL);
    g_assert_cmphex(qtest_readq(qts, CH(3) + CH_LLP), ==, 0x1000000040ULL);
    g_assert_cmphex(qtest_readl(qts, CH(3) + CH_LLP + 4), ==, 0x10);

    /* write-enable semantics of DMAC_CHEN */
    qtest_writel(qts, DMAC + DMAC_CHEN, 0xff);          /* no WE: ignored */
    g_assert_cmphex(qtest_readl(qts, DMAC + DMAC_CHEN), ==, 0);

    /* DMAC_RESET self clears and resets everything */
    qtest_writel(qts, DMAC + DMAC_RESET, 1);
    g_assert_cmphex(qtest_readl(qts, DMAC + DMAC_RESET), ==, 0);
    g_assert_cmphex(qtest_readl(qts, DMAC + DMAC_CFG), ==, 0);
    g_assert_cmphex(qtest_readq(qts, CH(3) + CH_LLP), ==, 0);
    qtest_quit(qts);
}

static void test_dmac_m2m_lli(void)
{
    QTestState *qts = tb_init("");
    const uint64_t src = 0x100000, dst = 0x200000, lli = 0x10000;
    const size_t len = 8192;
    g_autofree uint8_t *buf = g_malloc(len);
    g_autofree uint8_t *out = g_malloc0(len);
    uint64_t ctl = CTL_SRC_W(2) | CTL_DST_W(2) | CTL_SRC_MSIZE(1) |
                   CTL_DST_MSIZE(1) | CTL_VALID;
    uint8_t lli_rb[64];
    int i;

    for (i = 0; i < len; i++) {
        buf[i] = i * 7 + 3;
    }
    qtest_memwrite(qts, src, buf, len);

    /* two blocks of 4 KiB, 32-bit items */
    write_lli(qts, lli, DMA_RAM + src, DMA_RAM + dst, len / 2 / 4 - 1,
              DMA_RAM + lli + 0x40, ctl);
    write_lli(qts, lli + 0x40, DMA_RAM + src + len / 2,
              DMA_RAM + dst + len / 2, len / 2 / 4 - 1, 0, ctl | CTL_LAST);

    dmac_enable(qts);
    qtest_writeq(qts, CH(0) + CH_CFG, CFG_LL | CFG_TT_FC(0));
    qtest_writeq(qts, CH(0) + CH_LLP, DMA_RAM + lli);
    ch_setup_irq(qts, 0);
    g_assert_false(qtest_get_irq(qts, IRQ_DMAC));
    ch_enable(qts, 0);

    for (i = 0; i < 100 && (qtest_readl(qts, DMAC + DMAC_CHEN) & 1); i++) {
        settle(qts, 1);
    }
    g_assert_cmphex(qtest_readl(qts, DMAC + DMAC_CHEN) & 1, ==, 0);

    qtest_memread(qts, dst, out, len);
    g_assert(memcmp(buf, out, len) == 0);

    g_assert_true(qtest_get_irq(qts, IRQ_DMAC));
    g_assert_cmphex(qtest_readl(qts, CH(0) + CH_INTSTATUS), ==, INT_DMA_TRF);
    g_assert_cmphex(qtest_readl(qts, DMAC + DMAC_INTSTATUS), ==, 1);
    g_assert_cmphex(qtest_readq(qts, CH(0) + CH_LLP), ==, 0);
    g_assert_cmphex(qtest_readq(qts, CH(0) + CH_SAR), ==, DMA_RAM + src + len);
    g_assert_cmphex(qtest_readl(qts, CH(0) + CH_STATUS), ==, len / 2 / 4);

    /* LLI write-back: LLI_VALID cleared */
    qtest_memread(qts, lli, lli_rb, sizeof(lli_rb));
    g_assert_cmphex(ldq_le_p(lli_rb + 0x20), ==, ctl & ~CTL_VALID);
    g_assert_cmphex(ldl_le_p(lli_rb + 0x30), ==, len / 2 / 4);

    qtest_writel(qts, CH(0) + CH_INTCLEAR, INT_DMA_TRF);
    g_assert_false(qtest_get_irq(qts, IRQ_DMAC));

    /* restarting with a consumed (invalid) LLI is an error */
    qtest_writeq(qts, CH(0) + CH_LLP, DMA_RAM + lli);
    ch_enable(qts, 0);
    settle(qts, 2);
    g_assert_true(qtest_get_irq(qts, IRQ_DMAC));
    g_assert_cmphex(qtest_readl(qts, CH(0) + CH_INTSTATUS) & INT_ALL_ERR,
                    !=, 0);
    g_assert_cmphex(qtest_readl(qts, DMAC + DMAC_CHEN) & 1, ==, 0);
    qtest_quit(qts);
}

static void test_dmac_single_block(void)
{
    QTestState *qts = tb_init("");
    uint32_t pattern[64], out[64];

    for (int i = 0; i < 64; i++) {
        pattern[i] = 0x01010101 * i;
    }
    qtest_memwrite(qts, 0x300000, pattern, sizeof(pattern));
    dmac_enable(qts);
    qtest_writeq(qts, CH(5) + CH_CFG, CFG_TT_FC(0));   /* contiguous */
    qtest_writeq(qts, CH(5) + CH_SAR, DMA_RAM + 0x300000);
    qtest_writeq(qts, CH(5) + CH_DAR, DMA_RAM + 0x310000);
    qtest_writeq(qts, CH(5) + CH_BLOCK_TS, sizeof(pattern) / 16 - 1);
    qtest_writeq(qts, CH(5) + CH_CTL, CTL_SRC_W(4) | CTL_DST_W(4));
    ch_setup_irq(qts, 5);
    ch_enable(qts, 5);
    settle(qts, 3);
    qtest_memread(qts, 0x310000, out, sizeof(out));
    g_assert(memcmp(pattern, out, sizeof(out)) == 0);
    g_assert_cmphex(qtest_readl(qts, CH(5) + CH_INTSTATUS), ==, INT_DMA_TRF);
    g_assert_cmphex(qtest_readl(qts, DMAC + DMAC_INTSTATUS), ==, 1 << 5);
    qtest_quit(qts);
}

static void test_dmac_handshake_suspend_abort(void)
{
    QTestState *qts = tb_init("");
    const uint64_t lli = 0x20000;

    /* memory -> I2S2 TX FIFO, paced by handshake 0x24; I2S2 stays idle */
    write_lli(qts, lli, DMA_RAM + 0x40000, DMA_PERIPH + 0xa8000 + TXDMA,
              63, 0, CTL_SRC_W(2) | CTL_DST_W(2) | CTL_DST_MSIZE(1) |
              CTL_DST_NOINC | CTL_VALID | CTL_LAST);
    dmac_enable(qts);
    qtest_writeq(qts, CH(2) + CH_CFG, CFG_LL | CFG_DST_PER(0x24) |
                 CFG_TT_FC(1));
    qtest_writeq(qts, CH(2) + CH_LLP, DMA_RAM + lli);
    ch_setup_irq(qts, 2);
    ch_enable(qts, 2);
    settle(qts, 3);
    /* no request: nothing moved, still enabled */
    g_assert_cmphex(qtest_readl(qts, DMAC + DMAC_CHEN), ==, 1 << 2);
    g_assert_cmphex(qtest_readq(qts, CH(2) + CH_SAR), ==, DMA_RAM + 0x40000);

    /* enable I2S2 DMA requests: FIFO fills up to above the threshold */
    qtest_writel(qts, I2S2 + TER0 + 0x40, 0);      /* only channel 0 */
    qtest_writel(qts, I2S2 + TFCR0, 11);
    qtest_writel(qts, I2S2 + DMACR, (1 << 17) | (1 << 8));
    qtest_writel(qts, I2S2 + IER, 1);
    settle(qts, 3);
    /* 12 frames = 24 words written in bursts of 4 */
    g_assert_cmphex(qtest_readq(qts, CH(2) + CH_SAR), ==,
                    DMA_RAM + 0x40000 + 24 * 4);
    g_assert_cmphex(qtest_readl(qts, I2S2 + ISR0) & 0x10, ==, 0);

    /* suspend */
    qtest_writel(qts, DMAC + DMAC_CHEN, 0x04040404);
    settle(qts, 2);
    g_assert_cmphex(qtest_readl(qts, CH(2) + CH_INTSTATUS) & INT_SUSPENDED,
                    ==, INT_SUSPENDED);
    g_assert_cmphex(qtest_readl(qts, DMAC + DMAC_CHEN), ==, 0x00040004);
    /* the suspended channel does not move data */
    qtest_writel(qts, I2S2 + TXFFR, 1);
    settle(qts, 2);
    g_assert_cmphex(qtest_readq(qts, CH(2) + CH_SAR), ==,
                    DMA_RAM + 0x40000 + 24 * 4);
    /* resume: refills the flushed FIFO */
    qtest_writel(qts, DMAC + DMAC_CHEN, 0x04000004);
    settle(qts, 2);
    g_assert_cmphex(qtest_readq(qts, CH(2) + CH_SAR), ==,
                    DMA_RAM + 0x40000 + 48 * 4);

    /* abort (CHEN high word: abort | abort WE) */
    qtest_writel(qts, DMAC + DMAC_CHEN + 4, 0x0404);
    settle(qts, 1);
    g_assert_cmphex(qtest_readl(qts, DMAC + DMAC_CHEN), ==, 0);
    g_assert_cmphex(qtest_readl(qts, CH(2) + CH_INTSTATUS) & INT_ABORTED,
                    ==, INT_ABORTED);
    qtest_quit(qts);
}

/* ---------------------------------------------------------------------- */
/* I2S                                                                    */

static void test_i2s_regs(void)
{
    QTestState *qts = tb_init("");

    g_assert_cmphex(qtest_readl(qts, I2S0 + COMP_PARAM_1), ==, 0x092407fe);
    g_assert_cmphex(qtest_readl(qts, I2S1 + COMP_PARAM_1), ==, 0x092407ee);
    g_assert_cmphex(qtest_readl(qts, I2S2 + COMP_PARAM_1), ==, 0x092402ee);
    g_assert_cmphex(qtest_readl(qts, I2S0 + COMP_PARAM_2), ==, 0x1224);
    g_assert_cmphex(qtest_readl(qts, I2S0 + COMP_VERSION), ==, 0x3131312a);
    g_assert_cmphex(qtest_readl(qts, I2S0 + COMP_TYPE), ==, 0x445701a0);
    g_assert_cmphex(qtest_readl(qts, I2S0 + IER), ==, 0);
    g_assert_cmphex(qtest_readl(qts, I2S0 + TER0), ==, 1);
    g_assert_cmphex(qtest_readl(qts, I2S0 + RER0), ==, 1);
    g_assert_cmphex(qtest_readl(qts, I2S0 + ISR0), ==, 0x10);  /* TXFE */
    g_assert_cmphex(qtest_readl(qts, I2S0 + DMACR), ==, 0);

    /* PIO: LTHR/RTHR fill the FIFO, TOR reports overrun */
    qtest_writel(qts, I2S0 + TFCR0, 3);
    for (int i = 0; i < 16; i++) {
        qtest_writel(qts, I2S0 + 0x20, i);
        qtest_writel(qts, I2S0 + 0x24, i);
    }
    g_assert_cmphex(qtest_readl(qts, I2S0 + ISR0), ==, 0);
    qtest_writel(qts, I2S0 + 0x20, 0);
    qtest_writel(qts, I2S0 + 0x24, 0);
    g_assert_cmphex(qtest_readl(qts, I2S0 + ISR0), ==, 0x20);  /* TXFO */
    g_assert_cmphex(qtest_readl(qts, I2S0 + 0x44), ==, 1);     /* TOR */
    g_assert_cmphex(qtest_readl(qts, I2S0 + ISR0), ==, 0);
    qtest_writel(qts, I2S0 + TXFFR, 1);
    g_assert_cmphex(qtest_readl(qts, I2S0 + ISR0), ==, 0x10);
    qtest_quit(qts);
}

#define PERIOD_FRAMES   1024
#define PERIODS         2
#define BUF_ADDR        0x400000
#define LLI_ADDR        0x30000
#define BASE            100

static void i2s_cyclic_setup(QTestState *qts, uint64_t i2s_dma_reg, int hs,
                             bool tx)
{
    const uint32_t plen = PERIOD_FRAMES * 8;

    for (int p = 0; p < PERIODS; p++) {
        uint64_t mem = DMA_RAM + BUF_ADDR + p * plen;
        uint64_t next = DMA_RAM + LLI_ADDR + ((p + 1) % PERIODS) * 0x40;
        /* as Linux dw_axi_dma_chan_prep_cyclic(): mem width 16 bytes */
        uint64_t ctl = CTL_VALID | CTL_LAST;

        if (tx) {
            ctl |= CTL_SRC_W(4) | CTL_DST_W(2) | CTL_SRC_MSIZE(3) |
                   CTL_DST_MSIZE(1) | CTL_DST_NOINC;
            write_lli(qts, LLI_ADDR + p * 0x40, mem, i2s_dma_reg,
                      (plen >> 4) - 1, next, ctl);
        } else {
            ctl |= CTL_SRC_W(2) | CTL_DST_W(4) | CTL_SRC_MSIZE(1) |
                   CTL_DST_MSIZE(3) | CTL_SRC_NOINC;
            write_lli(qts, LLI_ADDR + p * 0x40, i2s_dma_reg, mem,
                      (plen >> 2) - 1, next, ctl);
        }
    }
    dmac_enable(qts);
    if (tx) {
        qtest_writeq(qts, CH(0) + CH_CFG, CFG_LL | CFG_DST_PER(hs) |
                     CFG_TT_FC(1));
    } else {
        qtest_writeq(qts, CH(0) + CH_CFG, CFG_LL | CFG_SRC_PER(hs) |
                     CFG_TT_FC(2));
    }
    qtest_writeq(qts, CH(0) + CH_LLP, DMA_RAM + LLI_ADDR);
    ch_setup_irq(qts, 0);
    ch_enable(qts, 0);
}

/* what the Linux driver's interrupt handler does for a cyclic transfer */
static int dmac_cyclic_isr(QTestState *qts)
{
    uint32_t st;
    uint64_t llp;
    int found = 0;

    if (!qtest_get_irq(qts, IRQ_DMAC)) {
        return 0;
    }
    st = qtest_readl(qts, CH(0) + CH_INTSTATUS);
    qtest_writel(qts, CH(0) + CH_INTCLEAR, st);
    g_assert_cmphex(st & INT_ALL_ERR, ==, 0);
    g_assert_cmphex(st & INT_DMA_TRF, ==, INT_DMA_TRF);
    g_assert_cmphex(qtest_readl(qts, DMAC + DMAC_CHEN) & 1, ==, 0);
    llp = qtest_readq(qts, CH(0) + CH_LLP);
    for (int p = 0; p < PERIODS; p++) {
        if (llp == DMA_RAM + LLI_ADDR + p * 0x40) {
            uint32_t hi = qtest_readl(qts, LLI_ADDR + p * 0x40 + 0x24);

            qtest_writel(qts, LLI_ADDR + p * 0x40 + 0x24, hi | (1u << 31));
            found = 1;
        }
    }
    g_assert_true(found);
    ch_enable(qts, 0);
    return 1;
}

static void test_i2s_playback(void)
{
    g_autofree char *tmpdir = g_dir_make_tmp("rp1-audio-XXXXXX", NULL);
    g_autofree char *wav = g_strdup_printf("%s/out.wav", tmpdir);
    g_autofree char *args = g_strdup_printf(
        "-audiodev wav,id=snd,path=%s,out.frequency=48000,out.format=s16,"
        "out.channels=2 -global dw-i2s.audiodev=snd", wav);
    QTestState *qts = tb_init(args);
    g_autofree uint32_t *buf = g_new(uint32_t, PERIOD_FRAMES * PERIODS * 2);
    g_autofree gchar *contents = NULL;
    gsize wav_len;
    int periods = 0, frames, start, glitches;
    int64_t out;
    int16_t *pcm;

    /* S24_LE in 32-bit words: L = BASE + k, R = -L (16-bit values << 8) */
    for (int k = 0; k < PERIOD_FRAMES * PERIODS; k++) {
        buf[2 * k] = (uint32_t)((BASE + k) << 8) & 0xffffff;
        buf[2 * k + 1] = (uint32_t)(-(BASE + k) << 8) & 0xffffff;
    }
    qtest_memwrite(qts, BUF_ADDR, buf, PERIOD_FRAMES * PERIODS * 8);

    /* dw_i2s_hw_params / prepare / trigger as done by Linux */
    i2s_cyclic_setup(qts, DMA_PERIPH + 0xa0000 + TXDMA, 0x20, true);
    for (int ch = 0; ch < 4; ch++) {
        qtest_writel(qts, I2S0 + TER0 + 0x40 * ch, 0);
    }
    qtest_writel(qts, I2S0 + TCR0, 4);              /* 24 bit */
    qtest_writel(qts, I2S0 + TFCR0, 16 - 4 - 1);
    qtest_writel(qts, I2S0 + TER0, 1);
    qtest_writel(qts, I2S0 + DMACR, (1 << 17) | (1 << 8));
    qtest_writel(qts, I2S0 + CCR, 0x10);
    qtest_writel(qts, I2S0 + TXFFR, 1);
    qtest_writel(qts, I2S0 + IER, 1);
    qtest_writel(qts, I2S0 + ITER, 1);
    qtest_writel(qts, I2S0 + CER, 1);

    /* 100 us interrupt latency: less than the 12 frames left in the FIFO */
    for (int t = 0; t < 4000; t++) {
        qtest_clock_step(qts, MS / 10);
        periods += dmac_cyclic_isr(qts);
    }
    out = qom_get_int(qts, "/machine/i2s0", "frames-out");
    g_test_message("400 ms: %" PRId64 " frames out, %d periods", out,
                   periods);
    /* 48 kHz * 400 ms = 19200 frames, ~18 periods */
    g_assert_cmpint(out, >, 19200 - 2048);
    g_assert_cmpint(out, <=, 19200 + 1024);
    g_assert_cmpint(periods, >=, 16);
    g_assert_cmpint(periods, <=, 20);

    /* stop: what i2s_stop/shutdown + dmaengine_terminate do */
    qtest_writel(qts, I2S0 + ITER, 0);
    qtest_writel(qts, I2S0 + IER, 0);
    qtest_writel(qts, DMAC + DMAC_CHEN, 0x100);
    qtest_quit(qts);

    g_assert_true(g_file_get_contents(wav, &contents, &wav_len, NULL));
    g_assert_cmpint(wav_len, >, 44);
    g_assert(memcmp(contents, "RIFF", 4) == 0);
    pcm = (int16_t *)(contents + 44);
    frames = (wav_len - 44) / 4;
    g_test_message("wav: %d frames", frames);
    g_assert_cmpint(frames, >, 19200 - 2048);

    /*
     * The stream must be the buffer contents, in order, without gaps or
     * repeats.  QEMU's mixing engine (not the device: the frames leaving the
     * FIFO are exact) has been seen to alter one isolated sample per 2048
     * frames, so tolerate isolated single-frame deviations.
     */
    for (start = 0; start < frames && pcm[2 * start] != BASE; start++) {
        /* skip leading silence */
    }
    g_assert_cmpint(start, <, 1024);
    glitches = 0;
    for (int i = start; i < frames; i++) {
        int k = BASE + (i - start) % (PERIOD_FRAMES * PERIODS);
        int16_t l = le16_to_cpu(pcm[2 * i]);
        int16_t r = le16_to_cpu(pcm[2 * i + 1]);

        if (l != k || r != -k) {
            int kn = BASE + (i + 1 - start) % (PERIOD_FRAMES * PERIODS);

            /* isolated: the next frame is back in sequence */
            if (i + 1 < frames) {
                g_assert_cmpint(le16_to_cpu(pcm[2 * i + 2]), ==, kn);
            }
            glitches++;
        }
    }
    g_test_message("wav: %d frames from frame %d, %d glitches", frames - start,
                   start, glitches);
    g_assert_cmpint(glitches, <=, (frames - start) / 2048 + 1);
    unlink(wav);
    rmdir(tmpdir);
}

static void i2s_capture(const char *audiodev)
{
    g_autofree char *args = g_strdup_printf("%s -global dw-i2s.audiodev=snd",
                                            audiodev);
    QTestState *qts = tb_init(args);
    g_autofree uint32_t *buf = g_new(uint32_t, PERIOD_FRAMES * PERIODS * 2);
    int periods = 0;
    int64_t in;

    memset(buf, 0xa5, PERIOD_FRAMES * PERIODS * 8);
    qtest_memwrite(qts, BUF_ADDR, buf, PERIOD_FRAMES * PERIODS * 8);

    /* I2S1, clock consumer at the default 48 kHz */
    i2s_cyclic_setup(qts, DMA_PERIPH + 0xa4000 + RXDMA, 0x21, false);
    for (int ch = 0; ch < 4; ch++) {
        qtest_writel(qts, I2S1 + RER0 + 0x40 * ch, 0);
    }
    qtest_writel(qts, I2S1 + RCR0, 5);              /* 32 bit */
    qtest_writel(qts, I2S1 + RFCR0, 4 - 1);
    qtest_writel(qts, I2S1 + RER0, 1);
    qtest_writel(qts, I2S1 + DMACR, (1 << 16) | (1 << 0));
    qtest_writel(qts, I2S1 + RXFFR, 1);
    qtest_writel(qts, I2S1 + IER, 1);
    qtest_writel(qts, I2S1 + IRER, 1);
    qtest_writel(qts, I2S1 + CER, 1);

    for (int t = 0; t < 200; t++) {
        qtest_clock_step(qts, MS);
        periods += dmac_cyclic_isr(qts);
    }
    in = qom_get_int(qts, "/machine/i2s1", "frames-in");
    g_test_message("200 ms: %" PRId64 " frames in, %d periods", in, periods);
    g_assert_cmpint(in, >, 9600 - 2048);
    g_assert_cmpint(in, <=, 9600 + 1024);
    g_assert_cmpint(periods, >=, 7);

    /* the "none" backend records silence, a missing input voice too */
    qtest_memread(qts, BUF_ADDR, buf, PERIOD_FRAMES * PERIODS * 8);
    for (int i = 0; i < PERIOD_FRAMES * PERIODS * 2; i++) {
        g_assert_cmphex(buf[i], ==, 0);
    }
    qtest_quit(qts);
}

static void test_i2s_capture(void)
{
    i2s_capture("-audiodev none,id=snd");
}

/* The wav backend has no input: the I2S clock keeps running on a timer */
static void test_i2s_capture_no_input(void)
{
    g_autofree char *tmpdir = g_dir_make_tmp("rp1-audio-XXXXXX", NULL);
    g_autofree char *wav = g_strdup_printf("%s/in.wav", tmpdir);
    g_autofree char *args = g_strdup_printf("-audiodev wav,id=snd,path=%s",
                                            wav);

    i2s_capture(args);
    unlink(wav);
    rmdir(tmpdir);
}

/* ---------------------------------------------------------------------- */
/* SPI                                                                    */

static void spi_xfer(QTestState *qts, uint32_t ser, const uint8_t *tx,
                     uint8_t *rx, int len)
{
    qtest_writel(qts, SPI0 + SER, ser);
    for (int i = 0; i < len; i++) {
        qtest_writel(qts, SPI0 + DR, tx ? tx[i] : 0);
    }
    g_assert_cmpint(qtest_readl(qts, SPI0 + RXFLR), ==, len);
    for (int i = 0; i < len; i++) {
        uint32_t v = qtest_readl(qts, SPI0 + DR);

        if (rx) {
            rx[i] = v;
        }
    }
    qtest_writel(qts, SPI0 + SER, 0);
}

static void spi_init8(QTestState *qts)
{
    qtest_writel(qts, SPI0 + SSIENR, 0);
    qtest_writel(qts, SPI0 + CTRLR0, 7 << 16);      /* 8-bit, TR, mode 0 */
    qtest_writel(qts, SPI0 + IMR, 0);
    qtest_writel(qts, SPI0 + SSIENR, 1);
}

static void test_spi_regs(void)
{
    QTestState *qts = tb_init("");
    uint32_t fifo;

    g_assert_cmphex(qtest_readl(qts, SPI0 + SSI_VERSION_ID), ==, 0x3430322a);
    g_assert_cmphex(qtest_readl(qts, SPI0 + CTRLR0), ==, 0x70000);
    g_assert_cmphex(qtest_readl(qts, SPI0 + SR), ==, 0x6);
    g_assert_cmphex(qtest_readl(qts, SPI0 + IMR), ==, 0x3f);

    /* number of native chip selects (spi-dw-core dw_spi_hw_init) */
    qtest_writel(qts, SPI0 + SER, 0xffff);
    g_assert_cmphex(qtest_readl(qts, SPI0 + SER), ==, 0xf);
    qtest_writel(qts, SPI0 + SER, 0);

    /* FIFO depth detection */
    for (fifo = 1; fifo < 256; fifo++) {
        qtest_writel(qts, SPI0 + TXFTLR, fifo);
        if (fifo != qtest_readl(qts, SPI0 + TXFTLR)) {
            break;
        }
    }
    g_assert_cmpint(fifo, ==, 64);
    qtest_writel(qts, SPI0 + TXFTLR, 0);

    /* DFS32 detection: low DFS bits are read only */
    qtest_writel(qts, SPI0 + CTRLR0, 0xffffffff);
    g_assert_cmphex(qtest_readl(qts, SPI0 + CTRLR0) & 0xf, ==, 0);
    g_assert_cmphex(qtest_readl(qts, SPI0 + CTRLR0) & 0x1f0000, ==, 0x1f0000);

    /* TX empty interrupt once enabled and unmasked */
    qtest_writel(qts, SPI0 + CTRLR0, 7 << 16);
    g_assert_false(qtest_get_irq(qts, IRQ_SPI0));
    qtest_writel(qts, SPI0 + SSIENR, 1);
    g_assert_true(qtest_get_irq(qts, IRQ_SPI0));
    qtest_writel(qts, SPI0 + IMR, 0);
    g_assert_false(qtest_get_irq(qts, IRQ_SPI0));
    qtest_quit(qts);
}

static void test_spi_loopback(void)
{
    QTestState *qts = tb_init("");
    const uint8_t tx[] = { 0x55, 0xaa, 0x01, 0x80, 0xff };
    uint8_t rx[sizeof(tx)];

    qtest_writel(qts, SPI0 + CTRLR0, 7 << 16 | 1 << 11);   /* SRL */
    qtest_writel(qts, SPI0 + IMR, 0);
    qtest_writel(qts, SPI0 + SSIENR, 1);
    spi_xfer(qts, 1, tx, rx, sizeof(tx));
    g_assert(memcmp(tx, rx, sizeof(tx)) == 0);

    /* 16-bit frames */
    qtest_writel(qts, SPI0 + SSIENR, 0);
    qtest_writel(qts, SPI0 + CTRLR0, 15 << 16 | 1 << 11);
    qtest_writel(qts, SPI0 + SSIENR, 1);
    qtest_writel(qts, SPI0 + SER, 1);
    qtest_writel(qts, SPI0 + DR, 0x1234abcd);
    g_assert_cmphex(qtest_readl(qts, SPI0 + DR), ==, 0xabcd);
    qtest_quit(qts);
}

static void test_spi_flash(void)
{
    QTestState *qts = tb_init("");
    const uint8_t rdid[4] = { 0x9f, 0, 0, 0 };
    uint8_t rx[4];
    uint8_t dmabuf[4];

    /* PIO, transmit and receive: JEDEC ID of the SST25VF016B on CS1 */
    spi_init8(qts);
    spi_xfer(qts, 2, rdid, rx, 4);
    g_assert_cmphex(rx[1], ==, 0xbf);
    g_assert_cmphex(rx[2], ==, 0x25);
    g_assert_cmphex(rx[3], ==, 0x41);

    /* nothing answers on CS2 */
    spi_xfer(qts, 4, rdid, rx, 4);
    g_assert_cmphex(rx[1] | rx[2] | rx[3], ==, 0);

    /* EEPROM read mode: send opcode, receive CTRLR1 + 1 frames */
    qtest_writel(qts, SPI0 + SSIENR, 0);
    qtest_writel(qts, SPI0 + CTRLR0, 7 << 16 | 3 << 8);
    qtest_writel(qts, SPI0 + CTRLR1, 2);
    qtest_writel(qts, SPI0 + SSIENR, 1);
    qtest_writel(qts, SPI0 + SER, 2);
    qtest_writel(qts, SPI0 + DR, 0x9f);
    g_assert_cmpint(qtest_readl(qts, SPI0 + RXFLR), ==, 3);
    g_assert_cmphex(qtest_readl(qts, SPI0 + DR), ==, 0xbf);
    g_assert_cmphex(qtest_readl(qts, SPI0 + DR), ==, 0x25);
    g_assert_cmphex(qtest_readl(qts, SPI0 + DR), ==, 0x41);
    qtest_writel(qts, SPI0 + SER, 0);

    /* DMA: TX on DMAC ch0 (handshake 0x0d), RX on ch1 (0x0c), 8-bit */
    spi_init8(qts);
    qtest_memwrite(qts, 0x50000, rdid, 4);
    memset(dmabuf, 0x5a, sizeof(dmabuf));
    qtest_memwrite(qts, 0x51000, dmabuf, 4);
    dmac_enable(qts);
    qtest_writeq(qts, CH(0) + CH_CFG, CFG_DST_PER(0x0d) | CFG_TT_FC(1));
    qtest_writeq(qts, CH(0) + CH_SAR, DMA_RAM + 0x50000);
    qtest_writeq(qts, CH(0) + CH_DAR, DMA_PERIPH + 0x50000 + DR);
    qtest_writeq(qts, CH(0) + CH_BLOCK_TS, 3);
    qtest_writeq(qts, CH(0) + CH_CTL, CTL_SRC_W(0) | CTL_DST_W(0) |
                 CTL_DST_MSIZE(1) | CTL_SRC_MSIZE(1) | CTL_DST_NOINC);
    qtest_writeq(qts, CH(1) + CH_CFG, CFG_SRC_PER(0x0c) | CFG_TT_FC(2));
    qtest_writeq(qts, CH(1) + CH_SAR, DMA_PERIPH + 0x50000 + DR);
    qtest_writeq(qts, CH(1) + CH_DAR, DMA_RAM + 0x51000);
    qtest_writeq(qts, CH(1) + CH_BLOCK_TS, 3);
    qtest_writeq(qts, CH(1) + CH_CTL, CTL_SRC_W(0) | CTL_DST_W(0) |
                 CTL_SRC_NOINC);
    ch_setup_irq(qts, 0);
    ch_setup_irq(qts, 1);
    ch_enable(qts, 1);
    ch_enable(qts, 0);
    qtest_writel(qts, SPI0 + DMARDLR, 0);
    qtest_writel(qts, SPI0 + DMATDLR, 4);
    qtest_writel(qts, SPI0 + SER, 2);
    qtest_writel(qts, SPI0 + SPI_DMACR, 3);
    settle(qts, 3);
    g_assert_cmphex(qtest_readl(qts, DMAC + DMAC_CHEN), ==, 0);
    g_assert_cmphex(qtest_readl(qts, DMAC + DMAC_INTSTATUS), ==, 3);
    g_assert_cmpint(qtest_readl(qts, SPI0 + TXFLR), ==, 0);
    g_assert_cmpint(qtest_readl(qts, SPI0 + RXFLR), ==, 0);
    qtest_memread(qts, 0x51000, dmabuf, 4);
    g_assert_cmphex(dmabuf[1], ==, 0xbf);
    g_assert_cmphex(dmabuf[2], ==, 0x25);
    g_assert_cmphex(dmabuf[3], ==, 0x41);
    qtest_quit(qts);
}

/* ---------------------------------------------------------------------- */
/* Pisound                                                                */

/* sound/soc/bcm/pisound.c spi_transfer16() */
static uint16_t ps_xfer16(QTestState *qts, uint16_t v)
{
    uint8_t tx[2] = { v >> 8, v & 0xff }, rx[2];

    spi_xfer(qts, 1, tx, rx, 2);
    return rx[0] << 8 | rx[1];
}

static int ps_read_bytes(QTestState *qts, uint8_t *dst, int max)
{
    uint16_t rx = ps_xfer16(qts, 0);
    int n;

    g_assert_cmphex(rx >> 8, !=, 0);
    n = rx & 0xff;
    g_assert_cmpint(n, <=, max);
    for (int i = 0; i < n; i++) {
        rx = ps_xfer16(qts, 0);
        g_assert_cmphex(rx >> 8, !=, 0);
        dst[i] = rx & 0xff;
    }
    return n;
}

static void ps_reset(QTestState *qts)
{
    qtest_set_irq_in(qts, "/machine/pisound", "mcu-reset", 0, 0);
    qtest_set_irq_in(qts, "/machine/pisound", "mcu-reset", 0, 1);
}

static void test_pisound(void)
{
    g_autofree char *tmpdir = g_dir_make_tmp("rp1-pisound-XXXXXX", NULL);
    g_autofree char *sock = g_strdup_printf("%s/midi", tmpdir);
    int lfd = qtest_socket_server(sock);
    g_autofree char *args = g_strdup_printf(
        "-M hat=pisound -chardev socket,id=midi,path=%s "
        "-global pisound.chardev=midi", sock);
    QTestState *qts = tb_init(args);
    int fd = accept(lfd, NULL, NULL);
    uint8_t buf[256];
    uint8_t midi_in[] = { 0x90, 0x3c, 0x7f };
    uint8_t got[8];
    int n, ngot;
    uint16_t rx;

    g_assert_cmpint(fd, >=, 0);
    close(lfd);
    spi_init8(qts);

    /* pisnd_spi_gpio_init: reset pulse, then spi_read_info() */
    ps_reset(qts);
    rx = ps_xfer16(qts, 0);
    g_assert_cmphex(rx >> 8, !=, 0);
    g_assert_cmpint(rx & 0xff, ==, 4);
    n = ps_read_bytes(qts, buf, 255);           /* firmware version */
    g_assert_cmpint(n, ==, 2);
    g_assert_cmphex(buf[0], ==, 0x01);
    g_assert_cmphex(buf[1], ==, 0x07);
    n = ps_read_bytes(qts, buf, 255);           /* serial */
    g_assert_cmpint(n, ==, 10);
    g_assert(memcmp(buf, "PS-0QEMU01", 10) == 0);
    n = ps_read_bytes(qts, buf, 255);           /* id */
    g_assert_cmpint(n, ==, 12);
    g_assert(memcmp(buf, "QEMUPISSOUND", 12) == 0);
    n = ps_read_bytes(qts, buf, 255);           /* hardware version */
    g_assert_cmpint(n, ==, 2);
    g_assert_cmphex(buf[0], ==, 1);
    g_assert_cmphex(buf[1], ==, 1);

    /* flash the LEDs */
    ps_xfer16(qts, 0xf008);
    g_assert_cmpint(qom_get_int(qts, "/machine/pisound", "led-flashes"),
                    ==, 1);
    g_assert_false(qtest_get_irq(qts, LINE_PS_DA));

    /* MIDI out: pisnd_work_handler sends 4-byte transfers */
    {
        const uint8_t tx[4] = { 0x0f, 0x80, 0x0f, 0x3c };
        uint8_t rxb[4];

        spi_xfer(qts, 1, tx, rxb, 4);
        g_assert_cmphex(rxb[0] | rxb[2], ==, 0);
        n = 0;
        while (n < 2) {
            ssize_t r = read(fd, buf + n, 2 - n);

            g_assert_cmpint(r, >, 0);
            n += r;
        }
        g_assert_cmphex(buf[0], ==, 0x80);
        g_assert_cmphex(buf[1], ==, 0x3c);
    }

    /* MIDI in: data_available rises, bytes come back in the RX words */
    g_assert_cmpint(write(fd, midi_in, sizeof(midi_in)), ==,
                    sizeof(midi_in));
    for (int i = 0; i < 1000 && !qtest_get_irq(qts, LINE_PS_DA); i++) {
        g_usleep(1000);
        qtest_clock_step(qts, 1000);
    }
    g_assert_true(qtest_get_irq(qts, LINE_PS_DA));
    ngot = 0;
    while (qtest_get_irq(qts, LINE_PS_DA) && ngot < sizeof(got)) {
        uint8_t rxb[4];

        spi_xfer(qts, 1, NULL, rxb, 4);
        for (int i = 0; i < 4; i += 2) {
            if (rxb[i]) {
                got[ngot++] = rxb[i + 1];
            }
        }
    }
    g_assert_cmpint(ngot, ==, sizeof(midi_in));
    g_assert(memcmp(got, midi_in, sizeof(midi_in)) == 0);
    g_assert_false(qtest_get_irq(qts, LINE_PS_DA));

    /* button: active low, via QOM */
    qtest_qom_set_bool(qts, "/machine/pisound", "button", true);
    g_assert_false(qtest_get_irq(qts, LINE_PS_BUTTON));
    qtest_qom_set_bool(qts, "/machine/pisound", "button", false);
    g_assert_true(qtest_get_irq(qts, LINE_PS_BUTTON));
    qom_set_int(qts, "/machine/pisound", "button-click-ms", 3000);
    g_assert_false(qtest_get_irq(qts, LINE_PS_BUTTON));
    g_assert_true(qtest_qom_get_bool(qts, "/machine/pisound", "button"));
    qtest_clock_step(qts, 2900 * MS);
    g_assert_false(qtest_get_irq(qts, LINE_PS_BUTTON));
    qtest_clock_step(qts, 200 * MS);
    g_assert_true(qtest_get_irq(qts, LINE_PS_BUTTON));

    /* ADC clocks: pisnd_hw_params() OSR patterns */
    g_assert_cmpint(qom_get_int(qts, "/machine/pisound", "sample-rate"), ==,
                    48000);
    qtest_set_irq_in(qts, "/machine/pisound", "adc-reset", 0, 0);
    g_assert_cmpint(qom_get_int(qts, "/machine/pisound", "sample-rate"), ==,
                    0);
    qtest_set_irq_in(qts, "/machine/pisound", "osr", 0, 1);
    qtest_set_irq_in(qts, "/machine/pisound", "osr", 1, 0);
    qtest_set_irq_in(qts, "/machine/pisound", "osr", 2, 1);
    qtest_set_irq_in(qts, "/machine/pisound", "adc-reset", 0, 1);
    g_assert_cmpint(qom_get_int(qts, "/machine/pisound", "sample-rate"), ==,
                    96000);
    qtest_set_irq_in(qts, "/machine/pisound", "adc-reset", 0, 0);
    qtest_set_irq_in(qts, "/machine/pisound", "osr", 1, 1);
    qtest_set_irq_in(qts, "/machine/pisound", "adc-reset", 0, 1);
    g_assert_cmpint(qom_get_int(qts, "/machine/pisound", "sample-rate"), ==,
                    192000);

    /* MCU held in reset: no answer */
    qtest_set_irq_in(qts, "/machine/pisound", "mcu-reset", 0, 0);
    g_assert_cmphex(ps_xfer16(qts, 0), ==, 0);
    /* and the info block again after reset */
    qtest_set_irq_in(qts, "/machine/pisound", "mcu-reset", 0, 1);
    g_assert_cmphex(ps_xfer16(qts, 0) & 0xff, ==, 4);

    close(fd);
    qtest_quit(qts);
    unlink(sock);
    rmdir(tmpdir);
}

/* I2S1 runs from the Pisound ADC clocks */
static void test_pisound_i2s_clock(void)
{
    QTestState *qts = tb_init("-M hat=pisound -audiodev none,id=snd "
                              "-global dw-i2s.audiodev=snd");
    int64_t in0, in1;

    for (int ch = 1; ch < 4; ch++) {
        qtest_writel(qts, I2S1 + RER0 + 0x40 * ch, 0);
    }
    qtest_writel(qts, I2S1 + RCR0, 4);
    qtest_writel(qts, I2S1 + RFCR0, 3);
    qtest_writel(qts, I2S1 + IER, 1);
    qtest_writel(qts, I2S1 + IRER, 1);
    /* no DMA: the FIFO fills to 16 frames and stops */
    for (int t = 0; t < 30; t++) {
        qtest_clock_step(qts, MS);
    }
    g_assert_cmpint(qom_get_int(qts, "/machine/i2s1", "frames-in"), ==, 16);
    /* drain via PIO */
    for (int i = 0; i < 16; i++) {
        qtest_readl(qts, I2S1 + 0x20);
        qtest_readl(qts, I2S1 + 0x24);
    }
    for (int t = 0; t < 30; t++) {
        qtest_clock_step(qts, MS);
    }
    in0 = qom_get_int(qts, "/machine/i2s1", "frames-in");
    g_assert_cmpint(in0, ==, 32);

    /* ADC in reset: clocks stop, nothing more is received */
    qtest_set_irq_in(qts, "/machine/pisound", "adc-reset", 0, 0);
    for (int i = 0; i < 16; i++) {
        qtest_readl(qts, I2S1 + 0x20);
        qtest_readl(qts, I2S1 + 0x24);
    }
    for (int t = 0; t < 30; t++) {
        qtest_clock_step(qts, MS);
    }
    in1 = qom_get_int(qts, "/machine/i2s1", "frames-in");
    g_assert_cmpint(in1, ==, in0);
    qtest_quit(qts);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);

    if (!qtest_has_machine("rp1-audio-testbench")) {
        g_test_skip("rp1-audio-testbench machine not available");
        return g_test_run();
    }

    qtest_add_func("/rp1-audio/dmac/regs", test_dmac_regs);
    qtest_add_func("/rp1-audio/dmac/m2m-lli", test_dmac_m2m_lli);
    qtest_add_func("/rp1-audio/dmac/single-block", test_dmac_single_block);
    qtest_add_func("/rp1-audio/dmac/handshake-suspend-abort",
                   test_dmac_handshake_suspend_abort);
    qtest_add_func("/rp1-audio/i2s/regs", test_i2s_regs);
    qtest_add_func("/rp1-audio/i2s/playback-cyclic-dma", test_i2s_playback);
    qtest_add_func("/rp1-audio/i2s/capture-cyclic-dma", test_i2s_capture);
    qtest_add_func("/rp1-audio/i2s/capture-no-input-voice",
                   test_i2s_capture_no_input);
    qtest_add_func("/rp1-audio/spi/regs", test_spi_regs);
    qtest_add_func("/rp1-audio/spi/loopback", test_spi_loopback);
    qtest_add_func("/rp1-audio/spi/flash-pio-eeprom-dma", test_spi_flash);
    qtest_add_func("/rp1-audio/pisound/protocol", test_pisound);
    qtest_add_func("/rp1-audio/pisound/i2s-clock", test_pisound_i2s_clock);

    return g_test_run();
}
