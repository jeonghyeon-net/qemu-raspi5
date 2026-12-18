/*
 * Raspberry Pi RP1 PIO block, and the RP1 firmware's PIO services
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * RP1 has one PIO instance like an RP2040 PIO (instruction set version 0):
 * four state machines, 32 instruction slots, 8 IRQ flags, 8-deep FIFOs
 * (16 when joined) and 28 pins mapped to GPIO0..27 (function 7). Its
 * control registers are only visible to RP1's own Cortex-M3 (at
 * 0xf0000000, layout as in raspberrypi/utils piolib
 * hardware/regs/proc_pio.h); Linux reaches the block through the RP1
 * firmware mailbox (drivers/misc/rp1-pio.c, op list in rp1-fw-pio.h),
 * which this file answers, and moves FIFO data with the RP1 DMA through
 * the host window at RP1 0x178000 (TX0..3 at 0x00..0x0c, RX0..3 at
 * 0x10..0x1c). DMA requests follow SMx_DMACTRL_TX/RX: a TX request while
 * the TX FIFO holds no more than THRESHOLD words, an RX request while the
 * RX FIFO holds at least THRESHOLD words.
 *
 * Execution runs against QEMU_CLOCK_VIRTUAL with the 200 MHz clk_sys and
 * the fractional clock dividers: each state machine has the time of its
 * next tick; a timer catches the machines up to the present at least
 * every RP1_PIO_QUANTUM_NS while one is runnable. A stalled machine
 * sleeps until something it may be waiting for changes (FIFOs, IRQ
 * flags, GPIO inputs, configuration). Pin and FIFO effects therefore
 * happen in bursts, in instruction order, at most one quantum late.
 *
 * Busy loops are accelerated without changing the result: when a machine
 * comes back to the same loop head with nothing changed but the loop
 * counter (X or Y) decremented by one, or with nothing changed at all,
 * and no pin, FIFO, IRQ or EXEC activity happened in between, the
 * iterations that must behave the same (counter values that are not 0
 * and not equal to the other scratch register) are skipped in one go.
 * This keeps e.g. the pwm-pio program (3 instructions per count at
 * 200 MHz) cheap while every edge it makes still reaches the GPIO pads.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/bitops.h"
#include "qemu/host-utils.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "hw/misc/rp1_pio.h"
#include "trace.h"

#define SUB                     256     /* time unit: 1/256 PIO cycle */
#define RP1_PIO_QUANTUM_NS      20000
#define RP1_PIO_EXACT_NS        2000
#define RP1_PIO_RUN_BUDGET      400000  /* instructions per catch-up */
#define RP1_PIO_FW_WAIT_NS      200000  /* blocking put/get/exec */
#define RP1_PIO_AHEAD           (RP1_PIO_CLOCK_HZ * SUB / 10) /* 100 ms */
#define PIN_MASK                MAKE_64BIT_MASK(0, RP1_PIO_NUM_PINS)

enum { TX, RX };

/* Firmware ops (drivers/misc/rp1-fw-pio.h) */
enum {
    PIO_CAN_ADD_PROGRAM, PIO_ADD_PROGRAM, PIO_REMOVE_PROGRAM,
    PIO_CLEAR_INSTR_MEM, PIO_SM_CLAIM, PIO_SM_UNCLAIM, PIO_SM_IS_CLAIMED,
    PIO_SM_INIT, PIO_SM_SET_CONFIG, PIO_SM_EXEC, PIO_SM_CLEAR_FIFOS,
    PIO_SM_SET_CLKDIV, PIO_SM_SET_PINS, PIO_SM_SET_PINDIRS,
    PIO_SM_SET_ENABLED, PIO_SM_RESTART, PIO_SM_CLKDIV_RESTART,
    PIO_SM_ENABLE_SYNC, PIO_SM_PUT, PIO_SM_GET, PIO_SM_SET_DMACTRL,
    GPIO_INIT, GPIO_SET_FUNCTION, GPIO_SET_PULLS, GPIO_SET_OUTOVER,
    GPIO_SET_INOVER, GPIO_SET_OEOVER, GPIO_SET_INPUT_ENABLED,
    GPIO_SET_DRIVE_STRENGTH, READ_HW, WRITE_HW, PIO_SM_FIFO_STATE,
    PIO_SM_DRAIN_TX, PIO_SM_GET_FLAGS, PIO_SM_GET_DMACTRL,
    PIO_SET_IRQN_SOURCE_MASK_ENABLED, PIO_INTERRUPT_GET,
    PIO_INTERRUPT_CLEAR,
};

/* Linux errno values the firmware returns */
#define FW_EAGAIN   11
#define FW_EBUSY    16
#define FW_EINVAL   22
#define FW_ENOSPC   28

/* M3 view of the control registers */
#define PIO_M3_BASE             0xf0000000u
#define R_CTRL                  0x000
#define R_FSTAT                 0x004
#define R_FDEBUG                0x008
#define R_FLEVEL                0x00c
#define R_FLEVEL2               0x010
#define R_TXF0                  0x014
#define R_RXF0                  0x024
#define R_IRQ                   0x034
#define R_IRQ_FORCE             0x038
#define R_INPUT_SYNC_BYPASS     0x03c
#define R_DBG_PADOUT            0x040
#define R_DBG_PADOE             0x044
#define R_DBG_CFGINFO           0x048
#define R_INSTR_MEM0            0x04c
#define R_SM0                   0x0cc
#define R_SM_STRIDE             0x020
#define R_INTR                  0x14c
#define R_IRQ_INTE(i)           (0x150 + (i) * 0xc)
#define R_IRQ_INTF(i)           (0x154 + (i) * 0xc)
#define R_IRQ_INTS(i)           (0x158 + (i) * 0xc)
#define R_END                   0x168

/* per-SM register offsets */
#define SM_CLKDIV               0x00
#define SM_EXECCTRL             0x04
#define SM_SHIFTCTRL            0x08
#define SM_ADDR                 0x0c
#define SM_INSTR                0x10
#define SM_PINCTRL              0x14
#define SM_DMACTRL_TX           0x18
#define SM_DMACTRL_RX           0x1c

#define EXEC_STALLED            BIT(31)
#define EXEC_SIDE_EN            BIT(30)
#define EXEC_SIDE_PINDIR        BIT(29)
#define EXEC_INLINE_OUT_EN      BIT(18)
#define SHIFT_AUTOPUSH          BIT(16)
#define SHIFT_AUTOPULL          BIT(17)
#define SHIFT_IN_RIGHT          BIT(18)
#define SHIFT_OUT_RIGHT         BIT(19)
#define SHIFT_FJOIN_TX          BIT(30)
#define SHIFT_FJOIN_RX          BIT(31)
#define DMACTRL_DREQ_EN         BIT(31)

#define CLKDIV_RESET            0x00010000
#define EXECCTRL_RESET          0x0001f000
#define SHIFTCTRL_RESET         0x000c0000
#define PINCTRL_RESET           0x14000000
#define DMACTRL_RESET           0x00000104

/* FDEBUG fields, << sm */
#define FDEBUG_RXSTALL          0
#define FDEBUG_RXUNDER          8
#define FDEBUG_TXOVER           16
#define FDEBUG_TXSTALL          24

/* pio_sm_flags of the firmware interface */
#define FLAG_TXSTALL            1
#define FLAG_RXSTALL            2
#define FLAG_TXOVER             4
#define FLAG_RXUNDER            8

/* RP1 GPIO register bits the firmware's gpio services touch */
#define GPIO_CTRL_FUNCSEL       0x1f
#define GPIO_CTRL_OUTOVER_SHIFT 12
#define GPIO_CTRL_OEOVER_SHIFT  14
#define GPIO_CTRL_INOVER_SHIFT  16
#define GPIO_PAD_PDE            BIT(2)
#define GPIO_PAD_PUE            BIT(3)
#define GPIO_PAD_DRIVE_SHIFT    4
#define GPIO_PAD_IE             BIT(6)
#define GPIO_PAD_OD             BIT(7)

enum { STEP_DONE, STEP_STALL };

static int64_t pio_now(void)
{
    return muldiv64(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), SUB, 5);
}

static int64_t pio_sub_to_ns(int64_t t)
{
    return (t * 5 + SUB - 1) / SUB;
}

static bool sm_enabled(RP1PIOState *s, int n)
{
    return s->ctrl & BIT(n);
}

static int64_t sm_div(RP1PIOSM *sm)
{
    uint32_t i = sm->clkdiv >> 16;

    return i ? (int64_t)i * SUB + ((sm->clkdiv >> 8) & 0xff)
             : 65536LL * SUB;
}

/* Move the next tick of @sm to the first tick boundary at or after @t */
static void sm_align(RP1PIOSM *sm, int64_t t)
{
    if (sm->next < t) {
        int64_t d = sm_div(sm);

        sm->next += (t - sm->next + d - 1) / d * d;
    }
}

/*
 * FIFOs
 */

static unsigned fifo_cap(RP1PIOSM *sm, int dir)
{
    bool jtx = sm->shiftctrl & SHIFT_FJOIN_TX;
    bool jrx = sm->shiftctrl & SHIFT_FJOIN_RX;

    if (dir == TX) {
        return jtx ? 2 * RP1_PIO_FIFO_DEPTH : jrx ? 0 : RP1_PIO_FIFO_DEPTH;
    }
    return jrx ? 2 * RP1_PIO_FIFO_DEPTH : jtx ? 0 : RP1_PIO_FIFO_DEPTH;
}

static bool fifo_full(RP1PIOSM *sm, int dir)
{
    return sm->fifo_level[dir] >= fifo_cap(sm, dir);
}

static bool fifo_empty(RP1PIOSM *sm, int dir)
{
    return sm->fifo_level[dir] == 0;
}

static void fifo_push(RP1PIOSM *sm, int dir, uint32_t v)
{
    unsigned idx = (sm->fifo_rd[dir] + sm->fifo_level[dir]) %
                   (2 * RP1_PIO_FIFO_DEPTH);

    sm->fifo[dir][idx] = v;
    sm->fifo_level[dir]++;
}

static uint32_t fifo_pop(RP1PIOSM *sm, int dir)
{
    uint32_t v = sm->fifo[dir][sm->fifo_rd[dir]];

    sm->fifo_rd[dir] = (sm->fifo_rd[dir] + 1) % (2 * RP1_PIO_FIFO_DEPTH);
    sm->fifo_level[dir]--;
    return v;
}

static void fifo_flush(RP1PIOSM *sm)
{
    sm->fifo_level[TX] = sm->fifo_level[RX] = 0;
    sm->fifo_rd[TX] = sm->fifo_rd[RX] = 0;
}

/*
 * Interrupts and DMA requests
 */

static uint32_t pio_intr(RP1PIOState *s)
{
    uint32_t intr = (s->irq_flags & 0xf) << 8;

    for (int n = 0; n < RP1_PIO_NUM_SM; n++) {
        if (!fifo_empty(&s->sm[n], RX)) {
            intr |= BIT(n);
        }
        if (!fifo_full(&s->sm[n], TX)) {
            intr |= BIT(4 + n);
        }
    }
    return intr;
}

static uint32_t pio_ints(RP1PIOState *s, int i)
{
    return (pio_intr(s) & s->inte[i]) | s->intf[i];
}

static void pio_update(RP1PIOState *s)
{
    for (int i = 0; i < RP1_PIO_NUM_IRQ_LINES; i++) {
        qemu_set_irq(s->irq[i], pio_ints(s, i) != 0);
    }
    for (int n = 0; n < RP1_PIO_NUM_SM; n++) {
        RP1PIOSM *sm = &s->sm[n];
        uint32_t tc = sm->dmactrl[TX], rc = sm->dmactrl[RX];
        bool tx = (tc & DMACTRL_DREQ_EN) && fifo_cap(sm, TX) &&
                  sm->fifo_level[TX] <= (tc & 0x1f);
        bool rx = (rc & DMACTRL_DREQ_EN) && fifo_cap(sm, RX) &&
                  sm->fifo_level[RX] >= MAX(rc & 0x1f, 1);
        /* the tail of a transfer, less than a burst, moves word by word */
        bool tx1 = (tc & DMACTRL_DREQ_EN) && !fifo_full(sm, TX);
        bool rx1 = (rc & DMACTRL_DREQ_EN) && !fifo_empty(sm, RX);
        uint32_t lv = (tx << (2 * n)) | (rx << (2 * n + 1));
        uint32_t lv1 = (tx1 << (2 * n)) | (rx1 << (2 * n + 1));
        uint32_t m = 3u << (2 * n);

        if ((s->dreq_single_level & m) != lv1) {
            s->dreq_single_level = (s->dreq_single_level & ~m) | lv1;
            qemu_set_irq(s->dreq_single[2 * n], tx1);
            qemu_set_irq(s->dreq_single[2 * n + 1], rx1);
        }
        if ((s->dreq_level & m) != lv) {
            s->dreq_level = (s->dreq_level & ~m) | lv;
            qemu_set_irq(s->dreq[2 * n], tx);
            qemu_set_irq(s->dreq[2 * n + 1], rx);
        }
    }
}

/*
 * Pins
 */

static uint32_t pio_inputs(RP1PIOState *s)
{
    return s->gpio ? rp1_gpio_get_input(s->gpio) & PIN_MASK : 0;
}

static void pio_drive_pins(RP1PIOState *s)
{
    /* when the state machines run, at the virtual time of the change */
    trace_rp1_pio_pins(s->running ? pio_sub_to_ns(s->t_exec) :
                       qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL),
                       s->pad_out, s->pad_oe);
    if (s->gpio) {
        rp1_gpio_set_peri(s->gpio, RP1_GPIO_FUNC_PIO, PIN_MASK,
                          s->pad_out, s->pad_oe);
    }
}

/* Write @count bits of @val to pins @base.. (values or directions) */
static void sm_write_pins(RP1PIOState *s, RP1PIOSM *sm, unsigned base,
                          unsigned count, uint32_t val, bool dirs)
{
    uint32_t *latch = dirs ? &s->pad_oe : &s->pad_out;
    uint32_t mask = count >= 32 ? ~0u : MAKE_64BIT_MASK(0, count);
    uint32_t nv;

    mask = rol32(mask, base & 31);
    val = rol32(val, base & 31);
    nv = (*latch & ~mask) | (val & mask);
    if (nv != *latch) {
        *latch = nv;
        sm->loop_dirty = true;
        pio_drive_pins(s);
    }
}

/*
 * State machine execution
 */

static void pio_wake_all(RP1PIOState *s, int64_t t)
{
    for (int n = 0; n < RP1_PIO_NUM_SM; n++) {
        RP1PIOSM *sm = &s->sm[n];

        if (sm->blocked) {
            sm->blocked = false;
            sm->loop_dirty = true;
            sm_align(sm, t);
        }
    }
}

static unsigned push_thresh(RP1PIOSM *sm)
{
    unsigned t = extract32(sm->shiftctrl, 20, 5);

    return t ? t : 32;
}

static unsigned pull_thresh(RP1PIOSM *sm)
{
    unsigned t = extract32(sm->shiftctrl, 25, 5);

    return t ? t : 32;
}

static int sm_irq_index(int n, unsigned idx)
{
    if (idx & 0x10) {
        return (idx & 4) | ((idx + n) & 3);
    }
    return idx & 7;
}

static void pio_set_irq_flags(RP1PIOState *s, uint32_t flags)
{
    if (flags != s->irq_flags) {
        s->irq_flags = flags & 0xff;
        for (int n = 0; n < RP1_PIO_NUM_SM; n++) {
            s->sm[n].loop_dirty = true;
        }
    }
}

/* Push the ISR to the RX FIFO; false if it is full */
static bool sm_push(RP1PIOState *s, int n)
{
    RP1PIOSM *sm = &s->sm[n];

    sm->loop_ext = true;
    if (fifo_full(sm, RX)) {
        return false;
    }
    fifo_push(sm, RX, sm->isr);
    sm->isr = 0;
    sm->isr_count = 0;
    sm->loop_dirty = true;
    return true;
}

static bool sm_pull(RP1PIOState *s, int n)
{
    RP1PIOSM *sm = &s->sm[n];

    sm->loop_ext = true;
    if (fifo_empty(sm, TX)) {
        return false;
    }
    sm->osr = fifo_pop(sm, TX);
    sm->osr_count = 0;
    sm->loop_dirty = true;
    return true;
}

static uint32_t sm_shift_out(RP1PIOSM *sm, unsigned bits)
{
    uint32_t v;

    if (bits >= 32) {
        v = sm->osr;
        sm->osr = 0;
    } else if (sm->shiftctrl & SHIFT_OUT_RIGHT) {
        v = sm->osr & MAKE_64BIT_MASK(0, bits);
        sm->osr >>= bits;
    } else {
        v = sm->osr >> (32 - bits);
        sm->osr <<= bits;
    }
    sm->osr_count = MIN(sm->osr_count + bits, 32);
    return v;
}

static void sm_shift_in(RP1PIOSM *sm, uint32_t v, unsigned bits)
{
    if (bits >= 32) {
        sm->isr = v;
    } else {
        v &= MAKE_64BIT_MASK(0, bits);
        if (sm->shiftctrl & SHIFT_IN_RIGHT) {
            sm->isr = (sm->isr >> bits) | (v << (32 - bits));
        } else {
            sm->isr = (sm->isr << bits) | v;
        }
    }
    sm->isr_count = MIN(sm->isr_count + bits, 32);
}

static uint32_t sm_in_pins(RP1PIOState *s, RP1PIOSM *sm)
{
    sm->loop_ext = true;
    return ror32(pio_inputs(s), extract32(sm->pinctrl, 15, 5));
}

static bool sm_gpio(RP1PIOState *s, RP1PIOSM *sm, unsigned pin)
{
    sm->loop_ext = true;
    return (pio_inputs(s) >> (pin & 31)) & 1;
}

static uint32_t sm_status(RP1PIOSM *sm)
{
    sm->loop_ext = true;
    unsigned n = extract32(sm->execctrl, 0, 5);
    unsigned level = sm->fifo_level[(sm->execctrl & BIT(5)) ? RX : TX];

    return level < n ? ~0u : 0;
}

static void sm_out_pins(RP1PIOState *s, RP1PIOSM *sm, uint32_t data,
                        bool dirs)
{
    unsigned count = extract32(sm->pinctrl, 20, 6);

    if ((sm->execctrl & EXEC_INLINE_OUT_EN) &&
        !((data >> extract32(sm->execctrl, 19, 5)) & 1)) {
        return;
    }
    sm_write_pins(s, sm, extract32(sm->pinctrl, 0, 5), count ? count : 32,
                  data, dirs);
}

/*
 * Execute @ins on SM @n. Returns STEP_STALL if it must be retried; sets
 * *jump if it changed the PC and *exec if it latched an EXEC.
 */
static int sm_exec(RP1PIOState *s, int n, uint16_t ins, bool *jump,
                   bool *exec)
{
    RP1PIOSM *sm = &s->sm[n];
    unsigned op = ins >> 13;
    unsigned a = extract32(ins, 5, 3);      /* condition/source/dest */
    unsigned b = extract32(ins, 0, 5);      /* address/index/count/data */
    unsigned bits = b ? b : 32;
    uint32_t v = 0;
    bool cond;

    switch (op) {
    case 0: /* JMP */
        switch (a) {
        case 0:
            cond = true;
            break;
        case 1:
            cond = sm->x == 0;
            break;
        case 2:
            cond = sm->x != 0;
            sm->x--;
            break;
        case 3:
            cond = sm->y == 0;
            break;
        case 4:
            cond = sm->y != 0;
            sm->y--;
            break;
        case 5:
            cond = sm->x != sm->y;
            break;
        case 6:
            cond = sm_gpio(s, sm, extract32(sm->execctrl, 24, 5));
            break;
        default:
            cond = sm->osr_count < pull_thresh(sm);
            break;
        }
        if (cond) {
            sm->pc = b;
            *jump = true;
        }
        return STEP_DONE;

    case 1: { /* WAIT */
        bool pol = ins & 0x80;
        unsigned src = extract32(ins, 5, 2);

        switch (src) {
        case 0:
            cond = sm_gpio(s, sm, b) == pol;
            break;
        case 1:
            cond = sm_gpio(s, sm, extract32(sm->pinctrl, 15, 5) + b) == pol;
            break;
        case 2: {
            uint32_t bit = BIT(sm_irq_index(n, b));

            sm->loop_ext = true;
            cond = !!(s->irq_flags & bit) == pol;
            if (cond && pol) {
                pio_set_irq_flags(s, s->irq_flags & ~bit);
            }
            break;
        }
        default:
            qemu_log_mask(LOG_GUEST_ERROR, "rp1-pio: reserved WAIT source\n");
            cond = true;
            break;
        }
        return cond ? STEP_DONE : STEP_STALL;
    }

    case 2: /* IN */
        if ((sm->shiftctrl & SHIFT_AUTOPUSH) &&
            sm->isr_count >= push_thresh(sm)) {
            if (!sm_push(s, n)) {
                s->fdebug |= BIT(FDEBUG_RXSTALL + n);
                return STEP_STALL;
            }
        }
        switch (a) {
        case 0:
            v = sm_in_pins(s, sm);
            break;
        case 1:
            v = sm->x;
            break;
        case 2:
            v = sm->y;
            break;
        case 6:
            v = sm->isr;
            break;
        case 7:
            v = sm->osr;
            break;
        default:
            v = 0;
            break;
        }
        sm_shift_in(sm, v, bits);
        if ((sm->shiftctrl & SHIFT_AUTOPUSH) &&
            sm->isr_count >= push_thresh(sm)) {
            sm_push(s, n);
        }
        return STEP_DONE;

    case 3: /* OUT */
        if ((sm->shiftctrl & SHIFT_AUTOPULL) &&
            sm->osr_count >= pull_thresh(sm)) {
            if (!sm_pull(s, n)) {
                s->fdebug |= BIT(FDEBUG_TXSTALL + n);
                return STEP_STALL;
            }
        }
        v = sm_shift_out(sm, bits);
        switch (a) {
        case 0:
            sm_out_pins(s, sm, v, false);
            break;
        case 1:
            sm->x = v;
            break;
        case 2:
            sm->y = v;
            break;
        case 4:
            sm_out_pins(s, sm, v, true);
            break;
        case 5:
            sm->pc = v & 31;
            *jump = true;
            break;
        case 6:
            sm->isr = v;
            sm->isr_count = bits;
            break;
        case 7:
            sm->exec_instr = v & 0xffff;
            *exec = true;
            break;
        default:
            break;
        }
        if ((sm->shiftctrl & SHIFT_AUTOPULL) &&
            sm->osr_count >= pull_thresh(sm)) {
            sm_pull(s, n);
        }
        return STEP_DONE;

    case 4:
        if (!(ins & 0x80)) { /* PUSH */
            if ((ins & 0x40) && sm->isr_count < push_thresh(sm)) {
                return STEP_DONE;
            }
            if (!sm_push(s, n)) {
                if (ins & 0x20) {
                    s->fdebug |= BIT(FDEBUG_RXSTALL + n);
                    return STEP_STALL;
                }
                sm->isr = 0;
                sm->isr_count = 0;
            }
        } else { /* PULL */
            if ((sm->shiftctrl & SHIFT_AUTOPULL) && sm->osr_count == 0) {
                return STEP_DONE;
            }
            if ((ins & 0x40) && sm->osr_count < pull_thresh(sm)) {
                return STEP_DONE;
            }
            if (!sm_pull(s, n)) {
                if (ins & 0x20) {
                    s->fdebug |= BIT(FDEBUG_TXSTALL + n);
                    return STEP_STALL;
                }
                sm->osr = sm->x;
                sm->osr_count = 0;
            }
        }
        return STEP_DONE;

    case 5: { /* MOV */
        unsigned src = extract32(ins, 0, 3);

        switch (src) {
        case 0:
            v = sm_in_pins(s, sm);
            break;
        case 1:
            v = sm->x;
            break;
        case 2:
            v = sm->y;
            break;
        case 5:
            v = sm_status(sm);
            break;
        case 6:
            v = sm->isr;
            break;
        case 7:
            v = sm->osr;
            break;
        default:
            v = 0;
            break;
        }
        switch (extract32(ins, 3, 2)) {
        case 1:
            v = ~v;
            break;
        case 2:
            v = revbit32(v);
            break;
        }
        switch (a) {
        case 0:
            sm_out_pins(s, sm, v, false);
            break;
        case 1:
            sm->x = v;
            break;
        case 2:
            sm->y = v;
            break;
        case 4:
            sm->exec_instr = v & 0xffff;
            *exec = true;
            break;
        case 5:
            sm->pc = v & 31;
            *jump = true;
            break;
        case 6:
            sm->isr = v;
            sm->isr_count = 0;
            break;
        case 7:
            sm->osr = v;
            sm->osr_count = 0;
            break;
        default:
            break;
        }
        return STEP_DONE;
    }

    case 6: { /* IRQ */
        uint32_t bit = BIT(sm_irq_index(n, b));

        if (ins & 0x40) {
            pio_set_irq_flags(s, s->irq_flags & ~bit);
            return STEP_DONE;
        }
        if (!(ins & 0x20)) {
            pio_set_irq_flags(s, s->irq_flags | bit);
            return STEP_DONE;
        }
        sm->loop_ext = true;
        if (!sm->irq_wait) {
            pio_set_irq_flags(s, s->irq_flags | bit);
            sm->irq_wait = true;
        }
        if (s->irq_flags & bit) {
            return STEP_STALL;
        }
        sm->irq_wait = false;
        return STEP_DONE;
    }

    default: /* SET */
        switch (a) {
        case 0:
            sm_write_pins(s, sm, extract32(sm->pinctrl, 5, 5),
                          extract32(sm->pinctrl, 26, 3), b, false);
            break;
        case 1:
            sm->x = b;
            break;
        case 2:
            sm->y = b;
            break;
        case 4:
            sm_write_pins(s, sm, extract32(sm->pinctrl, 5, 5),
                          extract32(sm->pinctrl, 26, 3), b, true);
            break;
        default:
            break;
        }
        return STEP_DONE;
    }
}

/* Apply the side-set of @ins; returns its delay */
static unsigned sm_sideset(RP1PIOState *s, RP1PIOSM *sm, uint16_t ins)
{
    unsigned field = extract32(ins, 8, 5);
    unsigned ss = extract32(sm->pinctrl, 29, 3);
    bool opt = sm->execctrl & EXEC_SIDE_EN;
    unsigned side, nbits;

    if (!ss) {
        return field;
    }
    ss = MIN(ss, 5);
    side = field >> (5 - ss);
    nbits = ss;
    if (opt) {
        nbits--;
        if (!(side & BIT(nbits))) {
            goto out;
        }
    }
    if (nbits) {
        sm_write_pins(s, sm, extract32(sm->pinctrl, 10, 5), nbits,
                      side & MAKE_64BIT_MASK(0, nbits),
                      sm->execctrl & EXEC_SIDE_PINDIR);
    }
out:
    return field & MAKE_64BIT_MASK(0, 5 - ss);
}

/* Snapshot of everything that decides what a loop iteration does */
static void sm_snapshot(RP1PIOState *s, RP1PIOSM *sm, uint32_t *v)
{
    v[0] = sm->x;
    v[1] = sm->y;
    v[2] = sm->isr;
    v[3] = sm->osr;
    v[4] = sm->isr_count | (sm->osr_count << 8) | (sm->irq_wait << 16) |
           (sm->exec_pending << 17);
    v[5] = s->pad_out;
    v[6] = s->pad_oe;
    v[7] = s->irq_flags;
    v[8] = 0;
    for (int n = 0; n < RP1_PIO_NUM_SM; n++) {
        v[8] |= (s->sm[n].fifo_level[TX] | (s->sm[n].fifo_level[RX] << 4))
                << (8 * n);
    }
    v[9] = pio_inputs(s);
    v[10] = sm->exec_instr;
    v[11] = sm->clkdiv;
}

/*
 * Called whenever SM @n arrives at a loop head (a backward jump or a
 * wrap): skip iterations that cannot behave differently from the one
 * just observed, without going past @now.
 */
static void sm_loop_check(RP1PIOState *s, int n, int64_t now)
{
    RP1PIOSM *sm = &s->sm[n];
    uint32_t snap[ARRAY_SIZE(sm->loop_snap)];

    sm_snapshot(s, sm, snap);
    if (sm->loop_pc == (int32_t)sm->pc && !sm->loop_dirty) {
        int64_t len = sm->next - sm->loop_t;
        /*
         * A loop that reads nothing from outside (pins, FIFOs, IRQ
         * flags) cannot be disturbed: let it run ahead of the present,
         * so that e.g. a PWM program sleeps until its next edge
         */
        int64_t limit = sm->loop_ext ? now : now + RP1_PIO_AHEAD;
        int64_t avail;

        /*
         * One that does read them may only skip up to the time of the
         * next thing another state machine does (e.g. drive a pin)
         */
        if (sm->loop_ext) {
            for (int m = 0; m < RP1_PIO_NUM_SM; m++) {
                if (m != n && sm_enabled(s, m) && !s->sm[m].blocked) {
                    limit = MIN(limit, s->sm[m].next);
                }
            }
        }
        avail = limit - sm->next;
        uint64_t k = 0;
        int c;

        if (len > 0 && avail >= len) {
            if (!memcmp(snap, sm->loop_snap, sizeof(snap))) {
                k = avail / len;
                c = -1;
            } else {
                for (c = 0; c < 2; c++) {
                    uint32_t old = sm->loop_snap[c];
                    uint32_t other = snap[1 - c];
                    uint32_t cur = snap[c];
                    bool same = true;

                    for (int i = 0; i < ARRAY_SIZE(snap); i++) {
                        if (i != c && snap[i] != sm->loop_snap[i]) {
                            same = false;
                            break;
                        }
                    }
                    if (!same || cur != old - 1 || old == 0 || old == other) {
                        continue;
                    }
                    /* iterations starting at cur .. floor+1 match */
                    k = cur - (other <= cur ? other : 0);
                    k = MIN(k, (uint64_t)(avail / len));
                    break;
                }
            }
            if (k) {
                if (c == 0) {
                    sm->x -= k;
                } else if (c == 1) {
                    sm->y -= k;
                }
                sm->next += k * len;
                sm_snapshot(s, sm, snap);
            }
        }
    }
    sm->loop_pc = sm->pc;
    sm->loop_t = sm->next;
    sm->loop_dirty = false;
    sm->loop_ext = false;
    memcpy(sm->loop_snap, snap, sizeof(snap));
}

/* One tick of SM @n, at its time sm->next */
static void sm_step(RP1PIOState *s, int n, int64_t now)
{
    RP1PIOSM *sm = &s->sm[n];
    bool from_exec = sm->exec_pending;
    uint16_t ins = from_exec ? sm->exec_instr : s->imem[sm->pc];
    uint32_t oldpc = sm->pc;
    bool jump = false, exec = false;
    unsigned delay;

    s->t_exec = sm->next;

    sm->instr = ins;
    delay = sm_sideset(s, sm, ins);
    if (sm_exec(s, n, ins, &jump, &exec) == STEP_STALL) {
        sm->blocked = true;
        sm->loop_dirty = true;
        return;
    }
    if (exec) {
        sm->exec_pending = true;
        sm->loop_dirty = true;
    } else {
        sm->exec_pending = false;
    }
    if (!jump && !from_exec) {
        sm->pc = sm->pc == extract32(sm->execctrl, 12, 5) ?
                 extract32(sm->execctrl, 7, 5) : (sm->pc + 1) & 31;
    }
    if (from_exec) {
        sm->loop_dirty = true;
    }
    sm->next += (1 + delay) * sm_div(sm);
    if (sm->pc <= oldpc && !sm->exec_pending) {
        sm_loop_check(s, n, now);
    }
}

static void pio_fw_check(RP1PIOState *s);

/* Run every enabled state machine up to @now (1/256 cycles) */
static void pio_run(RP1PIOState *s, int64_t now)
{
    unsigned budget = RP1_PIO_RUN_BUDGET;

    if (s->running) {
        return;
    }
    s->running = true;
    for (;;) {
        RP1PIOSM *best = NULL;
        int bn = 0;

        for (int n = 0; n < RP1_PIO_NUM_SM; n++) {
            RP1PIOSM *sm = &s->sm[n];

            if (sm_enabled(s, n) && !sm->blocked &&
                (!best || sm->next < best->next)) {
                best = sm;
                bn = n;
            }
        }
        if (!best || best->next > now) {
            break;
        }
        if (!budget--) {
            if (!s->lag_reported) {
                qemu_log_mask(LOG_UNIMP, "rp1-pio: the state machines run "
                              "faster than they can be emulated, dropping "
                              "time\n");
                s->lag_reported = true;
            }
            for (int n = 0; n < RP1_PIO_NUM_SM; n++) {
                sm_align(&s->sm[n], now);
                s->sm[n].loop_dirty = true;
            }
            break;
        }
        {
            uint32_t before = s->irq_flags;
            uint32_t lv = 0, lv2 = 0;

            for (int n = 0; n < RP1_PIO_NUM_SM; n++) {
                lv |= (s->sm[n].fifo_level[TX] |
                       (s->sm[n].fifo_level[RX] << 5)) << (10 * n);
            }
            sm_step(s, bn, now);
            for (int n = 0; n < RP1_PIO_NUM_SM; n++) {
                lv2 |= (s->sm[n].fifo_level[TX] |
                        (s->sm[n].fifo_level[RX] << 5)) << (10 * n);
            }
            if (before != s->irq_flags || lv != lv2 || s->wake_pending) {
                s->wake_pending = false;
                /* someone may be waiting for this */
                pio_wake_all(s, best->next);
                if (lv != lv2) {
                    pio_update(s);
                }
            }
        }
    }
    s->running = false;
    pio_update(s);
}

static void pio_schedule(RP1PIOState *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int64_t when = INT64_MAX;

    for (int n = 0; n < RP1_PIO_NUM_SM; n++) {
        RP1PIOSM *sm = &s->sm[n];

        if (sm_enabled(s, n) && !sm->blocked) {
            int64_t t = pio_sub_to_ns(sm->next);

            /*
             * A slow state machine runs on time, so that what it does to
             * the pins is seen when it happens; busy ones are run in
             * batches (their pins change in bursts, but at the right
             * virtual times as far as the PIO itself is concerned)
             */
            when = MIN(when, t - now >= RP1_PIO_EXACT_NS ? t :
                             MAX(t, now + RP1_PIO_QUANTUM_NS));
        }
    }
    if (s->fw_pending) {
        when = MIN(when, MAX(s->fw_deadline, now + 1000));
    }
    if (when == INT64_MAX) {
        timer_del(s->timer);
    } else {
        timer_mod(s->timer, when);
    }
}

static void pio_timer(void *opaque)
{
    RP1PIOState *s = opaque;

    pio_run(s, pio_now());
    pio_fw_check(s);
    pio_schedule(s);
}

/* Catch up before the host or the firmware looks at the block */
static int64_t pio_sync(RP1PIOState *s)
{
    int64_t now = pio_now();

    pio_run(s, now);
    return now;
}

/* After the host or the firmware changed something */
static void pio_kick(RP1PIOState *s, int64_t now)
{
    pio_wake_all(s, now);
    for (int n = 0; n < RP1_PIO_NUM_SM; n++) {
        s->sm[n].loop_dirty = true;
    }
    pio_update(s);
    if (!s->running) {
        pio_fw_check(s);
        pio_schedule(s);
    }
}

static void pio_gpio_changed(Notifier *notifier, void *data)
{
    RP1PIOState *s = container_of(notifier, RP1PIOState, gpio_notifier);
    uint32_t in = pio_inputs(s);

    if (in == s->last_inputs) {
        return;     /* not one of the PIO's pins */
    }
    s->last_inputs = in;
    if (s->running) {
        /* our own pins, seen back through the pads */
        s->wake_pending = true;
        return;
    }
    pio_kick(s, pio_sync(s));
}

/*
 * State machine control (shared by the firmware services and WRITE_HW)
 */

static void sm_restart(RP1PIOSM *sm)
{
    sm->isr = 0;
    sm->isr_count = 0;
    sm->osr_count = 32;
    sm->exec_pending = false;
    sm->irq_wait = false;
    sm->blocked = false;
    sm->loop_pc = -1;
}

static void pio_set_ctrl(RP1PIOState *s, uint32_t v, int64_t now)
{
    uint32_t en = v & 0xf;

    for (int n = 0; n < RP1_PIO_NUM_SM; n++) {
        RP1PIOSM *sm = &s->sm[n];

        if (v & BIT(4 + n)) {
            sm_restart(sm);
        }
        if ((v & BIT(8 + n)) || ((en & BIT(n)) && !sm_enabled(s, n))) {
            sm->next = now;
            sm->blocked = false;
        }
    }
    if (s->ctrl != en) {
        trace_rp1_pio_enable(en);
    }
    s->ctrl = en;
}

static void sm_set_shiftctrl(RP1PIOSM *sm, uint32_t v)
{
    if ((v ^ sm->shiftctrl) & (SHIFT_FJOIN_TX | SHIFT_FJOIN_RX)) {
        fifo_flush(sm);
    }
    sm->shiftctrl = v & 0xffff0000;
}

/* Execute @ins on SM @n now, as a write to SMx_INSTR does */
static void sm_exec_now(RP1PIOState *s, int n, uint16_t ins, int64_t now)
{
    RP1PIOSM *sm = &s->sm[n];

    sm->exec_pending = true;
    sm->exec_instr = ins;
    sm->blocked = false;
    sm->next = now;
    sm_step(s, n, now);
    pio_wake_all(s, now);
}

/*
 * The M3's register view
 */

static uint32_t pio_reg_read(RP1PIOState *s, uint32_t off, int64_t now)
{
    uint32_t v = 0;

    if (off >= R_SM0 && off < R_SM0 + RP1_PIO_NUM_SM * R_SM_STRIDE) {
        RP1PIOSM *sm = &s->sm[(off - R_SM0) / R_SM_STRIDE];

        switch ((off - R_SM0) % R_SM_STRIDE) {
        case SM_CLKDIV:
            return sm->clkdiv;
        case SM_EXECCTRL:
            return sm->execctrl |
                   (sm->exec_pending && sm->blocked ? EXEC_STALLED : 0);
        case SM_SHIFTCTRL:
            return sm->shiftctrl;
        case SM_ADDR:
            return sm->pc;
        case SM_INSTR:
            return sm->instr;
        case SM_PINCTRL:
            return sm->pinctrl;
        case SM_DMACTRL_TX:
            return sm->dmactrl[TX];
        default:
            return sm->dmactrl[RX];
        }
    }
    if (off >= R_INSTR_MEM0 && off < R_SM0) {
        return s->imem[(off - R_INSTR_MEM0) / 4];
    }
    switch (off) {
    case R_CTRL:
        return s->ctrl;
    case R_FSTAT:
        for (int n = 0; n < RP1_PIO_NUM_SM; n++) {
            RP1PIOSM *sm = &s->sm[n];

            v |= fifo_full(sm, RX) << n;
            v |= fifo_empty(sm, RX) << (8 + n);
            v |= fifo_full(sm, TX) << (16 + n);
            v |= fifo_empty(sm, TX) << (24 + n);
        }
        return v;
    case R_FDEBUG:
        return s->fdebug;
    case R_FLEVEL:
    case R_FLEVEL2:
        for (int n = 0; n < RP1_PIO_NUM_SM; n++) {
            unsigned t = s->sm[n].fifo_level[TX], r = s->sm[n].fifo_level[RX];

            if (off == R_FLEVEL) {
                v |= (MIN(t, 15) | (MIN(r, 15) << 4)) << (8 * n);
            } else {
                v |= ((t >> 4) | ((r >> 4) << 4)) << (8 * n);
            }
        }
        return v;
    case R_RXF0 ... R_RXF0 + 0xc: {
        RP1PIOSM *sm = &s->sm[(off - R_RXF0) / 4];

        if (fifo_empty(sm, RX)) {
            s->fdebug |= BIT(FDEBUG_RXUNDER + (off - R_RXF0) / 4);
            return 0;
        }
        v = fifo_pop(sm, RX);
        pio_kick(s, now);
        return v;
    }
    case R_IRQ:
        return s->irq_flags;
    case R_INPUT_SYNC_BYPASS:
        return s->input_sync_bypass;
    case R_DBG_PADOUT:
        return s->pad_out;
    case R_DBG_PADOE:
        return s->pad_oe;
    case R_DBG_CFGINFO:
        return (RP1_PIO_IMEM_SIZE << 16) | (RP1_PIO_NUM_SM << 8) |
               RP1_PIO_FIFO_DEPTH;
    case R_INTR:
        return pio_intr(s);
    case R_IRQ_INTE(0):
    case R_IRQ_INTE(1):
        return s->inte[(off - R_IRQ_INTE(0)) / 0xc];
    case R_IRQ_INTF(0):
    case R_IRQ_INTF(1):
        return s->intf[(off - R_IRQ_INTF(0)) / 0xc];
    case R_IRQ_INTS(0):
    case R_IRQ_INTS(1):
        return pio_ints(s, (off - R_IRQ_INTS(0)) / 0xc);
    }
    return 0;
}

static void pio_reg_write(RP1PIOState *s, uint32_t off, uint32_t v,
                          int64_t now)
{
    if (off >= R_SM0 && off < R_SM0 + RP1_PIO_NUM_SM * R_SM_STRIDE) {
        int n = (off - R_SM0) / R_SM_STRIDE;
        RP1PIOSM *sm = &s->sm[n];

        switch ((off - R_SM0) % R_SM_STRIDE) {
        case SM_CLKDIV:
            sm->clkdiv = v & 0xffffff00;
            break;
        case SM_EXECCTRL:
            sm->execctrl = v & ~EXEC_STALLED;
            break;
        case SM_SHIFTCTRL:
            sm_set_shiftctrl(sm, v);
            break;
        case SM_ADDR:
            break;
        case SM_INSTR:
            sm_exec_now(s, n, v, now);
            break;
        case SM_PINCTRL:
            sm->pinctrl = v;
            break;
        case SM_DMACTRL_TX:
            sm->dmactrl[TX] = v;
            break;
        default:
            sm->dmactrl[RX] = v;
            break;
        }
    } else if (off >= R_INSTR_MEM0 && off < R_SM0) {
        s->imem[(off - R_INSTR_MEM0) / 4] = v;
    } else {
        switch (off) {
        case R_CTRL:
            pio_set_ctrl(s, v, now);
            break;
        case R_FDEBUG:
            s->fdebug &= ~v;
            break;
        case R_TXF0 ... R_TXF0 + 0xc: {
            RP1PIOSM *sm = &s->sm[(off - R_TXF0) / 4];

            if (fifo_full(sm, TX)) {
                s->fdebug |= BIT(FDEBUG_TXOVER + (off - R_TXF0) / 4);
            } else {
                fifo_push(sm, TX, v);
            }
            break;
        }
        case R_IRQ:
            pio_set_irq_flags(s, s->irq_flags & ~v);
            break;
        case R_IRQ_FORCE:
            pio_set_irq_flags(s, s->irq_flags | v);
            break;
        case R_INPUT_SYNC_BYPASS:
            s->input_sync_bypass = v;
            break;
        case R_IRQ_INTE(0):
        case R_IRQ_INTE(1):
            s->inte[(off - R_IRQ_INTE(0)) / 0xc] = v & 0xfff;
            break;
        case R_IRQ_INTF(0):
        case R_IRQ_INTF(1):
            s->intf[(off - R_IRQ_INTF(0)) / 0xc] = v & 0xfff;
            break;
        default:
            qemu_log_mask(LOG_GUEST_ERROR, "rp1-pio: write to 0x%x\n", off);
            break;
        }
    }
    pio_kick(s, now);
}

/*
 * Host window: the FIFOs, for the RP1 DMA
 */

static uint64_t pio_fifo_read(void *opaque, hwaddr addr, unsigned size)
{
    RP1PIOState *s = opaque;
    int64_t now = pio_sync(s);

    if (addr >= 0x10 && addr < 0x20) {
        return pio_reg_read(s, R_RXF0 + (addr - 0x10), now);
    }
    return 0;
}

static void pio_fifo_write(void *opaque, hwaddr addr, uint64_t v,
                           unsigned size)
{
    RP1PIOState *s = opaque;
    int64_t now = pio_sync(s);

    if (addr < 0x10) {
        pio_reg_write(s, R_TXF0 + addr, v, now);
    } else {
        qemu_log_mask(LOG_GUEST_ERROR, "rp1-pio: write to RX FIFO 0x%"
                      HWADDR_PRIx "\n", addr);
    }
}

static const MemoryRegionOps pio_fifo_ops = {
    .read = pio_fifo_read,
    .write = pio_fifo_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/*
 * Firmware services
 */

static uint16_t arg16(const uint8_t *d, unsigned len, unsigned off)
{
    return off + 2 <= len ? lduw_le_p(d + off) : 0;
}

static uint32_t arg32(const uint8_t *d, unsigned len, unsigned off)
{
    return off + 4 <= len ? ldl_le_p(d + off) : 0;
}

static int pio_find_space(RP1PIOState *s, unsigned num, unsigned origin)
{
    uint32_t mask;

    if (!num || num > RP1_PIO_IMEM_SIZE) {
        return -1;
    }
    mask = MAKE_64BIT_MASK(0, num);
    if (origin != 0xffff) {
        if (origin + num > RP1_PIO_IMEM_SIZE ||
            (s->used_instrs & (mask << origin))) {
            return -1;
        }
        return origin;
    }
    for (int i = RP1_PIO_IMEM_SIZE - num; i >= 0; i--) {
        if (!(s->used_instrs & (mask << i))) {
            return i;
        }
    }
    return -1;
}

static uint32_t sm_flags(RP1PIOState *s, int n)
{
    uint32_t f = 0;

    f |= (s->fdebug & BIT(FDEBUG_TXSTALL + n)) ? FLAG_TXSTALL : 0;
    f |= (s->fdebug & BIT(FDEBUG_RXSTALL + n)) ? FLAG_RXSTALL : 0;
    f |= (s->fdebug & BIT(FDEBUG_TXOVER + n)) ? FLAG_TXOVER : 0;
    f |= (s->fdebug & BIT(FDEBUG_RXUNDER + n)) ? FLAG_RXUNDER : 0;
    return f;
}

static void sm_clear_flags(RP1PIOState *s, int n, uint32_t f)
{
    s->fdebug &= ~(((f & FLAG_TXSTALL) ? BIT(FDEBUG_TXSTALL + n) : 0) |
                   ((f & FLAG_RXSTALL) ? BIT(FDEBUG_RXSTALL + n) : 0) |
                   ((f & FLAG_TXOVER) ? BIT(FDEBUG_TXOVER + n) : 0) |
                   ((f & FLAG_RXUNDER) ? BIT(FDEBUG_RXUNDER + n) : 0));
}

/*
 * Run op @op; @wait: the request may still wait (false once its deadline
 * has passed). Returns false if it has to wait.
 */
static bool pio_fw_op(RP1PIOState *s, unsigned op, const uint8_t *d,
                      unsigned len, uint32_t *resp, uint32_t *rlen,
                      bool first, bool wait)
{
    int64_t now = pio_sync(s);
    unsigned n = arg16(d, len, 0);
    unsigned gpio = n;
    RP1PIOSM *sm = &s->sm[n & 3];
    int32_t rc = 0;

    *rlen = 4;
    switch (op) {
    case PIO_SM_INIT: case PIO_SM_SET_CONFIG: case PIO_SM_EXEC:
    case PIO_SM_CLEAR_FIFOS: case PIO_SM_SET_CLKDIV: case PIO_SM_SET_PINS:
    case PIO_SM_SET_PINDIRS: case PIO_SM_PUT: case PIO_SM_GET:
    case PIO_SM_SET_DMACTRL: case PIO_SM_FIFO_STATE: case PIO_SM_DRAIN_TX:
    case PIO_SM_GET_FLAGS: case PIO_SM_GET_DMACTRL:
        if (n >= RP1_PIO_NUM_SM) {
            rc = -FW_EINVAL;
            goto out;
        }
        break;
    case GPIO_INIT ... GPIO_SET_DRIVE_STRENGTH:
        if (gpio >= RP1_PIO_NUM_PINS || !s->gpio) {
            rc = -FW_EINVAL;
            goto out;
        }
        break;
    }

    switch (op) {
    case PIO_CAN_ADD_PROGRAM:
        rc = pio_find_space(s, n, arg16(d, len, 2)) >= 0;
        break;
    case PIO_ADD_PROGRAM: {
        unsigned num = n;
        int off = pio_find_space(s, num, arg16(d, len, 2));

        if (off < 0) {
            rc = -FW_ENOSPC;
            break;
        }
        for (unsigned i = 0; i < num; i++) {
            uint16_t ins = arg16(d, len, 4 + 2 * i);

            /* relocate jumps, as pio_add_program() does */
            if ((ins >> 13) == 0) {
                ins = (ins & ~0x1f) | ((ins + off) & 0x1f);
            }
            s->imem[off + i] = ins;
        }
        s->used_instrs |= MAKE_64BIT_MASK(off, num);
        rc = off;
        break;
    }
    case PIO_REMOVE_PROGRAM: {
        unsigned num = n, origin = arg16(d, len, 2);

        if (!num || origin + num > RP1_PIO_IMEM_SIZE) {
            rc = -FW_EINVAL;
            break;
        }
        s->used_instrs &= ~MAKE_64BIT_MASK(origin, num);
        break;
    }
    case PIO_CLEAR_INSTR_MEM:
        for (int i = 0; i < RP1_PIO_IMEM_SIZE; i++) {
            s->imem[i] = i;     /* jmp i */
        }
        s->used_instrs = 0;
        break;
    case PIO_SM_CLAIM:
        n &= 0xf;
        if (!n) {
            rc = -FW_EBUSY;
            for (int i = 0; i < RP1_PIO_NUM_SM; i++) {
                if (!(s->claimed_sms & BIT(i))) {
                    s->claimed_sms |= BIT(i);
                    rc = i;
                    break;
                }
            }
        } else if (s->claimed_sms & n) {
            rc = -FW_EBUSY;
        } else {
            s->claimed_sms |= n;
            rc = ctz32(n);
        }
        break;
    case PIO_SM_UNCLAIM:
        s->claimed_sms &= ~n;
        break;
    case PIO_SM_IS_CLAIMED:
        rc = (n & 0xf) && (s->claimed_sms & n) == (n & 0xf);
        break;
    case PIO_SM_INIT:
    case PIO_SM_SET_CONFIG:
        if (op == PIO_SM_INIT) {
            s->ctrl &= ~BIT(n);
        }
        sm->clkdiv = arg32(d, len, 4) & 0xffffff00;
        sm->execctrl = arg32(d, len, 8) & ~EXEC_STALLED;
        sm_set_shiftctrl(sm, arg32(d, len, 12));
        sm->pinctrl = arg32(d, len, 16);
        if (op == PIO_SM_INIT) {
            fifo_flush(sm);
            sm_clear_flags(s, n, 0xf);
            sm_restart(sm);
            sm_exec_now(s, n, arg16(d, len, 2) & 31, now);   /* jmp pc */
        }
        break;
    case PIO_SM_EXEC: {
        unsigned blocking = d[4];

        if (first && blocking != 3) {
            sm_exec_now(s, n, arg16(d, len, 2), now);
        }
        if (blocking && sm->exec_pending && sm->blocked) {
            if (wait) {
                return false;
            }
            rc = -FW_EAGAIN;
        }
        break;
    }
    case PIO_SM_CLEAR_FIFOS:
        fifo_flush(sm);
        break;
    case PIO_SM_SET_CLKDIV:
        sm->clkdiv = (arg16(d, len, 2) << 16) | ((len > 4 ? d[4] : 0) << 8);
        break;
    case PIO_SM_SET_PINS:
    case PIO_SM_SET_PINDIRS: {
        uint32_t val = arg32(d, len, 4), mask = arg32(d, len, 8);
        uint32_t *latch = op == PIO_SM_SET_PINS ? &s->pad_out : &s->pad_oe;

        *latch = (*latch & ~mask) | (val & mask);
        pio_drive_pins(s);
        break;
    }
    case PIO_SM_SET_ENABLED: {
        uint32_t m = n & 0xf;

        pio_set_ctrl(s, (len > 2 && d[2]) ? (s->ctrl | m) : (s->ctrl & ~m),
                     now);
        break;
    }
    case PIO_SM_RESTART:
        pio_set_ctrl(s, s->ctrl | ((n & 0xf) << 4), now);
        break;
    case PIO_SM_CLKDIV_RESTART:
        pio_set_ctrl(s, s->ctrl | ((n & 0xf) << 8), now);
        break;
    case PIO_SM_ENABLE_SYNC:
        pio_set_ctrl(s, s->ctrl | (n & 0xf) | ((n & 0xf) << 8), now);
        break;
    case PIO_SM_PUT:
        if (fifo_full(sm, TX)) {
            if (len > 2 && d[2]) {
                if (wait) {
                    return false;
                }
                rc = -FW_EAGAIN;
                break;
            }
            s->fdebug |= BIT(FDEBUG_TXOVER + n);
            break;
        }
        fifo_push(sm, TX, arg32(d, len, 4));
        break;
    case PIO_SM_GET:
        if (fifo_empty(sm, RX)) {
            if (len > 2 && d[2]) {
                if (wait) {
                    return false;
                }
                rc = -FW_EAGAIN;
                break;
            }
            s->fdebug |= BIT(FDEBUG_RXUNDER + n);
            resp[1] = 0;
        } else {
            resp[1] = fifo_pop(sm, RX);
        }
        *rlen = 8;
        break;
    case PIO_SM_SET_DMACTRL:
        sm->dmactrl[(len > 2 && d[2]) ? TX : RX] = arg32(d, len, 4);
        break;
    case PIO_SM_GET_DMACTRL:
        resp[1] = sm->dmactrl[(len > 2 && d[2]) ? TX : RX];
        *rlen = 8;
        break;
    case PIO_SM_FIFO_STATE: {
        int dir = (len > 2 && d[2]) ? TX : RX;

        resp[1] = sm->fifo_level[dir] | (fifo_empty(sm, dir) << 16) |
                  (fifo_full(sm, dir) << 24);
        *rlen = 8;
        break;
    }
    case PIO_SM_DRAIN_TX:
        while (!fifo_empty(sm, TX)) {
            sm->osr = fifo_pop(sm, TX);
            sm->osr_count = 0;
        }
        break;
    case PIO_SM_GET_FLAGS: {
        uint32_t want = arg32(d, len, 4);
        uint32_t got = sm_flags(s, n) & want;

        if (!got && arg32(d, len, 8) && wait) {
            if (first) {
                s->fw_deadline = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                                 (int64_t)arg32(d, len, 8) * 1000;
            }
            return false;
        }
        if (len > 2 && d[2]) {
            sm_clear_flags(s, n, got);
        }
        resp[1] = got;
        *rlen = 8;
        break;
    }
    case GPIO_INIT:
        rp1_gpio_modify_pad(s->gpio, gpio, GPIO_PAD_IE | GPIO_PAD_OD,
                            GPIO_PAD_IE);
        rp1_gpio_set_rio(s->gpio, gpio, false, false);
        rp1_gpio_modify_ctrl(s->gpio, gpio, GPIO_CTRL_FUNCSEL,
                             RP1_GPIO_FUNC_SYS_RIO);
        break;
    case GPIO_SET_FUNCTION:
        rp1_gpio_modify_pad(s->gpio, gpio, GPIO_PAD_IE | GPIO_PAD_OD,
                            GPIO_PAD_IE);
        rp1_gpio_modify_ctrl(s->gpio, gpio, GPIO_CTRL_FUNCSEL,
                             arg16(d, len, 2));
        break;
    case GPIO_SET_PULLS:
        rp1_gpio_modify_pad(s->gpio, gpio, GPIO_PAD_PUE | GPIO_PAD_PDE,
                            (len > 2 && d[2] ? GPIO_PAD_PUE : 0) |
                            (len > 3 && d[3] ? GPIO_PAD_PDE : 0));
        break;
    case GPIO_SET_OUTOVER:
        rp1_gpio_modify_ctrl(s->gpio, gpio, 3 << GPIO_CTRL_OUTOVER_SHIFT,
                             arg16(d, len, 2) << GPIO_CTRL_OUTOVER_SHIFT);
        break;
    case GPIO_SET_INOVER:
        rp1_gpio_modify_ctrl(s->gpio, gpio, 3 << GPIO_CTRL_INOVER_SHIFT,
                             arg16(d, len, 2) << GPIO_CTRL_INOVER_SHIFT);
        break;
    case GPIO_SET_OEOVER:
        rp1_gpio_modify_ctrl(s->gpio, gpio, 3 << GPIO_CTRL_OEOVER_SHIFT,
                             arg16(d, len, 2) << GPIO_CTRL_OEOVER_SHIFT);
        break;
    case GPIO_SET_INPUT_ENABLED:
        rp1_gpio_modify_pad(s->gpio, gpio, GPIO_PAD_IE,
                            arg16(d, len, 2) ? GPIO_PAD_IE : 0);
        break;
    case GPIO_SET_DRIVE_STRENGTH:
        rp1_gpio_modify_pad(s->gpio, gpio, 3 << GPIO_PAD_DRIVE_SHIFT,
                            (arg16(d, len, 2) & 3) << GPIO_PAD_DRIVE_SHIFT);
        break;
    case READ_HW: {
        uint32_t addr = arg32(d, len, 0), n_bytes = arg32(d, len, 4);

        if (n_bytes > 31 * 4 || (addr & 3)) {
            rc = -FW_EINVAL;
            break;
        }
        for (uint32_t i = 0; i < n_bytes; i += 4) {
            uint32_t a = addr + i;

            resp[1 + i / 4] = (a >= PIO_M3_BASE && a < PIO_M3_BASE + R_END) ?
                              pio_reg_read(s, a - PIO_M3_BASE, now) : 0;
        }
        *rlen = 4 + ROUND_UP(n_bytes, 4);
        break;
    }
    case WRITE_HW: {
        uint32_t addr = arg32(d, len, 0);

        for (uint32_t i = 4; i + 4 <= len; i += 4) {
            uint32_t a = addr + i - 4;

            if (a >= PIO_M3_BASE && a < PIO_M3_BASE + R_END) {
                pio_reg_write(s, a - PIO_M3_BASE, arg32(d, len, i), now);
            }
        }
        break;
    }
    case PIO_SET_IRQN_SOURCE_MASK_ENABLED: {
        uint32_t mask = arg32(d, len, 4) & 0xfff;

        if (n >= RP1_PIO_NUM_IRQ_LINES) {
            rc = -FW_EINVAL;
        } else if (len > 2 && d[2]) {
            s->inte[n] |= mask;
        } else {
            s->inte[n] &= ~mask;
        }
        break;
    }
    case PIO_INTERRUPT_GET:
        resp[1] = (s->irq_flags >> (n & 7)) & 1;
        *rlen = 8;
        break;
    case PIO_INTERRUPT_CLEAR:
        pio_set_irq_flags(s, s->irq_flags & ~BIT(n & 7));
        break;
    default:
        rc = -FW_EINVAL;
        break;
    }
out:
    resp[0] = rc;
    if (rc < 0) {
        *rlen = 4;
    }
    trace_rp1_pio_fw(op, n, rc);
    pio_kick(s, now);
    return true;
}

static void pio_fw_check(RP1PIOState *s)
{
    uint32_t resp[33] = { 0 };
    uint32_t len;
    bool wait;

    if (!s->fw_pending || s->running) {
        return;
    }
    wait = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) < s->fw_deadline;
    s->fw_pending = false;      /* pio_fw_op() kicks: don't recurse */
    if (!pio_fw_op(s, s->fw_op, s->fw_args, sizeof(s->fw_args), resp, &len,
                   false, wait)) {
        s->fw_pending = true;
        return;
    }
    if (s->fw_done) {
        s->fw_done(s->fw_opaque, resp, len);
    }
}

bool rp1_pio_fw_call(RP1PIOState *s, unsigned op, const uint8_t *data,
                     unsigned data_len, uint32_t *resp, uint32_t *len)
{
    uint8_t args[RP1_PIO_IMEM_SIZE * 2 + 8] = { 0 };

    memcpy(args, data, MIN(data_len, sizeof(args)));
    s->fw_deadline = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                     RP1_PIO_FW_WAIT_NS;
    if (pio_fw_op(s, op, args, MAX(data_len, 8), resp, len, true, true)) {
        return true;
    }
    /* only small requests wait (put, get, exec, get_flags) */
    s->fw_op = op;
    memcpy(s->fw_args, args, sizeof(s->fw_args));
    s->fw_pending = true;
    pio_schedule(s);
    return false;
}

void rp1_pio_set_fw_callback(RP1PIOState *s, RP1PIOFwDone *cb, void *opaque)
{
    s->fw_done = cb;
    s->fw_opaque = opaque;
}

/*
 * Device
 */

static void rp1_pio_reset_hold(Object *obj, ResetType type)
{
    RP1PIOState *s = RP1_PIO(obj);

    timer_del(s->timer);
    s->ctrl = 0;
    s->fdebug = 0;
    s->irq_flags = 0;
    s->input_sync_bypass = 0;
    s->pad_out = s->pad_oe = 0;
    memset(s->inte, 0, sizeof(s->inte));
    memset(s->intf, 0, sizeof(s->intf));
    memset(s->imem, 0, sizeof(s->imem));
    for (int n = 0; n < RP1_PIO_NUM_SM; n++) {
        RP1PIOSM *sm = &s->sm[n];

        memset(sm, 0, sizeof(*sm));
        sm->clkdiv = CLKDIV_RESET;
        sm->execctrl = EXECCTRL_RESET;
        sm->shiftctrl = SHIFTCTRL_RESET;
        sm->pinctrl = PINCTRL_RESET;
        sm->dmactrl[TX] = sm->dmactrl[RX] = DMACTRL_RESET;
        sm->osr_count = 32;
        sm->loop_pc = -1;
    }
    s->used_instrs = 0;
    s->claimed_sms = 0;
    s->fw_pending = false;
    s->dreq_level = ~0u;        /* force an update */
    s->dreq_single_level = ~0u;
    pio_update(s);
    pio_drive_pins(s);
}

static void rp1_pio_realize(DeviceState *dev, Error **errp)
{
    RP1PIOState *s = RP1_PIO(dev);

    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, pio_timer, s);
    if (s->gpio) {
        s->gpio_notifier.notify = pio_gpio_changed;
        rp1_gpio_add_input_notifier(s->gpio, &s->gpio_notifier);
    }
}

static void rp1_pio_init(Object *obj)
{
    RP1PIOState *s = RP1_PIO(obj);

    memory_region_init_io(&s->iomem, obj, &pio_fifo_ops, s, "rp1-pio",
                          0x4000);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    for (int i = 0; i < RP1_PIO_NUM_IRQ_LINES; i++) {
        sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq[i]);
    }
    qdev_init_gpio_out_named(DEVICE(obj), s->dreq, RP1_PIO_DREQ,
                             2 * RP1_PIO_NUM_SM);
    qdev_init_gpio_out_named(DEVICE(obj), s->dreq_single, RP1_PIO_DREQ_SINGLE,
                             2 * RP1_PIO_NUM_SM);
}

static int rp1_pio_post_load(void *opaque, int version_id)
{
    RP1PIOState *s = opaque;

    s->dreq_level = ~0u;
    s->dreq_single_level = ~0u;
    pio_update(s);
    pio_drive_pins(s);
    pio_schedule(s);
    return 0;
}

static const VMStateDescription vmstate_rp1_pio_sm = {
    .name = "rp1-pio-sm",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(clkdiv, RP1PIOSM),
        VMSTATE_UINT32(execctrl, RP1PIOSM),
        VMSTATE_UINT32(shiftctrl, RP1PIOSM),
        VMSTATE_UINT32(pinctrl, RP1PIOSM),
        VMSTATE_UINT32_ARRAY(dmactrl, RP1PIOSM, 2),
        VMSTATE_UINT32(instr, RP1PIOSM),
        VMSTATE_UINT32(pc, RP1PIOSM),
        VMSTATE_UINT32(x, RP1PIOSM),
        VMSTATE_UINT32(y, RP1PIOSM),
        VMSTATE_UINT32(isr, RP1PIOSM),
        VMSTATE_UINT32(osr, RP1PIOSM),
        VMSTATE_UINT32(isr_count, RP1PIOSM),
        VMSTATE_UINT32(osr_count, RP1PIOSM),
        VMSTATE_UINT32_2DARRAY(fifo, RP1PIOSM, 2, 2 * RP1_PIO_FIFO_DEPTH),
        VMSTATE_UINT32_ARRAY(fifo_rd, RP1PIOSM, 2),
        VMSTATE_UINT32_ARRAY(fifo_level, RP1PIOSM, 2),
        VMSTATE_BOOL(exec_pending, RP1PIOSM),
        VMSTATE_UINT32(exec_instr, RP1PIOSM),
        VMSTATE_BOOL(irq_wait, RP1PIOSM),
        VMSTATE_BOOL(blocked, RP1PIOSM),
        VMSTATE_INT64(next, RP1PIOSM),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription vmstate_rp1_pio = {
    .name = TYPE_RP1_PIO,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = rp1_pio_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(ctrl, RP1PIOState),
        VMSTATE_UINT32(fdebug, RP1PIOState),
        VMSTATE_UINT32(irq_flags, RP1PIOState),
        VMSTATE_UINT32(input_sync_bypass, RP1PIOState),
        VMSTATE_UINT32(pad_out, RP1PIOState),
        VMSTATE_UINT32(pad_oe, RP1PIOState),
        VMSTATE_UINT32_ARRAY(inte, RP1PIOState, RP1_PIO_NUM_IRQ_LINES),
        VMSTATE_UINT32_ARRAY(intf, RP1PIOState, RP1_PIO_NUM_IRQ_LINES),
        VMSTATE_UINT16_ARRAY(imem, RP1PIOState, RP1_PIO_IMEM_SIZE),
        VMSTATE_STRUCT_ARRAY(sm, RP1PIOState, RP1_PIO_NUM_SM, 1,
                             vmstate_rp1_pio_sm, RP1PIOSM),
        VMSTATE_UINT32(used_instrs, RP1PIOState),
        VMSTATE_UINT32(claimed_sms, RP1PIOState),
        VMSTATE_END_OF_LIST()
    },
};

static const Property rp1_pio_properties[] = {
    DEFINE_PROP_LINK("gpio", RP1PIOState, gpio, TYPE_RP1_GPIO,
                     RP1GPIOState *),
};

static void rp1_pio_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->desc = "Raspberry Pi RP1 PIO";
    dc->realize = rp1_pio_realize;
    dc->vmsd = &vmstate_rp1_pio;
    device_class_set_props(dc, rp1_pio_properties);
    rc->phases.hold = rp1_pio_reset_hold;
    /* Reason: part of RP1 */
    dc->user_creatable = false;
}

static const TypeInfo rp1_pio_types[] = {
    {
        .name           = TYPE_RP1_PIO,
        .parent         = TYPE_SYS_BUS_DEVICE,
        .instance_size  = sizeof(RP1PIOState),
        .instance_init  = rp1_pio_init,
        .class_init     = rp1_pio_class_init,
    },
};

DEFINE_TYPES(rp1_pio_types)
