/*
 * Raspberry Pi RP1 PIO block and its firmware services
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_RP1_PIO_H
#define HW_MISC_RP1_PIO_H

#include "hw/core/sysbus.h"
#include "hw/gpio/rp1_gpio.h"
#include "qemu/timer.h"
#include "qemu/notify.h"
#include "qom/object.h"

#define TYPE_RP1_PIO "rp1-pio"
OBJECT_DECLARE_SIMPLE_TYPE(RP1PIOState, RP1_PIO)

#define RP1_PIO_NUM_SM          4
#define RP1_PIO_IMEM_SIZE       32
#define RP1_PIO_FIFO_DEPTH      8
#define RP1_PIO_NUM_PINS        28      /* GPIO0..27 */
#define RP1_PIO_CLOCK_HZ        200000000ULL
#define RP1_PIO_NUM_IRQ_LINES   2

/* Firmware feature "PIO ": the op numbers the kernel adds to op_base */
#define RP1_PIO_FW_OP_COUNT     38

/* Named outputs: DMA requests, TX0, RX0, TX1, RX1, ... */
#define RP1_PIO_DREQ            "dreq"         /* tx0, rx0, tx1, ... */
#define RP1_PIO_DREQ_SINGLE     "dreq-single"  /* one word can move */

typedef struct RP1PIOSM {
    /* registers */
    uint32_t clkdiv;
    uint32_t execctrl;
    uint32_t shiftctrl;
    uint32_t pinctrl;
    uint32_t dmactrl[2];        /* TX, RX */
    uint32_t instr;             /* last instruction (SMx_INSTR) */

    /* internal state */
    uint32_t pc;
    uint32_t x, y;
    uint32_t isr, osr;
    uint32_t isr_count, osr_count;
    uint32_t fifo[2][2 * RP1_PIO_FIFO_DEPTH];  /* TX, RX */
    uint32_t fifo_rd[2];
    uint32_t fifo_level[2];
    bool exec_pending;          /* latched EXEC instruction */
    uint32_t exec_instr;
    bool irq_wait;              /* "irq wait" has set its flag */
    bool blocked;               /* stalled until something changes */
    int64_t next;               /* next tick, in 1/256 PIO clock cycles */

    /* loop acceleration */
    int32_t loop_pc;
    bool loop_dirty;            /* pins/FIFOs/IRQs/EXEC touched */
    bool loop_ext;              /* read pins/FIFOs/IRQ flags */
    int64_t loop_t;
    uint32_t loop_snap[12];
} RP1PIOSM;

typedef void RP1PIOFwDone(void *opaque, const uint32_t *resp, uint32_t len);

struct RP1PIOState {
    /*< private >*/
    SysBusDevice parent_obj;

    /*< public >*/
    MemoryRegion iomem;         /* host FIFO window */
    qemu_irq irq[RP1_PIO_NUM_IRQ_LINES];
    qemu_irq dreq[2 * RP1_PIO_NUM_SM];
    qemu_irq dreq_single[2 * RP1_PIO_NUM_SM];
    QEMUTimer *timer;
    RP1GPIOState *gpio;         /* link */
    Notifier gpio_notifier;

    uint32_t ctrl;              /* SM_ENABLE */
    uint32_t fdebug;
    uint32_t irq_flags;
    uint32_t input_sync_bypass;
    uint32_t pad_out;
    uint32_t pad_oe;
    uint32_t inte[RP1_PIO_NUM_IRQ_LINES];
    uint32_t intf[RP1_PIO_NUM_IRQ_LINES];
    uint16_t imem[RP1_PIO_IMEM_SIZE];
    RP1PIOSM sm[RP1_PIO_NUM_SM];

    bool running;
    bool lag_reported;
    bool wake_pending;          /* inputs changed while running */
    uint32_t last_inputs;
    int64_t t_exec;             /* time of the instruction being run */
    uint32_t dreq_level;
    uint32_t dreq_single_level;

    /* firmware bookkeeping */
    uint32_t used_instrs;
    uint32_t claimed_sms;
    /* a firmware request waiting for the state machines */
    bool fw_pending;
    uint16_t fw_op;
    uint8_t fw_args[24];
    int64_t fw_deadline;        /* QEMU_CLOCK_VIRTUAL ns */
    RP1PIOFwDone *fw_done;
    void *fw_opaque;
};

/*
 * Run firmware PIO operation @op (0..RP1_PIO_FW_OP_COUNT-1) with the
 * request payload @data. Returns true with the response in @resp/@len
 * (bytes, including the leading status word), or false if the answer
 * comes later through the callback set with rp1_pio_set_fw_callback().
 */
bool rp1_pio_fw_call(RP1PIOState *s, unsigned op, const uint8_t *data,
                     unsigned data_len, uint32_t *resp, uint32_t *len);
void rp1_pio_set_fw_callback(RP1PIOState *s, RP1PIOFwDone *cb, void *opaque);

#endif /* HW_MISC_RP1_PIO_H */
