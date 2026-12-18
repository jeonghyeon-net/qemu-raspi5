/*
 * Raspberry Pi RP1 GPIO block (IO_BANK0..2, SYS_RIO0..2, PADS_BANK0..2)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_GPIO_RP1_GPIO_H
#define HW_GPIO_RP1_GPIO_H

#include "hw/core/sysbus.h"
#include "qom/object.h"
#include "qemu/notify.h"

#define TYPE_RP1_GPIO "rp1-gpio"
OBJECT_DECLARE_SIMPLE_TYPE(RP1GPIOState, RP1_GPIO)

#define RP1_GPIO_NUM_PINS 54   /* banks of 28, 6, 20 */
#define RP1_GPIO_NUM_BANKS 3

/* Interrupt destinations per bank: PROC0, PROC1, PCIE */
#define RP1_GPIO_NUM_IRQ_DEST 3
#define RP1_GPIO_IRQ_DEST_PROC0 0
#define RP1_GPIO_IRQ_DEST_PROC1 1
#define RP1_GPIO_IRQ_DEST_PCIE  2

/* Each of the three sysbus MMIO windows: 3 banks x 16 KiB (4 aliases) */
#define RP1_GPIO_BANK_STRIDE  0x4000
#define RP1_GPIO_WINDOW_SIZE  (RP1_GPIO_NUM_BANKS * RP1_GPIO_BANK_STRIDE)

/* Alternate functions a0..a8 (GPIOn_CTRL.FUNCSEL); 5 is SYS_RIO */
#define RP1_GPIO_NUM_FUNCS      9
#define RP1_GPIO_FUNC_SYS_RIO   5
#define RP1_GPIO_FUNC_PIO       7
#define RP1_GPIO_FUNC_NULL      0x1f

/* Named qdev GPIO lines */
#define RP1_GPIO_IN_NAME  "rp1-gpio-in"
#define RP1_GPIO_OUT_NAME "rp1-gpio-out"

struct RP1GPIOState {
    /*< private >*/
    SysBusDevice parent_obj;

    /*< public >*/
    MemoryRegion iomem_io;      /* sysbus MMIO 0: IO_BANK0..2 */
    MemoryRegion iomem_rio;     /* sysbus MMIO 1: SYS_RIO0..2 */
    MemoryRegion iomem_pads;    /* sysbus MMIO 2: PADS_BANK0..2 */

    qemu_irq irq[RP1_GPIO_NUM_BANKS];   /* sysbus IRQ 0..2 (level) */
    qemu_irq out[RP1_GPIO_NUM_PINS];    /* "rp1-gpio-out" */

    /* Properties: pad pull reset values (bit n = GPIOn) */
    uint64_t reset_pull_up;
    uint64_t reset_pull_down;

    /* IO_BANK */
    uint32_t ctrl[RP1_GPIO_NUM_PINS];
    uint32_t edge_events[RP1_GPIO_NUM_PINS];  /* latched STATUS edge bits */
    uint32_t inte[RP1_GPIO_NUM_BANKS][RP1_GPIO_NUM_IRQ_DEST];
    uint32_t intf[RP1_GPIO_NUM_BANKS][RP1_GPIO_NUM_IRQ_DEST];

    /* SYS_RIO */
    uint32_t rio_out[RP1_GPIO_NUM_BANKS];
    uint32_t rio_oe[RP1_GPIO_NUM_BANKS];

    /* PADS */
    uint32_t voltage_select[RP1_GPIO_NUM_BANKS];
    uint32_t pads[RP1_GPIO_NUM_PINS];

    /* Pin state, bit n = GPIOn */
    uint64_t ext_driven;    /* pin has been driven through rp1-gpio-in */
    uint64_t ext_level;     /* level last driven through rp1-gpio-in */
    uint64_t pad_level;     /* resolved level on the pad (wire) */
    uint64_t in_level;      /* input to peripherals/RIO/irq (after INOVER) */
    uint64_t out_level;     /* level last emitted on rp1-gpio-out */

    /*
     * Outputs of on-chip peripherals (PIO, PWM, ...) per function
     * number, bit n = GPIOn; used while FUNCSEL selects that function
     */
    uint64_t peri_out[RP1_GPIO_NUM_FUNCS];
    uint64_t peri_oe[RP1_GPIO_NUM_FUNCS];

    NotifierList input_notifiers;   /* in_level changed */
};

/*
 * Drive the output value/enable of function @func on the pins in @mask
 * (bit n = GPIOn). Takes effect on the pads whose FUNCSEL is @func.
 */
void rp1_gpio_set_peri(RP1GPIOState *s, unsigned func, uint64_t mask,
                       uint64_t out, uint64_t oe);

/* Input level of every pin as peripherals see it (after IE/INOVER) */
uint64_t rp1_gpio_get_input(RP1GPIOState *s);

/* Called (data = NULL) whenever the input level of some pin changes */
void rp1_gpio_add_input_notifier(RP1GPIOState *s, Notifier *n);

/*
 * Read-modify-write of a pin's GPIOn_CTRL or PADS register (bits in
 * @mask take @value), or of its SYS_RIO output/enable, as the RP1
 * firmware does for its gpio_* services
 */
void rp1_gpio_modify_ctrl(RP1GPIOState *s, unsigned pin, uint32_t mask,
                          uint32_t value);
void rp1_gpio_modify_pad(RP1GPIOState *s, unsigned pin, uint32_t mask,
                         uint32_t value);
void rp1_gpio_set_rio(RP1GPIOState *s, unsigned pin, bool out, bool oe);

#endif /* HW_GPIO_RP1_GPIO_H */
