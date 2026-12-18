/*
 * Raspberry Pi RP1 GPIO block ("raspberrypi,rp1-gpio")
 *
 * Models the three RP1 GPIO related register blocks, each with three
 * banks (GPIO0..27, GPIO28..33, GPIO34..53):
 *   - IO_BANK0..2   (function select, overrides, interrupts)
 *   - SYS_RIO0..2   (registered IO: software controlled GPIO)
 *   - PADS_BANK0..2 (pad electrical control)
 *
 * Every bank occupies 16 KiB: the 4 KiB register page followed by the
 * atomic XOR (+0x1000), SET (+0x2000) and CLR (+0x3000) write aliases
 * (RP1 datasheet section 2.4).  Reads through any alias return the
 * normal register value.
 *
 * Reference: RP1 Peripherals datasheet, chapter 3.1 / 3.3, and the
 * Linux driver drivers/pinctrl/pinctrl-rp1.c.
 *
 * Pin level resolution (see rp1_gpio_resolve()):
 *   - peripheral output/OE come from SYS_RIO when FUNCSEL == 5 (SYS_RIO),
 *     from what an on-chip peripheral model set with rp1_gpio_set_peri()
 *     for the other functions (PIO, PWM; functions nobody drives give
 *     out = 0, oe = 0);
 *   - CTRL.OUTOVER / CTRL.OEOVER are applied (peri / invert / low / high);
 *   - PADS.OD forces the output driver off;
 *   - if the driver is on, the pad level is the output value; otherwise
 *     an external level driven through "rp1-gpio-in" wins, else PUE only
 *     gives 1, PDE only gives 0, and no pull (or both = bus keeper)
 *     keeps the previous pad level;
 *   - the pad input is the pad level gated by PADS.IE (IE=0 reads 0);
 *     CTRL.INOVER is then applied, giving the level seen by RIO
 *     (RIO_SYNC_IN / RIO_NOSYNC_IN, for any FUNCSEL) and by the
 *     interrupt logic.
 *
 * "rp1-gpio-out" line n follows the resolved pad level of GPIOn (it is a
 * wire, not just the output driver): it changes when the chip drives the
 * pin and also when an undriven pin follows its pull or an external
 * input.  Only transitions are emitted.  A device that both drives
 * "rp1-gpio-in" n and listens on "rp1-gpio-out" n gets its own level
 * echoed back once; it is never re-emitted when nothing changes.
 *
 * Interrupts: edge events latch in GPIOn_STATUS until CTRL.IRQRESET,
 * level events are live; the filtered/debounced variants behave like the
 * unfiltered ones.  INTS = (INTR & INTE) | INTF for each of the PROC0,
 * PROC1 and PCIE destinations.  Linux (pinctrl-rp1.c) uses the PCIE set
 * (INTE 0x11c / INTS 0x124), since RP1 reaches the host over PCIe; the
 * sysbus IRQ output of bank b is therefore "PCIE_INTS(b) != 0".
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/sysbus.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "hw/gpio/rp1_gpio.h"

/* Atomic access aliases (datasheet 2.4) */
#define RP1_ALIAS_RW    0
#define RP1_ALIAS_XOR   1
#define RP1_ALIAS_SET   2
#define RP1_ALIAS_CLR   3

#define RP1_PAGE_MASK   0xfff

/* IO_BANK registers */
#define IO_GPIO_STATUS(i)   ((i) * 8)
#define IO_GPIO_CTRL(i)     ((i) * 8 + 4)
#define IO_INTR             0x100
#define IO_INTE(d)          (0x104 + (d) * 0xc)
#define IO_INTF(d)          (0x108 + (d) * 0xc)
#define IO_INTS(d)          (0x10c + (d) * 0xc)
#define IO_LAST_REG         IO_INTS(RP1_GPIO_NUM_IRQ_DEST - 1)

/* GPIOn_STATUS */
#define STATUS_OUTFROMPERI      BIT(8)
#define STATUS_OUTTOPAD         BIT(9)
#define STATUS_OEFROMPERI       BIT(12)
#define STATUS_OETOPAD          BIT(13)
#define STATUS_INISDIRECT       BIT(16)
#define STATUS_INFROMPAD        BIT(17)
#define STATUS_INFILTERED       BIT(18)
#define STATUS_INTOPERI         BIT(19)
#define STATUS_EDGE_LOW         BIT(20)
#define STATUS_EDGE_HIGH        BIT(21)
#define STATUS_LEVEL_LOW        BIT(22)
#define STATUS_LEVEL_HIGH       BIT(23)
#define STATUS_F_EDGE_LOW       BIT(24)
#define STATUS_F_EDGE_HIGH      BIT(25)
#define STATUS_DB_LEVEL_LOW     BIT(26)
#define STATUS_DB_LEVEL_HIGH    BIT(27)
#define STATUS_IRQCOMBINED      BIT(28)
#define STATUS_IRQTOPROC        BIT(29)
#define STATUS_EVENTS_MASK      0x0ff00000
#define STATUS_EDGES_MASK       (STATUS_EDGE_LOW | STATUS_EDGE_HIGH | \
                                 STATUS_F_EDGE_LOW | STATUS_F_EDGE_HIGH)

/* GPIOn_CTRL */
#define CTRL_FUNCSEL_MASK       0x0000001f
#define CTRL_F_M_SHIFT          5
#define CTRL_OUTOVER_SHIFT      12
#define CTRL_OEOVER_SHIFT       14
#define CTRL_INOVER_SHIFT       16
#define CTRL_IRQMASK_MASK       0x0ff00000  /* same layout as STATUS events */
#define CTRL_IRQRESET           BIT(28)
#define CTRL_IRQOVER_SHIFT      30
#define CTRL_WRITABLE           0xcff3ffff  /* IRQRESET is handled apart */
#define CTRL_RESET              ((0x04 << CTRL_F_M_SHIFT) | 0x1f)

#define FUNCSEL_SYS_RIO         5

/* OUTOVER / OEOVER / INOVER / IRQOVER encodings */
#define OVER_PERI               0
#define OVER_INVERT             1
#define OVER_LOW                2
#define OVER_HIGH               3

/* SYS_RIO registers */
#define RIO_OUT                 0x0
#define RIO_OE                  0x4
#define RIO_NOSYNC_IN           0x8
#define RIO_SYNC_IN             0xc

/* PADS registers */
#define PADS_VOLTAGE_SELECT     0x0
#define PADS_GPIO(i)            (4 + (i) * 4)

#define PAD_SLEWFAST            BIT(0)
#define PAD_SCHMITT             BIT(1)
#define PAD_PDE                 BIT(2)
#define PAD_PUE                 BIT(3)
#define PAD_DRIVE_SHIFT         4
#define PAD_IE                  BIT(6)
#define PAD_OD                  BIT(7)
#define PAD_WRITABLE            0xff
/* Datasheet table 21: OD=1, IE=0, DRIVE=4mA, SCHMITT=1, SLEWFAST=0 */
#define PAD_RESET               (PAD_OD | (1 << PAD_DRIVE_SHIFT) | PAD_SCHMITT)

/* Default pad pulls: GPIO0..8 pull-up, all others pull-down */
#define RP1_GPIO_ALL_PINS       MAKE_64BIT_MASK(0, RP1_GPIO_NUM_PINS)
#define RP1_GPIO_DEFAULT_PU     MAKE_64BIT_MASK(0, 9)
#define RP1_GPIO_DEFAULT_PD     (RP1_GPIO_ALL_PINS & ~RP1_GPIO_DEFAULT_PU)

static const unsigned rp1_bank_first[RP1_GPIO_NUM_BANKS] = { 0, 28, 34 };
static const unsigned rp1_bank_npins[RP1_GPIO_NUM_BANKS] = { 28, 6, 20 };

static const char *const rp1_dest_name[RP1_GPIO_NUM_IRQ_DEST] = {
    "PROC0", "PROC1", "PCIE",
};

static inline uint32_t rp1_bank_mask(unsigned bank)
{
    return MAKE_64BIT_MASK(0, rp1_bank_npins[bank]);
}

static inline bool rp1_bit(uint64_t v, unsigned n)
{
    return (v >> n) & 1;
}

static inline uint64_t rp1_set_bit(uint64_t v, unsigned n, bool level)
{
    return level ? (v | BIT_ULL(n)) : (v & ~BIT_ULL(n));
}

static inline bool rp1_apply_over(unsigned over, bool peri)
{
    switch (over & 3) {
    case OVER_PERI:
        return peri;
    case OVER_INVERT:
        return !peri;
    case OVER_LOW:
        return false;
    default:
        return true;
    }
}

/* Value a register takes after a write through the given alias */
static inline uint32_t rp1_alias_apply(unsigned alias, uint32_t old,
                                       uint32_t val)
{
    switch (alias) {
    case RP1_ALIAS_RW:
        return val;
    case RP1_ALIAS_XOR:
        return old ^ val;
    case RP1_ALIAS_SET:
        return old | val;
    default:
        return old & ~val;
    }
}

/*
 * Bits that a write through the given alias writes as '1' (relevant for
 * write-1-to-clear and self-clearing bits): SET writes 1 to the bits in
 * val, CLR writes 0 to them, XOR writes the inverse of the current value.
 */
static inline uint32_t rp1_alias_ones(unsigned alias, uint32_t old,
                                      uint32_t val)
{
    if (alias == RP1_ALIAS_RW) {
        return val;
    }
    return rp1_alias_apply(alias, old, val) & val;
}

/* Per-pin derived signals */
typedef struct RP1PinSignals {
    bool out_from_peri;
    bool oe_from_peri;
    bool out_to_pad;
    bool oe_to_pad;
    bool in_from_pad;
    bool in_to_peri;
} RP1PinSignals;

static void rp1_gpio_pin_location(unsigned pin, unsigned *bank,
                                  unsigned *idx)
{
    unsigned b = RP1_GPIO_NUM_BANKS - 1;

    while (pin < rp1_bank_first[b]) {
        b--;
    }
    *bank = b;
    *idx = pin - rp1_bank_first[b];
}

/*
 * Compute the output side of a pin (does not depend on the pad level).
 */
static void rp1_gpio_pin_output(RP1GPIOState *s, unsigned pin,
                                RP1PinSignals *sig)
{
    unsigned bank, idx;
    uint32_t ctrl = s->ctrl[pin];

    rp1_gpio_pin_location(pin, &bank, &idx);

    if ((ctrl & CTRL_FUNCSEL_MASK) == FUNCSEL_SYS_RIO) {
        sig->out_from_peri = rp1_bit(s->rio_out[bank], idx);
        sig->oe_from_peri = rp1_bit(s->rio_oe[bank], idx);
    } else if ((ctrl & CTRL_FUNCSEL_MASK) < RP1_GPIO_NUM_FUNCS) {
        /* PIO, PWM, ... drive the pin through rp1_gpio_set_peri() */
        unsigned f = ctrl & CTRL_FUNCSEL_MASK;

        sig->out_from_peri = rp1_bit(s->peri_out[f], pin);
        sig->oe_from_peri = rp1_bit(s->peri_oe[f], pin);
    } else {
        sig->out_from_peri = false;
        sig->oe_from_peri = false;
    }
    sig->out_to_pad = rp1_apply_over(ctrl >> CTRL_OUTOVER_SHIFT,
                                     sig->out_from_peri);
    sig->oe_to_pad = rp1_apply_over(ctrl >> CTRL_OEOVER_SHIFT,
                                    sig->oe_from_peri);
}

static bool rp1_gpio_pad_drives(RP1GPIOState *s, unsigned pin,
                                const RP1PinSignals *sig)
{
    return sig->oe_to_pad && !(s->pads[pin] & PAD_OD);
}

static void rp1_gpio_pin_input(RP1GPIOState *s, unsigned pin, bool pad,
                               RP1PinSignals *sig)
{
    sig->in_from_pad = (s->pads[pin] & PAD_IE) ? pad : false;
    sig->in_to_peri = rp1_apply_over(s->ctrl[pin] >> CTRL_INOVER_SHIFT,
                                     sig->in_from_pad);
}

/*
 * Recompute pad and input levels of every pin.  With detect_edges, a
 * change of the input level latches the corresponding edge events.
 */
static void rp1_gpio_resolve(RP1GPIOState *s, bool detect_edges)
{
    unsigned pin;

    for (pin = 0; pin < RP1_GPIO_NUM_PINS; pin++) {
        RP1PinSignals sig;
        uint32_t pad = s->pads[pin];
        bool level, old_in;

        rp1_gpio_pin_output(s, pin, &sig);
        if (rp1_gpio_pad_drives(s, pin, &sig)) {
            level = sig.out_to_pad;
        } else if (rp1_bit(s->ext_driven, pin)) {
            level = rp1_bit(s->ext_level, pin);
        } else if ((pad & (PAD_PUE | PAD_PDE)) == PAD_PUE) {
            level = true;
        } else if ((pad & (PAD_PUE | PAD_PDE)) == PAD_PDE) {
            level = false;
        } else {
            /* No pull, or both (bus keeper): keep the previous level */
            level = rp1_bit(s->pad_level, pin);
        }
        s->pad_level = rp1_set_bit(s->pad_level, pin, level);

        rp1_gpio_pin_input(s, pin, level, &sig);
        old_in = rp1_bit(s->in_level, pin);
        if (detect_edges && old_in != sig.in_to_peri) {
            s->edge_events[pin] |= sig.in_to_peri ?
                (STATUS_EDGE_HIGH | STATUS_F_EDGE_HIGH) :
                (STATUS_EDGE_LOW | STATUS_F_EDGE_LOW);
        }
        s->in_level = rp1_set_bit(s->in_level, pin, sig.in_to_peri);
    }
}

static uint32_t rp1_gpio_status(RP1GPIOState *s, unsigned pin)
{
    RP1PinSignals sig;
    uint32_t ctrl = s->ctrl[pin];
    uint32_t st = 0;
    bool in, combined, toproc;

    rp1_gpio_pin_output(s, pin, &sig);
    rp1_gpio_pin_input(s, pin, rp1_bit(s->pad_level, pin), &sig);
    in = sig.in_to_peri;

    st |= sig.out_from_peri ? STATUS_OUTFROMPERI : 0;
    st |= sig.out_to_pad ? STATUS_OUTTOPAD : 0;
    st |= sig.oe_from_peri ? STATUS_OEFROMPERI : 0;
    st |= sig.oe_to_pad ? STATUS_OETOPAD : 0;
    st |= sig.in_from_pad ? (STATUS_INFROMPAD | STATUS_INFILTERED) : 0;
    st |= in ? STATUS_INTOPERI : 0;

    st |= s->edge_events[pin] & STATUS_EDGES_MASK;
    st |= in ? (STATUS_LEVEL_HIGH | STATUS_DB_LEVEL_HIGH)
             : (STATUS_LEVEL_LOW | STATUS_DB_LEVEL_LOW);

    combined = (st & ctrl & CTRL_IRQMASK_MASK) != 0;
    toproc = rp1_apply_over(ctrl >> CTRL_IRQOVER_SHIFT, combined);
    st |= combined ? STATUS_IRQCOMBINED : 0;
    st |= toproc ? STATUS_IRQTOPROC : 0;
    return st;
}

static uint32_t rp1_gpio_intr(RP1GPIOState *s, unsigned bank)
{
    uint32_t intr = 0;
    unsigned i;

    for (i = 0; i < rp1_bank_npins[bank]; i++) {
        unsigned pin = rp1_bank_first[bank] + i;

        if (rp1_gpio_status(s, pin) & STATUS_IRQTOPROC) {
            intr |= BIT(i);
        }
    }
    return intr;
}

static uint32_t rp1_gpio_ints(RP1GPIOState *s, unsigned bank, unsigned dest)
{
    return ((rp1_gpio_intr(s, bank) & s->inte[bank][dest]) |
            s->intf[bank][dest]) & rp1_bank_mask(bank);
}

static void rp1_gpio_update_irqs(RP1GPIOState *s)
{
    unsigned b;

    for (b = 0; b < RP1_GPIO_NUM_BANKS; b++) {
        qemu_set_irq(s->irq[b],
                     rp1_gpio_ints(s, b, RP1_GPIO_IRQ_DEST_PCIE) != 0);
    }
}

/*
 * Emit pad level changes on "rp1-gpio-out".  out_level is updated before
 * each qemu_set_irq() so that a re-entrant call (a device reacting by
 * driving "rp1-gpio-in") sees consistent state.
 */
static void rp1_gpio_update_outputs(RP1GPIOState *s)
{
    unsigned pin;

    for (pin = 0; pin < RP1_GPIO_NUM_PINS; pin++) {
        if (rp1_bit(s->pad_level ^ s->out_level, pin)) {
            bool level = rp1_bit(s->pad_level, pin);

            s->out_level = rp1_set_bit(s->out_level, pin, level);
            qemu_set_irq(s->out[pin], level);
        }
    }
}

static void rp1_gpio_update(RP1GPIOState *s)
{
    uint64_t old_in = s->in_level;

    rp1_gpio_resolve(s, true);
    rp1_gpio_update_irqs(s);
    rp1_gpio_update_outputs(s);
    if (s->in_level != old_in) {
        notifier_list_notify(&s->input_notifiers, NULL);
    }
}

void rp1_gpio_set_peri(RP1GPIOState *s, unsigned func, uint64_t mask,
                       uint64_t out, uint64_t oe)
{
    uint64_t o, e;

    assert(func < RP1_GPIO_NUM_FUNCS);
    o = (s->peri_out[func] & ~mask) | (out & mask);
    e = (s->peri_oe[func] & ~mask) | (oe & mask);
    if (o == s->peri_out[func] && e == s->peri_oe[func]) {
        return;
    }
    s->peri_out[func] = o;
    s->peri_oe[func] = e;
    rp1_gpio_update(s);
}

uint64_t rp1_gpio_get_input(RP1GPIOState *s)
{
    return s->in_level;
}

void rp1_gpio_add_input_notifier(RP1GPIOState *s, Notifier *n)
{
    notifier_list_add(&s->input_notifiers, n);
}

void rp1_gpio_modify_ctrl(RP1GPIOState *s, unsigned pin, uint32_t mask,
                          uint32_t value)
{
    assert(pin < RP1_GPIO_NUM_PINS);
    s->ctrl[pin] = ((s->ctrl[pin] & ~mask) | (value & mask)) & CTRL_WRITABLE;
    rp1_gpio_update(s);
}

void rp1_gpio_modify_pad(RP1GPIOState *s, unsigned pin, uint32_t mask,
                         uint32_t value)
{
    assert(pin < RP1_GPIO_NUM_PINS);
    s->pads[pin] = ((s->pads[pin] & ~mask) | (value & mask)) & PAD_WRITABLE;
    rp1_gpio_update(s);
}

void rp1_gpio_set_rio(RP1GPIOState *s, unsigned pin, bool out, bool oe)
{
    unsigned bank, idx;

    assert(pin < RP1_GPIO_NUM_PINS);
    rp1_gpio_pin_location(pin, &bank, &idx);
    s->rio_out[bank] = deposit32(s->rio_out[bank], idx, 1, out);
    s->rio_oe[bank] = deposit32(s->rio_oe[bank], idx, 1, oe);
    rp1_gpio_update(s);
}

static void rp1_gpio_decode(hwaddr addr, unsigned *bank, unsigned *alias,
                            hwaddr *reg)
{
    *bank = addr / RP1_GPIO_BANK_STRIDE;
    *alias = (addr >> 12) & 3;
    *reg = addr & RP1_PAGE_MASK;
}

/* IO_BANK */

static uint64_t rp1_gpio_io_read(void *opaque, hwaddr addr, unsigned size)
{
    RP1GPIOState *s = RP1_GPIO(opaque);
    unsigned bank, alias, d;
    hwaddr reg;

    rp1_gpio_decode(addr, &bank, &alias, &reg);

    if (reg < IO_GPIO_STATUS(rp1_bank_npins[bank])) {
        unsigned pin = rp1_bank_first[bank] + reg / 8;

        if (reg & 4) {
            return s->ctrl[pin];
        }
        return rp1_gpio_status(s, pin);
    }
    if (reg == IO_INTR) {
        return rp1_gpio_intr(s, bank);
    }
    if (reg >= IO_INTE(0) && reg <= IO_LAST_REG) {
        d = (reg - IO_INTE(0)) / 0xc;
        switch ((reg - IO_INTE(0)) % 0xc) {
        case 0:
            return s->inte[bank][d];
        case 4:
            return s->intf[bank][d];
        default:
            return rp1_gpio_ints(s, bank, d);
        }
    }

    qemu_log_mask(LOG_GUEST_ERROR,
                  "%s: bad IO_BANK%u offset 0x%" HWADDR_PRIx "\n",
                  __func__, bank, reg);
    return 0;
}

static void rp1_gpio_io_write(void *opaque, hwaddr addr, uint64_t value,
                              unsigned size)
{
    RP1GPIOState *s = RP1_GPIO(opaque);
    uint32_t val = value;
    uint32_t mask;
    unsigned bank, alias, d;
    hwaddr reg;

    rp1_gpio_decode(addr, &bank, &alias, &reg);
    mask = rp1_bank_mask(bank);

    if (reg < IO_GPIO_STATUS(rp1_bank_npins[bank])) {
        unsigned pin = rp1_bank_first[bank] + reg / 8;
        uint32_t old, ones;

        if (!(reg & 4)) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "%s: write to read-only GPIO%u_STATUS\n",
                          __func__, pin);
            return;
        }
        old = s->ctrl[pin];
        ones = rp1_alias_ones(alias, old, val);
        s->ctrl[pin] = rp1_alias_apply(alias, old, val) & CTRL_WRITABLE;
        if (ones & CTRL_IRQRESET) {
            /* Self-clearing: reset the edge detectors */
            s->edge_events[pin] = 0;
        }
    } else if (reg == IO_INTR) {
        /*
         * The datasheet lists INTR as RO; accept writing 1 to clear the
         * latched edge events of a pin (RP2040 semantics), harmless for
         * Linux which only uses CTRL.IRQRESET.
         */
        uint32_t clr = rp1_alias_ones(alias, rp1_gpio_intr(s, bank), val);
        unsigned i;

        clr &= mask;
        for (i = 0; i < rp1_bank_npins[bank]; i++) {
            if (clr & BIT(i)) {
                s->edge_events[rp1_bank_first[bank] + i] = 0;
            }
        }
    } else if (reg >= IO_INTE(0) && reg <= IO_LAST_REG) {
        d = (reg - IO_INTE(0)) / 0xc;
        switch ((reg - IO_INTE(0)) % 0xc) {
        case 0:
            s->inte[bank][d] = rp1_alias_apply(alias, s->inte[bank][d],
                                               val) & mask;
            break;
        case 4:
            s->intf[bank][d] = rp1_alias_apply(alias, s->intf[bank][d],
                                               val) & mask;
            break;
        default:
            qemu_log_mask(LOG_GUEST_ERROR,
                          "%s: write to read-only IO_BANK%u %s_INTS\n",
                          __func__, bank, rp1_dest_name[d]);
            return;
        }
    } else {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: bad IO_BANK%u offset 0x%" HWADDR_PRIx "\n",
                      __func__, bank, reg);
        return;
    }

    rp1_gpio_update(s);
}

/* SYS_RIO */

static uint64_t rp1_gpio_rio_read(void *opaque, hwaddr addr, unsigned size)
{
    RP1GPIOState *s = RP1_GPIO(opaque);
    unsigned bank, alias;
    hwaddr reg;

    rp1_gpio_decode(addr, &bank, &alias, &reg);

    switch (reg) {
    case RIO_OUT:
        return s->rio_out[bank];
    case RIO_OE:
        return s->rio_oe[bank];
    case RIO_NOSYNC_IN:
    case RIO_SYNC_IN:
        return (s->in_level >> rp1_bank_first[bank]) & rp1_bank_mask(bank);
    default:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: bad SYS_RIO%u offset 0x%" HWADDR_PRIx "\n",
                      __func__, bank, reg);
        return 0;
    }
}

static void rp1_gpio_rio_write(void *opaque, hwaddr addr, uint64_t value,
                               unsigned size)
{
    RP1GPIOState *s = RP1_GPIO(opaque);
    uint32_t val = value;
    unsigned bank, alias;
    hwaddr reg;

    rp1_gpio_decode(addr, &bank, &alias, &reg);

    switch (reg) {
    case RIO_OUT:
        s->rio_out[bank] = rp1_alias_apply(alias, s->rio_out[bank], val) &
                           rp1_bank_mask(bank);
        break;
    case RIO_OE:
        s->rio_oe[bank] = rp1_alias_apply(alias, s->rio_oe[bank], val) &
                          rp1_bank_mask(bank);
        break;
    case RIO_NOSYNC_IN:
    case RIO_SYNC_IN:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: write to read-only SYS_RIO%u input register\n",
                      __func__, bank);
        return;
    default:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: bad SYS_RIO%u offset 0x%" HWADDR_PRIx "\n",
                      __func__, bank, reg);
        return;
    }

    rp1_gpio_update(s);
}

/* PADS */

static uint64_t rp1_gpio_pads_read(void *opaque, hwaddr addr, unsigned size)
{
    RP1GPIOState *s = RP1_GPIO(opaque);
    unsigned bank, alias;
    hwaddr reg;

    rp1_gpio_decode(addr, &bank, &alias, &reg);

    if (reg == PADS_VOLTAGE_SELECT) {
        return s->voltage_select[bank];
    }
    if (reg < PADS_GPIO(rp1_bank_npins[bank])) {
        return s->pads[rp1_bank_first[bank] + (reg - PADS_GPIO(0)) / 4];
    }

    qemu_log_mask(LOG_GUEST_ERROR,
                  "%s: bad PADS_BANK%u offset 0x%" HWADDR_PRIx "\n",
                  __func__, bank, reg);
    return 0;
}

static void rp1_gpio_pads_write(void *opaque, hwaddr addr, uint64_t value,
                                unsigned size)
{
    RP1GPIOState *s = RP1_GPIO(opaque);
    uint32_t val = value;
    unsigned bank, alias;
    hwaddr reg;

    rp1_gpio_decode(addr, &bank, &alias, &reg);

    if (reg == PADS_VOLTAGE_SELECT) {
        s->voltage_select[bank] =
            rp1_alias_apply(alias, s->voltage_select[bank], val) & 1;
        return;
    }
    if (reg < PADS_GPIO(rp1_bank_npins[bank])) {
        unsigned pin = rp1_bank_first[bank] + (reg - PADS_GPIO(0)) / 4;

        s->pads[pin] = rp1_alias_apply(alias, s->pads[pin], val) &
                       PAD_WRITABLE;
        rp1_gpio_update(s);
        return;
    }

    qemu_log_mask(LOG_GUEST_ERROR,
                  "%s: bad PADS_BANK%u offset 0x%" HWADDR_PRIx "\n",
                  __func__, bank, reg);
}

static const MemoryRegionOps rp1_gpio_io_ops = {
    .read = rp1_gpio_io_read,
    .write = rp1_gpio_io_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static const MemoryRegionOps rp1_gpio_rio_ops = {
    .read = rp1_gpio_rio_read,
    .write = rp1_gpio_rio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static const MemoryRegionOps rp1_gpio_pads_ops = {
    .read = rp1_gpio_pads_read,
    .write = rp1_gpio_pads_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

/* External input: an input driven by a board device wins over pulls */
static void rp1_gpio_set_input(void *opaque, int n, int level)
{
    RP1GPIOState *s = RP1_GPIO(opaque);

    assert(n >= 0 && n < RP1_GPIO_NUM_PINS);
    s->ext_driven |= BIT_ULL(n);
    s->ext_level = rp1_set_bit(s->ext_level, n, level != 0);
    rp1_gpio_update(s);
}

static void rp1_gpio_reset_enter(Object *obj, ResetType type)
{
    RP1GPIOState *s = RP1_GPIO(obj);
    unsigned b, pin;

    for (pin = 0; pin < RP1_GPIO_NUM_PINS; pin++) {
        s->ctrl[pin] = CTRL_RESET;
        s->edge_events[pin] = 0;
        s->pads[pin] = PAD_RESET;
        if (rp1_bit(s->reset_pull_up, pin)) {
            s->pads[pin] |= PAD_PUE;
        }
        if (rp1_bit(s->reset_pull_down, pin)) {
            s->pads[pin] |= PAD_PDE;
        }
    }
    for (b = 0; b < RP1_GPIO_NUM_BANKS; b++) {
        memset(s->inte[b], 0, sizeof(s->inte[b]));
        memset(s->intf[b], 0, sizeof(s->intf[b]));
        s->rio_out[b] = 0;
        s->rio_oe[b] = 0;
        s->voltage_select[b] = 0;
    }
    /*
     * External drive state belongs to the board, not to the chip, and is
     * kept across reset.  Recompute levels without latching edges.
     */
    rp1_gpio_resolve(s, false);
}

static void rp1_gpio_reset_hold(Object *obj, ResetType type)
{
    RP1GPIOState *s = RP1_GPIO(obj);
    unsigned pin;

    rp1_gpio_update_irqs(s);
    for (pin = 0; pin < RP1_GPIO_NUM_PINS; pin++) {
        bool level = rp1_bit(s->pad_level, pin);

        s->out_level = rp1_set_bit(s->out_level, pin, level);
        qemu_set_irq(s->out[pin], level);
    }
}

static void rp1_gpio_init(Object *obj)
{
    RP1GPIOState *s = RP1_GPIO(obj);
    DeviceState *dev = DEVICE(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);
    unsigned b;

    memory_region_init_io(&s->iomem_io, obj, &rp1_gpio_io_ops, s,
                          "rp1-gpio.io-bank", RP1_GPIO_WINDOW_SIZE);
    memory_region_init_io(&s->iomem_rio, obj, &rp1_gpio_rio_ops, s,
                          "rp1-gpio.sys-rio", RP1_GPIO_WINDOW_SIZE);
    memory_region_init_io(&s->iomem_pads, obj, &rp1_gpio_pads_ops, s,
                          "rp1-gpio.pads", RP1_GPIO_WINDOW_SIZE);
    sysbus_init_mmio(sbd, &s->iomem_io);
    sysbus_init_mmio(sbd, &s->iomem_rio);
    sysbus_init_mmio(sbd, &s->iomem_pads);

    for (b = 0; b < RP1_GPIO_NUM_BANKS; b++) {
        sysbus_init_irq(sbd, &s->irq[b]);
    }

    notifier_list_init(&s->input_notifiers);
    /* For tests and monitors: qom-get .../gpio pad-level */
    object_property_add_uint64_ptr(obj, "pad-level", &s->pad_level,
                                   OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(obj, "in-level", &s->in_level,
                                   OBJ_PROP_FLAG_READ);

    qdev_init_gpio_in_named(dev, rp1_gpio_set_input, RP1_GPIO_IN_NAME,
                            RP1_GPIO_NUM_PINS);
    qdev_init_gpio_out_named(dev, s->out, RP1_GPIO_OUT_NAME,
                             RP1_GPIO_NUM_PINS);
}

static void rp1_gpio_realize(DeviceState *dev, Error **errp)
{
    RP1GPIOState *s = RP1_GPIO(dev);

    if ((s->reset_pull_up | s->reset_pull_down) & ~RP1_GPIO_ALL_PINS) {
        error_setg(errp, "pull masks must only cover GPIO0..%d",
                   RP1_GPIO_NUM_PINS - 1);
    }
}

static const VMStateDescription vmstate_rp1_gpio = {
    .name = TYPE_RP1_GPIO,
    .version_id = 2,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(ctrl, RP1GPIOState, RP1_GPIO_NUM_PINS),
        VMSTATE_UINT32_ARRAY(edge_events, RP1GPIOState, RP1_GPIO_NUM_PINS),
        VMSTATE_UINT32_2DARRAY(inte, RP1GPIOState, RP1_GPIO_NUM_BANKS,
                               RP1_GPIO_NUM_IRQ_DEST),
        VMSTATE_UINT32_2DARRAY(intf, RP1GPIOState, RP1_GPIO_NUM_BANKS,
                               RP1_GPIO_NUM_IRQ_DEST),
        VMSTATE_UINT32_ARRAY(rio_out, RP1GPIOState, RP1_GPIO_NUM_BANKS),
        VMSTATE_UINT32_ARRAY(rio_oe, RP1GPIOState, RP1_GPIO_NUM_BANKS),
        VMSTATE_UINT32_ARRAY(voltage_select, RP1GPIOState,
                             RP1_GPIO_NUM_BANKS),
        VMSTATE_UINT32_ARRAY(pads, RP1GPIOState, RP1_GPIO_NUM_PINS),
        VMSTATE_UINT64(ext_driven, RP1GPIOState),
        VMSTATE_UINT64(ext_level, RP1GPIOState),
        VMSTATE_UINT64(pad_level, RP1GPIOState),
        VMSTATE_UINT64(in_level, RP1GPIOState),
        VMSTATE_UINT64(out_level, RP1GPIOState),
        VMSTATE_UINT64_ARRAY_V(peri_out, RP1GPIOState, RP1_GPIO_NUM_FUNCS, 2),
        VMSTATE_UINT64_ARRAY_V(peri_oe, RP1GPIOState, RP1_GPIO_NUM_FUNCS, 2),
        VMSTATE_END_OF_LIST()
    }
};

static const Property rp1_gpio_props[] = {
    DEFINE_PROP_UINT64("reset-pull-up", RP1GPIOState, reset_pull_up,
                       RP1_GPIO_DEFAULT_PU),
    DEFINE_PROP_UINT64("reset-pull-down", RP1GPIOState, reset_pull_down,
                       RP1_GPIO_DEFAULT_PD),
};

static void rp1_gpio_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "Raspberry Pi RP1 GPIO";
    dc->realize = rp1_gpio_realize;
    dc->vmsd = &vmstate_rp1_gpio;
    device_class_set_props(dc, rp1_gpio_props);
    rc->phases.enter = rp1_gpio_reset_enter;
    rc->phases.hold = rp1_gpio_reset_hold;
}

static const TypeInfo rp1_gpio_info = {
    .name          = TYPE_RP1_GPIO,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RP1GPIOState),
    .instance_init = rp1_gpio_init,
    .class_init    = rp1_gpio_class_init,
};

static void rp1_gpio_register_types(void)
{
    type_register_static(&rp1_gpio_info);
}

type_init(rp1_gpio_register_types)
