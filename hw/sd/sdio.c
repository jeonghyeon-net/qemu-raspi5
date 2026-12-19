/*
 * SDIO card (SD Specifications Part E1, SDIO Simplified Specification v3)
 *
 * Generic I/O-only SDIO card on the sd-bus.  Function 0 (CCCR, FBRs and
 * CIS) is implemented here; the I/O functions are implemented by a backend
 * device, see include/hw/sd/sdio.h.
 *
 * Copyright (c) 2026 QEMU raspi5b contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/bswap.h"
#include "qapi/error.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "hw/sd/sd.h"
#include "hw/sd/sdio.h"
#include "sdmmc-internal.h"
#include "trace.h"

OBJECT_DECLARE_SIMPLE_TYPE(SDIOCardState, SDIO_CARD)

/* CCCR registers */
#define CCCR_SDIO_REV       0x00
#define CCCR_SD_REV         0x01
#define CCCR_IOEX           0x02
#define CCCR_IORX           0x03
#define CCCR_IENX           0x04
#define CCCR_INTX           0x05
#define CCCR_ABORT          0x06
#define CCCR_BUS_IF         0x07
#define CCCR_CAPS           0x08
#define CCCR_CIS_PTR        0x09    /* 3 bytes */
#define CCCR_BUS_SUSPEND    0x0c
#define CCCR_FN_SELECT      0x0d
#define CCCR_EXEC_FLAGS     0x0e
#define CCCR_READY_FLAGS    0x0f
#define CCCR_FN0_BLKSIZE    0x10    /* 2 bytes */
#define CCCR_POWER          0x12
#define CCCR_SPEED          0x13
#define CCCR_UHS            0x14
#define CCCR_VENDOR         0xf0

#define ABORT_RES           0x08
#define CAPS_SMB            0x02    /* supports multi-block */
#define CAPS_S4MI           0x10    /* interrupt between blocks, 4-bit */
#define SPEED_SHS           0x01
#define SPEED_EHS           0x02
#define SPEED_BSS_MASK      0x0e    /* bus speed select, UHS-I */
#define SPEED_BSS_DDR50     0x08
#define UHS_SDR50           0x01
#define UHS_SDR104          0x02
#define UHS_DDR50           0x04

/* FBR registers (at 0x100 * fn) */
#define FBR_STD_IF          0x00
#define FBR_CIS_PTR         0x09
#define FBR_BLKSIZE         0x10

/* R5 response flags */
#define R5_OUT_OF_RANGE     0x01
#define R5_FUNCTION_NUMBER  0x02
#define R5_ERROR            0x08
#define R5_STATE_CMD        0x10
#define R5_STATE_TRN        0x20
#define R5_ILLEGAL_COMMAND  0x40

#define CIS_BASE            0x1000
#define CIS_SIZE            0x100   /* per function, at CIS_BASE + 0x100*fn */

#define SDIO_OCR            0x00ff8000  /* 2.7 .. 3.6 V */
#define SDIO_OCR_S18A       (1u << 24)  /* switching to 1.8 V accepted */

enum SDIOState {
    SDIO_STATE_IDLE,
    SDIO_STATE_READY,
    SDIO_STATE_STANDBY,
    SDIO_STATE_COMMAND,
    SDIO_STATE_TRANSFER,
};

struct SDIOCardState {
    SDState parent_obj;

    /* properties */
    uint16_t vendor_id;
    uint16_t device_id;
    uint8_t num_funcs;
    uint16_t max_blksize[SDIO_MAX_FUNCS + 1];
    bool uhs;

    const SDIOCardBackend *ops;
    void *opaque;

    uint8_t cis[SDIO_MAX_FUNCS + 1][CIS_SIZE];

    /* runtime */
    uint32_t state;
    uint16_t rca;
    uint8_t io_enable;
    uint8_t int_enable;
    uint8_t int_pending;
    uint8_t bus_if;
    uint8_t speed;
    uint16_t blksize[SDIO_MAX_FUNCS + 1];
    bool irq_level;

    bool xfer_write;
    uint8_t xfer_fn;
    bool xfer_incr;
    uint32_t xfer_addr;
    uint32_t xfer_len;

    bool signal_1v8;            /* UHS-I: signalling at 1.8 V */
    bool voltage_switching;     /* UHS-I: CMD11 done, waiting for 1.8 V */
};

static void sdio_update_irq(SDIOCardState *s)
{
    bool level = (s->int_enable & 1) &&
                 (s->int_pending & s->int_enable & ~1);

    if (level != s->irq_level) {
        s->irq_level = level;
        sdbus_set_sdio_irq(SD_BUS(qdev_get_parent_bus(DEVICE(s))), level);
    }
}

void sdio_card_set_irq(DeviceState *card, unsigned fn, bool level)
{
    SDIOCardState *s = SDIO_CARD(card);

    assert(fn >= 1 && fn <= SDIO_MAX_FUNCS);
    if (level) {
        s->int_pending |= 1 << fn;
    } else {
        s->int_pending &= ~(1 << fn);
    }
    sdio_update_irq(s);
}

void sdio_card_set_backend(DeviceState *card, const SDIOCardBackend *ops,
                           void *opaque)
{
    SDIOCardState *s = SDIO_CARD(card);

    s->ops = ops;
    s->opaque = opaque;
}

static bool sdio_func_ready(SDIOCardState *s, unsigned fn)
{
    if (!(s->io_enable & (1 << fn))) {
        return false;
    }
    return s->ops && s->ops->ready ? s->ops->ready(s->opaque, fn) : true;
}

/* Reset of the I/O portion (CCCR RES, power-on) */
static void sdio_io_reset(SDIOCardState *s)
{
    int i;

    s->state = SDIO_STATE_IDLE;
    s->rca = 0;
    s->io_enable = 0;
    s->int_enable = 0;
    s->bus_if = 0;
    s->speed = SPEED_SHS;
    for (i = 0; i <= SDIO_MAX_FUNCS; i++) {
        s->blksize[i] = 0;
    }
    s->xfer_len = 0;
    if (s->ops && s->ops->enable) {
        s->ops->enable(s->opaque, 0, false);
    }
    sdio_update_irq(s);
}

static uint8_t sdio_fn0_read(SDIOCardState *s, uint32_t addr)
{
    unsigned fn;
    uint32_t ptr;

    if (addr < 0x100) {
        switch (addr) {
        case CCCR_SDIO_REV:
            /* SDIO 3.00, CCCR 3.00 with UHS-I, else SDIO 2.00, CCCR 1.20 */
            return s->uhs ? 0x43 : 0x32;
        case CCCR_SD_REV:
            return s->uhs ? 0x03 : 0x02;    /* SD physical spec 3.0x/2.00 */
        case CCCR_IOEX:
            return s->io_enable;
        case CCCR_IORX: {
            uint8_t r = 0;
            for (fn = 1; fn <= s->num_funcs; fn++) {
                if (sdio_func_ready(s, fn)) {
                    r |= 1 << fn;
                }
            }
            return r;
        }
        case CCCR_IENX:
            return s->int_enable;
        case CCCR_INTX:
            return s->int_pending & ~1;
        case CCCR_BUS_IF:
            return s->bus_if;
        case CCCR_CAPS:
            return CAPS_SMB | CAPS_S4MI;
        case CCCR_CIS_PTR:
        case CCCR_CIS_PTR + 1:
        case CCCR_CIS_PTR + 2:
            ptr = CIS_BASE;
            return ptr >> (8 * (addr - CCCR_CIS_PTR));
        case CCCR_FN0_BLKSIZE:
            return s->blksize[0];
        case CCCR_FN0_BLKSIZE + 1:
            return s->blksize[0] >> 8;
        case CCCR_SPEED:
            return s->speed;
        case CCCR_UHS:
            return s->uhs ? UHS_SDR50 | UHS_SDR104 | UHS_DDR50 : 0;
        default:
            if (addr >= CCCR_VENDOR && s->ops && s->ops->read) {
                return s->ops->read(s->opaque, 0, addr);
            }
            return 0;
        }
    }
    if (addr < 0x800) {
        fn = addr >> 8;
        if (fn > s->num_funcs) {
            return 0;
        }
        switch (addr & 0xff) {
        case FBR_STD_IF:
            return 0;               /* no SDIO standard interface */
        case FBR_CIS_PTR:
        case FBR_CIS_PTR + 1:
        case FBR_CIS_PTR + 2:
            ptr = CIS_BASE + CIS_SIZE * fn;
            return ptr >> (8 * ((addr & 0xff) - FBR_CIS_PTR));
        case FBR_BLKSIZE:
            return s->blksize[fn];
        case FBR_BLKSIZE + 1:
            return s->blksize[fn] >> 8;
        default:
            return 0;
        }
    }
    if (addr >= CIS_BASE && addr < CIS_BASE + CIS_SIZE * (s->num_funcs + 1)) {
        addr -= CIS_BASE;
        return s->cis[addr / CIS_SIZE][addr % CIS_SIZE];
    }
    return 0;
}

static void sdio_fn0_write(SDIOCardState *s, uint32_t addr, uint8_t val)
{
    unsigned fn;

    if (addr < 0x100) {
        switch (addr) {
        case CCCR_IOEX: {
            uint8_t changed;

            val &= ((2 << s->num_funcs) - 1) & ~1;
            changed = s->io_enable ^ val;
            s->io_enable = val;
            for (fn = 1; fn <= s->num_funcs; fn++) {
                if ((changed & (1 << fn)) && s->ops && s->ops->enable) {
                    s->ops->enable(s->opaque, fn, val & (1 << fn));
                }
            }
            break;
        }
        case CCCR_IENX:
            s->int_enable = val & ((2 << s->num_funcs) - 1);
            sdio_update_irq(s);
            break;
        case CCCR_ABORT:
            if (val & ABORT_RES) {
                sdio_io_reset(s);
            } else if ((val & 7) && s->xfer_len &&
                       (val & 7) == s->xfer_fn) {
                /* abort the current CMD53 */
                if (s->ops && s->ops->burst_end) {
                    s->ops->burst_end(s->opaque, s->xfer_fn, s->xfer_write);
                }
                s->xfer_len = 0;
                s->state = SDIO_STATE_COMMAND;
            }
            break;
        case CCCR_BUS_IF:
            s->bus_if = val & 0xe3;
            break;
        case CCCR_FN0_BLKSIZE:
            s->blksize[0] = (s->blksize[0] & 0xff00) | val;
            break;
        case CCCR_FN0_BLKSIZE + 1:
            s->blksize[0] = (s->blksize[0] & 0xff) | (val << 8);
            break;
        case CCCR_SPEED:
            if (s->uhs && s->signal_1v8 &&
                (val & SPEED_BSS_MASK) <= SPEED_BSS_DDR50) {
                s->speed = SPEED_SHS | (val & SPEED_BSS_MASK);
            } else {
                s->speed = SPEED_SHS | (val & SPEED_EHS);
            }
            break;
        default:
            if (addr >= CCCR_VENDOR && s->ops && s->ops->write) {
                s->ops->write(s->opaque, 0, addr, val);
            }
            break;
        }
        return;
    }
    if (addr < 0x800) {
        fn = addr >> 8;
        if (fn > s->num_funcs) {
            return;
        }
        switch (addr & 0xff) {
        case FBR_BLKSIZE:
            s->blksize[fn] = (s->blksize[fn] & 0xff00) | val;
            break;
        case FBR_BLKSIZE + 1:
            s->blksize[fn] = (s->blksize[fn] & 0xff) | (val << 8);
            break;
        }
    }
}

static uint8_t sdio_read_byte(SDIOCardState *s, unsigned fn, uint32_t addr)
{
    if (fn == 0) {
        return sdio_fn0_read(s, addr);
    }
    return s->ops && s->ops->read ? s->ops->read(s->opaque, fn, addr) : 0;
}

static void sdio_write_byte(SDIOCardState *s, unsigned fn, uint32_t addr,
                            uint8_t val)
{
    if (fn == 0) {
        sdio_fn0_write(s, addr, val);
    } else if (s->ops && s->ops->write) {
        s->ops->write(s->opaque, fn, addr, val);
    }
}

static uint8_t sdio_r5_state(SDIOCardState *s)
{
    return s->state == SDIO_STATE_TRANSFER ? R5_STATE_TRN : R5_STATE_CMD;
}

static size_t sdio_r5(SDIOCardState *s, uint8_t *resp, uint8_t flags,
                      uint8_t data)
{
    resp[0] = 0;
    resp[1] = 0;
    resp[2] = flags | sdio_r5_state(s);
    resp[3] = data;
    return 4;
}

static size_t sdio_do_command(SDState *sd, SDRequest *req, uint8_t *resp,
                              size_t respsz)
{
    SDIOCardState *s = SDIO_CARD(sd);
    uint32_t arg = req->arg;
    unsigned fn = (arg >> 28) & 7;
    uint32_t addr = (arg >> 9) & 0x1ffff;
    uint32_t r;

    trace_sdio_command(req->cmd, arg, s->state);

    switch (req->cmd) {
    case 0:     /* GO_IDLE_STATE: only affects the memory portion */
        return 0;
    case 3:     /* SEND_RELATIVE_ADDR */
        if (s->state != SDIO_STATE_READY && s->state != SDIO_STATE_STANDBY) {
            return 0;
        }
        s->state = SDIO_STATE_STANDBY;
        s->rca = 0x0001;
        stl_be_p(resp, (s->rca << 16) | 0x0500);
        return 4;
    case 5:     /* IO_SEND_OP_COND */
        if (s->state > SDIO_STATE_READY) {
            return 0;
        }
        r = SDIO_OCR | (s->num_funcs << 28);
        if (arg & 0x00ffffff) {
            if (!(arg & SDIO_OCR)) {
                return 0;   /* voltage mismatch: card goes inactive */
            }
            s->state = SDIO_STATE_READY;
            r |= 1u << 31;
            /* switch to 1.8 V if the host asks to and we're not there yet */
            if (s->uhs && (arg & SDIO_OCR_S18A) && !s->signal_1v8) {
                r |= SDIO_OCR_S18A;
            }
        }
        stl_be_p(resp, r);
        return 4;
    case 7:     /* SELECT/DESELECT_CARD */
        if ((arg >> 16) == s->rca && s->rca) {
            s->state = SDIO_STATE_COMMAND;
        } else if (s->state >= SDIO_STATE_COMMAND) {
            s->state = SDIO_STATE_STANDBY;
            return 0;
        } else {
            return 0;
        }
        stl_be_p(resp, 0x00000700);
        return 4;
    case 11:    /* VOLTAGE_SWITCH */
        if (!s->uhs || s->state != SDIO_STATE_READY) {
            break;
        }
        /* CMD and DAT[3:0] stay low until the host switches to 1.8 V */
        s->voltage_switching = true;
        stl_be_p(resp, 1 << 9);     /* R1: ready state */
        return 4;
    case 15:    /* GO_INACTIVE_STATE */
        s->state = SDIO_STATE_IDLE;
        return 0;
    case 52: {  /* IO_RW_DIRECT */
        bool write = arg & (1u << 31);
        bool raw = arg & (1 << 27);
        uint8_t data = 0;

        if (s->state < SDIO_STATE_COMMAND) {
            return sdio_r5(s, resp, R5_ILLEGAL_COMMAND, 0);
        }
        if (fn > s->num_funcs) {
            return sdio_r5(s, resp, R5_FUNCTION_NUMBER, 0);
        }
        if (write) {
            sdio_write_byte(s, fn, addr, arg & 0xff);
            if (raw) {
                data = sdio_read_byte(s, fn, addr);
            }
        } else {
            data = sdio_read_byte(s, fn, addr);
        }
        trace_sdio_rw_direct(write, fn, addr, write ? (arg & 0xff) : data);
        return sdio_r5(s, resp, 0, data);
    }
    case 53: {  /* IO_RW_EXTENDED */
        bool block = arg & (1 << 27);
        uint32_t count = arg & 0x1ff;

        if (s->state < SDIO_STATE_COMMAND) {
            return sdio_r5(s, resp, R5_ILLEGAL_COMMAND, 0);
        }
        if (fn > s->num_funcs) {
            return sdio_r5(s, resp, R5_FUNCTION_NUMBER, 0);
        }
        if (block) {
            if (!count || !s->blksize[fn]) {
                return sdio_r5(s, resp, R5_ERROR, 0);
            }
            s->xfer_len = count * s->blksize[fn];
        } else {
            s->xfer_len = count ? count : 512;
        }
        s->xfer_write = arg & (1u << 31);
        s->xfer_fn = fn;
        s->xfer_incr = arg & (1 << 26);
        s->xfer_addr = addr;
        trace_sdio_rw_extended(s->xfer_write, fn, addr, block, s->xfer_len);
        sdio_r5(s, resp, 0, 0);
        s->state = SDIO_STATE_TRANSFER;
        return 4;
    }
    default:
        break;
    }
    qemu_log_mask(LOG_GUEST_ERROR, "sdio: unsupported command CMD%d\n",
                  req->cmd);
    return 0;
}

static void sdio_xfer_advance(SDIOCardState *s, size_t n)
{
    if (s->xfer_incr) {
        s->xfer_addr = (s->xfer_addr + n) & 0x1ffff;
    }
    s->xfer_len -= n;
    if (!s->xfer_len) {
        s->state = SDIO_STATE_COMMAND;
        if (s->xfer_fn && s->ops && s->ops->burst_end) {
            s->ops->burst_end(s->opaque, s->xfer_fn, s->xfer_write);
        }
    }
}

static size_t sdio_write_data(SDState *sd, const void *buf, size_t length)
{
    SDIOCardState *s = SDIO_CARD(sd);
    const uint8_t *p = buf;
    size_t n, i;

    if (s->state != SDIO_STATE_TRANSFER || !s->xfer_write) {
        qemu_log_mask(LOG_GUEST_ERROR, "sdio: unexpected data write\n");
        return length;
    }
    n = MIN(length, s->xfer_len);
    if (s->xfer_fn && s->ops && s->ops->write_burst) {
        s->ops->write_burst(s->opaque, s->xfer_fn, s->xfer_addr,
                            s->xfer_incr, p, n);
    } else {
        for (i = 0; i < n; i++) {
            sdio_write_byte(s, s->xfer_fn,
                            s->xfer_incr ? s->xfer_addr + i : s->xfer_addr,
                            p[i]);
        }
    }
    sdio_xfer_advance(s, n);
    return length;
}

static size_t sdio_read_data(SDState *sd, void *buf, size_t length)
{
    SDIOCardState *s = SDIO_CARD(sd);
    uint8_t *p = buf;
    size_t n, i;

    if (s->state != SDIO_STATE_TRANSFER || s->xfer_write) {
        qemu_log_mask(LOG_GUEST_ERROR, "sdio: unexpected data read\n");
        memset(buf, 0, length);
        return length;
    }
    n = MIN(length, s->xfer_len);
    if (s->xfer_fn && s->ops && s->ops->read_burst) {
        s->ops->read_burst(s->opaque, s->xfer_fn, s->xfer_addr,
                           s->xfer_incr, p, n);
    } else {
        for (i = 0; i < n; i++) {
            p[i] = sdio_read_byte(s, s->xfer_fn, s->xfer_incr ?
                                  s->xfer_addr + i : s->xfer_addr);
        }
    }
    memset(p + n, 0, length - n);
    sdio_xfer_advance(s, n);
    return length;
}

static bool sdio_data_ready(SDState *sd)
{
    SDIOCardState *s = SDIO_CARD(sd);

    return s->state == SDIO_STATE_TRANSFER && !s->xfer_write;
}

static bool sdio_receive_ready(SDState *sd)
{
    SDIOCardState *s = SDIO_CARD(sd);

    return s->state == SDIO_STATE_TRANSFER && s->xfer_write;
}

static bool sdio_get_inserted(SDState *sd)
{
    return true;
}

static bool sdio_get_readonly(SDState *sd)
{
    return false;
}

static void sdio_set_voltage(SDState *sd, uint16_t millivolts)
{
    SDIOCardState *s = SDIO_CARD(sd);

    if (s->uhs) {
        s->signal_1v8 = millivolts <= 1950;
        s->voltage_switching = false;
    }
}

static uint8_t sdio_get_dat_lines(SDState *sd)
{
    return SDIO_CARD(sd)->voltage_switching ? 0 : 0xf;
}

static bool sdio_get_cmd_line(SDState *sd)
{
    return !SDIO_CARD(sd)->voltage_switching;
}

/* Build the CIS tuple chains (SDIO spec 16.5) */
static void sdio_build_cis(SDIOCardState *s)
{
    uint8_t *p;
    unsigned fn;

    memset(s->cis, 0xff, sizeof(s->cis));

    /* function 0: MANFID, FUNCID, FUNCE (type 0), END */
    p = s->cis[0];
    *p++ = 0x20; *p++ = 4;                      /* CISTPL_MANFID */
    *p++ = s->vendor_id; *p++ = s->vendor_id >> 8;
    *p++ = s->device_id; *p++ = s->device_id >> 8;
    *p++ = 0x21; *p++ = 2; *p++ = 0x0c; *p++ = 0x00;    /* CISTPL_FUNCID */
    *p++ = 0x22; *p++ = 4;                      /* CISTPL_FUNCE */
    *p++ = 0x00;                                /* type: function 0 */
    *p++ = s->max_blksize[0]; *p++ = s->max_blksize[0] >> 8;
    *p++ = 0x5a;                                /* 50 Mbit/s */
    *p++ = 0xff;                                /* CISTPL_END */

    for (fn = 1; fn <= s->num_funcs; fn++) {
        p = s->cis[fn];
        *p++ = 0x21; *p++ = 2; *p++ = 0x0c; *p++ = 0x00;
        *p++ = 0x22; *p++ = 42;                 /* CISTPL_FUNCE, type 1 */
        memset(p, 0, 42);
        p[0] = 0x01;                            /* TPLFE_TYPE */
        p[1] = 0x01;                            /* FUNCTION_INFO: wakeup */
        p[2] = 0x00;                            /* STD_IO_REV */
        p[12] = s->max_blksize[fn];             /* TPLFE_MAX_BLK_SIZE */
        p[13] = s->max_blksize[fn] >> 8;
        p[28] = 100;                            /* ENABLE_TIMEOUT: 1 s */
        p += 42;
        *p++ = 0xff;
    }
}

static void sdio_realize(DeviceState *dev, Error **errp)
{
    SDIOCardState *s = SDIO_CARD(dev);

    if (s->num_funcs < 1 || s->num_funcs > SDIO_MAX_FUNCS) {
        error_setg(errp, "sdio-card: num-functions must be 1..%d",
                   SDIO_MAX_FUNCS);
        return;
    }
    sdio_build_cis(s);
}

static void sdio_reset(DeviceState *dev)
{
    SDIOCardState *s = SDIO_CARD(dev);

    s->irq_level = false;
    s->int_pending = 0;
    s->signal_1v8 = false;
    s->voltage_switching = false;
    sdio_io_reset(s);
}

static bool sdio_uhs_vmstate_needed(void *opaque)
{
    SDIOCardState *s = opaque;

    return s->uhs;
}

static const VMStateDescription sdio_uhs_vmstate = {
    .name = "sdio-card/uhs",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = sdio_uhs_vmstate_needed,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(signal_1v8, SDIOCardState),
        VMSTATE_BOOL(voltage_switching, SDIOCardState),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription sdio_vmstate = {
    .name = "sdio-card",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(state, SDIOCardState),
        VMSTATE_UINT16(rca, SDIOCardState),
        VMSTATE_UINT8(io_enable, SDIOCardState),
        VMSTATE_UINT8(int_enable, SDIOCardState),
        VMSTATE_UINT8(int_pending, SDIOCardState),
        VMSTATE_UINT8(bus_if, SDIOCardState),
        VMSTATE_UINT8(speed, SDIOCardState),
        VMSTATE_UINT16_ARRAY(blksize, SDIOCardState, SDIO_MAX_FUNCS + 1),
        VMSTATE_BOOL(irq_level, SDIOCardState),
        VMSTATE_BOOL(xfer_write, SDIOCardState),
        VMSTATE_UINT8(xfer_fn, SDIOCardState),
        VMSTATE_BOOL(xfer_incr, SDIOCardState),
        VMSTATE_UINT32(xfer_addr, SDIOCardState),
        VMSTATE_UINT32(xfer_len, SDIOCardState),
        VMSTATE_END_OF_LIST()
    },
    .subsections = (const VMStateDescription * const []) {
        &sdio_uhs_vmstate,
        NULL
    },
};

static const Property sdio_properties[] = {
    DEFINE_PROP_UINT16("vendor-id", SDIOCardState, vendor_id, 0),
    DEFINE_PROP_UINT16("device-id", SDIOCardState, device_id, 0),
    DEFINE_PROP_UINT8("num-functions", SDIOCardState, num_funcs, 1),
    DEFINE_PROP_UINT16("max-blksize0", SDIOCardState, max_blksize[0], 64),
    DEFINE_PROP_UINT16("max-blksize1", SDIOCardState, max_blksize[1], 512),
    DEFINE_PROP_UINT16("max-blksize2", SDIOCardState, max_blksize[2], 512),
    DEFINE_PROP_UINT16("max-blksize3", SDIOCardState, max_blksize[3], 512),
    DEFINE_PROP_UINT16("max-blksize4", SDIOCardState, max_blksize[4], 512),
    DEFINE_PROP_UINT16("max-blksize5", SDIOCardState, max_blksize[5], 512),
    DEFINE_PROP_UINT16("max-blksize6", SDIOCardState, max_blksize[6], 512),
    DEFINE_PROP_UINT16("max-blksize7", SDIOCardState, max_blksize[7], 512),
    /* UHS-I: 1.8 V signalling (CMD11) and the SDR50/SDR104/DDR50 modes */
    DEFINE_PROP_BOOL("uhs", SDIOCardState, uhs, false),
};

static void sdio_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    SDCardClass *sc = SDMMC_COMMON_CLASS(klass);

    dc->realize = sdio_realize;
    dc->vmsd = &sdio_vmstate;
    device_class_set_legacy_reset(dc, sdio_reset);
    device_class_set_props(dc, sdio_properties);
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
    dc->user_creatable = false;     /* needs a backend */

    sc->do_command = sdio_do_command;
    sc->write_data = sdio_write_data;
    sc->read_data = sdio_read_data;
    sc->data_ready = sdio_data_ready;
    sc->receive_ready = sdio_receive_ready;
    sc->get_inserted = sdio_get_inserted;
    sc->get_readonly = sdio_get_readonly;
    sc->set_voltage = sdio_set_voltage;
    sc->get_dat_lines = sdio_get_dat_lines;
    sc->get_cmd_line = sdio_get_cmd_line;
    sc->set_cid = NULL;
    sc->set_csd = NULL;
}

static const TypeInfo sdio_card_info = {
    .name = TYPE_SDIO_CARD,
    .parent = TYPE_SDMMC_COMMON,
    .instance_size = sizeof(SDIOCardState),
    .class_init = sdio_class_init,
};

static void sdio_register_types(void)
{
    type_register_static(&sdio_card_info);
}

type_init(sdio_register_types)
