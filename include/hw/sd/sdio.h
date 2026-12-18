/*
 * SDIO card (SD Specifications Part E1, SDIO Simplified Specification v3)
 *
 * A generic SDIO card for the sd-bus: it implements the SDIO command set
 * (CMD5 IO_SEND_OP_COND, CMD52 IO_RW_DIRECT, CMD53 IO_RW_EXTENDED in byte
 * and block mode), the CCCR, the FBRs and the CIS of function 0 and of the
 * I/O functions.  Everything specific to the device is delegated to the
 * function backend registered with sdio_card_set_backend(): register and
 * FIFO accesses of functions 1..7, the vendor area of the CCCR
 * (0xf0..0xff), function enable/ready handshakes and interrupts.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_SD_SDIO_H
#define HW_SD_SDIO_H

#include "hw/sd/sd.h"

#define TYPE_SDIO_CARD "sdio-card"

#define SDIO_MAX_FUNCS  7

typedef struct SDIOCardBackend {
    /*
     * Byte access to function @fn (1..7) at @addr (17 bits), as done by
     * CMD52 and by CMD53 when the backend has no burst handlers.  @fn == 0
     * is used for the vendor specific CCCR area 0xf0..0xff.
     */
    uint8_t (*read)(void *opaque, unsigned fn, uint32_t addr);
    void (*write)(void *opaque, unsigned fn, uint32_t addr, uint8_t value);
    /*
     * Optional CMD53 data phase handlers.  A single CMD53 may be split in
     * several calls; @addr is already advanced for incrementing transfers.
     * burst_end() is called once the whole CMD53 has been transferred.
     */
    void (*read_burst)(void *opaque, unsigned fn, uint32_t addr, bool incr,
                       uint8_t *buf, size_t len);
    void (*write_burst)(void *opaque, unsigned fn, uint32_t addr, bool incr,
                        const uint8_t *buf, size_t len);
    void (*burst_end)(void *opaque, unsigned fn, bool write);
    /* CCCR I/O Enable bit of @fn changed; reset (RES) is reported as fn 0 */
    void (*enable)(void *opaque, unsigned fn, bool on);
    /* CCCR I/O Ready bit of @fn */
    bool (*ready)(void *opaque, unsigned fn);
} SDIOCardBackend;

/* Attach the device model that implements the I/O functions */
void sdio_card_set_backend(DeviceState *card, const SDIOCardBackend *ops,
                           void *opaque);

/* Raise/lower the interrupt request of function @fn (1..7) */
void sdio_card_set_irq(DeviceState *card, unsigned fn, bool level);

#endif /* HW_SD_SDIO_H */
