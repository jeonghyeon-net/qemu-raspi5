/*
 * Broadcom set-top-box BSC I2C master ("brcm,brcmstb-i2c")
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_I2C_BRCMSTB_I2C_H
#define HW_I2C_BRCMSTB_I2C_H

#include "hw/core/sysbus.h"
#include "hw/i2c/i2c.h"
#include "qom/object.h"

#define TYPE_BRCMSTB_I2C "brcmstb-i2c"
OBJECT_DECLARE_SIMPLE_TYPE(BrcmstbI2CState, BRCMSTB_I2C)

#define BRCMSTB_I2C_SIZE        0x58
#define BRCMSTB_I2C_DATA_REGS   8

struct BrcmstbI2CState {
    /*< private >*/
    SysBusDevice parent_obj;

    /*< public >*/
    MemoryRegion iomem;
    I2CBus *bus;
    qemu_irq irq;

    uint32_t chip_address;
    uint32_t data_in[BRCMSTB_I2C_DATA_REGS];
    uint32_t cnt_reg;
    uint32_t ctl_reg;
    uint32_t iic_enable;
    uint32_t data_out[BRCMSTB_I2C_DATA_REGS];
    uint32_t ctlhi_reg;
    uint32_t scl_param;
    bool in_transfer;           /* a START was sent and no STOP yet */
};

#endif /* HW_I2C_BRCMSTB_I2C_H */
