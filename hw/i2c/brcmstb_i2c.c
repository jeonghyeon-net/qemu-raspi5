/*
 * Broadcom set-top-box BSC I2C master ("brcm,brcmstb-i2c")
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * No public datasheet: the register file and its semantics are those
 * Linux drivers/i2c/busses/i2c-brcmstb.c relies on.  A transfer of up to
 * eight data registers (4 bytes each with CTLHI.DATAREG_SIZE, else one)
 * runs when IIC_ENABLE.ENABLE is written; it completes at once, setting
 * IIC_ENABLE.INTRP (and NOACK when the target did not answer) and raising
 * the interrupt while CTL.INT_EN is set.  IIC_ENABLE's NOSTART, NOSTOP and
 * RESTART select which conditions frame the chunk, so a long read is a
 * START + address, data chunks, then a STOP.
 *
 * The BCM2712 has two of these as the DDC (EDID) buses of its HDMI ports.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "hw/i2c/brcmstb_i2c.h"
#include "hw/core/irq.h"
#include "migration/vmstate.h"

#define R_CHIP_ADDRESS      0x00
#define R_DATA_IN(n)        (0x04 + (n) * 4)
#define R_CNT_REG           0x24
#define R_CTL_REG           0x28
#define R_IIC_ENABLE        0x2c
#define R_DATA_OUT(n)       (0x30 + (n) * 4)
#define R_CTLHI_REG         0x50
#define R_SCL_PARAM         0x54

#define CTL_DTF_MASK        0x3
#define CTL_DTF_WR          0
#define CTL_DTF_RD          1
#define CTL_DTF_RD_WR       2
#define CTL_DTF_WR_RD       3
#define CTL_INT_EN          BIT(6)

#define IIC_EN_RESTART      BIT(6)
#define IIC_EN_NOSTART      BIT(5)
#define IIC_EN_NOSTOP       BIT(4)
#define IIC_EN_NOACK        BIT(2)
#define IIC_EN_INTRP        BIT(1)
#define IIC_EN_ENABLE       BIT(0)

#define CTLHI_DATAREG_SIZE  BIT(6)

static void brcmstb_i2c_update_irq(BrcmstbI2CState *s)
{
    qemu_set_irq(s->irq, (s->iic_enable & IIC_EN_INTRP) &&
                         (s->ctl_reg & CTL_INT_EN));
}

static unsigned brcmstb_i2c_regsz(BrcmstbI2CState *s)
{
    return (s->ctlhi_reg & CTLHI_DATAREG_SIZE) ? 4 : 1;
}

static uint8_t brcmstb_i2c_byte(uint32_t *regs, unsigned regsz, unsigned i)
{
    return regs[i / regsz] >> (8 * (i % regsz));
}

static void brcmstb_i2c_put_byte(uint32_t *regs, unsigned regsz, unsigned i,
                                 uint8_t v)
{
    unsigned sh = 8 * (i % regsz);

    regs[i / regsz] = (regs[i / regsz] & ~(0xffu << sh)) | ((uint32_t)v << sh);
}

/* Run the chunk IIC_ENABLE asked for; sets the status bits */
static void brcmstb_i2c_transfer(BrcmstbI2CState *s)
{
    unsigned regsz = brcmstb_i2c_regsz(s);
    unsigned max = BRCMSTB_I2C_DATA_REGS * regsz;
    unsigned dtf = s->ctl_reg & CTL_DTF_MASK;
    unsigned cnt1 = s->cnt_reg & (regsz == 4 ? 0x3f : 0x0f);
    unsigned cnt2 = (s->cnt_reg >> 6) & (regsz == 4 ? 0x3f : 0x0f);
    uint8_t addr = (s->chip_address & 0xff) >> 1;
    bool nack = false;
    unsigned i;

    cnt1 = MIN(cnt1, max);
    cnt2 = MIN(cnt2, max);

    if (!(s->iic_enable & IIC_EN_NOSTART) || !s->in_transfer) {
        bool recv = dtf == CTL_DTF_RD || dtf == CTL_DTF_RD_WR;

        if (i2c_start_transfer(s->bus, addr, recv)) {
            nack = true;
        }
        s->in_transfer = true;
    }

    if (!nack) {
        switch (dtf) {
        case CTL_DTF_WR:
            for (i = 0; i < cnt1 && !nack; i++) {
                nack = i2c_send(s->bus, brcmstb_i2c_byte(s->data_in, regsz,
                                                         i)) != 0;
            }
            break;
        case CTL_DTF_RD:
            for (i = 0; i < cnt1; i++) {
                brcmstb_i2c_put_byte(s->data_out, regsz, i,
                                     i2c_recv(s->bus));
            }
            break;
        case CTL_DTF_WR_RD:
            for (i = 0; i < cnt1 && !nack; i++) {
                nack = i2c_send(s->bus, brcmstb_i2c_byte(s->data_in, regsz,
                                                         i)) != 0;
            }
            if (!nack && !i2c_start_transfer(s->bus, addr, true)) {
                for (i = 0; i < cnt2; i++) {
                    brcmstb_i2c_put_byte(s->data_out, regsz, i,
                                         i2c_recv(s->bus));
                }
            } else {
                nack = true;
            }
            break;
        case CTL_DTF_RD_WR:
            for (i = 0; i < cnt1; i++) {
                brcmstb_i2c_put_byte(s->data_out, regsz, i,
                                     i2c_recv(s->bus));
            }
            if (!i2c_start_transfer(s->bus, addr, false)) {
                for (i = 0; i < cnt2 && !nack; i++) {
                    nack = i2c_send(s->bus,
                                    brcmstb_i2c_byte(s->data_in, regsz,
                                                     i)) != 0;
                }
            } else {
                nack = true;
            }
            break;
        }
    }

    if (nack || !(s->iic_enable & IIC_EN_NOSTOP)) {
        i2c_end_transfer(s->bus);
        s->in_transfer = false;
    }
    if (nack) {
        s->iic_enable |= IIC_EN_NOACK;
    }
    s->iic_enable |= IIC_EN_INTRP;
}

static uint64_t brcmstb_i2c_read(void *opaque, hwaddr addr, unsigned size)
{
    BrcmstbI2CState *s = opaque;

    switch (addr) {
    case R_CHIP_ADDRESS:
        return s->chip_address;
    case R_DATA_IN(0) ... R_DATA_IN(BRCMSTB_I2C_DATA_REGS - 1):
        return s->data_in[(addr - R_DATA_IN(0)) / 4];
    case R_CNT_REG:
        return s->cnt_reg;
    case R_CTL_REG:
        return s->ctl_reg;
    case R_IIC_ENABLE:
        return s->iic_enable;
    case R_DATA_OUT(0) ... R_DATA_OUT(BRCMSTB_I2C_DATA_REGS - 1):
        return s->data_out[(addr - R_DATA_OUT(0)) / 4];
    case R_CTLHI_REG:
        return s->ctlhi_reg;
    case R_SCL_PARAM:
        return s->scl_param;
    }
    qemu_log_mask(LOG_GUEST_ERROR, "%s: bad offset 0x%" HWADDR_PRIx "\n",
                  __func__, addr);
    return 0;
}

static void brcmstb_i2c_write(void *opaque, hwaddr addr, uint64_t value,
                              unsigned size)
{
    BrcmstbI2CState *s = opaque;

    switch (addr) {
    case R_CHIP_ADDRESS:
        s->chip_address = value;
        break;
    case R_DATA_IN(0) ... R_DATA_IN(BRCMSTB_I2C_DATA_REGS - 1):
        s->data_in[(addr - R_DATA_IN(0)) / 4] = value;
        break;
    case R_CNT_REG:
        s->cnt_reg = value;
        break;
    case R_CTL_REG:
        s->ctl_reg = value;
        break;
    case R_IIC_ENABLE:
        /* INTRP and NOACK are status: a write clears them */
        s->iic_enable = value & ~(IIC_EN_INTRP | IIC_EN_NOACK);
        if (value & IIC_EN_ENABLE) {
            brcmstb_i2c_transfer(s);
        }
        break;
    case R_CTLHI_REG:
        s->ctlhi_reg = value;
        break;
    case R_SCL_PARAM:
        s->scl_param = value;
        break;
    case R_DATA_OUT(0) ... R_DATA_OUT(BRCMSTB_I2C_DATA_REGS - 1):
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad offset 0x%" HWADDR_PRIx "\n",
                      __func__, addr);
        return;
    }
    brcmstb_i2c_update_irq(s);
}

static const MemoryRegionOps brcmstb_i2c_ops = {
    .read = brcmstb_i2c_read,
    .write = brcmstb_i2c_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void brcmstb_i2c_reset(DeviceState *dev)
{
    BrcmstbI2CState *s = BRCMSTB_I2C(dev);

    if (s->in_transfer) {
        i2c_end_transfer(s->bus);
    }
    s->chip_address = 0;
    memset(s->data_in, 0, sizeof(s->data_in));
    memset(s->data_out, 0, sizeof(s->data_out));
    s->cnt_reg = 0;
    s->ctl_reg = 0;
    s->iic_enable = 0;
    s->ctlhi_reg = 0;
    s->scl_param = 0;
    s->in_transfer = false;
    brcmstb_i2c_update_irq(s);
}

static void brcmstb_i2c_init(Object *obj)
{
    BrcmstbI2CState *s = BRCMSTB_I2C(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &brcmstb_i2c_ops, s,
                          TYPE_BRCMSTB_I2C, BRCMSTB_I2C_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    s->bus = i2c_init_bus(DEVICE(obj), "i2c");
}

static const VMStateDescription vmstate_brcmstb_i2c = {
    .name = TYPE_BRCMSTB_I2C,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(chip_address, BrcmstbI2CState),
        VMSTATE_UINT32_ARRAY(data_in, BrcmstbI2CState, BRCMSTB_I2C_DATA_REGS),
        VMSTATE_UINT32(cnt_reg, BrcmstbI2CState),
        VMSTATE_UINT32(ctl_reg, BrcmstbI2CState),
        VMSTATE_UINT32(iic_enable, BrcmstbI2CState),
        VMSTATE_UINT32_ARRAY(data_out, BrcmstbI2CState,
                             BRCMSTB_I2C_DATA_REGS),
        VMSTATE_UINT32(ctlhi_reg, BrcmstbI2CState),
        VMSTATE_UINT32(scl_param, BrcmstbI2CState),
        VMSTATE_BOOL(in_transfer, BrcmstbI2CState),
        VMSTATE_END_OF_LIST()
    }
};

static void brcmstb_i2c_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, brcmstb_i2c_reset);
    dc->vmsd = &vmstate_brcmstb_i2c;
    dc->desc = "Broadcom STB BSC I2C controller";
}

static const TypeInfo brcmstb_i2c_info = {
    .name = TYPE_BRCMSTB_I2C,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(BrcmstbI2CState),
    .instance_init = brcmstb_i2c_init,
    .class_init = brcmstb_i2c_class_init,
};

static void brcmstb_i2c_register_types(void)
{
    type_register_static(&brcmstb_i2c_info);
}

type_init(brcmstb_i2c_register_types)
