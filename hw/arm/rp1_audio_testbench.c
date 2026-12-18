/*
 * RP1 audio/SPI/DMA test bench machine
 *
 * A machine (one CPU, never started) used by the qtests of the RP1
 * DesignWare AXI DMAC, I2S, APB SSI and Pisound models until they are
 * integrated into the RP1 PCIe endpoint model.  It reproduces the RP1
 * address views:
 *
 *   CPU view    0x1f_0000_0000 + off   RP1 peripheral window (PCIe BAR1)
 *   RP1 DMA     0xc0_4000_0000 + off   RP1 peripherals
 *               0x10_0000_0000 + addr  host RAM (PCIe inbound window)
 *   CPU view    0x0 + addr             RAM
 *
 * Peripherals (RP1 offsets): DMAC 0x188000, I2S0 0xa0000 (producer),
 * I2S1 0xa4000, I2S2 0xa8000, SPI0 0x50000 (bus "rp1-spi0"),
 * SPI1 0x54000 (bus "rp1-spi1").  A serial flash (sst25vf016b) sits on
 * SPI0 CS1; with "hat=pisound" a Pisound (/machine/pisound) sits on
 * SPI0 CS0, clocking I2S1.
 *
 * All interrupt outputs and the Pisound outputs are routed to the
 * unnamed GPIO inputs of /machine/probe so a qtest can observe them with
 * a single irq_intercept_in:
 *   0 DMAC, 1 I2S0, 2 I2S1, 3 I2S2, 4 SPI0, 5 SPI1,
 *   6 Pisound data-available (GPIO25), 7 Pisound button (GPIO17)
 *
 * Copyright (c) 2026 QEMU raspi5b contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "hw/core/boards.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/sysbus.h"
#include "hw/core/irq.h"
#include "hw/dma/dw_axi_dmac.h"
#include "hw/audio/dw_i2s.h"
#include "hw/audio/pisound.h"
#include "hw/ssi/dw_apb_ssi.h"
#include "hw/ssi/ssi.h"
#include "system/address-spaces.h"
#include "target/arm/cpu-qom.h"
#include "qom/object.h"

#define TYPE_RP1_AUDIO_TB_MACHINE MACHINE_TYPE_NAME("rp1-audio-testbench")
OBJECT_DECLARE_SIMPLE_TYPE(RP1AudioTBState, RP1_AUDIO_TB_MACHINE)

#define TYPE_RP1_AUDIO_TB_PROBE "rp1-audio-tb-probe"

#define RP1_BAR1_CPU_BASE   0x1f00000000ULL
#define RP1_PERIPH_SIZE     (4 * MiB)
#define RP1_DMA_PERIPH_BASE 0xc040000000ULL
#define RP1_DMA_RAM_BASE    0x1000000000ULL

#define RP1_SPI0_BASE       0x050000
#define RP1_SPI1_BASE       0x054000
#define RP1_I2S0_BASE       0x0a0000
#define RP1_I2S1_BASE       0x0a4000
#define RP1_I2S2_BASE       0x0a8000
#define RP1_DMA_BASE        0x188000

/* RP1 DMA handshake numbers, include/dt-bindings/mfd/rp1.h */
#define RP1_DMA_SPI0_RX     0x0c
#define RP1_DMA_SPI0_TX     0x0d
#define RP1_DMA_SPI1_RX     0x0e
#define RP1_DMA_SPI1_TX     0x0f
#define RP1_DMA_I2S0_RX     0x1f
#define RP1_DMA_I2S0_TX     0x20
#define RP1_DMA_I2S1_RX     0x21
#define RP1_DMA_I2S1_TX     0x22
#define RP1_DMA_I2S2_RX     0x23
#define RP1_DMA_I2S2_TX     0x24

#define PROBE_LINES         16

struct RP1AudioTBState {
    MachineState parent_obj;

    MemoryRegion periph;
    MemoryRegion dma_view;
    MemoryRegion dma_ram_alias;
    MemoryRegion dma_periph_alias;
    MemoryRegion cpu_periph_alias;

    DWAxiDMACState dmac;
    DWI2SState i2s[3];
    DWApbSSIState spi[2];
    DeviceState *probe;

    bool pisound;
};

static void tb_probe_set(void *opaque, int n, int level)
{
}

static void tb_probe_init(Object *obj)
{
    qdev_init_gpio_in(DEVICE(obj), tb_probe_set, PROBE_LINES);
}

static const TypeInfo tb_probe_info = {
    .name = TYPE_RP1_AUDIO_TB_PROBE,
    .parent = TYPE_DEVICE,
    .instance_size = sizeof(DeviceState),
    .instance_init = tb_probe_init,
};

static void tb_map(RP1AudioTBState *s, SysBusDevice *sbd, hwaddr off)
{
    memory_region_add_subregion(&s->periph, off,
                                sysbus_mmio_get_region(sbd, 0));
}

static void tb_dreq(RP1AudioTBState *s, DeviceState *dev, const char *name,
                    int hs)
{
    qdev_connect_gpio_out_named(dev, name, 0,
                                qdev_get_gpio_in_named(DEVICE(&s->dmac),
                                                       DW_AXI_DMAC_DREQ, hs));
}

static void tb_init(MachineState *machine)
{
    RP1AudioTBState *s = RP1_AUDIO_TB_MACHINE(machine);
    MemoryRegion *sysmem = get_system_memory();
    static const hwaddr i2s_base[3] = {
        RP1_I2S0_BASE, RP1_I2S1_BASE, RP1_I2S2_BASE
    };
    static const int i2s_hs[3][2] = {
        { RP1_DMA_I2S0_TX, RP1_DMA_I2S0_RX },
        { RP1_DMA_I2S1_TX, RP1_DMA_I2S1_RX },
        { RP1_DMA_I2S2_TX, RP1_DMA_I2S2_RX },
    };
    static const hwaddr spi_base[2] = { RP1_SPI0_BASE, RP1_SPI1_BASE };
    static const int spi_hs[2][2] = {
        { RP1_DMA_SPI0_TX, RP1_DMA_SPI0_RX },
        { RP1_DMA_SPI1_TX, RP1_DMA_SPI1_RX },
    };
    DeviceState *flash;
    SSIBus *bus0;
    Object *cpu;

    /* qtest accesses memory through the first CPU's address space */
    cpu = object_new(machine->cpu_type);
    object_property_add_child(OBJECT(machine), "cpu", cpu);
    object_property_set_bool(cpu, "start-powered-off", true, &error_abort);
    qdev_realize_and_unref(DEVICE(cpu), NULL, &error_fatal);

    memory_region_add_subregion(sysmem, 0, machine->ram);

    /* RP1 peripheral window, CPU view through BAR1 */
    memory_region_init(&s->periph, OBJECT(s), "rp1-periph", RP1_PERIPH_SIZE);
    memory_region_init_alias(&s->cpu_periph_alias, OBJECT(s),
                             "rp1-bar1", &s->periph, 0, RP1_PERIPH_SIZE);
    memory_region_add_subregion(sysmem, RP1_BAR1_CPU_BASE,
                                &s->cpu_periph_alias);

    /* RP1 bus master view */
    memory_region_init(&s->dma_view, OBJECT(s), "rp1-dma-view", UINT64_MAX);
    memory_region_init_alias(&s->dma_ram_alias, OBJECT(s), "rp1-dma-ram",
                             machine->ram, 0, machine->ram_size);
    memory_region_add_subregion(&s->dma_view, RP1_DMA_RAM_BASE,
                                &s->dma_ram_alias);
    memory_region_init_alias(&s->dma_periph_alias, OBJECT(s),
                             "rp1-dma-periph", &s->periph, 0,
                             RP1_PERIPH_SIZE);
    memory_region_add_subregion(&s->dma_view, RP1_DMA_PERIPH_BASE,
                                &s->dma_periph_alias);

    s->probe = qdev_new(TYPE_RP1_AUDIO_TB_PROBE);
    object_property_add_child(OBJECT(machine), "probe", OBJECT(s->probe));
    qdev_realize_and_unref(s->probe, NULL, &error_fatal);

    /* DMAC */
    object_initialize_child(OBJECT(s), "dmac", &s->dmac, TYPE_DW_AXI_DMAC);
    object_property_set_link(OBJECT(&s->dmac), "dma", OBJECT(&s->dma_view),
                             &error_abort);
    sysbus_realize(SYS_BUS_DEVICE(&s->dmac), &error_fatal);
    tb_map(s, SYS_BUS_DEVICE(&s->dmac), RP1_DMA_BASE);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->dmac), 0,
                       qdev_get_gpio_in(s->probe, 0));

    /* I2S */
    for (int i = 0; i < 3; i++) {
        g_autofree char *name = g_strdup_printf("i2s%d", i);
        DeviceState *dev;

        object_initialize_child(OBJECT(s), name, &s->i2s[i], TYPE_DW_I2S);
        dev = DEVICE(&s->i2s[i]);
        qdev_prop_set_uint32(dev, "channels", i == 2 ? 2 : 4);
        qdev_prop_set_bit(dev, "clock-producer", i == 0);
        sysbus_realize(SYS_BUS_DEVICE(dev), &error_fatal);
        tb_map(s, SYS_BUS_DEVICE(dev), i2s_base[i]);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           qdev_get_gpio_in(s->probe, 1 + i));
        tb_dreq(s, dev, DW_I2S_DMA_TX_REQ, i2s_hs[i][0]);
        tb_dreq(s, dev, DW_I2S_DMA_RX_REQ, i2s_hs[i][1]);
    }

    /* SPI */
    for (int i = 0; i < 2; i++) {
        g_autofree char *name = g_strdup_printf("spi%d", i);
        g_autofree char *bus = g_strdup_printf("rp1-spi%d", i);
        DeviceState *dev;

        object_initialize_child(OBJECT(s), name, &s->spi[i],
                                TYPE_DW_APB_SSI);
        dev = DEVICE(&s->spi[i]);
        qdev_prop_set_uint32(dev, "num-cs", i == 0 ? 4 : 3);
        qdev_prop_set_string(dev, "bus-name", bus);
        sysbus_realize(SYS_BUS_DEVICE(dev), &error_fatal);
        tb_map(s, SYS_BUS_DEVICE(dev), spi_base[i]);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           qdev_get_gpio_in(s->probe, 4 + i));
        tb_dreq(s, dev, DW_APB_SSI_DMA_TX_REQ, spi_hs[i][0]);
        tb_dreq(s, dev, DW_APB_SSI_DMA_RX_REQ, spi_hs[i][1]);
    }

    bus0 = s->spi[0].bus;

    /* serial flash on SPI0 CS1 */
    flash = qdev_new("sst25vf016b");
    qdev_prop_set_uint8(flash, "cs", 1);
    ssi_realize_and_unref(flash, bus0, &error_fatal);
    qdev_connect_gpio_out_named(DEVICE(&s->spi[0]), DW_APB_SSI_CS, 1,
                                qdev_get_gpio_in_named(flash, SSI_GPIO_CS,
                                                       0));

    if (s->pisound) {
        DeviceState *ps = pisound_attach(bus0, NULL, &s->i2s[1], NULL,
                                         &error_fatal);

        qdev_connect_gpio_out_named(DEVICE(&s->spi[0]), DW_APB_SSI_CS, 0,
                                    qdev_get_gpio_in_named(ps, SSI_GPIO_CS,
                                                           0));
        qdev_connect_gpio_out_named(ps, PISOUND_GPIO_DATA_AVAILABLE, 0,
                                    qdev_get_gpio_in(s->probe, 6));
        qdev_connect_gpio_out_named(ps, PISOUND_GPIO_BUTTON, 0,
                                    qdev_get_gpio_in(s->probe, 7));
    }
}

static char *tb_get_hat(Object *obj, Error **errp)
{
    return g_strdup(RP1_AUDIO_TB_MACHINE(obj)->pisound ? "pisound" : "none");
}

static void tb_set_hat(Object *obj, const char *value, Error **errp)
{
    if (!strcmp(value, "pisound")) {
        RP1_AUDIO_TB_MACHINE(obj)->pisound = true;
    } else if (!strcmp(value, "none")) {
        RP1_AUDIO_TB_MACHINE(obj)->pisound = false;
    } else {
        error_setg(errp, "unknown HAT '%s' (supported: none, pisound)", value);
    }
}

static void tb_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->desc = "RP1 audio/SPI/DMA test bench (for qtest)";
    mc->init = tb_init;
    mc->max_cpus = 1;
    mc->default_cpu_type = ARM_CPU_TYPE_NAME("cortex-a76");
    mc->default_ram_size = 128 * MiB;
    mc->default_ram_id = "ram";
    mc->no_parallel = 1;
    mc->no_floppy = 1;
    mc->no_cdrom = 1;
    object_class_property_add_str(oc, "hat", tb_get_hat, tb_set_hat);
    object_class_property_set_description(oc, "hat",
        "HAT to attach: none (default) or pisound (SPI0 CS0, I2S1)");
}

static const TypeInfo tb_info = {
    .name = TYPE_RP1_AUDIO_TB_MACHINE,
    .parent = TYPE_MACHINE,
    .instance_size = sizeof(RP1AudioTBState),
    .class_init = tb_class_init,
};

static void tb_register_types(void)
{
    type_register_static(&tb_probe_info);
    type_register_static(&tb_info);
}

type_init(tb_register_types)
