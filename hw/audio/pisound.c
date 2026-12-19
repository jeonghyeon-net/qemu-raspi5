/*
 * Blokas Labs Pisound HAT model
 *
 * The Pisound carries
 *   - an ATtiny841 MCU on SPI0 CE0 bridging MIDI DIN in/out and the LEDs,
 *     with a "data available" line (GPIO25) and a reset line (GPIO24),
 *   - a PCM1804 ADC acting as I2S clock master: it generates BCLK/LRCLK for
 *     the Pi's clock-consumer I2S (RP1 I2S1 on the Pi 5) at a frame rate
 *     selected by the oversampling pins OSR0..2 (GPIO13/26/16), held in
 *     reset by GPIO12,
 *   - a PCM5102A DAC fed from the same clocks,
 *   - a push button on GPIO17 (active low, pulled up).
 *
 * The MCU implements the protocol of the Linux driver
 * sound/soc/bcm/pisound.c: after reset it streams an information block as
 * 16-bit words (non-zero high byte, payload in the low byte):
 *   count, then per item: size, bytes...  (items: firmware version,
 *   serial number, id, hardware version).
 * Afterwards each 16-bit word sent by the host is a command
 *   0x0f XX  MIDI byte XX to the MIDI output
 *   0xf0 XX  flash the LEDs for XX
 *   0x00 00  no operation
 * and each 16-bit word returned carries a received MIDI byte (high byte
 * non-zero) or 0x0000.  GPIO25 is high while received MIDI bytes are
 * pending.  The MIDI port is bridged to a character device (raw MIDI byte
 * stream).
 *
 * Audio flows through the I2S controller's audio backend; this model only
 * provides the clocks (frame rate, or stopped while the ADC is in reset).
 *
 * Copyright (c) 2026 QEMU raspi5b contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/audio/pisound.h"
#include "migration/vmstate.h"
#include "trace.h"

#define RESP_HDR        0x01    /* any non-zero value is accepted */
#define CMD_NOP         0x00
#define CMD_MIDI_OUT    0x0f
#define CMD_LED         0xf0

static void pisound_update_da(PisoundState *s)
{
    bool da = !s->mcu_reset ? false :
              (!s->info_mode && !fifo8_is_empty(&s->midi_in));

    if (da != s->da_level) {
        s->da_level = da;
        qemu_set_irq(s->data_available, da);
    }
}

static void pisound_info_word(PisoundState *s, uint8_t v)
{
    if (s->info_len + 2 <= sizeof(s->info)) {
        s->info[s->info_len++] = RESP_HDR;
        s->info[s->info_len++] = v;
    }
}

static void pisound_build_info(PisoundState *s)
{
    size_t slen = MIN(strlen(s->serial ?: ""), 10);
    uint8_t id[12];
    size_t idlen = 0;
    const char *p = s->id ?: "";

    /* id: hex string -> up to 12 bytes (validated in realize) */
    while (idlen < sizeof(id) && p[0] && p[1]) {
        id[idlen++] = g_ascii_xdigit_value(p[0]) << 4 |
                      g_ascii_xdigit_value(p[1]);
        p += 2;
    }

    s->info_len = 0;
    pisound_info_word(s, 4);
    /* 0: firmware version, 2 bytes */
    pisound_info_word(s, 2);
    pisound_info_word(s, s->fw_version >> 8);
    pisound_info_word(s, s->fw_version & 0xff);
    /* 1: serial number, < 11 bytes */
    pisound_info_word(s, slen);
    for (size_t i = 0; i < slen; i++) {
        pisound_info_word(s, s->serial[i]);
    }
    /* 2: id, n * 2 < 25 */
    pisound_info_word(s, idlen);
    for (size_t i = 0; i < idlen; i++) {
        pisound_info_word(s, id[i]);
    }
    /* 3: hardware version, 2 bytes */
    pisound_info_word(s, 2);
    pisound_info_word(s, s->hw_version >> 8);
    pisound_info_word(s, s->hw_version & 0xff);
    s->info_pos = 0;
}

static void pisound_mcu_boot(PisoundState *s)
{
    pisound_build_info(s);
    s->info_mode = true;
    s->byte_pos = 0;
    fifo8_reset(&s->midi_in);
    pisound_update_da(s);
}

static void pisound_command(PisoundState *s, uint8_t hdr, uint8_t val)
{
    switch (hdr) {
    case CMD_NOP:
        break;
    case CMD_MIDI_OUT:
        trace_pisound_midi_out(val);
        s->midi_out_bytes++;
        qemu_chr_fe_write_all(&s->chr, &val, 1);
        break;
    case CMD_LED:
        trace_pisound_led(val);
        s->led_flashes++;
        s->last_led = val;
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "pisound: unknown command 0x%02x "
                      "0x%02x\n", hdr, val);
        break;
    }
}

static uint32_t pisound_transfer(SSIPeripheral *dev, uint32_t val)
{
    PisoundState *s = PISOUND(dev);
    uint8_t tx = val, rx;

    if (!s->mcu_reset) {
        return 0;
    }

    if (s->byte_pos == 0) {
        /* start of a 16-bit word: latch the response */
        if (s->info_mode) {
            s->rx_word[0] = s->info[s->info_pos];
            s->rx_word[1] = s->info[s->info_pos + 1];
            s->info_pos += 2;
            if (s->info_pos >= s->info_len) {
                s->info_mode = false;
            }
        } else if (!fifo8_is_empty(&s->midi_in)) {
            s->rx_word[0] = RESP_HDR;
            s->rx_word[1] = fifo8_pop(&s->midi_in);
            trace_pisound_midi_in(s->rx_word[1]);
            s->midi_in_bytes++;
            qemu_chr_fe_accept_input(&s->chr);
        } else {
            s->rx_word[0] = s->rx_word[1] = 0;
        }
        s->tx_hdr = tx;
        rx = s->rx_word[0];
        s->byte_pos = 1;
    } else {
        rx = s->rx_word[1];
        s->byte_pos = 0;
        if (!s->info_mode || s->tx_hdr) {
            pisound_command(s, s->tx_hdr, tx);
        }
    }
    trace_pisound_spi(tx, rx, s->byte_pos);
    pisound_update_da(s);
    return rx;
}

static int pisound_set_cs(SSIPeripheral *dev, bool level)
{
    PisoundState *s = PISOUND(dev);

    /* words are aligned to the start of each chip-select assertion */
    s->byte_pos = 0;
    return 0;
}

/* ---------------------------------------------------------------------- */
/* GPIO inputs                                                            */

static void pisound_update_rate(PisoundState *s)
{
    uint32_t rate = 0;

    if (s->adc_reset) {
        /* OSR pattern as programmed by pisnd_hw_params() */
        if (s->osr[2]) {
            rate = s->osr[1] ? 192000 : 96000;
        } else {
            rate = 48000;
        }
    }
    if (rate != s->rate) {
        s->rate = rate;
        trace_pisound_rate(rate);
    }
    if (s->i2s) {
        dw_i2s_set_sample_rate(s->i2s, s->rate);
    }
}

static void pisound_osr_in(void *opaque, int n, int level)
{
    PisoundState *s = opaque;

    s->osr[n] = level;
    pisound_update_rate(s);
}

static void pisound_adc_reset_in(void *opaque, int n, int level)
{
    PisoundState *s = opaque;

    s->adc_reset = level;
    pisound_update_rate(s);
}

static void pisound_mcu_reset_in(void *opaque, int n, int level)
{
    PisoundState *s = opaque;
    bool old = s->mcu_reset;

    s->mcu_reset = level;
    trace_pisound_reset(1, level);
    if (level && !old) {
        pisound_mcu_boot(s);
    }
    pisound_update_da(s);
}

/* ---------------------------------------------------------------------- */
/* MIDI character device                                                  */

static int pisound_can_receive(void *opaque)
{
    PisoundState *s = opaque;

    return fifo8_num_free(&s->midi_in);
}

static void pisound_receive(void *opaque, const uint8_t *buf, int size)
{
    PisoundState *s = opaque;

    for (int i = 0; i < size && !fifo8_is_full(&s->midi_in); i++) {
        fifo8_push(&s->midi_in, buf[i]);
    }
    pisound_update_da(s);
}

/* ---------------------------------------------------------------------- */
/* Button                                                                 */

static void pisound_set_button(PisoundState *s, bool pressed)
{
    s->button_pressed = pressed;
    trace_pisound_button(pressed);
    qemu_set_irq(s->button_out, !pressed);
}

static void pisound_button_timer(void *opaque)
{
    pisound_set_button(opaque, false);
}

static bool pisound_get_button_prop(Object *obj, Error **errp)
{
    return PISOUND(obj)->button_pressed;
}

static void pisound_set_button_prop(Object *obj, bool value, Error **errp)
{
    PisoundState *s = PISOUND(obj);

    /* the timer exists once the device is realized */
    if (s->button_timer) {
        timer_del(s->button_timer);
    }
    pisound_set_button(s, value);
}

static void pisound_set_click(Object *obj, Visitor *v, const char *name,
                              void *opaque, Error **errp)
{
    PisoundState *s = PISOUND(obj);
    uint32_t ms;

    if (!visit_type_uint32(v, name, &ms, errp)) {
        return;
    }
    if (!s->button_timer) {
        error_setg(errp, "pisound: the device is not realized");
        return;
    }
    pisound_set_button(s, true);
    timer_mod(s->button_timer,
              qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + MAX(ms, 1));
}

/* ---------------------------------------------------------------------- */

void pisound_set_i2s(DeviceState *dev, DWI2SState *i2s)
{
    PisoundState *s = PISOUND(dev);

    s->i2s = i2s;
    pisound_update_rate(s);
}

void pisound_connect_gpios(DeviceState *dev, DeviceState *gpio_dev,
                           const char *gpio_in_name,
                           const char *gpio_out_name, int cs_gpio)
{
    if (gpio_out_name) {
        qdev_connect_gpio_out_named(gpio_dev, gpio_out_name,
                                    PISOUND_PIN_OSR0,
                                    qdev_get_gpio_in_named(dev,
                                        PISOUND_GPIO_OSR, 0));
        qdev_connect_gpio_out_named(gpio_dev, gpio_out_name,
                                    PISOUND_PIN_OSR1,
                                    qdev_get_gpio_in_named(dev,
                                        PISOUND_GPIO_OSR, 1));
        qdev_connect_gpio_out_named(gpio_dev, gpio_out_name,
                                    PISOUND_PIN_OSR2,
                                    qdev_get_gpio_in_named(dev,
                                        PISOUND_GPIO_OSR, 2));
        qdev_connect_gpio_out_named(gpio_dev, gpio_out_name,
                                    PISOUND_PIN_ADC_RESET,
                                    qdev_get_gpio_in_named(dev,
                                        PISOUND_GPIO_ADC_RESET, 0));
        qdev_connect_gpio_out_named(gpio_dev, gpio_out_name,
                                    PISOUND_PIN_MCU_RESET,
                                    qdev_get_gpio_in_named(dev,
                                        PISOUND_GPIO_MCU_RESET, 0));
        if (cs_gpio >= 0) {
            qdev_connect_gpio_out_named(gpio_dev, gpio_out_name, cs_gpio,
                                        qdev_get_gpio_in_named(dev,
                                            SSI_GPIO_CS, 0));
        }
    }
    if (gpio_in_name) {
        qdev_connect_gpio_out_named(dev, PISOUND_GPIO_DATA_AVAILABLE, 0,
                                    qdev_get_gpio_in_named(gpio_dev,
                                        gpio_in_name,
                                        PISOUND_PIN_DATA_AVAILABLE));
        qdev_connect_gpio_out_named(dev, PISOUND_GPIO_BUTTON, 0,
                                    qdev_get_gpio_in_named(gpio_dev,
                                        gpio_in_name, PISOUND_PIN_BUTTON));
        /* propagate the current output levels */
        qemu_set_irq(PISOUND(dev)->data_available, PISOUND(dev)->da_level);
        qemu_set_irq(PISOUND(dev)->button_out,
                     !PISOUND(dev)->button_pressed);
    }
}

DeviceState *pisound_attach(SSIBus *spi_bus, DeviceState *gpio_dev,
                            DWI2SState *i2s, Chardev *midi, Error **errp)
{
    DeviceState *dev = qdev_new(TYPE_PISOUND);

    if (midi) {
        qdev_prop_set_chr(dev, "chardev", midi);
    }
    if (i2s) {
        object_property_set_link(OBJECT(dev), "i2s", OBJECT(i2s),
                                 &error_abort);
    }
    object_property_add_child(qdev_get_machine(), "pisound", OBJECT(dev));
    if (!ssi_realize_and_unref(dev, spi_bus, errp)) {
        return NULL;
    }
    if (gpio_dev) {
        pisound_connect_gpios(dev, gpio_dev, "rp1-gpio-in", "rp1-gpio-out",
                              PISOUND_PIN_SPI_CE0);
    }
    return dev;
}

static void pisound_realize(SSIPeripheral *d, Error **errp)
{
    PisoundState *s = PISOUND(d);

    if (!s->serial) {
        s->serial = g_strdup("PS-0QEMU01");
    }
    if (!s->id) {
        s->id = g_strdup("51454d55504953534f554e44");    /* "QEMUPISOUND" */
    }
    if (strlen(s->serial) > 10) {
        error_setg(errp, "pisound: serial must be at most 10 characters");
        return;
    }
    if (strlen(s->id) > 24 || strlen(s->id) % 2 ||
        strspn(s->id, "0123456789abcdefABCDEF") != strlen(s->id)) {
        error_setg(errp, "pisound: id must be an even number of hex digits, "
                   "at most 24");
        return;
    }
    fifo8_create(&s->midi_in, PISOUND_MIDI_FIFO);
    qemu_chr_fe_set_handlers(&s->chr, pisound_can_receive, pisound_receive,
                             NULL, NULL, s, NULL, true);
    s->button_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, pisound_button_timer,
                                   s);
}

static void pisound_reset_hold(Object *obj, ResetType type)
{
    PisoundState *s = PISOUND(obj);

    /* power-on: lines are pulled such that the HAT runs at 48 kHz */
    s->mcu_reset = true;
    s->adc_reset = true;
    s->osr[0] = true;
    s->osr[1] = s->osr[2] = false;
    s->da_level = false;
    qemu_set_irq(s->data_available, 0);
    pisound_mcu_boot(s);
    timer_del(s->button_timer);
    pisound_set_button(s, false);
    pisound_update_rate(s);
}

static void pisound_init(Object *obj)
{
    PisoundState *s = PISOUND(obj);
    DeviceState *dev = DEVICE(obj);

    qdev_init_gpio_in_named(dev, pisound_osr_in, PISOUND_GPIO_OSR, 3);
    qdev_init_gpio_in_named(dev, pisound_adc_reset_in,
                            PISOUND_GPIO_ADC_RESET, 1);
    qdev_init_gpio_in_named(dev, pisound_mcu_reset_in,
                            PISOUND_GPIO_MCU_RESET, 1);
    qdev_init_gpio_out_named(dev, &s->data_available,
                             PISOUND_GPIO_DATA_AVAILABLE, 1);
    qdev_init_gpio_out_named(dev, &s->button_out, PISOUND_GPIO_BUTTON, 1);

    object_property_add_bool(obj, "button", pisound_get_button_prop,
                             pisound_set_button_prop);
    object_property_set_description(obj, "button",
        "State of the Pisound button (true = pressed)");
    object_property_add(obj, "button-click-ms", "uint32", NULL, NULL,
                        pisound_set_click, NULL, NULL);
    object_property_set_description(obj, "button-click-ms",
        "Press the button and release it after the given time in ms");
    object_property_add_uint64_ptr(obj, "midi-out-bytes", &s->midi_out_bytes,
                                   OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(obj, "midi-in-bytes", &s->midi_in_bytes,
                                   OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "led-flashes", &s->led_flashes,
                                   OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "sample-rate", &s->rate,
                                   OBJ_PROP_FLAG_READ);
}

static const VMStateDescription vmstate_pisound = {
    .name = TYPE_PISOUND,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_SSI_PERIPHERAL(parent_obj, PisoundState),
        VMSTATE_BOOL(mcu_reset, PisoundState),
        VMSTATE_BOOL(info_mode, PisoundState),
        VMSTATE_UINT8_ARRAY(info, PisoundState, PISOUND_INFO_MAX * 2),
        VMSTATE_UINT32(info_len, PisoundState),
        VMSTATE_UINT32(info_pos, PisoundState),
        VMSTATE_UINT32(byte_pos, PisoundState),
        VMSTATE_UINT8(tx_hdr, PisoundState),
        VMSTATE_UINT8_ARRAY(rx_word, PisoundState, 2),
        VMSTATE_FIFO8(midi_in, PisoundState),
        VMSTATE_BOOL(da_level, PisoundState),
        VMSTATE_BOOL(adc_reset, PisoundState),
        VMSTATE_BOOL_ARRAY(osr, PisoundState, 3),
        VMSTATE_UINT32(rate, PisoundState),
        VMSTATE_BOOL(button_pressed, PisoundState),
        VMSTATE_TIMER_PTR(button_timer, PisoundState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property pisound_properties[] = {
    DEFINE_PROP_CHR("chardev", PisoundState, chr),
    DEFINE_PROP_LINK("i2s", PisoundState, i2s, TYPE_DW_I2S, DWI2SState *),
    DEFINE_PROP_STRING("serial", PisoundState, serial),
    DEFINE_PROP_STRING("id", PisoundState, id),
    DEFINE_PROP_UINT32("fw-version", PisoundState, fw_version, 0x0107),
    DEFINE_PROP_UINT32("hw-version", PisoundState, hw_version, 0x0101),
};

static void pisound_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    SSIPeripheralClass *k = SSI_PERIPHERAL_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    k->realize = pisound_realize;
    k->transfer = pisound_transfer;
    k->set_cs = pisound_set_cs;
    k->cs_polarity = SSI_CS_LOW;
    rc->phases.hold = pisound_reset_hold;
    dc->desc = "Blokas Labs Pisound HAT (MIDI MCU, ADC/DAC clocks, button)";
    dc->vmsd = &vmstate_pisound;
    device_class_set_props(dc, pisound_properties);
    set_bit(DEVICE_CATEGORY_SOUND, dc->categories);
}

static const TypeInfo pisound_info = {
    .name = TYPE_PISOUND,
    .parent = TYPE_SSI_PERIPHERAL,
    .instance_size = sizeof(PisoundState),
    .instance_init = pisound_init,
    .class_init = pisound_class_init,
};

static void pisound_register_types(void)
{
    type_register_static(&pisound_info);
}

type_init(pisound_register_types)
