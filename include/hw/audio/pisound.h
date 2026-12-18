/*
 * Blokas Labs Pisound HAT model
 *
 * Copyright (c) 2026 QEMU raspi5b contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_AUDIO_PISOUND_H
#define HW_AUDIO_PISOUND_H

#include "hw/ssi/ssi.h"
#include "hw/audio/dw_i2s.h"
#include "chardev/char-fe.h"
#include "qemu/fifo8.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_PISOUND "pisound"
OBJECT_DECLARE_SIMPLE_TYPE(PisoundState, PISOUND)

/* Named GPIO inputs (driven by the Pi) */
#define PISOUND_GPIO_OSR            "osr"           /* [0..2] = OSR0..2 */
/* PCM1804 RST and ATtiny RESET, both active low */
#define PISOUND_GPIO_ADC_RESET      "adc-reset"
#define PISOUND_GPIO_MCU_RESET      "mcu-reset"
/* Named GPIO outputs (driven by the HAT) */
#define PISOUND_GPIO_DATA_AVAILABLE "data-available"
#define PISOUND_GPIO_BUTTON         "button"        /* active low */

/* Raspberry Pi header GPIO numbers used by the HAT (pisound overlay) */
#define PISOUND_PIN_SPI_CE0         8
#define PISOUND_PIN_ADC_RESET       12
#define PISOUND_PIN_OSR0            13
#define PISOUND_PIN_OSR2            16
#define PISOUND_PIN_BUTTON          17
#define PISOUND_PIN_MCU_RESET       24
#define PISOUND_PIN_DATA_AVAILABLE  25
#define PISOUND_PIN_OSR1            26

#define PISOUND_MIDI_FIFO           256
#define PISOUND_INFO_MAX            64

struct PisoundState {
    SSIPeripheral parent_obj;

    CharFrontend chr;
    DWI2SState *i2s;
    qemu_irq data_available;
    qemu_irq button_out;

    /* properties */
    char *serial;
    char *id;
    uint32_t fw_version;        /* 0xMMmm, shown as "%x.%02x" */
    uint32_t hw_version;        /* 0xMMmm, shown as "%x.%x" */

    /* MCU state */
    bool mcu_reset;             /* level of the RESET input */
    bool info_mode;
    uint8_t info[PISOUND_INFO_MAX * 2];
    uint32_t info_len;          /* in bytes */
    uint32_t info_pos;
    uint32_t byte_pos;          /* position within the 16-bit word */
    uint8_t tx_hdr;
    uint8_t rx_word[2];
    Fifo8 midi_in;
    bool da_level;

    /* ADC / clocks */
    bool adc_reset;
    bool osr[3];
    uint32_t rate;

    /* button */
    bool button_pressed;
    QEMUTimer *button_timer;

    /* statistics (QOM read-only properties) */
    uint64_t midi_out_bytes;
    uint64_t midi_in_bytes;
    uint32_t led_flashes;
    uint32_t last_led;
};

/*
 * Wire a Pisound to the Raspberry Pi header GPIO lines of @gpio_dev:
 *   @gpio_out_name[n] are the Pi's pin output levels (RP1: "rp1-gpio-out"),
 *   @gpio_in_name[n] are the pin input levels seen by the Pi (RP1:
 *   "rp1-gpio-in").
 * @cs_gpio: GPIO used as SPI chip select for the HAT MCU (8 = CE0, which is
 * what Linux uses on the Pi 5 through cs-gpios); -1 to leave CS unwired
 * (e.g. when it is driven by the SPI controller's native CS output).
 * Either name may be NULL to skip that direction.
 */
void pisound_connect_gpios(DeviceState *pisound, DeviceState *gpio_dev,
                           const char *gpio_in_name,
                           const char *gpio_out_name, int cs_gpio);

/* Select the I2S clock-consumer instance clocked by the HAT's ADC */
void pisound_set_i2s(DeviceState *pisound, DWI2SState *i2s);

/*
 * Create, realize and wire a Pisound HAT:
 *   SPI MCU on @spi_bus chip select 0 (CS from GPIO 8),
 *   GPIOs 12/13/16/17/24/25/26 on @gpio_dev ("rp1-gpio-in"/"rp1-gpio-out"),
 *   ADC/DAC clocks via @i2s (RP1 I2S1), MIDI on @midi (may be NULL).
 */
DeviceState *pisound_attach(SSIBus *spi_bus, DeviceState *gpio_dev,
                            DWI2SState *i2s, Chardev *midi, Error **errp);

#endif
