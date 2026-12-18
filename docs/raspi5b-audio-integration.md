# raspi5b: RP1 DMA / I2S / SPI and Pisound integration

This note describes the RP1 audio-path device models on branch `audio` and
how to wire them into the RP1 PCIe endpoint (`hw/misc/rp1.c`) of the
`raspi5b` machine.  The models are standalone SysBus/SSI devices; until RP1
integration lands they are exercised by the test machine
`rp1-audio-testbench` (one CPU that is never started; it exists only for
qtest) and `tests/qtest/rp1-audio-test.c`.

| File | Device (QOM type) | Linux compatible |
|------|-------------------|------------------|
| `hw/dma/dw_axi_dmac.c`, `include/hw/dma/dw_axi_dmac.h` | `dw-axi-dmac` | `snps,axi-dma-1.01a` |
| `hw/audio/dw_i2s.c`, `include/hw/audio/dw_i2s.h` | `dw-i2s` | `snps,designware-i2s` |
| `hw/ssi/dw_apb_ssi.c`, `include/hw/ssi/dw_apb_ssi.h` | `dw-apb-ssi` | `snps,dw-apb-ssi` |
| `hw/audio/pisound.c`, `include/hw/audio/pisound.h` | `pisound` (SSI peripheral) | `blokaslabs,pisound`, `blokaslabs,pisound-spi` |
| `hw/arm/rp1_audio_testbench.c` | machine `rp1-audio-testbench` | – |

Kconfig: `DW_AXI_DMAC`, `DW_I2S`, `DW_APB_SSI`, `PISOUND` (selects `SSI`,
`DW_I2S`) are selected by `config RASPI5`; `RP1_AUDIO_TESTBENCH`
(`default y`, `depends on RASPI5`) additionally selects `SSI_M25P80`.

## Address map, interrupts, DMA handshakes

RP1 peripheral offsets are relative to BAR1 (CPU view `0x1f_0000_0000`, RP1
bus-master view `0xc0_4000_0000`).  IRQ numbers are RP1 interrupt sources
(`rp1_get_source_irq()`), DREQ numbers are DMAC hardware handshake
interfaces (`include/dt-bindings/mfd/rp1.h`).

| Block | Offset | Size | IRQ source | DREQ TX | DREQ RX | Notes (`num-cs` per datasheet 3.6.1) |
|-------|--------|------|-----------|---------|---------|-------|
| DMA   | 0x188000 | 0x1000 | 40 | – | – | 8 channels, 64 handshakes |
| I2S0  | 0x0a0000 | 0x1000 | 14 | 0x20 | 0x1f | clock producer, 4 ch pairs |
| I2S1  | 0x0a4000 | 0x1000 | 15 | 0x22 | 0x21 | clock consumer, 4 ch pairs (Pisound) |
| I2S2  | 0x0a8000 | 0x1000 | 16 | 0x24 | 0x23 | clock consumer, 2 ch pairs |
| SPI8  | 0x04c000 | 0x1000 | 56 | 0x37 | 0x36 | master, 2 CS |
| SPI0  | 0x050000 | 0x1000 | 19 | 0x0d | 0x0c | master, 4 CS; Pi 5 DT uses cs-gpios 8/7 |
| SPI1  | 0x054000 | 0x1000 | 20 | 0x0f | 0x0e | master, 3 CS |
| SPI2  | 0x058000 | 0x1000 | 21 | 0x11 | 0x10 | master, 2 CS |
| SPI3  | 0x05c000 | 0x1000 | 22 | 0x13 | 0x12 | master, 2 CS |
| SPI4  | 0x060000 | 0x1000 | 23 | 0x15 | 0x14 | **slave** instance (not modelled) |
| SPI5  | 0x064000 | 0x1000 | 24 | 0x17 | 0x16 | master, 2 CS |
| SPI6  | 0x068000 | 0x1000 | 54 | 0x33 | 0x32 | master, 3 CS |
| SPI7  | 0x06c000 | 0x1000 | 55 | 0x35 | 0x34 | **slave** instance (not modelled) |

The Linux DT has no `interrupts` for the RP1 I2S blocks (they run in DMA
mode); the I2S IRQ output exists and may be wired to source 14..16 anyway.

## Device interfaces

### `dw-axi-dmac`

* MMIO region 0 (0x1000), sysbus IRQ 0 (combined DMAC interrupt).
* Properties: `dma` (link to `MemoryRegion`, required: the RP1 bus-master
  view, i.e. `rp1_get_dma_mr()`), `dma-channels` (8), `num-handshakes` (64;
  > 16 selects the CFG2 register layout used by Linux for
  `snps,dma-targets = <64>`), `max-block-ts` (0x40000).
* GPIO inputs `"dreq"` (`DW_AXI_DMAC_DREQ`) [0..63]: level-sensitive
  handshake request lines, active high (polarity bits in CFG honoured).
  Also `dw_axi_dmac_request(DWAxiDMACState *, unsigned hs, bool level)`.
* Transfers run in a bottom half (never from inside an MMIO access of the
  DMAC or of a peripheral), one burst (`CTL.SRC/DST_MSIZE`) per handshake
  check, so peripherals may change their DREQ from any context.
* Implemented: common registers (ID, COMPVER `0x3130322a`, CFG, CHEN with
  write-enable bits incl. SUSP/ABORT, CHSUSPREG/CHABORTREG, INTSTATUS,
  COMMONREG_*, RESET self clearing), per-channel SAR/DAR/BLOCK_TS/CTL/CFG/
  LLP/STATUS/SWHSSRC/SWHSDST/BLK_TFR_RESUMEREQ/AXI_ID/AXI_QOS/SSTAT/DSTAT/
  SSTATAR/DSTATAR/INTSTATUS_ENA/INTSTATUS/INTSIGNAL_ENA/INTCLEAR;
  contiguous single block and linked-list multi-block (LLI fetch, LLI_VALID
  check, `LLI_LAST`, CTL write-back with LLI_VALID cleared and STATUS at
  LLI+0x30), memory-to-memory, memory-to-peripheral, peripheral-to-memory,
  hardware and software handshaking, cyclic operation as done by Linux
  (`dw_axi_dma_chan_prep_cyclic` + re-arm in the interrupt handler) and by
  Circle, suspend/resume/disable/abort, decode/slave error reporting.

### `dw-i2s`

* MMIO region 0 (0x1000), sysbus IRQ 0.
* GPIO outputs `"dma-tx-req"` (`DW_I2S_DMA_TX_REQ`), `"dma-rx-req"`
  (`DW_I2S_DMA_RX_REQ`): connect to DMAC `"dreq"` inputs.
* Properties: `audiodev` (QEMU audio backend), `channels` (4; use 2 for
  I2S2), `fifo-depth` (16), `sample-rate` (48000; producer frame rate while
  no `dw_i2s_set_sclk_freq()` was given), `clock-producer` (false; true for
  I2S0).
* Read-only QOM properties `frames-out`, `frames-in` (frame counters).
* `void dw_i2s_set_sample_rate(DWI2SState *, uint32_t hz)`: frame rate of
  the external bit clock for a clock consumer (0 = clock stopped).
* `void dw_i2s_set_sclk_freq(DWI2SState *, uint64_t hz)`: SCLK of a clock
  producer (from RP1 `clk_i2s`); frame rate = sclk / (2 * WSS(CCR)).
* `uint32_t dw_i2s_get_sample_rate(DWI2SState *)`.
* COMP_PARAM_1 = `0x092407fe` (I2S0) / `0x092407ee` (I2S1) / `0x092402ee`
  (I2S2), COMP_PARAM_2 = `0x1224`, COMP_VERSION `0x3131312a`, COMP_TYPE
  `0x445701a0`: FIFO depth 16, 32-bit APB, 32-bit word size, TX+RX, master
  bit set only on I2S0.  These are derived from the RP1 datasheet and the
  Linux driver's decoding, not captured from hardware.
* The first enabled TX/RX channel pair is connected to the audio backend
  (S32 stereo at the frame rate); further enabled pairs are drained / filled
  with silence at the same rate.

### `dw-apb-ssi`

* MMIO region 0 (0x1000), sysbus IRQ 0, SSI bus (name from `bus-name`, or
  automatic), GPIO outputs `"cs"` (`DW_APB_SSI_CS`) [0..num-cs-1] (active
  low; all high after reset), `"dma-tx-req"`, `"dma-rx-req"`.
* Properties: `num-cs` (4), `fifo-depth` (64), `dfs32` (true: DFS in
  CTRLR0[20:16], CTRLR0[3:0] read-only zero, as RP1's v4.02a), `ssi-id`,
  `bus-name`.
* Register set CTRLR0..SPI_CTRLR0 incl. DR window 0x60..0xec, SSI_VERSION_ID
  `0x3430322a`; transmit-and-receive, transmit-only, receive-only (dummy DR
  write starts CTRLR1+1 frames) and EEPROM-read modes; SRL loopback;
  frames > 8 bits are sent as bytes MSB first; FIFO depth / DFS32 / num-cs
  probing as done by `spi-dw-core.c`; polling, interrupt and DMA
  (DMACR/DMATDLR/DMARDLR) operation.  Transfers complete instantly on the
  DR write (SR.BUSY reflects pending data only).

### `pisound`

* SSI peripheral (`TYPE_SSI_PERIPHERAL`, CS active low).  The SPI protocol
  is the one of the ATtiny firmware as used by `sound/soc/bcm/pisound.c`:
  after a rising edge on MCU reset the device streams the info block
  (count 4: firmware version, serial, id, hardware version) as 16-bit
  words, then accepts `0x0f XX` (MIDI out), `0xf0 XX` (LED flash), `0x0000`
  (nop) words and returns `0xHH XX` words (HH != 0) carrying MIDI input.
* GPIO inputs: `"osr"` [0..2] (OSR0..2), `"adc-reset"`, `"mcu-reset"`
  (active low), plus the standard `"ssi-gpio-cs"`.  GPIO outputs:
  `"data-available"` (high while MIDI input is pending), `"button"` (active
  low).
* Properties: `chardev` (raw MIDI byte stream, both directions), `i2s` (link
  to the `dw-i2s` it clocks), `serial` (≤ 10 characters, default
  `PS-0QEMU01`), `id` (≤ 24 hex digits), `fw-version` (0x0107 → "1.07"),
  `hw-version` (0x0101 → "1.1").
* QOM: `button` (bool, read/write: pressed), `button-click-ms` (write:
  press for N ms), read-only `midi-out-bytes`, `midi-in-bytes`,
  `led-flashes`, `sample-rate`.
* Clocking: 48 kHz for OSR (1,0,0), 96 kHz for (1,0,1), 192 kHz for
  (1,1,1) (as programmed by `pisnd_hw_params()`), 0 while `adc-reset` is
  low; the result is passed to `dw_i2s_set_sample_rate()` of the linked I2S.
* Helpers:
  * `void pisound_connect_gpios(DeviceState *pisound, DeviceState *gpio_dev,
    const char *gpio_in_name, const char *gpio_out_name, int cs_gpio)`:
    connects GPIO 13/26/16 (OSR), 12 (ADC reset), 24 (MCU reset) and, if
    `cs_gpio >= 0`, that pin to the Pisound chip select (outputs named
    `gpio_out_name` of `gpio_dev`), and the Pisound outputs to pins 25
    (data available) and 17 (button) of the inputs named `gpio_in_name`.
  * `void pisound_set_i2s(DeviceState *pisound, DWI2SState *i2s)`.
  * `DeviceState *pisound_attach(SSIBus *spi_bus, DeviceState *gpio_dev,
    DWI2SState *i2s, Chardev *midi, Error **errp)`: creates the device as
    `/machine/pisound`, realizes it on `spi_bus` and, if `gpio_dev` is
    given, calls `pisound_connect_gpios(dev, gpio_dev, "rp1-gpio-in",
    "rp1-gpio-out", 8)`.

## GPIO usage (pisound overlay)

| GPIO | Direction (Pi side) | Function |
|------|---------------------|----------|
| 7  | out | SPI0 CE1 (cs-gpios), spidev0.1 |
| 8  | out | SPI0 CE0 (cs-gpios) → Pisound MCU chip select |
| 9/10/11 | – | SPI0 MISO/MOSI/SCLK (native function) |
| 12 | out | ADC reset (`reset-gpios` [0]), low = reset |
| 13 | out | OSR0 (`osr-gpios` [0]) |
| 16 | out | OSR2 (`osr-gpios` [2]) |
| 17 | in, pull-up | button (`button-gpios`, active low) |
| 18–21 | – | I2S1 (clock consumer) BCLK/LRCLK/DIN/DOUT |
| 24 | out | MCU reset (`reset-gpios` [1]), low = reset |
| 25 | in, rising edge IRQ | MCU data available (`data_available-gpios`) |
| 26 | out | OSR1 (`osr-gpios` [1]) |

On the Pi 5 the SPI0 node uses `cs-gpios = <&gpio 8 1>, <&gpio 7 1>`:
Linux keeps SER = BIT(0) and toggles GPIO 8/7.  So the Pisound chip select
must be the RP1 GPIO 8 *output*, not the DW SSI native `cs` output 0 (leave
that unconnected, or connect it only when the GPIO model routes the SPI0
function to pin 8).  The RP1 GPIO model must present an undriven pin 8 as
high; an undriven-low CS would select the Pisound during transfers to other
chip selects (e.g. spidev0.1).

## Wiring sketch for `hw/misc/rp1.c`

```c
#include "hw/dma/dw_axi_dmac.h"
#include "hw/audio/dw_i2s.h"
#include "hw/ssi/dw_apb_ssi.h"
#include "hw/audio/pisound.h"

/* in RP1State: DWAxiDMACState dmac; DWI2SState i2s[3]; DWApbSSIState spi[9]; */

static void rp1_dreq(RP1State *s, DeviceState *dev, const char *name, int hs)
{
    qdev_connect_gpio_out_named(dev, name, 0,
        qdev_get_gpio_in_named(DEVICE(&s->dmac), DW_AXI_DMAC_DREQ, hs));
}

/* realize */
object_property_set_link(OBJECT(&s->dmac), "dma",
                         OBJECT(rp1_get_dma_mr(s)), &error_abort);
sysbus_realize(SYS_BUS_DEVICE(&s->dmac), errp);
rp1_map_peripheral(s, 0x188000,
                   sysbus_mmio_get_region(SYS_BUS_DEVICE(&s->dmac), 0), 1);
sysbus_connect_irq(SYS_BUS_DEVICE(&s->dmac), 0, rp1_get_source_irq(s, 40));

for (i = 0; i < 3; i++) {     /* I2S0/1/2 at 0xa0000 + 0x4000 * i */
    qdev_prop_set_uint32(DEVICE(&s->i2s[i]), "channels", i == 2 ? 2 : 4);
    qdev_prop_set_bit(DEVICE(&s->i2s[i]), "clock-producer", i == 0);
    /* audiodev: inherit from the machine, e.g. via -global dw-i2s.audiodev */
    sysbus_realize(...);
    rp1_map_peripheral(s, 0xa0000 + 0x4000 * i, <mmio 0>, 1);
    sysbus_connect_irq(..., 0, rp1_get_source_irq(s, 14 + i));
    rp1_dreq(s, DEVICE(&s->i2s[i]), DW_I2S_DMA_TX_REQ, 0x20 + 2 * i);
    rp1_dreq(s, DEVICE(&s->i2s[i]), DW_I2S_DMA_RX_REQ, 0x1f + 2 * i);
}
/* RP1 clocks model: dw_i2s_set_sclk_freq(&s->i2s[0], clk_i2s_rate); */

/* SPI0 (num-cs 4); SPI1/2/3/5/6/8 likewise with num-cs from the table */
qdev_prop_set_string(DEVICE(&s->spi[0]), "bus-name", "rp1-spi0");
sysbus_realize(...);
rp1_map_peripheral(s, 0x50000, <mmio 0>, 1);
sysbus_connect_irq(..., 0, rp1_get_source_irq(s, 19));
rp1_dreq(s, DEVICE(&s->spi[0]), DW_APB_SSI_DMA_TX_REQ, 0x0d);
rp1_dreq(s, DEVICE(&s->spi[0]), DW_APB_SSI_DMA_RX_REQ, 0x0c);

/* HAT (machine option, e.g. -M raspi5b,hat=pisound) */
pisound_attach(s->spi[0].bus, DEVICE(s), &s->i2s[1],
               qemu_chr_find("midi"), errp);
```

The test bench (`hw/arm/rp1_audio_testbench.c`) is a complete, compiled
example of the same wiring (without GPIOs).

## Command line

```
-audiodev coreaudio,id=snd            # or wav,path=out.wav / pa / none ...
-global dw-i2s.audiodev=snd
-chardev socket,id=midi,path=/tmp/midi.sock,server=on,wait=off
-global pisound.chardev=midi
```

Button: `qom-set /machine/pisound button true|false`, or
`qom-set /machine/pisound button-click-ms 100` (single click; hold for
≥ 3 s / 7 s etc. triggers the pisound-btn hold actions).

## Guest configuration (Raspberry Pi OS)

`config.txt`:

```
dtparam=spi=on        # not required: the overlay enables spi0 itself
dtoverlay=pisound
```

On BCM2712 the firmware's `overlay_map` maps `pisound` to `pisound-pi5`
(both `.dtbo` files are in the boot partition), which sets
`spi-speed-hz = <100000>` and `compatible = "brcm,bcm2712"`.  When the
firmware is emulated (`-dtb` without the firmware), merge the overlay
yourself, e.g. `dtmerge bcm2712d0-rpi-5-b.dtb out.dtb overlays/pisound-pi5.dtbo`.
The overlay produces:

* `&spi0`: `status = "okay"`; `spidev@0` disabled, `spidev@1` enabled;
  child `pisound_spi@0 { compatible = "blokaslabs,pisound-spi"; reg = <0>;
  spi-max-frequency = <1000000>; spi-speed-hz = <100000>; }`
* `pcm5102a-codec { compatible = "ti,pcm5102a"; }`
* `&sound { compatible = "blokaslabs,pisound"; i2s-controller =
  <&i2s_clk_consumer>; osr-gpios = <&gpio 13 0>, <&gpio 26 0>,
  <&gpio 16 0>; reset-gpios = <&gpio 12 0>, <&gpio 24 0>;
  data_available-gpios = <&gpio 25 0>; button-gpios = <&gpio 17 1>;
  status = "okay"; }` (with a pinctrl for pin 17: input, pull-up)
* `&i2s_clk_consumer` (`rp1_i2s1`, `i2s@a4000`): `status = "okay"`;
  `dmas = <&rp1_dma 0x22>, <&rp1_dma 0x21>`, `dma-maxburst = <4>`.

Expected results:

```
$ aplay -l             # stream name = serial (pisound.c sets it)
card N: pisound [pisound], device 0: PS-0QEMU01 pcm5102a-hifi-0 [...]
$ arecord -l           # same card, capture device
$ amidi -l
Dir Device    Name
IO  hw:N,0    pisound MIDI PS-0QEMU01
$ dmesg | grep -i pisound
pisound: Detected Pisound card:
pisound:   Serial:           PS-0QEMU01
pisound:   Firmware Version: 1.07
pisound:   Hardware Version: 1.1
pisound:   Id:               51454d55504953534f554e44
```

(Not verified on the emulator yet; card numbering and the exact codec
DAI name depend on the kernel and the other enabled audio devices.)  `/sys/kernel/pisound/{serial,id,fw_version,hw_version,led}`
expose the same values; `pisound-btn` (from the `pisound` package) reacts
to the emulated button.

## Known gaps

* Only the first enabled I2S channel pair reaches the audio backend.
* Producer (I2S0) frame rate needs `dw_i2s_set_sclk_freq()` from an RP1
  clock model; without it the `sample-rate` property is used.
* COMP_PARAM values are derived, not captured from real RP1 hardware.
* DMAC: reload / shadow-register multi-block types run as single blocks;
  LLI write-back layout (CTL with LLI_VALID cleared, STATUS at +0x30) is
  modelled after the databook; burst timing is not modelled (a burst
  moves as soon as the handshake is asserted); `dma_finish` / last-burst
  single requests are treated as normal requests.
* SPI transfers complete instantly (no baud-rate timing); dual/quad
  (enhanced SPI) modes and slave mode are not modelled; Microwire frame
  format is not implemented.
* QEMU's audio mixing engine was seen to alter one isolated sample per
  ~2048 frames in the `wav` backend output (the FIFO output of the device
  is exact); the qtest tolerates isolated glitches.
* SPI4 and SPI7 are slave-only instances on RP1; `dw-apb-ssi` models the
  master configuration only.
* The full-system path (Raspberry Pi OS + `dtoverlay=pisound` on
  `-M raspi5b`) has not been run: it needs the RP1 endpoint, its GPIO and
  clock models from the main tree.
