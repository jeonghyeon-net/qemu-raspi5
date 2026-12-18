# raspi5b: RP1 DMA / I2S / SPI and Pisound integration

This note describes the RP1 audio-path device models (DMA controller, I2S,
SPI and the Pisound HAT) and how they are wired into the RP1 PCIe endpoint
(`hw/misc/rp1.c`) of the `raspi5b` machine.  The models are also exercised
standalone by the test machine `rp1-audio-testbench` (one CPU that is never
started; it exists only for qtest) and `tests/qtest/rp1-audio-test.c`.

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
must be the RP1 GPIO 8 *output*; RP1 routes it there (see below) and
connects the DW SSI `cs` output only while pin 8 is in its SPI0 function.
The RP1 GPIO model presents an undriven pin 8 as high; an undriven-low CS
would select the Pisound during transfers to other chip selects (e.g.
spidev0.1).

## RP1 integration (`hw/misc/rp1.c`)

`RP1State` embeds `DWAxiDMACState dmac`, `DWI2SState i2s[3]` and
`DWApbSSIState spi[9]` (children `dmac`, `i2s0..2`, `spi0..3,5,6,8`;
`spi4`/`spi7` are SPI slaves and are not modelled).  Realize:

* `dmac`: `dma` link = `rp1_get_dma_mr()` (the RP1 view that reaches host
  memory through the PCIe outbound window), MMIO at 0x188000, IRQ source 40.
  Every I2S/SPI DREQ output goes to `DW_AXI_DMAC_DREQ` *n* with the DREQ
  numbers of the table above.
* `i2s0..2`: `channels` 4/4/2, `clock-producer` only on I2S0, MMIO at
  0xa0000/0xa4000/0xa8000, IRQ 14/15/16, DREQs 0x20/0x1f, 0x22/0x21,
  0x24/0x23.  RP1 property `audiodev` is passed to all three.
* `spi0..8`: `num-cs` 4/3/2/2/–/2/3/–/2, `bus-name` `rp1-spiN`, `ssi-id`
  N, MMIO/IRQ/DREQs from the table.
* I2S0 frame clock: the RP1 clocks block is a register file; on every
  write (and at reset) `rp1_update_i2s_clock()` derives `clk_i2s` from
  `CLK_I2S_CTRL` (AUXSRC: xosc / pll_audio / pll_audio_sec), `CLK_I2S_DIV_INT`
  and the PLL_AUDIO registers (FBDIV, PRIM post-dividers, SEC divider) and
  calls `dw_i2s_set_sclk_freq(&s->i2s[0], hz)` when it changes.  Linux sets
  `clk_i2s` to rate × 64 (e.g. 6.144 MHz for 48 kHz) and the producer then
  runs at `sclk / (2 × wss)`.
* SPI chip selects: Linux on the Pi 5 drives chip selects as GPIOs
  (`cs-gpios`, SER stays BIT(0)), bare-metal code may use the controller's
  own CSn with the pin in its SPI function.  At machine-init-done, RP1
  connects every SSI peripheral on `rp1-spiN` (by its `cs` index) to a
  small mux: if the header pin of CSn[k] (SPI0: GPIO 8/7/3/2, SPI1:
  18/17/16, SPI2: 0/24, SPI3: 4/25, SPI5: 12/26) is not in its SPI
  function, the device follows the pin level from `rp1-gpio-out`,
  otherwise the controller's `cs` output.  RP1 GPIO resets with pulls up on
  GPIO 0–8, so an undriven CS reads high (deselected).  Pins already used
  by something else (`rp1-gpio-out` connected) keep their user; the CS
  then follows the controller only (a warning is printed).
* `hw/arm/raspi5.c` adds machine options `audiodev=` (the standard
  machine audiodev property; forwarded SoC → RP1 → I2S), `hat=none|pisound`
  and `midi=<chardev id>`.  `hat=pisound` calls `pisound_attach()` on
  `rp1-spi0` with I2S1 as the clock consumer and connects the Pisound
  GPIOs to RP1 `rp1-gpio-in/out` (its chip select is SPI0 CS0 → GPIO 8 via
  the mux above).  The device is `/machine/pisound`.

## Command line

```
-M raspi5b,hat=pisound,audiodev=snd,midi=midi
-audiodev coreaudio,id=snd            # or wav,path=out.wav / pa / none ...
-chardev socket,id=midi,path=/tmp/midi.sock,server=on,wait=off
```

Without `hat=`, `-global dw-i2s.audiodev=snd` still works, and any SSI
peripheral can be put on an RP1 SPI bus, e.g.
`-drive file=flash.bin,if=none,id=fl,format=raw
-device sst25vf016b,bus=rp1-spi0,cs=1,drive=fl` (→ `/dev/spidev0.1`).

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
card 0: pisound [pisound], device 0: PS-0QEMU01 snd-soc-dummy-dai-0 [...]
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

`/sys/kernel/pisound/{serial,id,version,hw_version}` expose the same
values; `led` is write-only (`echo 5 > led` increments the device's
`led-flashes` property).

## Verification on Raspberry Pi OS (kernel 6.18.65+rpt-rpi-2712)

Booted with the launcher's DTB (`dtoverlay=pisound` merged) and
`-M raspi5b,stepping=d0,hat=pisound,audiodev=snd0,midi=midi
-audiodev wav,id=snd0,path=out.wav`:

* dmesg: `dw_axi_dmac_platform 1f00188000.dma: DesignWare AXI DMA
  Controller, 8 channels`; `pisound: Detected Pisound card: ... Serial:
  PS-0QEMU01, Firmware Version: 1.07, Hardware Version: 1.1`.
* `aplay -l`/`arecord -l`: card 0 pisound as above; `amidi -l`:
  `IO hw:0,0 pisound MIDI PS-0QEMU01`.
* `aplay -D hw:0,0` of a 3 s 440/660 Hz S16 file (real 3.7 s): the wav
  file holds 3 s of 439/659 Hz at the right level; 2 s files at 48 kHz S16,
  96 kHz S32 and 192 kHz S16 (500/1000/2000 Hz) come out at the right
  pitch; `speaker-test -c 2 -t sine` gives 1 kHz on L, then on R.
* `arecord -D hw:0,0 -r 48000 -f S32_LE -d 2` (wav has no input, so the
  I2S clock runs on a timer and records zeros): 2.09 s, 768044-byte file.
* MIDI: `amidi -S '90 3C 7F 80 3C 00'` arrives on the chardev; bytes sent
  into the chardev are printed by `amidi -d`.
* Button: `qom-set ... button-click-ms` → `gpiomon gpiochip0 17` sees the
  falling/rising edges (the `pisound-btn` daemon is not installed in the
  image; it uses the same libgpiod edge events).
* I2S0 producer: `dtoverlay=hifiberry-dac` → `card 0: sndrpihifiberry`,
  `clk_i2s` = 6144000, the voice opens at 47999 Hz (integer PLL divider
  rounding) and 96000 Hz, the tones come out at the right pitch.
* Plain SPI (`dtparam=spi=on`, sst25vf016b on `rp1-spi0` cs 1): through
  `/dev/spidev0.1` JEDEC `bf 25 41`, reads of 32/60/64/200/2044 bytes match
  the image (the larger ones go through the DMAC), SPI_LOOP transfers of
  3000 bytes loop back; `/dev/spidev0.0` (no device) reads zeros.
* Ethernet (slirp ping), USB host controllers and boot to login unchanged.

## Known gaps

* Only the first enabled I2S channel pair reaches the audio backend.
* A backend without input (wav) records silence; the I2S clock then runs
  on a 1 ms `QEMU_CLOCK_VIRTUAL` timer.  An output voice that runs dry is
  padded with silence (`underrun-frames`), so the stream keeps time.
* With the wav backend, 192 kHz playback finishes faster than real time
  (2 s in about 1.7 s); 48 and 96 kHz are paced correctly.
* The SPI chip-select mux samples the pin function only when the CS or pin
  level changes.
* COMP_PARAM values are derived, not captured from real RP1 hardware.
* DMAC: reload / shadow-register multi-block types run as single blocks;
  LLI write-back layout (CTL with LLI_VALID cleared, STATUS at +0x30) is
  modelled after the databook; burst timing is not modelled (a burst
  moves as soon as the handshake is asserted); `dma_finish` / last-burst
  single requests are treated as normal requests.
* QEMU's audio mixing engine was seen to alter one isolated sample per
  ~2048 frames in the `wav` backend output (the FIFO output of the device
  is exact); the qtest tolerates isolated glitches.
* SPI4 and SPI7 are slave-only instances on RP1; `dw-apb-ssi` models the
  master configuration only.
* `pisound-btn` itself was not run (not in the image); MIDI/LED/button were
  checked with `amidi`, sysfs and `gpiomon`.
