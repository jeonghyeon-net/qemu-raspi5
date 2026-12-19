# raspi5b: RP1 display outputs (DSI, DPI, composite)

The Pi 5's secondary display outputs live in RP1 and have their own DRM
drivers (drivers/gpu/drm/rp1); they do not depend on the HVS/HDMI path.

| output | DT node (label) | QEMU device / console id | RP1 IRQ | overlay |
|---|---|---|---|---|
| DSI0 | `dsi@110000` (`dsi0`) | `rp1-dsi0` | 47 (MIPI0) | `vc4-kms-dsi-7inch,dsi0`, `vc4-kms-dsi-ili9881-7inch,dsi0` |
| DSI1 | `dsi@128000` (`dsi1`) | `rp1-dsi1` | 48 (MIPI1) | `vc4-kms-dsi-7inch`, `vc4-kms-dsi-ili9881-7inch` |
| DPI | `dpi@148000` (`dpi`) | `rp1-dpi` | 49 (VIDEO_OUT) | `vc4-kms-dpi-generic`, other DPI panels |
| composite | `vec@144000` (`vec`) | `rp1-vec` | 49 (VIDEO_OUT) | `vc4-kms-v3d,composite` |

Each output is its own graphic console (console 0 stays the firmware
frame buffer).  Address them by qdev id, e.g. over QMP:

    { "execute": "screendump",
      "arguments": { "filename": "dsi.png", "format": "png", "device": "rp1-dsi1" } }
    { "execute": "input-send-event",
      "arguments": { "device": "rp1-dsi1", "events": [ ... abs x/y, btn left ... ] } }

With `-display cocoa|gtk|sdl` the consoles are selectable in the UI; the
pointer on the DSI console drives the touch screen.

## Model

* `hw/display/rp1_display.c`: the "DPI DMA" scan-out engine (shared by DPI
  and DSI), the VEC DMA front end, the DesignWare MIPI DSI host (command
  FIFOs, D-PHY status/PLL lock) and the VIDEO_OUT_CFG interrupt block.
  Each MIPI port's MIPICFG block (0x120000/0x138000), which turns the DSI
  DMA interrupt into MIPI0/MIPI1, is shared with that port's CSI-2
  receiver and modelled once, by `rp1-cfe` (`hw/media/rp1_cfe.c`): the
  DSI DMA interrupt comes in on its `dsi-dma-irq` GPIO input (INTR bit 1).  Frames are read through RP1's bus-master view, i.e. PCIe2's
  inbound windows and the BCM2712 **iommu5** (the RP1 display/camera nodes
  have `iommus = <&iommu5>`; translation is in `hw/arm/bcm2712_glue.c`).
  Pixel formats come from the engine's IMASK/SHIFT/RGBSZ registers, so
  XRGB/XBGR/ARGB/ABGR 8888, RGB/BGR888 and RGB565 all display, and a DPI
  panel shows the depth its bus format really gets (an 18-bit DPI bus is
  RGB444 on RP1).  vblank/frame-start interrupts at 60 Hz (VEC: 50 or
  59.94 fields/s from the programmed line count); page flips latch at
  vblank; interlaced DPI/VEC modes (field flips from the line-match IRQ)
  are shown as woven frames.
* `hw/display/rpi_touch_display.c`: the Raspberry Pi 7" Touch Display's
  I2C side: `rpi-ts-mcu` (ATTINY88 at 0x45: regulator, bridge/touch
  resets, backlight PWM; the console dims with the PWM and is black while
  the panel is powered off) and `ft5406` (0x38, generic FT5x06 layout,
  polled by edt-ft5x06; axes reversed like the real panel, which the
  overlay's default touchscreen-inverted-x/y undo).  The TC358762 bridge
  only needs its DSI generic writes accepted.
* `hw/display/rpi_touch_display2.c`: Raspberry Pi Touch Display 2 (5"
  and 7", 720x1280 portrait): `rpi-panel-v2-mcu` (0x45, the
  rpi-panel-v2-regulator MCU: POWERON bit 0 takes the LCD out of reset,
  bit 1 powers the touch controller, PWM register = backlight 0..31),
  `gt911` (0x5d: product ID "911", firmware version, the 186-byte
  configuration at 0x8047, point buffer at 0x814e; polled by goodix.c
  since the DISP connectors have no touch interrupt; it NAKs while the
  MCU keeps it unpowered; absolute pointer = one finger, QEMU multi-touch
  events = up to 5) and `ili9881c`, the DSI panel: it takes the
  vendor init sequence (FF 98 81 nn page switches + per-page registers),
  sleep out/display on/off, TE and address mode (bits 1/0 mirror the
  image, which the overlay's `rotation=180` uses) and answers DCS reads
  (power mode 0x0a, 0x0b, 0x0c, IDs 0xda-0xdc = 98 81 0c).  The picture
  appears only with the panel out of reset, awake and on, dimmed by the
  backlight, and only if the host drives the 2 lanes the panel uses.
  The 10.1" Touch Display 2 (`vc4-kms-dsi-ili79600-10-1inch`, 1200x1920,
  4 lanes) uses the same MCU (bit 0 = display supply, bit 1 = touch
  reset), `ili79600a` (the same panel model with FF 5A A5 nn page
  switches) and `ili79600a-ts` (I2C 0x41 + 0x4f, ilitek_v3_ts_i2c.c: u32
  register access 0x25, protocol version, the 97-byte information
  packet with firmware 140.0.6.0 and the 1200x1920 panel size, and
  72-byte 0x5B touch packets with checksum, 10 points; in gesture
  (sleep) mode a touch gives a 0xAA wake-up packet).
* `include/hw/display/mipi_dsi.h`: the interface between the DSI host and
  what is on the link (`panel` link of `rp1-dsi`): command packets go to
  the peripheral, which also tells whether and how the stream shows.

Machine options: `dsi0-panel` / `dsi1-panel` = `none` (default) |
`7inch` | `touch2-7inch` | `touch2-5inch` | `touch2-10inch`.  DISP1's I2C is RP1 i2c4 =
`i2c_csi_dsi`, DISP0's is i2c6.  The connectors are CAM/DISP ports: a
port takes a camera (`cam0`/`cam1`) or a display; asking for both on one
port is an error.  (Before Touch Display 2 support DISP1 had a 7" display
by default; now no display is connected unless asked for, so stock
images with `display_auto_detect=1` boot the same as on a Pi 5 without a
display.)

### display_auto_detect

The firmware's `display_auto_detect=1` (in the stock config.txt) asks the
DISP ports' I2C what is connected and loads the matching overlay.  The
`rpi5` launcher does this for the display it attaches with
`--dsi-panel MODEL[:disp0|disp1]` (MODEL = `7inch`, `touch2-7inch`,
`touch2-5inch`, `touch2-10inch`; repeatable for both ports): it sets
`-M raspi5b,dsi0-panel=...,dsi1-panel=...` and applies
`vc4-kms-dsi-7inch`, `vc4-kms-dsi-ili9881-7inch`,
`vc4-kms-dsi-ili9881-5inch` or `vc4-kms-dsi-ili79600-10-1inch` (with
`dsi0` for DISP0) unless config.txt already loads that overlay (for
example with parameters such as `rotation=180`).

## Verified on Raspberry Pi OS Lite (2026-12-18, 6.18.65+rpt-rpi-2712)

* Touch Display 2 (2026-12-19, `--dsi-panel touch2-7inch` with the stock
  config.txt, i.e. through display_auto_detect): `rpi_touchscreen_v2`,
  `ili9881c-dsi` (`Attach DSI device name=dsi-7inch lanes=2`) and
  `Goodix-TS 11-005d: ID 911, version: 1060` probe; `kmsprint` shows
  `DSI-2 (connected) 720x1280@60.04`; fbcon and `modetest -s
  38:720x1280` appear on `rp1-dsi1` (portrait 720x1280), dimmed with
  `/sys/class/backlight/panel_backlight@1` (0..31); blanking powers the
  panel down and unblanking runs the init sequence again; `evtest` shows
  taps/drags and two-finger touches with the right coordinates; with
  `rotation=180` the panel mirrors the picture.  `touch2-5inch:disp0`
  (DSI-1 on `rp1-dsi0`, with `--camera imx219` on CAM1 capturing at the
  same time), both ports at once (7" on DISP1 + Touch Display 2 on DISP0,
  each touch controller only seeing its own console) and
  `touch2-10inch` (1200x1920, 4 lanes, `ilitek_v3 11-0041: FW AP Version
  140.0.6.0`, touches) work too.  On the Desktop image labwc puts the
  desktop and taskbar on DSI-2 (HDMI extends it) and touches open the
  menu and press dialog buttons.
* `dtoverlay=vc4-kms-dsi-7inch`: rp1dsi binds tc358762, `kmsprint` shows
  `DSI-2 (connected) 800x480@60.03`; fbcon (`con2fbmap 1 1`) and
  `kmstest` (XR24, RG16, `--flip` at ~53 fps under TCG) appear on
  `rp1-dsi1`; `/sys/class/backlight/11-0045` (max 255) dims/blanks the
  console; touches on the console arrive as MT + single-touch events on
  `11-0038 generic ft5x06 (51)` with the right coordinates.  Same with
  `,dsi0` and `dsi0-panel=7inch` (DSI-1 on `rp1-dsi0`), also together
  with `cam1=imx219` + `dtoverlay=imx219` (`rpicam-still` works while
  DSI0 scans out: MIPI0 interrupts for rp1-dsi, MIPI1 for rp1-cfe).
* `dtoverlay=vc4-kms-dpi-generic`: `DPI-1 800x480@59.48`, fbcon and
  kmstest on `rp1-dpi`, flips with vblank interrupts.
* `dtoverlay=vc4-kms-v3d,composite`: `Composite-1` with the NTSC/PAL
  (interlaced and progressive) modes; fbcon at 704x432i, kmstest at
  720x576i (PAL) and 720x480i (NTSC, with flips) on `rp1-vec`.

## Not modelled

* Other DSI panels (the 13.3" display, whose overlay the 2026-12-18
  image does not ship; third-party panels): the DSI host accepts their
  DCS traffic, but there is no panel/I2C model for them.
* The GT911 "int" line is not wired (the DISP connectors have none), so
  the `goodix` overlay for a GT911 on the 40-pin header is not covered.
* The panel MCU ID registers the real firmware probes are not known; the
  launcher, not the emulated firmware, implements `display_auto_detect`.
* DSI/DPI pixel clocks: the frame rate is fixed at 60 Hz whatever the
  mode's clock; RP1 PIO-generated VSYNC for interlaced DPI; the VEC's
  analogue back end (sync, colour burst, test bars).
