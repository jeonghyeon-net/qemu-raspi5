# raspi5b: RP1 display outputs (DSI, DPI, composite)

The Pi 5's secondary display outputs live in RP1 and have their own DRM
drivers (drivers/gpu/drm/rp1); they do not depend on the HVS/HDMI path.

| output | DT node (label) | QEMU device / console id | RP1 IRQ | overlay |
|---|---|---|---|---|
| DSI0 | `dsi@110000` (`dsi0`) | `rp1-dsi0` | 47 (MIPI0) | `vc4-kms-dsi-7inch,dsi0` |
| DSI1 | `dsi@128000` (`dsi1`) | `rp1-dsi1` | 48 (MIPI1) | `vc4-kms-dsi-7inch` |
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

Machine options: `dsi0-panel` / `dsi1-panel` = `none` | `7inch`
(default: a 7" display on DISP1, whose I2C is RP1 i2c4 = `i2c_csi_dsi`;
DISP0 uses i2c6).  The connectors are CAM/DISP ports: a port takes a
camera (`cam0`/`cam1`) or a display, so DISP1's default display gives way
to `cam1=imx219`, and asking for both on one port is an error.

## Verified on Raspberry Pi OS Lite (2026-12-18, 6.18.65+rpt-rpi-2712)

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

* Raspberry Pi Touch Display 2 (`vc4-kms-dsi-ili9881-*`: v2 MCU + Goodix
  GT911) and other DSI panels: the DSI host accepts their DCS traffic, but
  there is no I2C MCU/touch model for them.
* The firmware's `display_auto_detect` (it would add the 7" overlay by
  itself when the panel answers on I2C).
* DSI/DPI pixel clocks: the frame rate is fixed at 60 Hz whatever the
  mode's clock; RP1 PIO-generated VSYNC for interlaced DPI; the VEC's
  analogue back end (sync, colour burst, test bars).
