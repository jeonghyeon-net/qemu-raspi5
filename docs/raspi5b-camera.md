# raspi5b: camera pipeline (IMX219, RP1 CFE, PiSP back end)

The Raspberry Pi OS camera stack (libcamera's `rpi/pisp` pipeline handler,
`rpicam-apps`) runs unmodified on `-M raspi5b,cam1=imx219`.

| File | Device (QOM type) | Linux driver / compatible |
|------|-------------------|---------------------------|
| `hw/media/imx219.c` | `imx219` (I2C slave, CSI-2 source) | `imx219` / `sony,imx219` |
| `hw/media/rp1_cfe.c`, `include/hw/media/rp1_cfe.h` | `rp1-cfe` | `rp1-cfe` / `raspberrypi,rp1-cfe` |
| `hw/media/pisp_be.c`, `include/hw/media/pisp_be.h` | `pisp-be` | `pisp_be` / `raspberrypi,pispbe` |
| `hw/media/pisp_common.c`, `include/hw/media/pisp.h` | PiSP structures, compression | – |
| `hw/media/csi2.c`, `include/hw/media/csi2.h` | `csi2-source` interface | – |
| `hw/arm/bcm2712_glue.c` | IOMMU translation (`bcm2712-iommu-memory-region`) | `bcm2712-iommu` |

Kconfig: `IMX219`, `RP1_CFE`, `PISP_BE` are selected by `config RASPI5`.

## Using it

    -M raspi5b,cam1=imx219            # CAM/DISP 1: RP1 I2C4 @0x10, csi1
    -M raspi5b,cam0=imx219            # CAM/DISP 0: RP1 I2C6 @0x10, csi0
    -M raspi5b,cam1=imx219,cam-image=scene.ppm   # binary PPM instead of the test scene

The guest needs the overlay the firmware would load for `camera_auto_detect=1`:
`dtoverlay=imx219` for CAM1, `dtoverlay=imx219,cam0` for CAM0.  The `rpi5`
launcher does this with `--camera imx219[:cam0]` (see the launcher patch).

`imx219` properties: `image` (PPM, P6, 8 or 16 bit), `rotation` (180, as
the overlay says), `moving` (ball and frame counter), `noise`, `shading`
(lens shading matching the tuning file's ALSC tables).  The default scene
is deterministic: colour checker, grey wedge, hue sweep, line pairs, a
ball that moves per frame and the frame number as a bar code.  Colours are
converted to the raw response with the inverse of the tuning's CCM at
4650 K, so libcamera reproduces them.

## Address map and wiring

| Block | Where | IRQ | DMA |
|-------|-------|-----|-----|
| csi0 (CSI2 DMA / DW host+D-PHY / MIPICFG / PiSP FE) | RP1 BAR1 0x110000 (+0x0/+0x4000/+0x10000/+0x14000) | RP1 source 47 | RP1 bus master → PCIe2 → iommu5 |
| csi1 | RP1 BAR1 0x128000 | RP1 source 48 | same |
| PiSP BE | 0x10_0088_0000, 0x4000 | GIC SPI 72 | iommu2 |

PCIe2's inbound path (`dma-memory`) now goes through iommu5, the BE's
through iommu2: both are views where the low 64 GiB pass through the
BCM2712 MMU model (2-level tables, bypass range, address cap, the default
page for faults) and everything above (e.g. MSIs to the MIP) does not.

## Modelling

* A frame is delivered whole at the sensor's frame tick (frame length ×
  line length / pixel rate).  CSI2 channels write it to the buffer armed by
  the last ADDR0 write (normal CSI-2 packing, re-mapped to 16 bits, or
  PiSP-compressed); in FE streaming mode it goes to the Front End.  A
  channel without a buffer, or the FE without a queued job, drops the
  frame without an interrupt, so all of the driver's nodes see the same
  frames.  Frame start and end are signalled together (case 2 of the
  driver's ISR).
* Front End: BLA, per output crop + Bayer box downscale + compression or
  16-bit/8/10/12-bit output; statistics as libcamera's IPA reads them:
  AWB zones, weighted Y histogram, AGC floating regions and row sums, CDAF
  figures of merit.
* Back End: whole-frame processing of a job: decompression, BLC, LSC, WBG,
  bilinear demosaic (or binning when downscaling by ≥1.5), CCM, gamma,
  per-branch CSC, scaling of the tiles' crop to the output size, flips and
  the output formats (YUV420/422 planar, semi-planar, interleaved, RGB888,
  32-bit, 16-bit).  A job completes `job-ns` (1 ms) after it starts.

## Not modelled

DPC, GEQ, TDN, SDN, stitch, CDN, CAC, tone mapping, sharpening, false
colour, saturation control and HOG in the BE (their enable bits are
ignored, TDN/stitch outputs are not written); FE decompression of a
memory input, decompand, DPC and LSC; embedded data (the IMX219 driver
uses none); CSI-2 errors.
Only the IMX219 is provided.  The Lite image's `rpicam-apps` has no
software H.264 encoder, so `rpicam-vid` needs `--codec mjpeg` (or yuv420).
