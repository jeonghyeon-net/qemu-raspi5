# raspi5b: BCM2712 HEVC decoder

The Raspberry Pi 5's stateless HEVC decoder (`brcm,bcm2712-hevc-dec`,
`raspberrypi,hevc-dec`; Linux `drivers/media/platform/raspberrypi/hevc_dec`,
`/dev/video19`, used by FFmpeg's `-hwaccel drm` / v4l2-request path) is
modelled by `bcm2712-hevc`.

| File | Contents |
|------|----------|
| `hw/misc/bcm2712_hevc.c`, `include/hw/misc/bcm2712_hevc.h` | device: registers, command FIFO, interrupts, IOMMU, SAND I/O |
| `hw/misc/bcm2712_hevc_dec.c`, `hw/misc/bcm2712_hevc_dec.h` | HEVC Main/Main 10 slice-data decoder (H.265 6.4, 7.3.8, 8.4-8.7, 9.3) |
| `contrib/bcm2712-hevc/replay.c` | host tool replaying pictures recorded with the `dump` property |

No external library is used; the device is built whenever `RASPI5` is
(`config BCM2712_HEVC`, selected by `config RASPI5`).

## Wiring

| Region | Address | Size |
|--------|---------|------|
| `hevc` | `0x10_0080_0000` | `0x10000` |
| `intc` | `0x10_0084_0000` | `0x1000` |

Interrupt: GIC SPI 98.  The clock (firmware clock 11) is provided by the
firmware model.  The block masters through `iommu2` (`0x10_0000_5100`):
the SoC links its `dma` property to `bcm2712_glue_iommu_dma_mr(glue, 2)`,
the translating view it shares with the PiSP back end.  `raspi5_fw.c` no
longer disables the decoder's DT node.

## Operation

The driver runs each picture in two phases.

* Phase 1 starts on the write of `RPI_CFBASE`.  The command FIFO
  (`RPI_CFNUM` 64-bit entries: register offset, value) holds, per slice
  segment, `RPI_BFBASE/BFNUM/BFCONTROL` (slice data), the 154 initial
  CABAC context states (`0x1000`), the slice messages (`0x4000`: reference
  lists with POCs and weights, deblocking parameters, QP offsets),
  SPS/PPS/SLICE words, scaling factors (`0x2000`) and the tile/WPP entry
  points (`TILESTART`, `MODE`, `CONTROL`).  The model records all of this,
  copying the slice data (emulation prevention bytes removed) because the
  driver releases the bitstream after phase 1, keyed by `RPI_PUWBASE`.
  It sets `RPI_CFSTATUS = RPI_CFNUM` and raises ACTIVE1.  The PU and
  coefficient buffers are not written.
* Phase 2 starts on the write of `RPI_NUMROWS`.  The model looks up the job
  by `RPI_PURBASE` and decodes the whole picture on a worker thread.  Reference
  pictures come from guest memory (`RPI_REFYBASE0..15`), collocated motion
  from `RPI_COLBASE` and the picture's own motion goes to `RPI_MVBASE`
  (16 bytes per 16x16 block, model-defined layout; the driver only passes
  these buffers between pictures).  Output and references use the SAND
  layout (128-byte columns; 8-bit, or 10-bit packed three samples per
  32-bit word), so `NV12MT_COL128`, `NV12MT_10_COL128` and the single-plane
  variants all go through the generic `OUTY/OUTC` base and stride registers.
  Then ACTIVE2 is raised from a bottom half.

`-global bcm2712-hevc.dump=FILE` records every picture for
`contrib/bcm2712-hevc/replay.c`.

## Results

Raspberry Pi OS Lite (kernel 6.18.65+rpt-rpi-2712, ffmpeg
7.1.6-0+deb13u1+rpt1) probes `rpi-hevc-dec` (`v4l2-ctl --list-devices`
lists `/dev/video19` and `/dev/media0`).  `ffmpeg -hwaccel drm -i clip -f framemd5`
in the guest matches host software decoding frame for frame, with two
interrupts per frame, for:

* 16 libx265 clips (458 frames): 8 and 10 bit, WPP and non-WPP, three
  slices per picture, CTB 16/32/64, AMP, weighted prediction, transform
  skip, scaling lists, lossless and cu-lossless, cu_qp_delta with chroma
  QP offsets, open GOP, P-only, and sizes from 352x288 through 426x240
  (cropped) to 1920x1080 and 3840x2160 (10 bit);
* 6 HM 20.0 clips (30 frames): uniform and non-uniform tiles, loop filter
  not across tiles, several slices per tile, dependent slice segments
  with WPP, 10-bit tiles with dependent segments, and PCM (8 and 10 bit,
  with and without `pcm_loop_filter_disabled_flag`).

Three concurrent decodes also match.  Long-term reference pictures are
implemented but have not been tested.  Tiles together with WPP are not
handled; Main and Main 10 do not allow that combination, and the driver
does not support it either.

## Display

With vc4 KMS the decoded pictures can be shown without a copy: the HVS
(`bcm2712_hvs.c`) scans out NV12 in SAND128/SAND256 columns and P030
(10-bit SAND128), the layouts the decoder writes, through `iommu4`.  For
example, with the Raspberry Pi FFmpeg's DRM output device:

    ffmpeg -hwaccel drm -hwaccel_output_format drm_prime -i clip.mkv -f vout_drm -

imports the decoder's capture buffers as `NV12`/`P030` frame buffers with
`DRM_FORMAT_MOD_BROADCOM_SAND128` (column height from the pitch) on an
overlay plane, scaled to the HDMI mode.  Screen dumps of 720p and 1080p
8-bit and 360p and 2160p 10-bit clips match the software-decoded frames
(PSNR 59-68 dB, the difference being the HVS model's 8-bit conversion).
