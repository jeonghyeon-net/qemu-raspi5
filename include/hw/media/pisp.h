/*
 * Raspberry Pi PiSP (Front End in RP1, Back End in BCM2712): the
 * configuration and statistics layouts the hardware shares with Linux
 * (include/uapi/linux/media/raspberrypi/pisp_*.h, libpisp) and the
 * helpers both blocks use (raw compression).
 *
 * The structures below follow the Linux UAPI headers
 * (Copyright (C) 2021 - Raspberry Pi Ltd., GPL-2.0-only WITH
 * Linux-syscall-note); they are re-declared with QEMU types.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MEDIA_PISP_H
#define HW_MEDIA_PISP_H

/* ---------------------------------------------------------------------- */
/* Common */

typedef struct QEMU_PACKED PispImageFormat {
    uint16_t width;
    uint16_t height;
    uint32_t format;
    int32_t stride;
    int32_t stride2;
} PispImageFormat;

#define PISP_FMT_BPS_MASK               0x00000003
#define PISP_FMT_BPS_8                  0x00000000
#define PISP_FMT_BPS_10                 0x00000001
#define PISP_FMT_BPS_12                 0x00000002
#define PISP_FMT_BPS_16                 0x00000003
#define PISP_FMT_PLANARITY_MASK         0x00000030
#define PISP_FMT_INTERLEAVED            0x00000000
#define PISP_FMT_SEMI_PLANAR            0x00000010
#define PISP_FMT_PLANAR                 0x00000020
#define PISP_FMT_SAMPLING_MASK          0x00000300
#define PISP_FMT_SAMPLING_444           0x00000000
#define PISP_FMT_SAMPLING_422           0x00000100
#define PISP_FMT_SAMPLING_420           0x00000200
#define PISP_FMT_ORDER_SWAPPED          0x00001000
#define PISP_FMT_SHIFT_MASK             0x000f0000
#define PISP_FMT_SHIFT_SHIFT            16
#define PISP_FMT_BPP_32                 0x00100000
#define PISP_FMT_COMPRESSION_MASK       0x03000000
#define PISP_FMT_COMPRESSION_SHIFT      24
#define PISP_FMT_THREE_CHANNEL          0x40000000

enum {
    PISP_BAYER_RGGB = 0,
    PISP_BAYER_GBRG = 1,
    PISP_BAYER_BGGR = 2,
    PISP_BAYER_GRBG = 3,
    PISP_BAYER_GREYSCALE = 128,
};

typedef struct QEMU_PACKED PispBlaConfig {
    uint16_t black_level_r;
    uint16_t black_level_gr;
    uint16_t black_level_gb;
    uint16_t black_level_b;
    uint16_t output_black_level;
    uint8_t pad[2];
} PispBlaConfig;

typedef struct QEMU_PACKED PispWbgConfig {
    uint16_t gain_r;
    uint16_t gain_g;
    uint16_t gain_b;
    uint8_t pad[2];
} PispWbgConfig;

/* Used for both compression and decompression */
typedef struct QEMU_PACKED PispCompressConfig {
    uint16_t offset;
    uint8_t pad;
    uint8_t mode;       /* bit 0: quantised blocks, bit 1: companding */
} PispCompressConfig;

typedef struct QEMU_PACKED PispAxiConfig {
    uint8_t maxlen_flags;
    uint8_t cache_prot;
    uint16_t qos;
} PispAxiConfig;

/* ---------------------------------------------------------------------- */
/* Front End (RP1) */

#define PISP_FE_NUM_OUTPUTS             2

#define PISP_FE_ENABLE_INPUT            0x000001
#define PISP_FE_ENABLE_DECOMPRESS       0x000002
#define PISP_FE_ENABLE_DECOMPAND        0x000004
#define PISP_FE_ENABLE_BLA              0x000008
#define PISP_FE_ENABLE_DPC              0x000010
#define PISP_FE_ENABLE_STATS_CROP       0x000020
#define PISP_FE_ENABLE_DECIMATE         0x000040
#define PISP_FE_ENABLE_BLC              0x000080
#define PISP_FE_ENABLE_CDAF_STATS       0x000100
#define PISP_FE_ENABLE_AWB_STATS        0x000200
#define PISP_FE_ENABLE_RGBY             0x000400
#define PISP_FE_ENABLE_LSC              0x000800
#define PISP_FE_ENABLE_AGC_STATS        0x001000
#define PISP_FE_ENABLE_CROP(i)          (0x010000 << (4 * (i)))
#define PISP_FE_ENABLE_DOWNSCALE(i)     (0x020000 << (4 * (i)))
#define PISP_FE_ENABLE_COMPRESS(i)      (0x040000 << (4 * (i)))
#define PISP_FE_ENABLE_OUTPUT(i)        (0x080000 << (4 * (i)))

#define PISP_FLOATING_STATS_NUM_ZONES   4
#define PISP_AGC_STATS_NUM_BINS         1024
#define PISP_AGC_STATS_SIZE             16
#define PISP_AGC_STATS_NUM_ZONES        (PISP_AGC_STATS_SIZE * \
                                         PISP_AGC_STATS_SIZE)
#define PISP_AGC_STATS_NUM_ROW_SUMS     512
#define PISP_AWB_STATS_SIZE             32
#define PISP_AWB_STATS_NUM_ZONES        (PISP_AWB_STATS_SIZE * \
                                         PISP_AWB_STATS_SIZE)
#define PISP_CDAF_STATS_SIZE            8
#define PISP_CDAF_STATS_NUM_FOMS        (PISP_CDAF_STATS_SIZE * \
                                         PISP_CDAF_STATS_SIZE)
#define PISP_FE_DECOMPAND_LUT_SIZE      65
#define PISP_FE_LSC_LUT_SIZE            16

typedef struct QEMU_PACKED PispFeConfig {
    /* I/O */
    uint32_t stats_addr[2];
    uint32_t output_addr[PISP_FE_NUM_OUTPUTS][2];
    uint32_t input_addr[2];
    uint16_t input_frame_id;
    uint16_t input_pad;
    /* global */
    uint32_t enables;
    uint8_t bayer_order;
    uint8_t global_pad[3];
    /* input */
    uint8_t streaming;
    uint8_t input_pad1[3];
    PispImageFormat input_format;
    uint8_t input_axi[4];
    uint8_t holdoff;
    uint8_t input_pad2[3];
    PispCompressConfig decompress;
    struct QEMU_PACKED {
        uint16_t lut[PISP_FE_DECOMPAND_LUT_SIZE];
        uint16_t pad;
    } decompand;
    PispBlaConfig bla;
    uint8_t dpc[4];
    struct QEMU_PACKED {
        uint16_t offset_x, offset_y, width, height;
    } stats_crop;
    uint32_t spare1;
    PispBlaConfig blc;
    struct QEMU_PACKED {
        uint16_t gain_r, gain_g, gain_b;
        uint8_t maxflag;
        uint8_t pad;
    } rgby;
    struct QEMU_PACKED {
        uint8_t shift;
        uint8_t pad0;
        uint16_t scale;
        uint16_t centre_x;
        uint16_t centre_y;
        uint16_t lut[PISP_FE_LSC_LUT_SIZE];
    } lsc;
    struct QEMU_PACKED {
        uint16_t offset_x, offset_y, size_x, size_y;
        uint8_t weights[PISP_AGC_STATS_NUM_ZONES / 2];
        uint16_t row_offset_x, row_offset_y, row_size_x, row_size_y;
        uint8_t row_shift;
        uint8_t float_shift;
        uint8_t pad1[2];
    } agc;
    struct QEMU_PACKED {
        uint16_t offset_x, offset_y, size_x, size_y;
        uint8_t shift;
        uint8_t pad[3];
        uint16_t r_lo, r_hi, g_lo, g_hi, b_lo, b_hi;
    } awb;
    struct QEMU_PACKED {
        uint16_t noise_constant, noise_slope;
        uint16_t offset_x, offset_y, size_x, size_y;
        uint16_t skip_x, skip_y;
        uint32_t mode;
    } cdaf;
    struct QEMU_PACKED {
        uint16_t offset_x, offset_y, size_x, size_y;
    } floating[PISP_FLOATING_STATS_NUM_ZONES];
    uint8_t output_axi[8];
    struct QEMU_PACKED {
        struct QEMU_PACKED {
            uint16_t offset_x, offset_y, width, height;
        } crop;
        struct QEMU_PACKED {
            uint8_t xin, xout, yin, yout;
            uint8_t flags;
            uint8_t pad[3];
            uint16_t output_width, output_height;
        } downscale;
        PispCompressConfig compress;
        PispImageFormat format;
        uint16_t ilines;
        uint8_t pad[2];
        uint32_t pad2;
    } ch[PISP_FE_NUM_OUTPUTS];
} PispFeConfig;

typedef struct QEMU_PACKED PispFeStats {
    struct QEMU_PACKED {
        uint32_t r_sum, g_sum, b_sum, counted;
    } awb[PISP_AWB_STATS_NUM_ZONES],
      awb_floating[PISP_FLOATING_STATS_NUM_ZONES];
    uint32_t row_sums[PISP_AGC_STATS_NUM_ROW_SUMS];
    uint32_t histogram[PISP_AGC_STATS_NUM_BINS];
    struct QEMU_PACKED {
        uint64_t y_sum;
        uint32_t counted;
        uint32_t pad;
    } agc_floating[PISP_FLOATING_STATS_NUM_ZONES];
    uint64_t foms[PISP_CDAF_STATS_NUM_FOMS];
    uint64_t cdaf_floating[PISP_FLOATING_STATS_NUM_ZONES];
} PispFeStats;

/* ---------------------------------------------------------------------- */
/* Back End (BCM2712) */

#define PISP_BE_NUM_OUTPUTS             2
#define PISP_BE_NUM_TILES               64

#define PISP_BE_BAYER_ENABLE_INPUT              0x000001
#define PISP_BE_BAYER_ENABLE_DECOMPRESS         0x000002
#define PISP_BE_BAYER_ENABLE_TDN_OUTPUT         0x000100
#define PISP_BE_BAYER_ENABLE_TDN_COMPRESS       0x000080
#define PISP_BE_BAYER_ENABLE_BLC                0x000400
#define PISP_BE_BAYER_ENABLE_WBG                0x010000
#define PISP_BE_BAYER_ENABLE_LSC                0x040000
#define PISP_BE_BAYER_ENABLE_DEMOSAIC           0x400000

#define PISP_BE_RGB_ENABLE_INPUT                0x000001
#define PISP_BE_RGB_ENABLE_CCM                  0x000002
#define PISP_BE_RGB_ENABLE_SAT_CONTROL          0x000004
#define PISP_BE_RGB_ENABLE_YCBCR                0x000008
#define PISP_BE_RGB_ENABLE_YCBCR_INVERSE        0x000080
#define PISP_BE_RGB_ENABLE_GAMMA                0x000100
#define PISP_BE_RGB_ENABLE_CSC(i)               (0x000200 << (i))
#define PISP_BE_RGB_ENABLE_DOWNSCALE(i)         (0x001000 << (i))
#define PISP_BE_RGB_ENABLE_RESAMPLE(i)          (0x008000 << (i))
#define PISP_BE_RGB_ENABLE_OUTPUT(i)            (0x040000 << (i))

#define PISP_BE_LSC_GRID_SIZE           32
#define PISP_BE_LSC_STEP_PRECISION      18
#define PISP_BE_CAC_GRID_SIZE           8
#define PISP_BE_GAMMA_LUT_SIZE          64
#define PISP_BE_TONEMAP_LUT_SIZE        64
#define PISP_BE_RESAMPLE_FILTER_SIZE    96
#define PISP_BE_SHARPEN_SIZE            5
#define PISP_BE_SHARPEN_FUNC_NUM_POINTS 9

#define PISP_BE_TRANSFORM_HFLIP         1
#define PISP_BE_TRANSFORM_VFLIP         2

typedef struct QEMU_PACKED PispBeCcm {
    int16_t coeffs[9];
    uint8_t pad[2];
    int32_t offsets[3];
} PispBeCcm;

typedef struct QEMU_PACKED PispBeOutputFormat {
    PispImageFormat image;
    uint8_t transform;
    uint8_t pad[3];
    uint16_t lo, hi, lo2, hi2;
} PispBeOutputFormat;

typedef struct QEMU_PACKED PispBeConfig {
    uint8_t pad0[112];
    /* global */
    uint32_t bayer_enables;
    uint32_t rgb_enables;
    uint8_t bayer_order;
    uint8_t global_pad[3];
    PispImageFormat input_format;
    PispCompressConfig decompress;
    uint8_t dpc[4];
    uint8_t geq[8];
    PispImageFormat tdn_input_format;
    PispCompressConfig tdn_decompress;
    uint8_t tdn[12];
    PispCompressConfig tdn_compress;
    PispImageFormat tdn_output_format;
    uint8_t sdn[12];
    PispBlaConfig blc;
    PispCompressConfig stitch_compress;
    PispImageFormat stitch_output_format;
    PispImageFormat stitch_input_format;
    PispCompressConfig stitch_decompress;
    uint8_t stitch[8];
    struct QEMU_PACKED {
        uint16_t grid_step_x;
        uint16_t grid_step_y;
        uint32_t lut_packed[PISP_BE_LSC_GRID_SIZE + 1]
                           [PISP_BE_LSC_GRID_SIZE + 1];
    } lsc;
    PispWbgConfig wbg;
    uint8_t cdn[4];
    struct QEMU_PACKED {
        uint16_t grid_step_x;
        uint16_t grid_step_y;
        int8_t lut[PISP_BE_CAC_GRID_SIZE + 1][PISP_BE_CAC_GRID_SIZE + 1]
                  [2][2];
    } cac;
    uint8_t debin[8];
    struct QEMU_PACKED {
        uint16_t detail_constant, detail_slope, iir_strength, strength;
        uint32_t lut[PISP_BE_TONEMAP_LUT_SIZE];
    } tonemap;
    uint8_t demosaic[4];
    PispBeCcm ccm;
    uint8_t sat_control[4];
    PispBeCcm ycbcr;
    uint8_t sharpen[5 * (PISP_BE_SHARPEN_SIZE * PISP_BE_SHARPEN_SIZE + 3) +
                    5 * 8 + 2 * (2 + 2 + 2 * PISP_BE_SHARPEN_FUNC_NUM_POINTS
                                 + 2) + 4];
    uint8_t false_colour[4];
    uint8_t sh_fc_combine[4];
    PispBeCcm ycbcr_inverse;
    uint32_t gamma[PISP_BE_GAMMA_LUT_SIZE];
    PispBeCcm csc[PISP_BE_NUM_OUTPUTS];
    struct QEMU_PACKED {
        uint16_t scale_factor_h, scale_factor_v;
        uint16_t scale_recip_h, scale_recip_v;
    } downscale[PISP_BE_NUM_OUTPUTS];
    struct QEMU_PACKED {
        uint16_t scale_factor_h, scale_factor_v;
        int16_t coef[PISP_BE_RESAMPLE_FILTER_SIZE];
    } resample[PISP_BE_NUM_OUTPUTS];
    PispBeOutputFormat output_format[PISP_BE_NUM_OUTPUTS];
    uint8_t hog[8];
    uint8_t axi[4];
    uint8_t pad1[84];
} PispBeConfig;

typedef struct QEMU_PACKED PispBeTile {
    uint8_t edge;
    uint8_t pad0[3];
    uint32_t input_addr_offset;
    uint32_t input_addr_offset2;
    uint16_t input_offset_x;
    uint16_t input_offset_y;
    uint16_t input_width;
    uint16_t input_height;
    uint32_t tdn_input_addr_offset;
    uint32_t tdn_output_addr_offset;
    uint32_t stitch_input_addr_offset;
    uint32_t stitch_output_addr_offset;
    uint32_t lsc_grid_offset_x;
    uint32_t lsc_grid_offset_y;
    uint32_t cac_grid_offset_x;
    uint32_t cac_grid_offset_y;
    uint16_t crop_x_start[PISP_BE_NUM_OUTPUTS];
    uint16_t crop_x_end[PISP_BE_NUM_OUTPUTS];
    uint16_t crop_y_start[PISP_BE_NUM_OUTPUTS];
    uint16_t crop_y_end[PISP_BE_NUM_OUTPUTS];
    uint16_t downscale_phase_x[3 * PISP_BE_NUM_OUTPUTS];
    uint16_t downscale_phase_y[3 * PISP_BE_NUM_OUTPUTS];
    uint16_t resample_in_width[PISP_BE_NUM_OUTPUTS];
    uint16_t resample_in_height[PISP_BE_NUM_OUTPUTS];
    uint16_t resample_phase_x[3 * PISP_BE_NUM_OUTPUTS];
    uint16_t resample_phase_y[3 * PISP_BE_NUM_OUTPUTS];
    uint16_t output_offset_x[PISP_BE_NUM_OUTPUTS];
    uint16_t output_offset_y[PISP_BE_NUM_OUTPUTS];
    uint16_t output_width[PISP_BE_NUM_OUTPUTS];
    uint16_t output_height[PISP_BE_NUM_OUTPUTS];
    uint32_t output_addr_offset[PISP_BE_NUM_OUTPUTS];
    uint32_t output_addr_offset2[PISP_BE_NUM_OUTPUTS];
    uint32_t output_hog_addr_offset;
} PispBeTile;

QEMU_BUILD_BUG_ON(sizeof(PispFeStats) != 16384 + 64 + 2048 + 4096 + 64 +
                  512 + 32);
QEMU_BUILD_BUG_ON(sizeof(PispBeTile) != 160);
QEMU_BUILD_BUG_ON(sizeof(PispBeConfig) != 6476);
QEMU_BUILD_BUG_ON(sizeof(PispFeConfig) != 624);

/* ---------------------------------------------------------------------- */
/* Helpers */

/* Colour (0 R, 1 G, 2 B) of the Bayer site (x, y) for @order */
static inline int pisp_bayer_colour(unsigned order, unsigned x, unsigned y)
{
    static const uint8_t tab[4][4] = {
        /* (x&1) | (y&1) << 1 */
        [PISP_BAYER_RGGB] = { 0, 1, 1, 2 },
        [PISP_BAYER_GBRG] = { 1, 2, 0, 1 },
        [PISP_BAYER_BGGR] = { 2, 1, 1, 0 },
        [PISP_BAYER_GRBG] = { 1, 0, 2, 1 },
    };
    return tab[order & 3][(x & 1) | (y & 1) << 1];
}

/*
 * PiSP raw compression: groups of 8 pixels become 8 bytes. Mode bit 0
 * selects the quantised sub-block coding, bit 1 the companding curve;
 * @offset is subtracted before (added after) the coding. @width is in
 * pixels; @out must hold ROUND_UP(width, 8) bytes.
 */
void pisp_compress_line(const uint16_t *in, uint8_t *out, unsigned width,
                        unsigned offset, unsigned mode);
void pisp_decompress_line(const uint8_t *in, uint16_t *out, unsigned width,
                          unsigned offset, unsigned mode);

#endif /* HW_MEDIA_PISP_H */
