/*
 * aptX and aptX HD decoder
 *
 * aptX splits each channel into 4 subbands with a two stage QMF tree and
 * codes each subband with ADPCM: an adaptive inverse quantizer driven by
 * a pseudo random dither, and a predictor with two pole and 24/12/6/12
 * zero (LF/MLF/MHF/HF) adaptive weights.  One block carries 4 samples per
 * channel as one 16 bit (aptX: 7+4+2+3 bits) or 24 bit (aptX HD: 9+6+4+5
 * bits) codeword per channel; the lowest bit of the HF subband carries a
 * parity that keeps the stream synchronised.
 *
 * This decoder is written from the description of the algorithm in
 * FFmpeg's aptX decoder (libavcodec/aptx.c, aptxdec.c).  The quantizer
 * tables, the QMF filter coefficients and the quantization factors below
 * are taken from that file:
 *
 *   Copyright (C) 2017 Aurelien Jacobs <aurel@gnuage.org>
 *   (GNU Lesser General Public License, version 2.1 or later)
 *
 * which allows them to be used under the terms of the GNU GPL, version 2
 * or later, as the rest of this file.
 *
 * Copyright (c) 2026 QEMU raspi5b contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "bt_aptx.h"

enum { LF, MLF, MHF, HF, NB_SUBBANDS };

/*
 * Per subband: quantization intervals, inverse quantization dither
 * factors and factor select offsets (only what a decoder needs)
 */
static const int32_t aptx_intervals_std_lf[65] = {
      -9948,    9948,   29860,   49808,   69822,   89926,  110144,  130502,
     151026,  171738,  192666,  213832,  235264,  256982,  279014,  301384,
     324118,  347244,  370790,  394782,  419250,  444226,  469742,  495832,
     522536,  549890,  577936,  606720,  636290,  666700,  698006,  730270,
     763562,  797958,  833538,  870398,  908640,  948376,  989740, 1032874,
    1077948, 1125150, 1174700, 1226850, 1281900, 1340196, 1402156, 1468282,
    1539182, 1615610, 1698514, 1789098, 1888944, 2000168, 2125700, 2269750,
    2438670, 2642660, 2899462, 3243240, 3746078, 4535138, 5664098, 7102424,
    8897462,
};
static const int32_t aptx_dither_std_lf[65] = {
       9948,    9948,    9962,    9988,   10026,   10078,   10142,   10218,
      10306,   10408,   10520,   10646,   10784,   10934,   11098,   11274,
      11462,   11664,   11880,   12112,   12358,   12618,   12898,   13194,
      13510,   13844,   14202,   14582,   14988,   15422,   15884,   16380,
      16912,   17484,   18098,   18762,   19480,   20258,   21106,   22030,
      23044,   24158,   25390,   26760,   28290,   30008,   31954,   34172,
      36728,   39700,   43202,   47382,   52462,   58762,   66770,   77280,
      91642,  112348,  144452,  199326,  303512,  485546,  643414,  794914,
    1000124,
};
static const int16_t aptx_fsel_std_lf[65] = {
      0, -21, -19, -17, -15, -12, -10,  -8,
     -6,  -4,  -1,   1,   3,   6,   8,  10,
     13,  15,  18,  20,  23,  26,  29,  31,
     34,  37,  40,  43,  47,  50,  53,  57,
     60,  64,  68,  72,  76,  80,  85,  89,
     94,  99, 105, 110, 116, 123, 129, 136,
    144, 152, 161, 171, 182, 194, 207, 223,
    241, 263, 291, 328, 382, 467, 522, 522,
    522,
};
static const int32_t aptx_intervals_std_mlf[9] = {
     -89806,   89806,  278502,  494338,  759442, 1113112, 1652322, 2720256,
    5190186,
};
static const int32_t aptx_dither_std_mlf[9] = {
      89806,   89806,   98890,  116946,  148158,  205512,  333698,  734236,
    1735696,
};
static const int16_t aptx_fsel_std_mlf[9] = {
      0, -14,   6,  29,  58,  96, 154, 270,
    521,
};
static const int32_t aptx_intervals_std_mhf[3] = {
    -194080,  194080,  890562,
};
static const int32_t aptx_dither_std_mhf[3] = {
    194080, 194080, 502402,
};
static const int16_t aptx_fsel_std_mhf[3] = {
      0, -33, 136,
};
static const int32_t aptx_intervals_std_hf[5] = {
    -163006,  163006,  542708, 1120554, 2669238,
};
static const int32_t aptx_dither_std_hf[5] = {
     163006,  163006,  216698,  361148, 1187538,
};
static const int16_t aptx_fsel_std_hf[5] = {
      0,  -8,  33,  95, 262,
};
static const int32_t aptx_intervals_hd_lf[257] = {
       -2436,     2436,     7308,    12180,    17054,    21930,    26806,
       31686,    36566,    41450,    46338,    51230,    56124,    61024,
       65928,    70836,    75750,    80670,    85598,    90530,    95470,
      100418,   105372,   110336,   115308,   120288,   125278,   130276,
      135286,   140304,   145334,   150374,   155426,   160490,   165566,
      170654,   175756,   180870,   185998,   191138,   196294,   201466,
      206650,   211850,   217068,   222300,   227548,   232814,   238096,
      243396,   248714,   254050,   259406,   264778,   270172,   275584,
      281018,   286470,   291944,   297440,   302956,   308496,   314056,
      319640,   325248,   330878,   336532,   342212,   347916,   353644,
      359398,   365178,   370986,   376820,   382680,   388568,   394486,
      400430,   406404,   412408,   418442,   424506,   430600,   436726,
      442884,   449074,   455298,   461554,   467844,   474168,   480528,
      486922,   493354,   499820,   506324,   512866,   519446,   526064,
      532722,   539420,   546160,   552940,   559760,   566624,   573532,
      580482,   587478,   594520,   601606,   608740,   615920,   623148,
      630426,   637754,   645132,   652560,   660042,   667576,   675164,
      682808,   690506,   698262,   706074,   713946,   721876,   729868,
      737920,   746036,   754216,   762460,   770770,   779148,   787594,
      796108,   804694,   813354,   822086,   830892,   839774,   848736,
      857776,   866896,   876100,   885386,   894758,   904218,   913766,
      923406,   933138,   942964,   952886,   962908,   973030,   983254,
      993582,  1004020,  1014566,  1025224,  1035996,  1046886,  1057894,
     1069026,  1080284,  1091670,  1103186,  1114838,  1126628,  1138558,
     1150634,  1162858,  1175236,  1187768,  1200462,  1213320,  1226346,
     1239548,  1252928,  1266490,  1280242,  1294188,  1308334,  1322688,
     1337252,  1352034,  1367044,  1382284,  1397766,  1413494,  1429478,
     1445728,  1462252,  1479058,  1496158,  1513562,  1531280,  1549326,
     1567710,  1586446,  1605550,  1625034,  1644914,  1665208,  1685932,
     1707108,  1728754,  1750890,  1773542,  1796732,  1820488,  1844840,
     1869816,  1895452,  1921780,  1948842,  1976680,  2005338,  2034868,
     2065322,  2096766,  2129260,  2162880,  2197708,  2233832,  2271352,
     2310384,  2351050,  2393498,  2437886,  2484404,  2533262,  2584710,
     2639036,  2696578,  2757738,  2822998,  2892940,  2968278,  3049896,
     3138912,  3236760,  3345312,  3467068,  3605434,  3765154,  3952904,
     4177962,  4452178,  4787134,  5187290,  5647128,  6159120,  6720518,
     7332904,  8000032,  8726664,  9518152, 10380372,
};
static const int32_t aptx_dither_hd_lf[257] = {
      2436,   2436,   2436,   2436,   2438,   2438,   2438,   2440,
      2442,   2442,   2444,   2446,   2448,   2450,   2454,   2456,
      2458,   2462,   2464,   2468,   2472,   2476,   2480,   2484,
      2488,   2492,   2498,   2502,   2506,   2512,   2518,   2524,
      2528,   2534,   2540,   2548,   2554,   2560,   2568,   2574,
      2582,   2588,   2596,   2604,   2612,   2620,   2628,   2636,
      2646,   2654,   2664,   2672,   2682,   2692,   2702,   2712,
      2722,   2732,   2742,   2752,   2764,   2774,   2786,   2798,
      2810,   2822,   2834,   2846,   2858,   2870,   2884,   2896,
      2910,   2924,   2938,   2952,   2966,   2980,   2994,   3010,
      3024,   3040,   3056,   3070,   3086,   3104,   3120,   3136,
      3154,   3170,   3188,   3206,   3224,   3242,   3262,   3280,
      3300,   3320,   3338,   3360,   3380,   3400,   3422,   3442,
      3464,   3486,   3508,   3532,   3554,   3578,   3602,   3626,
      3652,   3676,   3702,   3728,   3754,   3780,   3808,   3836,
      3864,   3892,   3920,   3950,   3980,   4010,   4042,   4074,
      4106,   4138,   4172,   4206,   4240,   4276,   4312,   4348,
      4384,   4422,   4460,   4500,   4540,   4580,   4622,   4664,
      4708,   4752,   4796,   4842,   4890,   4938,   4986,   5036,
      5086,   5138,   5192,   5246,   5300,   5358,   5416,   5474,
      5534,   5596,   5660,   5726,   5792,   5860,   5930,   6002,
      6074,   6150,   6226,   6306,   6388,   6470,   6556,   6644,
      6736,   6828,   6924,   7022,   7124,   7228,   7336,   7448,
      7562,   7680,   7802,   7928,   8058,   8192,   8332,   8476,
      8624,   8780,   8940,   9106,   9278,   9458,   9644,   9840,
     10042,  10252,  10472,  10702,  10942,  11194,  11458,  11734,
     12024,  12328,  12648,  12986,  13342,  13720,  14118,  14540,
     14990,  15466,  15976,  16520,  17102,  17726,  18398,  19124,
     19908,  20760,  21688,  22702,  23816,  25044,  26404,  27922,
     29622,  31540,  33720,  36222,  39116,  42502,  46514,  51334,
     57218,  64536,  73830,  85890, 101860, 123198, 151020, 183936,
    216220, 243618, 268374, 293022, 319362, 347768, 378864, 412626,
    449596,
};
static const int16_t aptx_fsel_hd_lf[257] = {
      0, -22, -21, -21, -20, -20, -19, -19,
    -18, -18, -17, -17, -16, -16, -15, -14,
    -14, -13, -13, -12, -12, -11, -11, -10,
    -10,  -9,  -9,  -8,  -7,  -7,  -6,  -6,
     -5,  -5,  -4,  -4,  -3,  -3,  -2,  -1,
     -1,   0,   0,   1,   1,   2,   2,   3,
      4,   4,   5,   5,   6,   6,   7,   8,
      8,   9,   9,  10,  11,  11,  12,  12,
     13,  14,  14,  15,  15,  16,  17,  17,
     18,  19,  19,  20,  20,  21,  22,  22,
     23,  24,  24,  25,  26,  26,  27,  28,
     28,  29,  30,  30,  31,  32,  33,  33,
     34,  35,  35,  36,  37,  38,  38,  39,
     40,  41,  41,  42,  43,  44,  44,  45,
     46,  47,  48,  48,  49,  50,  51,  52,
     52,  53,  54,  55,  56,  57,  58,  58,
     59,  60,  61,  62,  63,  64,  65,  66,
     67,  68,  69,  69,  70,  71,  72,  73,
     74,  75,  77,  78,  79,  80,  81,  82,
     83,  84,  85,  86,  87,  89,  90,  91,
     92,  93,  94,  96,  97,  98,  99, 101,
    102, 103, 105, 106, 107, 109, 110, 112,
    113, 115, 116, 118, 119, 121, 122, 124,
    125, 127, 129, 130, 132, 134, 136, 137,
    139, 141, 143, 145, 147, 149, 151, 153,
    155, 158, 160, 162, 164, 167, 169, 172,
    174, 177, 180, 182, 185, 188, 191, 194,
    197, 201, 204, 208, 211, 215, 219, 223,
    227, 232, 236, 241, 246, 251, 257, 263,
    269, 275, 283, 290, 298, 307, 317, 327,
    339, 352, 367, 384, 404, 429, 458, 494,
    522, 522, 522, 522, 522, 522, 522, 522,
    522,
};
static const int32_t aptx_intervals_hd_mlf[33] = {
      -21236,    21236,    63830,   106798,   150386,   194832,   240376,
      287258,   335726,   386034,   438460,   493308,   550924,   611696,
      676082,   744626,   817986,   896968,   982580,  1076118,  1179278,
     1294344,  1424504,  1574386,  1751090,  1966260,  2240868,  2617662,
     3196432,  4176450,  5658260,  7671068, 10380372,
};
static const int32_t aptx_dither_hd_mlf[33] = {
      21236,   21236,   21360,   21608,   21978,   22468,   23076,   23806,
      24660,   25648,   26778,   28070,   29544,   31228,   33158,   35386,
      37974,   41008,   44606,   48934,   54226,   60840,   69320,   80564,
      96140,  119032,  155576,  221218,  357552,  622468,  859344, 1153464,
    1555840,
};
static const int16_t aptx_fsel_hd_mlf[33] = {
      0, -21, -16, -12,  -7,  -2,   3,   8,
     13,  19,  24,  30,  36,  43,  50,  57,
     65,  74,  83,  93, 104, 117, 131, 147,
    166, 189, 219, 259, 322, 427, 521, 521,
    521,
};
static const int32_t aptx_intervals_hd_mhf[9] = {
     -95044,   95044,  295844,  528780,  821332, 1226438, 1890540, 3344850,
    6450664,
};
static const int32_t aptx_dither_hd_mhf[9] = {
      95044,   95044,  105754,  127180,  165372,   39736,  424366, 1029946,
    2075866,
};
static const int16_t aptx_fsel_hd_mhf[9] = {
      0, -17,   5,  30,  62, 105, 177, 334,
    518,
};
static const int32_t aptx_intervals_hd_hf[17] = {
     -45754,   45754,  138496,  234896,  337336,  448310,  570738,  708380,
     866534, 1053262, 1281958, 1577438, 1993050, 2665984, 3900982, 5902844,
    8897462,
};
static const int32_t aptx_dither_hd_hf[17] = {
      45754,   45754,   46988,   49412,   53026,   57950,   64478,   73164,
      84988,  101740,  126958,  168522,  247092,  425842,  809154, 1192708,
    1801910,
};
static const int16_t aptx_fsel_hd_hf[17] = {
      0, -18,  -8,   2,  13,  25,  38,  53,
     70,  90, 115, 147, 192, 264, 398, 521,
    521,
};

typedef struct AptxTables {
    const int32_t *intervals;
    const int32_t *dither;
    const int16_t *factor_select_offset;
    int32_t factor_max;
    int order;                          /* of the zero predictor */
} AptxTables;

#define TABLES(v, sb, max, order) \
    { aptx_intervals_##v##_##sb, aptx_dither_##v##_##sb, \
      aptx_fsel_##v##_##sb, max, order }

static const AptxTables aptx_tables[2][NB_SUBBANDS] = {
    {
        TABLES(std, lf, 0x11ff, 24), TABLES(std, mlf, 0x14ff, 12),
        TABLES(std, mhf, 0x16ff, 6), TABLES(std, hf, 0x15ff, 12),
    }, {
        TABLES(hd, lf, 0x11ff, 24), TABLES(hd, mlf, 0x14ff, 12),
        TABLES(hd, mhf, 0x16ff, 6), TABLES(hd, hf, 0x15ff, 12),
    }
};

static const int16_t aptx_quantization_factors[32] = {
    2048, 2093, 2139, 2186, 2233, 2282, 2332, 2383,
    2435, 2489, 2543, 2599, 2656, 2714, 2774, 2834,
    2896, 2960, 3025, 3091, 3158, 3228, 3298, 3371,
    3444, 3520, 3597, 3676, 3756, 3838, 3922, 4008,
};

/* QMF tree: the second filter of each pair is the mirror of the first */
static const int32_t aptx_qmf_outer[2][16] = {
    {
        730, -413, -9611, 43626, -121026, 269973, -585547, 2801966,
        697128, -160481, 27611, 8478, -10043, 3511, 688, -897,
    }, {
        -897, 688, 3511, -10043, 8478, 27611, -160481, 697128,
        2801966, -585547, 269973, -121026, 43626, -9611, -413, 730,
    },
};

static const int32_t aptx_qmf_inner[2][16] = {
    {
        1033, -584, -13592, 61697, -171156, 381799, -828088, 3962579,
        985888, -226954, 39048, 11990, -14203, 4966, 973, -1268,
    }, {
        -1268, 973, 4966, -14203, 11990, 39048, -226954, 985888,
        3962579, -828088, 381799, -171156, 61697, -13592, -584, 1033,
    },
};

/* ---- arithmetic helpers ---- */

static inline int32_t clip24(int64_t v)
{
    return v < -(1 << 23) ? -(1 << 23) : v > (1 << 23) - 1 ? (1 << 23) - 1 : v;
}

static inline int32_t clip(int32_t v, int32_t lo, int32_t hi)
{
    return v < lo ? lo : v > hi ? hi : v;
}

/* Right shift rounding to nearest, ties to even */
static inline int32_t rshift32(int32_t v, int shift)
{
    int32_t half = 1 << (shift - 1), mask = (1 << (shift + 1)) - 1;

    return ((v + half) >> shift) - ((v & mask) == half);
}

static inline int64_t rshift64(int64_t v, int shift)
{
    int64_t half = (int64_t)1 << (shift - 1);
    int64_t mask = ((int64_t)1 << (shift + 1)) - 1;

    return ((v + half) >> shift) - ((v & mask) == half);
}

static inline int32_t diffsign(int32_t a, int32_t b)
{
    return (a > b) - (a < b);
}

static inline int32_t sext(uint32_t v, int bits)
{
    return (int32_t)(v << (32 - bits)) >> (32 - bits);
}

/* ---- QMF synthesis ---- */

static void qmf_push(AptxQmfSignal *s, int32_t v)
{
    s->buf[s->pos] = v;
    s->buf[s->pos + 16] = v;
    s->pos = (s->pos + 1) & 15;
}

static int32_t qmf_convolve(const AptxQmfSignal *s, const int32_t *coeffs,
                           int shift)
{
    const int32_t *x = &s->buf[s->pos];
    int64_t acc = 0;
    int i;

    for (i = 0; i < 16; i++) {
        acc += (int64_t)x[i] * coeffs[i];
    }
    return clip24(rshift64(acc, shift));
}

/* Join a low and a high subband into two samples (polyphase half band) */
static void qmf_synthesis(AptxQmfSignal sig[2], const int32_t coeffs[2][16],
                          int shift, int32_t low, int32_t high, int32_t *out)
{
    qmf_push(&sig[0], low - high);
    out[0] = qmf_convolve(&sig[0], coeffs[0], shift);
    qmf_push(&sig[1], low + high);
    out[1] = qmf_convolve(&sig[1], coeffs[1], shift);
}

/* ---- inverse quantization and prediction ---- */

static void aptx_dither(AptxChannel *c)
{
    int64_t m;
    int32_t d;
    int sb;

    c->codeword_history = (int32_t)(((uint32_t)((c->sb[LF].q & 3) |
                                                ((c->sb[MLF].q & 2) << 1) |
                                                ((c->sb[MHF].q & 1) << 3))
                                     << 8) +
                                    ((uint32_t)c->codeword_history << 4));
    m = (int64_t)5184443 * (c->codeword_history >> 7);
    d = (int32_t)(uint32_t)(m * 4 + (m >> 22));
    for (sb = 0; sb < NB_SUBBANDS; sb++) {
        c->sb[sb].dither = (int32_t)((uint32_t)d << (23 - 5 * sb));
    }
    c->dither_parity = (d >> 25) & 1;
}

static int32_t aptx_parity(const AptxChannel *c)
{
    return (c->dither_parity ^ c->sb[LF].q ^ c->sb[MLF].q ^ c->sb[MHF].q ^
            c->sb[HF].q) & 1;
}

static void aptx_invert_quantize(AptxSubband *s, const AptxTables *t)
{
    int32_t idx, qr, fs, shift;

    idx = (s->q ^ -(s->q < 0)) + 1;
    qr = t->intervals[idx] / 2;
    if (s->q < 0) {
        qr = -qr;
    }
    qr = clip24(rshift64(((int64_t)qr << 32) +
                         (int64_t)s->dither * t->dither[idx], 32));
    s->difference = ((int64_t)s->factor * qr) >> 19;

    fs = rshift32(32620 * s->factor_select +
                  t->factor_select_offset[idx] * (1 << 15), 15);
    s->factor_select = clip(fs, 0, t->factor_max);
    shift = (t->factor_max - s->factor_select) >> 8;
    s->factor = (aptx_quantization_factors[(s->factor_select & 0xff) >> 3]
                 << 11) >> shift;
}

static void aptx_predict(AptxSubband *s, int order)
{
    int32_t sample, pole, sign0, *rd;
    int64_t acc = 0;
    int i, p;

    sample = clip24((int64_t)s->difference + s->pred_sample);
    pole = clip24(((int64_t)s->s_weight[0] * s->prev_sample +
                   (int64_t)s->s_weight[1] * sample) >> 22);
    s->prev_sample = sample;

    /* differences[p] keeps the value that differences[order + p] loses */
    p = s->pos;
    s->differences[p] = s->differences[order + p];
    s->pos = p = (p + 1) % order;
    s->differences[order + p] = s->difference;
    rd = &s->differences[order + p];

    sign0 = diffsign(s->difference, 0) * (1 << 23);
    for (i = 0; i < order; i++) {
        int32_t sgn = (rd[-i - 1] >> 31) | 1;

        s->d_weight[i] -= rshift32(s->d_weight[i] - sgn * sign0, 8);
        acc += (int64_t)rd[-i] * s->d_weight[i];
    }
    s->pred_difference = clip24(acc >> 22);
    s->pred_sample = clip24((int64_t)pole + s->pred_difference);
}

static void aptx_subband(AptxSubband *s, const AptxTables *t)
{
    int32_t sign, same0, same1, sw1;

    aptx_invert_quantize(s, t);

    sign = diffsign(s->difference, -s->pred_difference);
    same0 = sign * s->prev_sign[0];
    same1 = sign * s->prev_sign[1];
    s->prev_sign[0] = s->prev_sign[1];
    s->prev_sign[1] = sign | 1;

    sw1 = rshift32(-same1 * s->s_weight[1], 1);
    sw1 = (clip(sw1, -0x100000, 0x100000) & ~0xf) * 16;
    s->s_weight[0] = clip(rshift32(254 * s->s_weight[0] + 0x800000 * same0 +
                                   sw1, 8), -0x300000, 0x300000);
    s->s_weight[1] = clip(rshift32(255 * s->s_weight[1] + 0xc00000 * same1,
                                   8),
                          -(0x3c0000 - s->s_weight[0]),
                          0x3c0000 - s->s_weight[0]);

    aptx_predict(s, t->order);
}

/* ---- blocks ---- */

void aptx_decoder_init(AptxDecoder *d, bool hd)
{
    int ch, sb;

    memset(d, 0, sizeof(*d));
    d->hd = hd;
    for (ch = 0; ch < 2; ch++) {
        for (sb = 0; sb < NB_SUBBANDS; sb++) {
            d->ch[ch].sb[sb].prev_sign[0] = 1;
            d->ch[ch].sb[sb].prev_sign[1] = 1;
        }
    }
}

bool aptx_decode_block24(AptxDecoder *d, const uint8_t *in, int32_t *pcm)
{
    int32_t parity = 0, sub[4], mid[4], out[4];
    int ch, sb, i;
    bool eighth;

    for (ch = 0; ch < 2; ch++) {
        AptxChannel *c = &d->ch[ch];

        aptx_dither(c);
        if (d->hd) {
            uint32_t cw = in[3 * ch] << 16 | in[3 * ch + 1] << 8 |
                          in[3 * ch + 2];

            c->sb[LF].q = sext(cw, 9);
            c->sb[MLF].q = sext(cw >> 9, 6);
            c->sb[MHF].q = sext(cw >> 15, 4);
            c->sb[HF].q = sext(cw >> 19, 5);
        } else {
            uint32_t cw = lduw_be_p(in + 2 * ch);

            c->sb[LF].q = sext(cw, 7);
            c->sb[MLF].q = sext(cw >> 7, 4);
            c->sb[MHF].q = sext(cw >> 11, 2);
            c->sb[HF].q = sext(cw >> 13, 3);
        }
        c->sb[HF].q = (c->sb[HF].q & ~1) | aptx_parity(c);
        for (sb = 0; sb < NB_SUBBANDS; sb++) {
            aptx_subband(&c->sb[sb], &aptx_tables[d->hd][sb]);
        }
        parity ^= aptx_parity(c);
    }
    eighth = d->sync_idx == 7;
    d->sync_idx = (d->sync_idx + 1) & 7;
    if (parity ^ eighth) {
        d->sync_errors++;
    }

    for (ch = 0; ch < 2; ch++) {
        AptxChannel *c = &d->ch[ch];

        for (sb = 0; sb < NB_SUBBANDS; sb++) {
            sub[sb] = c->sb[sb].prev_sample;
        }
        /* 4 subbands -> 2 intermediate bands of 2 samples -> 4 samples */
        for (i = 0; i < 2; i++) {
            qmf_synthesis(c->inner[i], aptx_qmf_inner, 22, sub[2 * i],
                          sub[2 * i + 1], &mid[2 * i]);
        }
        for (i = 0; i < 2; i++) {
            qmf_synthesis(c->outer, aptx_qmf_outer, 21, mid[i], mid[2 + i],
                          &out[2 * i]);
        }
        for (i = 0; i < 4; i++) {
            pcm[2 * i + ch] = out[i];
        }
    }
    return !(parity ^ eighth);
}

bool aptx_decode_block(AptxDecoder *d, const uint8_t *in, int16_t *pcm)
{
    int32_t s24[8];
    bool ok = aptx_decode_block24(d, in, s24);
    int i;

    for (i = 0; i < 8; i++) {
        pcm[i] = clip((s24[i] + 128) >> 8, -32768, 32767);
    }
    return ok;
}
