/*
 * SBC (A2DP low complexity subband codec) decoder
 *
 * A direct floating point implementation of the decoder of the A2DP
 * specification (appendix B): bit allocation, reconstruction and the
 * polyphase synthesis filter bank.  Handles all modes, 4/8 subbands,
 * 4..16 blocks, loudness and SNR allocation.  The CRC is not checked.
 *
 * Copyright (c) 2026 QEMU raspi5b contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include <math.h>
#include "bt_sbc.h"

#define SBC_SYNCWORD    0x9c

enum { SBC_MONO, SBC_DUAL, SBC_STEREO, SBC_JOINT };

/* Prototype filter windows, as in the specification (tables 12.23/24) */
static const float sbc_proto_4[40] = {
     0.0f,  0.00053654898f,  0.00149188357f,  0.00273370904f,
     0.00383720193f,  0.00389205149f,  0.00186581691f, -0.00306012286f,
     0.010913762f,  0.0204385087f,  0.0288757392f,  0.032193929f,
     0.0258767811f,  0.00613245186f, -0.0288217274f, -0.0776463494f,
     0.135593274f,  0.194987841f,  0.246636662f,  0.281828203f,
     0.294315332f,  0.281828203f,  0.246636662f,  0.194987841f,
    -0.135593274f, -0.0776463494f, -0.0288217274f,  0.00613245186f,
     0.0258767811f,  0.032193929f,  0.0288757392f,  0.0204385087f,
    -0.010913762f, -0.00306012286f,  0.00186581691f,  0.00389205149f,
     0.00383720193f,  0.00273370904f,  0.00149188357f,  0.00053654898f,
};

static const float sbc_proto_8[80] = {
     0.0f,  0.0001565754f,  0.00034325642f,  0.0005546202f,
     0.00082391951f,  0.00113992507f,  0.00147640169f,  0.00178371725f,
     0.00201182542f,  0.00210371989f,  0.00199454554f,  0.00161656283f,
     0.0009021545f, -0.00017880536f, -0.00164973098f, -0.00349717454f,
     0.00565949473f,  0.00802941163f,  0.0104584443f,  0.0127472335f,
     0.0146525263f,  0.0159045603f,  0.0162208471f,  0.0153184106f,
     0.0129371806f,  0.0088575754f,  0.00292408442f, -0.00491578024f,
    -0.0146404076f, -0.0261098752f, -0.0390751381f, -0.0531873032f,
     0.0679989431f,  0.0829847578f,  0.0975753918f,  0.111196689f,
     0.123264548f,  0.133264415f,  0.140753505f,  0.145389847f,
     0.146955068f,  0.145389847f,  0.140753505f,  0.133264415f,
     0.123264548f,  0.111196689f,  0.0975753918f,  0.0829847578f,
    -0.0679989431f, -0.0531873032f, -0.0390751381f, -0.0261098752f,
    -0.0146404076f, -0.00491578024f,  0.00292408442f,  0.0088575754f,
     0.0129371806f,  0.0153184106f,  0.0162208471f,  0.0159045603f,
     0.0146525263f,  0.0127472335f,  0.0104584443f,  0.00802941163f,
    -0.00565949473f, -0.00349717454f, -0.00164973098f, -0.00017880536f,
     0.0009021545f,  0.00161656283f,  0.00199454554f,  0.00210371989f,
     0.00201182542f,  0.00178371725f,  0.00147640169f,  0.00113992507f,
     0.00082391951f,  0.0005546202f,  0.00034325642f,  0.0001565754f,
};

static const int8_t sbc_offset4[4][4] = {
    { -1, 0, 0, 0 }, { -2, 0, 0, 1 }, { -2, 0, 0, 1 }, { -2, 0, 0, 1 }
};

static const int8_t sbc_offset8[4][8] = {
    { -2, 0, 0, 0, 0, 0, 0, 1 }, { -3, 0, 0, 0, 0, 0, 1, 2 },
    { -4, 0, 0, 0, 0, 0, 1, 2 }, { -4, 0, 0, 0, 0, 0, 1, 2 }
};

typedef struct SbcBits {
    const uint8_t *p;
    size_t pos;                             /* in bits */
} SbcBits;

static unsigned sbc_get(SbcBits *b, int n)
{
    unsigned v = 0;

    while (n--) {
        v = v << 1 | (b->p[b->pos >> 3] >> (7 - (b->pos & 7)) & 1);
        b->pos++;
    }
    return v;
}

/* bitneed of one channel (A2DP spec 12.6.3) */
static void sbc_bitneed(int alloc_snr, int fs, int nsb, const uint8_t *sf,
                        int *need, int *max)
{
    int sb, loud;

    for (sb = 0; sb < nsb; sb++) {
        if (alloc_snr) {
            need[sb] = sf[sb];
        } else if (!sf[sb]) {
            need[sb] = -5;
        } else {
            loud = sf[sb] - (nsb == 4 ? sbc_offset4[fs][sb] :
                                        sbc_offset8[fs][sb]);
            need[sb] = loud > 0 ? loud / 2 : loud;
        }
        *max = MAX(*max, need[sb]);
    }
}

/*
 * Distribute @bitpool bits over @n (channel, subband) pairs, listed in the
 * order the specification walks them (subband major for stereo).
 */
static void sbc_distribute(const int *need, int *bits, int n, int max,
                           int bitpool)
{
    int i, bitcount = 0, slicecount = 0, bitslice = max + 1;

    do {
        bitslice--;
        bitcount += slicecount;
        slicecount = 0;
        for (i = 0; i < n; i++) {
            if (need[i] > bitslice + 1 && need[i] < bitslice + 16) {
                slicecount++;
            } else if (need[i] == bitslice + 1) {
                slicecount += 2;
            }
        }
    } while (bitcount + slicecount < bitpool);
    if (bitcount + slicecount == bitpool) {
        bitcount += slicecount;
        bitslice--;
    }
    for (i = 0; i < n; i++) {
        bits[i] = need[i] < bitslice + 2 ? 0 : MIN(need[i] - bitslice, 16);
    }
    for (i = 0; bitcount < bitpool && i < n; i++) {
        if (bits[i] >= 2 && bits[i] < 16) {
            bits[i]++;
            bitcount++;
        } else if (need[i] == bitslice + 1 && bitpool > bitcount + 1) {
            bits[i] = 2;
            bitcount += 2;
        }
    }
    for (i = 0; bitcount < bitpool && i < n; i++) {
        if (bits[i] < 16) {
            bits[i]++;
            bitcount++;
        }
    }
}

/* Matrixing coefficients N[k][i] = cos((i + 0.5) (k + M / 2) pi / M) */
static float sbc_n4[8][4], sbc_n8[16][8];

static void sbc_init_tables(void)
{
    int k, i;

    for (k = 0; k < 16; k++) {
        for (i = 0; i < 8; i++) {
            sbc_n8[k][i] = cos((i + 0.5) * (k + 4) * M_PI / 8);
            if (k < 8 && i < 4) {
                sbc_n4[k][i] = cos((i + 0.5) * (k + 2) * M_PI / 4);
            }
        }
    }
}

static void sbc_synthesize(SbcDecoder *d, int ch, int nsb, const float *s,
                           float *out)
{
    float *v = d->v[ch], u;
    const float *proto = nsb == 4 ? sbc_proto_4 : sbc_proto_8;
    int k, i, j, nv = 20 * nsb;

    memmove(v + 2 * nsb, v, (nv - 2 * nsb) * sizeof(float));
    for (k = 0; k < 2 * nsb; k++) {
        const float *n = nsb == 4 ? sbc_n4[k] : sbc_n8[k];
        float acc = 0;

        for (i = 0; i < nsb; i++) {
            acc += n[i] * s[i];
        }
        v[k] = acc;
    }
    for (j = 0; j < nsb; j++) {
        float acc = 0;

        for (i = 0; i < 10; i++) {
            /* U[i * nsb + j] from V, windowed by D = -nsb * proto */
            int ui = i * nsb + j;
            int vi = (i / 2) * 4 * nsb + (i & 1) * 3 * nsb + j;

            u = v[vi];
            acc += u * proto[ui];
        }
        out[j] = acc * -nsb;
    }
}

int sbc_decode_frame(SbcDecoder *d, const uint8_t *buf, size_t len,
                     int16_t *pcm, SbcFrameInfo *info)
{
    static const int rates[4] = { 16000, 32000, 44100, 48000 };
    uint8_t sf[2][8];
    int need[16], bits[16], b[2][8], join = 0, max[2] = { 0, 0 };
    int fs, blocks, mode, snr, nsb, bitpool, nch, flen, blk, ch, sb, i;
    float sample[2][8], out[8];
    SbcBits br;

    if (len < 4 || buf[0] != SBC_SYNCWORD) {
        return -1;
    }
    fs = buf[1] >> 6;
    blocks = 4 * (((buf[1] >> 4) & 3) + 1);
    mode = (buf[1] >> 2) & 3;
    snr = (buf[1] >> 1) & 1;
    nsb = buf[1] & 1 ? 8 : 4;
    bitpool = buf[2];
    nch = mode == SBC_MONO ? 1 : 2;

    flen = 4 + (4 * nsb * nch) / 8;
    if (mode == SBC_MONO || mode == SBC_DUAL) {
        flen += DIV_ROUND_UP(blocks * nch * bitpool, 8);
    } else {
        flen += DIV_ROUND_UP((mode == SBC_JOINT ? nsb : 0) + blocks * bitpool,
                             8);
    }
    if (len < flen || bitpool < 2 ||
        bitpool > ((mode == SBC_STEREO || mode == SBC_JOINT) ? 32 : 16) * nsb) {
        return -1;
    }

    br.p = buf;
    br.pos = 32;
    if (mode == SBC_JOINT) {
        join = sbc_get(&br, nsb);
    }
    for (ch = 0; ch < nch; ch++) {
        for (sb = 0; sb < nsb; sb++) {
            sf[ch][sb] = sbc_get(&br, 4);
        }
    }

    /* bit allocation */
    if (mode == SBC_STEREO || mode == SBC_JOINT) {
        int n0[8], n1[8], m = 0;

        sbc_bitneed(snr, fs, nsb, sf[0], n0, &m);
        sbc_bitneed(snr, fs, nsb, sf[1], n1, &m);
        for (sb = 0; sb < nsb; sb++) {
            need[2 * sb] = n0[sb];
            need[2 * sb + 1] = n1[sb];
        }
        sbc_distribute(need, bits, 2 * nsb, m, bitpool);
        for (sb = 0; sb < nsb; sb++) {
            b[0][sb] = bits[2 * sb];
            b[1][sb] = bits[2 * sb + 1];
        }
    } else {
        for (ch = 0; ch < nch; ch++) {
            sbc_bitneed(snr, fs, nsb, sf[ch], need, &max[ch]);
            sbc_distribute(need, b[ch], nsb, max[ch], bitpool);
        }
    }

    for (blk = 0; blk < blocks; blk++) {
        for (ch = 0; ch < nch; ch++) {
            for (sb = 0; sb < nsb; sb++) {
                float levels, scale;
                unsigned q;

                if (!b[ch][sb]) {
                    sample[ch][sb] = 0;
                    continue;
                }
                q = sbc_get(&br, b[ch][sb]);
                levels = (1u << b[ch][sb]) - 1;
                scale = 1u << (sf[ch][sb] + 1);
                sample[ch][sb] = scale * ((q * 2.0f + 1.0f) / levels - 1.0f);
            }
        }
        if (mode == SBC_JOINT) {
            for (sb = 0; sb < nsb; sb++) {
                if (join >> (nsb - 1 - sb) & 1) {
                    float s0 = sample[0][sb], s1 = sample[1][sb];

                    sample[0][sb] = s0 + s1;
                    sample[1][sb] = s0 - s1;
                }
            }
        }
        for (ch = 0; ch < nch; ch++) {
            sbc_synthesize(d, ch, nsb, sample[ch], out);
            for (i = 0; i < nsb; i++) {
                float x = roundf(out[i]);

                pcm[(blk * nsb + i) * nch + ch] =
                    x > 32767 ? 32767 : x < -32768 ? -32768 : x;
            }
        }
    }
    info->rate = rates[fs];
    info->channels = nch;
    info->samples = blocks * nsb;
    return flen;
}

void sbc_decoder_reset(SbcDecoder *d)
{
    memset(d, 0, sizeof(*d));
    if (!sbc_n8[0][0]) {
        sbc_init_tables();
    }
}
