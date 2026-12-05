#include "ima_adpcm.h"
static const int8_t idx_tab[16] = {-1,-1,-1,-1,2,4,6,8,-1,-1,-1,-1,2,4,6,8};
static const int16_t step_tab[89] = {
 7,8,9,10,11,12,13,14,16,17,19,21,23,25,28,31,34,37,41,45,50,55,60,66,73,80,88,97,107,118,130,143,
 157,173,190,209,230,253,279,307,337,371,408,449,494,544,598,658,724,796,876,963,1060,1166,1282,1411,
 1552,1707,1878,2066,2272,2499,2749,3024,3327,3660,4026,4428,4871,5358,5894,6484,7132,7845,8630,9493,
 10442,11487,12635,13899,15289,16818,18500,20350,22385,24623,27086,29794,32767};

static inline uint8_t enc_sample(int16_t s, int *pred, int *index)
{
    int step = step_tab[*index];
    int diff = s - *pred;
    uint8_t code = 0;
    if (diff < 0) { code = 8; diff = -diff; }
    int t = step;
    if (diff >= t) { code |= 4; diff -= t; }
    t >>= 1; if (diff >= t) { code |= 2; diff -= t; }
    t >>= 1; if (diff >= t) { code |= 1; }
    int vp = ((2 * (code & 7) + 1) * step) >> 3;          /* Ec. (11): (c2 + c1/2 + c0/4 + 1/8) * paso */
    *pred += (code & 8) ? -vp : vp;
    if (*pred > 32767) *pred = 32767; else if (*pred < -32768) *pred = -32768;
    *index += idx_tab[code];
    if (*index < 0) *index = 0; else if (*index > 88) *index = 88;
    return code;
}

void adpcm_encode_block(const int16_t *pcm, uint8_t *blk, adpcm_state_t *st)
{
    int pred = pcm[0], index = st->index;          /* la primera muestra va en la cabecera */
    blk[0] = (uint8_t)(pred & 0xFF); blk[1] = (uint8_t)((pred >> 8) & 0xFF);
    blk[2] = (uint8_t)index; blk[3] = 0;
    for (int g = 0; g < (ADPCM_BLOCK_BYTES - 4) / 4; g++) {   /* 63 grupos de 8 muestras */
        uint32_t w = 0;
        for (int k = 0; k < 8; k++)
            w |= (uint32_t)enc_sample(pcm[1 + 8 * g + k], &pred, &index) << (4 * k);
        blk[4 + 4 * g] = w & 0xFF; blk[5 + 4 * g] = (w >> 8) & 0xFF;
        blk[6 + 4 * g] = (w >> 16) & 0xFF; blk[7 + 4 * g] = (w >> 24) & 0xFF;
    }
    st->pred = (int16_t)pred; st->index = (int8_t)index;
}

void adpcm_decode_block(const uint8_t *blk, int16_t *pcm)
{
    int pred = (int16_t)(blk[0] | (blk[1] << 8));
    int index = blk[2]; if (index > 88) index = 88;
    pcm[0] = (int16_t)pred;
    for (int n = 0; n < (ADPCM_BLOCK_BYTES - 4) * 2; n++) {
        uint8_t code = (blk[4 + n / 2] >> (4 * (n & 1))) & 0xF;
        int step = step_tab[index];
        int vp = ((2 * (code & 7) + 1) * step) >> 3;
        pred += (code & 8) ? -vp : vp;
        if (pred > 32767) pred = 32767; else if (pred < -32768) pred = -32768;
        index += idx_tab[code];
        if (index < 0) index = 0; else if (index > 88) index = 88;
        pcm[1 + n] = (int16_t)pred;
    }
}
