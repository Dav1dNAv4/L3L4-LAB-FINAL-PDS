/* Uso: adpcm_cli enc in.raw out.bin  |  adpcm_cli dec in.bin out.raw   (raw = int16 LE mono) */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ima_adpcm.h"
int main(int argc, char **argv)
{
    if (argc < 4) return 1;
    FILE *fi = fopen(argv[2], "rb"), *fo = fopen(argv[3], "wb");
    if (!fi || !fo) return 2;
    if (!strcmp(argv[1], "enc")) {
        int16_t pcm[ADPCM_BLOCK_SAMPLES]; uint8_t blk[ADPCM_BLOCK_BYTES]; adpcm_state_t st = {0, 0};
        for (;;) {
            size_t n = fread(pcm, 2, ADPCM_BLOCK_SAMPLES, fi);
            if (n == 0) break;
            if (n < ADPCM_BLOCK_SAMPLES) memset(pcm + n, 0, 2 * (ADPCM_BLOCK_SAMPLES - n));
            adpcm_encode_block(pcm, blk, &st); fwrite(blk, 1, ADPCM_BLOCK_BYTES, fo);
        }
    } else {
        int16_t pcm[ADPCM_BLOCK_SAMPLES]; uint8_t blk[ADPCM_BLOCK_BYTES];
        while (fread(blk, 1, ADPCM_BLOCK_BYTES, fi) == ADPCM_BLOCK_BYTES) {
            adpcm_decode_block(blk, pcm); fwrite(pcm, 2, ADPCM_BLOCK_SAMPLES, fo);
        }
    }
    fclose(fi); fclose(fo); return 0;
}
