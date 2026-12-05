/* dwt_cli fwd|inv haar|db2 J N in.f32 out.f32 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "dwt_lift.h"
int main(int c, char **v){
    if (c < 7) return 1;
    int J = atoi(v[3]), n = atoi(v[4]); wav_t w = strcmp(v[2], "haar") ? WAV_DB2 : WAV_HAAR;
    float *x = malloc(4*n), *t = malloc(4*n);
    FILE *fi = fopen(v[5], "rb"), *fo = fopen(v[6], "wb");
    while (fread(x, 4, n, fi) == (size_t)n) {
        if (!strcmp(v[1], "fwd")) dwt_fwd(x, n, J, w, t); else dwt_inv(x, n, J, w, t);
        fwrite(x, 4, n, fo);
    }
    return 0;
}
