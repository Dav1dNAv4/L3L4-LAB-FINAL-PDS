/* eq_cli fs Q f0a f0b f0c ga gb gc in.f32 out.f32 */
#include <stdio.h>
#include <stdlib.h>
#include "eq_rbj.h"
int main(int c, char **v){
    if (c < 11) return 1;
    eq_bank_t b = {0}; float f0[3] = {atof(v[3]), atof(v[4]), atof(v[5])}, g[3] = {atof(v[6]), atof(v[7]), atof(v[8])};
    eq_set(&b, atof(v[1]), f0, atof(v[2]), g);
    FILE *fi = fopen(v[9], "rb"), *fo = fopen(v[10], "wb"); float x[1024], y[1024]; size_t n;
    while ((n = fread(x, 4, 1024, fi)) > 0) { eq_process(&b, x, y, (int)n); fwrite(y, 4, n, fo); }
    return 0;
}
