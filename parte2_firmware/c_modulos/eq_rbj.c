#include "eq_rbj.h"
#include <math.h>
void eq_calc(eq_kind_t k, float f0, float fs, float Q, float gain_db, float *c)
{
    const double A = pow(10.0, gain_db / 40.0), w0 = 2.0 * M_PI * f0 / fs;
    const double cw = cos(w0), sw = sin(w0), al = sw / (2.0 * Q), sa = 2.0 * sqrt(A) * al;
    double b0, b1, b2, a0, a1, a2;
    if (k == EQ_PEAK) {
        b0 = 1 + al * A; b1 = -2 * cw; b2 = 1 - al * A; a0 = 1 + al / A; a1 = -2 * cw; a2 = 1 - al / A;
    } else if (k == EQ_LOWSHELF) {
        b0 = A * ((A + 1) - (A - 1) * cw + sa); b1 = 2 * A * ((A - 1) - (A + 1) * cw); b2 = A * ((A + 1) - (A - 1) * cw - sa);
        a0 = (A + 1) + (A - 1) * cw + sa;       a1 = -2 * ((A - 1) + (A + 1) * cw);    a2 = (A + 1) + (A - 1) * cw - sa;
    } else {
        b0 = A * ((A + 1) + (A - 1) * cw + sa); b1 = -2 * A * ((A - 1) + (A + 1) * cw); b2 = A * ((A + 1) + (A - 1) * cw - sa);
        a0 = (A + 1) - (A - 1) * cw + sa;       a1 = 2 * ((A - 1) - (A + 1) * cw);      a2 = (A + 1) - (A - 1) * cw - sa;
    }
    c[0] = (float)(b0 / a0); c[1] = (float)(b1 / a0); c[2] = (float)(b2 / a0); c[3] = (float)(a1 / a0); c[4] = (float)(a2 / a0);
}
void eq_set(eq_bank_t *b, float fs, const float f0[3], float Q, const float g[3])
{
    for (int i = 0; i < 3; i++) eq_calc((eq_kind_t)i, f0[i], fs, Q, g[i], b->coef[i]);
}
void eq_process(eq_bank_t *b, const float *x, float *y, int n)
{
    for (int i = 0; i < n; i++) {
        float v = x[i];
        for (int s = 0; s < 3; s++) {
            const float *c = b->coef[s]; float *w = b->w[s];
            float out = c[0] * v + w[0];
            w[0] = c[1] * v - c[3] * out + w[1];
            w[1] = c[2] * v - c[4] * out;
            v = out;
        }
        y[i] = v;
    }
}
