#include "dwt_lift.h"
#include <math.h>
#define S3   1.7320508075688772f
#define K0   0.5176380902050415f   /* (sqrt(3)-1)/sqrt(2) */
#define K1   1.9318516525781366f   /* (sqrt(3)+1)/sqrt(2) */
#define IR2  0.7071067811865476f

/* un nivel sobre x[0..m-1]; salida [a | d] */
static void level_fwd(float *x, int m, wav_t w, float *t)
{
    int h = m / 2;
    if (w == WAV_HAAR) {
        for (int i = 0; i < h; i++) { t[i] = (x[2*i] + x[2*i+1]) * IR2; t[h+i] = (x[2*i] - x[2*i+1]) * IR2; }
    } else {
        float *s = t, *d = t + h;                       /* s y d de trabajo */
        for (int i = 0; i < h; i++) s[i] = x[2*i] + S3 * x[2*i+1];
        for (int i = 0; i < h; i++) {
            int im = (i == 0) ? h - 1 : i - 1;
            d[i] = x[2*i+1] - (S3 / 4.0f) * s[i] - ((S3 - 2.0f) / 4.0f) * s[im];
        }
        for (int i = 0; i < h; i++) { int ip = (i == h - 1) ? 0 : i + 1; s[i] -= d[ip]; }
        for (int i = 0; i < h; i++) { s[i] *= K0; d[i] *= K1; }
    }
    for (int i = 0; i < m; i++) x[i] = t[i];
}
static void level_inv(float *x, int m, wav_t w, float *t)
{
    int h = m / 2;
    if (w == WAV_HAAR) {
        for (int i = 0; i < h; i++) { t[2*i] = (x[i] + x[h+i]) * IR2; t[2*i+1] = (x[i] - x[h+i]) * IR2; }
    } else {
        float *sa = t, *da = t + h;                      /* reutiliza tmp como [s | d] y escribe en x */
        for (int i = 0; i < h; i++) { sa[i] = x[i] / K0; da[i] = x[h+i] / K1; }
        for (int i = 0; i < h; i++) { int ip = (i == h - 1) ? 0 : i + 1; sa[i] += da[ip]; }
        for (int i = 0; i < h; i++) {
            int im = (i == 0) ? h - 1 : i - 1;
            x[2*i+1] = da[i] + (S3 / 4.0f) * sa[i] + ((S3 - 2.0f) / 4.0f) * sa[im];
        }
        for (int i = 0; i < h; i++) x[2*i] = sa[i] - S3 * x[2*i+1];
        return;
    }
    for (int i = 0; i < m; i++) x[i] = t[i];
}
void dwt_fwd(float *x, int n, int J, wav_t w, float *tmp)
{ for (int j = 0, m = n; j < J; j++, m >>= 1) level_fwd(x, m, w, tmp); }
void dwt_inv(float *x, int n, int J, wav_t w, float *tmp)
{ for (int j = J - 1; j >= 0; j--) level_inv(x, n >> j, w, tmp); }
