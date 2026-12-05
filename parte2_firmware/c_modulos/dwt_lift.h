#ifndef DWT_LIFT_H
#define DWT_LIFT_H
/* DWT por lifting (Haar y Daubechies-4 = db2 de MATLAB), extension periodica, floats.
 * Disposicion tras J niveles en x[0..n-1]: [a_J | d_J | d_{J-1} | ... | d_1].  n debe ser multiplo de 2^J. */
typedef enum { WAV_HAAR = 0, WAV_DB2 = 1 } wav_t;
void dwt_fwd(float *x, int n, int J, wav_t w, float *tmp);   /* tmp: n floats */
void dwt_inv(float *x, int n, int J, wav_t w, float *tmp);
#endif
