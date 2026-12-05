#ifndef EQ_RBJ_H
#define EQ_RBJ_H
/* Ecualizador de tres bandas (low-shelf, peaking, high-shelf) con formulas de Bristow-Johnson.
 * Convencion de coeficientes: coef = {b0, b1, b2, a1, a2}, H(z) = (b0 + b1 z^-1 + b2 z^-2) / (1 + a1 z^-1 + a2 z^-2).
 * Realizacion: forma directa II transpuesta (misma que dsps_biquad_f32; ver nota en el informe). */
typedef enum { EQ_LOWSHELF = 0, EQ_PEAK = 1, EQ_HIGHSHELF = 2 } eq_kind_t;
typedef struct { float coef[3][5]; float w[3][2]; } eq_bank_t;   /* mismo tipo que el Codigo 2 del enunciado */
void eq_calc(eq_kind_t k, float f0, float fs, float Q, float gain_db, float *coef5);
void eq_set(eq_bank_t *b, float fs, const float f0[3], float Q, const float gain_db[3]);
void eq_process(eq_bank_t *b, const float *x, float *y, int n);     /* puede ser in-place */
#endif
