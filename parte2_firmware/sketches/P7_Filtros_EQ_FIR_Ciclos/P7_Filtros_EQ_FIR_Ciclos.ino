/*
 * P7 Ecualizador de 3 biquads y FIR de 64 etapas: ciclos por muestra y respuesta
 * Curso MT417 A, Laboratorios 3 y 4. Autor del archivo: David Nava (20211012C).
 *
 * QUE HACE
 * 1) Mide los ciclos por muestra del ecualizador RBJ (3 biquads) y de un FIR pasa bajas de 65 coeficientes (Hamming, 4 kHz a 16 kHz).
 * 2) Comprueba la ganancia del EQ con tonos de 50, 1000 y 6000 Hz (low shelf de +6 dB a 200 Hz): debe dar +6, 0 y 0 dB aproximadamente.
 * 3) Compara el FIR en float contra un calculo en double (error maximo).
 *
 * CABLEADO
 * Ninguno (usa senales internas).
 *
 * QUE DEBERIAS VER (criterio de aprobado)
 * EQ: ganancia medida cerca de +6.0, 0.0 y 0.0 dB (tolerancia 0.5 dB). FIR: error maximo menor que 1e-5. Ciclos por muestra:
 * EQ de decenas y FIR de unos cientos (65 productos). Todo muy por debajo de los 15000 ciclos por muestra disponibles.
 *
 * NOTAS
 * Es la medicion que pide el item de ciclos de procesamiento. Anota los numeros de TU placa en la tabla del informe.
 */

#include <Arduino.h>
#include <math.h>
#include <stdint.h>
// ============ CONFIGURACION DE PLACA Y PINES ============
// 1 = ESP32-S3 SuperMini   |   0 = ESP32 DevKit clasico (WROOM o WROVER)
// Nota: el ESP32-C3 SuperMini NO sirve para el sistema completo (solo tiene un controlador I2S).
#define PLACA_S3_SUPERMINI 1

#if PLACA_S3_SUPERMINI
  #define MIC_SCK   4     // INMP441 pin SCK
  #define MIC_WS    5     // INMP441 pin WS
  #define MIC_SD    6     // INMP441 pin SD (dato del microfono hacia el ESP32)
  #define SPK_BCLK  7     // MAX98357A pin BCLK
  #define SPK_LRC   8     // MAX98357A pin LRC
  #define SPK_DIN   9     // MAX98357A pin DIN
  #define SD_CS    10     // modulo microSD
  #define SD_MOSI  11
  #define SD_SCK   12
  #define SD_MISO  13
#else
  #define MIC_SCK  32
  #define MIC_WS   33
  #define MIC_SD   35     // GPIO35 es solo entrada: justo lo que necesita el dato del microfono
  #define SPK_BCLK 27
  #define SPK_LRC  26
  #define SPK_DIN  25
  #define SD_CS     5
  #define SD_MOSI  23
  #define SD_SCK   18
  #define SD_MISO  19
#endif

#define FS_HZ 16000     // frecuencia de muestreo de las pruebas (el INMP441 admite de 8 a 50 kHz)

typedef enum { EQ_LOWSHELF = 0, EQ_PEAK = 1, EQ_HIGHSHELF = 2 } eq_kind_t;
typedef struct { float coef[3][5]; float w[3][2]; } eq_bank_t;
void eq_calc(eq_kind_t k, float f0, float fs, float Q, float gain_db, float *coef5);
void eq_set(eq_bank_t *b, float fs, const float f0[3], float Q, const float gain_db[3]);
void eq_process(eq_bank_t *b, const float *x, float *y, int n);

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

#define NB 1024
#define NT 65
static float x[NB], y[NB], hist[NB + NT - 1], h[NT];
static eq_bank_t eq;

static void diseno_fir()
{
    const double fc = 4000.0 / FS_HZ, M = NT - 1; double s = 0;
    for (int n = 0; n < NT; n++) {
        double m = n - M / 2, sinc = (m == 0) ? 2 * fc : sin(2 * M_PI * fc * m) / (M_PI * m);
        double w = 0.54 - 0.46 * cos(2 * M_PI * n / M);
        h[n] = (float)(sinc * w); s += h[n];
    }
    for (int n = 0; n < NT; n++) h[n] = (float)(h[n] / s);      // ganancia unitaria en continua
}

static void fir(const float *in, float *out, int n)
{
    memset(hist + NT - 1, 0, 0);
    for (int i = 0; i < n; i++) {
        const float *p = hist + NT - 1 + i; float acc = 0;
        for (int k = 0; k < NT; k++) acc += h[k] * p[-k];
        out[i] = acc;
    }
}

static float ganancia_eq_db(float f)
{
    const float g[3] = {6, 0, 0}, f0[3] = {200, 1000, 4000};
    eq_set(&eq, FS_HZ, f0, 0.8f, g);
    for (int i = 0; i < 3; i++) eq.w[i][0] = eq.w[i][1] = 0;
    for (int n = 0; n < NB; n++) x[n] = 0.1f * sinf(2.0f * (float)M_PI * f * n / FS_HZ);
    eq_process(&eq, x, y, NB);
    double pi = 0, po = 0;
    for (int n = NB / 2; n < NB; n++) { pi += x[n] * x[n]; po += y[n] * y[n]; }   // regimen permanente
    return (float)(10.0 * log10(po / pi));
}

void setup()
{
    Serial.begin(115200);
    delay(1500);
    Serial.println("=== P7 Filtros ===");
    diseno_fir();
    Serial.printf("Ganancia EQ a   50 Hz: %+.2f dB (esperado cerca de +6)\n", ganancia_eq_db(50));
    Serial.printf("Ganancia EQ a 1000 Hz: %+.2f dB (esperado cerca de 0)\n", ganancia_eq_db(1000));
    Serial.printf("Ganancia EQ a 6000 Hz: %+.2f dB (esperado cerca de 0)\n", ganancia_eq_db(6000));

    uint32_t lcg = 777;
    for (int n = 0; n < NB; n++) { lcg = lcg * 1664525u + 1013904223u; x[n] = ((int32_t)(lcg >> 8) / 8388608.0f - 1.0f) * 0.5f; }

    uint32_t t0 = ESP.getCycleCount();
    eq_process(&eq, x, y, NB);
    uint32_t t1 = ESP.getCycleCount();
    Serial.printf("EQ 3 biquads : %.1f ciclos/muestra\n", (double)(t1 - t0) / NB);

    memset(hist, 0, sizeof(hist));
    memcpy(hist + NT - 1, x, sizeof(float) * NB);
    t0 = ESP.getCycleCount();
    fir(x, y, NB);
    t1 = ESP.getCycleCount();
    Serial.printf("FIR %d coef  : %.1f ciclos/muestra\n", NT, (double)(t1 - t0) / NB);

    double emax = 0;
    for (int i = 0; i < NB; i++) {
        double r = 0;
        for (int k = 0; k < NT; k++) r += (double)h[k] * hist[NT - 1 + i - k];
        double e = fabs(r - y[i]); if (e > emax) emax = e;
    }
    Serial.printf("FIR error maximo float contra double: %.2e\n", emax);
    Serial.printf("Presupuesto: %.0f ciclos por muestra a %d MHz y %d Hz\n", (double)ESP.getCpuFreqMHz() * 1e6 / FS_HZ, (int)ESP.getCpuFreqMHz(), FS_HZ);
}

void loop() { delay(1000); }
