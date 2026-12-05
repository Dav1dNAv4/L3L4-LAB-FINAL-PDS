/*
 * P8 Transformada wavelet (Haar y db2) y eliminacion de ruido
 * Curso MT417 A, Laboratorios 3 y 4. Autor del archivo: David Nava (20211012C).
 *
 * QUE HACE
 * Con una senoide de 440 Hz mas ruido: aplica la DWT por lifting de J = 5 niveles sobre tramas de 1024 muestras (Haar y db2),
 * mide ciclos por trama, comprueba la reconstruccion perfecta, y elimina ruido con umbral universal de Donoho
 * (sigma = mediana(|d1|) / 0.6745, umbral = sigma sqrt(2 ln N)) con umbral suave y con umbral duro, midiendo la mejora de SNR.
 *
 * CABLEADO
 * Ninguno (senal interna).
 *
 * QUE DEBERIAS VER (criterio de aprobado)
 * Error de reconstruccion menor que 1e-5 en ambas wavelets. En mi sandbox [S] con este mismo codigo: db2 con umbral duro sube el SNR
 * de 16.9 a 18.2 dB (mejora pequeña), db2 suave llega a 12.8 dB y Haar empeora en ambos casos (8.9 suave, 12.8 duro). Motivo: una senoide
 * de 440 Hz es suave y Haar (escalones) la reparte en muchos coeficientes grandes y chicos; el umbral universal es conservador y el suave
 * encoge ademas los coeficientes grandes (sesgo). Tus valores pueden variar un poco; lo que debes entender y explicar es ese contraste.
 * Ciclos por trama muy por debajo de los 15.4 millones disponibles por trama (64 ms a 240 MHz).
 *
 * NOTAS
 * Disposicion tras J niveles: [a_J | d_J | ... | d_1]. d_1 ocupa las posiciones N/2 a N-1.
 */

#include <Arduino.h>
#include <math.h>
#include <stdlib.h>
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

typedef enum { WAV_HAAR = 0, WAV_DB2 = 1 } wav_t;
void dwt_fwd(float *x, int n, int J, wav_t w, float *tmp);
void dwt_inv(float *x, int n, int J, wav_t w, float *tmp);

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

#define N 1024
#define J 5
static float limpia[N], ruidosa[N], c[N], tmp[N], rec[N], absd[N / 2];

static int cmpf(const void *a, const void *b) { float x = *(const float *)a, y = *(const float *)b; return (x > y) - (x < y); }
static double snr(const float *ref, const float *x)
{
    double s = 0, e = 0; for (int i = 0; i < N; i++) { s += (double)ref[i] * ref[i]; double d = ref[i] - x[i]; e += d * d; }
    return 10.0 * log10(s / (e + 1e-30));
}

static void probar(wav_t w, const char *nombre)
{
    memcpy(c, ruidosa, sizeof(c));
    uint32_t t0 = ESP.getCycleCount();
    dwt_fwd(c, N, J, w, tmp);
    uint32_t t1 = ESP.getCycleCount();
    memcpy(rec, c, sizeof(c));
    uint32_t t2 = ESP.getCycleCount();
    dwt_inv(rec, N, J, w, tmp);
    uint32_t t3 = ESP.getCycleCount();
    double emax = 0; for (int i = 0; i < N; i++) { double e = fabs(rec[i] - ruidosa[i]); if (e > emax) emax = e; }
    Serial.printf("[%s] directa %u ciclos | inversa %u ciclos | error reconstruccion %.2e\n", nombre, (unsigned)(t1 - t0), (unsigned)(t3 - t2), emax);

    for (int i = 0; i < N / 2; i++) absd[i] = fabsf(c[N / 2 + i]);
    qsort(absd, N / 2, sizeof(float), cmpf);
    float sigma = 0.5f * (absd[N / 4 - 1] + absd[N / 4]) / 0.6745f;
    float umbral = sigma * sqrtf(2.0f * logf((float)N));
    int ka = N >> J;                                              // los detalles empiezan despues de a_J
    memcpy(rec, c, sizeof(c));
    for (int i = ka; i < N; i++) { float v = c[i], a = fabsf(v) - umbral; c[i] = (a > 0) ? ((v > 0) ? a : -a) : 0; }   // umbral suave
    for (int i = ka; i < N; i++) if (fabsf(rec[i]) < umbral) rec[i] = 0;                                              // umbral duro
    dwt_inv(c, N, J, w, tmp);
    dwt_inv(rec, N, J, w, tmp);
    Serial.printf("[%s] sigma estimada %.4f | umbral %.4f | SNR antes %.1f dB | suave %.1f dB | duro %.1f dB\n",
                  nombre, sigma, umbral, snr(limpia, ruidosa), snr(limpia, c), snr(limpia, rec));
}

void setup()
{
    Serial.begin(115200);
    delay(1500);
    Serial.println("=== P8 DWT ===");
    uint32_t lcg = 4242;
    for (int n = 0; n < N; n++) {
        lcg = lcg * 1664525u + 1013904223u; float u1 = ((lcg >> 8) + 0.5f) / 16777216.0f;
        lcg = lcg * 1664525u + 1013904223u; float u2 = ((lcg >> 8) + 0.5f) / 16777216.0f;
        float g = sqrtf(-2.0f * logf(u1)) * cosf(2.0f * (float)M_PI * u2);   // ruido gaussiano
        limpia[n] = 0.5f * sinf(2.0f * (float)M_PI * 440.0f * n / FS_HZ);
        ruidosa[n] = limpia[n] + 0.05f * g;
    }
    probar(WAV_HAAR, "Haar");
    probar(WAV_DB2, "db2 ");
    Serial.printf("Presupuesto por trama: %.0f ciclos\n", (double)ESP.getCpuFreqMHz() * 1e6 * N / FS_HZ);
}

void loop() { delay(1000); }
