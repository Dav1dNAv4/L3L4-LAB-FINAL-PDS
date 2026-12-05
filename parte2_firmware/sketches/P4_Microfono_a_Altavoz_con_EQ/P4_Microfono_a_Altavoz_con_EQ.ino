/*
 * P4 Microfono a altavoz con ecualizador de 3 bandas
 * Curso MT417 A, Laboratorios 3 y 4. Autor del archivo: David Nava (20211012C).
 *
 * QUE HACE
 * Lazo en tiempo real: INMP441 -> quita DC -> ecualizador RBJ (graves 200 Hz, medios 1 kHz, agudos 4 kHz) -> ganancia -> MAX98357A.
 * Comandos: q/w graves -/+ 3 dB, a/s medios, z/x agudos, g/h ganancia -/+, 0 reinicia. Gains del EQ entre -12 y +12 dB.
 *
 * CABLEADO
 * INMP441: VDD a 3V3, GND a GND, L/R a GND (canal izquierdo), SCK, WS y SD a los pines MIC_* de la tabla de pines.
 * Pines por placa: ver el bloque CONFIGURACION DE PLACA Y PINES al inicio del codigo.
 * MAX98357A: VIN a 5V (o 3V3), GND a GND, BCLK, LRC y DIN a los pines SPK_*; SD (shutdown) sin conectar o a 3V3; GAIN sin conectar (9 dB).
 * Altavoz de 4 a 8 ohm entre OUT+ y OUT-, NUNCA a GND.
 *
 * QUE DEBERIAS VER (criterio de aprobado)
 * Tu voz sale por el altavoz con un retardo pequeño (decenas de ms). Subir graves o agudos debe notarse en el timbre.
 * PROTECCION CONTRA REALIMENTACION: si el pico pasa de 0.8 durante 20 bloques seguidos se silencia el altavoz y se avisa.
 * Pon el microfono lejos del altavoz o usa audifonos con amplificador. Empieza con ganancia 1.
 *
 * NOTAS
 * El EQ es el mismo codigo verificado en mi sandbox contra Python (formulas de Bristow Johnson, forma directa II transpuesta).
 */

#include <Arduino.h>
#include <math.h>

// Tipos del ecualizador: deben ir antes de la primera funcion porque el IDE de Arduino
// genera los prototipos automaticamente justo ahi.
typedef enum { EQ_LOWSHELF = 0, EQ_PEAK = 1, EQ_HIGHSHELF = 2 } eq_kind_t;
typedef struct { float coef[3][5]; float w[3][2]; } eq_bank_t;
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

// ============ MICROFONO INMP441 (I2S0, solo recepcion) ============
#include "driver/i2s.h"
static void mic_init()
{
    i2s_config_t c = {};
    c.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX);
    c.sample_rate = FS_HZ;
    c.bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT;          // el INMP441 entrega 24 bits dentro de una palabra de 32
    c.channel_format = I2S_CHANNEL_FMT_ONLY_LEFT;           // pin L/R del INMP441 a GND = canal izquierdo
    c.communication_format = I2S_COMM_FORMAT_STAND_I2S;
    c.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
    c.dma_buf_count = 8;
    c.dma_buf_len = 256;
    c.use_apll = false;
    i2s_pin_config_t p = {};
    p.mck_io_num = I2S_PIN_NO_CHANGE;
    p.bck_io_num = MIC_SCK;
    p.ws_io_num = MIC_WS;
    p.data_out_num = I2S_PIN_NO_CHANGE;
    p.data_in_num = MIC_SD;
    i2s_driver_install(I2S_NUM_0, &c, 0, NULL);
    i2s_set_pin(I2S_NUM_0, &p);
    i2s_zero_dma_buffer(I2S_NUM_0);
}
// Lee n palabras de 32 bits; devuelve cuantas llegaron
static int mic_leer(int32_t *buf, int n)
{
    size_t br = 0;
    i2s_read(I2S_NUM_0, buf, n * 4, &br, portMAX_DELAY);
    return (int)(br / 4);
}
// Palabra de 32 bits (24 utiles a la izquierda) a flotante en [-1, 1)
static inline float mic_a_float(int32_t raw) { return (float)(raw >> 8) / 8388608.0f; }

// ============ AMPLIFICADOR MAX98357A (I2S1, solo transmision) ============
#include "driver/i2s.h"
static void spk_init()
{
    i2s_config_t c = {};
    c.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX);
    c.sample_rate = FS_HZ;
    c.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
    c.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT;          // estereo: se envia la misma muestra a ambos lados
    c.communication_format = I2S_COMM_FORMAT_STAND_I2S;
    c.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
    c.dma_buf_count = 8;
    c.dma_buf_len = 256;
    c.use_apll = false;
    c.tx_desc_auto_clear = true;
    i2s_pin_config_t p = {};
    p.mck_io_num = I2S_PIN_NO_CHANGE;
    p.bck_io_num = SPK_BCLK;
    p.ws_io_num = SPK_LRC;
    p.data_out_num = SPK_DIN;
    p.data_in_num = I2S_PIN_NO_CHANGE;
    i2s_driver_install(I2S_NUM_1, &c, 0, NULL);
    i2s_set_pin(I2S_NUM_1, &p);
    i2s_zero_dma_buffer(I2S_NUM_1);
}
// Envia n muestras mono (float en [-1, 1]); las duplica a L y R, limita y convierte a int16
static void spk_escribir(const float *x, int n)
{
    static int16_t est[512];
    int i = 0;
    while (i < n) {
        int m = (n - i > 256) ? 256 : (n - i);
        for (int k = 0; k < m; k++) {
            float v = x[i + k];
            if (v > 0.999f) v = 0.999f; else if (v < -0.999f) v = -0.999f;
            int16_t s = (int16_t)(v * 32767.0f);
            est[2 * k] = s; est[2 * k + 1] = s;
        }
        size_t bw = 0;
        i2s_write(I2S_NUM_1, est, m * 4, &bw, portMAX_DELAY);
        i += m;
    }
}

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

#define N 256
static int32_t raw[N];
static float x[N], y[N];
static eq_bank_t eq;
static float gdb[3] = {0, 0, 0};
static const float f0[3] = {200.0f, 1000.0f, 4000.0f};
static float ganancia = 1.0f;
static float xp = 0, yp = 0;     // filtro quita DC: y[n] = x[n] - x[n-1] + 0.995 y[n-1]
static int pasadas = 0;
static bool silencio = false;

static void actualizar()
{
    eq_set(&eq, (float)FS_HZ, f0, 0.8f, gdb);
    Serial.printf("graves %+.0f dB | medios %+.0f dB | agudos %+.0f dB | ganancia %.1f\n", gdb[0], gdb[1], gdb[2], ganancia);
}
static void cambia(int i, float d) { gdb[i] += d; if (gdb[i] > 12) gdb[i] = 12; if (gdb[i] < -12) gdb[i] = -12; actualizar(); }

void setup()
{
    Serial.begin(115200);
    delay(1500);
    mic_init(); spk_init();
    for (int i = 0; i < 3; i++) for (int j = 0; j < 2; j++) eq.w[i][j] = 0;
    actualizar();
    Serial.println("P4 lazo con EQ. Comandos: q/w graves, a/s medios, z/x agudos, g/h ganancia, 0 reinicia");
}

void loop()
{
    while (Serial.available()) {
        char c = Serial.read();
        if (c == 'q') cambia(0, -3);
        if (c == 'w') cambia(0, 3);
        if (c == 'a') cambia(1, -3);
        if (c == 's') cambia(1, 3);
        if (c == 'z') cambia(2, -3);
        if (c == 'x') cambia(2, 3);
        if (c == 'g' && ganancia > 0.5f) { ganancia -= 0.5f; actualizar(); }
        if (c == 'h' && ganancia < 8.0f) { ganancia += 0.5f; actualizar(); }
        if (c == '0') { gdb[0] = gdb[1] = gdb[2] = 0; ganancia = 1.0f; silencio = false; pasadas = 0; actualizar(); }
    }
    int n = mic_leer(raw, N);
    for (int i = 0; i < n; i++) {
        float v = mic_a_float(raw[i]);
        yp = v - xp + 0.995f * yp; xp = v;
        x[i] = yp;
    }
    eq_process(&eq, x, y, n);
    float pk = 0;
    for (int i = 0; i < n; i++) { y[i] *= ganancia; if (fabsf(y[i]) > pk) pk = fabsf(y[i]); }
    if (pk > 0.8f) pasadas++; else if (pasadas > 0) pasadas--;
    if (pasadas >= 20 && !silencio) { silencio = true; Serial.println("REALIMENTACION: altavoz silenciado. Aleja el microfono y escribe 0."); }
    if (silencio) for (int i = 0; i < n; i++) y[i] = 0;
    spk_escribir(y, n);
}
