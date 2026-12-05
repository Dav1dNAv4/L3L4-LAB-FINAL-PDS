/*
 * P5 Nivel por frecuencia con Goertzel (respuesta altavoz a microfono)
 * Curso MT417 A, Laboratorios 3 y 4. Autor del archivo: David Nava (20211012C).
 *
 * QUE HACE
 * Cada 0.256 s (4096 muestras con ventana Hann) calcula el nivel de 8 frecuencias (125 a 6000 Hz) con el algoritmo de Goertzel y
 * lo imprime en dBFS como pico de senoide. Sirve para medir el piso de ruido por banda y, con otro equipo reproduciendo un tono,
 * la sensibilidad del microfono.
 *
 * CABLEADO
 * INMP441: VDD a 3V3, GND a GND, L/R a GND (canal izquierdo), SCK, WS y SD a los pines MIC_* de la tabla de pines.
 * Pines por placa: ver el bloque CONFIGURACION DE PLACA Y PINES al inicio del codigo.
 *
 * QUE DEBERIAS VER (criterio de aprobado)
 * En silencio: todas las frecuencias muy bajas y parecidas (piso de ruido). Con un tono de 1 kHz de un celular a 20 cm:
 * la fila de 1000 Hz sube de 30 a 50 dB sobre las demas. Las frecuencias elegidas caen exactamente en bines de la FFT de 4096
 * puntos a 16 kHz (multiplos de 3.906 Hz), asi que no hay perdida por falta de coincidencia de bin.
 *
 * NOTAS
 * Para una senoide de amplitud A la ventana Hann da |X| = A N / 4, por eso A = 4 |X| / N.
 */

#include <Arduino.h>
#include <math.h>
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

#define NG 4096
#define NF 8
static const float F[NF] = {125, 250, 500, 1000, 2000, 3000, 4000, 6000};
static float x[NG];
static int32_t blk[256];

static float goertzel_dbfs(const float *s, int n, float f)
{
    float w = 2.0f * (float)M_PI * f / FS_HZ, c = 2.0f * cosf(w), s1 = 0, s2 = 0;
    for (int i = 0; i < n; i++) {
        float h = 0.5f - 0.5f * cosf(2.0f * (float)M_PI * i / n);       // ventana Hann
        float s0 = s[i] * h + c * s1 - s2; s2 = s1; s1 = s0;
    }
    float pot = s1 * s1 + s2 * s2 - c * s1 * s2;
    float A = 4.0f * sqrtf(pot > 0 ? pot : 0) / n;
    return 20.0f * log10f(A + 1e-12f);
}

void setup()
{
    Serial.begin(115200);
    delay(1500);
    mic_init();
    for (int i = 0; i < 16; i++) mic_leer(blk, 256);
    Serial.println("=== P5 Goertzel. Frecuencia_Hz,Nivel_dBFS (pico de senoide) ===");
}

void loop()
{
    int k = 0;
    while (k < NG) { int n = mic_leer(blk, 256); for (int i = 0; i < n && k < NG; i++) x[k++] = mic_a_float(blk[i]); }
    double m = 0; for (int i = 0; i < NG; i++) m += x[i]; m /= NG;
    for (int i = 0; i < NG; i++) x[i] -= (float)m;
    for (int j = 0; j < NF; j++) Serial.printf("%5.0f Hz  %7.1f dBFS\n", F[j], goertzel_dbfs(x, NG, F[j]));
    Serial.println("---");
    delay(700);
}
