/*
 * P1 Nivel del microfono INMP441 en dBFS
 * Curso MT417 A, Laboratorios 3 y 4. Autor del archivo: David Nava (20211012C).
 *
 * QUE HACE
 * Lee el INMP441 por I2S y cada 0.25 s imprime: media (DC), nivel RMS en dBFS, pico en dBFS y una barra.
 * dBFS = 20 log10(valor / fondo de escala). 0 dBFS es el mayor valor que cabe en 24 bits.
 *
 * CABLEADO
 * INMP441: VDD a 3V3, GND a GND, L/R a GND (canal izquierdo), SCK, WS y SD a los pines MIC_* de la tabla de pines.
 * Pines por placa: ver el bloque CONFIGURACION DE PLACA Y PINES al inicio del codigo.
 *
 * QUE DEBERIAS VER (criterio de aprobado)
 * Cuarto en silencio: RMS muy bajo (del orden de -80 a -65 dBFS; el valor exacto es tu medicion, anotalo para el informe).
 * Hablando a 30 cm: RMS entre -40 y -20 dBFS. Dando un golpe de palmas cerca: picos que se acercan a 0 dBFS.
 * Si dice SIN SENAL (todas las muestras iguales) hay un problema de cableado: revisa SCK, WS, SD y la alimentacion.
 *
 * NOTAS
 * El INMP441 entrega 24 bits utiles en una palabra de 32 bits. Se desplaza 8 bits a la derecha y se divide entre 2^23.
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

#define N 1024
static int32_t buf[N];
static float dbfs(float x) { return 20.0f * log10f(x + 1e-12f); }

void setup()
{
    Serial.begin(115200);
    delay(1500);
    mic_init();
    for (int i = 0; i < 16; i++) mic_leer(buf, N);   // descarta 1 s de arranque del microfono
    Serial.println("=== P1 Nivel del microfono (dBFS) ===");
}

void loop()
{
    static int cuenta = 0;
    static float acc_rms = 0, acc_pk = 0, acc_dc = 0;
    int n = mic_leer(buf, N);
    if (n < N) return;

    double s = 0;
    bool todas_iguales = true;
    for (int i = 0; i < n; i++) { s += mic_a_float(buf[i]); if (buf[i] != buf[0]) todas_iguales = false; }
    float dc = (float)(s / n);
    double q = 0; float pk = 0;
    for (int i = 0; i < n; i++) {
        float v = mic_a_float(buf[i]) - dc;
        q += (double)v * v;
        if (fabsf(v) > pk) pk = fabsf(v);
    }
    float rms = sqrtf((float)(q / n));
    acc_rms += rms * rms; if (pk > acc_pk) acc_pk = pk; acc_dc += dc;

    if (todas_iguales) { Serial.println("SIN SENAL: todas las muestras iguales. Revisa el cableado."); delay(500); return; }

    if (++cuenta == 4) {                         // 4 bloques de 64 ms = 0.256 s
        float r = sqrtf(acc_rms / 4);
        float db = dbfs(r);
        int barras = (int)((db + 90.0f) * 0.5f); if (barras < 0) barras = 0; if (barras > 45) barras = 45;
        char b[64]; for (int i = 0; i < barras; i++) b[i] = '#'; b[barras] = 0;
        Serial.printf("RMS %6.1f dBFS | pico %6.1f dBFS | DC %+8.5f | %s\n", db, dbfs(acc_pk), acc_dc / 4, b);
        cuenta = 0; acc_rms = 0; acc_pk = 0; acc_dc = 0;
    }
}
