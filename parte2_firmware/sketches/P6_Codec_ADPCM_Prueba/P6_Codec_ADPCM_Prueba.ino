/*
 * P6 Codec IMA ADPCM: ciclos por muestra y SNR
 * Curso MT417 A, Laboratorios 3 y 4. Autor del archivo: David Nava (20211012C).
 *
 * QUE HACE
 * Genera una senal de prueba (440 Hz + 1500 Hz + ruido pequeno) de 40 bloques, la codifica a IMA ADPCM de 4 bits (bloques de 256
 * bytes, 505 muestras) y la decodifica. Mide ciclos de CPU por muestra, relacion de compresion y SNR. Para usar el microfono real
 * escribe m por el serie (captura 2 s y repite la medicion).
 *
 * CABLEADO
 * INMP441: VDD a 3V3, GND a GND, L/R a GND (canal izquierdo), SCK, WS y SD a los pines MIC_* de la tabla de pines.
 * Pines por placa: ver el bloque CONFIGURACION DE PLACA Y PINES al inicio del codigo.
 * (para la senal sintetica no hace falta cableado).
 *
 * QUE DEBERIAS VER (criterio de aprobado)
 * Compresion 3.94 a 1 (505 muestras de 16 bits en 256 bytes). SNR de un tono limpio: tipicamente 25 a 40 dB (valor de referencia
 * de mi sandbox en el informe, pero el numero valido es el que midas). Ciclos por muestra: decenas, mucho menores que el limite
 * de 240 MHz / 16 kHz = 15000 ciclos por muestra disponibles.
 *
 * NOTAS
 * Este es el codigo C verificado bit a bit contra Python y ffmpeg (formula exacta vp = ((2*(code&7)+1)*step)>>3).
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

#define ADPCM_BLOCK_BYTES   256
#define ADPCM_BLOCK_SAMPLES 505
typedef struct { int16_t pred; int8_t index; } adpcm_state_t;
void adpcm_encode_block(const int16_t *pcm, uint8_t *blk, adpcm_state_t *st);
void adpcm_decode_block(const uint8_t *blk, int16_t *pcm);

static const int8_t idx_tab[16] = {-1,-1,-1,-1,2,4,6,8,-1,-1,-1,-1,2,4,6,8};
static const int16_t step_tab[89] = {
 7,8,9,10,11,12,13,14,16,17,19,21,23,25,28,31,34,37,41,45,50,55,60,66,73,80,88,97,107,118,130,143,
 157,173,190,209,230,253,279,307,337,371,408,449,494,544,598,658,724,796,876,963,1060,1166,1282,1411,
 1552,1707,1878,2066,2272,2499,2749,3024,3327,3660,4026,4428,4871,5358,5894,6484,7132,7845,8630,9493,
 10442,11487,12635,13899,15289,16818,18500,20350,22385,24623,27086,29794,32767};

static inline uint8_t enc_sample(int16_t s, int *pred, int *index)
{
    int step = step_tab[*index];
    int diff = s - *pred;
    uint8_t code = 0;
    if (diff < 0) { code = 8; diff = -diff; }
    int t = step;
    if (diff >= t) { code |= 4; diff -= t; }
    t >>= 1; if (diff >= t) { code |= 2; diff -= t; }
    t >>= 1; if (diff >= t) { code |= 1; }
    int vp = ((2 * (code & 7) + 1) * step) >> 3;          /* Ec. (11): (c2 + c1/2 + c0/4 + 1/8) * paso */
    *pred += (code & 8) ? -vp : vp;
    if (*pred > 32767) *pred = 32767; else if (*pred < -32768) *pred = -32768;
    *index += idx_tab[code];
    if (*index < 0) *index = 0; else if (*index > 88) *index = 88;
    return code;
}

void adpcm_encode_block(const int16_t *pcm, uint8_t *blk, adpcm_state_t *st)
{
    int pred = pcm[0], index = st->index;          /* la primera muestra va en la cabecera */
    blk[0] = (uint8_t)(pred & 0xFF); blk[1] = (uint8_t)((pred >> 8) & 0xFF);
    blk[2] = (uint8_t)index; blk[3] = 0;
    for (int g = 0; g < (ADPCM_BLOCK_BYTES - 4) / 4; g++) {   /* 63 grupos de 8 muestras */
        uint32_t w = 0;
        for (int k = 0; k < 8; k++)
            w |= (uint32_t)enc_sample(pcm[1 + 8 * g + k], &pred, &index) << (4 * k);
        blk[4 + 4 * g] = w & 0xFF; blk[5 + 4 * g] = (w >> 8) & 0xFF;
        blk[6 + 4 * g] = (w >> 16) & 0xFF; blk[7 + 4 * g] = (w >> 24) & 0xFF;
    }
    st->pred = (int16_t)pred; st->index = (int8_t)index;
}

void adpcm_decode_block(const uint8_t *blk, int16_t *pcm)
{
    int pred = (int16_t)(blk[0] | (blk[1] << 8));
    int index = blk[2]; if (index > 88) index = 88;
    pcm[0] = (int16_t)pred;
    for (int n = 0; n < (ADPCM_BLOCK_BYTES - 4) * 2; n++) {
        uint8_t code = (blk[4 + n / 2] >> (4 * (n & 1))) & 0xF;
        int step = step_tab[index];
        int vp = ((2 * (code & 7) + 1) * step) >> 3;
        pred += (code & 8) ? -vp : vp;
        if (pred > 32767) pred = 32767; else if (pred < -32768) pred = -32768;
        index += idx_tab[code];
        if (index < 0) index = 0; else if (index > 88) index = 88;
        pcm[1 + n] = (int16_t)pred;
    }
}

#define NB 40
static int16_t pcm[ADPCM_BLOCK_SAMPLES], dec[ADPCM_BLOCK_SAMPLES];
static uint8_t blk[ADPCM_BLOCK_BYTES];
static int16_t *senal;          // NB bloques
static bool mic_ok = false;

static void medir(const char *nombre)
{
    adpcm_state_t st = {0, 0};
    double se = 0, sn = 0; uint32_t cen = 0, cde = 0;
    for (int b = 0; b < NB; b++) {
        const int16_t *x = senal + b * ADPCM_BLOCK_SAMPLES;
        memcpy(pcm, x, sizeof(pcm));
        uint32_t t0 = ESP.getCycleCount();
        adpcm_encode_block(pcm, blk, &st);
        uint32_t t1 = ESP.getCycleCount();
        adpcm_decode_block(blk, dec);
        uint32_t t2 = ESP.getCycleCount();
        cen += t1 - t0; cde += t2 - t1;
        for (int i = 0; i < ADPCM_BLOCK_SAMPLES; i++) { double e = x[i] - dec[i]; se += (double)x[i] * x[i]; sn += e * e; }
    }
    Serial.printf("[%s] SNR %.1f dB | codificar %.1f ciclos/muestra | decodificar %.1f ciclos/muestra | compresion %.2f a 1\n",
                  nombre, 10.0 * log10(se / (sn + 1e-12)), (double)cen / (NB * ADPCM_BLOCK_SAMPLES),
                  (double)cde / (NB * ADPCM_BLOCK_SAMPLES), 2.0 * ADPCM_BLOCK_SAMPLES / ADPCM_BLOCK_BYTES);
}

static void sintetica()
{
    uint32_t lcg = 12345;
    for (int n = 0; n < NB * ADPCM_BLOCK_SAMPLES; n++) {
        lcg = lcg * 1664525u + 1013904223u;
        float ruido = ((int32_t)(lcg >> 8) / 8388608.0f - 1.0f) * 0.01f;
        float v = 0.3f * sinf(2.0f * (float)M_PI * 440.0f * n / FS_HZ) + 0.2f * sinf(2.0f * (float)M_PI * 1500.0f * n / FS_HZ) + ruido;
        senal[n] = (int16_t)(v * 32767.0f);
    }
}

static void desde_microfono()
{
    static int32_t r[256];
    for (int i = 0; i < 16; i++) mic_leer(r, 256);
    int k = 0, total = NB * ADPCM_BLOCK_SAMPLES;
    while (k < total) { int n = mic_leer(r, 256); for (int i = 0; i < n && k < total; i++) senal[k++] = (int16_t)(r[i] >> 16); }
}

void setup()
{
    Serial.begin(115200);
    delay(1500);
    senal = (int16_t *)malloc(sizeof(int16_t) * NB * ADPCM_BLOCK_SAMPLES);
    Serial.println("=== P6 ADPCM ===");
    sintetica();
    medir("sintetica");
    mic_init(); mic_ok = true;
    Serial.println("Escribe m para medir con el microfono real.");
}

void loop()
{
    if (Serial.available() && Serial.read() == 'm' && mic_ok) { desde_microfono(); medir("microfono"); }
}
