/*
 * P11 y P12 Sistema integrado de audio (placa 4): Monitorear, Grabar, Reproducir, con filtro y ecualizador
 * Curso MT417 A, Laboratorios 3 y 4. Autor del archivo: David Nava (20211012C).
 *
 * QUE HACE
 * Un solo sketch con tareas de FreeRTOS y colas (StreamBuffer) entre adquisicion, procesamiento y salida.
 *   Nucleo 0: tarea rx (INMP441, I2S0, pasa-altos de 100 Hz) y tarea io (microSD: grabar, leer, RAM, latencia).
 *   Nucleo 1: tarea dsp (filtro seleccionado, ecualizador de 3 bandas, volumen, MAX98357A en I2S1) y la interfaz serie (loop).
 * Modos: Monitorear (microfono a altavoz), Grabar ADPCM o WAV PCM16 a la microSD, Reproducir WAV PCM16 (mono o estereo, cualquier fs)
 * o WAV IMA ADPCM, grabacion de 5 s en RAM con ecualizador y reproduccion, medicion de latencia y prueba de resistencia.
 * Reproduce tambien MP3 desde la microSD con el decodificador Helix de punto fijo (libreria arduino-libhelix, USAR_MP3 = 1):
 * mide por trama el tiempo de decodificacion frente al presupuesto (1152 muestras / fs = 26.12 ms a 44.1 kHz).
 *
 * CABLEADO (el de las pruebas P4, P9 y P10)
 * INMP441: VDD a 3V3, GND a GND, L/R a GND (canal izquierdo), SCK, WS y SD a los pines MIC_* de la tabla de pines.
 * MAX98357A: VIN a 5V, GND a GND, BCLK, LRC y DIN a los pines SPK_*; SD (shutdown) sin conectar o a 3V3; GAIN sin conectar (9 dB).
 * Altavoz de 4 a 8 ohm entre OUT+ y OUT-, NUNCA a GND. Modulo microSD por SPI (3V3): CS, MOSI, SCK, MISO a los pines SD_*.
 *
 * COMO USARLO
 * Monitor serie a 115200 con "Nueva linea" activado. Escribe ? y Enter para ver los comandos.
 *
 * NOTAS
 * En el S3 SuperMini activa Herramientas > USB CDC On Boot > Enabled, y OPI PSRAM si tu modulo la tiene.
 * Manten el microfono lejos del altavoz en Monitorear: si hay realimentacion el altavoz se silencia solo.
 */

#include <Arduino.h>
#include <SPI.h>
#include <SD.h>
#include <math.h>
#include <string.h>
#include <strings.h>
#include <ctype.h>
#include "driver/i2s.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/stream_buffer.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "esp_heap_caps.h"

// ============ DECODIFICADOR MP3 (arduino-libhelix: Helix de punto fijo) ============
// Instalacion: Herramientas > Administrar bibliotecas > buscar "arduino-libhelix" (autor Phil Schatzmann) > Instalar.
// Si todavia no la instalas, pon USAR_MP3 en 0 y el sketch compila igual (sin MP3).
#define USAR_MP3 1
#if USAR_MP3
#include "MP3DecoderHelix.h"
using namespace libhelix;
#endif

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


// ============ TIPOS PROPIOS (antes de la primera funcion, por la regla de prototipos del IDE) ============
typedef enum { M_IDLE = 0, M_MONITOR, M_REC_ADPCM, M_REC_WAV, M_PLAY, M_RAMREC, M_RAMPLAY, M_LAT } modo_t;
typedef struct { float b0, b1, b2, a1, a2, z1, z2; } bq_t;
typedef struct { uint16_t fmt, ch, bits, align; uint32_t fs, datos_ini, datos_len; } wavinfo_t;

#define ADPCM_BLOCK_BYTES   256
#define ADPCM_BLOCK_SAMPLES 505
typedef struct { int16_t pred; int8_t index; } adpcm_state_t;
void adpcm_encode_block(const int16_t *pcm, uint8_t *blk, adpcm_state_t *st);
void adpcm_decode_block(const uint8_t *blk, int16_t *pcm);

typedef enum { EQ_LOWSHELF = 0, EQ_PEAK = 1, EQ_HIGHSHELF = 2 } eq_kind_t;
typedef struct { float coef[3][5]; float w[3][2]; } eq_bank_t;
void eq_calc(eq_kind_t k, float f0, float fs, float Q, float gain_db, float *coef5);
void eq_set(eq_bank_t *b, float fs, const float f0[3], float Q, const float gain_db[3]);
void eq_process(eq_bank_t *b, const float *x, float *y, int n);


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


// ============ PARAMETROS ============
#define BLOQUE        128      // muestras por bloque de procesamiento (8 ms a 16 kHz)
#define DMA_N         4        // numero de buffers DMA de I2S
#define DMA_LEN       64       // muestras por buffer DMA (4 ms a 16 kHz)
#define RX_Q_BYTES    16384    // cola entre rx y (dsp o io): 8192 muestras
#define PLAY_Q_BYTES  16384    // cola entre io y dsp
#define PREFILL_BYTES 2048     // la reproduccion arranca cuando la cola tiene esto
#define RAM_SEG       5        // segundos de la grabacion en RAM
#define FB_BLOQUES    80       // bloques seguidos con pico > 0.8 para declarar realimentacion (0.64 s)
#define MAX_ARCH      32

#if PLACA_S3_SUPERMINI
SPIClass spiSD(FSPI);
#else
SPIClass spiSD(VSPI);
#endif

// ============ ESTADO COMPARTIDO ============
static volatile modo_t modo = M_IDLE;
static volatile bool eq_on = true, hpf_on = true, silencio = false, io_done = false, io_ocupado = false, dirty = true;
static volatile int filtro_sel = 0;                      // 0 ninguno, 1 pasa-altos 100 Hz, 2 pasa-bajos 4 kHz, 3 pasa-banda 300 a 3400 Hz
static volatile float vol = 0.5f;
static volatile float rec_gain = 4.0f;                   // ganancia de grabacion (4 = +12 dB, como P10)
static float eq_gdb[3] = {0, 0, 0};
static volatile uint32_t fs_sal = FS_HZ, fade_i = 0;
static volatile int rec_seg = 10;                        // 0 = hasta escribir x
static bool sd_ok = false, ram_psram = false, ram_hecho = false;
static StreamBufferHandle_t rxq, playq;
static TaskHandle_t h_rx, h_io, h_dsp;
static bq_t rx_hpf, fil;
static eq_bank_t eq;
static char ultimo[28] = "", ruta_play[40] = "", lista[MAX_ARCH][28];
static int lista_n = 0, n_arch = 1;
static int16_t *ram = NULL;
static uint32_t ram_n = 0;

// estadisticas
// estadisticas del decodificador MP3 (se llenan en la tarea io, se leen en la interfaz)
static volatile uint32_t mp3_frames = 0, mp3_us_sum = 0, mp3_us_min = 0xFFFFFFFF, mp3_us_max = 0, mp3_tardias = 0, mp3_bytes = 0;
static volatile uint32_t mp3_kbps_sum = 0, mp3_fs = 0, mp3_ch = 0, mp3_budget_us = 0, mp3_under = 0, mp3_under0 = 0, mp3_wall_us = 0;
static volatile uint32_t mp3_heap0 = 0, mp3_heap1 = 0, mp3_psram0 = 0, mp3_psram1 = 0, mp3_t_last = 0;
static volatile uint32_t st_qmin = 0xFFFFFFFF, mp3_qmin = 0xFFFFFFFF;          // minimo de bytes en la cola de reproduccion (margen contra subdesbordamientos)
static char mp3_nombre[40] = "";
static volatile uint32_t st_rx_ovf = 0, st_under_play = 0, st_under_mon = 0, st_sd_err = 0, st_fb = 0, st_bloques = 0;
static volatile uint32_t dsp_min = 0xFFFFFFFF, dsp_max = 0, dsp_sum = 0;
static volatile uint32_t us_rx = 0, us_io = 0, us_dsp = 0, us_ui = 0, sd_max_us = 0;
static int64_t t_reset = 0;

// latencia
static volatile bool lat_armado = false, lat_hallado = false;
static volatile int64_t lat_t_onset = 0;
static volatile bool lat2_run = false, lat2_req = false;     // lat2: rafaga digital inyectada en el lazo del monitor
static volatile uint32_t lat2_k = 0;
static volatile int64_t lat2_t_inj = 0;

// prueba de resistencia
static bool auto_on = false;
static int auto_paso = -1, auto_min = 0;
static uint32_t auto_ciclos = 0, auto_err = 0, auto_fb0 = 0, auto_ini_ms = 0, paso_ini_ms = 0;
static uint32_t auto_ovf0 = 0, auto_up0 = 0, auto_um0 = 0, auto_sd0 = 0;

static inline int16_t sat16(float v)
{
    if (v > 32767.0f) return 32767;
    if (v < -32768.0f) return -32768;
    return (int16_t)v;
}
static inline uint32_t ahora_us() { return (uint32_t)esp_timer_get_time(); }

// ============ I2S ============
static void mic_init()
{
    i2s_config_t c = {};
    c.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX);
    c.sample_rate = FS_HZ;
    c.bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT;          // el INMP441 entrega 24 bits dentro de una palabra de 32
    c.channel_format = I2S_CHANNEL_FMT_ONLY_LEFT;           // L/R del INMP441 a GND = canal izquierdo
    c.communication_format = I2S_COMM_FORMAT_STAND_I2S;
    c.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
    c.dma_buf_count = DMA_N;
    c.dma_buf_len = DMA_LEN;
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
static void spk_init()
{
    i2s_config_t c = {};
    c.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX);
    c.sample_rate = FS_HZ;
    c.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
    c.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT;          // estereo: la misma muestra a ambos lados
    c.communication_format = I2S_COMM_FORMAT_STAND_I2S;
    c.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
    c.dma_buf_count = DMA_N;
    c.dma_buf_len = DMA_LEN;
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
// Cambia la frecuencia de la salida; el fundido de entrada de 10 ms y el reinicio de los filtros evitan clics
static void cambiar_fs(uint32_t fs)
{
    if (fs == fs_sal) return;
    i2s_zero_dma_buffer(I2S_NUM_1);
    i2s_set_sample_rates(I2S_NUM_1, fs);
    fs_sal = fs;
    fade_i = 0;
    dirty = true;
}

// ============ FILTROS BIQUAD (Bristow-Johnson, forma transpuesta II) ============
// tipo 0 pasa-altos, 1 pasa-bajos, 2 pasa-banda de ganancia pico 0 dB; alpha = sin(w0) / (2 Q)
static void bq_diseno(bq_t *q, int tipo, float f0, float fs, float Q)
{
    const float w0 = 2.0f * (float)M_PI * f0 / fs, cw = cosf(w0), al = sinf(w0) / (2.0f * Q);
    float b0, b1, b2;
    if (tipo == 0) { b0 = (1.0f + cw) / 2.0f; b1 = -(1.0f + cw); b2 = b0; }
    else if (tipo == 1) { b0 = (1.0f - cw) / 2.0f; b1 = 1.0f - cw; b2 = b0; }
    else { b0 = al; b1 = 0.0f; b2 = -al; }
    const float a0 = 1.0f + al;
    q->b0 = b0 / a0; q->b1 = b1 / a0; q->b2 = b2 / a0; q->a1 = -2.0f * cw / a0; q->a2 = (1.0f - al) / a0;
}
static inline float bq_run(bq_t *q, float x)
{
    const float y = q->b0 * x + q->z1;
    q->z1 = q->b1 * x - q->a1 * y + q->z2;
    q->z2 = q->b2 * x - q->a2 * y;
    return y;
}

// El dsp recalcula coeficientes cuando dirty = true (un solo escritor de los filtros: la tarea dsp)
static void recalcular()
{
    static const float f0[3] = {200.0f, 1000.0f, 4000.0f};
    dirty = false;
    const float fs = (float)fs_sal;
    eq_set(&eq, fs, f0, 0.8f, eq_gdb);
    if (filtro_sel == 1) bq_diseno(&fil, 0, 100.0f, fs, 0.707f);
    else if (filtro_sel == 2) bq_diseno(&fil, 1, 4000.0f, fs, 0.707f);
    else if (filtro_sel == 3) bq_diseno(&fil, 2, 1010.0f, fs, 0.33f);
}

// ============ COLAS ============
static bool leer_cola(StreamBufferHandle_t q, int16_t *dst, int n, modo_t m)
{
    const size_t need = (size_t)n * 2;
    size_t got = 0;
    while (got < need) {
        if (modo != m) return false;
        got += xStreamBufferReceive(q, (uint8_t *)dst + got, need - got, pdMS_TO_TICKS(50));
    }
    return true;
}
static bool enviar_cola(StreamBufferHandle_t q, const int16_t *src, int n, modo_t m)
{
    const size_t need = (size_t)n * 2;
    size_t sent = 0;
    while (sent < need) {
        if (modo != m) return false;
        sent += xStreamBufferSend(q, (const uint8_t *)src + sent, need - sent, pdMS_TO_TICKS(50));
    }
    return true;
}

// Detiene lo que haya, vacia colas y arranca un modo nuevo
static void iniciar_modo(modo_t nuevo)
{
    if (modo != M_IDLE) modo = M_IDLE;
    for (int i = 0; i < 100 && io_ocupado; i++) vTaskDelay(pdMS_TO_TICKS(20));
    vTaskDelay(pdMS_TO_TICKS(60));
    xStreamBufferReset(rxq);
    xStreamBufferReset(playq);
    io_done = false; silencio = false; fade_i = 0;
    if (nuevo == M_MONITOR || nuevo == M_REC_ADPCM || nuevo == M_REC_WAV || nuevo == M_RAMREC || nuevo == M_LAT) cambiar_fs(FS_HZ);
    modo = nuevo;
}

// ============ TAREA RX (nucleo 0) ============
static void lat_scan(const int16_t *o, int n, int64_t t_rd)
{
    if (!lat_armado || lat_hallado) return;
    for (int i = 0; i < n; i++) {
        if (o[i] > 650 || o[i] < -650) {                      // 0.02 de plena escala
            lat_t_onset = t_rd - (int64_t)(n - 1 - i) * 1000000LL / FS_HZ;
            lat_hallado = true;
            return;
        }
    }
}
// Igual que lat_scan, pero solo acepta llegadas posteriores a t_min (lat2: antes de t_inj + 9 ms ninguna llegada puede ser la rafaga inyectada)
static void lat_scan_tmin(const int16_t *o, int n, int64_t t_rd, int64_t t_min)
{
    if (!lat_armado || lat_hallado) return;
    for (int i = 0; i < n; i++) {
        const int64_t t_i = t_rd - (int64_t)(n - 1 - i) * 1000000LL / FS_HZ;
        if (t_i >= t_min && (o[i] > 650 || o[i] < -650)) {
            lat_t_onset = t_i;
            lat_hallado = true;
            return;
        }
    }
}
static void tarea_rx(void *p)
{
    (void)p;
    static int32_t raw[BLOQUE];
    static int16_t o[BLOQUE];
    for (;;) {
        size_t br = 0;
        i2s_read(I2S_NUM_0, raw, sizeof(raw), &br, portMAX_DELAY);
        const int64_t t_rd = esp_timer_get_time();
        const uint32_t t0 = ahora_us();
        const int n = (int)(br / 4);
        const modo_t m = modo;
        const float g = (m == M_REC_ADPCM || m == M_REC_WAV || m == M_RAMREC) ? rec_gain : 1.0f;
        for (int i = 0; i < n; i++) {
            float x = (float)(raw[i] >> 8) / 8388608.0f;
            if (hpf_on) x = bq_run(&rx_hpf, x);
            o[i] = sat16(x * g * 32768.0f);
        }
        if (m == M_MONITOR && lat2_req) {                     // lat2: se escanea el microfono real y se reemplaza la entrada del monitor por una rafaga
            if (lat2_k == 0) lat2_t_inj = t_rd - (int64_t)(n - 2) * 1000000LL / FS_HZ;   // instante nominal de captura de la muestra k = 1
            else lat_scan_tmin(o, n, t_rd, lat2_t_inj + 9000);
            for (int i = 0; i < n; i++) {
                const uint32_t k = lat2_k + (uint32_t)i;
                o[i] = (k < 160) ? (int16_t)(0.6f * 32767.0f * sinf(2.0f * (float)M_PI * 1000.0f * (float)k / FS_HZ)) : 0;
            }
            lat2_k += (uint32_t)n;
        }
        if (m == M_MONITOR || m == M_REC_ADPCM || m == M_REC_WAV || m == M_RAMREC) {
            if (xStreamBufferSend(rxq, o, (size_t)n * 2, 0) < (size_t)n * 2) st_rx_ovf++;
        } else if (m == M_LAT) {
            lat_scan(o, n, t_rd);
        }
        us_rx += ahora_us() - t0;
    }
}

// ============ ARCHIVOS WAV ============
static void w16(File &f, uint16_t v) { f.write((uint8_t *)&v, 2); }
static void w32(File &f, uint32_t v) { f.write((uint8_t *)&v, 4); }

static void cab_adpcm(File &f, uint32_t nbloques)
{
    uint32_t datos = nbloques * ADPCM_BLOCK_BYTES, muestras = nbloques * ADPCM_BLOCK_SAMPLES;
    f.write((const uint8_t *)"RIFF", 4); w32(f, 4 + 8 + 20 + 8 + 4 + 8 + datos);
    f.write((const uint8_t *)"WAVE", 4);
    f.write((const uint8_t *)"fmt ", 4); w32(f, 20);
    w16(f, 0x0011); w16(f, 1); w32(f, FS_HZ); w32(f, (uint32_t)((uint64_t)FS_HZ * ADPCM_BLOCK_BYTES / ADPCM_BLOCK_SAMPLES));
    w16(f, ADPCM_BLOCK_BYTES); w16(f, 4); w16(f, 2); w16(f, ADPCM_BLOCK_SAMPLES);
    f.write((const uint8_t *)"fact", 4); w32(f, 4); w32(f, muestras);
    f.write((const uint8_t *)"data", 4); w32(f, datos);
}
static void cab_pcm(File &f, uint32_t bytes)
{
    f.write((const uint8_t *)"RIFF", 4); w32(f, 36 + bytes);
    f.write((const uint8_t *)"WAVE", 4);
    f.write((const uint8_t *)"fmt ", 4); w32(f, 16);
    w16(f, 1); w16(f, 1); w32(f, FS_HZ); w32(f, FS_HZ * 2); w16(f, 2); w16(f, 16);
    f.write((const uint8_t *)"data", 4); w32(f, bytes);
}
// Lee la cabecera RIFF y deja el archivo en el inicio de los datos
static bool leer_wav(File &f, wavinfo_t *w)
{
    uint8_t h[12];
    if (f.read(h, 12) != 12 || memcmp(h, "RIFF", 4) || memcmp(h + 8, "WAVE", 4)) return false;
    bool tf = false, td = false;
    while (!td) {
        uint8_t c[8];
        if (f.read(c, 8) != 8) break;
        const uint32_t len = c[4] | ((uint32_t)c[5] << 8) | ((uint32_t)c[6] << 16) | ((uint32_t)c[7] << 24);
        const uint32_t pos = f.position();
        if (!memcmp(c, "fmt ", 4)) {
            uint8_t b[16];
            if (f.read(b, 16) != 16) return false;
            w->fmt = b[0] | (b[1] << 8); w->ch = b[2] | (b[3] << 8);
            w->fs = b[4] | ((uint32_t)b[5] << 8) | ((uint32_t)b[6] << 16) | ((uint32_t)b[7] << 24);
            w->align = b[12] | (b[13] << 8); w->bits = b[14] | (b[15] << 8);
            tf = true;
        } else if (!memcmp(c, "data", 4)) {
            w->datos_ini = pos; w->datos_len = len; td = true; break;
        }
        f.seek(pos + len + (len & 1));
    }
    return tf && td;
}
static void nombre_nuevo(char pref, char *dst)
{
    do { snprintf(dst, 24, "/%c%03d.wav", pref, n_arch++); } while (SD.exists(dst));
}

// ============ TAREA IO (nucleo 0): grabar, reproducir, RAM, latencia ============
static void fin_modo(modo_t m) { if (modo == m) modo = M_IDLE; }

static void grabar_archivo(modo_t m)
{
    char ruta[24];
    nombre_nuevo(m == M_REC_ADPCM ? 'a' : 'g', ruta);
    File f = SD.open(ruta, FILE_WRITE);
    if (!f) { Serial.printf("No se pudo crear %s\n", ruta); st_sd_err++; fin_modo(m); return; }
    strcpy(ultimo, ruta);
    const uint32_t limite = rec_seg > 0 ? (uint32_t)rec_seg * FS_HZ : 0xFFFFFFFFu;
    uint32_t muestras = 0, nb = 0;
    Serial.printf("Grabando en %s (%s%s). Escribe x para parar.\n", ruta, m == M_REC_ADPCM ? "IMA ADPCM" : "WAV PCM16",
                  rec_seg > 0 ? ", tiempo limitado" : "");
    if (m == M_REC_ADPCM) {
        static int16_t pcm[ADPCM_BLOCK_SAMPLES];
        static uint8_t blk[ADPCM_BLOCK_BYTES];
        adpcm_state_t st = {0, 0};
        cab_adpcm(f, 0);
        while (modo == m && muestras < limite) {
            if (!leer_cola(rxq, pcm, ADPCM_BLOCK_SAMPLES, m)) break;
            uint32_t t0 = ahora_us();
            adpcm_encode_block(pcm, blk, &st);
            f.write(blk, ADPCM_BLOCK_BYTES);
            uint32_t dt = ahora_us() - t0;
            us_io += dt; if (dt > sd_max_us) sd_max_us = dt;
            nb++; muestras += ADPCM_BLOCK_SAMPLES;
        }
        f.seek(0); cab_adpcm(f, nb);
        f.close();
        Serial.printf("Listo: %u bloques, %u bytes de audio.\n", (unsigned)nb, (unsigned)(nb * ADPCM_BLOCK_BYTES));
    } else {
        static int16_t pcm[256];
        cab_pcm(f, 0);
        while (modo == m && muestras < limite) {
            if (!leer_cola(rxq, pcm, 256, m)) break;
            uint32_t t0 = ahora_us();
            f.write((const uint8_t *)pcm, 512);
            uint32_t dt = ahora_us() - t0;
            us_io += dt; if (dt > sd_max_us) sd_max_us = dt;
            muestras += 256;
        }
        f.seek(0); cab_pcm(f, muestras * 2);
        f.close();
        Serial.printf("Listo: %u muestras (%.2f s).\n", (unsigned)muestras, muestras / (float)FS_HZ);
    }
    fin_modo(m);
}

#define MP3_LEER 1024            // bytes que se leen de la SD y se entregan al decodificador cada vez

#if USAR_MP3
static volatile int mp3_primera = 1;

static void mp3_resumen()
{
    if (!mp3_frames) return;
    const uint32_t qm = (modo == M_PLAY) ? st_qmin : mp3_qmin;            // durante la reproduccion se muestra el minimo en vivo
    const float bud = mp3_budget_us / 1000.0f;
    const float prom = (float)mp3_us_sum / (float)mp3_frames / 1000.0f;
    const float dur = bud * mp3_frames / 1000.0f;                        // duracion del audio decodificado (s)
    const float kreal = dur > 0 ? mp3_bytes * 8.0f / dur / 1000.0f : 0;
    Serial.printf("--- MP3 %s ---\n", mp3_nombre);
    Serial.printf("%u tramas, %u Hz, %u canal(es), %.1f s de audio | bitrate leido por Helix (medio) %.0f kbit/s | bitrate real del archivo %.0f kbit/s\n",
                  (unsigned)mp3_frames, (unsigned)mp3_fs, (unsigned)mp3_ch, dur, (float)mp3_kbps_sum / mp3_frames, kreal);
    Serial.printf("decodificacion por trama (presupuesto %.2f ms): min %.2f ms, prom %.2f ms, max %.2f ms (%.1f %% del presupuesto en el peor caso) | tramas que exceden el presupuesto: %u\n",
                  bud, mp3_us_min / 1000.0f, prom, mp3_us_max / 1000.0f, 100.0f * mp3_us_max / (float)mp3_budget_us, (unsigned)mp3_tardias);
    if (mp3_wall_us) Serial.printf("carga del decodificador en el nucleo 0: %.1f %% del tiempo real (promedio %.2f ms por trama de %.2f ms)\n",
                  100.0f * mp3_us_sum / (float)mp3_wall_us, prom, bud);
    Serial.printf("subdesbordamientos de la cola de salida durante el archivo: %u | cola minima observada %u bytes (%.0f ms de audio, cola total %u bytes)\n",
                  (unsigned)mp3_under, (unsigned)(qm == 0xFFFFFFFF ? 0 : qm),
                  qm == 0xFFFFFFFF ? 0.0f : 1000.0f * (qm / 2) / (float)(mp3_fs ? mp3_fs : fs_sal), (unsigned)PLAY_Q_BYTES);
    Serial.printf("memoria del decodificador: heap interno %d bytes, PSRAM %d bytes (se mide en la primera trama)\n",
                  (int)((int32_t)mp3_heap0 - (int32_t)mp3_heap1), (int)((int32_t)mp3_psram0 - (int32_t)mp3_psram1));
    Serial.printf("DMA de salida: %d buffers de %d muestras = %.1f ms a %u Hz\n", DMA_N, DMA_LEN,
                  1000.0f * DMA_N * DMA_LEN / (float)(mp3_fs ? mp3_fs : fs_sal), (unsigned)(mp3_fs ? mp3_fs : fs_sal));
}

// Se llama una vez por trama decodificada. El tiempo de decodificacion de la trama es lo transcurrido desde que se
// entregaron los bytes al decodificador (o desde que termino la trama anterior): no cuenta la lectura de la SD ni la espera de la cola.
static void mp3_cb(MP3FrameInfo &info, short *pcm, size_t len, void *ref)
{
    (void)ref;
    const uint32_t dt = ahora_us() - mp3_t_last;
    static int16_t mono[1152];
    const int ch = info.nChans > 0 ? info.nChans : 1;
    int n = (int)(len / (size_t)ch);
    if (n > 1152) n = 1152;
    if (n <= 0 || info.samprate <= 0) return;
    if (mp3_primera) {
        mp3_primera = 0;
        mp3_heap1 = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
        mp3_psram1 = ESP.getFreePsram();
        mp3_fs = (uint32_t)info.samprate; mp3_ch = (uint32_t)ch;
        if ((uint32_t)info.samprate != fs_sal) {
            Serial.printf("Reconfigurando I2S1: %u Hz a %d Hz (fundido de 10 ms, filtros reiniciados).\n", (unsigned)fs_sal, info.samprate);
            cambiar_fs((uint32_t)info.samprate);
        }
    }
    const uint32_t budget = (uint32_t)(1000000ULL * (uint32_t)n / (uint32_t)info.samprate);
    mp3_budget_us = budget;
    mp3_frames++;
    mp3_us_sum += dt;
    if (dt < mp3_us_min) mp3_us_min = dt;
    if (dt > mp3_us_max) mp3_us_max = dt;
    if (dt > budget) mp3_tardias++;
    mp3_kbps_sum += (uint32_t)(info.bitrate >= 1000 ? info.bitrate / 1000 : info.bitrate);
    us_io += dt;
    if (ch == 2) {                                          // estereo: mezcla a mono ANTES del procesamiento (mitad de costo)
        for (int i = 0; i < n; i++) mono[i] = (int16_t)((pcm[2 * i] >> 1) + (pcm[2 * i + 1] >> 1));
    } else {
        for (int i = 0; i < n; i++) mono[i] = (int16_t)pcm[i];
    }
    enviar_cola(playq, mono, n, M_PLAY);                    // espera si la cola esta llena: el ritmo lo marca el I2S de salida
    mp3_t_last = ahora_us();
}

static void reproducir_mp3(File &f)
{
    // La libreria advierte que los metadatos pueden hacerla fallar: se salta la etiqueta ID3v2 inicial y la ID3v1 final.
    uint32_t ini = 0, fin = (uint32_t)f.size();
    uint8_t h[10];
    if (f.read(h, 10) == 10 && !memcmp(h, "ID3", 3)) {
        ini = 10 + (((uint32_t)(h[6] & 0x7F) << 21) | ((uint32_t)(h[7] & 0x7F) << 14) | ((uint32_t)(h[8] & 0x7F) << 7) | (uint32_t)(h[9] & 0x7F));
        if (h[5] & 0x10) ini += 10;                         // pie de etiqueta presente
    }
    if (fin > 128 + ini) {
        uint8_t t[3];
        f.seek(fin - 128);
        if (f.read(t, 3) == 3 && !memcmp(t, "TAG", 3)) fin -= 128;
    }
    f.seek(ini);
    mp3_frames = 0; mp3_us_sum = 0; mp3_us_min = 0xFFFFFFFF; mp3_us_max = 0; mp3_tardias = 0; mp3_bytes = 0; mp3_kbps_sum = 0;
    mp3_fs = 0; mp3_ch = 0; mp3_budget_us = 1; mp3_wall_us = 0; mp3_under = 0; mp3_under0 = st_under_play;
    mp3_primera = 1; st_qmin = 0xFFFFFFFF;
    strncpy(mp3_nombre, ruta_play, sizeof(mp3_nombre) - 1); mp3_nombre[sizeof(mp3_nombre) - 1] = 0;
    mp3_heap0 = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    mp3_psram0 = ESP.getFreePsram();
    Serial.printf("Reproduciendo MP3 %s: %u bytes de audio (etiquetas omitidas). Escribe x para parar.\n", ruta_play, (unsigned)(fin - ini));
    MP3DecoderHelix *dec = new MP3DecoderHelix(mp3_cb);
    dec->begin();
    static uint8_t buf[MP3_LEER];
    uint32_t resta = fin - ini, proximo_ms = millis() + 30000;
    const int64_t tw0 = esp_timer_get_time();
    while (modo == M_PLAY && resta > 0) {
        const uint32_t want = resta < MP3_LEER ? resta : MP3_LEER;
        const uint32_t t0 = ahora_us();
        const int n = f.read(buf, want);
        const uint32_t dr = ahora_us() - t0;
        if (dr > sd_max_us) sd_max_us = dr;
        if (n <= 0) break;
        resta -= (uint32_t)n; mp3_bytes += (uint32_t)n;
        mp3_t_last = ahora_us();
        dec->write(buf, (size_t)n);
        if ((int32_t)(millis() - proximo_ms) >= 0) { proximo_ms += 30000; Serial.printf("  ... %u tramas, max %.2f ms, subdesbordamientos %u\n", (unsigned)mp3_frames, mp3_us_max / 1000.0f, (unsigned)(st_under_play - mp3_under0)); }
    }
    mp3_wall_us = (uint32_t)(esp_timer_get_time() - tw0);
    dec->end();
    delete dec;
}
#else
static void mp3_resumen() {}
#endif

static void reproducir_archivo()
{
    File f = SD.open(ruta_play, FILE_READ);
    if (!f) { Serial.printf("No se pudo abrir %s\n", ruta_play); st_sd_err++; fin_modo(M_PLAY); return; }
    {
        const size_t L = strlen(ruta_play);
        if (L > 4 && !strcasecmp(ruta_play + L - 4, ".mp3")) {
#if USAR_MP3
            reproducir_mp3(f);
            f.close();
            io_done = true;
            while (modo == M_PLAY) vTaskDelay(pdMS_TO_TICKS(10));   // el dsp vacia la cola y pone M_IDLE
            mp3_under = st_under_play - mp3_under0;
            mp3_qmin = st_qmin;
            mp3_resumen();
#else
            f.close();
            fin_modo(M_PLAY);
#endif
            return;
        }
    }
    wavinfo_t w;
    if (!leer_wav(f, &w)) { Serial.println("Archivo no valido (se espera WAV)."); f.close(); fin_modo(M_PLAY); return; }
    const bool pcm_ok = (w.fmt == 1 && w.bits == 16 && (w.ch == 1 || w.ch == 2));
    const bool adp_ok = (w.fmt == 0x0011 && w.ch == 1 && w.align == ADPCM_BLOCK_BYTES);
    if (!pcm_ok && !adp_ok) {
        Serial.printf("Formato no soportado: fmt 0x%04X, %u canales, %u bits.\n", w.fmt, w.ch, w.bits);
        f.close(); fin_modo(M_PLAY); return;
    }
    if (w.fs != fs_sal) Serial.printf("Reconfigurando I2S1: %u Hz a %u Hz (fundido de 10 ms, filtros reiniciados).\n", (unsigned)fs_sal, (unsigned)w.fs);
    cambiar_fs(w.fs);
    Serial.printf("Reproduciendo %s: %s, %u Hz, %u canal(es).\n", ruta_play, adp_ok ? "IMA ADPCM" : "PCM16", (unsigned)w.fs, w.ch);
    uint32_t resta = w.datos_len;
    static int16_t buf[256], mono[512];
    static uint8_t blk[ADPCM_BLOCK_BYTES];
    while (modo == M_PLAY && resta > 0) {
        if (adp_ok) {
            if (f.read(blk, ADPCM_BLOCK_BYTES) != ADPCM_BLOCK_BYTES) break;
            resta = resta > ADPCM_BLOCK_BYTES ? resta - ADPCM_BLOCK_BYTES : 0;
            uint32_t t0 = ahora_us();
            adpcm_decode_block(blk, mono);
            us_io += ahora_us() - t0;
            if (!enviar_cola(playq, mono, ADPCM_BLOCK_SAMPLES, M_PLAY)) break;
        } else {
            uint32_t want = resta < 512 ? resta : 512;
            uint32_t t0 = ahora_us();
            int n = f.read((uint8_t *)buf, want);
            uint32_t dt = ahora_us() - t0;
            if (dt > sd_max_us) sd_max_us = dt;
            if (n <= 0) break;
            resta -= (uint32_t)n;
            int nm;
            if (w.ch == 2) {                                   // estereo: mezcla a mono ANTES del procesamiento (mitad de costo)
                nm = n / 4;
                for (int i = 0; i < nm; i++) mono[i] = (int16_t)(buf[2 * i] / 2 + buf[2 * i + 1] / 2);
            } else {
                nm = n / 2;
                memcpy(mono, buf, (size_t)nm * 2);
            }
            if (!enviar_cola(playq, mono, nm, M_PLAY)) break;
        }
    }
    f.close();
    io_done = true;
    while (modo == M_PLAY) vTaskDelay(pdMS_TO_TICKS(10));   // el dsp vacia la cola y pone M_IDLE
}

static void ram_grabar()
{
    const uint32_t n = (uint32_t)RAM_SEG * FS_HZ;
    if (!ram) {
        ram = (int16_t *)heap_caps_malloc((size_t)n * 2, MALLOC_CAP_SPIRAM);
        ram_psram = (ram != NULL);
        if (!ram) ram = (int16_t *)malloc((size_t)n * 2);
    }
    if (!ram) { Serial.println("Sin memoria para el bufer de RAM."); fin_modo(M_RAMREC); return; }
    Serial.printf("Bufer de %u muestras: int16 = %u bytes, float = %u bytes, alojado en %s. Grabando %d s...\n",
                  (unsigned)n, (unsigned)(n * 2), (unsigned)(n * 4), ram_psram ? "PSRAM" : "SRAM interna", RAM_SEG);
    static int16_t blk[256];
    ram_n = 0;
    while (modo == M_RAMREC && ram_n + 256 <= n) {
        if (!leer_cola(rxq, blk, 256, M_RAMREC)) break;
        memcpy(ram + ram_n, blk, 512);
        ram_n += 256;
    }
    if (modo != M_RAMREC) { Serial.println("Grabacion en RAM interrumpida."); return; }
    // aplicar el ecualizador a la grabacion y medir los ciclos por muestra (incluye la conversion int16 a float y de vuelta)
    static const float f0[3] = {200.0f, 1000.0f, 4000.0f};
    eq_bank_t e2;
    memset(&e2, 0, sizeof(e2));
    eq_set(&e2, (float)FS_HZ, f0, 0.8f, eq_gdb);
    static float xb[256];
    const uint32_t c0 = ESP.getCycleCount();
    for (uint32_t k = 0; k + 256 <= ram_n; k += 256) {
        for (int i = 0; i < 256; i++) xb[i] = ram[k + i] / 32768.0f;
        eq_process(&e2, xb, xb, 256);
        for (int i = 0; i < 256; i++) ram[k + i] = sat16(xb[i] * 32768.0f);
    }
    const uint32_t cyc = ESP.getCycleCount() - c0;
    ram_hecho = true;
    Serial.printf("Ecualizador aplicado a la grabacion: %.1f ciclos por muestra (EQ de 3 biquads con conversion).\n", cyc / (float)ram_n);
    if (modo == M_RAMREC) { io_done = false; modo = M_RAMPLAY; }
}
static void ram_reproducir()
{
    cambiar_fs(FS_HZ);
    fade_i = 0;
    Serial.println("Reproduciendo la grabacion de RAM (con el ecualizador ya aplicado).");
    for (uint32_t k = 0; k + 256 <= ram_n && modo == M_RAMPLAY; k += 256) {
        if (!enviar_cola(playq, ram + k, 256, M_RAMPLAY)) break;
    }
    io_done = true;
    while (modo == M_RAMPLAY) vTaskDelay(pdMS_TO_TICKS(10));
}

static void latencia()
{
    static int16_t burst[2 * 160];                            // 10 ms de 1 kHz, estereo
    for (int k = 0; k < 160; k++) {
        int16_t s = (int16_t)(0.6f * 32767.0f * sinf(2.0f * (float)M_PI * 1000.0f * k / FS_HZ));
        burst[2 * k] = s; burst[2 * k + 1] = s;
    }
    Serial.println("Latencia altavoz a microfono (pon el microfono a unos 5 cm del altavoz y haz silencio):");
    float suma = 0, mn = 1e9f, mx = 0; int ok = 0;
    for (int rep = 0; rep < 8 && modo == M_LAT; rep++) {
        vTaskDelay(pdMS_TO_TICKS(500));
        lat_hallado = false; lat_armado = true;
        const int64_t t0 = esp_timer_get_time();
        size_t bw = 0;
        i2s_write(I2S_NUM_1, burst, sizeof(burst), &bw, portMAX_DELAY);
        for (int g = 0; g < 50 && !lat_hallado && modo == M_LAT; g++) vTaskDelay(pdMS_TO_TICKS(10));
        lat_armado = false;
        if (lat_hallado) {
            const float ms = (float)(lat_t_onset - t0) / 1000.0f;
            Serial.printf("  %d: %.1f ms\n", rep + 1, ms);
            suma += ms; ok++;
            if (ms < mn) mn = ms;
            if (ms > mx) mx = ms;
        } else {
            Serial.printf("  %d: sin deteccion (sube el volumen o acerca el microfono)\n", rep + 1);
        }
    }
    if (ok) Serial.printf("Ida y vuelta I2S de salida + aire + I2S de entrada: media %.1f ms, min %.1f, max %.1f (%d de 8). Resolucion de unos +-%.0f ms por el DMA.\n",
                          suma / ok, mn, mx, ok, 1000.0f * DMA_LEN / FS_HZ);
    fin_modo(M_LAT);
}

// Latencia del lazo completo: la rafaga entra al monitor como si la hubiera capturado el microfono (mismo punto que la lectura I2S),
// atraviesa cola, filtro, ecualizador, volumen y DMA de salida, sale por el altavoz y vuelve por el aire al microfono real.
// Medido L = (llegada al microfono) - (instante nominal de captura de la muestra inyectada) = espera de bloque + software + DMA de salida + aire.
static void latencia2()
{
    const float w_inj = 1000.0f * (BLOQUE - 2) / FS_HZ;      // espera de la muestra inyectada hasta el fin de su bloque (7.9 ms)
    const float w_med = 1000.0f * (BLOQUE / 2.0f) / FS_HZ;   // espera media de un sonido que llega en un instante cualquiera (4.0 ms)
    const float aire = 1000.0f * 0.05f / 343.0f;             // 5 cm de aire
    Serial.println("Latencia del lazo completo (microfono a altavoz): microfono a unos 5 cm del altavoz y en silencio.");
    const float vol0 = vol;
    vol = 0.8f;
    vTaskDelay(pdMS_TO_TICKS(400));
    float suma = 0, mn = 1e9f, mx = 0; int ok = 0;
    for (int rep = 0; rep < 8 && modo == M_MONITOR; rep++) {
        vTaskDelay(pdMS_TO_TICKS(600));
        lat_hallado = false; lat2_k = 0; lat_armado = true; lat2_req = true;
        for (int g = 0; g < 60 && !lat_hallado && modo == M_MONITOR; g++) vTaskDelay(pdMS_TO_TICKS(10));
        lat_armado = false; lat2_req = false;
        const float L = (float)(lat_t_onset - lat2_t_inj) / 1000.0f;
        if (lat_hallado && L > 0.5f) {
            Serial.printf("  %d: %.1f ms\n", rep + 1, L);
            suma += L; ok++;
            if (L < mn) mn = L;
            if (L > mx) mx = L;
        } else {
            Serial.printf("  %d: sin deteccion valida (sube el volumen o acerca el microfono)\n", rep + 1);
        }
    }
    vol = vol0;
    if (ok) {
        const float L = suma / ok;
        Serial.printf("L medida (espera de bloque de la muestra inyectada %.1f ms + software + DMA de salida + aire %.2f ms): media %.1f ms, min %.1f, max %.1f (%d de 8)\n",
                      w_inj, aire, L, mn, mx, ok);
        Serial.printf("Latencia microfono a altavoz: peor caso (sonido que llega justo despues de iniciar un bloque) %.1f ms | caso medio (espera de bloque %.1f ms) %.1f ms\n",
                      L - aire, w_med, L - aire - w_inj + w_med);
    }
    lat2_run = false;
    fin_modo(M_MONITOR);
}

static void tarea_io(void *p)
{
    (void)p;
    for (;;) {
        const modo_t m = modo;
        if (m == M_REC_ADPCM || m == M_REC_WAV) { io_ocupado = true; grabar_archivo(m); io_ocupado = false; }
        else if (m == M_PLAY) { io_ocupado = true; reproducir_archivo(); io_ocupado = false; }
        else if (m == M_RAMREC) { io_ocupado = true; ram_grabar(); io_ocupado = false; }
        else if (m == M_RAMPLAY) { io_ocupado = true; ram_reproducir(); io_ocupado = false; }
        else if (m == M_LAT) { io_ocupado = true; latencia(); io_ocupado = false; }
        else if (m == M_MONITOR && lat2_run) { io_ocupado = true; latencia2(); io_ocupado = false; }
        else vTaskDelay(pdMS_TO_TICKS(5));
    }
}

// ============ TAREA DSP (nucleo 1) ============
static void tarea_dsp(void *p)
{
    (void)p;
    static int16_t in[BLOQUE], est[2 * BLOQUE];
    static float x[BLOQUE];
    bool prefill = false;
    modo_t m_ant = M_IDLE;
    int fb = 0;
    for (;;) {
        const modo_t m = modo;
        if (m != M_MONITOR && m != M_PLAY && m != M_RAMPLAY) { prefill = false; m_ant = m; vTaskDelay(pdMS_TO_TICKS(5)); continue; }
        if (m != m_ant) { prefill = false; m_ant = m; fb = 0; memset(eq.w, 0, sizeof(eq.w)); fil.z1 = 0; fil.z2 = 0; dirty = true; }
        StreamBufferHandle_t q = (m == M_MONITOR) ? rxq : playq;
        if (m != M_MONITOR && !prefill) {
            if (xStreamBufferBytesAvailable(q) >= PREFILL_BYTES || io_done) prefill = true;
            else { vTaskDelay(pdMS_TO_TICKS(2)); continue; }
        }
        if (dirty) recalcular();
        if (m == M_PLAY && prefill && !io_done) {                // margen de la cola mientras el archivo todavia se lee
            const uint32_t qb = (uint32_t)xStreamBufferBytesAvailable(q);
            if (qb < st_qmin) st_qmin = qb;
        }
        const size_t need = BLOQUE * 2;
        size_t got = 0;
        while (got < need) {
            size_t r = xStreamBufferReceive(q, (uint8_t *)in + got, need - got, pdMS_TO_TICKS(40));
            if (r == 0) break;
            got += r;
        }
        bool ultimo_bloque = false;
        if (got < need) {
            if (m != M_MONITOR && io_done) ultimo_bloque = true;
            else if (modo == m) { if (m == M_MONITOR) st_under_mon++; else st_under_play++; }
            if (got == 0 && ultimo_bloque) { fin_modo(m); continue; }
            memset((uint8_t *)in + got, 0, need - got);
        } else if (m != M_MONITOR && io_done && xStreamBufferIsEmpty(q)) {
            ultimo_bloque = true;
        }
        const uint32_t t0 = ahora_us();
        const uint32_t ftot = fs_sal / 100;                   // fundido de 10 ms
        float pk = 0;
        for (int i = 0; i < BLOQUE; i++) {
            float v = in[i] / 32768.0f;
            if (filtro_sel) v = bq_run(&fil, v);
            x[i] = v;
        }
        if (eq_on && !(m == M_RAMPLAY && ram_hecho)) eq_process(&eq, x, x, BLOQUE);
        const float vl = vol;
        for (int i = 0; i < BLOQUE; i++) {
            float v = x[i] * vl;
            if (fade_i < ftot) { v *= (float)fade_i / (float)ftot; fade_i++; }
            if (ultimo_bloque) v *= 1.0f - (float)i / (float)BLOQUE;   // fundido de salida del ultimo bloque
            if (v > 0.999f) v = 0.999f; else if (v < -0.999f) v = -0.999f;
            if (fabsf(v) > pk) pk = fabsf(v);
            if (silencio) v = 0;
            const int16_t s = (int16_t)(v * 32767.0f);
            est[2 * i] = s; est[2 * i + 1] = s;
        }
        if (m == M_MONITOR) {
            if (pk > 0.8f) fb++; else if (fb > 0) fb--;
            if (fb >= FB_BLOQUES && !silencio) { silencio = true; st_fb++; Serial.println("REALIMENTACION: altavoz silenciado. Aleja el microfono y escribe m."); }
        }
        const uint32_t dt = ahora_us() - t0;
        us_dsp += dt; dsp_sum += dt; st_bloques++;
        if (dt < dsp_min) dsp_min = dt;
        if (dt > dsp_max) dsp_max = dt;
        size_t bw = 0;
        i2s_write(I2S_NUM_1, est, BLOQUE * 4, &bw, portMAX_DELAY);
        if (ultimo_bloque) fin_modo(m);
    }
}

// ============ INTERFAZ ============
static void ayuda()
{
    Serial.println("Comandos (termina con Enter):");
    Serial.println("  m          monitorear (microfono a altavoz)      x   detener lo que este en marcha");
    Serial.println("  ra [s]     grabar IMA ADPCM, s segundos (10 por defecto, 0 = hasta x)");
    Serial.println("  rw [s]     grabar WAV PCM16, igual");
    Serial.println("  l          listar archivos .wav de la microSD     p [n]  reproducir el n de la lista, WAV o MP3 (o el ultimo grabado)");
    Serial.println("  ram        grabar 5 s en RAM, aplicar ecualizador y reproducir");
    Serial.println("  e          ecualizador on/off      f  filtro: ninguno, pasa-altos 100 Hz, pasa-bajos 4 kHz, pasa-banda 300 a 3400 Hz");
    Serial.println("  h          pasa-altos de entrada (100 Hz) on/off");
    Serial.println("  1+ 1- 2+ 2- 3+ 3-   graves (200 Hz), medios (1 kHz), agudos (4 kHz) en pasos de 3 dB, de -12 a +12");
    Serial.println("  v+ v-      volumen (0.1 a 1.0)     gr n   ganancia de grabacion (1 a 8)     0  reinicia ecualizador");
    Serial.println("  lat        latencia altavoz a microfono     lat2   latencia del lazo completo microfono a altavoz     auto n   resistencia de n minutos");
    Serial.println("  s          estado, cargas, memoria y contadores   z  reinicia contadores");
}

static void estado()
{
    const float seg = (esp_timer_get_time() - t_reset) / 1e6f;
    static const char *nm[] = {"reposo", "monitorear", "grabar ADPCM", "grabar WAV", "reproducir", "RAM grabar", "RAM reproducir", "latencia"};
    const float blq_ms = 1000.0f * BLOQUE / (float)fs_sal;
    Serial.printf("--- estado (%.1f s desde el ultimo reinicio de contadores) ---\n", seg);
    Serial.printf("modo: %s | fs salida %u Hz | EQ %s (%+.0f, %+.0f, %+.0f dB) | filtro %d | pasa-altos entrada %s | vol %.1f | ganancia grabacion %.0f\n",
                  nm[(int)modo], (unsigned)fs_sal, eq_on ? "on" : "off", eq_gdb[0], eq_gdb[1], eq_gdb[2], (int)filtro_sel, hpf_on ? "on" : "off", vol, rec_gain);
    Serial.printf("carga (tiempo de calculo / tiempo real): nucleo 0 = rx %.2f %% + io %.2f %% = %.2f %% | nucleo 1 = dsp %.2f %% + ui %.2f %% = %.2f %%\n",
                  100.0f * us_rx / (seg * 1e6f), 100.0f * us_io / (seg * 1e6f), 100.0f * (us_rx + us_io) / (seg * 1e6f),
                  100.0f * us_dsp / (seg * 1e6f), 100.0f * us_ui / (seg * 1e6f), 100.0f * (us_dsp + us_ui) / (seg * 1e6f));
    if (st_bloques) Serial.printf("dsp por bloque de %d muestras (presupuesto %.2f ms): min %u us, prom %u us, max %u us (%.2f %% del presupuesto en el peor caso)\n",
                  BLOQUE, blq_ms, (unsigned)dsp_min, (unsigned)(dsp_sum / st_bloques), (unsigned)dsp_max, 100.0f * dsp_max / (blq_ms * 1000.0f));
    Serial.printf("desbordamientos de la cola de entrada: %u | subdesbordamientos monitor: %u, reproduccion: %u | errores de SD: %u | realimentaciones: %u | maxima escritura SD %.2f ms\n",
                  (unsigned)st_rx_ovf, (unsigned)st_under_mon, (unsigned)st_under_play, (unsigned)st_sd_err, (unsigned)st_fb, sd_max_us / 1000.0f);
    Serial.printf("memoria: heap interno libre %u bytes (minimo historico %u) | PSRAM libre %u bytes | pila libre minima: rx %u, io %u, dsp %u bytes\n",
                  (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), (unsigned)esp_get_minimum_free_heap_size(), (unsigned)ESP.getFreePsram(),
                  (unsigned)uxTaskGetStackHighWaterMark(h_rx), (unsigned)uxTaskGetStackHighWaterMark(h_io), (unsigned)uxTaskGetStackHighWaterMark(h_dsp));
    if (mp3_frames) mp3_resumen();
    Serial.printf("latencia de diseno en monitorear (a %d Hz): DMA de entrada %.1f a %.1f ms + bloque de entrada %.1f ms + calculo %u us + DMA de salida %.1f a %.1f ms\n",
                  FS_HZ, 1000.0f * DMA_LEN / FS_HZ, 1000.0f * DMA_N * DMA_LEN / FS_HZ, 1000.0f * BLOQUE / FS_HZ,
                  st_bloques ? (unsigned)(dsp_sum / st_bloques) : 0u, 1000.0f * DMA_LEN / FS_HZ, 1000.0f * DMA_N * DMA_LEN / FS_HZ);
}
static void reiniciar_contadores()
{
    st_qmin = 0xFFFFFFFF;
    st_rx_ovf = st_under_play = st_under_mon = st_sd_err = st_fb = st_bloques = 0;
    dsp_min = 0xFFFFFFFF; dsp_max = 0; dsp_sum = 0; us_rx = us_io = us_dsp = us_ui = 0; sd_max_us = 0;
    t_reset = esp_timer_get_time();
}
static void listar()
{
    lista_n = 0;
    File root = SD.open("/");
    if (!root) { Serial.println("No se pudo abrir la microSD."); return; }
    File e = root.openNextFile();
    while (e && lista_n < MAX_ARCH) {
        const char *nombre = e.name();
        const char *base = strrchr(nombre, '/');
        base = base ? base + 1 : nombre;
        const size_t L = strlen(base);
        if (!e.isDirectory() && L > 4 && L < 26 && (!strcasecmp(base + L - 4, ".wav") || !strcasecmp(base + L - 4, ".mp3"))) {
            snprintf(lista[lista_n], 28, "/%s", base);
            Serial.printf("  %d: %s (%u bytes)\n", lista_n + 1, lista[lista_n], (unsigned)e.size());
            lista_n++;
        }
        e.close();
        e = root.openNextFile();
    }
    root.close();
    if (!lista_n) Serial.println("  (sin archivos .wav ni .mp3)");
}
static void cambia_eq(int i, float d)
{
    eq_gdb[i] += d;
    if (eq_gdb[i] > 12) eq_gdb[i] = 12;
    if (eq_gdb[i] < -12) eq_gdb[i] = -12;
    dirty = true;
    Serial.printf("graves %+.0f dB | medios %+.0f dB | agudos %+.0f dB\n", eq_gdb[0], eq_gdb[1], eq_gdb[2]);
}
static bool reproducir_ruta(const char *r)
{
    if (!r || !r[0]) { Serial.println("No hay archivo: usa l y p n, o graba primero."); return false; }
#if !USAR_MP3
    const size_t L = strlen(r);
    if (L > 4 && !strcasecmp(r + L - 4, ".mp3")) { Serial.println("MP3 desactivado: instala arduino-libhelix y pon USAR_MP3 en 1."); return false; }
#endif
    strncpy(ruta_play, r, sizeof(ruta_play) - 1); ruta_play[sizeof(ruta_play) - 1] = 0;
    iniciar_modo(M_PLAY);
    return true;
}

// ---- prueba de resistencia ----
static const char *auto_nombre[] = {"monitorear 15 s", "grabar ADPCM 10 s", "reproducir ADPCM", "grabar WAV 5 s", "reproducir WAV", "RAM 5 s"};
static void auto_resumen()
{
    const uint32_t min_t = (millis() - auto_ini_ms) / 60000;
    Serial.printf("=== Fin de la prueba de resistencia: %u ciclos en %u min ===\n", (unsigned)auto_ciclos, (unsigned)min_t);
    Serial.printf("errores de paso: %u | desbordamientos de cola: %u | subdesbordamientos monitor: %u, reproduccion: %u | errores de SD: %u | realimentaciones: %u\n",
                  (unsigned)auto_err, (unsigned)(st_rx_ovf - auto_ovf0), (unsigned)(st_under_mon - auto_um0), (unsigned)(st_under_play - auto_up0),
                  (unsigned)(st_sd_err - auto_sd0), (unsigned)(st_fb - auto_fb0));
    Serial.println("Reinicios: ninguno si no viste un nuevo mensaje de arranque (ESP-ROM) durante la prueba.");
    auto_on = false;
    iniciar_modo(M_IDLE);
    estado();
}
static void auto_empezar_paso(int p)
{
    auto_paso = p; paso_ini_ms = millis();
    Serial.printf("[auto %u] paso %d: %s\n", (unsigned)auto_ciclos + 1, p, auto_nombre[p]);
    switch (p) {
        case 0: iniciar_modo(M_MONITOR); break;
        case 1: rec_seg = 10; iniciar_modo(M_REC_ADPCM); break;
        case 2: if (!reproducir_ruta(ultimo)) auto_err++; break;
        case 3: rec_seg = 5; iniciar_modo(M_REC_WAV); break;
        case 4: if (!reproducir_ruta(ultimo)) auto_err++; break;
        default: ram_hecho = false; iniciar_modo(M_RAMREC); break;
    }
}
static void auto_tick()
{
    if (!auto_on) return;
    const uint32_t t = millis() - paso_ini_ms;
    bool terminado;
    if (auto_paso == 0) terminado = (t >= 15000);
    else terminado = (t > 600 && modo == M_IDLE);
    if (!terminado && t > 45000) { auto_err++; Serial.println("[auto] paso colgado: se fuerza el siguiente."); terminado = true; }
    if (!terminado) return;
    if (auto_paso == 5 && !ram_hecho) auto_err++;
    if (auto_paso < 5) { auto_empezar_paso(auto_paso + 1); return; }
    auto_ciclos++;
    if ((millis() - auto_ini_ms) >= (uint32_t)auto_min * 60000u) { auto_resumen(); return; }
    auto_empezar_paso(0);
}

static void comando(char *s)
{
    while (*s == ' ') s++;
    if (!*s) return;
    for (char *c = s; *c; c++) *c = (char)tolower((unsigned char)*c);
    char *arg = strchr(s, ' ');
    int a = -1;
    if (arg) { *arg++ = 0; a = atoi(arg); }
    if (!strcmp(s, "?")) ayuda();
    else if (!strcmp(s, "x")) { auto_on = false; iniciar_modo(M_IDLE); Serial.println("Detenido."); }
    else if (!strcmp(s, "m")) { Serial.println("Monitorear. x para parar."); iniciar_modo(M_MONITOR); }
    else if (!strcmp(s, "ra") || !strcmp(s, "rw")) {
        if (!sd_ok) { Serial.println("No hay microSD."); return; }
        rec_seg = (a >= 0) ? a : 10;
        iniciar_modo(s[1] == 'a' ? M_REC_ADPCM : M_REC_WAV);
    }
    else if (!strcmp(s, "l")) { if (!sd_ok) Serial.println("No hay microSD."); else listar(); }
    else if (!strcmp(s, "p")) {
        if (!sd_ok) { Serial.println("No hay microSD."); return; }
        if (a >= 1 && a <= lista_n) reproducir_ruta(lista[a - 1]);
        else if (a >= 1) Serial.println("Numero fuera de la lista: usa l primero.");
        else reproducir_ruta(ultimo);
    }
    else if (!strcmp(s, "ram")) { ram_hecho = false; iniciar_modo(M_RAMREC); }
    else if (!strcmp(s, "lat")) { iniciar_modo(M_LAT); }
    else if (!strcmp(s, "lat2")) { lat2_run = true; lat2_req = false; iniciar_modo(M_MONITOR); }
    else if (!strcmp(s, "e")) { eq_on = !eq_on; Serial.printf("Ecualizador %s\n", eq_on ? "on" : "off"); }
    else if (!strcmp(s, "f")) { filtro_sel = (filtro_sel + 1) % 4; dirty = true; Serial.printf("Filtro %d (0 ninguno, 1 pasa-altos 100 Hz, 2 pasa-bajos 4 kHz, 3 pasa-banda 300 a 3400 Hz)\n", (int)filtro_sel); }
    else if (!strcmp(s, "h")) { hpf_on = !hpf_on; Serial.printf("Pasa-altos de entrada %s\n", hpf_on ? "on" : "off"); }
    else if (!strcmp(s, "1+")) cambia_eq(0, 3);
    else if (!strcmp(s, "1-")) cambia_eq(0, -3);
    else if (!strcmp(s, "2+")) cambia_eq(1, 3);
    else if (!strcmp(s, "2-")) cambia_eq(1, -3);
    else if (!strcmp(s, "3+")) cambia_eq(2, 3);
    else if (!strcmp(s, "3-")) cambia_eq(2, -3);
    else if (!strcmp(s, "0")) { eq_gdb[0] = eq_gdb[1] = eq_gdb[2] = 0; dirty = true; silencio = false; Serial.println("Ecualizador a 0 dB."); }
    else if (!strcmp(s, "v+")) { if (vol < 0.95f) vol += 0.1f; Serial.printf("Volumen %.1f\n", vol); }
    else if (!strcmp(s, "v-")) { if (vol > 0.15f) vol -= 0.1f; Serial.printf("Volumen %.1f\n", vol); }
    else if (!strcmp(s, "gr")) { if (a >= 1 && a <= 8) rec_gain = (float)a; Serial.printf("Ganancia de grabacion x%.0f\n", rec_gain); }
    else if (!strcmp(s, "s")) estado();
    else if (!strcmp(s, "z")) { reiniciar_contadores(); Serial.println("Contadores en cero."); }
    else if (!strcmp(s, "auto")) {
        if (!sd_ok) { Serial.println("No hay microSD."); return; }
        auto_min = (a > 0) ? a : 30;
        reiniciar_contadores();
        auto_ciclos = 0; auto_err = 0; auto_ini_ms = millis();
        auto_ovf0 = 0; auto_um0 = 0; auto_up0 = 0; auto_sd0 = 0; auto_fb0 = 0;
        ultimo[0] = 0; ram_hecho = false;
        auto_on = true;
        Serial.printf("Prueba de resistencia de %d min. Manten el microfono lejos del altavoz. x para abortar.\n", auto_min);
        auto_empezar_paso(0);
    }
    else Serial.println("Comando desconocido. ? para ayuda.");
}

// ============ ARRANQUE ============
void setup()
{
    Serial.begin(115200);
    delay(1500);
    Serial.println("=== MT417 Sistema integrado (P11 y P12, etapa 2: con MP3) ===");
    Serial.printf("Motivo del arranque: %d (1 = encendido, 3 = reinicio por software, 4 = panico, 5 a 8 = watchdog)\n", (int)esp_reset_reason());
    spiSD.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
    for (int i = 0; i < 4 && !sd_ok; i++) {
        sd_ok = SD.begin(SD_CS, spiSD, 20000000);
        if (!sd_ok) { Serial.printf("SD: intento %d fallido\n", i + 1); SD.end(); delay(300); }
    }
    if (sd_ok) Serial.printf("SD OK. Tipo %d, %u MB\n", (int)SD.cardType(), (unsigned)(SD.cardSize() / (1024ULL * 1024ULL)));
    else Serial.println("FALLO DE SD: sin grabar ni reproducir desde archivo. Revisa cableado y formato FAT32.");
    rxq = xStreamBufferCreate(RX_Q_BYTES, 1);
    playq = xStreamBufferCreate(PLAY_Q_BYTES, 1);
    mic_init(); spk_init();
    bq_diseno(&rx_hpf, 0, 100.0f, (float)FS_HZ, 0.707f);
    memset(&eq, 0, sizeof(eq));
    reiniciar_contadores();
    xTaskCreatePinnedToCore(tarea_rx, "rx", 4096, NULL, 5, &h_rx, 0);
    xTaskCreatePinnedToCore(tarea_io, "io", 12288, NULL, 3, &h_io, 0);
    xTaskCreatePinnedToCore(tarea_dsp, "dsp", 4096, NULL, 5, &h_dsp, 1);
    ayuda();
}

void loop()
{
    static char buf[48];
    static int n = 0;
    static uint32_t t_ult = 0;
    const uint32_t t0 = ahora_us();
    while (Serial.available()) {
        const int c = Serial.read();
        if (c < 0) break;
        t_ult = millis();
        if (c == '\n' || c == '\r') { buf[n] = 0; if (n) comando(buf); n = 0; }
        else if (n < (int)sizeof(buf) - 1) buf[n++] = (char)c;
    }
    if (n && millis() - t_ult > 300) { buf[n] = 0; comando(buf); n = 0; }   // sin "Nueva linea" activado
    auto_tick();
    us_ui += ahora_us() - t0;
    vTaskDelay(pdMS_TO_TICKS(20));
}
