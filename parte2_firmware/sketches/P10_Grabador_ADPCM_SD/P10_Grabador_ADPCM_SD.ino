/*
 * P10 Grabador y reproductor: microfono a SD en WAV IMA ADPCM y de vuelta al altavoz
 * Curso MT417 A, Laboratorios 3 y 4. Autor del archivo: David Nava (20211012C).
 *
 * QUE HACE
 * Comando r: graba 10 s del INMP441, los comprime a IMA ADPCM (4 bits) y los guarda en /grabacion.wav (WAV formato 0x0011,
 * bloques de 256 bytes). Comando p: lee el archivo, lo decodifica y lo reproduce por el MAX98357A.
 * El archivo .wav se puede abrir en el PC (VLC o Audacity) para comprobar que el formato es valido.
 *
 * CABLEADO
 * INMP441: VDD a 3V3, GND a GND, L/R a GND (canal izquierdo), SCK, WS y SD a los pines MIC_* de la tabla de pines.
 * Pines por placa: ver el bloque CONFIGURACION DE PLACA Y PINES al inicio del codigo.
 * MAX98357A: VIN a 5V (o 3V3), GND a GND, BCLK, LRC y DIN a los pines SPK_*; SD (shutdown) sin conectar o a 3V3; GAIN sin conectar (9 dB).
 * Altavoz de 4 a 8 ohm entre OUT+ y OUT-, NUNCA a GND.
 * Modulo microSD: ver pines SD_* (misma tabla).
 *
 * QUE DEBERIAS VER (criterio de aprobado)
 * Despues de r aparece el tamano del archivo: unos 80 KB para 10 s (4 bits por muestra a 16 kHz = 8000 bytes por segundo mas cabecera).
 * En el PC el audio se oye igual de inteligible con un poco de grano. Este es el flujo del sistema final del laboratorio.
 *
 * NOTAS
 * Cabecera WAV: fmt de 20 bytes con cbSize 2 y samplesPerBlock 505, mas fact y data. Los tamanos se corrigen al cerrar.
 */

#include <Arduino.h>
#include <math.h>
#include <SPI.h>
#include <SD.h>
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

#if PLACA_S3_SUPERMINI
SPIClass spiSD(FSPI);
#else
SPIClass spiSD(VSPI);
#endif
#define SEGUNDOS 10
#define RUTA "/grabacion.wav"
static int32_t raw[256];
static int16_t pcm[ADPCM_BLOCK_SAMPLES];
static uint8_t blk[ADPCM_BLOCK_BYTES];
static float xf[ADPCM_BLOCK_SAMPLES];

static void w16(File &f, uint16_t v) { f.write((uint8_t *)&v, 2); }
static void w32(File &f, uint32_t v) { f.write((uint8_t *)&v, 4); }

static void cabecera(File &f, uint32_t nbloques)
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

static void grabar()
{
    File f = SD.open(RUTA, FILE_WRITE);
    if (!f) { Serial.println("No se pudo crear el archivo."); return; }
    cabecera(f, 0);
    for (int i = 0; i < 16; i++) mic_leer(raw, 256);
    uint32_t nb = (uint32_t)((uint64_t)SEGUNDOS * FS_HZ / ADPCM_BLOCK_SAMPLES);
    adpcm_state_t st = {0, 0};
    Serial.println("Grabando... habla ahora.");
    for (uint32_t b = 0; b < nb; b++) {
        int k = 0;
        while (k < ADPCM_BLOCK_SAMPLES) {
            int n = mic_leer(raw, 256);
            for (int i = 0; i < n && k < ADPCM_BLOCK_SAMPLES; i++) {
                int32_t v = (raw[i] >> 16) * 4;                    // 16 bits con ganancia de 12 dB, limitado abajo
                if (v > 32767) v = 32767;
                if (v < -32768) v = -32768;
                pcm[k++] = (int16_t)v;
            }
        }
        adpcm_encode_block(pcm, blk, &st);
        f.write(blk, ADPCM_BLOCK_BYTES);
    }
    f.seek(0); cabecera(f, nb);                                   // corrige los tamanos
    f.close();
    Serial.printf("Listo: %u bloques, %u bytes de audio comprimido.\n", (unsigned)nb, (unsigned)(nb * ADPCM_BLOCK_BYTES));
}

static void reproducir()
{
    File f = SD.open(RUTA, FILE_READ);
    if (!f) { Serial.println("No existe la grabacion. Usa r primero."); return; }
    f.seek(12 + 8 + 20 + 8 + 4 + 8);                              // salta RIFF, fmt, fact y la cabecera de data
    Serial.println("Reproduciendo...");
    while (f.read(blk, ADPCM_BLOCK_BYTES) == ADPCM_BLOCK_BYTES) {
        adpcm_decode_block(blk, pcm);
        for (int i = 0; i < ADPCM_BLOCK_SAMPLES; i++) xf[i] = pcm[i] / 32768.0f * 0.5f;     // baja 6 dB por seguridad
        spk_escribir(xf, ADPCM_BLOCK_SAMPLES);
    }
    f.close();
    Serial.println("Fin de la reproduccion.");
}

void setup()
{
    Serial.begin(115200);
    delay(1500);
    spiSD.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
    if (!SD.begin(SD_CS, spiSD, 20000000)) { Serial.println("FALLO DE SD: revisa cableado y formato FAT32."); }
    mic_init(); spk_init();
    Serial.println("P10 listo. r = grabar 10 s, p = reproducir.");
}

void loop()
{
    if (Serial.available()) {
        char c = Serial.read();
        if (c == 'r') grabar();
        if (c == 'p') reproducir();
    }
}
