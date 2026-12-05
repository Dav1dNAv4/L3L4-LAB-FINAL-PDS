/*
 * P2 Volcado de muestras del microfono por serie (para analizar en MATLAB)
 * Curso MT417 A, Laboratorios 3 y 4. Autor del archivo: David Nava (20211012C).
 *
 * QUE HACE
 * Al recibir la letra g por el monitor serie captura 16384 muestras (1.02 s a 16 kHz) y las envia, una por linea, como entero
 * de 24 bits con signo. Entre las lineas #INICIO y #FIN. El script leer_serial_inmp441.m las lee, calcula nivel, ruido y espectro.
 *
 * CABLEADO
 * INMP441: VDD a 3V3, GND a GND, L/R a GND (canal izquierdo), SCK, WS y SD a los pines MIC_* de la tabla de pines.
 * Pines por placa: ver el bloque CONFIGURACION DE PLACA Y PINES al inicio del codigo.
 *
 * QUE DEBERIAS VER (criterio de aprobado)
 * En el monitor serie escribe g y Enter. Debe salir #INICIO fs=16000 n=16384 y luego 16384 numeros y #FIN.
 * ATENCION: cierra el monitor serie antes de ejecutar el script de MATLAB (solo un programa puede abrir el puerto).
 *
 * NOTAS
 * Velocidad 921600. En el ESP32-S3 por USB nativo la velocidad se ignora y es mas rapida aun.
 * Alternativa sin MATLAB: copia las lineas del monitor serie y guardalas en un .txt, luego usa readmatrix.
 */

#include <Arduino.h>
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

#define NMUESTRAS 16384
static int32_t datos[NMUESTRAS];
static int32_t blk[256];

static void capturar_y_enviar()
{
    for (int i = 0; i < 16; i++) mic_leer(blk, 256);          // descarta transitorio
    int k = 0;
    while (k < NMUESTRAS) {
        int n = mic_leer(blk, 256);
        for (int i = 0; i < n && k < NMUESTRAS; i++) datos[k++] = blk[i] >> 8;   // 24 bits con signo
    }
    Serial.printf("#INICIO fs=%d n=%d bits=24\n", FS_HZ, NMUESTRAS);
    for (int i = 0; i < NMUESTRAS; i++) Serial.println(datos[i]);
    Serial.println("#FIN");
}

void setup()
{
    Serial.begin(921600);
    delay(1500);
    mic_init();
    Serial.println("P2 listo. Escribe g y Enter para capturar 1 s.");
}

void loop()
{
    if (Serial.available()) {
        char c = Serial.read();
        if (c == 'g' || c == 'G') capturar_y_enviar();
    }
}
