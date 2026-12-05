/*
 * P3 Tono senoidal por el MAX98357A
 * Curso MT417 A, Laboratorios 3 y 4. Autor del archivo: David Nava (20211012C).
 *
 * QUE HACE
 * Genera una senoide de 1 kHz a -20 dBFS (amplitud 0.1) y la envia al amplificador. Sirve para verificar altavoz y cableado I2S.
 * Comandos por serie: + y - cambian la amplitud (tope 0.3 por seguridad del altavoz), a y z suben y bajan la frecuencia 100 Hz.
 *
 * CABLEADO
 * MAX98357A: VIN a 5V (o 3V3), GND a GND, BCLK, LRC y DIN a los pines SPK_*; SD (shutdown) sin conectar o a 3V3; GAIN sin conectar (9 dB).
 * Altavoz de 4 a 8 ohm entre OUT+ y OUT-, NUNCA a GND.
 *
 * QUE DEBERIAS VER (criterio de aprobado)
 * Se oye un tono limpio y estable de 1 kHz a volumen bajo. Si se oye ruido o clics: revisa BCLK y LRC (no los intercambies).
 * Si no se oye nada: revisa que VIN tenga 5V, que SD (shutdown) del modulo no este a GND y que DIN vaya al pin SPK_DIN.
 *
 * NOTAS
 * Empieza con amplitud baja. Un altavoz pequeno se daña con senales fuertes y sostenidas.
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

static float amp = 0.1f, frec = 1000.0f, fase = 0.0f;

void setup()
{
    Serial.begin(115200);
    delay(1500);
    spk_init();
    Serial.println("P3 tono. Comandos: + - (amplitud), a z (frecuencia +-100 Hz)");
}

void loop()
{
    while (Serial.available()) {
        char c = Serial.read();
        if (c == '+' && amp < 0.3f) amp += 0.02f;
        if (c == '-' && amp > 0.02f) amp -= 0.02f;
        if (c == 'a' && frec < 7000) frec += 100;
        if (c == 'z' && frec > 100) frec -= 100;
        if (c == '+' || c == '-' || c == 'a' || c == 'z')
            Serial.printf("amplitud %.2f (%.1f dBFS), frecuencia %.0f Hz\n", amp, 20.0f * log10f(amp), frec);
    }
    static float x[256];
    const float dfase = 2.0f * (float)M_PI * frec / FS_HZ;
    for (int k = 0; k < 256; k++) {
        x[k] = amp * sinf(fase);
        fase += dfase; if (fase > 2.0f * (float)M_PI) fase -= 2.0f * (float)M_PI;
    }
    spk_escribir(x, 256);
}
