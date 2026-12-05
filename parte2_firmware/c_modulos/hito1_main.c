/* MT417 L3, Hito 1: INMP441 (I2S0 RX) + MAX98357A (I2S1 TX) con ESP-IDF 5.1 o superior.
 * Hace dos cosas: (1) reproduce un tono de 1 kHz a -20 dBFS por el amplificador;
 * (2) lee el microfono, quita la continua con un paso-alto de primer orden y muestra el nivel en dBFS.
 * NO COMPILADO NI PROBADO EN HARDWARE: es un punto de partida, validalo con tu modulo. */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2s_std.h"
#include "driver/gpio.h"
#include "esp_log.h"

#define FS_HZ      44100
#define BLK        256                    /* muestras por bloque */
#define PIN_MIC_SCK  GPIO_NUM_32
#define PIN_MIC_WS   GPIO_NUM_33
#define PIN_MIC_SD   GPIO_NUM_35
#define PIN_SPK_BCLK GPIO_NUM_27
#define PIN_SPK_LRC  GPIO_NUM_26
#define PIN_SPK_DIN  GPIO_NUM_13

static const char *TAG = "hito1";
static i2s_chan_handle_t rx_h, tx_h;

static void i2s_init(void)
{
    /* Dos controladores independientes: I2S0 recibe, I2S1 transmite */
    i2s_chan_config_t c0 = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    i2s_chan_config_t c1 = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_1, I2S_ROLE_MASTER);
    c0.dma_desc_num = 6; c0.dma_frame_num = BLK;
    c1.dma_desc_num = 6; c1.dma_frame_num = BLK;
    ESP_ERROR_CHECK(i2s_new_channel(&c0, NULL, &rx_h));
    ESP_ERROR_CHECK(i2s_new_channel(&c1, &tx_h, NULL));

    i2s_std_config_t rx = {
        .clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(FS_HZ),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO),
        .gpio_cfg = { .mclk = I2S_GPIO_UNUSED, .bclk = PIN_MIC_SCK, .ws = PIN_MIC_WS,
                      .dout = I2S_GPIO_UNUSED, .din = PIN_MIC_SD,
                      .invert_flags = { .mclk_inv = false, .bclk_inv = false, .ws_inv = false } },
    };
    rx.slot_cfg.slot_mask = I2S_STD_SLOT_LEFT;      /* L/R del INMP441 a GND: canal izquierdo */
    i2s_std_config_t tx = {
        .clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(FS_HZ),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO),
        .gpio_cfg = { .mclk = I2S_GPIO_UNUSED, .bclk = PIN_SPK_BCLK, .ws = PIN_SPK_LRC,
                      .dout = PIN_SPK_DIN, .din = I2S_GPIO_UNUSED,
                      .invert_flags = { .mclk_inv = false, .bclk_inv = false, .ws_inv = false } },
    };
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(rx_h, &rx));
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(tx_h, &tx));
    ESP_ERROR_CHECK(i2s_channel_enable(rx_h));
    ESP_ERROR_CHECK(i2s_channel_enable(tx_h));
}

/* Nucleo 1: tono de 1 kHz, -20 dBFS (amplitud 0.1 de la escala) por I2S1 */
static void task_tone(void *arg)
{
    int16_t buf[BLK]; float ph = 0.0f; const float dph = 2.0f * (float)M_PI * 1000.0f / FS_HZ;
    for (;;) {
        for (int i = 0; i < BLK; i++) { buf[i] = (int16_t)(0.1f * 32767.0f * sinf(ph)); ph += dph; if (ph > 2.0f * (float)M_PI) ph -= 2.0f * (float)M_PI; }
        size_t w = 0; i2s_channel_write(tx_h, buf, sizeof(buf), &w, portMAX_DELAY);
    }
}

/* Nucleo 0: lectura del microfono. Palabra de 32 bits con 24 bits utiles justificados a la izquierda. */
static void task_mic(void *arg)
{
    int32_t raw[BLK]; const float fc = 20.0f, R = 1.0f - 2.0f * (float)M_PI * fc / FS_HZ;   /* paso-alto, fc = 20 Hz */
    float xm1 = 0.0f, ym1 = 0.0f; double acc = 0.0; int n = 0;
    for (;;) {
        size_t r = 0; i2s_channel_read(rx_h, raw, sizeof(raw), &r, portMAX_DELAY);
        for (size_t i = 0; i < r / 4; i++) {
            float x = (float)(raw[i] >> 8) / 8388608.0f;            /* 24 bits con signo -> [-1, 1) */
            float y = x - xm1 + R * ym1; xm1 = x; ym1 = y;          /* y[n] = x[n] - x[n-1] + R y[n-1] */
            acc += (double)y * y; n++;
        }
        if (n >= FS_HZ / 2) {                                        /* cada 0.5 s */
            float rms = sqrtf((float)(acc / n));
            printf("nivel = %.1f dBFS (RMS, tras el paso-alto)\n", 20.0f * log10f(rms + 1e-12f));
            acc = 0.0; n = 0;
        }
    }
}

void app_main(void)
{
    i2s_init();
    ESP_LOGI(TAG, "I2S0 RX (INMP441) y I2S1 TX (MAX98357A) activos a %d Hz", FS_HZ);
    xTaskCreatePinnedToCore(task_mic,  "mic",  4096, NULL, 5, NULL, 0);
    xTaskCreatePinnedToCore(task_tone, "tono", 4096, NULL, 5, NULL, 1);
}
