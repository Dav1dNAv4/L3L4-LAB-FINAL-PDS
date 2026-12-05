/*
 * P9 Latencia de escritura en la microSD
 * Curso MT417 A, Laboratorios 3 y 4. Autor del archivo: David Nava (20211012C).
 *
 * QUE HACE
 * Escribe bloques de 512 bytes cada 16 ms (el ritmo de audio de 16 kHz y 16 bits) durante 30 s y mide la latencia de cada escritura.
 * Imprime media, maxima y un histograma. Si la maxima supera el buffer I2S (128 ms) se perderian muestras de audio.
 *
 * CABLEADO
 * Modulo microSD por SPI: VCC a 5V o 3V3 segun el modulo, GND a GND, SCK, MISO, MOSI y CS a los pines SD_* de la tabla.
 * Tarjeta FAT32 insertada.
 *
 * QUE DEBERIAS VER (criterio de aprobado)
 * Mensaje SD OK. Histograma con casi todo por debajo de 5 ms; algunas escrituras de decenas de ms son normales (la tarjeta
 * reorganiza). Veredicto APROBADO si la maxima es menor que 100 ms. Si es mayor, usa un buffer mas grande o otra tarjeta.
 *
 * NOTAS
 * Si dice FALLO DE SD: revisa cableado, formato FAT32 y que el modulo use 3.3V en las lineas de datos.
 */

#include <Arduino.h>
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

#if PLACA_S3_SUPERMINI
SPIClass spiSD(FSPI);
#else
SPIClass spiSD(VSPI);
#endif
#define DURACION_S 30
#define PERIODO_US 16000UL
static uint8_t bloque[512];

void setup()
{
    Serial.begin(115200);
    delay(1500);
    Serial.println("=== P9 Latencia SD ===");
    spiSD.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
    if (!SD.begin(SD_CS, spiSD, 20000000)) { Serial.println("FALLO DE SD: no se pudo montar la tarjeta."); return; }
    Serial.printf("SD OK. Tipo %d, tamano %llu MB\n", (int)SD.cardType(), SD.cardSize() / (1024ULL * 1024ULL));
    for (int i = 0; i < 512; i++) bloque[i] = (uint8_t)(i * 7);

    File f = SD.open("/prueba_latencia.bin", FILE_WRITE);
    if (!f) { Serial.println("FALLO DE SD: no se pudo abrir el archivo."); return; }
    uint32_t total = (DURACION_S * 1000000UL) / PERIODO_US, cuenta[5] = {0, 0, 0, 0, 0};
    uint32_t maxl = 0; double suma = 0;
    uint32_t t_sig = micros();
    for (uint32_t i = 0; i < total; i++) {
        while ((int32_t)(micros() - t_sig) < 0) { }
        t_sig += PERIODO_US;
        uint32_t a = micros();
        f.write(bloque, 512);
        if (i % 62 == 61) f.flush();                       // un flush por segundo aproximadamente
        uint32_t l = micros() - a;
        suma += l; if (l > maxl) maxl = l;
        if (l < 1000) cuenta[0]++; else if (l < 5000) cuenta[1]++; else if (l < 10000) cuenta[2]++; else if (l < 50000) cuenta[3]++; else cuenta[4]++;
    }
    f.close();
    SD.remove("/prueba_latencia.bin");
    Serial.printf("Escrituras: %u | media %.2f ms | maxima %.2f ms\n", (unsigned)total, suma / total / 1000.0, maxl / 1000.0);
    Serial.printf("Histograma: <1 ms: %u | 1 a 5: %u | 5 a 10: %u | 10 a 50: %u | mas de 50 ms: %u\n",
                  (unsigned)cuenta[0], (unsigned)cuenta[1], (unsigned)cuenta[2], (unsigned)cuenta[3], (unsigned)cuenta[4]);
    Serial.println(maxl < 100000 ? "VEREDICTO: APROBADO (maxima menor que 100 ms)" : "VEREDICTO: RIESGO de perder muestras (maxima mayor que 100 ms)");
}

void loop() { delay(1000); }
