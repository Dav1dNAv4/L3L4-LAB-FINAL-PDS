/*
 * P0 Prueba de la placa (chip, memoria, reloj)
 * Curso MT417 A, Laboratorios 3 y 4. Autor del archivo: David Nava (20211012C).
 *
 * QUE HACE
 * Imprime por el monitor serie el modelo de chip, nucleos, frecuencia de CPU, flash, memoria libre y PSRAM.
 *
 * CABLEADO
 * Ninguno. Solo la placa conectada por USB.
 *
 * QUE DEBERIAS VER (criterio de aprobado)
 * Una linea por dato. En ESP32-S3 SuperMini: chip ESP32-S3, 2 nucleos, 240 MHz. Si dice ESP32-C3 estas usando la placa equivocada
 * (el C3 tiene un solo I2S y no alcanza para microfono y altavoz a la vez).
 *
 * NOTAS
 * Monitor serie a 115200. En el S3 SuperMini activa Herramientas > USB CDC On Boot > Enabled para ver el texto.
 */

#include <Arduino.h>

void setup()
{
    Serial.begin(115200);
    delay(1500);
    Serial.println("=== P0 Prueba de la placa ===");
    Serial.printf("Modelo de chip   : %s rev %d\n", ESP.getChipModel(), (int)ESP.getChipRevision());
    Serial.printf("Nucleos          : %d\n", (int)ESP.getChipCores());
    Serial.printf("CPU MHz          : %d\n", (int)ESP.getCpuFreqMHz());
    Serial.printf("Flash bytes      : %u\n", (unsigned)ESP.getFlashChipSize());
    Serial.printf("Heap libre bytes : %u\n", (unsigned)ESP.getFreeHeap());
    Serial.printf("PSRAM bytes      : %u (0 si la placa no tiene)\n", (unsigned)ESP.getPsramSize());
    Serial.println("Si ves estas lineas, la placa y el monitor serie funcionan. Pasa a P1.");
}

void loop()
{
    delay(1000);
}
