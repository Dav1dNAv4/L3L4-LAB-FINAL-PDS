# Hardware

Montaje en protoboard con módulos comerciales, comprados en AliExpress. Placa de las mediciones del sistema integrado: placa 4, ESP32-S3 SuperMini (16 MB de flash y 8 MB de PSRAM, confirmado con P0).

## Conexiones

| Módulo | Señal del módulo | GPIO |
|---|---|---|
| INMP441 | SCK, WS, SD | 4, 5, 6 |
| MAX98357A | BCLK, LRC, DIN | 7, 8, 9 |
| MicroSD (SPI) | CS, MOSI, SCK, MISO | 10, 11, 12, 13 |

El diagrama de conexiones está en `conexiones_placa.pdf`.

* INMP441: VDD a 3V3, L/R a GND (canal izquierdo).
* MAX98357A: VIN a 5 V, GAIN sin conectar (9 dB), altavoz de 8 ohm y 2 W en sus bornes.
* Módulo microSD: alimentado a 3 V (tensiones declaradas, no medidas), SPI a 20 MHz, FAT32.
* No hay condensadores de desacople propios y no se midió el rizado de la alimentación.

## Lista de materiales (soles, precios pagados, sin envío)

| Componente | Precio (S/) |
|---|---|
| ESP32-S3 SuperMini (16 MB de flash, 8 MB de PSRAM) | 17.17 |
| Amplificador MAX98357A en módulo | 5.70 |
| Micrófono INMP441 en módulo | 3.55 |
| Altavoz de 8 ohm y 2 W | 5.00 |
| MicroSD de 32 GB | 37.23 |
| Módulo microSD con interfaz SPI | 4.26 |
| **Total** | **72.91** |

La protoboard y los cables no están valorizados.
