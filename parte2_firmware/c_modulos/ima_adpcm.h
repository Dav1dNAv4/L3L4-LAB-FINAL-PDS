#ifndef IMA_ADPCM_H
#define IMA_ADPCM_H
#include <stdint.h>
#include <stddef.h>
/* IMA ADPCM (WAV 0x0011), un canal. nBlockAlign = 256 -> 505 muestras por bloque. */
#define ADPCM_BLOCK_BYTES   256
#define ADPCM_BLOCK_SAMPLES 505   /* 1 de cabecera + (256-4)*2 */
typedef struct { int16_t pred; int8_t index; } adpcm_state_t;
/* Codifica 505 muestras en un bloque de 256 bytes. Actualiza el estado (continuidad entre bloques). */
void adpcm_encode_block(const int16_t *pcm, uint8_t *blk, adpcm_state_t *st);
/* Decodifica un bloque de 256 bytes en 505 muestras. */
void adpcm_decode_block(const uint8_t *blk, int16_t *pcm);
#endif
