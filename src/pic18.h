// ICSP in LVP per PIC18F serie K40, secondo la specifica Microchip
// DS40001822A (PIC18(L)F6xK40). PGC = SWCLK, PGD = SWDIO, MCLR = nRESET.
// I PIC18F più vecchi (comandi a 4 bit) non sono supportati.
#pragma once
#include <stddef.h>
#include <stdint.h>

void pic_hex_begin();
void pic_hex_feed(const char *data, size_t n);
const char *pic_program();  // cancella, scrive e verifica; "OK ..." o "ERRORE ..."
uint16_t pic_device_id();   // 0 o 0xFFFF = nessun chip
