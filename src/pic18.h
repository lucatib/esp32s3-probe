// ICSP in LVP per PIC18F, secondo le specifiche Microchip DS40001822A (K40)
// e DS40002137D (Q83/84; si assume uguale il protocollo dei Q43). PGC = SWCLK, PGD = SWDIO, MCLR = nRESET.
// I PIC18F più vecchi (comandi a 4 bit) non sono supportati.
#pragma once
#include <stddef.h>
#include <stdint.h>

void pic_hex_begin();
void pic_hex_feed(const char *data, size_t n);
const char *pic_program(bool q);  // q = serie Q43/Q83/Q84; cancella, scrive e verifica; "OK ..." o "ERRORE ..."
uint16_t pic_device_id();   // 0 o 0xFFFF = nessun chip
