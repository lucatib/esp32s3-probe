// ICSP (LVP o HVP) per PIC18F, secondo le specifiche Microchip DS40001822A (K40),
// DS40001874H (Q10) e DS40002137D (Q83/84; si assume uguale per i Q43). PGC = SWCLK, PGD = SWDIO, MCLR = nRESET.
// I PIC18F più vecchi (comandi a 4 bit) non sono supportati.
#pragma once
#include <stddef.h>
#include <stdint.h>

enum PicFamily { PIC_Q43, PIC_Q10, PIC_K40 };  // PIC_Q43 vale anche per Q83/Q84

// Alta tensione su MCLR (HVP) al posto di LVP, per le chiamate successive.
void pic_set_hv(bool on);
constexpr int PIC_HV_TARGET_MV = 8500, PIC_HV_MAX_MV = 9000;

void pic_hex_begin();
void pic_hex_feed(const char *data, size_t n);
const char *pic_program(PicFamily family);  // cancella, scrive e verifica; "OK ..." o "ERRORE ..."
// HEX con solo EEPROM: scrive quella senza cancellare il chip.
const char *pic_read_eeprom(PicFamily family);  // 1024 byte in Intel HEX; nullptr = nessun chip
uint16_t pic_device_id();   // 0 o 0xFFFF = nessun chip
