// Server GDB dentro la sonda (protocollo remoto su TCP 3333), senza OpenOCD.
// Target in SWD: GD32F103 / STM32F103 e Nuvoton NUC131, riconosciuti da soli.
#pragma once
#include <stddef.h>
#include <stdint.h>

struct GdbOut {
  void *ctx;
  void (*write)(void *ctx, const char *data, size_t n);
};

bool gdb_attach(const GdbOut &out, uint32_t clock_hz);  // false = nessun target
void gdb_feed(const uint8_t *data, size_t n);           // byte arrivati da GDB
void gdb_poll();                                        // segnala l'arresto del target
bool gdb_running();                                     // true dopo "continue"
bool gdb_closed();                                      // detach o kill ricevuto
void gdb_detach();
