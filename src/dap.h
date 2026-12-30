// Processore di comandi CMSIS-DAP (SWD completo; JTAG solo a sequenze,
// che è ciò che usa OpenOCD).
#pragma once
#include <stddef.h>
#include <stdint.h>

constexpr uint16_t DAP_PACKET_SIZE = 1024;

void dap_reset(const char *serial);

// Restituisce la lunghezza della risposta (0 = nessuna risposta).
size_t dap_process(const uint8_t *req, size_t len, uint8_t *resp, size_t cap);
