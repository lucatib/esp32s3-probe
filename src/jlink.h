// Lato sonda del protocollo che libjaylink parla su TCP, scritto da zero
// a partire dalla libreria open source (nessun codice SEGGER).
#pragma once
#include <stddef.h>
#include <stdint.h>

struct JlinkStream {
  void *ctx;
  bool (*read)(void *ctx, uint8_t *buf, size_t n);  // esattamente n byte
  bool (*write)(void *ctx, const uint8_t *buf, size_t n);
};

// Funzioni fornite dalla piattaforma.
bool plat_swo_start(uint32_t baud);
void plat_swo_stop();
size_t plat_swo_read(uint8_t *buf, size_t max);
uint16_t plat_target_mv();

void jlink_reset();
bool jlink_hello(const JlinkStream &s);
bool jlink_command(const JlinkStream &s);  // false = chiudere la connessione
void jlink_advert(uint8_t out[128], const uint8_t ip[4], const uint8_t mac[6], uint32_t serial);
