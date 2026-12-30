#include "jlink.h"

#include <string.h>

#include "wire.h"

namespace {

constexpr size_t IO_MAX = 4096;  // byte per direzione in un comando
constexpr char NAME[] = "esp32s3-probe";
constexpr char VERSION[] = "ESP32-S3 open probe 0.1.0";
constexpr uint32_t HW_VERSION = 90000;  // major >= 5: comando JTAG versione 3
constexpr uint32_t SWO_CLOCK = 80000000;

// HW_VERSION, GET_SPEEDS, FREE_MEMORY, SELECT_TIF, SWO, EXT_CAPS
constexpr uint32_t CAPS =
    1u << 1 | 1u << 9 | 1u << 11 | 1u << 17 | 1u << 23 | 1u << 31;

enum : uint8_t { TIF_JTAG = 0, TIF_SWD = 1 };
uint8_t tif = TIF_JTAG;

uint8_t buf_a[IO_MAX], buf_b[IO_MAX], buf_c[IO_MAX];

void put16(uint8_t *p, uint16_t v) {
  p[0] = v;
  p[1] = v >> 8;
}
void put32(uint8_t *p, uint32_t v) {
  for (int i = 0; i < 4; i++) p[i] = v >> (8 * i);
}
uint16_t get16(const uint8_t *p) { return p[0] | p[1] << 8; }
uint32_t get32(const uint8_t *p) {
  return (uint32_t)get16(p) | (uint32_t)get16(p + 2) << 16;
}

bool send(const JlinkStream &s, const void *p, size_t n) {
  return s.write(s.ctx, static_cast<const uint8_t *>(p), n);
}
bool recv(const JlinkStream &s, void *p, size_t n) {
  return s.read(s.ctx, static_cast<uint8_t *>(p), n);
}
bool send32(const JlinkStream &s, uint32_t v) {
  uint8_t b[4];
  put32(b, v);
  return send(s, b, 4);
}

// JTAG: a = TMS, b = TDI. SWD: a = direzione (1 = uscita), b = dati uscenti.
bool shift(const JlinkStream &s, bool with_status) {
  uint8_t h[3];
  if (!recv(s, h, 3)) return false;
  uint32_t bits = get16(h + 1);
  size_t n = (bits + 7) / 8;
  if (n > IO_MAX) return false;
  if (!recv(s, buf_a, n) || !recv(s, buf_b, n)) return false;
  memset(buf_c, 0, n);
  for (uint32_t i = 0; i < bits; i++) {
    int a = (buf_a[i / 8] >> (i % 8)) & 1;
    int b = (buf_b[i / 8] >> (i % 8)) & 1;
    int r = tif == TIF_SWD ? swd_raw_bit(a, b) : jtag_bit(a, b);
    buf_c[i / 8] |= r << (i % 8);
  }
  if (!send(s, buf_c, n)) return false;
  uint8_t ok = 0;
  return !with_status || send(s, &ok, 1);
}

// Parametri SWO: terne [lunghezza, id, valore], chiuse da lunghezza 0.
bool swo_params(const JlinkStream &s, uint32_t values[5]) {
  for (int guard = 0; guard < 8; guard++) {
    uint8_t len, id, v[4];
    if (!recv(s, &len, 1)) return false;
    if (len == 0) return true;
    if (len != 4 || !recv(s, &id, 1) || !recv(s, v, 4)) return false;
    if (id < 5) values[id] = get32(v);
  }
  return false;
}

bool swo(const JlinkStream &s) {
  uint8_t sub;
  uint32_t p[5] = {0, 0, 0, 0, 0};  // [1] modo, [2] baud, [3] lunghezza, [4] buffer
  if (!recv(s, &sub, 1) || !swo_params(s, p)) return false;
  switch (sub) {
    case 0x64:  // start
      return send32(s, p[1] == 0 && plat_swo_start(p[2]) ? 0 : 0x80000000u);
    case 0x65:  // stop
      plat_swo_stop();
      return send32(s, 0);
    case 0x66: {  // read
      size_t max = p[3] > IO_MAX ? IO_MAX : p[3];
      size_t n = plat_swo_read(buf_c, max);
      return send32(s, 0) && send32(s, n) && send(s, buf_c, n);
    }
    case 0x6E: {  // velocità
      uint8_t r[28] = {0};
      put32(r, 28);
      put32(r + 8, SWO_CLOCK);
      put32(r + 12, 16);     // divisore minimo: 5 Mbaud
      put32(r + 16, 65535);  // divisore massimo
      put32(r + 20, 1);
      put32(r + 24, 1);
      return send(s, r, sizeof r);
    }
    default: return false;
  }
}

}  // namespace

void jlink_reset() {
  tif = TIF_JTAG;
  io_set_clock(0);
  io_setup(true);
}

bool jlink_hello(const JlinkStream &s) {
  uint8_t h[4 + sizeof(NAME) - 1];
  h[0] = 0x00;
  put16(h + 1, 0x0100);
  h[3] = sizeof(NAME) - 1;
  memcpy(h + 4, NAME, sizeof(NAME) - 1);
  return send(s, h, sizeof h);
}

bool jlink_command(const JlinkStream &s) {
  uint8_t head[2];
  if (!recv(s, head, 2) || head[0] != 0x07) return false;
  switch (head[1]) {
    case 0x01: {  // versione
      uint8_t n[2];
      put16(n, sizeof VERSION);
      return send(s, n, 2) && send(s, VERSION, sizeof VERSION);
    }
    case 0xE8: return send32(s, CAPS);
    case 0xED: {
      uint8_t caps[32] = {0};
      put32(caps, CAPS);
      return send(s, caps, sizeof caps);
    }
    case 0xF0: return send32(s, HW_VERSION);
    case 0x07: {  // stato hardware
      uint8_t r[8];
      put16(r, plat_target_mv());
      r[2] = 0;
      r[3] = 0;
      r[4] = io_tdo();
      r[5] = io_dio_in();
      r[6] = io_nreset_read();
      r[7] = io_ntrst_read();
      return send(s, r, sizeof r);
    }
    case 0xD4: return send32(s, 2 * IO_MAX);
    case 0xC0: {  // velocità: base 4 MHz, divisore minimo 1
      uint8_t r[6];
      put32(r, 4000000);
      put16(r + 4, 1);
      return send(s, r, sizeof r);
    }
    case 0x05: {
      uint8_t v[2];
      if (!recv(s, v, 2)) return false;
      uint16_t khz = get16(v);
      if (khz && khz != 0xFFFF) io_set_clock(khz * 1000u);
      return true;
    }
    case 0xC7: {  // selezione interfaccia
      uint8_t v;
      if (!recv(s, &v, 1)) return false;
      if (v == 0xFF) return send32(s, 1u << TIF_JTAG | 1u << TIF_SWD);
      if (v == 0xFE) return send32(s, tif);
      uint32_t previous = tif;
      if (v == TIF_JTAG || v == TIF_SWD) {
        tif = v;
        io_setup(v == TIF_JTAG);
      }
      return send32(s, previous);
    }
    case 0xCE: return shift(s, false);  // JTAG v2
    case 0xCF: return shift(s, true);   // JTAG v3 e SWD
    case 0xDC: io_nreset(0); return true;
    case 0xDD: io_nreset(1); return true;
    case 0xDE: io_ntrst(0); return true;
    case 0xDF: io_ntrst(1); return true;
    case 0xEB: return swo(s);
    default: return false;
  }
}

void jlink_advert(uint8_t out[128], const uint8_t ip[4], const uint8_t mac[6], uint32_t serial) {
  memset(out, 0, 128);
  memcpy(out, "Found", 5);
  memcpy(out + 16, ip, 4);
  memcpy(out + 32, mac, 6);
  put32(out + 48, serial);
  put32(out + 52, HW_VERSION);
  memcpy(out + 64, NAME, sizeof NAME);
  memcpy(out + 96, NAME, sizeof NAME);
}
