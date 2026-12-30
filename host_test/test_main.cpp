// probe_sim.exe          -> prove dei due protocolli contro il target simulato
// probe_sim.exe serve    -> sonda J-Link finta su 127.0.0.1, da usare con
//                           OpenOCD (adapter serial 123456)
// probe_sim.exe serve-dap  -> sonda CMSIS-DAP finta su 127.0.0.1:4441
// probe_sim.exe serve-gdb [nuc] -> server GDB su 127.0.0.1:3333, GD32F103 o NUC131 finto
#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/select.h>
#include <sys/socket.h>
using SOCKET = int;
constexpr SOCKET INVALID_SOCKET = -1;
#endif

#include <stdio.h>
#include <string.h>

#include <deque>
#include <random>
#include <string>
#include <vector>

#include "dap.h"
#include "gdb.h"
#include "jlink.h"
#include "pic18.h"
#include "probe_io.h"
#include "sim.h"

static bool g_swo_on = false;
bool plat_swo_start(uint32_t baud) { return g_swo_on = baud > 0 && baud <= 5000000; }
void plat_swo_stop() { g_swo_on = false; }
size_t plat_swo_read(uint8_t *buf, size_t max) {
  if (!g_swo_on || max < 3) return 0;
  memcpy(buf, "SWO", 3);
  return 3;
}
uint16_t plat_target_mv() { return 3300; }

namespace {

using Bytes = std::vector<uint8_t>;
int failures = 0, checks = 0;

std::string hex(const Bytes &b) {
  std::string s;
  char t[4];
  for (uint8_t v : b) {
    snprintf(t, sizeof t, "%02x ", v);
    s += t;
  }
  return s;
}

void check(const char *name, const Bytes &got, const Bytes &want) {
  checks++;
  if (got == want) return;
  failures++;
  printf("FALLITO %s\n  atteso  %s\n  trovato %s\n", name, hex(want).c_str(), hex(got).c_str());
}

void put32(Bytes &b, uint32_t v) {
  for (int i = 0; i < 4; i++) b.push_back(v >> (8 * i));
}
Bytes cat(Bytes a, const Bytes &b) {
  a.insert(a.end(), b.begin(), b.end());
  return a;
}
Bytes le32(uint32_t v) {
  Bytes b;
  put32(b, v);
  return b;
}

Bytes dap(const Bytes &req) {
  uint8_t resp[DAP_PACKET_SIZE];
  size_t n = dap_process(req.data(), req.size(), resp, sizeof resp);
  return Bytes(resp, resp + n);
}

// Richieste: 0x0 DP rd IDCODE = 0x02, AP TAR wr = 0x05, AP DRW rd = 0x0F,
// AP DRW wr = 0x0D.
void dap_tests() {
  sim_reset();
  dap_reset("123");
  check("packet size", dap({0x00, 0xFF}), {0x00, 2, 0x00, 0x04});
  check("capacita", dap({0x00, 0xF0}), {0x00, 1, 0x03});
  check("seriale", dap({0x00, 0x03}), {0x00, 4, '1', '2', '3', 0});
  check("connect SWD", dap({0x02, 0x01}), {0x02, 0x01});
  check("configure", dap({0x04, 2, 10, 0, 5, 0}), {0x04, 0});
  Bytes reset = {0x12, 64};
  for (int i = 0; i < 7; i++) reset.push_back(0xFF);
  reset.push_back(0x00);
  check("line reset", dap(reset), {0x12, 0});

  check("DPIDR", dap({0x05, 0, 1, 0x02}), cat({0x05, 1, 1}, le32(0x2BA01477)));

  Bytes wr = cat({0x05, 0, 1, 0x05}, le32(0));
  check("scrivi TAR", dap(wr), {0x05, 1, 1});
  Bytes block = {0x06, 0, 4, 0, 0x0D};
  for (uint32_t i = 0; i < 4; i++) put32(block, 0x11110000 + i);
  check("scrivi blocco", dap(block), {0x06, 4, 0, 1});
  check("memoria", le32(sim.mem[3]), le32(0x11110003));

  dap(wr);
  Bytes want = {0x06, 4, 0, 1};
  for (uint32_t i = 0; i < 4; i++) put32(want, 0x11110000 + i);
  check("leggi blocco", dap({0x06, 0, 4, 0, 0x0F}), want);

  dap(wr);
  want = {0x05, 3, 1};
  put32(want, 0x11110000);
  put32(want, 0x11110001);
  put32(want, 0x2BA01477);
  check("letture AP posted + DP", dap({0x05, 0, 3, 0x0F, 0x0F, 0x02}), want);

  // Lettura AP, poi scrittura: il dato in sospeso va raccolto prima.
  dap(wr);
  want = {0x05, 2, 1};
  put32(want, 0x11110000);
  check("AP rd poi wr", dap(cat({0x05, 0, 2, 0x0F, 0x05}, le32(8))), want);

  sim.waits = 3;
  check("WAIT ritentato", dap({0x05, 0, 1, 0x02}), cat({0x05, 1, 1}, le32(0x2BA01477)));
  sim.waits = 1000;
  check("WAIT esaurito", dap({0x05, 0, 1, 0x02}), {0x05, 0, 2});
  sim.waits = 0;

  // FAULT dentro ExecuteCommands: le richieste saltate vanno consumate.
  sim.fault = true;
  Bytes exec = {0x7F, 2};
  exec = cat(exec, cat(cat({0x05, 0, 3, 0x05}, le32(0)), cat({0x0F, 0x0D}, le32(7))));
  exec = cat(exec, {0x00, 0xFE});
  check("FAULT + comando seguente", dap(exec), {0x7F, 2, 0x05, 0, 4, 0x00, 1, 1});
  sim.fault = false;

  // Value match su CTRL/STAT: maschera, poi attesa di CSYSPWRUPACK.
  check("powerup", dap(cat({0x05, 0, 1, 0x04}, le32(0x50000000))), {0x05, 1, 1});
  Bytes match = cat({0x05, 0, 2, 0x20}, le32(0xA0000000));
  match = cat(cat(match, {0x16}), le32(0xA0000000));
  check("value match", dap(match), {0x05, 2, 1});
  Bytes mismatch = cat({0x05, 0, 1, 0x16}, le32(0));
  check("value mismatch", dap(mismatch), {0x05, 0, 0x11});

  Bytes seq = {0x1D, 1, 0x88};
  check("SWD sequence in", dap(seq), {0x1D, 0, 0xFF});

  check("connect JTAG", dap({0x02, 0x02}), {0x02, 0x02});
  check("JTAG sequence", dap({0x14, 1, 0x88, 0xA5}), {0x14, 0, 0x4A});  // ritardo di un bit
  check("comando ignoto", dap({0x99}), {0xFF});
  check("troncato", dap({0x06, 0, 0xFF, 0xFF, 0x0D}), {0xFF});

  std::mt19937 rng(1);
  for (int i = 0; i < 200000; i++) {
    Bytes junk(1 + rng() % 40);
    for (auto &v : junk) v = rng() % (i & 1 ? 256 : 32);
    if (junk[0] == 0x09) continue;  // Delay
    if (junk[0] == 0x10) continue;  // SWJ_Pins attende davvero
    uint8_t resp[64 + 8];
    memset(resp, 0xAA, sizeof resp);
    dap_process(junk.data(), junk.size(), resp, 64);
    if (resp[64] != 0xAA) {
      check("fuzz: scrittura oltre il buffer", {resp[64]}, {0xAA});
      break;
    }
  }
}

std::string hex_record(uint32_t addr, int type, Bytes data) {
  Bytes r = {(uint8_t)data.size(), (uint8_t)(addr >> 8), (uint8_t)addr, (uint8_t)type};
  r = cat(r, data);
  uint8_t sum = 0;
  for (uint8_t v : r) sum += v;
  r.push_back(-sum);
  std::string s = ":";
  char t[3];
  for (uint8_t v : r) {
    snprintf(t, sizeof t, "%02X", v);
    s += t;
  }
  return s + "\r\n";
}

std::string program(const std::string &hex, PicFamily family = PIC_K40) {
  pic_hex_begin();
  for (size_t i = 0; i < hex.size(); i += 7)  // a pezzi, come un upload
    pic_hex_feed(hex.data() + i, std::min<size_t>(7, hex.size() - i));
  return pic_program(family);
}

void pic_tests() {
  sim_reset();
  sim.pic = true;
  check("PIC ID", le32(pic_device_id()), le32(0x6980));
  pic_set_hv(true);
  check("HVP ID", le32(pic_device_id()), le32(0x6980));
  check("HVP tensione", {sim.hv_peak >= 8500 && sim.hv_peak <= 9000, sim.hv_duty == 1023}, {1, 1});
  std::string hv = hex_record(0, 0, {1, 2}) + hex_record(0, 1, {});
  check("HVP programma", {program(hv).compare(0, 2, "OK") == 0}, {1});
  sim.hv_hw = 0;
  check("HVP senza step-up", {program(hv).find("alta tensione") != std::string::npos}, {1});
  sim.hv_hw = 2;
  check("HVP step-up fisso", le32(pic_device_id()), le32(0));
  pic_set_hv(false);
  sim.hv_hw = 1;
  sim.pic_mem.clear();
  sim.pic_mem[0x100] = 0x1234;  // deve sparire con il bulk erase
  std::string hex = hex_record(0, 0, {1, 2, 3, 4, 5}) + hex_record(0, 4, {0, 0x30}) +
                    hex_record(0, 0, {0xEC, 0xFF}) + hex_record(0, 1, {});
  std::string r = program(hex);
  check("PIC programma", {r.compare(0, 2, "OK") == 0}, {1});
  check("PIC flash", le32(sim.pic_mem[2] | sim.pic_mem[4] << 16), le32(0xFF050403));
  check("PIC config", le32(sim.pic_mem[0x300000]), le32(0xFFEC));
  check("PIC cancellato", {(uint8_t)sim.pic_mem.count(0x100)}, {0});
  check("HEX errato", {program(":0100000000FE\n").compare(0, 6, "ERRORE") == 0}, {1});
  sim.pic_family = PIC_Q43;  // configurazione a byte fino a 0x300022
  sim.pic_mem[0x100] = 0x1234;
  std::string q = hex_record(0, 0, {1, 2}) + hex_record(0, 4, {0, 0x30}) +
                  hex_record(0x21, 0, {0xA5}) + hex_record(0, 1, {});
  check("Q programma", {program(q, PIC_Q43).compare(0, 2, "OK") == 0}, {1});
  check("Q flash", le32(sim.pic_mem[0]), le32(0x0201));
  check("Q config", le32(sim.pic_mem[0x300021]), le32(0xA5));
  check("Q cancellato", {(uint8_t)sim.pic_mem.count(0x100)}, {0});
  check("config Q su K40", {program(q).compare(0, 6, "ERRORE") == 0}, {1});
  sim.pic_family = PIC_Q10;  // ID utente fino a 0x2000FF, config a parole
  sim.pic_mem[0x100] = 0x1234;
  std::string q10 = hex_record(0, 0, {1, 2}) + hex_record(0, 4, {0, 0x20}) + hex_record(0xFE, 0, {0x11, 0x22}) +
                    hex_record(0, 4, {0, 0x30}) + hex_record(0, 0, {0xEC, 0xFF}) + hex_record(0, 1, {});
  check("Q10 programma", {program(q10, PIC_Q10).compare(0, 2, "OK") == 0}, {1});
  check("Q10 flash", le32(sim.pic_mem[0]), le32(0x0201));
  check("Q10 ID utente", le32(sim.pic_mem[0x2000FE]), le32(0x2211));
  check("Q10 config", le32(sim.pic_mem[0x300000]), le32(0xFFEC));
  check("Q10 cancellato", {(uint8_t)sim.pic_mem.count(0x100)}, {0});
  sim.pic_mem.clear();  // Q10, HEX con sola EEPROM
  sim.pic_mem[0] = 0x1234;
  sim.pic_mem[0x310001] = 0x55;
  std::string ee = hex_record(0, 4, {0, 0x31}) + hex_record(0, 0, {0xAA, 0xFF}) + hex_record(0, 1, {});
  check("EE scrive", {program(ee, PIC_Q10).compare(0, 2, "OK") == 0}, {1});
  check("EE valori", le32(sim.pic_mem[0x310000] | sim.pic_mem[0x310001] << 16), le32(0x00FF00AA));
  check("EE non cancella la flash", le32(sim.pic_mem[0]), le32(0x1234));
  std::string dump = pic_read_eeprom(PIC_Q10);
  check("EE letta", {dump.compare(0, 16, ":020000040031C9\n") == 0, dump.compare(16, 13, ":10000000AAFF") == 0}, {1, 1});
  sim.pic_mem[0x310000] = 0;
  check("EE rilettura riscrivibile", {program(dump, PIC_Q10).compare(0, 2, "OK") == 0}, {1});
  check("EE ripristinata", le32(sim.pic_mem[0x310000]), le32(0xAA));
  check("EE di un'altra serie", {program(ee, PIC_Q43).compare(0, 6, "ERRORE") == 0}, {1});
  sim.pic_family = PIC_Q43;
  std::string full = hex_record(0, 0, {1, 2}) + hex_record(0, 4, {0, 0x38}) + hex_record(5, 0, {0x5A}) +
                     hex_record(0, 1, {});
  check("Q43 flash + EE", {program(full, PIC_Q43).compare(0, 2, "OK") == 0}, {1});
  check("Q43 EE", le32(sim.pic_mem[0x380005]), le32(0x5A));
  sim.pic_family = PIC_K40;
  sim.pic_id = 0xFFFF;
  sim.pic_mem[0] = 7;
  program(hex);
  check("senza chip non cancella", le32(sim.pic_mem[0]), le32(7));
}

struct Mem {
  std::deque<uint8_t> in;
  Bytes out;
};
bool mem_read(void *c, uint8_t *buf, size_t n) {
  Mem *m = static_cast<Mem *>(c);
  if (m->in.size() < n) return false;
  for (size_t i = 0; i < n; i++) {
    buf[i] = m->in.front();
    m->in.pop_front();
  }
  return true;
}
bool mem_write(void *c, const uint8_t *buf, size_t n) {
  Mem *m = static_cast<Mem *>(c);
  m->out.insert(m->out.end(), buf, buf + n);
  return true;
}

Bytes jl(const Bytes &cmd) {
  Mem m;
  m.in.assign(cmd.begin(), cmd.end());
  JlinkStream s{&m, mem_read, mem_write};
  if (!jlink_command(s)) return {0xDE, 0xAD};
  if (!m.in.empty()) return {0xBA, 0xD0};
  return m.out;
}

struct BitBuffer {
  Bytes dir, out;
  uint32_t bits = 0;
  void add(int d, int o) {
    if (bits % 8 == 0) {
      dir.push_back(0);
      out.push_back(0);
    }
    dir.back() |= d << (bits % 8);
    out.back() |= o << (bits % 8);
    bits++;
  }
  Bytes command() const {
    Bytes c = {0x07, 0xCF, 0x00, (uint8_t)bits, (uint8_t)(bits >> 8)};
    return cat(cat(c, dir), out);
  }
};

void jlink_tests() {
  sim_reset();
  jlink_reset();
  Mem m;
  JlinkStream s{&m, mem_read, mem_write};
  jlink_hello(s);
  check("hello", Bytes(m.out.begin(), m.out.begin() + 4), {0, 0x00, 0x01, 13});
  check("caps", jl({0x07, 0xE8}), {0x02, 0x0A, 0x82, 0x80});
  check("ext caps (lunghezza)", {(uint8_t)jl({0x07, 0xED}).size()}, {32});
  check("hw version", jl({0x07, 0xF0}), le32(90000));
  check("stato (lunghezza)", {(uint8_t)jl({0x07, 0x07}).size()}, {8});
  check("JTAG v3", jl({0x07, 0xCF, 0, 8, 0, 0x00, 0xA5}), {0x4A, 0x00});
  check("JTAG v2", jl({0x07, 0xCE, 0, 8, 0, 0x00, 0x00}).size() == 1 ? Bytes{1} : Bytes{0}, {1});
  check("interfacce", jl({0x07, 0xC7, 0xFF}), le32(3));
  check("scegli SWD", jl({0x07, 0xC7, 1}), le32(0));
  check("velocita", jl({0x07, 0x05, 0xE8, 0x03}), {});
  check("reset basso", jl({0x07, 0xDC}), {});
  check("nRESET", {(uint8_t)sim.nreset}, {0});
  jl({0x07, 0xDD});

  // Lettura DPIDR come la compone OpenOCD: richiesta, turnaround e ACK,
  // 32 bit + parità, turnaround.
  BitBuffer b;
  const int request[8] = {1, 0, 1, 0, 0, 1, 0, 1};  // 0xA5
  for (int bit : request) b.add(1, bit);
  for (int i = 0; i < 1 + 3 + 32 + 1 + 1; i++) b.add(0, 0);
  for (int i = 0; i < 2; i++) b.add(1, 0);
  Bytes r = jl(b.command());
  uint64_t all = 0;
  for (size_t i = 0; i + 1 < r.size() && i < 8; i++) all |= (uint64_t)r[i] << (8 * i);
  // Stessi offset usati da OpenOCD: ACK subito dopo gli 8 bit di richiesta.
  check("ACK", {(uint8_t)((all >> 8) & 7)}, {1});
  check("DPIDR via swd_io", le32((uint32_t)(all >> 11)), le32(0x2BA01477));

  check("SWO velocita (lunghezza)",
        {(uint8_t)jl(cat({0x07, 0xEB, 0x6E, 4, 1}, {0, 0, 0, 0, 0})).size()}, {28});
  Bytes start = {0x07, 0xEB, 0x64, 4, 1};
  put32(start, 0);
  start = cat(start, {4, 2});
  put32(start, 2000000);
  start = cat(start, {4, 4});
  put32(start, 4096);
  start.push_back(0);
  check("SWO start", jl(start), le32(0));
  Bytes read = {0x07, 0xEB, 0x66, 4, 3};
  put32(read, 1024);
  read.push_back(0);
  check("SWO read", jl(read), cat(cat(le32(0), le32(3)), {'S', 'W', 'O'}));
  check("SWO stop", jl({0x07, 0xEB, 0x65, 0}), le32(0));
  check("troppo lungo", jl({0x07, 0xCF, 0, 0xFF, 0xFF}), {0xDE, 0xAD});

  uint8_t adv[128];
  const uint8_t ip[4] = {192, 168, 4, 1}, mac[6] = {1, 2, 3, 4, 5, 6};
  jlink_advert(adv, ip, mac, 123456);
  check("advert seriale", Bytes(adv + 48, adv + 52), le32(123456));
  check("advert ip", Bytes(adv + 16, adv + 20), {192, 168, 4, 1});
}

SOCKET g_client = INVALID_SOCKET;
bool net_read(void *, uint8_t *buf, size_t n) {
  while (n) {
    int r = recv(g_client, (char *)buf, (int)n, 0);
    if (r <= 0) return false;
    buf += r;
    n -= r;
  }
  return true;
}
bool net_write(void *, const uint8_t *buf, size_t n) {
  return n == 0 || send(g_client, (const char *)buf, (int)n, 0) == (int)n;
}

// Come serve_dap() in src/main.cpp: "DAP\0", lunghezza (LE), tipo, riservato.
int serve_cmsis_dap() {
#ifdef _WIN32
  WSADATA wsa;
  WSAStartup(MAKEWORD(2, 2), &wsa);
#endif
  sockaddr_in local{};
  local.sin_family = AF_INET;
  local.sin_port = htons(4441);
  local.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  SOCKET listener = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
  if (bind(listener, (sockaddr *)&local, sizeof local) || listen(listener, 1)) {
    puts("porta 4441 occupata");
    return 1;
  }
  sim_reset();
  puts("in ascolto");
  fflush(stdout);
  g_client = accept(listener, nullptr, nullptr);
  dap_reset("123456");
  static uint8_t request[4096], response[8 + DAP_PACKET_SIZE];
  unsigned commands = 0;
  uint8_t h[8];
  while (net_read(nullptr, h, sizeof h)) {
    size_t len = h[4] | h[5] << 8;
    if (memcmp(h, "DAP", 4) || h[6] != 0x01 || len > sizeof request || !net_read(nullptr, request, len)) break;
    size_t n = dap_process(request, len, response + 8, DAP_PACKET_SIZE);
    commands++;
    if (!n) continue;
    memcpy(response, "DAP", 4);
    response[4] = n & 0xFF;
    response[5] = n >> 8;
    response[6] = 0x02;
    response[7] = 0;
    if (!net_write(nullptr, response, n + 8)) break;
  }
  printf("chiuso dopo %u comandi, errori di protocollo SWD: %d\n", commands, sim.protocol_errors);
  return 0;
}

std::string gdb_text;
void gdb_collect(void *, const char *d, size_t n) { gdb_text.append(d, n); }

// Manda un pacchetto e restituisce il contenuto della risposta.
std::string gdb(const std::string &body) {
  uint8_t sum = 0;
  for (char c : body) sum += c;
  char tail[4];
  snprintf(tail, sizeof tail, "#%02x", sum);
  std::string p = "$" + body + tail;
  gdb_text.clear();
  gdb_feed((const uint8_t *)p.data(), p.size());
  size_t a = gdb_text.find('$'), b = gdb_text.rfind('#');
  return a == std::string::npos ? "" : gdb_text.substr(a + 1, b - a - 1);
}

void gdb_tests() {
  auto is = [](const char *name, const std::string &got, const std::string &want) {
    check(name, Bytes(got.begin(), got.end()), Bytes(want.begin(), want.end()));
  };
  sim_reset();
  sim.cortex = true;
  GdbOut out{nullptr, gdb_collect};
  check("GDB attach", {gdb_attach(out, 1000000), sim.halted}, {1, 1});
  check("GDB memory map", {gdb("qXfer:memory-map:read::0,800").find("length=\"0x10000\"") != std::string::npos}, {1});
  is("GDB scrive RAM", gdb("M20000001,6:010203040506"), "OK");
  is("GDB legge RAM", gdb("m20000000,8"), "0001020304050600");
  is("GDB scrive registro", gdb("P0=78563412"), "OK");
  is("GDB legge registro", gdb("p0"), "78563412");
  check("GDB tutti i registri", le32(gdb("g").size()), le32(17 * 8));
  sim.bytes[0x08000000] = 0;  // deve sparire con la cancellazione
  is("GDB cancella", gdb("vFlashErase:08000000,00000800"), "OK");
  is("GDB flash 1", gdb(std::string("vFlashWrite:8000000:") + "\x11\x22\x33"), "OK");
  is("GDB flash 2", gdb(std::string("vFlashWrite:8000003:") + "\x44}\x03" + "\x55"), "OK");
  is("GDB flash fine", gdb("vFlashDone"), "OK");
  is("GDB flash letta", gdb("m8000000,8"), "11223344" "2355ffff");
  check("GDB flash senza errori", le32(sim.flash_errors), le32(0));
  is("GDB fuori dalla flash", gdb("vFlashErase:08010000,400"), "E01");
  is("GDB breakpoint", gdb("Z1,8000002,2"), "OK");
  is("GDB continue", gdb("c"), "");
  gdb_text.clear();
  gdb_poll();
  is("GDB arresto", gdb_text, "$S05#b8");
  is("GDB pc sul breakpoint", gdb("pf"), "02000008");
  is("GDB step", gdb("s"), "S05");
  is("GDB toglie breakpoint", gdb("z1,8000002,2"), "OK");
  gdb("c");
  gdb_text.clear();
  gdb_poll();
  check("GDB in esecuzione", {gdb_running(), gdb_text.empty()}, {1, 1});
  const uint8_t brk = 3;
  gdb_feed(&brk, 1);
  is("GDB ctrl-c", gdb_text, "$S02#b5");
  is("GDB detach", gdb("D"), "OK");
  check("GDB riparte", {gdb_closed(), sim.halted}, {1, 0});

  sim_reset();
  sim.cortex = true;
  sim.pdid = 0x10013100;  // NUC131LD2AE, 64 KB
  check("NUC attach", {gdb_attach(out, 1000000)}, {1});
  std::string map = gdb("qXfer:memory-map:read::0,800");
  check("NUC memory map", {map.find("start=\"0x0\" length=\"0x10000\"") != std::string::npos,
                           map.find(">0x200<") != std::string::npos}, {1, 1});
  sim.bytes[0x200] = 0;
  is("NUC cancella", gdb("vFlashErase:00000000,00000400"), "OK");
  is("NUC flash 1", gdb(std::string("vFlashWrite:0:") + "\x11\x22\x33"), "OK");
  is("NUC flash 2", gdb(std::string("vFlashWrite:3:") + "\x44\x55"), "OK");
  is("NUC flash fine", gdb("vFlashDone"), "OK");
  is("NUC flash letta", gdb("m0,8"), "1122334455ffffff");
  is("NUC pagina cancellata", gdb("m200,1"), "ff");
  check("NUC senza errori", le32(sim.flash_errors), le32(0));
  for (int i = 0; i < 4; i++) sim.bytes[0x100000 + i] = 0xA0 + i, sim.bytes[0x300000 + i] = 0xB0 + i;
  is("NUC legge LDROM", gdb("m100001,3"), "a1a2a3");
  is("NUC legge CONFIG", gdb("m300000,4"), "b0b1b2b3");
  gdb("D");

  sim_reset();
  sim.cortex = true;
  sim.pdid = 0x12345678;  // M0 non riconosciuto: debug sì, flash no
  check("M0 ignoto attach", {gdb_attach(out, 1000000)}, {1});
  is("M0 ignoto flash", gdb("vFlashErase:00000000,00000200"), "E01");
  gdb("D");
}

// Come il server in src/main.cpp, su 127.0.0.1:3333, per provare con gdb.
int serve_gdb(bool nuc) {
#ifdef _WIN32
  WSADATA wsa;
  WSAStartup(MAKEWORD(2, 2), &wsa);
#endif
  sockaddr_in local{};
  local.sin_family = AF_INET;
  local.sin_port = htons(3333);
  local.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  SOCKET listener = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
#ifndef _WIN32
  int reuse = 1;  // si può rilanciare subito dopo una prova
  setsockopt(listener, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof reuse);
#endif
  if (bind(listener, (sockaddr *)&local, sizeof local) || listen(listener, 1)) {
    puts("porta 3333 occupata");
    return 1;
  }
  sim_reset();
  sim.cortex = true;
  if (nuc) sim.pdid = 0x10013100;
  puts("in ascolto");
  fflush(stdout);
  g_client = accept(listener, nullptr, nullptr);
  GdbOut out{nullptr, [](void *, const char *d, size_t n) { net_write(nullptr, (const uint8_t *)d, n); }};
  if (!gdb_attach(out, 1000000)) return 1;
  uint8_t buf[1024];
  while (!gdb_closed()) {
    fd_set set;
    FD_ZERO(&set);
    FD_SET(g_client, &set);
    timeval wait{0, 10000};
    if (select((int)g_client + 1, &set, nullptr, nullptr, &wait) > 0) {
      int r = recv(g_client, (char *)buf, sizeof buf, 0);
      if (r <= 0) break;
      gdb_feed(buf, r);
    }
    gdb_poll();
  }
  printf("chiuso, errori flash: %d\n", sim.flash_errors);
  return 0;
}

// Solo loopback: la risposta di discovery viene spedita di continuo, così
// non serve ascoltare in rete.
int serve() {
#ifdef _WIN32
  WSADATA wsa;
  WSAStartup(MAKEWORD(2, 2), &wsa);
#endif
  sockaddr_in local{};
  local.sin_family = AF_INET;
  local.sin_port = htons(19020);
  local.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  SOCKET listener = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
  if (bind(listener, (sockaddr *)&local, sizeof local) || listen(listener, 1)) {
    puts("porta 19020 occupata");
    return 1;
  }
  SOCKET udp = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  uint8_t adv[128];
  const uint8_t ip[4] = {127, 0, 0, 1}, mac[6] = {2, 0, 0, 0, 0, 1};
  jlink_advert(adv, ip, mac, 123456);
  sim_reset();
  puts("in ascolto");
  fflush(stdout);
  for (;;) {
    fd_set set;
    FD_ZERO(&set);
    FD_SET(listener, &set);
    // Pausa più lunga della finestra di libjaylink (20 ms), altrimenti la
    // sua ricerca non termina mai.
    timeval wait{0, 25000};
    if (select((int)listener + 1, &set, nullptr, nullptr, &wait) > 0) break;
    sendto(udp, (const char *)adv, sizeof adv, 0, (sockaddr *)&local, sizeof local);
  }
  g_client = accept(listener, nullptr, nullptr);
  puts("client collegato");
  JlinkStream s{nullptr, net_read, net_write};
  jlink_reset();
  jlink_hello(s);
  unsigned commands = 0;
  while (jlink_command(s)) commands++;
  printf("chiuso dopo %u comandi, errori di protocollo SWD: %d\n", commands, sim.protocol_errors);
  return 0;
}

}  // namespace

int main(int argc, char **argv) {
  if (argc > 1 && !strcmp(argv[1], "serve")) return serve();
  if (argc > 1 && !strcmp(argv[1], "serve-dap")) return serve_cmsis_dap();
  if (argc > 1 && !strcmp(argv[1], "serve-gdb")) return serve_gdb(argc > 2 && !strcmp(argv[2], "nuc"));
  dap_tests();
  jlink_tests();
  pic_tests();
  gdb_tests();
  printf("%d controlli, %d falliti\n", checks, failures);
  return failures != 0;
}
