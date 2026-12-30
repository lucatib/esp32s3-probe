#include "gdb.h"

#include <stdio.h>
#include <string.h>

#include "wire.h"

namespace {

// ---------- SWD e accesso alla memoria (MEM-AP 0) ----------

enum : uint8_t {
  DP_ABORT = 0x00, DP_IDR = 0x02, DP_CTRL_W = 0x04, DP_CTRL_R = 0x06, DP_SELECT = 0x08, DP_RDBUFF = 0x0E,
  AP_CSW = 0x01, AP_TAR = 0x05, AP_DRW_W = 0x0D, AP_DRW_R = 0x0F,
};
enum : uint32_t { CSW_BASE = 0x23000000, SIZE8 = 0, SIZE16 = 1, SIZE32 = 2, AUTOINC = 0x10 };

SwdConfig swd;
bool failed;      // un accesso è fallito dall'ultimo clear
uint32_t cur_csw;

bool xfer(uint8_t request, uint32_t *data) {
  if (failed) return false;
  uint8_t ack;
  int retry = 2000;
  do {
    ack = swd_transfer(swd, request, data);
  } while (ack == ACK_WAIT && retry--);
  if (ack != ACK_OK) failed = true;
  return !failed;
}

bool wr(uint8_t request, uint32_t value) { return xfer(request, &value); }

void clear_errors() {
  failed = false;
  uint32_t v = 0x1E;
  swd_transfer(swd, DP_ABORT, &v);
}

void csw(uint32_t v) {
  if (v != cur_csw && wr(AP_CSW, CSW_BASE | v)) cur_csw = v;
}

uint32_t read32(uint32_t addr) {
  uint32_t v = 0;
  csw(SIZE32);
  wr(AP_TAR, addr) && xfer(AP_DRW_R, nullptr) && xfer(DP_RDBUFF, &v);
  return v;
}

void write_sized(uint32_t size, uint32_t addr, uint32_t value) {
  csw(size);
  wr(AP_TAR, addr) && wr(AP_DRW_W, value << 8 * (addr & 3)) && xfer(DP_RDBUFF, nullptr);
}
void write32(uint32_t addr, uint32_t v) { write_sized(SIZE32, addr, v); }

void read_mem(uint32_t addr, uint8_t *out, size_t n) {
  while (n && !failed) {
    uint32_t v = read32(addr & ~3u);
    for (unsigned i = addr & 3; i < 4 && n; i++, addr++, n--) *out++ = v >> (8 * i);
  }
}

void write_mem(uint32_t addr, const uint8_t *in, size_t n) {
  while (n && !failed) {
    if (!(addr & 3) && n >= 4) {
      write32(addr, in[0] | in[1] << 8 | in[2] << 16 | (uint32_t)in[3] << 24);
      addr += 4, in += 4, n -= 4;
    } else {
      write_sized(SIZE8, addr, *in);
      addr++, in++, n--;
    }
  }
}

bool swd_connect() {
  io_setup(false);
  swd = SwdConfig();
  swd.idle_cycles = 2;
  failed = false;
  cur_csw = ~0u;
  io_dio_dir(true);
  auto ones = [] { for (int i = 0; i < 56; i++) swd_write_bit(1); };
  ones();
  for (int i = 0; i < 16; i++) swd_write_bit((0xE79E >> i) & 1);  // da JTAG a SWD
  ones();
  for (int i = 0; i < 8; i++) swd_write_bit(0);
  uint32_t id = 0, ctrl = 0;
  if (!xfer(DP_IDR, &id) || id == 0 || id == ~0u) return false;
  clear_errors();
  wr(DP_CTRL_W, 0x50000000) && wr(DP_SELECT, 0);
  for (int i = 0; i < 100 && !failed && (ctrl & 0xA0000000) != 0xA0000000; i++) xfer(DP_CTRL_R, &ctrl);
  return !failed && (ctrl & 0xA0000000) == 0xA0000000;
}

// ---------- Cortex-M3 ----------

constexpr uint32_t DHCSR = 0xE000EDF0, DCRSR = 0xE000EDF4, DCRDR = 0xE000EDF8, DEMCR = 0xE000EDFC;
constexpr uint32_t AIRCR = 0xE000ED0C, FP_CTRL = 0xE0002000, FP_COMP = 0xE0002008, DBGMCU_CR = 0xE0042004;
constexpr uint32_t KEY = 0xA05F0000, C_DEBUGEN = 1, C_HALT = 2, C_STEP = 4, C_MASKINTS = 8;
constexpr uint32_t S_REGRDY = 1u << 16, S_HALT = 1u << 17;
constexpr int NREGS = 17;  // r0-r15, xPSR

void halt() {
  write32(DHCSR, KEY | C_DEBUGEN | C_HALT);
  for (int i = 0; i < 100 && !failed && !(read32(DHCSR) & S_HALT); i++) {
  }
}
void resume() { write32(DHCSR, KEY | C_DEBUGEN); }
bool halted() { return read32(DHCSR) & S_HALT; }

void step() {  // interruzioni mascherate: si avanza di una sola istruzione
  write32(DHCSR, KEY | C_DEBUGEN | C_HALT | C_MASKINTS);
  write32(DHCSR, KEY | C_DEBUGEN | C_STEP | C_MASKINTS);
  for (int i = 0; i < 100 && !failed && !halted(); i++) {
  }
  write32(DHCSR, KEY | C_DEBUGEN | C_HALT);
}

void wait_reg() {
  for (int i = 0; i < 100 && !failed && !(read32(DHCSR) & S_REGRDY); i++) {
  }
}
uint32_t read_reg(int n) {
  write32(DCRSR, n);
  wait_reg();
  return read32(DCRDR);
}
void write_reg(int n, uint32_t v) {
  write32(DCRDR, v);
  write32(DCRSR, 0x10000 | n);
  wait_reg();
}

void reset_target(bool stay_halted) {
  write32(DEMCR, stay_halted ? 1 : 0);  // VC_CORERESET
  write32(AIRCR, 0x05FA0004);           // SYSRESETREQ
  io_delay_us(20000);
  clear_errors();
  if (stay_halted) halt();
  write32(DEMCR, 0);
}

// ---------- Breakpoint ----------

constexpr int FPB_N = 6, RAM_N = 8;
uint32_t fpb[FPB_N];  // indirizzo + 1, 0 = libero
int fpb_count = FPB_N;  // il Cortex-M0 ne ha 4
struct { uint32_t addr; uint16_t saved; bool used; } ram_bp[RAM_N];

bool set_breakpoint(uint32_t addr, bool on) {
  if (addr >= 0x20000000) {  // in RAM: istruzione BKPT
    for (auto &b : ram_bp) {
      if (on ? b.used : !(b.used && b.addr == addr)) continue;
      uint8_t op[2] = {0x00, 0xBE};
      if (on) {
        uint8_t old[2];
        read_mem(addr, old, 2);
        b = {addr, (uint16_t)(old[0] | old[1] << 8), true};
      } else {
        op[0] = b.saved, op[1] = b.saved >> 8;
        b.used = false;
      }
      write_mem(addr, op, 2);
      return true;
    }
    return !on;
  }
  for (int i = 0; i < fpb_count; i++) {
    if (fpb[i] != (on ? 0 : addr + 1)) continue;
    fpb[i] = on ? addr + 1 : 0;
    uint32_t half = addr & 2 ? 0x80000000u : 0x40000000u;
    write32(FP_COMP + 4 * i, on ? half | (addr & 0x1FFFFFFC) | 1 : 0);
    return true;
  }
  return !on;
}

void clear_breakpoints() {
  for (auto &b : ram_bp)
    if (b.used) set_breakpoint(b.addr, false);
  for (int i = 0; i < fpb_count; i++) {
    fpb[i] = 0;
    write32(FP_COMP + 4 * i, 0);
  }
}

// ---------- Flash: GD32F103 / STM32F103 (FPEC) e Nuvoton NUC131 (FMC) ----------

constexpr uint32_t KEYR = 0x40022004, SR = 0x4002200C, CR = 0x40022010, AR = 0x40022014;
enum : uint32_t { PG = 1, PER = 2, MER = 4, STRT = 0x40, LOCK = 0x80, BSY = 1, PGERR = 4, WRPRTERR = 0x10 };

constexpr uint32_t CPUID = 0xE000ED00, PDID = 0x50000000, PWRCON = 0x50000200, AHBCLK = 0x50000204, REGLOCK = 0x50000100;
constexpr uint32_t ISPCON = 0x5000C000, ISPADR = 0x5000C004, ISPDAT = 0x5000C008, ISPCMD = 0x5000C00C, ISPTRG = 0x5000C010;
enum : uint32_t { ISPEN = 1, APUEN = 8, ISPFF = 0x40, CMD_PROGRAM = 0x21, CMD_ERASE = 0x22 };

enum Chip { CHIP_F103, CHIP_NUC131, CHIP_UNKNOWN };
Chip chip;
uint32_t flash_base, flash_size, page_size, part_id;
uint32_t unit_addr;  // parola (o mezza parola) in preparazione
uint8_t unit_buf[4];
bool unit_full;

unsigned unit_size() { return chip == CHIP_NUC131 ? 4 : 2; }

void identify() {
  uint32_t core = (read32(CPUID) >> 4) & 0xFFF;
  chip = CHIP_UNKNOWN;
  flash_base = flash_size = part_id = 0;
  page_size = 1024;
  if (core == 0xC23) {
    chip = CHIP_F103;
    flash_base = 0x08000000;
    uint32_t kb = read32(0x1FFFF7E0) & 0xFFFF;
    if (kb == 0 || kb > 512) kb = 128;
    flash_size = kb * 1024;
    page_size = kb > 128 ? 2048 : 1024;
  } else if (core == 0xC20) {
    part_id = read32(PDID);  // NUC131: 0x100131xx
    if ((part_id & 0xFFFFFF00) == 0x10013100) {
      chip = CHIP_NUC131;
      flash_size = (part_id & 0x0F) >= 3 ? 32 * 1024 : 64 * 1024;
      page_size = 512;
    }
  }
}

bool flash_wait() {
  for (int i = 0; i < 20000 && !failed; i++) {
    uint32_t s = read32(SR);
    if (!(s & BSY)) return !failed && !(s & (PGERR | WRPRTERR));
    io_delay_us(10);
  }
  return false;
}

bool isp(uint32_t cmd, uint32_t addr, uint32_t data) {
  write32(ISPCMD, cmd);
  write32(ISPADR, addr);
  write32(ISPDAT, data);
  write32(ISPTRG, 1);
  for (int i = 0; i < 20000 && !failed; i++) {
    if (!(read32(ISPTRG) & 1)) return !failed && !(read32(ISPCON) & ISPFF);
    io_delay_us(10);
  }
  return false;
}

bool flash_unlock(bool writing = true) {
  if (chip == CHIP_F103) {
    if (read32(CR) & LOCK) {
      write32(KEYR, 0x45670123);
      write32(KEYR, 0xCDEF89AB);
    }
    write32(SR, 0x34);  // azzera gli errori precedenti
    return !(read32(CR) & LOCK) && !failed;
  }
  if (chip != CHIP_NUC131) return false;
  if (!(read32(REGLOCK) & 1)) {
    write32(REGLOCK, 0x59);
    write32(REGLOCK, 0x16);
    write32(REGLOCK, 0x88);
  }
  write32(PWRCON, read32(PWRCON) | 1 << 2);  // oscillatore interno a 22 MHz
  write32(AHBCLK, read32(AHBCLK) | 1 << 2);  // clock dell'ISP
  write32(ISPCON, ISPEN | ISPFF | (writing ? (uint32_t)APUEN : 0u));
  return (read32(REGLOCK) & 1) && !failed;
}

void flash_lock() {
  if (chip == CHIP_F103) {
    write32(CR, LOCK);
  } else {
    write32(ISPCON, 0);
    write32(REGLOCK, 0);
  }
}

// LDROM e CONFIG del NUC131 non sono nello spazio di memoria: si leggono con l'ISP.
constexpr uint32_t LDROM = 0x00100000, LDROM_SIZE = 4096, CONFIG = 0x00300000, CONFIG_SIZE = 8;

bool isp_region(uint32_t addr, uint32_t n) {
  return chip == CHIP_NUC131 && ((addr >= LDROM && addr - LDROM + n <= LDROM_SIZE) ||
                                 (addr >= CONFIG && addr - CONFIG + n <= CONFIG_SIZE));
}

bool isp_read(uint32_t addr, uint8_t *out, size_t n) {
  bool ok = flash_unlock(false);
  while (ok && n) {
    ok = isp(0x00, addr & ~3u, 0);
    uint32_t v = read32(ISPDAT);
    for (unsigned i = addr & 3; i < 4 && n; i++, addr++, n--) *out++ = v >> (8 * i);
  }
  flash_lock();
  return ok && !failed;
}

bool in_flash(uint32_t addr, uint32_t len) {
  return len <= flash_size && addr >= flash_base && addr - flash_base <= flash_size - len;
}

bool erase_page(uint32_t a) {
  if (chip == CHIP_NUC131) return isp(CMD_ERASE, a, 0);
  write32(CR, PER);
  write32(AR, a);
  write32(CR, PER | STRT);
  bool ok = flash_wait();
  write32(CR, 0);
  return ok;
}

bool flash_erase(uint32_t addr, uint32_t len) {
  if (!in_flash(addr, len) || !flash_unlock()) return false;
  bool ok = true;
  for (uint32_t a = addr & ~(page_size - 1); ok && a < addr + len; a += page_size) ok = erase_page(a);
  return ok;
}

bool flash_flush() {
  if (!unit_full) return true;
  unit_full = false;
  uint32_t v = unit_buf[0] | unit_buf[1] << 8 | unit_buf[2] << 16 | (uint32_t)unit_buf[3] << 24;
  if (chip == CHIP_NUC131) return v == 0xFFFFFFFF || isp(CMD_PROGRAM, unit_addr, v);
  if ((v & 0xFFFF) == 0xFFFF) return true;  // già cancellata
  write32(CR, PG);
  write_sized(SIZE16, unit_addr, v & 0xFFFF);
  return flash_wait();
}

bool flash_write(uint32_t addr, const uint8_t *d, size_t n) {
  if (!in_flash(addr, n) || !flash_unlock()) return false;
  bool ok = true;
  for (size_t i = 0; ok && i < n; i++, addr++) {
    uint32_t base = addr & ~(unit_size() - 1);
    if (unit_full && base != unit_addr) ok = flash_flush();
    if (!unit_full) {
      unit_addr = base;
      memset(unit_buf, 0xFF, sizeof unit_buf);
      unit_full = true;
    }
    unit_buf[addr - base] = d[i];
    if (ok && addr - base == unit_size() - 1) ok = flash_flush();
  }
  return ok;
}

bool flash_done() {
  bool ok = flash_unlock() && flash_flush();
  if (chip != CHIP_UNKNOWN) flash_lock();
  return ok && !failed;
}

bool flash_mass_erase() {
  if (chip == CHIP_NUC131) {  // solo APROM, pagina per pagina
    bool ok = flash_erase(flash_base, flash_size);
    flash_lock();
    return ok;
  }
  if (!flash_unlock()) return false;
  write32(CR, MER);
  write32(CR, MER | STRT);
  bool ok = flash_wait();
  write32(CR, LOCK);
  return ok;
}

// ---------- Protocollo GDB ----------

constexpr size_t BUF = 4096;
GdbOut sink;
char pkt[BUF + 1], reply[BUF + 8];
size_t pkt_len;
int state;  // 0 attesa di '$', 1 dati, 2 e 3 checksum
uint8_t sum, got_sum;
bool no_ack, running, closed;

int nibble(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  c |= 0x20;
  return c >= 'a' && c <= 'f' ? c - 'a' + 10 : -1;
}

uint32_t number(const char *&p) {  // esadecimale big endian
  uint32_t v = 0;
  for (int d; (d = nibble(*p)) >= 0; p++) v = v << 4 | d;
  return v;
}

size_t unhex(const char *p, uint8_t *out, size_t max) {
  size_t n = 0;
  for (; n < max && nibble(p[0]) >= 0 && nibble(p[1]) >= 0; p += 2) out[n++] = nibble(p[0]) << 4 | nibble(p[1]);
  return n;
}

char *tohex(char *p, const uint8_t *d, size_t n) {
  static const char digit[] = "0123456789abcdef";
  for (size_t i = 0; i < n; i++) *p++ = digit[d[i] >> 4], *p++ = digit[d[i] & 15];
  return p;
}

// Il testo della risposta sta già in reply + 1.
void send(size_t n) {
  uint8_t s = 0;
  for (size_t i = 0; i < n; i++) s += reply[1 + i];
  reply[0] = '$';
  snprintf(reply + 1 + n, 4, "#%02x", s);
  sink.write(sink.ctx, reply, n + 4);
}
void send(const char *s) {
  size_t n = strlen(s);
  memcpy(reply + 1, s, n);
  send(n);
}
void status(bool ok) { send(ok && !failed ? "OK" : "E01"); }

void send_part(const char *xml, const char *p) {  // qXfer: "offset,lunghezza"
  uint32_t off = number(p);
  if (*p == ',') p++;
  uint32_t len = number(p), total = strlen(xml);
  if (off > total) off = total;
  if (len > BUF / 2) len = BUF / 2;
  uint32_t n = total - off < len ? total - off : len;
  reply[1] = off + n < total ? 'm' : 'l';
  memcpy(reply + 2, xml + off, n);
  send(n + 1);
}

const char TARGET_XML[] =
    "<?xml version=\"1.0\"?><!DOCTYPE target SYSTEM \"gdb-target.dtd\"><target><architecture>arm</architecture>"
    "<feature name=\"org.gnu.gdb.arm.m-profile\">"
    "<reg name=\"r0\" bitsize=\"32\"/><reg name=\"r1\" bitsize=\"32\"/><reg name=\"r2\" bitsize=\"32\"/>"
    "<reg name=\"r3\" bitsize=\"32\"/><reg name=\"r4\" bitsize=\"32\"/><reg name=\"r5\" bitsize=\"32\"/>"
    "<reg name=\"r6\" bitsize=\"32\"/><reg name=\"r7\" bitsize=\"32\"/><reg name=\"r8\" bitsize=\"32\"/>"
    "<reg name=\"r9\" bitsize=\"32\"/><reg name=\"r10\" bitsize=\"32\"/><reg name=\"r11\" bitsize=\"32\"/>"
    "<reg name=\"r12\" bitsize=\"32\"/><reg name=\"sp\" bitsize=\"32\" type=\"data_ptr\"/>"
    "<reg name=\"lr\" bitsize=\"32\"/><reg name=\"pc\" bitsize=\"32\" type=\"code_ptr\"/>"
    "<reg name=\"xpsr\" bitsize=\"32\"/></feature></target>";

const char *memory_map() {
  static char xml[700];
  int n = snprintf(xml, sizeof xml, "<memory-map>");
  if (flash_size)
    n += snprintf(xml + n, sizeof xml - n,
                  "<memory type=\"flash\" start=\"0x%x\" length=\"0x%x\"><property name=\"blocksize\">0x%x</property></memory>",
                  (unsigned)flash_base, (unsigned)flash_size, (unsigned)page_size);
  if (chip == CHIP_F103)
    n += snprintf(xml + n, sizeof xml - n,
                  "<memory type=\"rom\" start=\"0x0\" length=\"0x%x\"/>"
                  "<memory type=\"rom\" start=\"0x1ffff000\" length=\"0x1000\"/>",
                  (unsigned)flash_size);
  if (chip == CHIP_NUC131)
    n += snprintf(xml + n, sizeof xml - n,
                  "<memory type=\"rom\" start=\"0x100000\" length=\"0x1000\"/>"
                  "<memory type=\"rom\" start=\"0x300000\" length=\"0x8\"/>");
  if (chip == CHIP_UNKNOWN)  // flash non programmabile, ma leggibile
    n += snprintf(xml + n, sizeof xml - n, "<memory type=\"rom\" start=\"0x0\" length=\"0x20000000\"/>");
  snprintf(xml + n, sizeof xml - n,
           "<memory type=\"ram\" start=\"0x20000000\" length=\"0x40000000\"/>"
           "<memory type=\"ram\" start=\"0xe0000000\" length=\"0x20000000\"/></memory-map>");
  return xml;
}

// "monitor info": il testo torna a GDB in un pacchetto O.
void info() {
  char text[96];
  const char *name = chip == CHIP_F103 ? "GD32F103/STM32F103" : chip == CHIP_NUC131 ? "NUC131" : "sconosciuto";
  int n = snprintf(text, sizeof text, "chip %s, ID 0x%08X, flash %u KB\n", name, (unsigned)part_id,
                   (unsigned)(flash_size / 1024));
  reply[1] = 'O';
  send(tohex(reply + 2, (const uint8_t *)text, n) - reply - 1);
}

void monitor(const char *hex) {
  char cmd[32] = {0};
  unhex(hex, (uint8_t *)cmd, sizeof cmd - 1);
  if (!strcmp(cmd, "reset") || !strcmp(cmd, "reset halt")) {
    reset_target(true);
  } else if (!strcmp(cmd, "info")) {
    info();
  } else if (!strcmp(cmd, "halt")) {
    halt();
  } else if (!strcmp(cmd, "erase")) {
    return status(flash_mass_erase());
  } else {
    return send("");
  }
  status(true);
}

const char *after(const char *prefix) {
  size_t n = strlen(prefix);
  return strncmp(pkt, prefix, n) ? nullptr : pkt + n;
}

void packet() {
  const char *p = pkt + 1, *q;
  uint8_t data[BUF / 2];
  clear_errors();
  switch (pkt[0]) {
    case '?': return send("S05");
    case 'g': {
      char *o = reply + 1;
      for (int i = 0; i < NREGS; i++) {
        uint32_t v = read_reg(i);
        o = tohex(o, (const uint8_t *)&v, 4);
      }
      return failed ? send("E01") : send(o - reply - 1);
    }
    case 'G':
      for (int i = 0; i < NREGS; i++, p += 8) {
        uint32_t v;
        if (unhex(p, (uint8_t *)&v, 4) != 4) break;
        write_reg(i, v);
      }
      return status(true);
    case 'p': {
      uint32_t n = number(p);
      if (n >= NREGS) return send("E01");
      uint32_t v = read_reg(n);
      send(tohex(reply + 1, (const uint8_t *)&v, 4) - reply - 1);
      return;
    }
    case 'P': {
      uint32_t n = number(p), v;
      if (n >= NREGS || *p++ != '=' || unhex(p, (uint8_t *)&v, 4) != 4) return send("E01");
      write_reg(n, v);
      return status(true);
    }
    case 'm': {
      uint32_t addr = number(p);
      if (*p == ',') p++;
      uint32_t n = number(p);
      if (n > sizeof data) n = sizeof data;
      if (!isp_region(addr, n))
        read_mem(addr, data, n);
      else if (!isp_read(addr, data, n))
        return send("E01");
      return failed ? send("E01") : send(tohex(reply + 1, data, n) - reply - 1);
    }
    case 'M': {
      uint32_t addr = number(p);
      if (*p == ',') p++;
      uint32_t n = number(p);
      if (*p++ != ':' || n > sizeof data || unhex(p, data, n) != n) return send("E01");
      write_mem(addr, data, n);
      return status(true);
    }
    case 'c':
      if (nibble(*p) >= 0) write_reg(15, number(p));
      resume();
      running = true;
      return;
    case 's':
      if (nibble(*p) >= 0) write_reg(15, number(p));
      step();
      return send(failed ? "E01" : "S05");
    case 'Z':
    case 'z': {
      if (*p != '0' && *p != '1') return send("");  // watchpoint non gestiti
      p += 2;
      return status(set_breakpoint(number(p), pkt[0] == 'Z'));
    }
    case 'H': return send("OK");
    case 'D':
      gdb_detach();
      closed = true;
      return send("OK");
    case 'k':
      gdb_detach();
      closed = true;
      return;
  }
  if (after("qSupported"))
    return send("PacketSize=fff;QStartNoAckMode+;qXfer:features:read+;qXfer:memory-map:read+");
  if (after("QStartNoAckMode")) {
    send("OK");
    no_ack = true;
    return;
  }
  if (after("qAttached")) return send("1");
  if ((q = after("qXfer:features:read:target.xml:"))) return send_part(TARGET_XML, q);
  if ((q = after("qXfer:memory-map:read::"))) return send_part(memory_map(), q);
  if ((q = after("qRcmd,"))) return monitor(q);
  if ((q = after("vFlashErase:"))) {
    uint32_t addr = number(q);
    if (*q == ',') q++;
    return status(flash_erase(addr, number(q)));
  }
  if ((q = after("vFlashWrite:"))) {  // dati binari con escape
    uint32_t addr = number(q);
    if (*q++ != ':') return send("E01");
    size_t n = 0;
    for (const char *end = pkt + pkt_len; q < end && n < sizeof data; q++)
      data[n++] = *q == '}' && q + 1 < end ? *++q ^ 0x20 : *q;
    return status(q >= pkt + pkt_len && flash_write(addr, data, n));
  }
  if (after("vFlashDone")) return status(flash_done());
  send("");  // non gestito
}

}  // namespace

bool gdb_attach(const GdbOut &out, uint32_t clock_hz) {
  sink = out;
  state = 0;
  no_ack = running = closed = false;
  unit_full = false;
  memset(fpb, 0, sizeof fpb);
  memset(ram_bp, 0, sizeof ram_bp);
  io_set_clock(clock_hz);
  if (!swd_connect()) {
    io_off();
    return false;
  }
  halt();
  identify();
  if (chip == CHIP_F103) write32(DBGMCU_CR, 0x307);  // watchdog e low power fermi durante il debug
  fpb_count = chip == CHIP_F103 ? 6 : 4;
  write32(FP_CTRL, 3);
  clear_breakpoints();
  return !failed;
}

void gdb_feed(const uint8_t *data, size_t n) {
  for (; n && !closed; n--, data++) {
    char c = *data;
    if (state == 0) {
      if (c == '$') {
        state = 1;
        pkt_len = sum = 0;
      } else if (c == 0x03 && running) {
        clear_errors();
        halt();
        running = false;
        send("S02");
      }
    } else if (state == 1) {
      if (c == '#') {
        state = 2;
      } else {
        sum += c;
        if (pkt_len < BUF) pkt[pkt_len++] = c;
      }
    } else if (state == 2) {
      got_sum = nibble(c) << 4;
      state = 3;
    } else {
      got_sum |= nibble(c) & 15;
      state = 0;
      if (!no_ack) sink.write(sink.ctx, got_sum == sum ? "+" : "-", 1);
      if (no_ack || got_sum == sum) {
        pkt[pkt_len] = 0;
        packet();
      }
    }
  }
}

void gdb_poll() {
  if (!running) return;
  clear_errors();
  bool stop = halted();
  if (failed || !stop) return;
  running = false;
  send("S05");
}

bool gdb_running() { return running; }
bool gdb_closed() { return closed; }

void gdb_detach() {  // il target riprende a girare
  if (closed) return;
  clear_errors();
  clear_breakpoints();
  write32(FP_CTRL, 2);
  write32(DHCSR, KEY);
  running = false;
  io_off();
}
