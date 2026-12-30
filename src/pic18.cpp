#include "pic18.h"

#include <stdio.h>
#include <string.h>

#include "probe_io.h"

namespace {

enum : uint8_t { LOAD_PC = 0x80, LOAD_DATA = 0x00, PROGRAM = 0xE0, PROGRAM_Q = 0xC0, READ = 0xFC, BULK_ERASE = 0x18 };

constexpr uint32_t FLASH_MAX = 128 * 1024;
constexpr uint32_t ID_BASE = 0x200000, CFG_BASE = 0x300000, DEVID = 0x3FFFFE;
constexpr uint32_t EE_SIZE = 1024, EE_K = 0x310000, EE_Q = 0x380000;  // K40 e Q10, Q43

uint8_t flash[FLASH_MAX], ids[256], cfg[35];
uint8_t eeprom[EE_SIZE];
bool ee_set[EE_SIZE], has_other;  // has_other: il HEX ha flash, ID o config
uint32_t ee_base;                // 0 = il HEX non ha EEPROM
uint32_t flash_end, upper;
char line[600], message[96];
size_t line_len;
const char *hex_error;
bool hex_done;

void send_bits(uint32_t value, int n) {  // MSB per primo, latch sul fronte di discesa
  io_dio_dir(true);
  while (n--) {
    io_dio_out((value >> n) & 1);
    io_clk(1);
    io_delay();
    io_clk(0);
    io_delay();
  }
}

void command(uint8_t c) {
  send_bits(c, 8);
  io_delay_us(2);
}
void payload(uint32_t v) { send_bits(v << 1, 24); }  // start, dato, stop

uint16_t read_word(uint32_t addr) {
  command(LOAD_PC);
  payload(addr);
  command(READ);
  io_dio_dir(false);
  uint32_t v = 0;
  for (int i = 0; i < 24; i++) {
    io_clk(1);
    io_delay();
    io_clk(0);
    io_delay();
    v = v << 1 | io_dio_in();
  }
  return v >> 1;
}

void write_word(bool direct, uint32_t addr, uint16_t data, uint32_t wait_us) {
  command(LOAD_PC);
  payload(addr);
  if (direct) {  // Q10 e Q43: il dato viaggia con il comando di scrittura
    command(PROGRAM_Q);
    payload(data);
  } else {
    command(LOAD_DATA);
    payload(data);
    command(PROGRAM);
  }
  io_delay_us(wait_us);
}

bool use_hv;

// Uscita dello step-up: bassa (circa VDD del target) oppure 8,5 V. Il PWM
// agisce al contrario: duty massimo = tensione minima.
bool hv_rail(bool high) {
  io_hv_pwm(1023);
  if (!high) return true;
  io_delay_us(5000);
  // Già alta al minimo: il PWM non sta comandando lo step-up.
  if (io_hv_mv() >= 7000) return false;
  for (int duty = 1019; duty >= 0; duty -= 4) {
    io_hv_pwm(duty);
    io_delay_us(2000);
    int mv = io_hv_mv();
    if (mv > PIC_HV_MAX_MV) break;
    if (mv >= PIC_HV_TARGET_MV) return true;
  }
  io_hv_pwm(1023);
  return false;
}

bool enter() {
  io_set_clock(500000);
  io_setup(false);
  io_clk(0);
  io_dio_out(0);
  io_nreset(0);
  io_delay_us(1000);
  if (use_hv) {  // nessuna chiave: basta portare MCLR all'alta tensione
    if (!hv_rail(true)) return false;
    io_nreset(1);
  } else {
    send_bits(0x4D434850, 32);  // "MCHP"
  }
  io_delay_us(1000);
  return true;
}

void leave() {
  if (use_hv) {
    io_nreset(0);
    hv_rail(false);
    io_delay_us(5000);  // l'uscita si scarica prima di rilasciare MCLR
  }
  io_off();  // rilascia MCLR: il PIC riparte
}

// Scrive (verify = false) o confronta una zona, a parole (step 2) o byte (1).
bool area(bool direct, uint32_t base, const uint8_t *data, uint32_t size, uint32_t step, uint32_t wait_us, bool verify) {
  for (uint32_t i = 0; i < size; i += step) {
    uint16_t blank = step == 2 ? 0xFFFF : 0xFF;
    uint16_t w = step == 2 ? data[i] | data[i + 1] << 8 : data[i];
    if (w == blank) continue;  // già cancellata
    if (!verify) {
      write_word(direct, base + i, w, wait_us);
    } else if ((read_word(base + i) & blank) != w) {
      snprintf(message, sizeof message, "ERRORE verifica a 0x%06X", (unsigned)(base + i));
      return false;
    }
  }
  return true;
}

// La EEPROM non viene cancellata: scrive anche gli 0xFF, ma solo se il byte è diverso.
bool write_eeprom(bool direct) {
  for (uint32_t i = 0; i < EE_SIZE; i++) {
    if (!ee_set[i] || (read_word(ee_base + i) & 0xFF) == eeprom[i]) continue;
    write_word(direct, ee_base + i, eeprom[i], 12000);
    if ((read_word(ee_base + i) & 0xFF) != eeprom[i]) {
      snprintf(message, sizeof message, "ERRORE verifica EEPROM a 0x%06X", (unsigned)(ee_base + i));
      return false;
    }
  }
  return true;
}

char *put_record(char *p, uint16_t addr, uint8_t type, const uint8_t *data, uint8_t n) {
  uint8_t sum = n + (addr >> 8) + addr + type;
  p += sprintf(p, ":%02X%04X%02X", n, addr, type);
  for (int i = 0; i < n; i++) {
    sum += data[i];
    p += sprintf(p, "%02X", data[i]);
  }
  return p + sprintf(p, "%02X\n", (uint8_t)-sum);
}

int nibble(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  c |= 0x20;
  return c >= 'a' && c <= 'f' ? c - 'a' + 10 : -1;
}

void record() {
  if (!line_len) return;
  uint8_t b[300], sum = 0;
  size_t n = (line_len - 1) / 2;
  if (line[0] != ':' || !(line_len & 1) || n < 5) {
    hex_error = "riga non valida";
    return;
  }
  for (size_t i = 0; i < n; i++) {
    int h = nibble(line[1 + 2 * i]), l = nibble(line[2 + 2 * i]);
    if (h < 0 || l < 0) {
      hex_error = "carattere non valido";
      return;
    }
    sum += b[i] = h << 4 | l;
  }
  if (sum || n != (size_t)b[0] + 5) {
    hex_error = "checksum o lunghezza errati";
    return;
  }
  if (b[3] == 1) hex_done = true;
  if (b[3] == 4 && b[0] == 2) upper = (uint32_t)(b[4] << 8 | b[5]) << 16;
  if (b[3] != 0) return;
  uint32_t addr = upper + (b[1] << 8 | b[2]);
  for (int i = 0; i < b[0]; i++, addr++) {
    uint8_t v = b[4 + i];
    bool ee = addr - EE_K < EE_SIZE || addr - EE_Q < EE_SIZE;
    if (!ee) has_other = true;
    if (addr < FLASH_MAX) {
      flash[addr] = v;
      if (addr >= flash_end) flash_end = addr + 1;
    } else if (addr - ID_BASE < sizeof ids) {
      ids[addr - ID_BASE] = v;
    } else if (addr - CFG_BASE < sizeof cfg) {
      cfg[addr - CFG_BASE] = v;
    } else if (ee) {
      uint32_t base = addr - EE_K < EE_SIZE ? EE_K : EE_Q;
      if (ee_base && ee_base != base) hex_error = "EEPROM a due indirizzi diversi";
      ee_base = base;
      eeprom[addr - base] = v;
      ee_set[addr - base] = true;
    } else {
      hex_error = "indirizzo fuori dalla memoria del PIC18";
    }
  }
}

}  // namespace

void pic_set_hv(bool on) { use_hv = on; }

void pic_hex_begin() {
  memset(flash, 0xFF, sizeof flash);
  memset(ids, 0xFF, sizeof ids);
  memset(cfg, 0xFF, sizeof cfg);
  flash_end = upper = 0;
  line_len = 0;
  hex_error = nullptr;
  hex_done = has_other = false;
  memset(ee_set, 0, sizeof ee_set);
  ee_base = 0;
}

void pic_hex_feed(const char *data, size_t n) {
  for (; n && !hex_error; n--, data++) {
    if (*data == '\n' || *data == '\r') {
      record();
      line_len = 0;
    } else if (line_len < sizeof line) {
      line[line_len++] = *data;
    } else {
      hex_error = "riga troppo lunga";
    }
  }
}

uint16_t pic_device_id() {
  uint16_t id = enter() ? read_word(DEVID) : 0;
  leave();
  return id;
}

const char *pic_read_eeprom(PicFamily family) {
  static char hex[3000];
  uint32_t base = family == PIC_Q43 ? EE_Q : EE_K;
  uint16_t id = enter() ? read_word(DEVID) : 0;
  if (id == 0 || id == 0xFFFF) {
    leave();
    return nullptr;
  }
  uint8_t d[16] = {0, (uint8_t)(base >> 16)};
  char *p = put_record(hex, 0, 4, d, 2);
  for (uint32_t a = 0; a < EE_SIZE; a += sizeof d) {
    for (size_t i = 0; i < sizeof d; i++) d[i] = read_word(base + a + i);
    p = put_record(p, a, 0, d, sizeof d);
  }
  put_record(p, 0, 1, d, 0);
  leave();
  return hex;
}

const char *pic_program(PicFamily family) {
  if (!hex_error && line_len) record();  // ultima riga senza a capo
  line_len = 0;
  if (hex_error || !hex_done) {
    snprintf(message, sizeof message, "ERRORE HEX: %s", hex_error ? hex_error : "manca il record finale");
    return message;
  }
  bool q43 = family == PIC_Q43, k40 = family == PIC_K40, direct = !k40;
  for (size_t i = 12; !q43 && i < sizeof cfg; i++)
    if (cfg[i] != 0xFF) return "ERRORE: configurazione da Q43/Q83/Q84";
  if (ee_base && ee_base != (q43 ? EE_Q : EE_K)) return "ERRORE: EEPROM di un'altra serie";
  bool only_ee = ee_base && !has_other;  // niente bulk erase: le altre aree restano
  if (!enter()) {
    leave();
    return "ERRORE: alta tensione non raggiunta";
  }
  uint16_t id = read_word(DEVID);
  if (id == 0 || id == 0xFFFF) {  // non cancellare senza un chip che risponde
    leave();
    return "ERRORE: nessun PIC risponde";
  }
  if (!only_ee) {
    command(LOAD_PC);
    payload(CFG_BASE);  // K40 e Q10: da qui il bulk erase prende flash, ID e config
    command(BULK_ERASE);
    if (q43) payload(0x0E);  // flash, ID, config; la EEPROM resta
    io_delay_us(80000);  // il più lento è il Q10: 75 ms
  }
  uint32_t size = (flash_end + 1) & ~1u;
  uint32_t flash_wait = k40 ? 3000 : 100, id_wait = k40 ? 12000 : 100, cfg_step = q43 ? 1 : 2;
  uint32_t cfg_size = q43 ? sizeof cfg : 12;
  // La configurazione va per ultima: potrebbe attivare la protezione lettura.
  bool ok = area(direct, 0, flash, size, 2, flash_wait, false) && area(direct, 0, flash, size, 2, 0, true) &&
            write_eeprom(direct) &&
            area(direct, ID_BASE, ids, sizeof ids, 2, id_wait, false) && area(direct, ID_BASE, ids, sizeof ids, 2, 0, true) &&
            area(direct, CFG_BASE, cfg, cfg_size, cfg_step, 12000, false) &&
            area(direct, CFG_BASE, cfg, cfg_size, cfg_step, 0, true);
  leave();
  unsigned ee_count = 0;
  for (bool set : ee_set) ee_count += set;
  if (ok && only_ee)
    snprintf(message, sizeof message, "OK: ID 0x%04X, EEPROM %u byte (flash non toccata)", id, ee_count);
  else if (ok)
    snprintf(message, sizeof message, "OK: ID 0x%04X, flash fino a 0x%05X, EEPROM %u byte", id, (unsigned)size, ee_count);
  return message;
}
