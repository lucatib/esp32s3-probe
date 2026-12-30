#include "sim.h"

#include <chrono>

#include "probe_io.h"

Sim sim;

namespace {

enum State { IDLE, REQ, TRN1, ACK, RDATA, TRN_END, TRN2, WDATA, LOCKED };

struct Wire {
  State state = IDLE;
  bool jtag = false;
  int clk = 1, host_out = 1, host_drives = 1, target = -1;
  int tdi = 1, bypass = 0;
  int n = 0, request = 0, ack = 0;
  uint64_t data = 0;
} w;

struct Dp {
  uint32_t ctrl = 0, select = 0, rdbuff = 0, csw = 0, tar = 0;
} dp;

int parity32(uint32_t v) {
  int p = 0;
  for (; v; v >>= 1) p ^= v & 1;
  return p;
}

bool is_ap() { return w.request & 2; }  // bit dopo lo start
bool is_read() { return w.request & 4; }
int reg_addr() { return ((w.request >> 3) & 3) * 4; }

// ---- Cortex-M3: memoria a byte, registri di debug, FPB e FPEC
struct Core {
  uint32_t cr = 0x80, ar = 0, sr = 0, dcrdr = 0, dhcsr = 0, comp[6] = {0};
  int keys = 0;
  uint32_t ispcon = 0, ispadr = 0, ispdat = 0, ispcmd = 0;
  int unlock = 0;  // 3 = registri protetti aperti
} core;

uint8_t byte_at(uint32_t a) {
  auto it = sim.bytes.find(a);
  if (it != sim.bytes.end()) return it->second;
  if (sim.pdid) return a < 0x10000 ? 0xFF : 0;
  return a - 0x08000000u < 0x80000 ? 0xFF : 0;
}

void set_halted() {
  sim.halted = true;
}

uint32_t core_read(uint32_t a) {
  if (sim.pdid && a >= 0x100000 && a < 0x400000) return 0;  // LDROM e CONFIG: solo con l'ISP
  switch (a) {
    case 0xE000EDF0: return core.dhcsr | (1u << 16) | (sim.halted ? 1u << 17 : 0);
    case 0xE000EDF8: return core.dcrdr;
    case 0x4002200C: return core.sr;
    case 0x40022010: return core.cr;
    case 0x1FFFF7E0: return 64;  // KB di flash
    case 0xE000ED00: return sim.pdid ? 0x410CC200u : 0x412FC231u;
    case 0x50000000: return sim.pdid;
    case 0x50000100: return core.unlock == 3;
    case 0x5000C000: return core.ispcon;
    case 0x5000C008: return core.ispdat;
    case 0x5000C010: return 0;
  }
  return byte_at(a) | byte_at(a + 1) << 8 | byte_at(a + 2) << 16 | (uint32_t)byte_at(a + 3) << 24;
}

void isp_run() {
  uint32_t a = core.ispadr;
  if (core.unlock == 3 && (core.ispcon & 1) && core.ispcmd == 0x00) {
    core.ispdat = byte_at(a) | byte_at(a + 1) << 8 | byte_at(a + 2) << 16 | (uint32_t)byte_at(a + 3) << 24;
    return;
  }
  if (core.unlock != 3 || (core.ispcon & 9) != 9 || a >= 0x10000) {
    sim.flash_errors++;
    core.ispcon |= 0x40;
  } else if (core.ispcmd == 0x22) {
    sim.bytes.erase(sim.bytes.lower_bound(a & ~511u), sim.bytes.lower_bound((a & ~511u) + 512));
  } else if (core.ispcmd == 0x21) {
    for (int i = 0; i < 4; i++)
      if (byte_at(a + i) != 0xFF) sim.flash_errors++;
    for (int i = 0; i < 4; i++) sim.bytes[a + i] = core.ispdat >> (8 * i);
  }
}

void core_write(uint32_t a, uint32_t v, int size) {
  if (sim.pdid && size == 4) switch (a) {
      case 0x50000100:
        core.unlock = v == 0x59 ? 1 : core.unlock == 1 && v == 0x16 ? 2 : core.unlock == 2 && v == 0x88 ? 3 : 0;
        return;
      case 0x5000C000: core.ispcon = v & ~0x40u; return;
      case 0x5000C004: core.ispadr = v; return;
      case 0x5000C008: core.ispdat = v; return;
      case 0x5000C00C: core.ispcmd = v; return;
      case 0x5000C010:
        if (v & 1) isp_run();
        return;
    }
  if (a - 0x08000000u < 0x80000) {  // solo mezze parole, con PG
    bool erased = byte_at(a) == 0xFF && byte_at(a + 1) == 0xFF;
    if (size != 2 || !(core.cr & 1) || !erased) {
      sim.flash_errors++;
      core.sr |= 4;
      return;
    }
  }
  if (size == 4) switch (a) {
      case 0xE000EDF0:
        if (v >> 16 != 0xA05F) return;
        core.dhcsr = v & 0xF;
        if (v & 2) return set_halted();
        if (v & 4) {
          sim.regs[15] += 2;
          return set_halted();
        }
        sim.halted = false;
        for (uint32_t c : core.comp)  // si ferma subito sul primo breakpoint
          if (c & 1) {
            sim.regs[15] = (c & 0x1FFFFFFC) | (c >> 31 ? 2 : 0);
            set_halted();
            return;
          }
        return;
      case 0xE000EDF4:
        if (v & 0x10000) sim.regs[v & 31] = core.dcrdr;
        else core.dcrdr = sim.regs[v & 31];
        return;
      case 0xE000EDF8: core.dcrdr = v; return;
      case 0x40022004:
        core.keys = v == 0x45670123 ? 1 : core.keys == 1 && v == 0xCDEF89AB ? 2 : 0;
        if (core.keys == 2) core.cr &= ~0x80u;
        return;
      case 0x4002200C: core.sr &= ~v; return;
      case 0x40022014: core.ar = v; return;
      case 0x40022010:
        if (core.cr & 0x80) return;  // bloccata
        core.cr = v;
        if (v & 0x40) {
          uint32_t from = v & 4 ? 0x08000000 : core.ar, to = v & 4 ? 0x08080000 : core.ar + 1024;
          sim.bytes.erase(sim.bytes.lower_bound(from), sim.bytes.lower_bound(to));
        }
        return;
    }
  if (a >= 0xE0002008 && a < 0xE0002020) core.comp[(a - 0xE0002008) / 4] = v;
  for (int i = 0; i < size; i++) sim.bytes[a + i] = v >> (8 * i);
}

uint32_t ap_read() {
  int bank = (dp.select >> 4) & 0xF;
  int addr = reg_addr();
  if (bank == 0xF) return addr == 0xC ? 0x24770011u : addr == 0x8 ? 0xE00FF003u : 0;
  if (addr == 0x0) return dp.csw;
  if (addr == 0x4) return dp.tar;
  if (addr == 0xC && sim.cortex) {
    int size = 1 << (dp.csw & 7);
    uint32_t v = core_read(dp.tar & ~3u);
    if (dp.csw & 0x10) dp.tar += size;
    return v;
  }
  if (addr == 0xC) {
    uint32_t v = sim.mem[(dp.tar / 4) % 64];
    dp.tar += 4;
    return v;
  }
  return 0;
}

void ap_write(uint32_t v) {
  int addr = reg_addr();
  if (((dp.select >> 4) & 0xF) != 0) return;
  if (addr == 0x0) dp.csw = v;
  if (addr == 0x4) dp.tar = v;
  if (addr == 0xC && sim.cortex) {
    int size = 1 << (dp.csw & 7);
    core_write(dp.tar, v >> 8 * (dp.tar & 3), size);
    if (dp.csw & 0x10) dp.tar += size;
  } else if (addr == 0xC) {
    sim.mem[(dp.tar / 4) % 64] = v;
    dp.tar += 4;
  }
}

uint32_t read_value() {
  if (is_ap()) {
    uint32_t old = dp.rdbuff;  // le letture AP sono in ritardo di una
    dp.rdbuff = ap_read();
    return old;
  }
  switch (reg_addr()) {
    case 0x0: return 0x2BA01477u;
    case 0x4: return dp.ctrl | ((dp.ctrl & 0x50000000u) << 1);
    case 0xC: return dp.rdbuff;
    default: return 0;
  }
}

void write_value(uint32_t v) {
  if (is_ap()) return ap_write(v);
  if (reg_addr() == 0x4) dp.ctrl = v;
  if (reg_addr() == 0x8) dp.select = v;
}

// PIC18: campiona sul fronte di discesa, pilota su quello di salita.
struct Pic {
  uint32_t shift = 0, pc = 0, latch = 0, out = 0;
  int bits = 0, state = 0;  // 0 chiave, 1 comando, 2 dato, 3 lettura
  uint8_t cmd = 0;
} pic;

int rail_mv() {
  if (sim.hv_hw == 0) return 0;
  if (sim.hv_hw == 2) return 9000;
  return 3000 + (1023 - sim.hv_duty) * 9;
}

void pic_edge(int level) {
  if (level) {
    if (pic.state == 3) w.target = (pic.out >> (23 - pic.bits)) & 1;
    return;
  }
  if (sim.nreset && rail_mv() < 7900) return;
  pic.shift = pic.shift << 1 | (w.host_drives ? w.host_out : 0);
  pic.bits++;
  if (pic.state == 0) {
    if (pic.shift == 0x4D434850u) pic.state = 1, pic.bits = 0;
  } else if (pic.state == 1 && pic.bits == 8) {
    pic.cmd = pic.shift;
    pic.bits = 0;
    bool q43 = sim.pic_family == PIC_Q43, k40 = sim.pic_family == PIC_K40;
    if (pic.cmd == 0x80 || pic.cmd == 0x00 || (!k40 && pic.cmd == 0xC0) || (q43 && pic.cmd == 0x18)) pic.state = 2;
    if (pic.cmd == 0xFC) {
      uint16_t v = pic.pc == 0x3FFFFE ? sim.pic_id : sim.pic_mem.count(pic.pc) ? sim.pic_mem[pic.pc] : 0xFFFF;
      pic.out = (uint32_t)v << 1;
      pic.state = 3;
    }
    if (pic.cmd == 0xE0) sim.pic_mem[pic.pc] = pic.latch;
    if (pic.cmd == 0x18 && !q43) sim.pic_mem.clear();
  } else if (pic.state == 2 && pic.bits == 24) {
    uint32_t v = (pic.shift >> 1) & 0x3FFFFF;
    if (pic.cmd == 0x80) pic.pc = v;
    else pic.latch = v;
    if (pic.cmd == 0xC0) sim.pic_mem[pic.pc] = v;
    if (pic.cmd == 0x18 && v == 0x0E) sim.pic_mem.clear();
    pic.state = 1;
    pic.bits = 0;
  } else if (pic.state == 3 && pic.bits == 24) {
    pic.state = 1;
    pic.bits = 0;
    w.target = -1;
  }
}

void rising_edge() {
  if (w.jtag) {
    w.bypass = w.tdi;
    return;
  }
  int bit = w.host_out;
  switch (w.state) {
    case IDLE:
      if (w.host_drives && bit) {
        w.state = REQ;
        w.request = 1;
        w.n = 1;
      }
      break;
    case REQ:
      w.request |= bit << w.n;
      if (++w.n == 8) {
        int p = ((w.request >> 1) ^ (w.request >> 2) ^ (w.request >> 3) ^ (w.request >> 4)) & 1;
        bool ok = p == ((w.request >> 5) & 1) && !(w.request & 0x40) && (w.request & 0x80);
        if (ok) {
          w.state = TRN1;
        } else {
          sim.protocol_errors++;  // anche il line reset passa di qui
          w.state = LOCKED;
        }
      }
      break;
    case LOCKED:
      if (w.host_drives && !bit) w.state = IDLE;
      break;
    case TRN1:
      w.ack = 1;
      if (sim.waits > 0) {
        sim.waits--;
        w.ack = 2;
      } else if (sim.fault && is_ap()) {
        w.ack = 4;
      }
      w.target = w.ack & 1;
      w.n = 0;
      w.state = ACK;
      break;
    case ACK:
      if (++w.n < 3) {
        w.target = (w.ack >> w.n) & 1;
      } else if (w.ack != 1) {
        w.target = -1;
        w.state = TRN_END;
      } else if (is_read()) {
        uint32_t v = read_value();
        w.data = v | (uint64_t)parity32(v) << 32;
        w.n = 0;
        w.target = w.data & 1;
        w.state = RDATA;
      } else {
        w.target = -1;
        w.state = TRN2;
      }
      break;
    case RDATA:
      if (++w.n < 33) {
        w.target = (w.data >> w.n) & 1;
      } else {
        w.target = -1;
        w.state = TRN_END;
      }
      break;
    case TRN_END: w.state = IDLE; break;
    case TRN2:
      w.data = 0;
      w.n = 0;
      w.state = WDATA;
      break;
    case WDATA:
      w.data |= (uint64_t)bit << w.n;
      if (++w.n == 33) {
        uint32_t v = (uint32_t)w.data;
        if ((int)(w.data >> 32) == parity32(v))
          write_value(v);
        else
          sim.protocol_errors++;
        w.state = IDLE;
      }
      break;
  }
}

}  // namespace

void sim_reset() {
  sim = Sim();
  w = Wire();
  dp = Dp();
  core = Core();
}

void io_set_clock(uint32_t) {}
void io_clk(int level) {
  if (sim.pic) {
    if (level != w.clk) pic_edge(level);
  } else if (level && !w.clk) {
    rising_edge();
  }
  w.clk = level;
}
void io_dio_out(int level) { w.host_out = level; }
void io_dio_dir(bool output) { w.host_drives = output; }
int io_dio_in() { return w.host_drives ? w.host_out : w.target >= 0 ? w.target : 1; }
void io_tdi(int level) { w.tdi = level; }
int io_tdo() { return w.jtag ? w.bypass : 1; }
void io_hv_pwm(int duty) { sim.hv_duty = duty; }
int io_hv_mv() { return rail_mv(); }
void io_nreset(int level) {
  if (!level && sim.nreset) pic = Pic();
  if (level && !sim.nreset) {
    if (rail_mv() > sim.hv_peak) sim.hv_peak = rail_mv();
    if (rail_mv() >= 7900) pic = Pic(), pic.state = 1;  // ingresso HVP
  }
  sim.nreset = level;
}
void io_ntrst(int) {}
int io_nreset_read() { return sim.nreset; }
int io_ntrst_read() { return 1; }
uint32_t io_micros() {
  using namespace std::chrono;
  return (uint32_t)duration_cast<microseconds>(steady_clock::now().time_since_epoch()).count();
}
void io_off() {
  sim.nreset = 1;  // il pull-up rilascia MCLR
  w.state = IDLE;
  w.target = -1;
}
void io_setup(bool jtag) {
  sim.nreset = 1;
  w.jtag = jtag;
  w.state = IDLE;
  w.host_drives = 1;
  w.host_out = 1;
  w.clk = 1;
  w.target = -1;
}
