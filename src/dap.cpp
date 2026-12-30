#include "dap.h"

#include <string.h>

#include "wire.h"

namespace {

enum Port : uint8_t { PORT_OFF = 0, PORT_SWD = 1, PORT_JTAG = 2 };

enum : uint8_t {
  REQ_APNDP = 0x01,
  REQ_RNW = 0x02,
  REQ_MATCH_VALUE = 0x10,
  REQ_MATCH_MASK = 0x20,
  RSP_MISMATCH = 0x10,
  DP_RDBUFF_READ = 0x0C | REQ_RNW,
};

struct State {
  Port port = PORT_OFF;
  SwdConfig swd;
  uint16_t wait_retry = 100;
  uint16_t match_retry = 0;
  uint32_t match_mask = 0;
  const char *serial = "0";
} st;

// Lettura con controllo dei limiti: i pacchetti arrivano dalla rete.
struct Reader {
  const uint8_t *p, *end;
  bool ok = true;
  const uint8_t *bytes(size_t n) {
    if (!ok || (size_t)(end - p) < n) {
      ok = false;
      return nullptr;
    }
    const uint8_t *r = p;
    p += n;
    return r;
  }
  uint8_t u8() {
    const uint8_t *b = bytes(1);
    return b ? b[0] : 0;
  }
  uint16_t u16() {
    const uint8_t *b = bytes(2);
    return b ? (uint16_t)(b[0] | b[1] << 8) : 0;
  }
  uint32_t u32() {
    const uint8_t *b = bytes(4);
    return b ? (uint32_t)b[0] | (uint32_t)b[1] << 8 | (uint32_t)b[2] << 16 | (uint32_t)b[3] << 24 : 0;
  }
};

struct Writer {
  uint8_t *buf;
  size_t cap, len = 0;
  bool ok = true;
  uint8_t *reserve(size_t n) {
    if (!ok || cap - len < n) {
      ok = false;
      return nullptr;
    }
    uint8_t *r = buf + len;
    memset(r, 0, n);
    len += n;
    return r;
  }
  void u8(uint8_t v) {
    if (uint8_t *b = reserve(1)) b[0] = v;
  }
  void u32(uint32_t v) {
    if (uint8_t *b = reserve(4))
      for (int i = 0; i < 4; i++) b[i] = v >> (8 * i);
  }
};

uint8_t xfer(uint8_t request, uint32_t *data) {
  uint32_t retry = st.wait_retry;
  uint8_t ack;
  do {
    ack = swd_transfer(st.swd, request & 0x0F, data);
  } while (ack == ACK_WAIT && retry--);
  return ack;
}

void info(Reader &in, Writer &out) {
  uint8_t id = in.u8();
  const char *s = nullptr;
  switch (id) {
    case 0x01: s = "DIY"; break;
    case 0x02: s = "ESP32-S3 CMSIS-DAP"; break;
    case 0x03: s = st.serial; break;
    case 0x04: s = "2.1.2"; break;
    case 0x09: s = "0.1.0"; break;
    case 0xF0:  // capacità: SWD e JTAG
      out.u8(1);
      out.u8(0x03);
      return;
    case 0xFE:
      out.u8(1);
      out.u8(1);
      return;
    case 0xFF:
      out.u8(2);
      out.u8(DAP_PACKET_SIZE & 0xFF);
      out.u8(DAP_PACKET_SIZE >> 8);
      return;
    default: out.u8(0); return;
  }
  size_t n = strlen(s) + 1;
  out.u8(n);
  if (uint8_t *b = out.reserve(n)) memcpy(b, s, n);
}

// DAP_Transfer: le letture AP sono "posted", il dato arriva alla lettura dopo.
void transfer(Reader &in, Writer &out) {
  in.u8();  // indice DAP
  uint8_t count = in.u8();
  uint8_t *head = out.reserve(2);
  uint8_t done = 0, ack = 0;
  bool post_read = false, check_write = false;
  uint32_t data = 0;
  int i = 0;

  if (st.port == PORT_SWD) {
    for (; i < count && in.ok; i++) {
      uint8_t request = in.u8();
      if (request & REQ_RNW) {
        if (post_read) {
          if ((request & (REQ_APNDP | REQ_MATCH_VALUE)) == REQ_APNDP) {
            ack = xfer(request, &data);
          } else {
            ack = xfer(DP_RDBUFF_READ, &data);
            post_read = false;
          }
          if (ack != ACK_OK) break;
          out.u32(data);
        }
        if (request & REQ_MATCH_VALUE) {
          uint32_t match = in.u32();
          uint16_t retry = st.match_retry;
          if (request & REQ_APNDP) {
            ack = xfer(request, nullptr);
            if (ack != ACK_OK) break;
          }
          do {
            ack = xfer(request, &data);
            if (ack != ACK_OK) break;
          } while ((data & st.match_mask) != match && retry--);
          if (ack == ACK_OK && (data & st.match_mask) != match) ack |= RSP_MISMATCH;
          if (ack != ACK_OK) break;
        } else if (request & REQ_APNDP) {
          if (!post_read) {
            ack = xfer(request, nullptr);
            if (ack != ACK_OK) break;
            post_read = true;
          }
        } else {
          ack = xfer(request, &data);
          if (ack != ACK_OK) break;
          out.u32(data);
        }
        check_write = false;
      } else {
        if (post_read) {
          ack = xfer(DP_RDBUFF_READ, &data);
          if (ack != ACK_OK) break;
          out.u32(data);
          post_read = false;
        }
        data = in.u32();
        if (request & REQ_MATCH_MASK) {
          st.match_mask = data;
          ack = ACK_OK;
        } else {
          ack = xfer(request, &data);
          if (ack != ACK_OK) break;
          check_write = true;
        }
      }
      done++;
    }
    if (i < count) i++;  // la richiesta interrotta è già stata consumata
  }
  // Consuma le richieste non eseguite (serve a DAP_ExecuteCommands).
  for (; i < count && in.ok; i++) {
    uint8_t request = in.u8();
    if (!(request & REQ_RNW) || (request & REQ_MATCH_VALUE)) in.u32();
  }
  if (ack == ACK_OK) {
    if (post_read) {
      ack = xfer(DP_RDBUFF_READ, &data);
      if (ack == ACK_OK) out.u32(data);
    } else if (check_write) {
      ack = xfer(DP_RDBUFF_READ, nullptr);
    }
  }
  if (head) {
    head[0] = done;
    head[1] = ack;
  }
}

void transfer_block(Reader &in, Writer &out) {
  in.u8();  // indice DAP
  uint16_t count = in.u16();
  uint8_t request = in.u8();
  const bool read = request & REQ_RNW;
  const uint8_t *wdata = read ? nullptr : in.bytes((size_t)count * 4);
  uint8_t *head = out.reserve(3);
  uint16_t done = 0;
  uint8_t ack = 0;
  uint32_t data = 0;

  if (st.port == PORT_SWD && in.ok && count) {
    if (read) {
      ack = ACK_OK;
      if (request & REQ_APNDP) ack = xfer(request, nullptr);
      for (; ack == ACK_OK && done < count; done++) {
        uint8_t r = request;
        if (done == count - 1 && (request & REQ_APNDP)) r = DP_RDBUFF_READ;
        ack = xfer(r, &data);
        if (ack != ACK_OK) break;
        out.u32(data);
      }
    } else {
      Reader w{wdata, wdata + (size_t)count * 4};
      for (; done < count; done++) {
        data = w.u32();
        ack = xfer(request, &data);
        if (ack != ACK_OK) break;
      }
      if (ack == ACK_OK) ack = xfer(DP_RDBUFF_READ, nullptr);
    }
  }
  if (head) {
    head[0] = done & 0xFF;
    head[1] = done >> 8;
    head[2] = ack;
  }
}

void swj_pins(Reader &in, Writer &out) {
  uint8_t value = in.u8();
  uint8_t select = in.u8();
  uint32_t wait = in.u32();
  if (!in.ok) return;
  if (st.port != PORT_OFF) {
    if (select & 0x01) io_clk(value & 1);
    if (select & 0x02) io_dio_out((value >> 1) & 1);
    if (select & 0x04 && st.port == PORT_JTAG) io_tdi((value >> 2) & 1);
    if (select & 0x20) io_ntrst((value >> 5) & 1);
    if (select & 0x80) io_nreset((value >> 7) & 1);
    if (wait > 3000000) wait = 3000000;
    uint32_t start = io_micros();
    while (wait && io_micros() - start < wait) {
      // Attende che i reset in open drain raggiungano il livello richiesto.
      if ((select & 0x80) && io_nreset_read() != ((value >> 7) & 1)) continue;
      if ((select & 0x20) && io_ntrst_read() != ((value >> 5) & 1)) continue;
      break;
    }
    out.u8((io_dio_in() << 1) | (io_tdo() << 3) | (io_ntrst_read() << 5) | (io_nreset_read() << 7));
  } else {
    out.u8(0);
  }
}

void swj_sequence(Reader &in, Writer &out) {
  uint32_t bits = in.u8();
  if (bits == 0) bits = 256;
  const uint8_t *data = in.bytes((bits + 7) / 8);
  if (!data || st.port == PORT_OFF) {
    out.u8(0xFF);
    return;
  }
  io_dio_dir(true);
  for (uint32_t i = 0; i < bits; i++) swd_write_bit((data[i / 8] >> (i % 8)) & 1);
  out.u8(0);
}

void swd_sequence(Reader &in, Writer &out) {
  uint8_t sequences = in.u8();
  uint8_t *status = out.reserve(1);
  for (int s = 0; s < sequences && in.ok; s++) {
    uint8_t inf = in.u8();
    uint32_t bits = inf & 0x3F;
    if (bits == 0) bits = 64;
    size_t n = (bits + 7) / 8;
    if (inf & 0x80) {
      uint8_t *cap = out.reserve(n);
      if (!cap || st.port != PORT_SWD) continue;
      io_dio_dir(false);
      for (uint32_t i = 0; i < bits; i++) cap[i / 8] |= swd_read_bit() << (i % 8);
    } else {
      const uint8_t *data = in.bytes(n);
      if (!data || st.port != PORT_SWD) continue;
      io_dio_dir(true);
      for (uint32_t i = 0; i < bits; i++) swd_write_bit((data[i / 8] >> (i % 8)) & 1);
    }
  }
  if (st.port == PORT_SWD) io_dio_dir(true);
  if (status) *status = st.port == PORT_SWD ? 0 : 0xFF;
}

void jtag_sequence(Reader &in, Writer &out) {
  uint8_t sequences = in.u8();
  uint8_t *status = out.reserve(1);
  for (int s = 0; s < sequences && in.ok; s++) {
    uint8_t inf = in.u8();
    uint32_t bits = inf & 0x3F;
    if (bits == 0) bits = 64;
    size_t n = (bits + 7) / 8;
    const uint8_t *tdi = in.bytes(n);
    uint8_t *tdo = (inf & 0x80) ? out.reserve(n) : nullptr;
    if (!tdi || st.port != PORT_JTAG) continue;
    for (uint32_t i = 0; i < bits; i++) {
      int bit = jtag_bit((inf >> 6) & 1, (tdi[i / 8] >> (i % 8)) & 1);
      if (tdo) tdo[i / 8] |= bit << (i % 8);
    }
  }
  if (status) *status = st.port == PORT_JTAG ? 0 : 0xFF;
}

// false = comando sconosciuto o troncato: si smette di interpretare il pacchetto.
bool execute(Reader &in, Writer &out, int depth) {
  uint8_t cmd = in.u8();
  if (!in.ok) return false;
  if (cmd == 0x07) return true;  // TransferAbort: nessuna risposta
  out.u8(cmd);
  if (!out.ok) return false;
  switch (cmd) {
    case 0x00: info(in, out); break;
    case 0x01:  // HostStatus
      in.u8();
      in.u8();
      out.u8(0);
      break;
    case 0x02: {  // Connect
      uint8_t port = in.u8();
      st.port = port == PORT_JTAG ? PORT_JTAG : PORT_SWD;
      io_setup(st.port == PORT_JTAG);
      out.u8(st.port);
      break;
    }
    case 0x03:
      st.port = PORT_OFF;
      io_off();
      out.u8(0);
      break;
    case 0x04:  // TransferConfigure
      st.swd.idle_cycles = in.u8();
      st.wait_retry = in.u16();
      st.match_retry = in.u16();
      out.u8(0);
      break;
    case 0x05: transfer(in, out); break;
    case 0x06: transfer_block(in, out); break;
    case 0x08: {  // WriteABORT
      in.u8();
      uint32_t value = in.u32();
      bool ok = in.ok && st.port == PORT_SWD;
      if (ok) swd_transfer(st.swd, 0x00, &value);
      out.u8(ok ? 0 : 0xFF);
      break;
    }
    case 0x09: io_delay_us(in.u16()); out.u8(0); break;
    case 0x0A:  // ResetTarget: nessuna sequenza specifica del dispositivo
      out.u8(0);
      out.u8(0);
      break;
    case 0x10: swj_pins(in, out); break;
    case 0x11: {  // SWJ_Clock
      uint32_t hz = in.u32();
      if (in.ok && hz) io_set_clock(hz);
      out.u8(in.ok && hz ? 0 : 0xFF);
      break;
    }
    case 0x12: swj_sequence(in, out); break;
    case 0x13: {  // SWD_Configure
      uint8_t v = in.u8();
      st.swd.turnaround = (v & 0x03) + 1;
      st.swd.data_phase = v & 0x04;
      out.u8(0);
      break;
    }
    case 0x14: jtag_sequence(in, out); break;
    case 0x15: {  // JTAG_Configure
      uint8_t n = in.u8();
      in.bytes(n);
      out.u8(0);
      break;
    }
    case 0x1D: swd_sequence(in, out); break;
    case 0x7E:  // QueueCommands
    case 0x7F: {  // ExecuteCommands
      if (depth) return false;
      out.buf[out.len - 1] = 0x7F;
      uint8_t n = in.u8();
      out.u8(n);
      for (int i = 0; i < n; i++)
        if (!execute(in, out, depth + 1)) return false;
      break;
    }
    default:
      out.buf[out.len - 1] = 0xFF;
      return false;
  }
  return in.ok && out.ok;
}

}  // namespace

void dap_reset(const char *serial) {
  st = State();
  st.serial = serial;
  io_set_clock(0);
}

size_t dap_process(const uint8_t *req, size_t len, uint8_t *resp, size_t cap) {
  Reader in{req, req + len};
  Writer out{resp, cap};
  if (!execute(in, out, 0) && (!in.ok || !out.ok)) {
    if (cap == 0) return 0;
    resp[0] = 0xFF;
    return 1;
  }
  return out.len;
}
