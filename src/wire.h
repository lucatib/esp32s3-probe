// Motore SWD/JTAG a bit-bang, comune a CMSIS-DAP e protocollo J-Link.
#pragma once
#include "probe_io.h"

enum : uint8_t { ACK_OK = 1, ACK_WAIT = 2, ACK_FAULT = 4, ACK_ERROR = 8 };

struct SwdConfig {
  uint8_t turnaround = 1;
  bool data_phase = false;
  uint8_t idle_cycles = 0;
};

inline void wire_cycle() {
  io_clk(0);
  io_delay();
  io_clk(1);
  io_delay();
}

inline void swd_write_bit(int bit) {
  io_dio_out(bit);
  wire_cycle();
}

inline int swd_read_bit() {
  io_clk(0);
  io_delay();
  int bit = io_dio_in();
  io_clk(1);
  io_delay();
  return bit;
}

// Un ciclo di JTAG: restituisce TDO campionato prima del fronte di salita.
inline int jtag_bit(int tms, int tdi) {
  io_dio_out(tms);
  io_tdi(tdi);
  io_clk(0);
  io_delay();
  int tdo = io_tdo();
  io_clk(1);
  io_delay();
  return tdo;
}

// Un ciclo di SWD con direzione esplicita (formato J-Link). Il campione va
// preso dopo il fronte di salita: OpenOCD si aspetta l'ACK già nel ciclo di
// turnaround.
inline int swd_raw_bit(int output, int out) {
  if (output) {
    io_dio_out(out);
    io_dio_dir(true);
  } else {
    io_dio_dir(false);
  }
  wire_cycle();
  return io_dio_in();
}

// request: bit0 APnDP, bit1 RnW, bit2 A2, bit3 A3 (come in CMSIS-DAP).
inline uint8_t swd_transfer(const SwdConfig &cfg, uint8_t request, uint32_t *data) {
  const bool read = request & 2;
  int parity = 0;
  io_dio_dir(true);
  swd_write_bit(1);  // start
  for (int i = 0; i < 4; i++) {
    int bit = (request >> i) & 1;
    parity ^= bit;
    swd_write_bit(bit);
  }
  swd_write_bit(parity);
  swd_write_bit(0);  // stop
  swd_write_bit(1);  // park

  io_dio_dir(false);
  for (int i = 0; i < cfg.turnaround; i++) wire_cycle();
  uint8_t ack = 0;
  for (int i = 0; i < 3; i++) ack |= swd_read_bit() << i;

  if (ack == ACK_OK) {
    if (read) {
      uint32_t value = 0;
      int p = 0;
      for (int i = 0; i < 32; i++) {
        int bit = swd_read_bit();
        p ^= bit;
        value |= (uint32_t)bit << i;
      }
      if (swd_read_bit() != p) ack = ACK_ERROR;
      if (data) *data = value;
      for (int i = 0; i < cfg.turnaround; i++) wire_cycle();
      io_dio_dir(true);
    } else {
      for (int i = 0; i < cfg.turnaround; i++) wire_cycle();
      io_dio_dir(true);
      uint32_t value = data ? *data : 0;
      int p = 0;
      for (int i = 0; i < 32; i++) {
        int bit = (value >> i) & 1;
        p ^= bit;
        swd_write_bit(bit);
      }
      swd_write_bit(p);
    }
    if (cfg.idle_cycles) {
      io_dio_out(0);
      for (int i = 0; i < cfg.idle_cycles; i++) wire_cycle();
    }
  } else if (ack == ACK_WAIT || ack == ACK_FAULT) {
    if (cfg.data_phase && read)
      for (int i = 0; i < 33; i++) wire_cycle();
    for (int i = 0; i < cfg.turnaround; i++) wire_cycle();
    io_dio_dir(true);
    if (cfg.data_phase && !read) {
      io_dio_out(0);
      for (int i = 0; i < 33; i++) wire_cycle();
    }
  } else {  // errore di protocollo: lascia il bus al target
    for (int i = 0; i < cfg.turnaround + 33; i++) wire_cycle();
    io_dio_dir(true);
  }
  io_dio_out(1);
  return ack;
}
