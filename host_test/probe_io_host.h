// Stessa interfaccia di probe_io_esp32.h, implementata dal target simulato.
#pragma once

void io_set_clock(uint32_t hz);
inline void io_delay() {}
void io_clk(int level);
void io_dio_out(int level);
void io_dio_dir(bool output);
int io_dio_in();
void io_tdi(int level);
int io_tdo();
void io_nreset(int level);
void io_ntrst(int level);
int io_nreset_read();
int io_ntrst_read();
inline void io_delay_us(uint32_t) {}
uint32_t io_micros();
void io_hv_pwm(int duty);
int io_hv_mv();
void io_off();
void io_setup(bool jtag);
