#pragma once
#include <Arduino.h>
#include <soc/gpio_reg.h>
#include <xtensa/hal.h>

#include "config.h"

static_assert(PIN_SWCLK < 32 && PIN_SWDIO < 32 && PIN_TDI < 32 && PIN_TDO < 32,
              "i pin di debug devono essere < 32");

inline uint32_t g_half_cycles = 0;

inline void io_set_clock(uint32_t hz) {
  if (hz == 0) hz = DEFAULT_CLOCK_HZ;
  if (hz < 1000) hz = 1000;  // un clock assurdo dalla rete bloccherebbe il loop
  g_half_cycles = getCpuFrequencyMhz() * 1000000u / hz / 2;
}

inline void io_delay() {
  uint32_t start = xthal_get_ccount();
  while (xthal_get_ccount() - start < g_half_cycles) {
  }
}

inline void io_write(int pin, int level) {
  REG_WRITE(level ? GPIO_OUT_W1TS_REG : GPIO_OUT_W1TC_REG, 1u << pin);
}
inline int io_read(int pin) { return (REG_READ(GPIO_IN_REG) >> pin) & 1; }

inline void io_clk(int level) { io_write(PIN_SWCLK, level); }
inline void io_dio_out(int level) { io_write(PIN_SWDIO, level); }
inline int io_dio_in() { return io_read(PIN_SWDIO); }
inline void io_dio_dir(bool output) {
  REG_WRITE(output ? GPIO_ENABLE_W1TS_REG : GPIO_ENABLE_W1TC_REG, 1u << PIN_SWDIO);
}
inline void io_tdi(int level) { io_write(PIN_TDI, level); }
inline int io_tdo() { return io_read(PIN_TDO); }

// Reset in open drain: 0 tira giù, 1 rilascia.
inline void io_nreset(int level) { digitalWrite(PIN_NRESET, level); }
inline void io_ntrst(int level) { digitalWrite(PIN_NTRST, level); }
inline int io_nreset_read() { return digitalRead(PIN_NRESET); }
inline int io_ntrst_read() { return digitalRead(PIN_NTRST); }

inline void io_delay_us(uint32_t us) { delayMicroseconds(us); }
inline uint32_t io_micros() { return micros(); }

// Step-up di MCLR: PWM a 10 bit e lettura dell'uscita.
inline void io_hv_pwm(int duty) { ledcWrite(0, duty); }
inline int io_hv_mv() { return analogReadMilliVolts(PIN_HV_SENSE) * 133 / 33; }
inline void io_hv_init() {
  ledcSetup(0, 78000, 10);
  ledcAttachPin(PIN_HV_PWM, 0);
  io_hv_pwm(1023);  // tensione minima
}

// Tutti i pin in alta impedenza.
inline void io_off() {
  const int pins[] = {PIN_SWCLK, PIN_SWDIO, PIN_TDI, PIN_TDO, PIN_NRESET, PIN_NTRST};
  for (int pin : pins) pinMode(pin, INPUT);
}

inline void io_setup(bool jtag) {
  io_off();
  io_write(PIN_SWCLK, 1);
  io_write(PIN_SWDIO, 1);
  pinMode(PIN_SWCLK, OUTPUT);
  pinMode(PIN_SWDIO, OUTPUT);
  pinMode(PIN_SWDIO, OUTPUT | PULLUP);
  pinMode(PIN_TDO, INPUT_PULLUP);
  if (jtag) {
    io_write(PIN_TDI, 1);
    pinMode(PIN_TDI, OUTPUT);
  }
  digitalWrite(PIN_NRESET, HIGH);
  pinMode(PIN_NRESET, OUTPUT_OPEN_DRAIN | PULLUP);
  digitalWrite(PIN_NTRST, HIGH);
  pinMode(PIN_NTRST, OUTPUT_OPEN_DRAIN | PULLUP);
}
