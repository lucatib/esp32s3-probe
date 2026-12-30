// Target simulato: SW-DP con una piccola AHB-AP, oppure un registro di
// bypass JTAG.
#pragma once
#include <stdint.h>

#include <map>
#include "pic18.h"

struct Sim {
  int waits = 0;       // quante richieste rispondono WAIT
  bool fault = false;  // le richieste AP rispondono FAULT
  uint32_t mem[64] = {0};
  int nreset = 1;
  int protocol_errors = 0;
  bool cortex = false;  // Cortex-M3 con flash stile GD32F103
  uint32_t pdid = 0;    // != 0: Cortex-M0 con flash stile Nuvoton
  std::map<uint32_t, uint8_t> bytes;
  uint32_t regs[19] = {0};
  bool halted = false;
  int flash_errors = 0;  // scritture su flash senza PG o su celle non cancellate
  int hv_hw = 1;    // 1 = step-up comandabile, 0 = assente, 2 = fisso a 9 V
  int hv_duty = 1023;
  int hv_peak = 0;  // tensione massima arrivata su MCLR
  bool pic = false;  // al posto del target ARM c'è un PIC18
  PicFamily pic_family = PIC_K40;
  uint16_t pic_id = 0x6980;
  std::map<uint32_t, uint16_t> pic_mem;
};
extern Sim sim;
void sim_reset();
