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
  bool pic = false;  // al posto del target ARM c'è un PIC18
  PicFamily pic_family = PIC_K40;
  uint16_t pic_id = 0x6980;
  std::map<uint32_t, uint16_t> pic_mem;
};
extern Sim sim;
void sim_reset();
