// Accesso ai pin. Sul PC (test) è sostituito da un target simulato.
#pragma once
#include <stdint.h>

#ifdef PROBE_HOST
#include "probe_io_host.h"
#else
#include "probe_io_esp32.h"
#endif
