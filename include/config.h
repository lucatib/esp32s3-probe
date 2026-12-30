// Pin e rete. Tutti i GPIO del debug devono essere < 32.
#pragma once

#if __has_include("secrets.h")
#include "secrets.h"
#endif
#ifndef WIFI_SSID
#define WIFI_SSID ""  // vuoto: la sonda crea il proprio access point
#endif
#ifndef WIFI_PASSWORD
#define WIFI_PASSWORD ""
#endif
#ifndef AP_SSID
#define AP_SSID "esp32s3-probe"
#endif
#ifndef AP_PASSWORD
#define AP_PASSWORD "cambiami123"
#endif

#define PIN_SWCLK 4   // SWCLK / TCK
#define PIN_SWDIO 5   // SWDIO / TMS
#define PIN_TDI 6
#define PIN_TDO 7     // TDO
#define PIN_NRESET 15
#define PIN_NTRST 16
#define PIN_SWO 17    // UART RX dello SWO

// Step-up per l'alta tensione su MCLR (vedi docs/hardware.md).
#define PIN_HV_PWM 8    // PWM filtrato verso il piedino FB
#define PIN_HV_SENSE 9  // uscita dello step-up tramite partitore 100k / 33k

// VTref del target tramite partitore; -1 = non collegato (riporta 3300 mV).
#define PIN_VTREF -1
#define VTREF_DIVIDER 2

#define DEFAULT_CLOCK_HZ 500000  // prudente per i traslatori a MOSFET
#define SWO_RAW_BAUD 2000000     // SWO grezzo su TCP 4442

#define GDB_TCP_PORT 3333      // server GDB interno (GD32F103)
#define GDB_CLOCK_HZ 1000000
#define DAP_TCP_PORT 4441
#define SWO_TCP_PORT 4442
#define JLINK_PORT 19020  // TCP e UDP (discovery)
