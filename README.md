# ESP32-S3 Probe

Sonda di debug Wi-Fi su ESP32-S3 (DevKitC-1), per OpenOCD + GDB. **Non ancora provata su hardware.** Il modo J-Link è verificato con OpenOCD 0.11 contro un target simulato; il modo CMSIS-DAP solo con le prove in `host_test`.

| Porta | Servizio |
|---|---|
| TCP 4441 | CMSIS-DAP (SWD completo, JTAG a sequenze) |
| TCP/UDP 19020 | protocollo J-Link di libjaylink (SWD, JTAG, SWO) |
| TCP 4442 | SWO grezzo a 2 Mbaud |

Un client di debug alla volta. Nessuna autenticazione: solo reti fidate.

## Collegamenti

| GPIO | Segnale |
|---|---|
| 4 | SWCLK / TCK |
| 5 | SWDIO / TMS |
| 6 | TDI |
| 7 | TDO |
| 15 | nRESET |
| 16 | nTRST |
| 17 | SWO (ingresso) |

Pin, VTref e velocità si cambiano in `include/config.h`.

Traslatori a MOSFET (BSS138 con pull-up 10k): fronti lenti, partire da `adapter speed 500` e salire. TXS0108E: VCCA deve essere ≤ VCCB (VCCA 1,2–3,6 V), quindi con l'S3 a 3,3 V non copre insieme target a 1,8 V e a 5 V; con cavetti lunghi può oscillare.

## Programmare un PIC18F (Q43/Q83/Q84, Q10 o K40, LVP)

Aprire `http://<IP della sonda>/`, scegliere la serie (preselezionata: Q10) e caricare il file `.hex`. La EEPROM presente nel HEX viene scritta; un HEX con sola EEPROM non cancella il chip. "Leggi EEPROM" scarica i 1024 byte come HEX. Collegamenti: PGC = GPIO 4, PGD = GPIO 5, MCLR = GPIO 15, GND; il PIC va alimentato a parte.

Seguono le specifiche Microchip DS40002137D (Q83/84), DS40001874H (Q10) e DS40001822A (K40); per i Q43 si assume lo stesso protocollo dei Q83/84. Tutto **è provato solo contro un PIC simulato**: provare prima con un chip sacrificabile. Serve LVP attivo e VDD sufficiente per il bulk erase (sopra la soglia di brown-out, circa 2,85 V). PIC18F più vecchi non supportati.

## Uso

```powershell
pio run -t upload -t monitor
```

Wi-Fi: copiare `include/secrets.h.example` in `include/secrets.h`. Senza credenziali la sonda crea la rete `esp32s3-probe` (password `cambiami123`), IP 192.168.4.1.

```powershell
openocd -f openocd/cmsis-dap-tcp.cfg -f target/stm32f1x.cfg
```

```powershell
arm-none-eabi-gdb firmware.elf -ex "target extended-remote :3333"
```

`cmsis-dap-tcp.cfg` richiede un OpenOCD recente; `jlink-tcp.cfg` usa il driver `jlink`: serve solo il seriale della sonda, l'indirizzo lo trova da sé.

## GDB diretto (senza OpenOCD)

```
arm-none-eabi-gdb firmware.elf -ex "target extended-remote 192.168.4.1:3333" -ex load
```

La sonda riconosce da sola il chip in SWD:

| Chip | Flash | Breakpoint hardware |
|---|---|---|
| GD32F103 / STM32F103 | programmabile | 6 |
| Nuvoton NUC131 | programmabile (solo APROM) | 4 |

`monitor info` mostra il chip riconosciuto, `monitor reset` riavvia e ferma, `monitor erase` cancella la flash.
Watchpoint hardware non gestiti. Un chip con la flash protetta non si legge: la sonda non fa il
"chip erase", che cancellerebbe il firmware originale. Provato con gdb 15.1 su target simulato, non su chip veri.

## Dump della flash

Senza `load`: ci si collega, si copia e ci si stacca. Il chip si ferma durante la lettura e poi riparte.

```
# GD32F103CBT6 (128 KB)
arm-none-eabi-gdb -batch -ex "target extended-remote 192.168.4.1:3333" -ex "monitor info" \
  -ex "dump binary memory flash.bin 0x08000000 0x08020000" -ex detach

# NUC131 (64 KB; con 32 KB finire a 0x8000): APROM, bootloader e configurazione
arm-none-eabi-gdb -batch -ex "target extended-remote 192.168.4.1:3333" -ex "monitor info" \
  -ex "dump binary memory aprom.bin 0x0 0x10000" \
  -ex "dump binary memory ldrom.bin 0x100000 0x101000" \
  -ex "dump binary memory config.bin 0x300000 0x300008" -ex detach
```

Se la flash è protetta il dump non è valido (errore, oppure tutti 0xFF o 0x00): controllare il file.

## Prove sul PC

```powershell
powershell -ExecutionPolicy Bypass -File host_test/run.ps1
# su Linux o macOS: sh host_test/run.sh
```

Richiede MSYS2 ucrt64 (`-Msys` per il percorso). Simulano il target: non sostituiscono la prova su scheda.

## Limiti

- J-Link: compatibilità pensata per libjaylink/OpenOCD. Il software SEGGER non è un obiettivo.
- SWO non disponibile via CMSIS-DAP TCP (OpenOCD non lo prevede): usare la porta 4442 o il modo J-Link.
- Niente trace parallelo ETM. Debug dei PIC non previsto.

## Licenza

Apache-2.0. Nel repository non ci sono file di terzi.

- `src/dap.cpp`: la logica dei trasferimenti ricalca il firmware di riferimento CMSIS-DAP di Arm (stessa licenza).
- `src/jlink.cpp`: protocollo ricavato dai sorgenti di libjaylink (GPL), senza copiarne il codice.
- Il binario compilato include Arduino-ESP32 (LGPL-2.1) ed ESP-IDF (Apache-2.0): conta se si distribuisce il `.bin`.
