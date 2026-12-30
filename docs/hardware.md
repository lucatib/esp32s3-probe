# Hardware verso il target

Target a 3,3 V o 5 V. Schema non ancora provato su scheda.

## Segnali dati: TXS0108E

VA = 3,3 V dell'S3, VB = VDD del target, OE su VA, masse in comune.
ICSP: GPIO4 → PGC, GPIO5 → PGD. SWD: GPIO4 → SWCLK, GPIO5 → SWDIO.

## MCLR: modulo BSS138 dedicato

GPIO15 → lato LV. LV = 3,3 V, HV = uscita dello step-up, lato HV → MCLR.

- **Modulo solo per MCLR.** HV è comune a tutti i canali: con PGC o PGD sullo
  stesso modulo, quei pin salirebbero alla tensione di programmazione.
- **Pull-up.** Il pull-up da 10k del modulo contro un 10k del target verso 5 V
  porta MCLR a soli 7 V. Aggiungere 1k tra il canale HV e HV (circa 8,7 V).
- **All'accensione MCLR è alto**, quindi alla tensione dello step-up.

## Alta tensione: modulo MT3608

Regolare il trimmer con il multimetro a 8,5–9 V **prima** di collegarlo
(valore da controllare sul datasheet del PIC usato).

Con uscita fissa MCLR alto è sempre a 9 V: per far girare il PIC va scollegato.
Per comandare la tensione dall'S3 serve una modifica al piedino FB del modulo
(non progettata). Un boost non scende sotto la sua tensione di ingresso.

## Firmware

Oggi fa solo la programmazione in bassa tensione (LVP), che non richiede lo
step-up. La sequenza in alta tensione non è implementata.
