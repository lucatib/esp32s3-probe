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
- **Con GPIO15 rilasciato MCLR segue l'uscita dello step-up.**

## Alta tensione: MT3608 comandato dall'S3

Alimentare l'MT3608 da VDD del target (a PWM massimo l'uscita è circa VDD - 0,3 V).

```
GPIO8 ──┬── 1k ──┬── 10k ── FB (piedino 3 del chip MT3608)
        │        │
       10k      1µF
        │        │
      3V3 S3    GND

OUT+ ── 100k ──┬── GPIO9
               ├── 33k ── GND
               └── 100nF ── GND
OUT+ ── HV del modulo BSS138
```

Il 10k verso 3V3 tiene bassa l'uscita finché il firmware non parte.

**Taratura, con MCLR scollegato dal target:** mettere il punto tra 1k e 10k a GND
(ponticello sul condensatore), regolare il trimmer a 9,0 V, togliere il ponticello.
Senza ponticello e con l'S3 acceso l'uscita deve scendere verso VDD. Se resta
sopra 3,6 V con VDD a 3,3 V, ridurre il 10k verso FB.

- Collegare MCLR al target solo con la sonda alimentata: a S3 spento l'uscita
  torna al valore del trimmer.
- Il PWM agisce al contrario: più duty, meno tensione.

## Firmware

LVP di default, senza step-up. Con "Alta tensione" nella pagina web il firmware
alza l'uscita fino a 8,5 V leggendo GPIO9, porta lì MCLR e alla fine la riabbassa.
Si ferma con un errore se la tensione non arriva o non è comandabile.

Valori e sequenza HVP (soglie 8,5 e 9 V in `src/pic18.h`) sono da controllare sul
datasheet del PIC usato. Niente è provato su hardware.
