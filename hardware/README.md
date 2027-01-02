# Scheda portamoduli

`probe.kicad_pro` (KiCad 10), `schema.pdf`, `pcb.png`. Due uscite: J5 SWD/JTAG e J6 PICkit.
ERC e DRC a zero. **Non prodotta né provata.**

| Connettore | Piedini |
|---|---|
| J5 SWD | 1 VTref, 2 SWCLK, 3 GND, 4 SWDIO, 5 NRST, 6 SWO, 7 TDI, 8 TDO |
| J6 PICkit | 1 MCLR, 2 VDD, 3 GND, 4 PGD, 5 PGC, 6 libero |

- **JP2** sceglie da chi prendere VDD del target: 1-2 dallo SWD, 2-3 dal PICkit.
- **JP1** solo per la taratura dello step-up (vedi `../docs/hardware.md`).
- **MT3608** sta fuori dalle strip: si collega con fili a J9 (ingresso), J10 (uscita) e J11 (piedino FB del chip).

## Da controllare prima di ordinare il PCB

Queste misure e piedinature sono presunte (della HW-221 è confermato l'ordine dei piedini):

| Modulo | Supposto |
|---|---|
| ESP32-S3 DevKitC-1 | due file da 22, distanti 22,86 mm (alcuni cloni 25,4) |
| HW-221 (J3, J4) | file da 10 distanti 12,7 mm (stimati da una foto, col chip come riferimento); lato A: VA, A1-A8, OE; lato B: VB, B1-B8, GND |
| BSS138 (J7, J8) | file da 6 distanti 10,16 mm; LV1, LV2, LV, GND, LV3, LV4 e lo stesso per HV |
