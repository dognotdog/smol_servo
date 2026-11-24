# Board 2 bring-up (42BLF01 BLDC)

Bench 2026-11-24. Board 2 is on Acroname USBHub3c port 2, with a 42BLF01 BLDC motor. It has no debug probe. Board 1 (bench board, debug probe) is on port 1.

## Flash

- Board 2 was in BOOTSEL: the `RP2350` drive was mounted, and port 2 had 5.1 V and 30 mA.
- `picotool info -d`: RP2350, QFN80, chip ID 0x33fcaa4cc6fffab1, ARM, no secure boot.
- `picotool load -v -x smol_servo_rpico.uf2` (firmware 1df4faa, `DEBUG_USB_TIME_TEST` off): load and verify OK. The board started the application.
- USB: product "Pico", serial 33FCAA4CC6FFFAB1, locationID 0x122000, console on `/dev/cu.usbmodem12201`. Board 1 is serial 58F27A2B75136A06, `/dev/cu.usbmodem12101`.
- The USB CDC console works (stdio reads USB and UART). The boot log is not available over USB, because the CDC connects after the PD startup.

## USB PD

- After the flash: no contract (PD state 1, 0 mV), VBUS 5.2 V. The probable cause: the hub sent Source_Capabilities while the board was in BOOTSEL, and got no reply. The reboot from picotool does not cause a new attach. The firmware does not request the capabilities again. This is not verified.
- A VBUS off/on of port 2 (BrainStem `setPowerEnabled`, 2 s off) gave a contract on board 2: PDO 3, 15 V 3 A.
- At the same time, board 1 changed from 20 V to 15 V, and it rebooted (uptime 192 s after the change). With two sinks, the hub offers 20 V at 2250 mA only. The firmware then selects 15 V 3 A. The probable cause of the board 1 reboot is a new PD negotiation or a hard reset on port 1. This is not verified.
- Source capabilities with two sinks: 5 V 3 A, 9 V 3 A, 15 V 3 A, 20 V 2.25 A, PPS 5..11 V 3 A, 5..16 V 2.8 A, 5..21 V 2.1 A.

## Status (no motor current)

| Item | Board 2 | Board 1 |
|---|---|---|
| Loop state | off, zero calibration valid, TMC6200 disabled | the same |
| drv_io | all gate inputs 0, DRV_EN 0, GSTAT 0x01 (reset), GCONF 0x33 | GSTAT 0x00, GCONF 0x33 |
| GSTAT at 5 V VBUS | 0x09 (reset, uv_cp: charge pump undervoltage, expected below the TMC6200 minimum supply) | not measured |
| VBUS (ADC) | 15.04 to 15.08 V | 15.14 to 15.18 V |
| vdd (ADC) | 10.29 V | 10.24 V |
| Chip temperature | 28 C | 27 C |
| Config | defaults: isense_gain 20, bbmclks 4, drvstrength 2, motor_i_rated_ma 0 | not compared |
| Current sense table | none | /isense_cal.bin (bench board) |

## USB time (board 2)

- Mount calibration: 8 accepted of 8 reads, all 4 ticks. Intersection width 36.7 ns (board 1: 34.2 to 41.7 ns).
- XOSC versus the host frame clock: +695 ppb over 43454 frames. Filter rate 590 ppb.
- Filter: innovation RMS 28.0 ns, maximum 172 ns, no rejects. The histogram has the same two groups as board 1.
- `bus_ns32` and `bus_ns32_safe` agree with `bus_ns64` (0 ns).

## Motor id: id_auto (2026-11-24)

The user confirmed that board 2 has the TMC6200 VS/VCP rework.

Sequence: `drv_en`, `id_auto` (defaults: 64 cycles, 3..32 blocks, W 1000 and 8000 ns), `drv_dis`. VBUS 15.08 V, no current sense table. `id_auto` without `drv_en` stops with "the TMC6200 is not enabled".

- Result: 3-phase after 3 blocks (0.87 s), s 0.580 +- 0.015 (2-phase > 0.80, 3-phase < 0.70).

| Pair | d at 1 us / 8 us | Slope | L | State |
|---|---|---|---|---|
| A-B | 10.36 / 83.87 mA | 10.500 +- 0.209 mA/us | 1.436 +- 0.029 mH | closed |
| B-C | 8.68 / 72.10 mA | 9.061 +- 0.197 mA/us | 1.664 +- 0.036 mH | closed |
| C-A | 10.27 / 83.93 mA | 10.523 +- 0.219 mA/us | 1.433 +- 0.030 mH | closed |

- Wye equivalent L - M: A 0.602 mH, B 0.833 mH, C 0.830 mH.
- B-C is approx. 16 % higher than the other two pairs. A possible cause is rotor saliency at this rotor position. This is not verified: the test used one rotor position only.
- Peak pulse current approx. 84 mA. Thus the rotor probably did not turn. This is not checked.
- drv_io after `drv_en`: DRV_EN 1, GSTAT 0x00, GCONF 0x32. After `drv_dis`: DRV_EN 0, GSTAT 0x00, GCONF 0x33. No faults.

## Current sense offset table: id_cal (2026-11-24)

Sequence: `drv_en`, `id_cal` (defaults: cc 25..1225, 100 loops per cc, warm-up 10 s at cc 625), `drv_dis`, `cal_show`. All 3 terminals at the same duty, thus no motor current. VBUS 15.08 V, gain 20. The full console output is in `board2-id-cal-2026-11-24.log`.

- `/isense_cal.bin` written (2768 bytes): cc 25..1225, 76 knots, VBUS 15.08 V. The table is in use. It is valid near 15 V only: the recovery dips change with VBUS. At 20 V, do id_cal again.
- Baseline at cc 625, start and end of the sweep (A0 A1 B0 B1 C0 C1): 169 158 161 166 197 196 mA, then 199 213 166 181 236 234 mA. The change is 6 to 55 mA in approx. 22 s. A probable cause is warm-up. This is not verified.
- Standard deviation of one loop, median over the sweep:

| Channel | A0 | A1 | B0 | B1 | C0 | C1 |
|---|---|---|---|---|---|---|
| sd (mA) | 99 | 79 | 31 | 29 | 28 | 29 |

- Channel A has approx. 3 times the noise of B and C, in both samples. Board 1 has a similar A noise (85 to 150 mA, 230 kHz, probably from the LT3990 buck, `amplifier-recovery.md`). Thus this is probably the same design issue, not a board 2 fault. This is not verified with a scope.
- Down minus up (hysteresis), mean over the sweep: A 13 to 14 mA, B 7 to 9 mA, C 22 mA.
- At cc 889..937, the fit error and the sd increase on the sample 1 channels (A1 B1 C1, sd up to 227 to 266 mA). Board 1 was not compared at these cc values.
- drv_io after `drv_dis`: DRV_EN 0, GSTAT 0x00. No faults.

## PD recovery fix (2026-11-24)

Reproduction on board 1 (UART), with `DEBUG_PD_BOOT_SILENT_MS` 15000 (`smol_servo_parameters.h`: the FUSB302 stays silent at boot, as with the bootrom in BOOTSEL) and a VBUS off/on of port 1:

- The startup Soft_Reset got no GoodCRC (I_RETRYFAIL). The sink sent 2 Hard Resets, 2.6 s apart. VBUS stayed at 5.10 V: the hub ignores Hard Reset when it has stopped sending Source_Capabilities. The sink then stayed at Type-C current, in WAIT_CAPS (state 1). This is the board 2 state after the first flash.

Fix 1, `smol_servo_usb_pd.c`: after the Hard Resets, on a warm boot only, the sink removes Rd from the CC pins (`fusb302_set_rd()`, Type-C detach). The source then removes VBUS, and the board starts again with a power-on.

- Warm boot: WATCHDOG REASON is not 0 (bootrom, picotool, watchdog), or WATCHDOG SCRATCH0 has a marker from the previous boot (SWD reset). A power-on clears both.
- After a power-on, the sink does not detach. Thus a 5 V port without PD cannot cause a reboot loop.
- If VBUS stays on (an other supply), the sink sets Rd again after 1 s and waits for the attach.
- `pd_req` also prints the boot type, the Hard Reset count and if the detach was done.

Fix 2, PDO selection: the search for the highest power started at PDO 1 (5 V), and a tie kept it. With the hub offers 5 V 3 A, 9 V 1.66 A, 15 V 1 A and 20 V 0.75 A (all 15 W), the sink requested 5 V. Now only PDOs of 9 V or more are candidates, and a tie goes to the higher voltage.

Tests on board 1:

| Test | Result |
|---|---|
| Warm SWD reset, the hub in the failed state | detach at 5.88 s, VBUS off for approx. 0.4 s, power-on, contract after 917 ms |
| PDO selection with the 15 W offers | PDO 4, 20 V 750 mA (before: PDO 1, 5 V) |
| Silent build, port power cycle (power-on boot) | 2 Hard Resets, then "stay at USB Type-C current", no detach |

Board 2: `picotool load -x smol_servo_rpico.uf2 --ser 33FCAA4CC6FFFAB1 -f` (from the application, no BOOTSEL button). Warm boot, the hub kept the contract (20 V, 3.75 A). Not tested on board 2: the detach path, because board 2 cannot enter BOOTSEL from a power-on without the button.

Hub power: the hub shares its power between the two ports. With board 2 at 20 V 3.75 A, board 1 gets 15 W only (20 V 0.75 A).

## Rated motor current

- 42BLF01: rated 24 V, 1.9 A, 4000 rpm, 0.063 N m, 26 W, 8 poles (42BLF datasheet table in the search result, and the Mikroe listing). The full datasheet could not be read (timeout).
- The 1.9 A is the DC supply current at rated load with 6-step drive. The firmware uses `motor_i_rated_ma` as the amplitude of the current vector (the peak of each phase). A sine peak of 1.9 A has approx. 75 % of the copper loss of 6-step at 1.9 A. The same copper loss is at approx. 2.19 A peak (1.9 * sqrt(2/3) * sqrt(2)).
- Set on board 2: `cfg_set motor_i_rated_ma 1900`, `cfg_save`. `cfg_load`: /config.json read, 104 bytes, 0 key errors.

## id_cal at 20 V (2026-11-24)

Sequence: `drv_en`, `id_cal` (defaults), `drv_dis`, `cal_show`. Contract 20 V (PDO 4), VBUS 19.95 V. The new `/isense_cal.bin` replaced the 15 V table. Console output: `board2-id-cal-20v-2026-11-24.log`.

- Baseline at cc 625, start and end (A0 A1 B0 B1 C0 C1): 166 169 101 90 90 87 mA, then 220 222 138 137 125 125 mA.
- No faults: GSTAT 0x00 after `drv_dis`.

| Channel | A0 | A1 | B0 | B1 | C0 | C1 |
|---|---|---|---|---|---|---|
| sd median, 15 V (mA) | 99 | 79 | 31 | 29 | 28 | 29 |
| sd median, 20 V (mA) | 110 | 114 | 31 | 30 | 29 | 30 |
| down - up, 15 V (mA) | 13 | 14 | 9 | 7 | 23 | 22 |
| down - up, 20 V (mA) | 4 | 5 | 17 | 17 | 20 | 19 |
| mean abs(20 V - 15 V), up (mA) | 85 | 73 | 106 | 51 | 157 | 97 |
| max abs(20 V - 15 V), up (mA) | 587 | 301 | 489 | 256 | 517 | 247 |

- The offsets change by up to approx. 0.6 A between 15 V and 20 V. Thus a table is valid near its VBUS only. This agrees with board 1.
- The A noise increases with VBUS: A1 has an sd of up to 171 to 182 mA at cc 640..720 and 1110..1200 at 20 V (90 to 104 mA at 15 V). B and C do not change. This agrees with a source on the 20 V side, for example the LT3990 buck. This is not verified.
- Fit error: the median of the knot maximum is 24 mA (15 V: 23 mA). The recovery regions have larger errors at 20 V: cc 297..329 up to 379 mA (15 V: 250 mA), cc 889..937 up to 273 mA (15 V: 175 mA).

## Not done

- No encoder (AS5047D) read: the console has no command for it.
