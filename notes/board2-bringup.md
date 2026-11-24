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

## Not done

- Board 2 has no rated motor current (`motor_i_rated_ma` 0).
- No encoder (AS5047D) read: the console has no command for it.
