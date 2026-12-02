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

## Stage 2 (dynamic id), 3-phase mode (2026-11-24)

Firmware with the 3-phase mode (`motor-id-dynamic.md` 6). Contract 20 V, isense table from 19.95 V, `drv_en` before and `drv_dis` after. The parameters were in RAM only until 2026-12-02 (now `/motor_param.bin`, `motor-id-dynamic.md` 6.25). Set them after each boot:

```
dyn_set phases 3
dyn_set np 4
dyn_set r 1.22
dyn_set r_dt 0.2
dyn_set l_mh 0.75
dyn_set psi_mwb 6.1
dyn_set j_gcm2 24
```

- L: half of the id_auto pair values (1.43–1.66 mH). ψ_m: 4.4 V/krpm line to line (the sim config). J: 42BLF01 datasheet value (`n17-servo-design.tex`). R: from the 1 A spin (1.22 V gave 0.995 A).
- Logs: `board2-id-dyn-2026-11-24.log` (`id_dyn`), `board2-id-heat-2026-11-24.log` (`id_heat 20 1000 1500`).
- No abort, no fault. GSTAT 0x00 after each test.

### R: id_sq

`id_sq 0` (pair A-B, defaults): R 6.68 Ω, R_eff 4.02 Ω, L 26.5 mH. Not usable. In each drive part, the current increases to 146 mA at k 24 and then decreases to 110 mA at k 128. A probable cause: the rotor moves with the square wave (light rotor, low detent). The A channel noise (approx. 110 mA) is also large against these currents.

### Spin test

| Value | 500 mA | 1000 mA | 1000 mA (`id_dyn`) |
|---|---|---|---|
| i rms (measured) | 0.42 A (R 1.1) | 1.06 A (R 1.3) | 0.995 A (R 1.22) |
| Forward part, encoder / field | 15839 / 16384, 67 empty bins | 16383 / 16384 | 16379 / 16384 |
| θ0 | 207.48° el. | 207.45° el. | 207.36° el. |
| Friction | 8.35 mN·m | 6.58 mN·m | 6.74 mN·m |
| h 6 term | 6.11 mN·m | 9.98 mN·m | 9.77 mN·m, sd over the periods 3.0 mA |
| h 12 term | 0.60 mN·m | 1.41 mN·m | 1.52 mN·m |
| Harmonics 1, 2 per el. period | 30, 28 mA | 40, 14 mA | not printed here |
| INL 1/turn, 2/turn | 17.6, 29.0 counts | 6.0, 12.3 counts | 4.6, 12.6 counts |
| INL 4/turn (not used, alias of el. harmonic 1) | 44.1 counts | 23.7 counts | 28.9 counts |

- The encoder works: 260201 valid readings, 0 not valid. The phase sequence A B C agrees with the encoder direction.
- At 500 mA, the friction plus the detent (approx. 14 mN·m) is almost the available torque (k_t · 0.42 A ≈ 15 mN·m). The rotor lagged by 545 counts. Use 1000 mA or more.
- The h 6 term increases with the current (6.1 → 10.0 mN·m). A detent does not change with the current. Thus a large part of this term is probably a torque ripple of the motor (back EMF not sinusoidal), proportional to the current. This is not verified.
- The INL changes with the current (1/turn 17.6 → 6.0 counts). With np 4, the stiffness is low, and a torque that changes over one turn moves the load angle. Thus the spin test probably gives a part of that torque as INL. The 17HS16 (np 50) did not show this (4.4).

### Speed levels

| w (rev/s) | +0.5 | +1.0 | +1.5 | +2.5 | −0.5 | −1.0 | −1.5 | −2.5 |
|---|---|---|---|---|---|---|---|---|
| u_q (V) | 0.097 | 0.248 | 0.383 | 0.583 | −0.083 | −0.245 | −0.386 | −0.579 |
| i_q (mA) | 174 | 149 | 129 | 97 | −167 | −142 | −120 | −101 |

- ψ_m 6.153 mWb with R 1.22 Ω fixed, but rms 113 mV. With R free: ψ_m 9.62 mWb, R −0.058 Ω (rms 21 mV). Neither is consistent.
- With R 1.0 Ω, (u_q − R i_q) / ω_e changes from −6.1 mWb (0.5 rev/s) to +7.7 mWb (2.5 rev/s). With R 0, it changes from 7.7 to 10.2 mWb.
- The coast and the spin agree with the friction current (approx. 0.18 A, see "Speed ramps and coasts"). Thus i_q is probably correct. Then the applied u_q is probably not the commanded u_q at these small currents (for example a dead-time effect of the bridge). This is not verified.
- ψ_m 9.6 mWb is probably wrong: at 4000 rpm the line-to-line EMF would be approx. 28 V peak, more than the rated 24 V.
- t_d 185.5 µs, ε0 −0.19° el. Friction from the current: τ_ci 6.79 mN·m, B_i −0.21 mN·m·s (negative: i_q decreases with the speed).

### Speed levels with a constant i_d (2026-11-24)

Test setting `dyn_set id_run_ma <mA>` (`smol_motor_dyn.c`): the speed levels have a constant i_d. The test prints the results and sets no parameters. Sim (42BLF01, sense mode 1, i_d 800 mA): ψ_m 6.32 mWb, R free 0.99 Ω, rms 1.6 mV (i_d 0: 6.24 mWb, 1.07 Ω). Board sequence: `id_spin 1000`, then `id_speed` with i_d 0, +800 and −800 mA. Log: `board2-id-speed-id-2026-11-24.log`.

| i_d | ψ_m, R 1.22 Ω fixed | R free: ψ_m, R, rms | u_d / i_d | τ_ci, B_i |
|---|---|---|---|---|
| 0 | 6.148 mWb, rms 106 mV | 9.497 mWb, −0.027 Ω, 20.6 mV | — | 6.51 mN·m, −0.19 mN·m·s |
| +800 mA | 6.655 mWb, rms 85 mV | 9.322 mWb, 0.253 Ω, 35.9 mV | 0.994 V / 0.8 A = 1.24 Ω | 6.66 mN·m, −0.16 mN·m·s |
| −800 mA | 5.695 mWb, rms 117 mV | 9.224 mWb, −0.006 Ω, 17.3 mV | 1.000 V / 0.8 A = 1.25 Ω | 6.79 mN·m, −0.21 mN·m·s |

- With i_d 800 mA, the current amplitude is approx. 0.81 A at all levels. The q-axis problem does not change. Thus the cause is not a bridge error at small current amplitudes.
- On the d axis, u_d / i_d is 1.24 to 1.25 Ω. This agrees with the 1 A spin (1.22 Ω) and with the heat test (1.108 Ω without the dead-time part).
- The u_q difference between +800 and −800 mA (ω_e L i_d) gives L ≈ 1.0 mH at 2.5 rev/s. The change of u_d with the speed (−ω_e L i_q) gives L ≈ 1.2 to 2 mH. id_auto gave 0.6 to 0.83 mH per phase.
- Power at 0.5 rev/s, i_d 0: 1.5 u_q i_q = 1.5 · 0.113 V · 0.168 A = 0.028 W. The copper loss alone is 1.5 · 1.108 Ω · 0.168² A² = 0.047 W. The electrical power is less than the copper loss, for any ψ_m ≥ 0. Thus at this level, the measured i_q is larger than the real q current, or the bridge applies more u_q than the command. The test cannot tell these apart.
- Other models do not fit the 8 levels (i_d 0): u_q = V sgn ω + R i_q + ψ ω_e gives R −2.9 Ω. A sense error proportional to the voltage (i = i_true + g u_q) leaves the rms at 21 mV for all g.
- With R ≈ 0, u_q / ω_e is 9.0 to 9.8 mWb. With ψ_m 9.4 mWb, i_q 0.10 A at 2.5 rev/s is 5.7 mN·m. This agrees with the coast (approx. 5 mN·m with J 24 g·cm²). But ψ_m 9.4 mWb does not agree with the 42BLF01 rating ("Speed levels", above). Thus ψ_m stays not determined.
- Board 1 (17HS16) also has a speed-level fit rms of 17–21 mV (sim 3 mV, `motor-id-dynamic.md` 4.2). The EMF there is 3.5 V, thus the error is small. A common cause is possible. This is not verified.

### R test at standstill along d and q (2026-11-24)

New command `id_rfix [s] [mA1] [mA2] [angle deg el.]` (default 20 50 100 90): the square wave of the heat test (10 ms per level) in a fixed frame at the angle from the rotor d axis (θ0 from `id_spin`). R = ΔU/ΔI along the frame d axis. The test also prints the rotor motion and Δω_e/ΔI (encoder speed of the 2 levels). The EMF of the motion on the frame d axis is ψ_m ω_e sin(angle). Thus R = ΔU/ΔI − ψ_m sin(angle) Δω_e/ΔI. The test sets no parameters. Sim (42BLF01, locked, sense mode 1): 0.965 Ω (d, 50/100 mA), 1.004 Ω (q, 50/100 mA), 0.928 Ω (q, 1.0/1.5 A), sim winding 0.9 Ω. Log: `board2-id-rfix-2026-11-24.log` (run 2 has the speed term).

| Frame, currents | ΔU/ΔI | Rotor motion max | Δω_e/ΔI | R at ψ_m 6.1 mWb | R at ψ_m 9.4 mWb |
|---|---|---|---|---|---|
| 0° (d), 50/100 mA | 1.361, 1.369 Ω | 14 counts | −1.3 rad/s per A | 1.369 Ω | 1.369 Ω |
| 180° (−d), 50/100 mA | 1.339 Ω | 8 counts | not measured | — | — |
| 90° (q), 50/100 mA | 2.133, 1.930 Ω | 51–55 counts | +130 | 1.135 Ω | 0.706 Ω |
| 270° (−q), 50/100 mA | 2.816, 2.954 Ω | 90–93 counts | −274 | 1.280 Ω | 0.375 Ω |
| 90° (q), 30/60 mA | 1.540 Ω | 41 counts | +68 | 1.126 Ω | 0.902 Ω |
| 270° (−q), 30/60 mA | 1.775 Ω | 40 counts | −109 | 1.108 Ω | 0.747 Ω |

- The q current makes a torque. The rotor moved by up to 8° el., thus the EMF is in ΔU. The firmware print of run 2 had the sign of the correction wrong for 270°. The table has the correct sign. The firmware is now corrected.
- Line fit over the 4 q runs (run 2), ΔU/ΔI = R + ψ_m sin(angle) Δω_e/ΔI: R 1.040 Ω, ψ_m 6.94 mWb, rms 0.021 Ω.
- Thus along q at standstill, R is approx. 1.0 to 1.3 Ω, as along d. ψ_m 6.9 mWb agrees with the 42BLF01 rating (6.1 mWb from 4.4 V/krpm), not with the speed-level value 9.4 mWb.
- R along d at 50/100 mA is 1.34 to 1.37 Ω, at 1.0/1.5 A 1.108 Ω (heat test). The small-current value is higher, not lower.
- Conclusion: the speed-level error (R ≈ 0 along q) is not a property of the q axis. It occurs only at constant rotation. Possible causes: a current sense error when the 3 duties change with the rotation (the isense table is from equal duties), or an error of the commanded voltage with rotating duties. This is not verified.

### Speed-level trace: all signals (2026-11-24)

New command `dyn_speed_dump`. It prints a trace of the last speed levels: 1 mech. rev per level, 256 box means. The channels are the phase currents (both samples), the duties, i_d, i_q, u_d, u_q, the speed and the frame angle. Log: board2-id-speed-trace-dump-2026-11-24.log (run: board2-id-speed-trace-2026-11-24.log). Graphs and script: fig-2b-trace/ (`plot_trace.py board.log sim.log outdir`, summary.txt).

Results:

1. The dq transform is correct. dq values computed again in Python from the raw phase currents and duties agree with the firmware values (i_q, u_q within 1 %).
2. The speed-level fit uses `iq_net = i_q - det_y`, the i_q without the detent feedforward. On board 2 the time mean of det_y is large (approx. -157 mA at 0.5 rev/s), because the speed ripple is large (rms 146 % of the mean at 0.5 rev/s, 17 % at 2.5 rev/s). The mean of det_y over a turn is 0 only at constant speed.
3. With the total measured i_q, the u_q fit is consistent: R 1.356 Ohm, psi_m 6.943 mWb, rms 4.2 mV. This agrees with the R test along d (1.34..1.37 Ohm) and the standstill q fit (psi_m 6.94 mWb). The sim gives R 0.93 Ohm, psi_m 6.23 mWb (set 1.1 Ohm, 6.1 mWb).
4. DC parts: all 3 phase currents have the same DC part, +38 mA at the start, +107 mA at the end (approx. 20 s). The sum of the phase currents of a wye motor is 0, so this is a common-mode error of the current sense (an offset drift after the baseline). The Clarke transform removes it, so i_d and i_q do not include it. The DC parts of the duties are less than 2 cc (32 mV).
5. Sample 0 minus sample 1 of each phase is constant: A -185, B -118, C -109 mA (sim: -85, -64, -47 mA). The mean of the two samples is used.
6. The electrical power (sum of u_ph i_ph) is more than the copper loss at all levels. The "P_el < P_cu" of the iq_net fit does not occur with the measured currents.

Next: in the speed levels, use the total i_q, or subtract the detent part only when the speed ripple is small. Find why the detent feedforward does not decrease the speed ripple on the 42BLF01.

### Speed levels with the detent fit and whole turns (2026-11-24)

Changes in the speed levels (see motor-id-dynamic.md 6.4): means over whole turns, i_q with the detent part, friction from <w i_q> / <w>, detent from the speed levels. Log: board2-id-speed-detent-2026-11-24.log (spin test, then the speed levels two times, then dyn_speed_dump of run 2).

| Value | Run 1 (detent feedforward from the spin test, 256 mA) | Run 2 (feedforward from run 1, 226 mA) |
|---|---|---|
| Friction current, 8 levels | 89.3..93.8 mA | 91.7..93.9 mA |
| tau_ci, B_i | 4.03 mN m, 0.0008 mN m s | 4.15 mN m, 0.0019 mN m s |
| R free: R, psi_m, rms | 1.290 Ohm, 7.044 mWb, 2.70 mV | 1.313 Ohm, 7.030 mWb, 1.84 mV |
| R 1.1 fixed: psi_m, rms | 7.419 mWb, 4.37 mV | 7.488 mWb, 6.14 mV |
| Detent h 6 (J 2.4e-6), levels | 219..235 mA, mean 225.9 mA at -1.6 deg, sd 13.2 mA | 206..217 mA, mean 210.8 mA at -1.4 deg, sd 10.6 mA |
| Detent h 6, J free | 238.5 mA, J 1.44e-6 kg m^2 | 216.6 mA, J 1.53e-6 kg m^2 |
| Speed ripple h 6 (trace): 0.5 / 2.5 rev/s | 0.93 / 0.35 rev/s | 0.69 / 0.20 rev/s |

- The friction is now constant over the speed and the direction. The old value (tau_ci 6.8..7.0 mN m, B_i -0.21 mN m s) had the bias of the detent feedforward.
- R free gives 1.29..1.31 Ohm. The R test along d gives 1.34..1.37 Ohm. R 1.1 Ohm (from the heat test) is too low at speed: psi_m with R fixed is 7.4..7.5 mWb.
- The new detent decreases the speed ripple by approx. 25..45 %. But the detent result depends on the feedforward of the run (226 mA, then 211 mA). Possible causes: J (the J-free fit gives 1.4..1.5e-6, the start value is 2.4e-6), or a term that the model does not include. Not known.

- Model check (fig-2b-trace/model_fit.py, time-domain fit of k_t i_q = tau_f sgn w + J dw/dt + h6 + h12, both runs): at >= 1 rev/s, h6 212.9 mA (run 1) and 214.1 mA (run 2) at -0.2..+1.1 deg, J 2.46e-6 kg m^2 (both runs), friction 97.5 mA. Residual rms 31..37 mA of i_q rms 191..195 mA, mainly h1 15, h2 15, h3 25, h4 11 mA per electrical period (not in the model). At 0.5 rev/s the model does not fit (J 1e-5, h6 137 mA): the speed ripple is more than the mean speed.

### High-speed coast: a detent check without current (2026-11-24)

The coast start speed limit is now 75 % of the |u| limit as EMF (board 2: approx. 15.8 rev/s), not 3 rev/s. The coast print now shows the detent from the coast in current units, s_det |y_det| tau_ci / tau_c (no J, no k_t), and a detent phase check (fits at -5 / 0 / +5 deg). Sim 42BLF01 from 15 rev/s: 54.6 / 54.5 mA (true 54.6 mA), J from the speed-level friction 2.41e-6 (true 2.4e-6).

Board 2 (logs: board2-id-coast-hs-2026-11-24.log, board2-id-coast-dump-2026-11-24.log, analysis fig-2b-trace/coast_check.py, coast-residual.png):

- Firmware coast fit (RK4, J 2.4e-6 fixed) from 15 rev/s: rms residual 5.0..5.9 counts (sim 0.29). s_det 0.29..0.61, the detent from the coast 117..232 mA, the phase check has no clear minimum. Not usable as a check on this board.
- Energy fit (Python, 1/2 w^2 against the angle, friction, B, detent h6 and h12), 2 coasts from -15 rev/s at the same start angle: tau_c/J 893 / 918 rad/s^2, B/J 4.3 / 4.8 1/s, h6/J 1801 / 1840 rad/s^2 at +7 / +12 deg. The two coasts agree.
- Detent / friction (torque ratio, no current sense, no J): coast 2.01. Speed levels (with current): 213 / 92 = 2.32 (trace fit), 2.29..2.45 (firmware). They agree within approx. 15 %.
- Absolute values do not agree. With J 2.4e-6, the coast gives tau_c 2.2 mN m and h6 4.4 mN m. The speed-level current gives 4.0 mN m and 8.9 mN m (k_t 0.0416 N m/A), the spin (1 A) friction 7.8 mN m. Possible causes: J approx. 4.4e-6 (not the datasheet value), a current sense gain or k_t error of approx. 1.9, or a drag that increases with the current. The data here cannot separate them.
- The speed from the coast angle has a fast ripple that increases with the speed (approx. 5 counts rms position error over many harmonics): probably encoder error above the INL terms 1/2/4 per turn.
- A known added inertia (for example a disk on the shaft) would give J from two coasts without the current sense. Then the coast gives absolute torques, and a comparison with k_t i gives the current sense gain.

### Speeds scaled to the EMF, PD input current limit, J from fast ramps (2026-11-24)

The speed levels, the speed ramps and the default coast speed now scale with the EMF speed w_top = 0.75 |u|limit / (2 pi np psi_m) (motor-id-dynamic.md 6.5). Board 2 at 20 V: w_top approx. 16.7 rev/s. Logs: board2-id-dyn-scaled-2026-11-24.log, board2-id-speed-j42-2026-11-24.log, board2-id-speed-j42-run2-2026-11-24.log.

| Value | Result |
|---|---|
| Speed levels | 0.5, 1, 1.5, 2.5, 6.7, 10.0, 13.4, 16.7 rev/s, each direction. 2 loops at the voltage limit at 16.7 rev/s |
| psi_m, R free | 6.97..6.99 mWb, 1.29..1.32 Ohm (rms 4.4..5.0 mV) |
| Friction current | 87..90 mA up to 2.5 rev/s, 107..125 mA at 6.7..16.7 rev/s: tau_ci 3.71..3.93 mN m, B_i 0.016..0.017 mN m s |
| Speed ramps 3.3 <-> 13.3 rev/s at 981 rev/s^2 | J 42.44 g cm^2 (up 42.45, down 42.42), 40 ramps, sd of one ramp 2.74, sd of the mean 0.43 g cm^2 |
| Coasts from 16.6..16.9 rev/s (J 42.44) | tau_c 3.59..4.21 mN m, B 0.014..0.023 mN m s, s_det 0.91..1.03, rms 5.5..6.4 counts |
| Detent from the coasts (tau_ci / tau_c) | 197, 211, 210 mA |
| Speed-level detent, J 42.44, feedforward 226 mA, then 195 mA | 195.3 mA (sd of the levels 15.2), then 197.9 mA (sd 11.3), phase -1.4..-1.6 deg, h 12 3.6..5.1 mA |

- J is 42.4 g cm^2, not the start value of 24 g cm^2. The coasts agree: the J that makes the coast friction equal to the speed-level friction current is 3.7..4.4e-6 kg m^2. The value includes all parts on the shaft (magnet, hub).
- With this J, the friction of the coast (no current) and the speed-level friction current agree, and the detent converges to approx. 197 mA (speed levels) / 197..211 mA (coast).
- The J-free value of the speed-level detent fit (1.8..3.0e-6) is not usable: the J term is only a small part of the signal. The earlier J values from the detent dynamics (1.4..2.7e-6) are wrong for the same reason.
- All J and torque values use k_t i_q. A gain error of the current sense scales them together. The ratios (detent / friction) do not need the current sense.
- The PD contract current is now available (smol_usb_pd_contract_ma). The tests limit the speed loop current to 80 % of the contract current (worst case kp |u|limit i, bridge efficiency 0.85). At 20 V this did not limit the tests.
- The 4th coast did not run: drv_dis came too early in the console script.

### Speed ramps and coasts

- Ramps: J 29.4 ± 9.9 g·cm², sd of one ramp 62 g·cm². Not usable. The friction (6.8 mN·m) and the h 6 term (approx. 10 mN·m) are larger than J·α (7.5 mN·m at 500 rev/s², J 24 g·cm²). This is the same problem as the 17HS16 on board 1 (`motor-id-dynamic.md` 4.3).
- Coasts: 6 runs, all rejected. The rotor stops in 4.5–6.3 ms (0.007–0.013 turns). J·α from the first coast is approx. 5 mN·m (J 24 g·cm²). This agrees with the friction from the spin test.
- The second coast started at −1.93 rev/s (command −2.5, filter speed −2.90): the speed loop had not settled.

### Heat test (`id_heat 20 1000 1500`)

- R0 1.108 Ω per phase (copper, FET, shunt, no dead-time part), line to line 2.22 Ω (datasheet 1.8 Ω). R end 1.132 Ω.
- Power 2.97 W, temperature rise 5.5 K, τ 4.5 s, R_th 2.03 K/W, C_th 2.21 J/K. The run is short. These values are probably only the first time constant.
- Hot speed levels: the same problem as the speed levels (R free −0.057 Ω). α_ψ 0.029 1/K is not usable.

### Results

| Value | Board 2 | Use |
|---|---|---|
| Pole pairs, phase sequence | 4, A B C | confirmed |
| θ0 | 207.2–207.5° el. | probably usable |
| R per phase | 1.108 Ω (heat test), R_eff 1.22 Ω at 1 A (spin test) | usable |
| Friction at low speed | 6.6–6.7 mN·m | probably usable |
| ψ_m | 6.94 mWb (R test at standstill, 4 q runs), speed levels: 6.15 mWb (R fixed, rms 113 mV) | probably 6 to 7 mWb, speed levels not usable |
| J | — | not determined (use 24 g·cm²) |
| INL, detent | — | contaminated by torque effects |

## Not done

- The cause of the speed-level error at constant rotation. The standstill R test along q is normal (R 1.04 Ω, ψ_m 6.94 mWb). The isense table is probably not the cause: near cc 625 its slope is 0.93 mA/cc (A0) or less, and the duties change by only approx. ±7 cc at 0.5 rev/s. This gives approx. 1 mA in i_q, not approx. 0.1 A. Possible next tests: a phase current measurement with a current probe during the speed levels (independent of the current sense), and the speed levels with R free on board 1 (17HS16) to see if the effect is specific to board 2.
- The speed ramps (J) with a method that works with a high drag torque (`motor-id-dynamic.md` 5).
