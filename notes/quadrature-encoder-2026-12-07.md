# Quadrature encoder input (board 3, 23HS45-4204D-E1000)

Date: 2026-12-07. Board: smol-servo-rpi2350-tmc6200 without U4 (AS5047D). Motor: 23HS45-4204D-E1000 (NEMA 23, 1.8 deg, optical encoder, 1000 lines, 4000 counts per turn, A and B only, no index).

Files: `firmware_rpico/src/quadrature_encoder.pio`, `smol_qenc.h`, `smol_qenc.c`, `smol_servo_mag.c` (encoder source), `smol_config.c` (key `encoder`), `smol_motor_dyn.c` (angle alignment `enc_align`), `smol_foc.c` (alignment at `foc_start`), host test `firmware_rpico/tools/test_qenc.c`, sim scenarios `09_enc_align_17hs16.scn` and `10_foc_quad_17hs16.scn`.

## 1. Connection

| Encoder | Board |
|---|---|
| EA+ (pin 1) | J11-5, ENCA, GPIO 4 |
| EB+ (pin 11) | J11-7, ENCB, GPIO 5 |
| GND (pin 3) | J11-1 or J11-19 |
| VCC (pin 2) | 5 V from a separate supply (the board has no 5 V on a header) |
| EA−, EB− | not connected (or to an RS-422 receiver, see the earlier answer) |

Each J11 encoder pin has 1 kOhm in series to the GPIO and 680 Ohm to GND. J11-3 (ENCI, GPIO 3) is not used.

## 2. Use

1. `cfg_set encoder 1`, then `cfg_save`, then reset. The encoder source changes only at boot (`main()` calls `smol_enc_select()` before the core 1 init).
2. The boot log shows `qenc: quadrature encoder on GPIO 4 (A) and 5 (B), ...` and `encoder: quadrature (config encoder 1), AS5047D not used, init ok`.
3. `enc` prints the source, the count now, the count at the last PWM wrap, the illegal transitions and the angle of the last loop reading.
4. `cfg_set encoder 0`, `cfg_save` and a reset select the AS5047D again.
5. After each boot: set DRV_EN (`drv_en`, after the PD contract), then `foc_start`. The first `foc_start` after a boot runs the angle alignment (section 10), then starts the FOC. `enc_align [mA]` runs the alignment alone.

The alignment does not run at power-up: it needs the TMC6200 enabled and a valid current sense zero calibration. The motor turns by approx. 1.5 electrical periods at most (approx. 1/33 turn for np 50) during the alignment.

With `encoder 1`, the firmware does not initialize the AS5047D SPI or its DMA. The MAG pins keep their reset state.

## 3. PIO program

The program is the rpico-mpg `quadrature_encoder.pio` with these changes:

- The state machine writes the count (Y) to RX FIFO register 0 with `mov rxfifo[0], isr` (`.fifo txput`, FJOIN_RX_PUT). The system reads the newest count from `rxf_putget[sm][0]` without a pop. The rpico-mpg program used `push noblock`: the CPU had to empty the FIFO for each read.
- An illegal transition (A and B change between two reads) decrements X and writes X to RX FIFO register 1. The count does not change. The error count is −X.
- The state machine runs at clkdiv 1 (clk_sys, 150 MHz). rpico-mpg used clkdiv 15 (10 MHz).
- The program has 28 instructions and must be at address 0 (`mov pc, isr` jumps into the table at 0..15).

A DMA channel copies RX FIFO register 0 to RAM at each bridge PWM wrap (PWMA DREQ). The loop time stamp `now_clocks` uses the same DREQ. Thus the count is latched at t = 0 of the loop.

## 4. Delay model (edge at the pad to the count in RX FIFO register 0)

Cycles at clk_sys 150 MHz (6.67 ns).

| Part | Cycles | Note |
|---|---|---|
| Input synchronizer | 2 | 2 flip-flops |
| Wait for the next `in pins` | 0..6 or 0..7, mean 3.25 | between edges the PIO loops in a no-change state (6 cycles in state 11, 7 in the other states) |
| PIO work to the end of the `mov rxfifo[0]` | forward 9, backward 7 (6 for 11 → 10), mean 7.875 | |
| Total | mean 13.1 (88 ns), forward approx. 95 ns, backward approx. 80 ns, range approx. 8..18 cycles | `SMOL_QENC_AGE_NS` = 88 |

Not modelled:

- The order of the 2 DMA reads at the same DREQ (count and time stamp): approx. ±3 cycles (±20 ns).
- The pad and Schmitt input delay (a few ns).
- The delay of the encoder (optical sensor, comparator, line driver). The product page does not give it (`SMOL_QENC_SENSOR_DELAY_NS` = 0).

`smol_mag_get_reading_ages_ns` returns 88 ns for both readings. The AS5047D path has 170.49 µs. At 10 rev/s, 88 ns is 0.0035 counts of 4000.

## 5. Rate limit

The longest PIO pass is 11 cycles (illegal transition). The synchronizer adds up to 1 cycle of jitter. Thus each input state must stay stable for at least 12 cycles (80 ns).

| Setting | Minimum state time | Maximum frequency per channel at 90 deg phase |
|---|---|---|
| clkdiv 1 (this firmware) | 80 ns | approx. 3.1 MHz |
| clkdiv 15 (rpico-mpg) | approx. 1.2 µs | approx. 200 kHz |

At 600 kHz per channel, a state lasts 417 ns at 90 deg phase: 5.2 times the limit. The decoder then tolerates a phase error of up to approx. 73 deg.

The product page gives 60 kHz as the maximum output frequency. The user expects up to 600 kHz. Both are inside the limit.

## 6. Count to angle

Core 1 (`smol_qenc_reading`, in RAM) converts the latched count to the AS5047D frame format of the loop. All consumers (`smol_ctl`, `smol_foc`, `smol_motor_dyn`, `smol_motor_id`, `smol_motion`) stay at 16384 counts per turn.

- pos = count mod 4000. A normal change (less than 4000 counts per loop) takes one add or subtract. A larger change takes a modulo.
- angle = floor((pos + 1/2) × 16384 / 4000): the center of the count cell. 4000 encoder counts are exactly 16384 angle counts, so the angle has no drift over many turns. One encoder count is 4.096 angle counts. The encoder is 4000 counts per turn, not 4096.
- Bit 14 (error) is set for one reading when the error register changed. The consumers then keep the last angle for that loop.
- Bit 15: even parity, as for the AS5047D.

The 32-bit count is signed. The difference to the last count is mod 2^32, so the angle stays continuous across the wrap of the count. The host test checks this.

Cost: approx. 40 instructions with one UDIV, no library call. `check_core1_ram.py`: no flash references. The loop time is not measured yet (`ctl_bench`).

## 7. Noise and INL

- INL: the quadrature encoder uses no INL correction (`smol_enc_uses_inl()` is false). The `id_spin` INL fit still prints the measured terms as a diagnostic, with "(fit only, not used: quadrature encoder, INL 0)". A stored INL from `/motor_param.bin` is set to 0 at load.
- FOC Kalman defaults (`smol_foc_enc_defaults`, at boot): kf_x = 4.096 / √12 = 1.18 counts (quantization), kf_xs = 0 (the count is not a sample-and-hold of a slower sampler). AS5047D: kf_x 3 counts, kf_xs 90 µs, as before. `foc_set` can change them.
- J pulse noise floor (`DYN_JN_QMIN`): times the square of the encoder step (4.096² for the quadrature encoder).
- `mag_period` refuses to run with the quadrature encoder.

## 8. Tests done

- Firmware build (SDK 2.2.0): no errors and no warnings in the changed files.
- `check_core1_ram.py`: no flash references.
- Host test `tools/test_qenc.c`: all 4000 counts of one turn, forward and back over many turns (up to 120 counts per loop = 600 kHz per channel at 20 kHz), across the 2^31 and 2^32 count wrap, large jumps, the error flag, parity, the delay model value. PASS.
- Sim build and the FOC scenario 08 (AS5047D model): the run did all moves. The scenario's last line (`stop`) fails, because the sim has no `stop` command (also before this change).
- Sim scenario 09 (AS5047D model, `mag_offset_deg=1.234`, true theta0 61.15 deg el.), see section 10.
- Sim scenario 10 (quadrature model, `-s enc_quad=1`, with `id_cal`): `foc_start` runs the alignment (theta0 61.86 deg el.), then the FOC holds, moves +1 rev and −2 rev (e_x rms 0.03..0.04 angle counts), runs at 2.5 rev/s and stops. FOC J estimate 50..62 g cm^2 (true 54).
- Scenarios 09 and 10 run `id_cal 25 1225 20 0` after `drv_en` since 2026-12-08: 20 loops per cc, no warmup (the sim sense model has no thermal drift), 2.7 s simulated. The default `id_cal` (100 loops per cc, 10 s warmup, 22.3 s) gave the same theta0 (within 0.05 deg el.) and J results (scenario 10 J 47..64 g cm^2 with both). The first versions had no `id_cal` (see section 10, "Effect of id_cal").

Sim quadrature model (`sim_periph.c`, param `enc_quad`, default 0): the count is floor(θ × 4000) at the loop wrap minus 88 ns, then the firmware `smol_qenc_word()`. No illegal transitions, no encoder delay.

Not tested: board 3 with the motor. `ctl_bench` with `encoder 1`.

## 9. Open items

1. A 5 V supply for the encoder on board 3 (see the earlier answer: LDO from VDD on J11-20).
2. The alignment on board 3 with the 23HS45: current (default 50 % of `motor_i_rated_ma`), spread and friction angle. Compare with `foc_cal_theta0` after the alignment.
3. `ctl_bench` with `encoder 1`. The FOC loop time with the quadrature reading (board 2 has no encoder on J11, thus no FOC run with `encoder 1`).
4. The quadrature count with a real encoder (board 2 test: count 0, no edges).

## 10. Angle alignment (`enc_align`)

The encoder has no index. The count at boot is 0 at an unknown rotor angle. Thus theta0 (electrical angle offset) is not known after each boot. theta0 is necessary also with no INL: the FOC needs the electrical angle theta_e = np × theta_enc − theta0.

Method (open-loop voltage, core 1 `_align_step`, mode `DYN_ALIGN`). Since 2026-12-08 the holds cover one full electrical period (first version: 4 holds over 90 deg el., see below):

1. N = 2 × det_h + 1 hold angles th_k = k / N rev el. (at least 5, at most 17). det_h 4: 9 holds, 40 deg el. apart.
2. Ramp the field amplitude from 0 to V = I × R in 0.2 s at −1/N rev el.
3. Up pass: for k = 0..N−1, move the field to th_k in 0.1 s (from below), settle 0.1 s, measure the mean encoder angle for 0.1 s.
4. Move the field one step past the last hold (1 rev el.).
5. Down pass: for k = N−1..0, move the field to th_k (from above), settle, measure.
6. Ramp the amplitude to 0 in 0.1 s at 0 rev el.

Total approx. 5.8 s for N = 9. The rotor turns by approx. 1 + 1/N electrical periods (1/50 turn for np 50, plus the ramp). Default current: 50 % of the rated limit (`enc_align [mA]` changes it).

Evaluation (core 0, `_eval_align`):

- For each window: the mean angle (INL-corrected for the AS5047D), then theta0 = np × angle − th_k.
- The approach from below (up pass) and from above (down pass) cancels the friction angle.
- N equal steps over one electrical period cancel each error harmonic h < N per electrical period: the detent (det_h, 2 × det_h) and the angle error of the open-loop voltage (bridge switch timing, harmonics 1, 2, ...).
- Quadrature encoder: one electrical period is 80 counts. A step of 80/9 = 8.89 counts puts the holds at different positions in the count cell. This spreads the quantization error.
- theta0 is the circular mean of the 2N windows. Error (no change) if one window differs from the mean by more than 0.1 rev el. (36 deg el.).
- The log prints theta0 per hold, the friction angle (half the difference below/above), the largest difference and the circular mean length.

Storage (`/motor_param.bin`):

- The quadrature encoder stores theta0 = 0 with the THETA0 flag cleared. det_th0 (detent phase) is stored relative to theta0. Thus the file does not change at each boot.
- At load, theta0 is not valid. After the first alignment, det_th0 moves with the new theta0.
- With the AS5047D, `enc_align` is also available. It sets theta0 and the file stores it as before.

`foc_start` with the quadrature encoder and no valid theta0 starts the alignment first. The FOC starts when the sequence is done and the loop state is OFF. If the alignment fails, the FOC does not start.

Fix in the same change: `_core0_run()` in `smol_foc.c` stopped the FOC at once when it ran before core 1 took the CONTROL request ("foc: stopped (loop state off)"). It now waits while `smol_servo_loop_request_pending()` is true.

Sim truth: both sim encoder models round the angle down to an integer angle count (16384 per turn): the AS5047D model directly, the quadrature model in `smol_qenc_word` (cell center × 4.096, then floor). Thus the mean reading is 0.5 count (0.55 deg el.) below the shaft angle, and the true theta0 is 50 × `mag_offset_deg` − 0.55 deg el. (61.15 for 1.234). The firmware uses the same readings, so this offset belongs in theta0.

Sim results of the first version (4 holds over 90 deg el.), scenario 09 without `id_cal`, AS5047D model:

| Method | theta0 (deg el.) |
|---|---|
| Spin test (`id_spin`) | 61.42 |
| `enc_align` 1.0 A | 60.75 |
| `enc_align` 0.4 A | 60.61 |

Single holds vary from 55.5 to 66.5 deg el. (detent). The mean of the 4 holds cancels most of it.

Cause of the difference (sim tests 2026-12-08, scenario 09 without `id_cal`, with `-s` changes, `mag_noise_counts=2` as dither for the quantization):

| Run | Spin test | `enc_align` 1.0 A | `enc_align` 0.4 A |
|---|---|---|---|
| Normal | 61.42 | 60.75 | 60.61 |
| Dither | 61.42 | 60.70 | 60.64 |
| Dither, no detent, no friction | 61.42 | 60.62 | 60.34 |
| Same, bridge with no switch error (`t_off_ns=268 t_on_jitter_ns=0 t_slew_ns=0`) | 61.40 | 61.03 | 61.06 |

- Detent, friction and quantization do not cause the difference. The mean of the holds cancels them.
- The alignment drives an open-loop voltage. The sim bridge has a 30 ns diode interval at each edge (t_off 238 ns, t_bbm + t_on 268 ns) and a 20 ns slew. This gives a terminal voltage error that changes sign with the current. At 1.3 V (1.0 A) the current angle differs from the commanded field angle by approx. 2..3 deg el., at 0.5 V (0.4 A) by more. The error has 1 and 2 periods per electrical period. The 4 holds cover only 90 deg el. (one detent period), thus they do not cancel it.
- The spin test uses the measured current vector, not the commanded voltage. The bridge error does not change it. Its +0.27 deg el. error to the truth (61.15) came from the missing `id_cal` (see below).
- Size: 0.7 deg el. is 0.6 AS5047D counts and 1/6 of one quadrature count (4.5 deg el.).

Sim results of the full-period version (9 holds over 360 deg el.), 2026-12-08, scenario 09 with `id_cal`:

| Run | Spin test | `enc_align` 1.0 A | `enc_align` 0.4 A |
|---|---|---|---|
| AS5047D model, normal | 61.15 | 61.03 | 61.00 |
| Dither | 61.15 | 61.10 | 61.03 |
| Dither, no detent, no friction | 61.16 | 61.13 | 61.14 |
| Same, bridge with no switch error | 61.15 | 61.12 | 61.12 |

Truth 61.15. The bridge error, the detent and the friction now cancel to within 0.15 deg el.

Quadrature model (`-s enc_quad=1`), different offsets:

| `mag_offset_deg` | Truth | Spin test | `enc_align` 1.0 A | `enc_align` 0.4 A |
|---|---|---|---|---|
| 0.5 | 24.45 | 24.45 | 24.45 | 23.96 |
| 1.234 | 61.15 | 61.15 | 61.83 | 60.76 |
| 2.0 | 99.45 | 99.45 | 98.67 | 99.22 |
| 3.3 | 164.45 | 164.45 | 165.14 | 163.97 |
| 5.0 | 249.45 | 249.45 | 249.55 | 249.06 |

- Alignment error: −0.8..+0.7 deg el. (less than 0.2 quadrature counts). The holds are not exactly at the commanded angles (detent displacement), thus the quantization does not cancel fully.
- Spin test: exact at all offsets.

Effect of `id_cal` (2026-12-08). The first runs of scenarios 09 and 10 had no `id_cal`. The sim (`sense_mode 1`) then has speed-dependent current sense offsets:

- Spin test: +0.27 deg el. with both encoder models. With `id_cal`: 0.00.
- Alignment: less than 0.1 deg el. (it uses no current measurement).
- Scenario 10: the FOC J estimate went down from 54 to approx. 15 g cm^2 (also with a fixed theta0 and no alignment, and to 34 with the AS5047D model, which then stopped with a speed fault at the −2 rev move). With the low J estimate, the quadrature hold oscillated over one count at some angles (e_x rms 3.6 angle counts). With `foc_set j_adapt 0` the oscillation did not occur.
- With `id_cal`: J estimate 47..62 g cm^2 in 4 runs (AS5047D, quadrature with theta0 61.15, 60.18 and with the alignment), e_x rms 0.03..0.11 angle counts, no fault.

## 11. Board 2 test (2026-12-08)

Request: "test with board 2". Board 2: 42BLF01 (3-phase, np 4, det_h 6), AS5047D, no encoder on J11. Firmware: commit 8e97d3e. Hub port 1 only (board 1 off during the test, on again after it). Runner: `enc-align-board2/run.sh` (sequences `seq_a.txt`, `seq_b1.txt`, `seq_b2.txt`, `seq_c.txt`). Logs: `board2-enc-align-2026-12-08.log` (flash, part A), `board2-enc-align-2026-12-08-bc.log` (theta0 restore, parts B and C).

### 11.1 Part A: `encoder 0` (AS5047D)

Stored theta0 before the test: 207.45 deg el. (`foc_cal_theta0`, 2026-12-07). 13 holds (2 det_h + 1), 27.69 deg el. apart, 8.2 s for each alignment.

| Step | theta0 (deg el.) | Largest window difference (deg el.) | Mean friction angle (deg el.) |
|---|---|---|---|
| `enc_align 600` | 207.37, rejected (limit 36), theta0 not changed | 46.56 | 22.12 |
| `enc_align 1500` | 206.46 | 19.88 | 4.93 |
| `enc_align` (950 mA, default) | 208.56 | 28.37 | 9.16 |
| `enc_align` (950 mA) again | 208.57 | 28.64 | 9.21 |

- Difference to `foc_cal_theta0` (207.45): −0.99 deg el. at 1500 mA, +1.11 deg el. at 950 mA (0.25..0.28 deg mechanical). Repeatability at 950 mA: 0.01 deg el. Board 2 has no ground truth: `foc_cal_theta0` is a second method, not the true value.
- At 950 mA, 5 of the 13 holds (27.69, 83.08, 138.46, 276.92, 332.31 deg el.) have a friction angle of 18..23 deg el. The others have 1..3 deg el. The 42BLF01 has a large detent (det_h 6, approx. 197 mA) and friction (approx. 3.8 mN m = 89 mA). At those holds the rotor stops at different detent positions from below and from above. The mean of below and above is still near the other holds.
- At 600 mA the window difference was 46.56 deg el. The spread check stopped the alignment without a change. This is the planned protection.
- `foc_start` with 207.45 and with 208.57: hold, `foc_move 1`, `foc_move -1`. e_x rms 0.79..1.02 counts, J estimate 41.7..42.3 g cm^2 in both runs.
- Loop end with the FOC: max 42.56 / 42.57 us (before this change: 42.13..42.4 us, notes theta0-ved-board1-2026-12-07.md 7.5). No overrun.

### 11.2 Part B: `encoder 1` (quadrature input, no encoder)

- `cfg_set encoder 1`, `cfg_save`, `picotool reboot -f`. `enc`: source quadrature, count 0, 0 illegal transitions, angle 2 of 16384 (the center of count 0: 8192/4000 = 2.05), age 88 ns.
- Model store at boot: "theta0 not known" (the quadrature rule), theta0 0, no file write during part B.
- The timing gives t_adv 108.8 us and current advance −26.5 us (AS5047D: 279.2 us and 143.9 us): the encoder age is 88 ns, not 170 us.
- `enc_align`: the count stays 0, thus the windows are 170.6 deg el. apart. Error "the rotor did not follow the field", theta0 not changed.
- `foc_start`: "quadrature encoder, theta0 not known after the boot: angle alignment first", the same alignment error, then "the angle alignment gave no theta0: the servo does not start". The FOC did not start.
- Loop end during the alignment with the quadrature reading: max 26.63 / 26.66 us.

### 11.3 Part C: `encoder 0` again

- `cfg_set encoder 0`, `cfg_save`, reboot. `enc`: AS5047D detected. Model store: theta0 known, 207.45 deg el.

### 11.4 Runner error in the first run

The first runner read the stored theta0 from the wrong `dyn_param` line. The theta0 restore at the end of part A sent a command line with a full log line. The console did not run it and did not reply to the next commands (input line too long). The stored theta0 was then 208.57 deg el. (the last alignment) for approx. 1 min. The second run set 207.45 again (model store written, "theta0 207.45" after the reboots). The runner now takes the theta0 as an argument.

The probe UART logs were empty (no boot lines), thus the boot lines of the encoder selection are not in the logs.
