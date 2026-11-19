# Motor id: square-wave test of R, L and the dead-time loss (2026-11-18)

The pulse test (`id_pulse`, `id_auto`) gives L, but not R: each plateau lasts only 150 µs (0.07 τ), and the cycle cancels the L/R decay. The square-wave test gives R and L from one run. It also gives the dead-time loss without a value of the dead time, and the gain of the high state of each current channel. Code: `smol_motor_id.c` (`MOTOR_ID_MODE_SQ`, `smol_motor_id_prepare_sq`, `_evaluate_sq`). Console and sim command: `id_sq`.

## 1. Command

`id_sq [pair 0..2] [n1_cc 1..31] [n2_cc 1..31] [half_loops 20..200] [cycles 1..1024]`, defaults `0 12 6 160 256`.

- Pair 0 = A->B, 1 = B->C, 2 = C->A. The third terminal is off (floating).
- The settle phase is the same as in the pulse test: 200 loops at cc 625 / 625, and the second half gives the baseline.
- Then an alignment phase of 10000 loops (0.5 s) at level 1. The rotor goes to the position where the pair current gives no torque. Nothing is added in this phase.
- One cycle has 4 parts of `half_loops` loops. All drive parts have the same current direction, so the rotor stays at the alignment position:

| Part | X / Y cc | Current |
|---|---|---|
| 0: drive V1 | 625 + n1 / 625 − n1 | approx. 0 → I1 |
| 1: freewheel | 0 / 0 (both low sides on, no edges) | I1 → approx. 0 |
| 2: drive V2 | 625 + n2 / 625 − n2 | approx. 0 → I2 |
| 3: freewheel | 0 / 0 | I2 → approx. 0 |

- The pair voltage in a drive part is V = 2n / 1250 · VBUS. Defaults at 20 V: V1 0.384 V, V2 0.192 V. The end currents for a single winding are approx. 0.26 A and 0.13 A. A part is 8 ms (approx. 4 τ). One cycle is 32 ms, and 256 cycles take 8.2 s plus the 0.5 s alignment.
- **Why one direction.** The first version had 8 parts (+V1, −V1, +V2, −V2, each with a freewheel). On the board, the stepper rotor moved by 180° electrical at each sign change (the equilibrium for −i is 180° from the one for +i). The back-EMF made a 285 Hz oscillation, the end current was approx. 85 mA instead of 260 mA, and the freewheel current did not decay. The sim did not show this (no detent torque, and the sim rotor did not move enough).
- For the series pair C-A (2 windings), use n 24 / 12 to get the same currents.
- The first cycle is not added.
- The abort limit of 1 A (`MOTOR_ID_ABORT_A`) applies. The n limit of 31 keeps the duty difference at max. 5 % (`MOTOR_ID_DC_DUTY_MAX`).
- RAM: the segment buffer has space for 8 × 200 × 6 floats (38 kB). The board build has bss 183 kB.

## 2. Principle

- **Drive.** Both legs switch. Below the full-swing current (`i_s` = C · VBUS / t_d, approx. 0.45 A in the sim), the dead-time loss is proportional to the current. Thus it is a series resistance R_dt, and the drive gives τ_sw = L / R_eff and I_f = V / R_eff with R_eff = R + R_dt. The curve shape cannot separate R and R_dt.
- **Freewheel.** No edges, thus no dead-time loss: τ_0 = L / R. R includes the winding, 2 FETs and 2 shunts.
- L is the same in both parts (the same current range). Thus L = τ_sw · R_eff, R = L / τ_0, R_dt = R_eff − R. The dead time and the node capacitance are not necessary.
- **Gain of the high state.** At 50 % duty, sample 0 is in the high state and sample 1 in the low state. In the freewheel, both are in the low state. For each terminal: gain_hi / gain_lo = (sample 0 / sample 1 in the drive) / (sample 0 / sample 1 in the freewheel). Level 1 minus level 2, so that the offsets cancel. In the freewheel, sample 1 is 8.33 µs after sample 0, and the fit corrects for the decay in this time.

## 3. Evaluation (core 0)

For each part, the value at loop k is the mean of X0, X1, −Y0 and −Y1. k = 0 is 2 loops after the output change (output delay). The 4 samples have different time offsets. A sum of exponentials with the same τ is again one exponential with that τ, thus the mean does not change τ or the end value.

1. Pass 1: for each freewheel part, fit c + a · e^(−t/τ_0) from k = 3 (the common-mode step and the output delay). Then a fit with τ_0 fixed for each sample of X and Y. The end values of each sample of each drive part: the mean of the last quarter.
2. The gain ratio of the high state for X and Y (section 2). It is used if it is between 0.5 and 2.
3. Pass 2: in the drive parts, divide sample 0 of X and Y by the gain ratio. Then all 4 samples have the gain of the low state, as in the freewheel. Fit I_f + a · e^(−t/τ_sw) from k = 2.
4. R_eff = (V1 − V2) / (I_f1 − I_f2). The difference cancels the amplifier offset and a constant dead-time voltage error V_e. The constant c = offset − V_e / R_eff is printed.
5. L = τ_sw · R_eff for each drive part. R = L / τ_0 for each level. R_dt = R_eff − R for each level.
6. Check: a line fit over 8 points from k = 2 gives di/dt, and L di/dt = V − R_eff · (i − c) gives a second L. It is noisy (8 points).

The result line: `motor id: sq result pair X-Y R ... Ohm (without edges), R_eff ... Ohm (switching), L ... mH`.

## 4. Sim results (`board.cfg`, `stepper_17hs16.cfg`, 20 V)

The rows of the table are for the first version (8 parts, + and − current). Unipolar version, table, 256 cycles: A-B R 1.275 Ω, L 2.428 mH; B-C R 1.318 Ω, L 2.397 mH; C-A (n 24/12) R 2.516 Ω, L 4.801 mH. This is within 1–3 %, a little more noise than the 8-part version.

Sim true values: R = r_winding + 2 (r_on + r_shunt) = 1.302 Ω (2.582 Ω for C-A). L = l_m ± l_2 at theta0 0: A-B 2.49, B-C 2.39, C-A 4.88 mH. `gain_hi` 1.03 / 0.875 / 1.11 (A / B / C).

| Run | R | R_eff | R_dt (V1 / V2) | L | Gain high / low (X, Y) |
|---|---|---|---|---|---|
| A-B, ideal sense, 32 cycles | 1.299 Ω | 1.453 Ω | 0.148 / 0.160 Ω | 2.478 mH | 1.002, 1.002 |
| A-B, ideal sense, `t_off_ns` 268 (no dead time) | 1.305 Ω | 1.322 Ω | 0.015 / 0.018 Ω | 2.493 mH | 1.001, 1.001 |
| A-B, table, 32 cycles | 1.387 Ω | 1.473 Ω | 0.133 / 0.039 Ω | 2.622 mH | 1.048, 0.869 |
| A-B, table, 128 cycles | 1.299 Ω | 1.437 Ω | 0.130 / 0.145 Ω | 2.483 mH | 1.024, 0.873 |
| B-C, ideal sense, 32 cycles | 1.306 Ω | 1.453 Ω | 0.142 / 0.153 Ω | 2.403 mH | 0.997, 1.000 |
| B-C, table, 32 cycles | 1.309 Ω | 1.466 Ω | 0.166 / 0.147 Ω | 2.416 mH | 0.881, 1.130 |
| B-C, table, 128 cycles | 1.295 Ω | 1.453 Ω | 0.150 / 0.166 Ω | 2.373 mH | 0.876, 1.112 |
| C-A, ideal sense, n 12/6, 32 cycles | 2.551 Ω | 2.747 Ω | 0.174 / 0.218 Ω | 4.840 mH | 1.000, 0.997 |
| C-A, table, n 12/6, 32 cycles | 2.267 Ω | 2.639 Ω | 0.176 / 0.569 Ω | 4.326 mH | 1.070, 1.009 |
| C-A, table, n 24/12, 128 cycles | 2.533 Ω | 2.708 Ω | 0.151 / 0.197 Ω | 4.796 mH | 1.101, 1.039 |

- **The method works.** In ideal sense mode, R is within 0.3 % (single windings) and 1.2 % (C-A), and L is within 0.6 % (single windings) and 0.8 % (C-A).
- **R_dt is found without a dead-time value.** With the dead time, R_dt is 0.14–0.17 Ω for a single winding. Without the dead time (`t_off_ns` 268), it is 0.015–0.018 Ω (the remainder is probably the 20 ns terminal ramp). R_dt is approx. the same at the 2 levels, as expected below `i_s`.
- **The gain of the high state is measured.** With 128 cycles: A 1.024 / 1.039 (true 1.03), B 0.873 / 0.876 (true 0.875), C 1.112 / 1.101 (true 1.11). This is the open item of `sample0-current.md` 11.3. The correction removes the gain error from R_eff and L.
- **Noise.** With 32 cycles (2 s per pair) in table mode, R and L can be wrong by 5–10 %, mostly at the small level V2. With 128 cycles (8 s per pair), they are within 0.5–2 %. C-A needs n 24 / 12 (the same currents as a single winding).
- **The sim noise of the freewheel is probably too high.** At cc 0, the sim uses the table at cc 25 (the lookup clamps). There, the board table has A0 +0.27 A and a noise of 69 / 95 mA (A0 / A1), because at cc 25 the sample is approx. 2 µs after a fall edge. On the board, a static-low terminal has no edges. This is not measured.

## 5. Compared with the pulse test

The sim pulse test (`id_auto 2048`) gives A-B 2.654, B-C 2.511, C-A 5.112 mH, which is 4–7 % above the sim true L (`simulator-design.md` 7.1.1). The square-wave test with 128 cycles is within 2 % in table mode. The pulse test is a small-signal test at approx. 20 mA. The square-wave test is at 0.13–0.26 A.

## 6. Board results (unipolar version, 20 V, 2026-11-18)

Board: rpi2350-tmc6200 after the VS/VCP rework, 20 V table, 17HS16. Commands: `id_sq 0 12 6 160 256`, `id_sq 1 12 6 160 256`, `id_sq 2 24 12 160 256`. Logs and plots: session scratchpad (`sq1_<pair>.log`, `sq1_<pair>_dump.log`, `sq1_<pair>.png`).

| Pair | R (L / τ_0) | R_eff | L from τ | L from initial slope (V1 / V2) | τ_0 / τ_sw (V1) | Gain high / low (X, Y) |
|---|---|---|---|---|---|---|
| A-B | 1.163 Ω | 1.454 Ω | 3.43 mH | 3.06 / 3.68 mH | 2.98 / 2.37 ms | A 0.925, B 0.863 |
| B-C | 1.205 Ω | 1.585 Ω | 2.78 mH | 2.70 / 2.42 mH | 2.32 / 1.77 ms | B 0.887, C 1.110 |
| C-A | 2.569 Ω | 2.779 Ω | 6.93 mH | 4.71 / 3.40 mH | 2.67 / 2.58 ms | C 1.098, A 1.176 |

References: LCR 1.25–1.32 Ω per winding (approx. 1.27–1.34 Ω with 2 FETs and 2 shunts). DC test R_eff 1.33–1.51 Ω (A-B). Pulse test (`id_auto 2048`): A-B 2.62, B-C 2.84, C-A 5.82 mH. DC-test gains high / low: A 1.03, B 0.875, C 1.11.

- **The unipolar cycle removes the large rotor oscillation.** The end currents are 247–283 mA and 120–144 mA, as calculated.
- **R_eff agrees with the DC test.** The level difference cancels the offsets.
- **The gains of B and C agree with the DC test** (B 0.863 / 0.887, C 1.110 / 1.098). The gain of A does not (0.925 in A-B, 1.176 in C-A, DC test 1.03).
- **R without edges is 9–13 % below the LCR value for the single windings**, and R_dt (0.29–0.39 Ω) is 2–3 times the sim value.
- **The board decays are not single exponentials.** τ depends on the start of the fit window (`fitwin.py` in the scratchpad, fit start k = 3, 10, 20, 40):

| Part | A-B | B-C | C-A | Sim A-B |
|---|---|---|---|---|
| Drive V1 | 2.38, 2.65, 2.94, 2.65 ms | 1.52, 1.64, 2.19, 4.64 ms | 2.65, 3.17, 4.38, 4.30 ms | 1.74, 1.76, 1.74, 1.79 ms |
| Freewheel V1 | 2.97, 3.45, 4.38, 6.06 ms | 2.29, 2.36, 2.32, 2.38 ms | 2.75, 3.14, 3.73, 5.67 ms | 1.91, 1.91, 1.91, 1.93 ms |

  In the sim, τ is constant within ±3 %. On the board, it changes by up to a factor of 2 (A-B freewheel, B-C drive). X and −Y separately show the same trend, thus it is a change of the pair current, not a common offset drift. Because R = L / τ_0 = τ_sw · R_eff / τ_0, the R and L values of the table depend on the fit window and are not reliable.
- **Rotor motion is probably not the cause.** The floating terminal sees the back-EMF of the other winding, which is in quadrature to the aligned winding, thus it is a rotor-velocity signal. In the A-B test (floating C), its noise is 1.4 mA rms, the same as the sim, but the A-B freewheel has the largest window dependence. In the B-C test (floating A), there is a 2.4 kHz oscillation in the freewheel and a step approx. 2.7 ms after each drive start (at both levels, thus at a time, not at a current). 2.4 kHz is too fast for the rotor. Cause not known.
- **Probable cause: the motor iron.** Eddy currents (the rotor is solid) and a current-dependent L give a response with more than one time constant. The early slope (L 2.4–3.7 mH) and the pulse test (2.6–2.8 mH, 150 µs plateaus) are at shorter times. This is not confirmed.
- **Static-low offsets.** In the freewheel, sample 0 has an offset of approx. +190 mA (A) and +215 mA (B, C); sample 1 approx. +20..+90 mA. In the mean of X and −Y, they cancel to approx. 0. The free offset of the fits removes the remainder.

### 6.1 Investigation of the multi-exponential decay

Tools (session scratchpad): `eddyfit2.py` fits a linear model to the full periodic waveform (all 4 parts at the same time, sample 1 of X and −Y only, thus all values in the low state, 2 offsets: drive state and freewheel state). Model 1: 1 pole (R, R_dt in the drive, L, V_e). Model 2 (eddy currents): R, R_dt, a series Lσ, and Lm parallel to R_fe (2 poles). The firmware limit of `half_loops` is now 400 (20 ms parts, the same RAM as before).

- **Linearity.** The normalized V1 and V2 waveforms have the same shape within the noise. Thus the system is approximately linear between 0.13 and 0.26 A.
- **Check of the fit on the sim.** The 1-pole model gives R 1.306 Ω, R_dt 0.158 Ω, L 2.503 mH (truth 1.302 Ω, 2.49 mH), rms 3.2 mA. The eddy model gives no better rms, as expected.
- **Board results:**

| Run | Firmware R / R_eff / L | 1-pole fit R / R_dt / L, rms | Eddy fit R / R_dt / Lσ + Lm, R_fe, rms | τ_0 / τ_sw (firmware) |
|---|---|---|---|---|
| A-B, 160 loops, 0.25 A | 1.163 / 1.454 Ω / 3.43 mH | 1.275 / 0.184 Ω / 3.32 mH, 5.6 mA | 1.297 / 0.067 Ω / 1.56 + 1.91 mH, 1.9 Ω, 4.2 mA | 2.98 / 2.37 ms = 1.26 |
| A-B, 400 loops, 0.25 A | 1.120 / 1.469 Ω / 3.06 mH | 1.137 / 0.349 Ω / 3.07 mH, 4.7 mA | 1.142 / 0.338 Ω / 1.79 + 1.14 mH, 1.6 Ω, 4.4 mA | 2.72 / 2.12 ms = 1.28 |
| A-B, 400 loops, 0.54 A (n 24 / 12) | 1.028 / 1.364 Ω / 2.56 mH | 1.063 / 0.312 Ω / 2.55 mH, 5.7 mA | 1.070 / 0.301 Ω / 1.39 + 1.05 mH, 2.2 Ω, 4.9 mA | 2.48 / 1.89 ms = 1.32 |
| B-C, 400 loops, 0.25 A | 1.151 / 1.571 Ω / 2.77 mH | fit did not converge | fit did not converge | 2.44 / 1.77 ms = 1.38 |

- **The eddy model does not explain the board.** It lowers the rms only a little (to 4.2–4.9 mA, sim 3.1 mA), and its R changes with the part length (1.297 Ω at 8 ms, 1.142 Ω at 20 ms). The cause of the extra time constants is still not known.
- **R, R_eff and L decrease with the current** (0.25 A to 0.54 A: R_eff −7 %, R −8 %, L −16 %). A part of the L decrease can be iron saturation. R should not change with the current.
- **The absolute current gain is not calibrated.** The firmware uses the nominal gain (20 × 5 mΩ). In the freewheel, both terminals carry the same series current, but the readings differ: B-C: B 242 mA, C 199 mA (20 %); A-B: A 230 mA, B 221 mA (4 %). R_eff, R (= τ_sw R_eff / τ_0) and L all scale with the gain of the pair. A gain error of 10–15 % is sufficient to explain the low R. Thus an absolute R and L from this board needs a gain calibration with a known current first.
- **Values that do not need the gain:** τ_0, τ_sw and τ_0 / τ_sw = R_eff / R. On the board, R_eff / R is 1.26–1.38 (sim 1.10). With R from the LCR (approx. 1.31 Ω with the FETs and shunts), R_dt is 0.34–0.50 Ω and L = τ_0 · R is 3.2–3.9 mH (1-pole). These values depend on the fit window (section 6).

### 6.2 Rotor motion from the encoder (2026-11-19)

`id_sq` now records the AS5047D angle (`smol_motor_id_set_mag`, called by core 1 before each step with the newer of the 2 angle readings). The angle is unwrapped and relative to the start of the test. 1 count = 360 / 16384° mechanical = 1.099° electrical (50 pole pairs). The evaluation prints the alignment move, the min and max in the added cycles, the mean angle at the start and the end of each part, and the mean of each cycle. `id_sq_dump` has a 7th column: the mean angle of each loop of the cycle, relative to the end of the alignment.

Sim check: the sim rotor is locked by default (`locked 1`). With `locked=0 theta0_deg=0.9`, the alignment moves the rotor by −41 counts (−45.0° el.), with an overshoot to −58 counts, and in the cycles the rotor does not move. With `cog_nm=0.015`, the result is the same: the sim cogging has its equilibrium on the winding axis.

Board (20 V, 0 invalid readings):

| Run | Alignment move | Range in the added cycles | Mean over the cycles, peak-peak |
|---|---|---|---|
| A-B, 8 ms parts, 0.25 A | +68 counts (74.7° el.) | 15 counts (16.5° el.) | 4.8 counts (5.2° el.) |
| B-C, 8 ms parts, 0.25 A | −66 counts (72.5° el.) | 12 counts (13.2° el.) | 1.2 counts (1.3° el.) |
| C-A, 8 ms parts, n 24 / 12 | −111 counts (121.9° el.) | 18 counts (19.8° el.) | 9.3 counts (10.2° el.) |
| A-B, 20 ms parts, 0.25 A | −125 counts (137.3° el.) | 16 counts (17.6° el.) | 6.1 counts (6.7° el.) |

- **The rotor moves in each cycle.** The angle follows the current (scratchpad `angles.png`). In the 20 ms run of A-B: at 0 A (end of the freewheel), the rotor is at approx. +3.5° el. (the detent position). At 250 mA it is at approx. −2° el., and at 125 mA at approx. +1° el. After each current change, the rotor goes to the new equilibrium in approx. 5 ms and rings with a period of approx. 3.5 ms (approx. 285 Hz). This agrees with the 255 Hz peak in the residuals of the current fits (section 6).
- **Cause:** on this motor, the detent position and the winding axis of the pair are approx. 5° el. apart. When the current is low, the detent torque pulls the rotor away from the winding axis. When the current increases, the winding pulls it back. The sim cogging does not have this offset.
- **Agreement with the decay results:** B-C has the smallest synchronous motion (1.2 counts) and is the only pair with a constant freewheel τ (section 6). A-B and C-A have more motion and a τ that depends on the fit window.
- **Size of the back-EMF (estimate):** the peak speed from the smoothed angle is 0.9–1.5 rad/s mechanical (A-B, C-A; for B-C, the value is mostly encoder noise). With k = ψ_m · Np = 0.225 V s/rad (the sim value, not measured) and an angle of 5° el. from the winding axis, e = k ω sin 5° is approx. 18–30 mV. This is 5–15 % of the pair voltage, and in the freewheel tail it is of the same size as R · i (for example 65 mV at 50 mA). Thus the motion is sufficient to change τ_0 and τ_sw. The dL/dθ term (saliency) is not included in this estimate.
- **Correction with the angle: not successful.** An equation-error fit in integral form (L Δi + R ∫i dt + a Δ(θ²/2) + b Δθ = ∫v dt, free offset for each state) fails already on the sim data without motion (R 0.57–1.19 Ω, true 1.30 Ω). The free offsets and ∫i dt are almost collinear when the current is constant. Thus its board results are not used.

### 6.3 Fit with the back-EMF from the encoder angle (2026-11-19)

Tool (`notes/motor-id-scripts/`): `bemffit.py dump.npy H pair n1 n2 vbus shift`. It is an output-error fit (not the equation-error fit of 6.2). It simulates the periodic current of the 4 parts in loop steps: L (i[s+1] − i[s]) / dt = u − R_x i[s] − ψ (cos(θ[s+1] − θ_w) − cos(θ[s] − θ_w)) / dt. The values are:
- u = V − V_e and R_x = R + R_dt in the drive. u = 0 and R_x = R in the freewheel.
- θ is the electrical angle from the dump (7th column, 50 pole pairs). It is moved by `shift` loops for the encoder delay.
- The periodic steady state is calculated exactly (linear recursion).

The fit uses sample 1 of X and −Y (low state) and one offset for each state (drive, freewheel). The parameters are R, R_dt, L, V_e, ψ and θ_w (Levenberg-Marquardt, start values of θ_w from −60 to +60° el.).

**Sim changes for the check:** the new parameter `cog_offset_deg` moves the cogging equilibrium away from the winding axis (default 0, the old behavior). The new parameter `mag_noise_counts` adds Gaussian noise to the encoder (default 0). Without noise, the mean angle over the cycles has integer counts only, which is too coarse for dθ/dt. The real encoder has noise, thus its mean has a finer resolution.

**Sim check** (`locked=0`, 256 cycles, A-B, truth R 1.302 Ω, L 2.49 mH, ψ 4.5 mWb):

| Run | Motion (peak-peak of the mean) | Without EMF: R / R_dt / L, rms | With EMF: R / R_dt / L / ψ, rms |
|---|---|---|---|
| `cog_offset_deg` 0 | 0 | 1.304 / 0.157 Ω / 2.534 mH, 4.40 mA | the same |
| 10, `mag_noise_counts` 1.5 | 4.0 counts | 1.314 / 0.168 Ω / 2.576 mH, 3.42 mA | 1.311 / 0.153 Ω / 2.541 mH / 1.2 mWb, 3.18 mA |
| 20, `mag_noise_counts` 1.5 | 12.0 counts | 1.803 / −0.437 Ω / 3.576 mH, 7.21 mA | 1.308 / 0.161 Ω / 2.506 mH / 4.19 mWb, 3.26 mA |
| 20, no encoder noise | 12 counts | 1.794 / −0.431 Ω / 3.565 mH, 7.84 mA | 1.401 / 0.060 Ω / 2.628 mH / 3.33 mWb, 4.88 mA |

With encoder noise, the EMF fit removes the error of the rotor motion: R within 0.5 %, L within 0.7 %, ψ 7 % low. If the motion is small (10° offset), ψ is not determined, but R and L are correct.

**Board** (dumps of 6.2, shift 2.5 loops; the shift 0 / 2.5 / 5 changes R by less than 1 %):

| Run | Without EMF: R / R_dt / L, rms | With EMF: R / R_dt / L, rms | ψ, θ_w |
|---|---|---|---|
| A-B, 8 ms parts | 1.175 / 0.360 Ω / 2.987 mH, 4.25 mA | 1.139 / 0.403 Ω / 2.673 mH, 3.55 mA | 1.2 mWb, +34.5° (not determined) |
| A-B, 20 ms parts | 1.133 / 0.370 Ω / 3.104 mH, 4.84 mA | 1.102 / 0.403 Ω / 2.651 mH, 4.40 mA | 6.3 mWb, −7.2° |
| B-C, 8 ms parts | 1.172 / 0.408 Ω / 2.796 mH, 1.77 mA | 1.169 / 0.410 Ω / 2.784 mH, 1.76 mA | not determined (small motion) |
| C-A, 8 ms parts, n 24 / 12 | 2.667 / 0.026 Ω / 7.329 mH, 4.97 mA | 2.362 / 0.408 Ω / 6.021 mH, 3.48 mA | 5.5 mWb, −13.6° |

- **The EMF fit makes the pairs consistent.** R_dt is 0.403–0.410 Ω in all 4 runs (without EMF: 0.026–0.408 Ω). The C-A R (2.362 Ω) is near the sum of A-B and B-C (2.27–2.31 Ω).
- **L now agrees with the pulse test** (`id_auto 2048`: A-B 2.62, B-C 2.84, C-A 5.82 mH): A-B 2.65–2.67, B-C 2.78, C-A 6.02 mH. Before, A-B was 2.99–3.10 and C-A 7.33 mH. The 2 tests use the same current gain, thus this agreement is not an absolute check.
- **ψ is 5.5–6.3 mWb** where the motion is large (A-B 20 ms, C-A). This is near the sim value of 4.5 mWb. It is not determined where the motion is small.
- **R is still 11–16 % below the LCR value** (1.27–1.34 Ω with the FETs and the shunts): 1.10–1.17 Ω for a single winding. The rotor motion is not the cause of this difference. A probable cause is the absolute current gain (6.1, not calibrated). R and L scale with 1 / gain, thus τ_0 = L / R does not depend on the gain: A-B 2.41 ms, B-C 2.38 ms. With R from the LCR, L = τ_0 · R ≈ 3.1 mH.
- **The A-B residuals are larger than the sim** (3.6–4.4 mA, B-C 1.8 mA). A part of the motion is not in the model (for example the saliency term i dL/dt, or a different motion in each cycle; the fit uses the mean angle).
- Note: in `angles.png` (6.2), the current curve of B-C and C-A is the A-B pair current (wrong columns). The angle curves are correct.

### 6.4 Fit with all 4 samples (2026-11-19)

`bemffit.py ... shift [samples 1|4|4f]` (default 4). In mode 4, each of X0, X1, Y0, Y1 is a channel: y = sign · g · i(t) + offset. The sign is +1 for X and −1 for Y. Sample 1 is 1/6 loop after sample 0, and i(t) is interpolated.
- **Gains:** the low-state gain of X is 1 + dg, and of Y it is 1 − dg. The mean low-state gain is the current unit, because the absolute gain cannot be found. In the drive, sample 0 has the gain g · h (h = gain high / low). In the freewheel, both samples are in the low state.
- **Offsets:** 8 offsets (each channel and state), solved linearly.
- **Mode 4f:** it adds a freewheel gain factor f for each terminal (static low at cc 0, outside the `id_cal` range 25..1225). The current is continuous at each part change, thus f can be found.

**Sim** (`simcogn20`, truth R 1.302 Ω, L 2.49 mH, gain_hi A 1.03, B 0.875, equal low-state gains): R 1.311 Ω, R_dt 0.154 Ω, L 2.502 mH, ψ 4.17 mWb, low-state gains A 1.000, B 1.000, high / low A 1.048, B 0.873. Mode 4f gives the same values and f = 1.007 / 0.995.

**Board** (shift 2.5 loops, with EMF):

| Run | Mode | R / R_dt / L | ψ, θ_w | Low-state gain X / Y | High / low X / Y | Freewheel f X / Y |
|---|---|---|---|---|---|---|
| A-B, 8 ms parts | 4 | 1.099 / 0.436 Ω / 2.580 mH | not determined | A 0.996 / B 1.004 | A 0.988 / B 0.886 | |
| A-B, 20 ms parts | 4 | 1.076 / 0.419 Ω / 2.608 mH | 4.89 mWb, −9.4° | A 1.015 / B 0.985 | A 0.994 / B 0.886 | |
| A-B, 20 ms parts | 4f | 1.066 / 0.428 Ω / 2.597 mH | 4.48 mWb, −10.3° | A 1.007 / B 0.993 | A 1.000 / B 0.877 | A 1.010 / B 0.970 |
| B-C, 8 ms parts | 4 | 1.168 / 0.417 Ω / 2.793 mH | not determined | B 1.077 / C 0.923 | B 0.876 / C 1.119 | |
| B-C, 8 ms parts | 4f | 1.147 / 0.431 Ω / 2.767 mH | not determined | B 1.069 / C 0.931 | B 0.877 / C 1.103 | B 0.998 / C 0.968 |
| C-A, 8 ms parts, n 24 / 12 | 4 | 2.208 / 0.561 Ω / 5.553 mH | 3.70 mWb, −18.9° | C 0.979 / A 1.021 | C 1.112 / A 1.097 | |
| C-A, 8 ms parts, n 24 / 12 | 4f | 2.251 / 0.528 Ω / 5.583 mH | 3.59 mWb, −19.7° | C 0.995 / A 1.005 | C 1.101 / A 1.121 | C 0.988 / A 1.047 |

- **The fit works on the sim.** gain_hi is within 2 % of the truth, and R and L are as accurate as with sample 1 only.
- **gain_hi of B and C is consistent between the pairs** and agrees with the DC test: B 0.876–0.886 (DC 0.875), C 1.10–1.12 (DC 1.11). The gain_hi of A is not consistent: 0.99–1.00 in A-B and 1.10–1.12 in C-A (DC 1.03). This agrees with the firmware ratio of section 6 (A 0.925 / 1.176).
- **The low-state gains are not a constant for each channel.** The ratios around the 3 pairs must multiply to 1: A/B · B/C · C/A = 1.014 · 1.149 · 0.990 = 1.153 (mode 4f; mode 4: 1.11–1.16). B-C has B 15 % above C, and the other 2 pairs have ≤ 3 %. Thus the KCL method for the relative channel gains (a rotating vector with all 3 terminals) needs a gain model that depends on more than the channel. The freewheel factor f (0.97–1.05) does not explain the difference. Cause not known. B-C is also the pair with the oscillation and the step on the floating terminal A (section 6).
- **R and L change little** compared with the sample-1 fit (6.3): R 1.07–1.17 Ω, R_dt 0.42–0.44 Ω (C-A 0.53–0.56 Ω), L A-B 2.58–2.61, B-C 2.77–2.79, C-A 5.55–5.58 mH (sample 1: 6.02 mH, pulse test 5.82 mH).
- **ψ is only determined in A-B with 20 ms parts (4.5–4.9 mWb) and in C-A (3.6–3.7 mWb)**, where the rotor motion is largest.
- **The A channels have 2–3 times the residual of B and C** (A0 / A1 6.8–8.6 mA rms, B and C 2–3 mA, except C0 in B-C 6.2 mA). The sim shows the same for A (5.7–6.0 mA), because the sim uses the board table noise at cc 25 for the freewheel (section 4). Thus the cause is probably the A channel near cc 0.

### 6.5 Assumption: equal and constant gains in the high and the low state (2026-11-19)

Project decision: the gains of a current channel in the high and the low state are equal and constant. Thus:
- `bemffit.py` has the new default mode `4c`: one gain for each terminal in all states and samples (g_X = 1 + dg, g_Y = 1 − dg), no gain_hi, no freewheel factor. The modes 4, 4f and 1 stay for comparison.
- `id_sq` in the firmware still calculates the high / low ratio of sample 0 to sample 1, but only prints it ("check only, not used"). `_sq_gain_hi` stays 1, thus sample 0 is not corrected.
- The sim `board.cfg` now has `gain_hi` 1 / 1 / 1. Before, it had the DC-test values 1.03 / 0.875 / 1.11 (`-s gain_hi.N=...` sets them again). With the old values, the mode-4c fit of `simcogn20` had a small bias: R 1.306 Ω, R_dt 0.188 Ω (mode 4: 0.154 Ω), L 2.527 mH. With `gain_hi` 1 (`simg1`, `locked=0 cog_offset_deg=20 mag_noise_counts=1.5`, 256 cycles): R 1.312 Ω, R_dt 0.147 Ω, L 2.496 mH, ψ 4.16 mWb, gains A 1.003 / B 0.997, rms 4.45 mA. The firmware check ratio is A 1.031, B 0.986. The sim results of sections 4–6.4 are with the old `gain_hi` values.

Board, mode 4c (shift 2.5 loops, with EMF):

| Run | R / R_dt / L | ψ, θ_w | Gain X / Y | rms |
|---|---|---|---|---|
| A-B, 8 ms parts | 1.092 / 0.491 Ω / 2.642 mH | not determined | A 1.013 / B 0.987 | 5.56 mA |
| A-B, 20 ms parts | 1.078 / 0.462 Ω / 2.660 mH | 3.49 mWb, −13.3° | A 1.035 / B 0.965 | 6.72 mA |
| B-C, 8 ms parts | 1.168 / 0.426 Ω / 2.806 mH | not determined | B 1.039 / C 0.961 | 5.01 mA |
| C-A, 8 ms parts, n 24 / 12 | 2.229 / 0.409 Ω / 5.339 mH | 3.44 mWb, −21.5° | C 0.982 / A 1.018 | 6.39 mA |

- R changes by less than 1 % compared with mode 4 (6.4). R_dt of the single windings increases by 0.01–0.07 Ω, L by 0.5–2 %. The C-A L decreases by 4 % (5.34 mH; pulse test 5.82 mH).
- The rms increases by 0.4–1.2 mA, mostly in B0 and C0 (the channels with the largest measured ratio, 0.88 and 1.11).
- The channel ratios around the 3 pairs are nearer to a closed loop than in mode 4: A/B · B/C · C/A = 1.026 · 1.080 · 0.964 = 1.068 (with the 20 ms A-B run: 1.117). In mode 4 it was 1.11–1.16.

### 6.6 Incremental estimator in the servo loop (2026-11-19)

Code: `firmware_rpico/src/smol_motor_id_kf.c`, `.h`. Plan: `servo-motor-model.md`, sections 5 and 6.

**Command:** `id_sq [pair] [n1] [n2] [half_loops] [cycles] [stop]`. stop is the limit of the relative standard deviation of R and L in 0.01 % units (for example 200 = 2 %). 0 = no early stop. cycles is the hard limit.

**Model:** the same as `bemffit.py` mode 1 without the back-EMF. One loop step: `i[s+1] = a i[s] + b u + c`.
- Drive: `a_d = exp(−(R + R_dt) dt / L)`, `u = V1` or `V2`, `c = −b V_e`.
- Freewheel: `a_f = exp(−R dt / L)`, `u = 0`, `c = 0`. `b = (1 − a_d) / (R + R_dt)` (zero-order hold, exact).
- Measurements: `y_j = (X_j − Y_j) / 2` minus the baseline. `y0 = i[s] + o`, `y1 = i[s] + (1/6)(i[s+1] − i[s]) + o`. One offset o for the drive and one for the freewheel.
- The first 3 loops of each part give no update.

**Filter:** an EKF with 7 states: the current, A_d, A_f, B, C_d and the 2 offsets. The states use `a = 1 − κ A`, `b = β0 B` and `c = β0 C_d`. Thus all are approx. 1, and float32 is sufficient.
- The products a · i and the sample-1 term make it an EKF. Only the current has process noise. The parameters are constants.
- Each sample is a scalar update. There is no matrix inverse.
- The prediction changes only row and column 0 of P.
- The measurement noise r is the variance of y in the second half of the settle phase.
- Start values: L 3 mH, R 1.5 Ω, relative sd 50 %.

**Execution:**
- Core 1 runs `sqkf_step` in the servo loop, from cycle 1 on (in RAM, float only, no libm). `tools/check_core1_ram.py`: no flash references.
- At the end of each cycle, core 1 copies x and P into a snapshot (sequence counter).
- Core 0 reads the snapshot and calculates R, R_dt, L, V_e and their standard deviations (delta method, multiplied by √max(1, NIS)). It sets the stop request when both relative standard deviations are below the limit (from cycle 4 on). Core 1 then stops at the end of its current cycle.
- The old evaluation (section 3) still runs after the test, on the same cycles.
- The time per loop on the board is approx. 30 µs, not the estimate of 4–7 µs (6.7).

**Sim, locked rotor** (`board.cfg`, `stepper_17hs16.cfg`, 20 V). The values of the sim pair A-B are approx. R 1.30 Ω, L 2.49 mH, R_dt 0.15 Ω.

| Run | Cycles | R | R_dt | L | NIS |
|---|---|---|---|---|---|
| A-B, no stop | 64 | 1.3265 (sd 0.020) Ω | 0.137 (sd 0.022) Ω | 2.499 (sd 0.028) mH | 0.81 |
| A-B, stop 2 % | 37 (stop at 36) | 1.3251 (sd 0.026) Ω | 0.140 (sd 0.029) Ω | 2.473 (sd 0.035) mH | 0.81 |
| B-C, stop 2 % | 8 (stop at 7) | 1.3011 (sd 0.024) Ω | 0.162 (sd 0.027) Ω | 2.406 (sd 0.033) mH | 1.05 |
| C-A, stop 2 % | 126 (stop at 125) | 2.511 (sd 0.050) Ω | 0.205 (sd 0.056) Ω | 4.745 (sd 0.069) mH | 0.91 |

- The old evaluation of the same A-B run (64 cycles) gives R 1.388 Ω and L 2.591 mH.
- The measurement noise from the settle phase is 55 mA (A-B, C-A) and 24 mA (B-C) for one sample. Thus B-C stops after 8 cycles, and C-A (half the current, twice R and L) needs 126 cycles.

**Check of the standard deviation:** A-B, 32 cycles, 9 noise seeds (`-s seed=1..9`):

| | Mean | Scatter (sd) of the 9 results | Reported sd |
|---|---|---|---|
| R | 1.2996 Ω | 0.0247 Ω | 0.025–0.029 Ω |
| L | 2.474 mH | 0.035 mH | 0.035–0.041 mH |
| R_dt | 0.159 Ω | 0.028 Ω | 0.028–0.033 Ω |

The reported standard deviation agrees with the scatter. Thus the stop limit is a valid limit for the noise. The mean has no bias with the locked rotor.

**Sim, free rotor** (`locked=0 cog_offset_deg=20 mag_noise_counts=1.5`, A-B, 64 cycles): R 1.816 Ω, R_dt −0.442 Ω, L 3.493 mH, NIS 0.82. This is the same bias as the fit without EMF in 6.3 (1.803 / −0.437 Ω / 3.576 mH). The NIS does not show the model error, because the noise of one sample (55 mA) is much larger than the model error. Thus the standard deviation does not include a model error, and the stop can come with a biased result. On the board the rotor moves (6.2). The board results of the estimator are not correct until it has the back-EMF term.

### 6.7 Incremental estimator on the board (2026-11-19)

Firmware 7901bfa, 20 V, stored current sense table, stop at 2 % (`id_sq <pair> <n1> <n2> 160 256 200`). The rotor is free. The estimator has no back-EMF term.

| Pair, n1 / n2 | Cycles (stop) | R | R_dt | L | NIS | Noise of one sample |
|---|---|---|---|---|---|---|
| A-B, 12 / 6 | 43 (42) | 1.175 ± 0.023 Ω | 0.356 ± 0.028 Ω | 3.176 ± 0.043 mH | 1.03 | 49.4 mA |
| B-C, 12 / 6 | 16 (15) | 1.097 ± 0.021 Ω | 0.552 ± 0.024 Ω | 2.767 ± 0.037 mH | 1.48 | 23.9 mA |
| C-A, 24 / 12 | 40 (39) | 2.216 ± 0.044 Ω | 0.457 ± 0.054 Ω | 7.011 ± 0.087 mH | 1.15 | 47.0 mA |
| C-A, 12 / 6 | 233 (232) | 2.427 ± 0.048 Ω | −0.348 ± 0.076 Ω | 11.83 ± 0.14 mH | 0.93 | 51.1 mA |

Comparison with the old evaluation of the same run (section 3) and with the offline fit with EMF (6.5, mode 4c):

| Pair | Estimator R_eff / L | Old evaluation R_eff / L | Fit with EMF R_eff / L |
|---|---|---|---|
| A-B | 1.531 Ω / 3.176 mH | 1.490 Ω / 3.273 mH | 1.583 Ω / 2.642 mH |
| B-C | 1.649 Ω / 2.767 mH | 1.630 Ω / 2.804 mH | 1.594 Ω / 2.806 mH |
| C-A, 24 / 12 | 2.673 Ω / 7.011 mH | 2.599 Ω / 6.821 mH | 2.638 Ω / 5.339 mH |

- **The estimator runs and stops on the board.** A-B and C-A (24 / 12) stop after approx. 40 cycles, B-C after 16 cycles. B-C has half the noise of one sample.
- **R_eff = R + R_dt agrees within 3.5 %** with the 2 other methods. The level difference determines R_eff, and the rotor motion has a small effect on it.
- **L and the split of R_eff into R and R_dt have the bias of a model without EMF.** A-B L is 20 % above the fit with EMF, C-A L 31 %. B-C L agrees (−1.4 %): the B-C motion is small (6.2). This agrees with the sim with a free rotor (6.6).
- **The standard deviation does not include this model error.** In the A-B trace, L goes from 2.92 mH (4 cycles) to 3.18 mH (43 cycles). In the C-A trace, R goes from 3.28 Ω (4 cycles) to 2.22 Ω (40 cycles) and R_dt from −0.72 to +0.46 Ω. These changes are much larger than the reported sd. Thus a stop at 2 % does not give a result within 2 %.
- **C-A needs n1 / n2 24 / 12** (the earlier C-A runs used these values). With 12 / 6, the old evaluation also fails ("no positive conductance", I_f 211 / 224 mA, tau 7.3 / 38 ms). The estimator then gives L 11.8 mH and a negative R_dt. The loop time is not the cause: the 24 / 12 run has the same loop time and a good result.
- **B-C has NIS 1.48.** The noise of one sample is 24 mA. Thus a model error of the same size is more visible than on A-B and C-A (NIS 1.03–1.15).

**Loop time.** `loop_end_delay 0` before each run clears the statistics. `loop_end_delay` after the run prints the loop end after the PWM wrap, for all loops of the run (settle, alignment and the test cycles):

| Run | Loops | Loop end min / mean / max |
|---|---|---|
| B-C, 16 cycles | 21080 | 12.6 / 29.8 / 47.8 µs |
| C-A 12 / 6, 233 cycles | 159960 | 12.6 / 42.2 / 47.9 µs |
| C-A 24 / 12, 40 cycles | 36440 | 12.6 / 35.8 / 47.8 µs |

- Without the estimator, the loop ends at approx. 13.5 µs (`servo-loop-design.md` 3.3). The run with the most estimator loops has a mean of 42.2 µs. Thus a loop with the estimator ends at approx. 42–47 µs. The estimator takes approx. 30 µs of the 50 µs loop. The margin to the next loop is approx. 2 µs. No assert occurred.
- The code uses the FPU (`vfma.f32`, -Os). Each scalar update calculates the full H P (49 products) and changes 28 elements of P. The prediction calculates P F0ᵀ (49 products).
- The loop end goes through the windows of rules 2 and 3 (`servo-loop-design.md` 3.3: 13.9, 24.5, 30.4–30.7 and 41.0–41.3 µs). The effect on the samples is not examined.
- Possible reductions, not done:
  - Sparse H and F0: H of sample 0 has 2 elements that are not zero, H of sample 1 has 3–5, F0 has 2–4. This removes most of the 147 products of H P and P F0ᵀ.
  - -O2 for `smol_motor_id_kf.c` (unrolled loops).
  - The test needs no control. But a tracking estimator in the control state cannot use 30 µs.

## 7. Not done

- The absolute gain of the current channels is not calibrated (6.1). A DMM calibration is not planned.
- Remove the rotor motion from the test (6.2). Possible: keep a minimum current so that the rotor does not go to the detent position (for example the freewheel replaced by a low level; then R_dt is not separated). Or a mechanical rotor lock. The back-EMF fit (6.3) works offline; it is not in the firmware.
- The back-EMF fit (6.3) in the firmware (core 0, after the run). The data is already in the firmware (segment sums and the mean angle).
- The back-EMF term in the incremental estimator (6.6). The angle of one loop has 1.5 counts of noise. Thus the regressor needs a mean, for example the mean angle of each segment over the cycles so far.
- A shorter loop time of the incremental estimator (6.7: approx. 30 µs of the 50 µs loop).
- `stepper_17hs16.cfg` still has `locked 1` and no cogging offset. A free rotor with `cog_offset_deg` and `mag_noise_counts` is not the default.
- The multi-exponential decay: the rotor motion is the main cause (6.2, 6.3: with the EMF term, R_dt and L are consistent between the pairs). The remaining A-B residual is not explained.
- The gain of A: different in the A-B and the C-A tests.
- The step and the 2.4 kHz oscillation on the floating terminal A in the B-C test.
- `id_sq` is not in `id_auto`.
- A shorter part (for example 120 loops, 3 τ) to make the run faster. This is not tested.
