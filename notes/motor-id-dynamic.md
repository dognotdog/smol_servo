# Motor identification with motion (stage 2, id_dyn)

Stage 2 of `servo-motor-model.md` 7: the spin test, the J pulses, the speed levels, the speed ramps and the coasts (the heat test and the R test `id_rfix` were removed on 2026-11-29, see section 2.6). Code: `firmware_rpico/src/smol_motor_dyn.c` (core 1: `smol_motor_dyn_step`, core 0: the evaluation and the sequence). The module runs in the loop state MOTOR_ID (`smol_motor_id_select_dyn`). The rotor must turn freely. Date: 2026-11-19.

## 1. Commands

| Command | Steps | Time (sim, 17HS16) |
|---|---|---|
| `id_spin [mA] [mrev/s] [turns]` | Spin test. Default 500 mA, 200 mrev/s, 1 turn. Current limit: config `motor_i_rated_ma`, else 1500 mA | 12.9 s |
| `id_jpulse` | J pulses: J from current pulses (needs θ0 from the spin test, no J) | approx. 1–3 s |
| `id_speed` | Speed levels | 21.3 s |
| `id_ramps` | Speed ramps: J | 2.7 s |
| `id_coast [reps 1..7] [mrev/s]` | Coasts: mechanical friction. Default 3 pairs at 2500 mrev/s | 0.75 s per coast |
| `id_dyn` | Spin test, J pulses, speed levels, speed ramps, coasts | approx. 44 s |
| `dyn_param`, `dyn_set <name> <value>` | Print or set the parameters (`dyn_set j_gcm2 54`) | — |
| `dyn_dump [step]` | Angle samples of the last coast | — |
| `dyn_spin_dump` | The 2048 bins of the last spin test: samples, mean q1 and q2 for each direction | — |

Each test uses the parameters of the tests before it. Thus run them in the sequence spin test, J pulses, speed levels, speed ramps, coasts, or use `id_dyn`. The firmware has no default J (since 2026-11-25): the speed levels, the ramps, the coasts and the FOC servo refuse to start until the J pulses, the ramps or `dyn_set j_gcm2` set J. The heat test needs the cold ψ_m from the speed levels. All results are in RAM only (not stored).

## 2. Method

### 2.1 Settle phase (each test)

1. All 3 terminals go to the zero duty (cc 625).
2. The test waits until the filtered encoder angle (time constant 32 loops) stays within 2 counts for 2200 loops (110 ms).
3. The mean of the last 1000 loops is the current baseline of each terminal.
4. If the rotor does not stop in 2 s, the test stops (abort).

**Why the window is long.** In the `id_dyn` sequence, a test starts immediately after the previous test. The rotor still moves, and with the shorted windings it creeps into the detent. The time constant is approx. B_e / k_det = (k_t² / R) / k_det ≈ 16 ms (17HS16). The braking current of the creep goes into the baseline. But the encoder angle changes by less than 1 count. With a window of 10 ms, the baseline had errors of up to 7 mA, and J in the sequence was 41–47 g·cm² (true 54). With 110 ms, J is 54.4 g·cm².

### 2.2 Spin test: slow open-loop spin

- A current vector of 0.5 A turns at 0.2 rev/s, 1 turn forward and 1 turn back.
- Pass 1: the harmonics of the load angle against the raw encoder angle give the INL (1, 2 and 4 per turn, 6 coefficients, `SMOL_INL_N`). The log also prints the 3/turn amplitude, which the model does not use.
- Pass 2: the INL-corrected angle gives θ0 (mean of the 2 directions), the friction (difference of the 2 directions), and the torque current harmonics 1, 2, 4 and 8 per electrical period.
- The detent model is y(φ) = a sin hφ + b cos hφ for h = 4 and 8 (torque current). The speed loop uses y as a feedforward. The coast fit uses −k_t·y as the detent torque.

### 2.3 Speed levels: constant speeds

- Current loop (dq PI, 400 Hz, EMF feedforward) and speed loop (PI, 30 Hz) on the encoder angle. Angle tracking filter: 400 Hz.
- Levels: ±0.5, 1, 1.5 and 2.5 rev/s. The EMF at 2.5 rev/s is approx. 3.5 V. The |u| limit is approx. 4.64 V at 20 V.
- q axis: u_q − ω_e L i_d = R i_q + ψ_m ω_e gives ψ_m (R fixed).
- d axis: the frame error ε = ε0 + ω_e (t_adv − t_d) gives θ0 and the delay t_d.
- Friction from the current: k_t i_q = τ_ci sgn ω + B_i ω.

**Current sense error at speed.** The measured i_q at speed has an error of approx. −2 mA at 3 rev/s in the sim (ideal sense, no friction). The error is a sampling effect and is proportional to 1/L. A simple model (−δ·u/L with δ_eff = 2.27 µs) gives −4 mA. The cause of the difference is not fully known. The firmware does not remove this error. Thus τ_ci and B_i are "apparent" values. J (2.4) uses τ_ci and B_i, so the error cancels. The coast (2.5) gives the mechanical τ_c and B.

### 2.4 Speed ramps (J)

- Ramps 0.5 ↔ 2.0 rev/s at 500 rev/s², hold 40 ms, 10 pairs in each direction (40 ramps).
- For each ramp: J (ω̄_s − ω̄_{s−1}) = ∫ w(t) (k_t i_net − τ_ci sgn ω − B_i ω) dt.
- ω̄ is the mean speed of a tail (200 loops) from the encoder angle difference across the tail (INL corrected). The PLL speed lags and gave a bias.
- The weight w ramps up over the previous tail, is 1 between the tails, and ramps down over the own tail. A rectangular window gave a bias of +13 %.
- i_net = i_q − y(0): the detent part goes out, so the means need no complete detent periods.

### 2.5 Coasts (mechanical friction)

- The rotor turns at a constant speed (2.5 rev/s). Then the bridge goes off for 0.2 s. The firmware records the encoder angle (INL removed) in each loop.
- Model: J θ'' = −k_t y_det(θ) − τ_c sgn ω − B ω. RK4 at the loop period.
- Gauss-Newton fit with step halving (the base model and the perturbed models run together, no column buffers). Fit window: from sample 5 until the local speed is below 30 % of the start speed.
- J is fixed (4 parameters: angle, speed, τ_c, B). A fit with J free is a check.
- A result is used only if sd(τ_c) ≤ 20 % of τ_c and B > −2 sd(B). The parameters τ_c and B are the mean of the 2 direction means.

### 2.6 Heat test: heating run (removed 2026-11-29)

User decision 2026-11-29: `id_heat` (this test and the hot speed levels) and `id_rfix` are removed from the firmware, with the fixed-frame mode `DYN_HEAT`. The text below and the results in this file are the history. Board 2 log after the removal: `board2-no-heat-test-2026-11-29.log` (speed levels: psi_m 7.0500 mWb, t_d − timing −13.8 µs, loop end mean 43.96 µs, max 44.81 µs, no overrun).


- d-axis current square wave (1.0 A / 1.5 A, 10 ms per level) in a fixed frame at standstill (no torque).
- R = ΔU / ΔI of the 2 levels, in windows of 1 s. The 2 levels have the same sign, thus the dead-time voltage cancels. R_dt is not in R. The FET, shunt and trace resistance stays in R0 (not removed).
- Fit: R(t) = R0 + A (1 − exp(−t/τ)). The temperature rise is (R/R0 − 1)/α_Cu. R_th = ΔT_final / P_cu. C_th = τ / R_th.
- Then the speed levels hot (±1.0 and ±1.5 rev/s, levels of the cold test).
  - The winding cools in this test. The temperature rise of each segment is ΔT_end exp(−t/τ).
  - The ψ_m of each hot segment is compared with the cold segment at the same speed and direction. On the board, ψ_m of a segment depends on the direction by approx. 3–4 %.
  - Fit: ψ_s = ψ_c,s (1 − α_ψ ΔT_s), weight ω_e². Assumption: the rotor is at the winding temperature.

## 3. Sim results (board.cfg, stepper_17hs16.cfg, 20 V, `locked 0`)

The sim stepper: ψ_m 4.5 mWb, J 54 g·cm², τ_c 2.0 mN·m, B 0.1 mN·m·s, detent 10 mN·m at 10°.

| Value | Sense mode 0 | Encoder errors, sense mode 0 | Encoder errors, sense table (`id_cal`) | True |
|---|---|---|---|---|
| θ0 | 359.45° (0) | 49.42° | 49.42° | 50° |
| INL 1/turn | — | 10.00 at 29.0° | 9.99 at 29.1° | 10 at 30° |
| INL 2/turn | — | 4.01 at −62.3° | 3.99 at −62.3° | 4 at −60° |
| Detent (h 4) | 44.2 mA | 43.1 mA at 10.60° | 43.0 mA at 10.68° | 10 mN·m ≈ 44 mA at 10° |
| ψ_m (mWb) | 4.502–4.512 | 4.497 | 4.502 | 4.5 |
| t_d (µs) | 104.7 | 154.4 | 154.7 | 50 µs encoder delay + loop delay |
| J (g·cm²) | 54.39–54.65 ± 0.3 | 54.60 ± 0.45 | 53.41 ± 2.42 | 54 |
| τ_c (mN·m), coast | 2.04 | 2.16 | 2.02 | 2.0 |
| B (mN·m·s), coast | 0.0985–0.0996 | 0.089 | 0.096 | 0.1 |

- The encoder errors: offset 1°, INL 10 counts at 30° and 4 counts at −60°, delay 50 µs, noise 1.5 counts, detent at 10°.
- The sense table increases the J scatter: 15 g·cm² for one ramp (sense mode 0: 2–3 g·cm²).
- The coast fit with J free gives J 53.3–54.3 g·cm² without encoder noise. With the encoder noise, it scatters by approx. ±10 %.
- With the encoder noise, 1 of 6 coasts had sd(τ_c) = 27 % and was not used.
- Heat test with `-s th_c=1 -s th_r=20` (τ = 20 s, α_ψ 0.0011 1/K): τ 22.4 s, R_th 21.8 K/W, C_th 1.03 J/K. ΔT_end 47.1 K, α_ψ 0.00099 1/K. R0 is 1.32 Ω, the sim winding is 1.28 Ω (the rest is in the bridge). This gives a part of the errors.

## 4. Board results (20 V, stored current sense table, 2026-11-19)

### 4.1 Core 0 stack overflow (fixed)

The first `id_speed` on the board stopped the board. Core 0 was in the hard fault handler.

- Cause: `_eval_speed` used 4936 bytes of stack. The core 0 stack is 4 KB (`PICO_STACK_SIZE 0x1000`, SCRATCH_Y). An overflow goes into SCRATCH_X, which is the core 1 stack. Core 1 controls the bridge.
- The sim has a large stack, thus the sim did not show the error.
- Fix: the large arrays in `_eval_speed`, `_eval_spin` and `_eval_ramps` are static. The largest frame is now `_coast_fit` (1208 bytes).
- Check with `-fstack-usage` after a change to the evaluation functions.

### 4.2 Results

| Step | Value | Board | Runs |
|---|---|---|---|
| Spin test | θ0 | 238.97–239.19° el. | 3 |
| Spin test | INL | 14.27–14.28 counts at −153°, 6.80–6.90 counts at −62° | 3 |
| Spin test | Detent (h 4) | 27.9–28.1 mA (5.5 mN·m with k_t 0.195), sd over the electrical periods 2.6 mA | 3 |
| Spin test | Harmonics 1 and 2 | 24–28 mA and 18–19 mA (sim: below 1 mA) | 3 |
| Spin test | Friction at 0.2 rev/s | 63.6–64.9 mA (12.4 mN·m with k_t 0.195) | 3 |
| Speed levels | ψ_m | 3.902–3.916 mWb (k_t 0.195 N·m/A), rms 17–21 mV (sim 2.5–3.9 mV) | 4 |
| Speed levels | t_d, ε0 | 170.6–174.3 µs, 0.97–1.04° el. | 4 |
| Speed levels | τ_ci, B_i | 13.8–16.7 mN·m, 0.18–0.38 mN·m·s | 4 |
| Speed ramps | J | 19.5 ± 44 g·cm², sd of one ramp 278 g·cm²: not usable | 1 |
| Coasts | Coast fit | 3.0–4.0 ms to 30 %, τ_c 4.5–55 mN·m, B negative: not usable | 6 |
| Heat test | Run 1 (cold start) | R 1.254 → 1.303 Ω, ΔT_end 9.9 K, τ 44.8 s, R_th 6.49 K/W, C_th 6.89 J/K | 1 |
| Heat test | Run 2 (warm start) | R 1.288 → 1.327 Ω, ΔT_end 6.7 K, τ 63.2 s, R_th 5.22 K/W, C_th 12.1 J/K | 1 |
| Heat test | α_ψ | 0.00047 (one cold value), 0.00083 (segment pairs): not determined | 2 |

### 4.3 Findings

1. **The drag torque of the board motor is high.** τ_ci is 13.8–16.7 mN·m (sim 2.0). The coast deceleration (approx. 560 rev/s² from 2.4 rev/s) gives approx. 19 mN·m with J = 54 g·cm². Thus the drag is a real torque, not only a current sense error.
   - The shaft turns freely (no part touches). Thus the drag is probably not bearing friction, but the iron loss of the motor. The magnet flux in the stator teeth changes at 50 times the rotation frequency.
   - Hysteresis loss: approx. the same energy in each cycle, thus an approx. constant torque. In the model, it is a part of τ_c. This agrees with the friction of 12.4 mN·m at 0.2 rev/s (spin test).
   - Eddy current loss: a torque proportional to the speed. In the model, it is a part of B.
   - The iron loss also acts with the bridge off. Thus the coast also has this drag.
   - This explanation is not confirmed by a measurement. The sim has no iron loss model.
2. **The speed ramps and the coasts do not work with this drag.**
   - Ramps: the inertial torque at 500 rev/s² is J·α ≈ 17 mN·m, approx. equal to the friction. The friction and the harmonics 1 and 2 change with the position, and the tail windows are not complete electrical periods. The J of one ramp scatters by 278 g·cm².
   - Coast: the rotor stops in approx. 3 ms (approx. 80 counts). The fit cannot separate τ_c and B. The new rule (2.5) rejects these results.
3. **The current baseline changes between the tests.** The baselines of the 4 tests of one `id_dyn` run, terminals A, B, C (mA):

   | Test | A | B | C | A − B | C − B |
   |---|---|---|---|---|---|
   | Spin (after boot) | −91.9 | −78.7 | −78.0 | −13 | +1 |
   | Speed | −4.0 | +39.4 | +91.2 | −43 | +52 |
   | Ramps | +65.0 | +129.8 | +150.2 | −65 | +20 |
   | Coast | +110.1 | +143.1 | +178.9 | −33 | +36 |

   - The common part increases by approx. 200 mA in 40 s. KCL removes the common part.
   - The differential part changes by up to approx. 50 mA. This is large against i_q ≈ 90 mA.
   - The cause is not known. Possible causes: a temperature drift of the amplifiers, or a real current at the zero duty (different terminal voltages at 50 % duty, with the rotor held by the friction). The test cannot tell these apart.
4. **ψ_m of a segment depends on the direction** (cold, 1 rev/s: 3.970 forward, 3.905 back mWb). The rms of the ψ_m fit is 17–21 mV (sim approx. 3 mV).
5. **Heat test: the temperature rise is small.** The copper power is approx. 2.1 W. R_th is approx. 5–6.5 K/W, thus the final rise is 11–13 K. α_ψ ≈ 0.001 1/K gives only 0.6–1 % change of ψ_m. The scatter of ψ_m between the segments is larger. A rise of approx. 50 K needs approx. 9 W (approx. 2.7 A rms). This is not tested. τ, R_th and C_th of the 2 runs are different: the motor has more than one time constant (winding to stator, stator to ambient), and 60 s shows only the first part.

### 4.4 INL current sweep (2026-11-21)

Motor 17HS16-2004S-C2, rated 2.0 A. The config key `motor_i_rated_ma` (in /config.json, `cfg_set motor_i_rated_ma 2000`, `cfg_save`) stores the rated current. 0 means "not set".
- `id_spin` permits a commanded current up to this value (else 1.5 A).
- The terminal abort limit of stage 2 is the larger of 3.0 A and 1.25·√2·i_rated (3.54 A at 2.0 A), below 0.9·SMOL_ISENSE_FAULT_A. The common terminal carries up to √2 times the vector current.
- The spin is open loop (u = i·R with R from the parameters). Thus the measured current is not the commanded current. Commanded 250, 500, 1000, 1500 and 2000 mA gave 0.19, 0.46, 1.05, 1.68 and 2.29 A (rms of the current vector). The 2000 mA run was 14 % above the rated current for approx. 13 s.

Mean load angle of each run, converted to counts (`dyn_spin_dump`, scratchpad script `inl/sweep.py`), amplitude in counts:

| Current, A | Friction load angle, ° el. | 1/turn | 2/turn | 4/turn | 50/turn | 200/turn |
|---|---|---|---|---|---|---|
| 0.19 | 22.71 | 14.29 | 9.93 | 3.22 | 6.81 | 3.16 |
| 0.46 | 8.67 | 14.08 | 9.84 | 3.30 | 2.18 | 2.09 |
| 1.05 | 3.49 | 14.10 | 9.84 | 3.34 | 1.32 | 1.07 |
| 1.68 | 2.04 | 14.18 | 9.88 | 3.36 | 0.40 | 0.19 |
| 2.29 | 1.37 | 14.17 | 9.89 | 3.34 | 0.66 | 0.68 |

- The 1/turn, 2/turn and 4/turn terms do not change with the current (amplitude within 0.21 counts, phase within 5°). A torque gives a load angle that decreases approx. as 1/I. The friction load angle (4.4 → 3.1 °el.·A) and the 50/turn and 200/turn terms (detent and the per-period ripple) show this decrease. Thus the 1/turn, 2/turn and 4/turn terms are not from a torque. They are an angle error between the encoder reading and the rotor (the encoder or its magnet).
- The 3/turn term is below 0.05 counts.
- **4/turn term in the INL model (2026-11-21).** The model has the terms 1, 2 and 4 per turn (`inl[0..5]`). Core 1 calculates cos 4φ and sin 4φ from the 2φ values (no extra sincos). The sim plant has `mag_inl4_counts` and `mag_inl4_deg`.
  - Sim: injected 15 counts at −170°, 10 counts at −64° and 3.3 counts at 11° give 15.00 at −170.1°, 10.00 at −64.2° and 3.33 at 11.5°. The FOC regression (`simchk.sh`) is unchanged (3 rev move max 4.03 counts).
  - Board, `id_spin 1000`: 14.14 counts at −174.8°, 9.88 counts at −63.9°, 4/turn 3.36 counts at 11.5°. The slow part of the mean load angle (harmonics below 50/turn) minus the model: rms 2.41 counts (max 4.08) with the terms 1 and 2, rms 0.41 counts (max 1.31) with the terms 1, 2 and 4.
  - Board FOC (12 moves, `jkb.sh`): hold e_x rms 0.88–1.07 counts, max 2.7–3.1 counts, no faults. J estimate 71.7 g·cm² (sd 18.7) after 12 moves. This is a check that the loop works, not a check of the accuracy.
- The INL changed between the runs of the same day: 15.3 counts at −168° and 6.6 counts at −60.5° in the morning, 14.1 counts at −175° and 9.9 counts at −64° in this sweep. Between these runs, there were 2 flash attempts (the first failed with "Unable to reset target"). The cause of the change is not known.
- The sweep shows only that the terms do not depend on the current. It does not show the true encoder error (no independent measurement).

## 5. Not done and open problems

- The speed ramps (J) on a motor with a high drag torque: a method with an excitation at a frequency (lock-in on a speed sine) can separate the inertial torque from the position-dependent drag. Not done.
- An iron loss model in the sim (a hysteresis torque and an eddy current torque from the magnet flux, also with the bridge off). Not done.
- The harmonics 1 and 2 per electrical period (board 18–28 mA) are not in the detent model. Possibly they are current sense errors (offset and gain mismatch), not torque.
- The cause of the baseline change (4.3, item 3) is not examined.
- The current sense error at speed (2.3) is not corrected.
- The results are stored since 2026-12-02 (section 6.25). `id_dyn` does not include the heat test.

## 6. 3-phase mode (2026-11-24)

Stage 2 supports a 3-phase wye motor (42BLF01 on board 2). The frames are in the comment at the top of `smol_motor_dyn.c`.

### 6.1 Changes

- `dyn_set phases 3`: amplitude-invariant Clarke on the 3 terminal currents. The output is u_a, u_b, u_c from u_α, u_β, with a common voltage that centers max and min on cc 625. The |u| limit is 0.95 · (857 − 409) / 1250 · VBUS / √3 (3.94 V at 20 V).
- R, L and ψ_m are per-phase values. k_t = 1.5 np ψ_m. The heat test multiplies the power and the sum of i² by 1.5.
- `dyn_set det_h <h>`: the detent harmonics are h and 2h per electrical period. `dyn_set phases` sets the default: 4 (2-phase), 6 (3-phase, 12 slots, 8 poles).
- `dyn_set seq 1`: the reversed phase sequence (3-phase: B and C swapped, 2-phase: a and c swapped).
- Direction check in the spin test: the encoder angle of the forward part at constant speed must be within 10 % of +turns · 16384 counts. If it is less than −50 %, the test changes `seq` and stops ("Do the test again"). If the rotor does not follow, the test stops.
- INL: a term h/turn with h a multiple of np has the frequency of an electrical harmonic. The spin test cannot separate the two. It sets this term to 0 (42BLF01, np 4: the 4/turn term).
- Coast fit: a detent scale factor s_det is a free parameter (J fixed). The check fit has J free too (6 parameters).
- (Removed 2026-11-29.) `id_rfix [s] [mA1] [mA2] [angle deg el.]`: the square wave of the heat test in a fixed frame at an angle from the rotor d axis (default 20 s, 50/100 mA, 90°: q axis). It prints the rotor motion and Δω_e/ΔI for the EMF correction. It sets no parameters. The heat window ring has 2 more values (the speed sums of the 2 levels).
- `dyn_set id_run_ma <mA>`: test setting, a constant i_d in the speed levels. The results set no parameters.
- `smol_motor_param_t` has `phases`, `seq` and `det_h`. The FOC servo stops for a 3-phase motor, uses `seq` for 2-phase, and switches the detent feedforward off if `det_h` is not 4.
- Stack: `_coast_fit` 1040 bytes (before: 1208 bytes). `cov` and `c2` are static.

### 6.2 Sim (board.cfg, bldc_42blf01.cfg, `locked 0`, sense mode 0)

Start values: `phases 3`, `np 4`, `r 0.95`, `r_dt 0.05`, `l_mh 0.27`, `psi_mwb 6.1`, `j_gcm2 24`. Sim: ψ_m 6.1 mWb, J 24 g·cm², τ_c 1.0 mN·m, B 0.02 mN·m·s, cogging 2 mN·m at harmonic 6.

| Value | Result | True |
|---|---|---|
| Direction check | +16383 of +16384 counts. With `seq 1`: −16382, then `seq` changes to 0 | — |
| θ0 | −0.04° el. | 0° |
| Detent (h 6) | 56.03 mA = 2.051 mN·m at 0.05° | 2.0 mN·m at 0° |
| ψ_m | 6.24 mWb (R fixed), 6.21 mWb (R free, R 0.99 Ω) | 6.1 mWb |
| τ_ci, B_i | 1.025 mN·m, 0.0186 mN·m·s | 1.0, 0.02 |
| J (ramps) | 24.04–24.66 g·cm², sd of one ramp 0.84 | 24 |
| Coast, `id_coast 3` after the spin test, true J | τ_c 1.011 mN·m, B 0.0243 mN·m·s, s_det 0.97–0.99 | 1.0, 0.02 |
| Coast in `id_dyn` (J 24.66 from the ramps) | τ_c 1.133 mN·m (forward 0.948, back 1.319), B 0.0161 mN·m·s | 1.0, 0.02 |

- Before the s_det change, the coast gave τ_c 0.45 mN·m and B 0.062 mN·m·s. Without cogging (`cog_nm 0`), it gave 1.000 and 0.0200. The cause is the detent error of the spin test (+2.5 %): at 0.05 rev/s, the spin test gives 1.998 mN·m.
- A probable cause of the +2.5 %: the inertial torque of the rotor oscillation at the cogging frequency. A correction with the load angle ripple gave 1.987–1.994 mN·m on the 42BLF01. On the 17HS16, it gave 40.9 mA instead of 44.4 mA (without the correction: 44.2 mA). The load angle is the current angle, not the rotor angle. Thus the correction is not in the firmware.
- The coast of the 42BLF01 lasts approx. 19 ms (0.038 turns). The cogging torque is twice the friction. Thus a 3 % error of J gives τ_c errors of up to 30 % in one direction.
- Sense mode 1 (amplifier table): J 24.62 g·cm² (sd of one ramp 3.48), one coast rejected (sd of τ_c > 20 %).
- 2-phase regression (stepper_17hs16.cfg, `id_dyn`): ψ_m 4.5115 mWb, J 54.53 g·cm², coast τ_c 2.034–2.076 mN·m, B 0.0997–0.0998 mN·m·s, s_det 1.00–1.02. Before the change: 4.51, 54.5, 2.034, 0.0997.

### 6.3 Board 2 (42BLF01): see `board2-bringup.md`

- `id_sq` does not work with this motor: the light rotor moves with the square wave.
- The speed levels give inconsistent values: R free gives R −0.06 Ω (heat test: R0 1.108 Ω per phase). A constant i_d of ±0.8 A does not change this, and u_d / i_d is 1.24 Ω. At 0.5 rev/s, 1.5 u_q i_q is less than the copper loss. At standstill, `id_rfix` along q gives R 1.04 Ω and ψ_m 6.94 mWb (normal). Thus the error occurs only at constant rotation. The cause is not known.
- Speed ramps and coasts: J and the coast are not usable. The friction (approx. 6.7 mN·m) and the detent term (approx. 10 mN·m at 1 A) are larger than J·α (7.5 mN·m at 500 rev/s²). The coast stops in approx. 5 ms.

### 6.4 Speed levels: whole turns, measured i_q, friction from the energy, detent fit (2026-11-24)

On the 42BLF01, the detent (approx. 10 mN m) is large and J is small. The speed has a large ripple at the detent frequency (board 2: up to 150 % at 0.5 rev/s). The time mean of the detent feedforward is then not 0, and `iq_net` (i_q minus the feedforward) had a bias. The changes:

- The means use whole turns: from acc0 until the encoder turned `turns` turns (the window is 20 % longer than the nominal time). A warning shows a window with fewer turns.
- u_q, u_d fit: the time mean of the measured i_q (with the detent part), and the time means of w_e i_d and w_e i_q. The voltage equation is linear in time, so the ripple has no effect.
- Friction: k_t <w i_q> / <w> (energy over whole turns: the detent and the kinetic energy at the end are the values at the start). This needs an accurate filter speed: only for levels with a detent frequency of up to 75 Hz (DYN_DET_FMAX). Above, the time mean of i_q - feedforward (the speed ripple is small there).
- Detent: per level, a_h = 2 <c sin(h phi) w> / <w>, c = i_q - J dw/dt / k_t. The J term uses the integral of w^3 cos(h phi) (no dw/dt). Only levels with a detent frequency of up to 75 Hz. The result replaces the detent of the spin test if at least 2 levels and sd of the levels <= 10 % of the amplitude (not hot, no test i_d). Also a fit with J free (information only).
- New command `dyn_speed_dump` (trace of the levels, see board2-bringup.md).

Sim:

| Motor (sense mode) | Detent | Friction | psi_m |
|---|---|---|---|
| 42BLF01 (1), true 54.6 mA, tau_c 1.0 mN m | 55.0 mA (levels sd 1.0 mA), J free 2.8e-6 (true 2.4e-6). Second run: 54.5 mA | 31..35 mA, tau_ci 1.13 mN m | 6.09 mWb fixed R, 6.22 free (true 6.1) |
| 17HS16 (0), true 44 mA, tau_c 2.0 mN m, B 0.1 mN m s | detent frequency 100..500 Hz: the spin-test result stays (44.2 mA) | tau_ci 2.03 mN m, B_i 0.078 mN m s | 4.5045 mWb (true 4.5) |

- 17HS16 with all levels: phase -3..-45 deg and amplitude 49..78 mA (filter speed and current at 100..500 Hz). Thus the 75 Hz limit.
- 17HS16 in sense mode 1: i_q at speed has an error of approx. -10 mA at 1.5 rev/s with both friction methods (the known current sense error at speed, larger with the default R, L).

Board 2: see board2-bringup.md, "Speed levels with the detent fit and whole turns".

### 6.5 Test speeds scaled to the EMF, PD input current limit (2026-11-24)

A BLDC with few pole pairs needs a much higher mechanical speed than the stepper for the same EMF (42BLF01 at 2.5 rev/s: u_q 0.58 V of 3.9 V. 17HS16: 3.54 V). The tests now use the EMF speed w_top = 0.75 |u|limit / (2 pi np psi_m), at most 30 rev/s (_w_emf):

- Speed levels: 0.5, 1, 1.5, 2.5 rev/s up to 0.95 w_top, then 0.4, 0.6, 0.8, 1.0 w_top above 3 rev/s, else w_top. 17HS16: 0.5, 1, 1.5, w_top (approx. 2.4). 42BLF01: 8 levels up to approx. 16..19 rev/s. Ramps between levels: 5 rev/s^2, faster for a large step (approx. 1 s). The hot levels are the 3rd and the 2nd highest cold levels (the pairing tolerance for alpha_psi is now 5 % or 0.05 rev/s).
- Speed ramps: w_hi = 0.8 w_top, w_lo = w_hi / 4. Ramp 500 rev/s^2 x w_hi / 2 rev/s, the acceleration current at most 0.35 i_run with the J start value. 17HS16: 0.5 <-> 2.0 rev/s at approx. 490 rev/s^2 (as before).
- Coast: limit w_top. `id_coast` speed 0 (default) and `id_dyn`: w_top.
- Input current: smol_usb_pd_contract_ma() (new, the operating current of the Request, set at PS_RDY). The speed loop current limit i_run = min(i_max, 0.8 I_contract 0.85 VBUS / (kp |u|limit)). Spin: kp u_spin i_spin, heat: kp 1.3 (R + R_dt) i2^2 in 0.8 I_contract, else an error. Sim: parameter pd_i (A, default 3).
- 2026-12-08: replaced by the motor power limit (power-limit-2026-12-08.md): contract power minus 0.5 W, per loop on the current demand, no 0.8 and no 0.85.

Sim (sense mode 0):

| Motor | Result | True |
|---|---|---|
| 42BLF01, id_dyn | levels up to 19.3 rev/s, psi_m 6.19 mWb (R fixed) / 6.17 (R free, R 1.04), J 24.28 g cm^2 (sd of one ramp 0.20), coast tau_c 1.011 mN m, B 0.0202 mN m s, detent of the speed levels 55.1 mA, coast 53.7..60.5 mA | 6.1 mWb, 24 g cm^2, 1.0, 0.02, 54.6 mA |
| 17HS16, id_dyn | psi_m 4.509 mWb, J 54.69 g cm^2 (ramps 0.5 <-> 2.0), coast tau_c 1.91..2.12 mN m, B 0.093..0.112 mN m s | 4.5, 54, 2.0, 0.1 |
| 42BLF01, pd_i 0.25 A | i_run 0.577 A | - |

- 17HS16 with the default psi_m start value (3.5 mWb): w_top is 3.2 rev/s in the speed levels, and that level is at the voltage limit (not used). With the psi_m of the speed levels, the ramps and the coasts use the correct w_top.

Board 2: J 42.4 g cm^2 from the ramps (see board2-bringup.md, "Speeds scaled to the EMF").


### 6.6 Both boards with b9c0941 (2026-11-24)

The motors could turn freely. Both boards were on the Acroname hub at the same time, so the hub shared its power:

- board 2: 20 V, 3.75 A contract
- board 1: 20 V, 750 mA contract (15 W)

Logs: `board2-id-dyn-b9c0941-2026-11-24.log`, `board1-id-dyn-b9c0941-2026-11-24.log`.

**Board 2 (42BLF01).** Commands: the 3-phase start values of `board2-bringup.md`, then `id_spin 1000` and `id_dyn`.

| Parameter | Result | Earlier today |
|---|---|---|
| θ0 | 207.30–207.46° el. | 207.4° |
| ψ_m | 6.974 mWb (R free, R 1.325 Ω, rms 3.2 mV). 7.065 mWb with R 1.1 Ω fixed | 6.97–6.99 |
| t_d | 262.3 µs | 262–265 µs |
| Speed-level friction | τ_ci 3.800 mN·m, B_i 0.0169 mN·m·s | 3.7–3.9, 0.016 |
| J (ramps 3.3 ↔ 13.3 rev/s, 562 rev/s²) | 42.41 g·cm², sd of the mean 0.34, up 42.10, down 42.71 | 42.4 |
| Coast, 3 + 3 | τ_c 3.915 mN·m, B 0.0190 mN·m·s. J that agrees with the speed-level friction: 39.7–42.6 g·cm² | 3.6–4.2, 0.014–0.023 |
| Coast detent | 109–191 mA (s_det 0.43–0.77) | 197–211 mA |
| Spin detent h6 | 257.3–258.1 mA | 256.5 mA |
| Speed-level detent h6 | not set: the level sd is 21.6 mA (more than 10 %) | approx. 197 mA |

The detent values of the speed levels at 0.5, 1.0 and 1.5 rev/s agree: 189.0–191.6 mA, phase −7° to +3°. The level at 2.5 rev/s (detent frequency 60 Hz) gives 208.8–210.7 mA, and its h12 part increases from 8–15 mA to 31 mA. Thus the 75 Hz limit (DYN_DET_FMAX) is too high for this run. A limit of approx. 40 Hz keeps only the levels that agree.

The coast detent scale changes from coast to coast (0.43–0.77). The coast fit residual is 5.6–6.1 counts. Thus the coast does not give a reliable detent amplitude. Use the coast for τ_c and B only.

**Board 1 (17HS16).** Commands: the default 2-phase start values (ψ_m 3.5 mWb, J 54 g·cm²), then `id_dyn`.

| Parameter | Result | 2026-11-19 (old firmware) |
|---|---|---|
| θ0 | 246.11° el. (spin test), 246.89° el. (speed levels) | 238.97–239.19° |
| INL | 1/turn 15.9 counts at −162°, 2/turn 8.0 counts at −60°, 4/turn 3.2 counts | 14.3 at −153°, 6.9 at −62° |
| Spin detent h4 | 27.95 mA (sd of the periods 2.9 mA) | 27.9–28.1 mA |
| Spin friction (0.2 rev/s) | 63.97 mA | 63.6–64.9 mA |
| ψ_m | 3.9213 mWb (R 1.55 Ω fixed, rms 10.0 mV). 3.8874 mWb with R free, R 1.751 Ω | 3.902–3.916 mWb |
| t_d | 171.0 µs | 170–174 µs |
| Speed-level friction | τ_ci 14.384 mN·m, B_i 0.3586 mN·m·s | 13.8–16.7, 0.18–0.38 |
| Speed-level detent | not determined: no level with a detent frequency of 75 Hz or less (0.5 rev/s is 100 Hz) | — |
| J (ramps 0.6 ↔ 2.3 rev/s, 567 rev/s², 3 ms per ramp) | −16.94 g·cm², sd of one ramp 191 g·cm². **Set as the parameter** | 19.5 ± 44 g·cm² |
| Coasts | not usable: 4.1–4.9 ms to 30 % | 3–4 ms |

Findings for board 1:

1. **Defect: the ramps set a negative J.** The ramp evaluation sets `_p.j` without a check. The coasts then used J −1.69e-06 kg·m². The speed loop drove the rotor in the wrong direction: command +2.84 rev/s, filter speed −3.4 rev/s. The speed was low, and the drv_dis at the end stopped the motor. A fix: keep the start value if J ≤ 0 or if the sd of the mean is more than a limit (for example 10 % of J).
2. **The highest speed level is at the voltage limit.** Segments 4 and 9 (w_top) have 1768 and 2209 loops at the limit and are not used. The cause: w_top comes from the start value ψ_m 3.5 mWb, but ψ_m is 3.92 mWb. The speed-level results use the other 8 levels.
3. **The speed-level R with R free is 1.751 Ω.** On 2026-11-19 the heat-test R was 1.25–1.30 Ω. The rms of 27 mV (frame error fit) is large, as on 2026-11-19. Thus the R from the speed-level fit is not reliable on the stepper.
4. **θ0 changed by approx. 7° el.** from 2026-11-19. The INL 1/turn changed from 14.3 to 15.9 counts. The cause is not known. A possible cause: the magnet or the encoder moved.
5. **J on the stepper is still not measurable** with ramps of 3 ms. The drag (14.4 mN·m) is approx. as large as J·α (approx. 19 mN·m at 567 rev/s²). The detent (100–460 Hz) is also in the ramp band.

**Fixes (after the runs above, not tested on the boards):**

- `DYN_DET_FIT_FMAX` 40 Hz: the speed-level detent fit uses only the levels with a detent frequency of 40 Hz or less. The friction method keeps the limit `DYN_DET_FMAX` 75 Hz.
- The ramps set J only if J > 0 and the sd of the mean is 10 % of J or less (`DYN_J_SD_MAX`). Otherwise the start value stays, and the sequence continues with the coasts.
- `_prepare_common` refuses all tests if J ≤ 0 (for example after `dyn_set j_gcm2 -5`).

Sim checks:

| Sim | Result |
|---|---|
| bldc_42blf01.cfg, `id_dyn` | detent: 6 levels (0.5–1.5 rev/s), 54.66 mA, sd of the levels 0.18 mA, phase −0.0°. Plant 54.6 mA. J 24.28 g·cm², coast τ_c 1.011 mN·m, B 0.0202 mN·m·s |
| stepper_17hs16.cfg, `id_dyn` | J 54.69 g·cm² (sd of the mean 0.30), set. Coast τ_c 2.011 mN·m, B 0.1030 mN·m·s |
| stepper_17hs16.cfg, `dyn_set j_gcm2 -5`, `id_coast` | refused: "J -5e-07 kg m^2 not possible" |

### 6.7 Both boards with the fixes of 6.6 (2026-11-25)

The commands are the same as in 6.6. The PD contracts are also the same (board 2 20 V 3.75 A, board 1 20 V 750 mA). Logs: `board2-id-dyn-fix-2026-11-25.log`, `board1-id-dyn-fix-2026-11-25.log`.

**Board 2 (42BLF01):**

| Parameter | Result | 6.6 |
|---|---|---|
| θ0 | 207.35° el. | 207.30–207.46° |
| ψ_m (R free) | 6.995 mWb, R 1.317 Ω | 6.974, 1.325 |
| Speed-level friction | τ_ci 3.826 mN·m, B_i 0.0174 mN·m·s | 3.800, 0.0169 |
| Speed-level detent h6 | **189.72 mA, phase −1.3°, set**. Levels 188.7–190.8 mA. h12 2.9 mA | not set |
| J (ramps) | 43.07 g·cm², sd of the mean 0.47, up 42.95, down 43.18 | 42.41 (0.34) |
| Coast, 3 + 3 | τ_c 4.613 mN·m, B 0.0113 mN·m·s | 3.915, 0.0190 |
| Coast detent scale | 0.78–1.05 (model 189.7 mA) | 0.43–0.77 (model 257.3 mA) |

- The speed-level detent fit now uses the 6 levels of 0.5–1.5 rev/s, and the levels agree within 2 mA in amplitude.
- The detent phase depends on the direction and on the speed: +0.7° to +3.7° forward, −3.1° to −6.5° back. This is a time delay of approx. 0.3–0.4 ms. The cause is not known. The "sd of the levels" of 12.2 mA comes mostly from this phase difference.
- With the speed-level detent as the model, the coast detent scale is near 1 (mean approx. 0.94). With the spin detent it was 0.43–0.77. Thus the coast agrees with the speed-level detent, not with the spin detent. The spin detent (open loop at 0.2 rev/s, 258 mA) is approx. 36 % higher.
- The coast τ_c and B changed (4.61 and 0.0113, before 3.92 and 0.0190). The drag at the mean coast speed (approx. 11 rev/s, 69 rad/s) changed less: 5.39 mN·m, before 5.23 mN·m (+3 %). J changed by +1.6 %. Thus the coast cannot separate τ_c and B well, and the split depends on the detent model.

**Board 1 (17HS16):**

| Parameter | Result | 6.6 |
|---|---|---|
| θ0 | 247.06° el. | 246.89° |
| ψ_m | 3.9309 mWb (R 1.55 Ω fixed), 3.9013 mWb with R free (R 1.723 Ω) | 3.9213, 3.8874 (1.751) |
| Speed-level friction | τ_ci 14.582 mN·m, B_i 0.3705 mN·m·s | 14.384, 0.3586 |
| Spin detent h4 | 28.86 mA | 27.95 mA |
| J (ramps) | 57.04 g·cm², sd of the mean 15.49: **not used**, the start value 54.00 g·cm² stays | −16.94, set |
| Coasts | correct direction (start +2.98 / −2.96 rev/s), 3.1–4.6 ms to 30 %: not usable | wrong direction |

- The J check works. The coasts now run in the commanded direction.
- The top speed level is still at the voltage limit (segments 4 and 9). The cause: w_top comes from the start value ψ_m 3.5 mWb (see 6.6).
- θ0 is 247° el. on both days (6.6 and 6.7). Thus the change from 239° (2026-11-19) occurred before 2026-11-24.

### 6.8 J pulses: J from current pulses, no default J (2026-11-25)

**Why.** The firmware had a default J of 54 g·cm² (the 17HS16 datasheet value, also the sim plant). The speed levels, the ramps and the coasts used it for the speed loop before any J measurement. The FOC J estimator cannot replace it: it needs a start J (gain limits 0.5–2 × the start J), θ0, ψ_m, and a 2-phase motor.

**Method (`id_jpulse`, in `id_dyn` after the spin test).**

- The current loop only, no speed loop. Thus the step needs no J. It needs θ0 from the spin test.
- Per direction: a constant torque current i_up to w_lo, then 8 pairs: i_up until the speed is w_hi, then i_dn until the speed is w_lo. Then a stop and a hold of 0.1 s.
- w_hi = 0.5 × the EMF speed, w_lo = 0.25 w_hi. 4 pairs go to w_hi, 4 pairs go to w_mid = 0.5 w_hi. The two bands have different mean speeds, so the fit can separate τ_c and B.
- A segment ends at the speed threshold (filter speed), at the earliest after 6 ms. A segment longer than 0.5 s stops the test.
- The detent feedforward of the spin test is in the current command. The fit uses i_q without the detent part.
- The speed of a segment is the encoder mean over its first 2 ms (head, INL corrected). The kernel is the same as for the ramps (2.4), but with head windows, because the segment end is not known in advance: weight u in the head of segment s − 1, 1 after it, 1 − u in the head of segment s.
- Least squares over the pairs: k_t ∫i dt = J Δω + τ_c ∫sgn ω dt + B ∫ω dt. If the 3-term fit is singular, B = 0.
- Result: J > 0 and the sd of the mean ≤ 10 % of J. Else the next try, at most 5 tries:
  - try 1: i_up = 1.5 × the friction current of the spin test, i_dn = 0
  - a timeout in an up segment: i_up × 1.5
  - a timeout in a down segment: i_dn − 0.5 i_up
  - a result with a large sd: currents from the fit, i_up = friction at w_hi + i_a, i_dn = friction at w_lo − i_a, with i_a for 20 ms per pulse (at least 0.25 × the friction current)
- The measured value is J/k_t. When the speed levels (or `dyn_set psi_mwb`) change ψ_m, J scales with k_t. Thus the model predicts the same acceleration. `dyn_set j_gcm2` sets J in kg·m², and later ψ_m changes do not scale it.

**Other changes.** The default J is 0 (not known). `_need_j` refuses the speed levels, the ramps and the coasts without J. The FOC servo refuses to start without J.

**Sim (no J start value, `id_dyn`).**

| Sim | J-pulse J (after the k_t scaling of the speed levels) | Ramps J | Plant |
|---|---|---|---|
| bldc_42blf01.cfg | 24.12 → 24.38 g·cm² (try 2: try 1 did not reach w_hi) | 24.19 | 24.2 (ramps of earlier runs) |
| stepper_17hs16.cfg | 42.78 → 55.06 g·cm² | 54.80 | 54 |
| stepper_17hs16.cfg, τ_c 14 mN·m, B 0.36 mN·m·s (board 1 drag) | 41.87 → 53.62 g·cm² (up 10.6 ms, down 6.0 ms) | 55.34 (sd of the mean 4.2) | 54 |

With only τ_c in the fit (no B), the drag case gave 59.8 g·cm², and 61.9 g·cm² with equal up and down times. The cause: the up and down speed profiles are different (with B, the acceleration decreases with the speed). Thus B must be in the fit.

Board results: see 6.9.

### 6.9 Both boards with the J pulses, no J start value (2026-11-25)

Logs: `board2-id-dyn-jpulse-2026-11-25.log`, `board1-id-dyn-jpulse-2026-11-25.log`. Board 2 had the start values of 6.7, but no `dyn_set j_gcm2`.

**Board 2 (42BLF01): the J pulses set J on try 1.**

| Value | 6.9 (J pulses, no J start value) | 6.7 (start value 42 g·cm²) |
|---|---|---|
| J-pulse J | 40.81 g·cm², sd of the mean 0.66, 32 pairs, up 15.5 ms, down 27.9 ms | – |
| J after the k_t scaling of the speed levels | 41.12 g·cm² | – |
| Ramps J | 43.25 g·cm² (sd of the mean 0.32), up 43.17, down 43.33 | 43.07 |
| J-pulse τ_c, B | 3.93 mN·m, 0.0133 mN·m·s | – |
| Speed-level τ_ci, B_i | 3.80 mN·m, 0.0162 mN·m·s | – |
| Coast τ_c (6 coasts) | 3.71–4.33 mN·m | – |

- The J-pulse J is 4.9 % less than the ramps J. The difference is approx. 6 sd of the J-pulse mean, thus it is a bias, not noise. In the sim the difference was ≤ 1 % (6.8). Cause not known. A possible cause: the J pulses run before the speed levels, thus they have the detent feedforward of the spin test and t_adv 75 µs (the speed levels measured 263 µs).
- The ramps J of 6.7 and 6.9 agree within 0.4 %. Thus the J-pulse start value has no effect on the ramps result.

**Board 1 (17HS16): the J pulses failed. The sequence stopped, J is not set.**

| Try | i_up, i_dn (mA) | Result |
|---|---|---|
| 1 | 95.9, 0 | J −7.6 g·cm², B −5.2 mN·m·s, up 19.9 ms, down 6.1 ms |
| 2 | 143.9, 0 | speed above the limit |
| 3 | 86.3, 0 | J 35.0 g·cm², sd of the mean 74.5, B −2.6 mN·m·s, up 46.1 ms, down 6.0 ms |
| 4 | 56.6, 56.6 (the fit gave 100.5, clamped to i_up) | up timeout |
| 5 | 84.9, 56.6 | up timeout: error |

Speeds 0.40 ↔ 1.59 and 0.80 rev/s (from ψ_m 3.5 mWb). The spin-test friction is 64 mA (11.2 mN·m with k_t 0.175 N·m/A).

Analysis:
- **The down segments are too short.** With i_dn = 0, the friction alone stops the rotor. An estimate with J approx. 54 g·cm²: 11.2 mN·m decelerates 7.5 rad/s (w_hi − w_lo) in approx. 3.6 ms. This is less than the minimum segment time (6 ms). All down segments ended at 6.0–6.1 ms. Thus the speed was far below w_lo or 0 at the end, and the rotor possibly stopped in a detent position. The model (sgn ω, no static friction) is then not correct, and the fit gives a negative B.
- **The overspeed of try 2 has the same cause.** At 2.25 × the friction current the rotor gets to w_hi in less than 6 ms, and then it accelerates more until the 6 ms end.
- **The retry used the bad fit.** Try 4 used the friction from a fit with B < 0.
- The sim with the board 1 drag (6.8) also had down segments of 6.0 ms, but it gave a correct J. The sim has no static friction. The board possibly has static friction or more detent.

Possible fixes (done in 6.10):
1. Try 1: i_dn = 2 f − i_up (= 0.5 f, f = the friction current of the spin test). Then the net torque up and down is equal, and the up and down times are approx. equal.
2. A down segment that ends at the minimum time: the next try increases i_dn. An up segment that ends at the minimum time: the next try decreases i_up, but not below 1.1 f.
3. Use the fit currents for the next try only if τ_c > 0 and B ≥ 0.
4. Remove the clamp i_dn ≤ i_up, or set it to i_dn < f.

### 6.10 J pulse fix for a high friction (2026-11-25)

Changes in `smol_motor_dyn.c` (f = the friction current of the spin test):

1. **Try 1 is balanced:** i_up = (1 + 0.25) f, i_dn = (1 − 0.25) f (`DYN_JP_NET` 0.25). The net torque is the same up and down, and it is small. Thus the pulses are long, and the friction cannot stop the rotor before the minimum time (6 ms).
2. **Pulses at the minimum time:** core 1 marks a segment that ends at the first possible loop. If more than half of the up or the down pulses end there and the result is not accepted, the next try has less net torque: i_dn moves halfway to 0.9 f, or i_up − f becomes 0.6 × (i_up − f), with i_up at least 1.1 f. An overspeed uses the same i_up rule (before: i_up and i_dn × 0.6).
3. **Fit currents only from a physical fit:** J > 0, τ_c > 0 and B ≥ 0. A fit with B < 0 gives the next try with i_up × 1.5.
4. **Down current limit:** i_dn ≤ 0.9 f (before: i_dn ≤ i_up). Without f, the old limit stays.

The result line also gives the number of up and down pulses at the minimum time.

**Sim, no J start value, `id_dyn`** (J pulses after the k_t scaling of the speed levels, in g·cm²):

| Sim | Net torque 0.5 f | 0.35 f | 0.25 f (default) | Before the fix (6.8) | Speed ramps J (0.25 f) | Plant |
|---|---|---|---|---|---|---|
| bldc_42blf01.cfg | 24.38 (try 2) | 24.37 (try 2) | 24.39 (try 2) | 24.38 | 24.25 | approx. 24.2 |
| stepper_17hs16.cfg | 56.40 | 55.77 | 55.80 | 55.06 | 54.42 | 54 |
| stepper_17hs16.cfg, τ_c 14 mN·m, B 0.36 mN·m·s | 57.79 | 58.02 | 58.40 | 53.62 | 55.93 (sd of the mean 3.0) | 54 |

Pulse times with 0.25 f: drag case up 20.9 ms, down 9.4 ms, 3 of 16 down pulses at the minimum time (0.5 f: 8.8 / 7.0 ms, 8 of 16). Stepper up 21.1 ms, down 65.2 ms. BLDC try 1 had an up timeout (1.25 f is less than the friction at the higher speeds), try 2 with 1.5 × i_up gave the result.

- The J pulses are 3–4 % (stepper) and 7–8 % (drag) above the plant. Before the fix (i_dn = 0) they were 2 % and −1 %. The net torque has almost no effect on this bias, but i_dn > 0 does. The cause is not known. Possible: the detent model error (the detent from the spin test) or the friction model at low speed.
- The J pulses must only give a start J for the speed loop of the speed levels, the ramps and the coasts. In 6.7 and 6.9, start values of 42 and 41 g·cm² gave the same ramps J on board 2. The speed ramps then measure the final J, and they agree with the plant within 4 % in all cases.
- Board results: see 6.11.

### 6.11 Both boards with the fix of 6.10 (2026-11-25)

Logs: `board2-id-dyn-jpfix-2026-11-25.log`, `board1-id-dyn-jpfix-2026-11-25.log`. The J pulses failed on both boards. The sequence stopped, and J is not set.

**Board 2 (42BLF01):** all 5 tries stopped at the speed limit.

| Try | i_up, i_dn (mA) | Result |
|---|---|---|
| 1 | 238.8, 143.3 | speed above the limit |
| 2 | 219.7, 143.3 | speed above the limit |
| 3–5 | 210.1, 143.3 | speed above the limit (i_up at the limit 1.1 f) |

- The spin test gave f = 191 mA (8.0 mN·m). The speed levels of 6.9 gave τ_ci 3.80 mN·m (90 mA), and the J pulses of 6.9 gave τ_c 3.93 mN·m. Thus the spin friction is approx. 2 times the friction at 2–8 rev/s.
- i_dn = 0.75 f = 143 mA is more than the friction at speed. Thus the down pulses did not decelerate the rotor, and the speed went above the limit. The overspeed rule changes only i_up, and the limit 1.1 f is also too high.
- With i_dn = 0 (6.9), board 2 gave J on try 1.

**Board 1 (17HS16):** 5 tries, no physical fit.

| Try | i_up, i_dn (mA) | J (g·cm²), sd of the mean | τ_c (mN·m), B (mN·m·s) | Time up / down (ms), at the minimum time up / down |
|---|---|---|---|---|
| 1 | 81.1, 48.7 | 200.8, 169.7 | 17.0, −0.18 | 65.2 / 7.6, 0 / 7 of 16 |
| 2 | 121.7, 48.7 | 50.1, 53.6 | 13.4, 0.17 | 7.8 / 9.4, 5 / 3 |
| 3 | 106.0, 58.4 | −20.0, 30.0 | 31.8, −3.04 | 24.4 / 11.2, 0 / 0 |
| 4 | 159.0, 58.4 | speed above the limit | – | – |
| 5 | 121.4, 58.4 | 12.8, 10.7 | 23.1, −1.38 | 13.5 / 11.8, 0 / 0 |

- Tries 3 and 5 had no pulse at the minimum time, and the pulses were 11–24 ms long. The fit still gave a J ≤ 13 g·cm² and a negative B. Thus the short pulses were not the only cause of the failure in 6.9. The analysis of 6.9 was not complete.
- The fit model (J, τ_c sgn ω, B ω) does not agree with the torque of board 1 at 0.4–1.6 rev/s. Possible causes: a friction that decreases with the speed (Stribeck), a detent model error (the detent amplitude is approx. 45 % of the friction current), or the speed-dependent current sense error. The speed ramps also did not measure J on board 1 (6.7).
- In the FOC servo, the J estimate converged on board 1 from start values of 30, 54 and 90 g·cm² to 47–60 g·cm² (`foc-servo.md` 7.3).

**Next steps (not done):**
1. Board 2: an overspeed in a down pulse must decrease i_dn. Core 1 must record the segment type at the overspeed. The spin friction is not a good value for the friction at speed. Start with a smaller i_dn (for example 0) or use the friction from the first try.
2. Board 1: find the torque term that the model does not have. For example, save the pairs of one try and fit a friction that depends on the speed, or a detent term.

### 6.12 J pulses: window fit (2026-11-25)

The fixes of 6.10 did not make the J pulses work on both boards. This version changes the method.

**Method (`smol_motor_dyn.c`, `_pulse_step`, `_jw_fit`, `_eval_jpulse`):**
- Core 1 integrates i_q (without the detent feedforward) and the position terms over fixed windows of 40 loops (2 ms). It uses a hat kernel over two windows. The mean speed of a window comes from the encoder at the window starts (INL corrected).
- Core 0 fits all window pairs with least squares. The terms are:
  - J (from the speed change)
  - friction per direction, 4 hat-function bins on |ω| from w_lo to w_hi (no Coulomb + viscous model)
  - 8 position terms per electrical period: detent model error at h and 2h, torque ripple at 1 and 2 per electrical period (sin and cos)
  - 2 terms per turn (sin and cos of the shaft angle)
- A second fit with J forward and J back separately is a check.
- Each speed has windows with acceleration and windows with deceleration. Thus J is separate from the friction shape.
- The window store shares the trace memory (640 windows, one half for each direction). A J pulse run clears the trace.
- Currents: try 1 i_up = 1.5 × the spin friction, i_dn = 0. After a fit with J > 0: i_up = largest bin friction + i_a, i_dn = max(0, min(smallest − i_a, 0.8 × smallest)), with i_a = J/k_t · (w_hi − w_lo) / 20 ms. Timeouts and overspeeds change i_up or i_dn by the segment type.
- Accept: J > 0, sd ≤ 10 % of J, |J_f − J_b| ≤ 25 % of J. Warnings: forward and back differ by more than 3 sd and 5 %. The residual rms is more than 10 % of i_up − i_dn.

**Sim conditions (`sim_plant.c`):** new plant terms: Stribeck friction (`tau_stribeck`, `w_stribeck`), a second cogging term (`cog2_nm`, `cog2_harmonic`), a torque per turn (`tau_pos_nm`, `tau_pos_per_rev`, `tau_pos_deg`), a q-axis current sense error per speed (`sense_q_w`, `sense_q_g`). Matrix: `sim/tools/jp_matrix.sh`.

| Case | J pulses (g·cm², after the k_t scaling) | Plant J |
|---|---|---|
| bldc | 23.07 | 24 |
| bldc_b2 | 24.10 | 24 |
| bldc_stribeck | 24.22 | 24 |
| bldc_pos | 23.67 | 24 |
| bldc_sense | 23.97 | 24 |
| bldc_all | 24.18 | 24 |
| step | 52.34 | 54 |
| step_drag | 53.19 | 54 |
| step_stribeck | 53.95 | 54 |
| step_pos | 53.15 | 54 |
| step_sense | 52.83 | 54 |
| step_all | 52.59 | 54 |

All cases set J on try 1 or 2, with errors from −4 % to +1 %. The old method gave 45.6 g·cm² in step_stribeck. In the stepper cases with Stribeck, position or sense terms, the speed ramps fail (as on board 1).

**Board 2 (42BLF01, port 1 off), log `board2-id-dyn-jwin-2026-11-25.log`:**
- Try 1: J 29.74 g·cm² (29.96 after the k_t scaling), sd 0.80. Forward 29.92, back 29.56. 515 window pairs.
- Residual rms 68.7 mA (warning). Friction bins forward 116.9 / 82.2 / 107.8 / 110.8 mA, back 118.7 / 82.5 / 114.1 / 108.4 mA. Detent model error h 38.2 mA, 2h 32.2 mA. Ripple 9.6, 5.6 mA. Per turn 4.75 mA.
- The speed ramps gave 42.97 g·cm² (earlier runs 43.07–43.25).
- Thus the J pulses are approx. 30 % less than the ramps. The fit has a large torque that it does not model (residual 68.7 mA against i_up − i_dn approx. 170 mA). The friction bins are not monotonic, and the detent model error is large. A possible cause: the detent feedforward from the spin test is not correct on board 2. This is not verified.

**Board 1 (17HS16, port 2 off), log `board1-id-dyn-jwin-2026-11-25.log`:**

| Try | i_up, i_dn (mA) | J (g·cm²), sd | Forward, back | Pairs | Time up / down (ms) | Per turn (mA) | Friction bins forward / back (mA) |
|---|---|---|---|---|---|---|---|
| 1 | 97.4, 0 | 27.04, 2.06 | 30.88, 22.90 | 213 | 29.2 / 4.3 | 5.4 | 77–88 / 77–104 |
| 2 | 109.9, 61.8 | 19.43, 2.22 | 20.55, 18.46 | 203 | 13.2 / 13.0 | 21.9 | 90–117 / 53–85 |
| 3 | 121.0, 42.8 | 31.59, 2.36 | 35.86, 26.17 | 143 | 10.5 / 8.5 | 38.5 | 26–74 / 115–134 |
| 4 | 140.7, 18.7 | 43.10, 2.52 | 44.12, 41.97 | 111 | 8.3 / 6.7 | 118 | −54 to −7 / 182–214 |

- Try 4 was accepted: J 43.1 g·cm² (48.4 after the k_t scaling). The value is not reliable:
  - J changes from 19 to 43 g·cm² between the tries. The sd of one try is approx. 2 g·cm². Thus the sd is much too small. The windows of one pulse are not independent: the residual is a position torque, not white noise.
  - In tries 2–4 the per-turn term increases (5 → 118 mA), and the forward and back friction move apart (try 4: forward negative, back approx. 200 mA). The mean of the two directions stays at approx. 80–100 mA (speed levels: 79–100 mA). Thus the per-turn term and the friction per direction are almost collinear.
  - Probable cause: each direction moves only a part of one turn. With 8 cycles of approx. 15–33 ms at approx. 1 rev/s, the travel is approx. 0.1–0.3 turns. Over a part of a turn, sin and cos of the shaft angle are almost a constant and a slope. A constant per direction is the same as a friction offset per direction. This is not verified. The firmware does not print the travel.
  - The current update decreases i_up − i_dn on each try. Thus the pulses become shorter, there are fewer windows, and the travel decreases more.
- The speed ramps gave 72.7 g·cm² (sd of the mean 15.4), not usable. The FOC servo gave 47–60 g·cm² (`foc-servo.md` 7.3). Board 1 has no ground truth.

**Next steps (not done):**
1. Print the travel per direction. Use the per-turn terms only if each direction moves 2 turns or more. Else, add cycles until the travel is sufficient, or remove the terms.
2. Calculate the sd from the scatter between cycles (one J per cycle, or a block bootstrap), not from the window residuals.
3. Do not decrease i_up − i_dn if the travel or the number of windows decreases.
4. Board 2: find the torque that the fit does not model. Save the windows of one try and fit offline. Compare with a detent from the speed levels instead of the spin test.

### 6.13 J pulses: noise model of the window fit (2026-11-25)

**Problem.** The sim matrix of 6.12 had no encoder noise (`mag_noise_counts` 0 is the sim default). The boards have approx. 3 counts (`foc-servo.md` 6). The regressor of J is the speed change of a window pair, and it comes from the encoder: dw = (θ(a+2) − 2θ(a+1) + θ(a)) / T, with T = 2 ms. The noise of dw makes Σ dw² too large. Thus the least squares J is too small by the factor Σ dw²_true / (Σ dw²_true + n v), with v the noise variance of dw (errors in the variables). The sd of 6.12 did not include this error.

Sim, stepper (k_t 0.175, truth 42.1 g·cm² before the k_t scaling) and BLDC (truth 23.7), J pulses of 6.12:

| Encoder noise (counts) | Stepper J | BLDC J |
|---|---|---|
| 0 | 41.4 | 23.8 |
| 1.5 | 37.7 | 19.6 |
| 3 | 29.6 | 15.4 |
| 5 | 14.2 | 12.1 |

This agrees with the board results of 6.12: board 2 J pulses 30 g·cm² against ramps 43 g·cm². On board 1 J increased with the acceleration of the try (tries 2, 1, 3, 4: J 19, 27, 32, 43). A larger acceleration gives a larger dw per window, thus a smaller noise part.

**Noise model (`_jn_noise`, `_jw_fit`):**
1. Encoder noise at rest: each direction ends with a hold of 0.25 s at zero current (segment type 4, not in the fit windows). After 50 ms, core 1 sums the squares of the second differences θ(k + 2L) − 2θ(k + L) + θ(k), L = 40 loops, in blocks of 400 loops. This is the noise of dw of one row directly, also for a noise that is not white. The minimum is 0.5 counts² (quantization of 3 readings). The scatter of the blocks gives the sd of the noise variance.
2. Bias correction (bias-compensated least squares): the fit subtracts n_J · v from the J diagonal of the normal matrix (split fit: the forward rows from J forward, the back rows from J back). The noise of dw is not correlated with the noise of the mean speed of the row (the friction terms), because the two windows have the same noise variance.
3. sd of J: sandwich M⁻¹ S M⁻¹ with the score g = x e + v c_J (the J column of the row). S has Bartlett weights over 16 rows (HAC). The rows share windows and readings, and a position torque that the fit does not model makes the residuals correlated. The part from the sd of v is added: (dJ/dv · sd_v)², with dJ/dv = Σ_j (M⁻¹)_Jj n_j c_j.
4. Check: the noise part of Σ dw² must be ≤ 50 %. Else the next try has a larger current difference (up + 0.5 gap, down − 0.5 gap, at least 0).
5. The current rule after a fit does not make i_up − i_dn smaller, and after an sd above the limit it makes it 1.5 times larger. Reason: a smaller difference gives a smaller dw per window, thus a larger noise part and a larger sd (board 1 in 6.12, tries 2–4).
6. New log line: the noise at rest, the noise of dw. The J line has a second line with J without the correction, the noise part of Σ dw², and the parts of the sd (noise variance, HAC, independent residuals for comparison).

The sim encoder noise now uses the `seed` setting (before: a fixed generator).

**Sim, noise sweep (one seed):** the measured noise was 1.51, 2.99, 5.08 counts for 1.5, 3, 5 counts set.

| Noise (counts) | Stepper J, before → after the correction | Noise part of Σ dw² | BLDC J, before → after | Noise part |
|---|---|---|---|---|
| 0 | 41.6 → 41.9 | 0.5 % | 23.8 → 24.0 | 0.3 % |
| 1.5 | 36.9 → 42.7 | 13 % | 19.6 → 25.9 | 9 % |
| 3 | 25.0 → 41.9 | 36 % | 15.5 → 23.2 | 27 % |
| 5 | 23.0 → 47.5 (try 3, sd 11.6, not accepted) | 44 % | 11.8 → 22.6 | 47 % |

**Sim, 16 seeds at 3 counts** (all fits of all tries for z = (J − truth) / sd):

| Motor | Truth | Accepted | Mean J | Bias | Scatter sd | z mean, z sd |
|---|---|---|---|---|---|---|
| Stepper | 42.07 | 16 of 16 (1–5 tries) | 43.89 | +4.3 % (2.6 sd of the mean) | 2.85 | +0.53, 1.03 |
| BLDC | 23.68 | 16 of 16 (1 try) | 23.67 | 0.0 % | 0.80 | +0.01, 0.86 |

Thus the sd agrees with the scatter on both motors (z sd approx. 1). On the stepper a bias of approx. +4 % remains.

**Sim matrix** (`tools/jp_matrix.sh`, new cases bldc_noise and step_noise, and the all cases with 3 counts): all 14 cases set J. After the k_t scaling, against the plant (24 and 54 g·cm²): bldc cases without noise −1.0 to +2.7 %, bldc_noise +4.5 % (1.2 sd), bldc_all +4.3 % (1.9 sd); step cases without noise −1.2 to +3.4 %, step_noise +4.1 %, step_all +14 % (2.3 sd).

**Stepper bias, not resolved.** A possible cause: the segment switch uses the speed estimate from the encoder. Thus the time of the current change depends on the encoder noise, and the noise of dw is correlated with the current integral of the row. The stepper pulses are 2–6 windows long, thus most rows have a switch. BLDC pulses are 25–57 ms long. A test that removed the rows with a switch was not conclusive (6 seeds, sd 10–20 g·cm² from the few rows). This is not verified.

**Limits of the noise model:**
- The noise is measured at rest. An INL error that the INL correction does not remove (harmonics above 4 per turn) is a noise only in motion. The model does not include it.
- The noise of |w| in the friction bins is not corrected (it smooths the friction curve).

**Next steps (not done):**
1. Board tests of the noise model, each with the other hub port off. Compare board 2 with the speed ramps (43 g·cm²).
2. Stepper bias: pulses with fixed times from the last try (the speed only as a safety limit). Then the current does not depend on the encoder noise.
3. The travel per direction and the per-turn terms (6.12, next steps 1).

### 6.14 Board 1 with the noise model of 6.13 (2026-11-25)

Board 1 (17HS16), hub port 2 off. Log `board1-id-dyn-jnoise-2026-11-25.log`.

| Try | i_up, i_dn (mA) | Noise at rest (counts rms, white) | Noise part of Σ dw² | J without / with the correction (g·cm²) | sd: total, HAC, noise variance, independent | Forward, back | Result |
|---|---|---|---|---|---|---|---|
| 1 | 98.2, 0 | 1.71 | 15.5 % | 26.39 / 31.88 | 1.95, 1.93, 0.28, 1.81 | 38.30, 24.16 | forward and back differ by more than 25 % |
| 2 | 136.6, 36.3 | 1.49 | 9.4 % | 40.33 / 44.91 | 1.77, 1.72, 0.44, 2.07 | 44.15, 45.64 | accepted |

- J 44.91 g·cm², after the k_t scaling (k_t 0.1962 N·m/A from the speed levels) 50.35 g·cm².
- The FOC servo gave 47–60 g·cm² (`foc-servo.md` 7.3). The speed ramps gave 54.75 g·cm², sd of the mean 12.5 (not usable). Board 1 has no ground truth.
- The encoder noise at rest is approx. 1.5–1.7 counts, less than the approx. 3 counts of `foc-servo.md` 6. Possibly an INL error that the INL correction does not remove adds noise in motion (6.13, limits). This is not verified.
- Try 2 had a larger current difference (100 mA against 98 mA) and shorter pulses (7.8 / 9.0 ms). The noise part was smaller (9.4 %), and forward and back agreed (difference 3 %).
- Try 1: the per-turn term was 36.8 mA, and the friction forward and back were 45–55 and 104–129 mA. This is the collinearity of 6.12 (a short travel per direction). Try 2: per turn 11.1 mA, friction 54–90 and 81–108 mA.
- The residual warning stays (12.9 mA, more than 10 % of i_up − i_dn).

Board 2 did not come back after hub port 2 was switched off and on for the board 1 test (VBUS changed between 5 V and 0.2 V for more than 3 minutes). It came back after port 2 was off for 15 s.

**Board 2 (42BLF01), hub port 1 off, PD 20 V 4500 mA.** Log `board2-id-dyn-jnoise-2026-11-25.log`.
- Try 1 accepted: J 32.10 g·cm² (32.48 after the k_t scaling), sd 0.77 (HAC 0.77, noise variance 0.07, independent 0.88). Forward 31.60, back 32.60. 515 window pairs.
- Encoder noise at rest 1.40 counts. The noise part of Σ dw² is only 4.2 %: J without the correction 30.66 g·cm². The pulses are long (23 / 42 ms) and the speed change per window is large.
- The speed ramps gave 43.07 g·cm² (sd of the mean 0.30), the same as before (43.0–43.3). Thus the J pulses are still 25 % less than the ramps. The encoder noise is not the main cause on board 2.
- The residual rms is 71.1 mA (warning), the detent model error h 48.5 mA, 2h 42.8 mA. The friction bins are not monotonic (back 125 / 81 / 114 / 110 mA). The same as in 6.12.
- The sd of 0.77 g·cm² includes only the noise and the correlated residuals. It does not include a bias from a torque that the fit does not model. Thus J and the sd are not reliable on board 2.
- Coasts (J of the ramps fixed): τ_c 3.8–4.5 mN·m.

**Next steps (not done):**
1. Board 2: save the windows of one try and fit offline with more position terms (detent harmonics above 2h, a detent model from the speed levels). Find the torque in the residual of 71 mA.
2. Find which J is correct on board 2. The ramps use the friction from the speed levels. The J pulses use their own friction bins. A test with a known added inertia would give a ground truth.

**Board 2 detent from the spin test (plot `board2-detent-spin-2026-11-25.png`, script `board2-detent-spin-plot.py`, data `board2-spin-dump-2026-11-25.log` from `dyn_spin_dump`):**
- The offline fit of the bins gives the firmware values: 1, 2, 6, 12 per el. period 20.5, 12.2, 257.3, 44.7 mA.
- The measured detent current has an rms of 194 mA. The residual after the spin fit is 58.1 mA rms.
- The largest terms of the residual (per turn): 12 (3 per el. period) 69.0 mA, 36 (9 per el. period) 25.4 mA, 22 and 26 (sidebands of 24) 14.4 and 12.7 mA, 2 per turn 16.0 mA, 60 and 72 approx. 12 mA. The residual has sharp steps at 12 per turn.
- The J pulse fit and the feedforward have no 3 and 9 per el. period terms. This agrees with the J pulse residual of 71 mA. The cause of the 3 per el. period term (motor or current sense) is not known.

### 6.15 J pulses: position terms at 3 and 9 per electrical period (2026-11-25)

**Change:** the J pulse fit has 4 more position terms: sin and cos of 3 and 9 times the electrical angle (core 1 calculates them from sin and cos of the electrical angle with the triple angle formulas). Reason: the spin test of board 2 has 69.0 mA at 3 and 25.4 mA at 9 per el. period, and the fit did not have these terms (6.14). The position terms are now h, 2h, 1, 2, 3, 9 per el. period (12 terms) and 1 per turn (2 terms). A window is now 128 bytes: the store has 480 windows (240 per direction), before 640. The log line of the position torque shows the 3 and 9 terms.

**Sim, new case bldc_r3** (`jp_matrix.sh`): 42BLF01 model, friction as bldc_b2, encoder noise 1.5 counts, a torque of 2.5 mN·m at 3 per el. period (`cog2_nm 2.5e-3`, `cog2_harmonic 3`, 68.3 mA at k_t 0.0366). Truth in these k_t units 23.68 g·cm².

| Seed | J without the 3, 9 terms (g·cm²), residual | J with the 3, 9 terms, residual |
|---|---|---|
| 1 | 18.25 (sd 0.53), 40.5 mA | 24.11 (sd 0.23), 22.3 mA |
| 2 | 18.17 (sd 0.51), 41.7 mA | 24.34 (sd 0.20), 21.3 mA |
| 3 | 18.16 (sd 0.59), 42.2 mA | 24.11 (sd 0.20), 22.9 mA |

- Without the terms, J is 23 % too small, and the sd does not show the error. Board 2 was 25 % less than the speed ramps (6.14).
- With the terms, J is +2 %, and the fit gives 68.21 mA at 3 per el. period (68.3 set).

**Sim matrix with the new terms** (J after the k_t scaling against the plant): bldc −1.1 to +4.5 % (all cases), bldc_r3 +1.8 %. Stepper without noise −1.2 to +3.4 %. step_noise +7.0 % (sd 4.1 before the scaling, 2 tries), step_all +18.4 % (2.7 sd, 2 tries). In 6.13 they were +4.1 % and +14 %. These are single seeds. The stepper bias of 6.13 is still not resolved.

**Next steps (not done):**
1. Board 2 test with the new terms, hub port 1 off. Compare with the speed ramps (43 g·cm²).
2. Board 1 test.
3. The feedforward (`det_h`, h and 2h) also does not have the 3 and 9 terms. The speed ripple of board 2 is then larger than necessary.

### 6.16 J pulses: position harmonics by the phase count (2026-11-25)

**Change:** the position terms of the J pulse fit depend on the phase count (`_jw_harm`, set in `_prepare_jpulse`): harmonics per electrical period 1, det_h, 2 det_h, and the torque ripple of the motor type. 3-phase: 3 and 9. 2-phase: 2, 4 and 8. Each harmonic is used once (2-phase with det_h 4: 4 and 8 are also the detent terms). Thus 3-phase (det_h 6): 1, 3, 6, 9, 12. 2-phase (det_h 4): 1, 2, 4, 8. Core 1 calculates the harmonics of the electrical angle by rotation (sin and cos of n + 1 from n). The detent terms now also use the electrical angle of the encoder (before: the angle of the detent model, `_det_sc`). The sin and cos pair of a harmonic gives the same fit for any phase offset. The log line shows the amplitude of each harmonic.

**Sim matrix** (J after the k_t scaling against the plant):

| Case | 6.15 | 6.16 |
|---|---|---|
| bldc | +2.8 % | +2.7 % |
| bldc_b2 | +1.5 % | +1.5 % |
| bldc_stribeck | +0.9 % | +0.9 % |
| bldc_pos | −1.1 % | −6.8 % |
| bldc_sense | +0.1 % | +0.1 % |
| bldc_r3 | +1.8 % | +1.8 % |
| bldc_noise | +3.0 % | +3.0 % |
| bldc_all | +4.5 % | +2.0 % |
| step | +3.4 % | +3.5 % |
| step_drag | −0.8 % | −0.6 % |
| step_stribeck | −0.1 % | 0.0 % |
| step_pos | −1.2 % | −1.2 % |
| step_sense | −0.9 % | −0.9 % |
| step_noise | +7.0 % | +1.3 % (3 tries) |
| step_all | +18.4 % | +10.4 % (2 tries) |

- bldc_pos has a torque at 2 per el. period (`cog2_harmonic 2`, 27 mA). The 3-phase set has no 2 per el. period term. Thus J is 6.8 % too small. The spin test of board 2 has 12.2 mA at 2 per el. period (6.14).
- The stepper noise cases are single seeds. Their change is possibly a seed effect, not an effect of the terms.

**Change 2 (2026-11-25):** the 3-phase set also has 2 per el. period: 3-phase (det_h 6) 1, 2, 3, 6, 9, 12 (6 harmonics, the store limit DYN_JW_NH). 2-phase is the same as above. Sim matrix: bldc_pos −1.1 % (2 per el. period found: 26.5 mA, 27 mA set), bldc_all +4.5 %. The other cases are the same as in the 6.16 column above.

**Next steps (not done):** board tests (board 2 first, hub port 1 off), then board 1.

### 6.17 Board 2 with the harmonics of 6.16 (2026-11-25)

Board 2 (42BLF01), hub port 1 off, PD 20 V 4500 mA. Log `board2-id-dyn-jharm-2026-11-25.log`.

- J pulses, try 1: J 33.29 g·cm² (33.59 after the k_t scaling), sd 0.72. Forward 33.21, back 33.38. 468 window pairs (store full). Noise 1.32 counts, 3.6 % of Σ dw².
- Residual rms 66.1 mA (6.14: 71.1 mA). Position terms per el. period: 1: 14.5, 2: 8.9, 3: 28.2, 6: 48.1, 9: 10.1, 12: 22.8 mA.
- The 3 per el. period term is 28 mA, not 69 mA as in the spin test. The spin test has a field current of 1000 mA, the J pulses approx. 0–290 mA. A ripple that increases with the current agrees with this, but it is not verified. The new terms changed J by only +3.7 % (32.10 → 33.29). Thus the 3 per el. period term is not the cause of the difference from the ramps. The sim result of 6.15 (bldc_r3) used a 3 per el. period torque of 69 mA at all currents.
- Speed ramps: J 42.87 g·cm² (sd of the mean 0.47).
- Coasts (no current, thus no current sense error) with the speed-level friction from the current: the J that agrees is 33.9, 36.4, 33.5, 32.0, 33.8, 37.5 g·cm² (mean 34.5, sd 2.0). The earlier board 2 runs gave 32–43 g·cm² (mean approx. 36).

**Analysis:**
- A gain error g of the current sense changes the J pulses (g J) and the coast agreement (g J) by the same factor. The ramps also use the measured current and the current friction, thus also g J. Thus a gain error does not explain the difference between the ramps and the other two methods.
- Two methods (J pulses 33.6, coasts 34.5) agree, and the ramps (42.9) do not. The coast method is independent of the J pulse fit (no position terms, no windows). Thus the ramps are possibly the wrong value on board 2. This is not verified. Board 2 has no ground truth.
- The residual of 66 mA is still not explained.

**Next steps (not done):**
1. Ground truth: a test with a known added inertia (a disc on the shaft) on board 2. Then compare the change of J from the J pulses, the ramps and the coasts.
2. Find the error of the ramps on board 2 (for example the detent part of the current in the ramp integrals, or the speed loop).
3. A console command to print the J pulse windows, for an offline analysis of the residual.

### 6.18 Speed ramps: a position torque biases J (2026-11-25)

**Sim test** (42BLF01 model, friction as bldc_b2, one position term at a time, J pulses and ramps of id_dyn):

| Plant term | Ramps J (g·cm²), up, down | J pulses (g·cm², after the k_t scaling) |
|---|---|---|
| per turn 1 mN·m (`tau_pos_per_rev 1`) | 22.12, 21.93, 22.32 | 23.85 |
| 2 per el. period 1 mN·m | 24.22 | 24.44 |
| 6 per el. period 2 mN·m | 24.26 | 24.30 |
| 3 per el. period 1 mN·m | 24.21 | 24.24 |

bldc_pos of the matrix (per turn and 2 per el. period) gave ramps 21.89 (−9 %, up = down).

**Cause:** the ramp formula has no position torque: J Δw = ∫ k(t) (k_t i_q − friction − τ_pos(θ)) dt, and the fit leaves out τ_pos. One cycle (up ramp, hold 40 ms, down ramp, hold 40 ms) moves approx. 1 turn (42BLF01 model: 0.73 + 0.27 turn; board 2: approx. 0.9 turn). Thus each cycle starts at almost the same shaft angle, and the error ∫ k τ_pos dt has the same value in each cycle. It does not average out over the 20 ramps of a direction. The low-speed hold has the largest part (∫ τ dθ / ω). Up and down ramps have errors with opposite signs of ∫ k τ dt, thus both J values change in the same direction (up = down). The sd of the ramps does not show this error.

**Fix (`_prepare_ramps`, `_run_step`):** after each up ramp, a new hold segment at w_hi (not used for J) continues until the shaft angle passes (i + 0.5) / 10 turn for cycle i (at most 1.2 turns more, window 0.005 turn). Thus the 10 cycles of a direction start at 10 angles spread over the turn, and each position torque harmonic m per turn adds 0 to the mean J (m not a multiple of 10). The error is then in the scatter of the ramps (the sd), not in the mean. The ramp integrals keep their length. A first version extended the up segment itself: the stepper up and down ramps then differed by a factor of 2 (42 / 80 g·cm²), because the long hold in the integral multiplies the friction model error.

**Sim after the fix:**

| Case | Ramps J before | after (up, down; sd of one ramp) |
|---|---|---|
| bldc_b2 | 24.24 | 24.25 (24.25, 24.25; 0.20) |
| per turn 1 mN·m | 22.12 | 24.42 (24.46, 24.38; 3.85) |
| bldc_pos | 21.89 | 24.33 (24.36, 24.31; 3.96) |
| 2 per turn 1 mN·m | – | 24.13 (24.22, 24.05; 2.94) |
| step (default friction) | 54.96 | 55.11 (54.77, 55.45; 1.85) |
| step_drag | 55.15 (sd one 25.6) | 56.31 (52.89, 59.77; 10.98) |
| step_pos | 54.14, not usable | 56.39, not usable (sd of the mean 13.2) |

The ramps now have 63 segments (limit 72) and take approx. 1–2 s more.

**Board 2:** the J pulse fit of 6.17 found only small low position terms (1 per turn 1.9 mA, 1 per el. period 14.5 mA), but the spin test has 16 mA at 2 per turn and the residual of the J pulses (66 mA) is not explained. Thus this cause is possible on board 2, but not verified. Next step: board 2 test with this version, hub port 1 off.

**Board 2 with the fix (2026-11-25),** hub port 1 off, PD 20 V 4500 mA. Log `board2-id-dyn-rampph-2026-11-25.log`.
- Ramps (63 segments, 3.3 ↔ 13.3 rev/s, 718 rev/s²): J 42.96 g·cm² (up 42.75, down 43.17), sd of one ramp 2.10, sd of the mean 0.33. Before the fix 42.87. Thus the phase-locked position torque is not the cause of the difference on board 2.
- J pulses: 32.58 g·cm², sd 0.83, residual 67.8 mA (6.17: 33.29).
- Coast check (J that agrees with the speed-level friction): 36.8, 44.5, 36.9, 46.1, 41.6, 45.9 g·cm² (mean 42.0, sd 4.3). In 6.17 the mean was 34.5. This check uses only the ratio tau_ci / tau_c, but the coast fit exchanges tau_c and B (forward tau_c 3.9–4.4 with B 0.013–0.019, back 3.5–3.6 with B 0.022–0.024 mN·m·s). Thus the check is not reliable, and the statement of 6.17 (the coasts agree with the J pulses) is not supported. With the total friction at the mean coast speed (10.7 rev/s, 67 rad/s): coasts 5.09–5.23 mN·m (mean 5.15, with J 42.96 fixed), speed levels from the current 3.748 + 0.0160 · 67 = 4.82 mN·m. The J that agrees is then 42.96 · 4.82 / 5.15 = 40.2 g·cm².
- The three values increase with the speed of the method: J pulses 32.6 (2.1–8.4 rev/s), coast check approx. 40 (approx. 10.7 rev/s), ramps 43.0 (3.3–13.3 rev/s, the acceleration current at all speeds of the ramp). A torque per measured current that changes with the speed agrees with this. This is not verified.

**Next step:** measure J with the J pulses and the ramps in the same speed band (for example the ramps at 2.1–8.4 rev/s, and the J pulses at 3.3–13.3 rev/s). If each method gives a J that depends on the band, the cause is in the motor or the current sense, not in the method.

### 6.19 J pulses and ramps in the same speed band (2026-11-25)

**Change:** `id_jpulse [w_lo w_hi]` and `id_ramps [w_lo w_hi]` (rev/s) set the speed band of the test (`_seq.jp_band`, `_seq.rp_band`, `_band`, `_band_args`). Limit: 0 < w_lo < w_hi ≤ 0.8 of the EMF speed. Without arguments, and in `id_dyn`, the default bands stay (J pulses 0.125–0.5, ramps 0.2–0.8 of the EMF speed). The ramps need the speed-level friction and J (run `id_dyn` first).

**Sim** (42BLF01 model, bldc_b2 friction, noise 1.5 counts): J pulses 2.1–8.4 rev/s 24.21, 3.3–13.3 rev/s 24.24; ramps 2.1–8.4 rev/s 24.58, 3.3–13.3 rev/s 24.40 g·cm² (plant 24).

**Board 2,** hub port 1 off, PD 20 V 4500 mA, `id_dyn`, then the bands. Log `board2-id-dyn-band-2026-11-25.log`.

| Method | Band (rev/s) | J (g·cm²) | sd |
|---|---|---|---|
| J pulses (id_dyn) | 2.09–8.37 | 32.87 | 0.76 |
| J pulses | 2.1–8.4 | 33.10 | 0.68 |
| J pulses | 3.3–13.3 | not run: 13.3 is above the limit 13.29 | – |
| Ramps (id_dyn) | 3.3–13.3 | 43.24 (up 42.89, down 43.58) | sd of the mean 0.36 |
| Ramps | 2.1–8.4 | 42.79 (up 42.78, down 42.81) | sd of the mean 1.26 |

- In the same band (2.1–8.4 rev/s), the J pulses give 33.1 and the ramps 42.8 g·cm². The ramps do not change with the band (42.8 / 43.2). Thus the difference is not a speed effect (6.18 hypothesis not correct). The difference is in the methods.
- Differences of the methods: the J pulses have no speed loop and currents 0 and 280 mA (no braking current). The ramps have the speed loop, an acceleration current of approx. ±0.35 A plus the friction (braking current in the down ramps), and short ramps (approx. 9–14 ms) between holds. A torque per measured current that depends on the current (for example a current-dependent torque ripple, or a current sense error that depends on the current level or sign) could change the two methods by different amounts. This is not verified.

**Next steps (not done):**
1. Ramps with a smaller ramp rate (acceleration current similar to the J pulses), and J pulses with a negative down current. If J changes with the current level, the cause is a current-dependent torque or sense error.
2. A known added inertia on board 2 (ground truth).

### 6.20 J pulses and ramps at different current levels (2026-11-25)

**Change:** `id_jpulse [w_lo w_hi [i_up_ma i_dn_ma]]` sets the up and down currents of the J pulses (`_seq.jp_i0`). `id_ramps [w_lo w_hi [rate]]` sets the ramp rate in rev/s² (`_seq.rp_rate`). The firmware limits the rate by `ramp_i`. `id_dyn` resets the two settings to the defaults.

**Sim** (42BLF01 model, bldc_b2 friction, noise 1.5 counts): J 24.2–24.6 g·cm² at all current levels and rates (plant 24).

**Board 2,** hub port 1 off, PD 20 V 4500 mA, `id_dyn`, then the levels in the band 2.1–8.4 rev/s. Log `board2-id-dyn-current-2026-11-25.log`.

| Method | Currents or rate | J (g·cm²) | sd |
|---|---|---|---|
| J pulses (id_dyn) | 280 / 0 mA | 32.91 | – |
| J pulses | 150 / 0 mA | 20.48 | 1.43 (residual 50.7 mA) |
| J pulses | 280 / 0 mA | 33.08 | 0.76 |
| J pulses | 500 / 0 mA | 37.29 | 0.65 |
| J pulses | 280 / −200 mA | 37.59 | 0.58 (residual 74.7 mA) |
| Ramps (id_dyn, 3.3–13.2 rev/s) | default | 43.12 | – |
| Ramps | 175 rev/s² | 43.83 | sd of the mean 0.84 |
| Ramps | 350 rev/s² | 43.49 | – |
| Ramps | 700 requested, 544 rev/s² (ramp_i limit) | 43.22 | – |

- The J pulses increase with the current difference Δi = i_up − i_dn. The J pulses at 500 / 0 mA and at 280 / −200 mA give almost the same J (Δi 500 and 480 mA). Thus J depends on Δi, not on the sign of the down current.
- The ramps do not change with the rate (43.2–43.8 g·cm²).
- Fit of the five J pulse values to J_est = J · (1 − c / Δi): J 45.4 g·cm², c 81 mA (k_t · c = 3.5 mN·m), rms error 0.6 g·cm². The fit J_est = J · Δi / (Δi + c) is worse (rms 2.0). The J of the first fit (45.4) is near the ramps (43.2).
- Interpretation (not verified): in the J pulses, a torque of approx. 3.5 mN·m acts against the acceleration in the up window, and the model does not include it. The friction bins are the same for the up and down windows, so the fit cannot separate this torque from the current. Possible causes: a friction that increases with the motor current or the motor torque (for example a bearing or magnetic load), or a torque per current that is smaller than k_t at the current step. The ramps have a speed loop and a large acceleration current at each ramp, so a constant error of this type has a smaller effect there. This is not verified.

**Next steps (not done):**
1. A J pulse model with a separate friction term for the up window (or for the sign of the torque). Check it in the sim with a torque-dependent friction.
2. J pulses at a larger Δi (for example 800 / −400 mA). If the fit above is correct, J approaches 43–45 g·cm².
3. A known added inertia on board 2 (ground truth).

### 6.21 One friction model: tau_c sgn(w) + B w (2026-11-25)

**Change:** all friction models of the firmware are now the two-term model tau_c·sgn(w) + B·w (static and dynamic friction).
- Speed levels (tau_ci, B_i), coasts (tau_c, B), the ramps and the FOC friction feedforward already used this model.
- The J pulse fit used 4 hat-function bins per direction on |w| (DYN_JW_NB). It now has 2 terms: tau_c·sgn(w)·t_w and B·w·t_w, with w the mean speed of the window pair (DYN_JW_NF 2). The terms are the same for both directions. The log line gives tau_c, B and the friction current at the band limits. The current rule of the next try uses these two friction currents.
- The sim plant (`sim_plant.c`) keeps its Stribeck part and the static friction at zero speed. It is the test plant, not a model of the firmware. The Stribeck part is 0 by default.

**Sim** (`tools/jp_matrix.sh`, J pulses before the k_t scaling, g·cm²):

| Case | 4 bins | 2 terms | Plant |
|---|---|---|---|
| bldc | 24.39 | 24.20 | 24 |
| bldc_b2 | 24.02 | 23.95 | 24 |
| bldc_stribeck | 23.91 | 23.91 | 24 |
| bldc_pos | 23.45 | 23.44 | 24 |
| bldc_sense | 23.86 | 23.82 | 24 |
| bldc_r3 | 24.11 | 24.15 | 24 |
| bldc_noise | 24.37 | 24.29 | 24 |
| bldc_all | 24.93 | 24.92 | 24 |
| step (after the k_t scaling) | 55.87 | 55.87 | 54 |
| step_drag | 53.67 | 53.57 | 54 |
| step_stribeck | 54.00 | 54.25 | 54 |
| step_pos | 53.36 | 53.26 | 54 |
| step_sense | 53.50 | 53.65 | 54 |
| step_noise | 55.43 (try 3) | 49.06 (try 1, sd 3.61) | 54 |
| step_all | 59.64 (try 2) | 49.05 (try 2, sd 2.94) | 54 |

The two models give the same J in all cases without much encoder noise. In step_noise and step_all, the tries and thus the results are different, and the difference is in the range of the sd (approx. 3–4 g·cm² before the k_t scaling). Even with the Stribeck plant (no two-term friction), the two-term fit gives the plant J.

**Board 2** (port 1 off, PD 20 V 4500 mA, band 2.1–8.4 rev/s for the levels). Log `board2-id-dyn-2term-2026-11-25.log`.

| J pulses, i_up / i_dn (mA) | Δi (mA) | J (g·cm²), 2 terms | sd | 4 bins (6.20) | tau_c (mN·m) | B (mN·m·s) |
|---|---|---|---|---|---|---|
| id_dyn, 280 / 0 | 280 | 32.34 | 0.81 | 32.91 | 3.62 | 0.0204 |
| 150 / 0 | 150 | 20.93 | 1.64 | 20.48 | 3.78 | 0.0173 |
| 280 / 0 | 280 | 32.42 | 0.77 | 33.08 | 3.65 | 0.0201 |
| 500 / 0 | 500 | 36.69 | 0.67 | 37.29 | 3.66 | 0.0180 |
| 280 / −200 | 480 | 37.28 | 0.56 | 37.59 | 3.77 | 0.0197 |
| 800 / −400 | 1200 | 40.81 | 0.33 | – | 4.38 | 0.0009 |

- Ramps (id_dyn): 42.61 g·cm² (up 42.17, down 43.04), sd of the mean 0.32.
- Speed levels: tau_ci 3.68 mN·m, B_i 0.0163 mN·m·s. Coasts: tau_c 4.43 mN·m, B 0.0093 mN·m·s.
- The two-term friction does not change the J pulse result (difference ≤ 0.7 g·cm²). The dependence on Δi stays. Thus the friction shape (bins) is not the cause.
- The fit of 6.20, J · (1 − 81 mA / Δi) with J 45.4, gives 42.3 at Δi 1200 mA. The measured value is 40.8. At Δi 1200 mA, the J pulses are near the ramps (42.6).
- At 800 / −400 mA the J pulse tau_c increases to 4.38 mN·m (3.6–3.8 at the other levels), and B is approx. 0. This agrees with a friction that increases with the current or the torque. This is not verified.

**Board 1** (17HS16, port 2 off). Log `board1-id-dyn-2term-2026-11-25.log`.
- J pulses try 1 (98.9 / 0 mA, 0.42–1.67 rev/s): 34.92 g·cm², sd 2.30, forward 38.16, back 31.26. The fit accepts it (forward and back differ by 20 %, limit 25 %). After the k_t scaling: 39.14 g·cm².
- In 6.14, the 4-bin fit gave 31.88 at the same currents (forward 38.30, back 24.16), and rejected it. Try 2 (136.6 / 36.3 mA) then gave 44.91 (50.35 after the k_t scaling).
- Ramps: 54.59 g·cm² (up 46.92, down 62.15), sd of the mean 11.50: not usable.
- Thus board 1 now gives a lower J (39.1 against 50.4). The two-term fit makes the try 1 forward and back values nearer, so the fit accepts try 1, which has i_dn 0. On board 2 the J pulses with i_dn 0 also give a lower J. The J pulse limits (sd, forward and back) do not detect this error.

**After the board 1 test,** board 2 did not come back (port 2 VBUS 0.2 V, also after a second off/on of 15 s). It needs a replug.

### 6.22 Torque map: position torque at constant speeds (2026-11-25)

**Change:** new test `id_tmap <w1> [w2 ... w8]` (rev/s, signed, 0.2 ≤ |w| ≤ 0.8 of the EMF speed), turns per speed `id_tmap_turns <n>` (default 20). The speed loop holds each speed. Core 1 sums i_q, i_q without the detent feedforward, and w per shaft angle bin (128 bins of the raw encoder, no INL correction) over whole turns (`_tq_*`). The trace (`_trc`) records the first turn of each speed. `dyn_tmap_dump` prints the bins, `dyn_speed_dump` the first turns. The test sets no parameters. Plot: `tmap-plot.py <log> <png> [title]`. The torque is k_t·i_q − J·w·dw/dθ (the turn mean) or k_t·i_q − J·dw/dt (the first turn).

**Sim** (bldc_r3: 2.5 mN·m at 3 per electrical period, = 12 per turn): the map gives 2.45–2.55 mN·m at 12 per turn at all speeds, forward and back.

**Board 2** (42BLF01, hub port 1 off, 20 turns per speed, after `id_dyn`: J pulses 32.64, ramps 42.95 g·cm²). Log `board2-tmap-2026-11-25.log`, plots `board2-tmap-2026-11-25.png`, `board2-tmap-2026-11-25-turn.png`.

| Speed (rev/s) | Mean torque (mN·m) | 4/turn (1/el) | 8/turn (2/el) | 12/turn (3/el) | 16/turn (4/el) | 24/turn (6/el, det_h) | 1, 2, 3/turn |
|---|---|---|---|---|---|---|---|
| +1 | +4.00 | 0.96 @ −70° | 0.32 | 1.78 @ +119° | 0.40 | 0.44 | ≤ 0.09 |
| +2.5 | +3.96 | 1.76 @ −58° | 0.36 | 1.76 @ +115° | 0.38 | 0.42 | ≤ 0.16 |
| +5 | +4.22 | 1.73 @ −56° | 0.78 | 1.87 @ +106° | 0.35 | 0.51 | ≤ 0.11 |
| +10 | +5.12 | 2.97 @ −77° | 1.71 | 1.77 @ +87° | 0.73 | 0.79 | ≤ 0.24 |
| −1 | −3.97 | 1.67 @ −57° | 0.85 | 1.73 @ +114° | 0.39 | 0.41 | ≤ 0.11 |
| −2.5 | −3.91 | 1.84 @ −67° | 0.83 | 1.72 @ +119° | 0.43 | 0.35 | ≤ 0.16 |
| −5 | −4.14 | 2.19 @ −59° | 0.39 | 1.79 @ +126° | 0.35 | 0.47 | ≤ 0.13 |
| −10 | −5.07 | 3.22 @ −71° | 0.67 | 1.60 @ +141° | 0.16 | 0.77 | ≤ 0.19 |

Amplitudes in mN·m of the turn mean without the detent model (k_t i_q − detent feedforward − J w dw/dθ), phase on the raw shaft angle.

- With the detent feedforward, the turn-mean torque is ±10–15 mN·m (mostly 24/turn), the same at all speeds and in both directions.
- Without the detent model, the remainder is ±3–7 mN·m. All large harmonics are multiples of np (electrical). The per-turn harmonics 1, 2 and 3 (mechanical, for example eccentricity) are ≤ 0.24 mN·m.
- 12/turn (3/el): 1.6–1.9 mN·m, the same at all speeds, the same phase in both directions. Thus it is a position torque (not a delay effect). The J pulse fit gives 20–39 mA (0.9–1.7 mN·m) for this term, and the value increases with the J pulse current (6.21 log: 20, 29, 33, 39, 38 mA at Δi 150, 280, 500, 480, 1200 mA).
- 4/turn (1/el): 1–3.2 mN·m, the same phase in both directions, larger at 10 rev/s. The J pulse fit gives only 10–16 mA (0.4–0.7 mN·m) for this term.
- 24/turn (detent model error) and 8/turn change phase and size with the speed.
- The mean torque is symmetric (forward and back within 0.1 mN·m) and increases with the speed: 4.0 (1–2.5 rev/s), 4.2 (5 rev/s), 5.1 (10 rev/s) mN·m.
- The first turn (instantaneous, page 2): the speed ripple is ±50–75 % at 1 rev/s and ±5 % at 10 rev/s. The torque ripple is ±10–20 mN·m (detent), with no other visible pattern.

**Board 1** (17HS16, hub port 2 off, 10 turns per speed). Log `board1-tmap-2026-11-25.log`, plots `board1-tmap-2026-11-25*.png`. The 128 bins resolve harmonics up to 64 per turn only (1/el = 50/turn). 28/turn and 22/turn are aliases of 100 and 150/turn.
- Mean torque: forward 16.4, 17.6, 18.0, 19.1 mN·m; back 18.1, 18.6, 18.5, 19.4 mN·m (0.5, 1, 1.5, 1.9 rev/s).
- 50/turn (1/el): 2.1–5.0 mN·m forward, 4.2–6.0 back, the same phase (+116° to +132°) in both directions, larger with speed.
- Per-turn harmonics 1–8: ≤ 0.46 mN·m.
- The serial port dropped during `dyn_speed_dump`: the first turns of the speeds −1.5 and −1.9 rev/s are missing.

**Findings for the J difference (not verified):**
1. No large mechanical per-turn torque on either board. A torque that is locked to the turn is thus not the cause.
2. The large position torques are electrical (1/el and 3/el on board 2). Their sizes in the J pulse fit (at Δi 150–1200 mA) differ from the torque map (at approx. 100 mA, speed loop), and the 3/el term of the J pulses increases with the current. A position torque that is proportional to the current (a ripple of k_t, for example an EMF harmonic) agrees with this. In the J pulses the current is i_up in the up windows and i_dn in the down windows, but the fit has one constant coefficient per term. This is a candidate for the Δi dependence. Next step: a fit term per harmonic proportional to i_q (i_q sin, i_q cos), checked in the sim with a current-proportional ripple.

**Board handling:** board 1 reset when hub port 2 was switched on, and the serial port of board 1 dropped after `pd_req` (two times). Board 1 has a 21 V 3 A PPS contract from its boot, so the run without `pd_req` worked. A console script that writes each line at once (`console2.py` in the scratchpad) keeps the log when the port drops.

### 6.23 Torque map with the encoder delay and the INL corrected (2026-11-25)

**Problem in 6.22:** the bins used the raw reading (no INL correction, no delay correction), and the J·w·dw/dθ term used the speed of the angle filter. The filter speed has a lag at the ripple frequencies (12/turn at 10 rev/s = 120 Hz).

**Change:**
- Current sums (i_q, i_q without the detent model): bin of the raw reading minus the INL, plus w·t_enc (the angle at the time of the current samples). `id_tmap_adv <us>` sets t_enc (default 0).
- Speed sums: bin of the raw reading minus the INL (no advance: the speed comes from the same delayed angle, so both parts of k_t·i_q − J·w·dw/dθ then have the same angle). New sum: the angle change per loop (`_tq_dr`, a speed with no filter lag). `dyn_tmap_dump` has a 7th column with this speed, and `tmap-plot.py` uses it if the log has it.
- t_enc is not t_adv. t_adv (speed levels) is the encoder delay plus the output delay. In the sim without an encoder delay, t_adv is 112 µs (output delay only). With `mag_delay_us=150`, the sim gives t_adv 261.6 µs. Board 2 has t_adv 262.6 µs, thus t_enc ≈ 151 µs.

**Sim** (bldc_r3, 2.5 mN·m at 12/turn, J g·cm² of the plant 24), amplitude and phase at 12/turn:

| Case | +1 rev/s | +10 rev/s | −1 rev/s | −10 rev/s |
|---|---|---|---|---|
| 6.22 (raw bins, filter speed) | 2.46 @ −75° | 2.46 @ −98° | 2.46 @ −71° | 2.45 @ −47° |
| raw bins + INL, filter speed, no encoder delay | 2.46 @ −75° | 2.46 @ −103° | 2.46 @ −71° | 2.45 @ −42° |
| new, no encoder delay, t_enc 0 | 2.38 @ −74° | 2.28 @ −73° | 2.38 @ −72° | 2.31 @ −73° |
| new, encoder delay 150 µs, t_enc 150 | 2.40 @ −74° | 2.31 @ −73° | 2.40 @ −72° | 2.34 @ −71° |
| new, encoder delay 150 µs, t_enc 0 | 2.42 @ −74° | 2.34 @ −74° | 2.42 @ −72° | 2.38 @ −70° |

- The phase drift of 6.22 came from the lag of the filter speed, not from the encoder delay. With the angle-change speed the phase is constant (±3°).
- At this harmonic, the encoder delay has a small effect: at high speed the J·w·dw/dθ term is most of the torque, and it has no delay error.
- The amplitude is 4–9 % low (2.28–2.42 against 2.5). Cause not known.

**Board 2** (hub port 1 off, 20 turns per speed, t_enc 151 µs; `id_dyn` before: J pulses 31.80, ramps 42.92 g·cm²). Log `board2-tmap2-2026-11-25.log`, plot `board2-tmap2-2026-11-25.png`. Amplitude (mN·m) and phase on the shaft angle, without the detent model:

| Speed (rev/s) | Mean (mN·m) | 1, 2, 3/turn | 4/turn (1/el) | 8/turn (2/el) | 12/turn (3/el) | 16/turn | 24/turn |
|---|---|---|---|---|---|---|---|
| +1 | +3.97 | ≤ 0.06 | 0.42 @ −43° | 0.31 @ +129° | 1.74 @ +118° | 0.40 | 0.50 |
| +2.5 | +3.89 | ≤ 0.05 | 1.35 @ −47° | 0.38 @ +124° | 1.65 @ +117° | 0.34 | 0.37 |
| +5 | +4.19 | ≤ 0.09 | 1.51 @ −54° | 0.73 @ +127° | 1.60 @ +115° | 0.35 | 0.74 |
| +10 | +5.06 | ≤ 0.12 | 2.70 @ −68° | 1.56 @ +130° | 1.69 @ +123° | 0.69 | 1.20 |
| −1 | −3.98 | ≤ 0.07 | 1.73 @ −35° | 0.83 @ +130° | 1.69 @ +114° | 0.38 | 0.49 |
| −2.5 | −3.88 | ≤ 0.12 | 2.16 @ −38° | 0.79 @ +127° | 1.63 @ +115° | 0.39 | 0.33 |
| −5 | −4.17 | ≤ 0.08 | 2.24 @ −46° | 0.37 @ +134° | 1.60 @ +116° | 0.30 | 0.77 |
| −10 | −5.05 | ≤ 0.14 | 2.94 @ −62° | 0.68 @ −59° | 1.66 @ +108° | 0.23 | 1.60 |

- **12/turn (3/el):** 1.60–1.74 mN·m, phase +108° to +123° at all speeds in both directions (6.22: +87° to +141°). Thus it is a fixed position torque, at the same rotor angle in both directions.
- **4/turn (1/el):** 0.4–2.9 mN·m. It increases with the speed, and its phase moves by approx. −25° from 1 to 10 rev/s in both directions (the same sign). Forward at 1 rev/s it is 0.42, back 1.73 mN·m. It changed with the INL correction (6.22 forward 1 rev/s: 0.96), because the INL has a 4/turn term and 4/turn = 1/el for np 4. The spin test cannot separate an INL error at 4/turn from an electrical 1/el error (for example a current sense offset).
- **8/turn (2/el):** depends on the speed and the direction.
- **Mechanical 1, 2, 3/turn:** ≤ 0.14 mN·m.
- **Mean:** unchanged (3.9–4.2 mN·m up to 5 rev/s, 5.1 mN·m at 10 rev/s).
- **Noise:** at 10 rev/s, the angle-change speed adds a noise floor of approx. 0.4–0.6 mN·m at the high harmonics (plot). The 24/turn values at 10 rev/s are thus not reliable.
- Board 1 was not run again.

### 6.24 Stored J: the J pulses only for the first calibration (2026-12-01)

User decision (2026-12-01): the J pulses result is a bootstrap value. It is stored and marked as such. The more accurate later results (ramps) are also stored, and deleted only on demand. The stored J only has to be accurate enough for the speed loop of the calibration and for the start of the FOC Kalman filter. The filter then estimates J during the normal motion.

Before: all motor parameters were RAM only. Each `id_dyn` after a boot ran the J pulses, because the speed levels, the ramps and the coasts need a start J (speed loop gain J w_w / k_t, acceleration feedforward), and there is no default J (section 6.9).

**Storage** (`smol_motor_jstore.c`, file `/motor_j.bin` on littlefs: header, records, CRC, the same form as `/isense_cal.bin`). One record per method:
- `J pulses`: the J pulses result (bootstrap value).
- `ramps`: the speed ramps result.

Each record has J, the sd of J, the k_t of the measurement (J / k_t is the measured value), the motor model (np, phases) and the count of results since the last clear. A new result of a method replaces the record of that method. Not the config file: the user edits `/config.json` (integer keys, `cfg_set`, `cfg_save`), and the calibration results are machine data.

**Use:**
- Boot: `smol_motor_jstore_load()` after the config and the current sense table (also after a deferred FS format, and in the sim). The log lists the records.
- Start J: if J is not known (J ≤ 0), the speed levels, the ramps, the coasts and `id_dyn` take the ramps record, else the J pulses record, of the same motor model (np, phases). J is scaled with the k_t of the present psi_m. A record of another motor model is not used (log line).
- `id_dyn`: no J pulses if a measured J is known (a J pulses or ramps result of this boot, or a stored result). `id_dyn full`: with the J pulses. A J from `dyn_set j_gcm2` does not count as measured: `id_dyn` then runs the J pulses.
- The ramps sd part "(J − J before) / 2" now compares with the stored J. With a stored ramps record this is the repeatability between calibrations. The log names the source of "J before".
- The source of J is in the parameter print and in the ramps line: not known, dyn_set, J pulses, ramps, stored J pulses result, stored ramps result.
- File write: in `smol_motor_dyn_core0_run()` when no sequence runs and the loop is OFF (not between the stages). A flash erase stops the core 0 interrupts for up to several 10 ms, as with the config and the current sense table.

**Commands:** `dyn_jstore` (print the records and the J in use), `dyn_jstore clear pulses|ramps|all` (delete), `dyn_jstore load` (read the file again, the J in use does not change).

**Sim test** (one run, ideal plant, seed 0; the sim FS is in RAM and starts empty in each run):

| Step | Result |
|---|---|
| `id_dyn`, empty store | J pulses 53.89 (5 tries), ramps 55.27 g·cm² (as before this change). Both stored, file written after the sequence (76 bytes). |
| `dyn_set j_gcm2 0`, `dyn_jstore load`, `id_dyn` | start J 55.27 from the stored ramps result, no J pulses. Ramps 52.37 (J before: stored ramps result), stored (count 2). FOC move OK (J_0 52.4). |
| `dyn_jstore clear all`, `dyn_set j_gcm2 0`, `id_dyn` | J pulses 57.59, ramps 56.22 |
| `id_dyn full` with a known J | the J pulses run, but fail after 5 tries ("the encoder noise is too large against the speed change per window pair"). The sequence stops. The records do not change. |

Firmware build and core 1 RAM check OK. No board test (the file persistence over a reboot is not tested: the sim formats the FS at each start).

Notes:
- The ramps J of the same sim plant (J 54) in 3 calibrations: 55.27, 52.37, 56.22 g·cm² (±4 %).
- The J pulses needed 5 tries in two of three runs and failed in the third. With the stored J they run only on a new board or motor, or with `id_dyn full`.
- With `id_dyn full`, a failure of the J pulses stops the sequence, also when a usable J is known (behavior from before this change).

**Board 1 test** (2026-12-01, log `board1-jstore-2026-12-01.log`, board 2 port off during the test, back after 1 s): flash, calibration, `picotool reboot -f`, calibration, FOC moves.

| Part | Result |
|---|---|
| After the flash | store empty (no file before) |
| `id_dyn` | J pulses 45.29 g·cm² (2 tries, sd 1.03, residual warning), ramps 44.76 (sd 3.69, J before: J pulses). Both stored, file written after the sequence (76 bytes). 78 s. |
| After the reboot | `dyn_jstore`: both records read from the file. J in use: not known. |
| `id_dyn` | start J from the stored ramps result, no J pulses. Ramps 48.92 g·cm² (sd 4.14, J before 44.92 from the stored ramps result), stored (count 2). 76 s. |
| FOC | J_0 48.9 g·cm², `foc_move 1` and `foc_move -1`: no fault, hold e_x rms 0.90–0.93 counts, J estimate 50.1 → 52.0 |

- At the `id_dyn` command, psi_m is still the start value (k_t 0.1750 N m/A), thus the start J is 39.32 g·cm² (44.76 × 0.1750 / 0.1992). The spin test then sets the measured psi_m, and J scales back to 44.92. The scaling works as designed.
- Time: the J pulses on board 1 took only approx. 2 s here (2 tries), thus the calibration is only 2 s shorter. The main gain is that a failure of the J pulses (section 6.9, the sim: 1 of 3 runs) does not stop the calibration any more after the first calibration.
- Board 1 ramps repeatability: 44.76 and 48.92 g·cm² in two calibrations 2 minutes apart (+9 %, sd 3.7–4.1 each). Earlier today: 41.93.

### 6.25 Stored motor model (2026-12-02)

User request (2026-12-02): store the calibration, so that a restart keeps it. Before, only the J results (6.24), the current sense table and the config were in flash. The motor model was RAM only: after each restart, `foc_start` failed ("theta0 is not known") until a new calibration.

**Storage** (`smol_motor_pstore.c`, file `/motor_param.bin` on littlefs: header with magic, version and record size, one record, CRC, write through a new file and a rename, the same form as `/motor_j.bin`). The record has:
- the motor: phases, seq, shared terminal, np, det_h
- R, R_dt, L, psi_m, theta0, INL, t_adv (0: the timing value)
- friction: tau_c, B (coasts), tau_ci, B_i (speed levels)
- J, its sd, the k_t of the J measurement, the source of J
- the spin test result: detent and ripple harmonics, det_th0, the detent harmonic of the result, the friction current
- flags: theta0 known, spin test result known, psi_m from the speed levels

Not in the record: the test settings (`i_max`, `f_i`, `f_w`, `id_run_ma`, `skew`, `pwm_rip`, `kf`) and VBUS. A restart sets their defaults.

**Use:**
- Boot: `smol_motor_dyn_pstore_load()` after `smol_motor_jstore_load()` (also after a deferred FS format, and in the sim). The record must have possible values (phases 2 or 3, np 1..1000, finite values, R, L, psi_m > 0, theta0 in [0, 1) rev). Else the default model stays, and the next model change writes a new file.
- A J result of this boot (J pulses, ramps) is a stored result in the record. Thus `id_dyn` after a restart runs no J pulses, the same as with `/motor_j.bin`.
- File write: `smol_motor_dyn_core0_run()` compares the model with the record of the file in each call. A change that stays the same for 1 s starts the write, when no sequence runs and the loop is OFF. Thus a series of `dyn_set` commands gives one write, and `id_dyn` gives one write after the sequence. A read record gives the same record again, thus a boot gives no write.
- The record is correct only for the same motor and the same encoder mounting (theta0, INL). After a change of the motor or the magnet: `dyn_pstore clear`, then a new calibration. The firmware cannot find this change.

**Commands:** `dyn_pstore` (state: file present, theta0, spin test result, psi_m, J, changes not written yet), `dyn_pstore load` (read the file again and use it), `dyn_pstore clear` (delete the file, use the default model, the test settings stay). `load` and `clear` only while no test runs and the loop is off.

**Sim test** (`fs_get` and `fs_put` move the file between two runs, because the sim FS starts empty in each run; board 2 plant, `id_cal` in both runs):

| Run | Result |
|---|---|
| A: calibration (`dyn_set` of the board 2 values, `id_spin 1000`, `id_dyn`) | `/motor_j.bin` written, `/motor_param.bin` written 1 s later (164 bytes). FOC `mot_move 1 500`: hold e_x rms 0.75 counts, J 40.3 g·cm². |
| B: no calibration | `foc_start`: "theta0 is not known" (as before). |
| B: `fs_put` of the file of run A, `dyn_pstore load` | parameters the same as at the end of run A. J source: stored ramps result. No new write in 3 s. FOC `mot_move 1 500`: hold e_x rms 0.97 counts, J 41.0 g·cm². |
| B: `dyn_set r 1.2`, `dyn_set l_mh 0.8` | one write, 1 s after the second command |
| B: `dyn_pstore clear` | file deleted, default model. `foc_start`: "theta0 is not known". |
| B: a file of 100 bytes | "too short", default model stays |

**Board 2 test, no motor motion** (2026-12-02, log `board2-pstore-2026-12-02.log`): flash, 6 `dyn_set` commands (phases 3, np 4, R 1.1, R_dt 0.1, L 0.75 mH, psi_m 7.0 mWb), `picotool reboot -f`. One write (164 bytes) 1 s after the last `dyn_set`. After the restart (uptime 5 s), `dyn_param` shows the 6 values. No fault. Board 2 keeps these values now. The board 2 `dyn_set` commands after each boot (`board2-bringup.md`) are thus not necessary any more.

**Board 2 motor test** (2026-12-02, same log, board 1 port off during the test): calibration, file write, `picotool reboot -f`, `foc_start` and moves without a new calibration.

| Part | Result |
|---|---|
| Before | file present (the 6 `dyn_set` values), theta0 not known |
| `id_spin 1000`, `id_dyn` | no J pulses (start J 40.39 g·cm² from the stored ramps result of `/motor_j.bin`). Ramps J 41.17 g·cm² (sd 0.32). theta0 207.45 deg el., psi_m 7.066 mWb, INL −13.3 −15.3 8.3 4.4 counts. `/motor_j.bin` written after the sequence, `/motor_param.bin` 1 s later (164 bytes). |
| After the restart (uptime 5 s) | `dyn_pstore`: theta0 known, spin test result known, psi_m from the speed levels, J 41.17 g·cm² (stored ramps result). `dyn_param`: the same values as before the restart. |
| `foc_start` | running after 151.6 ms settle, no "theta0 is not known" |
| `foc_move 1`, `-1`, `0.25`, `-0.25` | no fault, hold e_x rms 0.78–0.99 counts, max 2.83 counts. J estimate 41.2 → 42.9 g·cm². |
| After `stop` | no new file write (the model did not change) |
| Board 1 port on | board 2 did not restart this time (uptime 34 s). The model stays in use. Both ports at 20 V. |

**Review fixes** (2026-12-02):
- theta0: the check accepts [0, 1] rev. A value in [0, 1) can round to 1.0f, and before the fix such a file was not used at the next boot. `_pstore_apply` sets 1.0 to 0.0 (the same angle).
- `dyn_pstore load` without a usable file (no file, wrong header or CRC, values not possible) does not mark the model in RAM as written. A change that is not written yet stays pending. At boot the model in use is the written state, as before.
- A failed file write sets a flag. `dyn_pstore` then says that the file does not have the model in use. The next model change writes again.
- `dyn_pstore clear` changes the model in RAM only if the file delete succeeds. The delete checks the core 1 init, the same as the write.
- `PSTORE_VERSION` must change with each change of the record (fields, order, meaning, units). The record size check finds only a change of the size.
- `dyn_pstore`: "psi_m not measured" (before: "from dyn_set").

Sim test of the fixes (seed 3): a file with theta0 = 1.0f: model in use, theta0 0.00 deg el., FOC `mot_move 1 500` hold e_x rms 0.61 counts. `dyn_set r 1.3`, then `dyn_pstore load` of a 100-byte file: "too short", the change stays pending and is written 1 s later. `dyn_pstore clear`: file deleted, default model. The write error flag is not tested (the sim has no write error). Board 2: flashed with the fixes, the stored model (theta0 207.45 deg el., J 41.17 g·cm²) is read and in use. No motor test after the fixes.

**Board 1 calibration with the model store** (2026-12-02, log `board1-pstore-2026-12-02.log`, firmware of 9a191f8, board 2 port off during the test): flash, `id_dyn`, `picotool reboot -f`, `foc_start` and moves without a new calibration.

| Part | Result |
|---|---|
| After the flash | no model file. `/motor_j.bin` from 2026-12-01: J pulses 45.29, ramps 49.82 g·cm² (6 results). |
| `id_dyn` | no J pulses (start J 43.79 g·cm² from the stored ramps result). Spin test theta0 −126.55 deg el., then 233.92 deg el. after the speed levels. psi_m 3.979 mWb. Ramps J 41.51 g·cm² (up 44.27, down 38.79, sd 5.16). Two speed segments partly at the voltage limit (warnings, those loops not used). `/motor_j.bin` written, `/motor_param.bin` 1 s later. 77 s. |
| After the restart (uptime 5 s) | `dyn_pstore`: theta0 known, J 41.51 g·cm² (stored ramps result). `dyn_param`: the same values. |
| `foc_start`, `foc_move 1`, `foc_move -1` | running after 110 ms, no fault. Hold e_x rms 0.97–1.11 counts, max 3.97 counts. J estimate 41.5 → 42.4 g·cm². |
| Board 2 port on | board 2 port back after 1 s, both ports at 20 V |

Board 1 ramps J in calibrations: 41.93, 44.76, 48.92 (2026-12-01), 41.51 g·cm² (today).
