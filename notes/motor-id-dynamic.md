# Motor identification with motion (stage 2, id_dyn)

Stage 2 of `servo-motor-model.md` 7: steps 2a–2d. Code: `firmware_rpico/src/smol_motor_dyn.c` (core 1: `smol_motor_dyn_step`, core 0: the evaluation and the sequence). The module runs in the loop state MOTOR_ID (`smol_motor_id_select_dyn`). The rotor must turn freely. Date: 2026-11-19.

## 1. Commands

| Command | Steps | Time (sim, 17HS16) |
|---|---|---|
| `id_spin [mA] [mrev/s] [turns]` | 2a. Default 500 mA, 200 mrev/s, 1 turn. Current limit: config `motor_i_rated_ma`, else 1500 mA | 12.9 s |
| `id_speed` | 2b | 21.3 s |
| `id_ramps` | 2c, J | 2.7 s |
| `id_coast [reps 1..7] [mrev/s]` | 2c, mechanical friction. Default 3 pairs at 2500 mrev/s | 0.75 s per coast |
| `id_heat [s] [mA1] [mA2]` | 2d, then the hot speed levels. Default 60 s, 1000 mA, 1500 mA | 60 s + 9.3 s |
| `id_dyn` | 2a, 2b, ramps, coasts | approx. 42 s |
| `dyn_param`, `dyn_set <name> <value>` | Print or set the parameters (`dyn_set j_gcm2 54`) | — |
| `dyn_dump [step]` | Angle samples of the last coast | — |
| `dyn_spin_dump` | The 2048 bins of the last spin (2a): samples, mean q1 and q2 for each direction | — |

Each test uses the parameters of the tests before it. Thus run them in the sequence 2a, 2b, 2c, or use `id_dyn`. 2d needs the cold ψ_m from 2b. All results are in RAM only (not stored).

## 2. Method

### 2.1 Settle phase (each test)

1. All 3 terminals go to the zero duty (cc 625).
2. The test waits until the filtered encoder angle (time constant 32 loops) stays within 2 counts for 2200 loops (110 ms).
3. The mean of the last 1000 loops is the current baseline of each terminal.
4. If the rotor does not stop in 2 s, the test stops (abort).

**Why the window is long.** In the `id_dyn` sequence, a test starts immediately after the previous test. The rotor still moves, and with the shorted windings it creeps into the detent. The time constant is approx. B_e / k_det = (k_t² / R) / k_det ≈ 16 ms (17HS16). The braking current of the creep goes into the baseline. But the encoder angle changes by less than 1 count. With a window of 10 ms, the baseline had errors of up to 7 mA, and J in the sequence was 41–47 g·cm² (true 54). With 110 ms, J is 54.4 g·cm².

### 2.2 Step 2a: slow open-loop spin

- A current vector of 0.5 A turns at 0.2 rev/s, 1 turn forward and 1 turn back.
- Pass 1: the harmonics of the load angle against the raw encoder angle give the INL (1, 2 and 4 per turn, 6 coefficients, `SMOL_INL_N`). The log also prints the 3/turn amplitude, which the model does not use.
- Pass 2: the INL-corrected angle gives θ0 (mean of the 2 directions), the friction (difference of the 2 directions), and the torque current harmonics 1, 2, 4 and 8 per electrical period.
- The detent model is y(φ) = a sin hφ + b cos hφ for h = 4 and 8 (torque current). The speed loop uses y as a feedforward. The coast fit uses −k_t·y as the detent torque.

### 2.3 Step 2b: constant speeds

- Current loop (dq PI, 400 Hz, EMF feedforward) and speed loop (PI, 30 Hz) on the encoder angle. Angle tracking filter: 400 Hz.
- Levels: ±0.5, 1, 1.5 and 2.5 rev/s. The EMF at 2.5 rev/s is approx. 3.5 V. The |u| limit is approx. 4.64 V at 20 V.
- q axis: u_q − ω_e L i_d = R i_q + ψ_m ω_e gives ψ_m (R fixed).
- d axis: the frame error ε = ε0 + ω_e (t_adv − t_d) gives θ0 and the delay t_d.
- Friction from the current: k_t i_q = τ_ci sgn ω + B_i ω.

**Current sense error at speed.** The measured i_q at speed has an error of approx. −2 mA at 3 rev/s in the sim (ideal sense, no friction). The error is a sampling effect and is proportional to 1/L. A simple model (−δ·u/L with δ_eff = 2.27 µs) gives −4 mA. The cause of the difference is not fully known. The firmware does not remove this error. Thus τ_ci and B_i are "apparent" values. J (2.4) uses τ_ci and B_i, so the error cancels. The coast (2.5) gives the mechanical τ_c and B.

### 2.4 Step 2c: speed ramps (J)

- Ramps 0.5 ↔ 2.0 rev/s at 500 rev/s², hold 40 ms, 10 pairs in each direction (40 ramps).
- For each ramp: J (ω̄_s − ω̄_{s−1}) = ∫ w(t) (k_t i_net − τ_ci sgn ω − B_i ω) dt.
- ω̄ is the mean speed of a tail (200 loops) from the encoder angle difference across the tail (INL corrected). The PLL speed lags and gave a bias.
- The weight w ramps up over the previous tail, is 1 between the tails, and ramps down over the own tail. A rectangular window gave a bias of +13 %.
- i_net = i_q − y(0): the detent part goes out, so the means need no complete detent periods.

### 2.5 Step 2c: coast (mechanical friction)

- The rotor turns at a constant speed (2.5 rev/s). Then the bridge goes off for 0.2 s. The firmware records the encoder angle (INL removed) in each loop.
- Model: J θ'' = −k_t y_det(θ) − τ_c sgn ω − B ω. RK4 at the loop period.
- Gauss-Newton fit with step halving (the base model and the perturbed models run together, no column buffers). Fit window: from sample 5 until the local speed is below 30 % of the start speed.
- J is fixed (4 parameters: angle, speed, τ_c, B). A fit with J free is a check.
- A result is used only if sd(τ_c) ≤ 20 % of τ_c and B > −2 sd(B). The parameters τ_c and B are the mean of the 2 direction means.

### 2.6 Step 2d: heating run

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
- Step 2d with `-s th_c=1 -s th_r=20` (τ = 20 s, α_ψ 0.0011 1/K): τ 22.4 s, R_th 21.8 K/W, C_th 1.03 J/K. ΔT_end 47.1 K, α_ψ 0.00099 1/K. R0 is 1.32 Ω, the sim winding is 1.28 Ω (the rest is in the bridge). This gives a part of the errors.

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
| 2a | θ0 | 238.97–239.19° el. | 3 |
| 2a | INL | 14.27–14.28 counts at −153°, 6.80–6.90 counts at −62° | 3 |
| 2a | Detent (h 4) | 27.9–28.1 mA (5.5 mN·m with k_t 0.195), sd over the electrical periods 2.6 mA | 3 |
| 2a | Harmonics 1 and 2 | 24–28 mA and 18–19 mA (sim: below 1 mA) | 3 |
| 2a | Friction at 0.2 rev/s | 63.6–64.9 mA (12.4 mN·m with k_t 0.195) | 3 |
| 2b | ψ_m | 3.902–3.916 mWb (k_t 0.195 N·m/A), rms 17–21 mV (sim 2.5–3.9 mV) | 4 |
| 2b | t_d, ε0 | 170.6–174.3 µs, 0.97–1.04° el. | 4 |
| 2b | τ_ci, B_i | 13.8–16.7 mN·m, 0.18–0.38 mN·m·s | 4 |
| 2c | J (ramps) | 19.5 ± 44 g·cm², sd of one ramp 278 g·cm²: not usable | 1 |
| 2c | Coast | 3.0–4.0 ms to 30 %, τ_c 4.5–55 mN·m, B negative: not usable | 6 |
| 2d | Run 1 (cold start) | R 1.254 → 1.303 Ω, ΔT_end 9.9 K, τ 44.8 s, R_th 6.49 K/W, C_th 6.89 J/K | 1 |
| 2d | Run 2 (warm start) | R 1.288 → 1.327 Ω, ΔT_end 6.7 K, τ 63.2 s, R_th 5.22 K/W, C_th 12.1 J/K | 1 |
| 2d | α_ψ | 0.00047 (one cold value), 0.00083 (segment pairs): not determined | 2 |

### 4.3 Findings

1. **The drag torque of the board motor is high.** τ_ci is 13.8–16.7 mN·m (sim 2.0). The coast deceleration (approx. 560 rev/s² from 2.4 rev/s) gives approx. 19 mN·m with J = 54 g·cm². Thus the drag is a real torque, not only a current sense error.
   - The shaft turns freely (no part touches). Thus the drag is probably not bearing friction, but the iron loss of the motor. The magnet flux in the stator teeth changes at 50 times the rotation frequency.
   - Hysteresis loss: approx. the same energy in each cycle, thus an approx. constant torque. In the model, it is a part of τ_c. This agrees with the friction of 12.4 mN·m at 0.2 rev/s (2a).
   - Eddy current loss: a torque proportional to the speed. In the model, it is a part of B.
   - The iron loss also acts with the bridge off. Thus the coast also has this drag.
   - This explanation is not confirmed by a measurement. The sim has no iron loss model.
2. **2c does not work with this drag.**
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
5. **2d: the temperature rise is small.** The copper power is approx. 2.1 W. R_th is approx. 5–6.5 K/W, thus the final rise is 11–13 K. α_ψ ≈ 0.001 1/K gives only 0.6–1 % change of ψ_m. The scatter of ψ_m between the segments is larger. A rise of approx. 50 K needs approx. 9 W (approx. 2.7 A rms). This is not tested. τ, R_th and C_th of the 2 runs are different: the motor has more than one time constant (winding to stator, stator to ambient), and 60 s shows only the first part.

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

- 2c on a motor with a high drag torque: a method with an excitation at a frequency (lock-in on a speed sine) can separate the inertial torque from the position-dependent drag. Not done.
- An iron loss model in the sim (a hysteresis torque and an eddy current torque from the magnet flux, also with the bridge off). Not done.
- The harmonics 1 and 2 per electrical period (board 18–28 mA) are not in the detent model. Possibly they are current sense errors (offset and gain mismatch), not torque.
- The cause of the baseline change (4.3, item 3) is not examined.
- The current sense error at speed (2.3) is not corrected.
- The results are not stored. `id_dyn` does not include 2d.

## 6. 3-phase mode (2026-11-24)

Stage 2 supports a 3-phase wye motor (42BLF01 on board 2). The frames are in the comment at the top of `smol_motor_dyn.c`.

### 6.1 Changes

- `dyn_set phases 3`: amplitude-invariant Clarke on the 3 terminal currents. The output is u_a, u_b, u_c from u_α, u_β, with a common voltage that centers max and min on cc 625. The |u| limit is 0.95 · (857 − 409) / 1250 · VBUS / √3 (3.94 V at 20 V).
- R, L and ψ_m are per-phase values. k_t = 1.5 np ψ_m. The heat test multiplies the power and the sum of i² by 1.5.
- `dyn_set det_h <h>`: the detent harmonics are h and 2h per electrical period. `dyn_set phases` sets the default: 4 (2-phase), 6 (3-phase, 12 slots, 8 poles).
- `dyn_set seq 1`: the reversed phase sequence (3-phase: B and C swapped, 2-phase: a and c swapped).
- Direction check in 2a: the encoder angle of the forward part at constant speed must be within 10 % of +turns · 16384 counts. If it is less than −50 %, the test changes `seq` and stops ("Do the test again"). If the rotor does not follow, the test stops.
- INL: a term h/turn with h a multiple of np has the frequency of an electrical harmonic. 2a cannot separate the two. 2a sets this term to 0 (42BLF01, np 4: the 4/turn term).
- Coast fit: a detent scale factor s_det is a free parameter (J fixed). The check fit has J free too (6 parameters).
- `id_rfix [s] [mA1] [mA2] [angle deg el.]`: the 2d square wave in a fixed frame at an angle from the rotor d axis (default 20 s, 50/100 mA, 90°: q axis). It prints the rotor motion and Δω_e/ΔI for the EMF correction. It sets no parameters. The heat window ring has 2 more values (the speed sums of the 2 levels).
- `dyn_set id_run_ma <mA>`: test setting, a constant i_d in the speed levels (2b). The results set no parameters.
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
| Coast, `id_coast 3` after 2a, true J | τ_c 1.011 mN·m, B 0.0243 mN·m·s, s_det 0.97–0.99 | 1.0, 0.02 |
| Coast in `id_dyn` (J 24.66 from the ramps) | τ_c 1.133 mN·m (forward 0.948, back 1.319), B 0.0161 mN·m·s | 1.0, 0.02 |

- Before the s_det change, the coast gave τ_c 0.45 mN·m and B 0.062 mN·m·s. Without cogging (`cog_nm 0`), it gave 1.000 and 0.0200. The cause is the 2a detent error of +2.5 %: at 0.05 rev/s, 2a gives 1.998 mN·m.
- A probable cause of the +2.5 %: the inertial torque of the rotor oscillation at the cogging frequency. A correction with the load angle ripple gave 1.987–1.994 mN·m on the 42BLF01. On the 17HS16, it gave 40.9 mA instead of 44.4 mA (without the correction: 44.2 mA). The load angle is the current angle, not the rotor angle. Thus the correction is not in the firmware.
- The coast of the 42BLF01 lasts approx. 19 ms (0.038 turns). The cogging torque is twice the friction. Thus a 3 % error of J gives τ_c errors of up to 30 % in one direction.
- Sense mode 1 (amplifier table): J 24.62 g·cm² (sd of one ramp 3.48), one coast rejected (sd of τ_c > 20 %).
- 2-phase regression (stepper_17hs16.cfg, `id_dyn`): ψ_m 4.5115 mWb, J 54.53 g·cm², coast τ_c 2.034–2.076 mN·m, B 0.0997–0.0998 mN·m·s, s_det 1.00–1.02. Before the change: 4.51, 54.5, 2.034, 0.0997.

### 6.3 Board 2 (42BLF01): see `board2-bringup.md`

- `id_sq` does not work with this motor: the light rotor moves with the square wave.
- 2b gives inconsistent values: R free gives R −0.06 Ω (2d: R0 1.108 Ω per phase). A constant i_d of ±0.8 A does not change this, and u_d / i_d is 1.24 Ω. At 0.5 rev/s, 1.5 u_q i_q is less than the copper loss. At standstill, `id_rfix` along q gives R 1.04 Ω and ψ_m 6.94 mWb (normal). Thus the error occurs only at constant rotation. The cause is not known.
- 2c: J and the coast are not usable. The friction (approx. 6.7 mN·m) and the detent term (approx. 10 mN·m at 1 A) are larger than J·α (7.5 mN·m at 500 rev/s²). The coast stops in approx. 5 ms.

### 6.4 2b: whole turns, measured i_q, friction from the energy, detent fit (2026-11-24)

On the 42BLF01, the detent (approx. 10 mN m) is large and J is small. The speed has a large ripple at the detent frequency (board 2: up to 150 % at 0.5 rev/s). The time mean of the detent feedforward is then not 0, and `iq_net` (i_q minus the feedforward) had a bias. The changes:

- The means use whole turns: from acc0 until the encoder turned `turns` turns (the window is 20 % longer than the nominal time). A warning shows a window with fewer turns.
- u_q, u_d fit: the time mean of the measured i_q (with the detent part), and the time means of w_e i_d and w_e i_q. The voltage equation is linear in time, so the ripple has no effect.
- Friction: k_t <w i_q> / <w> (energy over whole turns: the detent and the kinetic energy at the end are the values at the start). This needs an accurate filter speed: only for levels with a detent frequency of up to 75 Hz (DYN_DET_FMAX). Above, the time mean of i_q - feedforward (the speed ripple is small there).
- Detent: per level, a_h = 2 <c sin(h phi) w> / <w>, c = i_q - J dw/dt / k_t. The J term uses the integral of w^3 cos(h phi) (no dw/dt). Only levels with a detent frequency of up to 75 Hz. The result replaces the 2a detent if at least 2 levels and sd of the levels <= 10 % of the amplitude (not hot, no test i_d). Also a fit with J free (information only).
- New command `dyn_speed_dump` (trace of the levels, see board2-bringup.md).

Sim:

| Motor (sense mode) | Detent | Friction | psi_m |
|---|---|---|---|
| 42BLF01 (1), true 54.6 mA, tau_c 1.0 mN m | 55.0 mA (levels sd 1.0 mA), J free 2.8e-6 (true 2.4e-6). Second run: 54.5 mA | 31..35 mA, tau_ci 1.13 mN m | 6.09 mWb fixed R, 6.22 free (true 6.1) |
| 17HS16 (0), true 44 mA, tau_c 2.0 mN m, B 0.1 mN m s | detent frequency 100..500 Hz: 2a result stays (44.2 mA) | tau_ci 2.03 mN m, B_i 0.078 mN m s | 4.5045 mWb (true 4.5) |

- 17HS16 with all levels: phase -3..-45 deg and amplitude 49..78 mA (filter speed and current at 100..500 Hz). Thus the 75 Hz limit.
- 17HS16 in sense mode 1: i_q at speed has an error of approx. -10 mA at 1.5 rev/s with both friction methods (the known current sense error at speed, larger with the default R, L).

Board 2: see board2-bringup.md, "Step 2b with the detent fit and whole turns".

### 6.5 Test speeds scaled to the EMF, PD input current limit (2026-11-24)

A BLDC with few pole pairs needs a much higher mechanical speed than the stepper for the same EMF (42BLF01 at 2.5 rev/s: u_q 0.58 V of 3.9 V. 17HS16: 3.54 V). The tests now use the EMF speed w_top = 0.75 |u|limit / (2 pi np psi_m), at most 30 rev/s (_w_emf):

- 2b levels: 0.5, 1, 1.5, 2.5 rev/s up to 0.95 w_top, then 0.4, 0.6, 0.8, 1.0 w_top above 3 rev/s, else w_top. 17HS16: 0.5, 1, 1.5, w_top (approx. 2.4). 42BLF01: 8 levels up to approx. 16..19 rev/s. Ramps between levels: 5 rev/s^2, faster for a large step (approx. 1 s). The hot levels are the 3rd and the 2nd highest cold levels (the pairing tolerance for alpha_psi is now 5 % or 0.05 rev/s).
- 2c ramps: w_hi = 0.8 w_top, w_lo = w_hi / 4. Ramp 500 rev/s^2 x w_hi / 2 rev/s, the acceleration current at most 0.35 i_run with the J start value. 17HS16: 0.5 <-> 2.0 rev/s at approx. 490 rev/s^2 (as before).
- Coast: limit w_top. `id_coast` speed 0 (default) and `id_dyn`: w_top.
- Input current: smol_usb_pd_contract_ma() (new, the operating current of the Request, set at PS_RDY). The speed loop current limit i_run = min(i_max, 0.8 I_contract 0.85 VBUS / (kp |u|limit)). Spin: kp u_spin i_spin, heat: kp 1.3 (R + R_dt) i2^2 in 0.8 I_contract, else an error. Sim: parameter pd_i (A, default 3).

Sim (sense mode 0):

| Motor | Result | True |
|---|---|---|
| 42BLF01, id_dyn | levels up to 19.3 rev/s, psi_m 6.19 mWb (R fixed) / 6.17 (R free, R 1.04), J 24.28 g cm^2 (sd of one ramp 0.20), coast tau_c 1.011 mN m, B 0.0202 mN m s, detent 2b 55.1 mA, coast 53.7..60.5 mA | 6.1 mWb, 24 g cm^2, 1.0, 0.02, 54.6 mA |
| 17HS16, id_dyn | psi_m 4.509 mWb, J 54.69 g cm^2 (ramps 0.5 <-> 2.0), coast tau_c 1.91..2.12 mN m, B 0.093..0.112 mN m s | 4.5, 54, 2.0, 0.1 |
| 42BLF01, pd_i 0.25 A | i_run 0.577 A | - |

- 17HS16 with the default psi_m start value (3.5 mWb): w_top is 3.2 rev/s in 2b, and that level is at the voltage limit (not used). With the 2b psi_m, the ramps and the coasts use the correct w_top.

Board 2: J 42.4 g cm^2 from the ramps (see board2-bringup.md, "Speeds scaled to the EMF").

