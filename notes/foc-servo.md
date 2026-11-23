# FOC servo (loop state CONTROL), first version (2026-11-19)

Code: `firmware_rpico/src/smol_foc.c`, `smol_foc.h`, `smol_motor_param.h`. The servo runs in the loop state CONTROL (`smol_servo_loop.c`). Board: smol-servo-rp-nodrv with the TMC6200 board, 17HS16 stepper on 3 terminals (shared terminal B), 20 V.

## 1. Commands

| Command | Function |
|---|---|
| `foc_start` | Copies the parameters from the stage 2 tests, settle and current baseline, then position hold at the start position |
| `foc_iq <mA>` | Torque mode. The servo adds the feedforward of the detent and of the ripple. |
| `foc_speed <rev/s>` | Speed mode (ramp with `a_max`) |
| `foc_pos <rev>` | Position mode, target from the start position |
| `foc_move <rev>` | Position mode, target from the last target (from the current position after the torque or speed mode) |
| `stop` | Loop state OFF (the servo stops) |
| `foc_status` | The last status window |
| `foc_log [ms]` | Prints each status window (0: off) |
| `foc_trace [loops] [now]` | Records 2048 samples (x_ref, x, w, i_q ref, i_q) from the next setpoint, or at once |
| `foc_dump [step]` | Prints the trace |
| `foc_param`, `foc_set <name> <value>` | Configuration (only while the servo does not run) |

Sequence after a reset: `drv_en`, `id_spin`, `id_speed`, `foc_start`. The parameters are in RAM only. `foc_start` needs θ0 from `id_spin` (or `dyn_set theta0_deg`). Without `id_speed`, ψ_m has the default value (a warning).

## 2. Structure

**Note (2026-11-20):** the LQG controller (section 6) replaces the PI loops and the angle tracking filter of this section. The modes, the trajectory, the feedforward, the start and the faults stay the same.

- **Current loop:** dq PI on the encoder angle, with decoupling and the EMF as feedforward. This is the same as in the stage 2 tests (`smol_motor_dyn.c`). kp = L·ω_c, ki = R·ω_c. The output limit is |u| ≤ 0.23·VBUS (all terminals in cc 409..857, where both current samples are valid), thus approx. 4.6 V at 20 V. The integrators stop at the limit.
- **Angle and speed:** the same angle tracking filter as the stage 2 tests (400 Hz, damping 0.7), with the INL correction. The frame angle has the advance t_adv (from step 2b).
- **Position mode:** a trajectory generator on core 1 with a speed limit and an acceleration limit. The trajectory speed is the largest speed that can stop at the target (discrete form). The controller has P on the position error (f_x) and PI on the speed (f_w, zero at f_wz). The feedforward has the acceleration (J), the friction and the detent.
- **Speed mode:** a ramp to the speed setpoint with a_max, PI on the speed, the same feedforward.
- **Torque mode:** i_q = setpoint plus the detent feedforward.
- **Feedforward of the friction:** (τ_ci·sat(ω_ref / 0.05 rev/s) + B_i·ω_ref) / k_t, on the reference speed. At standstill it is zero.
- **Feedforward of the torque ripple:** harmonics 4 and 8 (detent) and 1 and 2 per electrical period, from step 2a. `det_ff` and `rip_ff` switch the parts on or off.
- **Mode changes:** the reference starts at the current position and speed. From the torque mode, the speed integrator starts at the last i_q.
- **Start:** zero winding voltage (all terminals at 50 % duty) until the filtered encoder angle is still, then the current baseline, then position hold. This is the same as the stage 2 tests (110 ms).
- **Faults:** the bridge goes off, core 0 prints the cause and requests OFF:
  - the current of a terminal is above 3 A (after the baseline),
  - more than 20 encoder readings in sequence are not valid,
  - the following error is above `follow` (position mode),
  - the speed is above `w_trip`,
  - the rotor does not stop in 2 s at the start.
- **Setpoints from core 0:** sequence lock (an odd sequence number means that core 0 writes). The parameters change only while the state is not CONTROL.
- **Status windows:** core 1 adds the sums of each window (default 100 ms) into a ring of 8 windows. Core 0 prints them with `foc_log`.

Default gains: f_i 1000 Hz, f_w 150 Hz, f_wz 30 Hz, f_x 30 Hz. Default limits: i_max 1 A, v_max 2.5 rev/s, a_max 50 rev/s², follow 0.25 rev, w_trip 8 rev/s.

## 3. Sim results (17HS16 model, encoder noise 1.5 counts)

Test: move 0.1 rev (trajectory approx. 89 ms), then a load step of 20 mN·m at hold. The trace has 0.1 ms per sample.

| f_i Hz | f_w / f_wz / f_x Hz | Max error in the move, counts | Settle (from the move start), ms | Max deviation at the load step, counts | i_q sd at hold, mA |
|---|---|---|---|---|---|
| 400 | 40 / 8 / 8 | 17.7 | 205 (not settled) | 288 | – |
| 400 | 80 / 15 / 15 | 12.0 | 151 | 93 | – |
| 1000 | 150 / 30 / 30 | 4.1 | 97 | 23 | 6.2 |
| 1000 | 200 / 40 / 40 | 4.1 | 88 | 13 | 8.4 |
| 1500 | 250 / 50 / 50 | 3.7 | 87 | 9 | 18.7 |
| 2000 | 300 / 60 / 60 | 7.0 | 86 | 8 | 101 (near the stability limit) |

Other sim tests:
- 3 rev/s at 20 V is at the voltage limit (ψ_m 4.5 mWb: EMF 4.24 V). The current loop is in saturation for approx. 20 % of the loops. Thus the default v_max is 2.5 rev/s.
- The mode changes, the speed reversal, the speed fault (`w_trip 1.5`), the start without θ0 (error), and the stop on `drv_dis` are correct.

## 4. Board results (20 V)

Parameters from `id_spin` and `id_speed`: ψ_m 3.91–3.92 mWb, t_adv 170–171 µs, τ_ci 13.7–14.7 mN·m, B_i 0.33–0.40 mN·m·s. J has the default value of 54 g·cm² (stage 2 did not determine J on the board).

**Gain sweep** (move 0.1 rev, the hold trace without a move):

| f_i Hz | f_w / f_wz / f_x Hz | Max error in the move, counts | Settle (within 5 counts), ms | Position error sd at hold, counts |
|---|---|---|---|---|
| 400 | 40 / 8 / 8 | 119 | 205 (not settled) | 2.5 |
| 400 | 80 / 15 / 15 | 27–51 | 203–205 (not settled) | 1.8–2.2 |
| 400 | 150 / 30 / 30 | 35 | 118 | 1.5 |
| 1000 | 150 / 30 / 30 | 18–19 | 114–115 | 1.2–1.8 |
| 1000 | 200 / 40 / 40 | 11 | 100 | 1.6 |
| 1000 | 250 / 50 / 50 | oscillates (i_q ref sd 690 mA) | – | 29 |
| 1500 | 300 / 60 / 60 | oscillates (i_q ref sd 780 mA) | – | 28 |

- The board limit of f_w is between 200 and 250 Hz (sim: approx. 300 Hz). The default 150 Hz has a margin.
- **Current sense noise:** the measured i_q has a sd of 44–67 mA at hold (sim 6 mA). The i_q reference has a sd of only 9–29 mA. With f_i 1000 Hz, |u| at hold is approx. 1.0 V (f_i 400 Hz: 0.3 V). This is the sense noise times kp. The noise is mostly in the measurement: a voltage noise of 1 V at approx. 5 kHz gives approx. 12 mA in 2.7 mH.
- **Moves of 3 rev at 3 rev/s:** the position error is 4.6–6.3 counts rms, max 17 counts (0.37°). At 3 rev/s the voltage is at the limit in approx. 25 % of the loops. After the move, the error is 1.4–1.7 counts rms.
- **Speed mode ±1, ±2, ±3 rev/s:** stable. i_q is 83–100 mA (the drag torque).
- **`v_max 4`:** the voltage limit stops the acceleration at approx. 3.3 rev/s. The following error then increases, and the servo stops with the fault "following error above the limit" (4096 counts). This test shows that the fault works.
- **Loop time in CONTROL:** the loop ends 27.2 µs (mean) and 28.8 µs (max) after the PWM wrap. Without a controller, the loop ends at approx. 13.5 µs (`motor-id-square-wave.md`). Thus the servo takes approx. 14 µs of the 50 µs.

**Torque ripple at a low speed.** Speed mode, position residual against a straight line, harmonics per electrical period (counts):

| Speed | rip_ff | h1 | h2 | h4 | Residual rms, counts |
|---|---|---|---|---|---|
| +0.2 rev/s | 0 | 13.0 | 2.6 | 1.4 | 10.1 |
| +0.2 rev/s | 1 | 4.4–5.0 | 2.8–3.1 | 2.1–2.7 | 5.9–6.4 |
| −0.2 rev/s | 0 | 9.8 | 5.8 | 1.5 | 10.1 |
| −0.2 rev/s | 1 | 8.9 | 0.4 | 2.3 | 8.8 |
| +1 rev/s | 0 | 11.1 | 0.9 | 0.6 | 8.8 |
| +1 rev/s | 1 | 2.7 | 3.8 | 0.6 | 5.7 |

- The largest ripple is at harmonic 1 per electrical period. Step 2a measures h1 and h2 (16–19 mA and 16 mA). The feedforward of h1 and h2 decreases h1 by a factor of 2.6–4 in the forward direction. In the back direction, h1 decreases only by 10 %. Thus a part of h1 depends on the direction. The cause is not known.
- The detent feedforward (h4, h8) decreases h4 from 3.6 to 1.3 counts (first test, without rip_ff). The detent is not the largest ripple on this motor.
- **The cause of h1 is not known.** Possible cause 1: a current sense offset that depends on the duty. The table has errors of 10–37 mA, and the baseline drifts by 50–70 mA in the table header. Possible cause 2: a real torque ripple. A test of the fixed-frame means cannot separate them: with a constant i_q reference, the measured fixed-frame means are zero for any offset. The measured means (3–28 mA at constant speeds) show only that the speed loop compensates an h1 torque ripple. For the torque, the feedforward is the same for both causes. The status window prints the means (`i1`, `i2`).
- The speed estimate has a sd of approx. 0.1 rev/s at all speeds (encoder noise and the 400 Hz filter). Thus the speed sd is not a good measure of the ripple. The position residual is better.

## 5. Not done, open points

- **Parameter storage:** after a reset, `id_spin` and `id_speed` (approx. 36 s) are necessary. Storage of the parameter set (`servo-motor-model.md` 9.3) is the next step for normal use.
- **J on the board** is the default value. The torque sine in the torque mode (`motor-id-dynamic.md`) can measure it. The speed loop gain contains J, thus an error of J changes the bandwidth.
- **Voltage limit:** the limit cc 409..857 (both current samples valid) gives |u| ≤ 0.23·VBUS. At 20 V this limits the speed to approx. 3.3 rev/s. A higher speed needs a current sample method for larger duties, a higher VBUS, or field weakening (i_d < 0).
- **Shared code:** the encoder, filter, sin table and current loop are copies of the code in `smol_motor_dyn.c`. One shared core 1 module is better. A change of `smol_motor_dyn.c` needs a new regression run of the stage 2 tests.
- **Direction-dependent h1 ripple:** not explained. A table of the needed i_q against the electrical angle can replace the h1/h2 values from step 2a. The FOC speed mode can measure this table for each direction.
- **Current sense noise:** 44–67 mA sd in i_q (sim 6 mA). This noise limits f_i and f_w. The channels A0 and A1 have the largest noise in the table (sd approx. 80–160 mA, the other channels 30–36 mA).
- **Supervision of stage 3** (ρ_R, checks, `servo-motor-model.md` 8): not started.
- **Setpoint input** (step/direction, a bus): not started. The setpoints come only from the console now.

## 6. LQG controller (2026-11-20)

**Note (2026-11-20, later):** section 8 replaces the 5-state q-axis filter of 6.1 and 6.2. All estimates are now in the loop on core 1. The LQR, the decoupling, v_e and the parameters of 6.3 stay.

Code: `smol_foc.c` (`_design()` on core 0, `_kf_update()`, `_kf_predict()` and the LQR in `smol_foc_step()` on core 1), `smol_lqg.c` (matrix tools). One LQG controls the currents and the motion. There are no PI loops and no angle PLL.

### 6.1 Model

- **Decoupling and EMF (feedforward):** u_d = v_d − ω_e·L·î_q, u_q = v_q + ω_e·(L·î_d + ψ_m), with the estimated currents and speed. The model for v is then linear: L·di/dt = v − R·i.
- **q axis and mechanics,** Kalman state [i_q, θ, ω, i_l, v_e]:
  - L·di/dt = v + v_e − R·i, J·dω/dt = k_t·(i_q − i_known − i_l).
  - i_known: the detent, ripple and friction feedforward (A).
  - i_l: the unknown load as a current (random walk). It gives the integral action.
  - v_e: the voltage error (random walk): dead time, R error, EMF error. See 6.4.
  - Inputs: the decoupled voltage v_q of the last loop (one loop output delay), and i_known.
  - Measurements: i_q, and the encoder angle θ − t_enc·ω. t_enc = t_adv − 1.5 loops is the encoder delay part of t_adv.
- **d axis,** Kalman state [i_d, v_ed], measurement i_d.
- **Discrete model:** zero-order hold at 20 kHz (matrix exponential). Process noise Q_d = Q_c·T + (A·Q_c + Q_c·Aᵀ)·T²/2.
- **Output angle:** the posterior angle plus 1.5 loops (the voltage acts in the next loop). The Park transform of the measured currents uses the a priori angle.

### 6.2 Gains

- Core 0 calculates the gains at `foc_start` in double. The Riccati equations use the structure-preserving doubling algorithm (SDA): 10–15 doubling steps. The C result agrees with scipy.
- The steady-state Kalman gain comes from the dual Riccati equation (filter form x⁺ = x⁻ + K·(y − H·x⁻)).
- **LQR (Bryson weights),** q axis on z = [i − i_ref, p − p_ref, θ − θ_ref, ω − ω_ref]. p is the voltage of the last loop, p_ref = R·i_ref. The law has this form:
  - i_dem = i_ref − (f_θ·e_θ + f_ω·e_ω) / g, with the limit ±i_max.
  - v_q = g·i_dem − f_i·î_q − f_p·(p_q + v̂_e) − v̂_e, with g = f_i + R·(1 + f_p). This is the LQR law on the effective voltage p + v_e.
  - i_ref = J·a_ref / k_t + i_known + î_l.
- The d axis and the torque mode use an LQR on the current only (z = [i, p]).
- The voltage limit: the servo keeps the applied (limited) voltage without the decoupling as p for the next loop. Thus the filter sees the real voltage, and there is no windup.
- The work matrices are static. The core 0 stack (4 KB) is too small for them (the first version had a stack overflow at `foc_start`).

### 6.3 Parameters (`foc_set`)

| Name | Default | Function |
|---|---|---|
| `lqr_i` | 0.5 A | LQR: allowed current error |
| `lqr_x` | 30 counts | LQR: allowed position error |
| `lqr_w` | 5 rev/s | LQR: allowed speed error |
| `lqr_u` | 0.5 V | LQR: allowed voltage |
| `kf_v` | 0.5 V | Kalman: voltage process noise (sd per loop) |
| `kf_t` | 1 A | Kalman: torque process noise as a current (sd per loop) |
| `kf_l` | 5 A/√s | Kalman: load random walk |
| `kf_e` | 0.1 V/√s | Kalman: voltage error random walk (time constant approx. 6 ms) |
| `kf_i` | 0.05 A | Kalman: current measurement noise (sd) |
| `kf_x` | 3 counts | Kalman: encoder noise (sd) |

- **Robustness (Python model, closed-loop eigenvalues of plant, delay, filter and LQR):** stable for a true J of 0.6 to 1.7 times the model J, and an encoder delay of 1 to 3 loops. A small true J (below the model J) is the critical case: with kf_t 0.05 A, the filter was unstable at approx. 500 Hz. A larger kf_t makes the filter depend less on J, but gives more speed noise.
- **kf_x 3 counts:** the board encoder noise is approx. 3 counts sd. With kf_x 1, the speed estimate had a sd of 2.3 rad/s, and the i_q reference had a sd of 107–119 mA (mostly above 1 kHz).

### 6.4 Hold offset and the voltage error state

- **Problem (first version, without an extra state):** at hold, the mean position error was 1.6–6.6 counts and did not go to zero. The load estimate wandered from −41 to +39 mA.
- **Cause:** a model error of the current gives a constant current innovation. Through the cross terms of K, it gives a constant offset between θ̂ and the encoder angle. The Python model of the loop: a sense offset of 30 mA gives a position offset of 3.6 counts. An R error of 20 % with a load of 60 mA gives 1.4 counts. A load alone gives no offset.
- **Fix 1 (replaced):** a current sense bias state b (y_i = i + b). The hold offset went to −0.6…+0.7 counts. But on the board, during a move, i_dem (≈ î_q) was approx. 40 % above the measured current (−131 mA against −95 mA). The cause: b also took the voltage errors (dead time, R error, EMF), and these are not a sense offset. Thus î_q was not the torque current, and the J estimate with î_q gave 165–300 g·cm² (section 7).
- **Fix 2 (now):** a voltage error state v_e (and v_ed) on the voltage input. The control law compensates v̂_e (6.2).
  - Python model: the position offset is zero for a sense offset, an R error with a load, and a voltage error. î_q is equal to the true current for an R error and a voltage error. A sense offset goes into î_q, and i_l then compensates it at hold.
  - Stable for J 0.6–1.7 times and an encoder delay of 1–3 loops.
  - Board: at hold, the 200 ms status windows have a mean e_x of −0.29…+0.27 counts at 4 positions. v̂_e is −0.08…+0.06 V.
  - At speed, a fixed-frame sense offset turns with the electrical angle. It then acts as a torque ripple at harmonic 1 per electrical period (see 4, the h1 ripple).

### 6.5 Sim results (17HS16 model, encoder noise 1.5 counts)

Test: move 0.1 rev, then a load step of 20 mN·m at hold (`tune.py` as in section 3).

| Controller | Max error in the move, counts | Overshoot, counts | Max deviation at the load step, counts | i_q sd at hold, mA | Position sd at hold, counts |
|---|---|---|---|---|---|
| PI (f_i 1000, f_w 150 Hz) | 4.1 | – | 23 | 6.2 | – |
| LQG, kf_x 1, lqr_u 1 | 6.5 | 5.1 | 9.4 | 8.1 | 1.5 |
| LQG, defaults | 5.5 | 3.5 | 10.6 | 8.3 | 1.1 |

- The modes, the 3 rev move at 2.5 rev/s, J of the model ×2 and ×0.5, and the speed fault (`w_trip 1.5`) are correct.

### 6.6 Board results (20 V, J default 54 g·cm²)

**Hold (trace 2048 loops, 1 loop per sample):**

| Settings | Mean e_x, counts | e_x sd, counts | i_q ref sd, mA | ω̂ sd, rad/s |
|---|---|---|---|---|
| kf_x 1, lqr_u 1 (first defaults) | – | 2.2 | 119 | 2.3 |
| kf_x 3, lqr_u 0.5, no bias (`kf_b 0.0001`) | 2.30 | 1.79 | 62 | 1.55 |
| kf_b 0.05 (bias state, fix 1) | −0.30, −0.26 | 1.90, 1.74 | 66, 62 | 1.64, 1.56 |
| Defaults (kf_e 0.1, fix 2) | 0.53, −0.40 | 1.39, 1.37 | 65, 61 | 1.14, 1.08 |

**Status windows (200 ms) at hold, after the moves:** with the bias state (fix 1), the mean e_x is −0.6…+0.7 counts and the rms is 1.5–1.8 counts. With v_e (fix 2), the mean e_x is −0.29…+0.27 counts and the rms is 1.2–1.5 counts. Without an extra state: 1.6–6.6 counts. |u| at hold is 0.05–0.07 V.

**Moves:** max error 18 counts (0.1 rev) and 30 counts (0.25 rev). The first defaults gave 17 counts for 0.1 rev.

**Loop time in CONTROL:** the loop ends 29.7 µs (mean) and 31.1 µs (max) after the PWM wrap. The PI version: 27.2 µs and 28.8 µs.

### 6.7 Open points

- **Move error on the board:** 18 counts for 0.1 rev (sim 5.5). The J estimate (section 7) gives approx. 55 g·cm², near the default value. Thus J is not the cause. A new board tune is the next step.
- **Sense offset at speed:** v_e does not correct a fixed-frame sense offset at speed (6.4). A fixed-frame offset state (i1, i2) can correct it at all speeds.
- **R in the model:** 1.55 Ω (fixed). Step 2b with R free gives 1.10 Ω. v_e removes the position offset from an R error, but the current loop gain depends on R.

## 7. J estimate at run time (2026-11-20)

**Note (2026-11-20, later):** section 8 replaces the core 0 regression and the gain swap of this section. The window sums, the B-spline weights and the measured current of 7.1 and 7.2 stay, in a Kalman filter on core 1. The results of 7.2 and 7.3 are for the old version.

Code: `smol_foc.c` (`_jw_add()` on core 1, `_je_window()` and `_je_run()` on core 0). The servo estimates J during all moves in the position and speed modes. At hold, core 0 calculates new LQG gains when J changes. The load is the Kalman state i_l (section 6). The J estimate also gives a load for each direction.

### 7.1 Method

- **Not a Kalman state:** a J state needs an EKF with a covariance update in each loop. The loop already uses 31 µs of the 50 µs. Thus the estimator is separate.
- **Windows:** core 1 adds sums over windows of 200 loops (h = 10 ms): the posterior angle, (measured i_q − i_known)·uᵏ, the reference acceleration·uᵏ (k = 0, 1, 2, u = (j + 0.5)/200 in the window), and the reference speed. There is a ring of 16 windows. A window in the torque mode, or with an encoder reading that is not valid, is not used.
- **Equation for 3 windows k−1, k, k+1:**
  - D = X(k+1) − 2·X(k) + X(k−1), with X the window mean angle (rad). D = ∫ B(s)·α(s) ds. B is h times the quadratic B-spline over the 3 windows (∫B = h²). The weights of the windows k−1, k, k+1 are u²/2, (1 + 2u − 2u²)/2 and (1 − u)²/2.
  - J·D = k_t·Q − c·h², with Q = ∫ B·(i_q − i_known) ds and c the load torque.
  - This is exact for any motion. Thus no phase of the move must be selected.
- **Instrumental variables:** the noise of the encoder is in D. The instrument is Z = ∫ B·a_ref ds (the reference acceleration has no sensor noise). Regressors [D, h²₊, h²₋], instruments [Z, h²₊, h²₋]. h²₊ and h²₋ separate the load by the direction of the reference speed (the Coulomb friction). A small ridge on the loads: with moves in one direction only, the other load is zero.
- **Forgetting factor** 0.995 per used window (memory approx. 200 windows, approx. 20 moves). Only windows with |Z| > 0.2·a_max·h² are used.
- **Valid** after 40 used windows (approx. 4 moves of 0.25 rev) and an information sum Z² > 4·(a_max·h²)², if the estimate is in 0.25…4 times the start J.
- **New gains** (`j_adapt 1`, the default): if the estimate changes by more than 15 %, at most each 0.5 s, and only at hold (position mode, the trajectory at the target). The J for the gains is limited to 0.5…2 times the start J: the LQG is stable for a true J of 0.6…1.7 times the model J. Core 0 writes the gains into the set that core 1 does not use, then changes the set index. Core 1 reads the index once per loop.
- `foc_status` prints the estimate. The status windows of `foc_log` print the last estimate. Each gain change prints a line.

### 7.2 The current for the estimate

| Current in Q | Sim, plant 54 g·cm² | Board, fixed gains | Board, gain changes |
|---|---|---|---|
| î_q − i_known (with the bias state b) | 65.7–67.4 | 165–300 (offline, with i_dem ≈ î_q) | 157–201 |
| î_q − i_known (with v_e) | 54.4–56.5 | 72.9 (a_max 50), 59.0–59.8 (a_max 200) | wanders 18…68…31 |
| measured i_q (no i_known) | – | 69.5–74.5 (a_max 50), 63.6–63.8 (a_max 200) | – |
| **measured i_q − i_known (now)** | 53.1–53.5 | **52.0–59.2 (a_max 50, 100, 200, drag_ff 0 and 1)** | 50.8–53.9 from the start J 30 and 90 |

- With the bias state, b took the voltage errors. Thus î_q was approx. 30 % (sim) and 40 % (board) above the true current in a move (6.4).
- With v_e, î_q still depends a little on the model J: the angle innovation corrects î_q through K. When the gains changed, the estimate wandered. The measured current does not depend on the model.
- With the measured current minus i_known, the estimate does not depend on a_max and on the friction feedforward. The datasheet J of the 17HS16 is 54 g·cm². The earlier values of approx. 73 g·cm² (stage 2 ramps, and the variants without i_known) changed with a_max. A part of the position-dependent torque is probably in those values.

### 7.3 Board results (20 V)

- **Moves between the same 2 positions give a wrong J.** With moves ±0.25 rev between the same positions, the estimate was 0.4–29 g·cm². The acceleration of the + move and the deceleration of the − move are at the same positions, and both have Z > 0. Thus a position-dependent torque (ripple, detent, sense offset) does not average out. With moves to new positions (16 × +0.25 rev, then 16 × −0.25 rev), the estimate is 52–59 g·cm². This is the reason for the limit 0.5…2 times the start J on the gains.
- **From a wrong start J** (`dyn_set j_gcm2`, 16 × +0.25 rev, 16 × −0.25 rev):

| Start J, g·cm² | Estimate after 32 moves, g·cm² | Gain changes | Move 0.25 rev: max error before / after, counts | rms before / after, counts |
|---|---|---|---|---|
| 30 | 53.9 | 8 | 23.8 / 17.0 | 7.1 / 5.2 |
| 90 | 50.8 | 2 (the first to 45, the limit 0.5×) | 14.2 / 14.9 | 4.4 / 4.6 |

- A larger model J gives more aggressive gains. Thus the move error is not a good measure of J (sim: J 48…80 g·cm² gives 7.1…5.7 counts).
- The J torque is small against the friction: at 50 rev/s², J·a ≈ 1.7 mN·m. The friction is approx. 16 mN·m. A larger acceleration gives more signal.

### 7.4 Sim results

- Plant J 54 g·cm². From the model J 108 and 27 g·cm²: 53.1–53.5 g·cm² after the first gain change (moves to new positions).
- The regression (modes, 3 rev move, J ×2 and ×0.5, speed fault) is correct. Move 0.1 rev: max error 5.7 counts, load step deviation 10.5 counts.

### 7.5 Open points

- **Position-dependent torque:** regressors for harmonic 1 per electrical period (sin and cos of the electrical angle) can remove the sense offset and the h1 ripple from the estimate. Then moves between the same positions can also give a correct J.
- **Storage:** the estimate is lost at `stop`. The next `foc_start` uses the J of the motor parameters again.
- **Torque mode:** no estimate (no reference acceleration).

## 8. All estimates in the loop (2026-11-20)

> **Replaced by section 9.** The J filter with the B-spline windows (8.1, 8.5) is removed. J is now the state δ of the mechanical filter. The results in 8.3 and 8.4 are for the old version.

Code: `smol_foc.c` (`_kf_update()`, `_kf_predict()`, `_jw_add()`, `_jk_window()` on core 1). All estimates are in the 20 kHz loop on core 1. Core 0 calculates only the constant values at `foc_start` (current filter gain, LQR gains at the start J, noise values). There is no gain swap.

### 8.1 Structure

- **Current filters (q and d axis),** state [i, v_e], measurement i. The same steady-state gain for both axes (the model does not depend on J).
- **Mechanical Kalman filter,** state [θ, ω, i_l], measurement θ − t_enc·ω:
  - dω/dt = (k_t/J₀)·ρ·(ī_q − i_known − i_l), with ρ = J₀/J from the J filter. ī_q is the mean of the current filter estimates at the start and at the end of the loop.
  - The covariance P (3 × 3) is calculated in each loop: P = F·P·Fᵀ + Q, then one scalar update. Thus the gains follow ρ.
- **J filter (Kalman),** state [J/J₀, c₊, c₋], one update per 10 ms window:
  - The window sums and the B-spline weights are the same as in 7.1: a_m = (X(k+1) − 2·X(k) + X(k−1))/h², q_m = ∫B·(measured i_q − i_known)/h².
  - Measurement: q_m = (J₀/k_t)·a_m·(J/J₀) + c₊ (or c₋, by the direction of the reference speed). c± is the mean load in the moves (A).
  - The filter uses a group of 3 windows only if the reference acceleration (same B weight) is above 0.2·a_max.
  - Random walks: J/J₀ 0.02/√s, c± 0.01 A/√s. Measurement noise 3 mA. Start: J/J₀ = 1 (sd 0.3), c± = 0 (sd 50 mA). Limits of J/J₀: 0.25…4.
- **LQR:** designed at J₀. The motion part (the feedforward J·a_ref/k_t and the feedback on e_θ and e_ω) is multiplied by J/J₀. This keeps the closed-loop motion of the J₀ design for each J.

### 8.2 Why J is not a state of the 20 kHz filter

I tried J as a 4th state of the mechanical filter (EKF, state [θ, ω, i_l, ρ]). The estimate had a bias:

| Case | Start J 54, true J 54: result, g·cm² |
|---|---|
| Sim, encoder noise 1.5 counts | 114–129 |
| Sim, no encoder noise | 58.6–60.6 |
| Python, ideal linear plant, the same controller | 108 |
| Python, ideal plant, no encoder noise | 55.6 |
| Python, ideal plant, ρ only on the current (load not times ρ), kf_t 1 | 53.7. From 108: 79 after 12 s (sd 15, slow) |
| Same, kf_t 0.1 (more J information) | 33.6 (bias in the other direction) |

- The bias comes from the feedback on the encoder noise. The sign and the size change with the noise values (kf_t, kf_x, kf_l). This is the known bias of an EKF that estimates states and a parameter together in a closed loop (Ljung, 1979). A gate (ρ update only in the acceleration, Schmidt consider state at other times) did not remove it.
- A load state that changes as fast as the acceleration profile (kf_l 5 A/√s, bandwidth approx. 450 Hz) looks the same as a J error. Thus the fast filter gets almost no J information. The J filter uses the mean loads c± of the moves, which change slowly.
- The J filter uses the low frequencies only (30 ms B-spline). At these frequencies, the closed-loop noise is small against the acceleration signal.

### 8.3 Sim results (17HS16 model, plant J 54 g·cm², encoder noise 1.5 counts)

| Start J, g·cm² | After 46 windows | After 69 windows |
|---|---|---|
| 108 | 54.9 (sd 4.9) | 54.4 (sd 4.1) |
| 54 | 53.1 (sd 4.7) | 53.1 (sd 3.9) |
| 27 | 45.9 (sd 4.2) | 47.9 (sd 3.6) |

- The regression (modes, 3 rev move, J ×2 and ×0.5, speed fault) is correct. Hold e_x rms 0.91–0.96 counts.
- Move 0.1 rev: max error 5.71 counts (old 5.72), load step deviation 11.6 counts (old 10.5), hold sd 1.06 counts.
- With kf_t 0.3: move 5.15 counts, settle 89 ms (201 ms with kf_t 1), load step 7.9 counts, hold sd 0.85 counts. Not the default yet: the delay robustness of 6.3 was checked with kf_t 1.

### 8.4 Board results (20 V)

Moves to new positions (0.1, −1, 0.37, 0.81, −0.53, 0.29, −0.77, 0.61, 1.3, −0.42, −0.66, 0.18 rev), `foc_status` after 4, 8 and 12 moves:

| Start J, g·cm² (`dyn_set j_gcm2`) | After 4 moves | After 8 moves | After 12 moves |
|---|---|---|---|
| 30 | 59.7 (sd 3.8) | 63.4 (sd 2.8) | 55.9 (sd 2.3) |
| 54 (default) | 54.6 (sd 4.1) | 60.9 (sd 3.0) | 61.7 (sd 2.4) |
| 90 | 72.2 (sd 4.2) | 71.0 (sd 3.1) | 63.5 (sd 2.6) |

- The old regression with fixed gains gave 52–59 g·cm² (7.2).
- The spread of the results between the start values (approx. ±4 g·cm²) is larger than the sd. Thus the measurement noise j_r 3 mA is probably too small for the board. The true J of the board is not known.
- c± are −22…+11 mA.
- Hold (status windows after the moves): e_x mean −0.13…+0.22 counts, rms 1.39–1.54 counts.
- **Loop time in CONTROL:** the loop ends 31.06 µs (mean) and 38.6 µs (max) after the PWM wrap. With `j_adapt 0`: 31.06 µs and 33.2 µs. Thus the J filter update adds approx. 5.4 µs in one loop of 200. The 5-state version: 29.7 µs and 31.1 µs.

### 8.5 Parameters (`foc_set`, new)

| Name | Default | Function |
|---|---|---|
| `kf_j` | 0.02 /√s | J filter: random walk of J/J₀ |
| `j_sd` | 0.3 | J filter: sd of J/J₀ at the start |
| `kf_c` | 0.01 A/√s | J filter: random walk of the move loads c± |
| `j_r` | 3 mA | J filter: noise of the window mean current |
| `j_adapt` | 1 | 0: no J filter (J stays J₀) |

`foc_status` prints the J filter state: J, sd, used windows, c₊ and c₋. The status windows print the mean J.

### 8.6 Open points

- **j_r on the board:** a larger value (approx. 5 mA) can give an sd that agrees with the spread.
- **kf_t:** with the J filter, a smaller kf_t (0.3) is better in the sim. Check the delay robustness and the board first.
- **Moves between the same positions:** the position-dependent torque problem of 7.3 is the same. The limits 0.25…4 stay.
- **The J filter update** in one loop: if the loop time becomes a problem, divide it over 2 or 3 loops.

## 9. J as a state of the mechanical filter (2026-11-20)

Code: `smol_foc.c` (`_kf_update()`, `_kf_predict()` on core 1, `_design()` on core 0). This version replaces the J filter of section 8. There are no B-spline windows and no window filter. The J variance comes from the covariance of the mechanical filter.

### 9.1 Model

- State [θ, ω, i_l, δ], with δ = J/J₀ − 1. Measurement θ − t_enc·ω (one scalar update in each loop).
- The filter uses the estimate Ĵ = J₀·(1 + δ̂) in the model: dω/dt = (k_t/Ĵ)·(ī_q − i_known − i_l).
- The J error acts as the torque −(J − Ĵ)·α. The filter uses the reference acceleration a_ref for α, because a_ref has no sensor noise:
  - ∂(dω/dt)/∂i_l = −(k_t/J₀)·ρ, with ρ = 1/(1 + δ̂).
  - ∂(dω/dt)/∂δ = −a_ref·ρ.
  - The θ row uses T/2 times these values.
- Section 8.2 shows the bias of the EKF form, which uses (ī_q − î_l) in the J sensitivity. The a_ref form has no product with a noisy estimate. Thus the feedback on the encoder noise does not give a bias.
- The covariance P (4 × 4, 10 values) is calculated in each loop: P = F·P·Fᵀ + Q, then the scalar update. The torque noise in Q is multiplied by ρ².
- **J variance:** the J information comes from the encoder innovations. Their variance is S = H·P·Hᵀ + r_x, with H = [1, −t_enc, 0, 0]. The filter calculates S from the model noise values. Thus no measurement noise value must be guessed (j_r of section 8 is removed).
- δ: random walk kf_j. Limits −0.75…3. P₃₃ has the limit j_sd². At the limit, the filter scales row 3 and column 3 of P (D·P·D) to keep P positive definite.
- The LQR is the same as in 8.1: designed at J₀, and the motion part is multiplied by 1 + δ̂.

### 9.2 Noise values kf_t and kf_l

The J information depends on the torque noise kf_t and the load random walk kf_l. A fast load state can follow a J error. With the old values (kf_t 1 A, kf_l 5 A/√s), a J error of 100 % is the same as a load of only 8.7 mA. Thus the filter got no J information (sd stayed at approx. J₀).

Sim (`tune.py`: move 0.1 rev, then a load step):

| kf_t, A | kf_l, A/√s | Move max error, counts | Load step deviation, counts | Load recovery, ms | Hold sd, counts |
|---|---|---|---|---|---|
| 1 | 5 | 5.71 | 11.57 | 151.5 | 1.05 |
| 0.1 | 0.02 | 5.59 | 14.37 | 197.9 | 0.48 |
| 0.1 | 0.1 | 4.89 | 8.76 | 68.7 | 0.49 |
| **0.1** | **0.3** | **4.53** | **7.33** | **36.1** | **0.56** |
| 0.1 | 1 | 4.72 | 7.61 | 27.9 | 0.61 |
| 0.1 | 5 | 5.39 | 6.51 | 141.5 | 0.82 |
| 0.3 | 1 | 5.05 | 9.9 | 141.5 | 0.71 |

No faults in the table. A smaller kf_l gives more J information, but a slower load recovery. The new defaults are kf_t 0.1 and kf_l 0.3.

Sim J estimate (6 moves, `foc_status` after 4 and 6 moves), start J (g·cm²) → estimate (sd):

| kf_l | Start 108 | Start 54 | Start 27 |
|---|---|---|---|
| 0.1 | 65.2 (20.5), 67.1 (17.3) | 61.8 (19.4), 64.6 (16.5) | 43.5 (16.4), 47.9 (14.5) |
| 0.3 | 72.6 (36.4), 75.6 (30.8) | 59.4 (31.0), 64.4 (27.3) | 33.5 (21.8), 37.8 (20.3) |
| 1 | 80.6 (67.2), 86.3 (59.4) | 54.5 (44.9), 59.0 (42.2) | 27.9 (25.4), 29.8 (24.8) |

- The sd agrees with the error: all estimates are less than 1 sd from the plant J (54 g·cm²).
- From start 54, the estimates move up to 59–65 g·cm². This is in the sd, but it can be a small bias. Check it with more moves.
- The regression (modes, 3 rev move, J ×2 and ×0.5, speed fault) is correct with kf_t 0.1 and kf_l 0.3. Max move error: 4.0 counts (3 rev), 3.5 counts (J ×2), 5.7 counts (J ×0.5). Hold e_x rms 0.44–0.50 counts.

**Delay robustness** (`lqg_proto.py`, fixed J error, no J estimate): with kf_t 0.1 and kf_l 0.3, the closed loop is stable for J ×0.7…1.4 and an encoder delay of 1…3 loops. At J ×0.7, a pole at approx. 180 Hz has a damping of only 0.10–0.16 (0.27–0.41 with kf_t 1, kf_l 5). In the sim, the J estimate makes the J error smaller. On the board, this is not known (no true J).

### 9.3 Board results (20 V)

The same 12 moves as in 8.4. `foc_status` after 4, 8 and 12 moves:

| Start J, g·cm² (`dyn_set j_gcm2`) | After 4 moves | After 8 moves | After 12 moves |
|---|---|---|---|
| 30 | 49.2 (sd 22.1) | 51.3 (sd 18.7) | 47.0 (sd 16.6) |
| 54 (the stage 2 value) | 62.5 (sd 28.0) | 68.1 (sd 22.0) | 60.4 (sd 18.8) |
| 90 | 55.7 (sd 31.1) | 49.4 (sd 23.5) | 49.1 (sd 19.8) |

- The true J of the board is not known. Thus these results show only the consistency of the filter, not its accuracy.
- After 12 moves, the estimates from the 3 start values are 47–60 g·cm². The sd (17–20 g·cm²) is larger than this spread. Thus the estimates from different start values agree within their sd. In section 8, the spread between the start values was larger than the sd.
- A bias that is the same for all start values does not show in this test.
- The sd is approx. 5 times larger than in section 8. The B-spline filter used fixed load values c± and a guessed noise. The δ state uses the load model of the 20 kHz filter (kf_l), which gives less J information.
- Hold (`foc_status` after the moves): e_x mean −0.08…+0.12 counts, rms 0.72–1.05 counts (section 8: rms 1.39–1.54 counts).
- Max position error in the status windows: 3.3–3.5 counts. No faults.
- **Loop time in CONTROL** (moves): the loop ends 31.77 µs (mean) and 33.35 µs (max) after the PWM wrap. Section 8: 31.06 µs and 38.6 µs. The 4 × 4 covariance in each loop adds approx. 0.7 µs to the mean, but there is no longer a slow loop with the window update.
- Core 1 check: 40 functions, no flash references.

### 9.4 Parameters (`foc_set`)

| Name | Default | Function |
|---|---|---|
| `kf_t` | 0.1 A (old 1) | Torque noise as a current |
| `kf_l` | 0.3 A/√s (old 5) | Load random walk |
| `kf_j` | 0.02 /√s | Random walk of δ |
| `j_sd` | 1.0 (limit 3) | sd of δ at the start, and the limit of √P₃₃ |
| `j_adapt` | 1 | 0: δ stays 0 (J = J₀, no random walk) |

`kf_c` and `j_r` are removed. `foc_status` prints "J estimate: J, sd, start". The sd is J₀·√P₃₃.

### 9.5 Open points

- **J information:** the sd stays large (approx. 30 % of J after 12 moves). A larger a_max or longer moves give more information. A smaller kf_l also gives more information, but a slower load recovery.
- **Possible bias in the sim:** from start 54, the estimate goes to 59–65 g·cm². Do a long run (50+ moves) to find whether this is a bias or noise.
- **Damping at J ×0.7** with kf_t 0.1: check the board with `dyn_set j_gcm2 38` and `j_adapt 0`.
- **Position-dependent torque** and **storage at stop** (7.5) are the same as before.

### 9.6 Float rounding of the P33 random walk (2026-11-22)

**Problem.** The prediction adds q_r = kf_j²·T to P33 in each loop. With kf_j 0.02, q_r is 2e-8. This is near the float step of P33 (1.5e-8 at 0.125–0.25, 3e-8 at 0.25–0.5, 6e-8 at 0.5–1). Thus each addition rounds by a large fraction of q_r:

| P33 | Each addition of 2e-8 becomes | Growth rate |
|---|---|---|
| 0.0625–0.125 | 2.2e-8 | +12 % |
| 0.125–0.25 | 1.5e-8 | −25 % |
| 0.25–0.5 | 3.0e-8 | +49 % |
| 0.5–1 | 0 | no growth |

During a hold (a_ref = 0), the encoder gives no J information, and P33 must grow with q_r. With the plain sum, P33 does not grow above 0.5 (J sd 0.71·J₀), although the limit j_sd² is 1.

**Fix (commit 95eebb8).** `_kf_predict` adds q_r with a compensated (Kahan) sum. The state `p33_c` keeps the part that the rounding removes. `_kf_init` and the P33 limit set it to 0. Cost: 3 float additions per loop.

**Model (float against double, scratchpad `kfnum/kfnum_k.c`).** t_enc 95 µs, moves to 3 s, hold to 120 s: max relative P33 error 5.9e-2 without the fix, 1.0e-5 with the fix. With kf_j 0.01 and a 600 s hold, the plain sum stops at P33 0.157 (double 0.217). The Kahan sum gives 0.217.

**Board (20 V, 1 move of 0.1 rev, then a 122 s hold, `foc_status` each 20 s).** P33 = (sd / J₀)², J₀ 54 g·cm². The print resolution of the sd is 0.1 g·cm².

| Firmware | sd after the move | sd after 122 s | P33 | Growth rate |
|---|---|---|---|---|
| With the Kahan sum (95eebb8) | 38.5 | 40.3 | 0.508 → 0.557 | 3.98e-4 /s (print rounding: 3.76–4.21e-4) |
| Without (the same code, plain sum) | 39.1 | 39.1 | 0.524 → 0.524 | 0 |

- The model rate is kf_j² = 4.0e-4 /s. The board rate with the fix agrees with it.
- The covariance does not depend on the measurements. Thus this test checks the float arithmetic on the board, not the J accuracy.
- The J estimates after one move were different (55.5 and 39.1 g·cm²). One move gives little J information, and the 2 runs had different stage 2 results (t_adv 176.5 and 173.7 µs).
