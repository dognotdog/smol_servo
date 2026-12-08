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
| `foc_trace [loops] [now]` | Records 1536 samples (x_ref, x (the estimate of this loop, before the prediction), w, i_q ref, i_q, J / J_0, encoder position, i_acc, i_det, i_fric, i_load) from the next setpoint, or at once |
| `foc_dump [step]` | Prints the trace |
| `foc_param`, `foc_set <name> <value>` | Configuration (only while the servo does not run) |

Sequence after a reset: `drv_en`, `id_spin`, `id_speed`, `foc_start`. Since 2026-12-02 the motor model is stored in `/motor_param.bin` (`motor-id-dynamic.md` 6.25): after a restart, `foc_start` uses it without a new calibration. `foc_start` needs θ0 from `id_spin` (or `dyn_set theta0_deg`). Without `id_speed`, ψ_m has the default value (a warning).

## 2. Structure

**Note (2026-11-20):** the LQG controller (section 6) replaces the PI loops and the angle tracking filter of this section. The modes, the trajectory, the feedforward, the start and the faults stay the same.

- **Current loop:** dq PI on the encoder angle, with decoupling and the EMF as feedforward. This is the same as in the stage 2 tests (`smol_motor_dyn.c`). kp = L·ω_c, ki = R·ω_c. The output limit was |u| ≤ 0.23·VBUS (all terminals in cc 409..857, where both current samples are valid), thus approx. 4.6 V at 20 V. The integrators stop at the limit. Since 2026-11-27 the limit is |u| ≤ 0.64·VBUS (cc 25..1225, with the sample selection, `current-sample-selection.md`).
- **Angle and speed:** the same angle tracking filter as the stage 2 tests (400 Hz, damping 0.7), with the INL correction. The frame angle has the advance t_adv (from the speed levels).
- **Position mode:** a trajectory generator on core 1 with a speed limit and an acceleration limit. The trajectory speed is the largest speed that can stop at the target (discrete form). The controller has P on the position error (f_x) and PI on the speed (f_w, zero at f_wz). The feedforward has the acceleration (J), the friction and the detent.
- **Speed mode:** a ramp to the speed setpoint with a_max, PI on the speed, the same feedforward.
- **Torque mode:** i_q = setpoint plus the detent feedforward.
- **Feedforward of the friction:** (τ_ci·sat(ω_ref / 0.05 rev/s) + B_i·ω_ref) / k_t, on the reference speed. At standstill it is zero.
- **Feedforward of the torque ripple:** harmonics 4 and 8 (detent) and 1 and 2 per electrical period, from the spin test. `det_ff` and `rip_ff` switch the parts on or off.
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

Default gains: f_i 1000 Hz, f_w 150 Hz, f_wz 30 Hz, f_x 30 Hz. Default limits: i_max from the config `motor_i_rated_ma` (the peak phase current; `foc_set i_max` overrides it until a reboot, at most `motor_i_rated_ma`; without the config value 1 A; plus the motor power limit of the PD contract, see power-limit-2026-12-08.md), v_max 2.5 rev/s, a_max 50 rev/s², follow 0.25 rev, w_trip 8 rev/s.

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

- The largest ripple is at harmonic 1 per electrical period. The spin test measures h1 and h2 (16–19 mA and 16 mA). The feedforward of h1 and h2 decreases h1 by a factor of 2.6–4 in the forward direction. In the back direction, h1 decreases only by 10 %. Thus a part of h1 depends on the direction. The cause is not known.
- The detent feedforward (h4, h8) decreases h4 from 3.6 to 1.3 counts (first test, without rip_ff). The detent is not the largest ripple on this motor.
- **The cause of h1 is not known.** Possible cause 1: a current sense offset that depends on the duty. The table has errors of 10–37 mA, and the baseline drifts by 50–70 mA in the table header. Possible cause 2: a real torque ripple. A test of the fixed-frame means cannot separate them: with a constant i_q reference, the measured fixed-frame means are zero for any offset. The measured means (3–28 mA at constant speeds) show only that the speed loop compensates an h1 torque ripple. For the torque, the feedforward is the same for both causes. The status window prints the means (`i1`, `i2`).
- The speed estimate has a sd of approx. 0.1 rev/s at all speeds (encoder noise and the 400 Hz filter). Thus the speed sd is not a good measure of the ripple. The position residual is better.

## 5. Not done, open points

- **Parameter storage:** after a reset, `id_spin` and `id_speed` (approx. 36 s) are necessary. Storage of the parameter set (`servo-motor-model.md` 9.3) is the next step for normal use.
- **J on the board** is the default value. The torque sine in the torque mode (`motor-id-dynamic.md`) can measure it. The speed loop gain contains J, thus an error of J changes the bandwidth.
- **Voltage limit:** the limit cc 409..857 (both current samples valid) gave |u| ≤ 0.23·VBUS. At 20 V this limited the speed to approx. 3.3 rev/s. Done 2026-11-27: the sample selection (`current-sample-selection.md`) uses one sample outside cc 409..857. The limit is now cc 25..1225, |u| ≤ 0.64·VBUS (12.9 V at 20 V). The sim (17HS16) holds 7 rev/s. 2026-12-01: the 0.95 margin is removed, |u| ≤ 0.68·VBUS (13.6 V at 20 V).
- **Shared code:** the encoder, filter, sin table and current loop are copies of the code in `smol_motor_dyn.c`. One shared core 1 module is better. A change of `smol_motor_dyn.c` needs a new regression run of the stage 2 tests.
- **Direction-dependent h1 ripple:** not explained. A table of the needed i_q against the electrical angle can replace the h1/h2 values from the spin test. The FOC speed mode can measure this table for each direction.
- **Current sense noise:** 44–67 mA sd in i_q (sim 6 mA). This noise limits f_i and f_w. The channels A0 and A1 have the largest noise in the table (sd approx. 80–160 mA, the other channels 30–36 mA).
- **Supervision of stage 3** (ρ_R, checks, `servo-motor-model.md` 8): not started.
- **Setpoint input** (step/direction, a bus): not started. The setpoints come only from the console now.

## 6. LQG controller (2026-11-20)

**Note (2026-11-20, later):** section 7 replaces the 5-state q-axis filter of 6.1 and 6.2. All estimates are now in the loop on core 1. The LQR, the decoupling, v_e and the parameters of 6.3 stay.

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
- **Fix 1 (replaced):** a current sense bias state b (y_i = i + b). The hold offset went to −0.6…+0.7 counts. But on the board, during a move, i_dem (≈ î_q) was approx. 40 % above the measured current (−131 mA against −95 mA). The cause: b also took the voltage errors (dead time, R error, EMF), and these are not a sense offset. Thus î_q was not the torque current, and a J estimate with î_q gave 165–300 g·cm².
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

- **Move error on the board:** 18 counts for 0.1 rev (sim 5.5). An earlier run-time J estimate gave approx. 55 g·cm², near the default value. Thus J is probably not the cause. A new board tune is the next step.
- **Sense offset at speed:** v_e does not correct a fixed-frame sense offset at speed (6.4). A fixed-frame offset state (i1, i2) can correct it at all speeds.
- **R in the model:** 1.55 Ω (fixed). The speed levels with R free give 1.10 Ω. v_e removes the position offset from an R error, but the current loop gain depends on R.

## 7. J as a state of the mechanical filter (2026-11-20)

Code: `smol_foc.c` (`_kf_update()`, `_kf_predict()` on core 1, `_design()` on core 0). There is no separate J filter. The J variance comes from the covariance of the mechanical filter.

### 7.1 Model

- State [θ, ω, i_l, δ], with δ = J/J₀ − 1. Measurement θ − t_enc·ω (one scalar update in each loop).
- The filter uses the estimate Ĵ = J₀·(1 + δ̂) in the model: dω/dt = (k_t/Ĵ)·(ī_q − i_known − i_l).
- The J error acts as the torque −(J − Ĵ)·α. The filter uses the reference acceleration a_ref for α, because a_ref has no sensor noise:
  - ∂(dω/dt)/∂i_l = −(k_t/J₀)·ρ, with ρ = 1/(1 + δ̂).
  - ∂(dω/dt)/∂δ = −a_ref·ρ.
  - The θ row uses T/2 times these values.
- An EKF form that uses (ī_q − î_l) in the J sensitivity had a bias (sim: 114–129 g·cm² for a true J of 54 g·cm²). The cause is the feedback on the encoder noise (Ljung, 1979). The a_ref form has no product with a noisy estimate. Thus the feedback on the encoder noise does not give a bias.
- The covariance P (4 × 4, 10 values) is calculated in each loop: P = F·P·Fᵀ + Q, then the scalar update. The torque noise in Q is multiplied by ρ².
- **J variance:** the J information comes from the encoder innovations. Their variance is S = H·P·Hᵀ + r_x, with H = [1, −t_enc, 0, 0]. The filter calculates S from the model noise values. Thus no measurement noise value must be guessed.
- δ: random walk kf_j. Limits −0.75…3. P₃₃ has the limit j_sd². At the limit, the filter scales row 3 and column 3 of P (D·P·D) to keep P positive definite.
- The LQR is designed at J₀. The motion part (the feedforward J·a_ref/k_t and the feedback on e_θ and e_ω) is multiplied by 1 + δ̂. This keeps the closed-loop motion of the J₀ design for each J.

### 7.2 Noise values kf_t and kf_l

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

### 7.3 Board results (20 V)

12 moves to new positions (0.1, −1, 0.37, 0.81, −0.53, 0.29, −0.77, 0.61, 1.3, −0.42, −0.66, 0.18 rev). `foc_status` after 4, 8 and 12 moves:

| Start J, g·cm² (`dyn_set j_gcm2`) | After 4 moves | After 8 moves | After 12 moves |
|---|---|---|---|
| 30 | 49.2 (sd 22.1) | 51.3 (sd 18.7) | 47.0 (sd 16.6) |
| 54 (the stage 2 value) | 62.5 (sd 28.0) | 68.1 (sd 22.0) | 60.4 (sd 18.8) |
| 90 | 55.7 (sd 31.1) | 49.4 (sd 23.5) | 49.1 (sd 19.8) |

- The true J of the board is not known. Thus these results show only the consistency of the filter, not its accuracy.
- After 12 moves, the estimates from the 3 start values are 47–60 g·cm². The sd (17–20 g·cm²) is larger than this spread. Thus the estimates from different start values agree within their sd.
- A bias that is the same for all start values does not show in this test.
- Hold (`foc_status` after the moves): e_x mean −0.08…+0.12 counts, rms 0.72–1.05 counts.
- Max position error in the status windows: 3.3–3.5 counts. No faults.
- **Loop time in CONTROL** (moves): the loop ends 31.77 µs (mean) and 33.35 µs (max) after the PWM wrap. The 4 × 4 covariance is calculated in each loop. There is no slow loop.
- Core 1 check: 40 functions, no flash references.

### 7.4 Parameters (`foc_set`)

| Name | Default | Function |
|---|---|---|
| `kf_t` | 0.1 A (old 1) | Torque noise as a current |
| `kf_l` | 0.3 A/√s (old 5) | Load random walk |
| `kf_j` | 0.02 /√s | Random walk of δ |
| `j_sd` | 1.0 (limit 3) | sd of δ at the start, and the limit of √P₃₃ |
| `j_adapt` | 1 | 0: δ stays 0 (J = J₀, no random walk) |

`foc_status` prints "J estimate: J, sd, start". The sd is J₀·√P₃₃.

### 7.5 Open points

- **J information:** the sd stays large (approx. 30 % of J after 12 moves). A larger a_max or longer moves give more information. A smaller kf_l also gives more information, but a slower load recovery.
- **Possible bias in the sim:** from start 54, the estimate goes to 59–65 g·cm². Do a long run (50+ moves) to find whether this is a bias or noise.
- **Damping at J ×0.7** with kf_t 0.1: check the board with `dyn_set j_gcm2 38` and `j_adapt 0`.
- **Position-dependent torque:** moves between the same 2 positions gave a wrong J (0.4–29 g·cm² with an earlier estimator), because the position-dependent torque (ripple, detent, sense offset) does not average out. Regressors for harmonic 1 per electrical period can possibly remove it.
- **Storage:** the estimate is lost at `stop`. The next `foc_start` uses the J of the motor parameters again.

### 7.6 Float rounding of the P33 random walk (2026-11-22)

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

## 8. 3-phase motors (2026-11-30)

The FOC servo now accepts a 3-phase motor (`dyn_set phases 3`). Before, `foc_start` refused it: the servo was written for the 17HS16 stepper of board 1 (2026-11-19), before board 2 (42BLF01) came (2026-11-24). The 3-phase parts are the same as in the stage 2 tests (`smol_motor_dyn.c`).

### 8.1 Changes (`smol_foc.c`)

| Part | 2-phase (as before) | 3-phase |
|---|---|---|
| Terminals | windings a–s and c–s, shared terminal s, `seq` swaps a and c | A, B, C (terminal 0, 1, 2), `seq` swaps B and C |
| Currents | i1, i2 from the 3 terminals | amplitude-invariant Clarke: i_α = (2 i_A − i_B − i_C) / 3, i_β = (i_B − i_C) / √3 |
| Output (`_out_uv`) | S = −(u1 + u2) / 2, A = S + u1, C = S + u2 | inverse Clarke of (u_α, u_β), common voltage of the design doc figure 12 (since 2026-12-01, before: max and min centered on 50 % duty) |
| k_t (LQG model, feedforward) | np ψ_m | 1.5 np ψ_m |
| \|u\| limit (no margin since 2026-12-01) | √2 · (625 − 25) / 1250 · VBUS | (1225 − 25) / 1250 · VBUS / √3 |
| Ripple model, skew correction | `three` false | `three` true |
| Detent feedforward | harmonics 4 and 8 (double angles) | harmonics det_h and 2 det_h of the spin test (6 and 12): one more table sin and cos |

- Before, the FOC servo switched the detent and ripple feedforward off if det_h was not 4. Now it uses det_h 1..32.
- Core 1: the 2-phase path has the same arithmetic, plus a branch. `check_core1_ram.py`: no flash references.

### 8.2 Sim

Scenario `firmware_rpico/sim/scenarios/08_foc_3phase_42blf01.scn` (42BLF01 model, `locked=0`). Start values without J: `phases 3`, `np 4`, `r 0.95`, `r_dt 0.05`, `l_mh 0.27`, `psi_mwb 6.1`. Then `id_spin 1000`, `id_dyn`, `foc_start`.

- Calibration: ψ_m 6.125 mWb (true 6.1), J from the ramps 24.69 g·cm² (true 24), coast τ_c 1.025 mN·m (true 1.0). The J pulses gave 9.54 g·cm² (sd 0.84) with a warning on the residual (38 mA). The ramps then replaced it. This J pulse error is in the stage 2 tests, not in the FOC servo. It is not examined here.
- `foc_start`: "3-phase A B C", k_t 0.0368 N·m/A.
- Position hold: e_x rms 0.16–0.39 counts, max 1.03 counts. `foc_move 1`, `foc_move -3`: at the target, no fault.
- Motion mode: `mot_move 2 1000` done (error at the end 0.26 counts). `mot_move -2 600` refused (limit, 7.3 rev/s). A segment with an end speed of 2 rev/s and no next segment: queue underrun, brake, hold at 0.1199 rev.
- Speed mode: `foc_speed 6` runs at the v_max limit 2.5 rev/s, no fault.
- 2-phase regression (the 5 app sim tests, 17HS16): the same values as before, to the last digit.

### 8.3 Board 2 (42BLF01, 2026-11-30)

Log: `board2-foc-3phase-2026-11-30.log`. Start values as in the memory of board 2, no J: `phases 3`, `np 4`, `r 1.1`, `r_dt 0.1`, `l_mh 0.75`, `psi_mwb 7.0`. Then `id_spin 1000`, `id_dyn`, `foc_start`. The analog scope probes were off.

Two faults stopped the first runs. Both were in the stage 2 calibration (`smol_motor_dyn.c`), not in the FOC servo:

1. **Loop overrun in the J pulses.** The firmware of 272d2b4 (before the 3-phase FOC changes) had the same overrun. J pulses alone: loop end mean 44.6 µs, max 49.75 µs. The 3-phase fit uses the harmonics 1, 2, 3, 6, 9, 12, and core 1 made one rotation per harmonic step (11 rotations each loop). Changes:
   - Core 0 (`_jw_harm`) makes a plan: each harmonic is the sum of 2 harmonics before it (2 = 1 + 1, 3 = 2 + 1, 6 = 3 + 3, ...). Core 1 makes one complex product per harmonic. A harmonic without a pair uses `_sincos` of the angle.
   - Core 1 does not clear the window sums at the window start. `_prepare_jpulse` clears the store before each try, and each direction writes each window once per try.
   - Sim (17HS16 and 42BLF01): the J pulse output lines are the same as before.
   - Board 2, J pulses alone: loop end max 47.98 µs (before 49.75 µs), J 31.1 g·cm² (before 30.0, sd 1.1).
2. **Board reset in the coast test.** The coast fit (approx. 1900 samples) takes approx. 3.7 s on core 0, and the detent phase check makes 2 more fits. The main loop does not run during the fits. The PPS Request at 5 s intervals did not come (log: no Request after 130.05 s). A PPS source removes VBUS if it gets no Request for 12 s or more. Then the board reset. Fix: `_coast_fit` calls `smol_usb_pd_run()` at each Gauss-Newton iteration. The sim has an empty stub.

Results after the fixes:

| Step | Result |
|---|---|
| `id_dyn` | done, no reset. Loop end max 47.91 µs (1.70 million loops) |
| J pulses | 29.0 g·cm² (sd 1.3), try 2 |
| Speed levels | ψ_m 7.069 mWb, θ0 207.30° el., τ_ci 3.659 mN·m, B_i 0.0126 mN·m·s |
| Ramps | J 41.6 g·cm² (2026-11-24: 42.4) |
| Coasts (3 forward, 3 back) | τ_c 4.137 mN·m, B 0.0136 mN·m·s |
| `foc_start` | "3-phase A B C", k_t 0.0424 N·m/A, J_0 41.6 g·cm², \|u\| max 11.03 V |
| Position hold | e_x rms 0.70 counts, max 2.40 counts |
| `foc_move 1`, `foc_move -3` | at the target, e_x rms 0.74 and 0.90 counts, no fault |
| Loop end, FOC servo | max 45.87 µs |

- The ramps and the J pulses do not agree (41.6 against 29.0 g·cm²). `motor-id-dynamic.md` has this difference from the earlier board 2 runs. Board 2 has no ground truth.
- Motion mode on board 2: `motion-control.md` section 8.2.

### 8.4 Board test: figure 12 modulation, no |u| margin (2026-12-01)

Firmware: the working tree after 1d77044 (3-phase common voltage of the design doc figure 12, `um` to `_out_uv`). One board powered for each test.

**Board 2 (42BLF01, 3-phase).** Log `board2-fig12-2026-12-01.log` (the J pulse lines are missing: the console script did not read during that time). Start values as in 8.3, `id_spin 1000`, `id_dyn`, `foc_set v_max 25`, `foc_set w_trip 30`, `foc_start`.

| Step | Result |
|---|---|
| Speed levels | ψ_m 7.081 mWb, θ0 207.33° el., 0 loops at the voltage limit |
| Ramps | J 41.94 g·cm² (sd of one ramp 1.09), 0 loops at the voltage limit |
| Coasts | τ_c 3.985 mN·m, B 0.0139 mN·m·s |
| `foc_start` | \|u\| max 11.65 V (VBUS 21 V) |
| Hold, `foc_move 1`, `foc_move -3` | e_x rms 0.60, 0.72, 0.82 counts, no fault |
| `foc_speed` 10, 20, −20, 0 rev/s | at the speed, \|u\| 1.90 and 3.69 V, sat 0 |
| Loop end max | 48.55 µs (`id_dyn` and FOC) |

**Board 1 (17HS16, 2-phase).** Log `board1-fig12-2026-12-01.log` (runs 1 to 3), comparison with d30bafb `board1-d30bafb-2026-12-01.log`. For 2-phase, only the \|u\| limit changed (12.94 → 13.65 V).

| Run | Firmware | Ramps J (sd of one ramp) | FOC |
|---|---|---|---|
| 1 | new | 59.10 g·cm² (22.93), ramps alternate approx. 40 / 85 | `foc_move 1` (v_max 8, w_trip 12): fault "speed above the limit" |
| 2 | new, same calibration | – | `foc_move 1` (defaults v_max 2.5, w_trip 8): fault "speed above the limit" |
| – | d30bafb | 46.79 g·cm² (7.39) | hold, moves, 2 rev/s: no fault |
| 3 | new, flashed again | 39.75 g·cm² (10.54), one ramp −1 | hold, moves, 2 rev/s: no fault |

- J pulses: 46.0, 47.35, 43.83 g·cm². ψ_m and θ0 agree in all runs.
- The FOC fault came with J_0 59.1 g·cm² (approx. 1.3 times the J pulses). With J_0 39.75 and 46.79 the servo ran. Thus a J_0 that is approx. 30 % too high can make the board 1 servo unstable.
- The ramps J of board 1 had a larger spread with the new firmware (sd 22.9 and 10.5, before 7.4 and 7.7 on 2026-11-30). Two runs are not sufficient to show that the \|u\| limit is the cause. Not explained.

**Board 1 ramps repeat test** (log `board1-ramps-ab-2026-12-01.log`): for each firmware one `id_dyn`, then `id_ramps` several times. The ramp band is up to 0.8 of the EMF speed at the \|u\| limit, thus the new firmware ramps up to 6.5 rev/s (before 6.2 rev/s). d30bafb refused the band of the new firmware (w_hi max 6.22), so that part did not run.

| Firmware, band | Ramps J (g·cm²) | Mean, range | sd of one ramp |
|---|---|---|---|
| new, 1.6 ↔ 6.5 rev/s (default), 7 runs | 40.97 39.77 49.57 36.77 48.88 43.67 47.73 | 43.9, 36.8–49.6 | 9.1–14.8 |
| new, 1.6 ↔ 6.2 rev/s (`id_ramps 1.6 6.2 1557`), 6 runs | 39.50 39.51 38.23 39.10 37.87 37.94 | 38.7, 37.9–39.5 | 11.1–13.9 |
| d30bafb, 1.6 ↔ 6.2 rev/s (default), 7 runs | 40.69 40.30 38.30 38.25 39.02 39.48 40.48 | 39.5, 38.3–40.7 | 11.7–20.0 |

- With the same band, the new firmware and d30bafb give the same J. Thus the output and the \|u\| limit do not change the ramps.
- The higher band (6.5 rev/s) gives a much larger spread from run to run. The 59.1 g·cm² of run 1 is an outlier of this band. The cause in the motor or the current sense at 6.2–6.5 rev/s is not known. All ramps had 0 loops at the voltage limit.
- The sd of one ramp was also large (11–20 g·cm²) with d30bafb on this day, thus the ramp-to-ramp noise is not new.
- J pulses: 43.56 (new), 44.99 g·cm² (d30bafb).

## 9. Sample-wise current filter (design, 2026-12-01)

**Problem.** The FOC current filters (6.1) use a fixed steady-state gain K in each loop. The measurement is the terminal mean of the valid samples, Clarke, a first-order skew correction and Park. Thus:
- K does not change with the information of the loop. A terminal without a valid sample gets −(the other 2) or the value of the last loop (timing-review 18.9). One valid sample of a terminal gets the same weight as 2.
- The sample noise is not the same on all terminals (board 2: terminal A approx. 3 times the sd of B and C, timing-review 15.2). The filter gives all terminals the same weight.
- The measurement is approx. 1.2 loops older than the state. The filter compares it with a linear interpolation of the last posterior and the prior (i_delay). This is not a model of the delay.

**Design.** One Kalman filter with a covariance in each loop. Each valid sample is a measurement. The stage 2 filter (timing-review 15) is the model for the sample update.

1. **State** at the mean sample time t_m of the loop: x = [i_d, v_ed, i_q, v_eq, b]. i, v_e: as in 6.1 (L·di/dt = v + v_e − R·i in the decoupled frame). b: an offset common to all samples (A).
   - b is not the bias state of 6.4 (fix 1). The terminal vectors c_p sum to zero, thus b is the common mode of the samples. It cannot take a d or q voltage error.
2. **Times.** τ = i_lag·T = (m + φ)·T (m = 0 or 1, 0 ≤ φ < 1) is the time from t_m to the state time t_s of the controller. The output of loop j acts from t_s(j+1) to t_s(j+2) (6.1: one loop output delay). The filter keeps the last 4 decoupled voltages p(k−1)…p(k−4). Each interval below has at most 2 voltages, and the zero-order hold of L·di/dt = v + v_e − R·i gives exact coefficients (α(h) = e^(−R·h/L), β(h) = (1 − α(h))/R):
   - Prediction t_m(k−1) → t_m(k): φ·T with p(k−m−3), then (1 − φ)·T with p(k−m−2).
   - Controller state t_m(k) → t_s(k): φ·T with p(k−m−2), then m·T with p(k−m−1). The LQR uses this state (î_d, î_q, v̂_e at t_s).
   - The mechanical filter uses î_q at t_s(k) and the prediction to t_s(k+1), as before.
3. **Process noise:** Q of 6.1 for each axis ([i, v_e], kf_v with the edge jitter, kf_e). b: random walk kf_b (A/√s).
4. **Measurement of sample j of terminal p** at t_m + δ_pj (δ from the loop timing: the terminal mean time and ±PWM/4):
   - z = amps − base − r (offset table, baseline, PWM ripple: the same values as now).
   - z = c_p · R(θ_m + ω_e·δ) · i(t_m + δ) + b + noise. R(θ) is the frame rotation at the sample time (exact, no first-order skew term).
   - i(t_m + δ) = (1 − R·δ/L)·i(t_m) + (δ/L)·v̂_e + (1/L)·∫u. The integral uses the voltages of item 2 (at most 2). The v_e term uses the prior v̂_e: the direct information on v_e from δ (|δ| ≤ 21 µs) is less than 1 % of the information from the dynamics.
   - Thus h = [κ·h_d, 0, κ·h_q, 0, 1] with κ = 1 − R·δ/L, h_d = c_p · R(θ)·e_d, h_q = c_p · R(θ)·e_q. The known part goes into the prediction of z.
   - Noise variance of each sample: the variance in the baseline window (settle), at least the ADC quantization noise LSB²/12, plus kf_i² (model error, default 0).
   - A sample that is not valid has the weight 0 (the same work in each loop). If no sample is valid, the update does nothing and the prior stays.
5. **Update:** information form on the measured states M = {i_d, i_q, b} (3 × 3), Woodbury form for the 5 × 5 covariance:
   - J = Σ w·h_M·h_Mᵀ, g = Σ w·h_M·ν (ν = z − ẑ, w = 1/r).
   - A = I + J·S, S = P_MM. x⁺ = x⁻ + P_:M·A⁻¹·g. P⁺ = P − P_:M·(A⁻¹·J)·P_M:.
   - This is the same result as the scalar update of each sample in turn (no process noise between the samples of one loop).
6. **Output for the status:** î_d, î_q at t_m (posterior) and i1, i2 from them. The overcurrent check uses the samples (`smol_isense_check_a`, the same as the loop check), not the filter.
7. **Options:** i_delay 0: τ = 0 (t_m = t_s). skew 0: δ = 0 for all samples (no rotation and no slope in the loop). Both are test settings, as before.
8. **Start:** x = 0. P: i_d, i_q with the mean sample variance, v_e with kf_v², b with the mean sample variance.

**Loop time.** Estimate from the stage 2 measurement (timing-review 15.2, approx. 3 clocks per float operation in SRAM code): approx. 1300 clocks (8.7 µs) for the filter, approx. 400 clocks less for the parts that it replaces (terminal means, skew, Clarke, Park, the fixed-gain update). The board 2 motion max is 48.24 µs (timing-review 18.9). Thus the loop needs approx. 6 µs of other savings: `-O2` for the core 1 files (estimate 2–4 µs, 18.1), the offset table pass (1–2 µs, 18.1), and a cheaper sample update (the rotation for each terminal, ±PWM/4 for the 2 samples).

### 9.1 Implementation and results (2026-12-01)

**Code.** `smol_ctl.c`: `_cf_update` (prediction, angle, information sums, update, controller state), `smol_ctl_measure` calls it in each loop. `smol_foc.c`: the settle window gives the mean and the variance of each sample (`base_var`), `foc_set kf_b`. Two exact simplifications:
- kk = 1 − R·kdl, and the 2 voltage times of a sample add up to δ (kea + keb = kdl). Thus i(t_m + δ) = x + kdl·(v_e + u_a − R·x) + keb·(u_b − u_a): 4 multiply-adds for each sample, not 8.
- One measurement for each terminal, not one for each sample (3 for each loop, not 6). With 2 valid samples, the measurement is the mean of the 2 samples. With 1 valid sample, it is that sample. The table `km_t[p][ok]` (index: the valid sample bits) holds the constants of each case. Thus the code is the same for all cases, without branches.
  - The mean is exact for this model: z̄ = (z_0 + z_1)/2, ẑ = (h_0·i_0 + h_1·i_1)/2 + b = h̄·ī + Δh·Δi + b, H = (k̄k·h̄ + Δkk·Δh, 1). The bar is the mean of the 2 samples. Δ is half of (sample 1 − sample 0).
  - The weight of the mean is 4/(r_0 + r_1). This assumes independent noise in the 2 samples. With correlated noise, the filter gives too much weight to the mean.
- The angle of a measurement is ω_e·ka after t_m, with ka = kdt[p] ∓ kds (one sample) or kdt[p] (the mean). The filter uses second order in the angle: sin e = e, cos e = 1 − (ω_e²/2)·kb2. The error is less than 2·10⁻⁴ for |e| ≤ 0.1 rad (4800 rad/s electrical at 21 µs). For the mean, kb2 = kdt² + kds² gives cos(ω_e·kdt)·cos(ω_e·kds), and Δh = ω_e·kds·h̄⊥. `smol_ctl_prepare` sets ka, kb2 and kg (kds for the mean, else 0).

**Sim** (TA/TB, MA/MB, noise scenarios NA/NB with the calibration first, seed 0). The calibration results are the same as before (the calibration does not use the FOC filter). No fault in the FOC part other than the speed fault at `foc_iq 0` (17HS16, timing-review 18.9, also with the old filter).

| Motor | Case | Old filter: i_q noise (second difference, mA) | New filter (mA) |
|---|---|---|---|
| 17HS16 | hold | 48.5 | 5.3 |
| 17HS16 | 5 rev/s | 32.9 | 5.3 |
| 42BLF01 | hold | 28.8 | 20.5 |
| 42BLF01 | 5 rev/s | 40.5 | 23.7 |

The motion error rms is approx. the same (MA 2.19/2.18/2.35 counts, old 2.23/2.15/2.33. MB 0.43/0.48/0.50 counts, old 0.46/0.51/0.51).

The table shows the 6-sample version. The version with one measurement for each terminal gives the same results in all scenarios: the same calibration, i_q noise 5.3/5.3 mA (17HS16) and 20.4/23.8 mA (42BLF01), motion error rms MA 2.20/2.18/2.34 counts, MB 0.43/0.49/0.50 counts. In the sim, the sample noise of terminal A is approx. 3 times the noise of B and C (A0 94 mA, B0 37 mA, C0 32 mA), as on board 2.

**Loop time (bench).** `ctl_bench` (build flag `SMOL_CTL_BENCH`): core 0, the FOC and the driver off, interrupts off, DWT cycle counter, test values, 2000 calls. Board 2, 150 MHz:

| Code | Cycles | µs |
|---|---|---|
| `smol_ctl_measure`, HEAD (fixed gain, with the old ripple model) | 1220 | 8.1 |
| `smol_ctl_measure`, first version of the new filter | 2867 | 19.1 |
| `smol_ctl_measure`, 6 sample updates | 2155 | 14.4 |
| `_cf_update`, 6 sample updates: prediction 143, angle 218, ripple 275, samples and A⁻¹ 808, D and x 154, P and controller state 227 | 1900 | 12.7 |
| `smol_ctl_measure`, 3 terminal measurements, angle as before (`_rot_small` calls) | 2093 | 13.9 |
| `smol_ctl_measure`, 3 terminal measurements, angle from the prepare tables (now) | 1934 | 12.9 |
| `_cf_update` now: prediction 142, angle 184, ripple 296, measurements and A⁻¹ 657, D and x 129, P and controller state 193 | 1678 | 11.2 |
| `smol_isense_ripple`: old / now (no branches, unrolled) | 590 / 272 | 3.9 / 1.8 |

Findings:
- The core 1 code in SRAM runs at approx. 2.2 clocks per instruction. The cost is the number of instructions and memory operations. `-O2` (7 % less) and no fused multiply-add (`-ffp-contract=off`, 1 % less) do not help.
- The bench marks are not exact section limits. The compiler moves a part of the A⁻¹ work (with the division) before mark 4. Thus "measurements and A⁻¹" includes that part.
- The mean of the 2 samples alone saves only 62 clocks: the terminal work (direction, angle, prior current) is the largest part, not the 2 updates. The angle from the prepare tables (no `_rot_small` call, 1 multiply and 1 multiply-add for each terminal) saves 159 clocks more.
- The net cost of the new filter is now +714 clocks (+4.8 µs) for each loop (6 sample updates: +935 clocks, +6.2 µs). The board 2 motion max was 48.24 µs (timing-review 18.9): with the new filter, approx. 53.0 µs. The hold max was 45.3 µs: approx. 50.1 µs. Both are more than the 50 µs loop. Thus the new filter is not on a board yet (an overrun is a hard stop). The motion case needs approx. 3.5 µs (530 clocks) less for a margin of 0.5 µs.
- The current samples in ADC counts with the zero in the offset table (timing-review 18.10) save approx. 3.6 µs (bench). With both changes, the estimate for the board 2 motion max is approx. 49.4 µs, and for the hold max approx. 46.5 µs. The motion margin is then only approx. 0.6 µs. Not measured on a board.
- The PWM prepare without branches and the electrical phase in Q32 (timing-review 18.11) save approx. 4.8 µs (bench, 42BLF01 with the det_h 6 feedforward). The estimate for the board 2 motion max is then approx. 44.6 µs, and for the hold max approx. 41.7 µs.
- Board 2 with all three changes (timing-review 18.11): motion max 42.38 µs, hold max 39.61 µs. The overrun margin is 7.6 µs. The new filter now runs on board 2.
- The FOC uses the new filter in the sim only. The board firmware is the 18.8 image (`fw_fix.uf2`).
