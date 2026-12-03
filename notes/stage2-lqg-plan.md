# Stage 2 with the LQG controller: plan (2026-12-01)

Request (user, 2026-12-01): "the whole controller should be an LQG design". Stage 2 (`smol_motor_dyn.c`) now has a PI current loop (`f_i` 400 Hz) and a PI speed loop (`f_w` 30 Hz). The FOC servo (`smol_foc.c`) has the LQG (Kalman filters and LQR, `smol_lqg.c` for the gains).

Decisions (user, 2026-12-01):
- One shared core 1 LQG module for the FOC servo and stage 2.
- The initial calibration uses the raw values (measured currents and encoder angles). After that, all estimates go through the same model (the LQG filter).
- J in stage 2: decide from the implications (section 2).

## 1. Steps

1. **Shared module** (name for example `smol_ctl.c` / `.h`). Move from `smol_foc.c` without a change of the behaviour:
   - core 1: encoder update and INL, current transform (sample mean with the skew correction, option: the sample-wise Kalman filter of stage 2), current filters [i, v_e] on d and q, mechanical filter [θ, ω, i_l, δ], LQR law, decoupling and EMF, \|u\| limit, `_out_uv` (figure 12 output).
   - core 0: the gain design (`_design`) and the noise values.
   - Modes: current (i_q reference), speed (ω reference and acceleration feedforward), position (trajectory). Mechanical filter: off, J fixed, J estimate.
2. **FOC servo on the module.** Regression: sim scenario 08, then the FOC tests of `foc-servo.md` 8.3/8.4 on both boards. The results must be the same as before.
3. **Stage 2 on the module:**
   - Spin test: open loop as now (θ0 and ψ_m are not known yet).
   - J pulses: current mode, mechanical filter off (J is not known yet).
   - Speed levels, ramps, L_q ramps, torque map: speed mode. J: section 2.
   - Coasts: the start speed in speed mode, then bridge off as now.
   - Fits: the raw values, as now (the accumulators do not change).
4. **Loop time.** Today the stage 2 loop end max is 46.7 µs (board 1) and 48.6 µs (board 2), the FOC servo 45.9 µs, of 50 µs. The servo work stays in the servo loop on core 1 (user, 2026-12-01: do not move servo work to core 0). The module must be designed for the loop time from the start: count the operations of each part, and measure the loop end of each step. If a part does not fit, a split of that work over N loops is possible, but discuss it with the user first. A weaker overrun check is not an option.
5. **Regression of stage 2:** sim scenarios 06 and 08, then `id_dyn` and repeated `id_ramps` on both boards. Compare with `foc-servo.md` 8.4: board 1 ramps J 38.7–39.5 g·cm² (band 6.2 rev/s), board 2 41.9 g·cm².
6. **After the initial calibration** (later step, define first): the parameter updates through the model, for example the J estimate of the FOC servo and the R tracking of `servo-motor-model.md`.

## 1.1 Step 1 status (2026-12-01)

New module `firmware_rpico/src/smol_ctl.c` / `.h`. The FOC servo (`smol_foc.c`) uses it. Stage 2 does not use it yet.

- Module, core 1: `smol_ctl_enc_update`, `smol_ctl_kf_init`, `smol_ctl_measure` (terminal currents, Clarke, skew, Park, Kalman update), `smol_ctl_det_y`, `smol_ctl_control` (LQR law: current or motion, decoupling, |u| limit, output, Kalman prediction), `smol_ctl_out_uv`.
- Module, core 0: `smol_ctl_prepare` (terminals, timing, ripple model, |u| limit, LQG design, feedforward), `smol_ctl_reset`, `smol_ctl_j_est`, `smol_ctl_sin_init`.
- One copy of the parameters, gains and state (`smol_ctl_k`, `smol_ctl_g`, `smol_ctl_s`): only one user at a time (CONTROL or MOTOR_ID).
- LQG tuning: `smol_ctl_cfg_t`, defaults `SMOL_CTL_CFG_DEFAULT`. `foc_set` and `foc_param` are the same as before.
- The FOC servo keeps the mode logic: settle and baseline, setpoints, trajectory, motion queue, feedforward selection (friction not in the torque mode), faults, windows, trace.

Checks:

| Check | Result |
|---|---|
| Sim scenario 08 (3-phase, 42BLF01) | log identical to the log before the change |
| Sim, 2-phase FOC scenario (17HS16: id_spin, id_dyn, moves, speed 2 rev/s) | log identical |
| `check_core1_ram.py` | no flash references |
| Core 1 code size of the FOC path | step 4600 bytes before, now step + module approx. 4690 bytes |
| Loop time | see the board test below. 4 more calls per loop (`smol_ctl_control` saves d8–d15), approx. 68 more instructions in the FOC path. |

Board test (2026-12-01, one board powered, logs `board1-ctl-ab-2026-12-01.log`, `board2-ctl-ab-2026-12-01.log`). For each firmware: flash, calibration (`id_dyn`, board 2 also the start values and `id_spin`), `loop_end_delay 0` (statistics reset), then the FOC servo only: hold, `foc_move 1`, `foc_move -3`, speeds, then `loop_end_delay`.

| Board | Firmware | Ramps J (g·cm²) | FOC result | Loop end mean / max (µs) |
|---|---|---|---|---|
| 2 | before (new.uf2) | 41.53 | pass (moves, ±20 rev/s) | 44.07 / 46.04 |
| 2 | module (ctl1.uf2) | 41.80 | pass (moves, ±20 rev/s) | 44.76 / 46.77 |
| 1 | before (new.uf2) | 55.20 (sd of one ramp 28.8) | pass (moves, 2 rev/s) | 43.10 / 45.10 |
| 1 | module, run 1 | 42.87 | fault on `foc_move 1`: speed 51.5 rad/s | – |
| 1 | module, run 2 | 38.98 | pass | 43.87 / 45.73 |
| 1 | module, run 3 | 41.98 | fault on `foc_move 1`: speed 51.2 rad/s | – |

- Loop time: +0.7 µs mean and max on board 2, +0.6–0.8 µs on board 1. More than the estimate.
- Board 1 fault: the firmware before the change had the same fault on `foc_move 1` two times on the same day (`board1-fig12-2026-12-01.log`: 75.6 and 50.8 rad/s, J_0 59.1). It passed two times (J_0 39.75 and 55.2). Thus the fault is not only in the module firmware. The sim logs are identical. Cause not known. A possible difference on the board: the compiler can contract other a·b + c into FMA instructions after the change (the sim on the host has no FMA), thus small numeric differences.

## 2. J during the speed tests: implications

| Item | J fixed (J_0 from the last result, δ = 0) | J estimate on (δ state, as the FOC servo) |
|---|---|---|
| Ramps feedforward | Error = J_0 error. The board 1 ramps at 6.5 rev/s depend on it (2026-12-01: slope −0.64 of the result against J_0, results alternate 36.8–49.6 g·cm²). | The feedforward error gets smaller while δ converges. The ramps give much J information (40 ramps at approx. 1600 rev/s²), thus δ converges in a few ramps. The start value dependence then mostly goes away. |
| Stability | The LQR is designed at J_0. Model (`lqg_proto.py`, `foc-servo.md`): stable for J ×0.7…1.4. The board 1 runaway of 2026-12-01 had J_0 59.1 against approx. 40–46 g·cm² (×1.3–1.5). Thus a bad J_0 can make a speed test unstable. | The law scales the gains with Ĵ / J_0, so a converged δ keeps the J_0 design. But δ can also go the wrong way (limits −0.75…3), for example if the load state i_l and δ trade (`foc-servo.md`: with kf_t 1, kf_l 5 no J information). |
| Speed levels (a_ref = 0) | No difference. | No J information, P33 grows to its limit. No effect on the levels. |
| J pulses | Current mode: no mechanical filter in both cases (J is not known yet). | Same. |
| Fit results | Raw fit, no dependence on the filter. The closed-loop path is fixed for one run. | Raw fit. The closed-loop path changes during the run (each ramp has a different feedforward). The filter J is a second value, a check against the ramps J. |
| Agreement with the decisions | "Raw values in the initial calibration": yes. | The filter J must not set the parameter in the initial calibration (only a check value). |
| Repeatability | Depends on J_0, thus on the run before (seen at 6.5 rev/s). | Less dependence on the start value, but the result depends on the filter tuning (kf_j, kf_l, kf_t). |

Proposal: J estimate on in the ramps, L_q ramps and torque map, with the filter J only as a check value (printed with the ramps J). The ramps J (raw fit) stays the result. Reason: it removes the start value dependence and the instability with a bad J_0. Open: one board test with both settings on the same day, after step 3.

## 1.2 Board 1 FOC fault on `foc_move 1`: the J estimate (2026-12-01)

Fault: "speed above the limit" (approx. 51 rad/s, w_trip 8 rev/s) during `foc_move 1` (v_max 2.5 rev/s, a_max 50 rev/s²). Old and new firmware, not each time. Logs: `board1-foc-fault-2026-12-01.log`, `board1-foc-jfix-2026-12-01.log`, `board1-foc-jtrace-2026-12-01.log`.

- Same calibration, 5 moves: 4 pass, 1 fault. Thus not a bad calibration value. The trace of the fault: a growing oscillation of the speed and the current at approx. 90–115 Hz, from the start of the move.
- All moves with the J estimate on have this oscillation (speed error 1–4 rad/s rms, position error 4–27 counts). The sim does not (0.5–0.6 rad/s, 1.6–2.6 counts, also with the board 1 friction of 16 mN·m).
- J estimate off (`foc_set j_adapt 0`), 6 moves: no fault, speed error 0.6–1.2 rad/s rms, position error 1.9–4.1 counts (near the sim).
- Trace with J / J_0 (new trace column, 6 moves, 2 faults): J / J_0 starts at 0.91–1.02. In the first 50 samples of the acceleration (10 ms) it drops to 0.46–0.67. At the end of the acceleration (a_ref 50 → 0 rev/s², approx. sample 250–300) it changes again: to 0.32–0.38 in the 2 faults, to 0.40–0.67 in the passes (0.40: speed error 3.4 rad/s rms).
- The ramps J of the same calibration is 47 g·cm² (J_0), thus J / J_0 should stay near 1.

Cause: the J estimate jumps at the steps of a_ref (start and end of the acceleration). The model uses the reference acceleration as the true acceleration in the J sensitivity (−a_ref / (1 + δ)). At a step of a_ref, the true acceleration follows only with the closed-loop delay, so the encoder innovation goes into δ. The start sd of δ is 1 (j_sd), thus the gain is large and one step moves δ by −0.3…−0.6. The law multiplies the motion gains by Ĵ / J_0 = 1 + δ. At 0.33–0.4 the loop is far below its design gain (the stable range of the J_0 design is J ×0.7…1.4), and it oscillates.

Possible fixes (not decided):
1. J sensitivity with the acceleration that the model expects (a_ref through the closed-loop response), not the step of a_ref.
2. A smaller start sd j_sd and random walk kf_j: smaller jumps, slower J learning.
3. The motion gains without the factor Ĵ / J_0 (Ĵ only in the acceleration feedforward): a J error then changes only the feedforward.
4. `j_adapt 0` as the default, with J_0 from the ramps.

This also applies to the plan proposal "J estimate on in the speed tests" (section 2): first fix the J estimate.

## 1.3 EKF form of the J sensitivity: sim test (2026-12-01)

**Correction (section 1.4):** these runs had no `id_cal`, thus no offset table, and the measured currents had errors of up to 17 mA. The J values of this table are not valid. Section 1.4 has the valid results.

Option `foc_set j_ekf 1` (`smol_ctl_cfg_t.j_ekf`, default 0): the J sensitivity uses the model acceleration α̂ = (k_t/Ĵ)·(ī_q − i_known − î_l), not a_ref. This is the derivative of the model (EKF form): ∂(dω/dt)/∂δ = −α̂/(1 + δ̂). Core 1: one select more. The model script `lqg_proto.py` does not exist any more (old scratchpad), thus the test is in the sim (the firmware code with the plant model).

Sim: 17HS16 (plant J 54 g·cm²), calibration (`id_spin`, `id_dyn`), then 12 moves to new positions (foc-servo.md 7.3), then one traced move of 1.18 rev. J estimate after the 12 moves and the traced move:

| Encoder noise (counts) | Friction tau_coulomb | Ramps J (J_0) | a_ref form: J (sd) | EKF form: J (sd) |
|---|---|---|---|---|
| 0 | 2 mN·m | 61.7 | 82.6 (21.0) | 79.1 (2.9) |
| 1 | 2 mN·m | 64.1 | 80.2 (21.0) | 81.6 (3.0) |
| 3 | 2 mN·m | 64.0 | 64.7 (21.0) | 79.6 (3.0) |
| 3 | 16 mN·m | 68.8 | 96.6 (21.5) | 73.6 (3.0) |

- Encoder noise: the EKF form gives the same J with 0, 1 and 3 counts. Thus the encoder noise does not cause a bias in the current code. The old finding (foc-servo.md 7.1: 114–129 g·cm² from the feedback on the encoder noise) does not apply to the current code.
- Both forms converge to approx. 80 g·cm² without noise, approx. 1.5 times the plant J. The ramps give 62–69 g·cm². Thus the sim stepper has a model difference that both forms see (not known: cogging, saliency, k_t). Open point, also for the ramps.
- The EKF form gets J information from all current changes, not only from a_ref: sd 3 g·cm² after 12 moves, against 21 g·cm² with the a_ref form. If the effective J of the sim is not 80, this sd is too small.
- Friction 16 mN·m: the a_ref form goes to 96.6 g·cm² (1.4 J_0), the EKF form to 73.6 g·cm².
- Edges of a_ref: in the sim, J / J_0 changes by only approx. 0.02 at the steps of a_ref (both forms), and the speed error is 0.6–0.8 rad/s rms. The board 1 jumps (0.3–0.6) do not occur in the sim. Thus only a board test can show whether the EKF form removes them.

## 1.4 Sim J: the cause of the J error, and the valid form test (2026-12-01)

**Cause of the J error in the sim (section 1.3):** the scenarios had no `id_cal`. The sim sense model (`sense_mode 1`) has offsets that depend on the duty, and without the offset table the firmware does not correct them. At speed, the duties change with the electrical angle, thus the offset gives a DC error in the dq currents that changes with the speed. Test: plant without cogging, l_2 and friction, true i_q approx. 0 at constant speed (`plant_iq`):

| Speed (rev/s) | +1 | +2 | +4 | +6 | −2 | −6 |
|---|---|---|---|---|---|---|
| i_d, i_q error without `id_cal` (mA) | +5.0, −7.7 | +8.0, −15.6 | +4.2, −2.0 | −2.9, +13.2 | −8.6, +14.7 | +1.3, −13.9 |
| i_d, i_q error with `id_cal` (mA) | −0.0, +1.4 | +0.2, +1.6 | −1.4, +1.8 | +0.3, +1.9 | +0.1, −1.7 | +1.4, −2.7 |

- The firmware options `pwm_rip`, `skew`, `i_delay` and the encoder sampling (`mag_sample_us 0`) do not change this error. `sense_mode 0` (ideal) breaks the stage 2 calibration (J pulses sd above the limit).
- Stage 2 with `id_cal` (plant J 54 g·cm²): ramps 50.2 (up 50.3, down 50.2), J pulses 53.1. Without `id_cal`: ramps 64.4 (up 58.6, down 70.2), J pulses 58.1.
- Scenario 08 and the other FOC scenarios have no `id_cal`. Their J values have this error.

**Form test with `id_cal`** (17HS16, 12 moves, J after the moves):

| Plant | Encoder noise | Ramps J | a_ref form: J (sd) | EKF form: J (sd) |
|---|---|---|---|---|
| no cogging, l_2, friction | 0 | 50.2 | 57.5 (20.1) | 142.6 (8.8) |
| no cogging, l_2, friction | 3 counts | 51.1 | 54.0 (20.2) | 111.2 (4.3) |
| default, tau_coulomb 16 mN·m (board 1) | 3 counts | 55.6 | 35.4 (31.0), then fault "speed above the limit (51.2)" | 125.3 (4.2) |
| default (cogging 10 mN·m, 2 mN·m friction) | 3 counts | – | stage 2 settle failed ("the rotor did not stop") | – |

- **a_ref form:** correct in the sim without friction (54.0 for 54). With the board 1 friction it has the board fault: J too low, then a speed trip at 51 rad/s.
- **EKF form:** J 2–2.6 times too high, with a sd that is much too small. The bias is larger without encoder noise (142.6) than with noise (111.2). Thus the encoder noise is not the cause (foc-servo.md 7.1 says that it is: not correct). Cause not known. Not usable in this form.

**Traced move with 16 mN·m friction** (sim, `foc_pos 1`, a_ref edges: start, sample 250):
- a_ref form: J / J_0 1.01 → 0.86 (2 ms) → 0.70 (5 ms) → 0.68, then 0.65–0.69 at the end of the acceleration. Same as board 1 (0.46–0.67 in 10 ms).
- EKF form: J / J_0 is at the limit 4.0 already at the hold before the move.

**Mechanism (a_ref form, with friction):** at the move start, the Coulomb friction of the plant changes from the static value to −sign(ω) tau_c. The model has the friction only in the feedforward i_known on w_ref (full value at 0.05 rev/s). This friction difference starts at the same time as the a_ref step, thus the filter puts it into δ. Without friction the a_ref form is correct.

## 1.5 Friction on the estimated speed in the filter: sim test (2026-12-01)

Option `foc_set fric_w 1` (`smol_ctl_cfg_t.fric_w`, default 0). The mechanical filter uses the friction at the estimated speed ω̂: i_model = i_det + drag(ω̂), in all laws. The motion law keeps the friction feedforward on w_ref. drag(ω) = drag_c·clamp(ω / drag_ws, ±1) + drag_b·ω, drag_ws = 0.05 rev/s. The F matrix has the speed term: d(ω+)/dω = 1 − T·(k_t/Ĵ)·d(drag)/dω (approx. 0.5 in the linear range for board 1), θ row T + T/2 times the same term.

Code change: the friction calculation moved from `smol_foc.c` into `smol_ctl_control` (argument `i_det`: the detent and ripple feedforward only). `fric_w` off gives the same model. In the sim, the new F rows with the factor 1 change the rounding, thus the runs diverge a little (scenario 08: J 74.6 → 74.3 g·cm², i_q −5.8 → −5.4 mA). With the old rows the logs are identical. Firmware: build OK, core 1 RAM check OK. Loop time not measured (no board test).

Sim: 17HS16 (plant J 54 g·cm²), `id_cal`, calibration, 12 moves, encoder noise 3 counts. J after the 12 moves (sd):

| Plant | a_ref form, friction on w_ref (old) | a_ref form, `fric_w 1` | EKF form, `fric_w 1` |
|---|---|---|---|
| no cogging, l_2, friction | 54.1 (20.2) | 54.1 (20.2) | 108.4 (4.3) |
| default, tau_coulomb 16 mN·m (board 1), ramps 55.6 | fault on the first move (51.6 rad/s) | 82.3, 78.0, 77.1, 78.6 (22.1), no fault | 71.6 … 64.9 (2.9), no fault |

Traced move with 16 mN·m (`foc_pos 1`, J / J_0, speed error rms):

| Time | old: J / J_0 | old: speed error | `fric_w 1`: J / J_0 | `fric_w 1`: speed error |
|---|---|---|---|---|
| 0–5 ms | 0.86 (min 0.69) | 0.61 rad/s | 1.12 (max 1.31) | 0.22 rad/s |
| 5–20 ms | 0.68 | 1.1–1.3 rad/s | 1.32 | 0.73–0.75 rad/s |
| cruise (60–307 ms) | 0.67 | 1.0–1.1 rad/s | 1.25 | 0.6–0.7 rad/s |

- `fric_w` removes the J drop at the move start and the fault. The speed error is smaller (approx. 0.6 of the old value).
- Without plant friction, `fric_w` does not change J (54.1).
- With the board 1 friction, J is too high: 78 g·cm² (1.4 times the plant). The law multiplies the motion gains by Ĵ / J_0. Thus the loop gain is approx. 1.25–1.45 times the design, near the edge of the stable range (section 1.2: J ×0.7…1.4).
- The EKF form with `fric_w` still has the bias without friction (108 for 54). Not usable.

**Mechanism of the J error with `fric_w`:** J / J_0 changes in steps at stick and breakaway events, not during the smooth acceleration. Trace: at 2.4 ms the rotor breaks away (ω̂ 0.14 → 0.66 rad/s) and J / J_0 goes 1.04 → 1.25. At 5.4 ms the rotor sticks (ω̂ 1.95 → 0.64 rad/s at w_ref 1.72 rad/s) and J / J_0 goes 1.29 → 1.37. The plant friction is static at ω = 0 and a sign step at ω ≠ 0. The filter model is a ramp over 0.05 rev/s. At these events the two do not agree. The old form has the same problem with the opposite sign: its friction follows w_ref, and the rotor is behind w_ref at the start.

**The J signal is small:** the acceleration current at a_max 50 rev/s² is J·a / k_t = 54e-7 · 314 / 0.225 = 7.5 mA. The friction current is 76 mA. Thus a friction model error of 1 mA during the acceleration gives a J error of approx. 13%. The filter sd after 12 moves is 20–22 g·cm² (approx. 40% of J).

**Speed gate test (removed):** no J sensitivity below an estimated speed `j_wmin`. 0.5 rev/s with `fric_w`: no friction 38.0, 16 mN·m 91.4. 0.5 rev/s with the old friction: no friction 38.4, 16 mN·m 87.8 (no fault). 1 rev/s with `fric_w`: no friction 47.8, 16 mN·m 61.3. The gate also changes J without friction, thus it is not a fix. The code is removed.

Possible next steps (not decided):
1. `fric_w 1` with a smaller j_sd and kf_j (fix 2 of section 1.2): no fault, and smaller J errors per event.
2. A stick model in the filter near ω = 0 (static friction: the load takes the torque up to tau_c), so that the breakaway is in the model.
3. J only from the calibration (`j_adapt 0`) for moves where J·a / k_t is much smaller than the friction current.
4. Board 1 test of `fric_w 1` (ask first).

## 1.6 J estimate from speed steps between 2 and 4 rev/s: sim test (2026-12-01)

Question: does the J estimate become correct if the accelerations occur only at speed (no stop, no breakaway, no sign change of the friction)?

Sim: 17HS16 (plant J 54 g·cm²), `id_cal`, calibration, encoder noise 3 counts, `foc_set v_max 5`. Sequence: hold, `foc_speed 2` (from rest), 12 cycles `foc_speed 4` / `foc_speed 2` (300 ms each, a_max 50 rev/s², 40 ms acceleration, 24 steps), one traced step 2 → 4, step 4 → 2, `foc_speed 0`. J estimate (g·cm²) at each `foc_status`:

| Plant | Form | Hold | After 0 → 2 | After 8, 16, 24 steps | After the traced step, 4 → 2 | After the stop |
|---|---|---|---|---|---|---|
| no cogging, l_2, friction | a_ref, old friction | 51.6 | 60.1 | 54.5, 57.1, 55.5 | 55.3, 56.7 | 56.3 |
| no cogging, l_2, friction | a_ref, `fric_w 1` | 51.6 | 60.5 | 55.7, 58.5, 56.7 | 56.7, 58.0 | 57.6 |
| 16 mN·m (board 1) | a_ref, old friction | 56.1 | **37.6** | 40.1, 44.2, 46.4 | 48.0, 47.9 | 47.2 |
| 16 mN·m (board 1) | a_ref, `fric_w 1` | 56.7 | **67.5** | 66.0, 60.5, 54.5 | 55.2, 55.2 | 54.0 |
| no cogging, l_2, friction | EKF, `fric_w` 0 / 1 | 114 / 109 | 131 / 128 | 146–152 | 152 | 153 / 152 |
| 16 mN·m (board 1) | EKF, `fric_w` 0 / 1 | 221 / 67 | 58 / 58 | 58–61 | 60–61 | 61 / 60 |

sd of the a_ref form: 20–25 g·cm² after the steps. sd of the EKF form: 2 g·cm² (friction) and 10 g·cm² (no friction). No faults.

Traced step 2 → 4 rev/s (a_ref form): J / J_0 changes by only 0.00–0.03 during the step (old friction 0.83 → 0.86, `fric_w` 0.98 → 0.99, no friction 1.09 → 1.08).

- **The accelerations at speed do not bias J.** With 16 mN·m and `fric_w`, J goes from 67.5 to 54–55 g·cm² for the plant 54 (stage 2 ramps 55.6). Without friction, J stays at 55–58.
- **The bias comes from the start from rest.** The single acceleration 0 → 2 rev/s moves J to 37.6 (old friction) or 67.5 (`fric_w`). This agrees with the stick and breakaway mechanism (section 1.5).
- **One step at speed gives little J information:** J / J_0 changes by approx. 0.01–0.03 for each step. Thus a J error from one start from rest needs many steps at speed to go away: old friction 37.6 → 47.2 after 26 steps.
- **EKF form:** with friction it gives 58–61 g·cm² (sd 2) at speed. Without cogging, l_2 and friction it gives 152 (J / J_0 2.98). Thus the bias of the EKF form depends on the plant, and it is not from friction or from the start from rest. Cause not known.

Consequence: J adaptation must use only the acceleration segments that start and end at speed with the same sign. In segments that start or end at rest, the J sensitivity must be off. The speed gate on ω̂ (section 1.5) did not do this: it switched off only the low-speed part of a segment, and J was wrong also without friction. A possible cause (not checked): in the switched-off part, the speed error from the J error goes into i_l. A gate must therefore act on whole segments of the reference profile (known in advance), not on ω̂. Not tested.

## 1.7 Load random walk that is larger near zero speed: sim test (2026-12-01)

Idea: the filter takes J information from the breakaway and stick events because the model gives them no uncertainty. i_l, with kf_l 0.3 A/√s, can change by only approx. 9.5 mA (1 sd) in 1 ms. The friction step is up to 76 mA in approx. 1 ms. Near zero speed the friction torque can be anywhere between −tau_c and +tau_c, so the load random walk must be large there.

Option (`smol_ctl_cfg_t`, default off): `foc_set kf_lz <A/√s>` and `foc_set lz_w <rev/s>` (default 0.25). The i_l noise per loop is q_l + q_lz / (1 + (ω̂ / ω_lz)⁴), with q_lz = kf_lz²·T. The weight is 1 at rest, 0.5 at lz_w and approx. 1/4000 at 8·lz_w. Cost on core 1: one division and some multiplications. With kf_lz 0, the sim logs are identical (scenario 08, 2-phase FOC). Firmware build and core 1 RAM check OK. Loop time not measured.

Sim: 17HS16 (plant J 54 g·cm²), `id_cal`, calibration, encoder noise 3 counts, `fric_w 1` (except where noted). J (g·cm²) after 4, 8 and 12 moves, and after the traced move:

| Plant | kf_lz 0 | kf_lz 1 | kf_lz 3 | kf_lz 10 |
|---|---|---|---|---|
| no cogging, l_2, friction | 55.2, 55.2, 54.6, 54.1 | 52.8, 53.4, 53.2, 51.9 | 50.7, 53.0, 54.2, 52.6 | 46.4, 50.3, 52.8, 51.1 |
| 16 mN·m (board 1) | 82.3, 78.0, 77.1, 78.6 | 64.0, 64.1, 69.0, 68.3 | 63.2, 62.2, 67.0, 68.7 | 68.4, 67.6, 72.1, 72.6 |
| 16 mN·m, old friction (`fric_w 0`) | fault on the first move | – | 63.5, 64.8, 68.8, 69.0, no fault | – |

5 noise seeds (`fric_w 1`, J after the traced move): 16 mN·m, kf_lz 0: 78.6, 84.2, 82.1, 52.0, 80.2 (mean 75.4). 16 mN·m, kf_lz 1: 68.3, 69.1, 68.7, 58.3, 51.6 (mean 63.2, sd 7.9). No friction, kf_lz 1: 51.9, 57.3, 52.1, 60.1, 46.7 (mean 53.6).

Speed steps 2 ↔ 4 rev/s (section 1.6), 16 mN·m, J after the start 0 → 2 rev/s: kf_lz 0: 67.5. kf_lz 1, 3, 10: 56.8, 55.5, 54.9. After 24 steps: 51–54 for all kf_lz. Without friction: 52–58 for all kf_lz.

Traced move `foc_pos 1`, 16 mN·m, J / J_0 at 0, 2, 5, 10, 300 ms:
- old friction, kf_lz 0: 1.01, 0.86, 0.70, 0.68, 0.67.
- old friction, kf_lz 3: 1.02, 1.02, 1.02, 1.02, 0.98.
- `fric_w`, kf_lz 0: 1.02, 0.99, 1.29, 1.33, 1.25.
- `fric_w`, kf_lz 1: 1.02, 1.00, 1.06, 1.06, 1.02.
- `fric_w`, kf_lz 3: 1.02, 1.03, 1.04, 1.04, 0.99.
- A trace of one whole move (8 loops per sample, with the stop) after the 12 moves: J / J_0 changes by only ±0.03 in all phases, also at the stop.

Cost (16 mN·m, `fric_w 1`):

| kf_lz | Hold: e_x rms, mean of 4 windows (counts) | Hold: e_x max (counts) | Speed error rms 0–5 ms of the move (rad/s) |
|---|---|---|---|
| 0 | 0.65 | 2.0 | 0.22 |
| 1 | 0.83 | 3.0 | 0.46 |
| 3 | 1.88 | 7.6 | 0.87 |
| 10 | 3.88 | 14.5 | 2.07 |

Without friction the hold is worse at all kf_lz (1.74, 2.58, 3.73 counts rms for 0, 3, 10), because then nothing holds the rotor except the loop.

Results:
- **The start event no longer moves J.** With kf_lz ≥ 1, J / J_0 stays within 1.00–1.06 at the move start (before: 0.68 or 1.29). The old friction form has no fault with kf_lz 3.
- **The speed steps are correct from the first start** (55–57 for 54).
- **Without friction, J does not change** (mean 53.6 over 5 seeds).
- **The moves with 16 mN·m still read high:** mean 63.2 over 5 seeds (+17%, sd of the mean approx. 3.5), against 75.4 (+40%) with kf_lz 0. A larger kf_lz (3, 10) does not make it smaller. The traced moves change J only a little, thus this rest builds up slowly over many moves. Cause not known.
- **The hold gets worse with kf_lz**, because i_l follows the encoder noise faster at rest. kf_lz 1 costs approx. +30% hold error (0.65 → 0.83 counts rms). kf_lz 3 and 10 are too expensive.

Recommendation: kf_lz 1 with `fric_w 1` as the best setting so far. The remaining +17% J error is within the stable range (section 1.2: J ×0.7…1.4). Open: the cause of the remaining J error in point-to-point moves, and a board test (ask first).

## 1.8 Board 1 test of `fric_w` and `kf_lz` (2026-12-01)

Log: `board1-foc-fricw-2026-12-01.log`. Board 2 port off during the test, on again after it (board 2 came back after 1 s). Calibration: J pulses 45.7 g·cm², ramps 42.1 g·cm² (J_0), friction tau_c 16.3 mN·m (96.5 mA at 1.16 rev/s, 106.5 mA at 4.65 rev/s). Each run: `foc_set v_max 5`, `foc_start`, traced `foc_move 1`, 8 `foc_pos` moves (the sim sequence), `foc_speed 2`, 4 steps 4 ↔ 2 rev/s, `foc_speed 0`. 3 rounds of 3 configurations: A (old: `fric_w 0`, `kf_lz 0`), B (`fric_w 1`, `kf_lz 1`), C (`fric_w 1`, `kf_lz 0`). After a fault the FOC is off, so the remaining commands of that run do nothing.

| Config | Faults | Hold: e_x rms (counts) | J / J_0 at 0, 2, 5, 10 ms of the traced move | J estimates in the run (g·cm²) |
|---|---|---|---|---|
| A old | 2 of 3 runs (traced move in r1, first `foc_pos` in r3) | 0.94–1.03 | 0.98 0.82 0.57 0.59 / 1.01 0.80 0.62 0.64 / 0.93 0.82 0.54 0.51 | 30–43 |
| B `fric_w` + `kf_lz 1` | 2 of 3 runs (3rd and 4th `foc_pos`) | **18.6–24.8** (offset ±20–26 counts) | 0.98 0.89 0.98 0.98 / 1.06 1.60 1.10 1.10 / 1.08 1.25 1.11 1.11 | 37–65 |
| C `fric_w` | **0 of 3 runs** | 0.37–0.89 | 1.18 0.82 0.46 0.49 / 1.00 0.87 0.39 0.54 / 1.20 1.09 0.92 0.92 | 42–71 |

**B (`kf_lz 1`): the hold fails on the board.** At each hold the rotor stands at a steady offset of 20–26 counts from the target (e_x mean ±20–25, rms 21–26 counts), with i_ref up to ±200 mA and a window mean ω̂ of ±0.1–0.19 rev/s. The speed error at the move start is 2.5–2.8 rad/s rms (A and C: 0.3–1.8). The sim showed only 0.65 → 0.83 counts rms. A possible cause (not checked): at rest the fast i_l follows i_q, and the law adds î_l to i_ref. Then the load estimate cancels the position feedback, and the static friction and the detent torque hold the rotor at an offset. Thus `kf_lz` in this form is not usable.

**C (`fric_w` only): no fault in 3 runs** (24 position moves, speed steps), and the best hold (0.37–0.89 counts rms). But J / J_0 still drops at the move start in 2 of 3 runs (0.39–0.49 at 5 ms). This is different from the sim, where `fric_w` moved J / J_0 up (1.29). The J estimates (42–71 g·cm²) have a large spread. 3 runs are not enough to show that `fric_w` removes the fault: earlier runs with the old code had 1 fault in 5 and 2 in 6.

**A (old):** 2 faults in 3 runs, the same J drop as before (section 1.2).

Open:
- Why the board J / J_0 drops at the move start also with `fric_w` (sim: it rises). The board friction is larger than in the sim (96.5 mA against 76 mA) and can have a Stribeck part (more friction at zero speed). Sim test with `tau_stribeck` not done.
- Why `kf_lz` fails at hold on the board and not in the sim.
- More runs of C for a fault rate.

## 1.9 Sim reproduction of the board 1 results (2026-12-01)

The board 1 sequence of section 1.8 in the sim (scenario `h<A|B|C>.scn`: calibration, traced `foc_move 1`, 8 `foc_pos`, speed steps). Plants, all with tau_coulomb 16 mN·m and encoder noise 3 counts:
- p0: the 17HS16 sim plant (J 54 g·cm², psi 4.5 mWb).
- p1: board-like: J 44 g·cm² (board: J pulses 45.7, ramps 42.1), psi 3.97 mWb (board calibration).
- p2: p1 with Stribeck friction 5 mN·m (w_stribeck 0.5 rad/s).
- p3: p1 with Stribeck 10 mN·m: the calibration fails ("the rotor did not stop"), not usable.

p1 and p2: 4 seeds each. Runs with the fault "the rotor does not stop (start)" at `foc_start` (p2, seed 23, all configs) are not counted.

| Plant | Config | Faults | J / J_0 at 5 ms of the traced move | Hold e_x rms (counts) |
|---|---|---|---|---|
| p0 | A old | 1 of 1 | 0.70 | 2.5 |
| p0 | B `fric_w` + `kf_lz 1` | 0 of 1 | 1.06 | 0.95 |
| p0 | C `fric_w` | 0 of 1 | 1.29 | 0.73 |
| p1 | A | 2 of 4 | 0.99, 0.85, 0.45, 0.49 | 1.7–3.8 |
| p1 | B | 0 of 4 | 1.01, 1.02, 0.84, 0.87 | 0.72–0.84 |
| p1 | C | 2 of 4 | 1.01, 0.31, 0.29, 0.40 | 0.59–0.84 |
| p2 | A | 1 of 3 | 0.86, 1.01, 0.49 | 1.6–1.8 |
| p2 | B | 0 of 3 | 0.92, 1.03, 1.06 | 0.80–0.93 |
| p2 | C | 3 of 3 | 1.22, 0.25, 0.38 | 0.57–1.77 |
| board 1 | A | 2 of 3 | 0.57, 0.62, 0.54 | 0.94–1.03 |
| board 1 | B | 2 of 3 | 0.98, 1.10, 1.11 | **18.6–24.8** |
| board 1 | C | 0 of 3 | 0.46, 0.39, 0.92 | 0.37–0.89 |

Results:
- **The board-like plant reproduces the J drop of A and C.** With `fric_w` (C), J / J_0 drops to 0.29–0.40 at 5 ms in 3 of 4 runs (board: 0.39–0.46 in 2 of 3). With the 17HS16 sim plant (p0), it rose (1.29). Thus the sign of the `fric_w` J error depends on the plant parameters, and the p0 result of section 1.5 does not apply to board 1.
- **Faults:** C faults in the sim (2 of 4, p2: 3 of 3) but not on the board (0 of 3). With 3 board runs this difference is not significant.
- **B is the only config without a J drop and without faults in the sim** (0 of 7 runs, J / J_0 0.84–1.06 at 5 ms), with a normal hold (0.72–0.93 counts).
- **The B hold failure of the board is not reproduced.** Board B at hold: steady offset 20–26 counts, mean ω̂ ±0.1–0.19 rev/s while the rotor stands still, load estimate −70…+59 mA. Tests that did not trigger it in the sim (p1 and p2, B): load pulses at hold of ±30, ±60 and +100 mN·m for 30 ms. Encoder noise 5 or 8 counts (set after the calibration): `foc_start` stops with "the rotor does not stop (start)", thus the board noise is lower than this.

Open: the mechanism of the board B hold state. It needs board data at hold with B (a trace at hold, `foc_trace 4 now`), or a model difference that the sim does not have (encoder, detent model error, current sense at rest). A board test needs approval.

## 1.10 Board 1 hold trace with `fric_w 1` and `kf_lz 1` (2026-12-01)

Log: `board1-foc-hold-2026-12-01.log`. Plot: `board1-hold-kf_lz-limit-cycle-2026-12-01.png` (run 1, B, 1 loop per sample). Board 2 off during the test, back after 1 s. Same firmware as section 1.8, new calibration. Runs: B, C, B. Each run: `foc_start`, `foc_trace 8 now` (614 ms from the start), `foc_trace 1 now` (77 ms at hold), `foc_move 1`, `foc_trace 2 now` (hold after the move). Trace columns: x_ref, the estimate θ̂ (not the encoder value), ω̂, i_ref, i_q, J / J_0.

| Run | θ̂ − x_ref (counts) | ω̂ (rad/s) | i_ref sd (mA) | Result |
|---|---|---|---|---|
| 1 B | mean −21…−25, sd 6–10 | mean +0.80…+0.90, spikes to +9 | 148–185 | limit cycle, no fault |
| 2 C | mean 0.0, sd 0.33–0.37 | mean 0.00, sd 0.02–0.03 | 7–10 | good hold, then fault "speed above the limit" during `foc_move 1` |
| 3 B | mean +19…+22, sd 6–9 | mean −0.85…−0.99, spikes to −11 | 161–220 | limit cycle, then fault during `foc_move 1` |

**The B hold is a stick-slip limit cycle at approx. 185 Hz** (period approx. 5.4 ms), not a steady offset. In each cycle: the rotor slips approx. 18 counts toward the target in < 1 ms (ω̂ spike of 4–7 rad/s, i_ref ±200–350 mA). Then θ̂ goes back by approx. 18 counts in approx. 4 ms (approx. −1.7 rad/s), **while ω̂ stays at approx. +0.3 rad/s** (just above drag_ws = 0.31 rad/s). The status means (e_x 20–25 counts, ω̂ ±0.1–0.2 rev/s) are the means of this cycle. The sign of the offset and of the spikes changes from run to run.

**Mechanism (from the trace; the model analysis is not done):** with `fric_w`, the filter model has the friction drag(ω̂) with a slope of drag_c / drag_ws = approx. 0.26 A per rad/s for |ω̂| < 0.31 rad/s. In this zone the model term d(ω+)/dω is approx. 1 − 0.73 = 0.27 per loop. Thus the model pulls ω̂ in each loop to the speed where drag(ω̂) = i_q − î_l, and this is stronger than the encoder correction. ω̂ then shows the torque balance of the model, not the motion: in the trace it stays at +0.3 rad/s while θ̂ goes back at −1.7 rad/s. With the slow i_l (C), î_l keeps this balance at ω̂ ≈ 0, and the hold is very good (sd 0.33 counts, ω̂ sd 0.02 rad/s). With the fast i_l near zero speed (B), î_l can move the balance point to the edge of the zone. Then the speed feedback of the LQR acts on a wrong ω̂, and the static friction of the rotor gives the stick-slip cycle.

Conclusion: the friction slope in the filter model (`fric_w`) and the fast load near zero (`kf_lz`) must not be used together. The static friction is not a function of ω. At rest it is an unknown load, and that is what `kf_lz` models. A possible next form: the friction on w_ref as before (`fric_w 0`) with `kf_lz` (sim p0: no fault, J / J_0 1.02 at the move start, section 1.7). Not tested with the board-like plant, and not on the board.

C faults: 1 of 4 board runs in total (sections 1.8 and 1.10).

## 1.11 Stick state in the mechanical filter: implementation and sim test (2026-12-01)

Option `foc_set stick 1` (`smol_ctl_cfg_t.stick`, default off, needs `drag_ff`), with `stick_k` (default 1.0) and `stick_y` (default 4 counts). Code: `_kf_predict` and `_kf_update` in `smol_ctl.c`. The law is not changed (friction feedforward on w_ref, î_l in i_ref).
- **Slip state:** filter friction drag_c·sign(ω̂) + drag_b·ω̂, F term d(ω+)/dω = 1 − T·(k_t/Ĵ)·drag_b. No linear zone: the friction slope that held ω̂ on the board (section 1.10) is not in the model.
- **Stop:** if the friction would reverse ω̂ in this loop and the net current |ī_q − i_det − î_l| ≤ i_s = stick_k·drag_c: stick state.
- **Stick state:** ω = 0, θ does not change, no acceleration and no J information. F rows θ [1, 0, 0, 0], ω [0, 0, 0, 0]. No torque noise on θ. P02 = P03 = 0: î_l and δ get no update from the encoder (the static friction takes any load, thus the encoder has no load information, and î_l does not wind up against the static friction).
- **Breakaway:** net current > i_s: slip state from ω = 0, with the friction against the net current. Or: the innovation, filtered with a factor of 0.1 per loop, exceeds stick_y: slip state, P11 = start value (1 rad²/s²).
- Status: `foc: stick state: <stick|slip>, <n> entries, <t> s in the stick state` after `foc: J estimate`. Trace column 6: J / J_0, negative in the stick state.
- With `stick 0` the sim logs are identical (scenario 08, 2-phase FOC). Firmware build and core 1 RAM check OK. Loop time not measured.

Sim: the board-like plants of section 1.9 (p1: J 44 g·cm², psi 3.97 mWb, 16 mN·m. p2: p1 with Stribeck 5 mN·m), the board sequence (`hS.scn`: stick_k 1.0, `hT.scn`: stick_k 1.3), 4 seeds. Seed 23 of p2 stops at `foc_start` ("the rotor does not stop (start)") in all configs, not counted.

| Plant | Config | Faults | \|J / J_0\| at 0, 2, 5, 10 ms | J in the run (g·cm²) | Hold: e_x mean (abs), rms (counts) |
|---|---|---|---|---|---|
| p1 | A old (section 1.9) | 2 of 4 | down to 0.45–0.49 | 33–48 | 0.1–0.8, 1.7–3.8 |
| p1 | C `fric_w` (section 1.9) | 2 of 4 | down to 0.29–0.40 | 17–72 | 0.2–0.6, 0.6–0.8 |
| p1 | stick, k 1.0 | **0 of 4** | 0.91–1.01 | 37–54 | 1.9–4.2, 1.9–4.2 |
| p1 | stick, k 1.3 | **0 of 4** | 1.00–1.01 | 40–55 | 1.4–9.2, 1.4–9.2 |
| p2 | C `fric_w` (section 1.9) | 3 of 3 | down to 0.25–0.38 | – | – |
| p2 | stick, k 1.0 | **0 of 3** | 1.00–1.03 | 31–47 | 2.0–6.5, 2.0–6.5 |
| p2 | stick, k 1.3 | **0 of 3** | 1.00–1.02 | 33–45 | 1.9–7.9, 1.9–7.9 |

Stick entries (p1 seed 0, stick_k 1.0): 0 at the start hold, 9 in the traced move, approx. 35 for each of the 8 position moves, 0 in the 24 speed steps, 3 at the stop.

Results:
- **No faults** in 14 runs (A and C: 7 of 11 in the same plants). |J / J_0| stays at 0.91–1.03 at the move start: the start event is gone.
- **J:** 31–55 g·cm² for the plant 44 (−30 % … +25 %), no systematic direction.
- **Hold: a static offset of 1.4–9 counts** (rms ≈ |mean|, max up to 32 counts in 2 runs). C: 0.6–0.8 counts rms. In the stick state î_l does not change, thus there is no integral action at hold: the rotor stays where the LQR current (position and speed terms) is below i_s. This is the dead band of the static friction. C has a better hold because the slow î_l (the fric_w slope gives î_l an encoder path at rest) works as a slow integrator.
- **Many state changes at hold** (approx. 35 entries for each position move). Not analysed: slip by the innovation limit (encoder noise) or by the net current near i_s.
- The speed error in the first 5 ms is larger (0.4–3.6 rad/s rms, C: 0.2–1.0): the filter starts each move from the stick state with ω = 0 until the breakaway.

Open:
- Integral action at hold in the stick state (a slow î_l or a separate position integrator), for a hold without the dead band. Hunting risk (section 1.10): only slow.
- The state changes at hold.
- Board test (ask first).

## 1.12 Position error at hold with static friction (2026-12-01)

Requirement (user): no dead band, the position error at hold must be corrected, quickly, also when the static friction changes with the conditions (temperature, lubrication, wear).

**Hold integrator (implemented, not tested):** options `hold_ki` (A/s per count, default 0: off), `hold_tau` (ms, default 5), `hold_tol` (counts, default 0.5), only with `stick 1`. In the stick state i_h += T·hold_ki·e_x when |e_x| > hold_tol. In the slip state i_h decays with hold_tau. i_h adds to i_ref. Option off: sim logs identical, firmware build and core 1 RAM check OK.
Limits of this form: the time to the breakaway is i_s / (hold_ki·|e_x|), thus long for small errors (1 count, 80 mA, 2 A/s per count: 40 ms) and proportional to the static friction. The excess current at the breakaway (static minus Coulomb friction, plus the ramp during the detection delay) sets the step size. That changes with the friction, thus overshoot and slow hunting are possible.

**Methods in the literature** (Armstrong-Hélouvry, Dupont, Canudas de Wit 1994 survey: model-based feedforward (fixed, adaptive), and model-free: stiff PD, integral, dither, impulsive, dual mode control):
- Integral action: the standard cause of stick-slip hunting (Ohlsson and Åström 2001: limit cycles; Ruderman 2025: with Coulomb friction, slow convergence instead of a limit cycle). Slow for small errors.
- Dither: keeps the rotor near the slip state, adds current noise and heat at hold.
- Model-based or observer-based friction compensation (LuGre observers, adaptive Coulomb estimates): needs the static friction value or its adaptation, which takes time when the friction changes.
- **Pulse width / impulse control** (Yang and Tomizuka 1988, adaptive pulse width control. Hojjat and Higuchi 1991. Rathbun, Berg, Buffinton 2004. van Duin, Cook, Li, Alici 2007–2009: PID for the approach, impulses for the final positioning, impulse off at speed. Hakala, BYU: adaptive impulse control, up to 2 times faster settling than other adaptive pulse methods). A current pulse of a fixed height well above the largest static friction always breaks the rotor away, independent of the friction value. The pulse width sets the step. The step for each width is measured after each pulse (the rotor stops again), and the width law adapts. Each correction takes a few pulses of approx. 1 ms plus the stop time.
- Hägglund knocker (control valves): pulses in the direction of the control signal change, the same principle for slow process loops.

Assessment for this servo: the adaptive pulse method meets the requirement best. The breakaway does not depend on the friction value (pulse height with a margin), and the step model adapts with each pulse. The stick state of section 1.11 gives the switch: a pulse only in the stick state with |e_x| > tolerance, the LQG in the slip state. The detent torque of the stepper makes the step depend on the position. The adaptation includes this only on average.

## 1.13 Adaptive pulse correction at hold: implementation and first sim tests (2026-12-01, paused)

Status: **paused** (user, 2026-12-01: first the at-speed J estimate and the Kalman filter). The code is in `smol_ctl.c` (`_pulse`), but not in the build: `SMOL_CTL_PULSE 0`. `foc_set pulse 1` then has no effect. Options (`smol_ctl_cfg_t`): `pulse` (default 0), `pulse_k` (height = pulse_k·stick_k·drag_c, default 2), `pulse_tol` (counts, default 0.5), `pulse_ms` (settle time in the stick state, default 10 ms). Needs `stick 1`. With `pulse 0` the sim log is identical to the code before the change (0 diff lines, board-like plant p1).

Method: at hold (a_ref = 0, w_ref = 0), after pulse_ms in the stick state, if |e_x| > pulse_tol: a current pulse of the fixed height in the direction of e_x, then the known load current only until the filter is in the stick state again (coast), then the settle time. Width n (loops, the last loop with a fraction of the height) from the step model e = a·n². After each pulse the measured step (e_x before − e_x after the settle) corrects a (factor √(measured / model), limits 0.25…4 for each pulse). One a for each direction. Width at the limit (64 loops) and a step below 1/4 of the error: the height increases by 1.25. Start value a_0 from the rigid-rotor Coulomb model (approx. 0.024 counts per loop² for board 1 values). Status line `foc: pulse correction: ...`.

New sim command `plant_pos`: the true hold error (FOC reference − plant angle, in the encoder frame, minus the 0.5 count mean truncation of the sim encoder), e_x, the filter error, the speed, J / J_0, î_l and the filter state. New firmware function `smol_foc_ref` (reference position, for this command).

Sim (board-like plants p1, p2 of section 1.9, 17 position moves including moves of 1–8 counts, the true error at 400, 450, 550 and 950 ms after each command). First run, seed 0:

| Plant | Config | \|e_true\| at 550 ms: mean, max (counts) | Note |
|---|---|---|---|
| p1 | stick only | 5.3, 17.7 | dead band |
| p1 | stick + pulse | 0.42, 0.90 (after the 0.5 count encoder correction: approx. ±0.5) | 109 pulses. a adapted to 0.0046 (a_0 0.025) |
| p2 | stick only | 4.8, 29.7 | dead band |
| p2 | stick + pulse | 3.0, 23.2 | some holds corrected only after 550 ms |

Problems found (in this order):
1. **False slip detections in the stick state** (also without pulses): the filtered innovation (gain 0.1, limit 4 counts) has approx. 1 count sd (encoder 3 counts sd, each sample in approx. 2 loops). After a false slip, P11 = start value makes ω̂ jump to approx. 2 rad/s, the LQR gives approx. 200 mA and the rotor breaks away: jumps of 17–30 counts at hold.
2. **At the stick exit by the innovation**, the angle offset went into ω̂ (only P11 was reset). With a slower filter (gain 0.02) this gave speed trips (approx. 51 rev/s). Fix in the code (active with `stick 1`): filter gain 0.05, and at the exit θ̂ moves by the filtered innovation, P00 += (stk_y / 2)², stk_y = 0.
3. **î_l walks during the pulses:** in the stick state P22 grows (random walk), thus in each pulse the filter puts the pulse model errors into î_l. Over many pulses î_l went to approx. −120 mA (no load in the plant), above the static friction, and the rotor crept while the filter was in the stick state. Fix in the code (not tested: the test was stopped): pulse and coast use î_l of the pulse start, and the stop sets î_l back to it.
4. **J / J_0 drifts down over the moves** in some seeds (0.86 → 0.33 in 16 moves, seed 21 of p1, a_ref form, sd approx. 20 g·cm²). Then the LQR gains are far below the design. Not analysed. Possibly the same as the open J questions (sections 1.5–1.7).
5. The stick state keeps î_l from the last motion (−45…+45 mA in the sim without load). This phantom current acts at hold and in the coast, and makes the steps different in the two directions (thus one a for each direction).

Wider run (r3, after fixes 1 and 2, before fix 3), 3 seeds each, max \|e_true\| at 950 ms:
- p1: 0.40 and 0.47 counts, 1 run with a speed trip.
- p1 with friction −40 % after the calibration: 0.40–0.79 counts, no fault.
- p1 with friction +50 % after the calibration: 21 counts, 2 runs with a speed trip.
- p2: 1.3–30 counts, no fault.

Thus 3 of 12 runs with pulses have a speed trip (0 of 4 runs without pulses). Not usable yet.

Logs and scenarios: scratchpad `pulse/` (not kept).

## 1.14 Expected acceleration and speed gate for the J sensitivity: sim test (2026-12-01)

Options (`smol_ctl_cfg_t`, default off, `foc_set`):
- `j_exp 1`: the J sensitivity of the a_ref form uses the expected acceleration: a_ref through a model of the current loop (the motion law gains lq_g, lq_f[0], lq_f[1] and the current filter prediction ke_a, ke_b, without noise and v_e, unit gain at DC), as the mean over the loop like `_kf_predict`. The feedforward current is (Ĵ/k_t)·a_ref, thus its model acceleration is a_ref at each Ĵ.
- `j_gate <rev/s>`: no J sensitivity if |w_ref| < j_gate (the start from rest and the stop).

Options off: the sim log is identical to the code before (0 diff lines, board-like plant p1). Firmware build and core 1 RAM check OK. Loop time not measured. Cost: one abs and one compare per loop, and 6 multiply-adds with `j_exp 1`.

Sim: the board sequence (`hA.scn`: traced `foc_move 1`, 8 `foc_pos`, speed 2 rev/s, 4 steps 4 ↔ 2 rev/s, stop), `fric_w 0`, `kf_lz 0`, `stick 0`, encoder noise 3 counts. Plants: ideal (17HS16, no cogging, l_2, friction: J 54 g·cm²), p1 and p2 (section 1.9: J 44). Configs: R (a_ref), G (a_ref, gate 0.5 rev/s), E (`j_exp 1`), B (`j_exp 1`, gate 0.5 rev/s). Seeds 0, 21, 22 (ideal plant seed 22: the calibration failed, not counted).

**Result 1, gate:** J / J_0 stays at 1.00 for the first 10 ms of the traced move in all G and B runs (R and E: down to 0.32–0.85). Faults ("speed above the limit"): R 2 of 8, E 2 of 8, G 0 of 8, B 1 of 8. Not significant with this number of runs.

**Result 2, the J sd does not get smaller.** In all four configs the sd stays at 17–24 g·cm² (approx. 40 % of J) until the end of the run, and the J values (ideal 38–57 for 54, p1 and p2 32–64 for 44) are within approx. 1 sd. Thus the config differences are noise, and this test cannot show a bias of the forms.

**Cause: the load random walk hides J.** kf_l 0.3 A/√s lets î_l move by approx. 60 mA (1 sd) in a 40 ms acceleration. The J signal at a_max 50 rev/s² is J·a/k_t ≈ 7 mA per unit δ. Thus the filter can explain a J error as a load change, and it gets J information only in the first loops after an a_ref edge (before î_l follows). These edges are the start and the stop, where the friction events are. Test with kf_l and a_max (seeds 0 and 21, J (sd) at the end of the run, g·cm²):

| Plant | Config | kf_l 0.3, a 50 | kf_l 0.3, a 400 | kf_l 0.03, a 50 | kf_l 0.03, a 400 |
|---|---|---|---|---|---|
| ideal (54, ramps 55.3–55.8) | R | 48, 56 (20) | 61, 60 (4) | 54, 54 (7) | 60, 60 (3) |
| ideal | B | 49, 41 (20) | 60, 60 (4) | 52, 52 (7) | 60, 60 (3) |
| p1 (44, ramps 44.4–46.0) | R | 53, 47 (17) | 40, 45 (3) | **87, 29 (6)** | 48, 49 (2) |
| p1 | B | 37, 58 (18) | 48, 50 (3) | **88, 40 (6)** | 49, 50 (2) |

(a: a_max in rev/s². p1 seed 21: the spin test reported "the rotor did not stop", the calibration continued, ramps 46.0.) Hold e_x rms 1.3–2.2 counts in all runs.

- The sd follows the hypothesis: kf_l / 10 → sd / 3, a_max × 8 → sd / 5.
- **Ideal plant, kf_l 0.03, a 50:** J 52–54 (sd 7). The a_ref form is correct if the load model is slow.
- **p1 (friction), kf_l 0.03, a 50: J 29–88 with sd 6.** The filter is sure and wrong. With a slow î_l, a friction model error during the acceleration (for example the viscous term: the speed and the friction error rise with ∫a_ref) goes into J. The gate does not help, thus this error is not only at the start and the stop.
- **a 400:** sd 2–4, J within approx. −9…+14 % of the plant in p1. But the ideal plant gives 59–61 for 54 (+11 %) in all four combinations, also with `j_exp`. Cause not known (candidates: the a_ref edges at 12.5 ms accelerations, the remaining speed-dependent current sense error of approx. 2 mA after `id_cal`, section 1.4).
- `j_exp` does not change J in a measurable way in these tests.

Consequences:
1. At a_max 50 rev/s², normal moves give almost no J information with the default kf_l. The J estimate then mostly reacts to model errors at the a_ref edges, and the law multiplies the motion gains by this uncertain Ĵ / J_0 (sd approx. 40 %).
2. A slower load model alone is not a fix: with friction it makes J confident and wrong.
3. J needs large accelerations (J·a/k_t well above the friction model error) in segments at speed, for example a J identification motion, or the stage 2 ramps (approx. 1600 rev/s²).

Open: the +11 % bias of the ideal plant at a 400. Whether the law should use Ĵ for the gain scaling while the sd is large.

## 1.15 J uncertainty from the calibration and from the motion: first sim pass (2026-12-01)

Design (user, 2026-12-01): the J random walk proportional to the acceleration, so that only high acceleration moves reduce the weight of the model J_0 and give the J estimate influence. The model (J) uncertainty increases only above a threshold speed (ReLU). The J information has a larger uncertainty below the threshold speed (inverse ReLU). The start sd of δ comes from the calibration, thus the calibration must give a reasonable sd.

**Calibration sd** (`smol_motor_param_t.j_sd`, new, stored with the other parameters since 2026-12-02, `motor-id-dynamic.md` 6.25):
- J pulses: sd² = sd_HAC² + ((J_forward − J_back) / 2)².
- Ramps: sd² = sd_mean² + ((J_up − J_down) / 2)² + ((J − J_before) / 2)², J_before = the J pulses or the last ramps result.
- `dyn_set j_gcm2`: sd 0 (not known). A new psi_m scales the sd with J.
- The "parameter set" lines print the sd and its parts.

**Filter options** (`smol_ctl_cfg_t`, `foc_set`, default off):
- `j_cal 1`: the start sd of δ = calibration sd / J (if the calibration has no sd: j_sd). j_sd is then only the upper limit of the δ sd (before: start value and limit).
- `j_an <rev/s²>`: the δ random walk kf_j is for |a_ref| = j_an, its variance proportional to a_ref².
- `j_wth <rev/s>`, `j_ww <rev/s>` (default 0.5): the δ random walk also has the factor clamp((|w_ref| − j_wth) / j_ww, 0, 1).
- `j_lo`: below j_wth, process noise on the acceleration with the sd j_lo·|a_ref|·(1 − |w_ref| / j_wth) (θ, θω and ω terms of one loop). Only while the reference accelerates at low speed, no change at hold.

Options off: sim log identical (0 diff lines). Firmware build and core 1 RAM check OK. Loop time not measured.

First pass (8 runs: the board sequence of section 1.14, seed 0, `fric_w 0`, kf_l 0.3). C0: `j_cal 1` only (kf_j 0.02 constant). C3: `j_cal 1`, `j_an 400`, `j_wth 0.5`, `j_lo 30`, `kf_j 0.2`. J (sd) in g·cm² at the start and at the end of the run:

| Plant (J) | Calibration: ramps J, sd (parts) | δ start sd | a_max | C0 | C3 |
|---|---|---|---|---|---|
| ideal (54) | 55.3, 1.04 (mean 0.83, up/down 0.11, against the J pulses 0.62) | 0.019 | 50 | 55.3 → 55.2 (4.7) | 55.3 → 55.2 (2.2) |
| ideal | | | 400 | 55.3 → **58.0** (3.4) | 55.3 → **58.3** (3.6) |
| p1 (44) | 44.4, 1.39 (0.71, 1.17, −0.24) | 0.031 | 50 | 44.4 → 44.6 (3.9) | 44.4 → 44.4 (2.1) |
| p1 | | | 400 | 44.4 → 43.8 (2.8) | 44.4 → 44.6 (3.0) |

- **No faults** in 8 runs. |J / J_0| at 0, 2, 5, 10 ms of the traced move: 1.00 in all runs (section 1.14, R: down to 0.32).
- **Calibration sd:** the ramps J is 1.3 g·cm² (1.25 sd) from the plant in the ideal plant, and 0.4 (0.3 sd) in p1. Reasonable for 2 samples.
- **a_max 50:** J stays at the calibration value. With C3 the sd grows less than with the constant random walk (C0), because the 50 rev/s² moves add only (50/400)² of the random walk.
- **a_max 400, ideal plant:** J moves from 55.3 to 58.0–58.3 (plant 54, +8 %), in both configs. This is the at-speed bias of section 1.14 (+11 % with kf_l 0.3 and 0.03). With a good calibration start it now moves J away from the correct value. p1 at 400: 43.8–44.6 (no bias).

Open: the cause of the at-speed bias in the ideal plant (not in p1). Candidates: the speed-dependent current sense error after `id_cal` (approx. 2 mA, section 1.4), and the calibrated friction (tau_ci, b_i) in i_known, which the ideal plant does not have: an error of b_i·ω rises with ∫a_ref during an acceleration. The middle configs (C1: shaped random walk only, C2: with j_lo) and the second seed are not run.

## 1.16 At-speed J bias: the EMF decoupling at the state time (2026-12-01)

Ideal plant (J 54), the board sequence of section 1.15, seed 0, one run per row. J (sd) in g·cm² at the end of the run, start 55.3 (calibration):

| Run | J end |
|---|---|
| C0, a_max 400 | 58.0 (3.4) |
| C0, a_max 400, `drag_ff 0` | 58.0 (3.4) |
| C0, a_max 400, `det_ff 0`, `rip_ff 0` | 58.1 (3.4) |
| C0, a_max 200 | 56.5 (4.1), still increases |
| C0, a_max 800 | 58.7 (2.7) |

- The feedforwards (friction, detent, ripple) are not the cause.
- The bias goes to approx. +8 % at all accelerations: a gain error. The plant gives less acceleration per filter current than the model.

**Diagnostic** (sim command `plant_ja`): regression on the reference acceleration a_ref (second difference of the FOC reference over 1 ms windows, no noise). Slopes per rev/s² of a_ref: the true acceleration, the true i_q, the filter current (mean of kq_post and kq), and i_l. The J error of the filter is approx. (filter − i_l) / true i_q − 1. A regression on the true acceleration is not useful: the true current has approx. 13 mA rms noise (encoder noise through the servo) that the filter does not see. One test build also had the measured i_q of the loop (a temporary store in smol_foc.c, removed).

Position moves of the sequence, slopes in mA per rev/s²:

| Plant | true i_q | measured i_q | filter | measured / true − 1 | (filter − i_l) / true − 1 |
|---|---|---|---|---|---|
| ideal | 0.1478 | 0.1464 | 0.1572 | −0.9 % | +3.7 % |
| p1 | 0.1394 | 0.1365 | 0.1472 | −2.0 % | +1.1 % |

The current measurement is correct. The current filter estimate is approx. 7 % above its own measurement during accelerations, in both plants.

**Cause:** the EMF decoupling u_q = v_q + w_e (L i_d + psi) uses ŵ at the state time. The voltage acts at the output time, t_out = 1.5 loops (75 µs) later, when the speed is higher by a·t_out. The EMF error is n_p psi a t_out: at 400 rev/s² approx. 42 mV, 33 mA through R at DC (the J current is approx. 60 mA). The current filter model sees p_q = u_q − dec_q as the voltage on R and L, thus the error goes to v_e. v_e follows with a lag (gain 0.0129 per loop), and the rest stays in î_q. This error is proportional to the acceleration, thus the mechanical filter sees it as a larger J.

**Fix** (`foc_set emf_a 1`, `smol_ctl_cfg_t.emf_a`, default off): the decoupling at the speed of the output time, w_e = n_p (ŵ + a_ref t_out). Not in the current-only mode. The output angle does not change (0.5 a t_out² is approx. 3.5e-4 rad el. at 400 rev/s²).

| Plant (J) | Config | J end, emf_a 0 | J end, emf_a 1 | (filter − i_l) / true − 1, emf_a 1 |
|---|---|---|---|---|
| ideal (54) | C0 | 58.0 (3.4) | 56.2 (3.4) | +2.0 %, +3.1 % |
| ideal | C3 | 58.3 (3.6) | 56.2 (3.6) | |
| p1 (44) | C0 | 43.2 (2.9) | 44.3 (2.8) | +1.8 %, +7.4 % |
| p1 | C3 | 44.6 (3.0) | 45.7 (3.0) | |

- Ideal plant: the filter current minus the measured current goes from +7.4 % to approx. +2 %. J moves only from 55.3 to 56.2 (before: 58).
- p1: the changes (+1.1 and −1.1) are less than 1 sd. One seed does not show an effect.
- Hold errors (e_x mean, rms, max) do not change.
- Firmware build and core 1 RAM check OK. Loop time not measured.

Open:
- The rest of the bias in the ideal plant: 56.2 for 54. The calibration gives 55.3 (+2.4 %), the motion adds +1.6 %, and the filter current is still approx. 2 % above the measured current.
- `emf_a` on as default: needs the a_max 50 runs, a second seed and a loop time measurement on the board.
- `plant_ja` gives no useful slopes in the speed mode (the reference of `smol_foc_ref` does not follow the speed setpoints).

## 1.17 Board test of `emf_a` (2026-12-01)

Logs: `board1-foc-emfa-2026-12-01.log`, `board2-foc-emfa-2026-12-01.log`. Firmware: the working tree of section 1.16. One board powered: the other hub port was off during the test, and on again after it (the other board came back after 1 s). For each board: flash, calibration (`id_dyn`, board 2 also the 3-phase start values and `id_spin 1000`), `loop_end_delay 0`, then 3 rounds of A (`emf_a 0`) and B (`emf_a 1`), then `loop_end_delay`.

Settings in all runs: `j_ekf 0`, `fric_w 0`, `kf_lz 0`, `a_max 400`, `j_cal 1`, `j_exp 0`, `j_gate 0.5`, `v_max 5`. `j_gate 0.5` (not the 0 of the sim C0): the J drop at the move start gave faults on board 1 (section 1.8). Each run: `foc_start`, `foc_move 1`, the 8 `foc_pos` moves, `foc_speed 2`, 4 steps 4 ↔ 2 rev/s, `foc_speed 0`. Board 1: trace of `foc_move 1` in each run. Board 2: trace in round 1 only, the common `foc_set` lines once after the calibration (shorter runs: approx. 32 s instead of 45 s).

Calibration:
- Board 1: ramps 41.93 g·cm² (J_0, up 43.45, down 40.41, sd of the mean 1.07), J pulses 48.67 (sd 1.17). δ start sd 0.166 (mostly the ramps against the J pulses).
- Board 2: ramps 41.83 g·cm² (up 41.70, down 41.95, sd of the mean 0.20). The J pulses do not agree: 14.79 and 29.70 g·cm² (residual 68–96 mA, warning "a torque that is not in the fit"). δ start sd 0.142 (the ramps against the J pulses).

J at the end of each run (g·cm²):

| Board | Round | A: emf_a 0 | B: emf_a 1 |
|---|---|---|---|
| 1 | 1 | 61.7 | 58.0 |
| 1 | 2 | 61.6 | 58.0 |
| 1 | 3 | 64.7 | 59.2 |
| 1 | mean | **62.7** | **58.4** |
| 2 | 1 | 45.6 | 45.5 |
| 2 | 2 | 44.9 | 44.9 |
| 2 | 3 | 44.4 | 43.7 |
| 2 | mean | 45.0 | 44.7 |

- **No faults** in 12 runs. Hold e_x rms 0.83–0.99 counts in all runs (A and B the same).
- **Board 1:** `emf_a 1` gives a lower J in each round, mean −4.3 g·cm² (−7 %). The expected EMF error is large on board 1: n_p psi a t_out = 50 · 3.97 mWb · 2513 rad/s² · 75 µs = 37 mV, 29 mA through R, against a J current of approx. 56 mA at 400 rev/s². But with `emf_a 1` the J estimate is still 58 g·cm², 39 % above the ramps J and 20 % above the J pulses. The board has no ground truth (section 1.4), but the ramps (two directions) give 42 g·cm². Thus board 1 has a second at-speed bias that is larger than the EMF error.
- **Board 2:** no clear effect (−0.3 g·cm², less than the spread of the rounds). The expected EMF error is small on board 2: 4 · 7.0 mWb · 2513 rad/s² · 75 µs = 5.3 mV, 4.8 mA, against a J current of approx. 250 mA (2 %). J at the end is 44.7–45.0, 7 % above the ramps J.
- J / J_0 at the move start (0, 2, 5, 10 ms): 0.94–1.12 in all traced runs, no drop (the gate).
- **Loop end** (all 6 FOC runs of a board, A and B together): board 1 max 47.37 µs (mean 45.23), board 2 max 48.64 µs (mean 46.16), of 50 µs. Morning (`board1-ctl-ab`, `board2-ctl-ab`, before the filter changes of sections 1.11–1.16): board 1 max 45.1–45.7 µs, board 2 46.0–46.8 µs. Thus approx. +1.7…+1.9 µs from all of today's changes. The share of `emf_a` (one select, 3 multiplications) is not measured separately. Board 2 now has only 1.4 µs to the next wrap.

Open:
- The second at-speed J bias on board 1 (58 for a ramps J of 42). Candidates: the current filter error of section 1.16 that `emf_a` does not remove (sim: still +2 %), friction or detent that changes with the speed, the stepper model at speed (L_q, the ripple).
- The loop time margin on board 2 (1.4 µs): find the cost of each change of today before more filter work goes into the loop.
- The board 2 J pulses do not work on the 42BLF01 (two values, 15 and 30 g·cm²).

## 1.18 J drift in the motion app moves on board 2: diagnosis (2026-12-01)

Symptom (timing-review 18.9 and 18.11): after one round of the 8 `mot_move` moves (2, −2, 1, −1, 0.5, −0.5, 0.05, −0.05 rev, sent 0.4 s apart, thus queued back to back), the J estimate goes from 41 to 84–91 g·cm² (5 board runs, one run 133). Then the hold has e_x rms 5–44 counts. Config: the defaults (`j_sd 1`, `kf_j 0.02`, `j_cal 0`, `j_gate 0`, `fric_w 0`, `emf_a 0`, a_ref form).

**Sim reproduction.** Board-like 42BLF01 plant: J 41 g·cm², psi_m 7.0 mWb, tau_coulomb 4 mN·m, b_visc 0.01 mN·m·s, encoder noise 1.5 counts, the default cogging (2 mN·m). The board sequence: `id_cal`, the board 2 start values, `id_spin 1000`, `id_dyn`, `foc_start`, 2 rounds of the 8 queued moves. Ramps J 41.0 g·cm². J after round 1 and round 2 (g·cm²):

| Run | Round 1 | Round 2 |
|---|---|---|
| default, seeds 0, 1, 2 | 70.1, 70.2, 66.0 | 70.9, 71.1, 66.9 |
| no cogging | 62.9 | 64.2 |
| no encoder noise | 74.0 | 77.9 |
| `emf_a 1` | 69.7 | 70.5 |
| moves with a rest of 300 ms between them (not queued) | 51.0 (max 57.8 in the round) | 44.7 |
| friction 0 after the calibration (plant), `drag_ff 0` | 39.7, 41.3 (seeds 0, 1) | 40.4, 40.5 |
| same, moves with a rest | 40.1 | 40.4 |
| plant friction, `drag_ff 0` | 84.3 | 92.1 |

- The sim drift is approx. the board drift (board 84–91, sim 66–71 after round 1). The rest of the difference can come from the board friction (coast tau_c 4.0–4.6 mN·m, a larger static value is possible) and the board detent (157–384 mA in the coasts).
- **Cause: the friction.** Without friction (plant and model), J stays at 40–41. Without the friction feedforward, the drift is larger (92). The encoder noise, the cogging and the EMF timing (section 1.16) are not the cause.
- A low friction plant (tau_coulomb 0.3 and 1 mN·m) is not usable: the J pulses of the calibration fail ("the sd of J is more than the limit"). Thus the test removes the friction after the calibration (`set tau_coulomb 0`).

**Where J changes** (trace of round 1, 3 ms per sample, sum of the J / J_0 changes per band of |w_ref|):

| Band | With friction | Without friction |
|---|---|---|
| \|w_ref\| < 0.05 rev/s (426 samples) | +0.87 | −0.03 |
| 0.05 to 0.5 rev/s (220 samples) | +0.41 | −0.05 |
| above 0.5 rev/s (889 samples) | −0.53 | +0.09 |

The largest steps (+0.08…+0.12 per sample) are 20–30 ms after the reversals through zero speed between the queued moves (for example at the start of the 0.5 rev move after the −1 rev move): w_ref +0.06…+0.13 rev/s, the rotor approx. 3 counts behind, i_q up to 90 mA above i_ref.

**Mechanism.** The model has the friction as a feedforward current on w_ref (the full value at |w_ref| ≥ 0.05 rev/s). The plant friction follows the sign of the true speed, and at rest it holds the rotor up to tau_c (94 mA at k_t 0.0425). At a reversal, w_ref goes through zero and the reference already accelerates in the new direction. The rotor stops, stays approx. at rest until the current is above the friction, and then follows with a delay. In this time the model expects an acceleration (a_ref ≠ 0, full feedforward friction), and the plant has less. The a_ref form puts this into δ with the sensitivity −a_ref / (1 + δ): less acceleration than expected = a larger J. Each reversal and each start from rest adds to J in the same direction, because the friction error and a_ref have the same sign at the start of a segment. Queued moves have more of this (the reversal is inside an acceleration). With a rest between the moves, a_ref starts at zero, and the error is smaller. At speed, the J information is correct and pulls J back (−0.53), but the moves of this sequence have little time at speed.

The J current of these moves is small: the peak a_ref is approx. 12–32 rev/s², thus J·a / k_t is 7–19 mA. The friction is 94 mA. Thus a friction error of a few mA during the start is the same size as the J signal (section 1.5). With the start sd of 1 (100 %), one round moves J by +70 %.

**Consequence on the board:** the law multiplies the motion gains by Ĵ / J_0. At 2.0–2.2 this is outside the stable range of the J_0 design (×0.7…1.4, section 1.2). This explains the hold oscillation after the moves (e_x rms 5–44 counts).

**Existing options in the same sim sequence** (J after round 1, round 2):

| Config | Seeds | Round 1 | Round 2 |
|---|---|---|---|
| default | 0, 1, 2 | 66–70 | 67–71 |
| `j_cal 1` (δ start sd 0.20 from the calibration) | 0, 1 | 45.9, 45.9 | 49.2, 49.5 |
| `j_gate 0.5` | 0, 1, 2 | 36.9, 39.9, 42.4 | 36.4, 37.5, 43.5 |
| `j_cal 1`, `j_gate 0.5` | 0, 1 | 40.7, 41.8 | 40.4, 40.7 |

- `j_cal 1` only makes the drift slower (still +20 % after 2 rounds).
- `j_gate 0.5` removes the up drift. The spread (36–44) is within the sd (10–13 g·cm²).
- Both together: J within ±2 % of the plant after 2 rounds, sd 7 g·cm². This is the config of the board test in section 1.17 (board 2: 44.7–45.0 g·cm² after 3 rounds, ramps J 41.8).
- The hold in these runs: true error below 0.4 counts in all configs.

Open:
- `j_cal 1` and `j_gate 0.5` as the defaults (not decided), then a board 2 run of this sequence.
- The gate acts on w_ref. A reversal inside a segment at speed is not possible in the motion app (each segment is rest to rest), thus the gate covers all reversals and starts.

Scripts and logs: scratchpad `jd/` (not kept).

## 1.19 Defaults `j_cal 1` and `j_gate 0.5`: sim and board 2 tests with small and large currents (2026-12-02)

Change: `smol_ctl.h` default config `j_cal = true`, `j_gate = 0.5f` (section 1.18). Firmware build and core 1 RAM check OK.

Test sequence (each move and each step once, no repeated rounds), scratchpad `jd/seq.py`:
- A, small currents: motion app moves with rests: 0.3 rev in 600 ms, −1.2/1000, 2.2/1000, −1.3/700, 0.02/200 (peak a_ref approx. 3–20 rev/s², the current is mostly the friction, 100–165 mA).
- B, short fast moves (`mot_set v_max 6.5`, `a_max 1600`): 0.075 rev in 34 ms, −0.06/22, 0.044/15, −0.1/45, 0.03/12 (peak a_ref approx. 370–1560 rev/s², up to approx. 0.9 A).
- C1, speed mode at a_max 1500 rev/s² (approx. 0.9 A): 2, 5, 1.5, 4.5, 0 rev/s.
- C2, new FOC start at a_max 2500 rev/s² (approx. 1.5 A): −5, −2, −6, −1, 0 rev/s.
- D: `foc_move 0`, one motion move 0.5 rev in 400 ms, hold.

**Sim** (board-like 42BLF01 plant of section 1.18, J 41 g·cm², seeds 0, 1, 2): J 40.1–41.4 in all phases, sd 0.7–1.7 g·cm² after B. No faults. Hold e_x rms 0.55–0.71 counts. The 2500 rev/s² step −2 → −6 rev/s: i_ref −1.86 A, i_q −2.03 A at the peak, speed −6.67 rev/s at the peak.

**Board 2, test 1** (log `board2-jdef-2026-12-02.log`, board 1 off, image `fw_jdef.uf2`): ramps J 40.87 g·cm² (sd of the mean 0.16), δ start sd 0.005 (the J pulses did not run, thus only the ramps sd).

| Phase | J (g·cm²) | sd | Hold e_x rms (counts) |
|---|---|---|---|
| start | 40.9 | 0.9 | 0.91–0.92 |
| A, small currents | 40.8 | 2.8 | 0.97–0.99 |
| B, short fast moves | 43.3 | 1.0 | 0.88–0.92 |
| C1, 1500 rev/s² | 44.0 | 1.2 | – |
| C2 (new start), 2500 rev/s², then D | 43.6 | 1.3–2.3 | 0.80 (start), 1.01 (D) |

No fault, no saturation, no encoder errors. Loop end max 42.31 µs (A–C1) and 42.34 µs (all). The trace of C2 started 0.4 s before the step (the board sends the commands with gaps), thus test 1 has no peak current.

**Board 2 restart:** after test 1, switching on the hub port of board 1 restarted board 2 (uptime from 2 s after the port change). The calibration (RAM) was lost, and the first sweep run stopped at `foc_start` ("theta0 is not known"). The sweep below runs the calibration again.

**Board 2, test 2: J against the acceleration** (log `board2-jsweep-2026-12-02.log`, new calibration: ramps J 40.89 g·cm², δ start sd 0.004). Three FOC starts, speed steps between 1–6 rev/s with other values in each start:

| a_max (rev/s²) | J current (calculated) | J after the steps (g·cm²) | sd |
|---|---|---|---|
| 300 | 0.18 A | 45.2 | 1.8 |
| 800 | 0.48 A | 45.6 | 1.3 |
| 2500 | 1.51 A (trace: i_q peak 1.76 A, i_ref 1.78 A) | 46.0 | 1.1 |

Trace of the step 1.5 → 6 rev/s at 2500 rev/s² (1 loop per sample): |i_q| > 0.5 A for 2.1 ms. J / J_0 1.004 → 1.029 during the large current, then 1.029 → 1.075 in the next 1 ms, at the end of the acceleration (speed overshoot to 6.1–6.2 rev/s, i_q ringing). After that J / J_0 stays at 1.075.

Results:
- **The drift of section 1.18 is gone on the board.** The slow moves (A) do not change J (40.8). The hold stays at 0.8–1.0 counts rms after all phases (before the change: 5–12 counts after one round of moves).
- **A smaller bias remains: +6 to +12 %** after the accelerations at speed (B, C1, C2: 43.3–46.0 for a ramps J of 40.9). The section 1.17 board 2 runs had the same (44.7–45.0, +7 %). The sim does not have it (±2 %).
- **The bias does not depend on the current:** 45.2, 45.6 and 46.0 at 0.18, 0.48 and 1.5 A. Thus it is not a k_t that changes with the current (saturation). In the trace, most of the change is at the end of the acceleration (the a_ref edge, section 1.2), not during the large current.
- The J error is in the stable range of the J_0 design (×0.7…1.4, section 1.2).

Open:
- The cause of the +6…12 % bias at the a_ref edges on board 2 (sim: none). Candidates: the speed overshoot and the current ringing at the edge (a model delay that the sim does not have), the board friction at speed.
- The δ start sd from the ramps alone is very small (0.4–0.5 %). The random walk kf_j then sets the sd after a few seconds. Thus `j_cal` gives the filter almost no protection in the first second only.

## 1.20 Speed fault in the motion app sim: J drift at the j_gate edges (2026-12-02)

Symptom: in the SmolMotion sim, the second run of a moves profile stops with "foc: fault: speed above the limit (−50.775)" (axis 2 of the two-axis test). The second run has 3–5 times more hold noise than the first run. Before the fault, the error has a growing oscillation at approx. 120–135 Hz (1 kHz log samples).

Reproduction: `SmolMotion --sim-test moves moves` (the default moves profile) gives the same fault on axis 1 in run 2 at bus time 4.9555 s, each time. The app sim setup is the default `TargetSettings.simSetup`: no id_cal, no spin test, `dyn_set theta0_deg 0`, `dyn_set j_gcm2 54`, `dyn_set psi_mwb 4.5`, `foc_start`. Plant: `stepper_17hs16.cfg` (J 54 g·cm², cog_nm 0.01 with harmonic 4). The commands of axis 1 replayed in `smol_sim` give the same fault at the same time.

**J estimate** (foc_status every 200 ms): 54 → 36.6 g·cm² after run 1, 25 at the fault. The sd stays at 53–54 g·cm²: the δ start sd is 1.00, because J from `dyn_set` has no calibration sd (`j_cal 1`: "the calibration has no J sd").

**Where J changes** (foc_trace, 0.5 ms per sample, the last 0.77 s before the fault): J / J_0 changes in steps, not in a slow drift. 0.570 → 0.453 in 2.5 ms at |v_ref| 0.51–0.55 rev/s (acceleration), 0.473 → 0.339 in 3 ms at |v_ref| 0.50–0.47 rev/s (deceleration). Between the steps, J / J_0 is constant to ±0.005. Both steps are at the `j_gate` speed (0.5 rev/s, default since section 1.19). At this speed the cogging frequency is approx. 100 Hz (200 cogging periods per turn), and the rotor speed swings by ±1 rev/s around v_ref. The cogging acceleration (10 mN·m / 54 g·cm² ≈ 290 rev/s²) is approx. 30 times a_ref (10 rev/s²). At J / J_0 0.34 the loop is not stable, and the oscillation trips w_trip (8 rev/s).

**Variants** (app runner, 5 or 8 moves runs, axis 1):

| Setup change | Result | Error rms (counts) |
|---|---|---|
| none | fault in run 2 | 1.64, 8.79 |
| `id_cal` first | fault in run 2 (J 26 at the fault) | – |
| `foc_set j_adapt 0` | 5 of 5 ok | 1.56–1.57 |
| plant `set cog_nm 0` | 5 of 5 ok, J 54–57 | 0.69–0.72 |
| `id_spin 1000` first (detent feedforward) | fault in run 5 | 1.30 → 2.03, then fault |
| `foc_set j_gate 0` | 8 of 8 ok, J 53.4–53.9 | 1.54–1.57 |
| `foc_set j_sd 0.1` | 8 of 8 ok, J 53.7–54.0 | 1.54–1.57 |
| `foc_set j_sd 0.03` | 8 of 8 ok | 1.55–1.57 |
| `dyn_set j_gcm2 25`, `j_adapt 0` (fixed J / J_true 0.46) | 3 of 3 ok | 1.94–1.96 |
| `dyn_set j_gcm2 15`, `j_adapt 0` (0.28) | fault in the hold before the first move | – |

Results:
- **Cause: the J estimate falls in steps at the `j_gate` edges, until the law is not stable.** The fault needs both the gate edge and the large δ sd (1.00). Without the gate, or with a δ sd of 0.1, J stays within 1 % of the plant with the same cogging.
- The cogging is the disturbance. Without cogging, J stays at 54–57. The detent feedforward of the spin test makes the drift slower, but does not stop it.
- id_cal is not a cause here: with id_cal the drift is the same.
- The stable limit of a fixed Ĵ / J is between 0.28 and 0.46 in this plant. The fault came at 0.34.
- Why the sensitivity step at the gate edge moves δ this much is not analysed. A probable cause: a_j steps from 0 to a_ref when |w_ref| passes j_gate, while P_δδ is large, and the cogging swing then dominates the innovations of these few loops.

**Boards:** both boards have a calibrated J (δ start sd 0.004–0.005) and the detent feedforward. The 8 board runs of the motion app session had no fault. But the random walk kf_j (0.02/√s, `j_an 0`) increases the δ sd also at hold: approx. 0.2 after 100 s and the limit 1.0 after approx. 40 min. Thus a board that stays in hold for a long time can get the sim condition (large δ sd at the gate edge). Not tested.

Not changed: the firmware defaults and the app sim setup. Possible fixes (not decided): a gate that opens over a speed band and not as a step, a δ sd limit below 1.0 (j_sd), no random walk of δ at hold (j_an > 0), or the app sim setup with the spin test and a J sd.

Scripts and logs: scratchpad `var/`, `rep*.scn`, `tr.txt` (not kept). The two temporary command hooks in SimAxis.swift and SimTest.swift are removed.

## 1.21 Fixes for the J drift of section 1.20: sim tests (2026-12-02)

New option `j_gb` (rev/s, default 0 = the step of before): the gate is a ramp. The J sensitivity rises linearly from 0 at `j_gate` to the full value at `j_gate + j_gb`. With `j_gb 0` the code is the same as before. Cost with `j_gb 0`: 4 instructions per loop (load, compare, flag move, branch), approx. 30 ns at 150 MHz. In the ramp: 4 more (sub, load, 2 mul). Firmware build and core 1 RAM check OK. Loop time on a board not measured.

Test: the two recorded axes of the motion app moves profile (section 1.20) in `smol_sim`, the rounds back to back (2.8 s per round), J (g·cm²) after the rounds. Plant `stepper_17hs16.cfg` (J 54, cogging 10 mN·m).

**App sim setup (J from `dyn_set`, δ sd 1.0, no detent feedforward):**

| Config | Axis 1, rounds 1 / 8 / 30 | Axis 2, rounds 1 / 8 / 30 |
|---|---|---|
| default (step gate 0.5) | fault in round 2 | 54.6 / 69.2 / – |
| `j_gate 0` | 53.8 / 51.7 / 45.4 | 53.8 / 52.1 / 46.9 |
| `j_gb 0.25` | 54.1 / 55.2 / 57.0 | 54.6 / 58.8 / 72.5 |
| `j_gb 0.5` | 54.5 / 56.3 / 60.9 | 54.0 / 53.1 / 50.5 |
| `j_gb 1` | 53.9 / 51.7 / 45.5 | 53.7 / 52.2 / 48.1 |
| `j_sd 0.3` | 52.5 / 42.9 / – | 54.1 / 55.7 / – |
| `j_sd 0.5` | 49.8 / 22.9 (e_x max 43 counts) / – | 54.2 / 58.5 / – |
| `id_spin` first (detent feedforward), step gate | fault in round 6 | – |
| `id_spin` first, `j_gb 0.5` | 53.5 / – / 42.1 | – |

- The ramp removes the steps and the fault in 30 rounds. But a slow drift of 0.2–0.6 % per round stays in all gate forms, also without a gate. Thus the ramp is not a fix for this setup: the drift only takes longer.
- A smaller sd limit (`j_sd`) only makes the drift slower.
- Cause of the slow drift: in these moves the J signal is approx. 2 mA, the cogging approx. 40 mA. J is not observable, and with δ sd 1.0 each systematic error moves J.

**Full sim calibration first** (`id_cal`, `id_spin 1000`, `id_dyn`, as on the boards: ramps J 57.0 g·cm², δ start sd 0.111 from the calibration, detent feedforward):

| Config | Axis 1, rounds 1 / 10 / 20 / 30 | Axis 2, rounds 1 / 10 / 20 / 30 |
|---|---|---|
| default (step gate) | 57.0 / 57.0 / 57.0 / 57.0 | 57.0 / 57.0 / 57.2 / 57.2 |
| `j_gb 0.5` | 57.0 / 57.0 / 57.0 / 57.1 | 57.0 / 57.0 / 57.0 / 57.0 |
| δ start sd 1.0 (`j_cal 0`, `j_sd 1`), step gate | 55.1 / 55.9 / 55.8 / 54.5 | 56.5 / 57.8 / 61.7 / 62.1 |
| δ start sd 1.0, `j_gb 0.5` | 57.1 / 57.3 / 57.6 / 58.3 | 57.0 / 57.0 / 56.9 / 56.6 |
| δ start sd 0.5, step gate | 56.6 / 57.0 / 57.2 / 56.9 | 56.9 / 57.1 / 58.4 / 58.5 |
| δ start sd 0.5, `j_gb 0.5` | 57.0 / 57.1 / 57.2 / 57.4 | 57.0 / 57.0 / 57.0 / 56.9 |

e_x max 5 counts and no fault in all these runs. The δ start sd 1.0 and 0.5 are the board condition after a long hold (the random walk kf_j gives approx. sd 0.5 after 10 min and 1.0 after 40 min).
- With the calibration, J does not drift with the step gate (±0.4 % in 30 rounds).
- With a large δ sd, the step gate drifts up to +9 % in 30 rounds, `j_gb 0.5` up to +2.3 %.
- In this sim calibration the J pulses gave 44.5 g·cm² (sd 1.0), the ramps 57.0 (plant 54). Not analysed here.

**Friction case of section 1.18** (board-like 42BLF01 plant, full calibration, 2 rounds of the 8 queued moves, seeds 0, 1, 2; ramps J 41.0): J after round 2 40.4, 40.7, 42.5 with the step gate, 40.9, 40.7, 41.5 with `j_gb 0.5`. Hold e_x rms 0.56–0.63 counts. Thus the ramp keeps the fix of section 1.18.

Results:
- **The cause of the section 1.20 fault is the app sim setup**: no calibration, thus δ sd 1.0 and no detent feedforward. With the calibration, the same moves do not change J.
- `j_gb 0.5` makes the J estimate more robust when the δ sd is large (the drift after a long hold: +9 % → +2.3 % in 30 rounds), and it removes the fast steps. It does not make J observable when the cogging is not compensated.
- The sequence of section 1.19 (large accelerations) with `j_gb 0.5` is not tested.

Open (not decided): `j_gb 0.5` as the default; the app sim setup with the calibration (id_cal, id_spin, id_dyn: approx. 98 s simulated before the FOC start); a board test of `j_gb` with a loop time check.

Scripts and logs: scratchpad `gb/` and `jd/fr_*` (not kept).

## 1.22 Ramp gate as the only form, removal of the options that did not work (2026-12-02)

Request (user, 2026-12-02): "if this option is the right way to do it, it should just be that. remove options that don't work."

**Gate:** `j_gate` is now always a ramp. The J sensitivity a_ref has the factor clamp(|w_ref| / j_gate − 1, 0, 1): 0 below j_gate, full value at 2·j_gate (default 0.5 → 1.0 rev/s, the tested `j_gb 0.5` of section 1.21). `j_gate 0`: gate off. The option `j_gb` of section 1.21 is removed. Core 1: one subtraction, two multiplications and `vmaxnm`/`vminnm`, no branch.

**Removed options** (config, `foc_set`, config print, core 1 code):

| Option | Section | Result that did not work |
|---|---|---|
| `j_ekf` (EKF form of the J sensitivity) | 1.3, 1.4, 1.6 | J 2–3 times too high in the sim (also without friction), cause not known |
| `j_exp` (expected acceleration) | 1.14 | no measurable change of J |
| `kf_lz`, `lz_w` (load random walk near zero speed) | 1.7–1.10 | stick-slip limit cycle at hold on board 1 (e_x 18.6–24.8 counts rms) |
| `fric_w` (friction on the estimated speed in the filter) | 1.5, 1.8–1.10 | the J drop at the move start stays in the board-like sim plants (0.29–0.40), faults 2 of 4 (p1) and 3 of 3 (p2), limit cycle with `kf_lz` |
| `j_gb` (step form of the gate) | 1.20, 1.21 | the step moved J with the cogging, then the speed fault |

Also removed: the derivative output of `_drag` (only `fric_w` used it) and `drag_cw`.

Kept (they work, or they are not tested to the end): `j_cal`, `j_gate`, `emf_a` (board 1: −7 % J bias, section 1.17), `j_an`, `j_wth`, `j_ww`, `j_lo` (section 1.15: no difference in the first pass), `stick`, `stick_k`, `stick_y`, `hold_ki`, `hold_tau`, `hold_tol` (section 1.11–1.12), `pulse` (paused, section 1.13).

Checks:
- Firmware build without warnings, core 1 RAM check: no flash references. `smol_ctl_control` 2068 → 1912 bytes (the `kf_lz` division per loop is gone). Loop time on a board not measured.
- Sim with `j_gate 0`, HEAD against the new code: scenario 08 and the motion app moves (3 rounds): 0 diff lines without the config print. Thus the removal changes nothing else.
- New default (ramp 0.5 → 1.0 rev/s), the same values as `j_gb 0.5` in section 1.21:
  - Motion app moves, app sim setup, 30 rounds: no fault, J 54.5 → 60.9 (axis 1), 54.0 → 50.5 (axis 2).
  - Same after the full calibration with δ start sd 1.0: J 57.1 → 58.3, 57.0 → 56.6.
  - Friction case of section 1.18, seeds 0, 1, 2: J 40.9, 40.7, 41.5 (ramps 41.0), hold e_x rms 0.56–0.63 counts.
  - Sequence of section 1.19 (large accelerations), seeds 0, 1, 2: J 40.1–41.2 in all phases (step gate 40.1–41.4), no faults, hold e_x rms 0.55–0.87 counts (step gate 0.55–0.87).

Open: the app sim setup without calibration still drifts slowly (section 1.21). The calibration in the app sim setup is not decided. A board test of the new firmware with a loop time check (ask first).

## 1.23 Board 2 test of the ramp gate with a loop time check (2026-12-02)

Request (user, 2026-12-02): "Yes, run it" (board test of section 1.22 with a loop time check).

Setup: board 2 on hub port 1, board 1 (port 2) off. Stored motor model (`/motor_param.bin`, ramps J 41.17 g·cm²). Two images, each run twice in the order A1, B1, A2, B2:
- A: HEAD 7d6d27c (step gate `j_gate 0.5`, the removed options still present).
- B: the working tree of section 1.22 (ramp gate 0.5 → 1.0 rev/s, options removed).

Each run: the test sequence of section 1.19 (phases A, B, C1, C2, D), the same commands as the morning test 1 (`board2-jdef-2026-12-02.log`, image `fw_jdef.uf2`). Log `board2-jgate-2026-12-02.log`.

**Loop end after the wrap** (`loop_end_delay 0`, all loops of the run, approx. 747 000):

| Run | Mean (µs) | Max (µs) |
|---|---|---|
| A1 | 40.26 | 42.31 |
| B1 | 39.73 | 41.77 |
| A2 | 40.27 | 42.33 |
| B2 | 39.73 | 41.80 |

The ramp gate image is 0.53 µs faster in the mean and in the max (the removed `kf_lz` division, section 1.22). The morning image `fw_jdef.uf2` had max 42.34 µs.

**J estimate (g·cm²) at the end of each phase:**

| Run | Start | A, small currents | B, short fast moves | C1, 1500 rev/s² | C2 + D, 2500 rev/s² |
|---|---|---|---|---|---|
| morning test 1 (`fw_jdef`) | 40.9 | 40.8 | 43.3 | 44.0 | 43.6 |
| A1 | 41.2 | 41.2 | 43.5 | 45.2 | 44.3 |
| B1 | 41.2 | 41.1 | 43.8 | 43.1 | 43.8 |
| A2 | 41.2 | 41.1 | 43.3 | 43.4 | 43.6 |
| B2 | 41.2 | 41.1 | 43.8 | 42.9 | 43.2 |

- No fault, no overrun, no saturation (`sat 0`), no encoder errors in the four runs.
- Hold e_x rms: A 0.70–1.02 counts, B 0.63–1.07 counts. Hold e_x max: A 2.1–3.6 counts, B 1.9–4.0 counts.
- The J increase in phase B (+2.1 to +2.7 g·cm², +5 to +7 %) is the same with both gates. The moves of phase B are mostly above 1 rev/s, thus the ramp does not change them. The cause of this increase is not known (section 1.19).
- In C1 the ramp gate gave a smaller J (42.9–43.1 against 43.4–45.2). Two runs per image are not sufficient to show a difference.

**Audible clicks.** The user reported audible clicks in this test: "this run produces audible clicks that seem like they could be jumps in motor position or very high jerk changes. this was not present before".
- Not diagnosed. The run and the phase of the clicks are not known.
- The logged data does not show the clicks. The status values cover only the holds, and they are the same as in the morning test 1. The trace (`foc_trace 1 now` before the step to −6 rev/s) recorded only 77 ms at a constant −2 rev/s, because the commands arrive with gaps.
- Both images ran the same sequence. The sequence has steps of the acceleration: phase B uses `mot_set a_max 1600` with `j_max` 1 000 000 rev/s³, and the speed steps of C1 and C2 have no jerk limit. These steps can make an audible sound. This is not compared with the morning test 1 by ear.

Board 2 after the test: switching on port 2 (board 1) dropped port 1 to 0.19 V. Port 1 was at 20 V again at 16:21:04, approx. 3 min later.

Open:
- The clicks: which image (A, B or both) and which phase. Then a trace armed at the start of the phase (not `now`), A against B.
- The ramp gate as the committed default (nothing committed).
- The calibration in the app sim setup (section 1.21).

## 1.24 Audible clicks of section 1.23: click test, A against B (2026-12-02)

Request (user, 2026-12-02): "Yes, run it" (click test: images A and B, one phase at a time, a trace at each phase start).

Setup: board 2, board 1 (port 2) off, the images A and B of section 1.23. The sequence of section 1.19 with a pause of approx. 11 s after each move or speed step (the trace dump). Before each phase and each move, the Mac speaks its name (`say`), and the user listened. Trace: 2 loops per sample (0.1 ms), 1536 samples (154 ms). Start at the speed setpoint (`foc_trace 2`) or at once before a motion move (`foc_trace 2 now`). Log `board2-click-2026-12-02.log`, scripts in scratchpad `ck/` (not kept).

**Clicks heard (user):**
- Image A: B3, B5, C1.1–C1.5, C2.1, C2.2. The user stopped image A after C2.2.
- Image B: A4 (perhaps, slight), B3, B5, C1.1. The user stopped the test after C1.2: "both images behave the same, it seems".

Thus the change of section 1.22 (ramp gate) does not cause the clicks.

**Traces** (maximum per trace, change per 0.1 ms sample):

| Move or step | Image | i_q_ref change (A) | i_q max (A) | e max (counts) | Click |
|---|---|---|---|---|---|
| B1 0.075 rev / 34 ms | A, B | 0.040 | 0.37, 0.48 | 14.1, 23.1 | no |
| B2 −0.06 / 22 | A, B | 0.052 | 0.76, 0.73 | 19.9, 19.5 | no |
| B3 0.044 / 15 | A, B | 0.076, 0.086 | 1.09, 1.08 | 19.4, 8.0 | yes |
| B4 −0.1 / 45 | A, B | 0.043, 0.034 | 0.54, 0.61 | 15.3, 13.1 | no |
| B5 0.03 / 12 | A, B | 0.092 | 1.09, 0.96 | 20.5, 15.4 | yes |
| C1 steps, 1500 rev/s² | A, B | 0.70–1.03 | 0.75–1.54 | 1.9–4.4 | yes (all heard) |
| C2 steps, 2500 rev/s² | A | 1.49–1.72 | 1.65–1.85 | 4.1–4.3 | yes |

- **Speed steps (C1, C2):** the speed ramp limits only the acceleration (`smol_foc.c:546`, since 2026-11-20, commit 532d4c2). Thus i_q_ref changes by the full acceleration current in one sample at the start and at the end of each ramp. Example 2 → 5 rev/s at 1500 rev/s²: i_q_ref 0 → 0.99 A in 0.1 ms, 1.02 → −0.01 A in 0.1 ms after 2 ms. Calculated: a_max · 2π · J / k_t = 1500 · 2π · 4.12e-6 / 0.0424 = 0.92 A. These torque steps are the clicks.
- **Short fast moves (B):** the motion app profile changes i_q_ref by at most 0.09 A per sample, but the shortest moves (B3, B5) have the largest current (approx. 1.1 A) and the largest speed changes. Only these two clicked. The motion limit `j_max` is 1 000 000 rev/s³, thus the jerk is limited only by the waypoints.
- The tracking error in the B moves is 8–23 counts (the hold: approx. 3 counts max).
- The morning test 1 (section 1.19) used the same commands. Thus the clicks were probably also present in that test. This is not compared by ear.

Open (not decided):
- A jerk limit for the speed ramp (`foc_speed`), core 1 change, loop time to check.
- A lower `mot_set j_max` in the test sequence.

## 1.25 Jerk limit of the speed ramp (2026-12-02)

Request (user, 2026-12-02): "Yes, add it" (a jerk limit for the `foc_speed` ramp, section 1.24).

**Change** (`smol_foc.c`, speed mode only, position and motion modes not changed):
- New setting `foc_set jerk <rev/s³>`. The default is 100 000 rev/s³, and 0 means no limit.
- The target acceleration is sign(e) · min(a_max, a_s), with e = w_set − v. a_s is the acceleration for which a ramp down at the jerk limit ends exactly at w_set. In discrete form, the speed change of that ramp down from a is a²/2j + a/2, thus a_s = √(2·j·|e| + j²/4) − j/2. The acceleration moves to the target by at most j per loop, and the last step ends exactly at w_set.
- `jerk 0` sets the per-loop limit to 2·a_max: the ramp is then the same as before.
- Core 1 cost: one `vsqrt` per loop in speed mode. Firmware build without warnings, core 1 RAM check: no flash references.
- Python model of the discrete ramp: no speed overshoot. The largest jerk is up to 1.11 times the limit, at the last step.

**Sim** (board 2 plant, full calibration, seed 0, steps 2, 5, 1.5, 4.5, 0 rev/s at 1500 rev/s², then a new start with −5, −2, −6, −1, 0 rev/s at 2500 rev/s², trace 0.1 ms):

| jerk (rev/s³) | Largest i_q_ref change per 0.1 ms (A) | i_q peak (A) | Speed overshoot (rev/s) |
|---|---|---|---|
| 0 | 0.63–1.51 | 1.04–2.07 | 0.21–0.79 |
| 1 000 000 | 0.08–0.21 | 0.55–1.47 | 0.10–0.35 |
| 300 000 | 0.04–0.07 | 0.30–0.82 | 0.08–0.15 |
| 100 000 | 0.03–0.05 | 0.15–0.69 | 0.07–0.09 |

**Board 2** (image `fw_C_jerk.uf2` with the default 300 000, board 1 off, log `board2-jerk-2026-12-02.log`). One FOC start for each jerk value, the C1 steps at 1500 rev/s², a spoken name before each start and each step:
- jerk 0: steps 1, 2, 3 click (user). Trace: i_q_ref change 0.65–0.92 A per 0.1 ms, the same as in section 1.24.
- jerk 1 000 000: "similar" (user), stopped after step 2. Trace of step 1: 0.11 A per 0.1 ms.
- jerk 300 000: skipped (user).
- jerk 100 000: first run: board 2 restarted during the dump of step 1 (see below). Repeat: "100k is better, but there is more of a hard change than yesterday" (user). Trace: 0.022–0.037 A per 0.1 ms, i_q peak 0.21–0.53 A.
- The repeat did not send `foc_set v_max 6.5` (error in the script). Thus v_max was the default 2.5 rev/s, and the steps to 5, 4.5, −5 and −6 rev/s stopped at ±2.5 rev/s. The steps of the repeat are smaller than in the jerk 0 run.
- No fault, no overrun. Loop end after the wrap in speed mode: jerk 0 max 39.01 µs (mean 38.55), jerk 100 000 max 39.01–39.03 µs (mean 38.56). The motion mode max is 41.8 µs (section 1.23). Thus the jerk limit does not change the loop time limit.

The default is now 100 000 rev/s³ (user: "100k is better"). With 1500 rev/s², a 3 rev/s step takes approx. 11 ms (peak acceleration √(j·Δv) = 548 rev/s², below a_max).

**"Harder than yesterday":** the board tests of 2026-12-01 used much smaller accelerations: speed steps at the default `a_max` 50 rev/s² (one test 400 rev/s²) and slow motion moves (2 rev in 1000 ms, approx. 8–12 rev/s²). The acceleration current at 50 rev/s² is approx. 0.03 A. Today: up to 0.5 A with jerk 100 000. Not compared by ear with the same commands on the image of 2026-12-01.

**Board 2 restart** in the first jerk 100 000 run, at a constant 2 rev/s, i_q approx. 0.14 A, during the trace dump: PD request at 161.936 s, then the Accept of the source as a duplicate at 162.164 s (normally approx. 8 ms after the request), the serial port lost at approx. 162.25 s. After that: board uptime 31 s, the FOC off, port 1 at 21 V. Cause not known. A PD hard reset (VBUS off) is possible.

Open:
- An ear comparison on the image of 2026-12-01 against the new image with the same commands, to check if the sound comes from the firmware or from the larger accelerations.
- A jerk limit for the position mode (`foc_move`, `_traj_step`): it also has no jerk limit.
- The PD restart: not analysed.

## 1.26 Tracking error in fast moves: J estimate and detent feedforward (2026-12-02)

Request (user, 2026-12-02): "why is the tracking bad during acceleration?", then "run it" (board test with J fixed and with the detent feedforward off).

**First analysis** (0.1 ms traces of the fast moves of section 1.24, image B):
- Hold: e_x rms 0.6–1.1 counts, max 2–4 counts (1 count = 0.022°).
- Fast moves (0.03–0.1 rev in 12–45 ms, peak 4.8–6.4 rev/s, 370–1540 rev/s²): error rms during the move 3.4–9.7 counts, max 8–23 counts, settle to |e| < 3 counts in 8–45 ms.
- i_q follows i_q_ref closely: the error is not from the current control.
- J/J0 changes by 10–20 % within each move.
- The rest of i_q_ref (i_q_ref minus the acceleration feedforward J0 (1 + δ) a_ref / k_t, `smol_ctl.c:1004`) has no consistent relation to the feedforward: least-squares factor −0.21 to +0.14. The rest also contains the detent feedforward, which the trace does not record.

**Board 2 test** (firmware 28b28fe, board 1 off, log `board2-track-2026-12-02.log`). Four FOC starts, each with the five fast moves of section 1.19 phase B (`mot_set v_max 6.5`, `a_max 1600`), trace 3 loops per sample (0.15 ms) from just before each move:
- N1, N2: the defaults (`j_adapt 1`, `det_ff 1`).
- J: `j_adapt 0` (J fixed at J_0 41.2 g·cm²).
- D: `det_ff 0` (no detent feedforward).

| Setting | e rms during the move (counts) | e max, mean of 5 (max) | Speed error max (rev/s) | Settle (ms) | J/J0 in the moves |
|---|---|---|---|---|---|
| N1 | 6.55 | 13.6 (15.5) | 0.34 | 14.1 | 1.00–1.16 |
| J (J fixed) | 8.56 | 17.8 (24.2) | 0.40 | 14.3 | 1.00 |
| D (no detent feedforward) | 20.18 | 46.5 (62.0) | 0.80 | 20.2 | 0.72–1.22 |
| N2 | 7.16 | 14.7 (17.3) | 0.38 | 11.7 | 0.96–1.11 |

Hold e_x rms before the moves: 0.79–0.88 counts in all settings. No fault, no overrun, no lost trace lines.

Results:
- **The detent torque is the largest disturbance in fast moves.** Without the detent feedforward, the error is 3 times larger (e max 46.5 against 13.6–14.7 counts). The feedforward removes approx. 70 % of it.
- **The J estimate does not cause the error. It makes the error smaller.** With J fixed, e max is 17.8 counts against 13.6–14.7 (+20…30 %). The changes of J/J0 during the moves (section 1.24) are thus not the cause.
- **The remaining error is deterministic.** The error shapes of N1 and N2 (aligned at the move start) have correlations 0.77–0.94 and factors 0.64–0.96. Against D the correlations are only 0.05–0.68: the remaining error does not have the shape of the detent error. The position paths of N and D differ by up to 52 counts (D tracks worse), thus this comparison is not exact.
- Fits of the error against speed, acceleration and jerk: R² 0.25–0.93, coefficients with different signs in different moves. No single term (k_t or J scale, delay) explains the error. The estimated speed `w` comes from the filter (it contains the model), thus the acceleration from `w` is not an independent measurement. The trace has no raw encoder value.

Open:
- The cause of the remaining 12–17 counts (max) in fast moves. Candidates: the detent feedforward at speed (amplitude or phase of the harmonics at the output time), a delay of the torque behind the acceleration feedforward (output time, current control), the feedback stiffness of the LQR weights (`lqr_x` 30 counts for `lqr_i` 0.5 A).
- For this: a trace with the raw encoder position and the feedforward parts (detent, friction, load estimate) in place of the estimate. This needs a change of the trace on core 1 (constant work, loop time to check).

## 1.27 Trace with the encoder position and the feedforward parts, shared memory of the calibration stages (2026-12-02)

Request (user, 2026-12-02): "add it. also use this opportunity to reclaim some RAM from the calibration stages by putting them into a common buffer union as long as they are only used in different stages". "It" is the trace change of section 1.26 (open points).

**Trace** (`smol_foc.c`, `_trace_add`): each sample now has 11 columns. The first 6 columns do not change.

| Column | Value |
|---|---|
| 7 `enc` | Encoder position minus INL, in counts from the trace start (the same origin as x). It is the measurement of the encoder sample time, t_enc (approx. 204 µs) before x. The filter does not change it. |
| 8 `i_acc` | Acceleration feedforward J_0 (1 + δ) a_ref / k_t (A) |
| 9 `i_det` | Detent and ripple feedforward (A) |
| 10 `i_fric` | Friction feedforward on the reference speed (A, 0 if `drag` is off) |
| 11 `i_load` | Load estimate of the filter `kl` (A) |

- i_q_ref minus the sum of columns 8–11 is the feedback part (LQR and hold integrator).
- `smol_ctl_res_t` has the new fields `i_a` and `i_fr`. The state has `inl_m` (the INL value of the last encoder sample). `smol_ctl_control` writes them in each loop.
- The trace RAM is 1537 × 11 × 4 bytes = 67.6 KB (before 43.0 KB).
- Sim check: at 12.6 rad/s the `enc` column is 7.4 counts behind x. The encoder delay gives 6.7 counts.

**Shared memory of the calibration stages** (`smol_cal_mem.c`, `smol_cal_mem.h`):
- One block of 158240 bytes (the size of the largest user, `dyn_mem_t` in `smol_motor_dyn.c`). Each user has its own layout with `_Static_assert` on the size.
- Owners:
  - `ID_CAL`: the sums of `id_cal` and of the terminal sweep.
  - `ID_SQ`: the segment sums of `id_sq`.
  - `DYN`: all buffers of the dyn stages (spin test, speed levels, J pulses, ramps, coasts, torque map, L_q ramps).
- A stage claims the block on core 0 in its prepare. The claim fails, with a warning, in loop state `MOTOR_ID` or `MOTOR_ID_DONE`, or while the result of the calibration sweep prints. The claim sets the block to zero when the owner changes.
- The dumps check the owner. After a stage of another owner, `dyn_dump`, `dyn_speed_dump`, `dyn_tmap_dump` and `dyn_spin_dump` print "no data (the calibration memory holds the data of another test)". The id_sq dump does the same. **Thus: dump the data of a stage before a stage of another owner starts.**
- Not in the block: the results (the current sense table, the motor parameters, the stored model). Also not: the state of core 1 that all stages use, the FOC trace and the motion log.
- `.bss` 481024 → 353228 bytes, with the wider trace. The free RAM after `.bss` (heap included) is approx. 129 KB.

**Sim regression** (the HEAD sim f98b2df against the new sim, the same seed). Scenario: id_cal, id_spin 1000, id_dyn, dyn_spin_dump, dyn_dump, FOC at 2 rev/s with a trace, id_cal, dyn_dump and dyn_spin_dump again:
- First result: the same output up to 1.6 s of the FOC run. Then i_q differed by 1.5 mA, and the two runs diverged by a small amount. x differed by up to 0.15 counts. The second id_cal differed by up to 0.1 mA in 72 of 1200 lines.
- Cause: the new code calculated i_acc in one statement and i_ref = i_acc + i_known + kl in a second statement. The compiler then did not use a multiply-add for i_ref. The result changed by 1 ulp, and the closed loop made this difference larger.
- Fix: i_ref is again one expression. The compiler calculates i_acc a second time (one more multiply).
- Result after the fix: all output is the same bit for bit. This includes the trace columns 1–6 over the full 3 s, both id_cal runs and all dumps. The differences are only the new trace columns and the two dumps after the second id_cal, which now print "no data".
- Each build gives the same output in two runs.

**Code size on core 1** (Os, static count): `smol_foc_step` 803 → 817 instructions, `smol_ctl_control` 508 → 513 instructions (19 more floating point instructions in total). `check_core1_ram.py`: no flash references.

**Board 2 test** (board 1 off, log `board2-trace11b-2026-12-02.log`). The old firmware (28b28fe) and the new firmware with the same sequence:
- `foc_start`, motion mode, the five fast moves of section 1.26 (trace 3 loops per sample), then 1 rev in 450 ms (trace 7 loops per sample).
- `loop_end_delay 0` after `mot_enable` resets the loop end statistics. `loop_end_delay` after the last dump prints them.
- The first run (`board2-trace11-2026-12-02.log`) is not valid. The new dump of 1536 lines needs approx. 15 s (before less than 11 s). The fixed wait of 11 s was too short, thus the next `foc_trace` started during the dump and lines were lost. The last `loop_end_delay` did not run. Also the motion module refused 1 rev in 300 ms (`mot: push error 5 (limit)`). The second run waits for the trace line 1535.

| Firmware | Loop end min / mean / max (µs) | e rms (counts) | e max, mean of 5 (max) | Lost trace lines |
|---|---|---|---|---|
| Old (28b28fe) | 41.180 / 41.383 / 41.867 | 7.26 | 15.1 (17.3) | 0 |
| New | 41.413 / 41.630 / 42.107 | 6.97 | 14.3 (17.2) | 0 |

- The new trace adds 0.24 µs to the loop end. No overrun, no fault. This test does not use the binary queue and log of the motion app, thus its loop end is lower than the 49.00 µs of section 1.26. That value plus 0.24 µs is less than 50 µs, but this is not measured.
- The tracking is the same in the two firmwares, within the variation from move to move.

**New columns in the fast moves** (new firmware, max |value| in each move):
- i_acc 0.25–1.04 A, i_det 0.20–0.21 A, i_fric 0.096–0.098 A, i_load 0.07–0.11 A.
- Feedback part: rms 0.05–0.07 A, max 0.14–0.20 A. Thus the feedforward gives most of i_q_ref.
- `enc` against x: x − enc = v · t_eff with t_eff = 258 µs (252.8–273.0 µs in the six moves), offset 0.00 counts, residual rms 1.2–1.6 counts.

**Finding: the trace column x is one loop ahead of x_ref.** `_trace_add` (`smol_foc.c:594`) runs after `smol_ctl_control`, and `smol_ctl_control` ends with `_kf_predict` (`smol_ctl.c:1067`). Thus x is the prediction for the next loop. x_ref and the control error `ex` are for this loop. Thus t_eff = t_enc (204.2 µs) + 1 loop (50 µs) + 4 µs.
- The error x_ref − x of the trace thus differs from the control error by approx. v · 50 µs (5.2 counts at 6.4 rev/s).
- With x moved back by one loop (x − w · 50 µs), the e rms values of section 1.26 change:
  - N1 6.55 → 7.96 counts, N2 7.16 → 8.60 counts.
  - J 8.56 → 9.97 counts, D 20.18 → 20.25 counts.
- e max changes by less than 1 count. The ratios between the settings of section 1.26 do not change.

**Fix: the trace x is now the estimate before the prediction** (request of the user, 2026-12-03, "Yes, fix it"):
- `_trace_add` gets `ex` and writes x = x_ref − ex. Thus x is the estimate of this loop, at the same time as x_ref and `ex`. Thus the trace column x_ref − x is the control error.
- In the speed mode and the torque mode, `ex` is 0 and x_ref is the estimate of this loop. Thus x is correct in all modes.
- No new column. The loads of `est_i` and `est_f` after the prediction are not necessary: `smol_foc_step` 804 → 799 instructions (count without the literal words, the same `-Os` build before and after). `smol_ctl_control` does not change (503). `check_core1_ram.py`: 52 functions, no flash references.
- Sim regression (the HEAD sim f98b2df against the new sim, the scenarios of this section and of section 1.26): all output is the same as HEAD, but for the new columns, the dumps that print "no data" and the column x.
- Column x in the sim: the old x minus the new x is v · 50.0 µs (median over the samples above 3000 counts/s, 1.7–13 rad/s). This is one loop, as expected. In the speed mode of the sim, x_ref − x is now 0.
- Column `enc` in the sim at 12.6 rad/s: x − enc is now 6.84 counts (before 7.4 counts). The encoder delay t_enc gives 6.70 counts. The fit gives t_eff = 216 µs (median, the sim has the magnet noise of 1.5 counts).
- Board 2 test (2026-12-03, board 1 off, log `board2-tracex-2026-12-03.log`): the sequence of the board 2 test above, first with the firmware before the fix, then with the fixed firmware.

| Firmware | Loop end min / mean / max (µs) | t_eff of x − enc, median (range) | x − enc − w t_enc in the moves, rms | e rms, mean of 5 | e max, mean of 5 (max) |
|---|---|---|---|---|---|
| Before the fix | 41.393 / 41.640 / 42.060 | 261.1 µs (253.1–274.3) | 2.62–3.05 counts | 6.66 (8.02 with x moved back by one loop) | 14.3 (15.4) |
| Fixed | 41.353 / 41.565 / 42.027 | 209.3 µs (203.6–223.4) | 1.56–1.77 counts | 8.60 | 15.1 (20.6) |

- t_eff is now t_enc (204.2 µs) + 5 µs. The difference between the two firmwares is 51.8 µs, approx. one loop. Thus the trace x is now at the time of x_ref.
- x − enc − w t_enc has a mean of −0.23 to +0.43 counts in the moves (before: ±0.9 to ±2.0 counts). The rms is 1.56–1.77 counts in the moves and 1.02–1.16 counts at hold.
- No overrun, no fault, no lost trace lines. The loop end of the fixed firmware is 0.03 µs lower (max) and 0.08 µs lower (mean).
- The e rms of the fixed firmware (8.60) is near the corrected value of the firmware before the fix (8.02). The moves B 1 to B 4 agree within 0.6 counts. Move B 5 (0.03 rev in 12 ms) has 11.13 counts against 8.97 counts. J/J_0 in B 5 is 0.95–1.15 against 1.01–1.14. This is one move in each run. The cause of the difference is not known.
- Analysis scripts that move x back by one loop must not do this with traces of this firmware.

Open:
- The analysis of the remaining tracking error of section 1.26 with the new columns. Not done.
