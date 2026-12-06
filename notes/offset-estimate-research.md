# Online offset estimate of the current sense: research

Date 2026-12-04. Subject: the estimator of [offset-estimate-design.md](offset-estimate-design.md) (`foc_set off_est 1`).
Data: the board logs of 2026-12-04 (`notes/board1-*-2026-12-04.log`, `notes/board2-*-2026-12-04.log`), the TMC6200 datasheet (rev. 1.08), the KiCad PCB `smol-servo-rpi2350-tmc6200`, and sim runs with a scratch copy of the firmware.
Plots: [plots/offset-estimate-research.html](plots/offset-estimate-research.html).

This research used no new board test. All board data comes from the logs of the tests of sections 1.38–1.45 of `stage2-lqg-plan.md`.

## 1 Summary

1. The sim and the board runs in section 1.45 did not use the same settings. The board runs used `cal_use 0` (table off). The sim runs used the default `cal_use 1` (table on). With `cal_use 0` the sim estimate also changes with the speed, by 15–22 mA. Thus the speed dependence is not a board-only effect.
2. The speed dependence comes from a sense error that is a function of the duty (cc). The estimator removes the DC part of this error, which is correct. On board 1 the size and the sign agree with the table-off cc function of terminal A (section 1.42) in most of the speed steps.
3. The large drift in the first FOC run is probably a thermal drift of the TMC6200 input offset after the driver enable. The datasheet value is 20–50 mA/°C at 5 mΩ. The change of the zero reference between runs confirms that the offset is real. The temperature was not measured, so this cause is not proven.
4. Board 1 has a constant residual of approx. (−32, +20) mA between the estimate and the zero reference change. A DC voltage error of the bridge can cause this, but the data cannot separate it from a sense offset.
5. A gate on the reference speed and the measured speed (`off_gate 2`) stops the leak at standstill on board 1. In the sim, o does not change at standstill with this gate.
6. The noise of o with the present integrand is the EMF term. Its amplitude is ψ / (R τ), independent of the speed. A new integrand subtracts ψ · Δ(cos θ, sin θ) / T, the time difference of the flux vector. This difference has no DC part. In the sim, the path of o does not change, and the noise decreases from 1.2–9.2 mA to 0.4–0.7 mA. Thus τ 0.5 s becomes possible (t63 0.55 s instead of 2.15 s).
7. Section 8 ranks the changes:
   1. the gate
   2. the new integrand
   3. a shorter τ
   4. R_eff in the integrand
   5. a FOC-valid cc table
   6. a temperature or 5VOUT measurement

## 2 The end point of the estimator

The estimator integrates e = i_s − u_s / R_fw in the stator frame. R_fw is the firmware R (board 1 1.55 Ω, board 2 1.1 Ω).

The real mean phase voltage is R_eff · i + ΔU. R_eff = R + R_dt. R_dt is the effective resistance of the dead time. ΔU is a DC voltage error of the bridge in the stator frame.

With these terms, the estimator stops at:

o = o_δ + ΔU / R_eff + (R_fw / R_eff − 1) · DC(i_s)

- o_δ is the differential sense offset (the value that the estimator must find).
- ΔU / R_eff is a bias from a bridge voltage error.
- The last term is 0 when the reference has no DC part in the stator frame (constant speed over whole turns). At standstill with a holding current, and during reversals, DC(i_s) is not 0.
- In this simple model, the convergence rate is (R_eff / R_fw) / τ. On the boards R_eff / R_fw is approx. 1.26–1.38 (dead time), in the sim approx. 1.10.
- The sim gives t63 ≈ 1.08 τ (section 7.1). This is slower than the simple model. The sample weights and the current law probably also change the rate.

### The limit of the method

At DC in the stator frame, a sense offset and a bridge voltage error give the same signal. No combination of u and i can separate them.

| Error | Size for 1 mA of o |
|---|---|
| Sense offset at the ADC | 0.1 mV |
| Sense offset at the shunt (5 mΩ, gain 20) | 5 µV |
| Bridge DC voltage | R_eff · 1 mA, approx. 1.1–2 mV |
| Edge time on one terminal (20 V, 60 kHz) | approx. 1–1.7 ns |

Thus an edge time asymmetry of 10 ns between the terminals can give a bias of approx. 6–10 mA. A measurement of the sense offset alone (for example, a zero reference with the bridge off) is the only way to separate the two.

## 3 Verdict per assumption

The numbers refer to the table "Assumptions" in [offset-estimate-design.md](offset-estimate-design.md).

| # | Assumption | Verdict | Evidence |
|---|---|---|---|
| 1 | The offset is constant during τ and does not depend on the operating point. | Does not hold | (a) The first-run drift is 100–150 mA in a few minutes (section 5). (b) A cc-dependent sense error gives a DC part that changes with the modulation depth, thus with the speed (section 4). The estimator follows both, because they are real measurement errors. |
| 2 | The bridge has no DC voltage error in the stator frame. | Partly | A symmetric dead time is an odd function of the current and gives no stator DC (sim E5). An asymmetry of the edge times gives a bias (sim E3: 200 ns gives up to 31 mA). Board 1 has a constant residual of approx. 30 mA that this can explain (section 5.1). |
| 3 | A DC current needs the DC voltage R · i. The inductance and the EMF give no DC part. | Holds, with R → R_eff | The dead time adds R_dt. This changes the convergence rate. It also gives a bias when DC(i_s) ≠ 0 (sim E5: approx. 5 mA at reversals, 12 mA standstill leak on the board 1 plant). The real EMF is the time derivative of the flux vector. Thus its DC part is 0, also with a speed ripple. A model EMF from the filter speed does not have this property (sim E8). |
| 4 | At speed the reference has no DC part. | Holds at constant speed | Reversals and standstill give DC(i_s) ≠ 0. The effect is (R_fw / R_eff − 1) · DC(i_s), approx. 5 mA in the sim. |
| 5 | The channel gains are equal. | No effect on the estimate | A gain mismatch gives only rotating terms, no stator DC. The user decision of 2026-11-19 stays. The 2× component is outside the scope of the estimator. |
| 6 | The common part has no effect on the torque. | Holds | Model property (state b). |
| 7 | The zero reference at the FOC start is correct at that time. | Holds at the start, then the offset drifts | The zero reference changes to the next FOC start. This change has the sign of the final estimate and approx. 75 % of its size (section 5.1). |

## 4 Question 1: why the estimate depends on the operating point

### 4.1 The sim comparison was not like for like

- The board runs of sections 1.44 and 1.45 used `cal_use 0`. The sim runs of the same sections used the default `cal_use 1`.
- The sim plant has a cc-dependent sense error. The sim id_cal table removes most of it, but only when the table is on.
- Sim runs with `cal_use 0` and no disturbance (ref_a, ref_b) show a speed dependence:

| Plant | 1.5 rev/s | 3 rev/s | 6 rev/s | 12 rev/s |
|---|---|---|---|---|
| Board 1 plant (ref_b), o (mA) | (−21, +10) | (−16, +6) | (−7, +3) | – |
| Board 2 plant (ref_a), o (mA) | (−1, −4) | – | (−20 to −24, 0 to +3) | (−22, +3) |
| Board 1 plant, `cal_use 1` (e1base), o1 − truth (mA) | −0.3 | −0.8 | −3.3 | – |

- Thus with the table off, the sim shows the same type of speed dependence as the boards. The sim amplifier model probably has pre-rework values, so the sim size is not a prediction for the boards. It only shows the mechanism.

### 4.2 The mechanism

- A sense error f_p(cc_p) that depends on the duty of terminal p has an even part. Its mean over an electrical turn is a DC value that depends on the modulation depth, thus on the speed.
- The estimator sees this DC value as an offset and removes it. This is the correct action, because it is a real error of the measurement.
- The same error also has rotating parts (2× positive sequence, 1× in dq). The estimator does not remove these parts.
- Sample selection (`smol_isense_sel.h`): sample 0 is valid at cc ≥ 409, sample 1 at cc ≤ 857. At cc 409–857 the filter uses the mean of both samples. Outside this band, it uses a single sample. Thus the error of a single sample has an effect only at high modulation depth (high speed or high current).

### 4.3 Board 1

- Section 1.42 gives the table-off cc function of terminal A: −32 to −57 mA below cc_A 409 (single sample).
- At 6 rev/s, terminal A is below cc 409 for 26–30 % of the time. At 1.5 and 3 rev/s it is never below cc 409.
- The prediction is the mean of g_AC over the segment, projected on A: o shift = (2/3, −1/3) · mean g_AC.

| Speed step | Observed Δo (mA) | Predicted Δo (mA) | Agreement |
|---|---|---|---|
| Run 1 W2, 1.5 → 6 rev/s | (−0.9, −0.6) | (−12.7, +6.3) | No change observed |
| Run 1 W4, 6 → 1.5 rev/s | (+14.4, −0.6) | (+11.6, −5.8) | o1 yes, o2 small |
| Run 1 W4, 1.5 → 6 rev/s | (−19.2, +6.0) | (−12.7, +6.4) | Yes |
| Run 2 W2, 1.5 → 6 rev/s | (−11.6, +7.7) | (−11.3, +5.6) | Yes |
| Run 2 W4, 6 → 1.5 rev/s | (+12.6, −7.2) | (+12.3, −6.1) | Yes |
| Run 2 W4, 1.5 → 6 rev/s | (−8.7, −2.6) | (−12.7, +6.3) | o1 yes, o2 no |

- o1 agrees in sign and approx. in size in 5 of 6 steps. o2 agrees in 3 of 6 steps.
- Run 1 is in the first-run drift (section 5). This adds a slope of several mA per segment.
- Sim E2 has −58 mA on A below cc 409 (board 1 plant). At 6 rev/s, o shifts by (−6 to −9, +3 to +6) mA. This is approx. 55–65 % of the prediction. The reason is the sample weights. In the band with one sample, the weight is lower. Thus the filter uses this sample less.
- Conclusion: the main cause of the speed dependence on board 1 is the cc function of terminal A. The data does not exclude a second, smaller cause.

### 4.4 Board 2

- Up to 12 rev/s the cc of each terminal stays in 470–782. Both samples are valid at all times.
- Thus the single-sample error has no effect. The operating-point dependence is ≤ 15 mA, near the noise of o and the drift.
- The EMF term of the integrand adds a ripple to o. Its amplitude is (EMF / R) / (ω_e τ) = ψ / (R τ), independent of the speed. On board 2 at τ 2 s this is 3.2 mA (rms 2.3 mA). The board 2 noise in section 1.45 is 1.7–3.4 mA rms. Section 7.1 has the details.

### 4.5 Voltage-side causes (sim)

- E3: an extra high-side turn-on delay of 30 ns on terminal A changes o by ≤ 3 mA on both plants. This is at the noise level.
- E3 with 200 ns (board 1 plant) shifts o by (−31, −3) mA at 1.5 rev/s. At 3 rev/s the shift is (−13, −5), at 6 rev/s (−3, −8). The 1× e_q increases to 12–23 mA.
- Thus an edge asymmetry gives a bias that is largest at low speed. The sim gives approx. 0.15 mA/ns at 1.5 rev/s. The static estimate is 0.35 mA/ns. The sim plant has a short effective dead time (approx. 30 ns), so the sim value is probably low.
- The E3 pattern (o1 more negative at low speed) is opposite to the board 1 data (o1 more negative at 6 rev/s). Thus an edge asymmetry does not explain the speed dependence on board 1. It can explain a constant part.

## 5 Question 2: the drift in the first FOC run

### 5.1 The offset is real

The FOC start measures a new zero reference (the baseline). The change of the baseline to the next FOC start, projected on the stator frame, shows the offset change that the sense channels had. The driver was off for approx. 10 s between the runs.

| Run | Final o (mA) | Δbaseline, projected (mA) | Residual (mA) |
|---|---|---|---|
| Board 1 oe run 1 | (−85, +70) | (−65, +49) | (−20, +21) |
| Board 1 tk run 1 | (−113, +87) | (−85, +61) | (−28, +26) |
| Board 1 oe run 3 | (−4, −1) | (+39, −17) | (−43, +16) |
| Board 1 tk run 2 | (−26, +20) | (+11, +4) | (−37, +16) |
| Board 2 tk run 1 | (+74, −61) | (+70, −44) | (+4, −17) |
| Board 2 oe run 1 | (+12, −30) | (+22, −12) | (−10, −18) |
| Board 2 oe run 3 | (−9, −28) | (+8, −7) | (−17, −21) |
| Board 2 tk run 2 | (+24, −16) | (+11, −20) | (+13, +4) |

- In the first runs, the baseline change has the same direction as the final o and approx. 75 % of its size. The offset recovers partly during the 10 s with the driver off.
- Thus the estimator follows a real offset change of the sense channels. It does not follow a model error.
- Board 1 has a constant residual, mean (−32, +20) mA. Board 2 has no constant residual: mean (−2.5, −13) mA, sd approx. 12 mA.
- Possible causes of the board 1 residual:
  - a bridge voltage error (section 2)
  - the cc function of terminal A (section 4.3)
  - the analog scope probes on board 1 (they caused crosstalk into the current samples in the test of 2026-11-28)
- The data cannot separate these causes.

### 5.2 The probable cause: thermal drift of the TMC6200

- The TMC6200 has series shunt amplifiers: CURPHASE = VOFS − ampl · (RSENSE · I + VINOFS).
- Datasheet, VOFSVART (input offset drift): ±0.1 mV/°C typical, ±0.25 mV/°C maximum. At 5 mΩ this is 20–50 mA/°C per channel.
- Thus a temperature change of approx. 2–7 °C is sufficient for 100–150 mA.
- The gate drive heats the IC after the driver enable: approx. 6 · Q_g · 10 V · 60 kHz ≈ 50–60 mW. This is an estimate. The thermal resistance of the IC on this PCB is not known.
- The datasheet recommends a temperature measurement near the IC, or a "floating mean value (AC coupling)" for continuous operation. The online estimator is a form of the second method.
- The large common drift (terminal sum) probably comes from VOFS. On this PCB, VOFS (pin 12) has only C21 100 nF. Thus VOFS is the internal 5VOUT / 3. A change of 1 % of 5VOUT gives approx. 167 mA common on all channels. The common part has no torque effect.

Evidence for the thermal cause:

1. The drift follows the time after the enable, not the speed (alternating run of section 1.38).
2. The drift recovers after 5 min with the driver off (section 1.40).
3. The drift is larger after a long time with the driver off (cold start).
4. The baseline change between runs agrees with the final o (section 5.1).

Not measured: the TMC6200 case temperature and 5VOUT. Thus the thermal cause is probable, not proven.

Proposed board test (needs the user's agreement): a hold at 50 % duty for 10 min after a cold start. Measure the case temperature of the TMC6200 and 5VOUT (or VOFS) each 10 s. Record the terminal values each 10 s with the console. Expected result: the differential offset follows the temperature with 20–50 mA/°C.

Note: the pre-rework data in `amplifier-recovery.md` (2026-11-10, low-state drift up to 1 A) is not valid for the present boards. The VS/VCP rework of 2026-11-30 changed the amplifier supply.

## 6 Question 3: a gate for board 1

### 6.1 The problem

- The gate is open when |ω_e| ≥ 2π · off_wmin (default 5 Hz electrical).
- On board 1 (np 50), 5 Hz electrical is 0.1 rev/s. On board 2 (np 4), it is 1.25 rev/s.
- At standstill with a load, the speed noise of board 1 has sd 0.054–0.070 rev/s (sim, tau_load 0.016 Nm). The gate is open for 6–17 % of the time.
- At standstill, DC(i_s) is the holding current, not 0. Thus each gate opening moves o by (R_fw / R_eff − 1) · i_hold plus the sense error at this duty.

### 6.2 Gate options

Scratch firmware setting `foc_set off_gate`:

| off_gate | Gate open when | Notes |
|---|---|---|
| 0 | \|ω_e\| ≥ ω_min (measured) | Present firmware |
| 1 | \|np · ω_ref\| ≥ ω_min (reference) | No noise. Open in a stall with a speed command. |
| 2 | Both | Recommended. No noise, closed in a stall. |

- ω_ref is the speed reference of `smol_ctl_control`. In the current-only mode the scratch firmware sets it to 0, so the gate stays closed in this mode. This mode needs a separate rule (open decision).
- Cost: one multiply, one absolute value, one compare and one store, approx. 0.03–0.04 µs. Not measured with ctl_bench.

### 6.3 Sim result (E4, board 1 plant, tau_load 0.016 Nm)

| off_gate | Gate open (measured speed) | Mean i_q | o change during the standstill parts |
|---|---|---|---|
| 0 | 6–14 % | 84–116 mA | 0.7–1.6 mA |
| 1 | 11–17 % | 67–83 mA | 0.0 mA |
| 2 | 9–11 % | 30–68 mA | 0.0 mA |

- In E5 (t_on_ns 250, larger R_dt) the standstill leak with off_gate 0 is 12 mA. In E2 and E3 it is 3–3.5 mA.
- With off_gate 1 or 2 the leak is 0 in all runs.
- The section 1.45 board data shows up to 12 mA at standstill on board 1. This agrees with the E5 size.

## 7 Sim experiments

Setup:

- Scratch copy of the firmware and the sim. The project files were not changed.
- Scenarios: made from the tk scenarios of section 1.45 (`tk_a_a1500_e1.scn`, `tk_b_a1500_e1.scn`). `cal_use 0` before `foc_start`, as in the board runs. The generator removed the zero_mv steps, except in E6–E9.
- Windows of each scenario (board 1 plant, board 2 plant):
  - W1: convergence and hold (3 rev/s, 6 rev/s)
  - W2: settled speeds (1.5 and 6 rev/s, 1.5 and 12 rev/s)
  - W3: reversals (±3 rev/s, ±6 rev/s)
  - W4: speed steps (6, 1.5, 6 rev/s, and 12, 1.5, 12 rev/s), with the offset step at 4 s in E6–E9
- Plants: "a" = board 2 plant (42BLF01, np 4), "b" = board 1 plant (stepper, np 50). id_cal runs first in each scenario. Seed 0.
- Files: scenarios `x_*.scn` and logs `log/*_s0.log` in the scratchpad folder `/private/tmp/claude-501/s/851389915369/scratchpad/sim/`. The scratchpad is temporary.

New sim plant parameters (scratch copy only):

- `ccerr_ma[3]`: a sense error that ramps from 0 at cc 457 to the set value at cc 361 and below.
- `hs_on_x_ns[3]`: an extra high-side turn-on delay per terminal.

New scratch firmware settings:

- `off_gate 0|1|2`: the gate (section 6.2).
- `off_src 0–4`: the integrand. The value u' replaces u_s in i_s − u' / R.
  - 0: u' = u_s (present).
  - 1: no u'. The integrand is the voltage disturbance v_e of the filter, divided by R.
  - 2: u' = u_s minus the decoupling voltage (EMF and the ω L cross terms).
  - 3: u' = u_s minus the EMF ω_e ψ, with the filter speed.
  - 4: u' = u_s − ψ · ((cos θ_k, sin θ_k) − (cos θ_k−1, sin θ_k−1)) / T. θ is the output angle of the loop. T is the loop period.

| Run | Plant | Change | Result |
|---|---|---|---|
| ref_a, ref_b | a, b | None (`cal_use 0`) | Speed dependence of o: 15–22 mA (section 4.1) |
| e1base | b | `cal_use 1` | o − truth ≤ 3.3 mA |
| E2 | b | ccerr −58 mA on A | Δo at 6 rev/s (−6 to −9, +3 to +6) mA, 0 at 1.5 and 3 rev/s. 1× e_q: 4–5 mA (off_est 1) against 10–14 mA (off_est 0) at 6 rev/s |
| E3 | a, b | hs_on_x 30 ns on A | ≤ 3 mA |
| E3 200 ns | b | hs_on_x 200 ns on A | Δo (−31, −3) at 1.5 rev/s, (−3, −8) at 6 rev/s. 1× e_q 12–23 mA |
| E4 | b | off_gate 0, 1, 2, tau_load 0.016 Nm | Section 6.3 |
| E5 | a, b | t_on_ns 250 | Reversal shift approx. +5 mA (b), ±3 mA (a). Standstill leak 12 mA (b, off_gate 0) |
| E6 | a, b | off_src 0 and 1, τ 2 and 0.5 s, offset step | Section 7.1 |
| E6 τ 1 s | a, b | off_src 0, τ 1 s, with off_gate 2 | Section 7.1 |
| E7 | a, b | off_src 2, τ 2 and 0.5 s, with off_gate 2 | Section 7.1 |
| E7 load | b | off_src 2, τ 0.5 s, off_gate 2, tau_load 0.016 Nm | o change 0.0 mA at standstill |
| E8 | a, b | off_src 3, τ 2, 1 and 0.5 s, with off_gate 2 | Section 7.1 |
| E9 | a, b | off_src 4, τ 2, 1 and 0.5 s, with off_gate 2 | Section 7.1 |

### 7.1 Integrand and τ (E6–E9)

- The offset step in W4 changes the truth by approx. 67 mA in o1, on both plants.
- Noise: the rms of o about a line in the constant-speed segments of W1 and W2.
- t63 and t90: time after the step to 63 % and 90 % of the change. The end value comes from the off_src 4, τ 0.5 s run (converged). "> 4" means not reached before the speed change at 8 s.

| off_src | τ (s) | Board 2 plant: noise (mA) | Board 2 plant: t63 / t90 (s) | Board 1 plant: noise (mA) | Board 1 plant: t63 / t90 (s) | Path |
|---|---|---|---|---|---|---|
| 0 (present) | 2 | 2.4 | 2.15 / > 4 | 1.2 | 2.19 / > 4 | Straight |
| 0 | 1 | 4.6 | 1.08 / 2.50 | 2.0 | 1.07 / 2.41 | Straight |
| 0 | 0.5 | 9.2 | 0.55 / 1.25 | 3.7 | 0.55 / 1.11 | Straight |
| 1 | 2 | 0.6 | No convergence | 0.1 | No convergence | Wrong end point |
| 2 | 2 | 0.5 | 1.93 / > 4 | 2.5 (max 10) | Overshoot to +78 mA | Turned |
| 2 | 0.5 | 0.5 | 0.50 / 1.12 | 1.7 | Overshoot to +50 mA | Turned |
| 3 | 2 | 0.5 | 1.81 / > 4 | 0.7 | 0.90 / 1.62 | Turned on the board 1 plant |
| 3 | 1 | 0.4 | 0.91 / 2.12 | 0.6 | 0.47 / 0.82 | Turned on the board 1 plant |
| 3 | 0.5 | 0.5 | 0.47 / 1.07 | 0.9 | 0.24 / 0.42 | Turned on the board 1 plant |
| 4 | 2 | 0.5 | 2.15 / > 4 | 0.6 | 2.15 / > 4 | Same as off_src 0 |
| 4 | 1 | 0.4 | 1.08 / 2.50 | 0.6 | 1.10 / 2.45 | Same as off_src 0 |
| 4 | 0.5 | 0.5 | 0.55 / 1.26 | 0.7 | 0.56 / 1.20 | Same as off_src 0 |

- off_src 1 (the v_e integrand) has a low noise, but it converges to wrong values. Board 2 plant W1: (−28, −30) mA against the truth (−49, +2). Board 1 plant: 1× e_q 35–71 mA. Reason: v_e also contains the model errors of L, ψ and the timing, not only the offset. Thus this research rejects this method.
- off_src 0 at τ 2 s follows the truth (intrinsic DC plus step) within approx. 2 mA.
- With off_src 0, τ 0.5 s is 4× faster than τ 2 s, but the noise of o is 3–4× larger.
- The noise of off_src 0 is the EMF term. The integrator turns −ω_e ψ (−sin θ, cos θ) / R into a ripple of amplitude ψ / (R τ). Its rms is ψ / (√2 R τ).
  - Board 2 plant: 2.3 mA at τ 2 s, 9.0 mA at τ 0.5 s. The sim gives 2.4 and 9.2 mA.
  - Board 1 plant: 0.9 mA at τ 2 s, 3.6 mA at τ 0.5 s. The sim gives 1.2 and 3.7 mA.
  - The ripple is parallel to the rotor flux. Thus in the rotor frame it is a constant i_d error of ψ / (R τ), not a ripple.
- off_src 4 subtracts the time difference of the flux vector ψ (cos θ, sin θ). Over a window, the sum of the differences is the end value minus the start value. Thus this term has no DC part, and the end point does not change.
  - The path of o is the same as with off_src 0 (within 1 mA at each time, plot g).
  - The noise is 0.4–0.7 mA at each τ.
- off_src 2 and 3 turn the path of o on the board 1 plant. On the board 2 plant, the path is almost the same as with off_src 0.
  - off_src 2: the cross terms use the filter currents, which contain the offset error. Thus ω_e L · (rotated error) adds a DC part. On board 1 at 6 rev/s, ω_e L / R ≈ 3.3. On board 2 at 12 rev/s it is ≈ 0.2.
  - off_src 3: the offset error gives a 1× torque error and thus a 1× ripple of the filter speed. The product of this ripple and the turning EMF direction probably has a DC part. The time difference of off_src 4 has no such term.

## 8 Proposed changes, ranked

Loop costs are estimates from the instruction count. They were not measured with ctl_bench. The loop end is at approx. 42.5 µs of 50 µs. The present estimator costs approx. 0.45 µs.

| Rank | Change | Expected effect | Loop cost | Risk |
|---|---|---|---|---|
| 1 | Gate on the reference and the measured speed (`off_gate 2`). | Board 1: removes the standstill leak (up to 12 mA). Board 2: no change. | approx. 0.03–0.04 µs | Low. The current-only mode needs its own rule. |
| 2 | Integrand off_src 4: subtract ψ · Δ(cos θ, sin θ) / T. | Noise of o 0.4–0.7 mA at each τ (present: 1.2–2.4 mA at τ 2 s). No constant i_d error ψ / (R τ). Same end point and path. | approx. 10 instructions (2 loads, 2 stores, 2 subtractions, 2 multiply-adds), approx. 0.05–0.1 µs. One constant ψ / T. | Low. Set the stored angle at the FOC start. |
| 3 | τ 0.5–1 s, only together with rank 2. | t63 0.55 s at τ 0.5 s, against 2.15 s at τ 2 s. Faster tracking of the first-run drift and of the cc-dependent DC. | 0 | Low. With off_src 0, a short τ increases the noise 2–4×. |
| 4 | Use R_eff (R + R_dt) in r_inv. | Correct convergence rate. No (R_fw / R_eff − 1) · DC(i_s) bias at reversals and standstill (up to 5 mA in the sim). | 0 (a constant). | Low. R_dt depends on the current amplitude. |
| 5 | A cc table that is valid in the FOC (measured from FOC data). | Removes the rotating parts of the cc error (1× in dq), and the speed dependence of o on board 1 (up to approx. 20 mA). | Table lookup exists (`cal_use 1`) | Medium. The present table does not agree with the FOC data (sections 1.42, 1.43). |
| 6 | Hardware: temperature sensor near the TMC6200, or a 5VOUT / VOFS measurement. | Feed-forward of the thermal drift. The estimator then has only a small residual to follow. | One ADC read, a few µs on core 0 | Medium. Needs a PCB change and a calibration of the temperature coefficient per channel. |

Not recommended:

- The v_e integrand (off_src 1): biased (section 7.1).
- The integrand with the full decoupling (off_src 2) or with the EMF from the filter speed (off_src 3). The path of o turns on board 1 (section 7.1).
- The offset as states of the LQG filter: 5 → 7 states, approx. 3× filter cost, overrun risk. No gain in observability, because the limit of section 2 stays.
- A table of o as a function of the speed: the cc function and the drift change it. The estimator already follows the DC part.

## 9 Open decisions for the user

1. Use `off_gate 2` in the firmware? If yes: which rule for the current-only mode (gate closed, or measured speed only)?
2. Use the flux-difference integrand (off_src 4) in the firmware? This needs a ctl_bench measurement of the loop time on both boards.
3. Which τ? With off_src 4: 0.5–1 s. With the present integrand: 1–2 s.
4. Use R_eff (R + R_dt) in the estimator?
5. Do the board thermal test of section 5.2 (case temperature and 5VOUT during a 10 min hold after a cold start)? This needs a board test.
6. Make a cc table from FOC data, or keep `cal_use 0` in the FOC?
7. Use `cal_use 0` in the sim tk runs, so that the sim and the board runs have the same settings?
8. The board 1 residual of approx. 30 mA: do a test with no scope probes on board 1? This test separates the probe crosstalk from a bridge asymmetry.

## 10 Implementation and tests (2026-12-05)

The user asked for `off_gate 2` and `off_src 4` in the firmware, with a test. Section 9 items 1 and 2 are thus decided. The current-only mode uses the measured speed only (item 1).

### 10.1 Firmware change

Files: `smol_ctl.h`, `smol_ctl.c`, `smol_foc.c` (not committed).

- `foc_set off_gate 0|1|2`: 0 measured speed, 1 reference speed, 2 both. Default 2.
- `foc_set off_src 0|4`: 0 is the old integrand i − u/R. 4 is i − (u − ψ·Δ(cos θ, sin θ)/T)/R, with θ the output angle. Default 4. The command refuses other values.
- The config line of `foc_start` shows `gate` and `src` after `off_tau` and `off_wmin`.
- `smol_ctl_control` calculates the gain of the next update, with the gate: `o_gk` = T/τ or 0. The gate test is `min(|ω_e| − l_m, |np·ω_r| − l_r) ≥ 0`, with no branch. A gate that is not in use has the limit 0. In the current-only mode, ω_r is the measured speed.
- `smol_ctl_measure` reads `o_gk`. It does not calculate the speed test any more.
- `smol_ctl_control` stores u − (ψ/T)·((cos, sin) − (cos, sin) of the last loop) as the voltage of the estimator. `o_kq` is ψ/T, but 0 in the first loop after the FOC start (no last angle). With `off_src 0`, ψ/T is 0, thus both settings do the same work in each loop.

Instruction count (`arm-none-eabi-objdump`, same tree without the change as the base):

| Function | Base | New | Change |
|---|---|---|---|
| `smol_ctl_measure` | 1051 | 1036 | −15 |
| `smol_ctl_control` | 561 | 593 | +32 |
| Sum | 1612 | 1629 | +17 |

- At approx. 2.2 clocks for each instruction (foc-servo.md, loop time), +17 instructions is approx. 37 clocks, 0.25 µs at 150 MHz. The counts include some literal pool words.
- The first version had the gate in `smol_ctl_measure` and a flag for the first loop. It had +47 instructions. The gate moved to `smol_ctl_control`, where |ω_e| is already in a register.

### 10.2 Sim tests

The live sim build (`firmware_rpico/sim/build`), with the scenarios of section 7. Runner and logs: `/private/tmp/claude-501/s/851389915369/scratchpad/sim/live/`.

| Run | Plant | Setting | Noise rms (mA) | W4 step o1 (mA) | t63 (s) | Research build |
|---|---|---|---|---|---|---|
| e9a_t2 | a | gate 2, src 4, τ 2 | 0.5 | −48 → +7 | 1.56 | Same |
| e9a_t1 | a | gate 2, src 4, τ 1 | 0.4 | −48 → +16 | 1.02 | Same |
| e9a_t0.5 | a | gate 2, src 4, τ 0.5 | 0.5 | −48 → +19 | 0.55 | Same |
| d_a_t1 | a | defaults, τ 1 | 0.4 | −48 → +16 | 1.02 | Same as e9a_t1 |
| o_a_t1 | a | gate 0, src 0, τ 1 | 4.6 | −48 → +16 | 0.82 | Same as e6a_s0_t1 |
| e9b_t2 | b | gate 2, src 4, τ 2 | 0.6 | −37 → +19 | 1.59 | Within 1 mA |
| e9b_t1 | b | gate 2, src 4, τ 1 | 0.6 | −35 → +29 | 1.03 | Within 1 mA |
| e9b_t0.5 | b | gate 2, src 4, τ 0.5 | 0.7 | −34 → +32 | 0.55 | Same |
| d_b_t1 | b | defaults, τ 1 | 0.6 | −35 → +29 | 1.03 | Same as e9b_t1 |
| o_b_t1 | b | gate 0, src 0, τ 1 | 2.0 | −34 → +29 | 0.99 | Within 1 mA of e6b_s0_t1 |

- The live build gives the results of the research build. The defaults give the same result as the explicit setting.
- Gate (E4, plant b, tau_load 0.016 Nm): with `off_gate 2`, o does not change at standstill (0.0 mA in W1 and W3). With `off_gate 0`, o changes by 0.1–2.4 mA.
- Current-only mode (`foc_iq`, τ 1, offset step +10 mV on A0). Plant a at 14 rev/s: o1 −45.3 → +21.6 mA (step 67 mA). Plant b at 5–7 rev/s, o1 −40.8 → +23.6 mA. After `foc_iq 0`, o holds within 1 mA. Thus the measured-speed gate works in this mode.
- No fault and no overrun in the sim logs.

### 10.3 Board 2 tests

The user agreed to board tests (board 2, then board 1). Runner: `/private/tmp/claude-501/s/851389915369/scratchpad/board/runog.sh` (a copy of the `runtk.sh` runner of 2026-12-04). It flashes the build, reads `dyn_pstore`, and runs the tracking test (`tk_seq_b2_a1500.txt`, 4 windows) with `cal_use 0` and `off_est 1`. Only port 1 was on. Logs: `notes/board2-og-2026-12-05.log`, `notes/board2-ogbase-2026-12-05.log`.

| Run | Build | off_gate | off_src | τ (s) | Noise rms (mA) | Loop end min / mean / max (µs) |
|---|---|---|---|---|---|---|
| new | New | 2 | 4 | 2 | 1.6 (max 2.2) | 41.913 / 42.139 / 42.740 |
| old | New | 0 | 0 | 2 | 2.7 (max 3.0) | 41.920 / 42.136 / 42.647 |
| fast | New | 2 | 4 | 0.5 | 2.7 (max 3.8) | 41.913 / 42.137 / 42.687 |
| base | Base | (measured speed) | (old) | 2 | 2.9 (max 3.6) | 41.807 / 42.041 / 42.540 |

- No fault, no overrun and no lost trace lines in the 4 runs.
- Loop time: the new build adds approx. 0.10 µs to the mean and 0.11–0.20 µs to the max. This agrees with the instruction count (0.25 µs or less). The settings of the new build do not change the loop time, as expected.
- Noise: `off_src 4` decreases the noise from 2.7–2.9 to 1.6 mA at τ 2 s. The sim gives 2.4 → 0.5 mA. Thus the board has approx. 1.5 mA of noise that is not the EMF term.
- τ 0.5 s with `off_src 4` has the noise of τ 2 s with `off_src 0` (2.7 mA), at 4 times the speed of the response.
- Standstill: o does not change after the motor stops, in all runs. The runner sends the stop command approx. 0.5 s late, thus the analysis window starts during the last part of the motion. Board 2 (np 4) has no gate openings at standstill, as in the research.
- The o paths of the runs are different by 10–30 mA. The board cannot add a known offset step, and the chip temperature increased from 30.3 to 33.1 °C during the test (section 5.2). Thus these differences do not show the accuracy of the integrands.

### 10.4 Board 1 tests

Same runner and sequence (`tk_seq_b1_a1500.txt`), only port 2 on. The base build ran first, the new build last. Logs: `notes/board1-ogbase-2026-12-05.log`, `notes/board1-og-2026-12-05.log`.

| Run | Build | off_gate | off_src | τ (s) | Noise rms (mA) | Standstill o change W1 / W3 (mA) | Loop end min / mean / max (µs) |
|---|---|---|---|---|---|---|---|
| base | Base | (measured speed) | (old) | 2 | 1.9 (max 2.8) | +9.4,−5.2 / +1.2,−1.0 | 40.960 / 41.287 / 41.793 |
| new | New | 2 | 4 | 2 | 1.9 (max 3.3) | 0.0,0.0 / 0.0,0.0 | 41.020 / 41.413 / 42.060 |
| old | New | 0 | 0 | 2 | 1.5 (max 2.7) | +0.9,+0.6 / +1.7,−0.4 | 41.027 / 41.413 / 41.947 |
| fast | New | 2 | 4 | 0.5 | 3.3 (max 4.9) | 0.0,0.0 / 0.0,0.0 | 41.020 / 41.413 / 41.933 |

- No fault, no overrun and no lost trace lines in the 4 runs.
- Gate: at standstill the measured speed is above the limit for 5–17 % of the time in all runs. With `off_gate 2`, o does not change (0.0 mA). With the measured-speed gate, o changes by up to 9.4 mA (base, W1). This is the leak of section 6, now removed on the board.
- Loop time: the new build adds approx. 0.13 µs to the mean and 0.14–0.27 µs to the max.
- Noise: on board 1, `off_src 4` does not decrease the noise (1.9 mA, against 1.5–1.9 mA). The EMF term of board 1 is small: ψ/(√2·R·τ) ≈ 0.9 mA at τ 2 s. A different noise of approx. 1.6 mA is larger. At τ 0.5 s, this noise increases to 3.3 mA. The source of this noise is not known. Possible sources are the duty-dependent sense error with `cal_use 0` and the scope probes (section 4.3).
- The chip temperature increased from 28.0 to 29.8 °C during the new-build runs.

### 10.5 Result

1. `off_gate 2` removes the standstill leak on board 1 (up to 9.4 mA in one hold). On board 2 it has no effect at standstill. The current-only mode works with the measured speed (sim).
2. `off_src 4` gives the same o path as `off_src 0` in the sim. It decreases the noise on board 2 (2.7–2.9 → 1.6 mA at τ 2 s). On board 1 it gives no measurable decrease, because a different noise is larger there.
3. The loop end increases by 0.10–0.13 µs (mean) and by 0.27 µs or less (max). The max loop end of these tests is 42.74 µs (board 2) and 42.06 µs (board 1).
4. τ: on board 2, τ 0.5 s with `off_src 4` has the noise of τ 2 s with `off_src 0`. On board 1, τ 0.5 s gives 3.3 mA. The default stays at τ 2 s (open decision 3).
5. Both boards now run the new build (defaults `off_gate 2`, `off_src 4`, `off_est` still 0). Both hub ports are on.

Not done: the motion app test with the binary queue and log, where the loop end is higher (49.00 µs on board 2, stage2-lqg-plan.md 1.26). With the new trace (+0.24 µs, stage2-lqg-plan.md 1.27) and this change (+0.27 µs or less), the estimate is approx. 49.5 µs. The margin is then approx. 0.5 µs. This is an estimate, not a measurement.
