# Servo and motor model: structure and identification plan (2026-11-19)

This note defines one model for the bridge, the current sense, the motor, the rotor and the encoder. It also defines 3 identification stages:

1. **Static:** pulses and square waves. The rotor does not move more than a small oscillation.
2. **Motion:** the rotor turns at speed.
3. **Online:** the firmware tracks the winding temperature and checks the other parameters during operation.

This note is a design. It does not change code. The draft `firmware_rpico/src/smol_servo_model.c` is the user's file and stays as it is.

Sources: `motor-driver-model-analysis.md` (model errors in the old documents), `simulator-design.md` 4.2 (sim motor model), `motor-id-square-wave.md` 6 (id_sq with the back-EMF fit), `sample0-current.md` 10–13 (amplifier after the VS/VCP rework, pulse test).

## 1. Principles

- **One model for all stages.** The 3 stages identify parameters of the same equations. A later stage starts from the values and the variances of the earlier stage. The estimators of the calibration and of the tracking are different (section 5).
- **The sim is the reference implementation.** The sim plant (`sim_plant.c`) already has most of the terms below. The firmware model is a reduced version of it. Each estimator runs on the sim first, with known parameters and known drifts.
- **Each parameter has a value, a variance and a drift model.** A parameter changes only when the data excites it. Otherwise it follows its drift model and its variance increases.
- **Track as few parameters as possible.** Each tracked parameter can make the model unstable (section 8.2). Operation tracks only one parameter: the ratio ρ_R of the winding resistances to their calibration values. It shows the winding temperature. All other parameters stay fixed after the calibration. Checks find a fixed parameter that no longer agrees with the data, and a new calibration replaces it.
- **Current unit.** The absolute gain of the current channels is not identifiable without an external reference (`motor-id-square-wave.md` 6.1, no DMM calibration). The model uses the nominal gain (20 × 5 mΩ). Parameters that contain the current scale with 1/g. Section 3 marks them with "(g)". The controller uses the same unit, thus the loop gain does not change. A torque in N·m has the gain error (approx. 10–15 %, from R against the LCR value).

## 2. Model

### 2.1 Signal flow

```
duty d_T, VBUS ─> bridge ─> terminal voltages u_A, u_B, u_C ─> 2 windings ─> currents i_1, i_2 ─> torque ─> rotor θ_m, ω
                    │                                             │   ^                                      │
                    └── drive loss V_dt(i_T)                       │   └── back-EMF, dL/dθ <──────────────────┤
                                                                   v                                          v
                                       current sense: v_T0, v_T1 per terminal                encoder: θ_enc (delay, INL)
```

### 2.2 Bridge and supply

- Terminal voltage, mean over a PWM period: `u_T = d_T · VBUS − V_dt,T(i_T)`. T is A, B or C. d_T is the high-side duty.
- `V_dt,T(i)` is the drive loss of a terminal. It is linear for small currents and limited for large currents:
  - `|i| < i_c`: `V_dt = R_dt,T · i`.
  - `|i| ≥ i_c`: `V_dt = t_off · f_pwm · VBUS · sign(i)`, with `i_c = t_off · f_pwm · VBUS / R_dt`.
- Status of the drive loss: the id_sq fits give R_dt 0.41–0.49 Ω for a pair (`motor-id-square-wave.md` 6.5). The DC test shows almost no dead-time loss at 0.3 A (`simulator-design.md` 7.1.1). The sim fits the pulse test with `t_off_ns` 238. These 3 results do not agree yet. The model keeps R_dt as one lumped parameter for each terminal until a test separates the causes.
- VBUS is a measured input in each loop. The bus energy model (`C · dVBUS/dt = I_source − Σ d_T · i_T − I_brake`) is necessary for stage 2, because USB PD cannot take energy back.

### 2.3 Windings (2-phase motor on 3 terminals, shared terminal B)

- Winding 1 is between A and B. Winding 2 is between C and B.
- Winding voltages: `u_1 = u_A − u_B`, `u_2 = u_C − u_B`.
- Terminal currents (positive into the terminal): `i_A = i_1`, `i_C = i_2`, `i_B = −(i_1 + i_2)`. This KCL relation gives one redundant current channel.
- Electrical angle: `θe = Np · θ_m`, Np = 50. The electrical zero is the axis of winding 1.
- Winding axes: `φ_1 = 0`, `φ_2 = 90° + δ_2`. δ_2 is the orthogonality error (nominal 0).
- Flux linkage: `ψ_k = Σ_j L_kj(θe) · i_j + ψ_m · cos(θe − φ_k)`.
- Inductance matrix (as the sim, `simulator-design.md` 4.2): `L_kj = L_ls · δ_kj + L_0 · cos(φ_k − φ_j) + L_2 · cos(2θe − φ_k − φ_j)`. L_2 is the saliency. With φ_2 − φ_1 = 90°, the mutual inductance is only the L_2 term.
- Voltage equation: `u_k = R_k · i_k + dψ_k/dt`.
- Later terms, only if the data needs them: saturation `L_0(|i|)`, eddy-current loss (frequency-dependent L, `motor-id-square-wave.md` 6.1).

### 2.4 Rotor

- Torque: `τ = Σ_k i_k · ∂ψ_k/∂θ_m + ½ · iᵀ · (∂L/∂θ_m) · i − τ_det(θe)`. This form is power-consistent (`motor-driver-model-analysis.md` 5.2). Thus k_t = k_e = Np · ψ_m.
- Detent torque: `τ_det = Σ_h τ_h · sin(4h · (θe − θ_det))`, h = 1, 2. The main harmonic has 4 periods for each electrical period (1 for each full step). θ_det is the offset of the detent position from the winding axis.
- Only stage 2 identifies the detent torque, over a full mechanical turn (spin test). A value from one rotor position also contains the variation between the teeth and the encoder INL at that position. The mean over the 50 electrical periods of a turn removes these errors. Thus stage 1 does not identify the detent torque.
- Motion: `J · dω/dt = τ − B · ω − τ_c · sign(ω) − τ_load`. `dθ_m/dt = ω`.
- τ_load is a state (a random walk), not a parameter. It also absorbs the errors of J, B and τ_c.

### 2.5 Current sense

- Sample s of terminal T (s = 0 at counter 0, s = 1 at TOP): `v_Ts = V0_T + G · R_s · g_T · i_T(t_s) + e_amp,T,s(cc, VBUS) + noise`.
- V0_T: zero voltage. It drifts with temperature and time.
- g_T: relative gain of the channel. Project assumption: g_T is the same in the high and the low state, and it is constant (2026-11-19).
- e_amp: amplifier error after an edge, from the `id_cal` table. The table is valid only near its VBUS (`sample0-current.md` 12).
- The sample time t_s is the hold time. The model calculates i_T(t_s) at that time. It does not treat the 6 samples of a loop as simultaneous.

### 2.6 Encoder

- `θ_enc(t) = θ_m(t − t_d) + θ_0 + INL(θ_m) + noise`.
- θ_0 is the offset between the encoder zero and the axis of winding 1, in mechanical units.
- t_d is the delay of ANGLEUNC plus the read time.
- INL has harmonics at 1 and 2 periods for each mechanical turn. The detent torque has 200 periods for each turn. Thus the 2 effects are at different frequencies, and stage 2 can separate them.
- Noise: approx. 1.5 counts rms (estimate from the sim fit, `motor-id-square-wave.md` 6.3).

### 2.7 Temperature

- Winding temperature: `C_th · dT_w/dt = Σ_k R_k · i_k² − (T_w − T_amb) / R_th`.
- `R_k(T_w) = R_k,cal · (1 + α_Cu · (T_w − T_cal))` (copper).
- `ψ_m(T_r) = ψ_m,cal · (1 − α_ψ · (T_r − T_cal))`. The rotor temperature T_r follows T_w slowly.
- T_amb: the RP2350 chip temperature (`smol_chip_temperature_celsius`) is the only temperature sensor. It shows the board temperature, not the motor temperature.

Constants of the temperature model:

| Constant | Status | What it is necessary for |
|---|---|---|
| α_Cu | Known. A material constant: 0.00393/K at 20 °C. At T_cal it is `0.00393 / (1 + 0.00393 · (T_cal − 20 °C))`. T_cal is not known exactly. An error of 5 K in T_cal changes α_Cu by approx. 2 %. | Only to show the resistance ratio as a temperature (thermal limit). The R tracking does not need it (section 8.2). |
| α_ψ | Not known. NdFeB is approx. 0.0009–0.0013/K. Other magnet materials have different values. The magnet material of this motor is not known. | ψ_m from the temperature |
| T_r against T_w | Not known | ψ_m from the temperature |
| C_th, R_th | Not known | The prediction between updates, and with no current |
| Temperature and VBUS coefficients of R_dt | Not known | R_dt at other temperatures and VBUS |

Until a calibration gives a constant (stage 2, heat test), the model does not use it. Section 8.2 gives the behavior without each constant.

## 3. Parameters

Status of each parameter now, the stage that identifies it first, and what happens to it during operation (section 8.3).

| Parameter | Value now (20 V, board) | Source | Stage | Drift | Online update |
|---|---|---|---|---|---|
| R_1, R_2 (g) | 1.08–1.09 Ω, 1.17 Ω | id_sq, EMF fit, mode 4c | 1 | Temperature, +0.39 %/K | Tracked: the common ratio ρ_R (section 8.2) |
| R_dt,T (g) | 0.41–0.49 Ω (lumped for a pair) | id_sq | 1 | VBUS, temperature | Fixed. New id_sq at a new VBUS. |
| L_0 (g) | 2.64–2.66 mH (A-B), 2.81 mH (B-C) | id_sq, pulse test | 1 | Saturation with current | Fixed |
| L_2 (g) | Not measured. The sim uses 0.05 mH. | C-A s 1.07–1.09 suggests saliency | 1 | None | Fixed |
| ψ_m | 3.4–3.5 mWb (where the rotor moved enough) | id_sq, EMF fit | 1 (rough), 2 | Magnet temperature | Fixed. Check at speed. From ρ_R only after the heat test gives α_ψ. |
| θ_0 | Not measured as an absolute value. The fit gives θ_w −13 to −21° el. relative to the rest position after the alignment. | id_sq | 1, 2 | None | Fixed. Check: a change means an encoder slip. |
| δ_2 | Not measured | — | 2 | None | Fixed |
| t_d | Not determined (a shift of 0–5 loops changes R by less than 1 %) | id_sq fit | 2 | None | Fixed. Check. |
| INL table | Not measured | — | 2 | None | Fixed. Check. |
| τ_h, θ_det (g) | Not identified. At one rotor position, the rest position is approx. 5° el. from the winding axis (A-B). | id_sq angle record | 2 (full turn) | None | Fixed. Check. |
| J (g) | Datasheet 54 g·cm², rotor only | Datasheet | 1 (rough), 2 | Load change | Fixed. τ_load takes the error. Check. |
| B, τ_c (g) | Not measured | — | 2 | Temperature, wear | Fixed. τ_load takes the error. Check. |
| V0_T | 1.85 / 2.03 / 1.98 V at gain 20 | zero_cal | 0 | Temperature, time | Measured again in windows with zero current. KCL sum as a check. |
| g_T | A/B 1.01–1.04, B/C 1.04, C/A 0.98 | id_sq mode 4c | 1 | None (assumption) | Fixed |
| e_amp table | One table at 20 V | id_cal | 0 | VBUS | Selected by VBUS. New id_cal at a VBUS change. |
| C_th, R_th (g) | Not measured | — | 2 (heat test) | None | Fixed |

Consistency check for stage 1: the rotor rings at approx. 285 Hz after a current change (`motor-id-square-wave.md` 6.2). With J 54 g·cm², k_t 0.175–0.225 N·m/A and 0.25 A, the holding stiffness gives only approx. 100–115 Hz. A detent torque of approx. 0.075 N·m is necessary to give 285 Hz. This is more than the typical detent torque of a NEMA17 motor. Thus one of these values may be wrong: the datasheet J, the ring frequency (from a mean angle with 1-count resolution), or the detent torque. Stage 1 step 5 measures the ring with a dedicated test. The ring gives only the total stiffness (current plus detent) divided by J. The detent stiffness comes from stage 2. Thus this check is complete only after stage 2.

## 4. Identifiability rules

- **Absolute current gain.** Not identifiable from current, voltage and angle. ψ_m, θ_0, t_d and all frequencies are absolute. All parameters marked (g) are in the current unit of section 1.
  - Possible reference without a DMM: a bare motor (no load) and the datasheet J. The ring frequency then gives the stiffness in N·m/rad, thus k_t in N·m/A, thus the gain. The accuracy depends on the datasheet J and on the detent table of stage 2. This is an option, not a plan.
- **R and R_dt** are separable only with 2 current levels of the same sign (id_sq). At one constant current, only R + R_dt is observable.
- **R and the zero offsets** are almost collinear at a constant current (the equation-error fit of `motor-id-square-wave.md` 6.2 failed for this reason). The zero offsets must come from bridge-off windows, not from the voltage equation.
- **ψ_m** needs speed. At standstill, the rotor oscillation gives ψ_m only when the motion is large (`motor-id-square-wave.md` 6.3: A-B with 20 ms parts and C-A yes, B-C no).
- **Zero offsets online.** KCL gives one equation for each sample: `Σ_T (v_Ts − V0_T) / (G · R_s · g_T) = 0`. It gives only one combination of the 3 offsets. The other 2 need a window with zero current in all terminals.
- **Detent against INL** separate by frequency (section 2.6).
- **J, B, τ_c against τ_load** separate by frequency. τ_load is a slow random walk. J needs acceleration. B needs different speeds. τ_c needs both directions.

## 5. Estimators: calibration and tracking

The model is the same in all stages. The estimators are different, because the 2 jobs are different.

| | Calibration (stages 1 and 2) | Tracking (stage 3) |
|---|---|---|
| Job | Find the parameters with no prior value, or with a wide range | Follow the one parameter that changes fast during operation: the winding resistance, through the ratio ρ_R |
| Data | A designed test signal, recorded. It is periodic or repeated, thus the mean removes noise. | The operating signals. The excitation is not controlled. |
| Method | Batch output-error fit (Levenberg-Marquardt) over the full record, with several start values, as `bemffit.py` | Scalar Kalman filter for ρ_R. The prediction is a random walk, or the thermal model after the heat test. |
| Parameters | All of section 3, also the structure: topology, L_2, δ_2, θ_0, g_T, the detent and INL tables | Only ρ_R. It sets R_1 and R_2. All other parameters stay fixed. Checks monitor them (section 8.4). |
| Start value | None, or a range | The calibration result and its covariance |
| Where | Core 0, after the test. Seconds of calculation are acceptable. | Sums on core 1 in each loop, update on core 0 in each block |
| Bias | An output-error fit has no bias from the current noise | An error in a fixed parameter (R_dt, V0, L_0) goes into ρ_R (section 8.2) |
| Check | Residual rms, consistency between the pairs, covariance of the fit | Innovation statistics, parameter bands |
| On failure | Repeat the test, or stop with a fault | Keep the last value, give a warning, request a calibration |

- **Hand-over.** The calibration gives the parameter set and its covariance. The covariance comes from the fit: `σ² · (JᵀJ)⁻¹`, with J the Jacobian at the solution. The variance of R sets the start variance of ρ_R. The variances of the fixed parameters set the limits of the checks.
- **Excitation on demand.** At a constant current, an error of R_dt or V0 goes into ρ_R. A square wave on the d-axis current gives 2 current levels, and a constant voltage error then cancels. The tracking estimator can request this square wave when the variance of ρ_R is above a limit. On a stepper, the d-axis current gives almost no torque (only the L_2 term). Thus the rotor does not move.
- **Recalibration.** A check that fails starts a calibration test at the next standstill. The tracking estimator never changes a fixed parameter.
- **State estimator.** The state estimator (θ_m, ω, τ_load, i_1, i_2) is a third part. It is not a parameter estimator. It runs in stage 2 (for the closed loop of the speed levels and the speed ramps) and in stage 3. In stage 2, the calibration fit uses the recorded data, not the state estimate.

## 6. Stage 1: static identification

Condition: the rotor can turn by a few electrical degrees. It does not turn at speed. The alignment of id_sq already moves the rotor by 75–137° el. (`motor-id-square-wave.md` 6.2). That is acceptable.

| Step | Test | Exists | Result | Time |
|---|---|---|---|---|
| 0 | zero_cal, bridge off | Yes | V0_T | 0.25 s |
| 1 | id_cal at this VBUS, or a stored table for this VBUS | Yes | e_amp table | 22 s |
| 2 | id_auto (µs pulses), incremental, with a stop at 3 standard deviations (`motor-id-auto.md`) | Yes | Topology, shared terminal, L for each pair | 0.9–1.5 s on the board, 0.9–4.4 s in the sim (limit 9.3 s) |
| 3 | id_sq on A-B, B-C, C-A with the encoder record, EMF fit on core 0 | Test yes. EMF fit offline only (`bemffit.py`). Incremental estimator in the servo loop without EMF, with a stop at a variance limit (`motor-id-square-wave.md` 6.6). | R, R_dt, L, g_T ratio, ψ_m (if the motion is large), θ_w | 27 s |
| 4 | id_pulse at 2 rotor positions (after 2 alignments 45° el. apart) | Test yes, sequence no | L_0, L_2 | approx. 5 s |
| 5 | Vector steps of ±10° el. around the alignment, current at 2 levels and at 0 | No | θ_0 (rough, one position), ring frequency and decay (total stiffness / J, damping) | approx. 2 s |
| 6 | Consistency checks | No | R and L of C-A against A-B + B-C, gain ratios around the 3 pairs, stored fingerprint of the motor | — |

Output: a parameter set with variances, without the detent table and the INL table. If ψ_m is not determined, the set uses the datasheet value (4.5 mWb, from 0.45 N·m at 2 A) with a large variance. Stage 2 then finds it.

Total time: approx. 58 s. Most of it is id_cal and id_sq. A stored table and a stored parameter set make a shorter start possible (section 9.3). Then a short check (steps 0, 3 on one pair, 6) can replace the full stage.

## 7. Stage 2: identification with motion

Conditions:
- Stage 1 is valid.
- The rotor can turn freely for several turns in both directions. This depends on the application (section 11, decision 2).
- Limits: speed, current, and VBUS rise during braking. The deceleration must be slow, or the brake resistor must take the energy.

| Step | Test | Control | Result |
|---|---|---|---|
| Spin test | Slow rotation, 0.1–0.5 rev/s, at least 1 full mechanical turn in each direction (200 detent periods) | Open loop: a current vector at a constant amplitude turns at a constant rate | Load angle against position: detent table τ_h, θ_det (the mean over the 50 electrical periods of the turn, and the variation between them). Encoder INL table. θ_0 (mean of the 2 directions, the friction cancels). τ_c (difference of the 2 directions). |
| Speed levels | Constant speed, for example 1, 2, 5 and 10 rev/s, both directions | Closed loop on the current, with the stage-1 parameters. Speed PI on the estimated speed. | ψ_m and the EMF harmonics. t_d (the angle error is proportional to the speed and changes sign with the direction). B (q current against speed). L_2 and δ_2 (d and q voltages). |
| Speed ramps | Speed steps, or a chirp of the speed command | As speed levels | J (rotor plus load). Current loop response. Bus capacitance from the VBUS rise. |
| Heat test | Heating run, once for each motor: d-axis current at standstill (no torque) with the d-axis square wave, until T_w is near its end value. Then the speed levels again, hot. | As speed levels | ρ_R against time and power: C_th and R_th (g, because the power has the gain error). ψ_m hot against cold, with ρ_R: α_ψ (with the assumption T_r = T_w at the end of the run). |

Time: approx. 10–30 s for the spin test, the speed levels and the speed ramps. The heat test takes longer: the thermal time constant of a NEMA17 motor is probably 10–30 min (not measured for this motor). A fit of the first part of the curve can make it shorter. The results of the heat test go to storage, thus the heat test runs only once for each motor. For these tests, the sim needs the INL, the encoder delay, a bus capacitor and a load inertia. `simulator-design.md` 6 lists them as "not in the model".

## 8. Stage 3: online tracking

### 8.1 Two time scales

- **Fast, core 1, each loop (20 kHz):** a state estimator for θ_m, ω, τ_load and the winding currents i_1, i_2. It reads the parameters from a parameter block (section 9.1). It also adds the sums for ρ_R and for the checks (sections 8.2 and 8.4) for each block.
- **Slow, core 0, each block (for example 10–100 ms):** the temperature filter and the checks. Core 0 reads the sums, updates ρ_R and its variance, and writes a new parameter block.

This split is the same as in id_sq now: core 1 adds the data, core 0 evaluates it.

### 8.2 Tracked parameter: resistance ratio ρ_R

**Why only one parameter.**
- Each tracked parameter needs its own excitation. Without excitation, its variance increases (with forgetting), and a small error in the data then gives a large step.
- Parameters that are almost collinear drift together in the direction that the data does not observe. Examples: R, R_dt and V0 at a constant current. J and τ_load.
- A tracked parameter is a slow loop inside the control loop. Two slow loops on the same residual can interact.
- A wrong fixed parameter is visible in the residual, and a check finds it. A wrong tracked parameter is not visible when a second tracked parameter compensates it.

**Why the resistance.** It is the largest drift in operation. R changes by +0.39 %/K, thus by approx. 30 % for 80 K. Both windings have approx. the same temperature, thus one ratio gives R_1 and R_2 together.

**The tracked value is a ratio, not a temperature.** `R_k = ρ_R · R_k,cal`. The ratio needs no temperature constant. Only the thermal limit converts ρ_R into a temperature: `ΔT_w = (ρ_R − 1) / α_Cu`. α_Cu is a known material constant (section 2.7).

**Update.** For each winding and each loop, with the fixed parameters at the calibration:

```
r_k = u_k − L_0 · Δi_k / Δt − e_k(θe, ω) − V_dt(i) − R_k,cal · i_k  =  (ρ_R − 1) · R_k,cal · i_k
```

- Core 1 adds Σ i_k · r_k and Σ i_k² for each winding and each block (4 values).
- Core 0 does a scalar Kalman update of ρ_R. The information of the block is `Σ R_k,cal² · i_k²`. With no current, the block gives no update.
- Assumption: both windings have the same ρ_R. Check: the 4 sums also give one ratio for each winding. A difference above a limit gives a warning.

**Without the constants of section 2.7** (before the heat test):
- Prediction: a random walk for ρ_R. Its process noise must allow the fastest heating at the current limit. The value comes from the sim, or from a short heating test.
- With no current, the variance of ρ_R increases. At the next current, the first blocks set ρ_R again. Thus no thermal model is necessary for R.
- ψ_m stays at its calibration value. The EMF check at speed shows its drift.
- R_dt stays at its calibration value. The voltage residual shows its drift.

**With the constants** (after the heat test):
- The thermal model with C_th and R_th predicts ρ_R between the updates and when there is no current.
- ψ_m follows ρ_R with α_ψ and a first-order lag for T_r. This is a calculation, not a second tracked parameter.

**Risks.**
- An error in R_dt, V0 or L_0 goes into ρ_R. The d-axis square wave (section 5) removes a constant voltage error. The sim must show the size of the remaining error.
- After the heat test: ρ_R can move away from the thermal model by more than a limit. Then the check of section 8.4 gives a warning.

### 8.3 Parameters during operation

| Parameter | During operation | Check (section 8.4) |
|---|---|---|
| ρ_R (sets R_1, R_2) | Tracked (section 8.2) | Ratio of each winding. After the heat test: the range of the thermal model. |
| τ_load | State of the state estimator, a fast random walk | Size against the current limit |
| V0_T | Measured again in windows with zero current in all terminals (as zero_cal). Not estimated. | KCL sum in each loop |
| e_amp table | Selected by VBUS from the stored tables | VBUS outside the range of the tables: id_cal at the next standstill |
| R_dt,T | Fixed. New id_sq with the id_cal at a new VBUS. | Residual of the voltage equation |
| L_0, L_2, δ_2, g_T, t_d | Fixed | Residual of the voltage equation |
| ψ_m | Fixed. After the heat test: calculated from ρ_R. | EMF residual at speed |
| θ_0 | Fixed | EMF phase at speed: a change means an encoder slip |
| J, B, τ_c | Fixed | Mean of τ_load against acceleration, speed and direction |
| τ_det, INL tables | Fixed | Mean residual in angle bins at low and constant speed |
| C_th, R_th | Fixed, from the heat test | — |

### 8.4 Supervision

- A check compares the residual with the limit from the calibration variance. A check that fails does not change a parameter. It gives a warning or a fault, and it requests a calibration at the next standstill.
- Examples:
  - R step: connector or winding fault.
  - ψ_m drop: overtemperature or demagnetization.
  - θ_0 change: encoder slip on the shaft.
- The rms of the voltage residual above a limit: the model does not agree with the data in this condition. The temperature filter stops, and the controller uses safe limits.
- The winding temperature estimate gives a current limit.

## 9. Firmware structure

### 9.1 Parameter block

- One struct with all parameters of section 3 and their variances. It has a sequence number.
- Two copies. Core 0 writes the inactive copy, then changes the active index with a barrier (`__dmb()`, as for the zero calibration, `servo-loop-design.md` 7.2). Core 1 reads the active index once at the start of each loop.

### 9.2 Code

- The state estimator and the regression sums run on core 1. They follow the core 1 rules (RAM only, no libm, `tools/check_core1_ram.py`).
- The stage tests extend `smol_motor_id.c`. The EMF fit of `bemffit.py` moves to core 0 (mode 4c).
- The draft `smol_servo_model.c` is not in the build. The user decides if the new code replaces it.

### 9.3 Storage

- The parameter set, its variances, VBUS, the chip temperature and the e_amp tables go to LittleFS (`smol_fs`).
- At start: the firmware loads the set and runs the short stage-1 check. If the check fails (a different motor, or a parameter out of its band), it runs the full stage 1.

## 10. Sim work for this plan

- Free rotor with `cog_offset_deg` and `mag_noise_counts` as a scenario for stage 1 (now `locked 1` is the default).
- Encoder delay and INL.
- Bus capacitor and VBUS rise.
- Winding temperature: R and ψ_m drift with the dissipated power. With this, the online estimator can be tested against a known drift (for example R +30 % in 60 s).
- A load inertia and a load torque.

## 11. Decisions for the user

1. **Form of the tracking estimator (stage 3).** The calibration estimator is a batch fit in all cases (section 5). Option A: a state estimator on core 1 and a separate scalar filter for ρ_R on core 0 (section 8). Option B: one EKF with ρ_R as an additional state. Recommendation: A. It costs less time on core 1, it fits the core split, and ρ_R cannot change when the data does not excite it.
2. **Motion in stage 2.** Can the rotor always turn freely for several turns? If the application has a limited travel or an unknown load, stage 2 needs a different sequence.
3. **Stored parameters.** Use the stored set and a short check at each start (section 9.3), or the full stage 1 at each start (approx. 75 s).
4. **Absolute gain.** Keep the nominal gain (all (g) parameters in the current unit), or try the J-based reference of section 4.
5. **More tracked parameters.** Add a second tracked parameter only if a check shows a drift that ρ_R cannot explain. Candidates: ψ_m (if the rotor temperature does not follow T_w), V0 (if the windows with zero current are too rare).
6. **Heat test (heating run).** It takes minutes, and the motor gets hot. Run it once for each motor, or omit it. Without it, ρ_R works with a random walk, and ψ_m and R_dt stay fixed with checks (section 8.2).

## 12. Proposed order of work

1. Sim: free-rotor scenario and temperature drift (section 10).
2. Stage 1 in the firmware: the EMF fit on core 0, steps 4–6, and the sequence of all steps.
3. The parameter block and its storage.
4. A state estimator (θ_m, ω, τ_load) with the stage-1 parameters, tested on the sim, then on the board at standstill.
5. Current control and stage 2.
6. The ρ_R filter and the checks (sections 8.2–8.4), first on the sim with a known drift.
