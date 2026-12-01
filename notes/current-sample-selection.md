# Current sample selection and sample time (2026-11-27)

Status: implemented, committed 2026-11-29 (fd3b549, review fixes in code-review-2026-11-29.md). PWM ripple correction added (section 3). Sim checks done (section 4). Board 2 tests OK (sections 5.1–5.3). Board 1 has a hardware defect: crosstalk from the terminal B edges into the current samples (section 5.4). The board 1 results are not used for the method.

## 1. Reason

- The ADC samples each terminal 2 times in its PWM period:
  - Sample 0 is `SMOL_SERVO_ADC_HOLD_DELAY_COUNT` (390 clocks, 2.6 µs) after counter 0. The terminal is high around counter 0.
  - Sample 1 is 390 clocks after TOP. The terminal is low around TOP.
- An edge of the terminal disturbs the amplifier for some µs (`amplifier-recovery.md`, `servo-loop-design.md`).
- Sample 0 is valid for cc ≥ 409. Sample 1 is valid for cc ≤ 857. Thus at least one sample is valid over the full cc range.
- Before this change, stage 2 and the FOC used the mean of the 2 samples for each terminal. A mean needs both samples to be valid. Thus all 3 terminals had to stay in cc 409..857: |u| ≤ 0.23·VBUS (2-phase), 0.20·VBUS (3-phase).
- On board 1 (17HS16) at 21 V, this limited the speed levels to approx. 2.5 rev/s and the L_q ramp current to 15 mA (`timing-review.md` 14.2).

## 2. Method (`smol_isense_sel.h/.c`)

One method for all states that switch the bridge. The loop calculates the valid samples, and all users get the same result.

**Valid samples** (`smol_isense_sel_cc`), from the cc of the period of the samples (cc) and of the period before (cc_prev). The loop keeps the cc history (`_cc_hist`, the same as for the offset table):

| Sample | Valid if | Reason |
|---|---|---|
| 0 | cc ≥ 409 and cc_prev ≥ 409 | The fall (at cc) comes after the sample. The rise (in the period before) comes long enough before the sample. |
| 0 | cc = 0 and cc_prev = 0 | No edge (always low) |
| 1 | cc ≤ 857 | The rise comes after the sample. |
| 1 | cc ≥ 1250 | No edge (always high) |
| both | half bridge off | The terminal floats, no edge. |

**Terminal current** (`smol_isense_currents`):
- Both samples valid: the mean of the 2 samples, each minus its own baseline. This is the method from before.
- One sample valid: that sample minus its baseline.
- No valid sample: −(the other 2 terminals), because the sum of the 3 terminal currents is zero. This occurs only after a step of more than 448 cc from one PWM period to the next. Only terminal C can have it, because it is the only terminal with the period before in the last loop. In all sim runs, it did not occur.
- 2 or more terminals without a valid sample: the values of the last loop stay.

**Baseline:** stage 2 and the FOC now keep a baseline for each sample (`base[p][2]`), measured at cc 625 in the settle phase (both samples valid).

**Sample time:** one sample alone is PWM / 4 = 4.17 µs earlier (sample 0) or later (sample 1) than the mean time of the 2 samples.
- The current loops use the skew correction (first order in ω_e) for this.
- `smol_servo_loop_skew_terms` gives the 2 × 2 matrix of each terminal for a skew of 1 s.
- In each loop, `smol_isense_skew` adds the sample time of each terminal to the fixed skew: E = E_fixed + Σ dt_p · E_p.
- The frame time of the current transform (t_cur in stage 2, t_ci in the FOC) does not change. It stays at the mean time of the 2 samples.

**Users:**

| User | Change |
|---|---|
| Overcurrent check (`smol_servo_loop.c`) | Both valid: the smaller magnitude (as before). One valid: that sample. |
| Stage 1 abort check (`smol_motor_id.c`) | The same as the overcurrent check (`smol_isense_check_a`). |
| Stage 1 analyses (pulse, DC, square wave) and the sweeps (`id_rec`, `id_cal`) | No change. They record each sample, because their analysis uses the 2 sample times, and the sweeps measure the samples at all cc. The default tests stay in cc 409..857. |
| Stage 2 (`smol_motor_dyn.c`) | Terminal currents, baseline, skew correction. Output range cc 25..1225. |
| FOC (`smol_foc.c`) | The same as stage 2. |

**Output range:** cc 25..1225, the range of the offset table (`SMOL_ISENSE_OUT_CC_MIN/MAX`).
- 2-phase: |u| ≤ √2·600/1250·VBUS = 0.68·VBUS (13.6 V at 20 V, 14.3 V at 21 V).
- 3-phase: |u| ≤ (1/√3)·1200/1250·VBUS = 0.55·VBUS (11.1 V at 20 V).
- Until 2026-12-01 both limits had a factor 0.95 (0.64·VBUS and 0.53·VBUS).
- 3-phase common voltage (`_out_k` in `smol_foc.c` and `smol_motor_dyn.c`), since 2026-12-01 the one of the design doc figure 12: with h = √3/2·|(u_α, u_β)|, N = h − max if max + min ≥ 0, else −h − min. The phase with the largest |u| is at ±h from cc 625. At the |u| limit, that terminal is at cc 1225 or 25 for 60° el. Before, N = −(max + min)/2 (max and min centered on cc 625). The limit is the same for both. Plot: `three-phase-offset.png` (`three-phase-offset-plot.py`).
- The stage 2 test speeds come from this limit (`_w_emf`: the EMF at 75 % of the limit, at most 30 rev/s). Thus the speed levels and the L_q ramps are now faster:
  - 17HS16 at 20 V: up to approx. 7 rev/s (before 2.5 rev/s). On board 1 at 21 V: approx. 8 rev/s (calculated).
  - 42BLF01: up to 30 rev/s (before 16.7 rev/s).

**Diagnostics:** `loop_timing` prints, for each terminal, the number of loops with both samples, sample 0 only, sample 1 only and no valid sample, since the last start of MOTOR_ID or CONTROL.

**Test build:** `-DSMOL_ISENSE_SEL_ALL_VALID` always uses both samples (the method from before). This is only for the sim with an ideal amplifier (`sense_mode 0`), to compare the 2 methods at the same speeds.

## 3. PWM ripple at the samples, and its correction

### 3.1 Error

- A sample is 2.6 µs after the middle of the high time (sample 0) or of the low time (sample 1), not at the middle. With center-aligned PWM, the ripple current is zero at the middle (the current there is the period mean). Thus a sample contains part of the PWM current ripple.
- With both samples in a zero vector (all terminals high at sample 0, all low at sample 1), the winding voltage is 0 from the middle to the sample. Then the ripple at both samples is r = −u·Δt/L (u: the mean winding voltage or phase voltage, Δt = 333 clocks = 2.22 µs: the hold delay 390 clocks, minus 7 clocks (the hold is earlier than nominal, `amplifier-recovery.md`), minus the terminal edge delay 50 clocks (section 5.2). Before 2026-11-27: 360 clocks, from a gate delay of 30 clocks). Thus **the mean of the 2 samples has this error also**, not only a single sample.
- At speed, u is mostly on the q axis. Thus the measured i_q is too low by approx. |u|·Δt/L: 17HS16 (L 2.44–2.7 mH) approx. 0.9–1.0 mA per V, 42BLF01 (L 0.70–0.75 mH) approx. 3.3 mA per V. On the 42BLF01 at 30 rev/s (5.5 V), this is approx. 18 mA.
- With one sample, other terminals can switch between the middle and the sample. The formula below includes this.

### 3.2 Correction (`smol_isense_rip_t`, `smol_isense_ripple`)

- For each sample j of terminal p: r = Σ_q g[p][q] · D_q,j. The loop gives the cc of all 3 terminals in the PWM period of the samples of p (`smol_isense_sel_t.cc`, from `_cc_hist`).
- D_q,j (clocks): the high time of terminal q in the interval from the middle to the sample, minus Δt · cc_q / 1250. Sample 0: min(Δt, cc) − Δt·cc/1250. Sample 1: clamp(cc − (1250 − Δt), 0, Δt) − Δt·cc/1250.
- g = M · VBUS / (L · f_clk). 2-phase (shared terminal ts, windings ta − ts, tc − ts): rows ta (+1 ta, −1 ts), tc (+1 tc, −1 ts), ts (−1 ta, −1 tc, +2 ts). 3-phase (wye): M = I − 1/3. L: the stage 2 model L (`dyn_set l_mh`), in the FOC the motor parameter L.
- `smol_isense_currents` subtracts r from each sample, after the baseline and before the selection. Thus all users of the terminal currents in stage 2 and in the FOC get the correction. A terminal that is off (floating) in the period gets no correction.
- Core 0 makes g in `_prepare_common` (stage 2) and in `foc_start`. Switch: `dyn_set pwm_rip 0|1`, `foc_set pwm_rip 0|1` (default 1).
- Not included: the ripple mean term (625·d(1−d) per terminal). With the outputs centered at cc 625, it is less than 0.1 mA on the 17HS16 and its mean over a turn on the q axis is 0. A numerical check of ideal PWM (3-phase, 0.1–4.75 V) gave the same values as the formula within 0.1 mA.

## 4. Sim checks (2026-11-27, scratchpad build, logs not kept)

### 4.1 17HS16, speed levels and L_q ramps

Same commands as on board 1 (`dyn_set j_gcm2 54`, `id_spin`, `id_speed`, `id_speed_lq`). Before = the tree before this change.

| Case | \|u\| limit | Highest level | t_d − timing (speed levels) | L_q ramps |
|---|---|---|---|---|
| Ideal amplifier (sense_mode 0), before | 4.6 V | 2.5 rev/s | −1.0 µs | 0.49..1.97 rev/s, ramp current 11.1 mA, L_q 2.93 mH, t_d −4.0 µs |
| Ideal amplifier, after | 12.9 V | 7.0 rev/s | +0.3 µs | 1.37..5.47 rev/s, ramp current 30.8 mA, L_q 3.13 mH, t_d −1.2 µs |
| Response model with `id_cal` table (sense_mode 2), before | 4.6 V | 2.5 rev/s | −1.3 µs | L_q 3.02 mH (sd 0.22), t_d −5.4 µs |
| Response model with table, after | 12.9 V | 7.0 rev/s | +0.4 µs | L_q 3.07 mH (sd 0.09), t_d −0.8 µs |

- The levels that both versions have (0.5..2.5 rev/s) agree within 0.05 mA (ideal amplifier) and 0.5 mA (response model).
- Selection count in the speed levels: approx. 80 % of the loops with both samples, 10 % sample 0 only, 10 % sample 1 only, 0 without a valid sample.
- Without the `id_cal` table (sense_mode 1 or 2), the uncorrected amplifier error dominates the friction values in both versions. Use `id_cal` before a sim check.

### 4.2 Single sample against the mean (ideal amplifier, the same speeds)

| w (rev/s) | i_q, both samples (mA) | i_q, selection (mA) |
|---|---|---|
| +3.52 | 16.26 | 16.28 |
| +5.28 | 18.83 | 18.23 |
| +7.04 | 23.83 | 20.80 |
| −7.04 | −23.16 | −20.41 |

The sim plant friction gives approx. 28.4 mA at 7 rev/s. Thus both methods measure i_q too low at high speed (the ripple, section 3), the single sample by 3 mA more. Section 4.7 has the results with the ripple correction.

### 4.3 FOC, 17HS16 (sense_mode 2 with table, `foc_set v_max 7.5`)

| Step | Before | After |
|---|---|---|
| \|u\| max | 4.64 V | 12.89 V |
| `foc_speed 3` | 3.0 rev/s | 3.0 rev/s |
| `foc_speed 7` | 3.25 rev/s, saturated (2000 of 2000 loops) | 7.0 rev/s, no saturation |
| `foc_speed -7`, `foc_pos 0`, `foc_move 3` | following error fault | at the target, no fault |

### 4.4 42BLF01, 3-phase (sense_mode 2 with table, board 2 stage 2 parameters)

| | Before | After |
|---|---|---|
| \|u\| limit | 3.93 V | 10.52 V |
| Speed levels | up to 16.7 rev/s | up to 30.0 rev/s |
| t_d − timing (speed levels) | −13.6 µs | −9.8 µs |
| L_q ramps | 3.82..15.3 rev/s, L_q 0.263 mH, t_d +2.9 µs | 6.0..24.0 rev/s, L_q 0.273 mH, t_d +0.8 µs |

No terminal without a valid sample. The levels below 2.5 rev/s agree within 0.4 mA.

### 4.5 Full stage 2 sequence (`id_dyn`, 17HS16, sense_mode 2 with table)

The sim plant: J 54 g cm², τ_c 2.0 mN m, B 0.100 mN m s.

| Result | Before | After |
|---|---|---|
| J pulses (k_t 0.175 N m/A, thus the correct value is approx. 42 g cm²) | 31.3 g cm² (0.40..1.58 rev/s) | 19.4 g cm² (1.10..4.40 rev/s, window store full) |
| Speed ramps J | 60.1 g cm² (sd of the mean 2.7) | 55.7 g cm² (sd of the mean 1.3) |
| Coasts τ_c, B | 2.26 mN m, 0.108 mN m s (from 2.46 rev/s) | 2.06 mN m, 0.103 mN m s (from 6.84 rev/s) |

- The ramps and the coasts are closer to the plant values, because the speed band is wider.
- The J pulses are worse. The cause is the wider speed band, not the selection:
  - The J pulse band is 0.125..0.5 of the EMF speed (`_band`, `DYN_JP_W_HI`, `DYN_JP_W_LO`). Thus it grew from 0.40..1.58 to 1.10..4.40 rev/s, and the windows of a pulse are 4 times longer (the window store is full).
  - `id_jpulse 0.31 1.23` (the old band) with the selection: 31.1 g cm².
  - Ideal amplifier, new band: 23.9 g cm² with both samples always (`SMOL_ISENSE_SEL_ALL_VALID`), 23.5 g cm² with the selection.
  - The J pulses give only the start value. The speed ramps set J later.

### 4.6 Stage 1

`id_auto` (17HS16, sense_mode 2 with table) gives the same output before and after. The 8 µs pulses go outside cc 409..857 on terminal A (130 loops with sample 0 only, 130 with sample 1 only). The stage 1 analysis records each sample as before.

### 4.7 Ripple correction (sense_mode 0, ideal amplifier, scratchpad build)

**Stage 2 speed levels, 17HS16** (model L 2.7 mH, plant L 2.44 mH). Friction current in mA. Plant: (τ_c + B·ω) / k_t, without the cogging part.

| w (rev/s) | Correction on | Off | Plant |
|---|---|---|---|
| 0.5 | 10.61 | 9.97 | 10.28 |
| 2.5 | 17.61 | 14.46 | 15.87 |
| 3.52 | 20.93 | 16.46 | 18.73 |
| 5.28 | 24.89 | 18.40 | 23.64 |
| 7.04 | 28.52 | 20.90 | 28.50 |

- Friction from the current: on τ_ci 2.28 mN m, B_i 0.0971 mN m s. Off: 2.21, 0.0580. Plant: 2.0, 0.100.
- t_d − timing (speed levels): −1.8 µs (on), +0.3 µs (off). L_q ramps: 3.04 mH (on), 3.13 mH (off).

**FOC, 17HS16, no cogging, true plant i_q** (`plant_iq`, the time mean of the true winding currents in the rotor frame). i_q in mA.

| w (rev/s) | Plant | Correction on | Off |
|---|---|---|---|
| 1 | 11.70 | 12.9 | 11.4 |
| 3 | 17.26 | 19.3 | 15.1 |
| 5 | 22.89 | 24.9 | 18.0 |
| 7 | 28.58 | 29.3 | 20.8 |

- The load estimate of the FOC at 7 rev/s: +0.7 mA (on), −7.8 mA (off).
- The slope of the error (off) is −0.98 mA/V from 3 to 7 rev/s. The formula gives −0.98 mA/V.

**Stage 2 speed levels, 42BLF01, 3-phase** (model L 0.27 mH, plant L_s = l_ls + 1.5 l_m = 0.27 mH). Friction current in mA.

| w (rev/s) | Correction on | Off | Plant |
|---|---|---|---|
| 0.5 | 29.8 | 28.9 | 29.0 |
| 2.5 | 38.9 | 35.1 | 35.9 |
| 12 | 78.5 | 61.4 | 68.5 |
| 30 | 139.2 | 97.1 | 130.3 |

- Friction from the current: on B_i 0.0220, off 0.0140 mN m s (plant 0.020). τ_ci 1.08 mN m in both (plant 1.0).
- With the board 2 model L (0.75 mH) in this sim, the correction is approx. 2.8 times too small (the sim plant L is not the board 2 L).

**Residual error (approx. +2 mA on the 17HS16, +8..+10 mA on the 42BLF01 at 12–30 rev/s):**
- A fine trace (FOC, 3 rev/s, correction off, `trace` 5 clocks, `adc_log`) gives the ripple of each logged sample against the true period mean current. On the q axis: **−4.13 mA** (formula: −4.2 mA). From the ADC codes: −4.5 ± 0.4 mA (8 mA per code, noise 1 LSB).
- The firmware i_q (correction off) is only 2.3 mA low. Thus approx. **+2 mA comes after the samples**, in the firmware processing. The ripple correction is correct.
- The residual stays the same with: the skew correction off, the current delay off (`foc_set skew 0`, `i_delay 0`), no dead time (`t_off_ns 0`), ideal edges (`c_node 0`, `t_slew_ns 0`, `t_bbm_ns 0`), no cogging. It is in stage 2 and in the FOC, in both directions. Cause not found.

## 5. Board tests (2026-11-27, correction on and off, one board powered)

Board 2 gives the results of this section. Board 1 has a hardware defect (section 5.4), and its results are not used for the method.

Logs (scratchpad, not kept): `rip2/`, `rip4/` (board 2). Scripts: `tools/run_rip_b2.sh`, `tools/run_rip_b2c.sh`.

### 5.1 Board 2 (42BLF01, 20 V, model L 0.75 mH, J 42.4 g cm²)

- Spin test, speed levels and L_q ramps: **no abort, no fault**. |u| limit 10.53 V, levels up to 30 rev/s (before the selection: 16.7 rev/s).
- Sample counts (speed levels): approx. 89 % both samples, 5 % sample 0 only, 6 % sample 1 only, 0 without a valid sample.

| w (rev/s) | Friction current, correction on (mA) | Off (mA) | Difference | −u·Δt/L, Δt 360 (both samples in a zero vector) |
|---|---|---|---|---|
| +12 | 127.5 | 120.3 | +7.2 | 7.3 |
| +18 | 131.4 | 122.8 | +8.6 | 10.7 |
| +24 | 136.8 | 126.7 | +10.1 | 14.1 |
| +30 | 148.4 | 141.0 | +7.4 | 17.5 |
| −12 | −127.4 | −122.3 | −5.1 | 7.3 |
| −30 | −143.7 | −136.7 | −7.0 | 17.5 |

- Above approx. 18 rev/s, the difference is smaller than the zero-vector value. There, more samples are single samples, and the ripple at a single sample is different (other terminals switch). Not checked in the sim at these conditions. The run-to-run scatter is also large (section 5.2).
- Friction from the current: on τ_ci 3.87 mN m, B_i 0.0134 mN m s. Off: 3.91, 0.0108. The earlier coasts (`board2-bringup.md`, from 16.6–16.9 rev/s) gave τ_c 3.59–4.21 mN m, B 0.014–0.023 mN m s. The correction moves B_i toward the coast range. There is no ground truth on the board.
- L_q ramps (6.0 ↔ 24.0 rev/s, ramp current 300 mA): L_q 0.679 mH (on), 0.684 mH (off). t_d − timing: −18.2 µs (on), −17.2 µs (off). Speed levels: −13.1 µs (on), −11.6 µs (off).
- Note: with the old band (9–13 rev/s, `timing-review.md`), the ramps gave t_d − timing +5.5 ± 4.1 µs and the levels approx. +23 µs. The new band (6–24 rev/s) gives approx. −13 to −18 µs. The correction changes this by 1–1.5 µs only. Not analysed.
- After the test, board 2 did not come back after hub port 2 off/on (VBUS 0.23 V). It came on when the user opened the Acroname HubTool app, without a replug.

### 5.2 Edge delay fix and board 2 rerun

Change (`smol_isense_sel.h`): `SMOL_ISENSE_RIP_DT_CLOCKS` = `SMOL_SERVO_ADC_HOLD_DELAY_COUNT` − `SMOL_ISENSE_HOLD_EARLY_CLOCKS` (7) − `SMOL_ISENSE_EDGE_DELAY_CLOCKS` (50) = 333 clocks. Before: 360 clocks (gate delay 30 clocks). Thus the zero-vector ripple −u·Δt/L is 7.5 % smaller: at 30 rev/s on board 2, 16.2 mA instead of 17.5 mA.

Edge delay (the time from the PWM compare edge in the MCU to the 50 % point of the terminal voltage edge):
- Board 2, scope (2026-11-27, after the move to hub port 1): PWMA (digital D7, the MCU signal) gives counter 0. Terminal B (channel D, 10:1) gives the edges, at 10 V (half of 20.35 V), with linear interpolation. 8 ns per sample, 264 ms, 15 839 PWM periods.
- Test: `id_xt 1 400 400 2000 625 1`. In the warmup, all 3 terminals are at cc 625 (no current). In the sweep, B is at cc 400 and 850 in alternate loops (small triangle current). With the known cc of B, the fall delay d_f and the rise delay d_r are separate values.

| Phase | cc_B | Periods | d_f median (p10..p90), clocks | d_r median (p10..p90), clocks | (d_f + d_r) / 2 |
|---|---|---|---|---|---|
| Warmup, no current | 625 | 3596 | 54.8 (52.3..57.3) | 55.9 (53.4..58.5) | 55.4 |
| Sweep | 400 | 4000 | 54.8 (52.3..57.3) | 56.0 (53.5..58.5) | 55.3 |
| Sweep | 850 | 4000 | 54.6 (52.2..57.1) | 56.0 (53.5..58.4) | 55.3 |

- Thus on board 2 the mean edge delay is **55.4 clocks (369 ns)**. The rise is 1.2 clocks slower than the fall. The small sweep current and the cc do not change the delay.
- The distribution of each edge is a flat box approx. 6 clocks (40 ns) wide, wider than the 8 ns resolution. The TMC6200 counts BBM in steps of its internal clock (42 ns). Thus it probably synchronizes its inputs to that clock, and each edge has a uniform jitter of one clock period. The ripple model uses the mean.
- Board 1: I analysed the earlier B sweep capture (32 ns per sample, `id_xt 1 200 440 100 625 2`, 17HS16) with the same method. Result: (d_f + d_r) / 2 = 53.0 clocks (p10..p90 50.5..55.0). Only the mean is available, because the cc of each period is not known. The value of 50.4 clocks from before came from an older analysis of the fall only.
- Check of the sample period: the board 2 capture, decimated to 32 ns (each of the 4 sample phases), gives 53.3 clocks (median 53.0..53.2). Thus the 32 ns analysis is approx. 2.1 clocks low. At the same sample period, the two boards agree within 0.3 clocks. The boards have the same DRV_CONF (0x00080004: BBMCLKS 4 = 168 ns, DRVSTRENGTH 2), VBUS 20 V and the same probes.
- Both measurements are at a phase current near zero. At this current, both edges of a terminal are hard switched: the node voltage changes only when the second FET turns on, after the BBM time. With a phase current, the current itself moves the node at the turn-off of the first FET, before the BBM time. The current out of the terminal moves the fall forward, the current into the terminal moves the rise forward. The other edge stays hard switched. The inductance sets only the current at the edge (DC part and ripple). The sweep current (approx. 50 mA peak to peak at cc 400/850) is too small to show the advance.
- The sim plant has this model (`simulator-design.md` 7.1.1): a hard edge at `t_bbm_ns` + `t_on_ns` = 268 ns, and a swing from `t_off_ns` 238 ns. The value 238 comes from the board DC test (2026-11-18, board 1): the current is zero at a duty error of −20 to +130 ns, thus almost no dead-time loss at 0.3 A. With this fit, the advance is approx. 30 ns (4.5 clocks), and the middle of the high time moves by approx. 2 clocks (0.7 % of Δt). This is negligible.
- But the `id_sq` fits give R_dt 0.41–0.49 Ω for a pair (`servo-motor-model.md`), and this is a larger dead-time loss. The 2 results do not agree yet. Section 6, item 7.
- The sim hard edge (268 ns ramp start, centre approx. 278 ns) is approx. 90 ns (14 clocks) before the board 2 value of 369 ns. `t_on_ns` is not changed.
- Datasheet budget for the hard edge (TMC6200 Rev. 1.08, single-line mode, BBMCLKS 4, DRVSTRENGTH 2), not adequately explained yet:
  - Input synchronization to the TMC6200 clock (24 MHz, 41.7 ns): 0–42 ns for one stage (mean 21 ns), 42–83 ns for 2 stages. The measured jitter box (approx. 40 ns) agrees with one clock period.
  - BBM: 4 × 42 = 168 ns.
  - Reaction delay t_DLY: 65 / 85 / 110 ns (min / typ / max). The datasheet gives it for singleline=0 only.
  - FET switching to the 50 % point: approx. 5–10 ns (Q_gd approx. 2.4 nC at 800 mA). Estimate.
  - Sum of the mean delays: 21 + 168 + 65 + 5 = 259 ns (one stage, t_DLY min) to 63 + 168 + 110 + 10 = 351 ns (2 stages, t_DLY max). With t_DLY typ.: 284 ns (one stage) and 326 ns (2 stages). The measured 369 ns is 18 ns above this range. (Before 2026-11-27, later: 260–370 ns. The 370 ns used the maximum of the synchronization, 83 ns, not its mean. That is not correct for a mean delay.)
- **BBMCLKS sweep** (board 2, 2026-11-27, `cfg_set bbmclks` 4, 6, 8, 12, not saved, then 4 again; the same capture and `id_xt` as above; scratchpad `tools/run_bbm_b2.sh`, `ana_bbm.sh`, logs `bbm/`):

| BBMCLKS | BBM (datasheet) | d_f (clocks) | d_r (clocks) | Mean (clocks / ns) |
|---|---|---|---|---|
| 4 | 168 ns | 54.8 | 56.0 | 55.4 / 369 |
| 6 | 252 ns | 67.2 | 68.3 | 67.8 / 452 |
| 8 | 336 ns | 79.4 | 80.7 | 80.1 / 534 |
| 12 | 504 ns | 104.2 | 105.3 | 104.8 / 699 |

  - Linear fit (medians of the warmup and the sweep at cc 400 and 850): slope 6.17 clocks = **41.1 ns per BBMCLKS** for the fall and the rise. Residual max 0.09 clocks. Thus the BBM step is one period of a 24.3 MHz clock (datasheet 42 ns, 24 MHz). The jitter box (sd 1.8 clocks, thus a uniform width of approx. 6.2 clocks = 41 ns) is also one clock period.
  - Intercept at BBMCLKS 0: fall 30.1 clocks (201 ns), rise 31.3 clocks (209 ns), mean **30.7 clocks (205 ns)**. This is the part outside the BBM count: the input synchronization, t_DLY, the FET switching, and an offset of the BBM count if the TMC6200 counts one more clock than BBMCLKS. The sweep cannot separate these.
  - Datasheet values for the intercept: synchronization 21 ns (one stage) or 63 ns (2 stages, mean), t_DLY 65–110 ns, FET approx. 5–10 ns. Sum: 91–141 ns (one stage) or 133–183 ns (2 stages). The measured 205 ns is 22–72 ns above the 2-stage range, or one clock (41 ns) of a BBM count offset plus a value in the range. Not determined.
  - Thus the delay is 205 ns + BBMCLKS × 41.1 ns, without current. The BBM part (164 ns at BBMCLKS 4) is explained. The 205 ns is measured, but its parts are not explained.
  - At BBMCLKS 8 and 12, the fall at cc 850 comes earlier in part of the periods (p10 71.0 and 73.1 clocks, against 77.0 and 101.7 at cc 400). At cc 850 the small triangle current flows out of B at the fall. With a long BBM, this current has time to move the node before the low side turns on. This is the current effect of the swing model, at approx. 50 mA peak to peak. It agrees with the sim model qualitatively. Not analysed further.
- **DRVSTRENGTH sweep** (board 2, 2026-11-27, BBMCLKS 8 = 336 ns for a margin against cross-conduction at a slow turn-off, DRVSTRENGTH 3, 2, 1, 0, not saved, then BBMCLKS 4 and DRVSTRENGTH 2 again; scratchpad `tools/run_drv_b2.sh`, `slew.py`, logs `drv/`). Warmup (no current):

| DRVSTRENGTH | Gate current on / off (datasheet) | d_f (clocks) | d_r (clocks) | Mean (clocks) | Terminal 20–80 % rise / fall |
|---|---|---|---|---|---|
| 3 (strong) | 1200 / 1800 mA | 78.9 | 80.0 | 79.5 | 6.6 / 6.6 ns |
| 2 (medium) | 800 / 1200 mA | 79.7 | 80.9 | 80.3 | 7.1 / 7.2 ns |
| 1 (weak+TC) | 400 / 600 mA | 80.0 | 80.7 | 80.4 | 8.0 / 8.4 ns |
| 0 (weak) | 400 / 600 mA | 80.0 | 80.7 | 80.3 | 7.9 / 8.4 ns |

  - DRVSTRENGTH 1 is the same as 0 below the over-temperature prewarning level (datasheet). The two captures are different files and agree.
  - From weak to strong, the delay changes by 0.9 clocks (6 ns). The terminal transition (20–80 %) is approx. one sample (8 ns) at all settings, thus not resolved. Thus the FET switching (gate charge to the Miller plateau and the swing) is less than approx. 10–15 ns of the 205 ns.
  - Conclusion: the 205 ns is a latency inside the TMC6200 in single-line mode (input synchronization, t_DLY, and possibly one more BBM clock). It does not depend on DRVSTRENGTH. The external probes cannot separate it further. The datasheet t_DLY (65–110 ns) is for singleline=0 only, thus the datasheet has no value for this mode.
  - Model of the edge delay without current: **205 ns + 41.1 ns × BBMCLKS** (board 2: 369 ns at BBMCLKS 4). Both parts are measured, and their causes are known to the level of the TMC6200 (an internal latency and the BBM count).
- **TMC6200 clock sweep** (board 2, 2026-11-27): does the BBM count have extra clocks? A timing test at one clock cannot separate counted clocks from a fixed analog delay, because both add a constant. A change of the clock separates them: the counted part scales with the clock period T_clk, the analog part does not.
  - Method: FCLKTRIM (FACTORY_CONF 0x08, bits 4..0, volatile, OTP default 14) set to 14, 10, 6, 2 with the new test command `drv_fclk` (only lower values than the first value read, thus only a longer BBM time; driver disabled. Since 2026-11-29 there is no limit, a change with the driver enabled is permitted, and the init sets the OTP value, see code-review-2026-11-29.md 2.2). At each value, BBMCLKS 4 and 8, DRVSTRENGTH 2, the same capture and `id_xt` as above, warmup (no current). Scratchpad `tools/run_fclk_b2.sh`, `ana_fclk.py`, `plot_fclk.py`, logs `fclk/`. Restored: FCLKTRIM 14, BBMCLKS 4.

| FCLKTRIM | T_clk from the BBMCLKS slope | f_clk | Jitter box width (√12·sd) | Delay at BBMCLKS 4, fall / rise | Intercept at BBMCLKS 0 (mean) |
|---|---|---|---|---|---|
| 14 | 41.4 ns | 24.2 MHz | 41.6 ns | 365.6 / 373.6 ns | 204.0 ns |
| 10 | 44.0 ns | 22.8 MHz | 44.1 ns | 381.2 / 389.2 ns | 209.4 ns |
| 6 | 46.4 ns | 21.6 MHz | 46.5 ns | 398.4 / 404.7 ns | 215.9 ns |
| 2 | 48.6 ns | 20.6 MHz | 48.8 ns | 413.5 / 420.6 ns | 222.6 ns |

  - The jitter box width is T_clk at each clock (within 0.4 ns). Thus the jitter is the uniform wait of one synchronization stage (mean 0.5 T_clk).
  - Fit of the intercept: **I = 96.7 ns + 2.58 × T_clk** (sd 6.8 ns and 0.15 clocks, residual max 0.7 ns). Fall: 84.0 ns + 2.79 T_clk. Rise: 109.4 ns + 2.37 T_clk. The fall/rise difference is less than 2 sd.
  - Thus outside BBMCLKS there are 2.58 ± 0.15 counted clocks: 0.5 (the synchronization wait) + **approx. 2 more clocks** (integer test below). **The BBM path has approx. 2 extra clocks, not one.** The test cannot tell whether they are an offset of the BBM counter or more register stages (for example a 2-stage synchronizer and one count offset). Both are clock periods, and the model does not need the difference.
  - The analog part (approx. 100 ns) is not comparable with the datasheet t_DLY (65–110 ns). t_DLY starts at the LS/HS input pin and ends at the start of the gate driver output change (singleline=0). The analog part starts at the internal turn-on command (the end of the BBM count) and ends at the start of the switch-node slope. Thus it contains the gate charge until the FET conducts (DRVSTRENGTH changes it), and t_DLY does not. The spread of t_DLY (45 ns) is approx. one clock period, thus t_DLY probably includes the input synchronization (0..1 T). Not confirmed by the datasheet. The datasheet has no delay value for single-line mode.
  - Check with the earlier minimum pulse test (`amplifier-recovery.md` 3.4, board 1, terminal A, BBMCLKS 4): the output pulse starts at 253 ns (20 %) and is complete at 293 ns (100 %), a transition of one clock. 6 clocks (BBMCLKS 4 + 2) are 250 ns. This agrees with 2 extra clocks. (Board 1 data. The defect of section 5.4 does not change a terminal pulse.)
  - The extrapolation to T_clk = 0 is long (the clock range is 41–49 ns), thus the split of 205 ns into 97 ns and 2.58 clocks has the sd given above.
  - A clock count is an integer, thus the free fit value 2.58 is a fit result, not a physical count. With k = n + 0.5 (n whole clocks plus the mean synchronization wait), the analog part a = I − k·T_clk must be the same at all 4 clocks: k = 1.5 gives a 141.9..149.7 ns (spread 7.8 ns, with a trend), **k = 2.5 gives a 99.5..101.1 ns (spread 1.6 ns, no trend)**, k = 3.5 gives 52.5..59.1 ns (spread 6.6 ns, with a trend). Thus n = 2 whole clocks, and the analog part is 100.2 ns (fall 97.1 ns, rise 103.4 ns).
  - **Model of the edge delay without current: t = 100 ns + (BBMCLKS + 2) × T_clk + a uniform wait of 0..1 T_clk (mean 0.5).** At the default clock (41.4 ns) and BBMCLKS 4: 100 + 6.5 × 41.4 = 369 ns. Each part has a cause: t_DLY and the FET (analog), the synchronization wait (0.5 clock), approx. 2 clocks of driver logic, and the BBM count.
  - Figure: `img/board2-edge-delay-fclk-2026-11-27.png`. Panel B shows the integer model (k = 2.5, a = 100.2 ns) and, for comparison, k = 1.5 and k = 3.5.
  - Figure of the method on the raw signals (one period, overlays of 400 periods at the fall and the rise, the histograms with the model box, the parts of the model): `img/board2-edge-delay-method-2026-11-27.png` (scratchpad `tools/plot_method.py`, capture `bbm/cap40`). The same method with PWMB, the overlays aligned on the terminal B 10 V crossing (t = 0), and a zoom on the outgoing-FET step: `img/board2-edge-delay-method-pwmb-2026-11-27.png` (`tools/plot_method3.py`, capture `dig/onb0`). With this alignment, the step is sharp at −140 ns (fall) and −131 ns (rise), and the PWMB edges spread over one TMC6200 clock. Thus the jitter is between the MCU and the TMC6200 clock, not between the step and the edge. Comparison at all sweep settings (BBMCLKS 4–12, FCLKTRIM 2–14 at BBMCLKS 4 and 8, DRVSTRENGTH 0–3; PWMA reference, 3596 warmup periods each), with the same alignment: `img/board2-edge-delay-settings-2026-11-27.png` (`tools/edge_cache.py`, `tools/plot_edge_cmp.py`). The step is on the model line (BBMCLKS·T − 30 / 39 ns + 5 ns) at all BBMCLKS and clock settings. The compare box is on the model box, and its width follows T. DRVSTRENGTH moves only the step of the weak rise (approx. 20 ns later). At BBMCLKS 12 the fall plateau drops by approx. 1 V in the approx. 450 ns between the step and the edge (both FETs off). Not analysed.
  - **Clock model with the BBM period = BBMCLKS × T** (2026-11-28, scratchpad `tools/clk_model.py`, `clk_model.json`; DRVSTRENGTH 2 captures). T per FCLKTRIM is the slope of the step → slope-start time against BBMCLKS (mean of fall and rise): 41.23 ns (24.26 MHz, FCLKTRIM 14), 43.72 ns (22.87 MHz, 10), 46.22 ns (21.63 MHz, 6), 48.59 ns (20.58 MHz, 2). The intercept of this line is the same at all 4 clocks, thus the slope is T with no extra clock.
    - Model, from the compare instant: sync 0..1 T + 2 T to the turn-off command (a clock edge). Outgoing path: + t_off to the step (50 %). Incoming path: + BBMCLKS × T to the turn-on command, + t_on to the slope start, + 4.9 / 5.0 ns to 10 V.
    - Constants: t_off 123.3 ns (fall), 139.3 ns (rise), sd 0.4–0.5 ns over 10 captures, no trend with T. t_on − t_off −30.5 ns (fall), −38.6 ns (rise), sd 0.2–0.3 ns. Thus t_on 92.8 ns (fall), 100.6 ns (rise).
    - The model gives all 20 measured 10 V delays (BBMCLKS 4–12, FCLKTRIM 2–14) within 1.4 ns.
    - DRVSTRENGTH changes t_on − t_off: fall −28.2 (3), −30.5 (2), −36.0 ns (1 = 0). Rise −36.8, −38.6, −58.5 ns.
    - Figures: the method figure (`tools/plot_method4.py`) and the comparison figure (`tools/plot_edge_cmp2.py`) now draw the BBM period as BBMCLKS × T between the turn-off and turn-on commands. `img/board2-bbm-delay-2026-11-27.png` (`tools/plot_bbm_delay2.py`): the step → slope-start time minus BBMCLKS × T.
  - (Not correct, see the outgoing-FET step below: the 2 clocks come before the turn-off.) Hypothesis for the 2 whole clocks (datasheet figure 3.5): the effective BBM time starts only after the gate of the outgoing FET is off. If the logic samples this gate-off state with its clock, the outgoing path (t_DLY 65–110 ns plus the gate discharge, approx. 10–25 ns estimated from the 1200 mA off current) is rounded up to whole clocks and scales with T_clk. 2 clocks at all 4 clocks need 48.6 ns < gate-off time ≤ 82.8 ns. t_DLY min + the discharge (75–90 ns) is at the top of this range. The DRVSTRENGTH sweep (off current 600–1800 mA) gave no step of one clock at 24 MHz, thus the gate-off time stays below 82.8 ns also with the weak setting. The 5–7 ns change in that sweep then comes from the turn-on of the incoming FET (after the count, analog). Test: a higher clock (FCLKTRIM above 14, with BBMCLKS increased to keep the BBM time ≥ 168 ns) must give a step to 3 clocks when 2 T_clk is shorter than the gate-off time. `drv_fclk` does not allow a higher value now.
- **Check of the reference: PWMB instead of PWMA** (board 2, 2026-11-27, digital D7 moved to PWMB, J5-07, GPIO 26; scratchpad `tools/run_edgeB_b2.sh`, `edgeB/cap40`; BBMCLKS 4, 24.2 MHz). The D7 pulse width is 1250 clocks in the warmup and 800 / 1700 clocks in the sweep, thus D7 is PWMB.
  - Delay from PWMB (median, ns): fall 366.0, rise 374.3. From PWMA (`bbm/cap40`): 365.6, 373.3. The difference is +0.4 ns (fall) and +1.0 ns (rise). Two PWMA captures at the same settings differ by up to 0.3 ns. Thus the skew between the PWMA and PWMB pins is below approx. 1 ns, and PWMA is a valid reference for terminal B.
  - The outgoing-FET step agrees too: fall 226.2 ns (PWMB) / 225.9 ns (PWMA) after the compare instant, rise 243.2 / 242.1 ns.
  - Digital input check (scratchpad `tools/run_dig_b2.sh`, `dig/off`, `dig/onb0`, scripts `tools/dig_check2.py`, `dig_glitch_t.py`, `spi_glitch.py`). A new capture confirms D7 = PWMB (60 kHz, widths 1250, 800 and 1700 clocks). Bridge off: D0–D6 are clean, with the expected signals (D0 and D1 16.66 µs, D2 50 µs, D3 CSn 12.5 µs, D4 SCLK 0.70 µs, D5 MOSI, D6 MISO). Bridge on: the same signals. The 8–24 ns glitches at the terminal edges are probing artifacts (user, 2026-11-28). Remove runs of up to 3 samples before an edge analysis.
  - Delay from PWMB in the new capture (`dig/onb0`, ns after the compare instant): fall: outgoing off 226.0, slope start 361.0, 10 V 365.9. Rise: 242.8, 368.8, 373.9. The same as `edgeB/cap40` within 0.4 ns. The delay does not change with cc_B (400, 625, 850) within 0.2 clocks.
- **Outgoing-FET step and slope timing** (board 2, 2026-11-27, later):
  - Capture at 2 ns: only channel D (terminal B) and digital port 0 (scratchpad `tools/cap_fast.py`, `run_fast_b2.sh`, `fast/b40`; 2 ns is the minimum with one analog channel and one digital port). BBMCLKS 4, warmup, 2700 edges, each aligned on its interpolated 10 V crossing.
  - The slope: 10–90 % 7.8 ns (fall) and 7.9 ns (rise), 2.1 V/ns. The line through 10 % and 90 % gives the slope start 4.8 ns (fall) / 5.0 ns (rise) before the 10 V crossing and the slope end 4.9 ns after it. The levels are −0.45 V and 20.3 V, thus 10 V is the 50 % point within 0.1 V (0.05 ns).
  - Before each edge there is a step (datasheet figure 3.5): before the fall the node rises to +0.8 V above its level (peak), then approx. +0.2 V. Before the rise it falls to −0.75 V (peak), then approx. −0.35 V. This is the turn-off of the outgoing FET: a small current moves the node toward the body diode until the incoming FET turns on. The full −1.2 V / +1.2 V diode level of figure 3.5 needs a larger current.
  - Step time t_off: the 50 % point of the first step peak (script `tools/step.py`). The 2 ns and the 8 ns capture agree within 0.4 ns (fall 139.6 / 139.7 ns, rise 130.9 / 131.2 ns before the 10 V crossing). Thus all 8 ns captures of the sweeps (PWMA reference) give t_off too.
  - **Part 1, compare instant to outgoing FET off: fall 121 ns + 2.54 T, rise 139 ns + 2.50 T** (all 4 clocks, residual max 1.0 ns). It does not change with BBMCLKS (4, 6, 8, 12: 225.9–227.1 ns fall, 242.1–243.1 ns rise at 24.2 MHz).
  - **Part 2, outgoing FET off to the incoming slope start: fall 0.995 × BBMCLKS × T − 30 ns, rise 0.999 × BBMCLKS × T − 39 ns** (all clocks and BBMCLKS 4..12, residual max 1.2 ns). A free fit gives only 0.07–0.11 T more, thus no extra clock in this part.
  - Thus the 2.5 clocks outside BBMCLKS (0.5 synchronization wait + 2 clocks) are all **before** the outgoing FET turns off: in the input path and the logic. **The figure 3.5 hypothesis (a clocked gate-off detection before the BBM count) is wrong.**
  - Part 2 is 30–39 ns shorter than the BBM count. Thus the BBM count starts before the outgoing FET is visibly off: at the turn-off command, not after a gate-off detection. The turn-off time of the outgoing FET (driver delay and gate discharge, D) is inside the count. The time from the end of the count to the slope start (O) gives O − D = −30 ns (fall: high side off, low side on) and −39 ns (rise: low side off, high side on).
  - DRVSTRENGTH (BBMCLKS 8, 24.2 MHz), part 1 / part 2 / sum, fall: strong 219.8 / 301.6 / 521.4, medium 227.2 / 299.2 / 526.4, weak 234.5 / 293.8 / 528.3 ns. Rise: 235.1 / 293.0 / 528.1, 242.5 / 291.6 / 534.1, 262.0 / 271.3 / 533.3 ns. A weaker gate driver turns the outgoing FET off later (more for the low side: +19 ns from medium to weak), and part 2 becomes shorter by almost the same time. This confirms that the turn-off is inside the BBM count. The sum changes by 5–7 ns only (the turn-on of the incoming FET).
  - Model (no current, slope start): t_start = 2.5 T + BBMCLKS × T + a0 + O, with a0 + O = 91 ns (fall) / 99 ns (rise) (part 1 analog + part 2 constant). a0 (input path to the turn-off command) and D, O are not separated.
  - Figure: `img/board2-edge-step-2026-11-27.png` (scratchpad `tools/plot_step.py`).
  - The 10 V (50 %) point is the volt-second centre of a linear slope. Thus it is the correct instant for the ripple correction and the output time. The slope start is the correct instant for the driver chain.
- Figure of both sweeps, the jitter boxes and the values in use: `img/board2-edge-delay-sweeps-2026-11-27.png` (scratchpad `tools/plot_delay.py`). The fit to the per-setting medians of the warmup gives 204.6 ns + 41.3 ns × BBMCLKS, the same within 0.5 ns.
- Before 2026-11-28, the firmware had 2 constants for this delay without a measured basis: `SMOL_LOOP_GATE_NS` 200 ns in the output time (an estimate from the range 0.1–0.3 µs in `timing-review.md`), and `SMOL_ISENSE_EDGE_DELAY_CLOCKS` 50 (333 ns, the old board 1 fall at 32 ns).
- **Firmware edge delay model** (2026-11-28, replaces both constants): `smol_servo_edge_delay()` (`smol_servo_loop.c`), constants `TMC_FCLK_HZ`, `TMC_FCLK_TOL`, `TMC_EDGE_LOGIC_CLOCKS`, `TMC_EDGE_ANALOG_NS`, `TMC_EDGE_ANALOG_SD_NS` (`smol_servo_parameters.h`).
  - Mean: (2.5 + BBMCLKS) / f_CLK + 100 ns, with the nominal f_CLK of 24.0 MHz (datasheet) and the configured BBMCLKS. At BBMCLKS 4: 370.8 ns (board 2: 365.9 fall, 373.9 rise, mean 369.9 ns).
  - The MCU cannot measure the TMC6200 clock at runtime. The datasheet gives 23–25 MHz at 50 °C ("roughly ±4 %"), and typ. 23.4 MHz at −50 °C and 24.2 MHz at 150 °C. Board 2 runs at 24.26 MHz. Thus the model uses the nominal clock and puts the clock error into the variance.
  - Constant error (sd): the clock as a uniform error of ±4 % on the counted clocks ((2.5 + BBMCLKS) T × 0.04 / √3, 6.3 ns at BBMCLKS 4), and the analog part 4.5 ns (half the fall/rise difference, 4.0 ns, and the board 1 / board 2 difference, 2.0 ns). Total 7.7 ns at BBMCLKS 4. Not included: DRVSTRENGTH other than 2 or 3 (weak: the rise approx. 20 ns later), and the phase current (item 7).
  - Jitter of each edge: the input synchronization, uniform 0..1 T, sd T / √12 = 12.0 ns. It changes from edge to edge.
  - Uses: the output time `u_time_ns` (now 108.70 µs, before 108.53 µs), with its sd `u_time_sd_ns`. The ripple Δt (`smol_isense_rip_t.dt`, set in `smol_isense_rip_init()` from the model): 327.4 clocks at BBMCLKS 4 (before 333).
  - Variances: the FOC current filter adds the voltage noise of the edge jitter to kf_v: the sd per loop is VBUS × 2 j / (T_pwm √3) (2 terminals of a winding, 3 PWM periods per loop), 16.7 mV at 20 V. This is small against kf_v 0.5 V (0.1 % of the variance). The stage 2 reports (L_q ramps, speed levels) give the sd of the timing (7.7 ns) next to t_d − timing. The constant error is a bias, thus it is not process noise. In the FOC it gives a voltage angle error w_e × 7.7 ns, below 10⁻⁴ rad at all test speeds.
  - Not in a variance: the ripple correction. The constant error (7.7 ns, 1.2 clocks) changes the correction by 0.35 %. The jitter (12 ns) gives a current noise of VBUS × j / L per edge near the sample, approx. 0.3 mA at 20 V and 0.75 mH, small against kf_i 50 mA.
- The board 2 terminal sweep (section 5.3) shows its crosstalk at approx. cc 329 and 922. Board 1 has its crosstalk at the same cc. This agrees with the small difference.
- Before 2026-11-28 the firmware used 50 clocks (Δt 333). With the board 2 value of 55 clocks, Δt is 328 clocks: the correction is 1.5 % smaller, approx. 0.25 mA at 30 rev/s. This is much smaller than the run-to-run scatter below. The edge delay model above now sets Δt (327.4 clocks).
- Figure: `img/board2-edge-delay-2026-11-27.png`. Scripts: scratchpad `tools/run_edge_b2.sh`, `ana_edge.py`, `ana_edge_center.py`.

Board 2 ran the sequence of section 5.1 again, with hub port 1 off: **no abort**. Selection count in the speed levels: approx. 89 % both, 5 % sample 0 only, 6 % sample 1 only, 0 none (as in section 5.1).

Comparison with section 5.1 (Δt 360 clocks). Friction current (mA):

| w (rev/s) | 5.1: on − off | Rerun: on | Rerun: off | Rerun: on − off | −u·Δt/L, Δt 333 |
|---|---|---|---|---|---|
| +12 | +7.2 | 127.6 | 121.8 | +5.7 | 6.8 |
| +18 | +8.6 | 131.7 | 121.8 | +9.9 | 9.9 |
| +24 | +10.1 | 134.6 | 126.0 | +8.6 | 13.1 |
| +30 | +7.4 | 143.2 | 139.7 | +3.5 | 16.2 |
| −12 | −5.1 | −126.4 | −122.4 | −4.0 | 6.8 |
| −30 | −7.0 | −141.2 | −139.3 | −1.9 | 16.2 |

| Result | 5.1 on | 5.1 off | Rerun on | Rerun off |
|---|---|---|---|---|
| Speed levels psi_m (mWb, R fixed) | 7.061 | 7.086 | 7.054 | 7.104 |
| Speed levels t_d − timing (µs) | −13.1 | −11.6 | −12.7 | −11.7 |
| Friction τ_ci (mN m), B_i (mN m s) | 3.87, 0.0134 | 3.91, 0.0108 | 3.82, 0.0131 | 3.90, 0.0111 |
| L_q ramps L_q free (mH) | 0.679 | 0.684 | 0.673 | 0.640 |
| L_q ramps t_d − timing (µs) | −18.2 | −17.2 | −18.0 | −14.0 |
| Spin test friction (mA) | 184.3 | – | 181.6 | – |

- The "off" path does not use Δt. Thus the off columns show the run-to-run scatter: friction current 1.3–2.6 mA, L_q 0.044 mH, t_d − timing in the ramps 3.2 µs.
- The expected effect of the Δt change is −7.5 % of the correction: approx. −0.5 to −1.3 mA. This is smaller than the scatter. The runs show no measurable effect of the delay fix.
- At ±30 rev/s, the on − off differences are 3.5 and 1.9 mA in the rerun, and 7.4 and 7.0 mA in section 5.1. But the off values alone change by up to 2.6 mA between the runs.
- t_d − timing (approx. −12 µs in the levels, −14 to −18 µs in the ramps) is the same as in section 5.1. The correction changes it by approx. 1 µs. The Δt change does not explain it.

### 5.3 Terminal sweep (`id_xt`)

`id_xt [terminal] [lo] [hi] [loops] [base] [warm_s]`, an option of the calibration sweep in `smol_motor_id.c`. It measures the crosstalk from the edges of one terminal X into the samples of the other terminals.
- Terminal X steps cc lo..hi up and down. The other 2 terminals stay at base. Their edges are far from the holds.
- X has the cc of the step in even loops and the mirror 2·base − cc in odd loops. Thus the mean winding voltage is zero. The step covers the sample 0 zone, and the mirror covers the sample 1 zone.
- Core 1 sorts each sample by the cc of X in the PWM period of that sample (`smol_isense_sel_t.cc`). Thus the output delay does not matter. Core 0 prints the count, the mean minus the baseline, and the sd for each cc.
- No RAM for more arrays: the sweep uses the up array for the sums and the down array for the counts.

Board 2 (VBUS 20 V, board 1 off). The 42BLF01 has a low L, thus 2 smaller sweeps per terminal (triangle current approx. 0.4 A peak to peak):
- Sample 0 zone: `id_xt <t> 260 400 100 470 2` (the step 260..400, the mirror 540..680, the other 2 terminals at cc 470).
- Sample 1 zone: `id_xt <t> 860 1000 100 780 2` (the step 860..1000, the mirror 560..700, the other 2 at cc 780).
- Figure: `img/board2-terminal-sweep-2026-11-27.png`.

Result: the sd of one sample of the other terminals. The baseline sd is approx. 30 mA for B and C, 80–110 mA for A.

| Sweep terminal | Sample 0 zone | Sample 1 zone |
|---|---|---|
| A | B0 to 110 mA at cc 329, C0 to 47 mA | B1 to 91 mA at cc 922, C1 to 42 mA |
| B | C0 to 87 mA at cc 329, A0 to 139 mA (no clear peak) | C1 to 75 mA at cc 922 |
| C | B0 to 87 mA at cc 329 | B1 to 80 mA at cc 922 |

- **Board 2 has only a small crosstalk.** The sd is at most 0.14 A, and the mean shifts by at most 0.17 A. No sample has an sd above 0.3 A.
- The edges of all 3 terminals cause it, at approx. cc 323..340 and 915..925.
- Without the motor (`id_xt 1|0|2 200 440 100 625 2`, figure `img/board2-terminal-sweep-nomotor-2026-11-27.png`): the same small values. The largest sd is 139 mA (A1, sweep B), the largest mean shift 0.22 A.
- The `id_cal` scatter of board 2 at these cc is 0.3–0.4 A. The crosstalk is below 0.14 A. Thus the scatter comes mostly from the own edge of each terminal.
- Thus the selection needs no check of the edges of the other terminals on board 2.

### 5.4 Board 1 (17HS16): hardware defect, crosstalk from terminal B

Board 1 aborts at high speed with the present firmware. The cause is a board 1 hardware defect. The method does not change for it.

Observations (21 V and 20 V, J 54.7 g cm²):
- Stage 2: the abort check stopped the speed levels (approx. 8 rev/s) and the L_q ramps 5 times. It was always terminal C, +3.59 to +7.06 A (limit 3.54 A).
- FOC (`foc_set v_max 7.5`): fault "current above the limit" at the step to 6 rev/s.
- Scope (PicoScope 3405D: SOA, SOB, SOC, terminal B, 2 abort captures): a terminal B edge near a hold disturbs all 3 SO channels by 5–23 A, SOC the most. The edge is from approx. 0.2 µs before to 0.05 µs after the hold. The edges of A and C do not. In both captures, the terminal B fall is at the sample 0 hold in the last 3 PWM periods before the abort. Figure: `img/board1-crosstalk-2026-11-27.png`.
- Terminal sweep (`id_xt 1|0|2 200 440 100 625 2`, figure `img/board1-terminal-sweep-2026-11-27.png`): the edges of terminal B give an sd above 0.3 A. The zones are cc_B 297..341 (sample 0) and 913..955 (sample 1), peak 4.1 A (C1). The edges of A and C give below 0.2 A.
- Without the motor (figure `img/board1-terminal-sweep-nomotor-2026-11-27.png`): the same values (C0 4.08 A, C1 4.05 A). Thus the motor wiring does not cause it.
- Supply current (hub port, each terminal off in turn, scratchpad `tools/supply_test.py`): each switching terminal adds 9.6–9.9 mA. A, B and C agree within 0.4 mA. Thus a cross-conduction in half bridge B above approx. 4 nC per edge is not probable.
- Board 2 gives approx. 1/30 of this crosstalk, from all terminals (section 5.3). The user found no visual difference between the boards.

Possible causes (not tested):
- The ground or supply path of the TMC6200 at half bridge B. For example the switching loop, a GND connection, or the VS rework wire.
- The TMC6200 of board 1 itself (an internal coupling of the B driver into the amplifiers). Board 1 ran for a long time with VS floating before the rework.
- A scope measurement can separate these. Measure VS, VBUS at the bridge, and the TMC6200 GND against the board GND, at a B edge and at an A edge.

For board 1, a temporary guard made a sample not valid when any terminal had an edge near the hold. The guard is removed. In the 3-phase output, the highest and the lowest cc are symmetric about 625, and the 2 guard zones were also symmetric. Thus at 30 rev/s, the guard removed both samples of all terminals in most loops. Board 2 aborted there.

### 5.5 Board 2 (42BLF01): speed level aborts with the scope probes connected (2026-11-28)

Since 2026-11-28, board 2 aborts in the speed levels near +30 rev/s. Board 2 is on hub port 1 with the scope probes (SOA, SOB, SOC, terminal B) and the digital probes, since 2026-11-27 approx. 17:00.
- 6 runs, all with an abort 18.8–19.7 s after the start of the speed levels: terminal C 3.37 to 5.61 A (5 times), terminal A −3.53 A (1 time). Limit 3.36 A.
- The firmware is not the cause. The build of 2026-11-27 20:55 (before the edge delay model) aborts at the same place. The abort comes also with the ripple correction off, and with J 42.4 g cm² set.
- Scope capture of the abort (33 M samples at 32 ns, delayed trigger; figure `img/board2-abort-crosstalk-2026-11-28.png`):
  - The median current of ±0.3 µs around each hold is below 0.5 A on all 3 channels. Thus the phase current is small, and the abort current is not a real current.
  - In the last 3 PWM periods before the stop, cc B is 918–927. The terminal B rise is 0.02–0.08 µs before the sample 1 hold. The scope point values at the hold are up to −19 A (SOC). SOA and SOB are also disturbed. The ADC sees approx. 1/4 of the point value (see the sweep capture below).
  - In the periods before, the rise is 0.06–0.16 µs after the hold, and the samples are clean.
- Terminal sweep of terminal B, as in section 5.3 (figure `img/board2-terminal-sweep-B-2026-11-28.png`, log `board2-terminal-sweep-B-2026-11-28.log`):

| Sample | 2026-11-27 (section 5.3) | 2026-11-28 |
|---|---|---|
| C1 | sd to 75 mA at cc 922 | sd to 3.92 A at cc 929, > 0.3 A at cc 914..953 |
| A1 | – | sd to 1.27 A at cc 923 |
| C0 | sd to 87 mA at cc 329 | sd to 3.45 A at cc 324, > 0.3 A at cc 299..338 |
| A0 | sd to 139 mA | sd to 1.28 A at cc 331 |

- The zones and the size are now as on board 1 (section 5.4: cc_B 297..341 and 913..955, peak 4.1 A on C1).
- Timeline of 2026-11-27: the board 1 abort captures (scope probes on board 1) 12:31–12:40. The board 2 sweeps of section 5.3 (board 2 on hub port 2, without the scope probes) 13:59–14:16. The board 2 run with no abort at 30 rev/s 16:08 (hub port 2). After that the move of board 2 to hub port 1 and the scope probes.
- Thus the large crosstalk from the terminal B edges was seen on the board with the scope probes connected, on both boards. A cause in the probe setup (for example the terminal B probe or its ground lead) is possible. Not tested. If it is confirmed, section 5.4 (the board 1 defect) is also not a board defect.
- Terminal B sweep without the terminal B probe (the SO probes and the digital probes stay; log `board2-terminal-sweep-B-noBprobe-2026-11-28.log`, figure `img/board2-xt-probe-cmp-2026-11-28.png`). Peak sd of one sample:

| Sweep | A0 | C0 | A1 | C1 |
|---|---|---|---|---|
| 2026-11-27, hub port 2 (section 5.3) | 0.14 A | 0.09 A | 0.11 A | 0.08 A |
| 2026-11-28, all scope probes | 1.28 A | 3.45 A | 1.27 A | 3.92 A |
| 2026-11-28, without the terminal B probe | 0.45 A | 0.45 A | 0.42 A | 0.50 A |
| 2026-11-28, without the scope probes (the digital probes stay) | 0.13 A | 0.09 A | 0.11 A | 0.08 A |

  - The terminal B probe causes most of the crosstalk: without it the peaks are 3–8 times smaller, and the zones are narrower (cc approx. 325..340 and 913..930).
  - The peaks are still 3–6 times the values of 2026-11-27. The C1 floor is also higher (approx. 85 mA against 35 mA). The SO probes and the digital probes are possible causes of the rest. Not tested.
- Scope capture during the terminal B sweep without the terminal B probe (the same commands as above, 8 ns, no clipping; figures `img/board2-xt-scope-vs-adc-noBprobe-2026-11-28.png`, `img/board2-xt-traces-noBprobe-s0-2026-11-28.png`, `img/board2-xt-traces-noBprobe-s1-2026-11-28.png`; logs `board2-xt-scope-noBprobe-s0|s1-2026-11-28.log`):
  - Again the scope mean over 48 ns that ends at 2.59–2.60 µs fits the ADC best (log rms 0.14–0.37). Peak sd scope / ADC: A0 0.41 / 0.50 A, C0 0.38 / 0.48 A, A1 0.40 / 0.47 A, C1 0.37 / 0.53 A. The point value at +2.55 µs is approx. 3 times the ADC value.
  - Traces: at each terminal B edge, SO A and SO C get a short pulse of approx. 50–80 ns with a small ringing. SO A approx. +4 A at the fall and −4 A at the rise, SO C approx. ±3 A. With the probe, both channels rang to ±15–20 A for approx. 0.3 µs.
  - SO C also has bursts of approx. ±2 A at the time of the PWMB command edge (approx. 0.37 µs before the terminal edge). A cause in the PWMB GPIO edge or its digital probe is possible. Not tested. The ADC window does not see them in these zones.
- Without the 4 scope probes (log `board2-terminal-sweep-B-noscope-2026-11-28.log`), the sweep is the same as on 2026-11-27 (section 5.3), also the C1 floor (35 mA). The digital probes (D0–D7) stay and add no measurable crosstalk.
- **Result: the scope probes cause the crosstalk on board 2.** The terminal B probe causes most of it, and the SO probes the rest. Board 2 has no defect. The speed level aborts of 2026-11-28 came from the probes.
- Board 1 (section 5.4) had the same scope probes connected and the same cc zones. Thus the board 1 "defect" is probably the same probe effect. Not tested on board 1.
- Stage 2 (`id_dyn`) without the scope probes, the firmware with the edge delay model (log `board2-id-dyn-2026-11-28.log`): **no abort, no fault**, speed levels to ±30 rev/s. Results: spin test theta0 207.8° el., J pulses 30.0 g·cm² (sd 1.2), speed levels psi_m 7.044 mWb (R fixed) and 6.994 mWb with R 1.30 Ω (R free), t_d − timing −14.4 µs (timing sd 0.008 µs), friction from the current τ_ci 3.67 mN·m, B_i 0.0155 mN·m·s, ramps J 41.39 g·cm² (sd of the mean 0.16), coasts (3 forward, 3 back) τ_c 4.07 mN·m, B 0.0123 mN·m·s.
- Scope against ADC (figure `img/board2-crosstalk-scope-vs-adc-2026-11-28.png`, scope point value at the hold, nearest 24 ns sample, binned by the measured edge-to-hold time; ADC sweep cc mapped with the 370.8 ns edge model):
  - The measured terminal B edges agree with the edge model within 0.02–0.04 µs in the run.
  - In the speed level run, cc B is 340–930 in almost all periods. Thus the run does not cover the sample 0 zone, and it covers the sample 1 zone only in the last approx. 6 periods before the stop. A comparison of the zones is not possible with this capture.
  - In the overlap (B rise 0 to 0.07 µs after the sample 1 hold), the scope sd is 0.5–4.4 A (C1), the same order as the ADC sweep (1–3 A). Few periods, thus not a precise check.
  - The abort value (−5.61 A, terminal C, only sample 1 can have been valid) is inside the scope swing of −19 to +18 A within ±75 ns of the hold. The swing is too fast for a check of one value at 24 ns.
  - Outside the zones, the scope floor is 0.15 A (A) and 0.5 A (C), above the ADC floor (0.03–0.1 A). The scope quantization is 0.16 A per step (0.2 V range, 10:1 probe).
- Scope capture during the terminal B sweep (8 ns, the same periods as the ADC; `id_xt 1 890 960 30 780 0` and `id_xt 1 290 360 30 470 0`; figure `img/board2-xt-scope-vs-adc-2026-11-28.png`, logs `board2-xt-scope-s1-2026-11-28.log`, `board2-xt-scope-s0-2026-11-28.log`). Scope sd per cc of B against the ADC sd per cc:
  - The zones agree. The scope peaks are within 5–10 cc of the ADC peaks (ADC: A0 cc 334, C0 327, A1 922, C1 926).
  - The scope point value at +2.55 µs is 4–6 times the ADC sd (A1 7.9 A against 1.3 A, C1 16.4 A against 3.7 A). It does not fit.
  - The scope mean over 48 ns that ends 2.60–2.62 µs after counter 0 or TOP fits all 4 samples (log rms 0.24–0.37; scan of 8–400 ns windows and of the end time). Peak sd: A0 1.04 / 1.46 A, C0 2.87 / 3.29 A, A1 1.08 / 1.29 A, C1 2.88 / 3.69 A (scope / ADC). Shorter windows give too much, longer windows too little.
  - Thus the ADC sample is approx. a 48 ns mean of the SO voltage before approx. +2.60 µs (the sample and hold acquisition). The point fit of `amplifier-recovery.md` (τ 2.54 µs) used slow signals, where the two agree.
  - The SOA and SOC channels clipped in some periods (0.2 V range). Thus the scope values at the C peaks are possibly a little low.
  - This capture does not show whether the scope probes cause the crosstalk. The probes were connected during both the scope and the ADC values.
  - Traces (all periods at cc B 315..335 and 915..935 overlaid; figures `img/board2-xt-traces-s0-2026-11-28.png`, `img/board2-xt-traces-s1-2026-11-28.png`): at each B edge, terminal B rings at approx. 30 MHz for approx. 0.3 µs (on the probe: to the 30 V clip after the rise, to −10 V after the fall). SO A and SO C ring at the same frequency, SO C to the ±20 A clip, SO A to approx. ±15 A. The B edge time spreads by approx. 50 ns at one cc (the TMC6200 input synchronization). The ADC window sees the ringing when the edge is from approx. 0.15 µs before to 0.05 µs after the hold.

## 6. Open items

1. Board 1 hardware defect (section 5.4): find the cause with the scope measurement of section 5.4, or repair the board. Not a firmware item.
2. The residual i_q error of approx. +2 mA in the sim (17HS16) after the ripple correction (section 4.7). It comes after the samples. Cause not found.
3. Board 2: the ripple correction at high speed with many single samples (sections 5.1, 5.2) is smaller than the zero-vector value. The run-to-run scatter is of the same size. Check it in the sim with the board 2 L and modulation.
4. The FOC current filter has one measurement variance (`kf_i`). One sample has approximately 2 times the variance of the mean (sample 1 of A more, `amplifier-recovery.md` section 4). Not changed.
5. Stage 1 tests with large pulses (more than approx. 5.8 µs) use samples outside the window. Not changed.
6. The J pulse band grew with the voltage limit (section 4.5). A limit of the band (for example the old absolute speeds) or a larger window store would correct it. Not changed.
7. Edge delay as a function of the phase current (section 5.2). The DC test gives an advance of approx. 30 ns, and the `id_sq` R_dt gives a larger dead-time loss. A scope measurement of d_f and d_r at a phase current of approx. ±1 A with a known cc (for example an `id_xt` option with a DC current through the sweep terminal) can settle this. It also sets `t_off_ns` and `t_on_ns` of the sim. For the ripple correction, the effect is small: up to approx. 12 clocks (3.7 % of Δt) if the advance is the full BBM time, approx. 2 clocks with the DC test value.
8. Explain the edge delay of 369 ns (section 5.2). The gate pins cannot easily be probed. Methods with the present probes (PWMA and terminal B):
   - BBMCLKS sweep at no current: done (section 5.2). BBM step 41.1 ns, the rest 205 ns, not separated. Only values of 4 and above were used, because the sim fit gives a slow turn-off (`t_off_ns` 238) and a smaller BBM can cause cross-conduction.
   - DRVSTRENGTH sweep: done (section 5.2). 0.9 clocks from weak to strong, thus the FET part is small. The 205 ns is a TMC6200 latency.
   - TMC6200 clock sweep: done (section 5.2). 205 ns = 100 ns analog (driver and gate charge to the start of the slope, not t_DLY) + 2.5 clocks (2 logic clocks + 0.5 clock, the mean synchronization wait).
   - Edge at a phase current (item 7): the commutated edge comes without the BBM time. Its delay is probably the synchronization + 2 logic clocks + the turn-off path t_off (123 / 139 ns without current, section 5.2). Not measured.
   Done for the no-current case (2026-11-28): the firmware edge delay model replaces `SMOL_LOOP_GATE_NS` and `SMOL_ISENSE_EDGE_DELAY_CLOCKS` (section 5.2). The phase current effect (item 7) is still open.
