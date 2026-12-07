# Residual FOC errors at high speed: analysis and hypotheses (2026-12-06)

Request: "analyze the data and create a hypothesis where the residual errors could come from, and how we can fix them".

Data: the full-duty on/off runs (`board1-fdcu-2026-12-06.log`, `board2-fdcu-2026-12-06.log`, 4 runs per board without the warm run). Scripts: `full-duty-cycle/residual/` (`seg.py`, `a1.py` to `a8.py`).

## 1. Summary

1. **The errors repeat with the rotor angle.** After a fit to the angle, the remaining random error is 19–29 mA rms at all speeds on both boards. The large errors at high speed are deterministic.
   - Board 2: the errors follow the electrical angle. The main part is the 6th harmonic: e_q 235–239 mA, i_d 97–98 mA at 51 rev/s.
   - Board 1: the errors follow the mechanical angle (1× and 2× per turn). At +9.25 rev/s: e_q 179 mA, i_d 207 mA, speed 1.14 rev/s at 1× per turn.
2. **Board 1 really oscillates once per turn.** The encoder shows a position ripple of ±0.6° at 1.5 rev/s, ±4.2° at 4.5 rev/s and ±7.5° at +9.25 rev/s. A static encoder error does not grow with the speed.
3. **These causes are not the main source:**
   - Output saturation: no terminal reaches the cc limit in the constant-speed segments.
   - The terminal A sense error: the residual of terminal A has no correlation with e_q or i_d.
   - The offset step between 2 valid samples and 1 valid sample: it explains 9–16 mA rms of the error.
   - The offset table: it changes the full-duty error by 0 to −4 %.
4. **Main hypothesis (H1, both boards):** voltage model errors that increase with the speed are not in the feedforward. The current loops are soft and the v_e integrator is slow. Thus each voltage error becomes a current error.
   - The d axis uses the current-only gains. Its stiffness is 1.47 V/A (board 2) and 1.84 V/A (board 1). R is 1.1 and 1.55 Ω.
   - The q axis stiffness is 2.10 V/A (board 2) and 5.59 V/A (board 1).
5. **The voltage errors (H2 and H3):**
   - H2, board 2: the EMF has harmonics that give 6× and 3× in the dq frame. They are approx. 6.5 % and 2.5 % of the EMF. The EMF feedforward is a pure sine. Also, i_q follows the 6× detent feedforward with 1.55 times the demand.
   - H3, board 1: a disturbance at 1× and 2× per mechanical turn, approx. 3 % of the EMF in the d axis. Two possible sources: the encoder angle error times np 50, or a rotor eccentricity. The i_d ripple then goes into the q axis (cross-coupling, saliency) and makes the torque ripple. The speed loop cannot remove it because i_q does not follow i_q_ref at 9 Hz.
6. **Settings tests (section 7):** a faster v_e (kf_e 1–3) removes the board 1 oscillation. The speed error at +9.25 rev/s drops from 1.15 to 0.12–0.26 rev/s. On board 2, kf_e helps only at low speed. l_ff 0.5 sets the 6× gain of board 2 to approx. 1 and lowers the speed error at 51 rev/s by 14 %.
7. **Position-mode tests (section 8):** the ranking is the same as in the speed mode. Board 1 with kf_e 0.1 faults at 8.5 and 9.25 rev/s at the start of the reverse move: the output loses its voltage margin. Only kf_e 3 passes 9.25 rev/s, but it doubles the hold error (1.0 → 1.8 counts rms). On board 2, e_x at 51 rev/s is mostly 1× per turn (28 counts, 0.62°). l_ff 0.5 and 0 lower it to 17–18 counts rms.
8. **Fixes (section 6):**
   - First, settings only: a faster v_e (kf_e) and a stiffer d axis.
   - Then harmonic voltage feedforward: a table of EMF harmonics from a spin test, or harmonic states in the current filter.
   - Then, for board 1, a check of the encoder INL.

## 2. Method

- The trace records one loop every 260 loops (13 ms). Each trace sample is a single-loop snapshot with its electrical angle th_m. At these speeds the snapshot angles are spread over the turn. Thus a fit to the angle gives the harmonics without aliasing.
- Segments: the constant-speed parts of each window (from the ramp end + 0.3 s).
- Fit to the electrical angle: harmonics 1 to 12. Fit to the mechanical angle: harmonics 1 to 8 per turn, per trace. The trace position x has an offset per trace. Thus the mechanical phase is valid only within a trace.
- Per-terminal residual: z_p − (a i_1 + b i_2 + c) per sample state (both samples, sample 0 only, sample 1 only).
- **The trace metric e_q has a built-in time skew.** It compares i_q at the mean sample time of loop k with the demand of loop k. That demand changes the current only approx. 2 loops (100 µs) later. At 51 rev/s this skew is approx. 44° at 6×. Section 3.2 uses the ratio of the harmonics, which shows this skew.

## 3. Findings

### 3.1 Causes that are not the main source

| Check | Board 2 | Board 1 |
|---|---|---|
| Samples with a terminal at the cc limit | 0 % | 0 % |
| Duty \|cc − 625\| p99 at the highest speed | 579–580 | 556–564 |
| Terminal A residual rms (B and C: 20–45 mA) | 86–124 mA | 76–100 mA |
| Terminal A residual, part that follows the electrical angle | 6–46 mA | 13–38 mA |
| e_q and i_d explained by the 3 terminal residuals (regression) | 1–27 mA rms | 2–28 mA rms |
| Terminal A offset step, 2 samples to 1 sample | up to 69 mA | up to 50 mA |
| dq error that the offset steps give (estimate, rms) | 9–16 mA | not calculated |
| Offset table effect at \|cc − 625\| ≥ 500 | 0 % | −4 % |

- The terminal A residual is large but mostly random. The filter does not carry it into the estimate.
- The offset steps of terminal A give a 3× error of approx. 12 mA in i_d. The observed 3× is 70–76 mA. Thus the steps explain approx. 1/6 of it.

### 3.2 Board 2: errors that follow the electrical angle

Amplitudes of the main harmonics (mA), all 4 runs:

| Speed (rev/s) | e_q rms | e_q after the angle fit | e_q 6× | i_d 6× | e_q 3× | i_d 3× | i_d 1× |
|---|---|---|---|---|---|---|---|
| 1.5 | 30 | 25 | 19 | 8 | 4 | 5 | 20 |
| 24 | 80 | 34 | 95 | 73 | 20 | 50 | 27 |
| +51 | 175 | 44 | 235 | 98 | 29 | 76 | 31 |
| −51 | 177 | 46 | 239 | 97 | 20 | 70 | 39 |

- With the mechanical harmonics also in the fit, the remaining e_q is 23–29 mA at all speeds.
- **The 6× demand is the detent feedforward** (det_h 6, i_det 195 mA at 6×). i_q follows it at 1.5 rev/s (ratio 0.91, 0°). At 24 rev/s the ratio is 1.42 at −12°. At 51 rev/s it is 1.55 at ∓48°.
  - The phase is approx. the metric skew (section 2). The real error is mainly the gain: i_q has 42–57 % more 6× than the demand.
- **i_d has a 6× part without a 6× demand.** This is a voltage disturbance. Estimated voltage (i_d times the loop impedance at the harmonic frequency):
  - 1.5 rev/s: approx. 0.01 V. 24 rev/s: approx. 0.24 V. 51 rev/s: approx. 0.59 V.
  - This is proportional to the speed: approx. 6.5 % of the EMF (9.1 V at 51 rev/s).
- **The 3× part of i_d also increases with the speed.** The voltage is approx. 0.09 V at 24 rev/s and 0.23 V at 51 rev/s. This is approx. 2.5 % of the EMF.
- The 1× per mechanical turn: speed ripple 0.17–0.18 rev/s, i_d 130–133 mA at 51 rev/s. The position ripple is ±0.4°.

### 3.3 Board 1: errors that follow the mechanical angle

| Speed (rev/s) | e_q rms | e_q after el. fit | e_q after el. + mech. fit | Position ripple 1× (encoder) | Speed 1× | i_q_ref 1× | i_q 1× | i_d 1× |
|---|---|---|---|---|---|---|---|---|
| 1.5 | 33 | 28 | 17 | ±0.64° | 0.018 rev/s | 4 mA | 7 mA | 23 mA |
| 4.5 | 52 | 48 | 19 | ±4.2° | 0.33 rev/s | 42 mA | 10 mA | 135 mA |
| −9.25 | 98 | 91 | 19 | ±4.9° | 0.77 rev/s | 186 mA | 66 mA | 170 mA |
| +9.25 | 147 | 144 | 26 | ±7.5° | 1.14 rev/s | 206 mA | 28 mA | 207 mA |

- The estimate x follows the encoder to 0.005–0.08°. Thus the speed ripple is in the encoder data. It is real motion if the encoder INL has no error.
- **i_q does not follow i_q_ref at 1× per turn** (9 Hz at 9.25 rev/s). The speed loop asks for 206 mA, but i_q changes by only 28 mA. At 9 Hz the q loop must follow (bandwidth approx. 330 Hz). Thus a q-axis voltage disturbance of approx. 1 V at 1× per turn cancels the demand.
- i_d has 135–207 mA at 1× per turn. With the d stiffness of 1.84 V/A, this is a d-axis voltage of 0.25–0.38 V, approx. 3 % of the EMF.
- The ripple is larger at +9.25 than at −9.25 rev/s (±7.5° and ±4.9°).
- The electrical harmonics are smaller: e_q 4× 41 mA at 9.25 rev/s (the detent feedforward has 29 mA at 4×).

## 4. Hypotheses

### H1: soft current loops and a slow v_e (both boards)

- The control law gives i = i_dem + (1 + f_p) d / g for a slow voltage disturbance d. Thus the current error is approx. d / g.
- The d axis uses the current-only LQR (smol_ctl.c, `vd` with `lc_f`). These gains are soft:

| Board | q: g (V/A) | d: g (V/A) | q bandwidth g / (2π L) | d bandwidth |
|---|---|---|---|---|
| 2 | 2.10 | 1.47 | approx. 450 Hz | approx. 310 Hz |
| 1 | 5.59 | 1.84 | approx. 330 Hz | approx. 110 Hz |

- The voltage error state v_e is a random walk with kf_e 0.1 V/√s (0.71 mV per loop). It is the only integral action in the current loop. It does not follow a disturbance at 9 Hz or more.
- Above the bandwidth, the current error is approx. d / (ω L). The 6× of board 2 at 51 rev/s is at 1224 Hz, above the bandwidth. There only the feedforward can help.
- Evidence: the voltages calculated from the current errors are proportional to the speed (3.2, 3.3). The random part of the error does not change with the speed.

### H2: EMF harmonics and the detent feedforward gain (board 2)

- The EMF feedforward is `dec_q = w_e (L i_d + psi)`, a pure sine in the phase frame. 5th and 7th EMF harmonics give 6× in d and q. A 6× disturbance of approx. 6.5 % of the EMF agrees with the i_d 6× data.
- The 3× in dq needs a 2nd or 4th harmonic in the phase frame. Possible sources: an asymmetric EMF, or a sense error with this shape. Section 3.1 rules out the offset steps as the main source. This part of the hypothesis is weak.
- The i_q 6× gain of 1.42–1.57 can come from 2 sources:
  - The inductive voltage feedforward (`l_ff 1`) gives too much voltage at 1.2 kHz. It uses the one-loop change `ddet` for both preview steps.
  - The 6× EMF voltage adds in phase with the demand.

### H3: a disturbance at 1× and 2× per mechanical turn (board 1)

- The d-axis disturbance is approx. 3 % of the EMF at 1× per turn. Two possible sources:
  - An encoder angle error. The electrical angle error is np = 50 times the mechanical error. A residual INL error of 0.03° mechanical gives 1.7° electrical, which projects 3 % of the EMF into the d axis. The INL model has harmonics 1, 2 and 4 per turn.
  - A rotor eccentricity. The air gap of a stepper is small, thus the flux and the EMF change with the mechanical angle.
- The i_d ripple then acts on the q axis and on the torque in 2 ways:
  - The decoupling uses L = 2.7 mH. A hybrid stepper has L_d ≠ L_q. Assume an L error of 1.5 mH. Then the i_d ripple of 207 mA at w_e = 2906 rad/s gives approx. 0.9 V in the q axis. This agrees with the approx. 1 V that cancels the i_q demand.
  - A saliency torque np (L_d − L_q) i_d i_q. With 1 mH, 207 mA and 120 mA, this is approx. 1.2 mN m. A position ripple of ±7.5° at 9.25 Hz needs approx. 1.8 mN m.
- The loop gain of this chain increases with the speed (EMF times angle error). This agrees with the ripple that increases faster than the speed (±0.6°, ±4.2°, ±7.5°).
- The direction asymmetry can come from a constant theta0 error that adds to the angle error in one direction.

## 5. Tests to check the hypotheses (firmware tests only)

1. **v_e speed (H1):** run the full-duty cycle with kf_e 0.1, 1 and 3 V/√s. If H1 is true, the 1× per turn on board 1 and the 3× on board 2 decrease. Check the noise at standstill.
2. **d stiffness (H1):** use the q gains also for the d axis (a firmware switch), or lower lqr_i. If H1 is true, i_d at 1× per turn (board 1) and at 3×, 6× (board 2) decreases.
3. **l_ff (H2):** run board 2 at 51 rev/s with l_ff 0, 0.5 and 1. If l_ff causes the gain of 1.55, the i_q/i_q_ref ratio at 6× moves to 1.
4. **Absolute mechanical angle in the trace (H3):** write the absolute encoder count of the trace start in the trace header. Then the 1× per turn data of all runs and both directions can be combined. An encoder error gives a d-axis disturbance that changes sign with the direction. An eccentricity gives mainly a q-axis disturbance.
5. **Encoder INL of board 1 (H3):** compare the encoder angle with the full steps of the stepper (200 per turn) at a slow open-loop speed. A residual of 0.03° is the critical value.
6. **Trace metric:** add a trace column with i_dem of 2 loops before. Then e_q has no skew.

## 6. Possible fixes

| Fix | Acts on | Effort | Loop cost |
|---|---|---|---|
| Faster v_e (kf_e) | H1, all slow disturbances (board 1 1× per turn) | setting | none |
| Stiffer d axis (q gains or other weights) | H1, i_d at all harmonics | small firmware change | none |
| l_ff adjustment, or a second-order preview of the detent feedforward | H2, i_q 6× gain | setting or small | small |
| EMF harmonic feedforward: d and q voltage per harmonic, times w_e, from a spin test | H2 (6×, 3× el.), H3 (1×, 2× mech.) | spin test analysis plus a table | a few multiply-adds per harmonic |
| Harmonic disturbance states in the current filter (sine and cosine of v_e at fixed harmonics) | H1 to H3, learns online | larger | must fit in the loop budget |
| Better INL model of board 1 (more harmonics, or a new calibration) | H3 if the encoder is the source | calibration | none |

- The loop end is 42.4 µs (board 2) and 41.8 µs (board 1) of the 50 µs loop. A harmonic feedforward with a few terms fits. Harmonic filter states need a check with ctl_bench first.
- The order of work: tests 1 to 3 need settings only. Test 4 needs a one-line change on core 0. Their results decide between the feedforward and the filter states.

## 7. Settings tests (2026-12-06)

Request: "Yes, run them" (tests 1 and 3 of section 5: kf_e and l_ff).

Logs: `board2-tune-2026-12-06.log`, `board1-tune2-2026-12-06.log` (`board1-tune-2026-12-06.log`: the first attempt, see 7.3). Analysis: `full-duty-cycle/residual/tune_ana.py <board> <log>`. Runner: `runfd.sh` with a fourth field for extra settings.

- Each run is one full-duty cycle with its own FOC start. Table on (cal_use 1). The other settings are the same as in the full-duty runs.
- Board 2: warm, base1, kf_e 1, kf_e 3, l_ff 0.5, l_ff 0, base2. Board 1: warm, base1, kf_e 1, kf_e 3, base2.
- Base: kf_e 0.1 V/√s, l_ff 1. The base1 and base2 values show the spread.
- No fault, no overrun in these runs. Loop end max 42.50 µs (board 2) and 41.75 µs (board 1). The settings do not change the loop time.

### 7.1 Board 1: kf_e

Speed error rms (rev/s) and position ripple at 1× per turn:

| Speed (rev/s) | base1 | base2 | kf_e 1 | kf_e 3 |
|---|---|---|---|---|
| 1.5 | 0.113 (±0.74°) | 0.079 (±0.71°) | 0.089 (±0.05°) | 0.191 (±0.07°) |
| 4.5 | 0.336 (±4.2°) | 0.332 (±4.3°) | 0.086 (±0.20°) | 0.096 (±0.07°) |
| −9.25 | 0.684 (±5.6°) | 0.653 (±5.4°) | 0.320 (±1.7°) | 0.098 (±0.27°) |
| +9.25 | 1.152 (±9.3°) | 1.008 (±8.2°) | 0.257 (±0.80°) | 0.123 (±0.16°) |

Currents at +9.25 rev/s (mA rms): e_q 158 / 150 (base), 56 (kf_e 1), 43 (kf_e 3). i_d 191 / 177 (base), 94 (kf_e 1), 45 (kf_e 3).

Standstill hold at the cycle start (e_x rms / max, counts): base 0.99–1.04 / 2.96–3.73, kf_e 1 1.04 / 3.52, kf_e 3 1.64 / 5.49.

- **A faster v_e removes the oscillation at 1× per turn.** With kf_e 3 the speed error at +9.25 rev/s is 89 % lower. The i_d and e_q at 1× per turn decrease by a factor of 6 to 45.
- This agrees with H1. The disturbance at 1× per turn is slow enough for the v_e estimate. The H3 chain (i_d ripple, cross-coupling, torque ripple, more speed ripple) stops when v_e removes the i_d ripple.
- kf_e 3 makes the hold worse (e_x rms +60 %) and the speed error at 1.5 rev/s worse (0.19 rev/s). kf_e 1 keeps the hold and the low speed. At 9.25 rev/s it removes 75–80 % of the speed error (+) and 50 % (−).
- The electrical 4× of e_q (40–47 mA) does not change. Its frequency (1.8 kHz at 9.25 rev/s) is too high for v_e.

### 7.2 Board 2: kf_e and l_ff

| Speed (rev/s) | Metric | base1 | base2 | kf_e 1 | kf_e 3 | l_ff 0.5 | l_ff 0 |
|---|---|---|---|---|---|---|---|
| 1.5 | speed error rms (rev/s) | 0.066 | 0.058 | 0.048 | 0.045 | 0.053 | 0.058 |
| 1.5 | e_q rms (mA) | 31 | 30 | 29 | 24 | 28 | 30 |
| 24 | speed error rms (rev/s) | 0.087 | 0.081 | 0.114 | 0.107 | 0.083 | 0.103 |
| 24 | e_q rms (mA) | 77 | 73 | 73 | 68 | 67 | 127 |
| 24 | i_q / i_q_ref at 6× | 1.43 | 1.41 | 1.39 | 1.39 | 0.94 | 0.67 |
| +51 | speed error rms (rev/s) | 0.143 | 0.140 | 0.161 | 0.164 | 0.122 | 0.128 |
| +51 | e_q rms (mA) | 175 | 174 | 175 | 174 | 140 | 163 |
| +51 | i_q / i_q_ref at 6× | 1.55 | 1.55 | 1.57 | 1.58 | 0.95 | 0.46 |
| +51 | i_d 6× / 3× (mA) | 100 / 74 | 100 / 72 | 105 / 74 | 108 / 75 | 99 / 75 | 104 / 76 |
| +51 | i_d at 1× per turn (mA) | 125 | 131 | 124 | 62 | 135 | 134 |
| +51 | position ripple at 1× per turn | ±0.40° | ±0.41° | ±0.54° | ±0.53° | ±0.42° | ±0.42° |

The −51 rev/s values are almost the same as the +51 rev/s values. Standstill e_x rms: 0.78–1.08 counts in all runs.

- **l_ff sets the 6× gain.** l_ff 1 gives 1.55, l_ff 0.5 gives 0.95–0.99, l_ff 0 gives 0.46–0.49. The inductive feedforward is approx. 2 times too large at 1.2 kHz.
  - With l_ff 0.5 at 51 rev/s, e_q goes from 175 to 140–145 mA. The speed error goes from 0.14 to 0.12 rev/s (−14 %). At 24 rev/s, e_q goes from 75 to 67 mA.
  - The 6× phase is then −55 to −58°. The metric skew is approx. 44° (section 2). Thus the remaining e_q 6× (185–195 mA) is mostly the skew of the metric.
- **l_ff does not change i_d 6× and 3×.** These disturbances do not come from the inductive feedforward. H2 (EMF harmonics) stays open.
- **kf_e helps board 2 only at low speed.** At 1.5 rev/s the speed error drops by 25–30 %. At 24 and 51 rev/s the speed error increases by 15–30 %. kf_e 3 halves i_d at 1× per turn, but the position ripple increases from ±0.40° to ±0.53°.

### 7.3 Board 1 trip in the first attempt

- The first board 1 attempt (`board1-tune-2026-12-06.log`) stopped in the warm run with the base settings. The speed trip fired 87 ms after the step from 1.5 to 9.25 rev/s (12.04 rev/s, limit 12). The bridge turned off.
- The same step passed in the rerun and in all earlier runs. With the base settings, the 1× per turn oscillation is ±8–9° at 9.25 rev/s. An overshoot at the step adds to it. Thus the margin to the trip is small with kf_e 0.1.

### 7.4 Conclusions

1. H1 is true for the slow disturbances (1× and 2× per turn). A faster v_e removes the board 1 oscillation.
2. The best kf_e is different per board. Board 1: kf_e 1 (or a value between 1 and 3). Board 2: 0.1 at high speed, 1 to 3 at low speed.
3. A kf_e that changes with the speed, or a separate kf_e for the d and q axes, can give both. This needs a firmware change. The d axis with a high kf_e on board 2 halves i_d at 1× per turn. The motion ripple then increases, thus the q axis can be the cause of the larger ripple.
4. l_ff 0.5 is better than l_ff 1 on board 2 at 24 and 51 rev/s. Board 1 was not tested with l_ff.
5. The 6× and 3× i_d on board 2 and the 4× e_q on board 1 need a feedforward (H2) or a stiffer loop. Settings alone do not change them.

## 8. Position-mode tests (2026-12-06)

Request: "Yes, position mode". The speed mode of section 7 has no position error (x_ref follows the estimate). This test uses the position error e_x = x_ref − x as the metric.

Logs: `board1-pm2-2026-12-06.log`, `board2-pm-2026-12-06.log`, `board1-pm-2026-12-06.log` (first attempt with the fault trace, see 8.2). Sequences: `full-duty-cycle/gen_pm.py`. Analysis: `full-duty-cycle/residual/pm_ana.py <log>`. Plots: `plots/position-mode-2026-12-06.html` (`residual/plot_pm.py`).

- One FOC start per setting and speed (`foc_pos`, table on). Per speed: hold 1 s, `foc_move +D`, hold 1 s, `foc_move −D`, hold 1 s. The move is a trapezoid with a_max 100 rev/s² (board 1) and 60 rev/s² (board 2). D gives a cruise of approx. 5.5 s.
- Speeds: board 1 1.5, 4.5, 8.5, 9.25 rev/s. Board 2 1.5, 24, 51 rev/s.
- Settings: base1, kf_e 1, kf_e 3, l_ff 0.5, (board 2: l_ff 0), base2. The other settings are the same as in section 7.
- The runner continues after a fault (CONT=1). A fault stops only that speed of that setting.
- Metrics (16384 counts per turn, 45.5 counts = 1°):
  - Cruise: e_x rms, max and the 1× part per mechanical turn, without the first and last 0.3 s of the cruise. Also e_q and i_d rms.
  - Ramp: the maximum |e_x| during the accelerations.
  - Hold: e_x rms in the holds.

### 8.1 Board 1

Following-error faults (|e_x| > 0.25 turn, bridge off):

| Setting | 1.5 rev/s | 4.5 rev/s | 8.5 rev/s | 9.25 rev/s |
|---|---|---|---|---|
| base1 | pass | pass | fault | fault |
| base2 | pass | pass | fault | fault |
| kf_e 1 | pass | pass | pass | fault |
| kf_e 3 | pass | pass | pass | pass |
| l_ff 0.5 | pass | pass | fault | fault |

All faults occur at the start of the reverse move. The forward move at the same speed passes in all runs.

Cruise e_x rms (counts), forward / reverse move. In brackets: the 1× part per turn.

| Setting | 1.5 rev/s | 4.5 rev/s | 8.5 rev/s | 9.25 rev/s |
|---|---|---|---|---|
| base1 | 4.7 / 2.8 | 11.2 / 11.1 (11.8 / 12.5) | fault | fault |
| base2 | 5.0 / 2.5 | 11.4 / 11.3 (12.3 / 12.7) | fault | fault |
| kf_e 1 | 3.1 / 2.7 | 2.2 / 2.3 (0.6 / 0.5) | 8.2 / 10.7 (3.9 / 6.1) | fault |
| kf_e 3 | 7.9 / 5.2 | 2.5 / 2.2 (0.5 / 0.4) | 4.0 / 3.5 (0.5 / 1.3) | 4.5 / 4.9 (1.0 / 2.7) |
| l_ff 0.5 | 5.6 / 3.1 | 11.2 / 11.0 (12.4 / 12.6) | fault | fault |

| Setting | Hold e_x rms (counts) | Ramp max \|e_x\| (counts) |
|---|---|---|
| base1, base2 | 0.94–1.03 | 7–35 |
| kf_e 1 | 1.17–1.28 | 11–21 |
| kf_e 3 | 1.80–1.89 | 11–29 |
| l_ff 0.5 | 1.00–1.03 | 9–37 |

- **The position-mode result agrees with the speed-mode result (7.1).** The base settings oscillate at 1× per turn at 4.5 rev/s: the 1× part is 12 counts (0.26°), the peaks reach ±30 counts. kf_e 1 and 3 lower the cruise e_x from 11 to 2.2 counts.
- **Only kf_e 3 passes 9.25 rev/s.** kf_e 1 passes 8.5 rev/s, but it keeps a 1× oscillation of 4–6 counts there.
- **kf_e 3 makes the hold and 1.5 rev/s worse.** The hold e_x rms increases from 1.0 to 1.8 counts. The cruise e_x at 1.5 rev/s increases from 2.5–5.0 to 5.2–7.9 counts.
- l_ff 0.5 has no effect on board 1. Its results are within the spread of base1 and base2.
- Loop end max 41.9 µs. No overrun.

### 8.2 Board 1: the fault mechanism

The first attempt (`board1-pm-2026-12-06.log`) ran all speeds in one FOC start. Its warm run faulted at the start of the reverse move to −9.25 rev/s. The trace has 645 samples up to the fault. Plots (e) to (g):

1. The motor follows the reference to −7.6 rev/s (e_x −15 counts, i_q −0.18 A, i_d +0.05 A).
2. In the next 39 ms (3 trace samples), the speed falls to −6.5 rev/s. The reference goes to −9.25 rev/s, and e_x goes to −1017 counts.
3. i_q_ref goes to the current limit (−2.0 A). i_q stays at −0.1 to −0.3 A. i_d rises to +0.7 A.
4. The output is at the voltage limit (cc 26 / 1225). The fault occurs at −4096 counts, approx. 0.22 s after the move start.

Voltage margin (motor data at the FOC start): |u| max 13.61 V. The EMF ω_e ψ is 9.5 V at 7.6 rev/s and 11.6 V at 9.25 rev/s. At i_d = 0 and i_q = 0.3 A, the inductive term ω_e L i_q adds 2.4 V at 9.25 rev/s. Thus the margin at 9.25 rev/s is small without the 1× oscillation.

- With i_d > 0, the flux ψ + L i_d increases. The voltage need increases in both directions. When the clamp limits the vector, the d axis loses its voltage and i_d increases more. Thus the loss of the voltage margin is self-reinforcing.
- kf_e 3 removes the 1× oscillation and passes 9.25 rev/s. This agrees with the hypothesis that the oscillation uses the voltage margin.
- **The direction difference comes from a theta0 error** (`reverse-move-board1-2026-12-06.md`, 2026-12-06). The reverse move also faults as the first move. With theta0 +4 to +8° el. from the stored value, both moves pass at 8.5 rev/s.

### 8.3 Board 2

No fault, no overrun. Loop end max 42.65 µs.

Cruise e_x rms (counts), forward / reverse move. In brackets at 51 rev/s: the 1× part per turn.

| Setting | 1.5 rev/s | 24 rev/s | 51 rev/s | e_q at 51 rev/s (mA) |
|---|---|---|---|---|
| base1 | 3.7 / 3.4 | 7.8 / 8.8 | 20.3 / 20.2 (28 / 28) | 177 / 183 |
| base2 | 3.8 / 3.5 | 9.1 / 10.2 | 20.4 / 20.7 (28 / 29) | 180 / 182 |
| kf_e 1 | 3.2 / 3.3 | 8.3 / 9.9 | 24.9 / 25.9 (35 / 36) | 182 / 187 |
| kf_e 3 | 3.2 / 3.2 | 10.0 / 10.3 | 21.8 / 23.4 (30 / 32) | 180 / 183 |
| l_ff 0.5 | 3.7 / 3.5 | 8.5 / 8.4 | 18.2 / 18.4 (25 / 25) | 138 / 137 |
| l_ff 0 | 3.9 / 3.7 | 8.2 / 8.4 | 17.0 / 16.9 (23 / 23) | 156 / 160 |

| Setting | Hold e_x rms (counts) | Ramp max \|e_x\| (counts) |
|---|---|---|
| base1, base2 | 0.80–0.94 | 7–35 |
| kf_e 1 | 0.94–1.01 | 10–40 |
| kf_e 3 | 1.09–1.16 | 4–37 |
| l_ff 0.5 | 0.90–0.97 | 7–29 |
| l_ff 0 | 0.81–0.89 | 9–25 |

- **At 51 rev/s, e_x is mostly 1× per mechanical turn.** The 1× part is 28 counts (0.62°) with the base settings. The phase is the same in all runs (peak near 240°, plot (i)). Thus the ripple follows the encoder angle.
- **l_ff 0.5 and l_ff 0 lower e_x at 51 rev/s** from 20 to 17–18 counts rms. This agrees with section 7.2: l_ff 0.5 lowers the speed error at 51 rev/s.
- **kf_e 1 and 3 make 24 and 51 rev/s worse** (e_x +10 to +25 %) and the hold worse (0.9 to 1.0–1.2 counts). At 1.5 rev/s, kf_e lowers e_x by 10–15 %. This agrees with section 7.2.
- Two possible sources of the 1× ripple: a real motion at 1× per turn, or a 1× error of the encoder. At 51 Hz the loop does not follow the encoder, thus an encoder error shows in e_x. At 1.5 rev/s the 1× part is 0.1–0.3 counts. The data does not separate the two sources.

### 8.4 Conclusions

1. The position mode gives the same ranking as the speed mode (section 7). Board 1: kf_e 1–3 is better at speed. Board 2: kf_e 0.1 and l_ff 0.5 are better at speed.
2. **Board 1 with the base settings faults at 8.5 rev/s and more in the position mode.** Only kf_e 3 passes 9.25 rev/s. The fault is a loss of the voltage margin at the end of the reverse acceleration (8.2).
3. kf_e 3 costs hold accuracy on both boards (board 1 1.0 → 1.8 counts, board 2 0.9 → 1.1 counts rms). A kf_e that changes with the speed (section 7.4 item 3) possibly keeps the hold and removes the oscillation. This is not tested.
4. l_ff 0.5 has no effect on board 1 and improves board 2 at 51 rev/s. l_ff 0.5 is a possible common default. A full-duty run on both boards can check it.
5. Open items:
   - The theta0 error of board 1 (8.2, `reverse-move-board1-2026-12-06.md`). Measured 2026-12-07 from the d-axis voltage: theta0 243.2° el., 9.3° el. more than the stored value (`theta0-ved-board1-2026-12-07.md`). With it, the forward move at 9.25 rev/s reaches the speed trip.
   - The source of the 1× ripple of board 2 at 51 rev/s (8.3).
