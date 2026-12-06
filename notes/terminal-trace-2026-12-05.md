# Per-terminal trace test, board 2 (2026-12-05)

Request (user, 2026-12-05): "run the per-terminal trace test on board 2". This is the open test of stage2-lqg-plan 1.39: the current and the compare value (cc) of each terminal in the trace.

Plots of sections 4, 8 and 9: [plots/terminal-trace-2026-12-05.html](plots/terminal-trace-2026-12-05.html). Generator: `/private/tmp/claude-501/s/851389915369/scratchpad/plot/mk_tt.py`.

## 1 Summary

1. **The 1× error of board 2 comes from a DC reading error of the sense channels.**
   - The trace now has the absolute electrical angle.
   - Thus the 1× error of i_d and i_q becomes a fixed-frame error vector.
   - In runs 1 and 3 (no offset estimate), terminal A reads high and terminal B reads low, by 24–64 mA each. Terminal C is between them.
   - In run 4, mostly B reads low and C reads high (16–34 mA). Thus the direction changes between runs, but it stays constant during one run.
2. **This vector is a real drift of the sense channels.** Runs 1 and 3 show this:
   - After each run without the estimate, the next FOC start measures a new zero reference (the baseline).
   - The baseline change between the starts has the same direction as the vector at the run end (A up, B down).
   - The size is similar: 52 against 49 mA after run 1, and 85 against 57 mA after run 3.
3. **The offset estimate removes it.**
   - With `off_est 1`, the remaining vector is 1–10 mA.
   - Without the estimate, the vector is 18–67 mA.
4. **The speed dependence of the 1× error in stage2-lqg-plan 1.38 is mostly the loop response and the drift with time** (section 8, alternating-speed test).
   - The current loop rejects a fixed-frame error well at low speed and less at high speed. In the sim, the response G is 0.30 at 0.5 rev/s and 0.70 at 12 rev/s.
   - In the alternating-speed test, E / G has the same size at 0.5 and 12 rev/s. The mean is 65 and 64 mA in one run, and 13 and 14 mA in the other run.
   - A smaller part (approx. 12–20 mA) changes with the speed. It is the same at 3 and 6 rev/s in both runs, but not at 9 and 12 rev/s.
5. **The per-terminal measurement does not show a DC channel error directly.** The current filter absorbs it, in the sim and on the board.
6. **The terminal sum has a 1× part in the sim, with no channel error** (48–75 mA at 6–12 rev/s, `cal_use 0`). A sample time shift does not explain it. Thus the 1× sum of stage2-lqg-plan 1.39 is not a reliable measure of a sense error.
7. No fault, no overrun. Loop end max 42.16–42.45 µs. The change removes 17 instructions per loop.

## 2 Firmware change (not committed)

- `smol_ctl.h`, `smol_ctl.c`:
  - `smol_ctl_state_t.i_sum` is not in the state any more. `tz[3]` (the measurement z of each terminal, the input of the current filter) and `tm_ph` (the electrical angle at the mean sample time t_m, Q32) replace it.
  - `_cf_term` stores z. It does not add the sum and the count of valid terminals any more.
  - `_cf_update` stores the angle that it already calculates.
- `smol_foc.c`: the trace has 21 columns (was 18).
  - 12–14: z_0, z_1, z_2 (A). The sum of the 3 columns replaces the old `i_sum` column. A terminal with no valid sample has the mean value. The ok bits of its cc column show this.
  - 15–17: cc_0, cc_1, cc_2 (as before).
  - 18–19: o1, o2 (as before).
  - 20: th_m, the electrical angle at t_m. An integer: 2^24 is one electrical turn. The angle does not contain theta0, so it is absolute.
  - The dump line and the header line have the new columns.
- Instruction count: `smol_ctl_measure` 1036 → 1009, `smol_foc_step` 972 → 982. Net −17.
- RAM: the trace buffer grows by 18.4 KB (bss 421772 bytes). `check_core1_ram.py`: 53 functions, no flash references.
- No other parser of the trace format exists in the repo. The scratch scripts of the earlier sessions (`cctr.py`) read only 16 or 18 columns.

## 3 Method

**Error vector E.**
- E is the mean over whole electrical turns of R(th_m) · (i_d, i_q − i_q_ref), in the fixed frame (mA).
- A fixed-frame reading error gives a 1× error in dq. E turns it back.

**Loop response G.**
- The loop changes the size and the angle of E with the speed. G comes from the sim (board 2 plant, `cal_use 0`, `off_est 0`, the same speeds):

  G = (E with zero_mv.0 +4 mV − E with no step) / (−26.7 mA at 0°)

- +4 mV on channel A gives a reading of −40 mA on terminal A (the sum mean changes by −40 mA). The differential part is −26.7 mA at 0°.

| Speed (rev/s) | 0.5 | 1.5 | 3 | 6 | 9 | 12 |
|---|---|---|---|---|---|---|
| \|G\| | 0.30 | 0.54 | 0.63 | 0.67 | 0.69 | 0.70 |
| Angle of G | −65° | −35° | −19° | −9° | −3° | +2° |

**Offset vector and terminal errors.**
- O = E / G is the differential reading error (measured minus real) in the fixed frame.
- The terminal errors with sum 0 are e_p = c_p · O.
- The terminal directions: c_A = (1, 0), c_B = (−1/2, √3/2), c_C = (−1/2, −√3/2).
- The common part is not in O. The terminal sum shows it.

**Check in the sim.**
- A sim run has +4 mV on channel B, that is a reading of −40 mA on B. At 0.5 rev/s it gives O = 30 mA at −66°. The expected value is 26.7 mA at −60°.
- With G from the A run, the prediction of the B run agrees within 1–5° and 1 mA at 0.5–3 rev/s.
- At 6–12 rev/s, O of the B run also contains the speed-dependent sense error of the sim plant (E 13–16 mA with no step).

**Per-terminal residual.**
- r_p = z_p − c_p · R(th_m)(i_d, i_q) − (mean sum) / 3.
- Its 1× part is the same in the sim runs with and without a channel step: 1.5–38 mA, from the sim plant. Thus the filter absorbs a DC channel error, and r_p does not show it.

**Sim files** (scratchpad, temporary): `/private/tmp/claude-501/s/851389915369/scratchpad/term/`
- scenarios `tt_o0.scn`, `tt_oA.scn`, `tt_oB.scn`
- logs `log/tt_*_s0.log`
- analysis `tt.py`, `tt2.py`, `tt3.py`

## 4 Board 2 test

**Setup.**
- Port 2 (board 1) off. Port 1 (board 2) at 21 V.
- Flash `fw_tt.uf2` (this firmware). Runner `runtt.sh` in the scratchpad folder above.
- Log: `board2-tt-2026-12-05.log`.
- Four runs, each with its own FOC start. Each run uses the constant speed sequence of stage2-lqg-plan 1.37.
- The sequence: speed mode, 0.5, 1.5, 3, 6, 9 and 12 rev/s in this order, one trace per speed.
- All runs: `rip_ff 1`, `l_ff 1`, `j_adapt 1`, `det_ff 1`, `cdiff 1`, `emf_a 0`. `loop_end_delay` in each run.

| Run | Setting | Baseline at the start A / B / C (mA) | Loop end mean / max (µs) |
|---|---|---|---|
| 1 (c0e0) | `cal_use 0`, `off_est 0`, the first run after the flash | 63 / 43 / 48 | 41.704 / 42.180 |
| 2 (c0e1) | `cal_use 0`, `off_est 1` (gate 2, src 4, τ 2 s) | 289 / 180 / 207 | 42.007 / 42.453 |
| 3 (c1e0) | `cal_use 1`, `off_est 0` | 116 / 114 / 137 | 41.864 / 42.353 |
| 4 (c0e0b) | `cal_use 0`, `off_est 0` (repeat of run 1) | 335 / 203 / 233 | 41.699 / 42.160 |

No fault, no overrun, all runs exit 0. The chip temperature (RP2350) went from 30.3 to 34.1 °C.

**Results.** O and e_A, e_B, e_C are in mA.

| Run | Speed (rev/s) | \|E\| (mA) | O | e_A | e_B | e_C | o_est at the trace end |
|---|---|---|---|---|---|---|---|
| 1 | 0.5 | 12.0 | 40.5 at −26° | +36 | −34 | −3 | – |
| 1 | 1.5 | 29.1 | 53.6 at −28° | +47 | −45 | −2 | – |
| 1 | 3 | 38.4 | 61.3 at −32° | +52 | −54 | +2 | – |
| 1 | 6 | 29.3 | 43.7 at −28° | +39 | −37 | −1 | – |
| 1 | 9 | 29.6 | 43.0 at −33° | +36 | −38 | +3 | – |
| 1 | 12 | 38.4 | 55.1 at −26° | +49 | −46 | −4 | – |
| 2 | 0.5 | 2.1 | 7.0 at −80° | +1 | −7 | +5 | 0 (gate closed) |
| 2 | 1.5 | 5.1 | 9.4 at −80° | +2 | −9 | +7 | 12.7 at −98° |
| 2 | 3 | 6.3 | 10.1 at −160° | −10 | +2 | +8 | 16.8 at −118° |
| 2 | 6 | 0.7 | 1.0 | 0 | +1 | −1 | 19.6 at −109° |
| 2 | 9 | 3.5 | 5.0 at +59° | +3 | +2 | −5 | 22.0 at −104° |
| 2 | 12 | 6.4 | 9.1 at −26° | +8 | −8 | −1 | 22.9 at −80° |
| 3 | 0.5 | 8.9 | 30.0 at −38° | +24 | −28 | +4 | – |
| 3 | 1.5 | 24.4 | 45.0 at −51° | +29 | −44 | +16 | – |
| 3 | 3 | 31.1 | 49.8 at −44° | +36 | −48 | +12 | – |
| 3 | 6 | 33.6 | 50.1 at −51° | +31 | −50 | +18 | – |
| 3 | 9 | 45.7 | 66.3 at −43° | +49 | −63 | +15 | – |
| 3 | 12 | 46.8 | 67.2 at −32° | +57 | −60 | +3 | – |
| 4 | 0.5 | 5.3 | 18.1 at −60° | +9 | −18 | +9 | – |
| 4 | 1.5 | 11.7 | 21.6 at −104° | −5 | −16 | +21 | – |
| 4 | 3 | 13.8 | 22.1 at −72° | +7 | −22 | +15 | – |
| 4 | 6 | 24.7 | 36.8 at −96° | −4 | −30 | +34 | – |
| 4 | 9 | 21.4 | 31.1 at −81° | +5 | −29 | +24 | – |
| 4 | 12 | 18.7 | 26.9 at −83° | +3 | −25 | +22 | – |

Terminal sum:
- Mean (mA): run 1 +259 to +784, run 2 +188 to +380, run 3 +219 to +383, run 4 +195 to +330.
- 1× part: 3–18 mA with `cal_use 0`. With `cal_use 1` at 9–12 rev/s it is 40–53 mA, as in stage2-lqg-plan 1.43.
- 1× part of r_p per terminal: 0.2–10.5 mA with `cal_use 0`, and 12–27 mA with `cal_use 1` at 9–12 rev/s.

**Baseline change against the vector at the run end.** The differential part is the change minus its mean, in mA (A / B / C).

| Between | Baseline change, differential | e at 12 rev/s in the run before | Agreement |
|---|---|---|---|
| Run 1 → 2 | +52 / −37 / −15 | +49 / −46 / −4 | Yes |
| Run 2 → 3 | −70 / +37 / +33 | o_est plus O: approx. +12 / −29 / +17 | No |
| Run 3 → 4 | +85 / −46 / −38 | +57 / −60 / +3 | Direction yes (A up, B down) |

## 5 Results

1. **The 1× error of board 2 is a DC reading error of the sense channels.**
   - In runs 1 and 3, O has one direction at all speeds (−26° to −51°): A reads high and B reads low.
   - In run 4, O is at −60° to −104°: mostly B reads low and C reads high.
   - Thus the direction changes between runs, but it is constant in one run.
2. **The baseline change agrees with O.**
   - After runs 1 and 3, the zero reference of the next FOC start moved in the same direction (A up, B down). After run 1 the size is also the same.
   - The electrical measurement (the baseline) and the loop signature (E) are independent. Thus O is a real drift of the sense channels, not a model error.
   - After run 2 (with the estimate) the baseline moved the other way (A −70 mA). I do not know the cause.
3. **The offset estimate removes the DC reading error at all speeds.**
   - In run 2, |E| is 0.7–6.4 mA. In the other runs it is 5.3–46.8 mA.
   - The estimate grows from 12.7 to 22.9 mA during run 2, and the error stays small.
   - At 0.5 rev/s the gate does not open (limit 1.25 rev/s for np 4). There the estimate is still 0. The error at this time (3 s after the FOC start) was only 7 mA.
4. **The size of the error changes with time, but its loop effect also changes with the speed.**
   - G changes by 2.3 times from 0.5 to 12 rev/s. In stage2-lqg-plan 1.38, i_d at 1× changes by 4.6–7 times (8 to 60 mA in run 1). Thus G explains only a part of it. The rest is probably the drift with time (see the next point).
   - In run 1, O is 40–61 mA at all speeds, with no trend.
   - In runs 3 and 4, O grows during the run (30 → 67 mA, 18 → 37 mA). The speed and the time increase together in this sequence, so this test cannot separate them.
5. **Answer to the question of stage2-lqg-plan 1.39 (which channel and which duty):** the main 1× error is a DC error of the channels. In runs 1 and 3 it is mostly between A and B. It is not a function of the duty. The current filter absorbs a DC channel error. Thus the per-terminal z cannot show its duty function.
6. **The 1× terminal sum is not a good measure of a sense error.** With `cal_use 0` it is 3–18 mA on the board. The sim shows 48–75 mA at 6–12 rev/s with no channel error.

## 6 Open

- The cause of the baseline change after run 2 (A −70 mA, against the estimate).
- The fast change of O in the first seconds after the FOC start (section 8). A test: measure the baseline twice, at the FOC start and again after 30 s or more with the driver on.
- The small speed-dependent part of O (12–20 mA at 3 and 6 rev/s). It can be an error of the sim loop response G against the board, or a real sense error.
- The 1× sum in the sim with no channel error. Probably the speed-dependent sense error of the sim plant. Not examined.
- Board 1 (2-phase): the same analysis needs the loop response G of the board 1 plant and the 2-phase terminal directions.

## 7 State after the test

- Board 2 runs `fw_tt.uf2` (this firmware, `off_est` default 0). Port 1 on (21 V), port 2 (board 1) off. This is also the state after the alternating-speed test (section 8).
- Board 1 still runs `fw_og.uf2` (without the new trace columns).

## 8 Alternating-speed test (2026-12-05, 18:15–18:29)

Request (user): "Yes, run it" (the question: run the alternating-speed version to separate the drift with time from the speed).

### 8.1 Method

- Board 2 only, port 2 off. `fw_tt.uf2` was already on the board, thus no flash. Before the test, the board was off for 3.5 h (cold start).
- Settings as run 1 of section 4: `cal_use 0`, `off_est 0`, `rip_ff 1`, `l_ff 1`, `j_adapt 1`, `det_ff 1`, `cdiff 1`, `emf_a 0`.
- Run "alt": 0.5, 12, 0.5, 6, 0.5, 12, 1.5, 9, 3, 12, 0.5, 12, 0.5 rev/s. One trace at each speed, as in section 4.
- Run "altr": the same speeds in reverse order, with a new FOC start (a new baseline).
- Analysis: O = E / G for each trace (as section 3). Then a least-squares fit for each run: O = a + b·t + one constant for each speed (0.5 rev/s is the reference).
- Log: `notes/board2-tt-alt-2026-12-05.log`. Runner and scripts: `/private/tmp/claude-501/s/851389915369/scratchpad/term/` (`runalt.sh`, `seq_alt.txt`, `seq_altr.txt`, `tt4.py`).

### 8.2 Data

No fault, no overrun. Loop end mean/max: 41.701/42.160 µs (alt), 41.700/42.133 µs (altr). 26 traces. t_chip: 30.8 → 33.6 °C (alt), 33.1–34.5 °C (altr).

Baselines (A/B/C, mA): alt 148.8/91.0/30.5, altr 339.1/215.5/241.3.

| Run | t (s) | Speed (rev/s) | \|E\| (mA) | O (mA at deg) | e_A, e_B, e_C (mA) |
|---|---|---|---|---|---|
| alt | 0 | 0.5 | 10.0 | 33.7 at −105 | −9, −24, +33 |
| alt | 33 | 12 | 43.0 | 61.7 at −81 | +10, −58, +48 |
| alt | 63 | 0.5 | 17.1 | 57.8 at −75 | +15, −56, +41 |
| alt | 96 | 6 | 41.4 | 61.8 at −93 | −3, −52, +55 |
| alt | 125 | 0.5 | 22.8 | 77.2 at −77 | +18, −74, +56 |
| alt | 159 | 12 | 47.7 | 68.4 at −73 | +20, −67, +47 |
| alt | 188 | 1.5 | 40.6 | 74.8 at −73 | +22, −73, +51 |
| alt | 218 | 9 | 44.9 | 65.2 at −82 | +9, −60, +51 |
| alt | 248 | 3 | 42.8 | 68.4 at −89 | +1, −60, +59 |
| alt | 278 | 12 | 44.3 | 63.5 at −71 | +20, −62, +42 |
| alt | 307 | 0.5 | 19.1 | 64.7 at −84 | +6, −59, +53 |
| alt | 340 | 12 | 43.1 | 61.9 at −90 | 0, −54, +54 |
| alt | 370 | 0.5 | 18.4 | 62.4 at −72 | +19, −61, +42 |
| altr | 418 | 0.5 | 3.2 | 10.9 at −74 | +3, −11, +8 |
| altr | 451 | 12 | 6.5 | 9.3 at −151 | −8, 0, +8 |
| altr | 481 | 0.5 | 5.5 | 18.7 at −81 | +3, −18, +15 |
| altr | 514 | 12 | 17.0 | 24.4 at −124 | −14, −11, +24 |
| altr | 544 | 3 | 19.0 | 30.4 at −113 | −12, −18, +30 |
| altr | 574 | 9 | 19.7 | 28.6 at −123 | −16, −13, +29 |
| altr | 603 | 1.5 | 11.9 | 22.0 at −91 | 0, −19, +19 |
| altr | 634 | 12 | 6.9 | 10.0 at −30 | +9, −9, 0 |
| altr | 663 | 0.5 | 2.8 | 9.5 at −88 | 0, −8, +8 |
| altr | 696 | 6 | 13.4 | 20.0 at −118 | −9, −11, +20 |
| altr | 726 | 0.5 | 4.3 | 14.7 at −77 | +3, −14, +11 |
| altr | 759 | 12 | 9.8 | 14.0 at −168 | −14, +4, +9 |
| altr | 789 | 0.5 | 3.8 | 12.8 at −83 | +2, −12, +10 |

Fit (O_alpha, O_beta, mA): the linear drift term over one run is 12 mA or less in alt and 4 mA or less in altr. The speed terms against 0.5 rev/s:

| Speed (rev/s) | alt | altr |
|---|---|---|
| 1.5 | +12.0, −13.5 | −2.5, −8.7 |
| 3 | −10.3, −8.6 | −14.0, −14.1 |
| 6 | −11.8, −6.7 | −11.5, −5.5 |
| 9 | −1.6, −5.7 | −18.0, −10.3 |
| 12 | +2.1, −3.8 | −8.9, +5.3 |

Fit residual (rms): 7.7 and 8.1 mA (alt), 5.1 and 4.2 mA (altr). The residual of alt is larger because the drift is not linear (result 3).

### 8.3 Results

1. **The size of O does not change with the speed.**
   - alt, without the first trace: O is 58–77 mA at 0.5 rev/s and 62–68 mA at 12 rev/s.
   - altr: O is 10–19 mA at 0.5 rev/s and 9–24 mA at 12 rev/s.
   - |E| changes by 2.1–2.8 times from 0.5 to 12 rev/s in alt. G changes by 2.3 times. Thus in this test, the speed dependence of E is the loop response.
2. **A smaller part changes with the speed.**
   - At 3 and 6 rev/s, the speed terms are approx. 12–20 mA in both runs, in almost the same direction.
   - At 9 and 12 rev/s, the speed terms of the two runs do not agree.
   - |O| is 65 mA in alt and 15 mA in altr, but the speed terms have the same size. Thus they do not come from an angle error of G at 0.5 rev/s, because that error would scale with |O|.
   - This part can be an error of the sim G against the board plant, or a real speed-dependent sense error. This test cannot separate the two.
3. **The drift with time is not linear.**
   - alt (cold start): O is 34 mA in the first trace, approx. 6 s after the baseline. It is 58 mA after 63 s and 77 mA after 125 s. After that it stays at 62–68 mA.
   - altr (warm start): O stays at 9–30 mA. It grows to 24–30 mA at 514–574 s and goes back to 10–15 mA.
   - Thus most of the drift occurs in the first 2 min after a cold start. A part possibly occurs in the first seconds after the baseline.
   - t_chip increases by 1.4 °C in the first 2 min of alt. This agrees with a thermal drift. But t_chip is the chip temperature of the RP2350, not of the TMC6200.
4. **The baseline change agrees with O again.**
   - The differential change of the baseline from alt to altr is A +15, B −51, C +36 mA.
   - O at the end of alt gives e = +19, −61, +42 mA.
5. **The direction of O changes between FOC starts.** In section 4 (runs 1 and 3), A reads high and B reads low. In alt, B reads low and C reads high. In altr, B reads low and C reads high at 0.5 rev/s, and A and B read low at 12 rev/s.
6. **The new baseline at a FOC start removes most of the error.** O is approx. 65 mA at the end of alt and 11 mA at the start of altr.

Conclusion: in this test, the 1× error of board 2 is mostly a DC drift of the sense channels with time. The loop response makes it look speed-dependent. The offset estimate (section 5, run 2) removes this drift. A speed-dependent part of approx. 12–20 mA possibly remains.

## 9 Alternating-speed test with the offset estimate (2026-12-05, 18:51–19:06)

Request (user): "run the off_est alternating-speed test on board 2".

### 9.1 Method

- As section 8, but `off_est 1` with the firmware defaults `off_gate 2`, `off_src 4`, `off_tau 2`. No flash.
- Runs: "alte1" (the speed order of alt), "altre1" (the reverse order), then a FOC start only, for the last zero reference.
- Before the test, the board was off for 22 min. Thus the start was not fully cold.
- The firmware subtracts the estimate from the measurement. Thus O = E / G is the remaining error, and D = O + o is the full drift.
- Log: `notes/board2-tt-alt-e1-2026-12-05.log`. Runner and script: `runalt_e1.sh`, `seq_base.txt`, `tt5.py` in `/private/tmp/claude-501/s/851389915369/scratchpad/term/`.

### 9.2 Data

No fault, no overrun. Loop end mean/max: 42.010/42.480 µs (alte1), 42.013/42.507 µs (altre1). This is 0.3 µs more than without the estimate (section 8).

Baselines (A/B/C, mA): alte1 98.6/101.3/37.5, altre1 321.0/236.8/251.5, last FOC start 344.9/232.2/259.3.

| Run | t (s) | Speed (rev/s) | Remaining \|O\| (mA) | Estimate \|o\| (mA) | Drift \|D\| (mA) |
|---|---|---|---|---|---|
| alte1 | 0 | 0.5 | 32.8 | 0 | 32.8 |
| alte1 | 33 | 12 | 25.2 | 18.6 | 43.8 |
| alte1 | 63 | 0.5 | 34.8 | 21.7 | 55.6 |
| alte1 | 96 | 6 | 25.8 | 42.4 | 67.4 |
| alte1 | 126 | 0.5 | 21.6 | 45.5 | 67.0 |
| alte1 | 159 | 12 | 9.3 | 57.9 | 65.4 |
| alte1 | 189 | 1.5 | 9.3 | 70.4 | 79.5 |
| alte1 | 219 | 9 | 8.0 | 73.7 | 67.6 |
| alte1 | 249 | 3 | 10.3 | 69.8 | 71.5 |
| alte1 | 279 | 12 | 3.7 | 76.5 | 78.9 |
| alte1 | 308 | 0.5 | 8.3 | 77.3 | 85.1 |
| alte1 | 342 | 12 | 13.6 | 84.9 | 98.0 |
| alte1 | 371 | 0.5 | 8.9 | 87.9 | 83.4 |
| altre1 | 0 | 0.5 | 16.0 | 0 | 16.0 |
| altre1 | 33 | 12 | 16.8 | 8.5 | 23.6 |
| altre1 | 63 | 0.5 | 12.5 | 10.1 | 21.4 |
| altre1 | 96 | 12 | 8.7 | 13.7 | 16.4 |
| altre1 | 126 | 3 | 13.5 | 22.2 | 32.1 |
| altre1 | 156 | 9 | 12.2 | 30.0 | 33.2 |
| altre1 | 186 | 1.5 | 5.2 | 28.0 | 31.6 |
| altre1 | 216 | 12 | 3.3 | 29.4 | 31.8 |
| altre1 | 246 | 0.5 | 14.0 | 30.4 | 39.2 |
| altre1 | 279 | 6 | 13.8 | 24.8 | 26.5 |
| altre1 | 309 | 0.5 | 21.2 | 25.2 | 45.3 |
| altre1 | 342 | 12 | 6.4 | 28.0 | 28.9 |
| altre1 | 372 | 0.5 | 5.6 | 28.0 | 33.4 |

Mean of the remaining error after 150 s from the first trace (|O|, mA):

| Run | At 0.5 rev/s (estimate frozen) | At 1.5–12 rev/s |
|---|---|---|
| alt (`off_est 0`, section 8) | 63.5 | 67.0 |
| altr (`off_est 0`, section 8) | 12.3 | 18.9 |
| alte1 (`off_est 1`) | 8.6 (max 8.9) | 9.1 (max 13.6) |
| altre1 (`off_est 1`) | 13.6 (max 21.2) | 8.2 (max 13.8) |

Zero reference change (differential, A/B/C, mA) against the prediction from the last trace:

| Change | Measured | e(D) = e(O + o) | e(o) only |
|---|---|---|---|
| alte1 → altre1 | +32, −55, +23 | +57, −81, +24 | +65, −84, +18 |
| altre1 → last FOC start | +15, −14, −1 | +19, −33, +15 | +17, −28, +11 |

### 9.3 Results

1. **The estimate follows the drift.**
   - In alte1, the drift grows to 65–98 mA (A high, B low). After 150 s, the remaining error is 4–14 mA.
   - Without the estimate (alt), the error after 150 s is 58–77 mA.
2. **With short moves, the estimate needs time.**
   - The estimate changes only at 1.25 rev/s or more. In this sequence, that is approx. 1–2 s in each segment, plus the speed changes.
   - In alte1, the remaining error is 22–35 mA for the first 126 s. During this time the drift also grows fast.
3. **At 0.5 rev/s the estimate is frozen, and the error stays small when the drift is slow.**
   - The estimate does not change in the 0.5 rev/s traces (change 0.0 mA).
   - After 150 s, the remaining error at 0.5 rev/s is 8.6 mA (alte1) and 13.6 mA (altre1, max 21.2 mA).
   - In altre1 the values at 0.5 rev/s scatter more (5.6–21.2 mA). At 0.5 rev/s, G is 0.30, thus the noise of E increases 3.3 times in O.
4. **The zero reference change is smaller than the full drift D.**
   - The direction agrees. The size is approx. 55–70 % of D for terminals A and B.
   - Without the estimate, the zero reference change was approx. 80–85 % of e(O) in section 8. For run 1 → run 2 of section 4, it was 80–105 %.
   - The research notes found approx. 75 % for the same comparison (`offset-estimate-research.md`).
   - Thus a part of the reading error, approx. 25–45 %, possibly occurs only while the motor runs. A FOC start at standstill does not measure it. One possible cause is the duty-dependent sense error. Its mean over one electrical turn is a DC error of each terminal. But the FOC start measures the zero reference at 50 % duty only. This test cannot show the cause.
   - For the current loop, the remaining error O is the important value. It is small with the estimate.
5. **Loop time:** the estimate adds 0.3 µs to the loop end (mean 42.01 µs, max 42.51 µs).
6. **The two zero reference changes that do not agree well involve run 3 of section 4.** Run 3 is the only run with `cal_use 1`. Thus the table can possibly change the zero reference. This test does not examine it.

Conclusion: with `off_est 1`, the remaining error on board 2 is 4–14 mA at speed and 6–21 mA at 0.5 rev/s, after approx. 2 min. Without the estimate, it is 9–77 mA. The estimate takes longer than τ = 2 s to converge, because the gate is open only during the fast parts of the moves.

