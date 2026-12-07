# Board 1: theta0 from the d-axis voltage error v_ed (2026-12-07)

Request: "Yes, measure theta0" (the fix 1 of `reverse-move-board1-2026-12-06.md` section 5). Section 7: the firmware calibration `foc_cal_theta0`.

Logs: `board1-ved-2026-12-07.log` (4 runs), `board1-ved2-2026-12-07.log` (check runs, reverse-move runs, restore). Sequences: `full-duty-cycle/gen_ved.py`, `full-duty-cycle/gen_rev.py`. Analysis: `full-duty-cycle/residual/ved_ana.py <log>` and `full-duty-cycle/residual/rev_ana.py <log>`.

## 1. Summary

1. **The measured theta0 of board 1 is 243.2° el.** The stored value 233.92° is 9.3° el. too small (0.19° mechanical, 8.5 encoder counts).
2. **The error is a constant angle.** The fit gives 242.9–243.3° el. at all speeds from 1 to 8 rev/s. The slope of the d-axis voltage against theta0 is 96–100 % of the model value ψ ω_e per radian.
3. **A check run at 243.12° el. agrees with the value.** The direction-odd part of v_ed is 0.010 V or less at all speeds (±0.13° el.).
4. **With 243.12° el. the reverse move passes at 8.5 and 9.25 rev/s.** On 2026-12-06 it faulted with 233.92° el.
5. **But the forward move at 9.25 rev/s reaches the speed trip (2 of 2 runs).** Once per mechanical turn, the output is at the voltage limit and i_q does not follow i_q_ref. The speed overshoot grows until the trip at 12 rev/s (section 5).
6. **dyn_set stores the value.** The firmware writes a changed motor model to `/motor_param.bin` 1 s after the change. My earlier notes said that the value is not stored. That statement was wrong (section 6). Board 1 has 233.92° el. stored again (checked after a power cycle).

## 2. Method

- **Firmware change** (`firmware_rpico/src/smol_foc.c`, not committed): the status window has one more slot. It holds the sum of the d-axis voltage error estimate `_cs.ved`, and the status line prints it as `v_ed`. Core 1 does one more load, add and store per loop. Loop end max 41.93 µs, no overrun. `tools/check_core1_ram.py`: no flash references. The build is `fw_ved.uf2` (HEAD 98840aa plus this change), on board 1 now.
- **Test:** speed mode, one FOC start per run. The base settings of `residual-errors-2026-12-06.md` section 7 (kf_e 0.1, table on). Segments +v, −v for v = 1, 2, 4, 6, 8 rev/s, 3.5 s each, a_max 100 rev/s². `foc_log 100` prints each status window (0.1 s). The analysis uses the windows after the first 1.5 s of a segment (25 windows). The first and the second half of each segment agree within 0.03 V. Thus v_ed has settled.
- **Principle:** a theta0 error ε turns part of the EMF into the d axis: ψ ω_e sin ε. ω_e changes its sign with the direction. Thus this part is odd: odd = (v_ed(+v) − v_ed(−v)) / 2. A timing error (an angle error ω_e Δt) gives a d-axis part ψ ω_e² Δt, which is even. The odd part therefore separates a constant angle error from a timing error.
- **theta0 values:** each run read the actual theta0 from its `foc: motor` line. The first 4 runs did not run with the planned values (section 6). The analysis uses the actual values.

## 3. Results

The direction-odd part of v_ed, as an angle asin(odd / ψ ω_e) (° el.):

| Run | theta0 (° el.) | 1 rev/s | 2 rev/s | 4 rev/s | 6 rev/s | 8 rev/s |
|---|---|---|---|---|---|---|
| t0, p6 | 239.92 | −3.20, −2.60 | −3.34, −3.45 | −3.22, −3.33 | −3.19, −3.23 | −3.14, −3.17 |
| m4, t0b | 229.92 | −12.92, −13.13 | −13.28, −13.27 | −13.21, −13.20 | −13.10, −13.05 | −12.86, −12.82 |
| v234 | 233.92 | −8.42 | −9.39 | −9.29 | −9.16 | −9.00 |
| v243 | 243.12 | +0.12 | −0.13 | −0.11 | −0.01 | −0.01 |

A line fit per speed over the 6 runs, odd = k (theta0 − t0z):

| Speed (rev/s) | k (V per ° el.) | Model ψ ω_e π/180 | t0z (° el.) | Residual rms (V) |
|---|---|---|---|---|
| 1 | 0.0215 | 0.0218 | 242.86 | 0.006 |
| 2 | 0.0429 | 0.0436 | 243.34 | 0.003 |
| 4 | 0.0858 | 0.0873 | 243.25 | 0.004 |
| 6 | 0.1282 | 0.1309 | 243.18 | 0.005 |
| 8 | 0.1680 | 0.1746 | 243.18 | 0.007 |

- t0z does not change with the speed. Thus the angle error is constant, and the data shows no timing error.
- **The even part of v_ed is −0.09 V per rev/s** (−0.088 V at 1 rev/s, −0.72 V at 8 rev/s). It does not change with theta0. It is linear in the speed, not quadratic. Thus it is not a timing error. Its size agrees with ω_e L i_q (L 2.7 mH, i_q 80–120 mA): 0.07 V at 1 rev/s, 0.80 V at 8 rev/s. The decoupling in `smol_ctl.c` applies −ω_e L i_q to the d axis. The cause of this even part is not known. A sign check of the d-axis cross term in the model and in the plant is the next step for it.
- Earlier theta0 measurements of board 1: 233.4–234.2° el. with the output advance t_adv 279.2 µs (spin test, speed levels), and 243–249° el. with t_adv 171–173 µs. The v_ed value 243.2° el. agrees with the second group. The measured theta0 of the spin test thus depends on t_adv. The FOC uses t_adv 279.2 µs, and the v_ed test shows no timing error with it.

## 4. Reverse-move test with theta0 243.12° el.

Position mode, the sequences of `reverse-move-board1-2026-12-06.md` (a_max 100 rev/s², cruise 5.5 s):

| Run | Result | Forward: acceleration e_x max, cruise e_x rms (counts) | Reverse: acceleration e_x max, cruise e_x rms (counts) |
|---|---|---|---|
| fr85_243 (8.5 rev/s) | pass | 108, 52 | 57, 31 |
| fr925_243 (9.25 rev/s) | speed trip in the forward move (0.47 s into the move) | 485, — | — |
| rf925_243 (9.25 rev/s) | reverse pass, speed trip in the forward move | 498, 262 | 94, 44 |

For comparison, 2026-12-06 at 8.5 rev/s: 233.92° el. faults in the reverse move (4 of 4 runs). 237.92–241.92° el. pass, with a forward cruise of 39–46 counts.

## 5. The forward event at 9.25 rev/s

The trace of both trip runs shows the same event once per mechanical turn (every 0.108 s):

1. e_x goes from −30 to +400…+560 counts in 30–40 ms, and the speed falls to 7.9–8.2 rev/s.
2. i_q_ref goes to +1.5…+1.9 A, but i_q stays at +0.15…+0.27 A. i_d goes to +0.3…+0.4 A. The output is at the voltage limit.
3. The motor then recovers, and the speed overshoots to 10.9–11.9 rev/s. The overshoot grows until the speed trip at 12 rev/s.

- The event has a fixed place in the mechanical turn. The reverse move at the same speed has a cruise e_x of 44 counts and no such event.
- At 8 rev/s in speed mode, |u| is 10.0 V in both directions (limit 13.6 V). Thus the steady voltage need is the same in both directions. The event comes from a disturbance once per turn that is stronger in the forward direction, and the voltage limit at 9.25 rev/s.
- With the stored 233.92° el., the forward move has i_d down to −0.38 A in the acceleration. This field weakening gives the forward move more voltage margin. Thus the old theta0 error possibly helped the forward move, in addition to the reverse fault that it caused. This agrees with the forward cruise e_x at 8.5 rev/s: 38 counts at 233.92° el., 52 counts at 243.12° el.
- Possible fixes for 9.25 rev/s:
  - a negative i_d reference (field weakening) above approx. 8 rev/s
  - a lower v_max for board 1
  - a faster kf_e (kf_e 3 passed 9.25 rev/s with 233.92° el., `residual-errors-2026-12-06.md` 8.1)

  No test used these fixes with 243.12° el.

## 6. Stored theta0 (correction)

- `dyn_set theta0_deg` changes the model in RAM. `_pstore_run` (`smol_motor_dyn.c`) writes the changed model to `/motor_param.bin` when it stays the same for 1 s while no test runs. The log line is "motor model store: /motor_param.bin written".
- Thus the theta0 sweep of 2026-12-06 left 239.92° el. stored on board 1 (the last run, rf_p6_925). Each run of 2026-12-06 set its own theta0 before the FOC start, thus those results are valid. Only the statements "not stored" in `reverse-move-board1-2026-12-06.md` sections 2 and 6 were wrong.
- Today, the runs t0 and p6 ran with 239.92° el. The runs m4 and t0b ran with 229.92° el. The table in section 3 uses these actual values.
- `restore_th.txt` set 233.92° el. again (store line at 277.7 s). After a power cycle, `dyn_param` shows theta0 233.92° el.

## 7. Firmware calibration foc_cal_theta0 (2026-12-07)

Request: "Yes, implement it", after the rule "if this needs to be done, it should be fully in firmware". The firmware runs the motion, measures v_ed, computes theta0 and stores it. No host analysis is necessary.

Log: `board1-cal-2026-12-07.log`. Sequences: `full-duty-cycle/gen_cal.py`.

### 7.1 The routine

- Command: `foc_cal_theta0 [rev/s] [passes]`. The servo must be off. Default speed: the EMF at half of |u| max, at most 0.9 v_max and 0.6 w_trip (`foc_set`). Default passes: 3.
- One pass:
  1. FOC start with the theta0 of the motor model.
  2. Speed +v. When the speed reference is at +v, a settle time of 1.5 s follows (v_ed settles slowly with kf_e 0.1). Then the routine takes the mean of v_ed, w and i_d over 2.0 s from the status windows.
  3. The same at −v.
  4. e = asin((v_ed(+v) − v_ed(−v)) / (2 ψ ω_e)), with ω_e = n_p (w(+v) − w(−v)) / 2.
  5. Speed 0, stop. The new theta0 is theta0 − e.
- The next pass starts with the new theta0 and checks it. The routine ends when |e| ≤ 0.3° el. (it also applies that correction), or at the pass limit.
- These conditions stop the routine and set the start theta0 again:
  - a fault or a stop command
  - a mean speed more than 5 % from the reference
  - the output at the voltage limit in a measurement
  - |e| > 30° el.
  - the time limit of the start, the ramp or the stop
- During the routine, `foc_start`, `foc_speed`, `foc_pos`, `foc_move`, `foc_iq` give a warning and do nothing. The model store does not write between the passes. It writes the result 1 s after the end.
- Code: `smol_foc.c` (`_cal_cmd`, `_cal_win`, `_cal_run`, core 0 only), `smol_motor_dyn.c` (`smol_motor_dyn_set_theta0`, the store pause). Core 1 has no new work. `tools/check_core1_ram.py`: no flash references.

### 7.2 Simulator

`sim` with `stepper_17hs16.cfg` (2-phase, `locked=0`). The spin test gives 359.68° el.

- Start 10° el.: pass 1 error +10.87° el. (theta0 359.13° el.), pass 2 error −0.08° el. Result 359.21° el. after 2 passes. The store wrote the file 1 s after the end.
- Abort test: `state off` during pass 1. The routine aborted and set 10.00° el. again. `foc_speed` and `foc_start` during the routine gave the warning.

### 7.3 Board 1

Base settings of section 2, `foc_set v_max 9`, `a_max 100`, `w_trip 12`. Each run set the start value with `dyn_set` first.

| Run | Start (° el.) | Speed (rev/s) | Pass 1 error (° el.) | Pass 2 error (° el.) | Result (° el.) | Time |
|---|---|---|---|---|---|---|
| c234 | 233.92 | 5.45 (default) | −9.08 | −0.18 | 243.18 | 16 s |
| c250 | 250.00 | 5.45 (default) | +6.72 | +0.08 | 243.20 | 16 s |
| c234v3 | 233.92 | 3.00 | −9.13 | −0.10 | 243.16 | 16 s |

- The three results agree within 0.04° el. They agree with the host analysis of section 3 (243.2° el.).
- The result does not depend on the start value (from below and from above) or on the speed (3 and 5.45 rev/s).
- The halves of each 2 s mean agree within 0.04 V. No saturated loops. The mean speed is within 0.3 % of the reference.
- Loop end max 41.57–41.68 µs, no overrun.
- After the runs, `restore_th.txt` set 233.92° el. again. After a power cycle, `dyn_param` shows 233.92° el.

### 7.4 Board 1 calibrated (2026-12-07)

Request: "Yes, calibrate board 1". Log: `board1-calkeep-2026-12-07.log`. Sequence: `full-duty-cycle/cal_keep.txt` (no `dyn_set`: the start is the stored value).

- `foc_cal_theta0` from the stored 233.92° el. at 5.45 rev/s: pass 1 error −9.15° el., pass 2 error −0.15° el. Result **243.22° el.** (2 passes).
- The model store wrote the file 1.1 s after the end. After a power cycle, `dyn_param` shows theta0 243.22° el.


### 7.5 Board 2 calibrated (2026-12-07)

Request: "calibrate board 2 too". Log: `board2-calkeep-2026-12-07.log`. Sequence: `full-duty-cycle/cal_keep_b2.txt`. It is `cal_keep.txt` with `v_max 36` and `w_trip 55`, because the 42BLF01 has a lower EMF per rev/s (np 4, psi_m 7.10 mWb). Board 1 stayed off.

- Flash `fw_cal.uf2` with picotool (serial 33FCAA4CC6FFFAB1, port 1). After the flash, `dyn_pstore` shows theta0 known.
- `foc_cal_theta0` from the stored 207.46° el. The firmware set the speed to 31.17 rev/s (EMF 5.56 V, |u| max 11.12 V).

| Segment | v_ed V (halves) | w rev/s | i_d mA | sat |
|---|---|---|---|---|
| +31.17 rev/s | −0.047 (−0.046, −0.047) | 31.164 | −1.1 | 0 |
| −31.17 rev/s | −0.047 (−0.048, −0.046) | −31.164 | −1.1 | 0 |

- Pass 1: odd 0.000 V, even −0.047 V, error +0.00° el. Result **207.45° el.** (1 pass, the change is a rounding step of 0.01°).
- The stored theta0 of board 2 had no error before the test. Thus the theta0 error is a board 1 fault only. The even part of board 2 is −0.047 V at 31 rev/s, much smaller than on board 1.
- The model store wrote the file 1.0 s after the end. After a power cycle, `dyn_param` shows theta0 207.45° el.
- Loop end max 42.13 µs, no overrun.

## 8. State after the test

- Board 1: port 2 off. Firmware `fw_cal.uf2` (HEAD 98840aa plus v_ed in the status line and `foc_cal_theta0`). **Stored theta0 243.22° el.** (`foc_cal_theta0`, 7.4). Board 2: port 1 off. Firmware `fw_cal.uf2`. **Stored theta0 207.45° el.** (`foc_cal_theta0`, 7.5, no change).
- `full-duty-cycle/runfd.sh` now uses a copy of the console runner in the session scratchpad (`tools/runck.py`, with `NOBAD=1` for the commands without a fault stop). The old helper `runb2.py` was no longer present.
- No commit has the firmware changes (`smol_foc.c`, `smol_foc.h`, `smol_motor_dyn.c`, `smol_motor_dyn.h`), these notes and the logs.
- With the calibrated theta0, 8.5 rev/s passes in both directions, but 9.25 rev/s in the forward direction needs more voltage margin (section 5).
- The scripts `gen_rev.py` and `gen_ved.py` have the constant THETA0 233.92 for the shifts of their tests. Their shifts are from the old stored value.
