# Full-duty test cycle, boards 1 and 2 (2026-12-06)

Request: "create test cycle that can run on both boards with close to the full 25-1225 duty cycle. I assume this needs a higher speed on both boards".

Files: `full-duty-cycle/` (generator, sequences, runner, analysis). Logs: `board1-fd-2026-12-06.log`, `board2-fd-2026-12-06.log`.

## 1. Summary

1. **The cycle reaches cc 39–1211 on board 2 and cc 56–1201 on board 1** (|cc − 625| up to 586 and 576). The output limit is cc 25–1225 (600 from the zero).
2. **The full duty needs 51 rev/s on board 2 and 9.25 rev/s on board 1.** The tracking test of 2026-12-06 used 12 and 6 rev/s (±152 and ±411 cc).
3. **Board 2 needs a low acceleration limit (a_max 60 rev/s²) for safety.** At 51 rev/s the rotor has approx. 0.21 J. VBUS has approx. 72 µF (7 × 10 µF, 1 × 2.2 µF ceramic) and the firmware has no overvoltage protection. Fast braking puts this energy into VBUS. Below approx. 150 rev/s², the friction alone stops the rotor faster than the reference, so the motor never brakes.
4. **Board 1 trips at a_max 500 in the reversals at 9.25 rev/s** (speed overshoot to the trip at 12 rev/s). With a_max 100 the cycle runs without a fault.
5. Both boards ran the cycle once (table on): no fault, no overrun. Loop end max 42.39 µs (board 2), 41.73 µs (board 1).
6. **Offset table on and off with this cycle (section 7):**
   - At full duty, the table does not change the i_q error on board 2. On board 1 it lowers the i_q error by approx. 4 %.
   - On board 2 at 24 rev/s, the table lowers the speed sd by 37–39 % and the i_q error by 12–15 %.
   - On board 1 at 1.5 rev/s, the table increases the i_q error by approx. 40 %.

## 2. Limits and safety

| | Board 2 (3-phase, np 4) | Board 1 (2-phase, np 50) |
|---|---|---|
| Full-duty speed | 51 rev/s | 9.25 rev/s |
| Rotor energy at that speed (J 4.17 / 4.15 · 10⁻⁶ kg m²) | 0.21 J | 0.007 J |
| Friction deceleration (tau_ci of the stored model, B_i not included) | approx. 150 rev/s² | approx. 630 rev/s² |
| a_max of the cycle | 60 rev/s² | 100 rev/s² |
| w_trip, v_max | 55, 54 rev/s | 12, 11 rev/s |
| Terminal back-EMF at w_trip (bridge off) | 17.0 V line to line | 21.2 V between A and C |

- **Braking energy.** Board 2 has 0.21 J at 51 rev/s. If this energy goes into the 72 µF, VBUS increases from 20 V to approx. 79 V (`½ C ΔV²`, without the losses). Thus board 2 must not brake quickly at high speed. With a_max below the friction deceleration, the motor always drives. Board 1 has approx. 0.007 J. If all of it goes into VBUS, VBUS increases to approx. 27 V.
- **Bridge off at speed.** After a fault, the bridge goes off, and the motor coasts. If the terminal back-EMF is above VBUS plus 2 diode drops, the bridge diodes charge VBUS. w_trip keeps the back-EMF below approx. 21 V on both boards.
- **The FOC start sets `a_max` for the run** (`smol_foc.c`, `_k.a_max`). Thus one run has one acceleration limit. Fast accelerations at low speed and slow braking at high speed in the same run need a firmware change (a separate deceleration limit). Not done.
- **VBUS readings during the board 2 cycle.** The 1 s readings are 19.55–20.52 V. They are 19.55–19.61 V at 24 rev/s and 20.38–20.52 V at 51 rev/s, also with no ramp. Thus the readings follow the operating point, not the braking. The cause is not known. A reading each second does not show short peaks.

## 3. Speed staircase (probe)

One trace of 20 s, 2.3 s per speed level. Values from 0.6 s after each command.

Board 2 (a_max 60):

| Set speed (rev/s) | Speed sd (rev/s) | \|cc − 625\| max / p99 | i_q (A) |
|---|---|---|---|
| 12 | 0.07 | 147 / 144 | 0.125 |
| 24 | 0.09 | 287 / 285 | 0.132 |
| 32 | 0.10 | 373 / 368 | 0.154 |
| 38 | 0.10 | 436 / 435 | 0.160 |
| 42 | 0.11 | 484 / 479 | 0.171 |
| 46 | 0.12 | 528 / 524 | 0.175 |
| 50 | 0.13 | 565 / 562 | 0.166 |

Board 1 (a_max 500, second probe with w_trip 12):

| Set speed (rev/s) | Speed mean / sd (rev/s) | \|cc − 625\| max / p99 | i_q (A) |
|---|---|---|---|
| 8 | 8.00 / 0.85 | 504 / 487 | 0.118 |
| 9 | 9.02 / 0.97 | 554 / 547 | 0.125 |
| 9.25 | 9.25 / 1.01 | 576 / 569 | 0.126 |
| 9.5 | 9.47 / 1.05 | 577 / 571 | 0.126 |
| 9.75 | 9.67 / 1.09 | 573 / 563 | 0.128 |
| 10 | 9.89 / 1.16 | 593 / 590 | 0.133 |

- Above approx. 9.5 rev/s, board 1 does not reach the set speed. The output is at the voltage limit (the controller scales |u| to ulim).
- The first board 1 probe (w_trip 10.5) tripped 13 ms after the 9.5 rev/s command. The speed ripple of board 1 increases with the speed: sd 0.54 rev/s at 6 rev/s, 1.0 rev/s at 9.25 rev/s. The peak reached 10.5 rev/s. The trace (to 9 rev/s) is in the log, from a dump after the trip.

## 4. The cycle

`gen_fd.py cycle <board>` writes the sequence (`cyc_b1.txt`, `cyc_b2.txt`). It has the 4 windows of the tracking test (`stage2-lqg-plan.md` 1.45), each one trace of 20 s at 13 ms:

| Window | Board 2 (rev/s) | Board 1 (rev/s) |
|---|---|---|
| W1 hold and mid speed | 24 (9 s), 0 (3.5 s), 24 (4 s) | 4.5, 0, 4.5 |
| W2 low then high | 1.5 (7 s), 51 (9 s) | 1.5, 9.25 |
| W3 reversals at high speed | +51, −51, +51, −51 (3.4 s each) | ±9.25 |
| W4 high, low, high | 51 (5.5 s), 1.5 (5 s), 51 (5 s) | 9.25, 1.5, 9.25 |

- Each window ends with speed 0 and waits for the stop.
- The generator checks that each window fits in the trace, and that a_max is not above the safety limit of the board.
- Runner: `runfd.sh <board> <log> <name>:<cal_use>:<sequence file> ...`. It powers only the tested board, does not flash, and gives each run its own FOC start. It uses the console and hub tools of the earlier sessions in the scratchpad (`runck.py`, `runb2.py`, `hub.py`). Settings: `off_est 0`, `rip_ff 1`, `l_ff 1`, `j_adapt 1`, `det_ff 1`, `cdiff 1`, `emf_a 0`.
- Analysis: `fd_ana.py <log> <run name>` gives the duty range and the time with one valid sample. For each constant-speed segment (from the ramp end + 0.3 s), it gives the speed and i_q − i_q_ref. `probe_ana.py` for the staircase.

## 5. Results of the cycle

Duty per window:

| Board, window | cc range | \|cc − 625\| max / p99 | Time with one valid sample | Time with \|cc − 625\| ≥ 500 |
|---|---|---|---|---|
| 2, W1 (24 rev/s) | 339–912 | 287 / 279 | 45 % | 0 % |
| 2, W2 | 39–1211 | 586 / 579 | 48 % | 23 % |
| 2, W3 | 42–1208 | 583 / 579 | 67 % | 26 % |
| 2, W4 | 39–1211 | 586 / 581 | 58 % | 26 % |
| 1, W1 (4.5 rev/s) | 329–917 | 296 / 279 | 38 % | 0 % |
| 1, W2 | 56–1184 | 569 / 542 | 47 % | 10 % |
| 1, W3 | 56–1201 | 576 / 558 | 76 % | 19 % |
| 1, W4 | 69–1185 | 560 / 548 | 57 % | 13 % |

Constant-speed segments:

| Board, set speed | Speed sd (rev/s) | i_q − i_q_ref (mA rms) |
|---|---|---|
| 2, 1.5 rev/s | 0.05–0.06 | 29–34 |
| 2, 24 rev/s | 0.07–0.08 | 76–77 |
| 2, ±51 rev/s | 0.13–0.14 | 177–182 |
| 1, 1.5 rev/s | 0.09–0.10 | 28–31 |
| 1, 4.5 rev/s | 0.33–0.34 | 58–61 |
| 1, +9.25 rev/s | 1.03–1.13 | 156–162 |
| 1, −9.25 rev/s | 0.68 | 99–101 |

- At full duty, the i_q error is 4–5 times larger than at 1.5 rev/s on both boards. This test does not examine the cause.
- Board 1 has a smaller speed ripple and i_q error at −9.25 rev/s than at +9.25 rev/s.
- The first board 1 cycle (a_max 500) tripped at the second reversal (−9.25 to +9.25 rev/s), 48 ms after the command. The step from 1.5 to 9.25 rev/s in W2 overshot to 11.55 rev/s.

## 6. Open items

- A deceleration limit separate from a_max (firmware), for fast accelerations in the same run as the high speeds of board 2.
- A fast VBUS check during the braking of board 2, for the friction calculation. Possible methods: a scope on VBUS, or a VBUS maximum in the firmware.
- The cause of the large i_q error at full duty.

## 7. Offset table on and off with the full-duty cycle

Request: "Yes, run it" (the on/off comparison with this cycle).

Logs: `board1-fdcu-2026-12-06.log`, `board2-fdcu-2026-12-06.log`. Analysis: `full-duty-cycle/fdcu_ana.py <log>`.

### 7.1 Method

- Per board, 5 runs of the cycle in this order: warm (table on, not used), on1, off1, off2, on2. Each run has its own FOC start. The order on, off, off, on cancels a linear drift.
- The same a_max as before: 60 rev/s² (board 2) and 100 rev/s² (board 1).
- Per constant-speed segment (from the ramp end + 0.3 s): speed sd, i_q − i_q_ref rms, i_d rms.
- Per duty class, all windows together: the samples with |cc − 625| ≥ 500, 300–499 and < 300.
- Spread: the larger of |on1 − on2| and |off1 − off2|. A change is real only if it is larger than the spread.
- No fault, no trip, no overrun in the 10 runs. Loop end max 41.76 µs (board 1) and 42.41 µs (board 2).

### 7.2 Results per duty class (all windows, mA rms, i_q − i_q_ref / i_d)

| Board | Class | on1 | on2 | off1 | off2 |
|---|---|---|---|---|---|
| 2 | ≥ 500 | 176 / 131 | 175 / 139 | 174 / 134 | 176 / 131 |
| 2 | 300–499 | 168 / 127 | 167 / 133 | 168 / 128 | 168 / 124 |
| 2 | < 300 | 51 / 51 | 50 / 52 | 58 / 56 | 53 / 50 |
| 1 | ≥ 500 | 150 / 193 | 147 / 197 | 156 / 201 | 153 / 199 |
| 1 | 300–499 | 130 / 145 | 135 / 157 | 138 / 159 | 134 / 149 |
| 1 | < 300 | 38 / 92 | 42 / 91 | 38 / 91 | 40 / 95 |

- Board 2: at |cc − 625| ≥ 300, the on and off runs have the same i_q error. The i_d values overlap.
- Board 1: at |cc − 625| ≥ 500, the i_q error is 147–150 mA with the table. Without the table it is 153–156 mA (approx. −4 % with the table). The ranges do not overlap. At 300–499 the ranges overlap.

### 7.3 Results per segment

Board 2:

| Segment | Metric | on1 | on2 | off1 | off2 |
|---|---|---|---|---|---|
| W1, 24 rev/s, first | speed sd (rev/s) | 0.080 | 0.081 | 0.129 | 0.128 |
| W1, 24 rev/s, second | speed sd (rev/s) | 0.084 | 0.070 | 0.133 | 0.120 |
| W1, 24 rev/s, first | i_q error (mA) | 77 | 73 | 88 | 82 |
| W1, 24 rev/s, second | i_q error (mA) | 74 | 73 | 90 | 84 |

- At 24 rev/s the table lowers the speed sd by 37–39 % and the i_q error by 12–15 %. All on runs are better than all off runs.
- At 51 rev/s (W2, W3, W4), the speed sd and the i_q error change by 3 % or less. The spread is 0–13 %.
- In W2 at 51 rev/s, the i_d rms is 4 % higher with the table (spread 3 %). The other 51 rev/s segments do not show this change.
- At 1.5 rev/s the change is within the spread.

Board 1:

| Segment | Metric | on1 | on2 | off1 | off2 |
|---|---|---|---|---|---|
| W2, 1.5 rev/s | i_q error (mA) | 33 | 40 | 24 | 27 |
| W4, 1.5 rev/s | i_q error (mA) | 29 | 47 | 26 | 27 |
| W3, +9.25 rev/s, first | speed sd (rev/s) | 0.86 | 1.00 | 1.14 | 0.96 |

- At 1.5 rev/s the table increases the i_q error by 42–43 %. In W2 this is more than the spread (28 %). In W4 the spread is larger (66 %), because on2 is much higher than on1.
- At 9.25 rev/s the table lowers the speed sd by 2–11 % and the i_q error by 0–6 %. Most of these changes are within the spread.
- At 4.5 rev/s (W1) the table lowers the i_q error by 3–4 % (spread 3–5 %).

### 7.4 Interpretation

- The full duty does not make the table more useful. At |cc − 625| ≥ 500 the table lowers the i_q error by 4 % on board 1 and has no effect on board 2. This error (150–176 mA) is 4–5 times the error at 1.5 rev/s, so the table does not remove its cause.
- The result on board 2 at 24 rev/s agrees with the tracking test at 12 rev/s (speed error 10–14 % lower with the table). The result at 6 rev/s in the tracking test was the opposite (5–9 % higher). Thus the effect of the table on board 2 depends on the speed.
- The result on board 1 at 1.5 rev/s agrees with the tracking test (+19 % speed error at 1.5 rev/s). The table increases the low-speed error on board 1 in both tests.

## 8. State after the test

- Both boards run `fw_head.uf2` (HEAD 98840aa). After the on/off runs: board 2 (port 1) on, board 1 (port 2) off.
- `cal_use 1` (the default). The runner saved no setting.
