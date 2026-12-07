# Offset table on and off: FOC tracking at low and high speeds and accelerations (2026-12-06)

Request: "test if using the calibration table improves FOC tracking at low and high speeds and accelerations, or makes it worse".

Logs: `board2-cu2-2026-12-06.log`, `board1-cu2-2026-12-06.log`.

## 1. Summary

1. **The table does not improve the tracking during accelerations on either board.** The position lag against the reference trajectory changes by 13 % or less, within the spread of the runs. This is true for both a_max 1500 (speed steps) and a_max 4 (slow ramps).
2. **Board 2 (3-phase): the table improves the tracking at 12 rev/s and makes it worse at 6 rev/s.**
   - At 12 rev/s, the speed error is 10–14 % lower with the table. The 1× part of the i_q error is 26–48 % lower, but the spread is 29–43 %.
   - At 6 rev/s, the speed error is 5–9 % higher with the table (spread 1–6 %). At a_max 4, the i_q error is also 10 % higher (spread 5 %).
   - At 1.5 rev/s and at standstill, the difference is within the spread.
3. **Board 1 (2-phase stepper): the table makes the tracking worse or has no effect.** It does not improve any speed class by more than the spread.
   - At 6 rev/s and a_max 1500, the speed error is 17 % higher (spread 8 %). The i_q error is 7 % higher (spread 3 %).
   - At a_max 4 and 1.5 rev/s, the speed error is 19 % higher. At 3 rev/s, it is 9 % higher. The spread is 3 % for both.
4. **The table costs 0.17–0.18 µs per loop.** Mean loop end with the table on: 41.90 µs (board 2) and 41.18 µs (board 1). With the table off: 41.72 µs and 41.00 µs.
5. The FOC start baseline with the table on is 130–200 mA lower per channel than with the table off. This is the constant part of the table. It does not change the tracking, because the baseline removes it.

## 2. Method

- Firmware: `fw_head.uf2`, the build of HEAD 98840aa (with the integer zero calibration). The runner flashed it on both boards. One board powered at a time: board 2 first (port 1), then board 1 (port 2).
- The stored tables (`cal_show`): cc 25..1225, step 16, 76 knots, gain 20, VBUS 20.03 V on both boards.
- Sequence: the tracking test of `stage2-lqg-plan.md` 1.45 (`tk_seq_b<board>_a<a_max>.txt`). Each run has its own FOC start (a new baseline with its `cal_use`) and 4 trace windows of 20 s (1536 samples at 13 ms):
  - W1: hold, mid speed, standstill, mid speed.
  - W2: 1.5 rev/s, then high speed.
  - W3: reversals at mid speed every 2.5 s.
  - W4: high speed, 1.5 rev/s, high speed.
  - Mid / high speed: 6 / 12 rev/s on board 2, 3 / 6 rev/s on board 1.
- Runs on each board:
  - a warm-up run (table on, a_max 1500, not used)
  - a_max 1500 with the table on, off, off, on
  - a_max 4 with the table off, on, on, off
- The order on-off-off-on balances a slow drift.
- Other settings: `off_est 0`, `rip_ff 1`, `l_ff 1`, `j_adapt 1`, `det_ff 1`, `cdiff 1`, `emf_a 0`, jerk 1e5 rev/s³ (default).
- Runner and analysis: `runcu2.sh`, `ana_cu2.py`, `stat_cu2.py`, `md_cu2.py` in `/private/tmp/claude-501/s/851389915369/scratchpad/cu/`.

**Metrics.** `foc_speed` runs the FOC in the speed mode. In this mode the trace gives x = x_ref (the firmware sets x_ref to the estimate). Thus the test measures the speed tracking:

- The analysis calculates the speed reference again: the jerk-limited ramp of `smol_foc.c` to each set speed, from the board time of each `foc_speed` command (console timestamps). The mean speed error at constant speed is −1.4 to −0.3 mrev/s on board 2. Thus the reference agrees with the firmware.
- Each segment (between 2 commands) has a ramp part (reference acceleration not zero, plus 0.3 s) and a constant part (the rest).
- Constant part: speed error w − w_ref (filter speed, mrev/s rms), and i_q − i_q_ref (mA rms). Also the 1× electrical part of i_q − i_q_ref: a fit of the harmonics 1–6 in windows of 1.5 s, median of the windows.
- Ramp part: the position lag (encoder position minus the integral of w_ref from the segment start, counts, maximum). At a_max 1500, a speed step takes approx. 22 ms, less than 2 trace samples. Thus the speed error in the ramp part depends mostly on the sample times, and the position lag is the better measure.
- Each table cell: table on / table off (mean of the 2 runs of each setting). Then the change and the spread, both in % of the off value. The spread is the larger difference between the 2 runs with the same setting.
- Board 1 has 50 pole pairs. At 3–6 rev/s the electrical frequency is 150–300 Hz, and the trace has 77 samples per second. Thus the 1× values of board 1 come from few angle samples per window and have a large spread.

## 3. Results, board 2

No fault, no overrun. 36 traces.

Constant speed, a_max 1500:

| Speed | Speed error (mrev/s rms) | i_q − i_q_ref (mA rms) | 1× of i_q − i_q_ref (mA) |
|---|---|---|---|
| Standstill | 30 / 30 (+1 %, 3 %) | 23 / 24 (−5 %, 6 %) | — |
| 1.5 rev/s | 60 / 60 (−1 %, 8 %) | 28 / 29 (−4 %, 6 %) | 10 / 12 (−16 %, 26 %) |
| 6 rev/s | 75 / 71 (+5 %, 1 %) | 30 / 31 (−2 %, 7 %) | 13 / 14 (−3 %, 17 %) |
| 12 rev/s | 80 / 92 (−14 %, 6 %) | 37 / 40 (−9 %, 4 %) | 11 / 20 (−48 %, 29 %) |

Constant speed, a_max 4:

| Speed | Speed error (mrev/s rms) | i_q − i_q_ref (mA rms) | 1× of i_q − i_q_ref (mA) |
|---|---|---|---|
| Standstill | 30 / 30 (−1 %, 2 %) | 24 / 22 (+6 %, 8 %) | — |
| 1.5 rev/s | 57 / 58 (−1 %, 2 %) | 29 / 27 (+6 %, 4 %) | 8 / 8 (−8 %, 33 %) |
| 6 rev/s | 77 / 70 (+9 %, 6 %) | 30 / 28 (+10 %, 5 %) | 10 / 5 (+99 %, 117 %) |
| 12 rev/s | 86 / 96 (−10 %, 14 %) | 39 / 38 (+3 %, 7 %) | 13 / 18 (−26 %, 43 %) |

Ramps:

| a_max, ramps | Position lag (counts, max) | i_q − i_q_ref (mA rms) |
|---|---|---|
| 1500, from and to standstill | 1141 / 1127 (+1 %, 3 %) | 32 / 33 (−3 %, 35 %) |
| 1500, between speeds | 1330 / 1314 (+1 %, 1 %) | 33 / 36 (−8 %, 2 %) |
| 1500, reversals | 1694 / 1671 (+1 %, 1 %) | 34 / 33 (+1 %, 16 %) |
| 4, from and to standstill | 1097 / 1090 (+1 %, 3 %) | 31 / 28 (+12 %, 7 %) |
| 4, between speeds | 1194 / 1217 (−2 %, 1 %) | 30 / 31 (−1 %, 5 %) |
| 4, reversals | 1640 / 1616 (+1 %, 2 %) | 29 / 27 (+8 %, 2 %) |

At 12 rev/s, there are 12 table-on speed errors (3 segments, 2 runs, 2 a_max values). 10 of them are smaller than both table-off values of the same segment. The 2 exceptions are in W4 at a_max 4 (93 and 96 mrev/s against 92–104 mrev/s).

## 4. Results, board 1

No fault, no overrun. 36 traces. Board 1 has the ADC stub rework of 2026-12-06 (`terminal-a-table-2026-12-05.md` 18). The stored table is from before the rework. Section 18 found no change of the ADC values from the rework.

Constant speed, a_max 1500:

| Speed | Speed error (mrev/s rms) | i_q − i_q_ref (mA rms) | 1× of i_q − i_q_ref (mA) |
|---|---|---|---|
| Standstill | 67 / 65 (+2 %, 37 %) | 14 / 14 (+4 %, 7 %) | — |
| 1.5 rev/s | 89 / 82 (+8 %, 14 %) | 35 / 27 (+28 %, 70 %) | 32 / 25 (+27 %, 179 %) |
| 3 rev/s | 133 / 125 (+7 %, 12 %) | 36 / 38 (−5 %, 8 %) | 35 / 42 (−17 %, 14 %) |
| 6 rev/s | 460 / 392 (+17 %, 8 %) | 87 / 81 (+7 %, 3 %) | 19 / 14 (+35 %, 108 %) |

Constant speed, a_max 4:

| Speed | Speed error (mrev/s rms) | i_q − i_q_ref (mA rms) | 1× of i_q − i_q_ref (mA) |
|---|---|---|---|
| Standstill | 64 / 66 (−3 %, 3 %) | 14 / 14 (−2 %, 8 %) | — |
| 1.5 rev/s | 104 / 88 (+19 %, 3 %) | 38 / 27 (+40 %, 31 %) | 38 / 18 (+113 %, 67 %) |
| 3 rev/s | 144 / 131 (+9 %, 3 %) | 33 / 29 (+14 %, 27 %) | 30 / 33 (−7 %, 60 %) |
| 6 rev/s | 609 / 599 (+2 %, 1 %) | 88 / 86 (+3 %, 1 %) | 22 / 13 (+71 %, 104 %) |

Ramps:

| a_max, ramps | Position lag (counts, max) | i_q − i_q_ref (mA rms) |
|---|---|---|
| 1500, from and to standstill | 573 / 577 (−1 %, 15 %) | 71 / 58 (+23 %, 20 %) |
| 1500, between speeds | 605 / 580 (+4 %, 3 %) | 69 / 69 (0 %, 64 %) |
| 1500, reversals | 904 / 906 (0 %, 2 %) | 47 / 39 (+22 %, 12 %) |
| 4, from and to standstill | 550 / 517 (+6 %, 7 %) | 39 / 35 (+14 %, 7 %) |
| 4, between speeds | 606 / 540 (+12 %, 20 %) | 50 / 47 (+7 %, 7 %) |
| 4, reversals | 798 / 921 (−13 %, 17 %) | 32 / 26 (+24 %, 35 %) |

- In run on2 (a_max 1500), the 1.5 rev/s segments have a large 1× i_q error (52–56 mA, the other runs 8–28 mA). Run on1 does not have it. Thus the 1.5 rev/s values at a_max 1500 have a large spread.
- At 6 rev/s and a_max 1500, the table-on runs have 425–504 mrev/s in the 3 segments, the table-off runs 334–433 mrev/s.

## 5. Interpretation

- The table holds the response of the amplifiers to the switching with all 3 terminals at the same cc (id_cal). In the FOC, the terminals have different cc. Terminal A responds to the edges of every terminal (`terminal-a-table-2026-12-05.md` 15–16). Thus the table does not agree with the FOC operating point. This agrees with `stage2-lqg-plan.md` 1.42 and 1.43: the FOC data does not have the table shape.
- On board 2 at 12 rev/s, the table improves the tracking. The cause is not known. A possible cause: at 12 rev/s the cc range per electrical turn is the largest. A part of the table shape possibly agrees with the FOC there. This test does not examine it.
- In `stage2-lqg-plan.md` 1.43, the table increased the 1× terminal sum of board 2 at 9–12 rev/s. This test measures the tracking (speed and i_q), not the terminal sum. The two results do not contradict each other: the sum is not a torque component.

## 6. State after the test

- Both boards run `fw_head.uf2` (HEAD 98840aa). Before the test, board 1 ran `fw_og.uf2` and board 2 ran `fw_tt.uf2`.
- Board 1: port 2 on. Board 2: port 1 off.
- `cal_use 1` (the default) at the end. The runner saved no setting. The stored tables did not change.
