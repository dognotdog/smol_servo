# Board 1: following-error fault in the reverse move (2026-12-06)

Request: "investigate the reverse move issue on board 1".

Background: `residual-errors-2026-12-06.md` 8.1–8.2. In the position mode, board 1 with kf_e 0.1 faults at 8.5 and 9.25 rev/s, always at the start of the reverse move. The forward move at the same speed passes.

Logs: `board1-rev-2026-12-06.log` (order and theta0 sweep), `board1-rev2-2026-12-06.log` (checks). Sequences: `full-duty-cycle/gen_rev.py`. Analysis: `full-duty-cycle/residual/rev_ana.py <log>`.

## 1. Summary

1. **The cause is the direction, not the history.** When the reverse move is the first move after the FOC start, it faults in the same way.
2. **The angle offset theta0 controls the fault.** The stored value is 233.92° el. At 8.5 rev/s:
   - theta0 −8, −4 and 0° from the stored value: the reverse move faults (4 of 4 runs).
   - theta0 +4, +6 and +8°: both moves pass (4 of 4 runs).
3. **The i_d in the accelerations shows the asymmetry.** With the stored theta0, the forward move has i_d down to −0.38 A. The reverse move has i_d up to +0.73 A. With theta0 +4 to +6°, both moves have −0.3 to +0.25 A.
4. **At 9.25 rev/s, theta0 +6° moves the problem to the forward move.** The forward cruise oscillates at 1× per turn with 124 counts rms (54 counts with the stored theta0). In 1 of 2 runs, the speed trip (12 rev/s) fired 4.5 s into the forward move. The reverse move passed in the other run.
5. **Conclusion:** the stored theta0 is probably 3–5° el. too small (the v_ed measurement of 2026-12-07 gives 9.3° el., theta0 243.2° el., `theta0-ved-board1-2026-12-07.md`) (0.06–0.10° mechanical, 3–5 encoder counts). The reverse fault comes from this error and the small voltage margin. At 9.25 rev/s, no tested theta0 gives a good margin in both directions with kf_e 0.1.

## 2. Method

- Board 1 alone (port 2). Firmware `fw_head.uf2` (HEAD 98840aa). Table on. The settings of `residual-errors-2026-12-06.md` section 7 with kf_e 0.1 (base).
- One FOC start per run. Per run: hold, move 1, hold 1 s, move 2, hold. Each move is a trapezoid with a_max 100 rev/s² and a cruise of 5.5 s. fr: forward first. rf: reverse first.
- theta0: `dyn_set theta0_deg <value>` before the FOC start. **Correction (2026-12-07):** the firmware stores the changed value 1 s later (`theta0-ved-board1-2026-12-07.md` section 6). Each run set its own value, thus the results are valid. The sweep left 239.92° el. stored. 233.92° el. is stored again since 2026-12-07.
- One trace per run (13 ms per sample, 20 s). With `NOSTOP=1` the runner continues after a fault. Thus the dump has the samples up to the fault.
- Per move: the i_d minimum and maximum from the move start to 0.3 s after the end of the acceleration. The acceleration has only 6–7 trace samples. Thus the i_d values are samples, not the true peaks.
- No overrun. Loop end max 41.87 µs.

## 3. Results

8.5 rev/s:

| Run | theta0 shift (° el.) | Result | Forward i_d (A) | Reverse i_d (A) | Forward cruise e_x rms (counts) | Reverse cruise e_x rms (counts) |
|---|---|---|---|---|---|---|
| fr_m8 | −8 | reverse fault | −0.52..+0.18 | +0.03..+1.15 | 31 | — |
| fr_m4 | −4 | reverse fault | −0.55..+0.25 | −0.02..+1.00 | 36 | — |
| fr_t0 | 0 | reverse fault | −0.38..+0.27 | −0.02..+0.73 | 38 | — |
| rf_t0 | 0 | reverse fault (first move) | — | −0.12..+0.76 | — | — |
| fr_p4 | +4 | pass | −0.34..+0.23 | −0.27..+0.25 | 42 | 34 |
| fr_p4b | +4 | pass | −0.38..+0.24 | −0.32..+0.22 | 40 | 32 |
| fr_p6 | +6 | pass | −0.31..+0.25 | −0.27..+0.24 | 39 | 31 |
| fr_p8 | +8 | pass | −0.26..+0.31 | −0.42..+0.20 | 46 | 31 |

9.25 rev/s:

| Run | theta0 shift (° el.) | Result | Forward: acceleration e_x max, cruise e_x rms (counts) | Reverse: acceleration e_x max, cruise e_x rms (counts) |
|---|---|---|---|---|
| warm (`board1-pm-2026-12-06.log`) | 0 | reverse fault | 141, 54 | fault |
| fr_p6_925 | +6 | forward speed trip (4.5 s into the move) | 303, 124 | — |
| rf_p6_925 | +6 | pass | 313, 125 | 137, 56 |

- In all faults of the reverse move, the sequence is the same as in `residual-errors-2026-12-06.md` 8.2. i_d goes to +0.7 to +1.15 A. i_q_ref goes to −2 A. The output is at the voltage limit (cc 25–27 / 1224–1225).
- The cruise e_x at 8.5 rev/s is 31–46 counts rms in all runs that pass. This is the oscillation at 1× per turn of `residual-errors-2026-12-06.md` 3.3 (H3). theta0 changes its strength per direction: a larger theta0 makes the forward cruise worse and the reverse cruise better.

## 4. Interpretation

- A theta0 error ε gives a d-axis EMF component ψ ω_e sin ε. This component changes its sign with the direction. The current filter puts it into v_ed, but with kf_e 0.1 v_ed follows it slowly. During the acceleration (0.085–0.093 s), the d-axis voltage error goes into i_d.
- In one direction, i_d goes negative and lowers the voltage need. In the other direction, i_d goes positive and increases the flux ψ + L i_d. Then the voltage need reaches the limit (|u| max 13.6 V, EMF 10.6 V at 8.5 rev/s and 11.6 V at 9.25 rev/s). The clamp also takes voltage from the d axis, thus i_d increases more. i_q collapses and the following error increases to the fault limit.
- This agrees with the kf_e results of `residual-errors-2026-12-06.md` 8.1: kf_e 3 passes with the stored theta0, because v_ed follows the d-axis error during the acceleration.
- The same d-axis error makes the 1× per turn oscillation stronger in one direction. Thus at 9.25 rev/s a theta0 that helps the reverse move makes the forward cruise worse.
- The balance point is between +3 and +6° at 8.5 rev/s. At 9.25 rev/s it is possibly lower (the +6° forward cruise is worse than the 0° forward cruise). Two explanations agree with this:
  1. A constant theta0 error of approx. +3 to +4°, and 9.25 rev/s is more sensitive to it.
  2. An angle error that changes with the speed (for example a timing error), in addition to a constant part.
  
  This test does not separate the two.
- Earlier theta0 measurements of board 1: 233.4–234.2° with the output advance 279.2 µs (spin test and speed levels). 243–249° with the output advance 171–173 µs. Thus the measured theta0 depends on the output advance of the test. The FOC needs approx. 237–239°.

## 5. Possible fixes

1. **A theta0 calibration from the d-axis voltage.** At a constant speed ±w, v_ed(+w) − v_ed(−w) = 2 ψ ω_e sin ε (sign convention to check). The status line has only v_eq. A firmware change can add v_ed to the status window. Then a speed-mode test at ±2 to ±8 rev/s gives ε, and also shows whether ε changes with the speed.
2. **A separate kf_e for the d axis** (`residual-errors-2026-12-06.md` 7.4 item 3). A fast v_ed removes the d-axis error during the acceleration in both directions. kf_e 3 on both axes passes 9.25 rev/s, but it makes the hold worse.
3. **More voltage margin at 9.25 rev/s**, for example a negative i_d reference (field weakening) above approx. 8 rev/s, or a lower v_max for board 1.

## 6. State after the test

- Board 1: port 2 off. Board 2: port 1 off. **Correction (2026-12-07):** the tests stored 239.92° el. on board 1, not 233.92° el. (`theta0-ved-board1-2026-12-07.md` section 6).
- No commit has these notes and logs.
