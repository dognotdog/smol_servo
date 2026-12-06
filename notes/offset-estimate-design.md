# Online offset estimate of the current sense: design

Status 2026-12-04: uncommitted firmware (`tf/fw_oe.uf2`), `foc_set off_est 1`, default 0. Test history: `stage2-lqg-plan.md` sections 1.44 (constant speeds) and 1.45 (tracking test). Figures and plots: [plots/offset-estimate-design.html](plots/offset-estimate-design.html).

## Purpose

- The current sense channels have offsets that change after the FOC start. On board 1 the first run after a boot has a differential offset of approx. 110 mA.
- The FOC sees a differential offset as a 1× electrical error in i_d and i_q.
- The offset table (`/isense_cal.bin`) does not remove this error. The FOC data does not show the table shape, and on board 2 the table increases the error (sections 1.42, 1.43).
- The estimator corrects the differential offset during motion, with no calibration sweep.

## Signal model

- Channel p measures z_p = kc_p · i + δ_p. kc_p is the projection vector of terminal p in the stator frame (i1, i2). δ_p is the offset of the channel.
- Board 2 (3-phase): kc = A (1, 0), B (−1/2, √3/2), C (−1/2, −√3/2). Board 1 (2-phase, shared terminal S): kc = A (1, 0), C (0, 1), S (−1, −1).
- The sum of kc_p is 0 on both boards. Thus δ_p has two parts:
  - The common part (the mean of δ_p). It goes to the filter state b and has no effect on the torque.
  - The differential part o_δ, the least squares projection of δ_p on kc_p. The filter current gets the error o_δ, a constant vector in the stator frame.
- In the rotor frame, o_δ turns at the electrical speed. Thus it is a 1× electrical error of i_d and i_q.

## Principle

1. The current law makes the filter current i_s follow the reference. At speed the reference turns in the stator frame, so the mean of i_s over whole electrical turns is 0.
2. The real current is i_s − (o_δ − o). Its DC part in the stator frame is −(o_δ − o).
3. A DC current in the stator frame needs a DC voltage: DC(u) = R · DC(i). The inductance and the EMF give no DC part over whole turns.
4. Thus DC(i_s − u_s / R) = o_δ − o. An integrator on this value drives o to o_δ.
5. The DC part has no delay. Thus the timing of u_s and i_s does not matter.
6. An error of R changes only the speed of convergence. At the end point, DC(i_s − u_s / R) = 0 for each value of R.

## Firmware

- `smol_ctl_measure`: if |ω_e| ≥ 2π · off_wmin, then o += (T / off_tau) · (i_s − u_s / R). Below off_wmin the estimate holds.
  - i_s: the filter current at t_m, in the stator frame.
  - u_s: the applied voltage of the last loop, after the |u| limit, in the stator frame (`smol_ctl_control` stores it).
- `_cf_term`: each terminal measurement is corrected by oc_p = kc_p · o. The sum of oc_p is 0.
- The FOC start sets o to 0. The zero reference at the FOC start (`base`) stays in use.
- Settings: `foc_set off_est 0|1`, `off_tau` (s, default 2), `off_wmin` (electrical Hz, default 5).
- Cost: approx. 0.45 µs per loop on both boards.
- Trace columns 17 and 18: o1, o2 (A). `foc_status` prints o and the 3 terminal values.

## Assumptions

| # | Assumption | What the tests show |
|---|---|---|
| 1 | The offset of each channel is constant during τ (2 s). It does not depend on the current, the duty, the speed or the switch pattern. | Sim: correct by design. Boards: the estimate changes with the speed (board 1: −30 mA at 3 rev/s, −17 mA at 6 rev/s, section 1.44). Thus this assumption is probably not fully correct on the boards. |
| 2 | The applied voltage is the real mean phase voltage. The dead time, the VBUS ripple and the bridge errors have no DC part in the stator frame. | Not tested. A DC voltage error ΔU gives an estimate error ΔU / R (1 mV gives approx. 0.7–0.9 mA). |
| 3 | A DC current needs the DC voltage R · i. The inductance and the EMF give no DC part over whole turns. | Sim: correct. |
| 4 | At speed the reference has no DC part in the stator frame. | Sim: the speed changes and reversals move the estimate by less than approx. 5 mA. |
| 5 | The channel gains are equal. | User decision of 2026-11-19 (no gain correction). A gain error gives a 2× component, which the estimator does not correct. |
| 6 | The common part has no effect on the torque. | Correct by the model (state b). |
| 7 | The zero reference at the FOC start is correct at that time. | Board 1 run 1: an offset of approx. 110 mA appears after the start. Thus the offset drifts after the zero reference. |

## Tracking test (section 1.45)

| Result | Sim | Board 1 | Board 2 |
|---|---|---|---|
| Time to 63 % / 90 % | 2–3 s / 4–6 s | Not measurable (no known offset) | Not measurable |
| Effect of ramps, reversals, standstill on o | < 5 mA | Standstill: up to 12 mA (gate opens on speed noise) | Small |
| First FOC run (large offset) | – | o approx. 100 → 150 mA, estimate follows | o approx. 60 → 110 mA, estimate follows |
| Later runs | – | o moves 20–35 mA with the move type and the speed | o moves 10–25 mA |
| 1× error, later runs: on / off | 0.1–8 / 27–37 mA (board 1 plant) | Reversals 6–34 / 33–48 mA. 6 rev/s 11–18 / 8–12 mA | 2–14 / 1–15 mA |

Conclusions:
1. The estimator removes the large drift of the first FOC run on both boards.
2. After that, DC(i − u / R) depends on the operating point on both boards. The sim does not show this. Thus an assumption of the model is not fully correct on the hardware (probably assumption 1 or 2).
3. The gate on the measured speed does not hold the estimate at standstill on board 1 (np 50).

## Open questions

- Which physical effect makes the estimate change with the speed and the move type (assumption 1 or 2)?
- What causes the large offset drift in the first FOC run after a long time with the driver off? Possible causes: thermal drift of the sense amplifiers or of the bridge.
- Which gate holds the estimate at standstill on board 1 (reference speed, number of turns)?
- Is a shorter τ, or an estimate as a function of the operating point, better?
- Can the filter estimate o as a state (random walk), not as a separate integrator?
- Can the estimate also work at low speed and at standstill?
