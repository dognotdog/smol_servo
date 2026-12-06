# Terminal A sense error, boards 1 and 2 (2026-12-05)

Request: "diagnose the terminal A mismatch, run whatever trace or capture you have to do on board 1 with the scope probes attached".

Plots: [plots/terminal-a-table-2026-12-05.html](plots/terminal-a-table-2026-12-05.html).

Logs:

- `board1-ta-2026-12-05.log`: fw_og.uf2. Stored table, id_cal, id_xt sweeps, id_cal repeat, 4 scope captures.
- `board1-ta-t1-2026-12-05.log`: test image T1 (auxiliary ADC reads in a different order).
- `board1-ta-t2-2026-12-05.log`: test image T2 (terminal A current sampled in PWM period 1).
- `board1-ta-hd-2026-12-05.log`: hold shift test (sample hold at 450 and 510 clocks, then fw_og at 390 clocks).
- `board2-ta-hd-2026-12-05.log`: the same hold shift test on board 2 (section 11).
- `board2-solo-2026-12-05.log`, `board1-solo-2026-12-05.log`: one-terminal calibration sweep (section 13). Board 1 also has 4 scope captures of the terminals.
- `board2-pair-2026-12-05.log`, `board1-pair-2026-12-05.log`: two-terminal calibration sweep (section 14). Board 1 also has 3 scope captures of the terminals.
- `board2-xt-2026-12-06.log`, `board1-xt-2026-12-06.log`: id_xt sweeps of A, B and C, each 2 times, between 2 id_cal runs (section 16). No flash.
- `board2-gd-2026-12-06.log`, `board1-gd-2026-12-06.log`: id_cal at amplifier gain 20, 10, 5 and at drive strength 0–3 (section 17). No flash.
- `board1-xt-rw-2026-12-06.log`: board 1 after the rework of the auxiliary ADC stubs. Zero calibration, id_cal, id_xt sweeps (2 times), id_cal, zero calibration (section 18).
- `board1-zc-2026-12-06.log`, `board2-zc-2026-12-06.log`: zero calibration at gain 20, 10 and 5 (section 19). First the current image, then the integer-sum image fw_zc.uf2 with 1 id_cal, then the current image again.

Setup:

- Board 1 only: hub port 2 on, port 1 off. Section 11: board 2 only, port 1 on, port 2 off.
- Board 1: scope probes on terminals A, B and C (10:1) and the digital port D8–D15. Board 2: no analog scope probes.
- No table file (`id_cal` with off_phase 4).
- At the end, board 1 runs fw_og.uf2 (port 2 on), and board 2 runs fw_tt.uf2 (port 1 off).

## 1. Summary

1. **The error is in the terminal A sense path.** The ADC order and the PWM period of the sample do not cause it. Two test images changed these. The A pattern stayed on A with the same size. B and C stayed smooth (section 4).
2. **The A error depends on the time of the switching edges, not on the A current.** In the id_xt sweep of terminal C, the terminal A voltage does not change. But the A reading changes by up to 130 mA. It has the same trough at cc 745–793 as in the A sweep and the B sweep (section 3).
3. **The A pattern repeats well on board 1.** In all 10 id_cal runs, A1 has troughs at cc 25 (−86 to −145 mA) and at cc 697 (−112 to −142 mA). It has a peak at cc 457 (+74 to +144 mA). The rms of the A1 shape is 68–75 mA in the 6 runs of section 4. B and C have 5–27 mA rms.
4. **The terminal voltages are the same on A, B and C** (scope, section 5). The power stage does not show an A-specific effect.
5. **The A1 error is a function of the time from the fall edge to the sample hold** (section 9). With the hold 60 clocks later, the A1 pattern moves by +52 to +68 cc. With 120 clocks later, it moves by +124 cc. The control run moves by +4 cc.
6. **The A1 error is a slow response of the terminal A sense signal after the fall edges.** Against the time from the fall command to the hold, A1 has a trough at approx. 6.1 µs. Then it has a peak at 7.8 µs and a trough at 9.4 µs (±130 mA). These are 3 extremes in a 6–10 µs window. They do not show that the response is periodic. Old scope data of the sense lines (2026-11-17) shows a late response on SOA only, approx. 1 µs later and half the size (section 8).
7. **Board 2 has the same kind of A error, without analog scope probes** (section 11). Its A1 shape is larger (rms 126–135 mA) and also follows the time from the fall edge to the hold. Its extremes come earlier: trough at 5.7–5.9 µs, peak at 6.5–6.7 µs, trough at 7.8–8.0 µs. Thus the terminal probes on board 1 are not the main cause.
8. **The board design has A-specific differences in the shunt and sense routing** (section 6). These agree with the earlier result that both boards have the same A drop. No test examined them.
9. **The A1 error does not need a fast edge on terminal A** (section 13). In one test, only one half bridge switches, and the other 2 are off. A1 then has the same shape for A, B or C as the switching terminal (correlation +0.73 to +0.89, both boards). When all 3 switch, the A1 shape is different. It is not the sum of the 3 one-terminal shapes.
10. **The A1 shape depends on the number of switching terminals, not on which terminals switch** (section 14). With 2 switching terminals, the 3 runs agree with each other. The shapes for 1, 2 and 3 switching terminals are different from each other. On board 2, the 2-terminal shape is the smallest. In these runs, the disabled terminals follow slowly through the windings. Thus the runs do not give the response to the edges of one terminal alone.
11. **B1 and C1 follow their own terminal. A0 and A1 do not** (section 15). When B or C switches, its sample 1 shape is the same with 1, 2 or 3 switching terminals. When A switches, terminal A has the same waveform in all modes, but the A1 shape changes with the other terminals. When A floats and only B or C switches, terminal A has a very different waveform. But A1 then has the same shape as with only A switching.
12. **With different duties, B and C still follow only their own terminal** (section 16). In id_xt, one terminal sweeps and the other 2 stay at cc 625. A constant B or C terminal reads a straight line (the real current) within the repeat noise of 3–6 mA. A swept B or C terminal has the non-linear part of its own id_cal shape. A constant terminal A has an A1 residual of 27–52 mA. Its shape is the same when A, B or C sweeps (+0.95 to +0.99, both boards).
13. **The A error comes before the amplifier gain, and the edge speed does not change it** (section 17). At gain 5, an error after the amplifier would be 4 times larger in mA. The measured A1 size changes by ×0.72 (board 2) and ×1.46 (board 1). Drive strength 0–3 does not change A1. With the bridge off (zero calibration), A also has an extra noise of approx. 0.45 mV at the shunt input. B and C do not have it. A candidate source is the 12 V buck converter U5 (VDD of the TMC6200), next to the A shunt.
14. **The rework of the auxiliary ADC stubs on board 1 does not change the A error** (section 18). The A1 shape, the A noise, the zero calibration noise of A and the id_xt results stay the same.
15. **The B zero calibration sigma of 0.0 mV is a firmware arithmetic error** (section 19). The zero calibration adds the squares in float32, and the variance is a small difference of 2 large numbers. B on board 1 at gain 20 is far from the nominal zero (2.03 V). For it, the result is negative, and the code sets it to 0. The B signal itself has normal noise. The zero calibration now uses integer sums (`smol_servo_loop.c`, not committed). With it, B on board 1 at gain 20 gives 3.0–3.3 mV, the same as C.

## 2. Method

- `id_cal 25 1225 100 10 625 4`: all 3 terminals at the same cc, cc up and down. Values: the up/down mean minus the mean at cc 600–650.
- `id_xt X 626 1075 200 625 5`: terminal X at cc and at its mirror (2 · 625 − cc) on alternate loops. The other 2 terminals stay at 625.
- Sample times: sample 0 holds at counter 0 + 390 clocks (valid for cc ≥ 409). Sample 1 holds at 1640 clocks (valid for cc ≤ 857). The terminal falls at cc and rises at 2500 − cc.
- ADC order in fw_og: block i (PWM period i) reads [I_i, aux 2i+3, I_i, aux 2i+4]. Thus A1 comes after VBUS, A0 after TEMP, B1 after VA, C1 after VC.

## 3. Results with fw_og

### 3.1 id_cal

| Channel | Shape rms (mA), 3 runs | Remarks |
|---|---|---|
| A1 | 72.6, 74.6, 72.9 | troughs at cc 25 and 697, peak at cc 457 |
| A0 | 51.1, 57.7, 53.4 | trough at cc 457, rise above cc 1177 |
| B1, C1 | 15.6–23.2 | smooth ramps, −40 to +46 mA |
| B0, C0 | 4.7–8.8 | flat |

The third run is the first scope run (cc 480 warmup). The up − dn values of A are mostly within ±40 mA, so the A shape is not a drift.

### 3.2 id_xt

A1 against the cc of the sweeping terminal (mA, bins of 48 cc):

| Sweep | cc 361 | cc 457 | cc 745 | cc 793 |
|---|---|---|---|---|
| A | −81 | −9 | −124 | −102 |
| B | −48 | +7 | −137 | −119 |
| C | −93 | −14 | −130 | −122 |

- The trough at cc 745–793 has the same size in all 3 sweeps.
- In the C sweep, terminal A stays at 625, so the A current does not change from the sweep.
- B1 and C1 show the real winding currents: smooth ramps of ±50–125 mA.

## 4. Test images T1 and T2

I built both images from a scratch copy of the repository source, with one change in `smol_servo_adc.c`. The repository files did not change.

- **T1:** a different order of the auxiliary reads. A1 then comes after TEMP, B1 after VBUS, C1 after VC, A0 after VDD, B0 after VB, C0 after VA.
- **T2:** the ADC samples the terminal B current in PWM period 0 and the terminal A current in period 1. The auxiliary order is as in fw_og.

Result (id_cal, 2 runs per image):

| Image | A1 rms (mA) | A1 at cc 697 | A1 at cc 457 | Correlation of A1 with the first fw_og run |
|---|---|---|---|---|
| fw_og | 72.6, 74.6 | −133, −112 | +74, +144 | 1, +0.83 |
| T1 | 71.3, 69.8 | −128, −142 | +117, +103 | +0.85, +0.80 |
| T2 | 72.6, 68.0 | −128, −135 | +107, +109 | +0.83, +0.80 |

- The A1 shape does not change. The difference between the images is the same as the difference between 2 runs of one image (rms 37–47 mA).
- The A0 shape also stays on A (rms 46–51 mA).
- In T1, B1 comes after VBUS, and it stays smooth. Thus the VBUS read before A1 does not cause the A1 error.
- In T2, the ADC samples B in period 0, and B stays smooth. Thus the period slot does not cause the A1 error.
- In the T2 id_xt sweeps, the A values change. Possible cause: id_xt alternates cc and its mirror at each loop, so the winding current has a ripple at the loop rate. A sample in period 1 sees a different point of this ripple. The id_cal runs keep cc constant, so the comparison uses them.

The first T1 image had the channel table in flash. The ADC interrupt on core 1 then did not run (vbus 0 V, t_chip 437 °C). The second T1 image has the table in RAM (`__not_in_flash("adc")`).

## 5. Scope captures

id_cal warmup at cc 480, 600, 625 and 720 (all 3 terminals at the same cc). Capture of 32 ms at 8 ns, folded on the PWM period (1919 periods).

| cc | VS plateau (V) | Low plateau in the sample 1 window, A / B / C (V) | Peak-to-peak in the window (V) |
|---|---|---|---|
| 480 | 20.50 | −0.21 / −0.03 / −0.28 | 0.10–0.12 |
| 600 | 20.35 | −0.35 / −0.03 / −0.39 | 0.14–0.17 |
| 625 | 20.35 | −0.35 / −0.04 / −0.40 | 0.16–0.17 |
| 720 | 20.35 | −0.36 / −0.04 / −0.42 | 0.17–0.18 |

- The 3 terminals have the same ripple. No terminal shows a ringing in the sample window.
- The low plateau of B is near 0 V, because the shared terminal B carries the sum of the two winding currents.
- The scope set the overflow flag on channels B and C, probably from edge spikes above the range.

The terminal probes do not show the signal at the TMC6200 sense amplifier or at the ADC input.

## 6. Board design (smol-servo-rpi2350-tmc6200)

- The sense outputs SOA, SOB and SOC connect directly from the TMC6200 (pins 9, 10, 11) to the RP2354B (pins 49, 52, 53). There is no filter. SOA is the shortest trace (12.3 mm). Its neighbors are SOB, SOC and GND.
- Each phase has an in-line shunt (R9, R10, R11, 5 mΩ) between the switch node and the motor terminal. The TMC6200 senses across the shunt through R39/R41 (A), R43/R45 (B) and R47/R49 (C).

| Phase | Shunt to the switch-node sense resistor | Shunt to the output sense resistor | Switch-node net | Low-side gate net |
|---|---|---|---|---|
| A | 20.5 mm | 18.4 mm | 26.2 mm, 2 layers | 30.7 mm |
| B | 14.2 mm | 15.8 mm | 16.6 mm, 1 layer | 22.8 mm |
| C | 10.1 mm | 12.0 mm | 9.8 mm, 1 layer | 19.9 mm |

Distances are straight lines between the pads. Net lengths are the sum of the trace segments, without copper pours.

- Phase A has the longest sense connection and the longest switch-node and gate traces. A longer sense loop can pick up more of the edge currents. This is a candidate cause, not a result.

## 7. Interpretation

- The A1 error follows the time from the fall edge to the hold (section 9). Against this time, it has a trough, a peak and a trough, larger than ±100 mA from 6 to 9.5 µs after the fall command. The data does not show if this response is periodic. The settle time of the amplifiers is approx. 5 µs (amplifier-recovery.md), so the A path settles much later than B and C.
- The error depends on the edges of all 3 terminals (id_xt C sweep). A table that uses only the cc of terminal A cannot model it. This possibly explains why the A table adds error in the FOC (stage2-lqg-plan.md 1.40–1.43), where the 3 terminals have different cc.
- The scope probes cause edge crosstalk into the current samples (notes/current-sample-selection.md 5.5). But board 2 has no analog probes and has a larger A error of the same kind (section 11). Thus the probes are not the main cause. They can still change the board 1 values.
- Both boards have the error on terminal A only, with a different time pattern. A cause in the board design (section 6) agrees with this. The different time pattern can come from part tolerances or from the different motors (17HS16 on board 1, 42BLF01 on board 2).

## 8. Old scope data of the sense lines (2026-11-17)

`scope/hold-delay-check-2026-11-17.npz` has SOA, SOB, SOC and terminal B at 8 ns. It has 15 cc values, with all 3 terminals at the same cc. Probes were on the sense lines. The data is from before the VS/VCP rework of board 1 (2026-11-18, sample0-current.md 11–12).

Mean after the fall edge of terminal B, cc 100–300 (10 edges), 0.2 µs smoothing:

| Time after the edge | 4 µs | 6.5–7 µs | 8–9 µs | 10.5–11.5 µs |
|---|---|---|---|---|
| SOA (mV) | −47 to −61 | +2 to +17 | −2 to −9 | +2 to +11 |
| SOB, SOC (mV) | −8 to −18 | −6 to +1 | −3 to +4 | +1 to +11 |

- Residual after a linear trend, 4–12 µs after the edge: SOA 10–15 mV rms, SOB and SOC 2–3 mV rms.
- The firmware converts with −1 / (gain · 5 mΩ). At gain 20 this is −10 mA/mV, so +10 mV on SOA reads as −100 mA.
- SOA has a late response after 6 µs, and SOB and SOC do not. Its extremes are approx. 1 µs later than the A1 extremes and approx. half the size (plot f). Possible causes of the difference: the rework, and the probes on the sense lines, which add load to the amplifier outputs. The user decided not to use probes on the sense lines again.

## 9. Sample hold shift test

Images from the repository source with `SMOL_SERVO_ADC_HOLD_DELAY_COUNT` 450 and 510 instead of 390 (scratch copies). Each image: id_cal twice. Then fw_og (390) and one id_cal as the control. No fault.

The fall edge is at cc, and the hold is at 1250 + hold delay. If the error depends on the time between them, the A1 pattern moves by the change of the hold delay.

Best shift of the A1 shape against the mean of the earlier fw_og, T1 and T2 runs (search ±200 cc in steps of 4):

| Hold (clocks) | Expected shift | Shift, cc 25–560 | Correlation | Shift, cc 25–857 | Correlation |
|---|---|---|---|---|---|
| 390 (control) | 0 | +4 | +0.97 | +4 | +0.97 |
| 450 | +60 | +68, +52 | +0.92, +0.91 | +52, +48 | +0.84, +0.84 |
| 510 | +120 | +124, +124 | +0.83, +0.85 | +88, +88 | +0.61, +0.65 |

- Away from the rise edge (cc 25–560), the pattern moves by the expected amount.
- With the hold at 510 clocks, a new peak of +94 to +107 mA comes at cc 697. There, the rise command is only 43 clocks (0.29 µs) after the hold. This new effect pulls the full-range fit to +88.
- A0 does not follow a simple shift (+12 to +20 cc at 450, +124 cc at 510, correlation +0.62 to +0.67). For sample 0, the rise edge comes before the hold, so the expected shift has the other sign. This is not resolved.

## 10. Open items

1. **No probes on the sense lines.** The user decided not to attach scope probes to the current sense lines, because they inject too much noise. Thus the tests use the ADC as the probe.
2. **Edges of one terminal at a time.** Done in section 13. The responses do not add as a sum.
3. **A0.** The A0 pattern does not follow the hold shift in a simple way.
4. **The cause in the A sense path.** The tests do not show which part of the A path causes the slow response. Candidates: the TMC6200 amplifier A, the Kelvin routing, the ADC input. A test without hardware change cannot separate them.

## 11. Board 2: hold shift test

Log `board2-ta-hd-2026-12-05.log`. Board 2 (42BLF01) only, port 1 on, port 2 off. No analog scope probes. Control id_cal with fw_tt.uf2 (hold 390), then fw_hd450.uf2 and fw_hd510.uf2 (2 id_cal each), then fw_tt.uf2 again and a second control. The same images as on board 1. No fault.

Shape rms (mA, mean of the 2 control runs): A1 126.0, A0 31.8, B1 20.4, C1 18.6, B0 6.4, C0 5.4.

The A1 shape of board 2 is different from board 1. It is −100 to −180 mA at cc 25–505 and has a peak at cc 649 and a trough of −189 mA at cc 745. The A1 shape is A-specific, as on board 1: B and C have only smooth ramps.

Best shift of A1 against the mean of the 2 control runs:

| Hold (clocks) | Expected shift | cc 100–560 | cc 25–857 |
|---|---|---|---|
| 390 (2 controls) | 0 | +4, 0 | +12, −12 |
| 450 | +60 | +60, +60 | +44, +36 |
| 510 | +120 | +76, +84 | +56, +52 |

- The shift is clear for 450 clocks. For 510 clocks, the fit gives less than the expected shift. With the hold at 510, the fit range cc 100–560 is less than 1.3 µs from the rise edge at its top end. Also, the board 2 shape has a wide flat part at cc 25–450, where a shift does not change the shape much.

Extremes of A1 against the time from the fall command to the hold (plots f and h):

| Board | Trough | Peak | Trough | Remarks |
|---|---|---|---|---|
| 1 (hold 390, 450) | 6.1–6.2 µs | 7.6–7.8 µs | 9.4 µs | second trough at 10.3–10.6 µs |
| 2 (hold 390, 450) | 5.7–5.9 µs | 6.5–6.7 µs | 7.8–8.0 µs | peak at 9.2 µs with the hold at 510 |

- On each board, the extremes for the 2 hold times agree within 0.25 µs. Thus the A1 error follows the time from the fall edge on both boards.
- The extremes of board 2 are 0.3–1.5 µs earlier and closer together than on board 1.

## 12. What these tests measure, and the earlier tables

All values in this note are ADC readings of the firmware. No test measured the sense signal itself. The scope captures of section 5 show only the terminal voltages.

- **id_cal is the calibration method of the firmware.** The runs use the same command and defaults as the stored tables (cc 25..1225, 100 loops per cc, 10 s warmup at cc 625). The only difference: off_phase 4, so the firmware does not write the table file.
- **What id_cal assumes:** all 3 terminals have the same duty, so the winding voltage and the current are approx. 0. The reading is then the sense error.
- **What this note shows:** the A1 shape only. Each run is relative to its value at cc 600–650, so the absolute offset is not in the comparison. The stored table uses the duty-0 baseline for sample 1.
- **The test variants** (T1, T2, hold 450 and 510) are id_cal runs with one firmware constant changed.
- **The edge inference:** a later hold moves the A1 pattern to higher cc. This agrees with the fall edge before the hold. A dependence on the rise edge after the hold, or on the rise edge of the period before, would move the pattern to lower cc. In id_cal, all 3 terminals fall at the same time, so id_cal does not show which terminal's edge causes it.

Comparison of A1 with the earlier board 1 tables (`notes/scope/isense-cal-*.txt`). Each shape is relative to cc 625. The reference is the mean of the 6 fw_og/T1/T2 runs of today (A1 rms 74 mA).

| Table | Conditions | A1 rms (mA) | Correlation with today | rms difference (mA) |
|---|---|---|---|---|
| old-hold 2026-11-17 | hold at counter 0, before the rework | 636 | −0.01 | 612 |
| new-hold 2026-11-17 | hold 390, before the rework, 15 V | 126 | −0.07 | 162 |
| before-rework 2026-11-18 | hold 390, before the rework, 15 V | 129 | −0.08 | 167 |
| after-rework 15 V 2026-11-18 | hold 390, after the rework, 15 V | 42 | 0.00 | 71 |
| after-rework 20 V 2026-11-18 | hold 390, after the rework, 20.03 V | 69 | +0.95 | 22 |

- **The table on board 1 is the after-rework 20 V table of 2026-11-18.** The `cal_show` output of today is the same as `scope/isense-cal-after-rework-20v-2026-11-18.txt`.
- **The A1 shape of board 1 did not change in 17 days.** Today's runs agree with the stored table (correlation +0.95, rms difference 22 mA). Thus the stored table contains the A1 pattern for the id_cal conditions.
- **The A1 shape depends on the supply voltage.** After the rework, the 15 V table has a different A1 shape (correlation 0.00 with the 20 V shape), not only a smaller one.
- **Before the rework, the A1 shape was different.** At that time, VS was floating (sample0-current.md).
- The earlier statement that the A table is "markedly wrong" (stage2-lqg-plan.md 1.40–1.43) is about the FOC, not about the id_cal conditions. In the FOC, the 3 terminals have different cc, so their fall edges come at different times. id_cal does not measure this case. This is a possible explanation, not a test result.
- Board 2: I did not read its stored table today. Section 11 compares only the board 2 runs with each other.

## 13. One-terminal calibration sweep (boards 1 and 2)

Request: "how about running the offset calibration with each channel independently, the other two channels' drivers disabled?"

**Method.**

- Scratch image fw_solo.uf2: the repository source of 30d9a06 plus one change in `smol_motor_id.c`. `id_cal ... off_phase 5`, `6` or `7`: only terminal A, B or C switches. The other 2 half bridges are off for the whole run (TMC6200 L input low, both FETs off). No table file. The core 1 RAM check passes. The repository source did not change.
- Each board: id_cal with all 3 terminals (off_phase 4), only A, only B, only C, only A (repeat), all 3 (repeat). Defaults: cc 25..1225, 100 loops per cc, 10 s warmup at cc 625. Board 2 first (port 1, port 2 off), then board 1 (port 2, port 1 off).
- Board 1 only: scope captures of the terminal voltages at cc 480 for off_phase 4, 5, 6 and 7. The probes are on the terminals, not on the sense lines.
- After the runs: board 2 runs fw_tt.uf2 again, and board 1 runs fw_og.uf2 again. No fault and no stop in the runs.
- Plots (i) to (l). Analysis scripts in the scratchpad: `ta/soloana.py`, `ta/a1cmp.py`, `ta/solo_scope.py`, runner `ta/runsolo.sh`.

**The floating terminals (scope, board 1, plots (k) and (l)).**

- The switching terminal has its usual fast edges.
- The 2 floating terminals follow it slowly through the windings. They need approx. 2–4 µs for the full step, and the body diodes limit them at −0.8 to −0.9 V and 21.0 V.
- When B switches, A and C move together. When A or C switches, the 2 floating terminals move differently. B moves first, the third terminal approx. 2 µs later.
- Thus in a one-terminal run, only the switching terminal has fast edges. The floating terminals change by 20 V in microseconds, not in nanoseconds.

**A1 shape, rms in mA (relative to cc 600–650, cc 25..857).**

| Run | Board 2 | Board 1 |
|---|---|---|
| all 3 switch | 126 / 123 (repeat) | 83 / 75 (repeat) |
| only A | 63 / 93 (repeat) | 55 / 54 (repeat) |
| only B | 65 | 63 |
| only C | 65 | 44 |

**Correlation of the A1 shapes.**

| Pair | Board 2 | Board 1 |
|---|---|---|
| one-terminal runs with each other | +0.84 to +0.89 | +0.73 to +0.87 |
| one-terminal runs with all 3 | +0.44 to +0.59 | −0.13 to +0.07 |
| all 3 with its repeat | +0.97 | +0.88 |
| all 3 with the sum of only A, only B, only C | +0.54 | −0.03 |

**Results.**

1. **The A1 shape is the same when A, B or C is the only switching terminal.** This is true on both boards. The size is also similar: 63–93 mA rms on board 2, 44–63 mA rms on board 1. When B or C switches, terminal A has no fast edge. Thus the A1 error does not need a fast edge on terminal A. A fast edge of any one half bridge causes it.
2. **The error is in the A reading, not a real current.** A real current in the windings adds to 0 over A, B and C. On board 2, the rms of A1 + B1 + C1 is 76–83 mA in the one-terminal runs, the same as A1 alone. B1 and C1 are 6–16 mA rms.
3. **When all 3 switch, the A1 shape is different.** On board 2 it is approx. 2 times larger, and the correlation with the one-terminal shapes is approx. +0.5. On board 1 the correlation is approx. 0. The sum of the 3 one-terminal shapes does not agree with the all-3 shape on either board.
4. **On board 2, the troughs have different sizes.** The time from the fall command to the hold sets the trough positions. The trough at approx. 7.7 µs (cc 457–505) is in all runs. It is −101 to −141 mA when one terminal switches, and −137 to −157 mA when all 3 switch. The trough at approx. 5.9 µs (cc 745) is −86 to −97 mA when one terminal switches. When all 3 switch, it is −206 to −210 mA.
5. **A0** also has similar shapes in the 3 one-terminal runs (correlation +0.65 to +0.87) and a different shape when all 3 switch (−0.20 to +0.29).
6. **B and C** keep small shapes (6–27 mA rms). Exception: on board 1, C1 is 37–41 mA rms when only A switches.

**Interpretation.**

- The A sense path picks up a disturbance that each half bridge makes in the same way when it switches. Possible paths: the supply or ground current of the switching half bridge, or the gate driver current in the TMC6200. The A path is more sensitive to it than the B and C paths. The test does not show which part of the A path is sensitive.
- The responses to the 3 half bridges do not add as a sum. 2 explanations are possible, and this test does not separate them:
  1. The A path response is not linear in the size of the disturbance. For example, an amplifier that saturates for a short time and then recovers.
  2. In the one-terminal runs, the floating terminals move slowly during the sample windows. The all-3 runs do not have this movement. It can add its own error.
- For the FOC: a table model with one additive part for each terminal edge has no support from this data. The A error in the FOC, where the edges come at different times, is still not measured.

**Open items.**

1. **2 terminals switch, 1 off.** Done in section 14.
2. **Edges at different times.** In the FOC, the edges of the 3 terminals come at different times. A sweep with a constant time offset between the edges of the 3 terminals would come closer to this case. The mean winding voltage over the PWM period must stay 0.

## 14. Two-terminal calibration sweep (boards 1 and 2)

Request: "Yes, run them" (the two-terminal sweeps, off_phase 0..2).

**Method.**

- Same image as section 13 (fw_solo.uf2). off_phase 0, 1 or 2: terminal A, B or C is off (floating), and the other 2 switch at the same duty. This mode is also in the repository firmware.
- Each board: id_cal with all 3 terminals, A off, B off, C off, only A, all 3 (repeat). Defaults as in section 13. Board 2 first, then board 1.
- Board 1 only: scope captures of the terminal voltages at cc 480 for off_phase 0, 1 and 2.
- After the runs: board 2 runs fw_tt.uf2 (port 1 off), and board 1 runs fw_og.uf2 (port 2 on). No fault and no stop in the runs.
- Plots (m), (n), (o). Analysis: `ta/pairana.py`, `ta/solo_scope.py`, runner `ta/runpair.sh`.

**Repeat check between the 2 sessions.** The all-3 runs of section 13 and section 14 agree: correlation +0.87 to +0.97 on board 2, +0.83 to +0.94 on board 1. The only-A runs agree on board 2 (+0.82 to +0.94). On board 1 they agree less (+0.36 to +0.69).

**A1 shape, rms in mA (relative to cc 600–650, cc 25..857).**

| Run | Board 2 | Board 1 |
|---|---|---|
| A off (B and C switch) | 37 | 63 |
| B off (A and C switch) | 49 | 52 |
| C off (A and B switch) | 47 | 50 |
| mean shape, 1 terminal switches (5 runs) | 71 | 44 |
| mean shape, 2 terminals switch (3 runs) | 39 | 51 |
| mean shape, 3 terminals switch (4 runs) | 129 | 73 |

**Correlation of the A1 shapes.**

| Pair | Board 2 | Board 1 |
|---|---|---|
| two-terminal runs with each other | +0.66 to +0.94 | +0.70 to +0.89 |
| mean shapes, 1 and 2 switching | −0.05 | −0.09 |
| mean shapes, 2 and 3 switching | +0.42 | +0.12 |
| mean shapes, 1 and 3 switching | +0.61 | −0.11 |

**Superposition.** No sum of runs gives the target shape. For example, (B and C switch) + (only A) against all 3: correlation +0.68 on board 2, −0.20 on board 1. (Only B) + (only C) against (B and C switch): −0.25 on board 2, −0.29 on board 1. I fitted the 3-terminal shape to the 1- and 2-terminal shapes (least squares). The residual is 43 mA rms on board 2 and 71 mA rms on board 1.

**Scope, board 1 (plot (o)).**

- The floating terminal follows the 2 switching terminals in approx. 2–3 µs (50 % at 1.1–1.8 µs after the fall). The body diodes limit it at −0.5 to −0.9 V and 20.7–21.0 V.
- The mean of the 3 terminal voltages has a fast step and then a slow part. The fast step is 6.5 V with 1 switching terminal, 13.5 V with 2, and 20.5 V with 3.
- In one group, the mean waveform is approx. the same. With 1 switching terminal, the mean for only A and only C is almost the same. For only B, the floating terminals move faster.

**Results.**

1. **In each group, the A1 shape does not depend on which terminals switch.** This is true for 1 switching terminal (section 13) and for 2 switching terminals, on both boards.
2. **The A1 shape changes with the number of switching terminals.** The 3 group shapes are different. The size does not increase with the number. On board 2, the 2-terminal shape (39 mA rms) is smaller than the 1-terminal shape (71 mA rms).
3. **The A0 shape** behaves the same way. Runs in one group agree (+0.59 to +0.87), and the groups do not agree with each other.

**Interpretation.**

- The data agrees with an A1 error that depends on how the 3 terminal voltages move as a group. That is, the fast step of the mean voltage and the slow part after it. The data does not agree with an error that depends on the edges of one half bridge.
- In the one- and two-terminal runs, the disabled terminals do not stay at a constant voltage. They follow through the windings in microseconds. Thus these runs do not give the response to the edges of one terminal alone. The failed superposition does not show that the A path is nonlinear. The terminal waveforms of a combined run are not the sum of the waveforms of the single runs.
- A model where each fast edge adds the same response does not agree with the data. With such a model, the 2-terminal shape would be between the 1- and the 3-terminal shapes. On board 2 it is not.
- For the FOC: the A error depends on how all 3 terminals move together. A table with one additive part for each terminal has no support from this data.

**Open items.**

1. **A terminal that does not move.** With the motor disconnected, a disabled terminal has no path to follow the switching terminal. A one-terminal run without the motor would then give the response to the edges of one terminal alone. This needs a hardware change (motor connector off).
2. **Edges at different times** (section 13, open item 2). This is still the case that is closest to the FOC.

## 15. Each channel against its own terminal (boards 1 and 2)

Question: does the reading error of each terminal follow the voltage of the same terminal? We expect that the floating terminals react differently with 1 or 2 switching terminals. That is not the question here.

Data: the logs of sections 13 and 14. No new board test. Script: `perterm.py` (scratch). Plots (p)–(s).

**Method.**

- For each channel, I put the runs in groups by the state of its own terminal. The terminal is driven, with 1, 2 or 3 switching terminals in the run. Or the terminal floats, with 1 or 2 other terminals switching.
- The reference for each channel is the mean shape of the runs where only its own terminal switches.
- Board 1 scope (cc 480): a driven terminal has the same waveform in all modes. The difference against the all-3 run is 0.05 V rms or less for A, and 0.21 V rms or less for B and C. A floating terminal differs by 6–13 V rms.
- Repeat noise: the 4 all-3 runs of each board.

**Repeat noise (4 all-3 runs).**

| Channel | Board 2: residual per run (mA rms) | Board 2: correlation | Board 1: residual per run (mA rms) | Board 1: correlation |
|---|---|---|---|---|
| A0 | 15 | +0.69 to +0.88 | 26 | +0.68 to +0.89 |
| A1 | 21 | +0.87 to +0.97 | 26 | +0.83 to +0.94 |
| B0 | 12 | −0.37 to +0.41 | 9 | +0.17 to +0.32 |
| B1 | 8 | +0.92 to +0.94 | 9 | +0.87 to +0.90 |
| C0 | 6 | −0.04 to +0.49 | 9 | +0.16 to +0.65 |
| C1 | 6 | +0.90 to +0.91 | 9 | +0.80 to +0.88 |

**Correlation of the group mean with the reference (own terminal is the only switching terminal).** Shape rms in brackets (mA).

| Channel | Own terminal | Board 2 | Board 1 |
|---|---|---|---|
| A1 | driven, only A switches (reference) | 1 (75) | 1 (48) |
| A1 | driven, 2 switch | +0.10 (47) | +0.05 (50) |
| A1 | driven, all 3 switch | +0.61 (129) | −0.14 (73) |
| A1 | floating, 1 other switches | +0.91 (65) | +0.85 (50) |
| A1 | floating, 2 others switch | −0.18 (37) | −0.39 (63) |
| A0 | driven, 2 switch | +0.01 (29) | −0.38 (40) |
| A0 | driven, all 3 switch | +0.20 (32) | −0.21 (49) |
| A0 | floating, 1 other switches | +0.74 (34) | +0.82 (48) |
| B1 | driven, only B switches (reference) | 1 (14) | 1 (17) |
| B1 | driven, 2 switch | +0.84 (21) | +0.87 (22) |
| B1 | driven, all 3 switch | +0.80 (22) | +0.84 (20) |
| B1 | floating, 1 other switches | +0.70 (9) | −0.02 (14) |
| B1 | floating, 2 others switch | +0.63 (9) | +0.59 (11) |
| C1 | driven, only C switches (reference) | 1 (14) | 1 (11) |
| C1 | driven, 2 switch | +0.77 (18) | +0.70 (17) |
| C1 | driven, all 3 switch | +0.78 (20) | +0.71 (17) |
| C1 | floating, 1 other switches | +0.43 (7) | +0.15 (29) |
| C1 | floating, 2 others switch | +0.28 (9) | +0.34 (8) |

**Results.**

1. **B1 and C1 follow their own terminal.** When B is driven, the B1 shape is the same with 1, 2 or 3 switching terminals (+0.80 to +0.87, both boards). For C1, the correlation is +0.70 to +0.78. The shape is mainly a smooth ramp, from approx. −20 mA at cc 25 to +40 mA at cc 857 (plots (q), (s)). With more switching terminals, it is a little larger (B1: 14–17 mA rms with 1, 20–22 mA rms with 2 or 3).
2. **When B or C floats, its sample 1 shape changes.** Its terminal waveform also changes. Thus this agrees with a reading that follows the own terminal.
3. **A1 does not follow terminal A.** When A is driven, terminal A has the same waveform in all modes. But the A1 shape changes when the other terminals change (−0.14 to +0.61 against the reference). The differences are 67–84 mA rms, 3–4 times the repeat residual.
4. **A1 stays the same when only terminal A changes.** When A floats and only B or C switches, terminal A differs by 8–13 V rms from the driven waveform. But A1 has the same shape as with only A switching (+0.91 on board 2, +0.85 on board 1, without a time shift).
5. **A0 behaves as A1** (+0.74 and +0.82 with A floating and 1 other switching, −0.38 to +0.20 with A driven and other terminals switching).
6. **B0 and C0 have no shape above the noise.** Their repeats do not correlate (−0.37 to +0.65), and their shapes (4–12 mA rms) are the size of the repeat residual (6–12 mA).
7. **A time shift model for the floating terminals does not fit.** A floating terminal falls 1.1–3.9 µs after the command (50 % point, board 1 scope). The best shifts of the B1 and C1 shapes do not agree with these delays, and many are at the search limit of ±400 cc. The floating waveform also changes its form with cc. I do not use these shifts.

**Interpretation.**

- B and C: the reading error is a function of the own terminal. With B or C driven, the error does not depend on what the other terminals do.
- A: the reading error is not a function of terminal A. It changes when only the other terminals change. It stays the same when only terminal A changes. Thus the A sense path gets its error from outside terminal A. The B and C sense paths do not show this. The PCB differences of section 6 are candidates for this path. No test examined them.
- For the FOC: the B and C data agrees with a table for each terminal, as a function of its own duty. This test did not use different duties on the 3 terminals. A table for A as a function of the A duty alone has no support from this data.

**Open items.**

1. **Section 14, open item 1 (motor disconnected)** is not necessary for this question. The comparison above uses the real waveforms of the terminals.
2. **Different duties on the 3 terminals.** In an id_xt sweep, one terminal sweeps, and the other 2 switch at a constant duty. This shows if B1 and C1 still follow only their own terminal. For A, the id_xt C sweep (section 3.2) already shows an A error with no change of terminal A.

## 16. id_xt: each channel with different duties (boards 1 and 2, 2026-12-06)

Request: "Yes, run it" (section 15, open item 2).

**Method.**

- Logs `board2-xt-2026-12-06.log` (board 2, fw_tt.uf2) and `board1-xt-2026-12-06.log` (board 1, fw_og.uf2). No flash. One board powered at a time. No fault, no abort.
- Sequence on each board: id_cal (all 3, off_phase 4), id_xt 0, 1, 2, id_xt 0, 1, 2 again, id_cal again.
- `id_xt X 626 1075 200 625 5`: terminal X has cc 626–1075 in even loops and the mirror 175–624 in odd loops. The other 2 terminals stay at cc 625. id_xt does not use the offset table. The values are the mean minus the baseline (all 3 at cc 625), sorted by the cc of X.
- All 3 half bridges switch. Thus the voltage of each terminal follows its own duty.
- Scripts (scratch): `xtana.py`, `xtlin2.py`, `xtcmp.py`. Bins of 16 cc. Sample 1 at cc 175–857, sample 0 at cc 409–1075.

**Real current.** X has a different duty from the other 2 terminals. Thus a triangle current flows over the loop. In each PWM period, it changes during 2 segments of |cc − 625| clocks. It is linear in cc − 625. A straight-line fit of each channel against the cc of X removes it. The residual of this fit is the non-linear part of the reading error. The linear part has the real current and a possible linear error together (see below).

**Non-linear part (line residual, mA rms).** Repeat noise is the difference of the 2 runs divided by √2.

| Channel | Own terminal | Board 2 | Board 1 | Repeat noise, board 2 / board 1 |
|---|---|---|---|---|
| B0, B1 | constant (A or C sweeps) | 3.6–5.7 | 4.0–6.2 | 3.0–3.9 / 5.5–5.7 |
| C0, C1 | constant (A or B sweeps) | 3.0–6.1 | 3.1–4.6 | 3.2–4.3 / 3.2–4.1 |
| B1 | swept | 7.1–9.4 | 9.2–10.3 | 4.8 / 5.7 |
| C1 | swept | 4.0–5.4 | 3.7–6.1 | 3.0 / 4.5 |
| A1 | constant (B or C sweeps) | 50.4–52.5 | 27.2–38.5 | 6.7–8.8 / 10.9–12.4 |
| A1 | swept | 43.2–47.9 | 31.0–41.3 | 9.0 / 12.3 |
| A0 | constant (B or C sweeps) | 13.4–16.9 | 28.7–34.5 | 5.6–7.0 / 8.1–8.6 |

**Correlation of the line residual between the sweeps** (first runs).

| Channel | Board 2 | Board 1 |
|---|---|---|
| A1 | +0.98 to +0.99 | +0.95 to +0.97 |
| A0 | +0.66 to +0.85 | +0.94 to +0.97 |
| B0, B1, C0, C1 | −0.64 to +0.61 | −0.34 to +0.31 |

**The swept terminal against its own id_cal shape** (both with the straight line removed, plots (u), (w)).

| Channel | Board 2 | Board 1 |
|---|---|---|
| B1 | r +0.61 to +0.79, residual 9.4 → 5.9 mA (run 1) | r +0.46 to +0.64, residual 10.3 → 8.4 mA (run 1) |
| C1 | r +0.73 to +0.76 | r +0.15 to +0.36 (the id_cal shape is 4.9 mA rms, at the noise level) |
| A1 | r +0.37 to +0.44, residual increases | r +0.02 to +0.14, residual increases |

**Linear part.** The ADC samples the 3 terminals in different PWM periods of the loop (round robin). The triangle current has a different value in each period, so the 3 readings do not sum to zero. In the model, the ADC samples terminal p in PWM period (p + 1) mod 3 of its duty loop. The model then gives the real current from one coefficient per sample. The model splits the return current equally on the 2 constant terminals. As the per-terminal model, it uses the id_cal slope as the error of the swept terminal and 0 for the constant terminals.

| | Board 2 | Board 1 |
|---|---|---|
| Coefficient, sample 0 / sample 1 (mA/cc per segment) | 0.178 / 0.168 | 0.074 / 0.104 |
| Remaining slope, B and C, sample 1 (mA/cc) | −0.06 to +0.01 | −0.12 to +0.05 |
| Remaining slope, B and C, sample 0 (mA/cc) | −0.04 to +0.03 | −0.10 to +0.08 |
| Remaining slope, A1, B or C sweeps (mA/cc) | −0.27 to −0.28 | −0.08 to −0.11 |
| Other offsets (0 or 2): residual (mA/cc) | 0.22–0.24 | not used |

- On board 2, the model explains the slopes of B and C. The 2 samples give almost the same coefficient. The largest remaining slope of B or C is 0.06 mA/cc (27 mA at 450 cc from the base).
- On board 1, the 2 samples give different coefficients. C keeps −0.10 to −0.12 mA/cc in the A sweep. A different split of the return current between B and C possibly causes this. Thus the linear test is not conclusive on board 1.
- A1 keeps a linear error when B or C sweeps (−0.27 mA/cc on board 2, approx. −120 mA at 450 cc from the base).

**Results.**

1. **A constant B or C terminal reads no error from the other terminals' edges.** Its line residual is at the repeat noise (3–6 mA), on both boards. On board 2, also the linear part agrees with the real current alone.
2. **A swept B or C terminal has its own id_cal shape.** The non-linear part of B1 agrees with the B1 id_cal shape. The C1 shape is small. On board 2, it agrees with the C1 id_cal shape. On board 1, it is at the noise level.
3. **A changes when any terminal sweeps.** A constant terminal A has an A1 line residual of 27–52 mA, 2–8 times the repeat noise. The A1 shape is the same when A, B or C sweeps (+0.95 to +0.99, both boards). Thus the A sense path gets the same error from the edges of each terminal, its own included.
4. **The A shape in id_xt is not the id_cal A shape.** With all 3 terminals at the same cc (id_cal), the A1 shape is different (+0.07 on board 1, +0.42 on board 2). If the error of each terminal's edges added, the id_cal shape would be 3 times the id_xt shape. The data does not agree with this. This agrees with section 14.

**Interpretation.**

- B and C: with different duties on the 3 terminals, the reading error of B and C still depends only on the own terminal. This agrees with section 15. A table for B and C, as a function of the own cc, has support from this data.
- A: the reading error depends on the edge times of all 3 terminals. One terminal moving gives the same shape, whichever terminal it is. The response to all 3 edges at the same time is not the sum. A table for A as a function of the A cc alone has no support from this data.

**Open items.**

1. **A as a function of 3 cc values.** The A error is not additive, so a model of A needs the cc values of all 3 terminals together. An id_xt sweep can use a different base cc for the other 2 terminals (for example 400 or 850). This shows if the A response to one moving terminal depends on the time of the other edges.
2. **Board 1, linear part.** A model with a free split of the return current is possible. It also makes the test of the constant terminals weaker.

## 17. Amplifier gain and drive strength (boards 1 and 2, 2026-12-06)

Request: "Yes, run them" (the gain and drive strength tests proposed after section 16).

**Method.**

- Logs `board2-gd-2026-12-06.log` (board 2, fw_tt.uf2) and `board1-gd-2026-12-06.log` (board 1, fw_og.uf2). No flash. One board powered at a time. No fault.
- `cfg_set` without `cfg_save`. Sequence: id_cal (all 3, off_phase 4) at gain 20, 10, 5 and 20 again (drive strength 2). Then id_cal at drive strength 0, 1, 3 and 2 again (gain 20). At the end, both boards have gain 20 and drive strength 2, as at boot.
- A gain change starts a new zero calibration. The mA scale follows the gain. The register readback agrees with each setting (GCONF, DRV_CONF).
- Reference: the mean shape of the 3 runs at gain 20 and drive strength 2. Scale k: least-squares factor of each A1 shape against the reference. Script (scratch): `gdana.py`. Plots (x)–(za).

**Predictions.**

- An error that comes after the amplifier (SOA trace, RP2354B pins, ADC) has a constant size in volts. In mA, it is then 2 times larger at gain 10 and 4 times larger at gain 5.
- An error at the amplifier input has a constant size in mA.
- An error from the edge speed (dV/dt or di/dt coupling) changes with the drive strength.

**A1 against the setting.**

| Setting | Board 2: k | Board 2: r | Board 1: k | Board 1: r |
|---|---|---|---|---|
| gain 20, drive strength 2 (3 runs) | 0.95–1.09 | +0.88 to +0.98 | 0.93–1.06 | +0.94 to +0.98 |
| gain 10 | 0.80 | +0.91 | 1.30 | +0.93 |
| gain 5 | 0.72 | +0.85 | 1.46 | +0.81 |
| drive strength 0 | 0.95 | +0.93 | 1.05 | +0.97 |
| drive strength 1 | 0.93 | +0.90 | 0.98 | +0.95 |
| drive strength 3 | 0.95 | +0.92 | 1.07 | +0.94 |

- The A1 shape stays the same at all settings. The lower correlation at gain 5 agrees with the higher noise.
- B1 and C1 also stay the same (k 0.78–1.19 at all settings).

**Noise of one sample (id_cal, sd, mA).**

| Board, gain | A0 | A1 | B0 | B1 | C0 | C1 |
|---|---|---|---|---|---|---|
| board 2, gain 20 | 102–111 | 107–110 | 36–38 | 35–36 | 31–33 | 32 |
| board 2, gain 5 | 171 | 171 | 95 | 85 | 81 | 82 |
| board 1, gain 20 | 81–84 | 73–75 | 38–41 | 32–33 | 32–34 | 32–33 |
| board 1, gain 5 | 132 | 130 | 118 | 80 | 79 | 83 |

The older logs show the same: A has 2.3–3 times the noise of B and C in all id_cal runs on both boards.

**Zero calibration (bridge off, no edges), sigma of the amplifier output (mV).** Note (section 19): the firmware calculates these sigma values in float32 with a large cancellation error. The A values (8–9.5 mV) have an error of approx. 5 % at most. The small B and C values are not reliable. On board 1 at gain 20, they read too low or 0. Near 1.80 V, they read too high. Thus the extra A noise in the last 2 columns is approximate.

| Board, gain | A | B | C | Extra A noise (mV, quadrature) | At the shunt (mV) |
|---|---|---|---|---|---|
| board 2, gain 20 | 9.3–9.5 | 3.4–3.7 | 3.2–3.3 | 8.7 | 0.44 |
| board 2, gain 10 | 5.2–5.5 | 2.3–2.6 | 2.2 | 4.9 | 0.49 |
| board 2, gain 5 | 3.4–3.5 | 1.8–2.3 | 1.8 | 2.9 | 0.58 |
| board 1, gain 20 | 8.0–8.9 | 1.8 | 1.5 | 8.3 | 0.42 |
| board 1, gain 10 | 4.9–5.1 | 2.5–3.6 | 2.4 | 4.3 | 0.43 |
| board 1, gain 5 | 3.0–3.1 | 2.0–3.1 | 1.9 | 2.1 | 0.42 |

**Results.**

1. **The A error is not added after the amplifier.** On board 2, A1 is a little smaller in mA at lower gain (×0.72 at gain 5). On board 1, it is a little larger (×1.46 at gain 5). Both are far from ×4. On board 1, a small part (up to approx. 30 %) possibly comes after the amplifier.
2. **The edge speed does not change the A error.** Drive strength 0–3 gives k 0.93–1.07, the same as the repeats.
3. **A has an extra noise at the amplifier input, also with no switching.** With the bridge off, the extra A noise in volts is proportional to the gain. At the shunt, it is 0.42–0.58 mV rms (approx. 85–115 mA) on both boards. B and C do not have it. The RP2354B side would give a constant noise in volts. Thus this result also excludes the encoder SPI pins next to SOA as the main source.

**Interpretation.** A source of noise couples into the A sense input. It is active also when the bridge does not switch. The PCB has such a source next to the A shunt:

- U5 (LT3990, VBUS → 12 V VDD) supplies VDD of the TMC6200, thus the gate drivers. Its inductor L4 (33 µH) is 11 mm from the A shunt R9. The A sense route from R9 to the TMC6200 (approx. 20 mm) also passes near U2 and L2 (the 3.3 V buck converter). The B and C shunts and their sense parts are farther from both converters.
- With the bridge off, the converters switch without a relation to the PWM. Pickup into the A sense loop then gives random noise.
- When a half bridge switches, the gate driver takes a charge from VDD. The low-side gate driver takes it at the fall edge, and the bootstrap capacitor recharges after it. The VDD converter then responds over several microseconds. This agrees with these results:
  - The A error follows the fall edge, with a slow response 6–10 µs after it (sections 9, 11).
  - Each terminal's edges give the same A response (section 16). The gate charge is the same for each half bridge.
  - The response depends on the number of half bridges that switch at the same time (sections 13, 14), and it is not additive. The response of a converter to a load step is not linear.
  - The drive strength does not change it. The gate current changes, but the gate charge stays the same.
  - The error is at the amplifier input in mA (pickup into the shunt loop).
  - Both boards have it (the same layout).
- This is a hypothesis. No measurement of U5, L4 or VDD exists in this series.

**Possible checks.** None of them uses a probe on the sense lines.

1. **Scope on the U5 switch node or on VDD (board 1).** This needs one scope probe moved from a terminal to `Net-(U5-SW)` or VDD. If the hypothesis is true, the U5 switching changes after each fall edge. The time pattern is then like the A1 response (extremes at approx. 6, 7.7 and 9.4 µs on board 1).
2. **VBUS at 15 V and 20 V** (`pd_req`). The converter ripple and its load response change with the input voltage. The older data has an A1 rms of 42 mA at 15 V and 69 mA at 20 V (section 12).

## 18. Board 1 after the rework of the auxiliary ADC stubs (2026-12-06)

Request: "I have reworked board 1 to shorten the stubs for the auxiliary ADC inputs. Re-run the sweeps to compare with the previous ADC values on all 3 terminals".

**Method.**

- Log `board1-xt-rw-2026-12-06.log`. Board 1 only (port 2 on, port 1 off), fw_og.uf2, no flash. No fault, no abort.
- The same sequence as section 16, with a zero calibration (`state zero_cal`, bridge off) at the start and at the end.
- Before, id_cal: the runs of `board1-xt-2026-12-06.log` and the gain 20, drive strength 2 runs of `board1-gd-2026-12-06.log` (5 runs). Before, id_xt: section 16. Before, zero calibration: gain 20 in section 17. Script (scratch): `rwcmp.py`. Plot (zb).

**id_cal (shape relative to cc 600–650, and the noise of one sample).**

| Channel | Shape rms before (mA) | Shape rms after (mA) | r (mean before, mean after) | Repeat r before | sd before (mA) | sd after (mA) |
|---|---|---|---|---|---|---|
| A0 | 49–53 | 53–55 | +0.94 | +0.53 to +0.94 | 81.5 | 79.3 |
| A1 | 66–77 | 78–84 | +0.97 | +0.84 to +0.97 | 74.6 | 72.5 |
| B0 | 6–11 | 7–13 | +0.56 | +0.12 to +0.45 | 37.5 | 31.9 |
| B1 | 22–25 | 21–27 | +0.97 | +0.88 to +0.94 | 32.4 | 30.6 |
| C0 | 9–13 | 11 | +0.52 | −0.21 to +0.35 | 32.5 | 31.2 |
| C1 | 16–28 | 15–23 | +0.91 | +0.82 to +0.88 | 32.1 | 30.7 |

**id_xt.** The A line residual has the same shape as before (+0.91 to +0.97 for each sweep, A0 and A1). Its rms is 26–32 mA after and 29–36 mA before. B and C stay at the noise level (3–8 mA).

**Zero calibration (gain 20, sigma in mV, counter 0 / TOP).**

| | A | B | C |
|---|---|---|---|
| before (section 17) | 8.9 / 8.0 | 1.8 / 0.0 | 1.5 / 1.5 |
| after, start | 8.8 / 8.5 | 0.0 / 0.0 | 0.8 / 0.7 |
| after, end | 8.6 / 8.8 | 0.0 / 0.0 | 1.5 / 1.7 |

**Results.**

1. **The A error does not change.** The A1 and A0 shapes agree with the shapes before the rework (+0.97 and +0.94). The A1 shape is a little larger (78–84 against 66–77 mA rms, higher peak at cc 480). With 2 runs after the rework, this difference is not clearly above the spread of the runs.
2. **The A noise does not change.** The noise of one sample is 72–79 mA (before 75–82 mA). The zero calibration noise of A is 8.5–8.8 mV (before 8.0–8.9 mV). The B and C values on board 1 at gain 20 are not reliable (section 19).
3. **B and C do not change.** The B0 noise is a little lower (31.9 against 37.5 mA).
4. **B has a zero calibration sigma of 0.0 mV**, before and after the rework. Section 19 shows that this is an arithmetic error of the firmware, not a property of the B signal.

**Interpretation.** The auxiliary ADC stubs are not the source of the A error or of the A noise. The hypothesis of section 17 (pickup at the A sense input) stays open.

## 19. The B zero calibration sigma of 0.0 mV (2026-12-06)

Request: "investigate the B noise, zero is very suspicious".

**Observation.** On board 1 at gain 20, the zero calibration gives B a sigma of 0.0000 V. This occurred 3 times (TOP in section 17, counter 0 and TOP twice in section 18). At gain 10 and 5, the same board gives 2.0–3.6 mV. In id_cal, the B noise of one sample is normal (31–33 mA on B1, the same as C). Board 2 gives B 1.8–3.7 mV at all gains.

**The calculation** (`smol_servo_loop.c`, `_zero_cal_step` and `_zero_cal_evaluate`):

- Core 1 adds d = counts − nominal zero (5/3 V, approx. 2068 counts) and d · d into float32 sums for 4096 loops.
- Core 0 calculates var = sum(d²) / n − mean², then sigma = sqrt(max(var, 0)).
- On board 1 at gain 20, B is at 2.03 V, thus d is approx. 452 counts. The sum of d² is approx. 8 · 10^8. At this size, the float32 step is 64. Each addition rounds by up to 32. The true variance is only approx. 2–15 counts² (1–3 mV).
- The rounding errors are larger than the variance. Thus var can be negative, and the code then sets sigma to 0.

**Simulation** (scratch `zcsim.py`: the same float32 operations on 4096 integer samples with Gaussian noise, 10 seeds).

| Mean (V) | True sigma (mV) | Exact sigma of the samples (mV) | Firmware sigma (mV) |
|---|---|---|---|
| 2.030 (board 1 B, gain 20) | 1.0 | 1.01–1.05 | 0.00 |
| 2.030 | 2.0 | 1.96–2.03 | 0.00 |
| 2.030 | 3.5 | 3.45–3.55 | 0.00–0.76 |
| 1.980 (board 1 C, gain 20) | 2.0 | 1.98–2.04 | 0.00 |
| 1.980 | 3.5 | 3.47–3.55 | 2.17–2.28 |
| 1.800 (board 2 B, C) | 1.0 | 1.01–1.03 | 1.56–1.58 |
| 1.800 | 3.5 | 3.40–3.54 | 3.56–3.69 |
| 1.840 (board 1 A, gain 20) | 9.0 | 8.84–9.21 | 8.90–9.28 |
| 2.030 | 9.0 | 8.84–9.15 | 8.11–8.43 |

**Results.**

1. **The 0.0 mV is an arithmetic error.** The simulation gives 0.00 mV at 2.03 V for a true noise of 1–3 mV. The B signal is not constant.
2. **The B noise is normal.** In id_cal, B1 has 31–33 mA per sample, as C1.
3. **Small sigma values are not reliable in general.** Far from the nominal zero, they read too low or 0. Near 1.80 V, they read too high (1.0 mV gives 1.56 mV).
4. **Large sigma values have an error of approx. 5–10 % at most.** The A values (8–9.5 mV) and thus the A noise results of sections 17 and 18 stay valid. The B and C values in those tables are not reliable.
5. **The mean (the zero value) has only a very small error.** The sum of d is approx. 1.9 · 10^6, where the float32 step is 0.125 counts.
6. **The limit check of the zero calibration** (sigma above ZERO_CAL_MAX_SIGMA_V) can see a smaller value than the true one. A noisy channel far from the nominal zero can thus pass the check.

**Other variance calculations in the firmware** (id_cal, id_xt, the FOC baseline, the dynamic tests) use values in amperes near zero. There, the mean is at most approx. 40 times the standard deviation, and the float32 error is small. Only the zero calibration has a mean of hundreds of counts against a noise of approx. 2 counts.

**The fix (done 2026-12-06, not committed).** Request: "make the fix and test it".

- `smol_servo_loop.c`: core 1 adds the ADC counts c into a uint32 sum and c² into a uint64 sum. Both sums are exact.
- Core 0 calculates n² · var = n · sum(c²) − sum(c)² in uint64. This value is exact and not negative. Thus the `fmaxf(var, 0)` clamp is not necessary.
- The core 1 part has 6 integer additions and 6 multiplications per loop, and only in ZERO_CAL. `tools/check_core1_ram.py`: 53 functions, no flash references. The compiler inlines `_zero_cal_step`, with no library calls.

**Test** (logs `board1-zc-2026-12-06.log`, `board2-zc-2026-12-06.log`). One board powered at a time. Each image: `state zero_cal` 3 times at gain 20, `cfg_set isense_gain 10` and 1 more zero calibration, the same at gain 5, then gain 20. The new image also did 1 id_cal. Then the runner flashed the current image back.

Note on the board 1 log: the runner had a shell function `seq` that replaced the system `seq` command. Each wait loop after a flash thus did 1 more full sequence, labelled "1". These sequences ran on the image of the last flash, so their data is valid. Board 1 has 16 runs at gain 20 per image, board 2 has 4.

Sigma of the zero calibration (mV, counter 0 and TOP together, minimum to maximum of all runs):

| Board, gain | A old | A new | B old | B new | C old | C new |
|---|---|---|---|---|---|---|
| 1, 20 | 8.0–8.9 | 8.2–8.9 | **0.0–0.4** | 3.0–3.3 | 0.7–1.6 | 3.0–3.2 |
| 1, 10 | 4.8–5.1 | 4.7–5.1 | 2.5–2.9 | 2.2–2.4 | 2.4–2.5 | 2.1–2.2 |
| 1, 5 | 3.0–3.2 | 2.9–3.2 | 1.9–2.5 | 1.8–2.1 | 1.9–2.0 | 1.8–1.9 |
| 2, 20 | 9.3–9.7 | 9.3–9.7 | 3.4–4.2 | 3.2–3.8 | 3.2–3.4 | 3.0–3.2 |
| 2, 10 | 5.2–5.5 | 5.3–5.8 | 2.3–3.3 | 2.3–3.0 | 2.3–2.4 | 2.1–2.2 |
| 2, 5 | 3.4–3.8 | 3.4–4.0 | 1.8–3.0 | 1.8–2.6 | 1.8–1.9 | 1.8–1.9 |

Zero value (counter 0, mean of the runs, V) on board 1 at gain 20: A 1.8446 old, 1.8460 new. B 2.0310 old, 2.0328 new. C 1.9837 old, 1.9851 new. On board 2, old and new agree within 3 mV at all gains. These differences are of the same size as the differences between runs.

**Test results.**

1. **The fix removes the 0.0 mV.** With integer sums, B on board 1 at gain 20 gives 3.0–3.3 mV, the same as C.
2. **The B and C noise decreases with the gain.** With the new image on both boards, B and C give approx. 3.1 mV at gain 20. At gain 10, they give 2.2 mV, and at gain 5, 1.9 mV. Thus most of the B and C noise at gain 20 comes from the amplifier input. At gain 5, the ADC noise is a large part.
3. **A does not change.** The old and new A values agree. The simulation predicted this for large sigma values. A has approx. 2.7–3 times the B and C noise at gain 20 on both boards (section 17).
4. **The old image read too low far from the nominal zero, and too high near it.** On board 1 (B at 2.03 V, C at 1.98 V), the old values at gain 20 were too low. At gain 10 (B at 1.85 V), they were 0.3–0.5 mV too high. On board 2 (B and C near 1.80 V), the old values were up to 0.4 mV too high. This agrees with the simulation.
5. **The zero values do not change.** The zero calibration result for the loop is the same as before.
6. **id_cal with the new image is normal.** One-sample noise sd (mA, A0 A1 B0 B1 C0 C1) on board 1: 80 73 33 31 31 31. On board 2: 102 110 37 33 30 31. No overrun and no abort on either board.

At the end, board 1 runs fw_og.uf2 (port 2 on), and board 2 runs fw_tt.uf2 (port 1 off). The fix is only in the source and in fw_zc.uf2. Neither board runs it now.
