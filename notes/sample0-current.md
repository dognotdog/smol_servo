# Sample 0 shows no current: cause and options (2026-11-18)

Board: smol-servo RP2350 + TMC6200 (`hardware/smol-servo-rpi2350-tmc6200`), 17HS16 on 3 terminals (shared terminal B). Firmware 672729b plus the `id_dc` test option of section 4. Gain 20, shunt 5 mΩ: 1 A = 100 mV at the amplifier output. A positive current makes the output go down.

## 1. Summary

- **Result.** The current sense amplifier output has no current signal while its terminal is high. In the high state, the gain of a sample is 0.00 ± 0.02 on all 3 channels. This is true at 9.3, 15.1 and 20.1 V, in both current directions, for currents up to 0.67 A. A sample in the low state has the full current. This is also true for sample 0: with the terminal static low, B0 = B1 within 3 % (7 % at 9.3 V).
- **Thus the problem is the terminal state at the hold, not sample 0.** The firmware sample mapping, the table subtraction and the ADC timing are not the cause (section 6). At the duties of the bench tests, sample 0 is in the high state and sample 1 is in the low state. That is why "sample 0" fails.
- **High-state output level.** In the high state, all 3 outputs go to 1.68–1.69 V. This level is approx. VOFS (5VOUT/3, approx. 1.67 V, not measured). It does not include the input offset of the channel (low-state zero 1.86 / 2.04 / 1.99 V). Thus in the high state the input stage gives no output at all: no offset and no signal. The "static high level" of `amplifier-recovery.md` is this offset loss: (zero − 1.68 V) / 0.1 V/A = 1.8 / 3.5 / 3.1 A. The sim uses d1 = 1.74 / 3.45 / 2.90 A for it.
- **Probable cause (not confirmed): a wiring error at the TMC6200 supply pins.** In the schematic and the PCB of all 3 TMC6200 board designs, VCP (pin 34) connects to VBUS through R37 (0 Ω). VS (pin 33) connects only to C26 (100 nF to VCP). The datasheet says: VS must connect to the bridge supply, and VCP connects to VS through 100 nF. The charge pump keeps VCP approx. 10 V above VS. On this board, VCP cannot go above VBUS. The datasheet gives the amplifier input range as −1 V to VS + 1 V. The input stage of a "high common mode range amplifier" must have supply headroom above the input, probably from VCP. Without this headroom, the input stage stops near VBUS.
- **Recommended:** fix the hardware (section 7, option 4). Until then, use sample 1 only in motor id (option 1). The servo loop needs a modulation that keeps 2 of 3 terminals low at the hold (option 2).
- **Update after the rework (sections 10 and 11).** The user fixed the VS/VCP wiring on this board. This confirms the cause. Without a motor, the high-state output now has the channel offset, and the large recovery errors are gone. With the motor, the high-state gain is 0.84–1.13 of the low-state gain (before: 0.00). B is approx. 12 % lower and C approx. 11 % higher in the high state. This difference is a new open item. The old table `/isense_cal.bin` was wrong. A new `id_cal` at 20 V replaced it (section 12).
- **Motor id after the rework (section 13).** `id_auto` at 20 V gives A-B 2.62 mH, B-C 2.84 mH and C-A 5.82 mH, 2-phase. A-B and B-C agree with the sim. Before the rework, the values were 2.8–2.9 times larger.

## 2. Datasheet (TMC6200 rev. 1.08)

- Section 6: the amplifiers are for series (phase-line) shunts. "Measurement in series with the coil" is the intended use. Figure 6.3 shows a sine current that the output follows in all PWM states.
- Electrical characteristics, sense amplifiers:
  - Input voltage range for normal operation (VSENSE, VBM): −1 V to VVS + 1 V.
  - Offset change over the sense input voltage, 0 V to 50 V: ±10 mV at the output (gain 5).
  - Settling time after a switching event: 2 µs typ., 3 µs max. at 24 V.
  - Differential input range at gain 20 and VOFS 1.65 V: ±40 mV (±8 A at 5 mΩ).
- Pins: VS (33) "must be tied to the positive bridge supply voltage". VCP (34) "tie to VS using 100nF capacitor". VSA (29) "normally tied to VS".
- Thus a correctly connected TMC6200 must measure the current with the terminal at VBUS. The datasheet gives no limit near VBUS. It does not say which internal supply the input stage uses.

## 3. Schematic and PCB

Netlist from `kicad-cli sch export netlist`, PCB pads from `smol-servo-rpi2350-tmc6200.kicad_pcb`. The PCB agrees with the schematic.

| Net | Connections |
|---|---|
| VBUS | R37 pad 2, bridge high sides, bulk capacitors |
| Net-(U6E-VCP) | U6 pin 34 (VCP), R37 pad 1 (0 Ω to VBUS), C26 pad 1, C27 pad 1 (220 nF to GND) |
| Net-(U6E-VS) | U6 pin 33 (VS), C26 pad 2 only |
| VDD (10.2 V, LT3990) | U6 pin 29 (VSA), pin 6 (12VOUT) |
| SHA / OA | SHA to the U pin (R39 0 Ω), OA to USENSE (R41 10 Ω). R9 (5 mΩ) is between SHA and OA. Thus the shunt is in the phase line, as the datasheet intends. |

- The same VCP/VS connection is in `smol-servo-tmc6200` and `smol-servo-nomcu-tmc6200`.
- Consequences that agree with the board:
  - At duty 1 (static high, no bootstrap refresh), the terminal is only at 17 V for a 20 V VBUS (`amplifier-recovery.md` 3.4). The high-side gate then gets at most VCP = VBUS, thus the FET is a source follower.
  - The change of the output to the high-state level starts when the terminal comes near VBUS. The threshold is at a distance from VBUS (approx. 0.9 · VBUS), not at an absolute voltage (`simulator-design.md` 4.3.12). A missing headroom above VBUS gives a threshold of this kind.
- VSA and 12VOUT are on VDD (10.2 V), not on VS. The datasheet permits an external supply for VSA and 12VOUT. This is probably not the cause.
- The VS voltage on the board is not known. It is not measured (section 8).

## 4. Board test

Firmware test option (small change, not committed): `id_dc [pair] [duty_x_permille] [loops] [duty_y_permille]`. Without the 4th argument, the test does not change (X duty 0..0.05, Y duty 0). With duty_y, X and Y have duty_y in the settle phase, thus the baseline has the same common mode as the test. In the test, X has duty_x and Y has duty_y (both 0..0.98, difference max 0.05). The current X->Y is (duty_x − duty_y) · VBUS / R. Files: `smol_motor_id.c/.h`, `smol_console.c`, `sim/src/sim_cmd.c`.

At the hold 2.6 µs after counter 0 and TOP (T/2 = 8.33 µs), the terminal state is:

| Duty D | Sample 0 hold | Sample 1 hold |
|---|---|---|
| 0 (static low) | low, no edges | low, no edges |
| 0.35–0.65 | high, settled | low, settled |
| ≤ 0.31 | low, but within 2.6 µs after the fall (recovery) | low |
| ≥ 0.69 | high | high, but within 2.6 µs after the rise (recovery) |

Thus 2 clean comparisons are possible. At D 0.35–0.65, sample 0 is high and sample 1 is low in the same run. With Y static low, both samples of Y are low. A clean high-state sample 1 is not possible with this hold.

Runs: 4000 loops (0.2 s). The firmware uses the second half, subtracts the table and gives the values minus the baseline. Zero runs with duty_x = duty_y give the zero-current offset at the same state. Reference current: the mean of the 2 sample-1 readings of the pair (KCL: the third terminal floats). 20 V: 62 runs (current sweep, common mode sweep 10–90 %, all 3 pairs, Y static low). 15.1 V and 9.3 V (`pd_req`): 23 runs each. The scope captured SOA, SOB, SOC and terminal B (10:1 probes, 8 ns) in 1 s runs at 20 V.

## 5. Results

### 5.1 Single runs, 20 V, pair A->B (mA)

| X / Y duty | A0 | A1 | B0 | B1 |
|---|---|---|---|---|
| 50 % / 50 % (zero) | −47.3 | 62.5 | −53.6 | 73.6 |
| 46 % / 50 % | −44.0 | −482.0 | −46.9 | 633.5 |
| 54 % / 50 % | −48.5 | 550.4 | −49.0 | −470.5 |
| 0 / 0 (zero) | −6.7 | −6.5 | −3.1 | −8.5 |
| 5 % / static low | 283.4 (recovery) | 841.8 | −825.1 | −813.0 |

### 5.2 Gain of each sample

The table gives the slope of each reading against the reference current (Y at 50 %, X at 45–55 %). The last column is B0 / B1 with Y static low (X 2.2–5 %).

| VBUS | Pair | Sample 0, terminal high | Sample 1, terminal low | B0 / B1, B static low |
|---|---|---|---|---|
| 20.1 V | A->B | A0 −0.004, B0 0.001 | A1 0.949, B1 1.051 | 1.002 (8 runs) |
| 20.1 V | B->C | B0 −0.001, C0 −0.007 | B1 1.057, C1 0.943 | |
| 20.1 V | C->A | C0 −0.009, A0 −0.004 | C1 0.950, A1 1.050 | |
| 15.1 V | A->B | A0 −0.006, B0 0.005 | A1 0.898, B1 1.102 | 0.971 (2 runs) |
| 15.1 V | B->C | B0 −0.010, C0 −0.009 | B1 1.065, C1 0.935 | |
| 15.1 V | C->A | C0 −0.012, A0 −0.000 | C1 0.938, A1 1.062 | |
| 9.3 V | A->B | A0 −0.024, B0 0.007 | A1 0.866, B1 1.134 | 1.074 (2 runs) |
| 9.3 V | B->C | B0 −0.023, C0 −0.008 | B1 1.059, C1 0.941 | |
| 9.3 V | C->A | C0 −0.023, A0 0.005 | C1 0.958, A1 1.042 | |

- The sample-1 gains of a pair have a mean of 1 by the definition of the reference. Their difference is a sample-1 error (section 8).
- Current from VBUS, the duty and R: I = VBUS · (duty_x − duty_y) / 1.3 Ω. 1.3 Ω is the LCR value of the winding plus the shunts, without a dead-time correction. The low-state readings are 0.82–1.03 · I at 15 and 20 V. At 9.3 V they are 0.63–0.97 · I (the table of 15.2 V is not valid there, `amplifier-recovery.md` 3.5). The high-state readings change by less than 9 mA for currents of 180 to 630 mA.
- Common mode sweep (Y 10–90 %, X = Y ± 4 %): sample 0 is flat (−46 ± 10 mA) for Y 40–65 %. At Y ≤ 30 %, sample 0 is in the fall recovery (up to −4 A). When X or Y is at 69 % or more, sample 1 is in the rise recovery. Then the floating channel C shows up to +0.65 A without a current.
- Figure `scope/sample0-gain-dc.png`: the readings against the reference current at the 3 VBUS values.

### 5.3 Scope, 20 V, pair A->B, Y = B at 50 % (`scope/sample0-scope-dc-20v.png`)

| Output at the hold | I = 0 | I(A) = −0.53 A | I(A) = +0.53 A |
|---|---|---|---|
| SOA, sample 0 (A high) | 1.6815 V | 1.6799 V | 1.6804 V |
| SOA, sample 1 (A low) | 1.8006 V | 1.8619 V | 1.7436 V |
| SOB, sample 0 (B high) | 1.6945 V | 1.6937 V | 1.6942 V |
| SOB, sample 1 (B low) | 1.9952 V | 1.9431 V | 2.0510 V |

- The output itself has no signal in the high state. Thus the ADC, the ADC timing and the firmware are not the cause.
- Approx. 1.8 µs after the rise of its terminal, each output goes to 1.68–1.69 V. SOC (C floating) does the same when its node comes near VBUS. Before the fall, the outputs stay flat.
- The zero calibration (bridge off) after the restore: 1.858 / 2.035 / 1.991 V, input offsets 9.5 / 18.4 / 16.2 mV. 1.68 V is approx. the zero without the input offset (20 · 9.5 mV = 0.19 V above 1.67 V).

## 6. Causes rejected

| Cause | Result | Evidence |
|---|---|---|
| Sample-to-terminal mapping (`_cc_hist`, `_s1_hist`, `_s1_k`), motor id d per sample | Rejected | With B static low, B0 has the full current (B0 / B1 = 0.97–1.07). The table value depends only on the cc. In a run with a constant cc it is a constant offset and cannot remove a current. The pulse test d is a difference of plateaus at the same cc. |
| Offset table (`_isense_table_a`, `/isense_cal.bin`) | Rejected | Same as above. The scope output (no table) has no signal either. |
| PWM/ADC timing | Rejected | The scope output is flat over the full high time (approx. 2 µs after the rise to the fall), not only at the hold. |
| A gain that changes with VBUS | Rejected | The gain is 0 at 9.3, 15.1 and 20.1 V. |
| A dependence on the current direction or size | Rejected | ±0.18 to ±0.67 A, gain 0 in both directions. |
| The TMC6200 amplifier works only near 0 V by design | Not probable | The datasheet specifies −1 V to VS + 1 V and ±10 mV offset change for 0–50 V. Not testable without a correctly connected TMC6200. |
| VS / VCP wiring (section 3) | Probable, not confirmed | The wiring error is in the PCB. The 17 V static high and the VBUS-referenced threshold agree. Confirmation needs a VS measurement or a rework (section 8). |

## 7. Options

| Option | What it gives | Cost | Limits |
|---|---|---|---|
| 1. Motor id: use only the low-state sample (sample 1) | L approx. 2 times smaller. Estimate from the W 3000 values of `simulator-design.md` 7.6 (not a new fit): A-B approx. 2.9 mH, B-C approx. 2.8 mH (sim 2.75 / 3.02 mH). C-A stays approx. 6.6 mH (sim 4.3 mH, open item of 7.6). | Small: d per terminal from sample 1 in `smol_motor_id.c`. The sim then needs the same change, or an option that sets the high-state gain to 0. | Noise up by approx. √2 (A1 has the 230 kHz ripple). The pulse zero point (50 %) stays valid. |
| 2. Servo loop: valid samples only, with a modulation that keeps 2 of 3 terminals low at the hold | Current from the low terminals, the third from KCL (i_A + i_B + i_C = 0, also for the 2-winding motor). | Medium: a sample-valid flag per terminal from its cc, a common mode shift down (bottom clamp), KCL in the loop. | Sample 1 is valid only for D ≤ approx. 0.69 (cc ≤ 867, `simulator-design.md` 4.3.12). The second-highest duty must stay below this limit. In the worst case (A and C at the same voltage above B), the winding voltage is then max. approx. 0.69 · VBUS. |
| 3. Lower PWM frequency | Sample 1 stays valid at a higher duty. The hold must be at least approx. 4.9 µs after the fall and before the rise. With the hold at 2.6 µs, the limit is D ≤ 0.69 at 60 kHz and approx. D ≤ 0.84 at 30 kHz. A per-terminal hold at the end of the low time gives only D ≤ 0.70 at 60 kHz. | Medium: PWM and loop timing (3 periods per loop), a new `id_cal` table, a new sim timing. | 2 times more current ripple. Does not give a high-state current. |
| 4. Hardware fix: VS to VBUS, VCP to VS through C26 only | Both samples valid, if the cause of section 3 is correct (not confirmed). The fix probably also removes the 17 V static high. It also makes the high-side short detection work (S2G measures VS − terminal, datasheet SHORT_CONF figure). | Rework on this board: remove R37 (VCP–VBUS) and C27 (VCP–GND). Connect C26 pad 2 (VS) to the VBUS pad of R37. The parts are approx. 3 mm apart on the top side (check the layout first). Change all 3 KiCad designs. After the fix, do a new `id_cal` and measure the amplifier model again (`simulator-design.md` 4.3.8–4.3.12). | A rework risk. A VS bypass capacitor to GND near pin 33 is then not present (the bulk capacitors of the bridge are near). |
| 5. Firmware estimate of the high-state current | No gain: the high-state output has no current information (gain 0). Only a model (L, R, back EMF) can give the current at counter 0 from sample 1. | Medium. | Adds the model errors. It gives no more information than option 1 or 2. |

## 8. Open items

- Measure VS (U6 pin 33, C26 pad 2) and VCP with the scope, while the bridge switches at 50 % and at 20 V. Expected from section 3: VCP = VBUS, VS < VBUS. This measurement needs a probe move by a person.
- Done: the rework on this board and the DC test with the motor (sections 10 and 11). Done: the new `id_cal` (section 12). Done: `id_auto` with the new table (section 13). Still open: the gain difference between the high and the low state (11.3). Also open: the C-A value of the sim and the floating A in pair B->C (both section 13).
- Sample 1 of the 2 terminals of a pair differ by 9–31 % (KCL makes the 2 currents equal). The pattern is not a fixed gain per channel. Possible causes: table errors over the cc of X, the low-state drift (`amplifier-recovery.md` 3.7). Not part of this task.
- At mid duty, the sim DC current is approx. 2.6 times smaller than on the board (ideal sense, `c_node` 680 pF). Example at X 46 %, Y 50 %, 20 V: 214 mA in the sim, 550 mA on the board. The sim dead-time loss (`simulator-design.md` 7.1) is probably too large. Not part of this task.

## 9. Data and board state

- Data: `scope/sample0-dc-2026-11-18.npz` (all ADC runs at the 3 VBUS values, columns in `adc_columns`, the scope captures raw and folded). Figures: `scope/sample0-gain-dc.png`, `scope/sample0-scope-dc-20v.png`.
- After the tests, the board has the firmware of before (672729b, build of the sim-mac-app worktree, verified). The contract is the 20 V boot default, the TMC6200 is off (DRV_EN low), and the loop is off. `/isense_cal.bin` and `/config.json` did not change.

## 10. After the VS/VCP rework (2026-11-18, no motor)

The user fixed the VS/VCP wiring on this board. This note does not record the exact rework. There is no motor on the terminals. Scope channel D (10:1) is on terminal B. The firmware is 672729b, without a change.

Tests:

- Scope: `id_rec <cc> <cc> 10 20000` (all 3 terminals at the same cc, 1 s) at cc 100, 300, 625, 900 and 1100, at 15.16 V and at 20 V. SOA, SOB, SOC and terminal B, 4 ns, trigger on the B fall. This is the same test as the "all driven" captures of `simulator-design.md` 4.3.7 (`scope/float-b-nomotor-2026-11-16.npz`, before the rework, 15.16 V).
- ADC: `id_rec 0 1250 10 1000` at 20 V. The firmware subtracts the old table (`/isense_cal.bin`, measured before the rework at 15.20 V). The host adds the table back (`cal_show`, linear between the knots). The result is the new error without a table, relative to the baseline of each run.

### 10.1 High-state output level (scope, settled: more than 4 µs after the last B edge)

| Channel | Before: high | Before: low | After, 15.16 V: high | After, 15.16 V: low | After, 20 V: high | After, 20 V: low |
|---|---|---|---|---|---|---|
| SOA | 1.683 V | 1.746–1.778 V | 1.852–1.860 V | 1.837–1.845 V | 1.852–1.860 V | 1.852 V |
| SOB | 1.699 V | 1.953 V | 2.027–2.035 V | 2.019–2.027 V | 2.027–2.035 V | 2.019–2.027 V |
| SOC | 1.684 V | 1.890–1.905 V | 1.979 V | 1.971 V | 1.971–1.979 V | 1.963–1.971 V |

Values at cc 625 and 900. The scope resolution is approx. 8 mV.

- After the rework, the high-state level is the low-state level within 16 mV (0.16 A). Thus the input stage now gives its offset in the high state. Before the rework, all 3 outputs went to approx. 1.68 V (section 1).
- ADC, with the old table subtracted, cc 900, sample 0 (high state): A0 −1.77, B0 −3.45, C0 −3.00 A. This is the old high-state table value with the opposite sign. Thus the old "static high level" of 1.8 / 3.5 / 3.1 A is gone.
- The scope low-state levels are 60–90 mV higher than in the data of 2026-11-16. The ADC baselines relative to ZERO_CAL are only 0.08–0.19 A. The cause of the difference in the scope data is not known.

### 10.2 Recovery after the B edges (scope, mean over the edges in a capture, relative to the settled level)

| Edge | Before (15.16 V) | After, 15.16 V | After, 20 V |
|---|---|---|---|
| B fall, peak | −6.1 to −9.3 A at 1.32–1.40 µs | −0.5 to −1.3 A at 0.8–0.9 µs, +0.9 A (SOC) at 0.3 µs | −1.2 to −1.9 A at 0.3–0.9 µs, +2.5 A (SOC) at 0.3 µs |
| B fall, at 2.6 µs | −0.6 to +2.6 A | 0.0 to +0.3 A | 0.0 to +0.5 A |
| B rise, peak | −4.0 to −4.8 A at 0.7–0.9 µs | −1.1 to +0.7 A | −2.6 to +0.9 A at 0.3–1.0 µs |
| B rise, at 2.6 µs | −0.2 to +0.1 A | −0.2 to +0.1 A | −0.2 to +0.1 A |

Values at cc 300, 625 and 900, for the 3 channels (all 3 terminals switch at the same time).

- The large dips (−6 to −9 A after the fall, −4 to −5 A after the rise) are gone. The remaining error is a short pulse in the first µs.

### 10.3 Error over the duty, ADC, 20 V (figure `scope/sample0-rework-error.png`)

- Sample 0: |error| < 0.1 A at cc 300–1225, except a peak of +0.8 to +1.0 A at cc approx. 330. This includes the high state. At cc 100–250 (hold 1–2 µs after the fall), a dip stays: minimum −1.8 / −0.9 / −0.7 A (A0 / B0 / C0). Before the rework: −4.1 / −2.3 / −2.3 A.
- Sample 1: B1 and C1 |error| < 0.12 A at cc 0–900 and 1000–1225. At cc 900–960, the error moves between −0.8 and +0.4 A. A1: up to +0.27 A at cc 450–950 and +0.35 to +1.0 A at cc 1000–1200. Before the rework: dips to −1.6 to −2.2 A at cc approx. 1050.
- Number of cc values (of 120, cc 25–1225) with |error| < 0.1 A without a table: A0 87, A1 71, B0 95, B1 100, C0 93, C1 110.

### 10.4 Terminal B high level (no motor)

- 15.16 V: 15.10 V (before: 15.13 V). 20 V: 20.0–20.5 V. The 17 V static high of the earlier tests was with the motor. This is not tested again.

### 10.5 What this shows, and what is not confirmed

- Confirmed: the VS/VCP wiring was the cause of the missing offset in the high state and of most of the large recovery errors.
- Not confirmed: the high-state gain. A gain test needs a current. Next test: the DC test of section 4 with the motor (the `id_dc` build of this worktree with the 4th argument).
- The old table `/isense_cal.bin` is now wrong for this board. It subtracts +1.8 / +3.5 / +3.1 A in the high state and the old dips. All tests that subtract the table (`id_pulse`, `id_dc`, `id_rec`, `id_auto`) now get these errors. A new `id_cal` is necessary. `id_cal` writes a new `/isense_cal.bin`. This test is not done, because it changes the stored table.
- The sim amplifier model (`simulator-design.md` 4.3: d1, the edge kernels, the floating kernels) describes the hardware before the rework.
- Options 1–3 of section 7 are possibly not necessary after the gain test.
- The 2 other TMC6200 designs (`smol-servo-tmc6200`, `smol-servo-nomcu-tmc6200`) and the KiCad files of this board still have the old wiring.

Data: `scope/sample0-rework-nomotor-2026-11-18.npz` (keys `v15_cc<cc>_<SOA|SOB|SOC|TB>`, `v20_…`, `rec20_…`, description in `info`).

Board after these tests: firmware 672729b (no change), 20 V contract, the TMC6200 is off, and the loop is off. `/isense_cal.bin` and `/config.json` did not change.

## 11. After the rework: DC gain test with the motor (2026-11-18)

The 17HS16 is on the terminals again. The board has the `id_dc` build of this worktree for the test. After the test, the board has firmware 672729b again.

Tests (section 4 method, 4000 loops per run):

- 20 V: the same 62 runs as before the rework, then 24 more runs (pairs B->C and C->A, X 45–55 %, Y 50 %).
- 15.10 V and 9.21 V: 39 runs each (all 3 pairs, X 45–55 %, Y 50 %, and Y static low).
- Scope at 20 V (pair A->B, as in 5.3): SOA, SOB, SOC and terminal B at the 2 holds.

Correction: the firmware still subtracts the old table. The X terminal has a different cc in the test and in the baseline. Thus the host adds the old table difference back to the X columns. Then it subtracts the difference of the new no-motor error curve (section 10.3). The Y terminal has the same cc in the test and in the baseline, and gets no correction. The correction changes the gains by less than 0.06.

### 11.1 Gain of each sample (X and Y at 45–55 %, slope against the sample-1 reference, corrected)

| VBUS | Pair | X0 (high) | Y0 (high) | X1 (low) | Y1 (low) | X0/X1 | Y0/Y1 |
|---|---|---|---|---|---|---|---|
| 20.2 V | A->B | A0 1.003 | B0 0.896 | A1 0.977 | B1 1.023 | 1.027 | 0.876 |
| 20.2 V | B->C | B0 0.930 | C0 1.035 | B1 1.067 | C1 0.933 | 0.872 | 1.110 |
| 20.2 V | C->A | C0 1.024 | A0 0.902 | C1 0.924 | A1 1.076 | 1.108 | 0.839 |
| 15.10 V | A->B | A0 0.974 | B0 0.921 | A1 0.948 | B1 1.052 | 1.028 | 0.875 |
| 15.10 V | B->C | B0 0.948 | C0 1.022 | B1 1.084 | C1 0.916 | 0.874 | 1.116 |
| 15.10 V | C->A | C0 1.029 | A0 0.987 | C1 0.937 | A1 1.063 | 1.098 | 0.928 |
| 9.21 V | A->B | A0 1.046 | B0 0.875 | A1 1.004 | B1 0.996 | 1.042 | 0.878 |
| 9.21 V | B->C | B0 0.947 | C0 1.035 | B1 1.080 | C1 0.920 | 0.877 | 1.125 |
| 9.21 V | C->A | C0 0.949 | A0 1.090 | C1 0.853 | A1 1.147 | 1.113 | 0.950 |

Before the rework, the high-state gain was 0.00 ± 0.02 (section 5.2). Figure: `scope/sample0-rework-gain.png`.

- **The high-state gain is now present.** In the high state, the gain is 0.84–1.13 of the low-state gain of the same terminal. This is true at all 3 VBUS values and in both current directions.
- **Per channel, high / low:** B 0.872–0.878 (6 values, both roles). C 1.098–1.125 (6 values, both roles). A 1.027–1.042 as X (pair A->B), but 0.839–0.950 as Y (pair C->A).
- **The A values of pair C->A are not reliable.** Two zero runs 3 s apart differ by up to ±30 mA. Pair C->A has only ±0.3 A (the 2 windings in series). Thus a drift of 30 mA can change the slope by 5–10 %. The B and C ratios do not depend on the role or on VBUS.
- **Low state, B static low:** B0 / B1 = 1.004 at 20 V (before: 1.002). Thus sample 0 in the low state did not change.
- **Ideal current:** for A->B and B->C, the corrected sample-1 slopes are 650–720 mA per V of mean voltage (approx. 1.4–1.5 Ω). For C->A they are 330–450 mA per V.

### 11.2 Scope at the holds, 20 V, pair A->B, Y = B at 50 %

| Case | SOA hold 0 | SOA hold 1 | SOB hold 0 | SOB hold 1 | ADC A1, B1 (mA) |
|---|---|---|---|---|---|
| X 46 % | 1.9103 V | 1.8995 V | 1.9957 V | 1.9858 V | −436, +578 |
| X 50 % | 1.8588 V | 1.8521 V | 2.0417 V | 2.0374 V | +49, +31 |
| X 54 % | 1.8046 V | 1.8013 V | 2.0891 V | 2.0912 V | +447, −517 |

- Before the rework, SOA at hold 0 was 1.6799 / 1.6815 / 1.6804 V for these 3 cases (5.3).
- Now SOA hold 0 changes by −105.7 mV from X 46 % to X 54 %, and hold 1 by −98.2 mV (ratio 1.08). SOB: +93.4 mV and +105.4 mV (ratio 0.89). These ratios agree with the ADC ratios of 11.1 (1.03 and 0.88) within 0.05.

### 11.3 What this shows, and what is not confirmed

- **Confirmed: the cause of the "sample 0" problem was the VS/VCP wiring.** After the rework, the high-state output has the offset (section 10) and the current signal (this section).
- **New open item: a gain difference between the high and the low state.** B is approx. 12 % lower in the high state, and C is approx. 11 % higher. This needs a gain value for each channel and each state, or a calibration of the gain with a known current. The cause is not known. The shunts are in the phase lines, thus the shunt current is the same in the 2 states. A possible cause is a change of the amplifier gain with the common mode. This is not tested.
- **The old table is wrong (section 10.5).** A new `id_cal` is necessary before other motor id tests.
- **Old wiring in the files:** the KiCad files and the 2 other TMC6200 designs still have the old wiring.
- **The workarounds:** on a reworked board, options 1–3 of section 7 are not necessary. A condition is that the gain difference between the states is acceptable or calibrated.

Data: `scope/sample0-rework-motor-2026-11-18.npz` (the runs as printed and corrected, the runs before the rework, the scope values at the holds, description in `info`).

Board after the tests: firmware 672729b (flash verified), 20 V contract, the TMC6200 is off, and the loop is off. `/isense_cal.bin` and `/config.json` did not change.

## 12. New current sense table after the rework (2026-11-18)

`id_cal` with the defaults (cc 25..1225, 100 loops per cc, warmup 10 s at cc 625), 17HS16 connected, firmware 672729b. First run at 15.20 V (the VBUS of the tables of 2026-11-17, thus directly comparable). Second run at 20.03 V, because the board operates at 20 V. **The 20 V table is on the board** (`/isense_cal.bin`, 76 knots, 2768 bytes). The 15 V table and the old table are not on the board any more.

Files:

- `scope/isense-cal-after-rework-20v-2026-11-18.txt`: `cal_show` of the table on the board.
- `scope/isense-cal-after-rework-15v-2026-11-18.txt`: `cal_show` of the 15 V table.
- `scope/isense-cal-before-rework-2026-11-18.txt`: `cal_show` of the old table (15.20 V).
- `scope/idcal-after-rework-15v-2026-11-18.txt` and `scope/idcal-after-rework-20v-2026-11-18.txt`: the `id_cal` output (up, down and sd for each cc). The 20 V file has only 612 of the 1201 cc lines: the host lost lines between 2 reads of the console. The table on the board is complete.
- Figure `scope/isense-cal-rework.png` (old table, 15 V table, 20 V table).

| Column | Old (15.2 V): max abs E | New 15.2 V: max abs E | New 20.0 V: max abs E | New 20.0 V: median abs E | Median err, cc 150..1050: old / 15 V / 20 V |
|---|---|---|---|---|---|
| A0 | 4.01 A | 1.07 A | 1.65 A | 0.16 A | 4 / 25 / 24 mA |
| A1 | 2.19 A | 0.70 A | 1.09 A | 0.08 A | 15 / 22 / 23 mA |
| B0 | 4.35 A | 1.04 A | 1.22 A | 0.20 A | 7 / 11 / 11 mA |
| B1 | 2.62 A | 0.49 A | 0.52 A | 0.04 A | 7 / 10 / 9 mA |
| C0 | 3.66 A | 1.08 A | 1.74 A | 0.19 A | 4 / 11 / 11 mA |
| C1 | 2.13 A | 0.46 A | 0.86 A | 0.03 A | 8 / 11 / 11 mA |

- **High-state level.** In the 20 V table, sample 0 at cc 400–1200 is 0.01–0.29 / 0.18–0.21 / 0.18–0.20 A relative to ZERO_CAL (old: 1.76–1.85 / 3.47–3.57 / 3.01–3.11 A). The run baselines are 0.13–0.23 A. Thus the high state is now approx. at the bridge-on baseline.
- **Recovery dips, 20 V.** Sample 0 has its minimum at cc 201: −1.65 / −0.70 / −0.55 A. At 15 V: −1.03 / −0.26 / −0.18 A. Old: −4.01 / −2.24 / −2.25 A. Sample 1 at cc 921: −0.77 / −0.52 / −0.86 A. A1 at cc 1049: +0.88 A (old: −2.19 A).
- **20 V against 15 V.** The median difference is 10–26 mA. The largest differences are 0.18–0.66 A. They are at the recovery dips and in the timing-sensitive ranges. Thus the dips increase with VBUS, and a table is valid only near its VBUS.
- **Fit error (err).** More than 0.1 A only at cc 297–377 and 857–937 (20 V: up to 1.06 A at cc 329). These are the timing-sensitive ranges, and the old table had large err values there too (`amplifier-recovery.md`, sample selection). In the used ranges, the median err is 9–24 mA (old: 4–15 mA).
- **Check against the no-motor curve of section 10.3 (20 V).** After the subtraction of the median, the rms difference to the 20 V table is 43–85 mA (to the 15 V table: 64–170 mA). The medians are −0.15 to −0.20 A for sample 0 and 0.00–0.01 A for sample 1. The cause is the different reference of the 2 curves (ZERO_CAL against the run baseline).
- **Not done:** a motor id test with the new table (for example `id_auto`). The `amplifier-recovery.md` sample selection ranges are from the old hardware and are possibly too narrow now.

Board after the runs: firmware 672729b, the 20 V boot default contract, the TMC6200 is off, and the loop is off. `/isense_cal.bin` has the 20 V table. `/config.json` did not change.

## 13. Motor id after the rework (`id_auto 2048`, 20 V, 2026-11-18)

Firmware 672729b, the 20 V table of section 12, 17HS16. 15 runs (3 pairs, W 1000–3000 ns), approx. 19 s. Log: `scope/id-auto-after-rework-20v-2026-11-18.txt`.

| Pair | Board after the rework, 20.07 V | Board auto5 before the rework, 15.2 V | Sim, table mode | Sim, ideal mode |
|---|---|---|---|---|
| A-B | 2.621 mH (residual 0.14 mA) | 7.23 mH | 2.64 mH | 2.84 mH |
| B-C | 2.843 mH (residual 0.59 mA) | 8.34 mH | 3.02 mH | 2.90 mH |
| C-A | 5.817 mH (residual 0.20 mA) | 15.3 mH | 4.39 mH | 4.23 mH |
| s, result | 1.065, 2-phase, shared terminal B | 0.98, 2-phase | 0.776, unclear | 0.738, unclear |

The sim values are from `simulator-design.md` 7.3 (15.2 V).

- **The single-winding pairs agree with the sim.** A-B and B-C are within 0.02–0.23 mH of the sim (both modes). Before the rework, the board values were 2.8–2.9 times larger.
- **C-A is approx. the sum of the 2 windings.** 2.621 + 2.843 = 5.464 mH, the measured value is 5.817 mH (s = 1.065). This is correct for a 2-phase motor with the shared terminal B. The sim gives only 4.2–4.4 mH for C-A, thus s 0.74–0.78 and the result "unclear". Thus the sim model of the series pair is probably wrong. This is a new open item for the sim.
- **Sample 0 now has the current.** d per sample, W 3000 ns, X0/X1 and Y0/Y1: A->B 1.08 and 0.93, B->C 0.89 and 1.17, C->A 1.10 and 1.00. At W 1000–2000 ns, the ratios are 0.35–1.83 in some runs, because d is small there. The trend agrees with the DC test (11.1): B is lower and C is higher in sample 0.
- **Floating terminal.** In A->B, C has |d| ≤ 0.8 mA. In C->A, B has |d| ≤ 0.8 mA. In B->C, the floating A has A0 −4.3 to −5.9 mA at W 1500–3000 ns (A1 1.2–3.5 mA). The pair B->C also has the largest residual (0.59 mA). The cause is not known.
- **Not done:** a run at another VBUS. It needs a table at that VBUS (section 12). The repeat run is in 13.1.

### 13.1 Repeat run, and the sim with the floating terminal fix (2026-11-18)

Board: a second `id_auto 2048` at 20.07 V, the same table. Log: `scope/id-auto-after-rework-20v-run2-2026-11-18.txt`. Before the run, the TMC6200 was on (another session used the board for `id_pulse`, `simulator-design.md` 7.8). The table was the same.

Sim: worktree `claude/sim-mac-app-8f01f2` at commit 6ba1e28 with its uncommitted fix. In the fix, `board.cfg` sets `float_tr_gain` 0 (a floating terminal has no edge responses). Also, the noise of a floating move does not use `float_tr_gain`. Built in the scratchpad of this session, the sequence of `simulator-design.md` 8, sense modes 1 and 2.

| Pair | Board run 1 | Board run 2 | Sim, mode 1 | Sim, mode 2 |
|---|---|---|---|---|
| A-B | 2.621 mH | 2.643 mH | 2.744 mH | 2.750 mH |
| B-C | 2.843 mH | 2.713 mH | 3.032 mH | 3.030 mH |
| C-A | 5.817 mH | 5.814 mH | 4.306 mH | 4.298 mH |
| s, result | 1.065, 2-phase | 1.086, 2-phase | 0.745, unclear | 0.744, unclear |

Floating terminal, d at W 3000 ns (mA):

| Pair, floating terminal | Board run 1 | Board run 2 | Sim, mode 1 | Sim, mode 2 |
|---|---|---|---|---|
| A->B, C | C0 0.01, C1 −0.12 | C0 −0.07, C1 −0.22 | C0 0.58, C1 0.54 | C0 0.50, C1 0.56 |
| B->C, A | A0 −5.59, A1 3.48 | A0 −5.22, A1 2.23 | A0 1.02, A1 −1.84 | A0 1.13, A1 −2.00 |
| C->A, B | B0 −0.43, B1 0.02 | B0 −0.09, B1 −0.18 | B0 0.26, B1 0.65 | B0 0.35, B1 0.64 |

- **Board scatter.** Between the 2 runs: A-B 0.8 %, B-C 4.6 %, C-A 0.05 %. The B-C pair also has the largest residual in both runs (0.59 and 0.57 mA).
- **The sim output did not change** for the inductances. The fix changes only the floating terminal in mode 2 (A0 of B->C: 4.55 mA before the fix, 1.13 mA now, `simulator-design.md` 7.7). The sim C-A is still 26 % below the board.
- **The floating A in B->C is an amplifier error on the board, and it repeats.** A0 is −5.2 to −5.6 mA, and A1 is +2.2 to +3.5 mA, in both runs. No current can flow in A: A connects only to the winding A-B, and the other end (B) has no other path for this current. In B->C, A follows B through the winding A-B, thus A has the full B swing. In A->B, C follows B in the same way, but C has no error (|d| ≤ 0.22 mA). Thus the floating response is different for each channel. The scope check of `simulator-design.md` 7.8 shows only the floating C. With `float_tr_gain` 0, the sim cannot give the A error. A per-channel `float_tr_gain`, or a scope check of the floating A, is necessary. This is not done.

### 13.2 Sim fix of the L discrepancy (2026-11-18)

The C-A discrepancy of the sim came from its dead-time model, not from the inductance matrix. Details: `simulator-design.md` 7.1.1. Changes: `t_off_ns` 238 in `board.cfg`, `l_m` 2.44 mH and `r_winding` 1.28 Ω in `stepper_17hs16.cfg`. With the changes, the full sim (20 V table) gives A-B 2.654, B-C 2.51, C-A 5.08–5.11 mH, s 0.98–0.99, 2-phase. Board: 2.62–2.64, 2.71–2.84, 5.81–5.82 mH, s 1.07–1.09. The sim DC currents agree with the board within 2–10 %. Before the fix, they were 48–58 % low.
