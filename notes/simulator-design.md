# Host simulator for the servo loop

Date: 2026-11-12. Code: `firmware_rpico/sim/`.

## 1. Purpose

- Run the firmware servo loop code on the host, without the board.
- Feed the loop with simulated data (a plant model) or with recorded data (a replay file).
- Model the motor, the bridge (dead time, edge timing, diodes) and the current sense path (the measured TMC6200 amplifier error, offsets, noise).

## 2. Decisions

| Item | Decision | Reason |
|---|---|---|
| Firmware code | Compile the firmware files without changes: `smol_servo_loop.c`, `smol_servo_pwm.c`, `smol_motor_id.c`, `smol_motor_id_math.c`, `smol_isense_cal.c`. | The simulator tests the code that runs on the board. |
| Pico SDK | A small fake SDK in `sim/include/` (the same header names). Fake registers: `pwm_hw`, `nvic_hw`, `timer0_hw`, `timer1_hw`. | No change to the firmware files. |
| Peripherals | `sim/src/sim_periph.c` replaces `smol_servo_adc.c`, `smol_servo_mag.c`, `smol_servo_drv.c`, `smol_config.c`, `smol_fs.c` (littlefs on a RAM block device) and `pico_debug.c`. | These files are mostly DMA, SPI and register code. |
| Language | C11 for the simulator. Python (numpy, matplotlib) only for the plots. | One process, the same compiler semantics as the firmware (float). |
| Time base | Integer system clocks (150 MHz). An event list for the PWM wraps, the ADC holds, the ADC FIFO IRQs, the loop IRQ and the core 0 ticks. | The timing of the board is in clocks. |
| Plant integration | Trapezoidal rule on the motor network. Each terminal is a piecewise linear source, and each step stops at a source corner or an event. Max. step 1250 clocks (8.3 µs), and 0.02 rad of electrical angle when the rotor turns. | The volt-seconds of each step are exact, thus the result does not change with the step size. Approx. 20 steps per PWM period: 4 to 5 times faster than real time. |
| Execution time | The loop IRQ runs at its entry time and takes zero time. | The loop output is used only in the next loop. The ADC read race (rule 1 of `servo-loop-design.md` 3.3) is not modeled. |
| Recorded data | (a) The measured amplifier error per cc (`notes/scope/cal16.npz`, exported to CSV) is the edge response of the sense model. (b) A replay file of ADC samples per loop replaces the plant (open loop). | The data of `amplifier-recovery.md` is the best model of the amplifier. |
| `smol_servo_model.c` | Not in the simulator. | It is the user's draft and does not compile. |

## 3. Firmware interface

The simulator calls the firmware as the hardware does:

1. At each bridge PWM wrap, the CC values that the firmware wrote to the fake `pwm_hw->slice[s].cc` become active (double buffer). Then the simulator calls the PWM wrap IRQ handler of `smol_servo_pwm.c` (registered with `irq_set_exclusive_handler`).
2. The wrap IRQ handler copies the next CC buffer and sets the loop IRQ pending (fake `nvic_hw->ispr`). The simulator calls the loop IRQ handler 1.15 µs after the wrap.
3. The DMA of the wrap timestamp: the fake `dma_channel_configure` keeps the write address. At each wrap, the simulator writes the timer 1 value there.
4. The ADC: the simulator samples the sense model at each hold instant and puts the block into the read buffer at the time of the FIFO IRQ (approx. 14.4 µs after the block start). `smol_adc_get_isense_values` reads that buffer.
5. Core 0: the simulator calls `smol_servo_loop_idle_core0()` every 100 µs. `busy_wait_us_32` on core 0 advances the simulated time.

## 4. Plant model

### 4.1 Bridge (TMC6200 single-line mode, NVTFS5C658NL)

- Inputs per half bridge: H (PWM) and L (enable). Phase-correct PWM: H is high while the counter is below cc.
- After an H change, the active FET switches off after `t_off`. The other FET switches on after `t_bbm + t_on`, only if H did not change back in that time. This gives the minimum pulse of `amplifier-recovery.md` 3.4 (22 counts at BBMCLKS 4). The turn-on time has a random jitter.
- Each terminal is in one of 4 states. Each state is a piecewise linear source:
  - FET on: the source moves in a linear ramp from the terminal voltage to the rail (`t_slew_ns` for a full VBUS step), through `r_on + r_shunt`.
  - Swing: both FETs off with current. The current charges `c_node`, thus the voltage changes linearly at −i / `c_node` until the diode clamp. The current at the start of the swing sets the slope, because the dead time is short compared with L / R.
  - Clamp: a body diode conducts (VBUS + `v_diode` or −`v_diode`, through `r_diode + r_shunt`) until the current is zero. The step stops at the zero of the current.
  - Float: no current. KCL gives the voltage. If the voltage goes outside the rails, the diode conducts.
- The trapezoidal step solves the node voltages as means of the step. For a floating terminal, this mean is not the voltage at the step end, and a step can be 1250 clocks long. Before the fix, the output of a floating terminal (for example C in an A-B pulse of the 17HS16) went slowly to the voltage of the shared terminal after its edge. Now the outputs (`sim_plant_state`: trace, ADC log, app) use `_float_out`. It solves the instantaneous winding equations at the step end (L di/dt = v − R i − e, and the sum of di/dt at each floating node is 0). The model state keeps the step mean, thus the simulation results did not change. A test with the end value as the start of a FET ramp changed only some `id_cal` table values by 0.1 mA, and L and s stayed the same.
- The output voltage of a floating terminal (half bridge off) is a 2nd-order filter of the `_float_out` voltage (`_node_out`, section 4.3.6). The zero-current voltage copies the driven terminals with fast edges, but the board node follows them slowly. The model state and the floating tracker (4.3.2) use the zero-current voltage, thus only the outputs change.
- DRV_EN low or L low: both FETs off.
- `c_node` (default 680 pF) sets the dead-time behavior at small currents (section 7.1). `board.cfg` sets `t_off_ns` 238, thus the dead time is short (section 7.1.1).

### 4.2 Motor

- N windings with electrical angles φ_j. Flux linkage ψ_j = ψ_m · cos(θe − φ_j). EMF e_j = dψ_j/dt.
- Inductance matrix L_jk = L_ls·δ_jk + L_0·cos(φ_j − φ_k) + L_2·cos(2θe − φ_j − φ_k) (saliency L_2).
- Torque τ = Σ i_j · ∂ψ_j/∂θm + ½ iᵀ (∂L/∂θm) i − τ_cog(θ). This is power-consistent (`motor-driver-model-analysis.md` 5.2).
- Connections: `wye3` (3 windings to a neutral node), `delta3`, `stepper2` (2 windings with one shared terminal), `rl` (R-L loads, no rotor).
- Mechanics: J·dω/dt = τ − B·ω − τ_c·sign(ω) − τ_load. Option: rotor locked.
- Network solution: nodal analysis on the terminals and the neutral node, with the trapezoidal companion of the windings: i' = G·(Aᵀu + s), G = (L/h + Rm/2)⁻¹, s = (L/h − Rm/2)·i − e, Rm = R + ω·∂L/∂θ. u is the mean node voltage of the step, and KCL applies to the end currents.
- A cache keeps L, ∂L/∂θ and the trig values for each rotor angle, and G for each step size.

### 4.3 Current sense (one channel per terminal, load-side shunt 5 mΩ)

```
v_adc = Z_p − G·R_s·(i_p + e_p(t)) + n
```

- i_p: the winding current of the terminal. The charge current of `c_node` is not in it.

- Z_p: the zero (VOFS plus input offset · G), per channel.
- e_p(t): the amplifier error in A, from the last commanded edge of that terminal and the time τ since that edge. A commanded edge is an H change while the half bridge is enabled, at its nominal VBUS/2 time (H change + t_bbm + t_on + t_slew/2). The simulated terminal voltage does not set τ (section 7.5).
- n: the amplifier noise σ_p · N(0, 1), the ADC noise (1 LSB), the 12-bit quantization and the ADC hold jitter.
- 2 sense modes (`sense_mode`):
  - 0 ideal: e = 0 and σ = 0.
  - 1 table: e and σ are E and sd of the measured table (`cal16.npz`, exported to `data/amp_cal16.csv`) at the equivalent cc of τ. A rise uses the sample-0 column at cc = τ + hold_early + edge delay. A fall uses the sample-1 column at cc = 1250 − (τ + hold_early + edge delay). The lookup clamps cc to the table range 25 to 1225. Without a commanded edge since the driver enable, there is no cc, thus e = 0 and σ = 0. The mode needs the table (`-a` or `amp_table`), else the simulator stops.
- 2 response: the response model of section 4.3.2. It needs the table (for σ) and `data/amp_resp.csv` (`amp_resp` line in `board.cfg`, or `-r`).
- Mode 1 uses only the last commanded edge of the terminal. Thus a floating terminal keeps the error of its last commanded edge (0 after the driver enable).

#### 4.3.2 Response model (sense mode 2)

The shunt is in series with the terminal, thus the common mode voltage of the amplifier is the terminal voltage. The model is a DC level of the terminal voltage plus the responses of all edges:

```
e_p(t) = d_p(state) + Σ_k g_k · h_p,dir(t − t_k)
```

- Records of each channel: the commanded edges (t_k: H change + edge delay, as in mode 1, g = 1), driver off (ends the sum), and the records of a floating terminal.
- Floating terminal: the half bridge is off (L low) and the driver is on. A tracker looks at the zero-current terminal voltage (`_float_out`, not the filtered output of 4.3.6) at each step end. A step is part of a move if the voltage changes by at least 0.2 % of VBUS at a rate of at least 10 % of VBUS per µs. Steps in one direction make one move. A move with an amplitude a ≥ 5 % of VBUS gives a record at its mid time, with g = float_tr_gain · a. A slow change of 2 % of VBUS gives a level record (no edge response).
- d: the state is the newest record at or before t. Commanded rise: d1 of the channel. Commanded fall: 0 (ZERO_CAL). Floating: d1f · x + float_lo_ma + (float_hi_ma − float_lo_ma) · x, with x = the terminal voltage / VBUS after the record. d1f is the measured high level of a floating terminal (section 4.3.3). float_lo_ma and float_hi_ma are offsets, default 0.
- h_rise, h_fall: per channel, from 48 clocks before to 7500 clocks (50 µs) after the edge mid. A move of a floating terminal uses the floating kernels hrf and hff (section 4.3.3). A file without them uses h and d1 also for a floating terminal. A floating fall can have a gate (row `fgate`, section 4.3.6). They start before the mid because the response starts at the H change. h can jump at the mid, where d jumps.
- σ: the table sd of the newest edge (as mode 1), times g for a move. 0 for a level.
- A floating fall record also has th: the time since the last floating rise record (or the start of the float).
- The plant keeps the records of the last 50 µs. The API gets the final records (`sim_plant_rec_hook`) and asks the plant for the newest ones. Thus the ADC samples and the error line use the same function (`sim_plant_amp_resp_error`).

Fit (`tools/fit_amp_response.py`, output `data/amp_resp.csv`):

- Data: the `id_cal` table. All 3 half bridges switch at the same cc (steady state). Each table value is d of the state at the hold plus the sum of h over all edges before the hold (also from earlier periods).
- Least squares on piecewise-linear knots of h (2 clocks near the edge, 100 clocks at the end). A roughness penalty with the weight (τ / 300 clocks)² (fast changes only near the edge), and a decay to 0 after 2 PWM periods. Weights: 1 / sqrt((sd / sqrt(194))² + (10 mA)² + (0.05 sd)²), thus the ringing areas (sd up to 3.9 A) have a low weight.
- The table alone cannot separate d1 and long tails of h. With a smooth h, d1 is approx. E0 − E1 in the settled range: d1 = 1.74 / 3.45 / 2.90 A (A / B / C). The static high level at D = 1 (0.76 / 1.35 / 1.40 A, `amplifier-recovery.md` 3.2) does not agree with the table: a d1 at that level needs a step of approx. 1.7 A in h_rise at half a period. That measurement was at 17 V without the bootstrap refresh (`amplifier-recovery.md` 3.4), thus the fit does not use it.
- Residual: cc 150..1050, B and C 1.4–3.6 mA rms, A sample 0 3.6 mA, A sample 1 28 mA (the A low-state ripple). 95 % of all residuals are below 0.3 · sd.
- Shapes (B): h_rise approx. −2.5 A just after the edge (the output lags at the low level), a dip of −4.3 A at 1 µs, settled at 3 µs. h_fall approx. +3 A just after the edge (lag at the high level), a dip of −7 A at 1.5 µs, then a tail of +0.1 to +0.4 A that decays in approx. 20 µs (the low tail of `amplifier-recovery.md` 3.2).

Checks:

- The CLI sequence of section 8 with `-s sense_mode=2`: L 2.648 / 3.016 / 4.405 mH, s 0.778 (mode 1: 2.642 / 3.020 / 4.392 mH, s 0.776). Mode 1 output does not change with this model in the code.
- `id_cal` in the sim, mode 2 against mode 1, cc 150..1050: 1–3 mA rms (A1 27 mA).
- The error line of the app agrees with e_true of the ADC records.
- Scenario 07 (A->B, 3 µs, mode 2): the C baseline is −0.371 / −0.168 A (mode 1: 0 / 0). Before the floating kernels: −0.900 / −0.317 A. The board pulse test (2026-11-16, table subtracted, thus not the same reference) gave −0.452 / −0.213 A.


#### 4.3.3 Board measurement of a floating terminal (2026-11-16)

`id_cal 25 1225 100 10 625 <off>` at 15.16 V, 17HS16: one terminal floating, the other 2 at the same duty (no current). Data: `data/amp_float_cal.csv` (both samples relative to ZERO_CAL, no table). The sim (mode 2) does the same sweep with `id_cal … <off>`. Results (all 3 terminals show the same pattern):

- The driven terminals agree with the table (`amp_cal16.csv`) within approx. 0.1 A. Thus one floating terminal does not change the error of the other 2.
- At the start of the sweep (cc 25–500, sample 0), the floating terminal stays at the low baseline level (0 to +0.15 A from the baseline). It shows no dip after the rise of the other terminals. The sim gives dips to −4.8 A (A) and −5.4 A (B, C). Thus the edge response h of a driven terminal is wrong for a floating terminal.
- The floating terminal has later swings. Minimum of sample 0: −0.95 A (A, cc 641), −0.39 A (C, cc 618), none for B. Minimum of sample 1: −11.5 A (A, cc 903), −9.0 A (B, cc 941), −10.1 A (C, cc 904), thus approx. 350 clocks (2.3 µs) after the fall. The dip after the fall comes approx. 100 clocks (0.7 µs) later than on a driven terminal and is deeper.
- At cc ≥ 1100, sample 1 of the floating terminal is at the high level of the driven terminal (A 1.9 A, B 3.5–3.6 A, C 3.0–3.1 A), although the other terminals are low for 2 × (1250 − cc) clocks before the hold. The floating terminal does not follow short low pulses.
- Static levels: near duty 0 the floating terminal is at the low baseline, near duty 1 at d1 of the driven terminal (A0 1.84, B0 3.56, C0 3.05 A at cc 1225). The earlier defaults (float_lo_ma −665, float_hi_ma −879, from one board value) did not agree with this.

Test of a physical model (rejected): the floating node voltage as an LC filter (2nd order, f0 60–160 kHz, ζ 0.1, diode clamps) of the driven terminals, with the driven h applied to its moves. The rms error against the board was approx. 2.3 A for each terminal. Thus the amplifier response to a floating terminal is not the driven response of a slower voltage. The script is not in the repository.

Model (sense mode 2): the sim floating node follows the driven terminals with fast edges (zero-current solution, `_float_out`). Thus each move of a floating terminal comes at the time of the driven edge, and an empirical kernel can describe the response:

- `fit_amp_response.py` fits the same model to `amp_float_cal.csv`, per channel with the rows where that terminal is off. The frame is the same as the table: sample 0 relative to ZERO_CAL, sample 1 relative to the baseline of that run. Output in `amp_resp.csv`: the row `d1f` and the columns hrfA, hffA, hrfB, hffB, hrfC, hffC. The driven columns do not change.
- Fit: d1f = 1.84 / 3.58 / 3.07 A (A / B / C, driven d1: 1.74 / 3.45 / 2.90 A). Residual at cc 150..1050: 3–14 mA rms.
- Kernels: the deepest dip after a fall is −11.9 / −9.5 / −10.5 A at 260–300 clocks (driven: −8.9 / −7.3 / −7.7 A at approx. 200 clocks). After a rise: −2.8 / −3.6 / −3.5 A at 400–600 clocks (driven: −4.1 / −4.8 / −4.4 A at approx. 130 clocks).
- σ of a floating move is still the driven table sd.

Check: the sim does the same sweeps (`id_cal 25 1225 100 10 625 <off>`, 15.16 V, mode 2). Floating terminal, board minus sim, cc ≥ 100: sample 0 mean 1 mA, rms 6–7 mA. Sample 1 (board minus its baseline): mean −10 to −13 mA, rms 60–83 mA, max 0.36–0.62 A in the ringing range. Before the change, the rms was 2.5–3.8 A. The driven channels are not changed.

Limits: the kernels describe a floating terminal that follows driven terminals with the same edge times (here: the other 2 switch together). With other edge patterns, each move of the floating node adds its kernel times its amplitude (linear assumption, not measured). The sim has no bridge-on baseline (all channels, approx. +0.3 to +0.55 A on the board at duty 0). The table frame (sample 1 relative to the baseline) hides it.

#### 4.3.4 Scope check of terminals A and B (2026-11-16)

PicoScope 3405D, 10:1 probes: channel A SOA, B SOB, C SOC, D a terminal. `id_cal <cc> <cc> 100 10 <cc> <off>`, captured in the warmup (A floating: off 0, A driven: off 3), cc 100, 300, 625, 900, 1100, 15.16 V, 4 ns per sample. Data: `notes/scope/float-a-2026-11-16.npz`.

- Set `a_*`: channel D on terminal A, trigger on the SOB rise. Set `b_*`: channel D on terminal B, trigger on the B fall at 7.5 V (time 0).
- Alignment of set `a` to the B fall: with A driven, the A edge (A and B switch together). With A floating, the cross-correlation of the smoothed SOB of both sets (rms mismatch 9–11 mV). The trigger of set `a` was approx. 1.0 µs after the B fall with A floating (the slow SOB rise), and at the edge with A driven (the B probe adds edge spikes to SOB in set `b`). The shifts are in `a_shift_us`. At cc 100 the alignment is not sure.
- After this alignment, SOA of both sets agrees: peak times within 0.06 µs and peak levels within 0.03 V (cc 300–900). Thus the probe on A does not change SOA. At cc 1100, SOA of set `b` clips at 4.0 V (set `a`: 3.46 V).

Results (times after the B fall):

- Floating A follows B, but slowly. 90 % / 50 % / 10 % of the fall: 0.6 / 1.75 / 2.8 µs (cc 625), 0.47 / 1.42 / 2.25 µs (cc 900), 0.36 / 1.10 / 1.69 µs (cc 1100). The shape is an S-curve without overshoot past the rails. Thus the sim copy with fast edges (`_float_out`) is wrong for the voltage. The undamped LC of 4.3.3 does not give this shape.
- The floating A does not reach the rails in short pulses: high level 8.3 V (cc 100), 13.1 V (cc 300). Plateaus: low 0.6 V / high 14.5 V at cc 625, low 1.75 V / high 15.45 V at cc 900, low 4.9 V / high 15.6 V at cc 1100. Above VBUS (15.16 V) the high-side body diode probably conducts (not measured).
- SOA with A floating: peak 3.08 V (approx. −14 A) at 2.0 µs (cc 900), at least 4.0 V (clipped, approx. −23 A or more) at 2.0 µs (cc 1100), only 1.86 V (approx. −1.8 A) at 2.8 µs (cc 625). The peak comes approx. 1.5 µs after A starts to fall. The driven SOA and SOB peak approx. 1.3–1.4 µs after their own edge (cc 300–900). Thus the floating channel probably responds to the fall of its own terminal with a similar lag, but the size depends on the level before the fall: large when A was at or above VBUS (cc 900, 1100), small when A was below VBUS (cc 625). The cause (diode current in the shunt, or the amplifier common mode above its supply) is not known.
- This agrees with the ADC data of 4.3.3: the sample-1 minimum of floating A (−11.5 A at cc 903) is approx. 2.3 µs after the B fall.

Consequence for the model: the empirical floating kernels (4.3.3) fit the ADC data, but the sim floating voltage has the wrong shape, and the floating SOA is correct only at the ADC hold times (4.3.5). Section 4.3.6 has the changes. The cause of the slow swing and of the dependence on the time before the fall is not known.

Correction to the cc 1100 value above: with a 40 ns smoothing, the SOA dip of set `b` is −16.9 A at 2.03 µs (cc 900: −12.7 A at 1.99 µs). Only one sample is at the clip level of 4.0 V. With A floating, the SOA shows a positive peak without the dip at cc 300 (+3.6 A at 1.3 µs) and cc 625 (+4.3 A at 1.5 µs).

#### 4.3.5 Sim against the scope (2026-11-16)

The sim runs the cases of 4.3.4 (`id_cal <cc> <cc> 100 1 <cc> <off>`, 15.16 V, sense mode 2), with a trace at 1 clock, 0.5 s into the warmup. Time 0 is the B fall at 7.5 V in both. Sim SO = Z − 0.1 V/A · (i + e), Z per channel = the scope SO in the settled low state (cc 100, all driven): 1.794 / 1.968 / 1.905 V. Scope minus sim, rms over 0.2–16 µs after the B fall:

| Signal | A driven | A floating, before 4.3.6 | A floating, with 4.3.6 |
|---|---|---|---|
| Terminal A | 0.3–0.7 V | 4.3–5.9 V | 0.7–0.9 V |
| SOA | 0.5–0.8 A (cc 300–1100), 1.4 A (cc 100) | 0.9 A (cc 900), 1.5 A (cc 1100, scope clips), 2.5–3.0 A (cc 100–625) | 0.8–1.1 A |
| SOB | 0.7–0.9 A (cc 300–1100), 1.4 A (cc 100) | 0.7–1.4 A | 0.7–1.4 A |

- Driven terminals and driven SO: the differences come mostly from the 30 MHz edge ringing, which the sim does not have.
The text below is the state before 4.3.6.

- Floating terminal voltage: the sim switches A with B. The board A ramps for 1.5–3 µs and starts 0.4–0.6 µs late (4.3.4).
- Floating SOA: correct at the ADC hold times (board minus sim 0.1–0.9 A at sample 0 and 1, cc 300–1100), but not between them at cc 100–625. Example cc 625: the sim has a dip to approx. −13 A at 2 µs after the B fall, the board only approx. +3 A at 1.5 µs. Cause: the floating kernels are linear and time-invariant, fit to 2 hold times per cc. At cc 625 the holds are 3.8 and 12.2 µs after the fall, thus the time of 2 µs comes from the cc ≥ 850 data. On the board the response depends on the level of A before the fall (large only at or above VBUS, 4.3.4). Thus the sim floating SOA is valid for the `id_cal` hold times and not for other sample times.

#### 4.3.6 Floating terminal from the scope: node filter and fall gate (2026-11-16)

Node voltage (output only):

- `_node_out`: for a terminal with its half bridge off, the output voltage x follows the zero-current voltage u (`_float_out`) through a 2nd-order filter: x'' = ω0² (u − x) − 2 ζ ω0 x', with clamps at −`float_node_vd` and VBUS + `float_node_vd`. The input is linear in each step, with sub steps of at most 4 clocks. A driven terminal (or a conducting diode) sets x = u.
- Fit to the 5 floating TA captures of 4.3.4 (input: the measured TB, numpy Nelder-Mead): f0 = 135 kHz, ζ = 0.77, no delay. The clamp level has almost no effect on the fit (0.82 V rms with 0.3 V, 0.83 V with 0.8 V). Defaults: `float_node_f0` 135e3, `float_node_zeta` 0.77, `float_node_vd` 0.4. `float_node_f0` 0 gives the zero-current voltage.
- With L ≈ 2.6 mH this f0 gives approx. 0.5 nF at the node. `c_node` is 680 pF. The damping is much larger than the winding R gives, thus the loss is probably the eddy current loss of the winding (section 6).
- A slow 1st-order mode in parallel (for the plateaus below the rails at cc 625) did not decrease the error (0.81 V rms).
- The trace, the app and `sim_plant_state` use x. The model state, the winding currents, the tracker and thus the ADC values do not change.

Gate of the floating fall response (channel A):

- The ADC data give each fall response at only one hold time per cc (sample 1). Thus the ADC data cannot separate a gain that depends on cc from the shape h(τ). The scope gives the gain: the dip after the fall of floating A has the same time at all cc (2.0 µs), but its size depends on the high time th before the fall (th = 2 cc in `id_cal`): no dip at th 4.0 and 8.3 µs, −12.7 A at 12.0 µs, −16.9 A at 14.7 µs.
- Model: h_ff(τ) · G(τ, th), G = 1 − w(τ) (1 − s(th)). s(th) = (1 − exp(−(th − t0) / ts)) / (1 − exp(−(tref − t0) / ts)) for th > t0, else 0. w(τ) is a trapezoid: 0 at w0, 1 from w1 to w2, 0 at w3. Values for A: t0 8.5 µs, ts 3.7 µs, tref 12 µs (s = 1), w 0.9 / 1.3 / 3.0 / 3.6 µs. Thus s(14.7 µs) = 1.33.
- `fit_amp_response.py` (FGATE) uses G in the design matrix, thus h_ff is the response at s = 1. It writes the gate in `amp_resp.csv` (row `fgate,<channel>,t0,ts,tref,w0,w1,w2,w3`). The residual of floating A does not change much: sample 1 13.0 mA rms (12.4 mA without the gate).
- B and C have no gate (not measured with the scope).

Checks:

- Sim against the scope: see the table in 4.3.5. The floating SOA at cc 100–625 is now 0.9–1.1 A rms (before 2.5–3.0 A).
- Floating sweeps (`id_cal 25 1225 100 10 625 <off>`) against the board, cc 150..1050: the same as before within 4 mA (A sample 0: 7 mA rms). At cc 25 and 1225 some sim values change by approx. 0.15 A. There the sim already had differences of this size.
- Mode 1: the CLI output of section 8 does not change. Mode 2: L 2.648 / 3.016 / 4.405 mH, s 0.778. Scenario 07: C baseline −0.371 / −0.168 A. All the same as before.

Limits:

- The positive peak of the floating SOA without the dip (+3.6 to +4.3 A at 1.3–1.5 µs, cc 300 and 625) is not in the model. In the gate window, G is 0 for s = 0.
- The gate has 3 scope points (th 8.3, 12.0 and 14.7 µs) and one channel. The shape of s(th) between them is an assumption.
- The node filter is linear. The board plateaus at cc 625 (0.6 V and 14.5 V, thus approx. 0.5–1 V from the rails) are not in it. The probe offset and gain errors are approx. 0.3–0.5 V (TA 15.45 V against TB 14.97 V at the same rail).
- The physical cause of the gate (time at the high level, thus diode conduction or the amplifier common mode above VBUS) is not known.

#### 4.3.7 Floating B, and the motor against the amplifier (2026-11-16)

Scope as in 4.3.4, channel D on terminal B. `id_cal <cc> <cc> 100 10 <cc> 1` (B floating) at cc 100, 300, 625, 900 and 1100, 15.16 V. First with the 17HS16, then without a motor (B floating and all driven). Data: `notes/scope/float-b-2026-11-16.npz` (motor) and `notes/scope/float-b-nomotor-2026-11-16.npz`. Times are after the driven fall of A and C.

Floating B with the motor:

- B follows A and C slowly, as A does in 4.3.4. A node fit (input: the ideal A/C square wave) gives f0 = 183 kHz, ζ = 0.61, rms 0.6–0.9 V. The A values (135 kHz, 0.77) give 1.5 V rms. The ratio 183 / 135 = 1.35 is near √2: B is the shared node, with the 2 windings in parallel (L / 2) at the same node capacitance.
- The SOB fall response has the same gate as SOA in 4.3.4: no dip at th 4.0 and 8.3 µs (instead a peak of +5.2 / +4.2 A at 1.5 µs), −8.9 A at 2.1 µs (th 12.0 µs), −14.2 A at 2.1 µs (th 14.7 µs). The increase from th 12.0 to 14.7 µs is larger than on A (1.6 against 1.33).
- After the rise, B overshoots above the driven-high level at cc 900 and 1100 (15.29 / 15.60 V, B driven 15.13 V), not at cc 625 (14.8 V). The level just before the fall does not predict the dip (cc 1100 15.02 V with −14.2 A, cc 900 15.10 V with −8.9 A), but the overshoot does.

Real current or amplifier error (KCL, i_B = −(i_A + i_C)): A and C switch the same with B floating or driven. Thus a real current in the B shunt must also change iA + iC. In the SOB dip (−14 A at cc 1100) iA + iC changes by only −1.1 A, the same as at cc 625 without a dip (−1.2 A). The peak at cc 300 (+5.1 A): +0.9 A. In the overshoot above VBUS: ≤ 0.1 A. Thus the SOB signal of a floating B (dip, peak, levels) is an error of the B amplifier, and the body diode does not conduct a measurable current.

Without the motor:

- Floating B stays at 9.8–10.6 V (the bias level of 4.3.4, approx. 9.9 V), with less than 0.11 V of change in a period. SOB stays between −0.55 and +0.10 A (median −0.16 to −0.33 A). Thus the A and C edges do not couple into channel B, and the B node does not follow them without the windings.
- Driven B: the SOB dip after the B fall is the same with and without the motor (−5.9 to −7.5 A at 1.35–1.38 µs, cc 300–1100). This agrees with `amplifier-recovery.md` 3.2.

Result: the motor gives only the voltage of the floating node (the winding L with the node capacitance: slow swing, overshoot above VBUS). The SOB response is the response of the B amplifier to that common-mode voltage. The gate of 4.3.6 is thus probably a function of the common-mode history (the overshoot above VBUS), not of the time. A sim model of this kind needs the floating node voltage (4.3.6) as the input of the amplifier response, not the driven edge times.

#### 4.3.8 Model study: amplifier error from the common-mode voltage (2026-11-16)

In all `id_cal` captures of 4.3.4 and 4.3.7, the active terminals have the same duty, thus the true current is approximately 0. Thus each capture gives a clean pair: the common-mode voltage x(t) = terminal / VBUS, and the amplifier error e(t). Data: 10 driven and 5 floating cases for A (SOA), 10 driven, 5 floating and 5 floating-without-motor cases for B (SOB). Driven x: the ideal square wave from the edge time. Floating x: the measured terminal (smoothed). Grid 20 ns, 0.12 µs after each driven edge not used (30 MHz ringing). Scripts: scratchpad `cm/` of the session (data.py, model.py, cv.py, joint.py, node.py), not in the repository.

Model (linear in the parameters, least squares with a roughness penalty):

```
e(t) = c + d(x(t)) + Σ_k (h_k * f_k)(t)
```

- d(x): static, piecewise linear in x (knots 0, 0.3, 0.6, 0.8, 0.9, 0.95, 0.98, 1). It is not linear: floating B at x ≈ 0.66 (no motor) gives −0.3 A, x ≈ 1 gives +2.8 A.
- f_k: the increments of x. Fast (more than 4 VBUS per µs, driven edges) and slow (a floating node), each for rise and fall. Kernels: fast −0.4 to 20 µs, slow 0 to 8 µs.
- Crossing events of the threshold θ (x leaves or enters the top region), with a kernel each (0 to 6 µs). The leave event also has a kernel times z, the state at the crossing: z = 1st-order lowpass (τ) of max(x − θ, 0) / (1 − θ).

Leave-one-cc-out cross-validation against the scope (rms, A):

| Variant | A driven | A floating | B driven | B floating |
|---|---|---|---|---|
| One rise and one fall kernel (the current model, continuous) | — | — | — | 1.3 (in sample) |
| Fast / slow kernels | 0.8 | 2.0 | 0.7 | 1.8 |
| + level bins of the slow increments | 0.8 | 2.2 | 0.8 | 1.6 |
| Fast / slow + crossing (θ 0.95 A, 0.97 B, τ 5 µs) | 0.54 | 0.91 | 0.34 | 1.00 |
| Same, joint fit with the driven ADC table (amp_cal16, every 8 cc) | 0.54 | 0.91 | 0.34 | 1.00 |

- Joint fit, ADC hold residual at cc 150..1050: A 2 / 14 mA, B 1 / 3 mA (sample 0 / 1). The current edge kernels (4.3.2): A 3.6 / 28 mA, B 1.6 / 3.6 mA. Without the ADC rows, the scope-only fit has 0.2–0.6 A at the holds. Thus the ADC table is necessary, and it does not make the scope fit worse.
- The crossing explains the gate of 4.3.6 without a time constant: the dip of a floating fall comes approx. 1.45 µs after the node leaves the top region (driven: 1.35 µs after the edge). Its size comes from z (how far and how long x was above θ). At cc 300 and 625 the floating node does not enter the region, thus there is no dip.

Open item (first result): the model needs the floating node voltage near the top. The linear node filter (4.3.6) and a node with nonlinear Coss (C(v) of 2 FETs, fit: no improvement, A m → 0) both go to approx. VBUS at cc ≥ 625. The scope range (±20 V, 0.16 V per LSB) is not good enough for these levels.

Second capture, with resolution enhancement (B floating against B driven at the same cc, motor connected, 2026-11-16). A moving average of 64 samples (3 bits, 0.26 µs) gives the plateau. The noise (approx. 0.08 V) dithers the 8-bit steps. The driven B high level also changes with cc (15.30 V at cc 300, 15.00 V at cc 1100, probe or scope settling). Thus the table compares each floating level with the driven level at the same cc.

| cc | th (µs) | floating − driven, end of high (V) | peak − driven (V) | SOB dip (A) | dip time after the fall (µs) |
|---|---|---|---|---|---|
| 300 | 4.00 | −1.70 | −1.60 | −0.7 | 2.95 |
| 625 | 8.33 | −0.39 | −0.34 | −1.4 | 2.37 |
| 650 | 8.67 | −0.34 | −0.31 | −2.0 | 2.10 |
| 700 | 9.33 | −0.23 | −0.18 | −3.4 | 2.02 |
| 750 | 10.00 | −0.17 | −0.16 | −4.7 | 1.89 |
| 800 | 10.67 | −0.16 | −0.13 | −6.0 | 1.88 |
| 850 | 11.33 | −0.15 | −0.02 | −7.4 | 1.87 |
| 900 | 12.00 | −0.07 | +0.16 | −9.0 | 1.83 |
| 1100 | 14.67 | +0.02 | +0.60 | −14.2 | 1.83 |

- The dip is linear in the high time: dip = −2.04 A/µs × (th − 7.68 µs), residual ≤ 0.19 A at cc 625..1100. There is no step at a threshold level.
- The level does not explain the dip. From cc 750 to cc 850 the gap to the driven level changes by only 0.02 V, but the dip increases from −4.7 A to −7.4 A.
- The gap decreases approx. exponentially with th (τ ≈ 2.4 µs) and goes to 0 at cc ≈ 1000. The peak above the driven level (overshoot) starts at cc ≈ 850.
- Result: a state from the time (th − t0, t0 ≈ 7.7 µs) is a better predictor than a state from the level (z, θ). The gate of 4.3.6 is already of this type (A: t0 8.5 µs). The 4.3.6 estimate for B (t0 8.5 µs, ts ≈ 13 µs) is almost linear in this range. The measured start (7.7 µs) is 0.8 µs earlier than that t0. Thus the sim does not need the exact plateau level for the dip, and the blocker is removed for the dip size. The crossing model of this section is not changed. A time state in place of z is not fit yet.

Fit of a time state (B, 2026-11-16). The data set now has 10 cc values (the new captures at cc 650–850 added, driven and floating). The new feature is a leave-event kernel times s = max(dwell − t0, 0). dwell is the time since x last rose above 0.5. The feature is only for slow (floating) leave events, because with driven falls it makes the driven fit worse (0.30 → 0.48 A). The test has two inputs for floating x: the measured TB, and the sim node model of 4.3.6 (183 kHz, ζ 0.61, clamp 0.4 V) driven by the ideal duty. The second input is the case of the sim.

Leave-one-cc-out cross-validation, B floating (rms, A):

| Input x | State | all 10 cc | cc 100 | cc 300 | cc 625–1100 | cc 1100 | B driven |
|---|---|---|---|---|---|---|---|
| measured | z | 0.67 | 0.67 | 0.88 | 0.64 | 1.40 | 0.30 |
| measured | z + time (t0 6, 7.7 µs) | 0.63 | 0.65 | 0.86 | 0.59 | 1.30 | 0.30 |
| sim node | z | 1.03 | 1.83 | 0.93 | 0.89 | 1.74 | 0.41 |
| sim node | z + time (t0 6, 7.7 µs) | 0.98 | 2.54 | 1.34 | 0.42 | 0.59 | 0.49 |
| sim node | time only (all leave events) | 1.06 | 2.60 | 1.34 | 0.59 | 0.89 | 0.63 |

- With the measured node, the time state adds little. z already has the dwell information.
- With the sim node, the time state halves the error at cc 625–1100 (0.89 → 0.42 A). Thus at the top, the time state removes the need for the exact plateau level.
- At cc 100 and 300 the sim node is worse, and the time state does not help (s = 0 for th < t0). The cause is the node model at low duty: the node peak is 10.5 V in the sim and 12.5 V measured at cc 100, and 15.6 V in the sim and 13.7 V measured at cc 300. At cc 300 the sim node crosses θ, but the measured node does not. Thus the next blocker for the sim is the node model at low duty, not the plateau.
- Scripts: scratchpad `cm/` (model.py option cross.t0 / cross.slow, data.py env NODE=1 and the extra cc values, cv.py), not in the repository.

Node model candidates (B floating, 10 cc, 2026-11-16). The input of each node model is the ideal A/C duty. The measured high time of a driven terminal agrees with the ideal value within 40 ns, thus the input is correct.

- Bias leg (a resistance to the 10 V level of the no-motor capture): ruled out. The mean node voltage is equal to duty × VBUS within 0.17 V at all cc, and the free linear kernel below includes a constant.
- Any linear model (this includes the lossy winding L1 + (L2 ‖ Rp) and a ladder): ruled out. A free linear kernel (0..20 µs + constant, least squares) has the same errors as the 2nd-order model: cc 100 peak −2.1 V, cc 300 peak +1.0 V. On cc 625–850 only (no diode clamping), the error also increases with the duty (0.23 → 0.60 V rms). Thus the node is also nonlinear in the middle range.
- The traces show "swing, then hold": at cc 300 the rise is almost a straight line (approx. 10 V/µs), then it stops suddenly at 13.4 V and stays flat. After a fall, the node holds at 0.6 V (cc 625) to 1.1 V (cc 900). The rise from rest is faster at cc 100 and 300 than at cc 625 from almost the same start voltage. The diodes clamp only at the ends (−0.64 V for approx. 6 µs at cc 100, 15.6 V at cc 900 and 1100).

| Node model | Node fit cost (weighted mean square, V²) | CM CV, B floating (A) | cc 100 | cc 300 | cc 625–1100 | B driven |
|---|---|---|---|---|---|---|
| Linear 2nd order (4.3.6) | 0.79 | 0.98 | 2.54 | 1.34 | 0.42 | 0.49 |
| Nonlinear Coss (scratchpad `cm/nodenl.py`) | 0.63 | 0.52 | 0.88 | 0.93 | 0.36 | 0.46 |
| Linear + play element (hysteresis, `cm/nodeplay.py`) | 0.51 | 0.53 | 0.83 | 1.09 | 0.35 | 0.45 |
| (measured node, for comparison) | — | 0.63 | 0.65 | 0.86 | 0.59 | 0.30 |

CM model: z + time state (t0 6, 7.7 µs, slow leave events only), leave-one-cc-out.

- Coss model: C(v) = kc + (1 − kc) · (c(VBUS − v) + c(v)) / (2 c(VBUS/2)), c(vds) = (1 + vds / vj)^−m. Series R, L from the duty input, diode clamps at −vd_lo and VBUS + vd_hi. The fit has a flat minimum (4 start values give different parameters at cost 0.631–0.633). A physical set: f0 218.8 kHz (at VBUS/2), ζ 0.728, vj 0.553 V, m 0.771, vd_lo 0.69 V, vd_hi 0.05 V, kc 0.446. C(v) / C(VBUS/2) = 2.8 at 0 V and at VBUS, 1.6 at 1 V from a rail.
- Play model: the linear 2nd-order node, then a play element (width w, relaxation τ_r), then the diode clamps. Fit: f0 191 kHz, ζ 0.624, w 1.14 V, τ_r 4.99 µs, vd_lo 0.08 V, vd_hi 0.05 V (at the bound). The clamp drops are not the body diode drop (approx. 0.7 V). The element is phenomenological (the cause can be hysteresis of the motor core at small currents).
- Node rms per cc (V):

| cc | 100 | 300 | 625 | 650 | 700 | 750 | 800 | 850 | 900 | 1100 |
|---|---|---|---|---|---|---|---|---|---|---|
| Linear | 0.70 | 0.85 | 0.68 | 0.66 | 0.67 | 0.69 | 0.78 | 0.81 | 0.87 | 0.68 |
| Coss | 1.03 | 0.69 | 0.50 | 0.50 | 0.52 | 0.56 | 0.65 | 0.69 | 0.76 | 0.95 |
| Play | 0.87 | 0.72 | 0.39 | 0.39 | 0.42 | 0.49 | 0.60 | 0.66 | 0.75 | 0.81 |

- Result: the play model fits the node better than the Coss model at 9 of 10 cc (the Coss model is better only at cc 300, by 0.03 V). At cc 100 and 1100, both are worse than the linear node. On the CM error, the two models give the same result (0.53 and 0.52 A). Coss is better at cc 300 (0.93 against 1.09 A), play is better at cc 100 and 1100. Both halve the CM error against the linear node.
- Recommendation for the sim (replaced below by the off-FET conduction model): the play model. It has the better node fit, the same CM result, fewer parameters (6 against 7), and a smaller change of `_node_out` (one state and a comparison, no C(v) in each substep). The Coss model is physical, but its fit has a flat minimum, and the cost-best set (m 1.77) is not a physical set. The peaks at cc 100 (Coss −2.4 V, play −2.3 V) and cc 300 (+1.3 V, +1.1 V) are still not correct with any of the candidates.

Residual of the CM model with the sim nodes (2026-11-16). With the sim nodes, 83–93 % of the squared CM error is in the fall (with the measured node: fall 35 %, rise 26 %, high 35 %). The cause is the hard threshold θ = 0.97 VB (14.7 V) of the crossing events and of z. Near the top, the node is between 13.4 and 15.2 V, thus a node error of 0.3–1.5 V moves a crossing by µs or adds a crossing. At cc 625, the sim nodes cross θ at 9.4–10.1 µs and the measured node at 14.4 µs (bump of +0.3…0.5 A approx. 3 µs after the crossing). At cc 300, the measured node stays at 13.4 V (no crossing), and all sim nodes get to 15 V (leave-event dip, −3…−6 A error in the fall). Errors also with the measured node: a dip of approx. −1 A at the end of the rise (cc 625, 900), the slow rise of the error at cc 300 (x below θ), and −1.4…−2.7 A in the fall at cc 300 and 625.

Test of a soft threshold (option cross.soft = w: softplus ramp for z, and the increments of a sigmoid ((x − θ) / w) in place of the crossing impulses). CM CV, B floating (A):

| Node input | Hard | w 0.01 | w 0.02 | w 0.04 | θ 0.95, w 0.02 | θ 0.93, w 0.03 | θ 0.90, w 0.04 |
|---|---|---|---|---|---|---|---|
| Measured | 0.63 | 0.50 | 0.54 | 0.55 | 0.52 | 0.59 | 0.86 |
| Linear | 0.99 | 0.87 | 0.90 | 0.91 | 0.94 | 1.11 | 1.72 |
| Coss | 0.52 | 0.63 | 0.83 | 0.89 | 0.86 | 0.97 | 1.37 |
| Play | 0.53 | 0.90 | 1.35 | 1.43 | 1.12 | 1.15 | 1.41 |

- With the measured node, w 0.01 decreases the error (0.63 → 0.50 A, cc 1100: 1.30 → 0.72 A).
- With the sim nodes, w 0.01 decreases the error at cc 625–1100 (play cc 900: 0.41 → 0.25 A, cc 1100: 0.41 → 0.27 A), but cc 100 becomes much worse (play 0.83 → 2.59 A, Coss 0.88 → 1.54 A). At cc 100 the node stays below 10.2 V, thus the soft terms are zero there. The error (up to 12 A in the fall) comes from the other kernels. A possible cause (not checked): in the fit without cc 100, each floating fall of the sim nodes starts at the top (also cc 300), thus the fit possibly cannot separate the slow-fall kernel from the leave-top terms. With w ≥ 0.02, cc 625–1100 also become worse (up to 1.7 A).
- The driven B error decreases with each soft variant (sim nodes 0.45–0.49 → 0.33–0.42 A).
- Result: the soft threshold does not replace the hard threshold for the sim nodes. The hard threshold stays.

Node voltage only: off-FET conduction model (B floating, 10 cc, 2026-11-16). The amplifier is not part of this study.

Swing features of the scope node (40 ns steps):

- Each swing has an almost constant slope in the middle (constant current into the node C). Then it stops in 0.2–0.5 µs and holds flat, with a slow creep and no ringing.
- The swing slope depends on the duty. Rise: 11.2 V/µs (cc 100) to 7.25 V/µs (cc 1100). Fall: 7.3 to 11.5 V/µs. The sum of the rise and fall slopes is 18.4–18.7 V/µs at all cc. All earlier node models have a constant slope (8.6–9.8 V/µs).
- The stop level also depends on the duty. Rise: 13.4 V (cc 300), 14.3 V (cc 625), 15.3 V (cc 900), 15.6 V (cc 1100). Fall: −0.6 V (cc 100) to 1.75 V (cc 1100). All earlier node models have a constant stop level.
- Flux view (ψ = ∫ (u − v) dt over whole periods): in a hold below VBUS (cc 300: 13.4 V for 2 µs), the windings have 1.75 V, thus ψ increases and the winding current increases. The node does not move, thus this current flows in another path at the node.
- Thus the node needs (a) a winding current with a memory longer than one swing (the duty dependence), and (b) a current path at the node that takes the winding current in the holds.

Model (scratchpad `cm/nodemil2.c`, `cm/nodemil2.py`): winding L with loss a, node C, body diode clamps, and the 2 off FETs of the B half bridge conduct. Each gate has an AC part (Miller coupling to the node) and a DC part:

- y' = ω0² (u − v) − a y (y = i_L / C), v' = y − B gl² + kh B gh² (each term only for a gate value > 0).
- gl' = v' − (gl − κ (v − VrL)) / τ (low side), gh' = −v' − (gh − κ (VrH − v)) / τ (high side).
- Fit (Nelder-Mead, 4 starts, all at the same minimum): f0 189 kHz, a 0.087 /µs (τ_L 11.5 µs), κ 0.49, B 0.35 V/µs per V², kh 1.24, τ 18.8 µs, VrL 9.47 V, VrH 4.06 V, diode drops 0.25 V (low) and 0.13 V (high). The values of b and k in the files are scaled versions of B (b · kac² = B). The steady state was checked with 300 periods before the window (same cost).

| Node model | Node fit cost (V²) | cc 100 | cc 300 | cc 625 | cc 700 | cc 800 | cc 900 | cc 1100 |
|---|---|---|---|---|---|---|---|---|
| Play (before) | 0.51 | 0.87 | 0.72 | 0.39 | 0.42 | 0.60 | 0.75 | 0.81 |
| Off-FET conduction | 0.131 | 0.44 | 0.33 | 0.28 | 0.25 | 0.30 | 0.35 | 0.45 |

(rms in V per cc. The other cc values: 650 0.28, 750 0.25, 850 0.32.)

- The model gives the duty dependence: rise stop level 13.1 V (cc 300) to 15.3 V (cc 1100), the rise slope decreases and the fall slope increases with the duty.
- Errors: the swing slopes are approx. 2–2.5 V/µs too high at all cc. The cc 100 peak is 1.1 V too low. The fall stop level at cc 1100 is 0.8 V too high (2.5 V against 1.75 V).
- Interpretation (not checked on the board): with the half bridge off, the driver does not hold the gates hard, thus the node swing couples into the gates (Miller), and a leakage from the drain sets the DC part. The fit cannot give the gate voltages in V, because only the product B = b · kac² is known (the gate scale kac is free). The DC terms start the conduction of the low side above VrL = 9.47 V and of the high side below VrH = 4.06 V, thus VBUS − VrH = 11.1 V and VrL = 9.5 V are of a similar size. The current in the FETs is a real current in the B shunt (mA, below the noise of the shunt). Without the motor, the node stays at approx. 10 V. This is near VrL, but the model was not fit to the no-motor data.
- CM model (SOB) with this node as input: see the comparison below.

Comparison of the node models (2026-11-16). All models in C (scratchpad `cm/nodecp.c`, `cm/nodecv.py`, `cm/atest.py`), 30 periods before the window, each model refit (Nelder-Mead from the earlier fit).

| Node model | Parameters | Node rms, B, in fit (V) | Node rms, B, leave-one-cc-out (V) | Node rms, floating A, no refit (V) | CM CV, B floating, hard / soft (A) |
|---|---|---|---|---|---|
| Linear 2nd order (refit: 178 kHz, ζ 0.62) | 4 | 0.69 | 0.69 | 0.87 | 0.99 / 0.86 (old parameters) |
| Nonlinear Coss | 7 | 0.71 | 0.73 | 0.97 | 0.52 / 0.63 |
| Linear + play | 6 | 0.63 | 0.65 | 0.87 | 0.53 / 0.90 |
| Off-FET conduction | 10 (+1 scale) | 0.33 | 0.35 | 0.61 | 0.56 / 0.54 |
| (measured node) | — | — | — | — | 0.63 / 0.50 |

- Floating A test: the 5 captures of 4.3.4 (set a), input the ideal B square wave. A has one winding to the driven terminals (L instead of L / 2), thus f0 / √2 and all other parameters from the B fit. TA scaled by 15.15 / 15.45 (probe). Per cc (100, 300, 625, 900, 1100), off-FET: 0.63, 0.58, 0.57, 0.66, 0.62 V. The other models: 0.63–1.17 V. The off-FET model is the best at each cc.
- The off-FET model is the best node model on B at each cc, also in the leave-one-cc-out test (0.25–0.51 V). The CV increases the rms only by 0.02 V, thus the extra parameters do not overfit.
- With the off-FET node as input, the CM model gives approximately the result of the measured node (hard 0.56 against 0.63 A, soft 0.54 against 0.50 A). The soft threshold does not fail at cc 100 with this node (0.78 A), as with the measured node. Coss and play give a lower CM error with the hard threshold (0.52, 0.53 A), but with a node that is less correct. Thus the CM model, not the node, limits the SOB error now.
- Recommendation for the sim node (`_node_out`): the off-FET conduction model (see the extensions below).

Extensions of the off-FET model for the swing shape (2026-11-16). With the off-FET model, the swings are S-shaped (as an LC): at cc 300 and 625 the rise is up to 1.2 V early in the middle and rounded at the stop (−0.6 V), and the fall is up to 1.2 V late in the middle. The scope swings have a constant slope and a sharp stop. Scripts: scratchpad `cm/nodemil3.c` … `nodemil6.c`, `fit3.py` … `fit6.py`, `need.py`.

| Variant | Node fit cost (V²) | Node rms B, in fit / leave-one-cc-out (V) | Swing rms (V) | Floating A, no refit (V) |
|---|---|---|---|---|
| Off-FET (above) | 0.131 | 0.33 / 0.35 | 0.56 | 0.61 |
| + direct Miller term (gate += cv · v') | 0.131 | — | — | — |
| + free conduction exponent (fit 2.6) | 0.127 | — | — | — |
| + eddy loss (R parallel to the winding) | 0.108 | 0.30 / 0.32 | — | 0.56 |
| + eddy loss + MOSFET law (exponential below the threshold) | 0.107 | — | — | — |
| + eddy loss + RC branch from the node | 0.075 | 0.25 / 0.28 | 0.38 | 0.46 |

Swing rms: the error 1.0–2.4 µs after the rise edge and 0.4–2.2 µs after the fall edge, all 10 cc. For the floating A test, f0 / √2 and the eddy conductance / 2 (one winding).

- The fit sets the direct Miller term to 0. The exponential law does not make the stop sharper.
- Needed node current (`need.py`): the winding model (L, eddy loss) driven by the measured node gives the current that the node must sink. During a swing it is approximately linear in v, with an offset that moves with the duty, thus a resistance to a level near the mean node voltage. This is the RC branch. In the hold at the top it is 13 V/µs · C at cc 300 (the FET part).
- RC variant, refit: f0 179 kHz, a 0.21 /µs, eddy g = 1 / (Rp C) 0.14 /µs, RC branch 1 / (R C) 0.79 /µs with τ 2.4 µs (thus the branch capacitance is approx. 1.9 × the node C), gate τ 18.5 µs, VrL 15.5 V, VrH −0.45 V (thus the DC gate parts are almost off, and the FETs conduct from the Miller part), kh 1.07, diode drops 0.51 V and 0.34 V. Per cc (leave-one-cc-out): 0.42, 0.36, 0.25, 0.24, 0.20, 0.19, 0.23, 0.26, 0.28, 0.31 V.
- The rise stop is now approximately correct (cc 300: −0.1…+0.2 V after 1.8 µs). The middle of the fall is still 0.5–0.9 V late at cc 300, 625 and 1100.
- CM CV (SOB) with the RC node: hard 0.87 A (cc 1100: 2.36 A, a θ crossing problem), soft 0.47 A (the lowest of all node inputs, measured node 0.50 A).
- The physical cause of the RC branch is not known. The eddy loss and the RC branch are linear parts, but the model as a whole is not linear (FET conduction).

Plateau below VBUS at short pulses: the swing size (scope, 40 ns steps, scratchpad `cm/swing.py`). Each swing stops after an almost fixed change of the node voltage, measured from its start level:

| cc | Rise: hold before (µs) | Rise: start → stop (V) | Rise size (V) | Fall: hold before (µs) | Fall size (V) |
|---|---|---|---|---|---|
| 100 | 12.6 | −0.13 → 12.29 | 12.42 (pulse ends first) | 0.09 | 12.95 (diode at −0.6 V) |
| 300 | 10.1 | −0.13 → 13.37 | 13.50 | 2.4 | 13.70 |
| 625 | 6.2 | 0.20 → 14.31 | 14.11 | 6.2 | 14.02 |
| 700 | 5.3 | 0.37 → 14.49 | 14.12 | 7.1 | 14.08 |
| 800 | 4.1 | 0.67 → 14.79 | 14.12 | 8.3 | 13.89 |
| 900 | 2.9 | 0.85 → 15.12 | 14.27 (at VBUS) | 9.4 | 13.78 |
| 1100 | 0.4 | 1.64 → 15.57 | 13.94 (diode) | 11.8 | 13.21 |

- The swing size is 14.0–14.1 V for holds of 4–7 µs before the swing, in both directions. After a longer hold it is smaller: 13.8 V (9 µs), 13.5 V (10 µs), 13.2 V (12 µs).
- Thus the plateau level is the start level plus approx. 14 V. At cc 300 the rise starts at the bottom (−0.1 V), thus it stops at 13.4 V, 1.75 V below VBUS. At cc 625–850 the previous fall stopped 0.2–0.7 V above 0 V (also after approx. 14 V), thus the rise stops at 14.3–14.8 V. At cc ≥ 900 the stop is at VBUS or at the diode.
- At cc 100 the pulse (1.33 µs) is shorter than a swing (1.5 µs). There is no plateau: the node turns at 12.3–12.5 V.
- No node model has a fixed swing size. The models stop the swing where the winding current and the FET current are equal, thus the stop level depends on the current and not on the start level.
- Possible causes (not checked): (a) Miller charge in the gate of the off FET that stops the swing (the charge is Cgd · Δv, thus a fixed Δv to the threshold, and the gate relaxes in the hold). A direct model of (a) (gate relaxes to 0, threshold, stiff conduction, scratchpad `cm/nodemil7.c`) did not fit: cost 0.39, against 0.075 for the RC variant. The hold needs a long gate memory (small creep), but the swing size changes in 6–12 µs. (b) A capacitor of the gate driver (for example a bootstrap capacitor) that discharges into a clamp, with a charge that depends on the hold time.
- A board measurement can separate the causes: the gate voltages of the B FETs (gate to source) with the scope during the floating swings. This measurement is not done (decision: no gate measurement).
- TMC6200 datasheet (rev 1.08, all pages): no clue to a fixed swing size. With the bridge off, the driver holds the gates off at approx. 1 Ω (LS to GND, HS to BM, Fig 3.5, p.36). The short monitors on BM are off while the FET is off (Fig 7.1, p.33). The datasheet gives no input impedance, bias current or clamp for BM, Cx or xSENSE. No internal level is near 14 V (12VOUT 11.5 V, VCP − VS approx. 10.5 V, p.37).
- Board at node B (driver PCB): OB has the shunt R10 5 mΩ to SHB, R45 10R to U6.41 (sense input), and R16 120K to the divider R17 5K1 / D7 3.3 V. At 14 V the divider takes approx. 0.11 mA. SHB has R43 0R to U6.42 (V) and the bootstrap capacitor C29 1u between V and CV (U6.44). The charge pump is normal (C22 22n CPO–CPI, C26 100n VCP–VS, C27 220n on VCP).
- Cause (b) is not probable. A bootstrap clamp (CV = V + Vboot reaches VCP, approx. 25.6 V, thus V stops at VCP − Vboot) can give a level near 14 V. But it acts only on the rise, and the swing size is the same in both directions. Also a 1 µF capacitor needs approx. 60 mA average to move 1 V in one period, thus it cannot give the change with the hold time.
- Remaining causes, all outside the driver data: (c) the motor core (hysteresis and eddy currents, symmetric, with a memory that decays in the hold). (d) The sense amplifier input at U6.41 as a load (impedance not in the datasheet). (e) A linear mode with a slow memory that the RC variant does not have fully (the step is always VBUS, thus the data cannot yet show if the swing size is fixed or scales with the step).
- Tests without a gate probe: (1) captures at a different VBUS (for example 10 V and 20 V). A linear cause (e) scales the swing with VBUS (approx. 0.92 · VBUS). A threshold cause keeps a fixed distance to VBUS. (2) Captures with `GCONF.amplifier_off` = 1 against 0, for (d). The datasheet does not say if the input impedance changes when the amplifier is off. (3) Captures with a different motor or two discrete inductors of a similar L at A–B and B–C, for (c).

#### 4.3.9 Floating B: tests of the swing stop at other VBUS and with the amplifiers off (2026-11-17)

Setup as in 4.3.7 (17HS16, `id_cal <cc> <cc> 100 10 <cc> 1`, channel D on terminal B, trigger on the B fall at VBUS / 2). Channel D has an offset (range −10 to +30 V). Data: `notes/scope/float-b-vbus-2026-11-17.npz` (keys `v13_*`, `v20_*`, driven B `d13/d15/d20_cc625_*`) and `notes/scope/float-b-ampoff-2026-11-17.npz`. Repeatability: a new capture at 15 V, cc 625, against the capture of 4.3.7: 0.10 V rms.

Test 1, VBUS (`pd_req`): 13.20 V (PPS), 15.15 V, 20.03 V (fixed). VDD stays at 10.24–10.26 V, thus the gate supply and VSA do not change. The swing detector of 4.3.8 has slope limits that scale with VBUS, thus a linear node gives the same swing / VBUS at all voltages.

| VBUS | Driven swing (probe, cc 625) | Floating swing (cc 625, mean of rise and fall) | Deficit | Swing / VBUS |
|---|---|---|---|---|
| 13.20 V | 13.39 V | 11.88 V | 1.52 V | 0.900 |
| 15.15 V | 15.44 V | 14.06 V | 1.38 V | 0.928 |
| 20.03 V | 20.60 V | 19.40 V | 1.20 V | 0.968 |

- The deficit is the driven swing minus the floating swing. Both come from the same probe in the same session.
- A linear node (cause (e) of 4.3.8) gives a deficit of approx. 2.3 V at 20 V. The deficit decreases to 1.20 V. Thus cause (e) is rejected.
- The stop is at an approx. fixed distance from the rail that the node moves to (high plateau 0.3–0.6 V below the driven high, low plateau approx. 0.5 V above the driven low, cc 625). The distance decreases a little at a higher VBUS.
- With VBUS normalized, the middle of each swing is faster at 20 V than at 15 V (cc 625 at 9.0 µs: 0.872 against 0.819 of VBUS). A linear node has the same normalized shape at all VBUS.
- The other cc values show the same trend (all cc in the npz, scratchpad `cm/vswing.py`).
- The rc node model of 4.3.8 (fit at 15.15 V, no refit, scratchpad `cm/vpred.py`): rms 0.24–0.31 V at 15 V, 0.48–0.80 V at 13 V, 2.2–3.2 V at 20 V. At 20 V the model stops at 14.5–16.3 V (board 18.6–20.2 V). At 13 V it goes to the clamp (board 0.6 V below). Cause: the conduction levels VrL and VrH of the model are fixed absolute voltages. The board stop moves with VBUS.

Test 2, amplifiers off (`amp_off 1`, GCONF.amplifier_off = 1), 15.15 V:

- With the amplifiers off, the ADC reads a false current (output approx. 1.43 V against a zero of approx. 1.97 V). The loop overcurrent check then stops `id_cal` (8.01 A, limit 8.0 A). Thus the test sequence was: `drv_dis`, `amp_off 1`, `state zero_cal`, `drv_en`, captures. After the test: `drv_dis`, `amp_off 0`, `state zero_cal`, `drv_en`. With the amplifiers off, the firmware overcurrent check has no real current. The TMC6200 short detection stays on.
- Floating B with the amplifiers off minus the capture of 4.3.7: rms 0.08–0.14 V (cc 100, 300, 625, 900, 1100), mean less than 0.03 V. This is the repeatability level. The swing sizes agree within 0.15 V at all cc. Thus the amplifier input (cause (d)) does not change the swing.
- The idle node (driver on, no switching) changes: 7.77 V with the amplifiers off, 9.84 V with the amplifiers on. Thus the amplifier input has a small DC current that sets the idle level, but this current is too small for the µs dynamics.

Result:

- Causes (d) and (e) of 4.3.8 are rejected. Cause (b) was not probable (4.3.8). The swing stops at an approx. fixed distance from the rail that it moves to, thus the stop is a property of the destination side, not of an absolute voltage.
- Possible causes with this property (not checked): the output capacitance of the FET at the destination rail (its Vds goes to 0 at the end of the swing, and Coss is large at a low Vds), or the conduction of that FET or its body diode near Vds = 0. (c) the motor core is not rejected, but it gives no reason for a stop near a rail.
- Firmware: the console command `amp_off 0|1` (RAM only, the driver must be off) is for this test.

#### 4.3.10 Floating B at the duty extremes, and a rail-referenced node model (2026-11-17)

Captures at 15.15 V as in 4.3.9: cc 25, 50, 75, 150, 200, 1000, 1150, 1175, 1200 and 1225. Data: `notes/scope/float-b-duty-2026-11-17.npz`. At cc 25 and 50 the node does not reach the trigger level, thus the time 0 of these captures is not the B fall.

Edge times: the old edge finder (largest SOA + SOC spike near the trigger) took the rise edge at 20 V, cc 100, and it fails on the untriggered captures. The new finder (scratchpad `cm/edges2.py`) takes the strongest spikes (at least 0.25 µs apart) and uses the pairs that are th apart (mod T): the later spike of a pair is the fall. At th near T / 2 the node slope after the edge decides. It agrees with the old finder within 0.01 µs on all triggered captures.

Duty extremes (15.15 V):

| cc | th (µs) | Node peak or low | Next fall or rise ends at |
|---|---|---|---|
| 25 | 0.33 | 2.8 V | −0.5 V |
| 50 | 0.67 | 6.5 V | −0.5 V |
| 75 | 1.00 | 9.9 V | −0.6 V |
| 150 | 2.00 | 12.9 V | −0.6 V |
| 200 | 2.67 | 13.0–13.1 V | −0.4 V |
| 1000 | 13.33 (low 3.33) | 1.1–1.5 V | 15.4 V |
| 1150 | 15.33 (low 1.33) | 3.6 V | 15.55 V |
| 1175 | 15.67 (low 1.00) | 6.5 V | 15.4–15.5 V |
| 1200 | 16.00 (low 0.67) | 9.1 V | 14.9 V (no clear stop) |
| 1225 | 16.33 (low 0.33) | 11.8 V | 14.9 V (no clear stop) |

- A short pulse does not reach the plateau of 4.3.8. The node continues for approx. 0.4 µs after the edge and then turns.
- After a short high pulse, the fall goes to the low diode level (−0.4 to −0.6 V, 0.1–0.4 V below the driven low). After a short low pulse, the rise goes to the high diode level (0.2–0.4 V above the driven high). After a long hold, the fall stops 0.3–0.6 V before the rail (4.3.9). Thus the stop distance depends on the time since the last stop, as in 4.3.8.
- The mean node level is duty × VBUS − 0.1 to 0.2 V at all cc.

Model comparison. All models use the same input: the A/C square wave between the driven low and high that the probe measured (13.20 V: −0.207 / 13.185 V, 15.15 V: −0.271 / 15.167 V, 20.03 V: −0.354 / 20.245 V). rms over each capture, mean of 10 cc (cc 100–1100) per set. "Extremes" is the duty set above (not in any fit). Scratchpad `cm/fitj.py`.

| Model | Fit on | 13 V | 15 V | 20 V | Extremes (15 V) |
|---|---|---|---|---|---|
| lin (2nd order) | 15 V | 0.70 | 0.71 | 0.86 | 0.54 |
| Coss (4.3.8) | 15 V | 0.69 | 0.70 | 0.97 | 0.74 |
| dry friction (new, below) | 15 V | 0.61 | 0.66 | 0.85 | 0.79 |
| rc, absolute levels (4.3.8) | 15 V | 0.54 | 0.20 | 2.84 | 0.27 |
| rc, rail-referenced | 15 V | 0.28 | 0.19 | 0.68 | 0.28 |
| rc, rail-referenced + Coss | 15 V | 0.25 | 0.17 | 0.59 | 0.27 |
| rc, rail-referenced + Coss | 13 + 15 + 20 V | 0.31 | 0.23 | 0.36 | 0.30 |
| rc, rail-referenced + Coss | each set alone | 0.16 | 0.17 | 0.21 | — |

- Dry friction: y' = ω0² (u − v − Vc tanh(y / ys)) − a y, v' = y. A constant opposing voltage gives a stop at a fixed distance from u and a faster normalized middle at a higher VBUS. Alone it does not give the swing shape (cost 0.465 V² against 0.51 for lin). It is not used further.
- rc, rail-referenced: the model of 4.3.8 (nodemil6) with VrL = driven high + dL and VrH = driven low + dH. The fit at 15.15 V already had VrL = 15.38 V (VBUS + 0.23 V) and VrH = −0.35 V: the static conduction acts near the destination rail. Only the reference was wrong. This change alone decreases the 20 V error from 2.84 to 0.69 V rms with no refit.
- + Coss: the node capacitance c(v) = kc + (1 − kc) (f(v − VL) + f(VH − v)) / (2 f(7.6 V)), f(x) = (1 + x / vj)^−m. All node currents are divided by c. The normalization is at a fixed 7.6 V, thus the capacitance in the middle of the swing decreases at a higher VBUS (scratchpad `cm/nodemil8.c`). This gives a part of the faster middle at 20 V.
- A Miller gain that scales with 1 / (rail span) (the brake depends on the swing fraction, not on the volts) is worse: joint cost 0.182 against 0.096 V².
- The fits on one set agree on most parameters (f0 157–166 kHz, kac 0.30–0.31, kdc 0.23–0.24, b 53–56, τ 18–22 µs, RC branch ts 3.0–3.4 µs). Parameters that change with VBUS (13 V → 20 V): vlo 0.76 → 0.30 V, vhi 0.40 → 0.26 V, kh 1.43 → 0.98, vj 0.28 → 0.05 V. Thus one mechanism with a VBUS dependence is still not in the model (not known).

Proposal for the sim (`_node_out`, sense mode 2): the rail-referenced off-FET model with Coss, with the joint parameters (13 + 15 + 20 V). State: v, y (winding current / C), 2 gate states gl, gh, the RC branch state vc.

- y' = ω0² (u − v) − a y
- c(v) v' = y + g (u − v) − b · s(gl)² + kh · b · s(gh)² − gr (v − vc), with s(x) = sw · softplus(x / sw)
- gl' = kac v' − (gl − kdc (v − (VH + dL))) / τ, gh' = −kac v' − (gh − kdc ((VL + dH) − v)) / τ
- vc' = (v − vc) / ts
- Clamps at VL − vlo and VH + vhi. VH and VL are the driven high and low (VBUS and 0 V in the sim).
- Parameters (joint fit, scratchpad `cm/fitj_rcc_13-15-20.json`): f0 163.5 kHz, a 0.183 /µs, kac 0.279, kdc 0.225, b 74.5, τ 15.0 µs, dL −0.098 V, dH 0.432 V, vlo 1.11 V, vhi 0.30 V, kh 0.855, g 0.286 /µs, sw 0.029, gr 0.464 /µs, ts 1.97 µs, kc 0.235, vj 2.23 V, m 0.738.
- Expected error: 0.2–0.4 V rms for VBUS 13–20 V and all duties. A table of the per-set parameters with interpolation in VBUS gives approx. 0.2 V at the 3 measured voltages, but it is not tested between them.

Not known: the physical cause of the conduction near the destination rail (FET channel or body diode near Vds = 0), and the VBUS dependence that the model does not have. The model describes the node voltage only. The amplifier error (4.3.8, CM model) uses this voltage as its input.

#### 4.3.11 Floating B: tails after short pulses at a higher resolution (2026-11-17)

Channel D (terminal B) alone, 1 ns per sample, 15.15 V. Data: `notes/scope/float-b-tails-2026-11-17.npz` (keys `full_*`: ±2 V range, `zoom_*`: ±0.5 V range with an offset; `avgN`: the driver average over N samples, `PS3000A_RATIO_MODE_AVERAGE`). Time 0 is the trigger on the node (the A/C channels are off, thus there are no edge spikes).

- Resolution: full range 0.19 V per code at 1 ns (0.159 V at 4 ns with 4 channels). The driver average gives values between codes only where the noise crosses a code. Where all samples are on one code, the average is that code (cc 25 tail: flat at 5.4, 6.1–6.4, 7.2–7.4 µs and after 10.5 µs). Thus the driver average does not remove the steps.
- Zoomed range (±0.5 V, 10 V window: −3 to +7 V for the low tails, +10 to +20 V for the high tails): 0.0475 V per code. After the input was out of the window, the zoomed trace reads high: approx. +0.5 V in the first µs, +0.05 to +0.15 V at 1–4 µs (overload recovery of the scope). cc 25 and cc 1225 stay in the window: zoomed minus full range is constant (+0.13 V and −0.07 V, sd 0.03 V).
- The 1 ns captures have an offset of approx. 0.2 V against the 4-channel captures at 4 ns. Compare shapes, not levels.
- Tail after a short high pulse (cc 25, zoomed): the node goes to approx. −0.65 V at 4 µs after the trigger, returns in approx. 3 µs, goes a little above the final level at 9–10 µs, and settles after approx. 12 µs.
- Tail after a short low pulse (cc 1200, zoomed): the node goes to approx. 0.5 V above the final level, stays there for approx. 2 µs, returns in approx. 3 µs, goes approx. 0.1 V below the final level at 9–11 µs and settles slowly.
- Console: during this work the probe UART (`/dev/cu.usbmodem14602`) stopped to take input (output continued, also after an SWD reset). The board console on `/dev/cu.usbmodem12101` took the commands.

#### 4.3.12 Amplifier model with the terminal voltage as the only input (2026-11-17)

Question: if the terminal voltage is known, can a model of the amplifier alone give SOB? The node voltage is the same with the amplifiers on and off (4.3.9). Thus the terminal voltage is a correct input for the amplifier, also for a floating terminal.

Data: all 4-channel captures with the amplifiers on, where TB (scope D) and SOB (scope B) are recorded at the same time. In all of them A and C have the same duty, thus the true B current is approx. 0 (4.3.7).

| Set | Content |
|---|---|
| f15, f13, f20 | B floating, 15.17 / 13.19 / 20.25 V, cc 100–1100 (10 cc each) |
| d15 | B driven, 15.17 V, cc 100–1100 (10 cc) |
| d13, d20 | B driven, 13.19 / 20.25 V, cc 625 |
| x15 | B floating, 15.17 V, duty extremes (cc 25–200, 1000–1225) |
| n15 | B floating, 15.17 V, no motor (node approx. constant at 10.4 V) |
| m15, m13, m20 | B floating, 15.17 / 13.19 / 20.25 V, cc 250, 275, 325, 350, 375, 400, 450, 500, 525, 550, 575, 600, 625 (added later, `notes/scope/float-b-morecc-2026-11-17.npz`, keys `v<VBUS>_cc<cc>_<channel>`, for example `v20_cc500_SOB`) |

Observations:

- Amplifiers off: SOB = approx. 1.32 V + 0.0134 · TB, with no dynamics. Thus all the dynamics of SOB come from the amplifier.
- Amplifiers on: SOB has 2 levels. At low common mode, 1.97–2.01 V. At high common mode, 1.69–1.70 V. The 2 levels are the same at 13.2, 15.2 and 20.0 V.
- The change to the high level comes 1.8 µs after the node rises (TB crosses VBUS − 3 V), with a small bump (+0.07 V) just before. The delay is the same for floating and driven B, at all 3 VBUS values and at all cc (1.72–1.84 µs). It is also the same when the node stops 0.3–1.5 V below VBUS. At cc 300 (node peak 0.88–0.90 · VBUS) the change is slower and only partial.
- At the fall: a short dip (SOB down) while TB falls, then an overshoot (SOB up) that settles in approx. 2–3 µs. The overshoot increases with the time and the level of the node near VBUS: +0.12 V at cc 625, +1.4 V at cc 1100 (node 0.44 V above VBUS for approx. 11 µs).

Model (linear least squares on nonlinear features of TB, script scratchpad `am/fit.py`, not in the repository). Output e = 10 · (1.97 V − SOB) in A. x = TB / VBUS.

- Static: constant plus a piecewise linear function of x (knots 0, 0.1, 0.3, 0.6, 0.8, 0.9, 0.95, 1).
- Slope kernels: increments of x, fast (more than 40 V/µs) and slow, rise and fall, each with a kernel of −0.2 to 4 µs.
- Mode kernels (0 to 8 µs): the crossing events of x = 0.9 (up and down), and the up and down increments of 2 soft levels (sigmoid of (x − 0.7) / 0.04 and (x − 0.8) / 0.04).
- Charge state: q = leaky integral (τ 5 µs) of exp((x − 1) · 15.17 V / 0.5 V). The down crossing of x = 0.9, times q, has a kernel of 0 to 6 µs.
- Fit: grid 20 ns, TB smoothed over 60 ns, no weight for 0.12 µs after a driven edge (ringing). Roughness penalty on the kernels.

Results (rms in A; 0.1 A = 10 mV at SOB; the measurement noise is approx. 0.03 A):

| Set | Fit on 15 V only, f13/f20/x15 not in the fit | Fit on all sets | Leave one cc out (all sets) |
|---|---|---|---|
| f15 | 0.21 | 0.22 | 0.39 |
| d15 | 0.17 | 0.24 | 0.27 |
| f13 | 0.32 | 0.27 | 0.35 |
| f20 | 0.38 | 0.35 | 0.47 |
| d13 / d20 | 0.19 / 0.27 | 0.20 / 0.26 | 0.22 / 0.29 |
| x15 | 0.60 | 0.28 | 0.40 |
| n15 | 0.10 | 0.14 | 0.18 |

- Leave one cc out, per cc: cc 625–900 0.1–0.45 A at all VBUS. The worst cases are cc 300 floating (0.75–1.3 A, the only partial mode change in the data) and cc 1100 / 1225 (0.5–0.9 A, the size of the large overshoot).
- Relative against absolute: thresholds and slopes in x = TB / VBUS give a better result than thresholds in volts (13 and 20 V without a refit: absolute 0.52–1.01 A, relative 0.32–0.38 A). The charge reference VBUS with a scaled vt (0.5 V at 15.17 V) is a little better at 20 V than a fixed vt.
- A dwell-time state (time since x went above 0.5, as in 4.3.8) adds nothing when the charge state is in the model. Without the charge state, the dwell-time state alone gives 0.66–0.85 A. Thus the overshoot depends on the level near VBUS over time (charge), not on the time alone.
- Comparison with 4.3.8 (driven x ideal, floating x measured, leave one cc out): driven 0.34 A, floating 0.50–1.0 A. This model: driven 0.22–0.29 A, floating 0.35–0.47 A, with 3 VBUS values and one parameter set.
- The model output is not fit in the 0.12 µs after a driven edge. There it has large spikes with no meaning. An ADC hold in this time needs a different treatment.

First result: an amplifier model with only TB and VBUS as inputs describes SOB to approx. 0.2–0.5 A rms for floating and driven B, at 13–20 V. Weak points: cc 300 (the only partial mode change in the data) and cc 625 (+1.3 A in the first µs after the fall).

Second step: more cc values (set m15) and a fall-dip feature.

- With m15 in the fit, leave one cc out at cc 300 decreases from 1.3 to 0.26 A, and at cc 625 from 0.43 to 0.20 A. But cc 450–575 have 0.45–0.5 A also in the fit. The error is in the first µs after the fall: the scope SOB has a short dip (down) while TB falls, and the model does not have it.
- The depth of this dip (SOB minimum in the fall minus the level before) depends on d = VBUS − TB before the fall, in volts. The relation is the same at 13, 15 and 20 V:

| d before the fall (V) | 0.25 | 0.4 | 0.5 | 0.8–1.5 | 3 | 6.5 |
|---|---|---|---|---|---|---|
| dip depth (V at SOB) | 0.00 | −0.14 | −0.19 | −0.30 to −0.34 | −0.13 | −0.02 |

- Thus at cc ≥ 700 (node within 0.25 V of VBUS) there is no dip, and at cc 300–625 the dip is −0.14 to −0.34 V. A dwell-time weight on the fall (time since the node rose) does not explain the dip (no improvement).
- New feature: the fall event (down crossing of x = 0.5), weighted by hat functions of d (knots 0, 0.25, 0.5, 1, 2, 4, 8 V; d from the maximum of TB in the 1.5 µs before), each with a kernel of −0.4 to 4 µs. A penalty on the 2nd difference across neighbour knots makes the dip a smooth function of d (without it, a knot with only one cc gives 1.6–3.9 A in the cross-validation).

Results with the fall-dip feature, fit on all sets (rms in A):

| Set | Fit on all sets | Leave one cc out | Leave one cc out, before |
|---|---|---|---|
| f15 | 0.13 | 0.17 | 0.39 |
| m15 | 0.15 | 0.17 | — |
| d15 | 0.22 | 0.25 | 0.27 |
| f13 | 0.20 | 0.23 | 0.35 |
| f20 | 0.28 | 0.34 | 0.47 |
| d13 / d20 | 0.17 / 0.26 | 0.19 / 0.29 | 0.22 / 0.29 |
| x15 | 0.24 | 0.39 | 0.40 |
| n15 | 0.15 | 0.19 | 0.18 |

- Fit on all sets, per cc: f15 0.09–0.18 A at all cc. m15 0.11–0.22 A. The largest remaining errors: driven cc 100 and 1100 (0.37–0.43 A), f20 cc 300 (0.42 A), x15 cc 25 and 150 (0.37–0.43 A).
- Leave one cc out, the largest: x15 cc 1225 (0.76 A), x15 cc 150 (0.64 A), f20 cc 1100 (0.60 A), f20 cc 300 (0.51 A).

Third step: the same cc values at 13.2 and 20.0 V (sets m13, m20).

- Prediction of model d without a refit: m13 0.14–0.35 A (mean 0.25 A), m20 0.23–0.70 A (mean 0.39 A, the largest at cc 250).
- The fall dip at the same d (in V) is deeper at 20 V and a little smaller at 13 V. Examples: d ≈ 0.37 V: −0.14 V at 15 V, −0.17 to −0.22 V at 20 V. d ≈ 0.48 V: −0.22 V at 13 V, −0.24 V at 15 V. A scale d · (VBUS / 15.17 V)^b aligns the 3 sets. b = 0.85 and b = 1.2 give the same result. The model uses b = 1.
- First power-supply attempt: the request for 20 V was refused ("negotiation busy"), because the 13 V PPS contract sends a new request each 5 s. The test script now checks the contract and tries again.

Results of model e (model d with b = 1, fit on all sets, rms in A):

| Set | Fit, range per cc | Leave one cc out, mean | Leave one cc out, worst cc |
|---|---|---|---|
| f15 | 0.08–0.20 | 0.19 | 0.41 (cc 1100) |
| m15 | 0.10–0.20 | 0.15 | 0.24 (cc 250) |
| d15 | 0.13–0.42 | 0.25 | 0.47 (cc 1100) |
| f13 | 0.13–0.26 | 0.24 | 0.44 (cc 100) |
| m13 | 0.11–0.29 | 0.18 | 0.33 (cc 250) |
| f20 | 0.20–0.43 | 0.31 | 0.68 (cc 1100) |
| m20 | 0.16–0.39 | 0.27 | 0.46 (cc 250) |
| d13 / d20 | 0.19 / 0.26 | 0.21 / 0.30 | — |
| x15 | 0.13–0.42 | 0.46 | 1.12 (cc 1225) |
| n15 | 0.11–0.28 | 0.21 | 0.38 (cc 100) |

- With all data in the fit, the cross-validation at 13 and 20 V improves (f20 0.34 → 0.31 A, m20 → 0.27 A, m13 → 0.18 A). The duty extremes become a little worse (x15 0.39 → 0.46 A). The largest remaining errors are the long overshoot at cc 1100–1225 (0.4–1.1 A when the cc is not in the fit).

Model structure (model e):

```
TB, VBUS -> x = TB / VBUS
  static level      : piecewise linear in x
  slope kernels     : dx/dt, fast and slow, rise and fall
  mode kernels      : soft levels x = 0.7, 0.8, crossing x = 0.9
  charge state q    : leaky integral (5 us) of exp((x - 1) * 15.17 V / 0.5 V), released at the down crossing of x = 0.9
  fall-dip kernels  : fall event (x = 0.5), weighted by d = (VBUS - TB before the fall) * VBUS / 15.17 V
sum -> e (A) -> SOB = 1.97 V - e / 10
```

Result: an amplifier model with only TB and VBUS as inputs describes SOB to 0.13–0.26 A rms per set in the fit and 0.15–0.31 A rms per set in leave-one-cc-out, for floating and driven B at 13–20 V (duty extremes: 0.28 A and 0.46 A). The open item is the size of the long overshoot at cc 1100–1225.

Fourth step: steady levels, with the transitions not counted (model f).

- Steady level error of model e: the settled low level of SOB decreases with the duty (f15: 2.008 V at duty 0.08, 1.957 V at duty 0.72; x15 cc 25: 2.031 V). The high level changes less (1.702 V at duty 0.36, 1.686 V at duty 0.98). Model e has no slow memory, thus it gives approx. 1.975 V at all duties (errors −43 to +21 mV).
- Session drift: at the same cc and VBUS, m13 and m20 read 12–23 mV lower than f13 and f20 (captured approx. 1 day earlier). The check capture m15 cc 625 (approx. 10 min before the other m15 captures) reads approx. 25 mV higher than the m15 trend. The firmware zero calibration removes such a drift on the board.
- Transitions are not counted: around the center of each transition (the largest slope in each part with |dx/dt| > 0.3 per µs), a window of ±20 % of the period (±3.3 µs) has a fit weight of 0.1 (not 0, so that the kernels stay bounded there), and the rms does not include it. With a window from the crossing of x = 0.5, short low pulses that stay above 0.5 · VBUS (x15 cc 1200, 1225) had no window. A window that adds ±20 % to the full slew covered almost the full period.
- New terms: a slow state (1st-order lowpass of x, τ 50 µs, started at the mean of x over the period) and its product with x (the duty effect on the low and the high level), and one zero offset per capture set (the session drift; f15 is the reference). τ 50 µs and 200 µs give the same result: the capture windows (approx. 90 µs with the history) cannot measure τ. Thus τ is not known.

Results outside the transition windows (rms in A, leave one cc out):

| Window | Slow state + set offsets | f15 | m15 | f13 | m13 | f20 | m20 | d15 | x15 | n15 |
|---|---|---|---|---|---|---|---|---|---|---|
| ±10 % | no | 0.10 | 0.12 | 0.13 | 0.13 | 0.13 | 0.16 | 0.18 | 0.24 | 0.13 |
| ±10 % | yes | 0.09 | 0.11 | 0.12 | 0.12 | 0.11 | 0.13 | 0.19 | 0.22 | 0.13 |
| ±20 % | no | 0.09 | 0.08 | 0.07 | 0.07 | 0.08 | 0.14 | 0.12 | 0.12 | 0.14 |
| ±20 % | yes (model f) | 0.07 | 0.07 | 0.06 | 0.06 | 0.07 | 0.07 | 0.16 | 0.11 | 0.14 |

- Model f in the fit: floating 0.03–0.09 A per cc at all VBUS (exceptions: m15 cc 625 0.19 A, the session drift above; m13 cc 250 0.14 A). Driven: 0.05–0.13 A, with cc 100 and 300 at 0.21–0.26 A. x15 cc 25: 0.21 A.
- In the windows, the model is not reliable. An ADC hold within ±3.3 µs of a transition needs a different model or the measured table. (Model h below replaces these windows with windows from the PWM timing.)
- The measurement noise is approx. 0.03 A. Thus outside the windows, the floating error of model f is approx. 2 times the noise. The model is not in the sim yet. For the sim it needs the node voltage of 4.3.10 as its input, and the kernels as tables (the same type as the tables of sense mode 2).

Fifth step: blackout windows from the PWM timing (model h).

- The firmware knows the PWM timing, not the terminal voltage. Thus the windows start at the PWM command edges, not at a transition that the terminal voltage or the ADC shows.
- PWM timing: phase correct, period T = 2500 clocks / 150 MHz = 16.667 µs, high width W = cc / 1250 · T, A and C at the same cc. Counter 0 is the center of the high time. Rise command at −W/2, fall command at +W/2.
- Phase per capture: the scope triggers on TB, thus the PWM phase of the old captures is not known. It comes from the switching spikes of A and C on SOA and SOC: |d/dt| of SOA + SOC, folded modulo T, and the phase with the largest sum at the two edges (spacing W). The spike peaks are 9–19 times the median (floating) and 54–127 times (driven B). At W ≈ T / 2 the spacing does not identify the rise edge. There, the part with the higher TB is the high part.
- Delay from the PWM command to the A/C switching (measured 2026-11-17): a debug build sets GPIO 8 to the PWM function. GPIO 8 is channel A of the PWMA slice, thus it is an exact copy of the PWMA command. The scope digital input D2 is on GPIO 8 (D0, D1: other debug GPIOs). Option `DEBUG_PWMA_COPY_GPIO` in `smol_servo_parameters.h` (off by default; set, it replaces `DEBUG_LOOP_IRQ_WITH_GPIO`). Captures at cc 250, 625, 900, at 15 V and 20 V, 8 ns per sample, 6 edges per capture (`notes/scope/pwm-delay-2026-11-17.npz`, keys `v<VBUS>_cc<cc>_<SOA|SOB|SOC|TB|dig>`, dig bit 2 = D2 = PWMA, time 0 = TB falling through 7.5 V):

| | rise | fall |
|---|---|---|
| A/C switching spike after the command, 20 V | 0.380 µs (sd 0.016) | 0.380 µs (sd 0.018) |
| same, 15 V | 0.389 µs (sd 0.009) | 0.380 µs (sd 0.019) |
| floating TB 50 % after the command, 20 V | 1.29–1.63 µs | 1.29–1.69 µs |
| same, 15 V | 1.34–1.74 µs | 1.32–1.70 µs |

- Thus the A/C switching is 0.38 µs after the command (BBM 168 ns + approx. 0.21 µs), for both edges and at 15 and 20 V. The earlier estimate in `amplifier-recovery.md` section 3 (PWM edge + BBM + 0.1 µs = 0.27 µs) used the IRQ-driven GPIO 9 as the reference. That GPIO has an interrupt latency and approx. 0.1 µs of jitter.
- Comparison with the sim (2026-11-18): the 0.38 µs is the time of the spike (the ringing just after the switching). The centre of the driven TB transition is 0.06 µs earlier, thus 0.32 µs after the command. Without current, the sim terminal ramp starts t_bbm_ns + t_on_ns = 268 ns after the command, and its centre is at 278 ns (t_slew_ns 20 ns). The sim edge is thus approx. 40 ns early. This is small compared with the blackout windows (4.9 and 5.4 µs) and the hold delay (2.6 µs). The parameters are not changed. With current, the edge can also come at the turn-off (t_off_ns) when the current swings the node (section 7.1). That case is not measured.
- Each edge of the debug GPIO couples into all 4 analog channels (a spike at +0.02 µs). The other debug GPIOs (D0, D1) also show such spikes in the old captures. They are not switching events.
- Times relative to the A/C switching (all sets with the amplifiers on, tol 15 mV; in brackets: tol 20 mV). Add 0.38 µs for the time after the command:

| Edge | B | TB transition center | SOB settled (median / p90 / max) |
|---|---|---|---|
| rise | floating | +1.19 to +2.00 µs (median +1.48) | 4.71 / 4.88 / 5.06 µs (4.64 / 4.77 / 4.96) |
| rise | driven | −0.06 µs | 2.44 / 2.46 / 2.48 µs (2.36 / 2.40 / 2.40) |
| fall | floating | +1.54 µs (median) | 3.86 / 4.34 / 5.46 µs (3.73 / 4.01 / 4.36) |
| fall | driven | −0.05 µs | 3.84 / 4.27 / 5.48 µs (3.52 / 3.81 / 3.94) |

- Before the switching, SOB does not move. With B driven, SOB leaves its level 0.10–0.14 µs before the spike (the spike is the ringing just after the switching). With B floating, SOB moves 1.0–1.5 µs after the switching (the node slew). An early movement (up to 0.5 µs before the switching) occurs only when the previous state is shorter than its settle time (fall at cc 250–400, rise at x15 cc 1000, f20 cc 900). That is the settling from the previous edge, not a reaction before the edge.
- Window (model h), relative to the PWM command: from the command edge to 5.4 µs after a rise command and 4.9 µs after a fall command. Nothing is blanked before the command, and the window starts 0.38 µs before the switching (margin). Per period: 5.4 µs (32 %) for the rise and 4.9 µs (29 %) for the fall. The fit weight in the windows is 0.1, and the rms does not include the windows.
- Valid time per state: high = W − 5.4 µs, from 5.4 µs after the rise command to the fall command. Low = T − W − 4.9 µs, from 4.9 µs after the fall command to the next rise command.

| cc | duty | valid high (µs) | valid low (µs) |
|---|---|---|---|
| 25–405 | 0.02–0.32 | 0 | 11.4–6.4 |
| 500 | 0.40 | 1.27 | 5.10 |
| 600 | 0.48 | 2.60 | 3.77 |
| 625 | 0.50 | 2.93 | 3.43 |
| 650 | 0.52 | 3.27 | 3.10 |
| 750 | 0.60 | 4.60 | 1.77 |
| 850 | 0.68 | 5.93 | 0.43 |
| 883–1225 | 0.71–0.98 | 6.4–10.9 | 0 |

- Both states have a valid part for cc 406–882 (duty 0.32–0.71). At all duties, one state has at least 3.18 µs valid (the minimum is at W = (T + 0.5 µs) / 2, cc 644).
- The ADC holds were at counter 0 − 0.05 µs and TOP − 0.05 µs (the centers of the states, `amplifier-recovery.md` 3.1). Since 2026-11-17 they are 2.6 µs later (`SMOL_SERVO_ADC_HOLD_DELAY_COUNT`, see below; measured +2.54 µs). The sim engine uses the same constant for its hold events, its FIFO publish time and its loop IRQ delay (+2.8 µs, `servo-loop-design.md` 3.3). The sim amplifier table (`data/amp_resp.csv`) is still from the old hold: the plant converts the time from the edge to the table cc, and a time beyond the table end uses the last row. Sample 0 (high center) is 5.4 µs or more after the rise command only for cc ≥ 818. Sample 1 (low center) is 4.9 µs or more after the fall command only for cc ≤ 507. Thus for cc 508–817, no centered sample is outside the windows. A sample late in the state (just before the next command edge) is outside the windows for all cc in the valid ranges above. This needs an ADC trigger that moves with the cc.
- Static shift of both ADC holds (the same delay Δ after counter 0 and TOP, not dependent on the cc): sample 0 is valid for W/2 ≥ max(5.4 µs − Δ, Δ), sample 1 for W/2 ≤ min(T/2 + Δ − 4.9 µs, T/2 − Δ). For Δ = 4.9 / 2 to 5.4 / 2 µs (2.45–2.70 µs), both samples are valid in the widest cc range (440 cc wide: cc 443–882 at 2.45 µs, cc 405–845 at 2.70 µs), and one sample is valid at all cc 25–1225. The best minimum margin (1.47 µs, the distance of the better sample from the nearest window edge, worst cc approx. 640) is at Δ ≈ 2.53 µs. Recommended: Δ = 2.55 µs (+2.60 µs from the hold now at −0.05 µs, approx. 390 clocks; both valid for cc 428–867). Full coverage needs Δ = 0.98–4.17 µs. The present Δ (−0.05 µs) has no valid sample for cc 508–817.
- With Δ > 0, sample 0 is after the cc update at counter 0. Its rise edge uses the previous cc and its fall edge the new cc: sample 0 is valid if Δ ≥ 5.4 µs − W_prev / 2 and Δ ≤ W_new / 2.

Results outside the windows (rms in A; model h has the terms of model f, slow state τ 50 µs and set offsets):

| Window | | f15 | m15 | f13 | m13 | f20 | m20 | d15 | x15 | n15 |
|---|---|---|---|---|---|---|---|---|---|---|
| 1.0 µs before, 4.0 µs after the TB transition center | fit | 0.07 | 0.07 | 0.05 | 0.07 | 0.07 | 0.06 | 0.13 | 0.07 | 0.09 |
| | leave one cc out | 0.07 | 0.08 | 0.06 | 0.08 | 0.07 | 0.07 | 0.15 | 0.10 | 0.13 |
| PWM command + 0 to + 5.4 / 4.9 µs after a rise / fall (model h) | fit | 0.06 | 0.06 | 0.05 | 0.06 | 0.06 | 0.06 | 0.13 | 0.07 | 0.08 |
| | leave one cc out | 0.07 | 0.07 | 0.06 | 0.07 | 0.07 | 0.06 | 0.16 | 0.09 | 0.14 |

- Model h in the fit, per cc: floating 0.03–0.10 A at all VBUS. Exceptions: m15 cc 625 0.21 A and f15 cc 650 0.17 A (session drift), m13 cc 250 0.14 A, n15 cc 100 0.13 A, x15 cc 25 0.20 A. Driven: 0.07–0.13 A, cc 100 and 300 at 0.22–0.28 A.
- The PWM windows give the same error as the windows from the TB transition, and the width is almost the same (5.4 µs and 4.9 µs, against 5.0 µs). The firmware can compute the PWM windows from the cc only, without the terminal voltage.

#### 4.3.13 Board after the VS/VCP rework (2026-11-18)

The TMC6200 boards had a wiring error: VCP (pin 34) was on VBUS and VS (pin 33) was not connected to VBUS. The user reworked the bench board (`sample0-current.md`). After the rework, the high-state output has the channel offset and the current signal, and the large recovery dips are gone (`sample0-current.md` 10 to 12). Sections 4.3.2 to 4.3.12 describe the board before the rework.

Changes in the sim:

- `configs/board.cfg` is now the reworked board at 20 V. `configs/board_prerework.cfg` has the data of the board before the rework (use it after `board.cfg` or instead of it). `configs/board_15v.cfg` (after `board.cfg`) has the reworked board at 15.2 V.
- New tables: `data/amp_cal_rework_20v.csv` and `data/amp_cal_rework_15v.csv`, from the `id_cal` logs of `sample0-current.md` 12 (`tools/export_idcal_log.py`).
  - E is the mean of the up and the down sweep, minus the mean baseline of the sample (bridge on, duty 0). The up and the down value of a cc have the same mean time, thus this removes a linear drift of the baseline.
  - Both samples are relative to the baseline. The table of 2026-11-16 has sample 0 relative to ZERO_CAL. The baseline of the reworked board is 0.13–0.23 A above ZERO_CAL. The sim has no bridge-on offset, thus the sim baseline is at ZERO_CAL.
  - The 20 V log does not have the cc 169..757 (the host lost console lines). In that range, the table is linear between the knots of the `cal_show` printout of the same run (16 cc steps).
- Hold delay of the table: the new tables are from firmware 672729b (`SMOL_SERVO_ADC_HOLD_DELAY_COUNT` 390). The table file has a line `hold,390`. Without the line, the hold is 0 (the table of 2026-11-16).
  - With a hold delay, the last edge before the hold of sample 0 is a fall for cc < 341, and the last edge before the hold of sample 1 is a rise for cc > 909. Thus each column has rises and falls.
  - Sense mode 1 finds the table value from the type of the last commanded edge and the time τ since its mid. For a rise: sample 1 at cc = τ + 1250 − hd + d0, then sample 0 at cc = τ − hd + d0. For a fall: sample 0 at cc = hd − d0 − τ, then sample 1 at cc = 1250 + hd − d0 − τ. hd: hold − hold_early (382.5 clocks). d0: the edge delay (41.7 clocks).
  - At hold 390, the table has no value for τ 316..682 clocks (2.1–4.5 µs). There, the sim uses a linear interpolation between the 2 ends.
  - `tools/fit_amp_response.py` reads the same line and puts the holds at hold − hold_early after counter 0 and TOP. The response kernels between τ 316 and 682 clocks come only from the smoothness penalty, because no table value has its last edge in that range.
- New response models: `data/amp_resp_rework_20v.csv` and `data/amp_resp_rework_15v.csv` (`fit_amp_response.py <table> <out> --float none`). d1 is 166 / −38 / −31 mA at 20 V and −20 / −12 / −27 mA at 15.2 V (before the rework: 1736 / 3448 / 2897 mA). Residual at cc 150..1050: 4–44 mA rms.
  - The floating kernels, d1f and the floating fall gate (4.3.3 to 4.3.6) are from the board before the rework. The new files do not have them. Thus a floating terminal uses d1 and the driven kernels (4.3.2). A floating test on the reworked board is not done.
  - `board.cfg` sets `float_tr_gain` 0: a floating terminal has no edge responses (scope check, section 7.8). The noise of a move is the table sd times the move amplitude, without `float_tr_gain` (before: times `float_tr_gain` too). With `float_tr_gain` 1 (`board_prerework.cfg`), the noise does not change.
  - The output filter of a floating terminal (`float_node_f0`, `float_node_zeta`, `float_node_vd`) is a model of the terminal voltage, not of the amplifier. It did not change.
- New parameter `gain_hi.0..2` (sense modes 1 and 2): the gain with the terminal at VBUS, relative to the gain at 0 V. The sim adds (k − 1) · i to the error, with k = 1 + (gain_hi − 1) · x, x = the terminal output voltage / VBUS (0..1). Default 1. `board.cfg` had 1.03 / 0.875 / 1.11 (A / B / C), from the DC test of `sample0-current.md` 11.1 (9.2–20 V, both directions). Since 2026-11-19, `board.cfg` has 1 / 1 / 1: the project assumes equal and constant gains in the high and the low state (`motor-id-square-wave.md` 6.5). The A value is from pair A->B only (the A values of pair C->A are not reliable). The cause of the gain difference is not known.
- The app uses the table and the response model of the configs. Before, it loaded `data/amp_cal16.csv` for sense modes 1 and 2.
- The scenarios run at 20 V (before: 15.2 V).

Checks:

- With `board_prerework.cfg` and `-s vbus=15.2`, the output of the section 8 sequence is byte-identical to the output of commit 672729b, in sense mode 1 and in sense mode 2.
  - After the dead-time fix (section 7.1.1), `board.cfg` has `t_off_ns` 238, and `stepper_17hs16.cfg` has new `l_m` and `r_winding` values. These values also apply with `board_prerework.cfg`. To get the output of commit 672729b, add `-s t_off_ns=30 -s l_m=1.5e-3 -s r_winding=1.1` (checked: byte-identical in sense modes 1 and 2, configs `board.cfg`, `stepper_17hs16.cfg`, `board_prerework.cfg`).
- `fit_amp_response.py` on the table of 2026-11-16 gives the same `amp_resp.csv` as before.
- Sim `id_cal` with the 20 V table against the input table (cc 25..1225, mA): mode 1 rms 28–37 mA, median −21 to +25 mA. The median is the offset of the sim baseline: the baseline is long after a fall, thus mode 1 uses the end value of the sample 1 column (cc 25). Mode 2: median −2 to +5 mA, rms 7–32 mA outside the timing-sensitive ranges (cc 150..330 and 950..1225 of A0: up to 57 mA).
- Comparison with the board: section 7.7.

### 4.4 Supply

VBUS is a constant (default 20 V). A bus capacitor model is a later item.

## 5. Outputs

- The firmware log (`info_println` and others) to stdout, with the simulated time.
- A trace file (CSV): per loop or per step, the terminal voltages, the currents, the ADC samples, θ, ω.
- An ADC log (CSV): each sample with the code, the voltage, the true current and the error.
- The macOS app `sim/app` (section 9): plots, a cursor and stepping.

## 6. Not in the model (first version)

- Execution time of the IRQs and the ADC read race.
- Static high at 17 V and the floating high side after a too-short low pulse (`amplifier-recovery.md` 3.4).
- Edge coupling from the other phases into a sense channel.
- Magnetic saturation, eddy current loss (frequency-dependent L), temperature.
- The AS5047D delay and INL (the encoder gives the ideal angle, with a 14-bit quantization).
- Nonlinear Coss, gate charge and the Miller plateau. The switching is a linear ramp. The swing in the dead time uses a constant capacitance.
- Reverse recovery, bus and PCB parasitics, and the shunt inductance.
- The amplifier as a circuit (bandwidth, common mode, saturation). Its effects come only from the measured table.
- The low-state drift (`amplifier-recovery.md` 3.7) and the noise while the driver is off. The error of a floating terminal in sense mode 1 (sense mode 2: sections 4.3.3 to 4.3.6).

## 7. Findings

### 7.1 Dead time at small currents

- After a FET turns off, a small current cannot charge `c_node` to the other rail in the dead time. A large current clamps the terminal immediately.
- Thus the volt-second loss in the dead time depends on the current and on `c_node`. At the motor id currents (approx. 10 mA), the apparent L changes much with `c_node`.
- `id_pulse`, 17HS16 (true L of the A-B winding 1.55 mH), ideal sense mode, 20 V:

| `c_node` | 0 | 100 pF | 300 pF | 680 pF | 1.5 nF |
|---|---|---|---|---|---|
| L | 15.7 mH | 13.0 mH | 6.64 mH | 3.00 mH | 2.11 mH |

- `id_dc` at duty 0.02 (cc 25): R pair 3.06 Ω for a 1.1 Ω coil. Approx. 65 ns of high time remains after the turn-on delay.

#### 7.1.1 Dead time and L of the 17HS16 against the board after the VS/VCP rework (2026-11-18)

After the rework, the board gives 3 independent results (`sample0-current.md` 11 and 13):

- Pulse test: A-B 2.62–2.64 mH, B-C 2.71–2.84 mH, C-A 5.81–5.82 mH (2 runs, 20 V). C-A is approx. the sum of the 2 windings (s 1.07–1.09).
- DC test, Y static low, X 2.2–5 %: the current is 0 at a duty of −0.001 to +0.008 (−20 to +130 ns of the period). Thus the board has almost no dead-time loss, also at 0.3 A.
- DC test, slope: 662–752 mA per V for the pair A-B (1.33–1.51 Ω).

The sim with `c_node` 680 pF, `t_off_ns` 30, `l_m` 1.5 mH and `r_winding` 1.1 Ω (ideal sense mode, 20 V): A-B 2.74, B-C 3.00, C-A 4.29 mH, s 0.75 ("unclear"). DC: 162 / 624 / 213 mA at X 2.2 % / 5 % (Y static low) / X 46 %, Y 50 %. Board: 312 / 730 / 507 mA.

Cause: the dead-time loss of the sim. With `c_node` 680 pF and approx. 240 ns with both FETs off, a small current swings the terminal only partly, and the pulse loses volt-seconds. The loss depends on the current. Thus it is different for a single winding and for the 2 windings in series (half the current step). The value 680 pF came from the sample-1 d of the board before the rework (section 7.1), when the board sample 0 had no current. With `l_m` 1.5 mH, the loss made the single-winding L agree with the board by chance.

The inductance matrix is not the cause. The windings are at 0 and 90°, thus the mutual inductance is only the l_2 term.

Tests, ideal sense mode, 20 V, `id_auto 512`:

| Change | A-B | B-C | C-A | s |
|---|---|---|---|---|
| none (`c_node` 680 pF, `t_off_ns` 30) | 2.736 | 2.995 | 4.292 | 0.75 |
| `c_node` 2.2 nF | 1.905 | 1.897 | 3.604 | 0.95 |
| `c_node` 22 nF | 1.680 | 1.636 | 3.317 | 1.00 |
| `c_node` 100 nF | 1.651 | 1.599 | 3.289 | 1.01 |
| `t_off_ns` 238 | 1.670 | 1.622 | 3.317 | 1.00 |

(mH, `l_m` 1.5 mH.) A large `c_node` and a long `t_off_ns` both remove the loss. A large `c_node` is not correct. The floating B of 4.3.7 has f0 183 kHz with 2 windings in parallel. With L 2.44 mH, this gives approx. 0.6 nF at the node. Thus the change is `t_off_ns`: the active FET conducts until 30 ns before the other FET turns on (`t_bbm_ns` + `t_on_ns` = 268 ns). A probable cause on the board is the slow turn-off with DRVSTRENGTH 2. This is not measured.

Changes:

- `configs/board.cfg`: `t_off_ns` 238 (default 30).
- `configs/stepper_17hs16.cfg`: `l_m` 2.44 mH (before: 1.5 mH, the LCR value at 15 kHz, datasheet 2.6 mH). `r_winding` 1.28 Ω (before: 1.1 Ω, datasheet. LCR meter: 1.25–1.32 Ω).

Results with the changes:

| | Board | Sim, ideal (this worktree) | Sim, modes 1 / 2 (`claude/sim-mac-app-8f01f2`, 20 V table, as `-s` overrides) |
|---|---|---|---|
| A-B | 2.62–2.64 mH | 2.627 mH | 2.654 / 2.654 mH |
| B-C | 2.71–2.84 mH | 2.616 mH | 2.511 / 2.516 mH |
| C-A | 5.81–5.82 mH | 5.318 mH | 5.112 / 5.078 mH |
| s, result | 1.07–1.09, 2-phase | 1.01, 2-phase | 0.99 / 0.98, 2-phase |
| DC X 2.2 % / 5 % / 46 % (mA) | 312 / 730 / 507 | 323 / 743 / 558 | not run |

- d per sample at W 3000 ns, A->B, sim mode 1: A0 22.94, A1 20.93, B0 −19.82, B1 −22.40 mA. Board: A0 23.83 / 26.73, A1 21.98 / 21.85, B0 −21.67 / −21.18, B1 −23.37 / −22.54 mA.
- C-A of the sim is still 9–13 % below the board, and s is approx. 1.0 against 1.07–1.09. A test with `l_2` 0.2 mH and `theta0_deg` 2.7 gives A-B 2.577, B-C 2.660, C-A 5.743 mH (ideal mode). Thus the saliency at the rotor position of the board can be the cause. The rotor position of the board is not known, thus `l_2` and `theta0_deg` did not change.
- All scenarios run. Without current, the sim edge is 40 ns before the board (section 4.3). This does not change, because the edge without current is at `t_bbm_ns` + `t_on_ns`. With current, the swing now starts at 238 ns (before: 30 ns). The scope comparison of the edges is not done again.

### 7.2 Sample 0 shows no current on the board

- In all board pulse tests, sample 0 (terminal high) gives d ≈ 0. Only sample 1 shows the current (auto5 at W 3000, A->B: A1 12.05 mA, B1 −13.62 mA).
- Probable cause (not confirmed): the TMC6200 amplifier measures the current only near 0 V common mode.
- Update 2026-11-18 (`sample0-current.md`): the DC test gives a gain of 0.00 ± 0.02 in the high state for both samples, and the full gain for sample 0 with the terminal static low. The high-state output is approx. VOFS. Probable cause (not confirmed): VCP is tied to VBUS and VS is not connected to VBUS on the PCB.
- Consequence: the mean of the 2 samples in motor id halves d. The table weights of `amplifier-recovery.md` that use sample 0 for the current are doubtful.

### 7.3 Comparison with the board (15.2 V, `id_auto 2048`)

| Pair | Board auto5 | Sim, table mode | Sim, ideal mode (`id_auto 512`) |
|---|---|---|---|
| A-B | 7.23 mH | 2.64 mH | 2.84 mH |
| B-C | 8.34 mH | 3.02 mH | 2.90 mH |
| C-A | 15.3 mH | 4.39 mH | 4.23 mH |
| s, result | 0.98, 2-phase | 0.776, unclear | 0.738, unclear |

d per sample at W 3000 ns, mA (the 2 terminals of the pair):

| Pair | Board auto5 | Sim, table mode |
|---|---|---|
| A->B | A0 0.19, A1 12.05, B0 0.23, B1 −13.62 | A0 15.86, A1 15.98, B0 −14.55, B1 −13.77 |
| B->C | B0 −0.71, B1 13.98, C0 0.05, C1 −10.67 | B0 14.84, B1 13.57, C0 −13.49, C1 −13.70 |
| C->A | A0 −0.08, A1 −6.91, C0 −0.09, C1 5.32 | A0 −11.04, A1 −11.81, C0 10.31, C1 9.26 |

- Sample 1 of the single-winding pairs (A-B, B-C) is near the board values. The series pair C-A is approx. 40 % lower on the board.
- Sample 0 has the current in the sim, but not on the board (section 7.2). The firmware uses the mean of the 2 samples, thus the board L is approx. 2 times the sim L. The cause on the board is not known yet.
- The sim residuals (0.08 to 0.43 mA) agree with the table noise (sd 113 mA for each loop at A1, cc 625).
- Open items: sample 0 on the board, the C-A pair, and the c_node value.
- Update 2026-11-18 (`sample0-current.md` 13): after the VS/VCP rework, the board gives A-B 2.621 mH, B-C 2.843 mH, C-A 5.817 mH, s 1.065, 2-phase (`id_auto 2048`, 20.07 V, new table). A-B and B-C agree with the sim. The sim C-A (4.2–4.4 mH) is approx. 25 % lower than the board, and the sim result is "unclear".

### 7.4 Firmware

- `smol_servo_loop.c:34` `irq_get_pending_fast`: `0 != ispr & 1 << n` is `(0 != ispr) & (1 << n)`. Thus the overrun assert does not fire for an IRQ number whose bit is not 0.

## 8. Use

```
cd firmware_rpico/sim
cmake -S . -B build && cmake --build build
./build/smol_sim -c configs/board.cfg -c configs/stepper_17hs16.cfg \
    -e "start; wait_idle; drv_en; id_cal; wait_idle 120000; id_auto 2048; wait_idle 120000"
```

- `board.cfg` is the board after the VS/VCP rework at 20 V (section 4.3.13). The results of sections 7.3 and 7.6 are from the board before the rework: `-c configs/board_prerework.cfg -s vbus=15.2` after `board.cfg`.

- `-c file`: parameter file (lines "name value", and "amp_table path"). `-s name=value`: one parameter. `-p`: print all parameters.
- `-e "cmd; cmd"` or a script file: the commands (see `sim_command` in `sim_cmd.c`). `SIM_STATS=1` prints the step count at the exit.
- The sequence above takes approx. 9 s (41 s simulated).

### 7.5 Table lookup: commanded edge, not the simulated crossing

- The first table mode read E at the time since the simulated VBUS/2 crossing. That crossing moves with the current direction because of the dead-time swing (section 7.1). At the motor id currents (approx. 20 mA), the swing reaches VBUS/2 at about the end of the dead time, so the crossing time is sensitive to the current.
- E of A sample 1 is steep near the zero point: 7.6 mA per clock between cc 600 and 650 (B1 and C1: approx. 2–3 mA per clock, sample 0: flat).
- Result in `id_pulse 0 3000 256`, A sample 1, plateaus only: E was 726 mA and 774 mA in P1 (+27 mA and +21 mA), and 793–806 mA in the other plateaus. This error follows the current, thus the plateau differences do not remove it. The firmware got A1 −5.56 mA for a true current of approx. +19 mA, and `id_auto 2048` gave A-B 54.5 mH (with sample 0 at zero current).
- The table is E against the commanded cc, measured at approx. zero current, so it already holds the real edge timing. The lookup now uses the commanded edge. Then E is 805.8 mA in all plateaus, and A1 is 17.29 mA.

### 7.6 Comparison with the board after the hold change (2026-11-17, 15.17 V, `id_auto 2048`)

Board: new hold (+2.6 µs) and the new table (`id_cal`). Sim: `id_cal`, then `id_auto 2048`, sense mode 2 (response model) and sense mode 1 (table).

| Pair | Board | Sim, mode 2 | Sim, mode 1 |
|---|---|---|---|
| A-B | 5.71 mH | 2.75 mH | 2.76 mH |
| B-C | 5.33 mH | 3.02 mH | 3.03 mH |
| C-A | 12.09 mH | 4.32 mH | 4.31 mH |
| s, result | 1.096, 2-phase | 0.749, unclear | 0.745, unclear |

d per sample at W 3000 ns, mA (the 2 terminals of the pair):

| Pair | Board | Sim, mode 2 |
|---|---|---|
| A->B | A0 −0.31, A1 18.31, B0 −0.23, B1 −17.04 | A0 15.57, A1 17.09, B0 −14.60, B1 −13.27 |
| B->C | B0 1.55, B1 18.96, C0 0.29, C1 −15.81 | B0 14.56, B1 14.26, C0 −13.39, C1 −12.88 |
| C->A | A0 −1.53, A1 −8.38, C0 0.11, C1 8.11 | A0 −10.55, A1 −10.66, C0 9.72, C1 9.96 |

- Sample 0 still shows no current on the board (section 7.2), also with the hold 2.6 µs later. The sim has the full current in sample 0. This is the largest difference: it gives the factor of approx. 2 in L and the different s.
- Sample 1: on the board, d of the single-winding pairs is 7–33 % larger than in the sim, and d of the series pair C-A is 19–21 % smaller. The ratio C-A / A-B of sample 1 is 0.47 on the board and 0.68 in the sim (2 coils in series: approx. 0.5).
- With the old hold, the board sample 1 of A->B was A1 12.05, B1 −13.62 mA (section 7.3). Now it is 18.31 / −17.04 mA. In the sim, it changed only from 15.98 / −13.77 to 17.09 / −13.27 mA. At cc 625 ± 113, the old hold of sample 1 was 3.4 µs after the fall command, in the blackout window (4.9 µs). The new hold is outside the windows. Thus the old board value was probably low because of the amplifier recovery.
- Sense mode 1 and mode 2 give the same result. The cc of the pulse test (512–738) is in the valid range of both samples, where the amplifier error is flat.
- Open items: the sample 0 gain on the board (common mode near VBUS, `n17-servo-design.tex:509`: the shunts are in the phase lines), the sample 1 difference (c_node and the dead-time loss, section 7.1), and model h (4.3.12), which is not in the sim yet.

### 7.7 Comparison with the board after the VS/VCP rework (2026-11-18, 20 V, `id_auto 2048`)

Board: `sample0-current.md` 13 (20.07 V, the 20 V table). Sim: the section 8 sequence with `board.cfg` (20 V, the 20 V table, section 4.3.13).

The sim values of this section are from before the dead-time fix (section 7.1.1). With the fix: A-B 2.654, B-C 2.511 / 2.516, C-A 5.112 / 5.078 mH, s 0.99 / 0.98, 2-phase (modes 1 / 2).

| Pair | Board | Sim, mode 1 | Sim, mode 2 | Sim, mode 1, gain_hi 1 |
|---|---|---|---|---|
| A-B | 2.621 mH | 2.744 mH | 2.750 mH | 2.684 mH |
| B-C | 2.843 mH | 3.032 mH | 3.030 mH | 3.013 mH |
| C-A | 5.817 mH | 4.306 mH | 4.298 mH | 4.457 mH |
| s, result | 1.065, 2-phase | 0.745, unclear | 0.744, unclear | 0.782, unclear |

d per sample at W 3000 ns, mA:

| Pair | Board | Sim, mode 1 |
|---|---|---|
| A->B | A0 23.83, A1 21.98, B0 −21.67, B1 −23.37 | A0 21.89, A1 23.88, B0 −17.35, B1 −18.20 |
| B->C | B0 20.03, B1 22.48, C0 −22.02, C1 −18.90 | B0 17.04, B1 19.31, C0 −20.08, C1 −17.50 |
| C->A | A0 −10.90, A1 −10.88, C0 11.22, C1 10.20 | A0 −13.71, A1 −14.16, C0 14.41, C1 13.38 |

- With `board_15v.cfg` (15.2 V, the 15 V table, mode 1): 2.853 / 3.083 / 4.342 mH, s 0.731. A board run at 15 V with the 15 V table is not done.
- Sample 0 now has the current on the board and in the sim. The factor of approx. 2 between the board L and the sim L (sections 7.3 and 7.6) is gone.
- A-B and B-C: the sim L is 4–7 % above the board L. C-A: the sim L is 26 % below the board L, thus the sim s is 0.745 and the result is "unclear". The board C-A is approx. the sum of A-B and B-C (2 windings in series). This difference is not from the amplifier model, because the ideal sense mode gives approx. the same C-A (4.23 mH at 15.2 V, section 7.3). It is an open item of the motor or bridge model.
- gain_hi moves the ratios of sample 0 to sample 1 of B in the direction of the board (B0 / B1 of A->B: board 0.93, sim 0.95, sim with gain_hi 1: 1.09). For A, the sim ratio A0 / A1 of A->B is 0.92 (board 1.08), also with gain_hi 1 (0.89).
- Floating A in B->C: board A0 −5.59, A1 3.48 mA. Sim mode 1: A0 1.02, A1 −1.84 mA. Mode 2: A0 4.55, A1 −2.25 mA (with `float_tr_gain` 1, before section 7.8), A0 1.13, A1 −2.00 mA (`float_tr_gain` 0).

### 7.8 Scope against the sim: pulse test A->B (2026-11-18, 19.9 V)

Board: `id_pulse 0 3000 256` with the 20 V table. Scope: SOA, SOB, SOC (10:1) and terminal B, 8 ns, 5 ms, 50 ms after the first TB rise. Sim: `board.cfg`, VBUS 19.89 V, `id_cal`, then the same `id_pulse`, with a trace of each clock for 4 ms. Both are means over the 600 µs cycle (board 7 cycles, sim 5 cycles), aligned at the TB rise of the X pulse in loop 0. The current is −(SO − median) / 0.1 V/A for the board, and i + e minus the median for the sim. Figures: `scope/cmp_pulse_0_20us.svg` (0–20 µs after the X pulse) and `scope/cmp_edges_zoom.svg` (the B fall).

| Item | Board | Sim |
|---|---|---|
| TB edge times | | within 10–20 ns of the board |
| TB levels | 20.2 V, −0.35 V (probe offset) | 19.9 V, 0 V |
| TB rise, dead time | stays low until the high side turns on | swing of 2–16 V in 0.2 µs before the turn-on |
| TB fall | ringing (approx. 25 MHz), down to −3 V | no ringing |
| B, own fall | dip −0.9 A at 1 µs, settled at approx. 2 µs | the same shape and amplitude |
| A, own rise / fall | +0.7 A at 1.2 µs / −1.1 A at 0.8 µs | +1.4 A / −2.3 A, longer tails |
| C, floating, after a B fall (`float_tr_gain` 1) | approx. 0 (mean 0.03 A at 8.0–9.6 µs) | dip −0.8 A |
| C, floating (`float_tr_gain` 0) | | mean 0.02 A at 8.0–9.6 µs |
| All channels, 0.3 µs after each edge | ringing of ±3 A or more | no ringing |

- The dead-time swing of the sim is too fast at these currents (approx. 40 mA): `c_node` 680 pF is too small for the rise edges of the board. `c_node` was set from the sample-1 d of the board pulse tests before the rework (section 7.1).
- A: the table has all 3 terminals at the same cc, thus its A error probably includes crosstalk from the B and C edges. The fit gives all of it to the A edges. When A switches alone (the pulse periods), the sim A error is approx. 2 times the board error. The model has no crosstalk between the channels (section 6).
- C: after the rework, a floating terminal has no recovery error. Thus `board.cfg` has `float_tr_gain` 0 (section 4.3.13). The sim C noise is 29–38 mA per segment (board 27–36 mA).
- ADC segment means: on the board, all 3 channels are 9–31 mA above the baseline during the test (mean of the 4 plateaus: A +18.6 mA, B +9 mA. C: sample 0 +16 to +20 mA, sample 1 +28 to +34 mA in all segments). The sim gives A +5.3 mA, B +1.5 mA, C −3 to +5 mA. The baseline is the freewheel before the test, with C already floating. Thus this offset is between the freewheel and the switching, and it is not an effect of the floating terminal. The cause is not known (crosstalk or the drift after the bridge enable of the file comment of `smol_motor_id.c`).
- The board A1 is +254 / +260 mA in the 2 pulse segments (2 and 11). The sim A1 is 7–29 mA there. The cause is not known.
- d per sample at W 3000 ns: board A0 25.58, A1 20.75, B0 −19.08, B1 −21.67, C0 1.94, C1 1.18 mA. Sim (mode 2): A0 21.96, A1 23.89, B0 −16.00, B1 −16.61, C0 −2.78, C1 −1.15 mA.

## 9. App (macOS)

`firmware_rpico/sim/app` is a SwiftUI app. It runs the simulator in the same process and shows the data of the run. Use it to examine the terminal voltages, the currents and the ADC samples near the pulse edges.

### 9.1 Build and start

```
cd firmware_rpico/sim/app
./build_app.sh            # CMake target smol_sim_api, swift build -c release, build/SmolSim.app
open build/SmolSim.app
```

- The script finds littlefs in this order: `SIM_LITTLEFS_DIR`, `firmware_rpico/build/_deps/littlefs-src` of this checkout, the same folder of the main checkout (for a git worktree). If it finds none, CMake downloads littlefs.
- Signing: `SIGN_IDENTITY` (a codesign identity, or `-` for ad-hoc), else the first "Developer ID Application" identity of the keychain, else the first "Apple Development" identity. The script signs the library first and then the bundle, with the hardened runtime and a secure timestamp. Then it checks the signature (`codesign --verify --strict --deep`) and stops if the check fails. The ad-hoc signature has no hardened runtime, because the library validation of the hardened runtime rejects an ad-hoc library. The app is not notarized.
- The app finds the simulator folder (configs, data) from the key `SmolSimDir` in `Info.plist`. The script writes the key. The environment variable `SMOL_SIM_DIR` replaces it.

### 9.2 Library and API

- `sim_cmd.c` has the commands of `sim_main.c` (`sim_command`, `sim_load_params`, `sim_boot`). The CLI and the app use the same code.
- `sim_api.c` and `sim_api.h` make `libsmol_sim_api.dylib`. The only exported symbol is `sim_api_get`, a table of functions.
- The simulator is one global state. For each reset (a scenario run, or "Reset with this setup"), the app copies the library to a temporary file and loads the copy with `dlopen`. Thus each load starts with new static data.
- The engine and the plant have hooks (NULL in the CLI): `sim_event_hook` after each event, `sim_adc_hook`, `sim_wrap_hook`, `sim_plant_step_hook` at each integration knot, `sim_exit_hook`. `sim_out` and `sim_err` replace stdout and stderr. The library also replaces `assert` (`__assert_rtn`). A fatal error stops the simulator thread ("halted"), not the app.
- A simulator thread runs the commands and moves the time. It holds the API lock while it runs. It releases the lock when it waits and at an event when the UI waits for the lock.

### 9.3 Window

- Left: the scenario list, the values at the cursor, and "Setup" (closed by default).
- Top: the toolbar and the plots. Bottom: the command line, the log filter and the log. The status bar shows the state, the scenario, the loop state and the command that runs.
- Toolbar: Continue / Pause (⌘R), Event (⌘→), Period (⇧⌘→), Step (10 or 100 events, 10 µs to 100 ms), the gate edge (⌘[ and ⌘]), the ADC sample (⌥⌘[ and ⌥⌘]), the time now, Follow, Span, Lanes.
- The gate edge buttons move the cursor to the previous or next change of a gate signal (any half bridge, API function `find_change`, API version 3). If the view is wider than 100 µs, the view changes to 20 µs around the edge.
- The ADC lane shows the samples (○ sample 0, □ sample 1) and, for each phase, the actual value as a thin line: the terminal current for `i_true` and `i_est`, the terminal voltage for `u`, the amplifier error for `i_err` and `e_true`. For `code` and `v` the line is the held sample value (sample 1 dashed). By default the y range includes the samples, the lines and the band. The Lanes menu option "ADC lane: y range only from the samples" ignores the lines and the band: then they can go out of the lane.
- The amplifier error line is not limited to the integration knots. The plant tells the API each commanded edge (`sim_plant_edge_hook`, mode 1) and each final record of the response model (`sim_plant_rec_hook`, mode 2, section 4.3.2). Both hooks are NULL in the CLI. The API keeps approx. 8 s of edges and 4 s of records per phase and computes the error with the same table as the current sense (`amp_curve`, API version 5). The lane "amplifier error now" uses the same curve.
- Field `i_est − i_true`: a light band around each error line shows ±1 sd of one sample (`amp_band`). The sd is the table sigma at this time and the ADC noise and quantization, sqrt(adc_noise_lsb² + 1/12) LSB (approx. 8.4 mA). The hold jitter is not in the band. On scenario 01, 65 % to 69 % of the samples are in the band. The Lanes menu has a toggle for the band.
- The default lanes are u terminal, i terminal (with the ADC holds), gates and ADC samples. The Lanes menu has the other lanes (winding current, amplifier error now, PWM cc, current at the wrap) and the field of the ADC lane. The cursor panel shows the rows of a lane only when the lane is on.
- The log filter shows only the lines that contain its text (no case). Double-click on a log line to move the cursor to the time of the line.
- "Setup" has the parameter files, the parameters, the sense mode, the debug log, the fine records and the simulator folder. "Reset with this setup" (⇧⌘L) resets the simulator and boots the firmware without commands.

- Each lane title has ▾ (open) or ▸ (collapsed). Click the title: the lane collapses to its title line, and the other lanes get its height. Collapsed lanes do not read data. Lanes menu: "Expand all lanes".
- Lanes menu "gates: A, B, C overlaid (dashed)": the gates lane has two rows (hs, ls). The three phases are on top of each other, dashed with shifted dashes and a small vertical offset (A low, C high), so equal edges stay visible.

### 9.3.1 Model diagram

The toolbar has two views: Plots (⌘1) and Model (⌘2). The Model view shows the simulation as a block diagram (`ModelDiagram.swift`).

| Block | Parameters |
|---|---|
| Firmware | none (the commands of the command line) |
| Gate driver | t_bbm_ns, t_off_ns, t_on_ns, t_on_jitter_ns, t_slew_ns |
| Supply | vbus |
| Half bridges | r_on, v_diode, r_diode, c_node, g_leak, float_node_f0, float_node_zeta, float_node_vd |
| Windings | motor_type, shared_terminal, r_winding, l_ls, l_m, l_2, psi_m, pole_pairs |
| Rotor and load | locked, inertia, b_visc, tau_coulomb, tau_load, cog_nm, cog_harmonic, theta0_deg, omega0 |
| Shunts | r_shunt |
| Sense amp | sense mode (0, 1, 2), gain, zero_v, zero_mv.0..2, float_lo_ma.0..2, float_hi_ma.0..2, float_tr_gain |
| ADC | hold_early_ns, hold_jitter_ns, adc_noise_lsb |
| Solver | h_max_clocks, seed, and each new parameter that no block has |

- The arrows are the signals: PWM cc, gates, VBUS, u terminal, torque, θ ω, i terminal, v shunt, v + error, code. Click a signal with a plot lane: the lane goes on or off.
- Click a block: the inspector at the right shows its parameters, the help text and the value now. A changed value goes into the setup overrides (name=value). The app also sets the value now with `set_param`. The log shows "@t > set NAME VALUE (app, now)".
- The plant reads most values at each step. motor_type, shared_terminal, seed, theta0_deg and omega0 apply only at the reset: the block and the row show ↻ until "Reset with this setup". The firmware sets gain and t_bbm_ns at drv_en.
- The revert button removes the override and sets the value of the parameter files again.
- After the start, `set_param` refuses sense_mode 1 without the amplifier table (-2). Then the change waits for the reset.
- Example: scenario 01, then adc_noise_lsb 20 in the ADC block, then `id_pulse 0 3000 64`. The C channel sigma in the log goes from approx. 8 mA to approx. 165 mA (20 LSB × 8.06 mA).

### 9.4 Scenarios

A scenario is a file `firmware_rpico/sim/scenarios/*.scn`. It is a CLI script with app lines that start with `#@`. The CLI runs the file as a script and ignores the `#@` lines:

```
./build/smol_sim -c configs/board.cfg -c configs/stepper_17hs16.cfg -s vbus=15.2 scenarios/01_pulse_ab_3us.scn
```

App lines:

| Line | Meaning |
|---|---|
| `#@name TEXT`, `#@about TEXT` | The text in the list |
| `#@config FILE ...` | The parameter files in `configs/` |
| `#@set name=value` | A parameter. More than one line is possible. |
| `#@sense 0`, `1` or `2` | The sense mode. Without the line: from the files. |
| `#@lanes u i iw e gates adc cc iwrap` | The plot lanes |
| `#@adc i_err` | The field of the ADC lane: `i_err`, `i_est`, `i_true`, `e_true`, `code`, `v`, `u` |
| `#@view_ms CENTER SPAN` | The view after the run, in ms. A negative CENTER is a time before the end of the run. |

- Double-click a scenario, or push "Run scenario" (⌘↩). The app resets the simulator with the setup of the scenario and runs its commands as they are (no added `wait_idle`). When the last command ends, the app sets the view and puts the cursor on the first gate edge in the view.
- The scenarios now: pulse A→B with W 3 µs, W 1 µs, W 3 µs with ideal sense, `id_cal` then pulse, DC test with duty 2 %, the full motor id of section 8, pulse A→B with W 3 µs and the response model (sense mode 2).
- To add a scenario, copy a file, change it and push the reload button of the list.

### 9.5 Commands and stepping

- The time moves only while a command runs, or in a step. The simulator pauses when the last command of the queue ends.
- Type the commands in the command line and push Return. The commands start at once. They run on the state that the simulator has now (for example after a scenario).
- "wait_idle after each command" (menu ⋯ of the command line, default on): the app adds `wait_idle` after each command that changes the firmware state. Thus `start; drv_en; id_pulse 0 3000 256` runs to its end. A line with `wait` or `wait_idle` stays as it is, so that a CLI command list gives the same result as the CLI.
- "Start the commands paused" (menu ⋯): the commands start paused. The first command that moves the time stops at its first event. Then step or push "Continue".
- "Pause" stops the command at the next event. A paused command waits in the advance. New commands wait in the queue until it ends.
- Step modes: one event (PWM wrap, ADC hold of sample 0 or 1, ADC publish, loop IRQ), more events, one PWM period (run to now + 2500 clocks), a time. A run stops at the first event at or after the end time. The stop does not add an integration knot, thus a stepped run gives the same results as a run without stops.
- A step without a command runs core 0 ticks of 15000 clocks, as `sim_run_ms` does. Before the PWM start there are no events. Then the ends of the core 0 ticks are the steps.
- "Stop" stops the command that runs and clears the queue. A stop in a busy wait of the firmware can leave a firmware sequence incomplete.
- Check: the same command list gives the same log in the app and in the CLI (`start; wait_idle; drv_en; id_pulse 0 3000 256; wait_idle`: L 3.496 mH, also with steps of 1 to 6001 events; the sequence of section 8: L 2.642 / 3.020 / 4.392 mH, s 0.776).

### 9.6 Records and plots

- Streams (ring buffers): fine (the plant at each integration knot: u, i, winding i, amplifier error, gates), period (CC A, CC B and i at each wrap), and 6 ADC streams (phase × sample: code, v, i_true, e_true, u, i_est, i_est − i_true). `i_est` is the current from the code with the true zero, gain and shunt.
- Default sizes: fine 2 M records (approx. 10 knots per period, thus approx. 3 s of motor id), period 4 M records (70 s), ADC 1 M records per stream (52 s). The fine mode "window" records only in a time window. "Window = view" sets the window to the plot view.
- The sequence of section 8 takes approx. 20 s in the app with the default recording (CLI: approx. 9 s). The memory is then approx. 700 MB. Smaller ring buffers or the fine mode "window" use less memory.
- Each stream keeps the min. and max. of each block of 256 records. A plot query uses the blocks when a pixel column has more records. Thus a plot of a 40 s run stays fast.
- Plot: drag to pan, scroll or pinch to zoom, click to set the cursor, Option-drag to zoom to a selection. The orange line is the simulated time now.
- The cursor panel shows the gates, u and i (interpolated fine values) and the last ADC sample of each channel at or before the cursor (Δt to the cursor, i_true, i_est, error). "Copy" copies all values as text, also code, v, e_true, u and the period values.

### 9.7 Test script

`SMOL_SIM_TEST=file build/SmolSim.app/Contents/MacOS/SmolSim` runs UI actions from the file, one per line (see `TestScript.swift`): `cmd`, `cmd_paused`, `run` (continue), `pause`, `step N`, `period`, `step_us`, `run_to_ms`, `wait_paused`, `wait_idle`, `view_us`, `cursor_us`, `print`, `snapshot FILE.png`, `log FILE`, `load`, `abort`, `scenario NAME` (file name without `.scn`, or `#@name`), `wait_scenario`, `edge`, `edge_back`, `sample`, `filter TEXT`, `view model|plots`, `block ID`, `param NAME VALUE` (or `param NAME`: revert), `sense -1|0|1|2`, `print_param NAME`, `gates_overlay 0|1`, `collapse ID` (u, i, iw, e, gates, adc, cc, iwrap; without ID: expand all), `quit`. `snapshot` uses screencapture if the app has the screen recording permission, else it draws the view into a bitmap (then some controls are black).

### 9.8 Not done

- The toolbar and most sidebar texts of SwiftUI are not in the snapshots of the test script (only the scenario list, the plot, the log and the status bar).
- No export of the records to CSV from the app (use `trace` and `adc_log` commands).
- No markers for the events of the motor id sequence (plateau start, pulse number).

