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
- DRV_EN low or L low: both FETs off.
- `c_node` (default 680 pF) sets the dead-time behavior at small currents (section 7.1).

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
  - 1 table: e and σ are E and sd of the measured table (`cal16.npz`, exported to `data/amp_cal16.csv`) at the equivalent cc of τ. A rise uses the sample-0 column at cc = τ + hold_early + edge delay. A fall uses the sample-1 column at cc = 1250 − (τ + hold_early + edge delay). The lookup clamps cc to the table range 25 to 1225. There are no other terms and no other conditions. Without a commanded edge since the driver enable, there is no cc, thus e = 0 and σ = 0. The mode needs the table (`-a` or `amp_table`), else the simulator stops.
- The zero offsets (constant), the ADC noise and the quantization are the same in the 2 modes.

### 4.4 Supply

VBUS is a constant (default 20 V). A bus capacitor model is a later item.

## 5. Outputs

- The firmware log (`info_println` and others) to stdout, with the simulated time.
- A trace file (CSV): per loop or per step, the terminal voltages, the currents, the ADC samples, θ, ω.
- An ADC log (CSV): each sample with the code, the voltage, the true current and the error.
- A plot tool is not written yet.

## 6. Not in the model (first version)

- Execution time of the IRQs and the ADC read race.
- Static high at 17 V and the floating high side after a too-short low pulse (`amplifier-recovery.md` 3.4).
- Edge coupling from the other phases into a sense channel.
- Magnetic saturation, eddy current loss (frequency-dependent L), temperature.
- The AS5047D delay and INL (the encoder gives the ideal angle, with a 14-bit quantization).
- Nonlinear Coss, gate charge and the Miller plateau. The switching is a linear ramp. The swing in the dead time uses a constant capacitance.
- Reverse recovery, bus and PCB parasitics, and the shunt inductance.
- The amplifier as a circuit (bandwidth, common mode, saturation). Its effects come only from the measured table.
- The low-state drift (`amplifier-recovery.md` 3.7), the error while a half bridge is off, and the noise while the driver is off.

## 7. Findings

### 7.1 Dead time at small currents

- After a FET turns off, a small current cannot charge `c_node` to the other rail in the dead time. A large current clamps the terminal immediately.
- Thus the volt-second loss in the dead time depends on the current and on `c_node`. At the motor id currents (approx. 10 mA), the apparent L changes much with `c_node`.
- `id_pulse`, 17HS16 (true L of the A-B winding 1.55 mH), ideal sense mode, 20 V:

| `c_node` | 0 | 100 pF | 300 pF | 680 pF | 1.5 nF |
|---|---|---|---|---|---|
| L | 15.7 mH | 13.0 mH | 6.64 mH | 3.00 mH | 2.11 mH |

- `id_dc` at duty 0.02 (cc 25): R pair 3.06 Ω for a 1.1 Ω coil. Approx. 65 ns of high time remains after the turn-on delay.

### 7.2 Sample 0 shows no current on the board

- In all board pulse tests, sample 0 (terminal high) gives d ≈ 0. Only sample 1 shows the current (auto5 at W 3000, A->B: A1 12.05 mA, B1 −13.62 mA).
- Probable cause (not confirmed): the TMC6200 amplifier measures the current only near 0 V common mode.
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

### 7.4 Firmware

- `smol_servo_loop.c:34` `irq_get_pending_fast`: `0 != ispr & 1 << n` is `(0 != ispr) & (1 << n)`. Thus the overrun assert does not fire for an IRQ number whose bit is not 0.

## 8. Use

```
cd firmware_rpico/sim
cmake -S . -B build && cmake --build build
./build/smol_sim -c configs/board.cfg -c configs/stepper_17hs16.cfg -s vbus=15.2 \
    -e "start; wait_idle; drv_en; id_cal; wait_idle 120000; id_auto 2048; wait_idle 120000"
```

- `-c file`: parameter file (lines "name value", and "amp_table path"). `-s name=value`: one parameter. `-p`: print all parameters.
- `-e "cmd; cmd"` or a script file: the commands (see `_command` in `sim_main.c`). `SIM_STATS=1` prints the step count at the exit.
- The sequence above takes approx. 9 s (41 s simulated).

### 7.5 Table lookup: commanded edge, not the simulated crossing

- The first table mode read E at the time since the simulated VBUS/2 crossing. That crossing moves with the current direction because of the dead-time swing (section 7.1). At the motor id currents (approx. 20 mA), the swing reaches VBUS/2 at about the end of the dead time, so the crossing time is sensitive to the current.
- E of A sample 1 is steep near the zero point: 7.6 mA per clock between cc 600 and 650 (B1 and C1: approx. 2–3 mA per clock, sample 0: flat).
- Result in `id_pulse 0 3000 256`, A sample 1, plateaus only: E was 726 mA and 774 mA in P1 (+27 mA and +21 mA), and 793–806 mA in the other plateaus. This error follows the current, thus the plateau differences do not remove it. The firmware got A1 −5.56 mA for a true current of approx. +19 mA, and `id_auto 2048` gave A-B 54.5 mH (with sample 0 at zero current).
- The table is E against the commanded cc, measured at approx. zero current, so it already holds the real edge timing. The lookup now uses the commanded edge. Then E is 805.8 mA in all plateaus, and A1 is 17.29 mA.

