# Motor power limit from the USB PD contract (2026-12-08)

## Change

The FOC servo had a fixed current cap of 2.5 A (FOC_I_MAX_CAP). The motor tests had a current limit from the PD contract current: i_run = min(i_max, 0.8 I_contract 0.85 VBUS / (kp |u|limit)). Both are removed.

The input current does not set the motor current directly. The bridge is a PWM converter: at low speed the motor voltage is small, and the motor current can be much larger than the input current. The limit is thus a power limit.

Now:

- Current limit: the config `motor_i_rated_ma` (peak phase current). `foc_set i_max` can set a lower value until a reboot. It cannot set a value above `motor_i_rated_ma`. Without the config value: 1 A (FOC) or `dyn_set i_max` (motor tests).
- Motor power limit: P = V_contract I_contract − 0.5 W (board power). No efficiency factor, no 80 % rule. The bridge loss is not in the model.
- Motor power model: P_m = kp R i² + kt ω i. kp R i² is the copper loss (kp 1.5 for 3 phases, 1 for 2 phases). kt ω i is the mechanical power (ω mechanical speed estimate, rad/s).
- Core 1 limits the current demand in each loop: b = kt ω, D = sqrt(b² + 4 kp R P). Positive limit i_hi = (D − b) / (2 kp R). Negative limit −i_lo, i_lo = (D + b) / (2 kp R). Each limit is at most i_max. In braking (ω i < 0) the mechanical power is negative, thus the limit is larger.
- Cost in core 1: one vsqrt and approx. 10 float operations per loop.
- Core 0 polls the PD contract while the FOC runs. A new contract voltage or current sets a new P (one float, `smol_ctl_set_p_max`).
- Without a contract current, or without a model R: no power limit (warning).

## Code

- `smol_motor_dyn_p_avail()` (smol_motor_dyn.c): P from the contract. `SMOL_MOTOR_DYN_BOARD_W` 0.5 W.
- `smol_ctl_k.p_c4` = 4 kp R P, `smol_ctl_k.p_h` = 1 / (2 kp R). `smol_ctl_control` clamps i_dem to −i_lo .. i_hi: current mode, motion law, pulse correction. The hold integrator keeps the i_max limit.
- `smol_ctl_s.p_lim_n`: loops with i_dem at the power limit (less than i_max). `foc_status` shows it.
- Motor tests: the same limit in the speed loop (speed levels, ramps, coasts) and in the J pulses (`_i_lims`, `_i_clamp`). The speed loop integrator stops at a limit. After a test: warning with the number of loops at the power limit. Spin test and angle alignment (open loop): the motor power kp u i must be in P, else the test does not start.
- Log lines: `foc: current limit 2.00 A (config motor_i_rated_ma)`, `foc: motor power limit 59.50 W (PD contract 20000 mV 3000 mA, minus 0.50 W board power)`, `foc: PD contract now ... mV ... mA: motor power limit ... W`.

## Sim tests

17HS16 model (R 1.3 Ohm, psi 4.5 mWb, 50 pole pairs, kt 0.225 N m/A, 2-phase), quadrature encoder model, scenario 10 with a_max 10000 rev/s², v_max 5 rev/s. Trace of the first move (1 rev), every 10th loop. P from the trace: kp R i_ref² + kt ω i_ref.

| Contract | P limit | Loops at the limit | Largest P (trace) | i_ref range |
|---|---|---|---|---|
| 20 V 3 A | 59.50 W | 0 | 5.69 W | −1.61 .. 1.19 A |
| 20 V 0.2 A | 3.50 W | 14 | 3.50 W | −1.69 .. 0.85 A |
| 20 V 3 A, then `set pd_i 0.2` in the run | 59.50 W, then 3.50 W | 14 | 3.50 W | −1.68 .. 0.84 A |

- The limit holds the power at 3.50 W. The braking current (−1.69 A) is larger than the motor-direction current (0.85 A), as the model gives.
- J estimate with the limit: 51.3 g cm² (without: 51.7 g cm²).

Scenario 08 (42BLF01, 3-phase, motor tests and FOC):

- 20 V 3 A: limit 59.50 W, no loops at the limit.
- 20 V 0.15 A: limit 2.50 W. The ramps had 616 loops at the limit (warning). Ramp J 24.68 g cm² (3 A: 24.62 g cm²). The ramps use the measured current, thus J stays correct.
- The scenario stops at its last line (`stop`: the sim has no such command). This was so before the change.

Scenarios 09 and 10: same results as the committed code (09: theta0 61.08 and 61.02 deg el. with the short `id_cal`, 10: 61.83 deg el.).

## Board 2 test (2026-12-08)

Runner `power-limit-board2/run.sh`, log `board2-power-limit-2026-12-08.log`. Only board 2 powered (hub ports 2 and 3 off). Firmware: the working tree with the power limit.

- PD contract 20 V 4.5 A: motor power limit 89.50 W. Current limit 1.90 A (config `motor_i_rated_ma`).
- FOC run 1, default limits (a_max 50 rev/s², v_max 2.5 rev/s): moves +1, −1 rev.
- FOC run 2, a_max 500 rev/s², v_max 5 rev/s: moves +3, −3 rev, speed 4 rev/s, speed 0. Position after the +3 rev move: x 3.0000 rev, e_x rms 0.89 counts.
- No loops at the power limit (as expected at 89.5 W). No fault, no overrun.

Loop end after the wrap (50 µs loop):

| Run | Mean | Max |
|---|---|---|
| Before (board2-enc-align-2026-12-08.log, FOC) | 41.80 .. 41.85 µs | 42.56 .. 42.57 µs |
| Run 1 | 42.16 µs | 42.90 µs |
| Run 2 | 42.17 µs | 42.85 µs |

The power limit adds approx. 0.33 µs. Margin to 50 µs: 7.1 µs.

## Open items

- The bridge loss and the board power are estimates. A measurement of the input power (BrainStem VBUS current) against the model can give a better board power and a bridge loss term.
- Higher motor power tests need a hub configuration that gives the full port power to one port.
- An operating envelope for the motion planner app: torque against speed from the PD power, the voltage limit (EMF) and the rated current.
