# Motion control: timestamped segment queue (2026-11-30)

Code: `firmware_rpico/src/smol_motion.c`, `smol_motion.h` (queue, core 0 and core 1), `smol_motion_seg.c`, `smol_motion_seg.h` (segment math, shared with the host), `smol_foc.c` (FOC mode "motion"), `smol_bin.c` (binary messages), `sim/src/sim_usb_time.c` (bus time of the simulator). Host app: `firmware_rpico/motion_app` (SmolMotion).

## 1. Segments

- A segment has a duration (1 ms to 1 s) and an end state: position, velocity, acceleration, jerk. The start state is the end state of the segment before it.
- The firmware makes the polynomial of degree 7 in u = t / T that has these 8 boundary values (septic Hermite). Thus position, velocity, acceleration and jerk are continuous at each boundary. The continuity does not depend on the host.
- A polynomial of lower degree with the same boundary values is the same polynomial. Example: a constant-jerk segment (cubic) of an S-curve. A long polynomial cut at any point gives two exact segments.
- Units: position nrev (1e-9 rev) from the motion origin, velocity nrev/s, acceleration nrev/s², jerk nrev/s³, time ns. All values are integers on the wire.
- Test (scratchpad, 10 000 random segments): the end conditions agree to 9e-15 of the term magnitude.

## 2. Time

- Start times are USB bus times (`smol_usb_time.h`). After the bus time sync, all boards on one USB bus have the same bus time. Thus 2 boards execute 2 axes at the same time.
- The reference of a loop is the polynomial at the bus time of the loop wrap plus the FOC state time (`t_ref_ns`, 33.7 µs).
- The first segment after rest has an explicit start time: at least 2 ms after now, at most 1 s after now and after the end of the queue. The next segments start at the end of the segment before them (start value −1).
- After a segment that ends at rest (v = a = j = 0), a later explicit start is allowed. The servo holds the position in the gap.
- Core 1 uses the low 32 bits of the bus time. The 1 s limits keep the int32 differences valid.

## 3. Core 1

- Queue: ring of 32 segments. Core 0 writes a slot, then increments the write index. Core 1 increments the read index when a segment ends.
- Position: Q16 counts (int64) on u in Q30, Horner sum in fixed point. The float sum of the large terms of a long segment has errors of several counts. The fixed point sum has none.
- The 64 × 32 bit product uses 2 UMULL instructions. There is no call to `__aeabi_lmul` (flash). `tools/check_core1_ram.py`: no flash references.
- Velocity (counts per loop) and acceleration (counts per loop²): float polynomials. They go to the LQR and to the acceleration feedforward, the same as in the position mode.
- Log: one sample each `log_dec` loops (default 40 in the firmware, the app sets 20): bus time, reference, following error, i_q demand. Ring of 512 samples.

## 4. Faults

| Fault | Cause | Action |
|---|---|---|
| queue underrun | The last queued segment ends and it does not end at rest | Brake at once with the brake acceleration (default 100 rev/s²) to zero speed, then hold |
| abort | `mot_abort` or `BIN_MSG_MOT_ABORT` | The same brake. The queued segments do not run. |
| servo stopped | FOC fault, `stop`, driver off | Motion mode off (the bridge is off) |
| servo not at rest in position hold | `mot_enable` while the position mode moves | Motion mode not entered |

- After a brake, the state is FAULT and the motor holds the position. `mot_enable` clears the fault. The new origin is the position reference at that time.
- The brake has a step in the acceleration. This is the only place where the jerk is not continuous.
- Push errors: state, queue full, duration, start time, limit (the velocity, acceleration or jerk of 64 samples is above `mot_set` v_max, a_max, j_max), range, no bus time.

## 5. Commands

Console (text, also the simulator):

| Command | Function |
|---|---|
| `mot_enable` | Motion mode on, origin at the position reference. The FOC servo must hold at rest. Also clears a fault. |
| `mot_disable` | Back to the position mode. Only at rest with an empty queue. |
| `mot_push <start ns \| +ns \| c> <dur ns> <p> <v> <a> <j>` | Add a segment (nrev units). `+ns`: from now. `c`: continuous. |
| `mot_move <rev> <ms> [lead ms]` | One rest-to-rest segment from the end of the queue |
| `mot_abort`, `mot_status`, `mot_log [from] [n]` | Brake, status line, log samples |
| `mot_set <v_max\|a_max\|j_max\|brake\|log_dec> <value>` | Limits in rev/s^k, log decimation in loops |

The FOC setpoint commands (`foc_pos` etc.) are refused in motion mode.

Binary messages (`smol_bin.h`, protocol version 2): `MOT_ENABLE` 0x0b, `MOT_PUSH` 0x0c, `MOT_STATUS` 0x0d, `MOT_ABORT` 0x0e, `MOT_LOG_GET` 0x0f (2 samples per reply), `MOT_SET` 0x10.

## 6. Host app SmolMotion

Build: `firmware_rpico/motion_app/build_app.sh [--open]` (also builds the simulator library).

- Profiles for 1 or 2 axes:
  - Moves: rest-to-rest moves. The axes start and stop together. Each move gets the shortest time within the v, a and j limits.
  - Timed waypoints: through each waypoint at its time. Velocity and acceleration at a waypoint from the waypoints next to it (central differences). Rest at the start and the end.
  - Lissajous: x = ax (sin(nx φ + px) − sin px), φ from 0 to 2π × cycles with a rest-to-rest polynomial. The knots (default each 10 ms) have the exact derivatives up to jerk.
- The planner splits intervals longer than 0.5 s. The preview uses the C segment code of the firmware (the same source file).
- Simulation: one copy of `libsmol_sim_api.dylib` per axis. The app steps the simulators together (20 ms steps), pushes the segments and reads `mot_status` and `mot_log`.
- Boards: one serial port per axis. Optional text commands first. Then binary mode, bus time sync (`GetBusFrameNumber` of the USB device with the serial number of the port, then `USB_SYNC`), limits, `MOT_ENABLE`. One thread per board during the run. The start time is the largest bus time now of the boards plus the start lead (default 200 ms).
- After a push error or an abort, the app sends the abort to all axes.
- Test modes: `SmolMotion --sim-test [moves spline lissajous underrun limit]` (headless), `SmolMotion --snapshot <png> [kind]` (renders the window after a simulated run).

## 7. Simulator results (17HS16 model, 2 axes)

Setup: `dyn_set theta0_deg 0`, `dyn_set j_gcm2 54`, `dyn_set psi_mwb 4.5`, `foc_start`.

| Profile | Segments | Reference − plan, max | Following error rms / max, counts |
|---|---|---|---|
| Moves (3 moves, 2.59 s, 3 rev/s) | 8 | 0.013 counts | 1.6–2.1 / 6.9 |
| Timed waypoints (2.0 s) | 4 | 0.001 counts | 2.2–2.5 / 6.7 |
| Lissajous circle (r 0.5 rev, 2.5 s) | 250 | 0.012 counts | 2.0–2.4 / 6.8 |
| Underrun (the second half not sent) | 124 | 0.012 counts | Brake, fault "queue underrun" on both axes |
| Limit (2.0 s circle, 3.44 rev/s > 3) | 200 | – | Push error "limit", abort, brake on both axes |

"Reference − plan" compares the firmware reference with the linear interpolation of the app preview. It includes the interpolation error.

- Without `dyn_set psi_mwb 4.5`, the FOC uses 3.5 mWb (the sim motor has 4.5 mWb). The following error then has a part proportional to the acceleration: 12 counts at 21 rev/s². The position mode has the same error. Thus it is a k_t error of the setup, not of the motion queue.

## 8. Board 1 test (2026-11-30)

Board 1 (17HS16, hub port 2, 20 V), firmware of commit 968a535, flashed with picotool. Hub port 1 (board 2) off during the test.

Start after a reboot: `drv_en`, `id_dyn` (calibration: spin test, J pulses, speed levels, ramps, coasts), `foc_start`, `mot_enable`. Log `board1-motion-cal-2026-11-30.log`, motion logs `board1-motion-cal-2026-11-30-*.csv` (index, bus time, reference counts, following error counts, i_q A), log at 100 Hz (`mot_set log_dec 200`).

Calibration: J pulses 46.30 g·cm² (sd 1.34), then the ramps 46.19 g·cm² (set, the FOC J_0), psi_m 3.9687 mWb, coast tau_c 12.63 mN·m, B 0.143 mN·m·s.

An earlier run on the same day (`board1-motion-2026-11-30.log`, `board1-motion-2026-11-30-*.csv`) had J set by hand (`dyn_set j_gcm2 54`), not from the calibration. Its results are not used.

Text console tests (`mot_move`, `mot_push`, `mot_abort`):

| Test | Result | Following error rms / max, counts | \|i_q\| max |
|---|---|---|---|
| `mot_move 2 1000`, `mot_move -2 1000` (peak 4.4 rev/s) | Done, hold at the target | 1.85–2.20 / 11.92 | 0.24 A |
| `mot_move 0.5 300`, `mot_move -0.5 300` | Done, hold at the target | 1.35–1.43 / 8.54 | 0.19 A |
| Abort at approx. 0.5 s in `mot_move 2 1000` | Fault "abort", brake to rest, hold at 1.405 rev | 1.38 / 5.32 | 0.18 A |
| Underrun: one segment, 0.1 rev in 100 ms, end speed 2 rev/s | Fault "queue underrun", brake to rest, hold at 0.1199 rev (expected 0.1 + 2² / (2 · 100) = 0.12) | 0.94 / 4.26 | 0.14 A |

- In the earlier run, `mot_move 2 600` (peak 7.3 rev/s) gave push error "limit" (v_max 5 rev/s), and the brake deceleration in the log was 100 rev/s².
- Hold: e_x rms 0.89 counts in the position mode, 0.86–0.96 counts in the motion mode.
- The text console needs approx. 200–250 ms for each `mot_push`. If many lines come at once, it loses input. Thus the text console cannot feed short segments. A test with 10 ms segments over the text console gave a queue underrun after 3 to 5 segments (brake and fault as designed).

Binary mode tests (`board_link.c` of the app, from a script: `MOT_SET`, `MOT_ENABLE`, `MOT_PUSH` with the queue kept full, `MOT_STATUS`, `MOT_LOG_GET`). Each case is one rest-to-rest move, cut into segments of equal duration:

| Case | Result | Push round trip, median / max | Following error rms / max, counts |
|---|---|---|---|
| ±2 rev in 2 s, 200 segments of 10 ms | Done, all 200 segments, hold | 1.2 / 3.4 ms | 2.85–3.02 / 10.33 |
| ±2 rev in 2 s, 1000 segments of 2 ms | Queue underrun after 192 and 193 segments, brake, fault | 2.3 / 2.6 ms | 1.27–1.80 / 6.65 |
| ±0.5 rev in 0.3 s, 300 segments of 1 ms | Queue underrun after 54 segments, brake, fault | 0.4 / 2.5 ms | 1.07–1.12 / 3.69 |

- With one request at a time, the host pushes one segment in approx. 2.3 ms or more. Thus segments shorter than approx. 2.5 ms run out. The firmware detected each underrun and braked.
- No FOC fault and no loop overrun in all tests.

**Loop end after the PWM wrap** (`loop_end_delay`). The loop must end before the next wrap, 50 µs after its wrap (`timing-review.md` 16.3).

| Mode | Mean, µs | Max, µs |
|---|---|---|
| Position mode, hold | 43.24 | 44.67 |
| Motion mode, hold | 44.24 | 45.71 |
| Motion mode, text console moves, abort, underrun | 44.2–44.6 | 47.65 |
| Motion mode, 10 ms segments (binary) | 44.86–45.19 | 47.65 |
| Motion mode, 2 ms and 1 ms segments (binary, until the underrun) | 44.22–44.53 | 47.65 |

- Motion mode adds approx. 1.0 µs to the mean loop end in hold. The max loop end in motion mode is 47.65 µs in all cases, also with a segment change each 20 loops (1 ms segments). Thus the segment changes do not increase the max.

## 9. Not done, open points

- **2-board run with the app:** not done.
- **Shortest segment from the host:** the binary push is one request at a time (section 8). Segments below approx. 2.5 ms need more than one request in flight, or more segments in one message.
- **RAM:** the queue (32 × 152 bytes) and the log (512 × 16 bytes) use approx. 13 KB. The free RAM after `.bss` (heap) is now 6.6 KB, before approx. 19.7 KB. A queue of 64 and a log of 2048 do not fit.
- **FOC servo phases:** the FOC servo supports 2-phase motors only. Thus board 2 (42BLF01, 3-phase) cannot run the motion mode.
- **Log rate on boards:** `MOT_LOG_GET` gives 2 samples per round trip. At 1 kHz (log_dec 20) the app must make 500 round trips per second for each board. If the ring of 512 samples overflows, the app skips the lost samples. Use log_dec 40 or more if this occurs.
- **Bus time:** the sync uses one `GetBusFrameNumber` read for each board. Both boards must be on the same USB host bus.
