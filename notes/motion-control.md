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
- Position (since 2026-12-01): the segment start in Q16 counts (int64, from the motion origin) plus the displacement polynomial in Q8 counts (int32, 24.8) on the centered time x = 2u − 1 in Q31. Core 0 converts the coefficients (u^k = (x + 1)^k / 2^k) and rounds them. Then p(−1) = 0 exactly and p(1) = the end displacement within 1 LSB.
- Why fixed point: in the monomial basis on u, the terms of a segment cancel (rest to rest: 35, −84, 70, −20 × the displacement). A float sum of these terms has errors of several counts. On x ∈ [−1, 1], the terms are much smaller (rest to rest: sum 3.5 × the displacement), thus 32 bits are sufficient.
- One Horner step: `SMULL` (high word = p·x/2), then `ADD` with `LSL #1`: 3 instructions with the coefficient load (unrolled). Before: 64-bit Q16 on u in Q30, 19 instructions per step. No call to `__aeabi_lmul` (flash).
- Accuracy (test, random segments, all loops): error at most 0.026 counts, rms 0.004 counts, against the double polynomial. The float time u (24-bit) gives errors of the same size (up to 0.05 counts, more for long and fast segments).
- Range: the sum of |d_k| must be below 2^30 Q8 (256 rev). Rest to rest, this is approx. 73 rev per segment. A larger segment gives the push error "range".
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
  - Timed waypoints: through each waypoint at its time. Velocity, acceleration and jerk at a waypoint from the waypoints next to it (central differences of the positions, then of the velocities, then of the accelerations). Before 2026-12-01 the jerk was 0. Rest at the start and the end. All axes have the same knot times.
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

Rerun 2026-12-01 (24.8 position on the centered basis, waypoint jerk from central differences): all tests ok. Reference − plan max 0.013–0.022 counts. Following error rms / max: moves 1.6–2.1 / 6.7, timed waypoints 2.3–2.5 / 6.8, Lissajous 2.0–2.5 / 6.8 counts. Timed waypoints before the jerk change (same build otherwise): peaks v 1.66 rev/s, a 10.0 rev/s², j 106 rev/s³, following error rms 2.26–2.50 counts. After: a 10.1 rev/s², j 107 rev/s³, rms 2.25–2.49 counts. The default waypoints are 0.5 s apart, thus the knot jerk is small and the change has almost no effect there.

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

- With one request at a time, the host pushes one segment in approx. 2.3 ms or more. Thus segments shorter than approx. 2.5 ms run out. The firmware detected each underrun and braked. Section 8.1 has the cause and the fix.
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

### 8.1 Batches of short segments (2026-11-30)

**Host: `bl_push_batch`** (`board_link.c`). It writes up to 16 MOT_PUSH blocks (one message each, one sequence number each) in one write, then reads the replies in order. One MOT_PUSH needs approx. 30 bytes, so one block (64 bytes) holds only one. The device already processed several blocks that arrive together. The host sends a batch only if the queue has room for all of it (`free` of the last reply). A FULL result in a batch would remove one segment from the sequence.

**First test with batches** (firmware 968a535): 8 blocks took 10.9 ms and 16 blocks took 21.5 ms, approx. 1.35 ms per block. 2 ms segments in batches of 8 ran without a fault. 1 ms segments ran out (queue underrun after 54 to 84 segments).

**Cause:** the push check on core 0. 16 MOT_STATUS blocks in one write got all replies in 1.5 ms (raw protocol script). Thus the USB link is not the limit. `smol_mot_seg_peaks` (the limit check of each push, 65 points) evaluated the polynomial and its 3 derivatives in double precision. The RP2350 has no double-precision FPU. Approx. 70 double operations per point give approx. 1.2 ms per segment.

**Changes:**
- `smol_mot_seg_peaks`: the derivative coefficients are calculated once, scaled by 1 / T^k. The 65 points use single-precision float (Horner sums on the hardware FPU). In 100 000 random segments, the peaks agree with the double version to 9e-5 (relative). The app uses the same function for its preview check.
- `smol_bin.c`: the reply blocks of one run go out in one write (`_tx_flush`), not in one write each. Before the push fix, this changed the batch time only from 21.5 ms to 20.5 ms (16 blocks). It is not measured separately after the push fix.
- `SimTest.swift`: `--sim-test` in the signed app bundle loads the signed library of the bundle (the unsigned library of `sim/build` is rejected by the hardened runtime). All 5 sim tests give the same results as before.

**Board 1 test after the changes** (log `board1-motion-batch-2026-11-30.log`, new `id_dyn` after the flash: J pulses 47.17 g·cm², ramps 49.60 g·cm² set):

| Case | Batch | Batch round trip, median / max | Result | Following error rms / max, counts |
|---|---|---|---|---|
| ±2 rev in 2 s, 1000 segments of 2 ms | 1 | 0.8 / 2.2 ms | Done, both directions | 2.18–3.10 / 9.41 |
| ±2 rev in 2 s, 2000 segments of 1 ms | 8 | 2.2 / 8.3 ms | +2 rev: queue underrun after 1624 segments, brake, fault. −2 rev: done | 1.96–3.16 / 9.15 |
| ±2 rev in 2 s, 2000 segments of 1 ms | 16 | 3.8 / 5.2 ms | Done, both directions | 2.55–2.58 / 7.90 |
| 0.5 rev in 0.3 s, 300 segments of 1 ms | 8 | 2.2 / 2.7 ms | Done | 1.82 / 5.93 |

- One push alone now takes 0.8 ms round trip (before 2.3 ms). A batch of 16 takes 3.8 ms, thus 0.24 ms per segment.
- The underrun in the batch 8 case: the queue holds 24 to 32 ms of 1 ms segments. Thus the host did not push for more than approx. 24 ms. The slowest batch took 8.3 ms. The time of the status requests while the script waited for room is not recorded. The cause is not known.
- Loop end after the wrap: mean 44.4–45.2 µs, max 47.89 µs. No FOC fault and no loop overrun.
- `check_core1_ram.py`: no flash references.

### 8.2 Board 2 (42BLF01, 3-phase, 2026-11-30)

Log: `board2-motion-2026-11-30.log` (and the CSV files of the text console tests). Calibration with `id_dyn` (J 41.6 g·cm² from the ramps), then `foc_start` (`foc-servo.md` section 8.3). Limits: the defaults (v_max 5 rev/s).

Text console:

| Test | Result |
|---|---|
| `mot_move 2 1000` | done, error rms 6.58 counts, max 33.75 counts, \|i_q\| max 0.40 A |
| `mot_move -2 1000` | done, error rms 4.27 counts, max 21.28 counts |
| `mot_move 0.25 150` | done, error rms 2.22 counts, max 23.70 counts |
| `mot_move -2 600` | refused (limit: 7.3 rev/s) |
| 10 ms segments over the text console | queue underrun after 8 segments, brake, fault (as on board 1) |
| One segment to an end speed of 2 rev/s | queue underrun, brake to rest, hold |
| `mot_abort` during `mot_move 2 1000` | brake to rest, fault ABORT |

- `mot_move` is relative. `mot_push` positions are absolute from the origin of `mot_enable`. The first test runs pushed from 0 while the reference was at 2 rev. The limit check refused them correctly. The table has the repeats from the correct start.

Binary mode (`bl_push_batch`):

| Case | Result |
|---|---|
| 1 rev, 500 ms, 10 ms segments | done, error rms 3.08 counts, max 10.87 counts |
| −1 rev, 500 ms, 10 ms segments | done, error rms 4.00 counts, max 11.99 counts |
| 1 rev, 500 ms, 2 ms segments, batch 8 | done, error rms 3.01 counts, max 9.50 counts |
| −1 rev, 500 ms, 1 ms segments, batch 16 | done, error rms 3.97 counts, max 12.27 counts |
| 0.5 rev, 200 ms, 1 ms segments, batch 16 | push 83 refused (limit: peak 5.5 rev/s), then queue underrun, brake, fault |

- Loop end in motion mode: max 49.00 µs (text and binary tests). Board 1: max 47.9 µs. The limit is 50 µs. No overrun.

## 9. Not done, open points

- **2-board run with the app:** not done.
- **App board runner:** it pushes one request at a time (`bl_req`). It does not use `bl_push_batch` yet. This is sufficient for segments of 2 ms or more (section 8.1).
- **Underrun with 1 ms segments, batch 8:** one of 3 runs, cause not known (section 8.1).
- **RAM:** the queue (32 × 152 bytes) and the log (512 × 16 bytes) use approx. 13 KB. Since 2026-12-02 the calibration stages share one memory block (`stage2-lqg-plan.md` section 1.27). The free RAM after `.bss` (heap included) is now approx. 129 KB, before 6.6 KB. A queue of 64 and a log of 2048 now fit, but they are not changed.
- **FOC servo phases:** since 2026-11-30 the FOC servo also supports 3-phase motors (`foc-servo.md` section 8). Board 2 test: section 8.2.
- **Loop end on board 2:** max 49.00 µs in motion mode (3-phase), against the limit of 50 µs.
- **Log rate on boards:** `MOT_LOG_GET` gives 2 samples per round trip. At 1 kHz (log_dec 20) the app must make 500 round trips per second for each board. If the ring of 512 samples overflows, the app skips the lost samples. Use log_dec 40 or more if this occurs.
- **Bus time:** the sync uses one `GetBusFrameNumber` read for each board. Both boards must be on the same USB host bus.
