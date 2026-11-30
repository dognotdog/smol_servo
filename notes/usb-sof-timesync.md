# USB SOF time base (RP2350)

Bench test 2026-11-23, firmware `firmware_rpico/src/smol_usb_time.c`. The board was on Acroname USBHub3c port 1, with a macOS host. The board is a full-speed USB device.

## Method

The RP2350 USB controller has a free-running 21-bit counter of clk_usb (48 MHz). `SOF_TIMESTAMP_RAW` (0x100) gives its value now. `SOF_TIMESTAMP_LAST` (0x104) gives its value at the last SOF. The counter wraps every 43.7 ms.

clk_sys (150 MHz, the source of TIMER1) and clk_usb come from the 12 MHz XOSC through two PLLs. The ratio is exactly 25/8. The map has one constant C:

    8 * t_timer1 = 25 * n_usb + C

Calibration does n triple reads with interrupts off: `TIMELR`, `SOF_TIMESTAMP_RAW`, `TIMELR`, then `TIMEHR` (latched by the second `TIMELR`). Each triple gives an interval for C:

    8 * t0 - 25 * u - 25  <  C  <  8 * (t1 + 1) - 25 * u

The firmware uses the center of the intersection of all intervals. A delay of a different length before each triple moves the clk_sys/clk_usb phase.

The firmware accepts a triple only if `TIMELR` to `TIMELR` is 4 ticks or less (`SMOL_USB_TIME_MAX_READ_TICKS`). It reads triples until n triples are accepted, or until it did 4 * n reads.

The firmware calibrates with 8 accepted triples in `tud_mount_cb()` and `tud_resume_cb()`. These callbacks run in `tud_task()`. The log output goes to the main loop, because stdio_usb holds its mutex in `tud_task()`.

Console: `usb_time` prints the statistics. `usb_time <n>` calibrates now with n triples (1..256), then prints.

## Results

### Read width (TIMELR to TIMELR)

- 93 % of reads: 4 ticks (26.7 ns).
- The other reads: 6 to 8 ticks, or 25 to 28 ticks, and once 52 ticks. Interrupts were off, so bus contention (core 1, DMA) is the probable cause.
- The wide reads give wide intervals, so the intersection ignores them.

### C from one calibration

| Triples | Intersection width | Error versus the previous 256-triple calibration |
|---|---|---|
| 1 | 54.2 ns | -12.9 to +5.4 ns |
| 8 | 35.0 to 39.2 ns | approx. +-2.5 ns |
| 32 | 34.2 to 35.8 ns | 0 to 0.4 ns |
| 256 | 34.2 ns | +-0.4 ns (the resolution of the estimate) |

- The intersection does not become narrower than 34.2 ns, also with 256 triples. The phase dither does not cover all positions. Probably the RAW read time through the clock-domain synchronizer depends on the clk_usb phase.
- Thus the absolute error of C is in +-17 ns. This method cannot find a smaller bound. The error is constant for one calibration. It is possibly the same on all boards, but it can possibly change with the PLL phase after each boot. This is not verified.
- 32 triples are sufficient. I estimate approx. 10 us with interrupts off for 32 triples, and approx. 80 us for 256 triples. I did not measure these durations.

### 8 accepted triples (reads wider than 4 ticks rejected)

Bench test 2026-11-23, 26 calibrations (1 at mount, 25 from the console, approx. 1.2 s apart):

- Reads for 8 accepted triples: 8 reads 17 times, 9 reads 7 times, 10 reads 2 times.
- Intersection width: 34.2 to 41.7 ns (256 triples: 34.2 ns).
- Difference between two sequential calibrations: RMS 1.5 ns, -3.3 to +2.1 ns, mean -0.2 ns. If the errors of the two calibrations are independent, the error of one calibration is approx. 1.1 ns RMS.
- This is small compared with the +-17 ns bound of the bias, and with the SOF jitter of up to approx. 100 ns.

### Drift of C

- 30 calibrations, one every 4.3 s: each calibration predicted the next one to +-0.4 ns. 24 errors were negative and 6 were positive. The sum is approx. -7.5 ns in 150 s.
- Once, a calibration predicted the next one with an error of +7.1 ns after 39 s.
- The probable cause is a slow phase wander between PLL_SYS and PLL_USB, for example with temperature. This is not verified.
- Thus a calibration only at connect can have an error of some ns after some minutes. Decision 2026-11-23: this is not significant. The firmware calibrates only at mount and resume.
- C is necessary because the 25/8 ratio gives only the rate of one counter against the other, not the offset. TIMER1 starts at boot, and the USB counter starts at the USBCTRL reset. Without C, a `SOF_TIMESTAMP_LAST` value has no TIMER1 time.

### Reset of the counter

- A disconnect and connect of the USB data lines (BrainStem `setDataHSEnabled` on port 1, 1.5 s off, VBUS stays on) caused a bus reset and a new enumeration. The mount callback ran.
- The previous calibration predicted the new calibration to 0.4 ns. Thus the counter did not reset at the disconnect, bus reset or enumeration.
- A USBCTRL block reset (TinyUSB init/deinit) clears the counter. In the current firmware, that occurs only at boot.
- Not tested: USB suspend and resume.

### SOF timing

- Device XOSC versus the host frame clock: +510 to +520 ppb over 7000 to 47000 frames.
- Over intervals of approx. 45 frames, the time between two single SOF timestamps differs from the linear fit by 0, +-21, +-62, +-83 or -106 ns. These values are multiples of approx. 21 ns (one clk_usb period). The two SOFs of one interval have jitter, and this test cannot separate them.
- The source of this jitter is not known. Possible causes are the host controller, the transaction translator of the hub, or the SOF detection in the device.
- For a common time base between devices, fit a line through many SOF timestamps. Do not use a single SOF.

## SOF tracking: Kalman filter

The main loop (core 0) reads (frame number, `SOF_TIMESTAMP_LAST`) and converts `LAST` to TIMER1 time with C. Each new SOF goes into a Kalman filter with a random-walk model:

    T(n + 1) = T(n) + 1 ms + r(n) + w_t     (offset random walk, KF_Q_OFFSET = 3e-4 ns^2 per frame)
    r(n + 1) = r(n) + w_r                   (rate random walk, KF_Q_RATE = 1e-7 (ns/frame)^2 per frame)
    y(n) = T(n) + v                         (SOF jitter, KF_SOF_SIGMA_NS = 40 ns)

- T(n) is the TIMER1 time of the SOF of frame n. r is the frame period error of the device clock (1 ns per frame = 1 ppm).
- If the main loop misses frames, the filter does one step of dn frames. The 11-bit frame number is extended with the elapsed TIMER1 time.
- Innovations larger than 6 sigma are rejected. After 20 rejects in sequence, the filter resets and keeps the bus frame offset.
- A mount or resume resets the filter and clears the sync.
- `usb_sync <host frame>` sets the bus frame offset, a multiple of 2048. The host frame number must have the same low 11 bits as the SOF frame number.
- Two functions convert a TIMER1 time to bus time in ns (bus frame * 1e6 + fraction, 1 ns resolution). `smol_usb_time_is_synced()` tells if the bus frame offset is set. Do not call them from an ISR or core 1: a concurrent filter update can give a wrong value.
  - `smol_usb_time_bus_ns64()`: 64-bit TIMER1 time in, int64 bus time out.
  - `smol_usb_time_bus_ns32()`: low 32 bits of TIMER1 in, low 32 bits of the bus time out. The result wraps every 4.29 s, so use it for differences. It uses 32-bit math only, and it is valid if the TIMER1 time is less than 2^31 ticks (14.3 s) from the last SOF.
  - `smol_usb_time_bus_ns32_safe()`: the same result as `bus_ns32()`. It is in RAM, and it is safe to call from core 1 and from ISRs.
    - After each SOF and each sync, the core 0 main loop writes a snapshot of the filter into the slot that readers do not use, then increments a sequence number. The snapshot has the SOF TIMER1 low word, the bus time low word, an offset in ns, and the scale.
    - A reader copies the slot of the current sequence number, and copies again if the sequence number changed. An ISR on core 0 that interrupts the write reads the other slot, so it does not wait.
    - The function makes no calls (rounding is inline, because `lroundf` is in flash). It uses the hardware divider and FPU instructions only.
- Math: the filter uses float, because the M33 FPU has single precision only. Double goes through the DCP and is slower. The float values stay small: |tau| < 1 ns, and the innovation is a 32-bit difference. base8, the frame numbers and the bus time are integers. The SOF counter unwrap and the frame number use 32-bit math. A 64-bit path is used only after a main loop gap of more than approx. 14 s, or in `bus_ns64()` for a time more than approx. 1.8 s from the last SOF.
- Console: `usb_sync` prints the state and the statistics since the last print, then clears the statistics.

### Bench test 2026-11-23 (100 s, one board)

- Innovation RMS: 26 to 31 ns. Maximum: 149 to 181 ns. No rejects.
- Histogram of |innovation| in 20 ns bins: approx. 72 % below 20 ns, 16 % at 20 to 40 ns, 2 % at 40 to 60 ns, 6 % at 60 to 80 ns, 2 % at 80 to 100 ns, fewer above. The jitter has two groups, near 0 ns and near 60 to 100 ns. This is not a Gaussian distribution. A FS bit time is 83 ns, which is possibly related.
- Rate: 368 to 467 ppb. The estimate changed by up to approx. 50 ppb between prints 3 s apart. The filter gives a rate sd of 7 ppb, so the model does not agree with the data. Possible causes: the jitter is correlated over many frames, or the host frame clock changes. This is not known.
- Offset sd from the filter: 2.5 ns. Because the model does not agree with the data, the real offset error is possibly larger.
- Update time: approx. 3200 to 4900 TIMER1 ticks maximum (21 to 33 us), with double-precision math on core 0. The first update window had 14400 ticks.
- The main loop missed approx. 2 frames per second (gaps). The filter handles them.
- `usb_sync 1234567` gave a bus frame offset of 1136640 (555 * 2048).

### Bench test 2026-11-23, float version (30 s after a reset, one board)

- Update time: 364 TIMER1 ticks minimum (2.4 us, probably without interrupts), 769 to 945 ticks maximum (5.1 to 6.3 us). The first window after boot had 4838 ticks. The double version had 3200 to 4900 ticks maximum.
- Innovation RMS: 27.7 to 28.3 ns (32.8 ns in a short window). Histogram: the same two groups as the double version. No rejects.
- Rate: 132 ppb at 7 s after the reset, then 155, 253, 346, 460 and 545 ppb at 29 s. The probable cause is the XOSC warm-up after the reset. This is not verified.
- `usb_sync 1234567` gave a bus frame offset of 1214464 (593 * 2048). The bus time then continued from approx. 1235138 ms.
- `bus_ns32` against the low 32 bits of `bus_ns64`, for 29 TIMER1 times from now - 14 s to now + 14 s, at 5 prints: difference 0 ns.
- `bus_ns32_safe` against `bus_ns32`, the same 29 times, at 4 prints: difference 0 ns. The snapshot write adds approx. 70 ticks (0.5 us) to the update time (minimum 434 ticks).
- Fixed in the same change: the 64-bit TIMER1 read used `TIMERAWH` and `TIMERAWL` without a latch. Near a carry of the low word (approx. every 28.6 s), the time hint could be 2^32 ticks wrong. The new read reads the high word again until it does not change.

### Test of `bus_ns32_safe()` from core 1 and ISRs, 2026-11-23

Console (`DEBUG_USB_TIME_TEST` only): `usb_time_test <s>` calls `smol_usb_time_bus_ns32_safe()` for s seconds from three contexts, then prints the result:

- the core 1 idle loop (`main.c`), as fast as possible
- a core 0 timer ISR, every 50 us (`add_repeating_timer_us`)
- the core 1 servo loop ISR (`smol_servo_loop_irq_handler()`), at the start of each loop

The test and the probe calls are compiled only with `DEBUG_USB_TIME_TEST` (`smol_servo_parameters.h`).

Check: between two calls of the same context less than 10 ms apart, the bus time must change by 20/3 ns per TIMER1 tick. A torn snapshot gives an error of approx. 1 ms. The test also counts the retries of the snapshot copy, and the calls during a snapshot write. `tools/check_core1_ram.py` finds no flash references in the probe or the function.

Result, 60 s, synced:

| Context | Calls | Bad (> 100 ns) | Error | Calls during a snapshot write |
|---|---|---|---|---|
| core 1 idle loop | 29716884 | 0 | -1..1 ns | 12418 |
| core 0 timer ISR | 1200007 | 0 | -1..1 ns | 375 |
| core 1 loop ISR | 1200007 | 0 | -1..1 ns | 555 |

- 5843 snapshot retries in all contexts. Thus the retry path ran.
- The core 0 ISR interrupted a snapshot write 375 times, with no error. Thus a reader on the same core as the writer reads the other slot correctly.
- The error of -1..1 ns is the rounding to 1 ns.
- A 20 s test gave the same result (0 bad, -1..1 ns, 2146 retries).

### Next steps for the filter

- Log the raw SOF residuals, and calculate the Allan deviation. Use it to set KF_Q_RATE, KF_Q_OFFSET and KF_SOF_SIGMA_NS, or to add a state for correlated jitter.

## Two-board test with the scope, 2026-11-29

Board 1 (58F27A2B75136A06) on Acroname hub port 2, board 2 (33FCAA4CC6FFFAB1) on port 1. Same hub, same firmware. Bridge off, servo loop running (state OFF). Scope digital inputs: D0 = board 2 GPIO 13, D8 = board 1 GPIO 13.

### Method

- Test build: `DEBUG_USB_TIME_PULSE_GPIO 13` (`smol_servo_parameters.h`, off by default). Built in `firmware_rpico/build-pulse` with `-DDEBUG_USB_TIME_PULSE_GPIO=13` added to `CMAKE_C_FLAGS`. GPIO 13 then replaces the PWM IRQ marker.
- Console: `usb_pulse 1` starts the pulses, `usb_pulse` prints the statistics.
- After the sync, the core 0 main loop outputs a pulse at each bus time k * 1 ms + 0.5 ms. Width 2 us, and 6 us if k % 16 == 0. Both boards have the same frame numbers mod 2048, thus the wide pulses identify the same frame on both boards.
- First version: the main loop did a pulse only if it came back within 200 us before the edge. Approx. 40 % of the frames had no pulse (estimated main loop period approx. 340 us, not measured). Final version: TIMER1 alarm ISR, a pulse in each frame (see "Pulse from a TIMER1 alarm").
- Sync: `usb_sync 2000000` on both boards, then 60 s of wait (XOSC warm-up after a reset).
- Captures: 20 captures of 0.24 s (8 ns per sample, digital only), 2 s apart, then one capture of 1.07 s. Scripts (scratchpad): `tools/cap_dig.py`, `tools/ana_sof.py` (pairs), `tools/ana_res.py` (each board against a line fit on the scope clock).

### Pulse output: problems and fixes

The first versions had errors in the pulse output itself, not in the bus time. Each fix was verified on the scope.

1. Poll on TIMER1 (`timerawl`): steps of 56 to 200 ns, for some phases of the servo loop. Probable cause: bus stalls of the TIMER1 read. Fix: wait on the core cycle counter (DWT CYCCNT, no bus access). A pair CYCCNT, TIMER1, CYCCNT gives the offset. 96 % of the pairs are 7 cycles, the others 9 to 15+. The firmware accepts only 7-cycle pairs.
2. Check: CYCCNT - TIMER1 at the pair is constant (board 1: 0 cycles change in 76414 pulses, board 2: -1 cycle in 573 of 74983).
3. Map check: at each pulse, the firmware calculates the bus time of a fixed TIMER1 time again (new each second). Change between two pulses: -3..+3 ns, no jumps larger than 5 ns. Thus the bus time map is smooth.
4. Poll loop quantization: a loop of load CYCCNT, compare, branch takes approx. 6 cycles. The edge was then 0..5 cycles (0..40 ns) late, and the delay changed slowly with the target phase: a sawtooth with steps of 40 ns on the scope. Fix: poll until 40 cycles or fewer are left, read CYCCNT once, then jump into a sled of 64 single-cycle instructions (`mov r8, r8`). The jump point gives a constant delay to the SIO write. Check: CYCCNT after the SIO write minus the target is 12..16 cycles (12 or 13 in 97 %).
5. GCC inlined the static `__not_in_flash_func` functions into their caller in flash (`smol_usb_time_run()`). Thus the code ran from flash, not from RAM. `__no_inline_not_in_flash_func` keeps them in RAM. The pre-existing `_sample()` (calibration, interrupts off) is possibly inlined into `smol_usb_time_calibrate()` in flash in the same way: it has no symbol of its own. Not changed.

### Result (main loop version, approx. 35 % of the frames as pairs)

| Value | Result |
|---|---|
| Pairs (20 captures, approx. 60 s) | 1659, all wide pulses agree |
| Board 1 - board 2, mean | +1.4 ns |
| Board 1 - board 2, sd (all pairs) | 7.1 ns |
| Board 1 - board 2, max abs | 24 ns (p1 -16 ns, p99 +16 ns) |
| Mean of each capture | -13.1..+7.4 ns, sd 4.4 ns |
| 1.07 s capture, 50 ms means | -10..+5 ns |
| Each board against a line fit, rms in one capture | 2.3..6.4 ns |
| Rate of the two bus times, difference in one capture | mostly less than 50 ppb |

- The scope samples at 8 ns, thus each edge has a quantization of approx. 2.3 ns rms. The difference of two edges has approx. 3.3 ns rms from the scope only.
- The filters had no rejects and no resets during the test. Innovation rms 28 ns on both boards.
- Thus the bus times of the two boards on the same hub agree to approx. 7 ns rms, within +-24 ns. A part of this is the scope and the edge output.
- This test does not measure the absolute error against the host frame time. A constant offset that is the same on both boards (bias of C, SOF detection delay, hub delay) is not visible in the difference.
- Before the fixes, an earlier run had a difference of up to 200 ns. That was the pulse output, not the sync (see above).

### Pulse from a TIMER1 alarm (all frames)

- TIMER1 alarm 0 (core 0, `TIMER1_IRQ_0`, priority 0) starts 20 us before each edge. The ISR (in RAM) has all interrupts off until after the edge. It calculates the edge time with `smol_usb_time_bus_ns32_safe()`, does the pair read and the cycle-exact edge, then sets the alarm for frame k + 1.
- The main loop only starts the chain. It starts it again if the ISR did not run within 2 ms after the alarm time.
- Accounting in the firmware (`usb_pulse`): each frame from the first edge to the last ISR run is a pulse, a late frame (less than 2 us left at the ISR start), or a lost frame (before a restart). Frames that are none of these are printed as "not accounted".
- Interrupts are off for approx. 22 to 26 us in each 1 ms (approx. 2.5 % of core 0).

Run 2026-11-29 (both boards, approx. 3.7 min from the start of the pulses):

| Value | Board 1 | Board 2 |
|---|---|---|
| Frames | 222763 | 222759 |
| Pulses | 222763 | 222759 |
| Late, lost, not accounted | 0, 0, 0 | 0, 0, 0 |
| Chain starts | 1 | 1 |
| ISR start to edge, minimum | 16.7 us | 14.4 us |
| Edge delay (CYCCNT after the SIO write - target) | 12..17 cycles (12 or 13 in 94 %) | 12..17 cycles (12 or 13 in 93 %) |
| CYCCNT - TIMER1 offset change | 0 cycles, -1 cycle in 0.4 % | 0 cycles, -1 cycle in 0.8 % |
| Map check | -1..+2 ns, no jumps | -1..+1 ns, no jumps |

Scope (`tools/ana_gaps.py`): 20 captures of 0.24 s and one of 1.07 s, after 60 s.

- Each board: 5872 edges of 5872 expected, no interval other than 1 ms (+-1 us), the wide pulses every 16 frames with no error.
- Pairs: 5872 of 5872, all wide pulses agree.

| Value | Result |
|---|---|
| Board 1 - board 2, 20 captures (4800 pairs) | mean -1.0 ns, sd 7.5 ns, max abs 24 ns (p1 -16, p99 +16 ns) |
| Mean of each capture | -7.3..+13.0 ns, sd 4.8 ns |
| 1.07 s capture (1072 pairs) | mean -1.5 ns, sd 5.4 ns, max abs 16 ns, 50 ms means -6.2..+3.4 ns |
| Values of the difference (8 ns steps) | -24: 38, -16: 193, -8: 1400, 0: 2090, +8: 865, +16: 213, +24: 1 |

- The result agrees with the main loop version (sd 7.1 ns). Thus the frames that had no pulse in that version did not hide a different behavior.
- Each frame in the captures has a pulse on both boards. Thus the result includes all frames, not a sample.

### Long test, 54 min, 2026-11-29

Bridge off, both boards on the same hub. C from the calibration at mount only (no new calibration in the test). Planned 60 min, stopped by the user after 54 min.

- Scope: a capture of 0.24 s (8 ns per sample) every 30 s, 108 captures. The board consoles were logged (`t_chip` each second, and the counters every 5 min).
- Pulses: board 2 3230943, board 1 3237493 frames, all pulses. 0 late, 0 lost, 0 not accounted. Map check: the bus time of t_ref changed by −2..+2 ns, 0 jumps.
- Scope: 25920 pairs (all expected pairs), all marks agree, 0 bad intervals.
- Board 1 − board 2, all pairs: mean −0.82 ns, sd 6.65 ns, min −32 ns, max +24 ns, p0.1 −24 ns, p99.9 +16 ns.
- Capture means: −8.9..+5.5 ns, sd 2.5 ns. Capture sd: median 5.8 ns, max 9.0 ns.
- Drift of the capture mean: +0.005 ns/min (fit). First 10 min: −0.73 ns, last 10 min: −1.17 ns. Each 5-minute mean: −2.25..+0.32 ns.
- Thus there is no wander of C that is larger than approx. 1 ns in 54 min. The earlier C drift (approx. −7.5 ns in 150 s, 2026-11-23) was probably in the C estimate, not in the clocks. This is not verified.
- Temperature: board 2 30.3..32.2 °C, board 1 27.0..28.9 °C (5-minute means at start and end equal within 0.1 °C). The test does not show a temperature effect, because the temperature did not change.
- Filter rate: board 2 −49 to −359 ppb, board 1 +89 to −225 ppb. Both changed by approx. −310 ppb in the same direction: probably the host frame clock. The filter tracked it.

### SOF jitter of each frame, 2026-11-29

Bridge off, both boards on the same hub (Acroname, ports 1 and 2). Binary message `SOF_LOG_START` (smol_bin.c) starts a log of each SOF at a bus frame that the host selects. Host tool: `usb_time_host bsof <runs> <count> <csv> <serial:port>...`.

- Log: in `_kf_sof()`, for each processed SOF, the frame step dn (8 bits) and the deviation from dn x 1 ms (int16, TIMER1 x 8 units, 0.83 ns). The SOF time is `SOF_TIMESTAMP_LAST` (hardware, 48 MHz), converted with C. Thus the main loop delay does not change the time.
- Test: 10 runs of 2048 frames, the same start frame on both boards. 20480 SOFs on each board, 0 saturated entries.
- Analysis: for each run and board, a line fit of the SOF time against the frame. Robust fit: frames with a residual larger than 30 ns are not used in the fit.

| Value | Board 2 | Board 1 |
|---|---|---|
| Core frames (residual within +-40 ns): rms | 10.6 ns (18426 frames) | 10.6 ns (18415 frames) |
| Late frames (residual > +40 ns) | 2054 (10.0 %) | 2065 (10.1 %) |
| Late frames: p10 / p50 / p90 | 72 / 84 / 103 ns | 73 / 84 / 102 ns |
| Late frames at +150..+200 ns | 69 | 66 |
| Early frames (residual < -40 ns) | 0 | 0 |
| Late fraction, frame mod 8 = 0..6 | 5.5..10.2 % | 5.6..10.2 % |
| Late fraction, frame mod 8 = 7 (mod 16 = 7, 15) | 29.2 % (6.3 %, 52.2 %) | 29.4 % (6.3 %, 52.4 %) |

- Both boards on the same frames (20288 frames, plain line fit): correlation of the residuals 0.955. Rms of each board 28.4 ns, rms of board 1 - board 2 8.5 ns. Frames with a residual larger than 40 ns: 2050 on one board, 2045 on both boards.
- Thus the SOF jitter is common to both boards. It comes from the host or the hub, not from the boards.
- The late frames are late by approx. 84 ns (one full-speed bit time is 83.3 ns) or approx. 167 ns (two bit times). Frame mod 16 = 15 is late in half of the frames. This agrees with SOFs that the hub (transaction translator) or the host sends one or two bit times late. The mechanism is not known.
- The KF innovation histogram had a second peak at 60..80 ns. The late frames are the cause of that peak.
- The difference of the boards (8.5 ns rms) agrees with the 48 MHz quantization of `SOF_TIMESTAMP_LAST` on two boards: one period is 20.8 ns, 20.8 / sqrt(12) x sqrt(2) = 8.5 ns. The scope comparison of the bus time gave 6.65 ns sd (54 min test), because the filter averages many SOFs.
- The common core jitter is approx. sqrt(10.6^2 - 6.0^2) = 8.7 ns rms (6.0 ns: the quantization of one board).
- Effect on the filter: the late frames move the estimate by approx. 10 % x 84 ns = +8 ns. On the same hub, both boards get the same shift. Behind different hubs, the shift can be different.
- Gaps: 21 on each board, of 9 or 10 frames, approx. once each second, at different frames on the two boards. Cause: the 1 Hz status lines block the core 0 main loop for 8.5 ms (see "Missed SOF frames").

### Missed SOF frames: cause, 2026-11-29

Diagnostic records (firmware, both boards):
- SOF poll gap record (smol_usb_time.c): when the poll in `smol_usb_time_run()` sees a frame step other than 1, it records the two frame numbers, the time of this poll and the last poll before it, and the number of polls that saw the old frame again.
- Main loop call times (main.c): the duration of each call in the core 0 main loop (TIMER1). For each call: the maximum, the number of calls of 1 ms or more, and the last 64 of these long calls with their start time.
- Console: `loop_prof` prints and clears both records. `status_print 0/1` sets the 1 Hz status lines (`bar`, `t_chip`, `vbus`, in `smol_servo_loop_idle_core0()`) off or on.

Test: 20 s in each phase, both boards. Bridge off. The console commands of the test also cause gaps. These have a console call at the same time, and they are not counted below.

| Phase | 9..10 frame gaps (poll interval) | idle_core0 calls of 1 ms or more |
|---|---|---|
| A: status lines on, text mode | 22 (board 2), 23 (board 1), 9.41..9.44 ms | 23, 8.55..8.59 ms, 1.0004 s apart |
| B: status lines off, text mode | 0 | 0 (max 14 us) |
| C: status lines on, binary mode | 26, 9.35..9.80 ms | 25, 8.52..8.93 ms |

- In each 9..10 frame gap, the poll interval is 9.4 ms, and 0..2 polls saw the old frame. Thus the poll did not run during the gap. The SOF registers did not stop.
- Each gap starts in an idle_core0 call of 8.55 ms. The gap ends at the next poll, after the usb_pd call (approx. 0.83 ms). 8.55 + 0.83 = 9.4 ms.
- With the status lines off, the long idle_core0 calls and the gaps stop. Thus the status lines are the cause.
- The 3 status lines start 2.56 ms apart (log time stamps). A line has approx. 29 characters, and one character on the UART at 115200 baud is 86.8 us: 29 x 86.8 us = 2.5 ms. Thus the UART output probably sets the duration. In binary mode, stdio does not use USB, and the duration is the same.
- Other findings:
  - `smol_usb_pd_run()` takes 0.83 ms each approx. 2.1 ms (approx. 40 % of the main loop time). Alone, it causes no gap. With other work of more than approx. 0.2 ms in the same pass, the poll can miss one frame (step 2). This occurred only while the console printed.
  - A console command takes approx. 3 ms (2 debug lines). `binary` takes 17.7 ms, and the exit from binary mode 12 ms.
- The filter does one step of dn frames, so a gap gives no time error. A gap removes approx. 9 SOFs from the filter each second.

Fix, 2026-11-30: binary mode also removes `stdio_uart` from the stdio drivers (smol_bin.c `_set_drivers()`). All log output goes to the log ring, which is off by default (user decision: debug messages only in the binary format, off by default).
- Status lines on, binary mode, 20 s, both boards: 0 idle_core0 calls of 1 ms or more, 0 SOF poll gaps in binary mode.
- The binary mode change itself blocks once: entry 17.7 ms (the console lines of the `binary` command), exit 11.9 ms (the "binary mode off" line on the UART).
- SOF jitter test again (`bsof`, 10 runs of 2048 frames): 0 gaps on each board (before: 21). Residual rms 28.1 and 28.0 ns, correlation 0.954, rms of the difference 8.5 ns. The jitter did not change.

## Calibration code: flash or RAM, 2026-11-29

- `_sample()` (the triple reads, interrupts off) was marked `__not_in_flash_func`, but GCC inlined it into `smol_usb_time_calibrate()` in flash (disassembly: the `SOF_TIMESTAMP_RAW` read at 0x1001ae80). Thus all calibration results in this note are from code in flash, through the XIP cache.
- Test: `__no_inline_not_in_flash_func` (code in RAM). In RAM, the triple read takes 7 ticks (245 of 254 reads), not 4. With the limit of 4 ticks, no read was accepted, and the calibration failed. Probable cause: the instruction fetch from SRAM and the register reads use the same bus. Not verified.
- The limit must be the normal (undelayed) read width. A larger limit accepts delayed reads, and a smaller limit rejects all reads.

Comparison, 256 triples, approx. 1.3 s apart, test firmware, both boards:

| Code | Calibrations | Intersection width | Error of the prediction from the previous calibration |
|---|---|---|---|
| Flash (XIP cache), limit 4, run 1 | 10 | 34.2 ns (one: 13.3 ns) | -0.4..+0.4 ns, one time +10.8 ns and then -10.4 ns (board 1) |
| RAM, limit 7 | 20 | 54.2 ns | -0.4..+0.4 ns in all 20 |
| Flash (XIP cache), limit 4, run 2 | 20 | 34.2 ns in all 20 | -0.4..+0.4 ns in all 20 |

- Decision (user, 2026-11-29): `_sample()` stays in flash, limit 4 ticks. The bound of C is +-17 ns (RAM: +-27 ns).
- The marker is now plain `static`, with a comment that the function runs from flash on purpose.
- The one outlier of run 1 did not occur again in run 2 (20 calibrations). Its cause is not known.
- The read bias of C changes with the code placement. It is the same on all boards with the same firmware.
- A failed `usb_time <n>` now prints the read widths of the attempt (`smol_usb_time_print_last_reads()`).

## Host sync on macOS, 2026-11-29

Tool: `firmware_rpico/tools/usb_time_host.c` (C, IOKit, build command in the file header). Commands: `list`, `sample`, `sync`.

Goal:

- The host gives the 64-bit frame number to `usb_sync` (the frame epoch).
- The host gets a map from `mach_absolute_time()` to bus time, for commands with a bus time stamp.

### macOS frame time functions (IOUSBDeviceInterface300)

Bench: MacBook (AppleT8132 xHCI), Acroname hub, board 2. 20 s, approx. 1 kHz with a random interval.

- `GetBusFrameNumber`, `GetBusMicroFrameNumber` and `GetBusFrameNumberWithTime` all give the same data on this Mac:
  - The time is the time of the call (approx. 1–2 µs after the call starts), not the start of the frame. The header text of `GetBusFrameNumberWithTime` says "beginning of that USB frame". That is not true on this Mac.
  - The microframe value is always frame × 8. It has no information below 1 ms.
- Call duration: median 3 µs, p99 35–50 µs, max a few ms (preemption).
- A fixed 1 kHz sample rate locks the read phase to the frames, which gives wrong fits. The tool uses a random interval of 0.5–1.5 periods.
- Method: with a random phase, the time minus the frame start is uniform in 0..1 ms. The tool fits a line to the minimum of each bin of 100 samples, minus 1 ms / 101 (the mean of a bin minimum). A plain least-squares fit has a rate error of approx. 10 ppm in 2 s.
- Result (edge lines):
  - The three functions agree within 0.7 µs.
  - Check: all samples are between the edge and the edge + 1 ms, within ±0.6 µs (p0 and p99.9).
  - Rate: mach time vs bus frames +0.3..+1.1 ppm in 10–20 s runs. The fit noise is approx. 0.35 ppm in 10 s.
- Not known: the delay from the frame register change to the SOF on the wire, and the hub delay. This bias is the same for all devices on one bus.

### Frame epoch and round trips (`sync`)

1. The tool makes the map from 10 s of samples.
2. It sends `usb_sync <host frame>`.
3. It sends `usb_sync` 100 times. For each round trip, it calculates the device bus time at `process_line` from the `bus time now` line minus the log time difference.

| board | device − map(send), p0 | p50 | map(reply) − device, p0 | p50 |
|---|---|---|---|---|
| 2 | 9.80 ms | 10.36 ms | 0.75 ms | 0.82 ms |
| 1 | 9.81 ms | 10.32 ms | 0.76 ms | 0.83 ms |

- Both bounds are positive: the map and the frame epoch are consistent.
- The frame epoch error (host frame − device bus frame) is in −9.8..+0.75 ms, thus −9..0 frames. This test does not show that it is 0. The IRQ stamp test below does.
- The lower bound is loose: the device processes the line approx. 10 ms after the host writes it (character echo and log output in the main loop). Each console line takes approx. 11 ms to print.
- Each `usb_sync` print clears the filter statistics.
- Both boards get the low 11 bits from the same SOF stream, so the frame epoch error is the same on both. The scope test showed that the frame marks agree.

### Arrival stamp in the USB IRQ (`usb_rx`), 2026-11-29

- Firmware (smol_usb_time.c): a shared USBCTRL_IRQ handler `_rx_irq` (RAM) records TIMER1 and the SOF frame number (`SOF_RD`) when the CDC OUT endpoint 0x02 gets a packet (`buf_status` bit 5).
  - The SDK puts a handler with the same order priority at the head of the chain. It is installed after the stdio_usb init, with the highest order priority, so it runs before the TinyUSB handler clears `buf_status`.
  - Console: `usb_rx` prints the last arrival (SOF frame, TIMER1, bus time) and the bus time now.
- Host tool: the round trips use `usb_rx`. There are two bounds, and each is valid alone:
  - send side: arrival stamp − map(send)
  - reply side: map(arrival of the `process_line` log line) − bus time at `process_line`
- Frame check without the filter: the SOF frame number at arrival − the map frame at the send (mod 2048).
- Cause of the 10 ms console delay: the main loop reads one character per pass and redraws the echo line for each character.

Result, 200 round trips per board, both boards (two runs, the second after a fix of the print):

| board | arrival − map(send), p0 | p50 | map(reply) − device, p0 | p50 | epoch error window | SOF frame − map frame |
|---|---|---|---|---|---|---|
| 2 | 51–59 µs | 76–83 µs | 385–399 µs | 453–465 µs | −0.059..+0.399 ms | 0: 164–180, +1: 20–36 |
| 1 | 52–57 µs | 78–83 µs | 387–398 µs | 448–459 µs | −0.057..+0.398 ms | 0: 166–187, +1: 13–34 |

- The window is narrower than 1 ms and contains 0. The frame epoch error is a whole number of frames, so it is 0. The macOS frame number (`GetBusFrameNumber`) is the frame number of the SOF packets on the wire.
- The frame check agrees: the packet arrives in the frame of the send, or in the next frame.
- Host write to device IRQ: min approx. 52 µs, median approx. 80 µs.
- An error that I fixed: the log macros declare a local `t`, which hid the variable `t` in the `usb_rx` print arguments (wrong TIMER1 value in the first run; the bus time was correct).
- Found in this test: the `main.c` TIMER1 init (`smol_hires_time_init()`) put the words of TIMER0 in the wrong positions: `time_us = (timelr << 32) | timehr`. TIMER1 thus did not start at TIMER0 × 150. The SOF time base uses only TIMER1 differences, so the results above are not affected.
  - Fixed 2026-11-29 (user approval): `(timehr << 32) | timelr`, with TIMELR read first. Check on both boards: TIMER1 / 150 at the `usb_rx` arrival plus (bus time now − arrival bus time) is the log time of the line, within a few µs. The round trips after the fix: window −0.059..+0.391 ms (board 2), −0.058..+0.392 ms (board 1), SOF frame − map frame 0 or +1.

### Pulse at a host-chosen time (`usb_pulse_at`), 2026-11-29

- Firmware (DEBUG_USB_TIME_PULSE_GPIO): `usb_pulse_at <bus ns>` arms TIMER1 alarm 1 for one pulse of 10 µs on GPIO13, 1 ms to 2 s ahead. It works only while `usb_pulse` is off.
  - The ISR (`_at_isr`, RAM) uses the same method as the pulse train: the edge time from `bus_ns32_safe()`, a CYCCNT/TIMER1 pair, and `_pulse_edge()`.
  - `usb_pulse_at` without an argument prints the state (armed, done, late), the ISR lead and the edge latency.
- Host tool: `usb_time_host at <lead ms> <go file> <serial>:<port> ...`
  1. It makes the map from the first board (all boards are on one bus) and sends `usb_sync` to each board.
  2. It waits for the go file. The scope script `cap_go.py` makes the file after the capture starts.
  3. It calculates bus time B = map(host time now + lead), rounded to 1 µs, and sends `usb_pulse_at B` to all boards. Then it reads the replies.
- A console command takes approx. 75 ms (33 characters, approx. 2.2 ms each because of the echo redraw). The tool sends to all boards first. With the commands sent one after the other, the second board got its command only 2.8 ms before the pulse.

Result, 10 captures at 8 ns per sample, lead 250 ms:

- All 10: one pulse on each board (D0 board 2, D8 board 1), width 9976–10016 ns. Both boards report "done".
- Board 1 − board 2: 0 ns in 6 captures, ±8 ns in 3, −16 ns in 1. This agrees with the pulse train result (sd 7.5 ns).
- The commands arrived 174–178 ms before the pulse. ISR start to edge: 19.66–19.85 µs. Edge latency: 12–15 cycles.
- The pulse was 250.17–251.02 ms after the capture start. The go file adds a delay (capture start to the go detection, 1 ms polling), so this is not a check of the host time.

### Binary mode of the USB console (`binary`, smol_bin.c), 2026-11-29

Reason: a text console command takes approx. 75 ms (one character per main loop pass, echo redraw). Klipper uses binary blocks on a CDC port, with no echo.

- The console command `binary` switches the USB CDC console to binary blocks. The host gets a hello block. The UART console has no input and no output in binary mode (since 2026-11-30).
- Back to text: the host sends text mode, or it closes the port (DTR off). Checked: after a port close, `usb_rx` works as text again.
- Stdio in binary mode: `stdio_usb` and `stdio_uart` are removed from the stdio drivers. A log driver takes all printf output into a 4 KB ring. The log is off by default (user decision), and the host turns it on with log enable. Then the main loop sends the ring as log messages. Thus all debug messages go in the binary format.
  - Until 2026-11-30, `stdio_uart` stayed on in binary mode. Its output blocked core 0 (see "Missed SOF frames").
- Block format (as Klipper): length, sequence (0x10 | n), content, Klipper `crc16_ccitt`, 0x7E, 5–64 bytes. The device acks with the next expected sequence number in each of its blocks.
- Integers: zigzag LEB128 with 64 bits (Klipper's integer encoding has 32 bits only). The bus time in ns is larger than 2^32.
- Messages: identify, log enable, usb_sync, get_time (arrival stamp of the last OUT packet and the bus time now), pulse_at, pulse_at status, text mode. Device only: hello, log, error. See smol_bin.h.
- The main loop reads all available bytes (up to 8 reads of 64 bytes per pass), not one character per pass.
- Host block scan: a text byte can look like a block length that is longer than the rest of the stream (a space, 0x20 = 32, waited for 32 bytes). The scan therefore takes the first complete valid block at any offset.
- Host tool: `bsync`, `bat` and `blog` (binary versions of sync and at, and a log reader).

Round trips (`bsync`, 1000 per board):

| board | arrival − map(send) p0 / p50 | map(reply) − now p0 / p50 | round trip p0 / p50 / p90 | epoch error window | SOF frame − map frame |
|---|---|---|---|---|---|
| 2 | 46.5 / 94.6 µs | 110.1 / 157.6 µs | 237 / 522 / 942 µs | −0.047..+0.110 ms | 0: 853, +1: 147 |
| 1 | 47.2 / 96.2 µs | 99.7 / 157.3 µs | 256 / 519 / 973 µs | −0.047..+0.100 ms | 0: 849, +1: 150, +3: 1 |

- Max round trip: 9–18 ms (rare).
- One frame difference of +3 on board 1 (1 in 1000). Its cause is not known.

Pulse at a host-chosen time (`bat`), lead 20 ms (the text console needed 250 ms):

- 15 captures, all pulses done on both boards. Board 1 − board 2: −8..+8 ns.
- First 10 captures: the pulse_at reply came approx. 7.6 ms after the send. Cause: `smol_usb_time_pulse_at()` wrote an info line, and the UART stdio driver blocks for approx. 7 ms per line (115200 baud). The line is now in the console command only. Then (5 captures): the reply came 0.5–1.0 ms after the send.
- Rule: no log output in the binary message path. The UART driver blocks in text mode. (Since 2026-11-30, binary mode has no UART output.)

### Next steps for host sync

- Absolute bias of the host map (frame register change to the SOF on the wire, hub delay): not measured. It is the same for all devices on one bus.
- The IOUSBHost `referenceMicroframeWithTime` was not tested. It possibly needs a device capture.

## Expected accuracy

- USB counter to TIMER1, in one calibration: repeatable to approx. 0.4 ns with 32 or more triples, approx. 1.1 ns RMS with 8 accepted triples. Absolute bias: in +-17 ns, constant.
- Without a new calibration: a few ns of wander per minute.
- One SOF timestamp: core jitter approx. 10.6 ns rms (48 MHz quantization and host jitter). 10 % of the SOFs are late by approx. 84 ns or 167 ns. The jitter is common to boards on the same hub (see "SOF jitter of each frame").

## Open items

- Late SOFs (+84 ns, 10 % of the frames): possibly reject them in the filter, or fit the early edge. Needed only if boards behind different hubs show a bias.
- In text mode, the 1 Hz status lines block core 0 for 8.5 ms (UART). Binary mode has no UART output since 2026-11-30. Possible fix for text mode: a UART output that does not block (ring buffer and IRQ or DMA).
- Two boards behind different hubs, or at different hub depths.
- Host sync: the frame epoch is verified (0 frames). The absolute bias of the host map in µs is not measured (see "Host sync on macOS").
