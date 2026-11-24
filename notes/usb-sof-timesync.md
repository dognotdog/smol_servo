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

## Expected accuracy

- USB counter to TIMER1, in one calibration: repeatable to approx. 0.4 ns with 32 or more triples, approx. 1.1 ns RMS with 8 accepted triples. Absolute bias: in +-17 ns, constant.
- Without a new calibration: a few ns of wander per minute.
- One SOF timestamp: jitter up to approx. 100 ns on this bench.

## Open items

- Absolute accuracy: output a GPIO edge at a predicted SOF time, and compare it with the SOF packet on D+/D- on a scope. This test measures the bias of C and the SOF detection delay.
- Log the SOF timestamp of each frame (SOF IRQ) to measure the SOF jitter of each frame. Compare two devices on the same hub.
- Do a longer drift log with the chip temperature.
