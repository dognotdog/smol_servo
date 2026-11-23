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
- Thus a calibration only at connect can have an error of some ns after some minutes. If this is important, calibrate again periodically, for example with 32 triples each second.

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

## Expected accuracy

- USB counter to TIMER1, in one calibration: repeatable to approx. 0.4 ns with 32 or more triples, approx. 1.1 ns RMS with 8 accepted triples. Absolute bias: in +-17 ns, constant.
- Without a new calibration: a few ns of wander per minute.
- One SOF timestamp: jitter up to approx. 100 ns on this bench.

## Open items

- Absolute accuracy: output a GPIO edge at a predicted SOF time, and compare it with the SOF packet on D+/D- on a scope. This test measures the bias of C and the SOF detection delay.
- Log the SOF timestamp of each frame (SOF IRQ) to measure the SOF jitter of each frame. Compare two devices on the same hub.
- Do a longer drift log with the chip temperature.
