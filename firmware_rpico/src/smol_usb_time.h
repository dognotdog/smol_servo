#pragma once

#include <stdint.h>
#include <stdbool.h>

/**
 * USB SOF time base (smol_usb_time.c): maps the 48 MHz USB PHY counter (SOF_TIMESTAMP_RAW/LAST) to TIMER1 (clk_sys, 150 MHz).
 * Time values with the suffix "8" are TIMER1 ticks times 8 (1/1.2 GHz units, approx. 0.83 ns).
 */

// maximum number of accepted triple reads for one calibration
#define SMOL_USB_TIME_CAL_MAX_SAMPLES (256u)
// number of accepted triple reads of the calibration at USB mount and resume
#define SMOL_USB_TIME_CAL_MOUNT_SAMPLES (8u)
// a triple read is accepted only if TIMELR to TIMELR is this number of TIMER1 ticks or less (bench 2026-11-23: 4 ticks in 93 % of reads, the others are bus contention)
#define SMOL_USB_TIME_MAX_READ_TICKS (4u)
// maximum number of triple reads for each accepted read, before the calibration stops
#define SMOL_USB_TIME_ATTEMPTS_PER_SAMPLE (4u)

// calibrate with n accepted triple reads (TIMELR, SOF_TIMESTAMP_RAW, TIMELR), interrupts off. Safe from an ISR.
// Returns false if n is out of range or no read is accepted. Then the previous calibration stays.
bool smol_usb_time_calibrate(uint32_t n);
// true after a calibration
bool smol_usb_time_is_valid(void);
// TIMER1 time x8 of a USB counter value (21 bits). t_hint: a TIMER1 time within approx. +-20 ms of the counter value, to resolve the counter wrap.
int64_t smol_usb_time_from_counter8(uint32_t usb_count, uint64_t t_hint);
// core 0 main loop: prints the result of a calibration from the mount callback
void smol_usb_time_run(void);
// console: print the calibration statistics and the time of the last SOF
void smol_usb_time_print(void);
