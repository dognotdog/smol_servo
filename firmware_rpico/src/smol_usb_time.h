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
// a triple read is accepted only if TIMELR to TIMELR is this number of TIMER1 ticks or less.
// _sample() runs from flash (XIP cache): 4 ticks in 93 % of reads, the others are bus contention (bench 2026-11-23).
// The limit must be the normal width: from RAM the normal width is 7 ticks (bench 2026-11-29), and a limit of 4 then rejects all reads.
#define SMOL_USB_TIME_MAX_READ_TICKS (4u)
// maximum number of triple reads for each accepted read, before the calibration stops
#define SMOL_USB_TIME_ATTEMPTS_PER_SAMPLE (4u)

// calibrate with n accepted triple reads (TIMELR, SOF_TIMESTAMP_RAW, TIMELR), interrupts off. Safe from an ISR.
// Returns false if n is out of range or no read is accepted. Then the previous calibration stays.
bool smol_usb_time_calibrate(uint32_t n);
// true after a calibration
bool smol_usb_time_is_valid(void);
// console: the read widths of the last calibration attempt (also a failed one)
void smol_usb_time_print_last_reads(void);
// TIMER1 time x8 of a USB counter value (21 bits). t_hint: a TIMER1 time within approx. +-20 ms of the counter value, to resolve the counter wrap.
int64_t smol_usb_time_from_counter8(uint32_t usb_count, uint64_t t_hint);
// core 0 main loop: prints the result of a calibration from the mount callback, processes each new SOF in the Kalman filter
void smol_usb_time_run(void);
// bus frame number of the last processed SOF from the host (64 bits, low 11 bits = SOF frame number). The device then knows the multiple of 2048. Returns false before the first SOF.
bool smol_usb_time_sync(int64_t host_frame);
// return value of smol_usb_time_bus_ns64() before the first SOF
#define SMOL_USB_TIME_NO_SOF (INT64_MIN)
// true after the first SOF in the filter
bool smol_usb_time_has_sof(void);
// true after smol_usb_time_sync(), until the next mount or resume
bool smol_usb_time_is_synced(void);
// Bus time in ns (bus frame number * 1e6 + fraction, 1 ns resolution) of a TIMER1 time. Before the sync, it uses the device frame number.
// Not safe against a concurrent filter update: call these from the core 0 main loop.
// 64 bits: returns SMOL_USB_TIME_NO_SOF before the first SOF.
int64_t smol_usb_time_bus_ns64(uint64_t t_timer1);
// 32 bits: the low 32 bits of smol_usb_time_bus_ns64() (wraps every 4.29 s, use it for differences), from the low 32 bits of TIMER1.
// 32-bit math only. Valid if t_timer1 is less than 2^31 ticks (14.3 s) from the last SOF. Returns 0 before the first SOF.
uint32_t smol_usb_time_bus_ns32(uint32_t t_timer1);
// The same as smol_usb_time_bus_ns32(), but in RAM, and safe to call from core 1 and from ISRs (lock-free snapshot of the filter state).
// The snapshot is from the last SOF that the core 0 main loop processed.
uint32_t smol_usb_time_bus_ns32_safe(uint32_t t_timer1);
// SOF log: the raw measured SOF time (TIMER1 x8) of each processed SOF from a bus frame on, for the SOF jitter test (binary messages).
#define SMOL_USB_TIME_SOFLOG_IDLE (0u)
#define SMOL_USB_TIME_SOFLOG_WAIT (1u)
#define SMOL_USB_TIME_SOFLOG_RUN (2u)
#define SMOL_USB_TIME_SOFLOG_DONE (3u)
typedef struct {
	uint32_t state;
	uint32_t count;        // entries
	uint32_t capacity;
	int64_t first_frame;   // bus frame of entry 0
	uint32_t first_t8_lo;  // low 32 bits of TIMER1 x8 of entry 0
	uint32_t saturated;    // entries with a deviation or a frame step out of range
} smol_usb_time_soflog_info_t;
// start: log count SOFs (1..capacity) from bus frame on (after the sync, in the future). Returns false otherwise.
bool smol_usb_time_soflog_start(int64_t bus_frame, uint32_t count);
void smol_usb_time_soflog_info(smol_usb_time_soflog_info_t* info);
// copy up to n entries from index: frame step (entry 0: 0), deviation of the TIMER1 x8 step from step * 1 ms (0.83 ns units). Returns the number copied.
uint32_t smol_usb_time_soflog_get(uint32_t index, uint32_t n, uint8_t* dn, int16_t* dev);
// console: print the SOF filter state and the statistics since the last print, then clear the statistics
void smol_usb_time_print_sync(void);
// console: print the calibration statistics and the time of the last SOF
void smol_usb_time_print(void);
// console: print the arrival of the last console OUT packet (stamped in the USB IRQ): SOF frame number, TIMER1 time and bus time, and the bus time now.
// For the host sync check: the host sends "usb_rx" in one write, and the last packet is that command.
void smol_usb_time_print_rx(void);
// diagnostic: print and clear the SOF poll gap records (frame number steps other than 1)
void smol_usb_time_print_gaps(void);
// diagnostic: print the USB bus error counters (SIE error bits) and the last bus events (bus reset, suspend, resume, mount, unmount). clear: then set them to 0.
void smol_usb_time_err_print(bool clear);
// the arrival of the last console OUT packet: number of packets since boot, SOF frame number (11 bits), TIMER1 time. Returns false before the first packet.
bool smol_usb_time_rx_last(uint32_t* count, uint32_t* frame, uint64_t* t_timer1);
// smol_usb_time_bus_ns64() of TIMER1 now. Core 0 main loop.
int64_t smol_usb_time_bus_now64(void);

// DEBUG_USB_TIME_TEST (smol_servo_parameters.h)
// test of smol_usb_time_bus_ns32_safe() from core 1 and from ISRs: the contexts of smol_usb_time_test_probe()
#define SMOL_USB_TIME_TEST_CORE1_IDLE (0u)
#define SMOL_USB_TIME_TEST_CORE0_ISR (1u)
#define SMOL_USB_TIME_TEST_CORE1_ISR (2u)
#define SMOL_USB_TIME_TEST_CONTEXTS (3u)
// period of the core 0 timer ISR of the test
#define SMOL_USB_TIME_TEST_ISR_US (50)
// start the test for this number of seconds. The core 0 main loop prints the result at the end. Returns false before the first SOF, or if a test runs.
bool smol_usb_time_test_start(uint32_t seconds);
// RAM. One test call from a context (SMOL_USB_TIME_TEST_*). Returns immediately if no test runs.
void smol_usb_time_test_probe(uint32_t ctx);

// DEBUG_USB_TIME_PULSE_GPIO (smol_servo_parameters.h)
// pulse at each bus time k * 1 ms + SMOL_USB_TIME_PULSE_PHASE_NS, after the sync. Width 2 us, 6 us if k % 16 == 0 (a frame marker that two boards share).
#define SMOL_USB_TIME_PULSE_PHASE_NS (500000)
// on: start the pulses (also before the sync: the pulses then start at the sync). off: stop them. Prints the statistics.
void smol_usb_time_pulse_set(bool on);
void smol_usb_time_pulse_print(void);
// one-shot pulse (width 10 us, the same GPIO) at a bus time in ns, for the test of host scheduling. Only while the pulses are off, after the sync,
// 1 ms to 2 s ahead, one at a time. Returns false otherwise.
bool smol_usb_time_pulse_at(int64_t bus_ns);
bool smol_usb_time_pulse_at_busy(void);
// console: the state of the one-shot pulse (armed, done, late) and its edge data
void smol_usb_time_pulse_at_print(void);
// the state of the one-shot pulse: SMOL_USB_TIME_AT_*
#define SMOL_USB_TIME_AT_IDLE (0u)
#define SMOL_USB_TIME_AT_ARMED (1u)
#define SMOL_USB_TIME_AT_DONE (2u)
#define SMOL_USB_TIME_AT_LATE (3u)
#define SMOL_USB_TIME_AT_PAIR_BAD (4u)
typedef struct {
	uint32_t state;
	int64_t bus_ns;           // requested bus time
	int32_t left_ns;          // ISR start to the edge
	uint32_t latency_cycles;  // CYCCNT after the SIO write - target
	uint32_t pair_cycles;     // width of the accepted CYCCNT/TIMER1 pair
	uint32_t count;           // pulses done since boot
} smol_usb_time_pulse_at_info_t;
void smol_usb_time_pulse_at_info(smol_usb_time_pulse_at_info_t* info);
