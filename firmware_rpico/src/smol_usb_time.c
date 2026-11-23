#include "smol_usb_time.h"

#include "pico_debug.h"

#include "hardware/structs/timer.h"
#include "hardware/structs/usb.h"
#include "hardware/clocks.h"
#include "hardware/sync.h"

#include <inttypes.h>
#include <stdio.h>

/**
 * USB SOF time base.
 *
 * The RP2350 USB controller has a free-running 21-bit counter of clk_usb (48 MHz): SOF_TIMESTAMP_RAW reads it now, SOF_TIMESTAMP_LAST holds its value at the last SOF.
 * clk_sys (150 MHz, TIMER1 source, main.c) and clk_usb come from the same XOSC through two PLLs. Thus the ratio is exactly 25/8, and the map is linear with one constant C:
 *   8 * t_timer1 = 25 * n_usb + C
 * The two clocks have a fixed but unknown phase, and the counter starts again when the USBCTRL block resets (TinyUSB init/deinit). Thus the firmware measures C at each USB mount and resume.
 *
 * Calibration: triple reads TIMELR, SOF_TIMESTAMP_RAW, TIMELR (then TIMEHR, latched by the second TIMELR read), interrupts off, until n reads are accepted.
 * A read is accepted only if TIMELR to TIMELR is SMOL_USB_TIME_MAX_READ_TICKS or less. A longer read had bus contention, and its interval is wide.
 * The number of reads is limited to SMOL_USB_TIME_ATTEMPTS_PER_SAMPLE * n, to limit the time with interrupts off.
 * Each triple gives an interval for C: the RAW read occurs between the two TIMELR reads, thus at a continuous TIMER1 time in [t0, t1 + 1), and the continuous USB count is in [u, u + 1):
 *   8 * t0 - 25 * u - 25 < C < 8 * (t1 + 1) - 25 * u
 * The clk_sys/clk_usb phase repeats every 25 clk_sys cycles. A delay of a different length before each triple moves the phase, and the intersection of the intervals becomes narrower than one sample.
 * The constant read latency of each register is a bias of C. It is the same on all boards with the same firmware.
 */

#define USB_COUNT_BITS (21u)
#define USB_COUNT_MASK ((1u << USB_COUNT_BITS) - 1u)
#define USB_COUNT_WRAP ((int64_t)1 << USB_COUNT_BITS)
#define SYS_PER_USB_NUM (25)
#define SYS_PER_USB_DEN (8)
#define SYS_TICKS_PER_FRAME (150000)
#define WIDTH_HIST_BINS (32u)

typedef struct {
	bool valid;
	// reference: TIMER1 time of the first sample, its USB count. C relative to the reference, x2 (1/16 ticks).
	uint64_t t_ref;
	uint32_t u_ref;
	int64_t c2;
	// statistics of the last calibration: accepted reads, all reads
	uint32_t n;
	uint32_t attempts;
	int64_t lo, hi; // interval intersection of C (x1, 1/8 ticks). lo >= hi: the intervals do not overlap.
	int64_t mid2_min, mid2_max, mid2_sum; // midpoint of each sample interval, x2
	uint32_t width_min, width_max; // TIMELR to TIMELR, clk_sys ticks, all reads
	uint32_t width_hist[WIDTH_HIST_BINS]; // all reads
	// drift: the time of the new reference from the previous calibration, minus the new calibration (1/16 ticks)
	bool have_drift;
	int64_t drift2;
	uint64_t drift_dt; // TIMER1 ticks between the two calibrations
	// first SOF after the calibration
	uint32_t sof_frame;
	int64_t sof_t8;
	// calibrations at mount or resume, from the callbacks
	uint32_t cal_count;
} _usb_time_t;

static _usb_time_t _ut;
static volatile bool _print_pending;

static uint32_t _t0_lo[SMOL_USB_TIME_CAL_MAX_SAMPLES];
static uint32_t _t1_lo[SMOL_USB_TIME_CAL_MAX_SAMPLES];
static uint32_t _t1_hi[SMOL_USB_TIME_CAL_MAX_SAMPLES];
static uint32_t _u[SMOL_USB_TIME_CAL_MAX_SAMPLES];
static uint32_t _hist[WIDTH_HIST_BINS];
static uint32_t _width_min, _width_max;

// read the frame number and SOF_TIMESTAMP_LAST of the same SOF
static void __not_in_flash_func(_read_sof)(uint32_t* frame, uint32_t* last) {
	uint32_t f0, l, f1;
	do {
		f0 = usb_hw->sof_rd & USB_SOF_RD_BITS;
		l = usb_hw->sof_timestamp_last & USB_COUNT_MASK;
		f1 = usb_hw->sof_rd & USB_SOF_RD_BITS;
	} while (f0 != f1);
	*frame = f0;
	*last = l;
}

static int64_t _from_counter8(const _usb_time_t* ut, uint32_t usb_count, uint64_t t_hint) {
	int64_t du = (int64_t)((usb_count - ut->u_ref) & USB_COUNT_MASK);
	// expected unwrapped count from the hint
	int64_t est = ((int64_t)(t_hint - ut->t_ref) * 16 - ut->c2) / (2 * SYS_PER_USB_NUM);
	int64_t k = (est - du + USB_COUNT_WRAP / 2);
	k = (k >= 0) ? (k / USB_COUNT_WRAP) : -((-k + USB_COUNT_WRAP - 1) / USB_COUNT_WRAP);
	du += k * USB_COUNT_WRAP;
	return (int64_t)ut->t_ref * 8 + SYS_PER_USB_NUM * du + ut->c2 / 2;
}

// returns the number of accepted reads, *attempts: the number of all reads
static uint32_t __not_in_flash_func(_sample)(uint32_t n, uint32_t* attempts) {
	for (uint32_t w = 0; w < WIDTH_HIST_BINS; ++w)
		_hist[w] = 0;
	_width_min = UINT32_MAX;
	_width_max = 0;
	uint32_t max_attempts = n * SMOL_USB_TIME_ATTEMPTS_PER_SAMPLE;
	uint32_t accepted = 0;
	uint32_t i = 0;
	uint32_t irq = save_and_disable_interrupts();
	for (; (i < max_attempts) && (accepted < n); ++i) {
		// a different delay before each triple: moves the clk_sys/clk_usb phase (period 25 clk_sys ticks)
		uint32_t until = timer1_hw->timerawl + 30u + ((i * 7u) % 25u);
		while ((int32_t)(timer1_hw->timerawl - until) < 0)
			;
		uint32_t lo0 = timer1_hw->timelr;
		uint32_t u = usb_hw->sof_timestamp_raw;
		uint32_t lo1 = timer1_hw->timelr;
		uint32_t hi1 = timer1_hw->timehr;
		uint32_t width = lo1 - lo0;
		_hist[(width < WIDTH_HIST_BINS) ? width : (WIDTH_HIST_BINS - 1u)] += 1;
		if (width < _width_min)
			_width_min = width;
		if (width > _width_max)
			_width_max = width;
		if (width > SMOL_USB_TIME_MAX_READ_TICKS)
			continue;
		_t0_lo[accepted] = lo0;
		_t1_lo[accepted] = lo1;
		_t1_hi[accepted] = hi1;
		_u[accepted] = u & USB_COUNT_MASK;
		accepted += 1;
	}
	restore_interrupts(irq);
	*attempts = i;
	return accepted;
}

bool smol_usb_time_calibrate(uint32_t n) {
	if ((n < 1u) || (n > SMOL_USB_TIME_CAL_MAX_SAMPLES))
		return false;
	uint32_t attempts = 0;
	n = _sample(n, &attempts);
	if (n == 0)
		return false;

	_usb_time_t ut = {0};
	ut.n = n;
	ut.attempts = attempts;
	ut.cal_count = _ut.cal_count;
	ut.lo = INT64_MIN;
	ut.hi = INT64_MAX;
	ut.mid2_min = INT64_MAX;
	ut.mid2_max = INT64_MIN;
	ut.width_min = _width_min;
	ut.width_max = _width_max;
	for (uint32_t w = 0; w < WIDTH_HIST_BINS; ++w)
		ut.width_hist[w] = _hist[w];

	for (uint32_t i = 0; i < n; ++i) {
		uint64_t t1 = ((uint64_t)_t1_hi[i] << 32) | _t1_lo[i];
		uint32_t width = _t1_lo[i] - _t0_lo[i];
		uint64_t t0 = t1 - width;
		if (i == 0) {
			ut.t_ref = t0;
			ut.u_ref = _u[0];
		}
		int64_t du = (int64_t)((_u[i] - ut.u_ref) & USB_COUNT_MASK);
		int64_t lo = (int64_t)(t0 - ut.t_ref) * 8 - SYS_PER_USB_NUM * du - SYS_PER_USB_NUM;
		int64_t hi = (int64_t)(t1 + 1u - ut.t_ref) * 8 - SYS_PER_USB_NUM * du;
		int64_t mid2 = lo + hi;
		if (lo > ut.lo)
			ut.lo = lo;
		if (hi < ut.hi)
			ut.hi = hi;
		if (mid2 < ut.mid2_min)
			ut.mid2_min = mid2;
		if (mid2 > ut.mid2_max)
			ut.mid2_max = mid2;
		ut.mid2_sum += mid2;
	}
	// C: the center of the intersection. If the intervals do not overlap, the mean of the midpoints.
	ut.c2 = (ut.lo <= ut.hi) ? (ut.lo + ut.hi) : (ut.mid2_sum / (int64_t)n);

	if (_ut.valid) {
		int64_t old8x2 = 2 * _from_counter8(&_ut, ut.u_ref, ut.t_ref);
		int64_t new8x2 = (int64_t)ut.t_ref * 16 + ut.c2;
		ut.have_drift = true;
		ut.drift2 = old8x2 - new8x2;
		ut.drift_dt = ut.t_ref - _ut.t_ref;
	}
	ut.valid = true;

	uint32_t frame, last;
	_read_sof(&frame, &last);
	ut.sof_frame = frame;
	ut.sof_t8 = _from_counter8(&ut, last, ut.t_ref);

	_ut = ut;
	return true;
}

bool smol_usb_time_is_valid(void) {
	return _ut.valid;
}

int64_t smol_usb_time_from_counter8(uint32_t usb_count, uint64_t t_hint) {
	return _from_counter8(&_ut, usb_count, t_hint);
}

// TinyUSB callbacks (weak in usbd.c). They run in tud_task(): the stdio_usb background IRQ or a stdio call. No log output here: stdio_usb holds its mutex.
void tud_mount_cb(void) {
	if (smol_usb_time_calibrate(SMOL_USB_TIME_CAL_MOUNT_SAMPLES))
		_ut.cal_count += 1;
	_print_pending = true;
}

void tud_resume_cb(void) {
	if (smol_usb_time_calibrate(SMOL_USB_TIME_CAL_MOUNT_SAMPLES))
		_ut.cal_count += 1;
	_print_pending = true;
}

// x/16 ticks to ns x1000 (1 tick = 20/3 ns)
static int64_t _x16_to_ps(int64_t x16) {
	return x16 * 20000 / 48;
}

void smol_usb_time_print(void) {
	if (!_ut.valid) {
		info_println("usb time: no calibration");
		return;
	}
	_usb_time_t ut = _ut;
	uint32_t f_sys = clock_get_hz(clk_sys), f_usb = clock_get_hz(clk_usb);
	if ((uint64_t)f_sys * SYS_PER_USB_DEN != (uint64_t)f_usb * SYS_PER_USB_NUM)
		warn_println("usb time: clk_sys %" PRIu32 " Hz, clk_usb %" PRIu32 " Hz: not the ratio 25/8", f_sys, f_usb);

	bool overlap = ut.lo <= ut.hi;
	int64_t mean2 = ut.mid2_sum / (int64_t)ut.n;
	info_println("usb time: %" PRIu32 " accepted of %" PRIu32 " reads (max %u ticks), %" PRIu32 " calibrations at mount/resume",
	             ut.n, ut.attempts, (unsigned)SMOL_USB_TIME_MAX_READ_TICKS, ut.cal_count);
	info_println("usb time: read width (TIMELR to TIMELR) %" PRIu32 "..%" PRIu32 " ticks, all reads", ut.width_min, ut.width_max);
	char line[200];
	int len = snprintf(line, sizeof(line), "usb time: width histogram:");
	for (uint32_t w = 0; w < WIDTH_HIST_BINS; ++w) {
		if (ut.width_hist[w] > 0)
			len += snprintf(line + len, sizeof(line) - (size_t)len, " %" PRIu32 "%s:%" PRIu32, w, (w == WIDTH_HIST_BINS - 1u) ? "+" : "", ut.width_hist[w]);
		if (len >= (int)sizeof(line))
			break;
	}
	info_println("%s", line);
	info_println("usb time: sample midpoint spread %" PRId64 " ps (min..max), mean - C %" PRId64 " ps",
	             _x16_to_ps(ut.mid2_max - ut.mid2_min), _x16_to_ps(mean2 - ut.c2));
	if (overlap)
		info_println("usb time: intersection width %" PRId64 " ps: C is known to +-%" PRId64 " ps (plus the constant read bias)",
		             _x16_to_ps(2 * (ut.hi - ut.lo)), _x16_to_ps(ut.hi - ut.lo));
	else
		warn_println("usb time: the sample intervals do not overlap (by %" PRId64 " ps): C is the mean of the midpoints",
		             _x16_to_ps(2 * (ut.lo - ut.hi)));
	if (ut.have_drift)
		info_println("usb time: previous calibration predicts this one with an error of %" PRId64 " ps after %" PRIu64 " ms",
		             _x16_to_ps(ut.drift2), ut.drift_dt / 150000u);

	// SOF now, relative to the first SOF after the calibration
	uint32_t frame, last;
	uint64_t t_now = ((uint64_t)timer1_hw->timerawh << 32) | timer1_hw->timerawl;
	_read_sof(&frame, &last);
	uint64_t t_now2 = ((uint64_t)timer1_hw->timerawh << 32) | timer1_hw->timerawl;
	if (t_now2 < t_now)
		t_now = t_now2;
	int64_t sof_t8 = _from_counter8(&ut, last, t_now);
	int64_t dt8 = sof_t8 - ut.sof_t8;
	int64_t d = (int64_t)((frame - ut.sof_frame) & USB_SOF_RD_BITS);
	int64_t est = dt8 / (8 * SYS_TICKS_PER_FRAME);
	int64_t k = (est - d + 1024) / 2048;
	int64_t frames = d + k * 2048;
	info_println("usb time: last SOF frame %" PRIu32 " at %" PRId64 " ns, %" PRId64 " us before now",
	             frame, sof_t8 * 5 / 6, ((int64_t)t_now * 8 - sof_t8) * 5 / 6000);
	if (frames > 0) {
		// device clock (XOSC) versus host frame clock: ticks per frame
		int64_t err8 = dt8 - frames * 8 * SYS_TICKS_PER_FRAME;
		int64_t ppb = err8 * 1000000000 / (frames * 8 * SYS_TICKS_PER_FRAME);
		info_println("usb time: %" PRId64 " frames since the calibration SOF: %" PRId64 " ppb (XOSC vs host frame clock), mean frame %" PRId64 ".%03" PRId64 " ticks",
		             frames, ppb, dt8 / frames / 8, (dt8 * 1000 / frames / 8) % 1000);
	}
}

void smol_usb_time_run(void) {
	if (_print_pending) {
		_print_pending = false;
		smol_usb_time_print();
	}
}
