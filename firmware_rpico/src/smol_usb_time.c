#include "smol_usb_time.h"

#include "pico_debug.h"
#include "smol_servo_parameters.h"

#include "hardware/structs/timer.h"
#include "hardware/structs/usb.h"
#include "hardware/clocks.h"
#include "hardware/irq.h"
#include "hardware/sync.h"
#include "pico/time.h"

#include <inttypes.h>
#include <stdio.h>
#include <math.h>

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

// TIMER1 now, 64 bits. The raw registers do not latch: read the high word again if it changed. Safe on both cores and in ISRs.
static inline uint64_t _timer1_now64(void) {
	uint32_t hi, lo, hi2 = timer1_hw->timerawh;
	do {
		hi = hi2;
		lo = timer1_hw->timerawl;
		hi2 = timer1_hw->timerawh;
	} while (hi != hi2);
	return ((uint64_t)hi << 32) | lo;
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
// In flash on purpose: from the XIP cache, a triple read takes 4 ticks. From RAM it takes 7 ticks, and the bound of C is wider (bench 2026-11-29, notes/usb-sof-timesync.md).
static uint32_t _sample(uint32_t n, uint32_t* attempts) {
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

void smol_usb_time_print_last_reads(void) {
	char line[200];
	int len = snprintf(line, sizeof(line), "usb time: last attempt: read width %" PRIu32 "..%" PRIu32 " ticks, histogram:", _width_min, _width_max);
	for (uint32_t w = 0; w < WIDTH_HIST_BINS; ++w) {
		if (_hist[w] > 0)
			len += snprintf(line + len, sizeof(line) - (size_t)len, " %" PRIu32 "%s:%" PRIu32, w, (w == WIDTH_HIST_BINS - 1u) ? "+" : "", _hist[w]);
		if (len >= (int)sizeof(line))
			break;
	}
	info_println("%s", line);
}

bool smol_usb_time_is_valid(void) {
	return _ut.valid;
}

int64_t smol_usb_time_from_counter8(uint32_t usb_count, uint64_t t_hint) {
	return _from_counter8(&_ut, usb_count, t_hint);
}

// TinyUSB callbacks (weak in usbd.c). They run in tud_task(): the stdio_usb background IRQ or a stdio call. No log output here: stdio_usb holds its mutex.
// USB bus event log (usb_err, below)
enum { EVT_BUS_RESET, EVT_SUSPEND, EVT_RESUME, EVT_MOUNT, EVT_UMOUNT, EVT_KINDS };
static void _evt_add(uint32_t kind);

void tud_mount_cb(void) {
	_evt_add(EVT_MOUNT);
	if (smol_usb_time_calibrate(SMOL_USB_TIME_CAL_MOUNT_SAMPLES))
		_ut.cal_count += 1;
	_print_pending = true;
}

void tud_umount_cb(void) {
	_evt_add(EVT_UMOUNT);
}

void tud_resume_cb(void) {
	if (smol_usb_time_calibrate(SMOL_USB_TIME_CAL_MOUNT_SAMPLES))
		_ut.cal_count += 1;
	_print_pending = true;
}

/**
 * SOF tracking: Kalman filter of the SOF times in TIMER1 time, against the extended frame number n.
 * Model (random walk), with T(n) the TIMER1 time of the SOF of frame n, in ns:
 *   T(n + 1) = T(n) + FRAME_NS + r(n) + w_t(n),  w_t: random walk of the offset (phase noise), variance KF_Q_OFFSET per frame
 *   r(n + 1) = r(n) + w_r(n),                    w_r: random walk of the rate (frequency drift), variance KF_Q_RATE per frame
 *   y(n) = T(n) + v(n),                          v: SOF jitter, standard deviation KF_SOF_SIGMA_NS
 * r is the frame period error of the device clock against the host frame clock (ns per frame, 1 ns/frame = 1 ppm).
 * State: the time of the last processed SOF is base8 (TIMER1 x8, integer) + tau (ns), and the rate r. The integer part of tau goes into base8 after each step.
 * The main loop (core 0) processes each new SOF that it sees. A gap of many frames is one step with dn frames.
 * The filter uses float (the M33 FPU has single precision only, double goes through the DCP). The values in float stay small: |tau| < 1 ns, the innovation is a 32-bit difference.
 * The large values (base8, frame numbers, bus time) are integers.
 * The extended frame number has the 11-bit SOF frame number as its low bits. usb_sync gives the offset to the host frame number (a multiple of 2048).
 */
#define FRAME_NS (1000000)
#define FRAME_T8 (8 * SYS_TICKS_PER_FRAME)
#define USB_PER_FRAME (48000u)
#define T8_TO_NS (5.0f / 6.0f)
#define KF_SOF_SIGMA_NS (40.0f)
#define KF_Q_OFFSET (3e-4f)
#define KF_Q_RATE (1e-7f)
#define KF_INIT_RATE_SD (1.0f)
#define KF_GATE_SIGMA (6.0f)
#define KF_RESET_REJECTS (20u)
#define KF_HIST_BINS (12u)
#define KF_HIST_NS (20.0f)

typedef struct {
	bool valid;
	uint32_t cal_count; // calibration at mount/resume of this filter
	int64_t n;          // extended frame number of the last processed SOF
	int64_t base8;      // TIMER1 x8, integer part of the filtered time of the last processed SOF
	float tau, r;       // ns (|tau| <= 0.42 ns after each step), ns per frame
	float p00, p01, p11;
	// measured SOF of the last processed frame: USB count (21 bits), TIMER1 x8
	uint32_t u_last;
	int64_t t8_last;
	// bus frame number = n + frame_offset
	bool synced;
	int64_t frame_offset;
	// statistics since the last print
	uint32_t updates, rejects, reject_run, resets, gaps;
	float y_sum2, y_max;
	uint32_t y_hist[KF_HIST_BINS];
	uint32_t dt_min, dt_max; // update time, TIMER1 ticks. The minimum is probably without interrupts.
} _kf_t;

static _kf_t _kf;

/**
 * Snapshot of the filter for smol_usb_time_bus_ns32_safe() (core 1, ISRs). Two slots and a sequence number.
 * The core 0 main loop writes the slot that readers do not use (seq + 1), then increments seq. A reader copies slot seq & 1, and reads again if seq changed.
 * An ISR on core 0 that interrupts the write reads the other slot, thus it does not wait.
 */
typedef struct {
	bool valid;
	uint32_t sof_lo;  // TIMER1 low word of the last processed SOF (integer part, base8 >> 3)
	uint32_t bus0;    // low 32 bits of the bus time of that SOF in ns ((n + frame_offset) * 1e6)
	float off_ns;     // ns to subtract: tau + 5/6 ns per sub-tick (base8 & 7)
	float scale;      // r / (1e6 + r): the scale from the device clock to the host frame clock
} _kf_snap_t;

static volatile _kf_snap_t _snap[2];
static volatile uint32_t _snap_seq;
#ifdef DEBUG_USB_TIME_TEST
static volatile uint32_t _snap_retries;
static volatile bool _snap_writing; // true during _kf_publish()
#endif

static void _kf_publish(void);

// keep_sync: keep the bus frame offset (the frame numbers continue). A new mount or resume clears it.
static void _kf_reset(int64_t n, uint32_t u, int64_t t8, bool keep_sync) {
	uint32_t resets = _kf.resets;
	bool synced = keep_sync && _kf.synced;
	int64_t frame_offset = _kf.frame_offset;
	_kf = (_kf_t){0};
	_kf.resets = resets + 1;
	_kf.synced = synced;
	_kf.frame_offset = synced ? frame_offset : 0;
	_kf.valid = true;
	_kf.cal_count = _ut.cal_count;
	_kf.n = n;
	_kf.base8 = t8;
	_kf.u_last = u;
	_kf.t8_last = t8;
	_kf.p00 = KF_SOF_SIGMA_NS * KF_SOF_SIGMA_NS;
	_kf.p11 = KF_INIT_RATE_SD * KF_INIT_RATE_SD;
	_kf.dt_min = UINT32_MAX;
}

// one SOF: frame (11 bits), USB count at the SOF (21 bits), TIMER1 low word after the SOF read
/**
 * SOF log (binary messages, smol_bin.c): the raw measured SOF time of each processed SOF, before the filter, from a bus frame on.
 * Compact: per entry the frame step dn (1 byte) and the deviation of the TIMER1 x8 step from dn * 1 ms (int16, 0.83 ns units).
 * The first entry has the absolute low 32 bits of TIMER1 x8 instead. 2048 entries: 6 KB (the heap has approx. 30 KB left).
 */
#define SOFLOG_N (2048u)
static uint8_t _soflog_dn[SOFLOG_N];
static int16_t _soflog_dev[SOFLOG_N];
static uint32_t _soflog_state; // SMOL_USB_TIME_SOFLOG_*
static uint32_t _soflog_count, _soflog_want, _soflog_sat;
static int64_t _soflog_start, _soflog_first_frame, _soflog_prev_t8;
static uint32_t _soflog_first_t8;

bool smol_usb_time_soflog_start(int64_t bus_frame, uint32_t count) {
	if (!_kf.valid || !_kf.synced || (count == 0) || (count > SOFLOG_N) || (bus_frame <= _kf.n + _kf.frame_offset))
		return false;
	_soflog_state = SMOL_USB_TIME_SOFLOG_WAIT;
	_soflog_start = bus_frame;
	_soflog_want = count;
	_soflog_count = 0;
	_soflog_sat = 0;
	return true;
}

void smol_usb_time_soflog_info(smol_usb_time_soflog_info_t* info) {
	info->state = _soflog_state;
	info->count = _soflog_count;
	info->capacity = SOFLOG_N;
	info->first_frame = _soflog_first_frame;
	info->first_t8_lo = _soflog_first_t8;
	info->saturated = _soflog_sat;
}

uint32_t smol_usb_time_soflog_get(uint32_t index, uint32_t n, uint8_t* dn, int16_t* dev) {
	uint32_t i = 0;
	for (; (i < n) && (index + i < _soflog_count); ++i) {
		dn[i] = _soflog_dn[index + i];
		dev[i] = _soflog_dev[index + i];
	}
	return i;
}

// one measured SOF: bus frame (after the step), TIMER1 x8
static void _soflog_sof(int64_t bus_frame, uint32_t dn, int64_t t8) {
	if (_soflog_state == SMOL_USB_TIME_SOFLOG_WAIT) {
		if (bus_frame < _soflog_start)
			return;
		_soflog_state = SMOL_USB_TIME_SOFLOG_RUN;
		_soflog_first_frame = bus_frame;
		_soflog_first_t8 = (uint32_t)t8;
		_soflog_dn[0] = 0;
		_soflog_dev[0] = 0;
		_soflog_count = 1;
		_soflog_prev_t8 = t8;
	}
	else if (_soflog_state == SMOL_USB_TIME_SOFLOG_RUN) {
		int64_t dev = (t8 - _soflog_prev_t8) - (int64_t)dn * FRAME_T8;
		if ((dev > INT16_MAX) || (dev < INT16_MIN) || (dn > 255u)) {
			_soflog_sat += 1;
			dev = (dev > 0) ? INT16_MAX : INT16_MIN;
		}
		_soflog_dn[_soflog_count] = (uint8_t)((dn > 255u) ? 255u : dn);
		_soflog_dev[_soflog_count] = (int16_t)dev;
		_soflog_count += 1;
		_soflog_prev_t8 = t8;
	}
	else
		return;
	if (_soflog_count >= _soflog_want)
		_soflog_state = SMOL_USB_TIME_SOFLOG_DONE;
}

static void _kf_sof(uint32_t frame, uint32_t u, uint32_t now_lo) {
	if (!_kf.valid || (_kf.cal_count != _ut.cal_count)) {
		_kf_reset(frame, u, _from_counter8(&_ut, u, _timer1_now64()), false);
		return;
	}
	// USB counts since the last processed SOF. The counter wraps every 43.7 ms: the TIMER1 time since that SOF gives the multiple of 2^21.
	// 32-bit math for up to approx. 14 s since that SOF, else the 64-bit map.
	uint32_t du;
	uint32_t e = now_lo - (uint32_t)(_kf.t8_last >> 3);
	if (e < 0x80000000u) {
		uint32_t du21 = (u - _kf.u_last) & USB_COUNT_MASK;
		uint32_t est = (e / 25u) * 8u; // error less than 8 counts
		int32_t k = (int32_t)(est - du21 + (USB_COUNT_WRAP / 2)) >> USB_COUNT_BITS;
		du = du21 + ((uint32_t)k << USB_COUNT_BITS);
	}
	else {
		int64_t du64 = (_from_counter8(&_ut, u, _timer1_now64()) - _kf.t8_last) / SYS_PER_USB_NUM;
		if ((du64 <= 0) || (du64 > (int64_t)UINT32_MAX)) {
			_kf_reset(frame, u, _from_counter8(&_ut, u, _timer1_now64()), false);
			return;
		}
		du = (uint32_t)du64;
	}
	int64_t t8 = _kf.t8_last + (int64_t)SYS_PER_USB_NUM * du;

	// frames since the last processed SOF: the 11-bit difference, plus the multiple of 2048 from the USB counts
	uint32_t d11 = (frame - (uint32_t)_kf.n) & USB_SOF_RD_BITS;
	int32_t est_frames = (int32_t)((du + USB_PER_FRAME / 2u) / USB_PER_FRAME);
	int32_t dn = (int32_t)d11 + 2048 * ((est_frames - (int32_t)d11 + 1024) >> 11);
	if (dn <= 0)
		return;
	if (dn > 1)
		_kf.gaps += 1;
	_kf.u_last = u;
	_kf.t8_last = t8;
	if (_soflog_state != SMOL_USB_TIME_SOFLOG_IDLE)
		_soflog_sof(_kf.n + dn + _kf.frame_offset, (uint32_t)dn, t8);

	// predict
	float fdn = (float)dn;
	float tau_p = _kf.tau + fdn * _kf.r;
	float p00 = _kf.p00 + 2.0f * fdn * _kf.p01 + fdn * fdn * _kf.p11 + KF_Q_OFFSET * fdn + KF_Q_RATE * fdn * fdn * fdn * (1.0f / 3.0f);
	float p01 = _kf.p01 + fdn * _kf.p11 + KF_Q_RATE * fdn * fdn * 0.5f;
	float p11 = _kf.p11 + KF_Q_RATE * fdn;
	_kf.n += dn;
	_kf.base8 += (int64_t)dn * FRAME_T8;

	// update. t8 - base8 is small: the offset change of dn frames, plus the jitter.
	float y = (float)(int32_t)(t8 - _kf.base8) * T8_TO_NS - tau_p;
	float s = p00 + KF_SOF_SIGMA_NS * KF_SOF_SIGMA_NS;
	if (y * y > KF_GATE_SIGMA * KF_GATE_SIGMA * s) {
		// outlier: keep the prediction
		_kf.tau = tau_p;
		_kf.p00 = p00;
		_kf.p01 = p01;
		_kf.p11 = p11;
		_kf.rejects += 1;
		if (++_kf.reject_run >= KF_RESET_REJECTS)
			_kf_reset(_kf.n, u, t8, true);
	}
	else {
		float k0 = p00 / s, k1 = p01 / s;
		_kf.tau = tau_p + k0 * y;
		_kf.r += k1 * y;
		_kf.p00 = (1.0f - k0) * p00;
		_kf.p01 = (1.0f - k0) * p01;
		_kf.p11 = p11 - k1 * p01;
		_kf.reject_run = 0;
		_kf.updates += 1;
		float ay = fabsf(y);
		_kf.y_sum2 += y * y;
		if (ay > _kf.y_max)
			_kf.y_max = ay;
		uint32_t bin = (uint32_t)(ay * (1.0f / KF_HIST_NS));
		_kf.y_hist[(bin < KF_HIST_BINS) ? bin : (KF_HIST_BINS - 1u)] += 1;
	}
	// integer part of tau into base8
	int32_t k8 = (int32_t)lroundf(_kf.tau * (1.0f / T8_TO_NS));
	_kf.base8 += k8;
	_kf.tau -= (float)k8 * T8_TO_NS;
}

bool smol_usb_time_sync(int64_t host_frame) {
	if (!_kf.valid)
		return false;
	// the host frame number has the same low 11 bits as the SOF frame number: round to a multiple of 2048
	int64_t d = host_frame - _kf.n;
	_kf.frame_offset = ((d + 1024) >> 11) << 11;
	_kf.synced = true;
	_kf_publish();
	return true;
}

bool smol_usb_time_is_synced(void) {
	return _kf.valid && _kf.synced;
}

bool smol_usb_time_has_sof(void) {
	return _kf.valid;
}

// fraction of the bus time in ns: the sub-ns part of the integer result, minus the filter offset, minus the scale to the host frame clock.
// dev_ns: approx. ns since the last processed SOF on the device clock. dev_ns * r / (1e6 + r) is approx. 0.5 ns per ms.
static inline float _bus_frac(float sub_ns, float dev_ns) {
	return sub_ns - _kf.tau - dev_ns * _kf.r / ((float)FRAME_NS + _kf.r);
}

int64_t smol_usb_time_bus_ns64(uint64_t t_timer1) {
	if (!_kf.valid)
		return SMOL_USB_TIME_NO_SOF;
	// TIMER1 x8 after the last processed SOF: d8 = 6a + b, thus 5a + 5b/6 ns on the device clock. 32-bit division for up to approx. 1.8 s.
	int64_t d8 = (int64_t)(t_timer1 * 8u) - _kf.base8;
	int64_t a;
	int32_t b;
	if (d8 == (int32_t)d8) {
		a = (int32_t)d8 / 6;
		b = (int32_t)d8 % 6;
	}
	else {
		a = d8 / 6;
		b = (int32_t)(d8 % 6);
	}
	float frac = _bus_frac((float)b * T8_TO_NS, (float)d8 * T8_TO_NS);
	return (_kf.n + _kf.frame_offset) * FRAME_NS + 5 * a + lroundf(frac);
}

uint32_t smol_usb_time_bus_ns32(uint32_t t_timer1) {
	if (!_kf.valid)
		return 0u;
	// TIMER1 ticks after the last processed SOF, 32-bit wrap math: valid for |t - SOF| < 2^31 ticks (14.3 s).
	// The SOF is at 8 * T + sub (TIMER1 x8), thus d8 = 8 * dt - sub. dt = 3m + c, and 20/3 ns per tick: 20m + 20c/3 - 5sub/6 ns.
	// 20m wraps mod 2^32 like the result. The bus frame part is the low 32 bits of (n + offset) * 1e6.
	uint32_t sub = (uint32_t)_kf.base8 & 7u;
	int32_t dt = (int32_t)(t_timer1 - (uint32_t)(_kf.base8 >> 3));
	int32_t m = dt / 3;
	int32_t c = dt - 3 * m;
	float frac = _bus_frac((float)c * (20.0f / 3.0f) - (float)sub * T8_TO_NS, (float)dt * (20.0f / 3.0f));
	return (uint32_t)(_kf.n + _kf.frame_offset) * (uint32_t)FRAME_NS + 20u * (uint32_t)m + (uint32_t)lroundf(frac);
}

// copy of the filter state for the readers on core 1 and in ISRs. Core 0 main loop only.
static void _kf_publish(void) {
#ifdef DEBUG_USB_TIME_TEST
	_snap_writing = true;
#endif
	uint32_t seq = _snap_seq + 1u;
	volatile _kf_snap_t* d = &_snap[seq & 1u];
	d->valid = _kf.valid;
	d->sof_lo = (uint32_t)(_kf.base8 >> 3);
	d->bus0 = (uint32_t)(_kf.n + _kf.frame_offset) * (uint32_t)FRAME_NS;
	d->off_ns = _kf.tau + (float)((uint32_t)_kf.base8 & 7u) * T8_TO_NS;
	d->scale = _kf.r / ((float)FRAME_NS + _kf.r);
	__dmb();
	_snap_seq = seq;
	__dmb();
#ifdef DEBUG_USB_TIME_TEST
	_snap_writing = false;
#endif
}

uint32_t __not_in_flash_func(smol_usb_time_bus_ns32_safe)(uint32_t t_timer1) {
	// copy a consistent snapshot
	uint32_t seq;
	_kf_snap_t k;
	uint32_t tries = 0;
	do {
		tries += 1;
		seq = _snap_seq;
		__dmb();
		volatile _kf_snap_t* src = &_snap[seq & 1u];
		k.valid = src->valid;
		k.sof_lo = src->sof_lo;
		k.bus0 = src->bus0;
		k.off_ns = src->off_ns;
		k.scale = src->scale;
		__dmb();
	} while (seq != _snap_seq);
#ifdef DEBUG_USB_TIME_TEST
	if (tries > 1u)
		_snap_retries += tries - 1u; // statistics only: not atomic, can lose counts if two contexts increment at the same time
#else
	(void)tries;
#endif
	if (!k.valid)
		return 0u;
	// the same math as smol_usb_time_bus_ns32(). Rounding inline (lroundf is in flash).
	int32_t dt = (int32_t)(t_timer1 - k.sof_lo);
	int32_t m = dt / 3;
	int32_t c = dt - 3 * m;
	float frac = (float)c * (20.0f / 3.0f) - k.off_ns - (float)dt * (20.0f / 3.0f) * k.scale;
	int32_t ifrac = (int32_t)(frac + ((frac >= 0.0f) ? 0.5f : -0.5f));
	return k.bus0 + 20u * (uint32_t)m + (uint32_t)ifrac;
}

#ifdef DEBUG_USB_TIME_TEST
/**
 * Test of smol_usb_time_bus_ns32_safe() from other contexts (console usb_time_test <s>).
 * Each context calls smol_usb_time_test_probe() with its own index, and only that context writes its statistics.
 * Check: between two calls of the same context less than 10 ms apart, the bus time must change by 20/3 ns per TIMER1 tick.
 * The expected error is some ns (the rate of approx. 0.5 ppm, the filter steps, the rounding). A torn snapshot gives an error of approx. 1 ms or more.
 */
#define TEST_MAX_DT_TICKS (10u * SYS_TICKS_PER_FRAME)
#define TEST_BAD_NS (100)

typedef struct {
	uint32_t calls, checked, bad;
	uint32_t in_write; // calls during a snapshot write (for the core 0 ISR: it interrupted the write)
	int32_t err_min, err_max;
	bool have;
	uint32_t t_prev, b_prev;
} _test_ctx_t;

static _test_ctx_t _test[SMOL_USB_TIME_TEST_CONTEXTS];
static volatile bool _test_on;
static uint64_t _test_end_us;
static repeating_timer_t _test_timer;

void __not_in_flash_func(smol_usb_time_test_probe)(uint32_t ctx) {
	if (!_test_on || (ctx >= SMOL_USB_TIME_TEST_CONTEXTS))
		return;
	bool writing = _snap_writing;
	uint32_t t = timer1_hw->timerawl;
	uint32_t b = smol_usb_time_bus_ns32_safe(t);
	_test_ctx_t* c = &_test[ctx];
	c->calls += 1;
	if (writing)
		c->in_write += 1;
	if (c->have) {
		uint32_t dt = t - c->t_prev;
		if (dt < TEST_MAX_DT_TICKS) {
			int32_t err = (int32_t)(b - c->b_prev) - (int32_t)(dt * 20u / 3u);
			if (err < c->err_min)
				c->err_min = err;
			if (err > c->err_max)
				c->err_max = err;
			if ((err > TEST_BAD_NS) || (err < -TEST_BAD_NS))
				c->bad += 1;
			c->checked += 1;
		}
	}
	c->t_prev = t;
	c->b_prev = b;
	c->have = true;
}

static bool _test_timer_cb(repeating_timer_t* rt) {
	(void)rt;
	smol_usb_time_test_probe(SMOL_USB_TIME_TEST_CORE0_ISR);
	return true;
}

bool smol_usb_time_test_start(uint32_t seconds) {
	if (_test_on || (seconds < 1u) || (seconds > 3600u) || !_kf.valid)
		return false;
	for (uint32_t i = 0; i < SMOL_USB_TIME_TEST_CONTEXTS; ++i)
		_test[i] = (_test_ctx_t){.err_min = INT32_MAX, .err_max = INT32_MIN};
	_snap_retries = 0;
	_test_end_us = time_us_64() + (uint64_t)seconds * 1000000u;
	if (!add_repeating_timer_us(-SMOL_USB_TIME_TEST_ISR_US, _test_timer_cb, NULL, &_test_timer))
		return false;
	__dmb();
	_test_on = true;
	return true;
}

static void _test_finish(void) {
	_test_on = false;
	cancel_repeating_timer(&_test_timer);
	// let the other contexts finish a probe in progress
	busy_wait_us(100);
	static const char* names[SMOL_USB_TIME_TEST_CONTEXTS] = {"core 1 idle loop", "core 0 timer ISR", "core 1 loop ISR"};
	info_println("usb time test: %" PRIu32 " snapshot retries (all contexts)", _snap_retries);
	for (uint32_t i = 0; i < SMOL_USB_TIME_TEST_CONTEXTS; ++i) {
		_test_ctx_t c = _test[i];
		info_println("usb time test: %s: %" PRIu32 " calls, %" PRIu32 " checked, %" PRIu32 " bad (> %d ns), error %" PRId32 "..%" PRId32 " ns, %" PRIu32 " calls during a snapshot write",
		             names[i], c.calls, c.checked, c.bad, TEST_BAD_NS, c.checked ? c.err_min : 0, c.checked ? c.err_max : 0, c.in_write);
	}
}
#endif // DEBUG_USB_TIME_TEST

static void _kf_print(void) {
	_kf_t kf = _kf;
	_kf.updates = _kf.rejects = _kf.gaps = 0;
	_kf.y_sum2 = _kf.y_max = 0.0f;
	_kf.dt_min = UINT32_MAX;
	_kf.dt_max = 0;
	for (uint32_t i = 0; i < KF_HIST_BINS; ++i)
		_kf.y_hist[i] = 0;
	if (!kf.valid) {
		info_println("usb sync: no SOF yet");
		return;
	}
	info_println("usb sync: frame %" PRId64 ", bus frame offset %" PRId64 " (%s), rate %.1f ppb (sd %.2f), offset sd %.2f ns",
	             kf.n, kf.frame_offset, kf.synced ? "synced" : "not synced", (double)(kf.r * 1000.0f), (double)(sqrtf(kf.p11) * 1000.0f), (double)sqrtf(kf.p00));
	info_println("usb sync: since the last print: %" PRIu32 " updates, %" PRIu32 " rejects, %" PRIu32 " gaps, %" PRIu32 " resets, innovation rms %.1f ns, max %.1f ns, update %" PRIu32 "..%" PRIu32 " ticks",
	             kf.updates, kf.rejects, kf.gaps, kf.resets, kf.updates ? (double)sqrtf(kf.y_sum2 / (float)kf.updates) : 0.0, (double)kf.y_max,
	             (kf.dt_min == UINT32_MAX) ? 0u : kf.dt_min, kf.dt_max);
	char line[200];
	int len = snprintf(line, sizeof(line), "usb sync: |innovation| histogram (%.0f ns bins):", (double)KF_HIST_NS);
	for (uint32_t i = 0; i < KF_HIST_BINS; ++i) {
		len += snprintf(line + len, sizeof(line) - (size_t)len, " %" PRIu32, kf.y_hist[i]);
		if (len >= (int)sizeof(line))
			break;
	}
	info_println("%s", line);
	uint64_t now = _timer1_now64();
	int64_t now_bus = smol_usb_time_bus_ns64(now);
	info_println("usb sync: bus time now %" PRId64 ".%06" PRId64 " ms", now_bus / FRAME_NS, now_bus % FRAME_NS);
	// check: bus_ns32 is the low 32 bits of bus_ns64, from the SOF - 14 s to the SOF + 14 s
	int32_t diff_min = INT32_MAX, diff_max = INT32_MIN, safe_min = INT32_MAX, safe_max = INT32_MIN;
	for (int32_t i = -14; i <= 14; ++i) {
		uint64_t t = now + (uint64_t)((int64_t)i * 1000003 * 150 + 7 * i);
		uint32_t b32 = smol_usb_time_bus_ns32((uint32_t)t);
		int32_t d = (int32_t)(b32 - (uint32_t)smol_usb_time_bus_ns64(t));
		if (d < diff_min)
			diff_min = d;
		if (d > diff_max)
			diff_max = d;
		d = (int32_t)(smol_usb_time_bus_ns32_safe((uint32_t)t) - b32);
		if (d < safe_min)
			safe_min = d;
		if (d > safe_max)
			safe_max = d;
	}
	info_println("usb sync: bus_ns32 - bus_ns64 (now - 14 s .. now + 14 s): %" PRId32 "..%" PRId32 " ns", diff_min, diff_max);
	info_println("usb sync: bus_ns32_safe - bus_ns32 (now - 14 s .. now + 14 s): %" PRId32 "..%" PRId32 " ns", safe_min, safe_max);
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
	_read_sof(&frame, &last);
	uint64_t t_now = _timer1_now64();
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

#ifdef DEBUG_USB_TIME_PULSE_GPIO
/**
 * Scope test of the bus time (console usb_pulse). A pulse at each bus time k * 1 ms + SMOL_USB_TIME_PULSE_PHASE_NS.
 * Two synced boards on the same bus must output the pulses at the same time. The scope measures the difference.
 * Width 2 us, 6 us if k % 16 == 0: both boards have the same frame numbers mod 2048, thus the wide pulses are the same frames.
 *
 * TIMER1 alarm 0 (core 0, TIMER1_IRQ_0, highest priority) starts PULSE_LEAD_TICKS before each edge. The ISR, with all interrupts off:
 *   - calculates the TIMER1 time of the edge with smol_usb_time_bus_ns32_safe() (safe in an ISR),
 *   - reads a CYCCNT/TIMER1 pair, and outputs the edge with _pulse_edge() (constant delay to the SIO write),
 *   - sets the alarm for frame k + 1.
 * The core 0 main loop only starts the chain (after usb_pulse 1 and the sync), and starts it again if the alarm was lost.
 * Each frame from the start gets a pulse, or it is counted: late (the ISR came too late for the edge) or lost (a restart).
 * The edge time has a quantization of one TIMER1 tick (6.67 ns), plus the constant delay of the SIO write.
 */
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/structs/sio.h"
#include "hardware/structs/m33.h"

#define PULSE_LEAD_TICKS (3000u)     // 20 us: alarm before the edge
#define PULSE_MIN_LEFT_NS (2000)     // in the ISR: less time to the edge than this is late
#define PULSE_START_MIN_NS (100000)  // the main loop starts the chain with an edge at least this far ahead
#define PULSE_LOST_TICKS (300000u)   // 2 ms after the alarm time without the ISR: the alarm is lost, restart
#define PULSE_WIDTH_TICKS (300u)
#define PULSE_MARK_TICKS (900u)
#define PULSE_MASK (1u << DEBUG_USB_TIME_PULSE_GPIO)
#define PULSE_ALARM (0u)
#define PULSE_IRQ TIMER1_IRQ_0
#define PULSE_PAIR_MAX_CYCLES (7u) // bench 2026-11-29: 96 % of the pairs are 7 cycles, the others 9 to 15+ (bus contention)
#define PULSE_PAIR_TRIES (64u)
#define PULSE_PAIR_HIST (16u)

static volatile bool _pulse_on;
static bool _pulse_init;
static volatile bool _pulse_armed;      // the chain runs (ISR owned after the start)
static volatile uint32_t _pulse_alarm;  // TIMER1 low word of the armed alarm
static int64_t _pulse_k;                // frame of the next edge
static uint32_t _pulse_t32;             // low 32 bits of the bus time of the next edge, ns
static int64_t _pulse_k_first;          // frame of the first edge of the chain (statistics)
static volatile int64_t _pulse_k_last;  // frame of the last ISR run (pulse or late)
static volatile uint32_t _pulse_count, _pulse_late, _pulse_starts, _pulse_lost, _pulse_pair_bad, _pulse_pair_max;
static int32_t _pulse_left_min;         // ns from the ISR start to the edge, minimum
static uint32_t _pulse_pair_hist[PULSE_PAIR_HIST]; // width of all pair reads, cycles
// check of the map: the bus time of a fixed TIMER1 time (t_ref, new each second) after each pulse. It must change only by a small filter correction.
#define CHK_JUMP_NS (5)
#define CHK_LOG (8u)
typedef struct {
	int64_t k;
	int32_t d_ns; // change of the bus time of t_ref since the previous pulse
} _chk_entry_t;
static bool _chk_have;
static uint32_t _chk_t_ref, _chk_b_prev;
static uint32_t _chk_count, _chk_jumps;
static int32_t _chk_dmin, _chk_dmax;
static _chk_entry_t _chk_log[CHK_LOG];
// CYCCNT - TIMER1 at the pair center, relative to the first pulse (both count clk_sys: must be constant)
#define OFF_HIST (16)
static bool _off_have;
static uint32_t _off_ref;
static uint32_t _off_hist[OFF_HIST]; // bins -8..+7 cycles, outside: in the end bins
// CYCCNT after the SIO write, minus c_target (_pulse_edge): must be constant
#define LAT_HIST (128u)
static uint32_t _lat_hist[LAT_HIST];

static void __no_inline_not_in_flash_func(_pulse_isr)(void);
static void __no_inline_not_in_flash_func(_at_isr)(void);

// CYCCNT, the GPIO, and the alarm IRQs of the pulse train (alarm 0) and of the one-shot pulse (alarm 1)
static void _pulse_hw_init(void) {
	if (_pulse_init)
		return;
	m33_hw->demcr |= M33_DEMCR_TRCENA_BITS;
	m33_hw->dwt_ctrl |= M33_DWT_CTRL_CYCCNTENA_BITS;
	gpio_init(DEBUG_USB_TIME_PULSE_GPIO);
	gpio_put(DEBUG_USB_TIME_PULSE_GPIO, 0);
	gpio_set_dir(DEBUG_USB_TIME_PULSE_GPIO, GPIO_OUT);
	irq_set_exclusive_handler(PULSE_IRQ, _pulse_isr);
	irq_set_priority(PULSE_IRQ, 0);
	irq_set_exclusive_handler(TIMER1_IRQ_1, _at_isr);
	irq_set_priority(TIMER1_IRQ_1, 0);
	_pulse_init = true;
}

static void _pulse_stop(void) {
	irq_set_enabled(PULSE_IRQ, false);
	timer1_hw->armed = 1u << PULSE_ALARM;
	hw_clear_bits(&timer1_hw->inte, 1u << PULSE_ALARM);
	timer1_hw->intr = 1u << PULSE_ALARM;
	_pulse_armed = false;
}

void smol_usb_time_pulse_set(bool on) {
	_pulse_hw_init();
	if (on && smol_usb_time_pulse_at_busy()) {
		warn_println("usb pulse: a one-shot pulse (usb_pulse_at) is armed, try again after it");
		return;
	}
	_pulse_on = false;
	_pulse_stop();
	_pulse_k_first = _pulse_k_last = INT64_MIN;
	_pulse_count = _pulse_late = _pulse_starts = _pulse_lost = _pulse_pair_bad = _pulse_pair_max = 0;
	_pulse_left_min = INT32_MAX;
	for (uint32_t i = 0; i < PULSE_PAIR_HIST; ++i)
		_pulse_pair_hist[i] = 0;
	_chk_have = false;
	_off_have = false;
	for (uint32_t i = 0; i < OFF_HIST; ++i)
		_off_hist[i] = 0;
	for (uint32_t i = 0; i < LAT_HIST; ++i)
		_lat_hist[i] = 0;
	_chk_count = _chk_jumps = 0;
	_chk_dmin = INT32_MAX;
	_chk_dmax = INT32_MIN;
	_pulse_on = on;
}

void smol_usb_time_pulse_print(void) {
	int64_t k0 = _pulse_k_first, k1 = _pulse_k_last;
	uint32_t count = _pulse_count, late = _pulse_late, lost = _pulse_lost;
	int64_t frames = ((k0 != INT64_MIN) && (k1 != INT64_MIN)) ? (k1 - k0 + 1) : 0;
	// each frame from the first edge to the last ISR run is a pulse, a late frame, or a frame lost before a restart
	int64_t unaccounted = frames - (int64_t)count - (int64_t)late - (int64_t)lost;
	info_println("usb pulse: %s, GPIO %d, %s, frames %" PRId64 "..%" PRId64 " (%" PRId64 "): %" PRIu32 " pulses, %" PRIu32 " late, %" PRIu32 " lost (%" PRIu32 " starts), %" PRId64 " not accounted",
	             _pulse_on ? "on" : "off", DEBUG_USB_TIME_PULSE_GPIO, smol_usb_time_is_synced() ? "synced" : "not synced",
	             (k0 == INT64_MIN) ? 0 : k0, (k1 == INT64_MIN) ? 0 : k1, frames, count, late, lost, _pulse_starts, unaccounted);
	info_println("usb pulse: ISR start to edge min %" PRId32 " ns, CYCCNT/TIMER1 pair max %" PRIu32 " cycles, %" PRIu32 " pairs not accepted",
	             (_pulse_left_min == INT32_MAX) ? 0 : _pulse_left_min, _pulse_pair_max, _pulse_pair_bad);
	char line[200];
	int len = snprintf(line, sizeof(line), "usb pulse: CYCCNT/TIMER1 pair width histogram (cycles, all reads, limit %u):", (unsigned)PULSE_PAIR_MAX_CYCLES);
	for (uint32_t i = 0; i < PULSE_PAIR_HIST; ++i) {
		if (_pulse_pair_hist[i])
			len += snprintf(line + len, sizeof(line) - (size_t)len, " %" PRIu32 "%s:%" PRIu32, i, (i == PULSE_PAIR_HIST - 1u) ? "+" : "", _pulse_pair_hist[i]);
		if (len >= (int)sizeof(line))
			break;
	}
	info_println("%s", line);
	len = snprintf(line, sizeof(line), "usb pulse: CYCCNT - TIMER1 offset change histogram (cycles -8..+7, end bins open):");
	for (int i = 0; i < OFF_HIST; ++i)
		if (_off_hist[i])
			len += snprintf(line + len, sizeof(line) - (size_t)len, " %d:%" PRIu32, i - 8, _off_hist[i]);
	info_println("%s", line);
	len = snprintf(line, sizeof(line), "usb pulse: edge latency histogram (CYCCNT after the SIO write - target, cycles):");
	for (uint32_t i = 0; i < LAT_HIST; ++i)
		if (_lat_hist[i])
			len += snprintf(line + len, sizeof(line) - (size_t)len, " %" PRIu32 "%s:%" PRIu32, i, (i == LAT_HIST - 1u) ? "+" : "", _lat_hist[i]);
	info_println("%s", line);
	info_println("usb pulse: map check: %" PRIu32 " checks, change of the bus time of t_ref %" PRId32 "..%" PRId32 " ns, %" PRIu32 " jumps (> %d ns)",
	             _chk_count, _chk_count ? _chk_dmin : 0, _chk_count ? _chk_dmax : 0, _chk_jumps, CHK_JUMP_NS);
	for (uint32_t i = 0; (i < CHK_LOG) && (i < _chk_jumps); ++i) {
		_chk_entry_t e = _chk_log[(_chk_jumps - 1u - i) % CHK_LOG];
		info_println("usb pulse: jump k %" PRId64 ": %" PRId32 " ns", e.k, e.d_ns);
	}
}

// ISR: the map check with the ISR-safe 32-bit bus time
static void __no_inline_not_in_flash_func(_pulse_check)(int64_t k, uint32_t now) {
	if (!_chk_have || ((now - _chk_t_ref) > 150000000u)) {
		_chk_t_ref = now;
		_chk_b_prev = smol_usb_time_bus_ns32_safe(now);
		_chk_have = true;
		return;
	}
	uint32_t bb = smol_usb_time_bus_ns32_safe(_chk_t_ref);
	int32_t d = (int32_t)(bb - _chk_b_prev);
	_chk_count += 1;
	if (d < _chk_dmin)
		_chk_dmin = d;
	if (d > _chk_dmax)
		_chk_dmax = d;
	if ((d > CHK_JUMP_NS) || (d < -CHK_JUMP_NS)) {
		_chk_log[_chk_jumps % CHK_LOG] = (_chk_entry_t){.k = k, .d_ns = d};
		_chk_jumps += 1;
	}
	_chk_b_prev = bb;
}

/**
 * The edge: wait on CYCCNT, set the GPIO, wait, clear it.
 * A plain poll loop (load CYCCNT, compare, branch) takes approx. 6 cycles per pass: the edge is then 0..5 cycles late, and the delay changes slowly
 * with the target phase (bench 2026-11-29: a sawtooth of 40 ns). Thus: poll until EDGE_COARSE cycles or fewer are left, read CYCCNT once,
 * then jump into a sled of single-cycle instructions at the point that gives a constant delay to the SIO write.
 * Returns CYCCNT just after the SIO write, minus c_target (the check: it must be constant).
 */
#define EDGE_COARSE (40)
#define EDGE_K (0)
#define EDGE_SLED (64)

static uint32_t __no_inline_not_in_flash_func(_pulse_edge)(uint32_t c_target, uint32_t c_end, uint32_t mask) {
	volatile uint32_t* cyc = &m33_hw->dwt_cyccnt;
	while ((int32_t)(c_target - *cyc) > EDGE_COARSE)
		;
	int32_t n = (int32_t)(c_target - *cyc) - EDGE_K;
	if (n < 0)
		n = 0;
	if (n > EDGE_SLED - 1)
		n = EDGE_SLED - 1;
	uint32_t after;
	__asm volatile(
		"adr r12, 1f\n"
		"sub r12, r12, %[n], lsl #1\n"
		"orr r12, r12, #1\n"
		"bx r12\n"
		".rept 64\n"
		"mov r8, r8\n"
		".endr\n"
		".balign 4\n"
		"1:\n"
		"str %[mask], [%[set]]\n"
		"ldr %[after], [%[cyc]]\n"
		: [after] "=&r"(after)
		: [n] "r"(n), [mask] "r"(mask), [set] "r"(&sio_hw->gpio_set), [cyc] "r"(cyc)
		: "r12", "memory");
	while ((int32_t)(*cyc - c_end) < 0)
		;
	sio_hw->gpio_clr = mask;
	return after - c_target;
}

// arm alarm 0 at a TIMER1 low word
static inline void _pulse_arm(uint32_t alarm) {
	_pulse_alarm = alarm;
	timer1_hw->alarm[PULSE_ALARM] = alarm;
}

static void __no_inline_not_in_flash_func(_pulse_isr)(void) {
	uint32_t irq = save_and_disable_interrupts();
	timer1_hw->intr = 1u << PULSE_ALARM;
	if (!_pulse_on || !_kf.synced) {
		_pulse_armed = false;
		restore_interrupts(irq);
		return;
	}
	int64_t k = _pulse_k;
	uint32_t now = timer1_hw->timerawl;
	int32_t dns = (int32_t)(_pulse_t32 - smol_usb_time_bus_ns32_safe(now));
	// TIMER1 time of the edge: 3/20 ticks per ns. The rate error (< 1 ppm) over 20 us is less than 0.02 ns.
	uint32_t target = now + (uint32_t)((dns * 3 + 10) / 20);
	bool done = false;
	if (dns >= PULSE_MIN_LEFT_NS) {
		if (dns < _pulse_left_min)
			_pulse_left_min = dns;
		// pair CYCCNT, TIMER1, CYCCNT: TIMER1 reads go over the bus and can stall, CYCCNT has no bus access (1 cycle = 1 TIMER1 tick at clk_sys)
		uint32_t c0, t, c1, tries = 0;
		do {
			c0 = m33_hw->dwt_cyccnt;
			t = timer1_hw->timerawl;
			c1 = m33_hw->dwt_cyccnt;
			_pulse_pair_hist[((c1 - c0) < PULSE_PAIR_HIST) ? (c1 - c0) : (PULSE_PAIR_HIST - 1u)] += 1;
		} while (((c1 - c0) > PULSE_PAIR_MAX_CYCLES) && (++tries < PULSE_PAIR_TRIES));
		int32_t left = (int32_t)(target - t);
		if ((c1 - c0) > PULSE_PAIR_MAX_CYCLES)
			_pulse_pair_bad += 1;
		else if (left > 0) {
			// the TIMER1 read is in [c0, c1]: use the center
			uint32_t c_mid = c0 + ((c1 - c0) >> 1);
			uint32_t off = c_mid - t;
			if (!_off_have) {
				_off_ref = off;
				_off_have = true;
			}
			int32_t doff = (int32_t)(off - _off_ref) + 8;
			_off_hist[(doff < 0) ? 0 : ((doff >= OFF_HIST) ? (OFF_HIST - 1) : doff)] += 1;
			uint32_t c_target = c_mid + (uint32_t)left;
			uint32_t lat = _pulse_edge(c_target, c_target + (((k & 15) == 0) ? PULSE_MARK_TICKS : PULSE_WIDTH_TICKS), PULSE_MASK);
			_lat_hist[(lat < LAT_HIST) ? lat : (LAT_HIST - 1u)] += 1;
			if ((c1 - c0) > _pulse_pair_max)
				_pulse_pair_max = c1 - c0;
			done = true;
		}
	}
	if (done)
		_pulse_count += 1;
	else
		_pulse_late += 1;
	_pulse_k_last = k;
	// next frame: approx. 1 ms later on the device clock (< 1 ppm error, negligible for the alarm)
	_pulse_k = k + 1;
	_pulse_t32 += (uint32_t)FRAME_NS;
	_pulse_arm(target + (uint32_t)SYS_TICKS_PER_FRAME - PULSE_LEAD_TICKS);
	restore_interrupts(irq);
	if (done)
		_pulse_check(k, now);
}

// core 0 main loop: start the chain, or start it again if the alarm was lost
static void _pulse_run(void) {
	if (!_pulse_on || !_kf.valid || !_kf.synced)
		return;
	if (_pulse_armed) {
		if ((int32_t)(timer1_hw->timerawl - (_pulse_alarm + PULSE_LOST_TICKS)) < 0)
			return;
		// the ISR did not run 2 ms after the alarm time: stop the chain, count the frames since the last ISR run as lost
		_pulse_stop();
	}
	uint64_t now = _timer1_now64();
	int64_t b = smol_usb_time_bus_ns64(now);
	if (b <= SMOL_USB_TIME_PULSE_PHASE_NS)
		return;
	int64_t k = (b - SMOL_USB_TIME_PULSE_PHASE_NS) / FRAME_NS + 1;
	int64_t dns = k * FRAME_NS + SMOL_USB_TIME_PULSE_PHASE_NS - b;
	if (dns < PULSE_START_MIN_NS) {
		k += 1;
		dns += FRAME_NS;
	}
	if (_pulse_k_first == INT64_MIN)
		_pulse_k_first = k;
	else if (k > _pulse_k_last + 1)
		_pulse_lost += (uint32_t)(k - _pulse_k_last - 1);
	_pulse_starts += 1;
	_pulse_k = k;
	_pulse_t32 = (uint32_t)(k * FRAME_NS + SMOL_USB_TIME_PULSE_PHASE_NS);
	uint32_t target = (uint32_t)now + (uint32_t)((dns * 3 + 10) / 20);
	timer1_hw->intr = 1u << PULSE_ALARM;
	hw_set_bits(&timer1_hw->inte, 1u << PULSE_ALARM);
	irq_set_enabled(PULSE_IRQ, true);
	_pulse_armed = true;
	_pulse_arm(target - PULSE_LEAD_TICKS);
}

/**
 * One-shot pulse at a bus time from the host (console usb_pulse_at <bus ns>), for the test of host scheduling.
 * TIMER1 alarm 1 (TIMER1_IRQ_1, highest priority), PULSE_LEAD_TICKS before the edge. The ISR does the same as the pulse train ISR:
 * the TIMER1 time of the edge from smol_usb_time_bus_ns32_safe(), a CYCCNT/TIMER1 pair, and _pulse_edge(). Width 10 us.
 * Only while the pulse train is off (the same GPIO and the same ISR priority).
 */
#define AT_ALARM (1u)
#define AT_IRQ TIMER1_IRQ_1
#define AT_WIDTH_TICKS (1500u)         // 10 us
#define AT_MIN_NS (1000000LL)          // the bus time must be at least 1 ms ahead
#define AT_MAX_NS (2000000000LL)       // and at most 2 s ahead (32-bit bus time in the ISR)
enum { AT_IDLE = SMOL_USB_TIME_AT_IDLE, AT_ARMED = SMOL_USB_TIME_AT_ARMED, AT_DONE = SMOL_USB_TIME_AT_DONE, AT_LATE = SMOL_USB_TIME_AT_LATE, AT_PAIR_BAD = SMOL_USB_TIME_AT_PAIR_BAD };
static const char* const _at_state_name[] = {"idle", "armed", "done", "late", "no good CYCCNT/TIMER1 pair"};

static volatile uint32_t _at_state;
static int64_t _at_bus;               // requested bus time, ns
static uint32_t _at_t32;              // low 32 bits of it
static volatile int32_t _at_left_ns;  // ISR start to the edge
static volatile uint32_t _at_lat;     // CYCCNT after the SIO write - target
static volatile uint32_t _at_pair;    // width of the accepted pair, cycles
static volatile uint32_t _at_target;  // TIMER1 low word of the edge
static volatile uint32_t _at_count;   // pulses done since boot

bool smol_usb_time_pulse_at_busy(void) {
	return _at_state == AT_ARMED;
}

static void __no_inline_not_in_flash_func(_at_isr)(void) {
	uint32_t irq = save_and_disable_interrupts();
	timer1_hw->intr = 1u << AT_ALARM;
	if (_at_state != AT_ARMED) {
		restore_interrupts(irq);
		return;
	}
	uint32_t now = timer1_hw->timerawl;
	int32_t dns = (int32_t)(_at_t32 - smol_usb_time_bus_ns32_safe(now));
	uint32_t target = now + (uint32_t)((dns * 3 + 10) / 20);
	_at_left_ns = dns;
	_at_target = target;
	uint32_t state = AT_LATE;
	if (dns >= PULSE_MIN_LEFT_NS) {
		uint32_t c0, t, c1, tries = 0;
		do {
			c0 = m33_hw->dwt_cyccnt;
			t = timer1_hw->timerawl;
			c1 = m33_hw->dwt_cyccnt;
		} while (((c1 - c0) > PULSE_PAIR_MAX_CYCLES) && (++tries < PULSE_PAIR_TRIES));
		int32_t left = (int32_t)(target - t);
		if ((c1 - c0) > PULSE_PAIR_MAX_CYCLES)
			state = AT_PAIR_BAD;
		else if (left > 0) {
			uint32_t c_target = c0 + ((c1 - c0) >> 1) + (uint32_t)left;
			_at_lat = _pulse_edge(c_target, c_target + AT_WIDTH_TICKS, PULSE_MASK);
			_at_pair = c1 - c0;
			_at_count = _at_count + 1u;
			state = AT_DONE;
		}
	}
	_at_state = state;
	restore_interrupts(irq);
}

bool smol_usb_time_pulse_at(int64_t bus_ns) {
	_pulse_hw_init();
	if (_pulse_on || !_kf.valid || !_kf.synced || (_at_state == AT_ARMED))
		return false;
	uint64_t now = _timer1_now64();
	int64_t dns = bus_ns - smol_usb_time_bus_ns64(now);
	if ((dns < AT_MIN_NS) || (dns > AT_MAX_NS))
		return false;
	uint32_t target = (uint32_t)now + (uint32_t)((dns * 3 + 10) / 20);
	_at_bus = bus_ns;
	_at_t32 = (uint32_t)bus_ns;
	_at_state = AT_ARMED;
	timer1_hw->intr = 1u << AT_ALARM;
	hw_set_bits(&timer1_hw->inte, 1u << AT_ALARM);
	irq_set_enabled(AT_IRQ, true);
	timer1_hw->alarm[AT_ALARM] = target - PULSE_LEAD_TICKS;
	// no log output here: the UART stdio driver blocks for approx. 7 ms per line (binary mode, smol_bin.c)
	return true;
}

// the state, with the check for a lost alarm
static uint32_t _at_state_now(void) {
	uint32_t st = _at_state;
	if (st == AT_ARMED) {
		// the alarm is lost if it is more than 2 ms past (32-bit compare: TIMER1 is far past the alarm)
		if ((int32_t)(timer1_hw->timerawl - (timer1_hw->alarm[AT_ALARM] + PULSE_LOST_TICKS)) > 0) {
			timer1_hw->armed = 1u << AT_ALARM;
			_at_state = st = AT_LATE;
		}
	}
	return st;
}

void smol_usb_time_pulse_at_info(smol_usb_time_pulse_at_info_t* info) {
	info->state = _at_state_now();
	info->bus_ns = _at_bus;
	info->left_ns = _at_left_ns;
	info->latency_cycles = _at_lat;
	info->pair_cycles = _at_pair;
	info->count = _at_count;
}

void smol_usb_time_pulse_at_print(void) {
	uint32_t st = _at_state_now();
	info_println("usb pulse at: %s, bus time %" PRId64 " ns, ISR start to edge %" PRId32 " ns, edge latency %" PRIu32 " cycles, pair %" PRIu32 " cycles, edge TIMER1 %" PRIu32 ", %" PRIu32 " pulses since boot",
	             _at_state_name[st], _at_bus, _at_left_ns, _at_lat, _at_pair, _at_target, _at_count);
}
#endif // DEBUG_USB_TIME_PULSE_GPIO

/**
 * Arrival stamp of the console OUT data, for the host sync check (usb_rx): the TIMER1 time and the SOF frame number when an OUT packet arrives.
 * A shared USBCTRL_IRQ handler. The SDK puts a handler with the same order priority at the head of the chain, thus this one runs before
 * the TinyUSB handler (also PICO_SHARED_IRQ_HANDLER_HIGHEST_ORDER_PRIORITY), which clears buf_status.
 */
// buf_status bit of the CDC OUT endpoint 0x02 of pico_stdio_usb (bit 2 * n + 1 for OUT endpoint n)
#define RX_EP_BIT (1u << (2u * 2u + 1u))

static bool _rx_installed;
static volatile uint32_t _rx_count;
static volatile uint32_t _rx_frame;
static volatile uint64_t _rx_t;

/**
 * USB bus diagnostics (console usb_err), for the search of the console losses (notes/usb-loss-2026-12-07.md).
 * Bus events: this IRQ handler records bus reset, suspend and resume before the TinyUSB handler clears them. tud_mount_cb and tud_umount_cb record mount and unmount.
 * SIE error bits: TinyUSB does not use them, thus they stay set until a write clears them. smol_usb_time_run() (core 0 main loop) reads and clears them in each pass.
 * A count is the number of passes that saw the bit: more errors between two passes count once. Device mode meaning (RP2350 datasheet, SIE_STATUS):
 *   RX_TIMEOUT: no ACK from the host after an IN packet (the packet or the ACK was corrupted on the bus), CRC and BIT_STUFF: a corrupted packet from the host,
 *   DATA_SEQ: a DATA0/DATA1 mismatch, RX_OVERFLOW: the receive buffer overflowed, ENDPOINT_ERROR: an endpoint error.
 */
#define USB_ERR_KINDS (6u)
static const uint32_t _err_bit[USB_ERR_KINDS] = {USB_SIE_STATUS_RX_TIMEOUT_BITS, USB_SIE_STATUS_CRC_ERROR_BITS, USB_SIE_STATUS_BIT_STUFF_ERROR_BITS,
                                                 USB_SIE_STATUS_DATA_SEQ_ERROR_BITS, USB_SIE_STATUS_RX_OVERFLOW_BITS, USB_SIE_STATUS_ENDPOINT_ERROR_BITS};
static const char* const _err_name[USB_ERR_KINDS] = {"rx_timeout", "crc", "bit_stuff", "data_seq", "rx_overflow", "endpoint"};
#define USB_ERR_ALL (USB_SIE_STATUS_RX_TIMEOUT_BITS | USB_SIE_STATUS_CRC_ERROR_BITS | USB_SIE_STATUS_BIT_STUFF_ERROR_BITS | USB_SIE_STATUS_DATA_SEQ_ERROR_BITS | \
                     USB_SIE_STATUS_RX_OVERFLOW_BITS | USB_SIE_STATUS_ENDPOINT_ERROR_BITS)
static uint32_t _err_count[USB_ERR_KINDS];
static uint32_t _err_total; // passes with any error bit
// the last error passes: TIMER1 time and the error bits
#define ERR_LOG_N (16u)
static uint64_t _err_log_t[ERR_LOG_N];
static uint32_t _err_log_bits[ERR_LOG_N];

static const char* const _evt_name[EVT_KINDS] = {"bus reset", "suspend", "resume", "mount", "unmount"};
#define EVT_LOG_N (16u)
typedef struct {
	uint64_t t;         // TIMER1
	uint32_t kind;
	uint32_t sie;       // SIE_STATUS at the event
	uint32_t err_total; // _err_total at the event
} _usb_evt_t;
static _usb_evt_t _evt_log[EVT_LOG_N];
static volatile uint32_t _evt_count;
static uint32_t _evt_kind_count[EVT_KINDS];

// USB IRQ (core 0) or a TinyUSB callback (tud_task, also from the USB IRQ context of stdio_usb): interrupts off for the record
static void __no_inline_not_in_flash_func(_evt_add)(uint32_t kind) {
	uint32_t save = save_and_disable_interrupts();
	_usb_evt_t* e = &_evt_log[_evt_count % EVT_LOG_N];
	e->t = _timer1_now64();
	e->kind = kind;
	e->sie = usb_hw->sie_status;
	e->err_total = _err_total;
	_evt_kind_count[kind] += 1u;
	_evt_count = _evt_count + 1u;
	restore_interrupts(save);
}

static void __no_inline_not_in_flash_func(_rx_irq)(void) {
	const uint32_t ints = usb_hw->ints;
	if ((ints & USB_INTS_BUFF_STATUS_BITS) && (usb_hw->buf_status & RX_EP_BIT)) {
		_rx_t = _timer1_now64();
		_rx_frame = usb_hw->sof_rd & USB_SOF_RD_BITS;
		_rx_count = _rx_count + 1u;
	}
	if (ints & USB_INTS_BUS_RESET_BITS)
		_evt_add(EVT_BUS_RESET);
	if (ints & USB_INTS_DEV_SUSPEND_BITS)
		_evt_add(EVT_SUSPEND);
	if (ints & USB_INTS_DEV_RESUME_FROM_HOST_BITS)
		_evt_add(EVT_RESUME);
}

// main loop: read and clear the SIE error bits
static void _err_poll(void) {
	const uint32_t bits = usb_hw->sie_status & USB_ERR_ALL;
	if (bits == 0u)
		return;
	usb_hw->sie_status = bits; // the error bits are write-1-to-clear: a 0 bit does not change
	for (uint32_t k = 0; k < USB_ERR_KINDS; ++k)
		if (bits & _err_bit[k])
			_err_count[k] += 1u;
	_err_log_t[_err_total % ERR_LOG_N] = _timer1_now64();
	_err_log_bits[_err_total % ERR_LOG_N] = bits;
	_err_total += 1u;
}

static void _err_names(char* buf, size_t n, uint32_t bits) {
	size_t len = 0;
	buf[0] = 0;
	for (uint32_t k = 0; k < USB_ERR_KINDS; ++k) {
		if ((bits & _err_bit[k]) && (len < n))
			len += (size_t)snprintf(buf + len, n - len, "%s%s", len ? " " : "", _err_name[k]);
	}
}

void smol_usb_time_err_print(bool clear) {
	// copy with the IRQ off: the event log changes in the USB IRQ
	static _usb_evt_t ev[EVT_LOG_N];
	uint32_t save = save_and_disable_interrupts();
	const uint32_t n_ev = _evt_count;
	for (uint32_t i = 0; i < EVT_LOG_N; ++i)
		ev[i] = _evt_log[i];
	uint32_t kc[EVT_KINDS];
	for (uint32_t k = 0; k < EVT_KINDS; ++k)
		kc[k] = _evt_kind_count[k];
	restore_interrupts(save);
	const uint64_t now = _timer1_now64();
	info_println("usb err: passes with an SIE error bit %" PRIu32 ": rx_timeout %" PRIu32 ", crc %" PRIu32 ", bit_stuff %" PRIu32 ", data_seq %" PRIu32 ", rx_overflow %" PRIu32 ", endpoint %" PRIu32,
	             _err_total, _err_count[0], _err_count[1], _err_count[2], _err_count[3], _err_count[4], _err_count[5]);
	info_println("usb err: events %" PRIu32 ": bus reset %" PRIu32 ", suspend %" PRIu32 ", resume %" PRIu32 ", mount %" PRIu32 ", unmount %" PRIu32 ", SIE_STATUS now 0x%08" PRIx32,
	             n_ev, kc[EVT_BUS_RESET], kc[EVT_SUSPEND], kc[EVT_RESUME], kc[EVT_MOUNT], kc[EVT_UMOUNT], usb_hw->sie_status);
	const uint32_t ne = (n_ev < EVT_LOG_N) ? n_ev : EVT_LOG_N;
	for (uint32_t i = 0; i < ne; ++i) {
		const _usb_evt_t* e = &ev[(n_ev - ne + i) % EVT_LOG_N];
		info_println("usb err: event %s, %.3f s before now, SIE_STATUS 0x%08" PRIx32 ", error passes before it %" PRIu32, _evt_name[e->kind], (double)(now - e->t) / 150e6, e->sie, e->err_total);
	}
	const uint32_t nr = (_err_total < ERR_LOG_N) ? _err_total : ERR_LOG_N;
	for (uint32_t i = 0; i < nr; ++i) {
		const uint32_t j = (_err_total - nr + i) % ERR_LOG_N;
		char names[80];
		_err_names(names, sizeof(names), _err_log_bits[j]);
		info_println("usb err: error pass %" PRIu32 ", %.3f s before now: %s", _err_total - nr + i + 1u, (double)(now - _err_log_t[j]) / 150e6, names);
	}
	if (clear) {
		for (uint32_t k = 0; k < USB_ERR_KINDS; ++k)
			_err_count[k] = 0;
		_err_total = 0;
		save = save_and_disable_interrupts();
		_evt_count = 0;
		for (uint32_t k = 0; k < EVT_KINDS; ++k)
			_evt_kind_count[k] = 0;
		restore_interrupts(save);
		info_println("usb err: counters cleared");
	}
}

static void _rx_install(void) {
	if (_rx_installed)
		return;
	// after stdio_usb init (TinyUSB adds its handler there). Add with the IRQ off.
	bool on = irq_is_enabled(USBCTRL_IRQ);
	irq_set_enabled(USBCTRL_IRQ, false);
	irq_add_shared_handler(USBCTRL_IRQ, _rx_irq, PICO_SHARED_IRQ_HANDLER_HIGHEST_ORDER_PRIORITY);
	irq_set_enabled(USBCTRL_IRQ, on);
	_rx_installed = true;
}

bool smol_usb_time_rx_last(uint32_t* count, uint32_t* frame, uint64_t* t_timer1) {
	uint32_t save = save_and_disable_interrupts();
	*count = _rx_count;
	*frame = _rx_frame;
	*t_timer1 = _rx_t;
	restore_interrupts(save);
	return *count != 0;
}

int64_t smol_usb_time_bus_now64(void) {
	return smol_usb_time_bus_ns64(_timer1_now64());
}

void smol_usb_time_print_rx(void) {
	uint32_t save = save_and_disable_interrupts();
	uint32_t count = _rx_count, frame = _rx_frame;
	uint64_t t_rx = _rx_t; // not "t": the log macros declare a local t
	restore_interrupts(save);
	if (count == 0) {
		info_println("usb rx: no OUT packet yet");
		return;
	}
	int64_t bus = smol_usb_time_bus_ns64(t_rx);
	int64_t now = smol_usb_time_bus_ns64(_timer1_now64());
	if (bus == SMOL_USB_TIME_NO_SOF) {
		info_println("usb rx: packets %" PRIu32 ", last: SOF frame %" PRIu32 ", TIMER1 %" PRIu64 ", no SOF in the filter", count, frame, t_rx);
		return;
	}
	// "now": the bus time just before the log time of this line, for the host check of the reply side
	info_println("usb rx: packets %" PRIu32 ", last: SOF frame %" PRIu32 ", TIMER1 %" PRIu64 ", bus time %" PRId64 ".%06" PRId64 " ms, now %" PRId64 ".%06" PRId64 " ms (%s)", count, frame, t_rx,
	             bus / FRAME_NS, bus % FRAME_NS, now / FRAME_NS, now % FRAME_NS, smol_usb_time_is_synced() ? "synced" : "not synced");
}

// SOF poll gaps (diagnostic): the poll in smol_usb_time_run() saw a frame number step other than 1. Times: TIMER1 low 32 bits.
#define POLLGAP_N (64u)
typedef struct {
	uint32_t frame_prev, frame;   // frame numbers of the two polls (11 bits)
	uint32_t t_new_prev;          // poll that saw frame_prev first
	uint32_t t_poll_prev;         // last poll before this one
	uint32_t t_poll;              // this poll
	uint32_t polls_same;          // polls that saw frame_prev again
} _pollgap_t;
static _pollgap_t _pollgap[POLLGAP_N];
static uint32_t _pollgap_count;
static uint32_t _poll_prev_t, _poll_new_t, _poll_same;

void smol_usb_time_print_gaps(void) {
	// copy and clear first: the log output is slow, and the next poll records the time of this print
	static _pollgap_t g[POLLGAP_N];
	uint32_t count = _pollgap_count;
	for (uint32_t i = 0; i < POLLGAP_N; ++i)
		g[i] = _pollgap[i];
	_pollgap_count = 0;
	uint32_t now = timer1_hw->timerawl;
	uint32_t n = (count < POLLGAP_N) ? count : POLLGAP_N;
	info_println("sof poll gaps: %" PRIu32 " since the last print, %" PRIu32 " listed, TIMER1 now %" PRIu32, count, n, now);
	for (uint32_t k = 0; k < n; ++k) {
		const _pollgap_t* r = &g[(count - n + k) % POLLGAP_N];
		info_println("sof gap: frames %" PRIu32 " -> %" PRIu32 " (step %" PRIu32 "), t_poll %" PRIu32 ", poll interval %" PRIu32 " us, since the first poll of the old frame %" PRIu32 " us, polls with the old frame %" PRIu32,
		             r->frame_prev, r->frame, (r->frame - r->frame_prev) & USB_SOF_RD_BITS, r->t_poll, (r->t_poll - r->t_poll_prev) / 150u, (r->t_poll - r->t_new_prev) / 150u, r->polls_same);
	}
}

void smol_usb_time_run(void) {
#ifdef DEBUG_USB_TIME_TEST
	if (_test_on && (time_us_64() >= _test_end_us))
		_test_finish();
#endif
	if (_print_pending) {
		_print_pending = false;
		smol_usb_time_print();
	}
	_rx_install();
	_err_poll();
	if (!_ut.valid)
		return;
#ifdef DEBUG_USB_TIME_PULSE_GPIO
	_pulse_run();
#endif
	// a new SOF: process it in the filter
	static uint32_t last_frame = UINT32_MAX;
	uint32_t frame, last;
	uint32_t t_poll = timer1_hw->timerawl;
	_read_sof(&frame, &last);
	if (frame == last_frame) {
		_poll_same += 1;
		_poll_prev_t = t_poll;
		return;
	}
	// poll gap record: the frame number changed by more than 1 since the last poll that saw a new frame
	uint32_t step = (frame - last_frame) & USB_SOF_RD_BITS;
	if ((last_frame != UINT32_MAX) && (step != 1u)) {
		_pollgap_t* g = &_pollgap[_pollgap_count % POLLGAP_N];
		g->frame_prev = last_frame;
		g->frame = frame;
		g->t_new_prev = _poll_new_t;
		g->t_poll_prev = _poll_prev_t;
		g->t_poll = t_poll;
		g->polls_same = _poll_same;
		_pollgap_count += 1;
	}
	_poll_same = 0;
	_poll_prev_t = t_poll;
	_poll_new_t = t_poll;
	last_frame = frame;
	uint32_t t0 = timer1_hw->timerawl;
	_kf_sof(frame, last, t0);
	_kf_publish();
	uint32_t dt = timer1_hw->timerawl - t0;
	if (dt < _kf.dt_min)
		_kf.dt_min = dt;
	if (dt > _kf.dt_max)
		_kf.dt_max = dt;
}

void smol_usb_time_print_sync(void) {
	_kf_print();
}
