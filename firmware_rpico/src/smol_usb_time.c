#include "smol_usb_time.h"

#include "pico_debug.h"
#include "smol_servo_parameters.h"

#include "hardware/structs/timer.h"
#include "hardware/structs/usb.h"
#include "hardware/clocks.h"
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

void smol_usb_time_run(void) {
#ifdef DEBUG_USB_TIME_TEST
	if (_test_on && (time_us_64() >= _test_end_us))
		_test_finish();
#endif
	if (_print_pending) {
		_print_pending = false;
		smol_usb_time_print();
	}
	if (!_ut.valid)
		return;
	// a new SOF: process it in the filter
	static uint32_t last_frame = UINT32_MAX;
	uint32_t frame, last;
	_read_sof(&frame, &last);
	if (frame == last_frame)
		return;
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
