#include "smol_motion.h"

#include "smol_foc.h"
#include "smol_usb_time.h"
#include "smol_servo_parameters.h"
#include "pico_debug.h"

#include "hardware/sync.h"
#include "pico.h"

#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/**
 * Motion queue. See smol_motion.h and notes/motion-control.md.
 *
 * Queue: a ring of SMOL_MOT_QUEUE_N segments. Core 0 writes a slot, then increments _wr. Core 1 reads slot _rd, then increments _rd when the segment ends.
 * Core 1 segment form: the start position in Q16 counts (int64, from the motion origin) plus the displacement polynomial in Q8 counts (int32, 24.8)
 *   on the centered time x = 2 u - 1 in Q31 (u: the normalized time 0..1).
 *   Fixed point, not float: in the monomial basis on u the terms of a segment cancel (rest to rest: 35, -84, 70, -20 x the displacement), and a float sum
 *   of these large terms has errors of several counts. On x in [-1, 1] the terms are much smaller (rest to rest: sum 3.5 x the displacement), thus 32 bits are
 *   sufficient: each Horner step is one 32 x 32 -> 64 multiplication (SMULL, the high word). The core 0 push limits the sum of |d_k| (push error "range").
 *   Horner rounding: at most 1 LSB (1/256 count) per step. Test (random segments, all loops): error at most 0.03 counts, rms 0.004 counts, against the double polynomial.
 *   Velocity (counts per loop) and acceleration (counts per loop^2): float polynomials, for the feedforward and the LQR.
 * Core 1 time: the low 32 bits of the bus time (ns). A segment is at most 1 s long, and an explicit start is at most 1 s ahead, thus the int32 differences are valid.
 * Core 1 rules: RAM only, float only, no int64 multiplication (__aeabi_lmul is in flash): the 64 x 32 bit product uses 32 x 32 -> 64 multiplications.
 */

#define MOT_CPT (16384.0)
#define MOT_FLOOP ((double)SMOL_SERVO_LOOP_FREQ_HZ)
// Q16 counts per nrev
#define MOT_Q16_PER_NREV (MOT_CPT * 65536.0 / SMOL_MOT_NREV_PER_REV)
#define MOT_COUNTS_PER_NREV (MOT_CPT / SMOL_MOT_NREV_PER_REV)
// Q8 counts per nrev
#define MOT_Q8_PER_NREV (MOT_CPT * 256.0 / SMOL_MOT_NREV_PER_REV)
// the limit of |position| (Q16): int64 with a margin
#define MOT_Q_SUM_MAX (1152921504606846976.0)
// the limit of the sum of |d_k| (Q8, 2^30 = 256 rev): the Horner partial sums stay below it, a margin of 2 to int32
#define MOT_D_SUM_MAX (1073741824.0)
// the largest float below 1: x = 2 u - 1 then fits in Q31
#define MOT_U_MAX (0x1.fffffep-1f)
#define MOT_PEAK_SAMPLES (64u)
#define MOT_ENTER_TIMEOUT_NS (200000000)

typedef struct {
	uint32_t t0;     // low 32 bits of the start bus time (ns)
	uint32_t dur;    // ns
	float inv_dur;   // 1 / ns
	uint32_t rest;   // the segment ends at rest
	int64_t q0;      // start position, Q16 counts from the origin (the end of the segment before it)
	int64_t q_end;   // end position, Q16 counts from the origin
	int32_t d[8];    // displacement from q0, Q8 counts, on x = 2 u - 1 in Q31
	float vc[7];     // velocity, counts per loop
	float ac[6];     // acceleration, counts per loop^2
	float v_end;
	float a_end;
} _seg_t;

static _seg_t _q[SMOL_MOT_QUEUE_N];
static volatile uint32_t _wr;  // core 0
static volatile uint32_t _rd;  // core 1

// core 1 state
static volatile uint32_t _st = SMOL_MOT_OFF;
static volatile uint32_t _fault1;
static volatile uint32_t _done;
static int64_t _pos;
static float _v, _a;
static volatile float _err;
// the requests of core 0: core 1 copies the request number to the ack
static volatile uint32_t _abort_req, _abort_ack;
static volatile uint32_t _enter_req, _enter_ack;
static volatile bool _enter_ok;
// the brake acceleration (counts per loop^2), log decimation
static volatile float _brake = 0.0f;
static volatile uint32_t _log_dec;
static uint32_t _log_k;
// position reference for core 0 (sequence lock, odd: core 1 writes)
static volatile uint32_t _pub_seq;
static volatile int64_t _pub_pos;
// log ring
static smol_mot_log_t _log[SMOL_MOT_LOG_N];
static volatile uint32_t _log_w;

// core 0
static struct {
	// limits (nrev/s^k)
	double v_max, a_max, j_max, brake;
	uint32_t log_dec;
} _cfg = {
	.v_max = 5.0 * SMOL_MOT_NREV_PER_REV,
	.a_max = 500.0 * SMOL_MOT_NREV_PER_REV,
	.j_max = 1e6 * SMOL_MOT_NREV_PER_REV,
	.brake = 100.0 * SMOL_MOT_NREV_PER_REV,
	.log_dec = 40u,
};
static bool _enter_pending;
static int64_t _enter_t_ns;
static uint32_t _fault0;      // fault while the state is OFF (SERVO, ENTER)
static smol_mot_state_t _tail; // end state of the last queued segment
static int64_t _tail_end;      // its end time (bus ns)
static int64_t _tail_q;        // its end position (Q16)
static uint32_t _pushed;
static uint32_t _st_seen = SMOL_MOT_OFF;
static uint32_t _fault_seen;

static const char* const _st_names[] = {"off", "enter", "hold", "run", "brake", "fault"};
static const char* const _fault_names[] = {"none", "queue underrun", "abort", "servo stopped", "servo not at rest in position hold"};
static const char* const _err_names[] = {"ok", "state", "queue full", "duration", "start time", "limit", "range", "no bus time"};

/**
 * Core 1
 */

// p * x for x = xq / 2^31 in [-1, 1): the high word of the 32 x 32 -> 64 product (SMULL) is p * x / 2. |p * x| <= |p|, no overflow.
static inline int32_t __not_in_flash_func(_mul_q31)(int32_t p, int32_t xq) {
	return 2 * (int32_t)(((int64_t)p * (int64_t)xq) >> 32);
}

static inline void __not_in_flash_func(_eval)(const _seg_t* s, int32_t e) {
	float u = (float)e * s->inv_dur;
	if (u < 0.0f)
		u = 0.0f;
	else if (u > MOT_U_MAX)
		u = MOT_U_MAX;
	const int32_t xq = (int32_t)((2.0f * u - 1.0f) * 2147483648.0f);
	int32_t p = s->d[7];
#pragma GCC unroll 7
	for (int k = 6; k >= 0; --k)
		p = s->d[k] + _mul_q31(p, xq);
	float v = s->vc[6];
#pragma GCC unroll 6
	for (int k = 5; k >= 0; --k)
		v = v * u + s->vc[k];
	float a = s->ac[5];
#pragma GCC unroll 5
	for (int k = 4; k >= 0; --k)
		a = a * u + s->ac[k];
	_pos = s->q0 + (int64_t)p * 256;
	_v = v;
	_a = a;
}

/**
 * Core 1 rule: the same work in each loop of the motion mode (predictable loop time, notes/timing-review.md 18.8). smol_motion_step evaluates a segment in
 * each loop (HOLD, FAULT and BRAKE: a rest segment at the hold position), the state changes are selects, and the brake is calculated in each loop.
 * A motion entry (smol_motion_core1_enter) only sets a request: the next smol_motion_step resets the state with selects, then answers core 0.
 */
// rest segment: d = 0, vc = 0, ac = 0, inv_dur = 0. smol_motion_step sets q0 to the hold position.
static _seg_t _rest;
// entry request of smol_motion_core1_enter(true) and its request number (core 1)
static bool _ent;
static uint32_t _ent_req;

void __no_inline_not_in_flash_func(smol_motion_core1_enter)(bool ok) {
	if (ok) {
		// the reset and the answer follow in smol_motion_step of this loop (the FOC calls it after this in the motion mode)
		_ent = true;
		_ent_req = _enter_req;
		return;
	}
	_enter_ok = false;
	__dmb();
	_enter_ack = _enter_req;
}

void __no_inline_not_in_flash_func(smol_motion_core1_off)(void) {
	_st = SMOL_MOT_OFF;
}

bool __no_inline_not_in_flash_func(smol_motion_core1_at_rest)(void) {
	const uint32_t st = _st;
	return (st == SMOL_MOT_HOLD) || (st == SMOL_MOT_FAULT);
}

void __no_inline_not_in_flash_func(smol_motion_step)(uint32_t t_ns, int64_t* pos_q16, float* v, float* acc) {
	// entry: the reset values (select)
	const bool ent = _ent;
	_ent = false;
	const uint32_t wr = _wr;
	uint32_t st = ent ? SMOL_MOT_HOLD : _st;
	uint32_t f1 = ent ? SMOL_MOT_FAULT_NONE : _fault1;
	const uint32_t rd = ent ? wr : _rd;
	const int64_t pos = ent ? 0 : _pos;
	const float vel = ent ? 0.0f : _v;
	const uint32_t done = ent ? 0u : _done;
	_log_w = ent ? 0u : _log_w;
	_log_k = ent ? 0u : _log_k;
	// abort of core 0: RUN brakes, HOLD goes to FAULT (an entry discards a pending abort)
	const uint32_t ar = _abort_req;
	const bool ab = !ent && (ar != _abort_ack);
	_abort_ack = ar;
	f1 = (ab && ((st == SMOL_MOT_RUN) || (st == SMOL_MOT_HOLD))) ? SMOL_MOT_FAULT_ABORT : f1;
	st = (ab && (st == SMOL_MOT_RUN)) ? SMOL_MOT_BRAKE : ((ab && (st == SMOL_MOT_HOLD)) ? SMOL_MOT_FAULT : st);
	// the head segment (the slot data after the write index)
	__dmb();
	const _seg_t* const s = &_q[rd % SMOL_MOT_QUEUE_N];
	const int32_t e = (int32_t)(t_ns - s->t0);
	// HOLD: the head segment starts
	st = ((st == SMOL_MOT_HOLD) && (rd != wr) && (e >= 0)) ? SMOL_MOT_RUN : st;
	// RUN: the head segment ends in this loop. At most one segment per loop: a segment is at least 1 ms long.
	const bool end = (st == SMOL_MOT_RUN) && (e >= (int32_t)s->dur);
	const uint32_t rd1 = rd + (end ? 1u : 0u);
	const bool more = (rd1 != wr);
	const _seg_t* const s1 = &_q[rd1 % SMOL_MOT_QUEUE_N];
	const int32_t e1 = (int32_t)(t_ns - s1->t0);
	// after the end: the next segment (e1 >= 0), HOLD (empty queue after a segment that ends at rest, or a gap after it), BRAKE (underrun)
	const bool rest = (s->rest != 0u);
	const bool to_brake = end && !more && !rest;
	const bool to_hold = end && ((!more && rest) || (more && (e1 < 0)));
	f1 = to_brake ? SMOL_MOT_FAULT_UNDERRUN : f1;
	st = to_brake ? SMOL_MOT_BRAKE : (to_hold ? SMOL_MOT_HOLD : st);
	_rd = rd1;
	_done = done + (end ? 1u : 0u);
	// the start state of HOLD and BRAKE: the end of the segment, or the state of the last loop
	const int64_t p0 = end ? s->q_end : pos;
	const float v0 = end ? s->v_end : vel;
	// evaluation in each loop: RUN the segment (the next one after an end), else the rest segment at p0
	const bool run = (st == SMOL_MOT_RUN);
	_rest.q0 = p0;
	_eval(run ? (end ? s1 : s) : &_rest, end ? e1 : e);
	// brake in each loop (used in BRAKE): the speed to zero with the brake acceleration, then FAULT
	const float b = _brake;
	float dv = -v0;
	dv = (dv > b) ? b : dv;
	dv = (dv < -b) ? -b : dv;
	const float v1 = v0 + dv;
	const bool brk = (st == SMOL_MOT_BRAKE);
	const int64_t p1 = p0 + (int32_t)(v1 * 65536.0f);
	_pos = brk ? p1 : _pos;
	_v = brk ? v1 : _v;
	_a = brk ? dv : _a;
	st = (brk && (v1 == 0.0f)) ? SMOL_MOT_FAULT : st;
	_fault1 = f1;
	_st = st;
	*pos_q16 = _pos;
	*v = _v;
	*acc = _a;
	_pub_seq += 1u;
	__dmb();
	_pub_pos = _pos;
	__dmb();
	_pub_seq += 1u;
	// entry: the answer to core 0 after the reset (the same store in each loop)
	_enter_ok = ent ? true : _enter_ok;
	__dmb();
	_enter_ack = ent ? _ent_req : _enter_ack;
}

// the log sample of each loop goes to slot _log_w (constant work), _log_w advances each _log_dec loops (0: no log)
void __no_inline_not_in_flash_func(smol_motion_core1_log)(uint32_t t_ns, int64_t pos_q16, float err, float iq) {
	_err = err;
	const uint32_t w = _log_w;
	smol_mot_log_t* l = &_log[w % SMOL_MOT_LOG_N];
	l->t_ns = t_ns;
	// Q16 to float without an int64 to float conversion (__aeabi_l2f is in flash)
	l->ref = (float)(int32_t)(pos_q16 >> 16) + (float)(uint32_t)(pos_q16 & 0xffff) * (1.0f / 65536.0f);
	l->err = err;
	l->iq = iq;
	const uint32_t dec = _log_dec;
	const uint32_t k = _log_k + 1u;
	const bool adv = (k >= dec) && (dec != 0u);
	_log_k = (k >= dec) ? 0u : k;
	__dmb();
	_log_w = w + (adv ? 1u : 0u);
}

/**
 * Core 0
 */

const char* smol_motion_state_name(uint32_t st) {
	return (st < SMOL_MOT_NUM_STATES) ? _st_names[st] : "?";
}

const char* smol_motion_fault_name(uint32_t f) {
	return (f < SMOL_MOT_NUM_FAULTS) ? _fault_names[f] : "?";
}

const char* smol_motion_err_name(uint32_t e) {
	return (e < SMOL_MOT_NUM_ERRS) ? _err_names[e] : "?";
}

static uint32_t _state(void) {
	return _enter_pending ? SMOL_MOT_ENTER : _st;
}

static int64_t _ref_q16(void) {
	for (;;) {
		const uint32_t sq = _pub_seq;
		__dmb();
		const int64_t p = _pub_pos;
		__dmb();
		if (!(sq & 1u) && (sq == _pub_seq))
			return p;
	}
}

static void _apply_cfg(void) {
	_brake = (float)(_cfg.brake * MOT_COUNTS_PER_NREV / (MOT_FLOOP * MOT_FLOOP));
	_log_dec = _cfg.log_dec;
}

bool smol_motion_active(void) {
	return _state() != SMOL_MOT_OFF;
}

smol_mot_err_t smol_motion_enable(void) {
	if (_enter_pending)
		return SMOL_MOT_ERR_STATE;
	if (!smol_usb_time_has_sof()) {
		err_println("mot: enable: no USB bus time (no SOF)");
		return SMOL_MOT_ERR_TIME;
	}
	const uint32_t st = _st;
	if ((st == SMOL_MOT_RUN) || (st == SMOL_MOT_BRAKE) || ((st == SMOL_MOT_HOLD) && (_rd != _wr))) {
		err_println("mot: enable: the motion is not at rest (state %s)", smol_motion_state_name(st));
		return SMOL_MOT_ERR_STATE;
	}
	_apply_cfg();
	_enter_req += 1u;
	_enter_pending = true;
	_enter_t_ns = smol_usb_time_bus_now64();
	if (!smol_foc_motion_request(true)) {
		_enter_pending = false;
		_fault0 = SMOL_MOT_FAULT_SERVO;
		err_println("mot: enable: the FOC servo does not run (foc_start)");
		return SMOL_MOT_ERR_STATE;
	}
	return SMOL_MOT_OK;
}

smol_mot_err_t smol_motion_disable(void) {
	const uint32_t st = _state();
	if (st == SMOL_MOT_OFF)
		return SMOL_MOT_OK;
	if (!((st == SMOL_MOT_FAULT) || ((st == SMOL_MOT_HOLD) && (_rd == _wr)))) {
		err_println("mot: disable: the motion is not at rest with an empty queue (state %s)", smol_motion_state_name(st));
		return SMOL_MOT_ERR_STATE;
	}
	if (!smol_foc_motion_request(false))
		return SMOL_MOT_ERR_STATE;
	return SMOL_MOT_OK;
}

void smol_motion_abort(void) {
	_abort_req += 1u;
}

smol_mot_err_t smol_motion_push(int64_t start_ns, uint32_t dur_ns, const smol_mot_state_t* end) {
	const uint32_t st = _state();
	if ((st != SMOL_MOT_HOLD) && (st != SMOL_MOT_RUN))
		return SMOL_MOT_ERR_STATE;
	if (_abort_req != _abort_ack)
		return SMOL_MOT_ERR_STATE;
	const uint32_t wr = _wr;
	if (wr - _rd >= SMOL_MOT_QUEUE_N)
		return SMOL_MOT_ERR_FULL;
	if ((dur_ns < SMOL_MOT_SEG_MIN_NS) || (dur_ns > SMOL_MOT_SEG_MAX_NS))
		return SMOL_MOT_ERR_DURATION;
	if (!smol_usb_time_has_sof())
		return SMOL_MOT_ERR_TIME;
	const int64_t now = smol_usb_time_bus_now64();
	const bool rest0 = smol_mot_state_at_rest(&_tail);
	if (start_ns == SMOL_MOT_START_CONTINUE)
		start_ns = _tail_end;
	if (start_ns != _tail_end) {
		// a gap: only after rest, ahead of now by the lead, within the gap limit
		if (!rest0 || (start_ns < _tail_end) || (start_ns < now + SMOL_MOT_LEAD_MIN_NS))
			return SMOL_MOT_ERR_START;
	}
	// too late: the segment before it ended (core 1 holds or brakes), or a start at rest in the past
	if (start_ns < now)
		return SMOL_MOT_ERR_START;
	if (start_ns - ((now > _tail_end) ? now : _tail_end) > SMOL_MOT_GAP_MAX_NS)
		return SMOL_MOT_ERR_START;

	const double t = 1e-9 * (double)dur_ns;
	double c[8];
	smol_mot_seg_coef(&_tail, end, t, c);
	double pk[3];
	smol_mot_seg_peaks(c, t, MOT_PEAK_SAMPLES, pk);
	if ((pk[0] > _cfg.v_max) || (pk[1] > _cfg.a_max) || (pk[2] > _cfg.j_max))
		return SMOL_MOT_ERR_LIMIT;

	_seg_t* s = &_q[wr % SMOL_MOT_QUEUE_N];
	// position: the start is the exact end of the segment before it (Q16), the end is the rounded end position
	const double q_end_d = (double)end->p * MOT_Q16_PER_NREV;
	if (!(fabs(q_end_d) < MOT_Q_SUM_MAX))
		return SMOL_MOT_ERR_RANGE;
	const int64_t q_end = (int64_t)llround(q_end_d);
	// displacement on x = 2 u - 1: u^k = (x + 1)^k / 2^k, thus d_m = sum over k >= max(m, 1) of c_k C(k, m) / 2^k (nrev)
	double dd[8] = {0.0};
	for (int k = 1; k < 8; ++k) {
		const double ck = c[k] / (double)(1u << k);
		double bin = 1.0;  // C(k, m)
		for (int m = 0; m <= k; ++m) {
			dd[m] += ck * bin;
			bin = bin * (double)(k - m) / (double)(m + 1);
		}
	}
	double dsum = 0.0;
	int32_t d[8];
	for (int m = 0; m < 8; ++m) {
		const double dq = dd[m] * MOT_Q8_PER_NREV;
		dsum += fabs(dq);
		if (!(dsum < MOT_D_SUM_MAX))
			return SMOL_MOT_ERR_RANGE;
		d[m] = (int32_t)llround(dq);
	}
	// the ends after the rounding: p(-1) = 0 exactly (d0). p(1) = the end displacement (Q8) within 1 LSB: d1 + delta and d0 + delta change p(1) by 2 delta, p(-1) not.
	const int64_t dq16 = q_end - _tail_q;
	const int64_t disp8 = (dq16 >= 0) ? ((dq16 + 128) / 256) : -((-dq16 + 128) / 256);
	const int64_t odd = (int64_t)d[1] + d[3] + d[5] + d[7];
	const int64_t even = (int64_t)d[2] + d[4] + d[6];
	const int64_t delta = (disp8 - 2 * odd) / 2;
	d[1] = (int32_t)(d[1] + delta);
	d[0] = (int32_t)(odd + delta - even);
	// each core 1 Horner step (2 x the high word of p x) is 0..2 LSB too low: + 1 in d_0..d_6 centers the error (-1..+1 LSB per step)
	for (int m = 0; m < 7; ++m)
		d[m] += 1;
	memcpy(s->d, d, sizeof(d));
	s->q0 = _tail_q;
	s->q_end = q_end;
	const double kv = MOT_COUNTS_PER_NREV / (t * MOT_FLOOP);
	const double ka = kv / (t * MOT_FLOOP);
	for (int k = 1; k < 8; ++k)
		s->vc[k - 1] = (float)((double)k * c[k] * kv);
	for (int k = 2; k < 8; ++k)
		s->ac[k - 2] = (float)((double)(k * (k - 1)) * c[k] * ka);
	s->v_end = (float)((double)end->v * MOT_COUNTS_PER_NREV / MOT_FLOOP);
	s->a_end = (float)((double)end->a * MOT_COUNTS_PER_NREV / (MOT_FLOOP * MOT_FLOOP));
	s->t0 = (uint32_t)start_ns;
	s->dur = dur_ns;
	s->inv_dur = (float)(1.0 / (double)dur_ns);
	s->rest = smol_mot_state_at_rest(end) ? 1u : 0u;
	__dmb();
	_wr = wr + 1u;

	_tail = *end;
	_tail_end = start_ns + (int64_t)dur_ns;
	_tail_q = q_end;
	_pushed += 1u;
	return SMOL_MOT_OK;
}

void smol_motion_status(smol_mot_status_t* s) {
	const uint32_t st = _state();
	s->state = st;
	s->fault = (st == SMOL_MOT_OFF) ? _fault0 : _fault1;
	const uint32_t wr = _wr;
	s->queued = (st == SMOL_MOT_OFF) ? 0u : (wr - _rd);
	s->done = _done;
	s->now_ns = smol_usb_time_has_sof() ? smol_usb_time_bus_now64() : 0;
	s->tail_end_ns = _tail_end;
	s->ref_nrev = (int64_t)llround((double)_ref_q16() / MOT_Q16_PER_NREV);
	s->err_counts = _err;
	s->log_count = _log_w;
	s->pushed = _pushed;
}

int smol_motion_set(uint32_t which, double value) {
	if (!(value >= 0.0))
		return -1;
	switch (which) {
	case SMOL_MOT_SET_V_MAX: if (!(value > 0.0)) return -1; _cfg.v_max = value; break;
	case SMOL_MOT_SET_A_MAX: if (!(value > 0.0)) return -1; _cfg.a_max = value; break;
	case SMOL_MOT_SET_J_MAX: if (!(value > 0.0)) return -1; _cfg.j_max = value; break;
	case SMOL_MOT_SET_BRAKE: if (!(value > 0.0)) return -1; _cfg.brake = value; break;
	case SMOL_MOT_SET_LOG_DEC: if (value > 20000.0) return -1; _cfg.log_dec = (uint32_t)value; break;
	default: return -1;
	}
	_apply_cfg();
	return 0;
}

double smol_motion_get(uint32_t which) {
	switch (which) {
	case SMOL_MOT_SET_V_MAX: return _cfg.v_max;
	case SMOL_MOT_SET_A_MAX: return _cfg.a_max;
	case SMOL_MOT_SET_J_MAX: return _cfg.j_max;
	case SMOL_MOT_SET_BRAKE: return _cfg.brake;
	case SMOL_MOT_SET_LOG_DEC: return (double)_cfg.log_dec;
	default: return 0.0;
	}
}

bool smol_motion_log_get(uint32_t i, smol_mot_log_t* out) {
	const uint32_t w = _log_w;
	if ((i >= w) || (w - i > SMOL_MOT_LOG_N - 16u))
		return false;
	__dmb();
	*out = _log[i % SMOL_MOT_LOG_N];
	__dmb();
	// overwritten while it was read
	return (_log_w - i) <= SMOL_MOT_LOG_N - 16u;
}

void smol_motion_core0_run(void) {
	if (_enter_pending) {
		if (_enter_ack == _enter_req) {
			_enter_pending = false;
			if (_enter_ok) {
				_tail = (smol_mot_state_t){0};
				_tail_q = 0;
				_tail_end = smol_usb_time_bus_now64();
				_pushed = 0;
				_fault0 = SMOL_MOT_FAULT_NONE;
				info_println("mot: enabled, origin at the position reference, hold");
			}
			else {
				_fault0 = SMOL_MOT_FAULT_ENTER;
				err_println("mot: enable: %s", _fault_names[SMOL_MOT_FAULT_ENTER]);
			}
		}
		else if (smol_usb_time_bus_now64() - _enter_t_ns > MOT_ENTER_TIMEOUT_NS) {
			_enter_pending = false;
			_fault0 = SMOL_MOT_FAULT_ENTER;
			err_println("mot: enable: no answer from the servo");
		}
	}
	if ((_st != SMOL_MOT_OFF) && !smol_foc_is_running()) {
		// the servo stopped: core 1 does not call smol_motion_step now
		_st = SMOL_MOT_OFF;
		_fault0 = SMOL_MOT_FAULT_SERVO;
		err_println("mot: fault: %s, motion mode off", _fault_names[SMOL_MOT_FAULT_SERVO]);
	}
	const uint32_t st = _st;
	const uint32_t f = _fault1;
	if ((st != _st_seen) || (f != _fault_seen)) {
		if ((st == SMOL_MOT_BRAKE) || ((st == SMOL_MOT_FAULT) && (_st_seen != SMOL_MOT_BRAKE)))
			err_println("mot: fault: %s, brake to rest (%" PRIu32 " segments done)", smol_motion_fault_name(f), (uint32_t)_done);
		else if ((st == SMOL_MOT_FAULT) && (_st_seen == SMOL_MOT_BRAKE))
			info_println("mot: at rest after the brake, hold (mot_enable clears the fault)");
		_st_seen = st;
		_fault_seen = f;
	}
}

/**
 * Console
 */

static void _print_status(void) {
	smol_mot_status_t s;
	smol_motion_status(&s);
	info_println("mot: status st=%s fault=%" PRIu32 " queued=%" PRIu32 " done=%" PRIu32 " pushed=%" PRIu32 " now=%" PRId64 " tail_end=%" PRId64 " ref=%" PRId64 " err=%.3f log=%" PRIu32,
		smol_motion_state_name(s.state), s.fault, s.queued, s.done, s.pushed, s.now_ns, s.tail_end_ns, s.ref_nrev, (double)s.err_counts, s.log_count);
}

static void _push_report(smol_mot_err_t r) {
	if (r == SMOL_MOT_OK)
		info_println("mot: push ok queued=%" PRIu32, (uint32_t)(_wr - _rd));
	else
		err_println("mot: push error %d (%s)", (int)r, smol_motion_err_name(r));
}

static const char* const _set_names[] = {"v_max", "a_max", "j_max", "brake", "log_dec"};

bool smol_motion_command(const char* cmd, const char* args) {
	if (!strcmp(cmd, "mot_enable")) {
		smol_motion_enable();
	}
	else if (!strcmp(cmd, "mot_disable")) {
		if (smol_motion_disable() == SMOL_MOT_OK)
			info_println("mot: disable: position hold of the FOC servo");
	}
	else if (!strcmp(cmd, "mot_abort")) {
		smol_motion_abort();
		info_println("mot: abort");
	}
	else if (!strcmp(cmd, "mot_status")) {
		_print_status();
	}
	else if (!strcmp(cmd, "mot_push")) {
		// mot_push <start bus ns | +ns from now | c> <duration ns> <p nrev> <v nrev/s> <a nrev/s^2> <j nrev/s^3>
		const char* p = args;
		while (*p == ' ')
			++p;
		int64_t start = SMOL_MOT_START_CONTINUE;
		char* e = NULL;
		if (*p == 'c')
			e = (char*)p + 1;
		else if ((*p == '+') && smol_usb_time_has_sof()) {
			// +ns: from now
			start = smol_usb_time_bus_now64() + strtoll(p + 1, &e, 10);
			if (e == p + 1)
				e = NULL;
		}
		else {
			start = strtoll(p, &e, 10);
			if (e == p)
				e = NULL;
		}
		long long v[5];
		int n = 0;
		for (p = e; p && (n < 5); ++n) {
			v[n] = strtoll(p, &e, 10);
			if (e == p)
				break;
			p = e;
		}
		if ((n != 5) || (v[0] <= 0) || (v[0] > (long long)UINT32_MAX)) {
			warn_println("usage: mot_push <start bus ns | +ns | c> <duration ns> <p nrev> <v nrev/s> <a nrev/s^2> <j nrev/s^3>");
			return true;
		}
		const smol_mot_state_t s = {v[1], v[2], v[3], v[4]};
		_push_report(smol_motion_push(start, (uint32_t)v[0], &s));
	}
	else if (!strcmp(cmd, "mot_move")) {
		// mot_move <rev> <ms> [lead ms]: one rest-to-rest segment from the end of the queue, start at least lead ms (default 20) after now
		double rev = 0, ms = 0, lead = 20;
		const int n = sscanf(args, "%lf %lf %lf", &rev, &ms, &lead);
		if ((n < 2) || !(ms >= 1.0) || (ms > 1000.0) || !(lead >= 2.0)) {
			warn_println("usage: mot_move <rev> <ms 1..1000> [lead ms >= 2]");
			return true;
		}
		if (!smol_usb_time_has_sof()) {
			err_println("mot: no USB bus time");
			return true;
		}
		int64_t start = smol_usb_time_bus_now64() + (int64_t)(lead * 1e6);
		if (start < _tail_end)
			start = _tail_end;
		const smol_mot_state_t s = {_tail.p + (int64_t)llround(rev * SMOL_MOT_NREV_PER_REV), 0, 0, 0};
		_push_report(smol_motion_push(start, (uint32_t)llround(ms * 1e6), &s));
	}
	else if (!strcmp(cmd, "mot_set")) {
		char name[16] = {0};
		double v = 0;
		if (sscanf(args, "%15s %lf", name, &v) == 2) {
			// console units: rev/s^k, loops
			for (uint32_t i = 0; i < SMOL_MOT_NUM_SETS; ++i) {
				if (!strcmp(name, _set_names[i])) {
					const double sc = (i == SMOL_MOT_SET_LOG_DEC) ? 1.0 : SMOL_MOT_NREV_PER_REV;
					if (smol_motion_set(i, v * sc) != 0)
						warn_println("mot: %s %g: not possible", name, v);
					name[0] = 0;
					break;
				}
			}
			if (name[0])
				warn_println("usage: mot_set <v_max|a_max|j_max|brake|log_dec> <rev/s^k | loops>");
		}
		info_println("mot: limits v_max %.3f rev/s, a_max %.1f rev/s^2, j_max %.0f rev/s^3, brake %.1f rev/s^2, log each %" PRIu32 " loops", _cfg.v_max * 1e-9, _cfg.a_max * 1e-9, _cfg.j_max * 1e-9,
			_cfg.brake * 1e-9, _cfg.log_dec);
	}
	else if (!strcmp(cmd, "mot_log")) {
		// mot_log [from] [count]: the log samples (index, bus time low 32 bits ns, reference counts, error counts, i_q A)
		unsigned long from = 0, count = SMOL_MOT_LOG_N;
		sscanf(args, "%lu %lu", &from, &count);
		uint32_t n = 0;
		for (uint32_t i = (uint32_t)from; n < count; ++i, ++n) {
			smol_mot_log_t l;
			if (!smol_motion_log_get(i, &l))
				break;
			info_println("mot: log %" PRIu32 " %" PRIu32 " %.4f %.4f %.4f", i, l.t_ns, (double)l.ref, (double)l.err, (double)l.iq);
		}
		info_println("mot: log end %" PRIu32 " of %" PRIu32, n, (uint32_t)_log_w);
	}
	else
		return false;
	return true;
}
