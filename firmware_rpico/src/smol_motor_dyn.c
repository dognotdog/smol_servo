#include "smol_motor_dyn.h"

#include "smol_config.h"
#include "smol_motor_id.h"
#include "smol_servo.h"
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
 * Stage 2 of the motor identification. See smol_motor_dyn.h and notes/motor-id-dynamic.md.
 *
 * Frames (2-phase motor, shared terminal s, winding 1 from terminal a to s, winding 2 from terminal c to s, a < c):
 *  - Winding currents i1, i2 from the 3 terminal currents (least squares with i_a = i1, i_c = i2, i_s = -(i1 + i2)).
 *  - Electrical angle theta_e = np * theta_enc - theta0 (in revolutions here). theta_e = 0 is the axis of winding 1.
 *  - Park: i_d = i1 cos + i2 sin, i_q = -i1 sin + i2 cos. The motor torque is k_t i_q with k_t = np psi_m.
 *  - Output: winding voltages u1, u2. The shared terminal is at -(u1 + u2) / 2 from the zero duty (cc 625), terminal a at that + u1, c at that + u2. All 3 stay in cc 409..857, where both current samples are valid.
 *  - seq 1 swaps the terminals a and c (the field turns in the other direction).
 *
 * Frames (3-phase wye motor, phases A, B, C on the terminals ta, tb, tc, dyn_set phases 3):
 *  - Clarke (amplitude invariant): i1 = i_alpha = (2 i_a - i_b - i_c) / 3, i2 = i_beta = (i_b - i_c) / sqrt(3). theta_e = 0 is the axis of phase A, B is at +120 deg el.
 *  - R, L and psi_m are per-phase values (R = R_line / 2, L = L_line / 2 for the synchronous inductance). The motor torque is k_t i_q with k_t = 1.5 np psi_m. The power is 1.5 (u_d i_d + u_q i_q).
 *  - Output: u_a = u1, u_b = -u1 / 2 + sqrt(3) / 2 u2, u_c = -u1 / 2 - sqrt(3) / 2 u2, plus a common voltage that centers max and min on the zero duty.
 *  - seq 1 swaps B and C (ta = A, tb = C, tc = B).
 *
 * Detent: the harmonics det_h and 2 det_h per electrical period (default 4 for 2-phase, 6 for 3-phase: 12 slots, 8 poles).
 *
 * Core 1 rules (smol_motor_dyn_step and its helpers): RAM only, float only, no libm, no memset or memcpy (tools/check_core1_ram.py). The sin table comes from core 0.
 */

#define DYN_FLOOP ((float)SMOL_SERVO_LOOP_FREQ_HZ)
// 2b detent fit: the highest detent frequency of a level (Hz), and the largest spread of the levels (part of the amplitude)
#define DYN_DET_FMAX (75.0)
#define DYN_DET_SD_MAX (0.1)
// input current limit: this part of the USB PD contract current, and the bridge efficiency for the input current of a motor power (P / (eff VBUS))
#define DYN_PD_USE (0.8f)
#define DYN_BRIDGE_EFF (0.85f)
#define DYN_DT (1.0f / DYN_FLOOP)
#define DYN_CPT (16384u)
#define DYN_TWO_PI (6.28318530718f)
// settle: all terminals at the zero duty until the filtered encoder angle (time constant DYN_STILL_TAU loops, against the encoder noise) stays within DYN_STILL_COUNTS for DYN_SETTLE_LOOPS.
// The last DYN_BASE_LOOPS give the current baseline. Max. DYN_SETTLE_MAX loops, then the test stops (abort).
// The window is long (110 ms): with shorted windings, the rotor creeps into the detent with a time constant of approx. B_e / k_det = (k_t^2 / R) / k_det = 16 ms (17HS16).
// The braking current of the creep (up to the detent torque / k_t) is in the baseline, but the creep moves the encoder angle by less than 1 count.
// A rotor that still moves after the last test (detent oscillation, coast) gives currents in the shorted windings, thus a wrong baseline.
#define DYN_SETTLE_LOOPS (2200u)
#define DYN_BASE_LOOPS (1000u)
#define DYN_SETTLE_MAX (40000u)
#define DYN_STILL_COUNTS (2.0f)
#define DYN_STILL_TAU (32.0f)
#define DYN_CC_ZERO (625.0f)
#define DYN_CC_FULL (1250.0f)
#define DYN_CC_MIN (409.0f)
#define DYN_CC_MAX (857.0f)
// terminal current abort limit of the dyn tests, A: max(DYN_ABORT_A, DYN_ABORT_RATED sqrt(2) i_rated), not more than 0.9 SMOL_ISENSE_FAULT_A.
// sqrt(2) i_rated is the largest current of the common terminal at the rated current amplitude. Without a rated current in the config, the limit is DYN_ABORT_A.
#define DYN_ABORT_A (3.0f)
#define DYN_ABORT_RATED (1.25f)
#define DYN_SIN_N (1024u)
// spin bins: the mechanical angle in steps of 8 counts
#define DYN_BINS (2048u)
#define DYN_BIN_SHIFT (3u)
// limit of the commanded id_spin current when the config has no rated motor current, A
#define DYN_SPIN_I_MAX_DEF (1.5f)
#define DYN_SEG_MAX (48u)
#define DYN_TAIL_LOOPS (200u)
// heat: half period of the square wave, loops after each change without accumulation, loops per window (1 s)
#define DYN_HEAT_HALF (200u)
#define DYN_HEAT_SKIP (30u)
#define DYN_HEAT_WIN (20000u)
#define DYN_HEAT_RING (16u)
#define DYN_HEAT_LOG (1024u)
// coast: angle samples (counts, INL removed, relative to the first sample), 0.2 s
#define DYN_COAST_N (4000u)
#define DYN_COAST_INVALID (-1e9f)
#define DYN_ALPHA_CU (0.00393)

typedef enum {
	DYN_SPIN = 0,
	DYN_RUN,
	DYN_HEAT,
} dyn_mode_t;

/**
 * Parameters. Core 0 changes them only while no dyn test runs. The tests update some of them (theta0, inl, t_adv, psi, tau_c, b, j).
 */
typedef struct {
	// 2: 2-phase motor with a shared terminal, 3: 3-phase wye motor (see the frames at the top)
	uint32_t phases;
	// phase sequence: 0 normal, 1 reversed (2-phase: a and c swapped, 3-phase: B and C swapped)
	uint32_t seq;
	// detent harmonic per electrical period (the model has det_h and 2 det_h)
	uint32_t det_h;
	uint32_t shared;
	uint32_t np;
	float vbus;
	// winding R including the bridge loss (R + R_dt of id_sq), and the bridge part R_dt. 3-phase: per phase (half of the line value).
	float r;
	float r_dt;
	float l;
	float psi;
	// electrical offset of the encoder, revolutions
	float theta0;
	// encoder INL, counts: inl[0] cos(phi) + inl[1] sin(phi) + inl[2] cos(2 phi) + inl[3] sin(2 phi) + inl[4] cos(4 phi) + inl[5] sin(4 phi), phi = 2 pi raw14 / 16384 (the raw encoder angle, without the INL correction)
	float inl[SMOL_INL_N];
	// angle advance for the frame: encoder delay plus output delay, s
	float t_adv;
	// friction from the encoder speed (coast-down, step 2c): the mechanical values
	float tau_c;
	float b;
	// friction from the measured current at constant speeds (step 2b). The current sense has a speed-dependent error (sample times), thus these values are the friction that the measured current shows. Step 2c (J) uses them.
	float tau_ci;
	float b_i;
	float j;
	float i_max;
	float f_i;
	float f_w;
	// test setting: constant d-axis current (A) in the speed levels (2b). 0: normal. Not 0: the test prints the results, but sets no parameters.
	float id_run;
} dyn_param_t;

static dyn_param_t _p = {
	.phases = 2,
	.seq = 0,
	.det_h = 4,
	.shared = 1,
	.np = 50,
	.vbus = 20.0f,
	.r = 1.55f,
	.r_dt = 0.43f,
	.l = 2.7e-3f,
	.psi = 3.5e-3f,
	.theta0 = 0.0f,
	.inl = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
	.t_adv = 75e-6f,
	.tau_c = 2e-3f,
	.tau_ci = 2e-3f,
	.b_i = 1e-4f,
	.b = 1e-4f,
	.j = 54e-7f,
	.i_max = 1.0f,
	.f_i = 400.0f,
	.f_w = 30.0f,
};

// derived values for core 1, from _p at the start of each test
static struct {
	// 2-phase: winding terminals ta, tc and the shared terminal ts (tb = ts). 3-phase: phases A, B, C on ta, tb, tc.
	bool three;
	uint32_t ta, tb, ts, tc;
	// power and torque factor of the frame: 1 (2-phase), 1.5 (3-phase)
	float kp;
	// detent harmonic (float of _p.det_h)
	float det_h;
	float cc_per_v;
	float ulim;
	// terminal current abort limit, A (see DYN_ABORT_A)
	float abort_a;
	float kp_i, ki_i;
	float kp_w, ki_w;
	// current limit of the speed loop (A): i_max, less if the PD contract current does not allow kp |u|limit i_max
	float i_run;
	float kt;
	float pll_k1, pll_k2;
	float k_w;
	// detent feedforward from 2a (see _res.det_*): y = a0 sin 4phi + b0 cos 4phi + a1 sin 8phi + b1 cos 8phi, phi = np theta - det_th0
	bool det_on;
	float det_a[2], det_b[2];
	float det_th0_rev;
} _k;

typedef struct {
	// speed target (rev/s, mechanical) and ramp rate (rev/s^2, 0 = step)
	float w;
	float ramp;
	uint32_t loops;
	// accumulate the means for loops acc0 <= k < acc1 of the segment
	uint32_t acc0;
	uint32_t acc1;
	// 2b: accumulate whole turns only: from acc0 until the encoder turned this number of turns (0: all loops acc0..acc1)
	uint32_t turns;
	// 2c: this segment is a ramp between 2 holds (J)
	bool j_use;
	// bridge off (all terminals float): the rotor coasts, core 1 records the angle
	bool coast;
} dyn_seg_t;

typedef struct {
	uint32_t n;
	// means: u_d, u_q, i_d, i_q (measured, with the detent part), w (rad/s mech.)
	float ud, uq, id, iq, w;
	// sums of w i_q and w i_d (the friction from the energy, the speed terms of the voltage equations), and of i_q without the detent feedforward
	float wiq, wid, iqn;
	// detent (2b): sums of w i_q sin, w i_q cos of the detent harmonics h and 2h, and of w^3 sin, w^3 cos (the J term without dw/dt, see _eval_speed)
	float hs[2], hc[2], w3s[2], w3c[2];
	// whole turns window (seg turns > 0): started, done, encoder angle at the start
	bool acc_on, acc_done;
	int32_t acc_ang0;
	// whole segment: sums of i_q, w and sign(w), loops
	// weighted sums for J: weight 1 before the tail, (1 - u) in the tail (u = 0..1), and u in the tail for the next segment (dn, up). Then J (mean tail speed - mean tail speed of the last segment) = the weighted integral of the torque (see _eval_ramps).
	uint32_t n_all;
	float iq_all, w_all, sgn_all;
	float iq_up, w_up, sgn_up;
	// last DYN_TAIL_LOOPS: sum of w (filter speed)
	uint32_t n_tail;
	float w_tail;
	// mean speed of the tail from the encoder: the first and the last valid reading from the loop before the tail on (unwrapped counts, raw reading for the INL, loop)
	bool ta0, ta1;
	int32_t ta_ang0, ta_ang1;
	uint32_t ta_raw0, ta_raw1;
	uint32_t ta_k0, ta_k1;
	// loops at the voltage limit in the accumulation part
	uint32_t sat;
} dyn_seg_acc_t;

typedef struct {
	float uh, ih, ul, il, p, i2;
	// sums of the electrical speed (rad/s, encoder filter) of the high and the low level: the EMF part of dU (R test with rotor motion)
	float wh, wl;
	uint32_t nh, nl, nw;
} dyn_heat_win_t;

// test configuration (core 0 sets it before the test)
static struct {
	dyn_mode_t mode;
	// spin
	float spin_i;
	float spin_v;
	float spin_w;
	uint32_t spin_turns;
	uint32_t spin_b[9];
	// run
	uint32_t nseg;
	bool hot;
	bool ramps;
	bool coast;
	// d-axis current reference of the run (A): _p.id_run in the speed levels, else 0
	float id_ref;
	// heat
	float heat_i1, heat_i2;
	uint32_t heat_loops;
	// frame of the current: the rotor d axis (theta0 from 2a) plus heat_off (rev). R test (id_rfix): not 0 for the q axis.
	float heat_off;
	// R test (id_rfix): the result sets no parameters (no heat result for 2d)
	bool heat_test;
	// speed levels: record the trace (_trc)
	bool trace;
} _c;

static dyn_seg_t _seg[DYN_SEG_MAX];
static dyn_seg_acc_t _acc[DYN_SEG_MAX];

// spin bins: count, sum of q1 = i_q and q2 = i_d in the encoder frame (theta0 = 0), for each direction
static uint16_t _bin_n[2][DYN_BINS];
static float _bin_q1[2][DYN_BINS];
static float _bin_q2[2][DYN_BINS];

static float _coast[DYN_COAST_N];

// speed level trace (step 2b with id_trace 1, dyn_speed_dump): per constant-speed segment, DYN_TR_N box means over _tr_dec[s] loops from _tr_k0[s] (1 mech. rev)
// channels (int16): phase currents sample 0 and 1 after the baseline A0 A1 B0 B1 C0 C1 (0.1 mA), duties A B C (cc x10, the output of the loop),
// i_d i_q (0.1 mA, i_q with the detent part), u_d u_q (mV), speed (rad/s x100), frame angle at the bin start (rev x 65536, uint16)
#define DYN_TR_SEG (8u)
#define DYN_TR_N (256u)
#define DYN_TR_CH (15u)
static int16_t _trc[DYN_TR_SEG][DYN_TR_N][DYN_TR_CH];
static uint32_t _tr_k0[DYN_TR_SEG], _tr_dec[DYN_TR_SEG];
static volatile uint32_t _tr_cnt[DYN_TR_SEG];
static float _tr_acc[DYN_TR_CH - 1u];
static uint32_t _tr_m;
static float _tr_ph0;
static float _tr_amps[SMOL_SERVO_PHASES][2];

// heat windows: core 1 writes a slot, then increments _hw_count
static dyn_heat_win_t _hw_acc;
static volatile float _hw_ring_f[DYN_HEAT_RING][8];
static volatile uint32_t _hw_ring_n[DYN_HEAT_RING][3];
static volatile uint32_t _hw_count;

// core 1 state
static struct {
	uint32_t n;
	bool aborted;
	uint32_t abort_phase;
	float abort_a;
	float base_sum[SMOL_SERVO_PHASES];
	float base[SMOL_SERVO_PHASES];
	uint32_t base_n;
	bool settled;
	bool settle_timeout;
	bool win_set;
	uint32_t win0;
	int32_t still_ref;
	float still_f;
	float win_ang;
	uint32_t settle_end;
	// encoder
	bool have_ref;
	bool valid;
	uint32_t last;
	uint32_t raw14;
	int32_t ang;
	uint32_t good, bad;
	// angle tracking filter (counts): estimate est_i + est_f, speed w (counts per loop)
	int32_t est_i;
	float est_f;
	float w;
	// spin
	float th_cmd;
	float spin_isq[2];
	uint32_t spin_n[2];
	// encoder angle (unwrapped counts) at the first and the last valid reading of the forward part at constant speed: the direction check
	bool spin_a0_set, spin_a1_set;
	int32_t spin_a0, spin_a1;
	// current and speed loop
	float xd, xq, xw;
	float w_ref;
	uint32_t seg;
	uint32_t seg_n;
	uint32_t sat;
	// coast
	bool coasting;
	bool coast_ref;
	int32_t coast_ang0;
	uint32_t coast_raw0;
	float coast_inl0;
	uint32_t coast_n;
	// heat
	bool frame_set;
	float frame;
	// heat: encoder angle at the start, largest change (counts)
	int32_t heat_ang0;
	uint32_t heat_dmax;
	uint32_t win;
} _d;

static float _sin_tab[DYN_SIN_N + 1u];
static bool _sin_ready;

/**
 * Core 1 helpers
 */
static inline float __not_in_flash_func(_wrap1)(float ph) {
	int32_t k = (int32_t)ph;
	ph -= (float)k;
	if (ph < 0.0f)
		ph += 1.0f;
	if (ph >= 1.0f)
		ph -= 1.0f;
	return ph;
}

static inline void __not_in_flash_func(_sincos)(float ph, float* s, float* c) {
	const float x = _wrap1(ph) * (float)DYN_SIN_N;
	uint32_t i = (uint32_t)x;
	if (i >= DYN_SIN_N)
		i = DYN_SIN_N - 1u;
	const float f = x - (float)i;
	*s = _sin_tab[i] + f * (_sin_tab[i + 1u] - _sin_tab[i]);
	float xc = x + (float)(DYN_SIN_N / 4u);
	if (xc >= (float)DYN_SIN_N)
		xc -= (float)DYN_SIN_N;
	uint32_t j = (uint32_t)xc;
	if (j >= DYN_SIN_N)
		j = DYN_SIN_N - 1u;
	const float g = xc - (float)j;
	*c = _sin_tab[j] + g * (_sin_tab[j + 1u] - _sin_tab[j]);
}

static inline float __not_in_flash_func(_sqrt)(float x) {
#if defined(__arm__)
	float r;
	__asm volatile("vsqrt.f32 %0, %1" : "=t"(r) : "t"(x));
	return r;
#else
	return sqrtf(x);
#endif
}

static inline float __not_in_flash_func(_absf)(float x) {
	return (x < 0.0f) ? -x : x;
}

// encoder INL at the raw angle, counts
static float __not_in_flash_func(_inl)(uint32_t raw14) {
	const float ph = (float)raw14 * (1.0f / (float)DYN_CPT);
	float s1, c1, s2, c2;
	_sincos(ph, &s1, &c1);
	_sincos(2.0f * ph, &s2, &c2);
	// cos(4 phi), sin(4 phi) from the double-angle formulas: no third _sincos call
	const float c4 = c2 * c2 - s2 * s2, s4 = 2.0f * s2 * c2;
	return _p.inl[0] * c1 + _p.inl[1] * s1 + _p.inl[2] * c2 + _p.inl[3] * s2 + _p.inl[4] * c4 + _p.inl[5] * s4;
}

// raw reading: even parity (bit 15), no error flag (bit 14). An invalid reading keeps the last angle.
static void __not_in_flash_func(_enc_update)(uint32_t raw) {
	raw &= 0xffffu;
	_d.valid = false;
	if ((__builtin_popcount(raw) & 1) || (raw & 0x4000u)) {
		_d.bad += 1u;
		return;
	}
	_d.good += 1u;
	_d.valid = true;
	const uint32_t a = raw & 0x3fffu;
	_d.raw14 = a;
	if (!_d.have_ref) {
		_d.have_ref = true;
		_d.last = a;
		_d.ang = (int32_t)a;
		_d.est_i = (int32_t)a;
		_d.est_f = -_inl(a);
		_d.w = 0.0f;
		return;
	}
	int32_t d = (int32_t)a - (int32_t)_d.last;
	if (d > 8192)
		d -= 16384;
	else if (d < -8192)
		d += 16384;
	_d.ang += d;
	_d.last = a;
}

// angle tracking filter (2nd order): prediction in each loop, correction with a valid reading (INL removed)
static void __not_in_flash_func(_pll)(void) {
	float pred = _d.est_f + _d.w;
	if (_d.valid && _d.have_ref) {
		const float meas = (float)(_d.ang - _d.est_i) - _inl(_d.raw14);
		const float err = meas - pred;
		pred += _k.pll_k1 * err;
		_d.w += _k.pll_k2 * err;
	}
	int32_t k = (int32_t)pred;
	if (pred < (float)k)
		k -= 1;
	_d.est_i += k;
	_d.est_f = pred - (float)k;
}

// electrical angle (rev) of the filtered angle, advanced by adv_s
static float __not_in_flash_func(_e_phase)(float adv_s) {
	const uint32_t mi = (uint32_t)_d.est_i & 0x3fffu;
	const uint32_t x = (_p.np * mi) & 0x3fffu;
	const float ph = ((float)x + (float)_p.np * (_d.est_f + _d.w * adv_s * DYN_FLOOP)) * (1.0f / (float)DYN_CPT) - _p.theta0;
	return _wrap1(ph);
}

// detent torque current (A) at the filtered angle, advanced by adv_s. 0 without a spin result.
// sin and cos of the detent harmonics h (sc[0], sc[1]) and 2h (sc[2], sc[3]) at the rotor angle phi (electrical, from det_th0) plus the advance adv_s (s)
static void __not_in_flash_func(_det_sc)(float adv_s, float sc[4]) {
	const uint32_t mi = (uint32_t)_d.est_i & 0x3fffu;
	const uint32_t x = (_p.np * mi) & 0x3fffu;
	const float ph = ((float)x + (float)_p.np * (_d.est_f + _d.w * adv_s * DYN_FLOOP)) * (1.0f / (float)DYN_CPT) - _k.det_th0_rev;
	float s4, c4;
	_sincos(_k.det_h * _wrap1(ph), &s4, &c4);
	sc[0] = s4;
	sc[1] = c4;
	sc[2] = 2.0f * s4 * c4;
	sc[3] = c4 * c4 - s4 * s4;
}

static float __not_in_flash_func(_det_y_sc)(const float sc[4]) {
	if (!_k.det_on)
		return 0.0f;
	return _k.det_a[0] * sc[0] + _k.det_b[0] * sc[1] + _k.det_a[1] * sc[2] + _k.det_b[1] * sc[3];
}

static float __not_in_flash_func(_det_y)(float adv_s) {
	if (!_k.det_on)
		return 0.0f;
	float sc[4];
	_det_sc(adv_s, sc);
	return _det_y_sc(sc);
}

static float __not_in_flash_func(_clamp_cc)(float cc) {
	if (cc < DYN_CC_MIN)
		return DYN_CC_MIN;
	if (cc > DYN_CC_MAX)
		return DYN_CC_MAX;
	return cc;
}

// winding voltages (2-phase) or alpha, beta voltages (3-phase) to the 3 duties (all PWM periods of the next loop)
static void __not_in_flash_func(_out_uv)(smol_bridge_out_t* out, float u1, float u2) {
	float cc[SMOL_SERVO_PHASES];
	if (_k.three) {
		const float ua = u1;
		const float ub = -0.5f * u1 + 0.86602540f * u2;
		const float uc = -0.5f * u1 - 0.86602540f * u2;
		float mx = (ua > ub) ? ua : ub;
		mx = (uc > mx) ? uc : mx;
		float mn = (ua < ub) ? ua : ub;
		mn = (uc < mn) ? uc : mn;
		const float off = -0.5f * (mx + mn);
		cc[_k.ta] = _clamp_cc(DYN_CC_ZERO + (ua + off) * _k.cc_per_v);
		cc[_k.tb] = _clamp_cc(DYN_CC_ZERO + (ub + off) * _k.cc_per_v);
		cc[_k.tc] = _clamp_cc(DYN_CC_ZERO + (uc + off) * _k.cc_per_v);
	}
	else {
		const float us = -0.5f * (u1 + u2);
		cc[_k.ts] = _clamp_cc(DYN_CC_ZERO + us * _k.cc_per_v);
		cc[_k.ta] = _clamp_cc(DYN_CC_ZERO + (us + u1) * _k.cc_per_v);
		cc[_k.tc] = _clamp_cc(DYN_CC_ZERO + (us + u2) * _k.cc_per_v);
	}
	for (size_t k = 0; k < SMOL_SERVO_PWM_PER_LOOP; ++k) {
		for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
			out->duty[k][p] = cc[p] * (1.0f / DYN_CC_FULL);
			out->enable[k][p] = true;
		}
	}
}

typedef struct {
	float ud, uq, id, iq;
} dyn_dq_t;

/**
 * dq current loop: PI with the decoupling and the EMF as feedforward, limit |u| <= ulim (the integrators stop while the output is at the limit).
 * ph: frame angle (rev), we: electrical speed (rad/s). Returns the winding voltages and the dq values.
 */
static void __not_in_flash_func(_current_loop)(float i1, float i2, float ph, float we, float id_ref, float iq_ref, float* u1, float* u2, dyn_dq_t* dq) {
	float s, c;
	_sincos(ph, &s, &c);
	const float id = i1 * c + i2 * s;
	const float iq = -i1 * s + i2 * c;
	const float ed = id_ref - id;
	const float eq = iq_ref - iq;
	float ud = _k.kp_i * ed + _d.xd - we * _p.l * iq;
	float uq = _k.kp_i * eq + _d.xq + we * (_p.l * id + _p.psi);
	const float m2 = ud * ud + uq * uq;
	if (m2 > _k.ulim * _k.ulim) {
		const float sc = _k.ulim / _sqrt(m2);
		ud *= sc;
		uq *= sc;
		_d.sat += 1u;
	}
	else {
		_d.xd += _k.ki_i * ed;
		_d.xq += _k.ki_i * eq;
	}
	*u1 = ud * c - uq * s;
	*u2 = ud * s + uq * c;
	dq->ud = ud;
	dq->uq = uq;
	dq->id = id;
	dq->iq = iq;
}

static smol_motor_id_step_t __not_in_flash_func(_spin_step)(uint32_t m, float i1, float i2, smol_bridge_out_t* out) {
	const uint32_t* b = _c.spin_b;
	float amp = 1.0f;
	float w = 0.0f;
	int32_t dir = -1;
	const float ws = _c.spin_w;
	if (m < b[0]) {
		amp = (float)m / (0.5f * (float)b[0]);
		if (amp > 1.0f)
			amp = 1.0f;
	}
	else if (m < b[1])
		w = ws * (float)(m - b[0]) / (float)(b[1] - b[0]);
	else if (m < b[2]) {
		w = ws;
		dir = 0;
	}
	else if (m < b[3])
		w = ws * (float)(b[3] - m) / (float)(b[3] - b[2]);
	else if (m < b[4])
		w = 0.0f;
	else if (m < b[5])
		w = -ws * (float)(m - b[4]) / (float)(b[5] - b[4]);
	else if (m < b[6]) {
		w = -ws;
		dir = 1;
	}
	else if (m < b[7])
		w = -ws * (float)(b[7] - m) / (float)(b[7] - b[6]);
	else if (m < b[8])
		amp = (float)(b[8] - m) / (float)(b[8] - b[7]);
	else {
		_out_uv(out, 0.0f, 0.0f);
		return SMOL_MOTOR_ID_DONE;
	}
	if ((dir >= 0) && _d.valid) {
		const uint32_t k = _d.raw14 >> DYN_BIN_SHIFT;
		const float e = (float)((_p.np * _d.raw14) & 0x3fffu) * (1.0f / (float)DYN_CPT);
		float s, c;
		_sincos(e, &s, &c);
		if (_bin_n[dir][k] < 65535u) {
			_bin_n[dir][k] += 1u;
			_bin_q1[dir][k] += -i1 * s + i2 * c;
			_bin_q2[dir][k] += i1 * c + i2 * s;
		}
		_d.spin_isq[dir] += i1 * i1 + i2 * i2;
		_d.spin_n[dir] += 1u;
		if (dir == 0) {
			if (!_d.spin_a0_set) {
				_d.spin_a0_set = true;
				_d.spin_a0 = _d.ang;
			}
			_d.spin_a1_set = true;
			_d.spin_a1 = _d.ang;
		}
	}
	_d.th_cmd = _wrap1(_d.th_cmd + (float)_p.np * w * DYN_DT);
	const float we = DYN_TWO_PI * (float)_p.np * w;
	float s, c;
	_sincos(_d.th_cmd, &s, &c);
	const float v = amp * _c.spin_v;
	const float x = amp * we * (_p.l * _c.spin_i + _p.psi);
	_out_uv(out, v * c - x * s, v * s + x * c);
	return SMOL_MOTOR_ID_RUN;
}

static smol_motor_id_step_t __not_in_flash_func(_run_step)(float i1, float i2, smol_bridge_out_t* out) {
	if (_d.seg_n >= _seg[_d.seg].loops) {
		_d.seg += 1u;
		_d.seg_n = 0;
		if (_d.seg >= _c.nseg) {
			if (_d.coasting)
				smol_bridge_out_off(out);
			else
				_out_uv(out, 0.0f, 0.0f);
			return SMOL_MOTOR_ID_DONE;
		}
	}
	const dyn_seg_t* sg = &_seg[_d.seg];
	dyn_seg_acc_t* ac = &_acc[_d.seg];
	if (sg->coast) {
		// the current cannot flow while the EMF is below VBUS. The current sense values change when the bridge is off: no abort check (smol_motor_dyn_step).
		_d.coasting = true;
		float v = DYN_COAST_INVALID;
		if (_d.valid) {
			const float inl = _inl(_d.raw14);
			if (!_d.coast_ref) {
				_d.coast_ref = true;
				_d.coast_ang0 = _d.ang;
				_d.coast_raw0 = _d.raw14;
				_d.coast_inl0 = inl;
			}
			v = (float)(_d.ang - _d.coast_ang0) - (inl - _d.coast_inl0);
		}
		if (_d.coast_n < DYN_COAST_N) {
			_coast[_d.coast_n] = v;
			_d.coast_n += 1u;
		}
		smol_bridge_out_off(out);
		_d.seg_n += 1u;
		return SMOL_MOTOR_ID_RUN;
	}
	// speed reference (rev/s) and acceleration feedforward
	float acc_ref = 0.0f;
	if (sg->ramp > 0.0f) {
		const float step = sg->ramp * DYN_DT;
		if (_d.w_ref < sg->w - step) {
			_d.w_ref += step;
			acc_ref = sg->ramp;
		}
		else if (_d.w_ref > sg->w + step) {
			_d.w_ref -= step;
			acc_ref = -sg->ramp;
		}
		else
			_d.w_ref = sg->w;
	}
	else
		_d.w_ref = sg->w;
	const float wm = _d.w * _k.k_w;
	const float e = DYN_TWO_PI * _d.w_ref - wm;
	const float y_ff = _det_y(_p.t_adv);
	float iq_ref = _k.kp_w * e + _d.xw + _p.j * DYN_TWO_PI * acc_ref / _k.kt + y_ff;
	if (iq_ref > _k.i_run)
		iq_ref = _k.i_run;
	else if (iq_ref < -_k.i_run)
		iq_ref = -_k.i_run;
	else
		_d.xw += _k.ki_w * e;
	const float we = (float)_p.np * wm;
	float u1, u2;
	dyn_dq_t dq;
	const uint32_t sat0 = _d.sat;
	_current_loop(i1, i2, _e_phase(_p.t_adv), we, _c.id_ref, iq_ref, &u1, &u2, &dq);
	_out_uv(out, u1, u2);
	// the torque current without the detent part (the means then need no complete detent periods)
	float dsc[4];
	_det_sc(0.0f, dsc);
	const float iq_net = dq.iq - _det_y_sc(dsc);
	const uint32_t k = _d.seg_n;
	if (_c.trace && (_d.seg < DYN_TR_SEG) && (_tr_dec[_d.seg] > 0u) && (k >= _tr_k0[_d.seg]) && (_tr_cnt[_d.seg] < DYN_TR_N)) {
		if (_tr_m == 0u)
			_tr_ph0 = _e_phase(_p.t_adv);
		float v[DYN_TR_CH - 1u];
		for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
			v[2u * p] = _tr_amps[p][0] * 1e4f;
			v[2u * p + 1u] = _tr_amps[p][1] * 1e4f;
			v[6u + p] = out->duty[0][p] * (DYN_CC_FULL * 10.0f);
		}
		v[9] = dq.id * 1e4f;
		v[10] = dq.iq * 1e4f;
		v[11] = dq.ud * 1e3f;
		v[12] = dq.uq * 1e3f;
		v[13] = wm * 100.0f;
		for (size_t c = 0; c < DYN_TR_CH - 1u; ++c)
			_tr_acc[c] += v[c];
		_tr_m += 1u;
		if (_tr_m >= _tr_dec[_d.seg]) {
			const uint32_t j = _tr_cnt[_d.seg];
			const float sc = 1.0f / (float)_tr_m;
			for (size_t c = 0; c < DYN_TR_CH - 1u; ++c) {
				float x = _tr_acc[c] * sc;
				x = (x > 32767.0f) ? 32767.0f : ((x < -32767.0f) ? -32767.0f : x);
				_trc[_d.seg][j][c] = (int16_t)((x >= 0.0f) ? (x + 0.5f) : (x - 0.5f));
				_tr_acc[c] = 0.0f;
			}
			_trc[_d.seg][j][DYN_TR_CH - 1u] = (int16_t)(uint16_t)(uint32_t)(_tr_ph0 * 65536.0f);
			_tr_m = 0u;
			_tr_cnt[_d.seg] = j + 1u;
		}
	}
	bool acc = (k >= sg->acc0) && (k < sg->acc1);
	if (acc && (sg->turns > 0u)) {
		if (ac->acc_done)
			acc = false;
		else if (!ac->acc_on) {
			acc = _d.valid;
			if (acc) {
				ac->acc_on = true;
				ac->acc_ang0 = _d.ang;
			}
		}
		else {
			const int32_t da = _d.ang - ac->acc_ang0;
			if ((uint32_t)((da >= 0) ? da : -da) >= sg->turns * DYN_CPT) {
				ac->acc_done = true;
				acc = false;
			}
		}
	}
	if (acc) {
		ac->sat += _d.sat - sat0;
		ac->n += 1u;
		ac->ud += dq.ud;
		ac->uq += dq.uq;
		ac->id += dq.id;
		ac->iq += dq.iq;
		ac->w += wm;
		const float wq = wm * dq.iq;
		ac->wiq += wq;
		ac->wid += wm * dq.id;
		ac->iqn += iq_net;
		const float w3 = wm * wm * wm;
		for (size_t h = 0; h < 2u; ++h) {
			ac->hs[h] += wq * dsc[2u * h];
			ac->hc[h] += wq * dsc[2u * h + 1u];
			ac->w3s[h] += w3 * dsc[2u * h];
			ac->w3c[h] += w3 * dsc[2u * h + 1u];
		}
	}
	const float sgn = (wm >= 0.0f) ? 1.0f : -1.0f;
	float wt = 1.0f;
	if ((k + DYN_TAIL_LOOPS + 1u >= sg->loops) && _d.valid) {
		if (!ac->ta0) {
			ac->ta0 = true;
			ac->ta_ang0 = _d.ang;
			ac->ta_raw0 = _d.raw14;
			ac->ta_k0 = k;
		}
		else {
			ac->ta1 = true;
			ac->ta_ang1 = _d.ang;
			ac->ta_raw1 = _d.raw14;
			ac->ta_k1 = k;
		}
	}
	if (k + DYN_TAIL_LOOPS >= sg->loops) {
		ac->n_tail += 1u;
		ac->w_tail += wm;
		// u = 0..1 over the tail
		const float u = ((float)(k + DYN_TAIL_LOOPS - sg->loops) + 0.5f) * (1.0f / (float)DYN_TAIL_LOOPS);
		wt = 1.0f - u;
		ac->iq_up += u * iq_net;
		ac->w_up += u * wm;
		ac->sgn_up += u * sgn;
	}
	ac->n_all += 1u;
	ac->iq_all += wt * iq_net;
	ac->w_all += wt * wm;
	ac->sgn_all += wt * sgn;
	_d.seg_n = k + 1u;
	return SMOL_MOTOR_ID_RUN;
}

static smol_motor_id_step_t __not_in_flash_func(_heat_step)(uint32_t m, float i1, float i2, smol_bridge_out_t* out) {
	if (m >= _c.heat_loops) {
		_out_uv(out, 0.0f, 0.0f);
		return SMOL_MOTOR_ID_DONE;
	}
	if (!_d.frame_set) {
		_d.frame = _wrap1(_e_phase(0.0f) + _c.heat_off);
		_d.frame_set = true;
		_d.heat_ang0 = _d.ang;
	}
	{
		const int32_t da = _d.ang - _d.heat_ang0;
		const uint32_t ad = (uint32_t)((da < 0) ? -da : da);
		if (ad > _d.heat_dmax)
			_d.heat_dmax = ad;
	}
	const uint32_t q = m % (2u * DYN_HEAT_HALF);
	const bool hi = q < DYN_HEAT_HALF;
	float u1, u2;
	dyn_dq_t dq;
	_current_loop(i1, i2, _d.frame, 0.0f, hi ? _c.heat_i2 : _c.heat_i1, 0.0f, &u1, &u2, &dq);
	_out_uv(out, u1, u2);
	if ((q % DYN_HEAT_HALF) >= DYN_HEAT_SKIP) {
		if (hi) {
			_hw_acc.uh += dq.ud;
			_hw_acc.ih += dq.id;
			_hw_acc.wh += _d.w * _k.k_w * (float)_p.np;
			_hw_acc.nh += 1u;
		}
		else {
			_hw_acc.ul += dq.ud;
			_hw_acc.il += dq.id;
			_hw_acc.wl += _d.w * _k.k_w * (float)_p.np;
			_hw_acc.nl += 1u;
		}
	}
	// power and the sum of the squared winding (phase) currents: kp = 1.5 for 3-phase
	_hw_acc.p += _k.kp * (dq.ud * dq.id + dq.uq * dq.iq);
	_hw_acc.i2 += _k.kp * (dq.id * dq.id + dq.iq * dq.iq);
	_hw_acc.nw += 1u;
	if ((m % DYN_HEAT_WIN) == DYN_HEAT_WIN - 1u) {
		const uint32_t slot = _hw_count % DYN_HEAT_RING;
		_hw_ring_f[slot][0] = _hw_acc.uh;
		_hw_ring_f[slot][1] = _hw_acc.ih;
		_hw_ring_f[slot][2] = _hw_acc.ul;
		_hw_ring_f[slot][3] = _hw_acc.il;
		_hw_ring_f[slot][4] = _hw_acc.p;
		_hw_ring_f[slot][5] = _hw_acc.i2;
		_hw_ring_f[slot][6] = _hw_acc.wh;
		_hw_ring_f[slot][7] = _hw_acc.wl;
		_hw_ring_n[slot][0] = _hw_acc.nh;
		_hw_ring_n[slot][1] = _hw_acc.nl;
		_hw_ring_n[slot][2] = _hw_acc.nw;
		__dmb();
		_hw_count += 1u;
		_hw_acc.uh = 0.0f;
		_hw_acc.ih = 0.0f;
		_hw_acc.ul = 0.0f;
		_hw_acc.il = 0.0f;
		_hw_acc.p = 0.0f;
		_hw_acc.i2 = 0.0f;
		_hw_acc.wh = 0.0f;
		_hw_acc.wl = 0.0f;
		_hw_acc.nh = 0u;
		_hw_acc.nl = 0u;
		_hw_acc.nw = 0u;
	}
	return SMOL_MOTOR_ID_RUN;
}

smol_motor_id_step_t __not_in_flash_func(smol_motor_dyn_step)(const float amps[SMOL_SERVO_PHASES][2], smol_bridge_out_t* out, uint32_t mag_raw) {
	const uint32_t n = _d.n;
	_d.n = n + 1u;
	_enc_update(mag_raw);
	_pll();
	float a[SMOL_SERVO_PHASES];
	for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p)
		a[p] = 0.5f * (amps[p][0] + amps[p][1]) - _d.base[p];
	if (!_d.settled) {
		// all 3 terminals at the zero duty (see DYN_SETTLE_LOOPS)
		_out_uv(out, 0.0f, 0.0f);
		if (_d.have_ref) {
			if (!_d.win_set) {
				_d.still_ref = _d.ang;
				_d.still_f = 0.0f;
			}
			_d.still_f += ((float)(_d.ang - _d.still_ref) - _d.still_f) * (1.0f / DYN_STILL_TAU);
			if (!_d.win_set || (_absf(_d.still_f - _d.win_ang) > DYN_STILL_COUNTS)) {
				_d.win_set = true;
				_d.win0 = n;
				_d.win_ang = _d.still_f;
				_d.base_n = 0;
				for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p)
					_d.base_sum[p] = 0.0f;
			}
		}
		const uint32_t k = n - _d.win0;
		if (k >= DYN_SETTLE_LOOPS - DYN_BASE_LOOPS) {
			for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p)
				_d.base_sum[p] += 0.5f * (amps[p][0] + amps[p][1]);
			_d.base_n += 1u;
		}
		if (k + 1u >= DYN_SETTLE_LOOPS) {
			for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p)
				_d.base[p] = _d.base_sum[p] / (float)_d.base_n;
			_d.settled = true;
			_d.settle_end = n + 1u;
		}
		else if (n + 1u >= DYN_SETTLE_MAX) {
			_d.settle_timeout = true;
			_d.settle_end = n + 1u;
			smol_bridge_out_off(out);
			return SMOL_MOTOR_ID_ABORT;
		}
		return SMOL_MOTOR_ID_RUN;
	}
	for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
		if (!_d.coasting && (_absf(a[p]) > _k.abort_a)) {
			_d.aborted = true;
			_d.abort_phase = p;
			_d.abort_a = a[p];
			smol_bridge_out_off(out);
			return SMOL_MOTOR_ID_ABORT;
		}
	}
	float i1, i2;
	if (_k.three) {
		i1 = (2.0f * a[_k.ta] - a[_k.tb] - a[_k.tc]) * (1.0f / 3.0f);
		i2 = (a[_k.tb] - a[_k.tc]) * 0.57735027f;
	}
	else {
		i1 = (2.0f * a[_k.ta] - a[_k.ts] - a[_k.tc]) * (1.0f / 3.0f);
		i2 = (2.0f * a[_k.tc] - a[_k.ts] - a[_k.ta]) * (1.0f / 3.0f);
	}
	const uint32_t m = n - _d.settle_end;
	if (_c.mode == DYN_SPIN)
		return _spin_step(m, i1, i2, out);
	if (_c.mode == DYN_RUN) {
		if (_c.trace) {
			for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
				_tr_amps[p][0] = amps[p][0] - _d.base[p];
				_tr_amps[p][1] = amps[p][1] - _d.base[p];
			}
		}
		return _run_step(i1, i2, out);
	}
	return _heat_step(m, i1, i2, out);
}

/**
 * Core 0
 */
static const char _tn[3] = {'A', 'B', 'C'};

// results that a later test uses
static struct {
	bool psi_cold_valid;
	float psi_cold;
	// psi of each cold segment (u_q - w_e L i_d - R i_q) / w_e and its speed (rad/s): the hot test compares segments at the same speed and direction
	// (on the board, psi of a segment depends on the direction by approx. 4 %, more than the temperature change)
	uint32_t cold_n;
	float cold_w[DYN_SEG_MAX];
	float cold_psi[DYN_SEG_MAX];
	bool heat_valid;
	float r_hot;
	float r0_heat;
	float dt_end;
	// thermal time constant (s) from the heat fit, 0: not determined
	float heat_tau;
	bool spin_valid;
	// theta0 is from step 2a or from dyn_set (the FOC servo needs it)
	bool theta0_valid;
	// detent from 2a: needed torque current y(phi) = a sin(h phi) + b cos(h phi), h = 4, 8, phi = np theta_m - det_th0 (theta_m from the INL-corrected encoder angle)
	float det_a[2];
	float det_b[2];
	float det_th0;
	// detent harmonic of the spin result (det_h of that test)
	uint32_t det_h;
	// harmonics 1 and 2 per electrical period of the same torque current (the same phi). Only the FOC servo uses them (smol_motor_dyn_get_param), not the tests here.
	float rip_a[2];
	float rip_b[2];
	// coast results since the start of the sequence
	uint32_t coast_n;
	double coast_tau[2];
	double coast_b[2];
	uint32_t coast_nd[2];
} _res;

// heat log (core 0): time (s), R (Ohm), power into the motor (W), mean i^2 (A^2)
static float _hl_tm[DYN_HEAT_LOG];
static float _hl_r[DYN_HEAT_LOG];
static float _hl_p[DYN_HEAT_LOG];
static float _hl_i2[DYN_HEAT_LOG];
// d omega_e / dI of the 2 levels (rad/s per A): the EMF part of R is psi_m times this value
static float _hl_k[DYN_HEAT_LOG];
static uint32_t _hl_n;
static uint32_t _hl_read;
static uint32_t _hl_lost;

typedef enum {
	ST_SPIN = 0,
	ST_SPEED,
	ST_RAMPS,
	ST_HEAT,
	ST_SPEED_HOT,
	ST_COAST_F,
	ST_COAST_B,
	ST_RFIX,
} dyn_stage_t;

static const char* const _stage_names[] = {"spin (2a)", "speed levels (2b)", "speed ramps (2c)", "heating (2d)", "speed levels hot (2d)", "coast forward (2c)", "coast back (2c)", "R test in a fixed frame"};

static struct {
	bool active;
	bool seen_running;
	bool have_result;
	uint32_t idx;
	uint32_t n;
	dyn_stage_t list[16];
	// spin settings
	float spin_i;
	float spin_w;
	uint32_t spin_turns;
	// heat settings
	uint32_t heat_s;
	float heat_i1, heat_i2;
	// R test settings (id_rfix)
	uint32_t rfix_s;
	float rfix_i1, rfix_i2, rfix_deg;
	// coast settings
	float coast_w;
	uint32_t coast_reps;
	// speed levels: record the trace (_trc, dyn_speed_dump). id_trace sets it. Off by default: it adds approx. 4.7 us to each loop while it records.
	bool trace;
} _seq = {
	// 0: the EMF speed limit of the motor (_w_emf)
	.coast_w = 0.0f,
	.coast_reps = 3,
	.spin_i = 0.5f,
	.spin_w = 0.2f,
	.spin_turns = 1,
	.heat_s = 60,
	.heat_i1 = 1.0f,
	.heat_i2 = 1.5f,
	.rfix_s = 20,
	.rfix_i1 = 0.05f,
	.rfix_i2 = 0.1f,
	.rfix_deg = 90.0f,
};

static dyn_stage_t _cur_stage;

static void _sin_init(void) {
	if (_sin_ready)
		return;
	for (uint32_t i = 0; i <= DYN_SIN_N; ++i)
		_sin_tab[i] = sinf(DYN_TWO_PI * (float)i / (float)DYN_SIN_N);
	_sin_ready = true;
}

// torque constant (N m/A) of a flux linkage: np psi (2-phase), 1.5 np psi (3-phase, amplitude-invariant Clarke)
static double _kt_d(double psi) {
	return ((_p.phases == 3u) ? 1.5 : 1.0) * (double)_p.np * psi;
}

// motor and terminals for the logs, for example "2-phase, shared terminal B" or "3-phase, A B C"
static const char* _motor_str(void) {
	static char s[40];
	if (_p.phases == 3u)
		snprintf(s, sizeof(s), "3-phase, terminal order A %c %c", _p.seq ? 'C' : 'B', _p.seq ? 'B' : 'C');
	else
		snprintf(s, sizeof(s), "2-phase, shared terminal %c%s", "ABC"[_p.shared % 3u], _p.seq ? ", a and c swapped" : "");
	return s;
}

// common part of all tests: derived values, clear the core 1 state
// input current (A) that the motor tests can use: DYN_PD_USE of the PD contract current. 0: no contract current (no limit known).
static float _pd_i_lim(void) {
	return DYN_PD_USE * 1e-3f * (float)smol_usb_pd_contract_ma();
}

// input current (A) of a motor power p_w (W)
static float _bus_a(float p_w) {
	return p_w / (DYN_BRIDGE_EFF * _p.vbus);
}

// true if a motor power p_w (W) is in the PD input current limit, else an error message
static bool _pd_ok(float p_w, const char* what) {
	const float lim = _pd_i_lim();
	if ((lim > 0.0f) && (_bus_a(p_w) > lim)) {
		err_println("motor dyn: %s: motor power approx. %.2f W, input current approx. %.3f A: more than %.0f %% of the PD contract (%" PRIu32 " mA at %.2f V)", what, p_w, _bus_a(p_w), 100.0f * DYN_PD_USE,
			smol_usb_pd_contract_ma(), _p.vbus);
		return false;
	}
	return true;
}

// speed (rev/s, mech.) with the EMF at 75 % of the |u| limit (the speed loop needs the rest), at most 30 rev/s. Call after _prepare_common().
// It scales the test speeds to the motor: a BLDC with few pole pairs needs a higher mechanical speed than a stepper for the same EMF.
static float _w_emf(void) {
	const float w = 0.75f * _k.ulim / ((float)_p.np * _p.psi * DYN_TWO_PI);
	return (w > 30.0f) ? 30.0f : w;
}

static int _prepare_common(dyn_mode_t mode) {
	if (smol_servo_loop_state() == SMOL_LOOP_MOTOR_ID) {
		warn_println("motor dyn: a motor id test runs");
		return -1;
	}
	if ((_p.phases != 2u) && (_p.phases != 3u)) {
		err_println("motor dyn: phases %" PRIu32 " not possible (2 or 3)", _p.phases);
		return -1;
	}
	if ((_p.phases == 2u) && (_p.shared > 2u)) {
		err_println("motor dyn: shared terminal %" PRIu32 " not possible", _p.shared);
		return -1;
	}
	if ((_p.det_h < 1u) || (_p.det_h > 32u)) {
		err_println("motor dyn: detent harmonic %" PRIu32 " not possible (1..32)", _p.det_h);
		return -1;
	}
	_sin_init();
	_c.trace = false;
	float vb = smol_adc_vbus();
	if (!(vb > 5.0f)) {
		err_println("motor dyn: VBUS %.2f V too low", vb);
		return -1;
	}
	_p.vbus = vb;
	_k.three = (_p.phases == 3u);
	_k.det_h = (float)_p.det_h;
	_k.cc_per_v = DYN_CC_FULL / vb;
	if (_k.three) {
		_k.ta = 0u;
		_k.tb = _p.seq ? 2u : 1u;
		_k.tc = _p.seq ? 1u : 2u;
		_k.ts = _k.tb;
		_k.kp = 1.5f;
		// all 3 terminals in cc 409..857: max - min of the phase voltages is sqrt(3) |u| <= (857 - 409) / 1250 VBUS, with a margin
		_k.ulim = 0.95f * 0.57735027f * (DYN_CC_MAX - DYN_CC_MIN) / DYN_CC_FULL * vb;
	}
	else {
		_k.ts = _p.shared;
		_k.ta = (_p.shared == 0u) ? 1u : 0u;
		_k.tc = (_p.shared == 2u) ? 1u : 2u;
		if (_p.seq) {
			const uint32_t t = _k.ta;
			_k.ta = _k.tc;
			_k.tc = t;
		}
		_k.tb = _k.ts;
		_k.kp = 1.0f;
		// all 3 terminals in cc 409..857: |u| <= sqrt(2) (625 - 409) / 1250 VBUS, with a margin
		_k.ulim = 0.95f * 1.41421356f * (DYN_CC_ZERO - DYN_CC_MIN) / DYN_CC_FULL * vb;
	}
	_k.abort_a = DYN_ABORT_RATED * 1.41421356f * smol_config_motor_i_rated(0.0f);
	if (_k.abort_a < DYN_ABORT_A)
		_k.abort_a = DYN_ABORT_A;
	if (_k.abort_a > 0.9f * SMOL_ISENSE_FAULT_A)
		_k.abort_a = 0.9f * SMOL_ISENSE_FAULT_A;
	const float wc = DYN_TWO_PI * _p.f_i;
	_k.kp_i = _p.l * wc;
	_k.ki_i = _p.r * wc * DYN_DT;
	_k.kt = (float)_kt_d((double)_p.psi);
	// speed loop current limit: the largest motor power is kp |u|limit i (u and i in phase)
	_k.i_run = _p.i_max;
	{
		const float lim = _pd_i_lim();
		if (lim > 0.0f) {
			const float i_pd = lim * DYN_BRIDGE_EFF * vb / (_k.kp * _k.ulim);
			if (i_pd < _k.i_run) {
				_k.i_run = i_pd;
				warn_println("motor dyn: current limit %.3f A (i_max %.3f A): input current at most %.3f A (%.0f %% of the PD contract %" PRIu32 " mA)", _k.i_run, _p.i_max, lim, 100.0f * DYN_PD_USE, smol_usb_pd_contract_ma());
			}
		}
		else if (mode == DYN_RUN)
			warn_println("motor dyn: no PD contract current: no input current limit");
	}
	const float ww = DYN_TWO_PI * _p.f_w;
	_k.kp_w = _p.j * ww / _k.kt;
	// PI zero at f_w / 8 (less overshoot after a ramp)
	_k.ki_w = _k.kp_w * ww * 0.125f * DYN_DT;
	// angle filter: natural frequency 400 Hz, damping 0.7 (150 Hz gave a speed lag of approx. 1 ms in the ramps, and 20 % overshoot)
	const float wn = DYN_TWO_PI * 400.0f * DYN_DT;
	_k.pll_k1 = 2.0f * 0.7f * wn;
	_k.pll_k2 = wn * wn;
	_k.k_w = DYN_TWO_PI * DYN_FLOOP / (float)DYN_CPT;
	_k.det_on = _res.spin_valid;
	for (int h = 0; h < 2; ++h) {
		_k.det_a[h] = _res.det_a[h];
		_k.det_b[h] = _res.det_b[h];
	}
	_k.det_th0_rev = _res.det_th0 / DYN_TWO_PI;
	memset(&_d, 0, sizeof(_d));
	memset(&_c, 0, sizeof(_c));
	_c.mode = mode;
	return 0;
}

static int _start(void) {
	smol_motor_id_select_dyn();
	return smol_servo_loop_request_state(SMOL_LOOP_MOTOR_ID);
}

static int _prepare_spin(float i_amp, float w, uint32_t turns) {
	// limit of the commanded current amplitude: the rated motor current (config motor_i_rated_ma), else DYN_SPIN_I_MAX_DEF.
	// The drive is open loop (voltage i_amp R plus the L and EMF terms), thus the measured current can be larger (board: 2.29 A at 2 A commanded).
	const float i_lim = smol_config_motor_i_rated(DYN_SPIN_I_MAX_DEF);
	if ((i_amp < 0.05f) || (i_amp > i_lim) || (w < 0.02f) || (w > 1.0f) || (turns < 1u) || (turns > 10u)) {
		err_println("motor dyn: spin %.3f A, %.3f rev/s, %" PRIu32 " turns not possible (0.05..%.2f A%s, 0.02..1 rev/s, 1..10 turns)", i_amp, w, turns,
			i_lim, (smol_config()->motor_i_rated_ma > 0) ? " (rated motor current)" : " (cfg_set motor_i_rated_ma not set)");
		return -1;
	}
	if (_prepare_common(DYN_SPIN) != 0)
		return -1;
	memset(_bin_n, 0, sizeof(_bin_n));
	memset(_bin_q1, 0, sizeof(_bin_q1));
	memset(_bin_q2, 0, sizeof(_bin_q2));
	_c.spin_i = i_amp;
	_c.spin_v = i_amp * _p.r;
	_c.spin_w = w;
	_c.spin_turns = turns;
	const uint32_t f = SMOL_SERVO_LOOP_FREQ_HZ;
	const uint32_t align = f / 2u;
	const uint32_t ramp = f / 2u;
	const uint32_t cst = (uint32_t)((float)turns / w * (float)f + 0.5f);
	const uint32_t pause = (3u * f) / 10u;
	const uint32_t end = f / 10u;
	uint32_t* b = _c.spin_b;
	b[0] = align;
	b[1] = b[0] + ramp;
	b[2] = b[1] + cst;
	b[3] = b[2] + ramp;
	b[4] = b[3] + pause;
	b[5] = b[4] + ramp;
	b[6] = b[5] + cst;
	b[7] = b[6] + ramp;
	b[8] = b[7] + end;
	if (!_pd_ok(_k.kp * _c.spin_v * i_amp, "spin"))
		return -1;
	info_println("motor dyn: spin, open loop %.3f A (%.3f V), %.3f rev/s, %" PRIu32 " turns each direction, approx. %.1f s, %s, VBUS %.2f V",
		i_amp, _c.spin_v, w, turns, (float)b[8] / (float)f, _motor_str(), _p.vbus);
	return 0;
}

static void _add_seg(float w, float ramp, uint32_t loops, uint32_t acc0, uint32_t acc1, bool j_use) {
	if (_c.nseg >= DYN_SEG_MAX)
		return;
	_seg[_c.nseg] = (dyn_seg_t){.w = w, .ramp = ramp, .loops = loops, .acc0 = acc0, .acc1 = acc1, .j_use = j_use};
	_c.nseg += 1u;
}

// speed level with a ramp from w0: ramp, settle, then accumulate for acc_s
static void _add_level(float w0, float w, float ramp, float settle_s, float acc_s) {
	const float f = DYN_FLOOP;
	const uint32_t r = (uint32_t)(fabsf(w - w0) / ramp * f + 0.5f);
	const uint32_t s0 = r + (uint32_t)(settle_s * f + 0.5f);
	const uint32_t s1 = s0 + (uint32_t)(acc_s * f + 0.5f);
	_add_seg(w, ramp, s1, s0, s1, false);
}

static int _prepare_speed(bool hot) {
	if (_prepare_common(DYN_RUN) != 0)
		return -1;
	memset(_seg, 0, sizeof(_seg));
	memset(_acc, 0, sizeof(_acc));
	_c.hot = hot;
	_c.ramps = false;
	_c.id_ref = _p.id_run;
	if (_c.id_ref != 0.0f)
		warn_println("motor dyn: speed levels with a constant i_d of %.3f A (test setting dyn_set id_run_ma): the results set no parameters", _c.id_ref);
	// levels: 0.5, 1, 1.5, 2.5 rev/s up to the EMF speed w_top (_w_emf), then 0.4, 0.6, 0.8, 1.0 w_top above 3 rev/s.
	// 17HS16 (np 50): w_top approx. 2.4 rev/s, levels 0.5, 1, 1.5, w_top. 42BLF01 (np 4): w_top approx. 16 rev/s, 8 levels: the low levels for the detent and the friction (detent frequency <= DYN_DET_FMAX), the high levels for psi_m and R.
	// hot: 2 levels of the cold test (segment pairs for alpha_psi): the 3rd and the 2nd highest
	static float lv_cold[8];
	static size_t nl_cold = 0;
	float lv[8];
	size_t nl = 0;
	if (hot && (nl_cold >= 3u)) {
		lv[0] = lv_cold[nl_cold - 3u];
		lv[1] = lv_cold[nl_cold - 2u];
		nl = 2u;
	}
	else {
		const float w_top = _w_emf();
		static const float lo[] = {0.5f, 1.0f, 1.5f, 2.5f};
		for (size_t i = 0; i < 4u; ++i)
			if (lo[i] <= 0.95f * w_top)
				lv[nl++] = lo[i];
		static const float hi[] = {0.4f, 0.6f, 0.8f, 1.0f};
		for (size_t i = 0; i < 4u; ++i)
			if (hi[i] * w_top > 3.0f)
				lv[nl++] = hi[i] * w_top;
		if ((nl == 0u) || (lv[nl - 1u] < 0.95f * w_top))
			lv[nl++] = w_top;
		if (hot) {
			if (nl >= 3u) {
				lv[0] = lv[nl - 3u];
				lv[1] = lv[nl - 2u];
				nl = 2u;
			}
			warn_println("motor dyn: hot: no cold speed levels: the levels are from the EMF speed now");
		}
		else {
			for (size_t i = 0; i < nl; ++i)
				lv_cold[i] = lv[i];
			nl_cold = nl;
		}
	}
	float w0 = 0.0f;
	for (int sgn = 1; sgn >= -1; sgn -= 2) {
		for (size_t i = 0; i < nl; ++i) {
			const float w = (float)sgn * lv[i];
			// ramp: 5 rev/s^2, faster for a large step (at most approx. 1 s)
			float ramp = fabsf(w - w0);
			ramp = (ramp < 5.0f) ? 5.0f : ramp;
			// 2 turns, at least 1 s. The means use whole turns (the detent and the speed ripple cancel): the window is 20 % longer than the nominal time of these turns.
			float acc = 2.0f / lv[i];
			if (acc < 1.0f)
				acc = 1.0f;
			uint32_t turns = (uint32_t)(acc * lv[i] + 1e-3f);
			if (turns < 1u)
				turns = 1u;
			_add_level(w0, w, ramp, 0.3f, 1.2f * acc);
			_seg[_c.nseg - 1u].turns = turns;
			w0 = w;
		}
	}
	_add_level(w0, 0.0f, (fabsf(w0) > 5.0f) ? fabsf(w0) : 5.0f, 0.2f, 0.0f);
	// trace: 1 mech. rev from the start of the accumulation part of each level
	for (uint32_t s = 0; s < DYN_TR_SEG; ++s) {
		_tr_cnt[s] = 0u;
		_tr_dec[s] = 0u;
		_tr_k0[s] = 0u;
		if ((s < _c.nseg) && (_seg[s].acc1 > _seg[s].acc0) && (fabsf(_seg[s].w) > 0.1f)) {
			const uint32_t len = (uint32_t)(DYN_FLOOP / fabsf(_seg[s].w) + 0.5f);
			_tr_dec[s] = (len + DYN_TR_N - 1u) / DYN_TR_N;
			_tr_k0[s] = _seg[s].acc0;
		}
	}
	_tr_m = 0u;
	for (size_t c = 0; c < DYN_TR_CH - 1u; ++c)
		_tr_acc[c] = 0.0f;
	_c.trace = _seq.trace;
	float total = 0.0f;
	for (uint32_t s = 0; s < _c.nseg; ++s)
		total += (float)_seg[s].loops / DYN_FLOOP;
	info_println("motor dyn: speed levels%s, %" PRIu32 " segments, approx. %.1f s, current loop %.0f Hz, speed loop %.0f Hz, i_max %.2f A, VBUS %.2f V, |u| limit %.2f V",
		hot ? " (hot)" : "", _c.nseg, total, _p.f_i, _p.f_w, _k.i_run, _p.vbus, _k.ulim);
	return 0;
}

static int _prepare_ramps(void) {
	if (_prepare_common(DYN_RUN) != 0)
		return -1;
	memset(_seg, 0, sizeof(_seg));
	memset(_acc, 0, sizeof(_acc));
	_c.ramps = true;
	const float f = DYN_FLOOP;
	// w_lo <-> w_hi, hold 40 ms. J from each ramp (the integral of the torque over the segment).
	// w_hi 0.8 of the EMF speed (_w_emf), w_lo = w_hi / 4. 17HS16: approx. 0.5 <-> 2.0 rev/s (at 2.5 rev/s the acceleration current plus the detent feedforward reach the voltage limit).
	// ramp: 500 rev/s^2 at w_hi 2 rev/s, in proportion to w_hi (the same ramp time, 3 ms), but the acceleration current at most 0.35 i_run (J start value)
	const float w_hi = 0.8f * _w_emf(), w_lo = 0.25f * w_hi;
	float ramp = 500.0f * w_hi / 2.0f;
	const float ramp_i = 0.35f * _k.i_run * _k.kt / (DYN_TWO_PI * _p.j);
	ramp = (ramp > ramp_i) ? ramp_i : ramp;
	const uint32_t seg_loops = (uint32_t)(((w_hi - w_lo) / ramp + 0.04f) * f + 0.5f);
	for (int sgn = 1; sgn >= -1; sgn -= 2) {
		_add_level((sgn > 0) ? 0.0f : w_lo, (float)sgn * w_lo, 5.0f, 0.2f, 0.0f);
		for (uint32_t i = 0; i < 10u; ++i) {
			_add_seg((float)sgn * w_hi, ramp, seg_loops, 0u, 0u, true);
			_add_seg((float)sgn * w_lo, ramp, seg_loops, 0u, 0u, true);
		}
	}
	_add_level(-w_lo, 0.0f, 5.0f, 0.2f, 0.0f);
	float total = 0.0f;
	for (uint32_t s = 0; s < _c.nseg; ++s)
		total += (float)_seg[s].loops / f;
	info_println("motor dyn: speed ramps %.1f <-> %.1f rev/s at %.0f rev/s^2, %" PRIu32 " segments, approx. %.1f s, J start value %.3g kg m^2, k_t %.4f N m/A", w_lo, w_hi, ramp, _c.nseg, total, _p.j, _k.kt);
	return 0;
}

// coast-down: speed loop to w (rev/s, sign = direction), hold, then the bridge off. The angle of the coast gives tau_c and B without the current sense.
static int _prepare_coast(float w) {
	if (!_res.spin_valid)
		warn_println("motor dyn: coast: no detent from the spin test (2a): the fit uses no detent torque");
	if (_prepare_common(DYN_RUN) != 0)
		return -1;
	// highest speed: _w_emf(). The EMF is then below VBUS: no current flows when the bridge is off. w = 0 (+0 or -0): this speed.
	const float w_max = _w_emf();
	if (w == 0.0f)
		w = signbit(w) ? -w_max : w_max;
	if ((fabsf(w) < 0.5f) || (fabsf(w) > w_max * 1.001f)) {
		err_println("motor dyn: coast from %.2f rev/s not possible (0.5..%.2f rev/s: 75 %% of the |u| limit %.2f V with psi_m %.4f mWb)", w, w_max, _k.ulim, 1e3 * _p.psi);
		return -1;
	}
	memset(_seg, 0, sizeof(_seg));
	memset(_acc, 0, sizeof(_acc));
	_c.coast = true;
	_add_level(0.0f, w, 20.0f, 0.3f, 0.0f);
	_add_seg(w, 0.0f, DYN_COAST_N, 0u, 0u, false);
	_seg[_c.nseg - 1u].coast = true;
	info_println("motor dyn: coast from %.2f rev/s, bridge off for %.2f s, J %.4g kg m^2, k_t %.4f N m/A", w, (float)DYN_COAST_N / DYN_FLOOP, _p.j, _k.kt);
	return 0;
}

// heat (2d): off_deg 0, test false. R test (id_rfix): current along the rotor angle off_deg (el.), i1 from 0.02 A, the result sets no parameters.
static int _prepare_heat(uint32_t secs, float i1, float i2, float off_deg, bool test) {
	const float i_min = test ? 0.02f : 0.1f;
	if ((secs < 5u) || (secs > 3600u) || (i1 < i_min) || (i2 > 2.0f) || !(i2 > i1)) {
		err_println("motor dyn: heat %" PRIu32 " s, %.3f / %.3f A not possible (5..3600 s, %.2f <= i1 < i2 <= 2 A)", secs, i1, i2, i_min);
		return -1;
	}
	if (test && !_res.theta0_valid)
		warn_println("motor dyn: R test: theta0 is not known (id_spin): the frame angle is relative to an unknown rotor angle");
	if (_prepare_common(DYN_HEAT) != 0)
		return -1;
	// copper loss at i2 (R_eff with a margin for the hot winding)
	if (!_pd_ok(_k.kp * 1.3f * (_p.r + _p.r_dt) * i2 * i2, test ? "R test" : "heating"))
		return -1;
	_c.heat_off = off_deg / 360.0f;
	_c.heat_test = test;
	memset(&_hw_acc, 0, sizeof(_hw_acc));
	_hw_count = 0;
	_hl_n = 0;
	_hl_read = 0;
	_hl_lost = 0;
	_c.heat_i1 = i1;
	_c.heat_i2 = i2;
	_c.heat_loops = secs * SMOL_SERVO_LOOP_FREQ_HZ;
	info_println("motor dyn: %s, current %.3f / %.3f A (square wave, %.0f ms per level) in a fixed frame at %.1f deg el. from the rotor d axis, %" PRIu32 " s, R in windows of %.1f s",
		test ? "R test" : "heating", i1, i2, 1e3f * (float)DYN_HEAT_HALF / DYN_FLOOP, off_deg, secs, (float)DYN_HEAT_WIN / DYN_FLOOP);
	return 0;
}

// copies the new heat windows into the log (core 0)
static void _heat_poll(void) {
	const uint32_t cnt = _hw_count;
	__dmb();
	while (_hl_read < cnt) {
		if (cnt - _hl_read > DYN_HEAT_RING) {
			_hl_lost += cnt - _hl_read - DYN_HEAT_RING;
			_hl_read = cnt - DYN_HEAT_RING;
		}
		const uint32_t slot = _hl_read % DYN_HEAT_RING;
		float v[8];
		uint32_t nn[3];
		for (size_t i = 0; i < 8; ++i)
			v[i] = _hw_ring_f[slot][i];
		for (size_t i = 0; i < 3; ++i)
			nn[i] = _hw_ring_n[slot][i];
		__dmb();
		if (_hw_count - _hl_read > DYN_HEAT_RING) {
			// overwritten during the copy
			continue;
		}
		if ((_hl_n < DYN_HEAT_LOG) && (nn[0] > 0u) && (nn[1] > 0u) && (nn[2] > 0u)) {
			const float uh = v[0] / (float)nn[0];
			const float ih = v[1] / (float)nn[0];
			const float ul = v[2] / (float)nn[1];
			const float il = v[3] / (float)nn[1];
			_hl_tm[_hl_n] = (float)(_hl_read + 1u) * (float)DYN_HEAT_WIN / DYN_FLOOP;
			_hl_r[_hl_n] = (fabsf(ih - il) > 1e-3f) ? (uh - ul) / (ih - il) : 0.0f;
			_hl_p[_hl_n] = v[4] / (float)nn[2];
			_hl_i2[_hl_n] = v[5] / (float)nn[2];
			_hl_k[_hl_n] = (fabsf(ih - il) > 1e-3f) ? (v[6] / (float)nn[0] - v[7] / (float)nn[1]) / (ih - il) : 0.0f;
			if ((_hl_n % 10u) == 0u)
				info_println("motor dyn: heat %.0f s: R %.4f Ohm, power %.3f W, i rms %.3f A", _hl_tm[_hl_n], _hl_r[_hl_n], _hl_p[_hl_n], sqrtf(_hl_i2[_hl_n]));
			_hl_n += 1u;
		}
		_hl_read += 1u;
	}
}

/**
 * Least squares with 2 regressors: y = c0 x0 + c1 x1. Returns false if singular.
 */
static bool _lsq2(const double* x0, const double* x1, const double* y, size_t n, double* c0, double* c1, double* rms) {
	double a00 = 0, a01 = 0, a11 = 0, b0 = 0, b1 = 0;
	for (size_t i = 0; i < n; ++i) {
		a00 += x0[i] * x0[i];
		a01 += x0[i] * x1[i];
		a11 += x1[i] * x1[i];
		b0 += x0[i] * y[i];
		b1 += x1[i] * y[i];
	}
	const double det = a00 * a11 - a01 * a01;
	if (!(fabs(det) > 1e-30 * (a00 * a11 + 1e-300)))
		return false;
	*c0 = (a11 * b0 - a01 * b1) / det;
	*c1 = (a00 * b1 - a01 * b0) / det;
	double ss = 0;
	for (size_t i = 0; i < n; ++i) {
		const double e = y[i] - *c0 * x0[i] - *c1 * x1[i];
		ss += e * e;
	}
	*rms = (n > 0) ? sqrt(ss / (double)n) : 0.0;
	return true;
}

static double _wrap_pi(double a) {
	while (a > M_PI)
		a -= 2.0 * M_PI;
	while (a < -M_PI)
		a += 2.0 * M_PI;
	return a;
}

// mean currents of bin k in the rotor frame (theta0 = atan2(s0, c0)). Returns false if a direction has no samples. y: mean i_q of the 2 directions, dly: mean load angle. iqm: adds n i_q of each direction.
static bool _spin_bin(uint32_t k, double c0, double s0, double* iqm, double* y, double* dly) {
	if ((_bin_n[0][k] == 0u) || (_bin_n[1][k] == 0u))
		return false;
	double iq[2], dl[2];
	for (int d = 0; d < 2; ++d) {
		const double q1 = _bin_q1[d][k] / _bin_n[d][k];
		const double q2 = _bin_q2[d][k] / _bin_n[d][k];
		const double id = q2 * c0 - q1 * s0;
		iq[d] = q2 * s0 + q1 * c0;
		dl[d] = atan2(iq[d], id);
		if (iqm)
			iqm[d] += iq[d] * _bin_n[d][k];
	}
	*y = 0.5 * (iq[0] + iq[1]);
	*dly = 0.5 * (dl[0] + dl[1]);
	return true;
}

static bool _eval_spin(void) {
	const double np = (double)_p.np;
	double s1[2] = {0, 0}, s2[2] = {0, 0}, nn[2] = {0, 0};
	uint32_t empty[2] = {0, 0};
	for (int d = 0; d < 2; ++d) {
		for (uint32_t k = 0; k < DYN_BINS; ++k) {
			if (_bin_n[d][k] == 0u) {
				empty[d] += 1u;
				continue;
			}
			s1[d] += _bin_q1[d][k];
			s2[d] += _bin_q2[d][k];
			nn[d] += _bin_n[d][k];
		}
	}
	info_println("motor dyn: spin: %.0f / %.0f samples forward / back, empty bins %" PRIu32 " / %" PRIu32 " of %u, encoder %" PRIu32 " valid, %" PRIu32 " not valid, i rms %.3f / %.3f A",
		nn[0], nn[1], empty[0], empty[1], DYN_BINS, _d.good, _d.bad,
		(_d.spin_n[0] > 0u) ? sqrtf(_d.spin_isq[0] / (float)_d.spin_n[0]) : 0.0f, (_d.spin_n[1] > 0u) ? sqrtf(_d.spin_isq[1] / (float)_d.spin_n[1]) : 0.0f);
	if ((nn[0] < 1000.0) || (nn[1] < 1000.0) || (empty[0] > DYN_BINS / 20u) || (empty[1] > DYN_BINS / 20u)) {
		err_println("motor dyn: spin: not sufficient data (the rotor did not turn with the field?)");
		return false;
	}
	// direction check: in the forward part, the field turns +turns revolutions. The encoder must show approx. +turns * 16384 counts.
	{
		const double expect = (double)_c.spin_turns * (double)DYN_CPT;
		const double got = (_d.spin_a0_set && _d.spin_a1_set) ? (double)(_d.spin_a1 - _d.spin_a0) : 0.0;
		info_println("motor dyn: spin: forward part: encoder %+.0f counts, field %+.0f counts (%s)", got, expect, _motor_str());
		if (got < -0.5 * expect) {
			_p.seq ^= 1u;
			err_println("motor dyn: spin: the rotor turned against the field direction of the encoder. The phase sequence is now changed (seq %" PRIu32 ", %s). Do the test again.", _p.seq, _motor_str());
			return false;
		}
		if (fabs(got - expect) > 0.1 * expect) {
			err_println("motor dyn: spin: the rotor did not follow the field (encoder %+.0f counts, expected %+.0f): wrong np, or a load", got, expect);
			return false;
		}
	}
	// mean current vector of each direction in the encoder frame: F = (q2 + j q1) / n
	const double fr = s2[0] / nn[0], fi = s1[0] / nn[0];
	const double br = s2[1] / nn[1], bi = s1[1] / nn[1];
	// theta0: the load angles of the 2 directions are opposite (symmetric friction): theta0 = -arg(F B) / 2
	double th0 = -0.5 * atan2(fr * bi + fi * br, fr * br - fi * bi);
	// the branch with i_d > 0 (the rotor follows the field)
	const double mr = 0.5 * (fr + br), mi = 0.5 * (fi + bi);
	if (mr * cos(th0) - mi * sin(th0) < 0.0)
		th0 += M_PI;
	th0 = _wrap_pi(th0);
	const double c0 = cos(th0), s0 = sin(th0);
	// pass 1, per bin: i_d, i_q in the rotor frame for each direction, the load angle. The low harmonics of the load angle (per turn) give the INL.
	double iqm[2] = {0, 0};
	// harmonics 1..4 per turn. The model has 1, 2 and 4. Harmonic 3 is only printed.
	double la[5] = {0}, lb[5] = {0};
	double nb = 0;
	for (uint32_t k = 0; k < DYN_BINS; ++k) {
		double y, dly;
		if (!_spin_bin(k, c0, s0, iqm, &y, &dly))
			continue;
		const double phm = 2.0 * M_PI * ((double)k + 0.5) / (double)DYN_BINS;
		for (int h = 1; h <= 4; ++h) {
			la[h] += dly * cos(h * phm);
			lb[h] += dly * sin(h * phm);
		}
		nb += 1.0;
	}
	// INL (counts): the reading is the true angle + INL. An INL of e counts gives a load angle error of -np 2 pi e / 16384 rad el.
	// Thus the INL is -16384 / (2 pi np) times the load angle harmonic. 2 / nb is the Fourier normalization.
	const double k_inl = -(double)DYN_CPT / (2.0 * M_PI * np) * 2.0 / nb;
	float inl[SMOL_INL_N];
	inl[0] = (float)(k_inl * la[1]);
	inl[1] = (float)(k_inl * lb[1]);
	inl[2] = (float)(k_inl * la[2]);
	inl[3] = (float)(k_inl * lb[2]);
	inl[4] = (float)(k_inl * la[4]);
	inl[5] = (float)(k_inl * lb[4]);
	// an INL harmonic h per turn that is a multiple of np has the frequency of an electrical harmonic (h / np per electrical period, for example a current sense error).
	// The spin cannot separate the two: this INL term is not used (42BLF01, np 4: the 4/turn term).
	{
		static const int inl_h[3] = {1, 2, 4};
		for (int ti = 0; ti < 3; ++ti) {
			if (((uint32_t)inl_h[ti] % _p.np) == 0u) {
				info_println("motor dyn: spin: INL %d/turn (%.2f counts) not used: the same frequency as the electrical harmonic %u (np %" PRIu32 ")", inl_h[ti],
					hypot(inl[2 * ti], inl[2 * ti + 1]), (unsigned)((uint32_t)inl_h[ti] / _p.np), _p.np);
				inl[2 * ti] = 0.0f;
				inl[2 * ti + 1] = 0.0f;
			}
		}
	}
	// pass 2: harmonics of the mean torque current (detent) on the angle without the INL
	const int dh = (int)_p.det_h;
	const int harm_e[4] = {1, 2, dh, 2 * dh};
	double ha[4] = {0}, hb[4] = {0};
	// detent amplitude (det_h per electrical period) in each electrical period
	// static: the core 0 stack is 4 KB (PICO_STACK_SIZE), an overflow goes into the core 1 stack
	static double pa[64], pb[64], pn[64];
	memset(pa, 0, sizeof(pa));
	memset(pb, 0, sizeof(pb));
	memset(pn, 0, sizeof(pn));
	for (uint32_t k = 0; k < DYN_BINS; ++k) {
		double y, dly;
		if (!_spin_bin(k, c0, s0, NULL, &y, &dly))
			continue;
		double phm = 2.0 * M_PI * ((double)k + 0.5) / (double)DYN_BINS;
		phm -= 2.0 * M_PI / (double)DYN_CPT * (inl[0] * cos(phm) + inl[1] * sin(phm) + inl[2] * cos(2.0 * phm) + inl[3] * sin(2.0 * phm) + inl[4] * cos(4.0 * phm) + inl[5] * sin(4.0 * phm));
		const double the = np * phm - th0;
		for (int h = 0; h < 4; ++h) {
			ha[h] += y * sin(harm_e[h] * the);
			hb[h] += y * cos(harm_e[h] * the);
		}
		const uint32_t per = (uint32_t)(np * ((double)k + 0.5) / (double)DYN_BINS);
		if (per < 64u) {
			pa[per] += y * sin((double)dh * the);
			pb[per] += y * cos((double)dh * the);
			pn[per] += 1.0;
		}
	}
	iqm[0] /= nn[0];
	iqm[1] /= nn[1];
	const double kt = _kt_d((double)_p.psi);
	const double i_fric = 0.5 * (iqm[0] - iqm[1]);
	info_println("motor dyn: spin: theta0 %.2f deg el. (before %.2f), mean i_q forward %.2f mA, back %.2f mA: friction %.2f mA = %.3f mN m (k_t %.4f N m/A from psi %.2f mWb), offset %.2f mA",
		th0 * 180.0 / M_PI, 360.0 * (double)_p.theta0, 1e3 * iqm[0], 1e3 * iqm[1], 1e3 * i_fric, 1e3 * kt * i_fric, kt, 1e3 * (double)_p.psi, 0.5e3 * (iqm[0] + iqm[1]));
	for (int h = 0; h < 4; ++h) {
		const double a = 2.0 * ha[h] / nb, b = 2.0 * hb[h] / nb;
		const double amp = sqrt(a * a + b * b);
		double thd = atan2(-b, a) / harm_e[h] * 180.0 / M_PI;
		const double per_deg = 360.0 / harm_e[h];
		while (thd < 0.0)
			thd += per_deg;
		info_println("motor dyn: spin: torque current harmonic %d per electrical period: %.2f mA = %.3f mN m, theta_det %.2f deg el. (of %.0f)", harm_e[h], 1e3 * amp, 1e3 * kt * amp, thd, per_deg);
	}
	// spread of the main detent harmonic over the electrical periods
	double amin = 1e9, amax = 0, asum = 0, asq = 0;
	uint32_t np_used = 0;
	for (uint32_t q = 0; q < _p.np && q < 64u; ++q) {
		if (pn[q] < 8.0)
			continue;
		const double a = 2.0 * pa[q] / pn[q], b = 2.0 * pb[q] / pn[q];
		const double amp = sqrt(a * a + b * b);
		amin = (amp < amin) ? amp : amin;
		amax = (amp > amax) ? amp : amax;
		asum += amp;
		asq += amp * amp;
		np_used += 1u;
	}
	if (np_used > 1u) {
		const double mean = asum / np_used;
		info_println("motor dyn: spin: detent (%d per el. period) in %" PRIu32 " electrical periods: mean %.2f mA, sd %.2f mA, min %.2f, max %.2f mA", dh, np_used, 1e3 * mean,
			1e3 * sqrt(fmax(asq / np_used - mean * mean, 0.0)), 1e3 * amin, 1e3 * amax);
	}
	info_println("motor dyn: spin: encoder INL 1/turn %.2f counts at %.1f deg, 2/turn %.2f counts at %.1f deg, 4/turn %.2f counts at %.1f deg (a sin(h phi + phase)), 3/turn (not used) %.2f counts",
		hypot(inl[0], inl[1]), atan2(inl[0], inl[1]) * 180.0 / M_PI, hypot(inl[2], inl[3]), atan2(inl[2], inl[3]) * 180.0 / M_PI,
		hypot(inl[4], inl[5]), atan2(inl[4], inl[5]) * 180.0 / M_PI, fabs(k_inl) * hypot(la[3], lb[3]));
	double th0_rev = th0 / (2.0 * M_PI);
	if (th0_rev < 0.0)
		th0_rev += 1.0;
	_p.theta0 = (float)th0_rev;
	for (int i = 0; i < SMOL_INL_N; ++i)
		_p.inl[i] = inl[i];
	for (int h = 0; h < 2; ++h) {
		_res.det_a[h] = (float)(2.0 * ha[h + 2] / nb);
		_res.det_b[h] = (float)(2.0 * hb[h + 2] / nb);
		_res.rip_a[h] = (float)(2.0 * ha[h] / nb);
		_res.rip_b[h] = (float)(2.0 * hb[h] / nb);
	}
	_res.det_th0 = (float)th0;
	_res.det_h = _p.det_h;
	_res.spin_valid = true;
	_res.theta0_valid = true;
	info_println("motor dyn: spin: parameters set: theta0 %.2f deg el., INL. Detent (h %d, %d) kept for the coast fit", 360.0 * th0_rev, dh, 2 * dh);
	return true;
}

/**
 * Detent from the speed levels (2b, core 0). For each level, over whole turns (angle weight dtheta = w dt):
 * a_h = 2 <c(phi) sin(h phi) w> / <w>, b_h = 2 <c(phi) cos(h phi) w> / <w>, c = i_q - J dw/dt / k_t: the torque current of the detent.
 * The friction and the mean of the J term are 0 over whole turns. The J term without dw/dt: the integral of dw/dt w sin(h phi) dt = -(h np / 2) integral of w^3 cos(h phi) dt.
 * Sets _res.det_a, _res.det_b (J from _p.j) if not hot, no test i_d, and a spin result (det_th0) exists. Also prints the fit with J free (harmonic h only).
 */
static bool _detent_from_speed(double kt, size_t n_all, const uint32_t* sidx_all) {
	if (!_res.spin_valid)
		return false;
	const double np = (double)_p.np, dh = (double)_p.det_h, j = (double)_p.j;
	// only levels with a detent frequency well below the angle filter and the current loop (400 Hz): above, the filter speed (J term) and the current have a phase error (sim 17HS16: -16 deg at 300 Hz)
	static uint32_t sidx[DYN_SEG_MAX];
	size_t n = 0;
	for (size_t i = 0; i < n_all; ++i) {
		const dyn_seg_acc_t* a = &_acc[sidx_all[i]];
		const double f = fabs((double)a->w / (double)a->n) / (2.0 * M_PI) * np * dh;
		if (f <= DYN_DET_FMAX)
			sidx[n++] = sidx_all[i];
	}
	if (n < 2u) {
		info_println("motor dyn: speed: detent: %u levels with a detent frequency <= %.0f Hz: the detent from the spin (2a) stays", (unsigned)n, (double)DYN_DET_FMAX);
		return false;
	}
	static double ar[DYN_SEG_MAX][2], br[DYN_SEG_MAX][2], xa[DYN_SEG_MAX][2], xb[DYN_SEG_MAX][2];
	double am[2] = {0, 0}, bm[2] = {0, 0};
	for (size_t i = 0; i < n; ++i) {
		const dyn_seg_acc_t* a = &_acc[sidx[i]];
		const double sw = (double)a->w;
		for (int h = 0; h < 2; ++h) {
			const double kh = dh * (double)(h + 1);
			ar[i][h] = 2.0 * (double)a->hs[h] / sw;
			br[i][h] = 2.0 * (double)a->hc[h] / sw;
			xa[i][h] = 2.0 * kh * np / (2.0 * kt) * (double)a->w3c[h] / sw;
			xb[i][h] = 2.0 * kh * np / (2.0 * kt) * (double)a->w3s[h] / sw;
			am[h] += ar[i][h] + j * xa[i][h];
			bm[h] += br[i][h] - j * xb[i][h];
		}
	}
	for (int h = 0; h < 2; ++h) {
		am[h] /= (double)n;
		bm[h] /= (double)n;
	}
	info_println("motor dyn: speed: detent torque current (J %.3g kg m^2): level  w rev/s  h %u: amplitude mA, phase deg (of the h phi frame), J part mA  h %u: amplitude mA, phase deg", j, (unsigned)_p.det_h, 2u * (unsigned)_p.det_h);
	double sd = 0;
	for (size_t i = 0; i < n; ++i) {
		double av[2], bv[2];
		for (int h = 0; h < 2; ++h) {
			av[h] = ar[i][h] + j * xa[i][h];
			bv[h] = br[i][h] - j * xb[i][h];
		}
		sd += (av[0] - am[0]) * (av[0] - am[0]) + (bv[0] - bm[0]) * (bv[0] - bm[0]);
		info_println("motor dyn: speed: detent %2" PRIu32 " %+7.3f  %7.2f %+7.1f %6.2f  %7.2f %+7.1f", sidx[i], (double)_acc[sidx[i]].w / (double)_acc[sidx[i]].n / (2.0 * M_PI),
			1e3 * hypot(av[0], bv[0]), atan2(bv[0], av[0]) * 180.0 / M_PI, 1e3 * j * hypot(xa[i][0], xb[i][0]), 1e3 * hypot(av[1], bv[1]), atan2(bv[1], av[1]) * 180.0 / M_PI);
	}
	sd = sqrt(sd / (double)n);
	// J free, harmonic h: ar = a - J xa, br = b + J xb
	double m00 = 0, m02 = 0, m11 = 0, m12 = 0, m22 = 0, v0 = 0, v1 = 0, v2 = 0;
	for (size_t i = 0; i < n; ++i) {
		m00 += 1.0;
		m02 += -xa[i][0];
		m22 += xa[i][0] * xa[i][0] + xb[i][0] * xb[i][0];
		m11 += 1.0;
		m12 += xb[i][0];
		v0 += ar[i][0];
		v1 += br[i][0];
		v2 += -xa[i][0] * ar[i][0] + xb[i][0] * br[i][0];
	}
	// normal equations [m00 0 m02; 0 m11 m12; m02 m12 m22] (a b J) = (v0 v1 v2)
	const double det = m00 * (m11 * m22 - m12 * m12) - m02 * m02 * m11;
	if (fabs(det) > 1e-12 * (m00 * m11 * m22 + 1e-300)) {
		const double jf = (m00 * m11 * v2 - m00 * m12 * v1 - m02 * m11 * v0) / det;
		const double af = (v0 - m02 * jf) / m00, bf = (v1 - m12 * jf) / m11;
		info_println("motor dyn: speed: detent with J free: h %u %.2f mA, phase %+.1f deg, J %.3g kg m^2 (J used: %.3g)", (unsigned)_p.det_h, 1e3 * hypot(af, bf), atan2(bf, af) * 180.0 / M_PI, jf, j);
	}
	const double a0 = (double)_res.det_a[0], b0 = (double)_res.det_b[0];
	info_println("motor dyn: speed: detent mean: h %u %.2f mA, phase %+.1f deg, sd of the levels %.2f mA; h %u %.2f mA, phase %+.1f deg. Spin (2a): h %u %.2f mA, phase %+.1f deg",
		(unsigned)_p.det_h, 1e3 * hypot(am[0], bm[0]), atan2(bm[0], am[0]) * 180.0 / M_PI, 1e3 * sd, 2u * (unsigned)_p.det_h, 1e3 * hypot(am[1], bm[1]), atan2(bm[1], am[1]) * 180.0 / M_PI,
		(unsigned)_p.det_h, 1e3 * hypot(a0, b0), atan2(b0, a0) * 180.0 / M_PI);
	if (_c.hot || (_c.id_ref != 0.0f))
		return false;
	if (sd > DYN_DET_SD_MAX * hypot(am[0], bm[0])) {
		warn_println("motor dyn: speed: detent: the levels do not agree (sd more than %.0f %% of the amplitude): the detent from the spin (2a) stays", 100.0 * DYN_DET_SD_MAX);
		return false;
	}
	for (int h = 0; h < 2; ++h) {
		_res.det_a[h] = (float)am[h];
		_res.det_b[h] = (float)bm[h];
	}
	return true;
}

static bool _eval_speed(void) {
	const double np = (double)_p.np;
	// hot: R_eff (with R_dt) plus the change of the copper resistance at the heat end
	const double r_fit = _c.hot && _res.heat_valid ? (double)_p.r + (double)(_res.r_hot - _res.r0_heat) : (double)_p.r;
	// static: the core 0 stack is 4 KB (PICO_STACK_SIZE), an overflow goes into the core 1 stack
	static double we[DYN_SEG_MAX], wm[DYN_SEG_MAX], ud[DYN_SEG_MAX], uq[DYN_SEG_MAX], id[DYN_SEG_MAX], iq[DYN_SEG_MAX];
	// means of w_e i_q, w_e i_d (rad/s A), and the friction current <w i_q> / <w> (A)
	static double weiq[DYN_SEG_MAX], weid[DYN_SEG_MAX], iqf[DYN_SEG_MAX];
	// segment index of each used level
	static uint32_t sidx[DYN_SEG_MAX];
	// time of the middle of the mean window of each segment, from the start of the test (s)
	static double tmid[DYN_SEG_MAX];
	size_t n = 0;
	uint32_t seg_start = _d.settle_end;
	info_println("motor dyn: speed: seg  w rev/s  u_d V  u_q V  i_d mA  i_q mA  sat (%" PRIu32 " loops at the voltage limit in all). Means over whole turns, i_q with the detent part. Friction current: <w i_q> / <w> if the detent frequency is <= %.0f Hz, else the mean of i_q - detent feedforward", _d.sat, (double)DYN_DET_FMAX);
	for (uint32_t s = 0; s < _c.nseg; ++s) {
		const dyn_seg_acc_t* a = &_acc[s];
		const double t_mid = ((double)seg_start + 0.5 * (double)(_seg[s].acc0 + _seg[s].acc1)) / DYN_FLOOP;
		seg_start += _seg[s].loops;
		if (a->n < 100u)
			continue;
		if (a->sat * 100u > a->n) {
			warn_println("motor dyn: speed: segment %" PRIu32 ": %" PRIu32 " of %" PRIu32 " loops at the voltage limit, not used", s, a->sat, a->n);
			continue;
		}
		if ((_seg[s].turns > 0u) && !a->acc_done)
			warn_println("motor dyn: speed: segment %" PRIu32 ": less than %" PRIu32 " whole turns in the window: the detent and the speed ripple do not fully cancel", s, _seg[s].turns);
		const double k = 1.0 / (double)a->n;
		wm[n] = a->w * k;
		weiq[n] = np * a->wiq * k;
		weid[n] = np * a->wid * k;
		// friction current: from the energy if the detent frequency is low (large speed ripple, accurate filter speed), else the time mean without the detent feedforward (small speed ripple)
		const double f_det = fabs((double)a->w * k) / (2.0 * M_PI) * np * (double)_p.det_h;
		iqf[n] = (f_det <= DYN_DET_FMAX) ? (double)a->wiq / (double)a->w : (double)a->iqn * k;
		sidx[n] = s;
		we[n] = np * wm[n];
		ud[n] = a->ud * k;
		uq[n] = a->uq * k;
		id[n] = a->id * k;
		iq[n] = a->iq * k;
		tmid[n] = t_mid;
		info_println("motor dyn: speed: %2" PRIu32 " %+7.3f %+7.4f %+7.4f %+8.2f %+8.2f %4" PRIu32 "  friction current %+8.2f mA", s, wm[n] / (2.0 * M_PI), ud[n], uq[n], 1e3 * id[n], 1e3 * iq[n], a->sat, 1e3 * iqf[n]);
		n += 1;
	}
	if (n < 4) {
		err_println("motor dyn: speed: only %u levels", (unsigned)n);
		return false;
	}
	static double yq[DYN_SEG_MAX], yd[DYN_SEG_MAX], x2[DYN_SEG_MAX], sg[DYN_SEG_MAX];
	for (size_t i = 0; i < n; ++i) {
		// the time means of the products (the speed ripple is large on a motor with a large detent)
		yq[i] = uq[i] - (double)_p.l * weid[i];
		x2[i] = we[i] * we[i];
		sg[i] = (wm[i] >= 0.0) ? 1.0 : -1.0;
	}
	// q axis: u_q - w_e L i_d = R i_q + psi w_e
	double r2 = 0, psi2 = 0, rms2 = 0;
	const bool ok2 = _lsq2(iq, we, yq, n, &r2, &psi2, &rms2);
	double num = 0, den = 0;
	for (size_t i = 0; i < n; ++i) {
		num += (yq[i] - r_fit * iq[i]) * we[i];
		den += we[i] * we[i];
	}
	const double psi = num / den;
	double ss = 0;
	for (size_t i = 0; i < n; ++i) {
		const double e = yq[i] - r_fit * iq[i] - psi * we[i];
		ss += e * e;
	}
	info_println("motor dyn: speed: psi_m %.4f mWb (R %.3f Ohm fixed, rms %.2f mV), with R free: psi_m %.4f mWb, R %.3f Ohm (rms %.2f mV)%s",
		1e3 * psi, r_fit, 1e3 * sqrt(ss / n), 1e3 * psi2, r2, 1e3 * rms2, ok2 ? "" : " (singular)");
	// d axis: u_d - R i_d + w_e L i_q = psi w_e eps, eps = eps0 + w_e (t_adv - t_d)
	for (size_t i = 0; i < n; ++i)
		yd[i] = (ud[i] - r_fit * id[i] + (double)_p.l * weiq[i]) / psi;
	double eps0 = 0, c1 = 0, rmsd = 0;
	const bool okd = _lsq2(we, x2, yd, n, &eps0, &c1, &rmsd);
	const double t_d = (double)_p.t_adv - c1;
	info_println("motor dyn: speed: frame error eps0 %.3f deg el., speed term %.2f us: delay t_d %.1f us (advance was %.1f us), rms %.2f mV%s",
		eps0 * 180.0 / M_PI, 1e6 * c1, 1e6 * t_d, 1e6 * (double)_p.t_adv, 1e3 * rmsd * psi, okd ? "" : " (singular)");
	// friction: k_t <w i_q> / <w> = tau_c sign(w) + B w. Over whole turns, the detent energy and the kinetic energy at the end are the values at the start: only the friction does work.
	const double kt = _kt_d(psi);
	static double tq[DYN_SEG_MAX];
	for (size_t i = 0; i < n; ++i)
		tq[i] = kt * iqf[i];
	double tau_c = 0, b = 0, rmsf = 0;
	const bool okf = _lsq2(sg, wm, tq, n, &tau_c, &b, &rmsf);
	info_println("motor dyn: speed: friction from the measured current: tau_c %.3f mN m, B %.4f mN m s (%.4f mN m per rev/s), rms %.3f mN m%s. The current sense error at speed is in these values (the coast test gives the mechanical values)",
		1e3 * tau_c, 1e3 * b, 2e3 * M_PI * b, 1e3 * rmsf, okf ? "" : " (singular)");
	const bool det_ok = _detent_from_speed(kt, n, sidx);
	if (_c.id_ref != 0.0f) {
		info_println("motor dyn: speed: i_d %.3f A (test setting): no parameters set", _c.id_ref);
	}
	else if (!_c.hot) {
		_p.psi = (float)psi;
		if (okd) {
			double th = (double)_p.theta0 + eps0 / (2.0 * M_PI);
			th -= floor(th);
			_p.theta0 = (float)th;
			if ((t_d > 0.0) && (t_d < 1e-3))
				_p.t_adv = (float)t_d;
		}
		if (okf) {
			_p.tau_ci = (float)tau_c;
			_p.b_i = (float)b;
		}
		if (det_ok)
			info_println("motor dyn: speed: parameters set: detent from the speed levels (the feedforward of the next tests, the coast fit and the FOC servo)");
		_res.psi_cold = (float)psi;
		_res.psi_cold_valid = true;
		_res.cold_n = 0;
		for (size_t i = 0; i < n; ++i) {
			_res.cold_w[i] = (float)wm[i];
			_res.cold_psi[i] = (float)((yq[i] - r_fit * iq[i]) / we[i]);
			_res.cold_n += 1u;
		}
		info_println("motor dyn: speed: parameters set: psi_m %.4f mWb, theta0 %.2f deg el., t_adv %.1f us, current friction tau_ci %.3f mN m, B_i %.4f mN m s",
			1e3 * _p.psi, 360.0 * _p.theta0, 1e6 * _p.t_adv, 1e3 * _p.tau_ci, 1e3 * _p.b_i);
	}
	else if (_res.psi_cold_valid && _res.heat_valid && (_res.dt_end > 0.5f)) {
		// the winding cools in this test: temperature rise of each segment dT = dT_end exp(-t / tau) (tau from the heat fit, the small power of this test not included)
		// psi of each segment, then psi_s = psi_c,s (1 - alpha dT), weight w_e^2. psi_c,s: the cold segment at the same speed (else the cold fit value)
		const double pc_fit = (double)_res.psi_cold;
		const double tau = (double)_res.heat_tau;
		if (!(tau > 0.0))
			warn_println("motor dyn: hot: no thermal time constant from the heat fit: the temperature rise is the value at the heat end for all segments (alpha_psi too small)");
		double sn = 0, sd = 0, dtm = 0, wsum = 0;
		for (size_t i = 0; i < n; ++i) {
			const double dti = (double)_res.dt_end * ((tau > 0.0) ? exp(-tmid[i] / tau) : 1.0);
			const double psi_i = (yq[i] - r_fit * iq[i]) / we[i];
			const double w2 = we[i] * we[i];
			double pc = pc_fit;
			bool pair = false;
			for (uint32_t c = 0; c < _res.cold_n; ++c) {
				if (fabs((double)_res.cold_w[c] - wm[i]) < fmax(0.05 * 2.0 * M_PI, 0.05 * fabs(wm[i]))) {
					pc = (double)_res.cold_psi[c];
					pair = true;
				}
			}
			info_println("motor dyn: hot: segment at %.1f s: w %+.2f rev/s, psi_m %.4f mWb, cold %.4f mWb%s, ratio %.4f, temperature rise %.1f K", tmid[i], wm[i] / (2.0 * M_PI), 1e3 * psi_i,
				1e3 * pc, pair ? "" : " (fit value, no cold segment)", psi_i / pc, dti);
			sn += w2 * (pc - psi_i) * pc * dti;
			sd += w2 * pc * pc * dti * dti;
			dtm += w2 * dti;
			wsum += w2;
		}
		const double alpha = (sd > 0.0) ? sn / sd : 0.0;
		dtm /= wsum;
		info_println("motor dyn: hot: psi_m %.4f mWb, cold %.4f mWb, ratio %.4f, mean temperature rise %.1f K (%.1f K at the heat end): alpha_psi %.5f 1/K (rotor at the winding temperature)",
			1e3 * psi, 1e3 * pc_fit, psi / pc_fit, dtm, (double)_res.dt_end, alpha);
	}
	else
		info_println("motor dyn: hot: psi_m %.4f mWb (no cold value or no heating result: no alpha_psi)", 1e3 * psi);
	return true;
}

// INL (counts) at a raw reading, core 0
static double _inl_d(uint32_t raw14) {
	const double ph = 2.0 * M_PI * (double)raw14 / (double)DYN_CPT;
	return _p.inl[0] * cos(ph) + _p.inl[1] * sin(ph) + _p.inl[2] * cos(2.0 * ph) + _p.inl[3] * sin(2.0 * ph) + _p.inl[4] * cos(4.0 * ph) + _p.inl[5] * sin(4.0 * ph);
}

// mean speed (rad/s) of the tail of a segment from the encoder readings
static double _tail_speed(const dyn_seg_acc_t* a) {
	const double d = (double)(a->ta_ang1 - a->ta_ang0) - (_inl_d(a->ta_raw1) - _inl_d(a->ta_raw0));
	return d * 2.0 * M_PI / (double)DYN_CPT / ((double)(a->ta_k1 - a->ta_k0) * (double)DYN_DT);
}

static bool _eval_ramps(void) {
	const double dt = 1.0 / (double)SMOL_SERVO_LOOP_FREQ_HZ;
	const double kt = _kt_d((double)_p.psi);
	double num_up = 0, den_up = 0, num_dn = 0, den_dn = 0;
	static double js[DYN_SEG_MAX];
	size_t nj = 0;
	for (uint32_t s = 1; s < _c.nseg; ++s) {
		const dyn_seg_acc_t* a = &_acc[s];
		const dyn_seg_acc_t* b = &_acc[s - 1u];
		if (!_seg[s].j_use || !a->ta1 || !b->ta1)
			continue;
		const double dw = _tail_speed(a) - _tail_speed(b);
		// weighted integral: the up part of the last segment and this segment (see dyn_seg_acc_t)
		const double torque_int = kt * ((double)b->iq_up + (double)a->iq_all) * dt;
		// the friction from the measured current (2b): the current sense error at speed then cancels
		const double fric_int = ((double)_p.tau_ci * ((double)b->sgn_up + (double)a->sgn_all) + (double)_p.b_i * ((double)b->w_up + (double)a->w_all)) * dt;
		const double net = torque_int - fric_int;
		if (fabs(dw) < 1.0)
			continue;
		js[nj++] = net / dw;
		if (dw > 0) {
			num_up += net;
			den_up += dw;
		}
		else {
			num_dn += net;
			den_dn += dw;
		}
	}
	if ((nj < 4) || (den_up <= 0.0) || (den_dn >= 0.0)) {
		err_println("motor dyn: ramps: only %u usable ramps", (unsigned)nj);
		return false;
	}
	double m = 0, sq = 0;
	for (size_t i = 0; i < nj; ++i)
		m += js[i];
	m /= nj;
	for (size_t i = 0; i < nj; ++i)
		sq += (js[i] - m) * (js[i] - m);
	const double sd = sqrt(sq / (nj - 1));
	{
		// the single values, g cm^2
		char line[400];
		size_t k = 0;
		for (size_t i = 0; (i < nj) && (k + 8 < sizeof(line)); ++i)
			k += (size_t)snprintf(line + k, sizeof(line) - k, " %.0f", 1e7 * js[i]);
		info_println("motor dyn: ramps: J of each ramp (g cm^2):%s. %" PRIu32 " loops at the voltage limit", line, _d.sat);
	}
	const double j_up = num_up / den_up, j_dn = num_dn / den_dn;
	const double j = (num_up - num_dn) / (den_up - den_dn);
	info_println("motor dyn: ramps: J %.4g kg m^2 (%.2f g cm^2), up %.2f, down %.2f g cm^2, %u ramps, sd of one ramp %.2f g cm^2 (sd of the mean %.2f), k_t %.4f N m/A",
		j, 1e7 * j, 1e7 * j_up, 1e7 * j_dn, (unsigned)nj, 1e7 * sd, 1e7 * sd / sqrt((double)nj), kt);
	info_println("motor dyn: ramps: (up - down) / 2 %.2f g cm^2: friction error or a speed-dependent torque", 0.5e7 * (j_up - j_dn));
	_p.j = (float)j;
	info_println("motor dyn: ramps: parameter set: J %.4g kg m^2", (double)_p.j);
	return true;
}

/**
 * Coast model: J theta'' = -s_det k_t y_det(theta) - tau_c sgn - B omega. The detent y_det is from 2a, s_det is a scale factor. RK4 with the loop period from the sample i0 on.
 * p: theta offset (rad), omega at i0 (rad/s), tau_c (N m), B (N m s), s_det, J (kg m^2).
 * s_det: the open-loop spin (2a) gives the detent with a small error (42BLF01 sim: +2.5 % at 0.2 rev/s, probably the inertial torque of the rotor oscillation).
 * When the detent torque is larger than the friction and the coast is short, this error gives a large error of tau_c and B (sim: tau_c 0.45 instead of 1.0 mN m). Thus the fit has s_det free.
 */
typedef struct {
	double th_abs0;
	double sgn;
	double kt;
	uint32_t np;
	float det_h;
	// detent phase shift (rad of the h phi frame, the 2h terms shift by twice this value): the phase check
	float det_off;
} coast_model_t;

static inline float _coast_acc(const coast_model_t* m, const double* p, float th, float w) {
	float tq = -(float)m->sgn * (float)p[2] - (float)p[3] * w;
	if (_res.spin_valid) {
		const float ph = (float)m->np * ((float)m->th_abs0 + th) - _res.det_th0;
		const float s4 = sinf(m->det_h * ph + m->det_off), c4 = cosf(m->det_h * ph + m->det_off);
		const float s8 = 2.0f * s4 * c4, c8 = c4 * c4 - s4 * s4;
		const float y = _res.det_a[0] * s4 + _res.det_b[0] * c4 + _res.det_a[1] * s8 + _res.det_b[1] * c8;
		tq -= (float)m->kt * (float)p[4] * y;
	}
	return tq / (float)p[5];
}

// one RK4 step of the coast model (h = loop period)
static inline void _coast_rk4(const coast_model_t* m, const double* p, float* x, float* w) {
	const float h = DYN_DT;
	const float x0 = *x, w0 = *w;
	const float k1x = w0, k1w = _coast_acc(m, p, x0, w0);
	const float k2x = w0 + 0.5f * h * k1w, k2w = _coast_acc(m, p, x0 + 0.5f * h * k1x, w0 + 0.5f * h * k1w);
	const float k3x = w0 + 0.5f * h * k2w, k3w = _coast_acc(m, p, x0 + 0.5f * h * k2x, w0 + 0.5f * h * k2w);
	const float k4x = w0 + h * k3w, k4w = _coast_acc(m, p, x0 + h * k3x, w0 + h * k3w);
	*x = x0 + h / 6.0f * (k1x + 2.0f * k2x + 2.0f * k3x + k4x);
	*w = w0 + h / 6.0f * (k1w + 2.0f * k2w + 2.0f * k3w + k4w);
}

// solves A x = b (n <= 6) with Gaussian elimination and partial pivoting. Returns false if singular.
static bool _solve(double a[6][6], double* b, int n) {
	for (int c = 0; c < n; ++c) {
		int piv = c;
		for (int r = c + 1; r < n; ++r)
			if (fabs(a[r][c]) > fabs(a[piv][c]))
				piv = r;
		if (!(fabs(a[piv][c]) > 1e-300))
			return false;
		if (piv != c) {
			for (int k = 0; k < n; ++k) {
				const double tmp = a[c][k];
				a[c][k] = a[piv][k];
				a[piv][k] = tmp;
			}
			const double tb = b[c];
			b[c] = b[piv];
			b[piv] = tb;
		}
		for (int r = c + 1; r < n; ++r) {
			const double f = a[r][c] / a[c][c];
			for (int k = c; k < n; ++k)
				a[r][k] -= f * a[c][k];
			b[r] -= f * b[c];
		}
	}
	for (int c = n - 1; c >= 0; --c) {
		double v = b[c];
		for (int k = c + 1; k < n; ++k)
			v -= a[c][k] * b[k];
		b[c] = v / a[c][c];
	}
	return true;
}

// coast sample i as an angle (rad, relative to the first coast sample), or DYN_COAST_INVALID
static inline float _coast_rad(uint32_t i) {
	const float c = _coast[i];
	return (c == DYN_COAST_INVALID) ? DYN_COAST_INVALID : c * (DYN_TWO_PI / (float)DYN_CPT);
}

// sum of the squared residuals of the coast model (rad^2), samples i0..i1-1
static double _coast_cost(const coast_model_t* m, uint32_t i0, uint32_t i1, const double* p) {
	float x = _coast_rad(i0) + (float)p[0];
	float w = (float)p[1];
	double ss = 0;
	for (uint32_t i = i0; i < i1; ++i) {
		const float d = _coast_rad(i);
		if (d != DYN_COAST_INVALID) {
			const double r = (double)d - (double)x;
			ss += r * r;
		}
		_coast_rk4(m, p, &x, &w);
	}
	return ss;
}

/**
 * Gauss-Newton fit of the coast model to the angle samples i0..i1-1. p: theta offset (rad), omega at i0 (rad/s), tau_c (N m), B (N m s), s_det, J (kg m^2).
 * nfit: the first nfit parameters are free. 4: s_det and J fixed, 5: J fixed, 6: all free.
 * The base model and the nfit models with one changed parameter run together (numerical Jacobian without column buffers). Returns the rms residual (rad), or a negative value. sd: standard deviations (white residuals assumed).
 */
static double _coast_fit(const coast_model_t* m, uint32_t i0, uint32_t i1, double* p, int nfit, double* sd) {
	const float th0 = _coast_rad(i0);
	static const double rel_step[6] = {1e-5, 1e-4, 1e-3, 1e-3, 1e-3, 1e-3};
	static const double min_step[6] = {1e-5, 1e-3, 1e-6, 1e-7, 1e-3, 1e-9};
	double rms = -1.0;
	for (int it = 0; it < 12; ++it) {
		double q[7][6];
		double dp[6];
		float x[7], w[7];
		for (int k = 0; k <= nfit; ++k) {
			for (int j = 0; j < 6; ++j)
				q[k][j] = p[j];
			if (k > 0) {
				dp[k - 1] = fmax(rel_step[k - 1] * fabs(p[k - 1]), min_step[k - 1]);
				q[k][k - 1] += dp[k - 1];
			}
			x[k] = th0 + (float)q[k][0];
			w[k] = (float)q[k][1];
		}
		double ata[6][6] = {{0}};
		double atr[6] = {0};
		double ss = 0;
		uint32_t nv = 0;
		for (uint32_t i = i0; i < i1; ++i) {
			const float d = _coast_rad(i);
			if (d != DYN_COAST_INVALID) {
				const double r = (double)d - (double)x[0];
				double col[6];
				for (int k = 0; k < nfit; ++k)
					col[k] = ((double)x[k + 1] - (double)x[0]) / dp[k];
				ss += r * r;
				nv += 1u;
				for (int a = 0; a < nfit; ++a) {
					atr[a] += col[a] * r;
					for (int b = a; b < nfit; ++b)
						ata[a][b] += col[a] * col[b];
				}
			}
			for (int k = 0; k <= nfit; ++k)
				_coast_rk4(m, q[k], &x[k], &w[k]);
		}
		for (int a = 0; a < nfit; ++a)
			for (int b = 0; b < a; ++b)
				ata[a][b] = ata[b][a];
		rms = (nv > 0u) ? sqrt(ss / nv) : -1.0;
		// static: the core 0 stack is 4 KB (core 0 only, not reentrant)
		static double cov[6][6];
		memcpy(cov, ata, sizeof(cov));
		if (!_solve(ata, atr, nfit))
			return -1.0;
		// step control: halve the step while the cost increases
		double step = 1.0;
		double pn[6];
		for (int h = 0; h < 10; ++h) {
			for (int k = 0; k < 6; ++k)
				pn[k] = p[k] + ((k < nfit) ? step * atr[k] : 0.0);
			if (_coast_cost(m, i0, i1, pn) <= ss)
				break;
			step *= 0.5;
		}
		double maxrel = 0;
		for (int k = 0; k < nfit; ++k) {
			p[k] = pn[k];
			maxrel = fmax(maxrel, fabs(step * atr[k]) / dp[k]);
		}
		const bool last = (it == 11) || (maxrel < 1e-2);
		if (sd && last) {
			const double s2 = (nv > (uint32_t)nfit) ? ss / (double)(nv - (uint32_t)nfit) : 0.0;
			for (int k = 0; k < nfit; ++k) {
				double e[6] = {0};
				static double c2[6][6];
				memcpy(c2, cov, sizeof(c2));
				e[k] = 1.0;
				sd[k] = _solve(c2, e, nfit) ? sqrt(fmax(e[k], 0.0) * s2) : 0.0;
			}
		}
		if (last)
			break;
	}
	return rms;
}

static bool _eval_coast(void) {
	const double k_rad = 2.0 * M_PI / (double)DYN_CPT;
	const uint32_t n = _d.coast_n;
	uint32_t nbad = 0;
	for (uint32_t i = 0; i < n; ++i)
		nbad += (_coast[i] == DYN_COAST_INVALID) ? 1u : 0u;
	// start after the output latency (approx. 2 loops), speed at the start from 20 samples
	const uint32_t i0 = 5u, nw = 20u;
	if ((n < i0 + 3u * nw) || (_coast_rad(i0) == DYN_COAST_INVALID) || (_coast_rad(i0 + nw) == DYN_COAST_INVALID)) {
		err_println("motor dyn: coast: %" PRIu32 " samples, %" PRIu32 " not valid: not sufficient", n, nbad);
		return false;
	}
	const double w0 = ((double)_coast_rad(i0 + nw) - (double)_coast_rad(i0)) / (nw * (double)DYN_DT);
	{
		const double w_cmd = 2.0 * M_PI * (double)_seg[0].w;
		const dyn_seg_acc_t* lv = &_acc[0];
		const double w_tail = (lv->n_tail > 0u) ? lv->w_tail / lv->n_tail : 0.0;
		if (fabs(w0 - w_cmd) > 0.2 * fabs(w_cmd)) {
			warn_println("motor dyn: coast: start speed %.3f rev/s, command %.3f rev/s, filter speed before the coast %.3f rev/s. First samples (counts):", w0 / (2.0 * M_PI), w_cmd / (2.0 * M_PI), w_tail / (2.0 * M_PI));
			for (uint32_t i = 0; (i < 60u) && (i < n); i += 2u)
				warn_println("motor dyn: coast %2" PRIu32 " %.2f %.2f", i, _coast[i], (i + 1u < n) ? _coast[i + 1u] : 0.0f);
		}
	}
	// end: the local speed is below 30 % of the start speed (the detent then traps the rotor)
	uint32_t i1 = i0 + nw;
	while (i1 + nw < n) {
		const float a = _coast_rad(i1), b = _coast_rad(i1 + nw);
		if ((a != DYN_COAST_INVALID) && (b != DYN_COAST_INVALID)) {
			const double wl = ((double)b - (double)a) / (nw * (double)DYN_DT);
			if (wl * w0 < 0.3 * w0 * w0)
				break;
		}
		i1 += 1u;
	}
	// a high drag torque (friction, iron loss) stops the rotor in a few ms: then B is not well determined (see the sd), tau_c is (with J fixed)
	if (i1 - i0 < 2u * nw) {
		err_println("motor dyn: coast: only %" PRIu32 " samples above 30 %% of the start speed %.2f rev/s", i1 - i0, w0 / (2.0 * M_PI));
		return false;
	}
	if (i1 - i0 < 3u * nw)
		warn_println("motor dyn: coast: only %" PRIu32 " samples above 30 %% of the start speed %.2f rev/s (high drag torque): B is not well determined", i1 - i0, w0 / (2.0 * M_PI));
	coast_model_t m = {
		.th_abs0 = ((double)_d.coast_raw0 - (double)_d.coast_inl0) * k_rad,
		.sgn = (w0 >= 0.0) ? 1.0 : -1.0,
		.kt = _kt_d((double)_p.psi),
		.np = _p.np,
		.det_h = (float)_res.det_h,
		.det_off = 0.0f,
	};
	double p[6] = {0.0, w0, (double)_p.tau_ci, (double)_p.b_i, 1.0, (double)_p.j};
	double sd[6] = {0};
	// s_det free if there is a detent from 2a (else its column is zero)
	const int nfc = _res.spin_valid ? 5 : 4;
	const double rms = _coast_fit(&m, i0, i1, p, nfc, sd);
	if (rms < 0.0) {
		err_println("motor dyn: coast: fit failed");
		return false;
	}
	const double t_fit = (double)(i1 - i0) * (double)DYN_DT;
	info_println("motor dyn: coast: start %.3f rev/s, %.1f ms to 30 %% (%" PRIu32 " samples, %" PRIu32 " not valid), %.3f turns: tau_c %.3f +- %.3f mN m, B %.4f +- %.4f mN m s, detent scale %.4f +- %.4f%s, rms %.2f counts (J %.4g fixed)",
		p[1] / (2.0 * M_PI), 1e3 * t_fit, i1 - i0, nbad, ((double)_coast_rad(i1) - (double)_coast_rad(i0)) / (2.0 * M_PI), 1e3 * p[2], 1e3 * sd[2], 1e3 * p[3], 1e3 * sd[3],
		p[4], sd[4], (nfc == 5) ? "" : " (no detent)", rms / k_rad, p[5]);
	if (nfc == 5) {
		// the coast gives the torques divided by J only. The detent relative to the friction does not need J or k_t: with the Coulomb friction current of 2b (tau_ci from the measured current),
		// the detent in current units = s_det |y_det| tau_ci / tau_c. Not B: B_i of 2b is from 2.5 rev/s and less (sim 42BLF01: -5 % at 15 rev/s with B).
		const double wm = ((double)_coast_rad(i1) - (double)_coast_rad(i0)) / t_fit;
		const double ya = hypot((double)_res.det_a[0], (double)_res.det_b[0]);
		const double fr_c = (double)_p.tau_ci, fr_p = p[2];
		if (fr_p > 0.0)
			info_println("motor dyn: coast: detent h %u from the coast and the 2b friction current: %.2f mA (model %.2f mA x s_det %.4f x tau_ci / tau_c %.4f, mean speed %.2f rev/s); J that agrees with the 2b friction: %.4g kg m^2",
				(unsigned)_res.det_h, 1e3 * p[4] * ya * fr_c / fr_p, 1e3 * ya, p[4], fr_c / fr_p, fabs(wm) / (2.0 * M_PI), p[5] * fr_c / fr_p);
		// detent phase: fits with the detent shifted by -5 and +5 deg (h phi frame), parabola through the 3 rms values
		double rr[3] = {rms, 0.0, 0.0};
		const float offs[2] = {-5.0f, 5.0f};
		bool okp = true;
		for (int k = 0; k < 2; ++k) {
			coast_model_t mk = m;
			mk.det_off = offs[k] * (float)(M_PI / 180.0);
			double q[6] = {p[0], p[1], p[2], p[3], p[4], p[5]};
			rr[k + 1] = _coast_fit(&mk, i0, i1, q, 5, NULL);
			okp = okp && (rr[k + 1] >= 0.0);
		}
		if (okp) {
			// rms^2 at -5, 0, +5 deg
			const double a = rr[1] * rr[1], b = rr[0] * rr[0], c = rr[2] * rr[2];
			const double den = a - 2.0 * b + c;
			const double best = (den > 0.0) ? 5.0 * 0.5 * (a - c) / den : 0.0;
			info_println("motor dyn: coast: detent phase check: rms %.2f / %.2f / %.2f counts at -5 / 0 / +5 deg: best shift %+.1f deg (h phi frame)%s",
				rr[1] / k_rad, rr[0] / k_rad, rr[2] / k_rad, best, (den > 0.0) ? "" : " (no minimum)");
		}
	}
	// use the result only if the fit determines it: sd(tau_c) <= 20 % of tau_c, and B not clearly negative
	if (!((p[2] > 0.0) && (sd[2] <= 0.2 * p[2]) && (p[3] > -2.0 * sd[3]))) {
		warn_println("motor dyn: coast: tau_c %.3f +- %.3f mN m, B %.4f +- %.4f mN m s not determined: not used (the rotor stops too fast, high drag torque?)",
			1e3 * p[2], 1e3 * sd[2], 1e3 * p[3], 1e3 * sd[3]);
		return true;
	}
	const int dir = (w0 >= 0.0) ? 0 : 1;
	_res.coast_tau[dir] += p[2];
	_res.coast_b[dir] += p[3];
	_res.coast_nd[dir] += 1u;
	_res.coast_n += 1u;
	// mean of the 2 direction means (a direction without a coast is left out)
	double tau = 0, bb = 0, nd = 0;
	for (int d = 0; d < 2; ++d) {
		if (_res.coast_nd[d] == 0u)
			continue;
		tau += _res.coast_tau[d] / _res.coast_nd[d];
		bb += _res.coast_b[d] / _res.coast_nd[d];
		nd += 1.0;
	}
	_p.tau_c = (float)(tau / nd);
	_p.b = (float)(bb / nd);
	const uint32_t nf = _res.coast_nd[0], nb = _res.coast_nd[1];
	info_println("motor dyn: coast: %" PRIu32 " forward, %" PRIu32 " back: tau_c %.3f mN m (forward %.3f, back %.3f), B %.4f mN m s (forward %.4f, back %.4f): parameters set",
		nf, nb, 1e3 * _p.tau_c, nf ? 1e3 * _res.coast_tau[0] / nf : 0.0, nb ? 1e3 * _res.coast_tau[1] / nb : 0.0,
		1e3 * _p.b, nf ? 1e3 * _res.coast_b[0] / nf : 0.0, nb ? 1e3 * _res.coast_b[1] / nb : 0.0);
	return true;
}

static bool _eval_heat(void) {
	_heat_poll();
	if (_hl_n < 5u) {
		err_println("motor dyn: heat: only %" PRIu32 " windows", _hl_n);
		return false;
	}
	double pm = 0, i2m = 0;
	for (uint32_t i = 0; i < _hl_n; ++i) {
		pm += _hl_p[i];
		i2m += _hl_i2[i];
	}
	pm /= _hl_n;
	i2m /= _hl_n;
	// R(t) = R0 + A (1 - exp(-t / tau)): grid over tau, linear least squares for R0, A
	double best_ss = 1e300, best_tau = 0, best_r0 = 0, best_a = 0;
	const double t_end = _hl_tm[_hl_n - 1u];
	for (int g = 0; g <= 80; ++g) {
		const double tau = 2.0 * pow(10.0, g * 0.05);
		double x1[DYN_HEAT_LOG > 1 ? 1 : 1];
		(void)x1;
		double a00 = 0, a01 = 0, a11 = 0, b0 = 0, b1 = 0;
		for (uint32_t i = 0; i < _hl_n; ++i) {
			const double xe = 1.0 - exp(-(double)_hl_tm[i] / tau);
			a00 += 1.0;
			a01 += xe;
			a11 += xe * xe;
			b0 += _hl_r[i];
			b1 += xe * _hl_r[i];
		}
		const double det = a00 * a11 - a01 * a01;
		if (!(det > 0.0))
			continue;
		const double r0 = (a11 * b0 - a01 * b1) / det;
		const double a = (a00 * b1 - a01 * b0) / det;
		double ss = 0;
		for (uint32_t i = 0; i < _hl_n; ++i) {
			const double e = _hl_r[i] - r0 - a * (1.0 - exp(-(double)_hl_tm[i] / tau));
			ss += e * e;
		}
		if (ss < best_ss) {
			best_ss = ss;
			best_tau = tau;
			best_r0 = r0;
			best_a = a;
		}
	}
	const double r_end = _hl_r[_hl_n - 1u];
	// R = dU / dI of 2 levels with the same sign: the dead-time voltage cancels (no R_dt). The FET, shunt and trace resistance stays in R0 (small, not removed).
	const double r_cu0 = best_r0;
	const double k_t = DYN_ALPHA_CU * r_cu0;
	const double dt_end = (best_r0 + best_a * (1.0 - exp(-t_end / best_tau)) - best_r0) / k_t;
	const double dt_inf = best_a / k_t;
	const double p_cu = r_cu0 * (1.0 + DYN_ALPHA_CU * 0.5 * dt_end) * i2m;
	info_println("motor dyn: heat: %" PRIu32 " windows (%" PRIu32 " lost), %.0f s, R start %.4f Ohm, end %.4f Ohm (ratio %.4f), power into the motor %.3f W, i rms %.3f A",
		_hl_n, _hl_lost, t_end, best_r0, r_end, r_end / best_r0, pm, sqrt(i2m));
	info_println("motor dyn: heat: fit R0 %.4f Ohm, A %.4f Ohm, tau %.1f s, rms %.2f mOhm, alpha_Cu %.5f 1/K (R0 is all copper)",
		best_r0, best_a, best_tau, 1e3 * sqrt(best_ss / _hl_n), DYN_ALPHA_CU);
	const bool tau_ok = (best_tau > 2.5) && (best_tau < 3.0 * t_end);
	if (tau_ok && (p_cu > 0.0) && (dt_inf > 0.0)) {
		const double r_th = dt_inf / p_cu;
		info_println("motor dyn: heat: winding temperature rise %.1f K at the end, %.1f K final, copper power %.3f W: R_th %.2f K/W, C_th %.2f J/K",
			dt_end, dt_inf, p_cu, r_th, best_tau / r_th);
	}
	else
		info_println("motor dyn: heat: temperature rise %.1f K at the end. tau %.0f s is not determined (the run is too short or the change too small): no R_th, C_th", dt_end, best_tau);
	{
		// mean and sd of the window values, and the rotor motion
		double m = 0, q = 0;
		for (uint32_t i = 0; i < _hl_n; ++i)
			m += _hl_r[i];
		m /= _hl_n;
		for (uint32_t i = 0; i < _hl_n; ++i)
			q += ((double)_hl_r[i] - m) * ((double)_hl_r[i] - m);
		double km = 0, kq = 0;
		for (uint32_t i = 0; i < _hl_n; ++i)
			km += _hl_k[i];
		km /= _hl_n;
		for (uint32_t i = 0; i < _hl_n; ++i)
			kq += ((double)_hl_k[i] - km) * ((double)_hl_k[i] - km);
		info_println("motor dyn: heat: R of the windows: mean %.4f Ohm, sd %.4f Ohm (%" PRIu32 " windows), frame %.1f deg el. from the rotor d axis, rotor motion max %" PRIu32 " counts (%.2f deg el.)",
			m, sqrt(q / (_hl_n - 1u)), _hl_n, 360.0 * (double)_c.heat_off, _d.heat_dmax, 360.0 * (double)_p.np * (double)_d.heat_dmax / (double)DYN_CPT);
		// the EMF psi_m omega_e is on the rotor q axis: on the frame d axis it is psi_m omega_e sin(off)
		const double se = sin(2.0 * M_PI * (double)_c.heat_off);
		info_println("motor dyn: heat: d omega_e / dI %.3f rad/s per A (sd %.3f): EMF part psi_m sin(%.1f deg) times this value, R without it %.4f Ohm (psi_m %.2f mWb), %.4f Ohm (psi_m 9.4 mWb)",
			km, sqrt(kq / (_hl_n - 1u)), 360.0 * (double)_c.heat_off, m - se * (double)_p.psi * km, 1e3 * (double)_p.psi, m - se * 9.4e-3 * km);
	}
	if (_c.heat_test) {
		info_println("motor dyn: R test: no parameters set");
		return true;
	}
	_res.heat_valid = true;
	_res.r_hot = (float)r_end;
	_res.r0_heat = (float)best_r0;
	_res.dt_end = (float)dt_end;
	_res.heat_tau = tau_ok ? (float)best_tau : 0.0f;
	return true;
}

void smol_motor_dyn_evaluate(void) {
	__dmb();
	bool ok = false;
	if (_d.settle_timeout)
		err_println("motor dyn: the rotor did not stop in %.1f s (settle phase, encoder angle not within %.0f counts for %u loops): test stopped", (float)_d.settle_end / DYN_FLOOP, (double)DYN_STILL_COUNTS, DYN_SETTLE_LOOPS);
	else if (_d.settle_end > DYN_SETTLE_LOOPS + 200u)
		info_println("motor dyn: settle phase %.0f ms (the rotor moved at the start)", 1e3f * (float)_d.settle_end / DYN_FLOOP);
	dbg_println("motor dyn: settle %" PRIu32 " loops, current baseline A %.2f B %.2f C %.2f mA", _d.settle_end, 1e3f * _d.base[0], 1e3f * _d.base[1], 1e3f * _d.base[2]);
	if (_d.settle_timeout) {
	}
	else if (_d.aborted) {
		err_println("motor dyn: abort in loop %" PRIu32 ": terminal %c %.3f A (limit %.2f A)", _d.n, _tn[_d.abort_phase], _d.abort_a, _k.abort_a);
	}
	else if (_c.mode == DYN_SPIN)
		ok = _eval_spin();
	else if (_c.mode == DYN_RUN)
		ok = _c.coast ? _eval_coast() : (_c.ramps ? _eval_ramps() : _eval_speed());
	else
		ok = _eval_heat();
	if (_seq.active)
		_seq.have_result = ok;
}

static int _start_stage(dyn_stage_t st) {
	_cur_stage = st;
	_seq.seen_running = false;
	_seq.have_result = false;
	int r = -1;
	switch (st) {
		case ST_SPIN: r = _prepare_spin(_seq.spin_i, _seq.spin_w, _seq.spin_turns); break;
		case ST_SPEED: r = _prepare_speed(false); break;
		case ST_RAMPS: r = _prepare_ramps(); break;
		case ST_HEAT: r = _prepare_heat(_seq.heat_s, _seq.heat_i1, _seq.heat_i2, 0.0f, false); break;
		case ST_RFIX: r = _prepare_heat(_seq.rfix_s, _seq.rfix_i1, _seq.rfix_i2, _seq.rfix_deg, true); break;
		case ST_SPEED_HOT: r = _prepare_speed(true); break;
		case ST_COAST_F: r = _prepare_coast(_seq.coast_w); break;
		case ST_COAST_B: r = _prepare_coast(-_seq.coast_w); break;  // -0.0f: backward at the EMF speed limit
	}
	if (r != 0)
		return r;
	return _start();
}

static int _seq_start(const dyn_stage_t* list, uint32_t n) {
	if (_seq.active) {
		warn_println("motor dyn: a sequence runs");
		return -1;
	}
	if (smol_motor_id_sequence_active() || (smol_servo_loop_state() != SMOL_LOOP_OFF)) {
		warn_println("motor dyn: the loop is not OFF, or a motor id sequence runs");
		return -1;
	}
	for (uint32_t i = 0; i < n; ++i)
		_seq.list[i] = list[i];
	_seq.n = n;
	_seq.idx = 0;
	_res.coast_n = 0;
	for (int d = 0; d < 2; ++d) {
		_res.coast_tau[d] = 0.0;
		_res.coast_b[d] = 0.0;
		_res.coast_nd[d] = 0;
	}
	_seq.active = true;
	if (_start_stage(list[0]) != 0) {
		_seq.active = false;
		return -1;
	}
	return 0;
}

void smol_motor_dyn_cancel(void) {
	if (_seq.active) {
		_seq.active = false;
		warn_println("motor dyn: sequence cancelled in %s", _stage_names[_cur_stage]);
	}
}

bool smol_motor_dyn_sequence_active(void) {
	return _seq.active;
}

void smol_motor_dyn_core0_run(void) {
	if (!_seq.active)
		return;
	if ((_c.mode == DYN_HEAT) && (smol_servo_loop_state() == SMOL_LOOP_MOTOR_ID))
		_heat_poll();
	const smol_loop_state_t st = smol_servo_loop_state();
	if ((st == SMOL_LOOP_MOTOR_ID) || (st == SMOL_LOOP_MOTOR_ID_DONE)) {
		_seq.seen_running = true;
		return;
	}
	if (st == SMOL_LOOP_FAULT) {
		smol_motor_dyn_cancel();
		return;
	}
	if (!_seq.seen_running || (st != SMOL_LOOP_OFF))
		return;
	if (!_seq.have_result) {
		smol_motor_dyn_cancel();
		return;
	}
	_seq.idx += 1u;
	if (_seq.idx >= _seq.n) {
		_seq.active = false;
		info_println("motor dyn: sequence done");
		return;
	}
	if (_start_stage(_seq.list[_seq.idx]) != 0)
		smol_motor_dyn_cancel();
}

int smol_motor_dyn_get_param(smol_motor_param_t* m, bool* psi_measured) {
	if (!_res.theta0_valid)
		return -1;
	m->phases = _p.phases;
	m->shared = _p.shared;
	m->seq = _p.seq;
	m->np = _p.np;
	m->r = _p.r;
	m->l = _p.l;
	m->psi = _p.psi;
	m->theta0 = _p.theta0;
	for (int i = 0; i < SMOL_INL_N; ++i)
		m->inl[i] = _p.inl[i];
	m->t_adv = _p.t_adv;
	m->tau_ci = _p.tau_ci;
	m->b_i = _p.b_i;
	m->j = _p.j;
	m->det_valid = _res.spin_valid;
	for (int h = 0; h < 2; ++h) {
		m->det_a[h] = _res.det_a[h];
		m->det_b[h] = _res.det_b[h];
		m->rip_a[h] = _res.rip_a[h];
		m->rip_b[h] = _res.rip_b[h];
	}
	m->det_th0 = _res.det_th0;
	m->det_h = _res.det_h;
	*psi_measured = _res.psi_cold_valid;
	return 0;
}

static void _print_param(void) {
	info_println("motor dyn: parameters: %s (phases %" PRIu32 ", seq %" PRIu32 ", shared %c), np %" PRIu32 ", R %.3f Ohm (R_dt %.3f), L %.3f mH, psi_m %.4f mWb (k_t %.4f N m/A), theta0 %.2f deg el., t_adv %.1f us, det_h %" PRIu32,
		_motor_str(), _p.phases, _p.seq, _tn[_p.shared % 3u], _p.np, _p.r, _p.r_dt, 1e3f * _p.l, 1e3f * _p.psi, (float)_kt_d((double)_p.psi), 360.0f * _p.theta0, 1e6f * _p.t_adv, _p.det_h);
	info_println("motor dyn: parameters: INL %.2f %.2f %.2f %.2f %.2f %.2f counts, tau_c %.3f mN m, B %.4f mN m s (coast), tau_ci %.3f mN m, B_i %.4f mN m s (current), J %.4g kg m^2, i_max %.2f A, f_i %.0f Hz, f_w %.0f Hz, id_run %.3f A",
		_p.inl[0], _p.inl[1], _p.inl[2], _p.inl[3], _p.inl[4], _p.inl[5], 1e3f * _p.tau_c, 1e3f * _p.b, 1e3f * _p.tau_ci, 1e3f * _p.b_i, _p.j, _p.i_max, _p.f_i, _p.f_w, _p.id_run);
}

// up to n numbers into v (the missing ones keep their value). Returns -1 on a syntax error.
static int _args_f(const char* args, double* v, int n) {
	const char* p = args;
	for (int i = 0; i < n; ++i) {
		while (*p == ' ')
			++p;
		if (!*p)
			return i;
		char* end = NULL;
		v[i] = strtod(p, &end);
		if (end == p)
			return -1;
		p = end;
	}
	return n;
}

static int _set_param(const char* args) {
	char name[16];
	size_t k = 0;
	const char* p = args;
	while (*p == ' ')
		++p;
	while (*p && (*p != ' ') && (k + 1 < sizeof(name)))
		name[k++] = *p++;
	name[k] = 0;
	double v = 0;
	if ((k == 0) || (_args_f(p, &v, 1) != 1))
		return -1;
	if (smol_servo_loop_state() == SMOL_LOOP_MOTOR_ID)
		return -1;
	if (!strcmp(name, "phases")) {
		// also the default detent harmonic of the motor type
		_p.phases = (uint32_t)v;
		_p.det_h = (_p.phases == 3u) ? 6u : 4u;
	}
	else if (!strcmp(name, "seq")) _p.seq = (v != 0.0) ? 1u : 0u;
	else if (!strcmp(name, "det_h")) _p.det_h = (uint32_t)v;
	else if (!strcmp(name, "shared")) _p.shared = (uint32_t)v;
	else if (!strcmp(name, "np")) _p.np = (uint32_t)v;
	else if (!strcmp(name, "r")) _p.r = (float)v;
	else if (!strcmp(name, "r_dt")) _p.r_dt = (float)v;
	else if (!strcmp(name, "l_mh")) _p.l = (float)(1e-3 * v);
	else if (!strcmp(name, "psi_mwb")) _p.psi = (float)(1e-3 * v);
	else if (!strcmp(name, "theta0_deg")) {
		_p.theta0 = (float)(v / 360.0 - floor(v / 360.0));
		_res.theta0_valid = true;
	}
	else if (!strcmp(name, "t_adv_us")) _p.t_adv = (float)(1e-6 * v);
	else if (!strcmp(name, "tau_c_mnm")) _p.tau_c = (float)(1e-3 * v);
	else if (!strcmp(name, "b_mnms")) _p.b = (float)(1e-3 * v);
	else if (!strcmp(name, "tau_ci_mnm")) _p.tau_ci = (float)(1e-3 * v);
	else if (!strcmp(name, "b_i_mnms")) _p.b_i = (float)(1e-3 * v);
	else if (!strcmp(name, "j_gcm2")) _p.j = (float)(1e-7 * v);
	else if (!strcmp(name, "i_max")) _p.i_max = (float)v;
	else if (!strcmp(name, "f_i")) _p.f_i = (float)v;
	else if (!strcmp(name, "f_w")) _p.f_w = (float)v;
	else if (!strcmp(name, "id_run_ma")) _p.id_run = (float)(1e-3 * v);
	else if (!strcmp(name, "inl")) {
		for (int i = 0; i < SMOL_INL_N; ++i)
			_p.inl[i] = 0.0f;
		(void)v;
	}
	else
		return -1;
	return 0;
}

bool smol_motor_dyn_command(const char* cmd, const char* args) {
	if (!strcmp(cmd, "id_spin")) {
		// id_spin [current mA] [speed mrev/s] [turns], default 500 200 1: step 2a. Limit of the commanded current: config motor_i_rated_ma, else DYN_SPIN_I_MAX_DEF
		double v[3] = {1e3 * _seq.spin_i, 1e3 * _seq.spin_w, (double)_seq.spin_turns};
		if (_args_f(args, v, 3) < 0) {
			warn_println("usage: id_spin [current mA] [speed mrev/s] [turns]");
			return true;
		}
		_seq.spin_i = (float)(1e-3 * v[0]);
		_seq.spin_w = (float)(1e-3 * v[1]);
		_seq.spin_turns = (uint32_t)v[2];
		static const dyn_stage_t l[] = {ST_SPIN};
		_seq_start(l, 1);
	}
	else if (!strcmp(cmd, "id_speed")) {
		static const dyn_stage_t l[] = {ST_SPEED};
		_seq_start(l, 1);
	}
	else if (!strcmp(cmd, "id_ramps")) {
		static const dyn_stage_t l[] = {ST_RAMPS};
		_seq_start(l, 1);
	}
	else if (!strcmp(cmd, "id_heat")) {
		// id_heat [s] [current 1 mA] [current 2 mA], default 60 1000 1500: step 2d, then the speed levels hot
		double v[3] = {(double)_seq.heat_s, 1e3 * _seq.heat_i1, 1e3 * _seq.heat_i2};
		if (_args_f(args, v, 3) < 0) {
			warn_println("usage: id_heat [s] [current 1 mA] [current 2 mA]");
			return true;
		}
		_seq.heat_s = (uint32_t)v[0];
		_seq.heat_i1 = (float)(1e-3 * v[1]);
		_seq.heat_i2 = (float)(1e-3 * v[2]);
		static const dyn_stage_t l[] = {ST_HEAT, ST_SPEED_HOT};
		_seq_start(l, 2);
	}
	else if (!strcmp(cmd, "id_rfix")) {
		// id_rfix [s] [current 1 mA] [current 2 mA] [angle deg el.], default 20 50 100 90: R = dU / dI in a fixed frame at the angle from the rotor d axis (90: q axis). The rotor must not turn (small currents: the friction holds it).
		double v[4] = {(double)_seq.rfix_s, 1e3 * _seq.rfix_i1, 1e3 * _seq.rfix_i2, _seq.rfix_deg};
		if (_args_f(args, v, 4) < 0) {
			warn_println("usage: id_rfix [s] [current 1 mA] [current 2 mA] [angle deg el.]");
			return true;
		}
		_seq.rfix_s = (uint32_t)v[0];
		_seq.rfix_i1 = (float)(1e-3 * v[1]);
		_seq.rfix_i2 = (float)(1e-3 * v[2]);
		_seq.rfix_deg = (float)v[3];
		static const dyn_stage_t l[] = {ST_RFIX};
		_seq_start(l, 1);
	}
	else if (!strcmp(cmd, "id_coast")) {
		// id_coast [coasts per direction] [speed mrev/s], default 3 0: the coast part of step 2c. Speed 0: the EMF speed limit of the motor
		double v[2] = {(double)_seq.coast_reps, 1e3 * _seq.coast_w};
		if ((_args_f(args, v, 2) < 0) || (v[0] < 1.0) || (v[0] > 7.0)) {
			warn_println("usage: id_coast [coasts per direction 1..7] [speed mrev/s]");
			return true;
		}
		_seq.coast_reps = (uint32_t)v[0];
		_seq.coast_w = (float)(1e-3 * v[1]);
		dyn_stage_t l[14];
		for (uint32_t i = 0; i < _seq.coast_reps; ++i) {
			l[2u * i] = ST_COAST_F;
			l[2u * i + 1u] = ST_COAST_B;
		}
		_seq_start(l, 2u * _seq.coast_reps);
	}
	else if (!strcmp(cmd, "id_dyn")) {
		// id_dyn: steps 2a, 2b, 2c (ramps and coasts)
		dyn_stage_t l[16] = {ST_SPIN, ST_SPEED, ST_RAMPS};
		uint32_t n = 3;
		for (uint32_t i = 0; i < _seq.coast_reps; ++i) {
			l[n++] = ST_COAST_F;
			l[n++] = ST_COAST_B;
		}
		_seq_start(l, n);
	}
	else if (!strcmp(cmd, "dyn_dump")) {
		// dyn_dump [step]: the angle samples of the last coast (counts, INL removed), each step-th sample
		double v[1] = {10};
		_args_f(args, v, 1);
		const uint32_t st = (v[0] >= 1.0) ? (uint32_t)v[0] : 1u;
		info_println("motor dyn: coast dump: %" PRIu32 " samples, raw0 %" PRIu32 ", INL0 %.2f counts", _d.coast_n, _d.coast_raw0, _d.coast_inl0);
		for (uint32_t i = 0; i < _d.coast_n; i += st)
			info_println("motor dyn: coast %4" PRIu32 " %.2f", i, _coast[i]);
	}
	else if (!strcmp(cmd, "id_trace")) {
		// id_trace <0|1>: the speed levels record the trace (dyn_speed_dump). Off by default (loop time).
		double v[1] = {_seq.trace ? 1.0 : 0.0};
		if ((_args_f(args, v, 1) != 1) || !((v[0] == 0.0) || (v[0] == 1.0))) {
			warn_println("usage: id_trace <0|1> (the trace of the speed levels for dyn_speed_dump, approx. 4.7 us more loop time while it records; now %u)", _seq.trace ? 1u : 0u);
			return true;
		}
		_seq.trace = (v[0] != 0.0);
		info_println("motor dyn: trace of the speed levels %s", _seq.trace ? "on" : "off");
	}
	else if (!strcmp(cmd, "dyn_speed_dump")) {
		// dyn_speed_dump: the trace of the last speed levels (step 2b, id_trace 1). Channels: see _trc.
		uint32_t n_tr = 0u;
		for (uint32_t s = 0; s < DYN_TR_SEG; ++s)
			n_tr += _tr_cnt[s];
		if (n_tr == 0u)
			warn_println("motor dyn: speed dump: no trace recorded (id_trace 1 before the speed levels)");
		info_println("motor dyn: speed dump: %u segments, %u bins, loop %.0f Hz, VBUS %.3f V, cc/V %.3f, np %u, theta0 %.5f rev, t_adv %.3g s, base A %.5f B %.5f C %.5f A, terminals a %u b %u c %u",
			DYN_TR_SEG, DYN_TR_N, DYN_FLOOP, _p.vbus, _k.cc_per_v, (unsigned)_p.np, _p.theta0, _p.t_adv, _d.base[0], _d.base[1], _d.base[2], (unsigned)_k.ta, (unsigned)_k.tb, (unsigned)_k.tc);
		for (uint32_t s = 0; s < DYN_TR_SEG; ++s)
			info_println("motor dyn: tseg %" PRIu32 " w %.3f rev/s dec %" PRIu32 " k0 %" PRIu32 " n %" PRIu32, s, (s < _c.nseg) ? _seg[s].w : 0.0f, _tr_dec[s], _tr_k0[s], _tr_cnt[s]);
		for (uint32_t s = 0; s < DYN_TR_SEG; ++s) {
			for (uint32_t j = 0; j < _tr_cnt[s]; ++j) {
				const int16_t* r = _trc[s][j];
				info_println("motor dyn: tr %" PRIu32 " %" PRIu32 " %d %d %d %d %d %d %d %d %d %d %d %d %d %d %u", s, j,
					r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7], r[8], r[9], r[10], r[11], r[12], r[13], (unsigned)(uint16_t)r[14]);
			}
		}
	}
	else if (!strcmp(cmd, "dyn_spin_dump")) {
		// dyn_spin_dump: the bins of the last spin (step 2a), at constant speed only. Per bin: the bin number, then for forward and back: samples, mean q1, mean q2 (A).
		// q1 (q part) and q2 (d part) are in the frame of the raw electrical angle np raw14: no theta0, no INL correction.
		info_println("motor dyn: spin dump: %u bins of %u counts, np %u", DYN_BINS, 1u << DYN_BIN_SHIFT, (unsigned)_p.np);
		for (uint32_t k = 0; k < DYN_BINS; ++k) {
			const float n0 = (float)_bin_n[0][k], n1 = (float)_bin_n[1][k];
			info_println("motor dyn: sbin %4" PRIu32 " %u %.5f %.5f %u %.5f %.5f", k,
				(unsigned)_bin_n[0][k], (n0 > 0.0f) ? _bin_q1[0][k] / n0 : 0.0f, (n0 > 0.0f) ? _bin_q2[0][k] / n0 : 0.0f,
				(unsigned)_bin_n[1][k], (n1 > 0.0f) ? _bin_q1[1][k] / n1 : 0.0f, (n1 > 0.0f) ? _bin_q2[1][k] / n1 : 0.0f);
		}
	}
	else if (!strcmp(cmd, "dyn_param")) {
		_print_param();
	}
	else if (!strcmp(cmd, "dyn_set")) {
		if (_set_param(args) != 0)
			warn_println("usage: dyn_set <phases|seq|det_h|shared|np|r|r_dt|l_mh|psi_mwb|theta0_deg|t_adv_us|tau_c_mnm|b_mnms|tau_ci_mnm|b_i_mnms|j_gcm2|i_max|f_i|f_w|id_run_ma|inl> <value> (not while a test runs; inl clears the INL)");
		else
			_print_param();
	}
	else
		return false;
	return true;
}
