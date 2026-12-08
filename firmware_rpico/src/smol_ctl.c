#include "smol_ctl.h"

#include "smol_lqg.h"
#include "smol_servo.h"
#include "smol_servo_parameters.h"
#include "smol_servo_loop.h"
#include "pico_debug.h"

#include "hardware/sync.h"
#include "pico.h"

#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

/**
 * Shared LQG controller. See smol_ctl.h, notes/foc-servo.md and notes/stage2-lqg-plan.md.
 *
 * Frames and output: the same as smol_motor_dyn.c (theta_e = np theta_enc - theta0, Park i_d = i1 cos + i2 sin, i_q = -i1 sin + i2 cos, torque k_t i_q, k_t = np psi_m).
 * All 3 terminals stay in cc 25..1225 (the range of the offset table), thus |u| <= 0.68 VBUS (2-phase) or 0.55 VBUS (3-phase). Each valid current sample (smol_isense_sel.h: both samples in cc 409..857,
 * one sample outside) is a measurement of the current filter.
 *
 * Controller: LQG. All estimates are in the loop on core 1. Core 0 calculates the LQR gains, the filter model coefficients and the noise values (smol_ctl_prepare, smol_lqg.c). No PI loops and no angle PLL.
 * - Decoupling and EMF as feedforward: u_d = v_d - w_e L i_q, u_q = v_q + w_e (L i_d + psi). The model for v is then linear: L di/dt = v - R i.
 * - Current filter (notes/foc-servo.md 9), state [i_d, v_ed, i_q, v_eq, b] at the mean sample time t_m of the loop: L di/dt = v + v_e - R i on each axis, b: an offset common to all samples.
 *   v_e: the voltage error (random walk): dead time, R error, EMF error. Without v_e, a model error gives a constant innovation and thus a position offset at hold.
 *   Input: the decoupled voltages of the loops (one loop output delay), at most 2 in each interval, exact zero-order hold. Covariance in each loop.
 *   Measurement: one for each terminal, the valid sample or the mean of both samples. Sample: z = c_p . R(theta at the sample time) i(sample time) + b. The update in the information form on [i_d, i_q, b] (Woodbury form for the 5 x 5 covariance).
 *   The controller uses the prediction of the posterior to the state time t_s.
 * - Mechanical Kalman filter, state [theta (rad), w (rad/s), i_l (A), delta = J / J_0 - 1] (notes/foc-servo.md 7):
 *   J dw/dt = k_t (i_q - i_known - i_l). The model uses the estimate J^ = J_0 (1 + delta^): dw/dt = (k_t / J^) (i_q - i_known - i_l) - ((J - J^) / J^) a_ref.
 *   The J error acts as the torque -(J - J^) alpha, and alpha is approx. the reference acceleration a_ref (no sensor noise). Thus the J sensitivity is d(dw/dt)/d(delta) = -a_ref / (1 + delta^):
 *   no product with a noisy estimate (the EKF form with (i_q - i_l) in the sensitivity gave J 2-3 times too high in the sim, stage2-lqg-plan.md 1.4).
 *   Gate j_gate: the sensitivity has the factor clamp(|w_ref| / j_gate - 1, 0, 1) (no J information at the start from rest and the stop, stage2-lqg-plan.md 1.18, 1.21).
 *   i_q: the mean of the current filter estimates at the start and at the end of the loop. i_known: the detent, ripple and friction feedforward (A). i_l: the unknown load as a current (random walk), it gives the integral action.
 *   The covariance P (4 x 4) is calculated in each loop (F P F^T + Q, then one scalar update). The J information comes from the encoder innovations with their variance H P H^T + R.
 *   delta: random walk, limits -0.75..3. Measurement: the encoder angle theta - t_enc w.
 *   Encoder variance R = (kf_x)^2 + (w T_s)^2 / 12: the ANGLEUNC sample period (T_s = kf_xs, default 90 us) gives a sawtooth angle error of 0..w T_s.
 *   Its mean (the mean sample age, 45 us of delay) is in the encoder age, its variance is the speed term. The error is correlated over approx. 2 loops (the filter assumes white noise).
 * - Times (smol_servo_loop_timing, notes/timing-review.md): the state is at t_s = output time - 1.5 loops (+33.5 us after the loop wrap). t_enc = encoder age + t_s (204 us, with the 45 us mean ANGLEUNC sample age).
 *   The mean sample time t_m is t_ci = t_s + mean current age (60.1 us) before the state (i_delay). The current filter uses the angle of the mechanical estimate at t_m, and each sample at its own time (skew).
 * - LQR (designed at J_0) on z = [i - i_ref, p - p_ref, theta - theta_ref, w - w_ref] (p: the voltage of the last loop, p_ref = R i_ref), d axis z = [i_d, p_d].
 *   In the form i_dem = i_ref - (J / J_0) (f2 e_theta + f3 e_w) / g, v = g i_dem - f0 i - f1 (p + v_e) - v_e (g = f0 + R (1 + f1)): this is the same law on p + v_e, and i_dem gets the limit i_max.
 *   i_ref = J a_ref / k_t + i_known + i_l (estimated), J = J_0 (1 + delta) (estimated). The factor J / J_0 keeps the closed loop motion of the J_0 design.
 * - Output angle: the posterior angle plus 1.5 loops (the voltage acts in the next loop).
 *
 * Core 1 rules: RAM only, float only, no libm, no memset or memcpy (tools/check_core1_ram.py). The sin table comes from core 0.
 * Core 0 writes the parameters and gains only while core 1 does not use the module (the user's ready flag).
 */

#define CTL_FLOOP ((float)SMOL_SERVO_LOOP_FREQ_HZ)
#define CTL_DT (1.0f / CTL_FLOOP)
// PWM period (s): the time between the 3 output periods of one loop
#define CTL_T_PWM (CTL_DT / (float)SMOL_SERVO_PWM_PER_LOOP)
_Static_assert(SMOL_SERVO_LOOP_PERIOD_CLOCKS == SMOL_SERVO_PWM_PER_LOOP * SMOL_SERVO_BRIDGE_PWM_PERIOD_CLOCKS, "3 PWM periods per loop");
#define CTL_CPT (SMOL_CTL_CPT)
#define CTL_TWO_PI (6.28318530718f)
#define CTL_CC_ZERO (625.0f)
#define CTL_CC_FULL (1250.0f)
// output range: the cc range of the offset table (smol_isense_sel.h). Outside cc 409..857 only one current sample is valid.
#define CTL_CC_MIN ((float)SMOL_ISENSE_OUT_CC_MIN)
#define CTL_CC_MAX ((float)SMOL_ISENSE_OUT_CC_MAX)
#define CTL_SIN_N (1024u)

smol_ctl_k_t smol_ctl_k;
smol_ctl_gain_t smol_ctl_g;
smol_ctl_state_t smol_ctl_s;

// short names in this file
#define _k smol_ctl_k
#define _g smol_ctl_g
#define _s smol_ctl_s

static float _sin_tab[CTL_SIN_N + 1u];
static bool _sin_ready;

/**
 * Core 1 helpers (the same as smol_motor_dyn.c)
 */
/**
 * sin and cos of a phase u in Q32 (2^32 = 1 rev): the table index is the top 10 bits, the interpolation fraction the low 22 bits. The cos index is the sin index plus a quarter rev (mod 1024).
 * No wrap and no branches: the integer phase wraps by itself.
 */
_Static_assert(CTL_SIN_N == 1024u, "_sincos: 10 index bits");
static __force_inline void _sincos(uint32_t u, float* s, float* c) {
	const uint32_t i = u >> 22;
	const float f = (float)(u & 0x3fffffu) * (1.0f / 4194304.0f);
	const float* const ts = &_sin_tab[i];
	const float* const tc = &_sin_tab[(i + CTL_SIN_N / 4u) & (CTL_SIN_N - 1u)];
	*s = ts[0] + f * (ts[1] - ts[0]);
	*c = tc[0] + f * (tc[1] - tc[0]);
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

static inline float __not_in_flash_func(_clampf)(float x, float lim) {
	if (x > lim)
		return lim;
	if (x < -lim)
		return -lim;
	return x;
}

// x in -lo .. hi
static __force_inline float _clamp2(float x, float lo, float hi) {
	if (x > hi)
		return hi;
	if (x < -lo)
		return -lo;
	return x;
}

static float __not_in_flash_func(_inl)(uint32_t raw14) {
	float s1, c1;
	_sincos(raw14 << 18, &s1, &c1);
	// harmonics 2 and 4 from the double-angle formulas: one _sincos call
	const float c2 = c1 * c1 - s1 * s1, s2 = 2.0f * s1 * c1;
	const float c4 = c2 * c2 - s2 * s2, s4 = 2.0f * s2 * c2;
	return _k.inl[0] * c1 + _k.inl[1] * s1 + _k.inl[2] * c2 + _k.inl[3] * s2 + _k.inl[4] * c4 + _k.inl[5] * s4;
}

// raw reading: even parity (bit 15), no error flag (bit 14). An invalid reading keeps the last angle.
void __not_in_flash_func(smol_ctl_enc_update)(uint32_t raw) {
	raw &= 0xffffu;
	_s.valid = false;
	if ((__builtin_popcount(raw) & 1) || (raw & 0x4000u)) {
		_s.bad_run += 1u;
		_s.w_bad += 1u;
		return;
	}
	_s.bad_run = 0;
	_s.valid = true;
	const uint32_t a = raw & 0x3fffu;
	_s.raw14 = a;
	if (!_s.have_ref) {
		_s.have_ref = true;
		_s.last = a;
		_s.ang = (int32_t)a;
		_s.est_i = (int32_t)a;
		_s.est_f = -_inl(a);
		_s.w = 0.0f;
		return;
	}
	int32_t d = (int32_t)a - (int32_t)_s.last;
	if (d > 8192)
		d -= 16384;
	else if (d < -8192)
		d += 16384;
	_s.ang += d;
	_s.last = a;
}

// add d counts to the angle estimate (integer part and fraction)
static void __not_in_flash_func(_est_add)(float d) {
	const float f = _s.est_f + d;
	int32_t k = (int32_t)f;
	if (f < (float)k)
		k -= 1;
	_s.est_i += k;
	_s.est_f = f - (float)k;
}

// clamp to +-lim without branches (VMAXNM, VMINNM). A NaN gives -lim.
static __force_inline float _clampf_nm(float x, float lim) {
#if defined(__arm__) && defined(__ARM_FP)
	const float nl = -lim;
	__asm("vmaxnm.f32 %0, %0, %1\n\tvminnm.f32 %0, %0, %2" : "+t"(x) : "t"(nl), "t"(lim));
	return x;
#else
	return (x > -lim) ? ((x < lim) ? x : lim) : -lim;
#endif
}

/**
 * Electrical angle in Q32 (2^32 = 1 rev): np times the mechanical angle of the estimate, advanced by adv_s, minus theta0.
 * - integer part: np est_i counts, shifted by 18 (16384 counts = 2^32). The mod 2^32 wrap is the mod 1 rev wrap.
 * - the rest (est_f plus the advance, counts): in float, times np 2^18, clamped to +-0.49 rev. Thus np w adv must stay below pi
 *   (advance 279 us: 225 rad/s at np 50, 2815 rad/s at np 4). The clamp limits a wrong value (a NaN gives -0.49 rev).
 */
#define CTL_Q32_REST_MAX (0.49f * 4294967296.0f)
static __force_inline uint32_t _el_phase(float adv_s) {
	const uint32_t xi = ((uint32_t)_s.est_i * _k.np) << 18;
	const float r = _clampf_nm(_k.np_q18 * (_s.est_f + _s.w * adv_s * _k.r2c), CTL_Q32_REST_MAX);
	return xi + (uint32_t)(int32_t)r - _k.th0_q;
}

// core 0: the Q32 phase constants (th0_q, np_q18, det_dq) from theta0, np and det_dph
static void _phase_consts(void) {
	const double t = (double)_k.theta0 - floor((double)_k.theta0);
	_k.th0_q = (uint32_t)(uint64_t)llround(t * 4294967296.0);
	_k.np_q18 = (float)_k.np * 262144.0f;
	const double d = (double)_k.det_dph - floor((double)_k.det_dph);
	_k.det_dq = (uint32_t)(uint64_t)llround(d * 4294967296.0);
}

// Kalman start: angle from the encoder (INL removed), all other states and the last voltages zero, delta 0 (J = J_0), the start covariance
void __not_in_flash_func(smol_ctl_kf_init)(void) {
	_s.est_i = _s.ang;
	_s.est_f = 0.0f;
	if (_s.have_ref)
		_est_add(-_inl(_s.raw14));
	_s.kq = 0.0f;
	_s.w = 0.0f;
	_s.kl = 0.0f;
	_s.dj = 0.0f;
	_s.kd = 0.0f;
	_s.ve = 0.0f;
	_s.ved = 0.0f;
	_s.ddet = 0.0f;
	_s.p_q = 0.0f;
	_s.p_d = 0.0f;
	_s.o1 = _s.o2 = 0.0f;
	_s.oc[0] = _s.oc[1] = _s.oc[2] = 0.0f;
	_s.u1 = _s.u2 = 0.0f;
	_s.o_gk = 0.0f;
	_s.o_kq = 0.0f;
	_s.o_pc = 1.0f;
	_s.o_ps = 0.0f;
	// current filter: the weight of each sample from its variance in the baseline window (at least r_min) plus the model error r_add. Start covariance (notes/foc-servo.md 9).
	// One measurement for each terminal: one valid sample (weight 1 / r) or the mean of both (variance (r0 + r1) / 4, independent samples).
	float rm = 0.0f;
	for (int p = 0; p < SMOL_SERVO_PHASES; ++p) {
		const float r0 = __builtin_fmaxf(_s.base_var[p][0], _k.r_min) + _k.r_add;
		const float r1 = __builtin_fmaxf(_s.base_var[p][1], _k.r_min) + _k.r_add;
		_s.cw[p][0] = 0.0f;
		_s.cw[p][SMOL_ISENSE_S0] = 1.0f / r0;
		_s.cw[p][SMOL_ISENSE_S1] = 1.0f / r1;
		_s.cw[p][SMOL_ISENSE_BOTH] = 4.0f / (r0 + r1);
		rm += r0 + r1;
	}
	rm *= 1.0f / (2.0f * (float)SMOL_SERVO_PHASES);
	_s.ci_d = 0.0f;
	_s.ci_q = 0.0f;
	_s.cb = 0.0f;
	// diagonal (0 i_d, 5 v_ed, 9 i_q, 12 v_eq, 14 b), the other entries 0. No zero loops: GCC makes a memset call of them (flash).
	for (int i = 0; i < 15; ++i)
		_s.cP[i] = ((i == 0) || (i == 9) || (i == 14)) ? rm : (((i == 5) || (i == 12)) ? _g.cp0_e : 0.0f);
	_s.ph_d[0] = _s.ph_d[1] = _s.ph_d[2] = _s.ph_d[3] = 0.0f;
	_s.ph_q[0] = _s.ph_q[1] = _s.ph_q[2] = _s.ph_q[3] = 0.0f;
	for (int i = 0; i < 10; ++i)
		_s.P[i] = _g.p0[i];
	_s.p33_c = 0.0f;
	_s.stk = _k.stick;
	_s.stk_y = 0.0f;
	_s.stk_n = 0u;
	_s.stk_l = 0u;
	_s.i_h = 0.0f;
	_s.p_ph = 0u;
	_s.p_meas = false;
	_s.p_k = 0u;
	_s.p_sl = 0u;
	_s.p_n = 1.0f;
	_s.p_ex = 0.0f;
	_s.p_kl = 0.0f;
	_s.p_a[0] = _k.p_a0;
	_s.p_a[1] = _k.p_a0;
	_s.p_i = _k.p_i0;
	_s.p_cnt = 0u;
	_s.p_lim_n = 0u;
}

/**
 * Mechanical filter measurement update: [theta, w, i_l, delta], y = theta - t_enc w (the encoder angle, INL removed). One scalar update, P = P - P H^T H P / S.
 */
static void __not_in_flash_func(_kf_update)(void) {
	if (!(_s.valid && _s.have_ref))
		return;
	const float te = _g.t_enc;
	float* const P = _s.P;
	const float inl = _inl(_s.raw14);
	_s.inl_m = inl;
	float y = _k.c2r * ((float)(_s.ang - _s.est_i) - inl - _s.est_f) + te * _s.w;
	// stick state: the rotor moves if the filtered innovation is large (an external torque). Then the slip state, with the start sd of w.
	if (_s.stk) {
		// filter gain 0.05 (approx. 1 ms): the encoder noise (approx. 3 counts sd, each sample in approx. 2 loops) gives approx. 0.7 counts sd of stk_y
		_s.stk_y += 0.05f * (y - _s.stk_y);
		if (_absf(_s.stk_y) > _k.stk_y) {
			// the rotor moved: stk_y estimates the angle change. It goes to theta (not to w through the gain), with the variance of that estimate. w: the start sd.
			_s.stk = false;
			_est_add(_s.stk_y * _k.r2c);
			y -= _s.stk_y;
			P[0] += 0.25f * _s.stk_y * _s.stk_y;
			P[4] = _g.p0[4];
			_s.stk_y = 0.0f;
		}
	}
	// P H^T with H = [1, -t_enc, 0, 0]
	const float h0 = P[0] - te * P[1];
	const float h1 = P[1] - te * P[4];
	const float h2 = P[2] - te * P[5];
	const float h3 = P[3] - te * P[6];
	const float si = 1.0f / (h0 - te * h1 + _g.r_x + _g.r_xw * _s.w * _s.w);
	const float k0 = h0 * si, k1 = h1 * si, k2 = h2 * si, k3 = h3 * si;
	_est_add(k0 * y * _k.r2c);
	_s.w += k1 * y;
	_s.kl += k2 * y;
	float d = _s.dj + k3 * y;
	if (d < SMOL_CTL_JD_MIN)
		d = SMOL_CTL_JD_MIN;
	else if (d > SMOL_CTL_JD_MAX)
		d = SMOL_CTL_JD_MAX;
	_s.dj = d;
	P[0] -= k0 * h0;
	P[1] -= k0 * h1;
	P[2] -= k0 * h2;
	P[3] -= k0 * h3;
	P[4] -= k1 * h1;
	P[5] -= k1 * h2;
	P[6] -= k1 * h3;
	P[7] -= k2 * h2;
	P[8] -= k2 * h3;
	P[9] -= k3 * h3;
}

/**
 * Kalman prediction to the next loop with the voltages of the last loop (they act in this loop) and the known load current. The voltage errors do not change, they add to the voltages.
 * Mechanics: alpha = (k_t / J^) (i_mean - i_known - i_l), J^ = J_0 (1 + delta^), i_mean = the mean of the current filter estimates at the start and the end of the loop.
 *   theta+ = theta + T w + T^2 / 2 alpha, w+ = w + T alpha, i_l and delta random walks. a_ref: the reference acceleration of this loop (rad/s^2).
 *   F: d(w+)/d(i_l) = -T k_t / J^, d(w+)/d(delta) = -T a_ref / (1 + delta^), theta row with T / 2 times these. P+ = F P F^T + Q.
 *   Q: the torque noise terms (theta, w) are designed at J_0 and multiplied by (J_0 / J^)^2. i_l and delta: random walks. q_j: the delta random walk of this loop (q_r, or shaped by a_ref and w_ref).
 *   q_a: extra acceleration noise of this loop ((rad/s^2)^2, j_lo), 0: none.
 *   Stick state option, slip state: the friction drag_c sign(w) + drag_b w. sw = drag_b: d(w+)/d(w) = 1 - T (k_t / J^) sw, theta row 1 + T / 2 times that term.
 */
static void __not_in_flash_func(_kf_predict)(float i_known, float a_ref, float q_j, float q_a) {
	const float t = CTL_DT;
	const float i0 = _s.kq;
	_s.kq = _g.ke_a * _s.kq + _g.ke_b * (_s.p_q + _s.ve);
	_s.kd = _g.ke_a * _s.kd + _g.ke_b * (_s.p_d + _s.ved);
	float m = 0.5f * (i0 + _s.kq) - i_known - _s.kl;
	const float rho = 1.0f / (1.0f + _s.dj);
	const float c = _g.c0 * rho;
	float sw = 0.0f;
	// stick state (i_known without friction): hold = the rotor sticks in this loop
	bool hold = false;
	if (_k.stick) {
		if (_s.stk) {
			if (_absf(m) > _k.i_s) {
				// breakaway: slip from rest, the friction against the net current
				_s.stk = false;
				m -= (m > 0.0f) ? _k.drag_c : -_k.drag_c;
				sw = _k.drag_b;
			}
			else
				hold = true;
		}
		else {
			const float w0 = _s.w;
			const float sg = (w0 > 0.0f) ? 1.0f : ((w0 < 0.0f) ? -1.0f : ((m > 0.0f) ? 1.0f : -1.0f));
			const float mf = m - sg * _k.drag_c - _k.drag_b * w0;
			// stop: the friction reverses w in this loop and the net current is not above the breakaway value
			if (((w0 + t * c * mf) * sg <= 0.0f) && (_absf(m) <= _k.i_s)) {
				hold = true;
				_s.stk = true;
				_s.stk_n += 1u;
				_s.stk_y = 0.0f;
			}
			else {
				m = mf;
				sw = _k.drag_b;
			}
		}
		if (hold)
			_s.stk_l += 1u;
	}
	const float acc = hold ? 0.0f : c * m;
	if (hold)
		_s.w = 0.0f;
	else {
		_est_add((t * _s.w + 0.5f * t * t * acc) * _k.r2c);
		_s.w += t * acc;
	}
	// F rows: theta [1, tw, ea, eb], w [0, gw, fa, fb], i_l and delta: unit rows. Without a speed term (sw 0): tw = T, gw = 1. Stick state: theta [1, 0, 0, 0], w [0, 0, 0, 0].
	float fa = -t * c, fb = -t * a_ref * rho;
	const float fw = fa * sw;
	float gw = 1.0f + fw, tw = t + 0.5f * t * fw;
	if (hold) {
		fa = 0.0f;
		fb = 0.0f;
		gw = 0.0f;
		tw = 0.0f;
	}
	const float ea = 0.5f * t * fa, eb = 0.5f * t * fb;
	float* const P = _s.P;
	const float p00 = P[0], p01 = P[1], p02 = P[2], p03 = P[3], p11 = P[4], p12 = P[5], p13 = P[6], p22 = P[7], p23 = P[8], p33 = P[9];
	// v0 = P f0^T, v1 = P f1^T
	const float v00 = p00 + tw * p01 + ea * p02 + eb * p03;
	const float v01 = p01 + tw * p11 + ea * p12 + eb * p13;
	const float v02 = p02 + tw * p12 + ea * p22 + eb * p23;
	const float v03 = p03 + tw * p13 + ea * p23 + eb * p33;
	const float v10 = gw * p01 + fa * p02 + fb * p03;
	const float v11 = gw * p11 + fa * p12 + fb * p13;
	const float v12 = gw * p12 + fa * p22 + fb * p23;
	const float v13 = gw * p13 + fa * p23 + fb * p33;
	const float r2 = rho * rho;
	// stick state: no torque noise on theta (the rotor does not move), i_l and delta do not correlate with theta (the encoder gives no load information)
	const float rq = hold ? 0.0f : r2;
	P[0] = v00 + tw * v01 + ea * v02 + eb * v03 + _g.q_xx * rq;
	P[1] = v10 + tw * v11 + ea * v12 + eb * v13 + _g.q_xw * rq;
	P[2] = hold ? 0.0f : v02;
	P[3] = hold ? 0.0f : v03;
	P[4] = gw * v11 + fa * v12 + fb * v13 + _g.q_ww * r2;
	// j_lo: acceleration noise q_a ((rad/s^2)^2) for one loop: theta T^4 / 4, theta-w T^3 / 2, w T^2
	if ((q_a > 0.0f) && !hold) {
		const float t2qa = t * t * q_a;
		P[0] += 0.25f * t * t * t2qa;
		P[1] += 0.5f * t * t2qa;
		P[4] += t2qa;
	}
	P[5] = v12;
	P[6] = v13;
	// i_l: the load random walk
	P[7] = p22 + _g.q_l;
	// P33 + q_r as a compensated (Kahan) sum: q_r (approx. 2e-8) is near the float step of P33 (1.5e-8 at 0.125..0.25, 6e-8 at 0.5..1).
	// A plain sum rounds each addition by a large fraction of q_r (rate errors -25 %..+49 %, no growth at P33 >= 0.5).
	{
		const float y = q_j - _s.p33_c;
		const float s9 = p33 + y;
		_s.p33_c = (s9 - p33) - y;
		P[9] = s9;
	}
	// at a_ref = 0 the encoder gives no J information, and P33 increases with the random walk q_r. Limit: P33 <= p33_max (the start value j_sd^2).
	// The scale D P D with D = diag(1, 1, 1, s) keeps P positive definite. Calculated in each loop (s = 1 below the limit): the same work in each loop.
	const float p9 = P[9];
	const bool over = (p9 > _g.p33_max);
	const float q = _g.p33_max / p9;
	const float sc = _sqrt(over ? q : 1.0f);
	P[3] *= sc;
	P[6] *= sc;
	P[8] *= sc;
	P[9] = over ? _g.p33_max : p9;
	_s.p33_c = over ? 0.0f : _s.p33_c;
}

// friction as a current (A) at the speed w (rad/s): Coulomb part drag_c, linear in w below drag_ws, and the viscous part drag_b
static inline float __not_in_flash_func(_drag)(float w) {
	const float sg = __builtin_fminf(__builtin_fmaxf(w * _k.drag_wsi, -1.0f), 1.0f);
	return _k.drag_c * sg + _k.drag_b * w;
}

// output frame of this loop (after the measurement update, before the prediction): the electrical angle at the output time
void __not_in_flash_func(smol_ctl_frame)(void) {
	_s.fr_ph = _el_phase(_k.t_out);
	_sincos(_s.fr_ph, &_s.fr_s, &_s.fr_c);
}

// torque current feedforward (A) at the output time: detent and ripple per electrical period (spin test).
// phi = (output frame angle) + det_dph: the output frame turned by the constant angle det_dph (no _el_phase and _sincos call).
float __not_in_flash_func(smol_ctl_det_y)(void) {
	if (!_k.det_on) {
		_s.ddet = 0.0f;
		return 0.0f;
	}
	float s4, c4, s3 = 0.0f, c3 = 0.0f;
	const float s1 = _s.fr_s * _k.det_cd + _s.fr_c * _k.det_sd;
	const float c1 = _s.fr_c * _k.det_cd - _s.fr_s * _k.det_sd;
	const float s2 = 2.0f * s1 * c1, c2 = c1 * c1 - s1 * s1;
	if (_k.det_h4) {
		s4 = 2.0f * s2 * c2;
		c4 = c2 * c2 - s2 * s2;
	}
	else if (_k.det_sub) {
		// s3, c3: harmonic det_h / 2. s4, c4: harmonic det_h.
		_sincos(_k.det_hs * (_s.fr_ph + _k.det_dq), &s3, &c3);
		s4 = 2.0f * s3 * c3;
		c4 = c3 * c3 - s3 * s3;
	}
	else
		_sincos(_k.det_h * (_s.fr_ph + _k.det_dq), &s4, &c4);
	const float s8 = 2.0f * s4 * c4, c8 = c4 * c4 - s4 * s4;
	// harmonic 3 det_h / 2 (0 without det_sub: s3 = c3 = 0)
	const float s9 = s3 * c4 + c3 * s4, c9 = c3 * c4 - s3 * s4;
	// change in one loop at the speed w (the preview of the inductive voltage feedforward): dy/dphi np w T
	_s.ddet = _s.w * (_k.hd_a[0] * c1 + _k.hd_b[0] * s1 + _k.hd_a[1] * c2 + _k.hd_b[1] * s2 + _k.hd_a[2] * c4 + _k.hd_b[2] * s4 + _k.hd_a[3] * c8 + _k.hd_b[3] * s8 +
		_k.hd_a[4] * c3 + _k.hd_b[4] * s3 + _k.hd_a[5] * c9 + _k.hd_b[5] * s9);
	return _k.h_a[0] * s1 + _k.h_b[0] * c1 + _k.h_a[1] * s2 + _k.h_b[1] * c2 + _k.h_a[2] * s4 + _k.h_b[2] * c4 + _k.h_a[3] * s8 + _k.h_b[3] * c8 +
		_k.h_a[4] * s3 + _k.h_b[4] * c3 + _k.h_a[5] * s9 + _k.h_b[5] * c9;
}

// duty limits of the output (the cc limits, CTL_CC_MIN and CTL_CC_MAX)
#define CTL_DUTY_MIN (CTL_CC_MIN / CTL_CC_FULL)
#define CTL_DUTY_MAX (CTL_CC_MAX / CTL_CC_FULL)
_Static_assert(CTL_CC_ZERO * 2.0f == CTL_CC_FULL, "duty 0.5 is cc zero");

// clamp to the duty limits. NaN passes: smol_duty_to_cc gives 0 (as before with the cc clamp).
static __force_inline float _clamp_duty(float d) {
	if (d < CTL_DUTY_MIN)
		return CTL_DUTY_MIN;
	if (d > CTL_DUTY_MAX)
		return CTL_DUTY_MAX;
	return d;
}

// terminal voltages v0, v1, v2 of terminals t0, t1, t2 to the duties of PWM period k (g: duty per V).
// 3-phase: h = sqrt(3) / 2 * a (V), a the amplitude of the phase voltages. 2-phase: h is not used.
static __force_inline void _out_k(smol_bridge_out_t* out, size_t k, size_t t0, size_t t1, size_t t2, float v0, float v1, float v2, float g, bool three, float h) {
	float base = 0.5f;
	if (three) {
		// 3-phase common voltage N of the design doc (n17-servo-design, figure 12): the terminals use the span 2 h around the zero duty.
		// max + min >= 0 (60 deg segments around the positive peaks): the largest phase is at +h, N = h - max.
		// max + min < 0 (segments around the negative peaks): the smallest phase is at -h, N = -h - min.
		// At the |u| limit, the terminal on +h or -h is at cc 1225 or 25. N is continuous: at max = -min both give 0.
		// (fmaxf, fminf: VMAXNM, VMINNM, no library call)
		const float mx = __builtin_fmaxf(__builtin_fmaxf(v0, v1), v2);
		const float mn = __builtin_fminf(__builtin_fminf(v0, v1), v2);
		base += g * ((mx + mn >= 0.0f) ? (h - mx) : (-h - mn));
	}
	out->duty[k][t0] = _clamp_duty(base + v0 * g);
	out->duty[k][t1] = _clamp_duty(base + v1 * g);
	out->duty[k][t2] = _clamp_duty(base + v2 * g);
	out->enable[k][t0] = true;
	out->enable[k][t1] = true;
	out->enable[k][t2] = true;
}

// winding voltages to the duties of the 3 PWM periods of the next loop.
// Output of each PWM period: the frame angle of (u1, u2) is at period k1, the mean time of the 3 periods (notes/timing-review.md 3).
// Periods k0 and k2 are one PWM period earlier and later: their voltage vectors turn by -we T_pwm and +we T_pwm (we: electrical speed of the frame, rad/s).
// sin and cos to the third and second order: at |we T_pwm| 0.1 rad (955 Hz electrical) the errors are below 1e-7 and 5e-6.
// The terminal voltages are linear in (u1, u2): x are those of period k1, y those of the vector turned by +90 deg el. Period k0 is c x - s y, k2 is c x + s y.
// Straight-line code (no loops, no arrays): the 3 periods cost core 1 time in each loop.
// um: |(u1, u2)|, the caller has it from the |u| limit (3-phase common voltage, _out_k).
void __not_in_flash_func(smol_ctl_out_uv)(smol_bridge_out_t* out, float u1, float u2, float we, float um) {
	_Static_assert(SMOL_SERVO_PWM_PER_LOOP == 3, "periods k0, k1, k2");
	const float d = we * CTL_T_PWM;
	const float d2 = d * d;
	const float s = d * (1.0f - d2 * (1.0f / 6.0f));
	const float c = 1.0f - 0.5f * d2;
	const float g = _k.cc_per_v * (1.0f / CTL_CC_FULL);
	if (_k.three) {
		// terminals A, B, C: Clarke of (u1, u2) and of the vector turned by +90 deg el. (-u2, u1)
		const float x0 = u1;
		const float x1 = -0.5f * u1 + 0.86602540f * u2;
		const float x2 = -0.5f * u1 - 0.86602540f * u2;
		const float sy0 = s * -u2;
		const float sy1 = s * (0.5f * u2 + 0.86602540f * u1);
		const float sy2 = s * (0.5f * u2 - 0.86602540f * u1);
		const size_t t0 = _k.ta, t1 = _k.tb, t2 = _k.tc;
		const float cx0 = c * x0, cx1 = c * x1, cx2 = c * x2;
		// amplitude of the phase voltages: um (amplitude-invariant Clarke). The turned vectors of k0 and k2 have the same length (c^2 + s^2 = 1 - d^4 / 12).
		const float h = 0.86602540f * um;
		_out_k(out, 0, t0, t1, t2, cx0 - sy0, cx1 - sy1, cx2 - sy2, g, true, h);
		_out_k(out, 1, t0, t1, t2, x0, x1, x2, g, true, h);
		_out_k(out, 2, t0, t1, t2, cx0 + sy0, cx1 + sy1, cx2 + sy2, g, true, h);
		return;
	}
	// terminals S (shared), A, C: S = -(u1 + u2) / 2, A = S + u1 = (u1 - u2) / 2, C = S + u2 = -A.
	// The vector turned by +90 deg el. (-u2, u1) gives S = -A, A = S (of the k1 values).
	const float x0 = -0.5f * (u1 + u2);
	const float x1 = 0.5f * (u1 - u2);
	const size_t t0 = _k.ts, t1 = _k.ta, t2 = _k.tc;
	const float cx0 = c * x0, cx1 = c * x1;
	const float sy0 = -s * x1, sy1 = s * x0;
	const float a0 = cx0 - sy0, a1 = cx1 - sy1;
	const float b0 = cx0 + sy0, b1 = cx1 + sy1;
	_out_k(out, 0, t0, t1, t2, a0, a1, -a1, g, false, 0.0f);
	_out_k(out, 1, t0, t1, t2, x0, x1, -x1, g, false, 0.0f);
	_out_k(out, 2, t0, t1, t2, b0, b1, -b1, g, false, 0.0f);
}

/**
 * LQG gains (core 0, double). Model and weights: see the file header and notes/foc-servo.md 6.
 * The larger matrices are static (core 0 stack 4 KB). Returns -1 if a Riccati equation has no solution.
 */
static int _design(const smol_motor_param_t* m, const smol_ctl_cfg_t* c, smol_ctl_gain_t* g, bool verbose, const char* tag) {
	const double t = 1.0 / (double)SMOL_SERVO_LOOP_FREQ_HZ;
	const double r = m->r, l = m->l, j = m->j;
	// torque constant: np psi (2-phase), 1.5 np psi (3-phase, amplitude-invariant Clarke)
	const double kt = ((m->phases == 3u) ? 1.5 : 1.0) * (double)m->np * (double)m->psi;
	const double c2r = 2.0 * M_PI / (double)CTL_CPT;
	// the encoder delay from the loop timing: encoder age plus the state time (output time - 1.5 loops)
	smol_loop_timing_t lt;
	smol_servo_loop_timing(&lt);
	const double t_s = 1e-9 * (double)lt.u_time_ns - 1.5 * t;
	double t_enc = 1e-9 * (double)lt.enc_age_ns + t_s;
	if (t_enc < 0.0)
		t_enc = 0.0;
	// q axis and mechanics at J_0 (for the LQR, and the i row for the current filter): [i, theta, w, i_l], inputs [v, i_known]
	const double ac[16] = {
		-r / l, 0, 0, 0,
		0, 0, 1, 0,
		kt / j, 0, 0, -kt / j,
		0, 0, 0, 0,
	};
	const double bc[8] = {1.0 / l, 0, 0, 0, 0, -kt / j, 0, 0};
	static double ad[16], bd[8];
	smol_lqg_zoh(4, 2, ac, bc, t, ad, bd);
	// process noise: voltage (sd per loop) on i, torque current (sd per loop) on w, load random walk, voltage error random walk, delta random walk
	// edge jitter (TMC6200 input synchronization, sd lt.edge_jitter_ns for each edge, independent): the high time of a terminal has the sd sqrt(2) j, the mean voltage of one
	// PWM period the sd VBUS sqrt(2) j / T_pwm. A winding voltage is the difference of 2 terminals (x sqrt(2)), one loop is the mean of LOOP / PWM periods (3).
	// Thus the sd per loop is VBUS 2 j / (T_pwm sqrt(3)), approx. 17 mV at 20 V. It adds to the process voltage noise kf_v (variance).
	const double n_pwm = (double)SMOL_SERVO_LOOP_PERIOD_CLOCKS / (double)SMOL_SERVO_BRIDGE_PWM_PERIOD_CLOCKS;
	const double v_jit = (double)smol_adc_vbus() * 2.0 * 1e-9 * (double)lt.edge_jitter_ns * (double)SMOL_SERVO_BRIDGE_PWM_FREQ_HZ / sqrt(n_pwm);
	const double sv = ((double)c->kf_v * (double)c->kf_v + v_jit * v_jit) * t;
	const double st = (double)c->kf_t * (double)c->kf_t * t;
	const double sl = (double)c->kf_l * (double)c->kf_l;
	const double se = (double)c->kf_e * (double)c->kf_e;
	// current filter (q and d): [i, v_e], y = i. Qd = Qc T + (A Qc + Qc A^T) T^2 / 2.
	const double a2[4] = {ad[0], bd[0], 0, 1};
	const double qc2[4] = {sv / (l * l), 0, 0, se};
	double qd2[4];
	for (int a = 0; a < 2; ++a) {
		for (int b = 0; b < 2; ++b) {
			double aq = 0.0, qa = 0.0;
			for (int k = 0; k < 2; ++k) {
				aq += a2[a * 2 + k] * qc2[k * 2 + b];
				qa += qc2[a * 2 + k] * a2[b * 2 + k];
			}
			qd2[a * 2 + b] = qc2[a * 2 + b] * t + (aq + qa) * t * t * 0.5;
		}
	}
	// LQR q axis on z = [i, p, theta, w]
	const double az[16] = {
		ad[0], bd[0], 0, 0,
		0, 0, 0, 0,
		ad[4], bd[2], 1, ad[6],
		ad[8], bd[4], 0, 1,
	};
	const double bz[4] = {0, 1, 0, 0};
	const double ei = (double)c->lqr_i, ex = (double)c->lqr_x * c2r, ew = (double)c->lqr_w * 2.0 * M_PI, eu = (double)c->lqr_u;
	const double qz[16] = {1.0 / (ei * ei), 0, 0, 0, 0, 0, 0, 0, 0, 0, 1.0 / (ex * ex), 0, 0, 0, 0, 1.0 / (ew * ew)};
	const double rz = 1.0 / (eu * eu);
	double fq[4];
	const int n_lq = smol_lqg_lqr(4, 1, az, bz, qz, &rz, fq);
	// LQR current only (d axis, torque mode) on z = [i, p]
	const double ac2[4] = {ad[0], bd[0], 0, 0};
	const double bz2[2] = {0, 1};
	const double qz2[4] = {1.0 / (ei * ei), 0, 0, 0};
	double fc[2];
	const int n_lc = smol_lqg_lqr(2, 1, ac2, bz2, qz2, &rz, fc);
	if ((n_lq < 0) || (n_lc < 0)) {
		err_println("%s: LQG design: no Riccati solution (LQR q %d, current %d)", tag, n_lq, n_lc);
		return -1;
	}
	g->j_kt = (float)(j / kt);
	g->c0 = (float)(kt / j);
	g->ke_a = (float)ad[0];
	g->ke_b = (float)bd[0];
	// sample-wise current filter (notes/foc-servo.md 9): tau = t_ci = (km + phi) T from the mean sample time t_m to the state time t_s (smol_ctl_prepare sets t_ci and km).
	// Zero-order hold of L di/dt = v + v_e - R i over h: i+ = al(h) i + be(h) (v + v_e), al = exp(-R h / L), be = (1 - al) / R.
	const double tau = (double)_k.t_ci;
	const double phi = tau / t - (double)_k.km;
	const double h1 = phi * t, h2 = (1.0 - phi) * t, hm = (double)_k.km * t;
#define CTL_AL(h) exp(-r * (h) / l)
#define CTL_BE(h) ((r > 1e-9) ? -expm1(-r * (h) / l) / r : (h) / l)
	// t_m(k-1) -> t_m(k): phi T with p(k-km-3), then (1 - phi) T with p(k-km-2)
	g->kp_a = (float)(CTL_AL(h2) * CTL_BE(h1));
	g->kp_b = (float)CTL_BE(h2);
	// t_m(k) -> t_s(k): phi T with p(k-km-2), then km T with p(k-km-1)
	g->kc_a = (float)CTL_AL(tau);
	g->kc_b = (float)CTL_BE(tau);
	g->kc_ua = (float)(CTL_AL(hm) * CTL_BE(h1));
	g->kc_ub = (float)CTL_BE(hm);
#undef CTL_AL
#undef CTL_BE
	// process noise per loop of each axis [i, v_e] (Qd above), b random walk, start variance of v_e: kf_v^2
	g->cq_ii = (float)qd2[0];
	g->cq_ie = (float)qd2[1];
	g->cq_ee = (float)qd2[3];
	g->cq_b = (float)((double)c->kf_b * (double)c->kf_b * t);
	g->cp0_e = (float)((double)c->kf_v * (double)c->kf_v);
	g->t_enc = (float)t_enc;
	// mechanical filter noise per loop: the torque current noise on w (at J_0, core 1 multiplies by (J_0 / J^)^2), and the theta terms of Qc T + (A Qc + Qc A^T) T^2 / 2 + A Qc A^T T^3 / 3
	const double qw = st * (kt / j) * (kt / j) * t;
	g->q_ww = (float)qw;
	g->q_xw = (float)(qw * t * 0.5);
	g->q_xx = (float)(qw * t * t / 3.0);
	g->q_l = (float)(sl * t);
	const double rx = (double)c->kf_x * c2r;
	g->r_x = (float)(rx * rx);
	const double ts = 1e-6 * (double)c->kf_xs;
	g->r_xw = (float)(ts * ts / 12.0);
	// delta random walk (0 without the J estimate)
	g->q_r = c->j_adapt ? (float)((double)c->kf_j * (double)c->kf_j * t) : 0.0f;
	// start covariance: theta from the encoder noise, w 1 rad/s, i_l 0.1 A, delta j_sd (0 without the J estimate).
	// j_cal: delta starts with the calibration sd (relative), and j_sd is only the limit.
	const double j_sd_max = c->j_adapt ? (double)c->j_sd : 0.0;
	const bool sd_cal = c->j_adapt && c->j_cal && (m->j_sd > 0.0f) && (m->j > 0.0f);
	const double j_sd = sd_cal ? fmin((double)m->j_sd / (double)m->j, j_sd_max) : j_sd_max;
	for (int i = 0; i < 10; ++i)
		g->p0[i] = 0.0f;
	g->p0[0] = g->r_x;
	g->p0[4] = 1.0f;
	g->p0[7] = 0.01f;
	g->p0[9] = (float)(j_sd * j_sd);
	g->p33_max = (float)(j_sd_max * j_sd_max);
	for (int i = 0; i < 4; ++i)
		g->lq_f[i] = (float)fq[i];
	g->lq_g = (float)(fq[0] + r * (1.0 + fq[1]));
	g->lq_gi = (float)(1.0 / (fq[0] + r * (1.0 + fq[1])));
	g->lc_f[0] = (float)fc[0];
	g->lc_f[1] = (float)fc[1];
	g->lc_g = (float)(fc[0] + r * (1.0 + fc[1]));
	if (!verbose)
		return 0;
	info_println("%s: LQG: current filter: each valid sample, state [i_d, v_ed, i_q, v_eq, b] at the mean sample time (%.1f us before the state). Process noise per loop: i %.1f mA, v_e %.2f mV, b %.2f mA. Sample noise: the baseline window plus kf_i %.3f A",
		tag, 1e6 * tau, 1e3 * sqrt(qd2[0]), 1e3 * sqrt(qd2[3]), 1e3 * sqrt((double)g->cq_b), (double)c->kf_i);
	info_println("%s: LQG: mechanical filter [theta, w, i_l, delta]: t_enc %.1f us, J_0 %.1f g cm^2, J estimate %s, delta sd %.2f, random walk %.3f / sqrt(s)", tag,
		1e6 * t_enc, 1e7 * j, c->j_adapt ? "on" : "off (j_adapt 0)", j_sd, c->j_adapt ? (double)c->kf_j : 0.0);
	info_println("%s: LQG: process voltage noise kf_v %.3f V and the terminal edge jitter %.1f mV per loop (TMC6200 synchronization, sd %.1f ns per edge); output time sd %.1f ns (TMC6200 clock and analog delay)", tag,
		(double)c->kf_v, 1e3 * v_jit, (double)lt.edge_jitter_ns, (double)lt.u_time_sd_ns);
	if (c->j_adapt && c->j_cal)
		info_println("%s: LQG: delta start sd %.3f (%s), limit %.3f", tag, j_sd, sd_cal ? "calibration" : "j_sd: the calibration has no J sd", j_sd_max);
	info_println("%s: LQG: LQR at J_0 (%d, %d steps) q: f_i %.3f V/A, f_p %.4f, f_th %.2f V/rad, f_w %.4f V s/rad, g %.3f V/A. Current only: f_i %.3f V/A, f_p %.4f, g %.3f V/A", tag,
		n_lq, n_lc, fq[0], fq[1], fq[2], fq[3], (double)g->lq_g, fc[0], fc[1], (double)g->lc_g);
	return 0;
}

#ifdef SMOL_CTL_BENCH
static volatile uint32_t _bm[8];
#define CTL_BM(i) (_bm[i] = (*(volatile uint32_t*)0xE0001004u))
#else
#define CTL_BM(i) ((void)0)
#endif
// information sums of the measurements on M = {i_d, i_q, b} (_cf_update step 2): J (upper part) and g.
typedef struct {
	float j00, j01, j02, j11, j12, j22, g0, g1, g2;
} _cf_inf_t;

// prior of the sample step: x (i_d, i_q), m = v_e + ua - R x, n = ub - ua (d, q; ua = p(k-km-2), ub = p(k-km-1)), the offset b.
// The current at t_m + delta: kk x + kdl v_e + (kdl - keb) ua + keb ub = x + kdl m + keb n (kk = 1 - R kdl).
typedef struct {
	float xd, xq, md, mq, nd, nq, xb;
} _cf_vec_t;

/**
 * One measurement of terminal p (p: a constant after inlining): one valid sample, or the mean of both. The same work for each case (the constants km_t[p][ok]).
 * Direction at t_m: hm = (c_p . R(theta) e_d, c_p . R(theta) e_q). At the angle e = w_e ka after t_m: h = cos e hm + sin e hm_perp, hm_perp = (hq, -hd).
 * Second order in the angle (error < 2e-4 for |e| <= 0.1 rad: 4800 rad/s electrical at 21 us): sin e = e, cos e = 1 - (w_e^2 / 2) kb2.
 * The mean of both samples: h = cos(w_e kds) R(w_e kdt) hm (kb2 = kdt^2 + kds^2), dh = (h_1 - h_0) / 2 = w_e kds h_perp (kg).
 * The current at the sample: i_j = x + kdl_j m + keb_j n (_cf_vec_t), its factor of x is kk_j.
 * One sample j: z^ = h_j . i_j + b, H = (kk_j h_j, 1).
 * The mean of both: z^ = (h_0 . i_0 + h_1 . i_1) / 2 + b = h . im + dh . di + b, H = (kk h + dkk dh, 1), im the current at the mean constants,
 * di = dkl m + dkb n (half differences). dh = 0 for one sample.
 */
static __force_inline void _cf_term(_cf_inf_t* f, uint32_t p, float cm, float sm, float we, float hw2, const float amps[SMOL_SERVO_PHASES][2], const float r[SMOL_SERVO_PHASES][2], uint8_t ok, const _cf_vec_t* v) {
	const float c1 = _k.kc[p][0], c2 = _k.kc[p][1];
	const float hdm = c1 * cm + c2 * sm, hqm = c2 * cm - c1 * sm;
	const uint32_t k = ok & 3u;
	const smol_ctl_tmeas_t* const t = &_k.km_t[p][k];
	const float e = we * t->ka;
	const float c = 1.0f - hw2 * t->kb2;
	const float hd = c * hdm + e * hqm, hq = c * hqm - e * hdm;
	const float fe = we * t->kg;
	const float dhd = fe * hq, dhq = -fe * hd;
	const float isd = v->xd + t->kdl * v->md + t->keb * v->nd;
	const float isq = v->xq + t->kdl * v->mq + t->keb * v->nq;
	const float dl = _k.dkl[p], db = _k.dkb[p], dk = _k.dkk[p];
	const float did = dl * v->md + db * v->nd, diq = dl * v->mq + db * v->nq;
	const float oc = _s.oc[p];
	const float z0 = amps[p][0] - _s.base[p][0] - r[p][0] - oc;
	const float z1 = amps[p][1] - _s.base[p][1] - r[p][1] - oc;
	const float z = t->za * z0 + t->zb * z1;
	const float nu = z - (hd * isd + hq * isq + dhd * did + dhq * diq + v->xb);
	const float h0 = t->kk * hd + dk * dhd, h1 = t->kk * hq + dk * dhq;
	const float w = _s.cw[p][k];
	const float wh0 = w * h0, wh1 = w * h1;
	f->j00 += wh0 * h0;
	f->j01 += wh0 * h1;
	f->j02 += wh0;
	f->j11 += wh1 * h1;
	f->j12 += wh1;
	f->j22 += w;
	f->g0 += wh0 * nu;
	f->g1 += wh1 * nu;
	f->g2 += w * nu;
	_s.tz[p] = z;
}

/**
 * Sample-wise current filter (notes/foc-servo.md 9). The same work in each loop: a sample that is not valid has the weight 0.
 * 1. Prediction of the posterior of the last loop (at t_m(k-1)) to t_m(k): i+ = ke_a i + ke_b v_e + kp_a p(k-km-3) + kp_b p(k-km-2) on each axis, P+ = F P F^T + Q.
 * 2. Information of the measurements on [i_d, i_q, b]: J = sum w h h^T, g = sum w h nu. One measurement for each terminal (_cf_term): the valid sample, or the mean of both samples.
 *    Sample j of terminal p at t_m + delta: z = amps - base - ripple, z^ = (h_d, h_q) . i(t_m + delta) + b,
 *    i(t_m + delta) = kk i + kdl v_e^ + (kdl - keb) p(k-km-2) + keb p(k-km-1) (v_e^: the prior, no information on v_e from the slope),
 *    h = (kk h_d, kk h_q, 1), (h_d, h_q) = (c_p . R(theta) e_d, c_p . R(theta) e_q) at the angle of the sample: the angle at t_m, turned by w_e kdt[p] (terminal) and -+ w_e kds (sample 0, 1), second order in the angle.
 *    The mean: z = (z_0 + z_1) / 2, z^ and h the means of the two samples, the weight 4 / (r_0 + r_1) (independent sample noise).
 * 3. Update (Woodbury form, M = {i_d, i_q, b}): A = I + J S (S = P_MM), x+ = x- + P_:M A^-1 g, P+ = P - P_:M (A^-1 J) P_M:. The same result as a scalar update of each measurement in turn.
 * 4. State of the controller at t_s: i_s = kc_a i + kc_b v_e + kc_ua p(k-km-2) + kc_ub p(k-km-1).
 * Returns the angle at t_m (s, c) for the fixed-frame output.
 */
static void __not_in_flash_func(_cf_update)(const float amps[SMOL_SERVO_PHASES][2], const smol_isense_sel_t* sel, float* s_m, float* c_m) {
	CTL_BM(0);
	const uint32_t km = _k.km;
	// 1. prediction to t_m(k)
	const float fa = _g.ke_a, fb = _g.ke_b;
	float* const P = _s.cP;
	const float ed = _s.ved, eq = _s.ve, xb = _s.cb;
	const float xd = fa * _s.ci_d + fb * ed + _g.kp_a * _s.ph_d[km + 2u] + _g.kp_b * _s.ph_d[km + 1u];
	const float xq = fa * _s.ci_q + fb * eq + _g.kp_a * _s.ph_q[km + 2u] + _g.kp_b * _s.ph_q[km + 1u];
	float n00, n01, n02, n03, n04, n11, n12, n13, n14, n22, n23, n24, n33, n34, n44;
	{
		const float p00 = P[0], p01 = P[1], p02 = P[2], p03 = P[3], p04 = P[4], p11 = P[5], p12 = P[6], p13 = P[7], p14 = P[8];
		const float p22 = P[9], p23 = P[10], p24 = P[11], p33 = P[12], p34 = P[13], p44 = P[14];
		const float g02 = fa * p02 + fb * p12, g03 = fa * p03 + fb * p13;
		n00 = fa * (fa * p00 + fb * p01) + fb * (fa * p01 + fb * p11) + _g.cq_ii;
		n01 = fa * p01 + fb * p11 + _g.cq_ie;
		n02 = fa * g02 + fb * g03;
		n03 = g03;
		n04 = fa * p04 + fb * p14;
		n11 = p11 + _g.cq_ee;
		n12 = fa * p12 + fb * p13;
		n13 = p13;
		n14 = p14;
		n22 = fa * (fa * p22 + fb * p23) + fb * (fa * p23 + fb * p33) + _g.cq_ii;
		n23 = fa * p23 + fb * p33 + _g.cq_ie;
		n24 = fa * p24 + fb * p34;
		n33 = p33 + _g.cq_ee;
		n34 = p34;
		n44 = p44 + _g.cq_b;
	}
	CTL_BM(1);
	// 2. information of the samples. The angle at t_m, the electrical speed.
	float sm, cm;
	const uint32_t ph_m = _el_phase(-_k.t_ci);
	_s.tm_ph = ph_m;
	_sincos(ph_m, &sm, &cm);
	*s_m = sm;
	*c_m = cm;
	const float we = (float)_k.np * _s.w;
	const float hw2 = 0.5f * we * we;
	// the voltages of the sample interval (d, q)
	const float uad = _s.ph_d[km + 1u], ubd = _s.ph_d[km], uaq = _s.ph_q[km + 1u], ubq = _s.ph_q[km];
	CTL_BM(2);
	float r[SMOL_SERVO_PHASES][2];
	smol_isense_ripple(sel, &_k.rip, r);
	CTL_BM(3);
	_cf_inf_t f = {0};
	const float rr = _k.r;
	const _cf_vec_t v = {xd, xq, ed + uad - rr * xd, eq + uaq - rr * xq, ubd - uad, ubq - uaq, xb};
	_cf_term(&f, 0u, cm, sm, we, hw2, amps, r, sel->ok[0], &v);
	_cf_term(&f, 1u, cm, sm, we, hw2, amps, r, sel->ok[1], &v);
	_cf_term(&f, 2u, cm, sm, we, hw2, amps, r, sel->ok[2], &v);
	const float j00 = f.j00, j01 = f.j01, j02 = f.j02, j11 = f.j11, j12 = f.j12, j22 = f.j22, g0 = f.g0, g1 = f.g1, g2 = f.g2;
	CTL_BM(4);
	// 3. A = I + J S, S = P_MM (M: i_d 0, i_q 2, b 4)
	const float s00 = n00, s01 = n02, s02 = n04, s11 = n22, s12 = n24, s22 = n44;
	const float a00 = 1.0f + j00 * s00 + j01 * s01 + j02 * s02;
	const float a01 = j00 * s01 + j01 * s11 + j02 * s12;
	const float a02 = j00 * s02 + j01 * s12 + j02 * s22;
	const float a10 = j01 * s00 + j11 * s01 + j12 * s02;
	const float a11 = 1.0f + j01 * s01 + j11 * s11 + j12 * s12;
	const float a12 = j01 * s02 + j11 * s12 + j12 * s22;
	const float a20 = j02 * s00 + j12 * s01 + j22 * s02;
	const float a21 = j02 * s01 + j12 * s11 + j22 * s12;
	const float a22 = 1.0f + j02 * s02 + j12 * s12 + j22 * s22;
	// A^-1 = adj(A) / det(A). det(A) = det(I + J S) >= 1 (J, S positive semidefinite).
	const float c00 = a11 * a22 - a12 * a21, c01 = a02 * a21 - a01 * a22, c02 = a01 * a12 - a02 * a11;
	const float c10 = a12 * a20 - a10 * a22, c11 = a00 * a22 - a02 * a20, c12 = a02 * a10 - a00 * a12;
	const float c20 = a10 * a21 - a11 * a20, c21 = a01 * a20 - a00 * a21, c22 = a00 * a11 - a01 * a10;
	const float di = 1.0f / (a00 * c00 + a01 * c10 + a02 * c20);
	// u = A^-1 g
	const float u0 = di * (c00 * g0 + c01 * g1 + c02 * g2);
	const float u1 = di * (c10 * g0 + c11 * g1 + c12 * g2);
	const float u2 = di * (c20 * g0 + c21 * g1 + c22 * g2);
	// T = A^-1 J (symmetric: the upper part)
	const float t00 = di * (c00 * j00 + c01 * j01 + c02 * j02);
	const float t01 = di * (c00 * j01 + c01 * j11 + c02 * j12);
	const float t02 = di * (c00 * j02 + c01 * j12 + c02 * j22);
	const float t11 = di * (c10 * j01 + c11 * j11 + c12 * j12);
	const float t12 = di * (c10 * j02 + c11 * j12 + c12 * j22);
	const float t22 = di * (c20 * j02 + c21 * j12 + c22 * j22);
	CTL_BM(5);
	// C = P_:M: row i is (n_i0, n_i2, n_i4) (rows i_d, v_ed, i_q, v_eq, b). x+ = x- + C u. D = C T, P+ = P - D C^T (the upper part).
	// Straight-line code (no loops, no arrays): the values stay in registers.
#define CF_X(c0, c1, c2) ((c0) * u0 + (c1) * u1 + (c2) * u2)
#define CF_D(c0, c1, c2, d0, d1, d2) \
	const float d0 = (c0) * t00 + (c1) * t01 + (c2) * t02; \
	const float d1 = (c0) * t01 + (c1) * t11 + (c2) * t12; \
	const float d2 = (c0) * t02 + (c1) * t12 + (c2) * t22
	const float yd = xd + CF_X(n00, n02, n04);
	const float yed = ed + CF_X(n01, n12, n14);
	const float yq = xq + CF_X(n02, n22, n24);
	const float yeq = eq + CF_X(n03, n23, n34);
	_s.cb = xb + CF_X(n04, n24, n44);
	_s.ci_d = yd;
	_s.ci_q = yq;
	_s.ved = yed;
	_s.ve = yeq;
	CF_D(n00, n02, n04, d00, d01, d02);
	CF_D(n01, n12, n14, d10, d11, d12);
	CF_D(n02, n22, n24, d20, d21, d22);
	CF_D(n03, n23, n34, d30, d31, d32);
	CF_D(n04, n24, n44, d40, d41, d42);
	CTL_BM(6);
	// the diagonal at least a small positive value (float rounding)
#define CF_P(n, dr0, dr1, dr2, c0, c1, c2) ((n) - ((dr0) * (c0) + (dr1) * (c1) + (dr2) * (c2)))
	P[0] = __builtin_fmaxf(CF_P(n00, d00, d01, d02, n00, n02, n04), 1e-12f);
	P[1] = CF_P(n01, d00, d01, d02, n01, n12, n14);
	P[2] = CF_P(n02, d00, d01, d02, n02, n22, n24);
	P[3] = CF_P(n03, d00, d01, d02, n03, n23, n34);
	P[4] = CF_P(n04, d00, d01, d02, n04, n24, n44);
	P[5] = __builtin_fmaxf(CF_P(n11, d10, d11, d12, n01, n12, n14), 1e-12f);
	P[6] = CF_P(n12, d10, d11, d12, n02, n22, n24);
	P[7] = CF_P(n13, d10, d11, d12, n03, n23, n34);
	P[8] = CF_P(n14, d10, d11, d12, n04, n24, n44);
	P[9] = __builtin_fmaxf(CF_P(n22, d20, d21, d22, n02, n22, n24), 1e-12f);
	P[10] = CF_P(n23, d20, d21, d22, n03, n23, n34);
	P[11] = CF_P(n24, d20, d21, d22, n04, n24, n44);
	P[12] = __builtin_fmaxf(CF_P(n33, d30, d31, d32, n03, n23, n34), 1e-12f);
	P[13] = CF_P(n34, d30, d31, d32, n04, n24, n44);
	P[14] = __builtin_fmaxf(CF_P(n44, d40, d41, d42, n04, n24, n44), 1e-12f);
#undef CF_X
#undef CF_D
#undef CF_P
	// 4. the state of the controller at t_s
	_s.kd = _g.kc_a * yd + _g.kc_b * yed + _g.kc_ua * uad + _g.kc_ub * ubd;
	_s.kq = _g.kc_a * yq + _g.kc_b * yeq + _g.kc_ua * uaq + _g.kc_ub * ubq;
	CTL_BM(7);
}

int __not_in_flash_func(smol_ctl_measure)(const float amps[SMOL_SERVO_PHASES][2], const smol_isense_sel_t* sel, float abort_a, smol_ctl_meas_t* m) {
	// overcurrent: the valid samples minus the baseline (smol_isense_check_a, the same as the loop check)
	for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p)
		_s.a[p] = smol_isense_check_a(amps[p], _s.base[p], sel->ok[p]);
	for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
		if (_absf(_s.a[p]) > abort_a)
			return (int)p;
	}
	float s, c;
	_cf_update(amps, sel, &s, &c);
	_kf_update();
	// the posterior at the mean sample time, in the frame of the estimate and in the fixed frame
	const float id = _s.ci_d, iq = _s.ci_q;
	m->id = id;
	m->iq = iq;
	const float i1 = id * c - iq * s, i2 = id * s + iq * c;
	m->i1 = i1;
	m->i2 = i2;
	// online offset estimate (smol_ctl_cfg_t off_est): the fixed-frame DC part of i - u / R is the offset error. The applied voltage of the last loop (its DC part has no delay).
	// The gain with the gate (off_gate) is from smol_ctl_control of the last loop, the same loop as u1, u2.
	if (_k.o_on) {
		const float g = _s.o_gk;
		const float o1 = _s.o1 + g * (i1 - _s.u1 * _k.r_inv);
		const float o2 = _s.o2 + g * (i2 - _s.u2 * _k.r_inv);
		_s.o1 = o1;
		_s.o2 = o2;
		_s.oc[0] = _k.kc[0][0] * o1 + _k.kc[0][1] * o2;
		_s.oc[1] = _k.kc[1][0] * o1 + _k.kc[1][1] * o2;
		_s.oc[2] = _k.kc[2][0] * o1 + _k.kc[2][1] * o2;
	}
	return -1;
}

// pulse correction (smol_ctl_cfg_t pulse, notes/stage2-lqg-plan.md 1.13): paused, not in the build (SMOL_CTL_PULSE 0). foc_set pulse 1 then has no effect.
#ifndef SMOL_CTL_PULSE
#define SMOL_CTL_PULSE 0
#endif
#if SMOL_CTL_PULSE
// the step model a measures the step per loop^2 of width. Width limit (loops), coast limit (loops), adaptation limits of a.
#define CTL_P_NMAX 64.0f
#define CTL_P_COAST 400u
#define CTL_P_AMIN (1.0f / 64.0f)
#define CTL_P_AMAX 16.0f

/**
 * Pulse correction at hold. Returns the current demand: i_dem of the law, or the pulse, or the known load current in the coast to the stop.
 * Pulse and coast use i_l of the pulse start, and the stop sets i_l back to it.
 * Wait: after p_set loops in the stick state, the measured step (e_x before - e_x now) corrects a of the pulse direction, then a pulse if |e_x| > p_tol.
 * One a for each direction: a load torque (or a load estimate i_l that the stick state keeps from the last motion) makes the steps different.
 */
static float __no_inline_not_in_flash_func(_pulse)(float i_dem, float i_known, float acc, float w_ref, float ex) {
	if (_s.stk)
		_s.p_sl += 1u;
	else
		_s.p_sl = 0u;
	if ((acc != 0.0f) || (w_ref != 0.0f)) {
		// the reference moves: no correction, no step measurement
		_s.p_ph = 0u;
		_s.p_meas = false;
		return i_dem;
	}
	if ((_s.p_ph == 2u) && _s.stk) {
		// stop: i_l back to the value before the pulse (the load did not change in the pulse, the slip updates of i_l are pulse model errors)
		_s.p_ph = 0u;
		_s.p_meas = true;
		_s.kl = _s.p_kl;
	}
	if ((_s.p_ph == 0u) && (_s.p_sl >= _k.p_set)) {
		if (_s.p_meas) {
			_s.p_meas = false;
			const float st = (_s.p_ex > 0.0f) ? (_s.p_ex - ex) : (ex - _s.p_ex);
			float* const a = &_s.p_a[(_s.p_ex > 0.0f) ? 1 : 0];
			const float r = __builtin_fminf(__builtin_fmaxf(st / (*a * _s.p_n * _s.p_n), 0.25f), 4.0f);
			*a = __builtin_fminf(__builtin_fmaxf(*a * _sqrt(r), CTL_P_AMIN * _k.p_a0), CTL_P_AMAX * _k.p_a0);
			// the width at the limit and a small step: the height is too low for the static friction
			if ((_s.p_n >= CTL_P_NMAX) && (st < 0.25f * _absf(_s.p_ex)))
				_s.p_i = __builtin_fminf(1.25f * _s.p_i, _k.i_max);
		}
		const float ae = _absf(ex);
		if (ae > _k.p_tol) {
			_s.p_n = __builtin_fminf(__builtin_fmaxf(_sqrt(ae / _s.p_a[(ex > 0.0f) ? 1 : 0]), 1.0f), CTL_P_NMAX);
			_s.p_ex = ex;
			_s.p_kl = _s.kl;
			_s.p_ph = 1u;
			_s.p_k = 0u;
			_s.p_cnt += 1u;
		}
	}
	if (_s.p_ph == 1u) {
		// full height for floor(n) loops, then the fraction of n for one loop
		const float k = (float)_s.p_k;
		const float h = (k + 1.0f <= _s.p_n) ? _s.p_i : (_s.p_n - k) * _s.p_i;
		_s.p_k += 1u;
		if ((float)_s.p_k >= _s.p_n) {
			_s.p_ph = 2u;
			_s.p_k = 0u;
		}
		return _clampf(i_known + _s.p_kl + ((_s.p_ex > 0.0f) ? h : -h), _k.i_max);
	}
	if (_s.p_ph == 2u) {
		_s.p_k += 1u;
		if (_s.p_k > CTL_P_COAST) {
			// no stop: back to the law, no step measurement
			_s.p_ph = 0u;
			return i_dem;
		}
		return _clampf(i_known + _s.p_kl, _k.i_max);
	}
	return i_dem;
}
#endif

void __not_in_flash_func(smol_ctl_control)(bool cur_only, float i_set, float acc, float ex, float w_ref, float i_det, const float pv[4], smol_bridge_out_t* out, smol_ctl_res_t* r) {
	const smol_ctl_gain_t* const g = &_g;
	const float wm = _s.w;
	// limits of i_dem: i_max, and the motor power kp R i^2 + kt wm i at most P: i_hi = (D - b) / (2 kp R) > 0, i_lo = (D + b) / (2 kp R) (the magnitude of the negative limit),
	// b = kt wm, D = sqrt(b^2 + 4 kp R P). Braking (wm i < 0) gives mechanical power back, thus a larger limit than in the motor direction.
	float i_hi = _k.i_max, i_lo = _k.i_max;
	const float pc4 = _k.p_c4;
	if (pc4 > 0.0f) {
		const float b = _k.kt * wm;
		const float d = _sqrt(b * b + pc4);
		i_hi = __builtin_fminf((d - b) * _k.p_h, i_hi);
		i_lo = __builtin_fminf((d + b) * _k.p_h, i_lo);
	}
	// known load current: the detent and ripple feedforward, and the friction on the reference speed (not in the current law)
	float i_known = i_det;
	float i_fr = 0.0f, i_a = 0.0f;
	if (!cur_only && _k.drag_on) {
		i_fr = _drag(w_ref);
		i_known += i_fr;
	}
	// the known load of the mechanical filter: the same. Stick state: _kf_predict adds the friction (sign form) or holds the rotor
	const float i_model = _k.stick ? i_det : i_known;
	// LQR: q axis on the current demand i_dem (limit i_max), d axis to zero current
	float i_dem;
	float vq;
	if (cur_only) {
		i_dem = _clamp2(i_set, i_lo, i_hi);
		vq = g->lc_g * i_dem - g->lc_f[0] * _s.kq - g->lc_f[1] * (_s.p_q + _s.ve) - _s.ve;
	}
	else {
		// the motion part in A for J_0, times J / J_0 = 1 + delta: the same closed loop motion for each J
		const float jr = 1.0f + _s.dj;
		// i_ref in one expression (as before the trace column i_a): the compiler can then use one multiply-add, and the result stays the same
		const float ka = g->j_kt * jr * _k.k_w * CTL_FLOOP;
		i_a = ka * acc;
		float i_ref = ka * acc + i_known + _s.kl;
		// hold integrator: in the stick state it increases the current until the rotor breaks away (no dead band of the static friction), in the slip state it decays
		if (_k.h_ki > 0.0f) {
			if (_s.stk) {
				if (_absf(ex) > _k.h_tol)
					_s.i_h = _clampf(_s.i_h + _k.h_ki * ex, _k.i_max);
			}
			else
				_s.i_h *= _k.h_dec;
			i_ref += _s.i_h;
		}
		i_dem = _clamp2(i_ref - jr * (g->lq_f[2] * (-_k.c2r * ex) + g->lq_f[3] * (wm - w_ref)) * g->lq_gi, i_lo, i_hi);
#if SMOL_CTL_PULSE
		if (_k.pls)
			i_dem = _clamp2(_pulse(i_dem, i_known, acc, w_ref, ex), i_lo, i_hi);
#endif
		// inductive voltage feedforward: the voltage reference of the planned current i_ff (acceleration, detent, friction) from the plan of the next 2 loops.
		// The LQR model i+ = a i + b (p + v_e), p+ = u: along the plan, p_ref[k] = (i_ff[k+1] - a i_ff[k]) / b and u_ref[k] = p_ref[k+1] (v_e apart).
		// The law with these references minus the law g i_ff = (f_i + R (1 + f_p)) i_ff gives ((f_p + 1 - a) d1 + d2) / b, d1 = i_ff[k+1] - i_ff[k], d2 = i_ff[k+2] - i_ff[k+1].
		// Each change has a limit (no large voltage at a step of the friction feedforward).
		const float fr1 = _k.drag_on ? _drag(pv[2]) : 0.0f;
		const float fr2 = _k.drag_on ? _drag(pv[3]) : 0.0f;
		const float d1 = _clampf(ka * (pv[0] - acc) + _s.ddet + (fr1 - i_fr), _k.lff_d);
		const float d2 = _clampf(ka * (pv[1] - pv[0]) + _s.ddet + (fr2 - fr1), _k.lff_d);
		vq = g->lq_g * i_dem - g->lq_f[0] * _s.kq - g->lq_f[1] * (_s.p_q + _s.ve) - _s.ve + _k.lf1 * d1 + _k.lf2 * d2;
	}
	const float vd = -g->lc_f[0] * _s.kd - g->lc_f[1] * (_s.p_d + _s.ved) - _s.ved;

	// decoupling and EMF on the estimated currents, |u| <= ulim, then the output in the frame of the next loop.
	// emf_a: the decoupling at the speed of the output time (w^ + a_ref t_out). Else w^ (the state time): the EMF error n_p psi a t_out goes to v_e with a lag, and thus to i_q^ (a J bias).
	const float we = (float)_k.np * wm;
	// offset estimate gain of the next smol_ctl_measure: the gate (off_gate) on the measured speed and the reference speed (the measured speed in the current-only mode).
	// A gate that is not in use has the limit 0 (always open).
	const float wr_e = (float)_k.np * (cur_only ? wm : w_ref);
	_s.o_gk = (__builtin_fminf(__builtin_fabsf(we) - _k.o_wl_m, __builtin_fabsf(wr_e) - _k.o_wl_r) >= 0.0f) ? _k.o_g : 0.0f;
	const float we_u = (_k.emf_a && !cur_only) ? (float)_k.np * (wm + acc * _k.c2r * CTL_FLOOP * CTL_FLOOP * _k.t_out) : we;
	const float dec_d = we_u * _k.l * _s.kq;
	const float dec_q = we_u * (_k.l * _s.kd + _k.psi);
	float ud = vd - dec_d;
	float uq = vq + dec_q;
	const float m2 = ud * ud + uq * uq;
	float um = _sqrt(m2);
	// |u| <= ulim: the scale ulim / max(|u|, ulim) in each loop (1 below the limit): the same work in each loop
	const bool sat = (um > _k.ulim);
	const float sc = _k.ulim / (sat ? um : _k.ulim);
	ud *= sc;
	uq *= sc;
	um = sat ? _k.ulim : um;
	const float s = _s.fr_s, c = _s.fr_c;
	const float u1 = ud * c - uq * s, u2 = ud * s + uq * c;
	// offset estimate (off_src 4): minus psi d/dt (cos, sin) of the output angle, as a difference to the last loop. o_kq: psi / T, 0 in the first loop after the FOC start (no last angle).
	const float kq = _s.o_kq;
	_s.u1 = u1 - kq * (c - _s.o_pc);
	_s.u2 = u2 - kq * (s - _s.o_ps);
	_s.o_pc = c;
	_s.o_ps = s;
	_s.o_kq = _k.o_kp;
	smol_ctl_out_uv(out, u1, u2, we, um);

	// J sensitivity: a_ref with the gate factor: 0 below j_gate, linear to 1 at 2 j_gate
	const float a_j = acc * _k.c2r * CTL_FLOOP * CTL_FLOOP * __builtin_fminf(__builtin_fmaxf((_absf(w_ref) - _k.j_gw) * _k.j_gbi, 0.0f), 1.0f);
	// J noise from the motion: the delta random walk proportional to |a_ref| and (ReLU) above the threshold speed, the acceleration noise (inverse ReLU) below it
	float q_j = g->q_r, q_a = 0.0f;
	{
		const float a_r = acc * _k.c2r * CTL_FLOOP * CTL_FLOOP;
		if (_k.j_an2i > 0.0f)
			q_j *= a_r * a_r * _k.j_an2i;
		if (_k.j_wth > 0.0f) {
			const float aw = _absf(w_ref);
			q_j *= __builtin_fminf(__builtin_fmaxf((aw - _k.j_wth) * _k.j_wwi, 0.0f), 1.0f);
			const float lo = 1.0f - aw * _k.j_wthi;
			if ((_k.j_lo2 > 0.0f) && (lo > 0.0f))
				q_a = a_r * a_r * _k.j_lo2 * lo * lo;
		}
	}
	// Kalman prediction: the voltages of the last loop act in this loop. Then the applied (limited) voltages, without the decoupling, for the next loop.
	_kf_predict(i_model, a_j, q_j, q_a);
	_s.p_d = ud + dec_d;
	_s.p_q = uq - dec_q;
	// voltage history of the current filter: p(k-1) .. p(k-4) at the next loop. No shift loop: GCC makes a memmove call of it (flash).
	_s.ph_d[3] = _s.ph_d[2];
	_s.ph_d[2] = _s.ph_d[1];
	_s.ph_d[1] = _s.ph_d[0];
	_s.ph_q[3] = _s.ph_q[2];
	_s.ph_q[2] = _s.ph_q[1];
	_s.ph_q[1] = _s.ph_q[0];
	_s.ph_d[0] = _s.p_d;
	_s.ph_q[0] = _s.p_q;
	r->i_dem = i_dem;
	if (((i_dem >= i_hi) && (i_hi < _k.i_max)) || ((i_dem <= -i_lo) && (i_lo < _k.i_max)))
		_s.p_lim_n += 1u;
	r->um = um;
	r->sat = sat;
	r->i_a = i_a;
	r->i_fr = i_fr;
}

/**
 * Core 0
 */
void smol_ctl_sin_init(void) {
	if (_sin_ready)
		return;
	for (uint32_t i = 0; i <= CTL_SIN_N; ++i)
		_sin_tab[i] = sinf(CTL_TWO_PI * (float)i / (float)CTL_SIN_N);
	_sin_ready = true;
}

#ifdef SMOL_CTL_BENCH
// Bench (core 0, the FOC must be off): cycles of the current filter with test values (DWT cycle counter, interrupts off). Saves and restores the filter data.
// c[0]: _cf_update, c[1]: smol_ctl_measure, c[2]: smol_isense_ripple. Each the minimum and the mean of n calls.
#define CTL_DWT_CTRL (*(volatile uint32_t*)0xE0001000u)
#define CTL_DWT_CYCCNT (*(volatile uint32_t*)0xE0001004u)
#define CTL_DEMCR (*(volatile uint32_t*)0xE000EDFCu)
void smol_ctl_bench(uint32_t n, uint32_t c_min[3], float c_mean[3]) {
	static smol_ctl_k_t k0;
	static smol_ctl_gain_t g0;
	static smol_ctl_state_t s0;
	k0 = _k;
	g0 = _g;
	s0 = _s;
	smol_ctl_sin_init();
	_k.three = true;
	_k.np = 4u;
	_k.km = 1u;
	_k.t_ci = 60e-6f;
	_k.kds = SMOL_ISENSE_SAMPLE_DT_S;
	_k.r = 0.95f;
	const float kc[3][2] = {{1.0f, 0.0f}, {-0.5f, 0.8660254f}, {-0.5f, -0.8660254f}};
	for (int p = 0; p < 3; ++p) {
		_k.kc[p][0] = kc[p][0];
		_k.kc[p][1] = kc[p][1];
		_k.kdt[p] = 1e-7f * (float)(p - 1);
		// sample 0 at -kds, sample 1 at +kds: index 1 and 2, the mean at index 0 and 3
		const float d = SMOL_ISENSE_SAMPLE_DT_S;
		for (int k = 0; k < 4; ++k) {
			smol_ctl_tmeas_t* const t = &_k.km_t[p][k];
			const float sg = (k == 1) ? -1.0f : ((k == 2) ? 1.0f : 0.0f);
			const float ka = _k.kdt[p] + sg * d;
			t->kk = 1.0f - 0.95f * sg * d / 0.27e-3f;
			t->kdl = sg * d / 0.27e-3f;
			t->keb = (k == 1) ? 0.0f : ((k == 2) ? d / 0.27e-3f : 0.5f * d / 0.27e-3f);
			t->za = (k == 1) ? 1.0f : ((k == 3) ? 0.5f : 0.0f);
			t->zb = (k == 2) ? 1.0f : ((k == 3) ? 0.5f : 0.0f);
			t->ka = ka;
			t->kb2 = ka * ka + ((k == 1) || (k == 2) ? 0.0f : d * d);
			t->kg = (k == 3) ? d : 0.0f;
		}
		_k.dkk[p] = -0.95f * d / 0.27e-3f;
		_k.dkl[p] = d / 0.27e-3f;
		_k.dkb[p] = 0.5f * d / 0.27e-3f;
		_s.cw[p][0] = 0.0f;
		_s.cw[p][1] = _s.cw[p][2] = 1.0f / 0.0012f;
		_s.cw[p][3] = 2.0f / 0.0012f;
		_s.base[p][0] = _s.base[p][1] = 0.01f;
	}
	smol_isense_rip_init(&_k.rip, true, true, 0u, 1u, 2u, 20.0f, 0.27e-3f, 30.0f);
	_g.ke_a = 0.84f;
	_g.ke_b = 0.17f;
	_g.kp_a = 0.02f;
	_g.kp_b = 0.15f;
	_g.kc_a = 0.8f;
	_g.kc_b = 0.2f;
	_g.kc_ua = 0.1f;
	_g.kc_ub = 0.1f;
	_g.cq_ii = 0.0086f;
	_g.cq_ie = 1e-5f;
	_g.cq_ee = 5e-7f;
	_g.cq_b = 5e-7f;
	_g.cp0_e = 0.25f;
	_s.w = 30.0f;
	_s.valid = false;
	for (int i = 0; i < 15; ++i)
		_s.cP[i] = ((i == 0) || (i == 9) || (i == 14)) ? 1e-3f : (((i == 5) || (i == 12)) ? 0.25f : 0.0f);
	_s.ci_d = _s.ci_q = _s.cb = _s.ved = _s.ve = 0.0f;
	_s.tz[0] = _s.tz[1] = _s.tz[2] = 0.0f;
	_s.tm_ph = 0u;
	for (int i = 0; i < 4; ++i)
		_s.ph_d[i] = _s.ph_q[i] = 0.1f;
	smol_isense_sel_t sel;
	for (int p = 0; p < 3; ++p) {
		sel.ok[p] = SMOL_ISENSE_BOTH;
		sel.cc0[p] = (uint16_t)(600 + 10 * p);
		for (int q = 0; q < 3; ++q)
			sel.cc[p][q] = (uint16_t)(600 + 10 * q);
	}
	float amps[3][2] = {{0.11f, 0.12f}, {-0.05f, -0.06f}, {-0.04f, -0.05f}};
	CTL_DEMCR |= (1u << 24);
	CTL_DWT_CTRL |= 1u;
	uint32_t sum[3] = {0, 0, 0};
	uint32_t sec[7] = {0, 0, 0, 0, 0, 0, 0};
	for (int t = 0; t < 3; ++t)
		c_min[t] = 0xffffffffu;
	for (uint32_t i = 0; i < n; ++i) {
		amps[0][0] = (i & 1u) ? 0.11f : 0.10f;
		float s, c, r[3][2];
		smol_ctl_meas_t m;
		const uint32_t irq = save_and_disable_interrupts();
		const uint32_t t0 = CTL_DWT_CYCCNT;
		_cf_update(amps, &sel, &s, &c);
		const uint32_t t1 = CTL_DWT_CYCCNT;
		for (int b = 0; b < 7; ++b)
			sec[b] += _bm[b + 1] - _bm[b];
		(void)smol_ctl_measure(amps, &sel, 10.0f, &m);
		const uint32_t t2 = CTL_DWT_CYCCNT;
		smol_isense_ripple(&sel, &_k.rip, r);
		const uint32_t t3 = CTL_DWT_CYCCNT;
		restore_interrupts(irq);
		const uint32_t d[3] = {t1 - t0, t2 - t1, t3 - t2};
		for (int t = 0; t < 3; ++t) {
			sum[t] += d[t];
			c_min[t] = (d[t] < c_min[t]) ? d[t] : c_min[t];
		}
	}
	for (int t = 0; t < 3; ++t)
		c_mean[t] = (float)sum[t] / (float)n;
	info_println("ctl_bench: _cf_update sections (mean cycles): prediction %.1f, angle %.1f, ripple %.1f, samples %.1f, A and inverse %.1f, D and x %.1f, P and kc %.1f",
		(double)sec[0] / n, (double)sec[1] / n, (double)sec[2] / n, (double)sec[3] / n, (double)sec[4] / n, (double)sec[5] / n, (double)sec[6] / n);
	// output frame, detent feedforward (det_h 6: the harmonic from its own sincos), INL: cycles with random angles and speeds, the largest error of the frame sin and cos
	// against sinf and cosf (the electrical angle in double), and checksums of det_y and INL (old and new code: the same within the rounding)
	{
		_k.det_on = true;
		_k.det_h4 = false;
		_k.det_sub = true;
		_k.det_h = 6u;
		_k.det_hs = 3u;
		_k.det_dph = 0.123f;
		_k.det_cd = cosf(6.2831853f * 0.123f);
		_k.det_sd = sinf(6.2831853f * 0.123f);
		for (int h = 0; h < 6; ++h) {
			_k.h_a[h] = 0.01f * (float)(h + 1);
			_k.h_b[h] = -0.02f * (float)(h + 1);
			_k.hd_a[h] = 1e-4f * (float)(h + 1);
			_k.hd_b[h] = 2e-4f * (float)(h + 1);
		}
		for (int i = 0; i < SMOL_INL_N; ++i)
			_k.inl[i] = 0.1f * (float)(i + 1);
		_k.theta0 = 0.37f;
		_k.t_out = 279e-6f;
		_k.np = 4u;
		_phase_consts();
		uint32_t x = 7u;
		uint32_t fs[3] = {0, 0, 0}, fm[3] = {0xffffffffu, 0xffffffffu, 0xffffffffu};
		double e_max = 0.0, y_sum = 0.0, z_sum = 0.0;
		for (uint32_t i = 0; i < n; ++i) {
			x = x * 1664525u + 1013904223u;
			_s.est_i = (int32_t)(x >> 6) - (1 << 25);
			x = x * 1664525u + 1013904223u;
			_s.est_f = (float)(x >> 8) * (1.0f / 16777216.0f);
			x = x * 1664525u + 1013904223u;
			_s.w = ((float)(x >> 8) * (1.0f / 16777216.0f) - 0.5f) * 1000.0f;
			const uint32_t raw = (x >> 3) & 0x3fffu;
			const uint32_t irq = save_and_disable_interrupts();
			const uint32_t t0 = CTL_DWT_CYCCNT;
			smol_ctl_frame();
			const uint32_t t1 = CTL_DWT_CYCCNT;
			// the empty asm statements keep each call between its two cycle reads (the calls have no side effects:
			// without them the compiler can move the calls)
			uint32_t rw = raw;
			__asm volatile("" ::: "memory");
			const float y = smol_ctl_det_y();
			__asm volatile("" : : "r"(y) : "memory");
			const uint32_t t2 = CTL_DWT_CYCCNT;
			__asm volatile("" : "+r"(rw) : : "memory");
			const float z = _inl(rw);
			__asm volatile("" : : "r"(z) : "memory");
			const uint32_t t3 = CTL_DWT_CYCCNT;
			restore_interrupts(irq);
			const uint32_t d[3] = {t1 - t0, t2 - t1, t3 - t2};
			for (int t = 0; t < 3; ++t) {
				fs[t] += d[t];
				fm[t] = (d[t] < fm[t]) ? d[t] : fm[t];
			}
			y_sum += (double)y;
			z_sum += (double)z;
			const double mi = (double)(((uint32_t)_s.est_i) & 0x3fffu);
			double ph = (double)_k.np * (mi + (double)_s.est_f + (double)_s.w * (double)_k.t_out * (double)_k.r2c) / (double)CTL_CPT - (double)_k.theta0;
			ph -= floor(ph);
			const double es = fabs((double)_s.fr_s - sin(6.283185307179586 * ph)), ec = fabs((double)_s.fr_c - cos(6.283185307179586 * ph));
			e_max = (es > e_max) ? es : e_max;
			e_max = (ec > e_max) ? ec : e_max;
		}
		info_println("ctl_bench: cycles min / mean: smol_ctl_frame %u / %.1f, smol_ctl_det_y (det_h 6, with h 3 and 9) %u / %.1f, _inl %u / %.1f. Frame sin, cos error max %.2e. Checksums det_y %.6f, inl %.6f",
			(unsigned)fm[0], (double)fs[0] / n, (unsigned)fm[1], (double)fs[1] / n, (unsigned)fm[2], (double)fs[2] / n, e_max, y_sum, z_sum);
	}
	_k = k0;
	_g = g0;
	_s = s0;
}
#endif

bool smol_ctl_set_p_max(float p_w) {
	if (!(_k.p_h > 0.0f)) {
		_k.p_c4 = 0.0f;
		return false;
	}
	// 4 kp R P = 2 P / p_h
	_k.p_c4 = (p_w > 0.0f) ? 2.0f * p_w / _k.p_h : 0.0f;
	return true;
}

void smol_ctl_reset(void) {
	memset(&_s, 0, sizeof(_s));
}

void smol_ctl_j_est(float* j, float* sd) {
	const float d = *(volatile float*)&_s.dj;
	const float p33 = *(volatile float*)&_s.P[9];
	*j = 1e7f * _k.j0 * (1.0f + d);
	*sd = 1e7f * _k.j0 * sqrtf(fmaxf(p33, 0.0f));
}

int smol_ctl_prepare(const smol_motor_param_t* mp, const smol_ctl_cfg_t* c, float vb, const char* tag) {
	const smol_motor_param_t m = *mp;
	smol_ctl_sin_init();
	// the terminals of stage 2 (smol_motor_dyn.c, _prepare_common), with its phase sequence (dyn_set seq)
	_k.three = (m.phases == 3u);
	if (_k.three) {
		_k.ta = 0u;
		_k.tb = m.seq ? 2u : 1u;
		_k.tc = m.seq ? 1u : 2u;
		_k.ts = _k.tb;
	}
	else {
		_k.ts = m.shared;
		_k.ta = (m.shared == 0u) ? 1u : 0u;
		_k.tc = (m.shared == 2u) ? 1u : 2u;
		if (m.seq) {
			// terminals a and c swapped
			const uint32_t t = _k.ta;
			_k.ta = _k.tc;
			_k.tc = t;
		}
		_k.tb = _k.ts;
	}
	_k.np = m.np;
	_k.theta0 = m.theta0;
	for (int i = 0; i < SMOL_INL_N; ++i)
		_k.inl[i] = m.inl[i];
	_k.l = m.l;
	// PWM ripple of the current samples: model L (2-phase: winding, 3-phase: per phase), VBUS
	{
		smol_edge_delay_t ed;
		smol_servo_edge_delay(&ed);
		smol_isense_rip_init(&_k.rip, c->pwm_rip, _k.three, _k.ta, _k.tb, _k.tc, vb, m.l, ed.mean_ns);
	}
	_k.psi = m.psi;
	_k.cc_per_v = CTL_CC_FULL / vb;
	// all 3 terminals in cc 25..1225 (CTL_CC_MIN..MAX), no margin: 2-phase |u| <= sqrt(2) (625 - 25) / 1250 VBUS (0.68 VBUS)
	// 3-phase: |u_alpha beta| <= (cc range) / sqrt 3 with the common voltage of figure 12 (_out_k, the same as stage 2, 0.55 VBUS)
	if (_k.three)
		_k.ulim = 0.57735027f * (CTL_CC_MAX - CTL_CC_MIN) / CTL_CC_FULL * vb;
	else
		_k.ulim = 1.41421356f * (CTL_CC_ZERO - CTL_CC_MIN) / CTL_CC_FULL * vb;
	_k.kt = (_k.three ? 1.5f : 1.0f) * (float)m.np * m.psi;
	_k.k_w = CTL_TWO_PI * CTL_FLOOP / (float)CTL_CPT;
	_k.c2r = CTL_TWO_PI / (float)CTL_CPT;
	_k.r2c = (float)CTL_CPT / CTL_TWO_PI;
	_k.r = m.r;
	// motor power limit: off until smol_ctl_set_p_max
	_k.p_c4 = 0.0f;
	_k.p_h = (m.r > 0.0f) ? 1.0f / (2.0f * (_k.three ? 1.5f : 1.0f) * m.r) : 0.0f;
	{
		// output advance 1.5 loops from the state. A dyn_set t_adv_us (not the timing value) shifts only the output: t_out + (t_adv - timing).
		smol_loop_timing_t lt;
		smol_servo_loop_timing(&lt);
		const double t_s = 1e-9 * (double)lt.u_time_ns - 1.5 / (double)CTL_FLOOP;
		const double t_adv_timing = 1e-9 * (double)(lt.enc_age_ns + lt.u_time_ns);
		_k.t_out = (float)(1.5 / (double)CTL_FLOOP + ((double)m.t_adv - t_adv_timing));
		_k.t_ref_ns = (int32_t)lround(1e9 * t_s);
		if (fabs((double)m.t_adv - t_adv_timing) > 1e-6)
			warn_println("%s: t_adv %.1f us is not the timing value %.1f us: the output angle moves by %.1f us", tag, 1e6 * (double)m.t_adv, 1e6 * t_adv_timing, 1e6 * ((double)m.t_adv - t_adv_timing));
		const double i_age = ((double)lt.i_age_ns[0] + (double)lt.i_age_ns[1] + (double)lt.i_age_ns[2]) / 3.0;
		// current filter (notes/foc-servo.md 9): the mean sample time t_m is tau = (km + phi) T before the state (i_delay), km 0 or 1
		const double tl = 1.0 / (double)CTL_FLOOP;
		const double tau = c->i_delay ? t_s + 1e-9 * i_age : 0.0;
		if ((tau < 0.0) || (tau >= 2.0 * tl)) {
			err_println("%s: the mean current sample time %.1f us before the state is outside 0 .. 2 loops", tag, 1e6 * tau);
			return -1;
		}
		_k.t_ci = (float)tau;
		_k.km = (uint32_t)floor(tau / tl);
		const double phi_t = tau - (double)_k.km * tl;
		// terminal vectors: 3-phase, the inverse amplitude-invariant Clarke. 2-phase: ta i1, tc i2, ts -(i1 + i2).
		for (int p = 0; p < SMOL_SERVO_PHASES; ++p)
			_k.kc[p][0] = _k.kc[p][1] = 0.0f;
		if (_k.three) {
			_k.kc[_k.ta][0] = 1.0f;
			_k.kc[_k.tb][0] = -0.5f; _k.kc[_k.tb][1] = 0.86602540f;
			_k.kc[_k.tc][0] = -0.5f; _k.kc[_k.tc][1] = -0.86602540f;
		}
		else {
			_k.kc[_k.ta][0] = 1.0f;
			_k.kc[_k.tc][1] = 1.0f;
			_k.kc[_k.ts][0] = -1.0f; _k.kc[_k.ts][1] = -1.0f;
		}
		// sample times after t_m (skew): the terminal mean time (an older sample is earlier), -+ PWM / 4 for samples 0 and 1. skew 0: all at t_m.
		const double ds = c->skew ? (double)SMOL_ISENSE_SAMPLE_DT_S : 0.0;
		_k.kds = (float)ds;
		const double rr = (double)m.r, ll = (double)m.l;
		for (int p = 0; p < SMOL_SERVO_PHASES; ++p) {
			const double dtp = c->skew ? -1e-9 * ((double)lt.i_age_ns[p] - i_age) : 0.0;
			_k.kdt[p] = (float)dtp;
			double kk2[2], kdl2[2], keb2[2];
			for (int j = 0; j < 2; ++j) {
				const double d = dtp + (j ? ds : -ds);
				// the voltage p(k-km-2) acts from phi T - T to phi T after t_m, p(k-km-1) after phi T
				if ((d <= phi_t - tl) || (d >= phi_t + tl)) {
					err_println("%s: current sample %d of terminal %d at %.1f us after the mean sample time: outside the voltage history", tag, j, p, 1e6 * d);
					return -1;
				}
				// p(k-km-2) for min(d, phi_t) (d < 0: d), p(k-km-1) for the rest (eb). kk = 1 - R kdl: the filter uses it (_cf_vec_t).
				const double eb = (d < 0.0) ? 0.0 : fmax(d - phi_t, 0.0);
				kk2[j] = 1.0 - rr * d / ll;
				kdl2[j] = d / ll;
				keb2[j] = eb / ll;
			}
			// index ok: 1 sample 0, 2 sample 1, 3 the mean (and 0: the mean values, weight 0)
			for (int k = 0; k < 4; ++k) {
				smol_ctl_tmeas_t* const t = &_k.km_t[p][k];
				const bool one = (k == SMOL_ISENSE_S0) || (k == SMOL_ISENSE_S1);
				const int j = (k == SMOL_ISENSE_S1) ? 1 : 0;
				const double ka = one ? dtp + (j ? ds : -ds) : dtp;
				t->kk = (float)(one ? kk2[j] : 0.5 * (kk2[0] + kk2[1]));
				t->kdl = (float)(one ? kdl2[j] : 0.5 * (kdl2[0] + kdl2[1]));
				t->keb = (float)(one ? keb2[j] : 0.5 * (keb2[0] + keb2[1]));
				t->za = (k == SMOL_ISENSE_S0) ? 1.0f : ((k == SMOL_ISENSE_BOTH) ? 0.5f : 0.0f);
				t->zb = (k == SMOL_ISENSE_S1) ? 1.0f : ((k == SMOL_ISENSE_BOTH) ? 0.5f : 0.0f);
				t->ka = (float)ka;
				t->kb2 = (float)(ka * ka + (one ? 0.0 : ds * ds));
				t->kg = (k == SMOL_ISENSE_BOTH) ? (float)ds : 0.0f;
			}
			_k.dkk[p] = (float)(0.5 * (kk2[1] - kk2[0]));
			_k.dkl[p] = (float)(0.5 * (kdl2[1] - kdl2[0]));
			_k.dkb[p] = (float)(0.5 * (keb2[1] - keb2[0]));
		}
		// sample noise: lower limit LSB^2 / 12 (ADC quantization at the sense gain), the model error kf_i
		const double lsb = (double)ADC_REF_VOLTAGE / 4095.0 / ((double)smol_drv_isense_gain() * (double)ISENSE_R);
		_k.r_min = (float)(lsb * lsb / 12.0);
		_k.r_add = c->kf_i * c->kf_i;
		info_println("%s: timing: state %.1f us after the loop wrap, encoder delay t_enc %.1f us, current time %.1f us before the state (%s), skew %s, output %.1f us after the state",
			tag, 1e6 * t_s, 1e6 * (1e-9 * (double)lt.enc_age_ns + t_s), 1e6 * (double)_k.t_ci, c->i_delay ? "i_delay on" : "i_delay off: 0", c->skew ? "on" : "off", 1e6 * (double)_k.t_out);
	}
	_k.j0 = m.j;
	_k.j_on = c->j_adapt;
	_k.emf_a = c->emf_a;
	_k.o_on = c->off_est;
	_k.o_g = CTL_DT / __builtin_fmaxf(c->off_tau, 0.01f);
	const float o_wmin = CTL_TWO_PI * c->off_wmin;
	_k.o_wl_m = (c->off_gate != 1) ? o_wmin : 0.0f;
	_k.o_wl_r = (c->off_gate != 0) ? o_wmin : 0.0f;
	_k.o_kp = (c->off_src == 4) ? _k.psi * CTL_FLOOP : 0.0f;
	_k.r_inv = 1.0f / _k.r;
	_k.j_gw = (c->j_gate > 0.0f) ? CTL_TWO_PI * c->j_gate : -1.0f;
	_k.j_gbi = (c->j_gate > 0.0f) ? 1.0f / (CTL_TWO_PI * c->j_gate) : 1.0f;
	_k.j_an2i = (c->j_an > 0.0f) ? 1.0f / ((CTL_TWO_PI * c->j_an) * (CTL_TWO_PI * c->j_an)) : 0.0f;
	_k.j_wth = CTL_TWO_PI * c->j_wth;
	_k.j_wwi = 1.0f / (CTL_TWO_PI * __builtin_fmaxf(c->j_ww, 1e-3f));
	_k.j_wthi = (c->j_wth > 0.0f) ? 1.0f / (CTL_TWO_PI * c->j_wth) : 0.0f;
	_k.j_lo2 = c->j_lo * c->j_lo;
	if (_design(&m, c, &_g, true, tag) != 0)
		return -1;
	// exact form of the current model (notes/stage2-lqg-plan.md 1.33): lf1 = l_ff (f_p + 1 - a) / b, lf2 = l_ff / b
	_k.lf1 = c->l_ff * (_g.lq_f[1] + 1.0f - _g.ke_a) / _g.ke_b;
	_k.lf2 = c->l_ff / _g.ke_b;
	_k.lff_d = 2000.0f / CTL_FLOOP;
	_k.drag_on = c->drag_ff;
	_k.drag_c = m.tau_ci / _k.kt;
	_k.stick = c->stick && c->drag_ff;
	_k.i_s = c->stick_k * _k.drag_c;
	_k.stk_y = c->stick_y * (float)(2.0 * M_PI / (double)CTL_CPT);
	_k.pls = SMOL_CTL_PULSE && _k.stick && c->pulse;
	_k.h_ki = (_k.stick && !_k.pls) ? c->hold_ki * CTL_DT : 0.0f;
	_k.p_i0 = c->pulse_k * _k.i_s;
	_k.p_tol = c->pulse_tol;
	_k.p_set = (uint32_t)(1e-3 * (double)c->pulse_ms * (double)CTL_FLOOP + 0.5);
	{
		// start step model: rigid rotor, Coulomb friction. Pulse: a1 = (k_t / J_0) (i_p - drag_c), stop: a2 = (k_t / J_0) drag_c. Step = T^2 / 2 a1 (1 + a1 / a2) per loop^2.
		const double a1 = (double)_g.c0 * ((double)_k.p_i0 - (double)_k.drag_c);
		const double a2 = (double)_g.c0 * (double)_k.drag_c;
		const double t = (double)CTL_DT;
		_k.p_a0 = ((a1 > 0.0) && (a2 > 0.0)) ? (float)(0.5 * t * t * a1 * (1.0 + a1 / a2) * (double)_k.r2c) : 0.01f;
	}
	_k.h_dec = (c->hold_tau > 0.0f) ? (float)exp(-(double)CTL_DT / (1e-3 * (double)c->hold_tau)) : 0.0f;
	_k.h_tol = c->hold_tol;
	_k.drag_b = m.b_i / _k.kt;
	_k.drag_ws = CTL_TWO_PI * 0.05f;
	_k.drag_wsi = 1.0f / _k.drag_ws;
	_k.det_on = (c->det_ff || c->rip_ff) && m.det_valid;
	for (int h = 0; h < 2; ++h) {
		_k.h_a[h] = c->rip_ff ? m.rip_a[h] : 0.0f;
		_k.h_b[h] = c->rip_ff ? m.rip_b[h] : 0.0f;
		_k.h_a[h + 2] = c->det_ff ? m.det_a[h] : 0.0f;
		_k.h_b[h + 2] = c->det_ff ? m.det_b[h] : 0.0f;
		_k.h_a[h + 4] = c->det_ff ? m.dsub_a[h] : 0.0f;
		_k.h_b[h + 4] = c->det_ff ? m.dsub_b[h] : 0.0f;
	}
	{
		const double dph = (double)m.theta0 - (double)m.det_th0 / (2.0 * M_PI);
		_k.det_dph = (float)(dph - floor(dph));
		_k.det_cd = (float)cos(2.0 * M_PI * dph);
		_k.det_sd = (float)sin(2.0 * M_PI * dph);
	}
	_k.det_h = m.det_h;
	_k.det_h4 = (m.det_h == 4u);
	_k.det_sub = ((m.det_h % 2u) == 0u) && (m.det_h >= 6u);
	_k.det_hs = m.det_h / 2u;
	{
		// harmonic numbers of h_a, h_b (smol_ctl_det_y): 1, 2, det_h, 2 det_h, det_h / 2, 3 det_h / 2 (the last 2 only with det_sub)
		const float hn[6] = {1.0f, 2.0f, (float)m.det_h, 2.0f * (float)m.det_h, _k.det_sub ? 0.5f * (float)m.det_h : 0.0f, _k.det_sub ? 1.5f * (float)m.det_h : 0.0f};
		const float kp = (float)_k.np / CTL_FLOOP;
		for (int h = 0; h < 6; ++h) {
			_k.hd_a[h] = hn[h] * kp * _k.h_a[h];
			_k.hd_b[h] = -hn[h] * kp * _k.h_b[h];
		}
	}
	_phase_consts();
	return 0;
}
