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
 * All 3 terminals stay in cc 25..1225 (the range of the offset table), thus |u| <= 0.68 VBUS (2-phase) or 0.55 VBUS (3-phase). The terminal currents come from the valid samples (smol_isense_sel.h):
 * both samples in cc 409..857, one sample outside, with its sample time in the skew correction. The same method as the stage 2 tests.
 *
 * Controller: LQG. All estimates are in the loop on core 1. Core 0 calculates the steady-state current filter gains, the LQR gains and the filter noise values (smol_ctl_prepare, smol_lqg.c). No PI loops and no angle PLL.
 * - Decoupling and EMF as feedforward: u_d = v_d - w_e L i_q, u_q = v_q + w_e (L i_d + psi). The model for v is then linear: L di/dt = v - R i.
 * - Current filters, q and d axis, state [i (A), v_e (V)]: L di/dt = v + v_e - R i, measurement i. Steady-state gains (the same for both axes).
 *   v_e: the voltage error (random walk): dead time, R error, EMF error. Without v_e, a model error gives a constant innovation and thus a position offset at hold.
 *   Input: the decoupled voltage of the last loop (one loop output delay).
 * - Mechanical Kalman filter, state [theta (rad), w (rad/s), i_l (A), delta = J / J_0 - 1] (notes/foc-servo.md 7):
 *   J dw/dt = k_t (i_q - i_known - i_l). The model uses the estimate J^ = J_0 (1 + delta^): dw/dt = (k_t / J^) (i_q - i_known - i_l) - ((J - J^) / J^) a_ref.
 *   The J error acts as the torque -(J - J^) alpha, and alpha is approx. the reference acceleration a_ref (no sensor noise). Thus the J sensitivity is d(dw/dt)/d(delta) = -a_ref / (1 + delta^):
 *   no product with a noisy estimate (the EKF form with (i_q - i_l) in the sensitivity has a bias from the feedback on the encoder noise).
 *   i_q: the mean of the current filter estimates at the start and at the end of the loop. i_known: the detent, ripple and friction feedforward (A). i_l: the unknown load as a current (random walk), it gives the integral action.
 *   The covariance P (4 x 4) is calculated in each loop (F P F^T + Q, then one scalar update). The J information comes from the encoder innovations with their variance H P H^T + R.
 *   delta: random walk, limits -0.75..3. Measurement: the encoder angle theta - t_enc w.
 *   Encoder variance R = (kf_x)^2 + (w T_s)^2 / 12: the ANGLEUNC sample period (T_s = kf_xs, default 90 us) gives a sawtooth angle error of 0..w T_s.
 *   Its mean (the mean sample age, 45 us of delay) is in the encoder age, its variance is the speed term. The error is correlated over approx. 2 loops (the filter assumes white noise).
 * - Times (smol_servo_loop_timing, notes/timing-review.md): the state is at t_s = output time - 1.5 loops (+33.5 us after the loop wrap). t_enc = encoder age + t_s (204 us, with the 45 us mean ANGLEUNC sample age).
 *   The currents are at the mean sample time, t_ci = t_s + mean current age (60.1 us) before the state: the current transform uses the angle at that time, with the skew correction of the terminals (skew).
 *   The current filters compare the measurement with the estimate at the measurement time (i_delay): the linear interpolation of the posterior of the last loop and the a priori estimate.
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
	const float x = _wrap1(ph) * (float)CTL_SIN_N;
	uint32_t i = (uint32_t)x;
	if (i >= CTL_SIN_N)
		i = CTL_SIN_N - 1u;
	const float f = x - (float)i;
	*s = _sin_tab[i] + f * (_sin_tab[i + 1u] - _sin_tab[i]);
	float xc = x + (float)(CTL_SIN_N / 4u);
	if (xc >= (float)CTL_SIN_N)
		xc -= (float)CTL_SIN_N;
	uint32_t j = (uint32_t)xc;
	if (j >= CTL_SIN_N)
		j = CTL_SIN_N - 1u;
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

static inline float __not_in_flash_func(_clampf)(float x, float lim) {
	if (x > lim)
		return lim;
	if (x < -lim)
		return -lim;
	return x;
}

static float __not_in_flash_func(_inl)(uint32_t raw14) {
	const float ph = (float)raw14 * (1.0f / (float)CTL_CPT);
	float s1, c1;
	_sincos(ph, &s1, &c1);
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

// mechanical angle of the estimate, advanced by adv_s, times np, minus off (rev): an electrical angle
static float __not_in_flash_func(_el_phase)(float adv_s, float off_rev) {
	const uint32_t mi = (uint32_t)_s.est_i & 0x3fffu;
	const uint32_t x = (_k.np * mi) & 0x3fffu;
	const float ph = ((float)x + (float)_k.np * (_s.est_f + _s.w * adv_s * _k.r2c)) * (1.0f / (float)CTL_CPT) - off_rev;
	return _wrap1(ph);
}

// Kalman start: angle from the encoder (INL removed), all other states and the last voltages zero, delta 0 (J = J_0), the start covariance
void __not_in_flash_func(smol_ctl_kf_init)(void) {
	_s.est_i = _s.ang;
	_s.est_f = 0.0f;
	if (_s.have_ref)
		_est_add(-_inl(_s.raw14));
	_s.kq = 0.0f;
	_s.kq_post = 0.0f;
	_s.kd_post = 0.0f;
	_s.w = 0.0f;
	_s.kl = 0.0f;
	_s.dj = 0.0f;
	_s.kd = 0.0f;
	_s.ve = 0.0f;
	_s.ved = 0.0f;
	_s.p_q = 0.0f;
	_s.p_d = 0.0f;
	for (int i = 0; i < 10; ++i)
		_s.P[i] = _g.p0[i];
	_s.p33_c = 0.0f;
	_s.stk = _k.stick;
	_s.stk_y = 0.0f;
	_s.stk_n = 0u;
	_s.stk_l = 0u;
	_s.i_h = 0.0f;
	_s.jx_i = 0.0f;
	_s.jx_v = 0.0f;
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
}

/**
 * Kalman measurement update. iq_m, id_m: measured currents in the a priori frame.
 * Current filters (q and d, steady-state gains): [i, v_e], y = i.
 * Mechanical filter [theta, w, i_l, delta], y = theta - t_enc w (the encoder angle, INL removed). One scalar update, P = P - P H^T H P / S.
 */
static void __not_in_flash_func(_kf_update)(float iq_m, float id_m) {
	// the estimate at the measurement time (i_lag loops before the state): on the line through the posterior of the last loop and the a priori estimate
	// (i_lag > 1 is an extrapolation past the last posterior, approx. 1.2 loops with the default timing)
	const float f = _g.i_lag;
	const float yi = iq_m - (_s.kq - f * (_s.kq - _s.kq_post));
	_s.kq += _g.ke_k[0] * yi;
	_s.ve += _g.ke_k[1] * yi;
	const float yd = id_m - (_s.kd - f * (_s.kd - _s.kd_post));
	_s.kd += _g.ke_k[0] * yd;
	_s.ved += _g.ke_k[1] * yd;
	if (!(_s.valid && _s.have_ref))
		return;
	const float te = _g.t_enc;
	float* const P = _s.P;
	float y = _k.c2r * ((float)(_s.ang - _s.est_i) - _inl(_s.raw14) - _s.est_f) + te * _s.w;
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
 *   j_ekf: d(w+)/d(delta) = -T alpha / (1 + delta^) with the model acceleration alpha = (k_t / J^) (i_mean - i_known - i_l) (the EKF form: the derivative of the model).
 *   Q: the torque noise terms (theta, w) are designed at J_0 and multiplied by (J_0 / J^)^2. i_l and delta: random walks. q_j: the delta random walk of this loop (q_r, or shaped by a_ref and w_ref).
 *   q_a: extra acceleration noise of this loop ((rad/s^2)^2, j_lo), 0: none.
 *   i_known can depend on the estimated speed (fric_w: the friction at w^). sw: d(i_known)/d(w) (A per rad/s), then d(w+)/d(w) = 1 - T (k_t / J^) sw, theta row 1 + T / 2 times that term.
 */
static void __not_in_flash_func(_kf_predict)(float i_known, float a_ref, float sw, float q_j, float q_a) {
	const float t = CTL_DT;
	const float i0 = _s.kq;
	_s.kq_post = _s.kq;
	_s.kd_post = _s.kd;
	_s.kq = _g.ke_a * _s.kq + _g.ke_b * (_s.p_q + _s.ve);
	_s.kd = _g.ke_a * _s.kd + _g.ke_b * (_s.p_d + _s.ved);
	float m = 0.5f * (i0 + _s.kq) - i_known - _s.kl;
	const float rho = 1.0f / (1.0f + _s.dj);
	const float c = _g.c0 * rho;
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
	float fa = -t * c, fb = -t * (_k.j_ekf ? acc : a_ref) * rho;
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
	// i_l: the load random walk, larger near zero speed (kf_lz)
	const float x2 = _s.w * _s.w * _g.lz_k;
	P[7] = p22 + (_g.q_l + _g.q_lz / (1.0f + x2 * x2));
	// P33 + q_r as a compensated (Kahan) sum: q_r (approx. 2e-8) is near the float step of P33 (1.5e-8 at 0.125..0.25, 6e-8 at 0.5..1).
	// A plain sum rounds each addition by a large fraction of q_r (rate errors -25 %..+49 %, no growth at P33 >= 0.5).
	{
		const float y = q_j - _s.p33_c;
		const float s9 = p33 + y;
		_s.p33_c = (s9 - p33) - y;
		P[9] = s9;
	}
	// at a_ref = 0 the encoder gives no J information, and P33 increases with the random walk q_r. Limit: P33 <= p33_max (the start value j_sd^2).
	// The scale D P D with D = diag(1, 1, 1, s) keeps P positive definite.
	if (P[9] > _g.p33_max) {
		const float sc = _sqrt(_g.p33_max / P[9]);
		P[3] *= sc;
		P[6] *= sc;
		P[8] *= sc;
		P[9] = _g.p33_max;
		_s.p33_c = 0.0f;
	}
}

// friction as a current (A) at the speed w (rad/s): Coulomb part drag_c, linear in w below drag_ws, and the viscous part drag_b. sw: its derivative (A per rad/s).
static inline float __not_in_flash_func(_drag)(float w, float* sw) {
	float sg = w * _k.drag_wsi;
	float d = _k.drag_b;
	if (sg > 1.0f)
		sg = 1.0f;
	else if (sg < -1.0f)
		sg = -1.0f;
	else
		d += _k.drag_cw;
	*sw = d;
	return _k.drag_c * sg + _k.drag_b * w;
}

// output frame of this loop (after the measurement update, before the prediction): the electrical angle at the output time
void __not_in_flash_func(smol_ctl_frame)(void) {
	_s.fr_ph = _el_phase(_k.t_out, _k.theta0);
	_sincos(_s.fr_ph, &_s.fr_s, &_s.fr_c);
}

// torque current feedforward (A) at the output time: detent and ripple per electrical period (spin test).
// phi = (output frame angle) + det_dph: the output frame turned by the constant angle det_dph (no _el_phase and _sincos call).
float __not_in_flash_func(smol_ctl_det_y)(void) {
	if (!_k.det_on)
		return 0.0f;
	float s4, c4;
	const float s1 = _s.fr_s * _k.det_cd + _s.fr_c * _k.det_sd;
	const float c1 = _s.fr_c * _k.det_cd - _s.fr_s * _k.det_sd;
	const float s2 = 2.0f * s1 * c1, c2 = c1 * c1 - s1 * s1;
	if (_k.det_h4) {
		s4 = 2.0f * s2 * c2;
		c4 = c2 * c2 - s2 * s2;
	}
	else
		_sincos(_k.det_h * _wrap1(_s.fr_ph + _k.det_dph), &s4, &c4);
	const float s8 = 2.0f * s4 * c4, c8 = c4 * c4 - s4 * s4;
	return _k.h_a[0] * s1 + _k.h_b[0] * c1 + _k.h_a[1] * s2 + _k.h_b[1] * c2 + _k.h_a[2] * s4 + _k.h_b[2] * c4 + _k.h_a[3] * s8 + _k.h_b[3] * c8;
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
	const double h2[2] = {1, 0};
	const double rki = (double)c->kf_i * (double)c->kf_i;
	double ke[2];
	const int n_ke = smol_lqg_kalman(2, 1, a2, h2, qd2, &rki, ke);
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
	if ((n_ke < 0) || (n_lq < 0) || (n_lc < 0)) {
		err_println("%s: LQG design: no Riccati solution (Kalman current %d, LQR q %d, current %d)", tag, n_ke, n_lq, n_lc);
		return -1;
	}
	g->j_kt = (float)(j / kt);
	g->c0 = (float)(kt / j);
	g->ke_a = (float)ad[0];
	g->ke_b = (float)bd[0];
	g->ke_k[0] = (float)ke[0];
	g->ke_k[1] = (float)ke[1];
	const double i_age = ((double)lt.i_age_ns[0] + (double)lt.i_age_ns[1] + (double)lt.i_age_ns[2]) / 3.0;
	g->i_lag = c->i_delay ? (float)((t_s + 1e-9 * i_age) / t) : 0.0f;
	g->t_enc = (float)t_enc;
	// mechanical filter noise per loop: the torque current noise on w (at J_0, core 1 multiplies by (J_0 / J^)^2), and the theta terms of Qc T + (A Qc + Qc A^T) T^2 / 2 + A Qc A^T T^3 / 3
	const double qw = st * (kt / j) * (kt / j) * t;
	g->q_ww = (float)qw;
	g->q_xw = (float)(qw * t * 0.5);
	g->q_xx = (float)(qw * t * t / 3.0);
	g->q_l = (float)(sl * t);
	g->q_lz = (float)((double)c->kf_lz * (double)c->kf_lz * t);
	{
		const double wz = 2.0 * M_PI * (double)c->lz_w;
		g->lz_k = (wz > 0.0) ? (float)(1.0 / (wz * wz)) : 0.0f;
	}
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
	info_println("%s: LQG: current filter (%d doubling steps): K i %.4f, v_e %.4g. Mechanical filter [theta, w, i_l, delta]: t_enc %.1f us, J_0 %.1f g cm^2, J estimate %s, delta sd %.2f, random walk %.3f / sqrt(s)", tag,
		n_ke, ke[0], ke[1], 1e6 * t_enc, 1e7 * j, c->j_adapt ? "on" : "off (j_adapt 0)", j_sd, c->j_adapt ? (double)c->kf_j : 0.0);
	info_println("%s: LQG: process voltage noise kf_v %.3f V and the terminal edge jitter %.1f mV per loop (TMC6200 synchronization, sd %.1f ns per edge); output time sd %.1f ns (TMC6200 clock and analog delay)", tag,
		(double)c->kf_v, 1e3 * v_jit, (double)lt.edge_jitter_ns, (double)lt.u_time_sd_ns);
	if (c->j_adapt && c->j_cal)
		info_println("%s: LQG: delta start sd %.3f (%s), limit %.3f", tag, j_sd, sd_cal ? "calibration" : "j_sd: the calibration has no J sd", j_sd_max);
	info_println("%s: LQG: LQR at J_0 (%d, %d steps) q: f_i %.3f V/A, f_p %.4f, f_th %.2f V/rad, f_w %.4f V s/rad, g %.3f V/A. Current only: f_i %.3f V/A, f_p %.4f, g %.3f V/A", tag,
		n_lq, n_lc, fq[0], fq[1], fq[2], fq[3], (double)g->lq_g, fc[0], fc[1], (double)g->lc_g);
	return 0;
}

int __not_in_flash_func(smol_ctl_measure)(const float amps[SMOL_SERVO_PHASES][2], const smol_isense_sel_t* sel, float abort_a, smol_ctl_meas_t* m) {
	// terminal currents from the valid samples (smol_isense_sel.h), the same method as the stage 2 tests. A terminal without a valid sample: -(the other 2), or the value of the last loop.
	smol_isense_currents(amps, _s.base, sel, &_k.rip, _s.a, _s.a_dt);
	smol_isense_skew(_k.ske, _k.ske_p, _s.a_dt, _s.ske);
	const float* const a = _s.a;
	for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
		if (_absf(a[p]) > abort_a)
			return (int)p;
	}
	// 3-phase: amplitude-invariant Clarke. 2-phase: the winding currents, the mean of the 3 terminals (shared terminal ts)
	float i1m, i2m;
	if (_k.three) {
		i1m = (2.0f * a[_k.ta] - a[_k.tb] - a[_k.tc]) * (1.0f / 3.0f);
		i2m = (a[_k.tb] - a[_k.tc]) * 0.57735027f;
	}
	else {
		i1m = (2.0f * a[_k.ta] - a[_k.ts] - a[_k.tc]) * (1.0f / 3.0f);
		i2m = (2.0f * a[_k.tc] - a[_k.ts] - a[_k.ta]) * (1.0f / 3.0f);
	}
	// the terminal currents at the mean sample time (first order in w_e times the sample skew, with the sample times of the selected samples of this loop)
	const float we_m = (float)_k.np * _s.w;
	const float i1 = i1m - we_m * (_s.ske[0] * i1m + _s.ske[1] * i2m);
	const float i2 = i2m - we_m * (_s.ske[2] * i1m + _s.ske[3] * i2m);

	// Kalman update: the measured currents in the frame at their sample time (t_ci before the a priori state), the encoder angle
	float s, c;
	_sincos(_el_phase(-_k.t_ci, _k.theta0), &s, &c);
	const float id = i1 * c + i2 * s;
	const float iq = -i1 * s + i2 * c;
	_kf_update(iq, id);
	m->i1 = i1;
	m->i2 = i2;
	m->iq = iq;
	m->id = id;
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

void __not_in_flash_func(smol_ctl_control)(bool cur_only, float i_set, float acc, float ex, float w_ref, float i_det, smol_bridge_out_t* out, smol_ctl_res_t* r) {
	const smol_ctl_gain_t* const g = &_g;
	const float wm = _s.w;
	// known load current: the detent and ripple feedforward, and the friction on the reference speed (not in the current law)
	float sw = 0.0f;
	float i_known = i_det;
	if (!cur_only && _k.drag_on)
		i_known += _drag(w_ref, &sw);
	// the known load of the mechanical filter: the same, or (fric_w) the friction on the estimated speed, in all laws
	float i_model = i_known;
	sw = 0.0f;
	if (_k.fric_w && _k.drag_on)
		i_model = i_det + _drag(wm, &sw);
	// stick state: _kf_predict adds the friction (sign form) or holds the rotor
	if (_k.stick) {
		i_model = i_det;
		sw = 0.0f;
	}
	// LQR: q axis on the current demand i_dem (limit i_max), d axis to zero current
	float i_dem;
	float vq;
	if (cur_only) {
		i_dem = _clampf(i_set, _k.i_max);
		vq = g->lc_g * i_dem - g->lc_f[0] * _s.kq - g->lc_f[1] * (_s.p_q + _s.ve) - _s.ve;
	}
	else {
		// the motion part in A for J_0, times J / J_0 = 1 + delta: the same closed loop motion for each J
		const float jr = 1.0f + _s.dj;
		float i_ref = g->j_kt * jr * acc * _k.k_w * CTL_FLOOP + i_known + _s.kl;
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
		i_dem = _clampf(i_ref - jr * (g->lq_f[2] * (-_k.c2r * ex) + g->lq_f[3] * (wm - w_ref)) * g->lq_gi, _k.i_max);
#if SMOL_CTL_PULSE
		if (_k.pls)
			i_dem = _pulse(i_dem, i_known, acc, w_ref, ex);
#endif
		vq = g->lq_g * i_dem - g->lq_f[0] * _s.kq - g->lq_f[1] * (_s.p_q + _s.ve) - _s.ve;
	}
	const float vd = -g->lc_f[0] * _s.kd - g->lc_f[1] * (_s.p_d + _s.ved) - _s.ved;

	// decoupling and EMF on the estimated currents, |u| <= ulim, then the output in the frame of the next loop.
	// emf_a: the decoupling at the speed of the output time (w^ + a_ref t_out). Else w^ (the state time): the EMF error n_p psi a t_out goes to v_e with a lag, and thus to i_q^ (a J bias).
	const float we = (float)_k.np * wm;
	const float we_u = (_k.emf_a && !cur_only) ? (float)_k.np * (wm + acc * _k.c2r * CTL_FLOOP * CTL_FLOOP * _k.t_out) : we;
	const float dec_d = we_u * _k.l * _s.kq;
	const float dec_q = we_u * (_k.l * _s.kd + _k.psi);
	float ud = vd - dec_d;
	float uq = vq + dec_q;
	const float m2 = ud * ud + uq * uq;
	float um = _sqrt(m2);
	bool sat = false;
	if (um > _k.ulim) {
		const float sc = _k.ulim / um;
		ud *= sc;
		uq *= sc;
		um = _k.ulim;
		sat = true;
	}
	const float s = _s.fr_s, c = _s.fr_c;
	smol_ctl_out_uv(out, ud * c - uq * s, ud * s + uq * c, we, um);

	// J sensitivity: a_ref, or (j_exp) the expected acceleration, and 0 below the gate speed
	float a_j = acc * _k.c2r * CTL_FLOOP * CTL_FLOOP;
	if (_k.j_exp) {
		// the feedforward a_ref through the model of the current loop (the motion law and the current filter prediction, no noise, no v_e), unit gain at DC.
		// The feedforward current is (J^ / k_t) a_ref, thus the model acceleration of it is a_ref at each J^. Mean over the loop, as in _kf_predict.
		const float v = g->lq_g * a_j - g->lq_f[0] * _s.jx_i - g->lq_f[1] * _s.jx_v;
		const float x1 = g->ke_a * _s.jx_i + g->ke_b * _s.jx_v;
		a_j = 0.5f * (_s.jx_i + x1);
		_s.jx_i = x1;
		_s.jx_v = v;
	}
	if (_absf(w_ref) < _k.j_gw)
		a_j = 0.0f;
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
	_kf_predict(i_model, a_j, sw, q_j, q_a);
	_s.p_d = ud + dec_d;
	_s.p_q = uq - dec_q;
	r->i_dem = i_dem;
	r->um = um;
	r->sat = sat;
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
		_k.t_ci = c->i_delay ? (float)(t_s + 1e-9 * i_age) : 0.0f;
		if (c->skew) {
			smol_servo_loop_skew_matrix(_k.three, _k.ta, _k.tb, _k.tc, i_age, _k.ske);
			smol_servo_loop_skew_terms(_k.three, _k.ta, _k.tb, _k.tc, _k.ske_p);
		}
		else {
			_k.ske[0] = _k.ske[1] = _k.ske[2] = _k.ske[3] = 0.0f;
			memset(_k.ske_p, 0, sizeof(_k.ske_p));
		}
		info_println("%s: timing: state %.1f us after the loop wrap, encoder delay t_enc %.1f us, current time %.1f us before the state (%s), skew %s, output %.1f us after the state",
			tag, 1e6 * t_s, 1e6 * (1e-9 * (double)lt.enc_age_ns + t_s), 1e6 * (double)_k.t_ci, c->i_delay ? "i_delay on" : "i_delay off: 0", c->skew ? "on" : "off", 1e6 * (double)_k.t_out);
	}
	_k.j0 = m.j;
	_k.j_on = c->j_adapt;
	_k.j_ekf = c->j_ekf;
	_k.j_exp = c->j_exp;
	_k.emf_a = c->emf_a;
	_k.j_gw = CTL_TWO_PI * c->j_gate;
	_k.j_an2i = (c->j_an > 0.0f) ? 1.0f / ((CTL_TWO_PI * c->j_an) * (CTL_TWO_PI * c->j_an)) : 0.0f;
	_k.j_wth = CTL_TWO_PI * c->j_wth;
	_k.j_wwi = 1.0f / (CTL_TWO_PI * __builtin_fmaxf(c->j_ww, 1e-3f));
	_k.j_wthi = (c->j_wth > 0.0f) ? 1.0f / (CTL_TWO_PI * c->j_wth) : 0.0f;
	_k.j_lo2 = c->j_lo * c->j_lo;
	_k.fric_w = c->fric_w;
	if (_design(&m, c, &_g, true, tag) != 0)
		return -1;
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
	_k.drag_cw = _k.drag_c / _k.drag_ws;
	_k.det_on = (c->det_ff || c->rip_ff) && m.det_valid;
	for (int h = 0; h < 2; ++h) {
		_k.h_a[h] = c->rip_ff ? m.rip_a[h] : 0.0f;
		_k.h_b[h] = c->rip_ff ? m.rip_b[h] : 0.0f;
		_k.h_a[h + 2] = c->det_ff ? m.det_a[h] : 0.0f;
		_k.h_b[h + 2] = c->det_ff ? m.det_b[h] : 0.0f;
	}
	{
		const double dph = (double)m.theta0 - (double)m.det_th0 / (2.0 * M_PI);
		_k.det_dph = (float)(dph - floor(dph));
		_k.det_cd = (float)cos(2.0 * M_PI * dph);
		_k.det_sd = (float)sin(2.0 * M_PI * dph);
	}
	_k.det_h = (float)m.det_h;
	_k.det_h4 = (m.det_h == 4u);
	return 0;
}
