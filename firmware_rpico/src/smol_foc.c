#include "smol_foc.h"

#include "smol_lqg.h"
#include "smol_motion.h"
#include "smol_usb_time.h"
#include "smol_motor_dyn.h"
#include "smol_motor_param.h"
#include "smol_servo.h"
#include "smol_servo_parameters.h"
#include "smol_servo_loop.h"
#include "smol_config.h"
#include "pico_debug.h"

#include "hardware/sync.h"
#include "pico.h"

#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/**
 * FOC servo. See smol_foc.h and notes/foc-servo.md.
 *
 * Frames and output: the same as smol_motor_dyn.c (theta_e = np theta_enc - theta0, Park i_d = i1 cos + i2 sin, i_q = -i1 sin + i2 cos, torque k_t i_q, k_t = np psi_m).
 * All 3 terminals stay in cc 25..1225 (the range of the offset table), thus |u| <= 0.68 VBUS (2-phase) or 0.55 VBUS (3-phase). The terminal currents come from the valid samples (smol_isense_sel.h):
 * both samples in cc 409..857, one sample outside, with its sample time in the skew correction. The same method as the stage 2 tests.
 * Units on core 1: position in encoder counts (16384 per turn, integer part and fraction), trajectory speed in counts per loop, estimated speed in rad/s (mechanical).
 *
 * Controller: LQG. All estimates are in the loop on core 1. Core 0 calculates the steady-state current filter gains, the LQR gains and the filter noise values at foc_start (smol_lqg.c). No PI loops and no angle PLL.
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
 *   The currents are at the mean sample time, t_ci = t_s + mean current age (60.1 us) before the state: the current transform uses the angle at that time, with the skew correction of the terminals (foc_set skew).
 *   The current filters compare the measurement with the estimate at the measurement time (foc_set i_delay): the linear interpolation of the posterior of the last loop and the a priori estimate.
 * - LQR (designed at J_0) on z = [i - i_ref, p - p_ref, theta - theta_ref, w - w_ref] (p: the voltage of the last loop, p_ref = R i_ref), d axis z = [i_d, p_d].
 *   In the form i_dem = i_ref - (J / J_0) (f2 e_theta + f3 e_w) / g, v = g i_dem - f0 i - f1 (p + v_e) - v_e (g = f0 + R (1 + f1)): this is the same law on p + v_e, and i_dem gets the limit i_max.
 *   i_ref = J a_ref / k_t + i_known + i_l (estimated), J = J_0 (1 + delta) (estimated). The factor J / J_0 keeps the closed loop motion of the J_0 design.
 * - Output angle: the posterior angle plus 1.5 loops (the voltage acts in the next loop).
 *
 * Core 1 rules (smol_foc_step and its helpers): RAM only, float only, no libm, no memset or memcpy (tools/check_core1_ram.py). The sin table comes from core 0.
 * Core 0 to core 1: the parameters (_k) only while the state is not CONTROL. The setpoints with a sequence lock (_cmd_seq odd: core 0 writes).
 */

#define FOC_FLOOP ((float)SMOL_SERVO_LOOP_FREQ_HZ)
#define FOC_DT (1.0f / FOC_FLOOP)
// PWM period (s): the time between the 3 output periods of one loop
#define FOC_T_PWM (FOC_DT / (float)SMOL_SERVO_PWM_PER_LOOP)
_Static_assert(SMOL_SERVO_LOOP_PERIOD_CLOCKS == SMOL_SERVO_PWM_PER_LOOP * SMOL_SERVO_BRIDGE_PWM_PERIOD_CLOCKS, "3 PWM periods per loop");
#define FOC_CPT (16384u)
#define FOC_TWO_PI (6.28318530718f)
#define FOC_CC_ZERO (625.0f)
#define FOC_CC_FULL (1250.0f)
// output range: the cc range of the offset table (smol_isense_sel.h). Outside cc 409..857 only one current sample is valid.
#define FOC_CC_MIN ((float)SMOL_ISENSE_OUT_CC_MIN)
#define FOC_CC_MAX ((float)SMOL_ISENSE_OUT_CC_MAX)
#define FOC_SIN_N (1024u)
// start: the same settle and baseline as the stage 2 tests (smol_motor_dyn.c: DYN_SETTLE_LOOPS)
#define FOC_SETTLE_LOOPS (2200u)
#define FOC_BASE_LOOPS (1000u)
#define FOC_SETTLE_MAX (40000u)
#define FOC_STILL_COUNTS (2.0f)
#define FOC_STILL_TAU (32.0f)
// fault: current of a terminal (A, after the baseline), invalid encoder readings in sequence
#define FOC_ABORT_A (3.0f)
#define FOC_ENC_BAD_MAX (20u)
// status windows (core 1 writes a slot, then increments _win_count)
#define FOC_WIN_RING (8u)
#define FOC_WIN_F (17u)
// trace: samples of 5 values
#define FOC_TRACE_N (2048u)
// J estimate: limits of delta = J / J_0 - 1 (J 0.25..4 times J_0)
#define FOC_JD_MIN (-0.75f)
#define FOC_JD_MAX (3.0f)

typedef enum {
	FOC_TORQUE = 0,
	FOC_SPEED,
	FOC_POS,
	// motion queue (smol_motion.h): the reference comes from the timestamped segments
	FOC_MOTION,
} foc_mode_t;

static const char* const _mode_names[] = {"torque", "speed", "position", "motion"};

typedef enum {
	FOC_CMD_NONE = 0,
	FOC_CMD_IQ,
	FOC_CMD_SPEED,
	FOC_CMD_POS,
	FOC_CMD_MOVE,
	// motion mode on (origin = the position reference, only at rest), off (position hold, only at rest)
	FOC_CMD_MOTION,
	FOC_CMD_MOTION_OFF,
} foc_cmd_type_t;

typedef enum {
	FOC_FAULT_NONE = 0,
	FOC_FAULT_CURRENT,
	FOC_FAULT_ENCODER,
	FOC_FAULT_FOLLOW,
	FOC_FAULT_SPEED,
	FOC_FAULT_SETTLE,
} foc_fault_t;

static const char* const _fault_names[] = {"none", "current above the limit", "encoder readings not valid", "following error above the limit", "speed above the limit", "the rotor does not stop (start)"};

typedef enum {
	FOC_PH_SETTLE = 0,
	FOC_PH_RUN,
	FOC_PH_FAULT,
} foc_phase_t;

// configuration (core 0, foc_set). The motor parameters come from smol_motor_dyn_get_param() at foc_start.
static struct {
	// LQR weights (Bryson): allowed current error (A), position error (counts), speed error (rev/s), voltage (V)
	float lqr_i;
	float lqr_x;
	float lqr_w;
	float lqr_u;
	// Kalman noise: process voltage (V) and torque as a current (A), each as the sd of the mean over one loop (white noise); load random walk (A per sqrt(s)), voltage error random walk (V per sqrt(s)); measurement current (A) and encoder (counts), sd
	float kf_v;
	float kf_t;
	float kf_l;
	float kf_e;
	float kf_i;
	float kf_x;
	// ANGLEUNC sample period (us) for the speed term of the encoder variance, 0: no speed term
	float kf_xs;
	// J estimate: random walk of delta = J / J_0 - 1 (per sqrt(s)), sd of delta at the start
	float kf_j;
	float j_sd;
	// limits: i_q (A), trajectory speed (rev/s) and acceleration (rev/s^2), following error (rev), speed trip (rev/s)
	float i_max;
	float v_max;
	float a_max;
	float follow;
	float w_trip;
	// feedforward of the detent (h 4, 8), of the ripple per electrical period (h 1, 2) and of the friction
	bool det_ff;
	bool rip_ff;
	bool drag_ff;
	// J estimate on (0: delta stays 0, thus J stays J_0 from smol_motor_dyn_get_param(): stage 2 or dyn_set j_gcm2)
	bool j_adapt;
	// current timing (notes/timing-review.md): the current filters use the estimate at the measurement time (i_delay), the skew correction of the terminal currents (skew). 0: the old model (no delay, no skew)
	bool i_delay;
	bool skew;
	// PWM ripple correction of the current samples (smol_isense_rip_t, model L). 0: off (a test setting)
	bool pwm_rip;

	// status window, loops
	uint32_t win_loops;
} _cfg = {
	// robustness (lqg_proto.py, fixed J error, no J estimate, notes/foc-servo.md 7.2): with these defaults, stable for a true J of 0.7..1.4 times J_0 and an encoder delay of 1..3 loops.
	// At J x0.7, a pole at approx. 180 Hz has a damping of only 0.10..0.16. A larger kf_t makes the filter depend less on J, but gives more speed noise (notes/foc-servo.md 6.3).
	// kf_t 0.1 A, kf_l 0.3 A/sqrt(s) (notes/foc-servo.md 7.2): the J information depends on kf_t and kf_l, because a fast load state follows a J error. With kf_t 1 and kf_l 5, the J sd stayed at approx. J_0 (no J information).
	// kf_l 0.3 is a compromise of load recovery (36 ms, sim) and J sd.
	// kf_x 3 counts: the board encoder noise (approx. 3 counts sd). The voltage error state (kf_e): without it, a current sense offset of 30 mA gives a position offset of approx. 3.6 counts at hold (Python model, notes/foc-servo.md 6.4).
	.lqr_i = 0.5f,
	.lqr_x = 30.0f,
	.lqr_w = 5.0f,
	.lqr_u = 0.5f,
	.kf_v = 0.5f,
	.kf_t = 0.1f,
	.kf_l = 0.3f,
	.kf_e = 0.1f,
	.kf_i = 0.05f,
	.kf_x = 3.0f,
	.kf_xs = 1e-3f * (float)SMOL_MAG_SAMPLE_PERIOD_NS,
	.kf_j = 0.02f,
	.j_sd = 1.0f,
	.i_max = 1.0f,
	// at 20 V, |u| max is approx. 4.6 V: 3 rev/s is at the voltage limit (17HS16 sim, psi_m 4.5 mWb)
	.v_max = 2.5f,
	.a_max = 50.0f,
	.follow = 0.25f,
	.w_trip = 8.0f,
	.j_adapt = true,
	.det_ff = true,
	.rip_ff = true,
	.drag_ff = true,
	.i_delay = true,
	.skew = true,
	.pwm_rip = true,
	.win_loops = 2000u,
};

// largest current demand amplitude of the FOC servo, A (foc_set i_max and the config value)
#define FOC_I_MAX_CAP (2.5f)
// true after foc_set i_max: _cfg.i_max applies, not the config motor_i_rated_ma (RAM only, a reboot clears it)
static bool _i_max_set = false;

/**
 * The current demand limit of the FOC servo (amplitude of the current vector, the peak current of each phase), A:
 * foc_set i_max if set, else the config motor_i_rated_ma (at most FOC_I_MAX_CAP), else the default _cfg.i_max. src: the source, for the log.
 */
static float _i_max_eff(const char** src) {
	if (_i_max_set) {
		*src = "foc_set";
		return _cfg.i_max;
	}
	const float rated = smol_config_motor_i_rated(0.0f);
	if (rated > 0.0f) {
		*src = (rated > FOC_I_MAX_CAP) ? "config motor_i_rated_ma, cap" : "config motor_i_rated_ma";
		return fminf(rated, FOC_I_MAX_CAP);
	}
	*src = "default, config motor_i_rated_ma not set";
	return _cfg.i_max;
}

// derived values for core 1 (core 0 writes them before the CONTROL request)
static struct {
	bool ready;
	// 3-phase (terminals ta, tb, tc, amplitude-invariant Clarke), else 2-phase (windings ta-ts and tc-ts, shared terminal ts)
	bool three;
	uint32_t ta, tb, ts, tc;
	uint32_t np;
	float theta0;
	float inl[SMOL_INL_N];
	float t_adv;
	float l, psi;
	float cc_per_v;
	float ulim;
	float kt;
	// rad/s per (counts per loop), rad per count, counts per rad
	float k_w;
	float c2r;
	float r2c;
	// start J (kg m^2, stage 2), for the status. J filter on.
	float j0;
	bool j_on;
	// model R (Ohm), output angle advance (s)
	float r;
	float t_out;
	// the state time after the loop wrap (ns): the time of the motion reference of a loop
	int32_t t_ref_ns;
	// current transform: the time of the mean current sample before the state (s, 0 with i_delay off), the skew correction (2 x 2, s)
	float t_ci;
	float ske[4];
	// the part of the skew correction of each terminal for 1 s (smol_servo_loop_skew_terms), for the sample times of the selected samples. Zero with skew off.
	float ske_p[SMOL_SERVO_PHASES][4];
	// PWM ripple model of the current samples (model L, VBUS, the terminals)
	smol_isense_rip_t rip;
	float i_max;
	// counts per loop, counts per loop^2, counts, rad/s
	float v_max;
	float a_max;
	float follow;
	float w_trip;
	// friction feedforward: A, A per rad/s, speed of the full Coulomb part (rad/s)
	bool drag_on;
	float drag_c, drag_b, drag_ws;
	// torque current feedforward on phi = np theta - det_th0: harmonics 1, 2, det_h, 2 det_h (zero if off). det_h 4: double angles of harmonic 2.
	bool det_on;
	bool det_h4;
	float det_h;
	float h_a[4], h_b[4];
	float det_th0_rev;
} _k;



// LQG gains and Kalman noise values (_design() at foc_start, core 1 only reads them in CONTROL)
typedef struct {
	// J_0 / k_t (A per rad/s^2), k_t / J_0 (rad/s^2 per A)
	float j_kt;
	float c0;
	// current filter, the same for the q and the d axis: i+ = ke_a i + ke_b (p + v_e), v_e constant, gains ke_k (rows i, v_e)
	float ke_a, ke_b, ke_k[2];
	// the measurement time of the currents before the state, in loops (0: no delay)
	float i_lag;
	// mechanical Kalman filter [theta (rad), w (rad/s), i_l (A), delta]: encoder delay (s), process noise per loop (theta theta, theta w, w w at J_0; i_l; delta), encoder noise (rad^2)
	float t_enc;
	float q_xx, q_xw, q_ww;
	float q_l;
	float q_r;
	float r_x;
	// speed term of the encoder noise: R = r_x + r_xw w^2 (s^2, T_s^2 / 12)
	float r_xw;
	// covariance at the start (P[0..9]: 00 01 02 03 11 12 13 22 23 33), the largest P33
	float p0[10];
	float p33_max;
	// LQR q axis (f0..f3, g) for J_0 and current only (d axis and torque mode: fc0, fc1, gc)
	float lq_f[4];
	float lq_g;
	float lc_f[2];
	float lc_g;
} foc_gain_t;
static foc_gain_t _g;

// setpoint from core 0 (sequence lock)
static volatile uint32_t _cmd_seq;
static volatile uint32_t _cmd_type;
static volatile float _cmd_f;
static volatile int32_t _cmd_x;

// status windows: [0] loops, [1] sum e_x, [2] sum e_x^2, [3] max |e_x|, [4] sum w (rad/s), [5] sum i_q ref, [6] sum i_q, [7] sum i_d, [8] sum |u|, [9] position (counts from the start), [10] target (counts from the start), [11] trajectory speed (rev/s),
// [12] sum i1, [13] sum i2 (winding currents in the fixed frame), [14] sum of the estimated load i_l, [15] sum of the estimated q voltage error v_e, [16] sum of delta (the print adds 1: a sum of values near 1 loses the delta resolution in long windows)
static volatile float _win_f[FOC_WIN_RING][FOC_WIN_F];
static volatile uint32_t _win_sat[FOC_WIN_RING];
static volatile uint32_t _win_bad[FOC_WIN_RING];
static volatile uint32_t _win_mode[FOC_WIN_RING];
// loops since foc_start at the end of the window
static volatile uint32_t _win_n[FOC_WIN_RING];
static volatile uint32_t _win_count;
static volatile uint32_t _win_loops;

// trace: x_ref, x (counts from the trace start), w (rad/s), i_q ref, i_q (A). Core 0 arms it, core 1 starts at the next setpoint (or at once) and records each _tr_dec-th loop.
static float _tr[FOC_TRACE_N][5];
static volatile bool _tr_arm;
static volatile bool _tr_now;
static volatile uint32_t _tr_dec;
static volatile uint32_t _tr_n;

// core 1 state
static struct {
	uint32_t n;
	volatile foc_phase_t phase;
	volatile foc_fault_t fault;
	volatile float fault_v;
	// settle and baseline
	// current baseline of each sample (A)
	float base_sum[SMOL_SERVO_PHASES][2];
	float base[SMOL_SERVO_PHASES][2];
	uint32_t base_n;
	// terminal currents of the last loop (smol_isense_currents keeps them for a terminal without a valid sample), the sample time of each value relative to the mean sample time (s)
	float a[SMOL_SERVO_PHASES];
	float a_dt[SMOL_SERVO_PHASES];
	// skew correction of this loop: _k.ske plus the sample times of the selected samples
	float ske[4];
	bool win_set;
	uint32_t win0;
	int32_t still_ref;
	float still_f;
	float win_ang;
	// encoder
	bool have_ref;
	bool valid;
	uint32_t last;
	uint32_t raw14;
	int32_t ang;
	uint32_t bad_run;
	// Kalman estimate: angle est_i + est_f (counts), i_q (A), speed w (rad/s), load i_l (A), delta = J / J_0 - 1, i_d (A), voltage errors ve, ved (V, q and d). Voltages of the last loop p_q, p_d (V: the applied, limited voltage without the decoupling and EMF terms).
	int32_t est_i;
	float est_f;
	float kq;
	float w;
	float kl;
	float dj;
	float kd;
	float ve, ved;
	// current filter posteriors of the last loop (q, d), for the estimate at the measurement time
	float kq_post, kd_post;
	float p_q, p_d;
	// covariance of [theta (rad), w, i_l, delta]: 00 01 02 03 11 12 13 22 23 33
	float P[10];
	// rounding compensation of the P33 random walk (Kahan sum, _kf_predict)
	float p33_c;
	// position at the start of RUN
	int32_t x0;
	// motion mode: the origin of the motion positions (Q16 counts)
	int64_t org;
	// mode and setpoints
	foc_mode_t mode;
	uint32_t cmd_seen;
	float iq_set;
	float w_set;
	int32_t xt;
	// trajectory: reference position xr_i + xr_f (counts), speed v (counts per loop), acceleration of this loop (counts per loop^2)
	int32_t xr_i;
	float xr_f;
	float v;
	float acc;
	// controller
	float iq_last;
	uint32_t sat;
	// status window
	float wa[FOC_WIN_F];
	uint32_t w_sat, w_bad;
	// trace
	bool tr_on;
	uint32_t tr_k;
	int32_t tr_x0;
} _s;

static float _sin_tab[FOC_SIN_N + 1u];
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
	const float x = _wrap1(ph) * (float)FOC_SIN_N;
	uint32_t i = (uint32_t)x;
	if (i >= FOC_SIN_N)
		i = FOC_SIN_N - 1u;
	const float f = x - (float)i;
	*s = _sin_tab[i] + f * (_sin_tab[i + 1u] - _sin_tab[i]);
	float xc = x + (float)(FOC_SIN_N / 4u);
	if (xc >= (float)FOC_SIN_N)
		xc -= (float)FOC_SIN_N;
	uint32_t j = (uint32_t)xc;
	if (j >= FOC_SIN_N)
		j = FOC_SIN_N - 1u;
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
	const float ph = (float)raw14 * (1.0f / (float)FOC_CPT);
	float s1, c1, s2, c2;
	_sincos(ph, &s1, &c1);
	_sincos(2.0f * ph, &s2, &c2);
	// cos(4 phi), sin(4 phi) from the double-angle formulas: no third _sincos call
	const float c4 = c2 * c2 - s2 * s2, s4 = 2.0f * s2 * c2;
	return _k.inl[0] * c1 + _k.inl[1] * s1 + _k.inl[2] * c2 + _k.inl[3] * s2 + _k.inl[4] * c4 + _k.inl[5] * s4;
}

// raw reading: even parity (bit 15), no error flag (bit 14). An invalid reading keeps the last angle.
static void __not_in_flash_func(_enc_update)(uint32_t raw) {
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
	const float ph = ((float)x + (float)_k.np * (_s.est_f + _s.w * adv_s * _k.r2c)) * (1.0f / (float)FOC_CPT) - off_rev;
	return _wrap1(ph);
}

// Kalman start: angle from the encoder (INL removed), all other states and the last voltages zero, delta 0 (J = J_0), the start covariance
static void __not_in_flash_func(_kf_init)(void) {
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
	const float y = _k.c2r * ((float)(_s.ang - _s.est_i) - _inl(_s.raw14) - _s.est_f) + te * _s.w;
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
	if (d < FOC_JD_MIN)
		d = FOC_JD_MIN;
	else if (d > FOC_JD_MAX)
		d = FOC_JD_MAX;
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
 *   Q: the torque noise terms (theta, w) are designed at J_0 and multiplied by (J_0 / J^)^2. i_l and delta: random walks.
 */
static void __not_in_flash_func(_kf_predict)(float i_known, float a_ref) {
	const float t = FOC_DT;
	const float i0 = _s.kq;
	_s.kq_post = _s.kq;
	_s.kd_post = _s.kd;
	_s.kq = _g.ke_a * _s.kq + _g.ke_b * (_s.p_q + _s.ve);
	_s.kd = _g.ke_a * _s.kd + _g.ke_b * (_s.p_d + _s.ved);
	const float m = 0.5f * (i0 + _s.kq) - i_known - _s.kl;
	const float rho = 1.0f / (1.0f + _s.dj);
	const float c = _g.c0 * rho;
	const float acc = c * m;
	_est_add((t * _s.w + 0.5f * t * t * acc) * _k.r2c);
	_s.w += t * acc;
	// F rows: theta [1, T, ea, eb], w [0, 1, fa, fb], i_l and delta: unit rows
	const float fa = -t * c, fb = -t * a_ref * rho;
	const float ea = 0.5f * t * fa, eb = 0.5f * t * fb;
	float* const P = _s.P;
	const float p00 = P[0], p01 = P[1], p02 = P[2], p03 = P[3], p11 = P[4], p12 = P[5], p13 = P[6], p22 = P[7], p23 = P[8], p33 = P[9];
	// v0 = P f0^T, v1 = P f1^T
	const float v00 = p00 + t * p01 + ea * p02 + eb * p03;
	const float v01 = p01 + t * p11 + ea * p12 + eb * p13;
	const float v02 = p02 + t * p12 + ea * p22 + eb * p23;
	const float v03 = p03 + t * p13 + ea * p23 + eb * p33;
	const float v10 = p01 + fa * p02 + fb * p03;
	const float v11 = p11 + fa * p12 + fb * p13;
	const float v12 = p12 + fa * p22 + fb * p23;
	const float v13 = p13 + fa * p23 + fb * p33;
	const float r2 = rho * rho;
	P[0] = v00 + t * v01 + ea * v02 + eb * v03 + _g.q_xx * r2;
	P[1] = v10 + t * v11 + ea * v12 + eb * v13 + _g.q_xw * r2;
	P[2] = v02;
	P[3] = v03;
	P[4] = v11 + fa * v12 + fb * v13 + _g.q_ww * r2;
	P[5] = v12;
	P[6] = v13;
	P[7] = p22 + _g.q_l;
	// P33 + q_r as a compensated (Kahan) sum: q_r (approx. 2e-8) is near the float step of P33 (1.5e-8 at 0.125..0.25, 6e-8 at 0.5..1).
	// A plain sum rounds each addition by a large fraction of q_r (rate errors -25 %..+49 %, no growth at P33 >= 0.5).
	{
		const float y = _g.q_r - _s.p33_c;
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

// torque current feedforward (A) at the estimated angle, advanced by adv_s: detent and ripple per electrical period (spin test)
static float __not_in_flash_func(_det_y)(float adv_s) {
	if (!_k.det_on)
		return 0.0f;
	float s1, c1, s4, c4;
	const float ph = _el_phase(adv_s, _k.det_th0_rev);
	_sincos(ph, &s1, &c1);
	const float s2 = 2.0f * s1 * c1, c2 = c1 * c1 - s1 * s1;
	if (_k.det_h4) {
		s4 = 2.0f * s2 * c2;
		c4 = c2 * c2 - s2 * s2;
	}
	else
		_sincos(_k.det_h * ph, &s4, &c4);
	const float s8 = 2.0f * s4 * c4, c8 = c4 * c4 - s4 * s4;
	return _k.h_a[0] * s1 + _k.h_b[0] * c1 + _k.h_a[1] * s2 + _k.h_b[1] * c2 + _k.h_a[2] * s4 + _k.h_b[2] * c4 + _k.h_a[3] * s8 + _k.h_b[3] * c8;
}

// duty limits of the output (the cc limits, FOC_CC_MIN and FOC_CC_MAX)
#define FOC_DUTY_MIN (FOC_CC_MIN / FOC_CC_FULL)
#define FOC_DUTY_MAX (FOC_CC_MAX / FOC_CC_FULL)
_Static_assert(FOC_CC_ZERO * 2.0f == FOC_CC_FULL, "duty 0.5 is cc zero");

// clamp to the duty limits. NaN passes: smol_duty_to_cc gives 0 (as before with the cc clamp).
static __force_inline float _clamp_duty(float d) {
	if (d < FOC_DUTY_MIN)
		return FOC_DUTY_MIN;
	if (d > FOC_DUTY_MAX)
		return FOC_DUTY_MAX;
	return d;
}

// terminal voltages v0, v1, v2 of terminals t0, t1, t2 to the duties of PWM period k (g: duty per V)
static __force_inline void _out_k(smol_bridge_out_t* out, size_t k, size_t t0, size_t t1, size_t t2, float v0, float v1, float v2, float g, bool three) {
	float base = 0.5f;
	if (three) {
		// 3-phase: the middle of the terminal voltages at the PWM zero (fmaxf, fminf: VMAXNM, VMINNM, no library call)
		const float mx = __builtin_fmaxf(__builtin_fmaxf(v0, v1), v2);
		const float mn = __builtin_fminf(__builtin_fminf(v0, v1), v2);
		base -= 0.5f * g * (mx + mn);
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
static void __not_in_flash_func(_out_uv)(smol_bridge_out_t* out, float u1, float u2, float we) {
	_Static_assert(SMOL_SERVO_PWM_PER_LOOP == 3, "periods k0, k1, k2");
	const float d = we * FOC_T_PWM;
	const float d2 = d * d;
	const float s = d * (1.0f - d2 * (1.0f / 6.0f));
	const float c = 1.0f - 0.5f * d2;
	const float g = _k.cc_per_v * (1.0f / FOC_CC_FULL);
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
		_out_k(out, 0, t0, t1, t2, cx0 - sy0, cx1 - sy1, cx2 - sy2, g, true);
		_out_k(out, 1, t0, t1, t2, x0, x1, x2, g, true);
		_out_k(out, 2, t0, t1, t2, cx0 + sy0, cx1 + sy1, cx2 + sy2, g, true);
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
	_out_k(out, 0, t0, t1, t2, a0, a1, -a1, g, false);
	_out_k(out, 1, t0, t1, t2, x0, x1, -x1, g, false);
	_out_k(out, 2, t0, t1, t2, b0, b1, -b1, g, false);
}

static void __not_in_flash_func(_fault)(foc_fault_t f, float v, smol_bridge_out_t* out) {
	_s.fault_v = v;
	_s.fault = f;
	_s.phase = FOC_PH_FAULT;
	smol_bridge_out_off(out);
}

// settle: zero winding voltage (all terminals at 50 % duty) until the rotor is still, then the current baseline. Returns true at the end.
// The baseline is the mean of the last FOC_BASE_LOOPS loops of a window of FOC_SETTLE_LOOPS in which the filtered angle stays within FOC_STILL_COUNTS.
static bool __not_in_flash_func(_settle_step)(uint32_t n, const float amps[SMOL_SERVO_PHASES][2], smol_bridge_out_t* out) {
	_out_uv(out, 0.0f, 0.0f, 0.0f);
	if (_s.have_ref) {
		if (!_s.win_set) {
			_s.still_ref = _s.ang;
			_s.still_f = 0.0f;
		}
		_s.still_f += ((float)(_s.ang - _s.still_ref) - _s.still_f) * (1.0f / FOC_STILL_TAU);
		if (!_s.win_set || (_absf(_s.still_f - _s.win_ang) > FOC_STILL_COUNTS)) {
			_s.win_set = true;
			_s.win0 = n;
			_s.win_ang = _s.still_f;
			_s.base_n = 0;
			for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p)
				_s.base_sum[p][0] = _s.base_sum[p][1] = 0.0f;
		}
	}
	const uint32_t k = n - _s.win0;
	// baseline of each sample: all terminals at cc 625, both samples valid
	if (k >= FOC_SETTLE_LOOPS - FOC_BASE_LOOPS) {
		for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
			_s.base_sum[p][0] += amps[p][0];
			_s.base_sum[p][1] += amps[p][1];
		}
		_s.base_n += 1u;
	}
	if (_s.win_set && (k + 1u >= FOC_SETTLE_LOOPS)) {
		for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
			_s.base[p][0] = _s.base_sum[p][0] / (float)_s.base_n;
			_s.base[p][1] = _s.base_sum[p][1] / (float)_s.base_n;
		}
		return true;
	}
	if (n + 1u >= FOC_SETTLE_MAX)
		_fault(FOC_FAULT_SETTLE, 0.0f, out);
	return false;
}

// reference to the current estimate (start, and the mode changes): position = the estimated angle, speed = the estimated speed (limit v_max)
static void __not_in_flash_func(_ref_to_est)(void) {
	_s.xr_i = _s.est_i;
	_s.xr_f = _s.est_f;
	_s.v = _clampf(_s.w / _k.k_w, _k.v_max);
}

// the setpoint of core 0, if a new one is complete. Returns true if a setpoint was applied.
static bool __not_in_flash_func(_take_cmd)(void) {
	const uint32_t sq = _cmd_seq;
	if ((sq & 1u) || (sq == _s.cmd_seen))
		return false;
	__dmb();
	const uint32_t type = _cmd_type;
	const float f = _cmd_f;
	const int32_t x = _cmd_x;
	__dmb();
	if (_cmd_seq != sq)
		return false;
	_s.cmd_seen = sq;
	const foc_mode_t m0 = _s.mode;
	// another mode ends the motion mode (core 0 does not send these in motion mode)
	if ((m0 == FOC_MOTION) && (type != FOC_CMD_MOTION) && (type != FOC_CMD_MOTION_OFF))
		smol_motion_core1_off();
	switch (type) {
		case FOC_CMD_IQ:
			_s.mode = FOC_TORQUE;
			_s.iq_set = f;
			break;
		case FOC_CMD_SPEED:
			if (m0 == FOC_TORQUE)
				_ref_to_est();
			_s.mode = FOC_SPEED;
			_s.w_set = _clampf(f, _k.v_max);
			break;
		case FOC_CMD_MOTION: {
			// at rest: the trajectory of the position mode is at its target, or the motion queue holds
			const bool rest_pos = (m0 == FOC_POS) && (_s.v == 0.0f) && (_s.acc == 0.0f) && (_s.xr_i == _s.xt) && (_s.xr_f == 0.0f);
			const bool rest_mot = (m0 == FOC_MOTION) && smol_motion_core1_at_rest();
			if (rest_pos || rest_mot) {
				_s.org = (int64_t)((uint64_t)(int64_t)_s.xr_i << 16) + (int64_t)(int32_t)(_s.xr_f * 65536.0f);
				_s.mode = FOC_MOTION;
				smol_motion_core1_enter(true);
			}
			else
				smol_motion_core1_enter(false);
			return true;
		}
		case FOC_CMD_MOTION_OFF:
			if ((m0 == FOC_MOTION) && smol_motion_core1_at_rest()) {
				_s.mode = FOC_POS;
				_s.xt = _s.xr_i;
				smol_motion_core1_off();
			}
			return true;
		case FOC_CMD_POS:
		case FOC_CMD_MOVE:
			if (m0 != FOC_POS) {
				_ref_to_est();
				_s.xt = _s.est_i;
			}
			_s.mode = FOC_POS;
			_s.xt = (type == FOC_CMD_POS) ? (_s.x0 + x) : (_s.xt + x);
			break;
		default:
			return false;
	}
	return true;
}

// trajectory to the target xt with the speed and acceleration limits. Sets v and acc.
static void __not_in_flash_func(_traj_step)(void) {
	const float a = _k.a_max;
	const float d = (float)(_s.xt - _s.xr_i) - _s.xr_f;
	const float ad = _absf(d);
	// the largest speed that can stop at the target (discrete: the stop distance of v is v^2 / 2a + v / 2)
	float vt = _sqrt(2.0f * a * ad + 0.25f * a * a) - 0.5f * a;
	if (vt > _k.v_max)
		vt = _k.v_max;
	if (vt > ad)
		vt = ad;
	if (d < 0.0f)
		vt = -vt;
	const float dv = _clampf(vt - _s.v, a);
	_s.v += dv;
	_s.acc = dv;
	if ((ad < 1e-3f) && (_absf(_s.v) <= a)) {
		_s.v = 0.0f;
		_s.acc = 0.0f;
		_s.xr_i = _s.xt;
		_s.xr_f = 0.0f;
		return;
	}
	float xf = _s.xr_f + _s.v;
	int32_t k = (int32_t)xf;
	if (xf < (float)k)
		k -= 1;
	_s.xr_i += k;
	_s.xr_f = xf - (float)k;
}

static void __not_in_flash_func(_win_add)(float ex, float wm, float iq_ref, float iq, float id, float um, float i1, float i2) {
	float* wa = _s.wa;
	wa[0] += 1.0f;
	wa[1] += ex;
	wa[2] += ex * ex;
	if (_absf(ex) > wa[3])
		wa[3] = _absf(ex);
	wa[4] += wm;
	wa[5] += iq_ref;
	wa[6] += iq;
	wa[7] += id;
	wa[8] += um;
	wa[12] += i1;
	wa[13] += i2;
	wa[14] += _s.kl;
	wa[15] += _s.ve;
	wa[16] += _s.dj;
	if ((uint32_t)wa[0] >= _win_loops) {
		const uint32_t slot = _win_count % FOC_WIN_RING;
		wa[9] = (float)(_s.est_i - _s.x0) + _s.est_f;
		wa[10] = (float)(_s.xt - _s.x0);
		wa[11] = _s.v * (FOC_FLOOP / (float)FOC_CPT);
		for (uint32_t i = 0; i < FOC_WIN_F; ++i) {
			_win_f[slot][i] = wa[i];
			wa[i] = 0.0f;
		}
		_win_sat[slot] = _s.w_sat;
		_win_bad[slot] = _s.w_bad;
		_win_mode[slot] = (uint32_t)_s.mode;
		_win_n[slot] = _s.n;
		_s.w_sat = 0;
		_s.w_bad = 0;
		__dmb();
		_win_count += 1u;
	}
}

static void __not_in_flash_func(_trace_add)(float wm, float iq_ref, float iq) {
	if (!_s.tr_on)
		return;
	if (_s.tr_k == 0u) {
		const uint32_t n = _tr_n;
		if (n >= FOC_TRACE_N) {
			_s.tr_on = false;
			return;
		}
		_tr[n][0] = (float)(_s.xr_i - _s.tr_x0) + _s.xr_f;
		_tr[n][1] = (float)(_s.est_i - _s.tr_x0) + _s.est_f;
		_tr[n][2] = wm;
		_tr[n][3] = iq_ref;
		_tr[n][4] = iq;
		__dmb();
		_tr_n = n + 1u;
	}
	_s.tr_k += 1u;
	if (_s.tr_k >= _tr_dec)
		_s.tr_k = 0;
}

void __not_in_flash_func(smol_foc_step)(const float amps[SMOL_SERVO_PHASES][2], const smol_isense_sel_t* sel, smol_bridge_out_t* out, uint32_t mag_raw) {
	if (!_k.ready || (_s.phase == FOC_PH_FAULT)) {
		smol_bridge_out_off(out);
		return;
	}
	const uint32_t n = _s.n;
	_s.n = n + 1u;
	_enc_update(mag_raw);
	if (_s.bad_run > FOC_ENC_BAD_MAX) {
		_fault(FOC_FAULT_ENCODER, (float)_s.bad_run, out);
		return;
	}
	if (_s.phase == FOC_PH_SETTLE) {
		if (_settle_step(n, amps, out)) {
			_s.phase = FOC_PH_RUN;
			_kf_init();
			_s.x0 = _s.est_i;
			_s.mode = FOC_POS;
			_s.xt = _s.est_i;
			_ref_to_est();
		}
		return;
	}
	const foc_gain_t* const g = &_g;
	// terminal currents from the valid samples (smol_isense_sel.h), the same method as the stage 2 tests. A terminal without a valid sample: -(the other 2), or the value of the last loop.
	smol_isense_currents(amps, _s.base, sel, &_k.rip, _s.a, _s.a_dt);
	smol_isense_skew(_k.ske, _k.ske_p, _s.a_dt, _s.ske);
	const float* const a = _s.a;
	for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
		if (_absf(a[p]) > FOC_ABORT_A) {
			_fault(FOC_FAULT_CURRENT, a[p], out);
			return;
		}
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
	const float wm = _s.w;
	if (_absf(wm) > _k.w_trip) {
		_fault(FOC_FAULT_SPEED, wm, out);
		return;
	}
	if (_take_cmd() && _tr_arm) {
		_tr_arm = false;
		_s.tr_on = true;
	}
	if (_tr_now) {
		_tr_now = false;
		_s.tr_on = true;
	}
	if (_s.tr_on && (_tr_n == 0u) && (_s.tr_k == 0u))
		_s.tr_x0 = _s.est_i;

	// reference
	float ex = 0.0f;
	uint32_t t_mot = 0;
	int64_t p_mot = 0;
	if (_s.mode == FOC_MOTION) {
		// the motion queue at the state time of this loop (bus time)
		t_mot = smol_usb_time_bus_ns32_safe(smol_servo_loop_wrap_clocks()) + (uint32_t)_k.t_ref_ns;
		float mv, ma;
		smol_motion_step(t_mot, &p_mot, &mv, &ma);
		const int64_t x = _s.org + p_mot;
		_s.xr_i = (int32_t)(x >> 16);
		_s.xr_f = (float)(uint32_t)(x & 0xffff) * (1.0f / 65536.0f);
		_s.v = mv;
		_s.acc = ma;
		_s.xt = _s.xr_i;
		ex = (float)(_s.xr_i - _s.est_i) + (_s.xr_f - _s.est_f);
		if (_absf(ex) > _k.follow) {
			_fault(FOC_FAULT_FOLLOW, ex, out);
			return;
		}
	}
	else if (_s.mode == FOC_POS) {
		_traj_step();
		ex = (float)(_s.xr_i - _s.est_i) + (_s.xr_f - _s.est_f);
		if (_absf(ex) > _k.follow) {
			_fault(FOC_FAULT_FOLLOW, ex, out);
			return;
		}
	}
	else if (_s.mode == FOC_SPEED) {
		const float dv = _clampf(_s.w_set - _s.v, _k.a_max);
		_s.v += dv;
		_s.acc = dv;
		_s.xr_i = _s.est_i;
		_s.xr_f = _s.est_f;
	}
	else {
		_s.v = 0.0f;
		_s.acc = 0.0f;
		_s.xr_i = _s.est_i;
		_s.xr_f = _s.est_f;
	}

	// LQR: q axis on the current demand i_dem (limit i_max), d axis to zero current
	const float y_det = _det_y(_k.t_out);
	float i_known = y_det;
	float i_dem;
	float vq;
	if (_s.mode == FOC_TORQUE) {
		i_dem = _clampf(_s.iq_set + y_det, _k.i_max);
		vq = g->lc_g * i_dem - g->lc_f[0] * _s.kq - g->lc_f[1] * (_s.p_q + _s.ve) - _s.ve;
	}
	else {
		const float w_ref = _s.v * _k.k_w;
		if (_k.drag_on) {
			float sg = w_ref / _k.drag_ws;
			if (sg > 1.0f)
				sg = 1.0f;
			else if (sg < -1.0f)
				sg = -1.0f;
			i_known += _k.drag_c * sg + _k.drag_b * w_ref;
		}
		// the motion part in A for J_0, times J / J_0 = 1 + delta: the same closed loop motion for each J
		const float jr = 1.0f + _s.dj;
		const float i_ref = g->j_kt * jr * _s.acc * _k.k_w * FOC_FLOOP + i_known + _s.kl;
		i_dem = _clampf(i_ref - jr * (g->lq_f[2] * (-_k.c2r * ex) + g->lq_f[3] * (wm - w_ref)) / g->lq_g, _k.i_max);
		vq = g->lq_g * i_dem - g->lq_f[0] * _s.kq - g->lq_f[1] * (_s.p_q + _s.ve) - _s.ve;
	}
	const float vd = -g->lc_f[0] * _s.kd - g->lc_f[1] * (_s.p_d + _s.ved) - _s.ved;
	_s.iq_last = i_dem;

	// decoupling and EMF on the estimated currents, |u| <= ulim, then the output in the frame of the next loop
	const float we = (float)_k.np * wm;
	const float dec_d = we * _k.l * _s.kq;
	const float dec_q = we * (_k.l * _s.kd + _k.psi);
	float ud = vd - dec_d;
	float uq = vq + dec_q;
	const float m2 = ud * ud + uq * uq;
	float um = _sqrt(m2);
	if (um > _k.ulim) {
		const float sc = _k.ulim / um;
		ud *= sc;
		uq *= sc;
		um = _k.ulim;
		_s.w_sat += 1u;
	}
	_sincos(_el_phase(_k.t_out, _k.theta0), &s, &c);
	_out_uv(out, ud * c - uq * s, ud * s + uq * c, we);

	// Kalman prediction: the voltages of the last loop act in this loop. Then the applied (limited) voltages, without the decoupling, for the next loop.
	_kf_predict(i_known, _s.acc * _k.c2r * FOC_FLOOP * FOC_FLOOP);
	_s.p_d = ud + dec_d;
	_s.p_q = uq - dec_q;

	_win_add(ex, wm, i_dem, iq, id, um, i1, i2);
	_trace_add(wm, i_dem, iq);
	if (_s.mode == FOC_MOTION)
		smol_motion_core1_log(t_mot, p_mot, ex, i_dem);
}

/**
 * Core 0
 */
static bool _running;
static foc_phase_t _phase_seen;
static uint32_t _win_read;
static bool _log_on;
// the last position target from the start (counts), for the status
static float _x_target;
static uint32_t _dump_i, _dump_step;
static bool _dumping;
static int _design(const smol_motor_param_t* m, foc_gain_t* g, bool verbose);

// the J estimate and its sd (g cm^2), from the core 1 values (read without a lock: approximate)
static void _j_est(float* j, float* sd) {
	const float d = *(volatile float*)&_s.dj;
	const float p33 = *(volatile float*)&_s.P[9];
	*j = 1e7f * _k.j0 * (1.0f + d);
	*sd = 1e7f * _k.j0 * sqrtf(fmaxf(p33, 0.0f));
}

static void _sin_init(void) {
	if (_sin_ready)
		return;
	for (uint32_t i = 0; i <= FOC_SIN_N; ++i)
		_sin_tab[i] = sinf(FOC_TWO_PI * (float)i / (float)FOC_SIN_N);
	_sin_ready = true;
}

static void _print_cfg(void) {
	info_println("foc: config: LQR lqr_i %.3f A, lqr_x %.1f counts, lqr_w %.2f rev/s, lqr_u %.2f V. Kalman kf_v %.3f V, kf_t %.3f A, kf_l %.2f A/sqrt(s), kf_e %.3f V/sqrt(s), kf_i %.3f A, kf_x %.2f counts, kf_xs %.1f us, kf_j %.3f /sqrt(s), j_sd %.2f",
		_cfg.lqr_i, _cfg.lqr_x, _cfg.lqr_w, _cfg.lqr_u, _cfg.kf_v, _cfg.kf_t, _cfg.kf_l, _cfg.kf_e, _cfg.kf_i, _cfg.kf_x, _cfg.kf_xs, _cfg.kf_j, _cfg.j_sd);
	const char* i_src = "";
	const float i_max = _i_max_eff(&i_src);
	info_println("foc: config: i_max %.2f A (%s), v_max %.2f rev/s, a_max %.1f rev/s^2, follow %.3f rev, w_trip %.1f rev/s, det_ff %d, rip_ff %d, drag_ff %d, j_adapt %d, i_delay %d, skew %d, pwm_rip %d, window %.0f ms",
		i_max, i_src, _cfg.v_max, _cfg.a_max, _cfg.follow, _cfg.w_trip, (int)_cfg.det_ff, (int)_cfg.rip_ff, (int)_cfg.drag_ff, (int)_cfg.j_adapt, (int)_cfg.i_delay, (int)_cfg.skew, (int)_cfg.pwm_rip, 1e3f * (float)_cfg.win_loops / FOC_FLOOP);
}

/**
 * LQG gains (core 0, double). Model and weights: see the file header and notes/foc-servo.md 6.
 * The larger matrices are static (core 0 stack 4 KB). Returns -1 if a Riccati equation has no solution.
 */
static int _design(const smol_motor_param_t* m, foc_gain_t* g, bool verbose) {
	const double t = 1.0 / (double)SMOL_SERVO_LOOP_FREQ_HZ;
	const double r = m->r, l = m->l, j = m->j;
	// torque constant: np psi (2-phase), 1.5 np psi (3-phase, amplitude-invariant Clarke)
	const double kt = ((m->phases == 3u) ? 1.5 : 1.0) * (double)m->np * (double)m->psi;
	const double c2r = 2.0 * M_PI / (double)FOC_CPT;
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
	const double sv = ((double)_cfg.kf_v * (double)_cfg.kf_v + v_jit * v_jit) * t;
	const double st = (double)_cfg.kf_t * (double)_cfg.kf_t * t;
	const double sl = (double)_cfg.kf_l * (double)_cfg.kf_l;
	const double se = (double)_cfg.kf_e * (double)_cfg.kf_e;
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
	const double rki = (double)_cfg.kf_i * (double)_cfg.kf_i;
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
	const double ei = (double)_cfg.lqr_i, ex = (double)_cfg.lqr_x * c2r, ew = (double)_cfg.lqr_w * 2.0 * M_PI, eu = (double)_cfg.lqr_u;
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
		err_println("foc: LQG design: no Riccati solution (Kalman current %d, LQR q %d, current %d)", n_ke, n_lq, n_lc);
		return -1;
	}
	g->j_kt = (float)(j / kt);
	g->c0 = (float)(kt / j);
	g->ke_a = (float)ad[0];
	g->ke_b = (float)bd[0];
	g->ke_k[0] = (float)ke[0];
	g->ke_k[1] = (float)ke[1];
	const double i_age = ((double)lt.i_age_ns[0] + (double)lt.i_age_ns[1] + (double)lt.i_age_ns[2]) / 3.0;
	g->i_lag = _cfg.i_delay ? (float)((t_s + 1e-9 * i_age) / t) : 0.0f;
	g->t_enc = (float)t_enc;
	// mechanical filter noise per loop: the torque current noise on w (at J_0, core 1 multiplies by (J_0 / J^)^2), and the theta terms of Qc T + (A Qc + Qc A^T) T^2 / 2 + A Qc A^T T^3 / 3
	const double qw = st * (kt / j) * (kt / j) * t;
	g->q_ww = (float)qw;
	g->q_xw = (float)(qw * t * 0.5);
	g->q_xx = (float)(qw * t * t / 3.0);
	g->q_l = (float)(sl * t);
	const double rx = (double)_cfg.kf_x * c2r;
	g->r_x = (float)(rx * rx);
	const double ts = 1e-6 * (double)_cfg.kf_xs;
	g->r_xw = (float)(ts * ts / 12.0);
	// delta random walk (0 without the J estimate)
	g->q_r = _cfg.j_adapt ? (float)((double)_cfg.kf_j * (double)_cfg.kf_j * t) : 0.0f;
	// start covariance: theta from the encoder noise, w 1 rad/s, i_l 0.1 A, delta j_sd (0 without the J estimate)
	const double j_sd = _cfg.j_adapt ? (double)_cfg.j_sd : 0.0;
	for (int i = 0; i < 10; ++i)
		g->p0[i] = 0.0f;
	g->p0[0] = g->r_x;
	g->p0[4] = 1.0f;
	g->p0[7] = 0.01f;
	g->p0[9] = (float)(j_sd * j_sd);
	g->p33_max = g->p0[9];
	for (int i = 0; i < 4; ++i)
		g->lq_f[i] = (float)fq[i];
	g->lq_g = (float)(fq[0] + r * (1.0 + fq[1]));
	g->lc_f[0] = (float)fc[0];
	g->lc_f[1] = (float)fc[1];
	g->lc_g = (float)(fc[0] + r * (1.0 + fc[1]));
	if (!verbose)
		return 0;
	info_println("foc: LQG: current filter (%d doubling steps): K i %.4f, v_e %.4g. Mechanical filter [theta, w, i_l, delta]: t_enc %.1f us, J_0 %.1f g cm^2, J estimate %s, delta sd %.2f, random walk %.3f / sqrt(s)",
		n_ke, ke[0], ke[1], 1e6 * t_enc, 1e7 * j, _cfg.j_adapt ? "on" : "off (j_adapt 0)", j_sd, _cfg.j_adapt ? (double)_cfg.kf_j : 0.0);
	info_println("foc: LQG: process voltage noise kf_v %.3f V and the terminal edge jitter %.1f mV per loop (TMC6200 synchronization, sd %.1f ns per edge); output time sd %.1f ns (TMC6200 clock and analog delay)",
		(double)_cfg.kf_v, 1e3 * v_jit, (double)lt.edge_jitter_ns, (double)lt.u_time_sd_ns);
	info_println("foc: LQG: LQR at J_0 (%d, %d steps) q: f_i %.3f V/A, f_p %.4f, f_th %.2f V/rad, f_w %.4f V s/rad, g %.3f V/A. Current only: f_i %.3f V/A, f_p %.4f, g %.3f V/A",
		n_lq, n_lc, fq[0], fq[1], fq[2], fq[3], (double)g->lq_g, fc[0], fc[1], (double)g->lc_g);
	return 0;
}

static int _prepare(void) {
	if (smol_servo_loop_state() == SMOL_LOOP_CONTROL) {
		warn_println("foc: the servo runs (stop first)");
		return -1;
	}
	if (smol_servo_loop_state() == SMOL_LOOP_MOTOR_ID) {
		warn_println("foc: a motor id test runs");
		return -1;
	}
	smol_motor_param_t m;
	bool psi_ok = false;
	if (smol_motor_dyn_get_param(&m, &psi_ok) != 0) {
		err_println("foc: theta0 is not known: run id_spin (spin test) and id_speed (speed levels) first, or dyn_set theta0_deg");
		return -1;
	}
	if (!(m.j > 0.0f)) {
		err_println("foc: J is not known: run id_dyn (J pulses or speed ramps) or dyn_set j_gcm2");
		return -1;
	}
	if ((m.phases != 2u) && (m.phases != 3u)) {
		err_println("foc: %" PRIu32 "-phase motor not possible (2 or 3)", m.phases);
		return -1;
	}
	if ((m.phases == 2u) && (m.shared > 2u)) {
		err_println("foc: shared terminal %" PRIu32 " not possible", m.shared);
		return -1;
	}
	if (!psi_ok)
		warn_println("foc: psi_m is not measured (no id_speed): the default %.3f mWb is used", 1e3f * m.psi);
	if (m.det_valid && ((m.det_h < 1u) || (m.det_h > 32u))) {
		warn_println("foc: the detent of the spin test has the harmonic %" PRIu32 " (1..32): no detent and ripple feedforward", m.det_h);
		m.det_valid = false;
	}
	if (!m.det_valid)
		warn_println("foc: no detent from the spin test: no detent and ripple feedforward");
	const float vb = smol_adc_vbus();
	if (!(vb > 5.0f)) {
		err_println("foc: VBUS %.2f V too low", vb);
		return -1;
	}
	_sin_init();
	_k.ready = false;
	__dmb();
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
	_k.t_adv = m.t_adv;
	_k.l = m.l;
	// PWM ripple of the current samples: model L (2-phase: winding, 3-phase: per phase), VBUS
	{
		smol_edge_delay_t ed;
		smol_servo_edge_delay(&ed);
		smol_isense_rip_init(&_k.rip, _cfg.pwm_rip, _k.three, _k.ta, _k.tb, _k.tc, vb, m.l, ed.mean_ns);
	}
	_k.psi = m.psi;
	_k.cc_per_v = FOC_CC_FULL / vb;
	// all 3 terminals in cc 25..1225 (FOC_CC_MIN..MAX), no margin: 2-phase |u| <= sqrt(2) (625 - 25) / 1250 VBUS (0.68 VBUS)
	// 3-phase: |u_alpha beta| <= (cc range) / sqrt 3 with the middle offset (the same as stage 2, 0.55 VBUS)
	if (_k.three)
		_k.ulim = 0.57735027f * (FOC_CC_MAX - FOC_CC_MIN) / FOC_CC_FULL * vb;
	else
		_k.ulim = 1.41421356f * (FOC_CC_ZERO - FOC_CC_MIN) / FOC_CC_FULL * vb;
	_k.kt = (_k.three ? 1.5f : 1.0f) * (float)m.np * m.psi;
	_k.k_w = FOC_TWO_PI * FOC_FLOOP / (float)FOC_CPT;
	_k.c2r = FOC_TWO_PI / (float)FOC_CPT;
	_k.r2c = (float)FOC_CPT / FOC_TWO_PI;
	_k.r = m.r;
	{
		// output advance 1.5 loops from the state. A dyn_set t_adv_us (not the timing value) shifts only the output: t_out + (t_adv - timing).
		smol_loop_timing_t lt;
		smol_servo_loop_timing(&lt);
		const double t_s = 1e-9 * (double)lt.u_time_ns - 1.5 / (double)FOC_FLOOP;
		const double t_adv_timing = 1e-9 * (double)(lt.enc_age_ns + lt.u_time_ns);
		_k.t_out = (float)(1.5 / (double)FOC_FLOOP + ((double)m.t_adv - t_adv_timing));
		_k.t_ref_ns = (int32_t)lround(1e9 * t_s);
		if (fabs((double)m.t_adv - t_adv_timing) > 1e-6)
			warn_println("foc: t_adv %.1f us is not the timing value %.1f us: the output angle moves by %.1f us", 1e6 * (double)m.t_adv, 1e6 * t_adv_timing, 1e6 * ((double)m.t_adv - t_adv_timing));
		const double i_age = ((double)lt.i_age_ns[0] + (double)lt.i_age_ns[1] + (double)lt.i_age_ns[2]) / 3.0;
		_k.t_ci = _cfg.i_delay ? (float)(t_s + 1e-9 * i_age) : 0.0f;
		if (_cfg.skew) {
			smol_servo_loop_skew_matrix(_k.three, _k.ta, _k.tb, _k.tc, i_age, _k.ske);
			smol_servo_loop_skew_terms(_k.three, _k.ta, _k.tb, _k.tc, _k.ske_p);
		}
		else {
			_k.ske[0] = _k.ske[1] = _k.ske[2] = _k.ske[3] = 0.0f;
			memset(_k.ske_p, 0, sizeof(_k.ske_p));
		}
		info_println("foc: timing: state %.1f us after the loop wrap, encoder delay t_enc %.1f us, current time %.1f us before the state (%s), skew %s, output %.1f us after the state",
			1e6 * t_s, 1e6 * (1e-9 * (double)lt.enc_age_ns + t_s), 1e6 * (double)_k.t_ci, _cfg.i_delay ? "i_delay on" : "i_delay off: 0", _cfg.skew ? "on" : "off", 1e6 * (double)_k.t_out);
	}
	_k.j0 = m.j;
	_k.j_on = _cfg.j_adapt;
	if (_design(&m, &_g, true) != 0)
		return -1;
	const char* i_src = "";
	_k.i_max = _i_max_eff(&i_src);
	_k.v_max = _cfg.v_max * (float)FOC_CPT / FOC_FLOOP;
	_k.a_max = _cfg.a_max * (float)FOC_CPT / (FOC_FLOOP * FOC_FLOOP);
	_k.follow = _cfg.follow * (float)FOC_CPT;
	_k.w_trip = FOC_TWO_PI * _cfg.w_trip;
	_k.drag_on = _cfg.drag_ff;
	_k.drag_c = m.tau_ci / _k.kt;
	_k.drag_b = m.b_i / _k.kt;
	_k.drag_ws = FOC_TWO_PI * 0.05f;
	_k.det_on = (_cfg.det_ff || _cfg.rip_ff) && m.det_valid;
	for (int h = 0; h < 2; ++h) {
		_k.h_a[h] = _cfg.rip_ff ? m.rip_a[h] : 0.0f;
		_k.h_b[h] = _cfg.rip_ff ? m.rip_b[h] : 0.0f;
		_k.h_a[h + 2] = _cfg.det_ff ? m.det_a[h] : 0.0f;
		_k.h_b[h + 2] = _cfg.det_ff ? m.det_b[h] : 0.0f;
	}
	_k.det_th0_rev = m.det_th0 / FOC_TWO_PI;
	_k.det_h = (float)m.det_h;
	_k.det_h4 = (m.det_h == 4u);
	memset(&_s, 0, sizeof(_s));
	_s.cmd_seen = _cmd_seq;
	_win_loops = _cfg.win_loops;
	_win_read = _win_count;
	_tr_arm = false;
	_tr_now = false;
	_phase_seen = FOC_PH_SETTLE;
	_x_target = 0.0f;
	__dmb();
	_k.ready = true;
	__dmb();
	char mstr[24];
	if (_k.three)
		snprintf(mstr, sizeof(mstr), "3-phase A %c %c", "ABC"[_k.tb], "ABC"[_k.tc]);
	else
		snprintf(mstr, sizeof(mstr), "shared %c", "ABC"[m.shared]);
	info_println("foc: motor: %s, np %" PRIu32 ", R %.3f Ohm, L %.3f mH, psi_m %.4f mWb (k_t %.4f N m/A), theta0 %.2f deg el., t_adv %.1f us, J %.4g kg m^2, tau_ci %.3f mN m, B_i %.4f mN m s",
		mstr, m.np, m.r, 1e3f * m.l, 1e3f * m.psi, _k.kt, 360.0f * m.theta0, 1e6f * m.t_adv, m.j, 1e3f * m.tau_ci, 1e3f * m.b_i);
	info_println("foc: |u| max %.2f V", _k.ulim);
	_print_cfg();
	return 0;
}

static int _start(void) {
	if (_prepare() != 0)
		return -1;
	if (smol_servo_loop_request_state(SMOL_LOOP_CONTROL) != 0) {
		_k.ready = false;
		return -1;
	}
	_running = true;
	info_println("foc: start: settle and current baseline, then position hold");
	return 0;
}

static void _send_cmd(foc_cmd_type_t type, float f, int32_t x) {
	const uint32_t sq = _cmd_seq;
	_cmd_seq = sq + 1u;
	__dmb();
	_cmd_type = (uint32_t)type;
	_cmd_f = f;
	_cmd_x = x;
	__dmb();
	_cmd_seq = sq + 2u;
}

static bool _check_run(void) {
	if (!_running || (smol_servo_loop_state() != SMOL_LOOP_CONTROL)) {
		warn_println("foc: the servo does not run (foc_start)");
		return false;
	}
	if (smol_motion_active()) {
		warn_println("foc: motion mode: no setpoints (mot_disable first)");
		return false;
	}
	return true;
}

static void _print_win(uint32_t idx) {
	const uint32_t slot = idx % FOC_WIN_RING;
	float f[FOC_WIN_F];
	for (uint32_t i = 0; i < FOC_WIN_F; ++i)
		f[i] = _win_f[slot][i];
	const float n = (f[0] > 0.0f) ? f[0] : 1.0f;
	const float em = f[1] / n;
	const float er = sqrtf(fmaxf(f[2] / n, 0.0f));
	const float t_s = (float)_win_n[slot] / FOC_FLOOP;
	const uint32_t md = _win_mode[slot];
	info_println("foc: %.2f s %s: x %.4f rev (target %.4f, v_ref %.3f rev/s), e_x mean %.2f rms %.2f max %.2f counts, w %.3f rev/s, i_q %.1f mA (ref %.1f), i_d %.1f mA, load %.1f mA, v_e %.3f V, |u| %.2f V, i1 %.1f i2 %.1f mA, sat %" PRIu32 ", enc bad %" PRIu32 ", J %.1f g cm^2",
		t_s, (md < 4u) ? _mode_names[md] : "?", f[9] / (float)FOC_CPT, f[10] / (float)FOC_CPT, f[11], em, er, f[3], f[4] / n / FOC_TWO_PI, 1e3f * f[6] / n, 1e3f * f[5] / n, 1e3f * f[7] / n, 1e3f * f[14] / n, f[15] / n, f[8] / n, 1e3f * f[12] / n, 1e3f * f[13] / n,
		_win_sat[slot], _win_bad[slot], 1e7f * _k.j0 * (1.0f + f[16] / n));
}

static void _core0_run(void);

void smol_foc_core0_run(void) {
	_core0_run();
	smol_motion_core0_run();
}

bool smol_foc_is_running(void) {
	return _running;
}

bool smol_foc_motion_request(bool on) {
	if (!_running || (smol_servo_loop_state() != SMOL_LOOP_CONTROL) || (_s.phase != FOC_PH_RUN))
		return false;
	_send_cmd(on ? FOC_CMD_MOTION : FOC_CMD_MOTION_OFF, 0.0f, 0);
	return true;
}

static void _core0_run(void) {
	if (_dumping) {
		const uint32_t nt = _tr_n;
		for (uint32_t k = 0; (k < 32u) && (_dump_i < nt); ++k, _dump_i += _dump_step) {
			info_println("foc: trace %4" PRIu32 " %.2f %.2f %.3f %.4f %.4f", _dump_i, _tr[_dump_i][0], _tr[_dump_i][1], _tr[_dump_i][2], _tr[_dump_i][3], _tr[_dump_i][4]);
		}
		if (_dump_i >= nt) {
			_dumping = false;
			info_println("foc: trace end");
		}
	}
	if (!_running)
		return;
	const foc_phase_t ph = _s.phase;
	if (ph != _phase_seen) {
		_phase_seen = ph;
		if (ph == FOC_PH_RUN) {
			info_println("foc: running (%.1f ms settle), baseline A %.1f B %.1f C %.1f mA, position hold at %.4f rev (encoder)",
				1e3f * (float)_s.n / FOC_FLOOP, 500.0f * (_s.base[0][0] + _s.base[0][1]), 500.0f * (_s.base[1][0] + _s.base[1][1]), 500.0f * (_s.base[2][0] + _s.base[2][1]), (float)_s.x0 / (float)FOC_CPT);
		}
		else if (ph == FOC_PH_FAULT) {
			const foc_fault_t f = _s.fault;
			err_println("foc: fault: %s (%.3f), bridge off, state off", (f < 6) ? _fault_names[f] : "?", _s.fault_v);
			smol_servo_loop_request_state(SMOL_LOOP_OFF);
			_running = false;
			_k.ready = false;
			return;
		}
	}
	if (smol_servo_loop_state() != SMOL_LOOP_CONTROL) {
		// stop, or the loop left CONTROL (TMC6200 disabled, overcurrent fault)
		info_println("foc: stopped (loop state %s)", smol_servo_loop_state_name(smol_servo_loop_state()));
		_running = false;
		_k.ready = false;
		return;
	}
	const uint32_t wc = _win_count;
	if (wc - _win_read > FOC_WIN_RING)
		_win_read = wc - FOC_WIN_RING;
	while (_win_read != wc) {
		__dmb();
		if (_log_on)
			_print_win(_win_read);
		_win_read += 1u;
	}
}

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

// status window length (also while the servo runs: core 1 reads _win_loops at each window end)
static int _set_cfg_win(double ms) {
	if (!(ms >= 5.0) || (ms > 10000.0)) {
		warn_println("foc: window %.1f ms: not possible (5..10000 ms)", ms);
		return -1;
	}
	_cfg.win_loops = (uint32_t)(ms * 1e-3 * FOC_FLOOP + 0.5);
	_win_loops = _cfg.win_loops;
	return 0;
}

static int _set_cfg(const char* args) {
	char name[16];
	size_t k = 0;
	const char* p = args;
	while (*p == ' ')
		++p;
	while (*p && (*p != ' ') && (k + 1 < sizeof(name)))
		name[k++] = *p++;
	name[k] = 0;
	double v = 0;
	if ((k == 0) || (_args_f(p, &v, 1) != 1) || !(v >= 0.0))
		return -1;
	const bool pos = (v > 0.0);
	if (!strcmp(name, "lqr_i") && pos) _cfg.lqr_i = (float)v;
	else if (!strcmp(name, "lqr_x") && pos) _cfg.lqr_x = (float)v;
	else if (!strcmp(name, "lqr_w") && pos) _cfg.lqr_w = (float)v;
	else if (!strcmp(name, "lqr_u") && pos) _cfg.lqr_u = (float)v;
	else if (!strcmp(name, "kf_v") && pos) _cfg.kf_v = (float)v;
	else if (!strcmp(name, "kf_t") && pos) _cfg.kf_t = (float)v;
	else if (!strcmp(name, "kf_l") && pos) _cfg.kf_l = (float)v;
	else if (!strcmp(name, "kf_e") && pos) _cfg.kf_e = (float)v;
	else if (!strcmp(name, "kf_i") && pos) _cfg.kf_i = (float)v;
	else if (!strcmp(name, "kf_x") && pos) _cfg.kf_x = (float)v;
	else if (!strcmp(name, "kf_xs") && (v >= 0.0) && (v <= 1000.0)) _cfg.kf_xs = (float)v;
	else if (!strcmp(name, "kf_j")) _cfg.kf_j = (float)v;
	else if (!strcmp(name, "j_sd") && (v <= 3.0)) _cfg.j_sd = (float)v;
	else if (!strcmp(name, "i_max") && (v > 0.0) && (v <= FOC_I_MAX_CAP)) {
		_cfg.i_max = (float)v;
		_i_max_set = true;
	}
	else if (!strcmp(name, "v_max") && (v > 0.0)) _cfg.v_max = (float)v;
	else if (!strcmp(name, "a_max") && (v > 0.0)) _cfg.a_max = (float)v;
	else if (!strcmp(name, "follow") && (v > 0.0)) _cfg.follow = (float)v;
	else if (!strcmp(name, "w_trip") && (v > 0.0)) _cfg.w_trip = (float)v;
	else if (!strcmp(name, "det_ff")) _cfg.det_ff = (v != 0.0);
	else if (!strcmp(name, "rip_ff")) _cfg.rip_ff = (v != 0.0);
	else if (!strcmp(name, "drag_ff")) _cfg.drag_ff = (v != 0.0);
	else if (!strcmp(name, "j_adapt")) _cfg.j_adapt = (v != 0.0);
	else if (!strcmp(name, "i_delay")) _cfg.i_delay = (v != 0.0);
	else if (!strcmp(name, "skew")) _cfg.skew = (v != 0.0);
	else if (!strcmp(name, "pwm_rip")) _cfg.pwm_rip = (v != 0.0);
	else if (!strcmp(name, "win_ms")) return _set_cfg_win(v);
	else
		return -1;
	return 0;
}

static int32_t _rev_to_counts(double rev) {
	const double c = rev * (double)FOC_CPT;
	if (!(fabs(c) < 1e9))
		return 0;
	return (int32_t)lround(c);
}

bool smol_foc_command(const char* cmd, const char* args) {
	if (!strcmp(cmd, "foc_start")) {
		// foc_start: settle, baseline, then position hold
		_start();
	}
	else if (!strcmp(cmd, "foc_iq")) {
		// foc_iq <mA>: torque mode. The detent and ripple feedforward is added (det_ff, rip_ff), the friction feedforward is not.
		double v[1] = {0};
		if (_args_f(args, v, 1) != 1) {
			warn_println("usage: foc_iq <mA>");
			return true;
		}
		if (_check_run())
			_send_cmd(FOC_CMD_IQ, (float)(1e-3 * v[0]), 0);
	}
	else if (!strcmp(cmd, "foc_speed")) {
		// foc_speed <rev/s>: speed mode (ramp with a_max)
		double v[1] = {0};
		if (_args_f(args, v, 1) != 1) {
			warn_println("usage: foc_speed <rev/s>");
			return true;
		}
		if (_check_run())
			_send_cmd(FOC_CMD_SPEED, (float)(v[0] * (double)FOC_CPT / (double)FOC_FLOOP), 0);
	}
	else if (!strcmp(cmd, "foc_pos") || !strcmp(cmd, "foc_move")) {
		// foc_pos <rev>: position mode, target from the start position. foc_move <rev>: target from the last target.
		const bool rel = !strcmp(cmd, "foc_move");
		double v[1] = {0};
		if (_args_f(args, v, 1) != 1) {
			warn_println("usage: %s <rev>", cmd);
			return true;
		}
		if (_check_run()) {
			const int32_t x = _rev_to_counts(v[0]);
			_send_cmd(rel ? FOC_CMD_MOVE : FOC_CMD_POS, 0.0f, x);
			_x_target = rel ? (_x_target + (float)x) : (float)x;
		}
	}
	else if (!strcmp(cmd, "foc_status")) {
		if (!_running) {
			info_println("foc: not running");
			return true;
		}
		const uint32_t wc = _win_count;
		if ((_s.phase != FOC_PH_RUN) || (wc == 0u)) {
			info_println("foc: settle (no status window yet)");
			return true;
		}
		_print_win(wc - 1u);
		float j, sd;
		_j_est(&j, &sd);
		info_println("foc: J estimate: J %.1f g cm^2, sd %.1f (start %.1f)%s", j, sd, 1e7f * _k.j0, _k.j_on ? "" : " (j_adapt 0: off)");
	}
	else if (!strcmp(cmd, "foc_log")) {
		// foc_log [ms]: print each status window (0: off). The window length changes at once.
		double v[1] = {_log_on ? 1e3 * (double)_cfg.win_loops / (double)FOC_FLOOP : 0.0};
		if (_args_f(args, v, 1) < 0) {
			warn_println("usage: foc_log [window ms, 0 off]");
			return true;
		}
		if (v[0] <= 0.0)
			_log_on = false;
		else if (_set_cfg_win(v[0]) == 0) {
			_log_on = true;
		}
	}
	else if (!strcmp(cmd, "foc_trace")) {
		// foc_trace [loops per sample] [now]: record 2048 samples from the next setpoint (or at once with "now")
		double v[1] = {1};
		const char* now = strstr(args, "now");
		if ((_args_f(args, v, 1) < 0 && !now) || (v[0] < 1.0)) {
			warn_println("usage: foc_trace [loops per sample] [now]");
			return true;
		}
		_tr_dec = (uint32_t)v[0];
		_tr_n = 0;
		__dmb();
		if (now)
			_tr_now = true;
		else
			_tr_arm = true;
		info_println("foc: trace: %u samples, each %.2f ms, start %s", (unsigned)FOC_TRACE_N, 1e3 * v[0] / (double)FOC_FLOOP, now ? "now" : "at the next setpoint");
	}
	else if (!strcmp(cmd, "foc_dump")) {
		// foc_dump [step]: the trace (x_ref, x counts from the trace start, w rad/s, i_q ref and i_q A)
		double v[1] = {1};
		_args_f(args, v, 1);
		_dump_step = (v[0] >= 1.0) ? (uint32_t)v[0] : 1u;
		_dump_i = 0;
		_dumping = true;
		info_println("foc: trace: %" PRIu32 " samples, each %.2f ms: index x_ref x (counts) w (rad/s) i_q_ref i_q (A)", (uint32_t)_tr_n, 1e3 * (double)_tr_dec / (double)FOC_FLOOP);
	}
	else if (!strcmp(cmd, "foc_param")) {
		_print_cfg();
	}
	else if (!strcmp(cmd, "foc_set")) {
		if (_running) {
			warn_println("foc: foc_set only while the servo does not run");
			return true;
		}
		if (_set_cfg(args) != 0)
			warn_println("usage: foc_set <lqr_i|lqr_x|lqr_w|lqr_u|kf_v|kf_t|kf_l|kf_e|kf_i|kf_x|kf_xs|kf_j|j_sd|i_max|v_max|a_max|follow|w_trip|det_ff|rip_ff|drag_ff|j_adapt|i_delay|skew|pwm_rip|win_ms> <value> (A, counts, us, rev/s, V, A/sqrt(s), rev, rev/s^2, 0/1, ms)");
		else
			_print_cfg();
	}
	else
		return false;
	return true;
}
