#pragma once

/**
 * Shared LQG controller (notes/stage2-lqg-plan.md): the estimators, the LQR law and the output of the FOC servo (smol_foc.c). Later also the stage 2 tests (smol_motor_dyn.c).
 * Only one user at a time (loop state CONTROL or MOTOR_ID), thus one copy of the parameters (smol_ctl_k), the gains (smol_ctl_g) and the state (smol_ctl_s).
 * - Core 0: smol_ctl_sin_init(), smol_ctl_prepare() (parameters and LQG gains) and smol_ctl_reset() only while core 1 does not use the module.
 * - Core 1: smol_ctl_enc_update(), smol_ctl_kf_init(), smol_ctl_measure(), smol_ctl_frame(), smol_ctl_det_y(), smol_ctl_control(), smol_ctl_out_uv(). RAM only (tools/check_core1_ram.py).
 * - The user (the mode logic: references, trajectory, faults) reads the state smol_ctl_s directly, and writes only the current baseline (base). w_bad counts the encoder errors since the reset (the user keeps the count at its window start).
 * Units: position in encoder counts (16384 per turn, integer part and fraction), reference speed in counts per loop, reference acceleration in counts per loop^2, estimated speed in rad/s (mechanical).
 * Model and timing: see smol_ctl.c and notes/foc-servo.md.
 */

#include "smol_motor_param.h"
#include "smol_isense_sel.h"
#include "smol_servo_loop.h"
#include "smol_servo_parameters.h"

#include <stdbool.h>
#include <stdint.h>

#define SMOL_CTL_CPT (16384u)
// J estimate: limits of delta = J / J_0 - 1 (J 0.25..4 times J_0)
#define SMOL_CTL_JD_MIN (-0.75f)
#define SMOL_CTL_JD_MAX (3.0f)

/**
 * LQG tuning (core 0, the user sets it). The defaults: SMOL_CTL_CFG_DEFAULT.
 */
typedef struct {
	// LQR weights (Bryson): allowed current error (A), position error (counts), speed error (rev/s), voltage (V)
	float lqr_i;
	float lqr_x;
	float lqr_w;
	float lqr_u;
	// Kalman noise: process voltage (V) and torque as a current (A), each as the sd of the mean over one loop (white noise); load random walk (A per sqrt(s)), voltage error random walk (V per sqrt(s));
	// kf_i: model error of each current sample (A, sd), it adds to the measured sample noise of the baseline window (notes/foc-servo.md 9); encoder (counts, sd)
	float kf_v;
	float kf_t;
	float kf_l;
	float kf_e;
	float kf_i;
	// random walk of the offset b common to all current samples (A per sqrt(s), notes/foc-servo.md 9)
	float kf_b;
	float kf_x;
	// ANGLEUNC sample period (us) for the speed term of the encoder variance, 0: no speed term
	float kf_xs;
	// J estimate: random walk of delta = J / J_0 - 1 (per sqrt(s)), sd of delta at the start
	float kf_j;
	float j_sd;
	// J estimate on (0: delta stays 0, thus J stays J_0 of the motor parameters)
	bool j_adapt;
	// J sensitivity gate (rev/s, 0: off): the J sensitivity a_ref has the factor clamp(|w_ref| / j_gate - 1, 0, 1). Thus no J sensitivity below j_gate (start from rest and stop:
	// static friction, breakaway, stick, stage2-lqg-plan.md 1.18), and a linear ramp to the full value at 2 j_gate (a step moved delta with the cogging, stage2-lqg-plan.md 1.20, 1.21).
	float j_gate;
	// EMF decoupling at the speed of the output time: w^ + a_ref t_out (notes/stage2-lqg-plan.md 1.16). 0: w^ (the state time, 1.5 loops before the output).
	bool emf_a;
	// J uncertainty from the motion (notes/stage2-lqg-plan.md 1.15):
	// j_cal 1: the start sd of delta is the calibration sd (smol_motor_param_t j_sd / j), and j_sd is the upper limit of the delta sd (0: j_sd is the start value and the limit, as before).
	// j_an (rev/s^2, 0: off): the delta random walk kf_j is for |a_ref| = j_an, and proportional to |a_ref| (the variance to a_ref^2).
	// j_wth (rev/s, 0: off): threshold speed. The delta random walk also has the factor clamp((|w_ref| - j_wth) / j_ww, 0, 1) (ReLU above the threshold).
	// j_lo (0: off, needs j_wth): below the threshold, the acceleration has the process noise j_lo |a_ref| (1 - |w_ref| / j_wth) (inverse ReLU): there the encoder gives J less weight.
	bool j_cal;
	float j_an;
	float j_wth;
	float j_ww;
	float j_lo;
	// stick state of the mechanical filter (test, notes/stage2-lqg-plan.md 1.11): in the slip state the filter friction is drag_c sign(w) + drag_b w (no linear zone).
	// Stop: the friction would reverse w in this loop and |i_q - i_det - i_l| <= stick_k drag_c. In the stick state w = 0, theta does not change, i_l and delta do not correlate with theta.
	// Slip again: |i_q - i_det - i_l| > stick_k drag_c, or the filtered encoder innovation (gain 0.05 per loop) > stick_y (counts): theta moves by that value. Needs drag_ff.
	bool stick;
	float stick_k;
	float stick_y;
	// hold integrator in the stick state (notes/stage2-lqg-plan.md 1.12): the static friction holds the rotor until the current exceeds the breakaway value, thus the position term alone leaves an error.
	// In the stick state: i_h += T hold_ki e_x (A/s per count) if |e_x| > hold_tol (counts). In the slip state i_h decays with hold_tau (ms). i_h adds to the current demand. hold_ki 0: off.
	float hold_ki;
	float hold_tau;
	float hold_tol;
	// pulse correction in the stick state (notes/stage2-lqg-plan.md 1.13): at hold (no reference motion), after pulse_ms in the stick state, if |e_x| > pulse_tol (counts):
	// a current pulse of the height pulse_k stick_k drag_c in the direction of e_x, then the known load current only (no LQR) until the filter is in the stick state again.
	// Width from the step model e = a n^2 (n loops, one a for each direction). After each pulse the measured step corrects a. Width at the limit and a small step: the height increases (x 1.25). Needs stick. pulse 0: off.
	bool pulse;
	float pulse_k;
	float pulse_tol;
	float pulse_ms;
	// feedforward of the detent (h 4, 8), of the ripple per electrical period (h 1, 2) and of the friction
	bool det_ff;
	bool rip_ff;
	bool drag_ff;
	// current timing (notes/foc-servo.md 9): i_delay: the current filter state is at the mean sample time, i_lag loops before the state (0: at the state time). skew: the time of each sample (0: all samples at the mean sample time). Test settings.
	bool i_delay;
	bool skew;
	// PWM ripple correction of the current samples (smol_isense_rip_t, model L). 0: off (a test setting)
	bool pwm_rip;
	// inductive voltage feedforward (notes/stage2-lqg-plan.md 1.28, 1.33): the voltage reference of the planned current i_ff (acceleration, detent, ripple and friction feedforward)
	// from the current model of the LQR: v_q += l_ff ((f_p + 1 - a) (i_ff[k+1] - i_ff[k]) + (i_ff[k+2] - i_ff[k+1])) / b. i_ff[k+1], i_ff[k+2]: the plan of the next 2 loops (preview).
	// Without it the LQR law has the voltage reference R i_ref only, thus the current lags a ramp of i_ref (time constant approx. L / (R + f_i)). 0: off. Default 1 (notes/acc-lff-2026-12-07.md). Each change has a limit of 2000 A/s.
	float l_ff;
	// online offset estimate of the current sense (notes/stage2-lqg-plan.md 1.44): the differential channel offsets as a vector o (A) in the fixed frame (i1, i2).
	// The real current has no fixed-frame DC part that the voltage does not give: DC(u) = R DC(i). The EMF, L di/dt, the dead time and the load current turn with the angle (mean 0).
	// Thus o += (T / off_tau) (i - u / R) (i: the filter current, u: the applied voltage, both in the fixed frame), and each terminal measurement is corrected by kc[p] . o.
	// Only at |w_e| >= 2 pi off_wmin (off_wmin: electrical Hz), else the estimate holds. The FOC start sets o to 0. off_est 0: off (o stays 0).
	// off_gate (notes/offset-estimate-research.md 6.2): the speed of the gate. 0: the measured speed, 1: the reference speed, 2: both (default). The current-only mode has no reference speed: the measured speed only.
	// off_src (notes/offset-estimate-research.md 7.1): the integrand. 0: i - u / R. 4 (default): i - (u - psi d/dt (cos, sin)) / R, with the output angle.
	// The EMF term of 4 is a time difference, thus no DC part over a window. It removes the EMF ripple psi / (R off_tau) of 0, with the same DC part.
	bool off_est;
	float off_tau;
	float off_wmin;
	int off_gate;
	int off_src;
} smol_ctl_cfg_t;

// robustness (lqg_proto.py, fixed J error, no J estimate, notes/foc-servo.md 7.2): with these defaults, stable for a true J of 0.7..1.4 times J_0 and an encoder delay of 1..3 loops.
// At J x0.7, a pole at approx. 180 Hz has a damping of only 0.10..0.16. A larger kf_t makes the filter depend less on J, but gives more speed noise (notes/foc-servo.md 6.3).
// kf_t 0.1 A, kf_l 0.3 A/sqrt(s) (notes/foc-servo.md 7.2): the J information depends on kf_t and kf_l, because a fast load state follows a J error. With kf_t 1 and kf_l 5, the J sd stayed at approx. J_0 (no J information).
// kf_l 0.3 is a compromise of load recovery (36 ms, sim) and J sd.
// kf_x 3 counts: the board encoder noise (approx. 3 counts sd). The voltage error state (kf_e): without it, a current sense offset of 30 mA gives a position offset of approx. 3.6 counts at hold (Python model, notes/foc-servo.md 6.4).
#define SMOL_CTL_CFG_DEFAULT { \
	.lqr_i = 0.5f, \
	.lqr_x = 30.0f, \
	.lqr_w = 5.0f, \
	.lqr_u = 0.5f, \
	.kf_v = 0.5f, \
	.kf_t = 0.1f, \
	.kf_l = 0.3f, \
	.kf_e = 0.1f, \
	.kf_i = 0.0f, \
	.kf_b = 0.1f, \
	.kf_x = 3.0f, \
	.kf_xs = 1e-3f * (float)SMOL_MAG_SAMPLE_PERIOD_NS, \
	.kf_j = 0.02f, \
	.j_sd = 1.0f, \
	.j_adapt = true, \
	.j_gate = 0.5f, \
	.emf_a = false, \
	.j_cal = true, \
	.j_an = 0.0f, \
	.j_wth = 0.0f, \
	.j_ww = 0.5f, \
	.j_lo = 0.0f, \
	.stick = false, \
	.stick_k = 1.0f, \
	.stick_y = 4.0f, \
	.hold_ki = 0.0f, \
	.hold_tau = 5.0f, \
	.hold_tol = 0.5f, \
	.pulse = false, \
	.pulse_k = 2.0f, \
	.pulse_tol = 0.5f, \
	.pulse_ms = 10.0f, \
	.det_ff = true, \
	.rip_ff = true, \
	.drag_ff = true, \
	.i_delay = true, \
	.skew = true, \
	.pwm_rip = true, \
	.l_ff = 1.0f, \
	.off_est = false, \
	.off_tau = 2.0f, \
	.off_wmin = 5.0f, \
	.off_gate = 2, \
	.off_src = 4, \
}

/**
 * Parameters for core 1 (smol_ctl_prepare)
 */
// current filter (notes/foc-servo.md 9): the constants of one terminal measurement (smol_ctl_k_t.km_t). One sample at delta after t_m, or the mean of both samples (the mean values).
// kk = 1 - R delta / L, kdl = delta / L, keb: the time of p(k - km - 1) in t_m .. t_m + delta, divided by L (s/H). The time of p(k - km - 2) is delta - keb L (thus kdl - keb).
// za, zb: z = za z0 + zb z1. ka: the angle after t_m divided by w_e (s): kdt -+ kds, the mean kdt. kb2: the cosine term, cos = 1 - (w_e^2 / 2) kb2: ka^2 (the mean ka^2 + kds^2, the mean of the 2 cosines).
// kg: the turn of sample 1 from the mean, divided by w_e (s): kds for the mean, else 0 (then no second-order term).
typedef struct {
	float kk, kdl, keb, za, zb, ka, kb2, kg;
} smol_ctl_tmeas_t;

typedef struct {
	// 3-phase (terminals ta, tb, tc, amplitude-invariant Clarke), else 2-phase (windings ta-ts and tc-ts, shared terminal ts)
	bool three;
	uint32_t ta, tb, ts, tc;
	uint32_t np;
	float theta0;
	// electrical phase in Q32 (2^32 = 1 rev, smol_ctl.c _el_phase): theta0 in Q32, np 2^18 (the rest of the angle in counts to Q32)
	uint32_t th0_q;
	float np_q18;
	float inl[SMOL_INL_N];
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
	// J sensitivity gate (smol_ctl_cfg_t j_gate): factor clamp((|w_ref| - j_gw) j_gbi, 0, 1). j_gw gate speed (rad/s), j_gbi = 1 / j_gw (s/rad). Gate off: j_gw -1, j_gbi 1 (factor 1).
	float j_gw;
	float j_gbi;
	// EMF decoupling at w^ + a_ref t_out (smol_ctl_cfg_t emf_a)
	bool emf_a;
	// inductive voltage feedforward (smol_ctl_cfg_t l_ff): V per A of the change i_ff[k+1] - i_ff[k] (l_ff (f_p + 1 - a) / b) and of i_ff[k+2] - i_ff[k+1] (l_ff / b), limit of each change (A)
	float lf1, lf2;
	float lff_d;
	// J noise from the motion: 1 / j_an^2 ((rad/s^2)^-2, 0: off), threshold speed (rad/s, 0: off), 1 / j_ww (s/rad), 1 / j_wth (s/rad), j_lo^2
	float j_an2i;
	float j_wth;
	float j_wwi;
	float j_wthi;
	float j_lo2;
	// stick state (smol_ctl_cfg_t stick): breakaway current (A), innovation limit (rad)
	bool stick;
	float i_s;
	float stk_y;
	// hold integrator: gain per loop (A per count), decay factor per loop in the slip state, tolerance (counts)
	float h_ki;
	float h_dec;
	float h_tol;
	// pulse correction: on, start height (A), tolerance (counts), settle loops in the stick state, start step model a (counts per loop^2)
	bool pls;
	float p_i0;
	float p_tol;
	uint32_t p_set;
	float p_a0;
	// model R (Ohm), output angle advance (s)
	float r;
	float t_out;
	// online offset estimate (smol_ctl_cfg_t off_est): on, gain per loop (T / off_tau), 1 / R (1/Ohm),
	// the gate limits of the measured speed and of the reference speed (rad/s el., 0: not in use, off_gate), psi / T of the integrand (V, off_src 4, else 0)
	bool o_on;
	float o_g;
	float r_inv;
	float o_wl_m, o_wl_r;
	float o_kp;
	// the state time after the loop wrap (ns): the time of the motion reference of a loop
	int32_t t_ref_ns;
	// sample-wise current filter (notes/foc-servo.md 9): t_ci: the time of the filter state (the mean sample time t_m) before the state of the controller (s, 0 with i_delay off).
	// kc[p]: terminal vector of terminal p (the terminal current is kc[p] . (i1, i2)). kdt[p]: the mean time of the 2 samples of terminal p after t_m (s). kds: the time of sample 1 after the terminal mean time (s, sample 0: -kds).
	// One measurement for each terminal: km_t[p][ok], index ok (the valid sample bits): 1 sample 0, 2 sample 1, 3 the mean of both, 0 none (weight 0, the mean values). dkk, dkl, dkb: (sample 1 - sample 0) / 2 (the second-order term of the mean, _cf_term).
	// km: the history index (the voltages p(k - km - 2), p(k - km - 1) of the sample interval). r_min: the lower limit of the sample variance (A^2, LSB^2 / 12). r_add: kf_i^2 (A^2).
	float t_ci;
	float kc[SMOL_SERVO_PHASES][2];
	float kdt[SMOL_SERVO_PHASES];
	float kds;
	smol_ctl_tmeas_t km_t[SMOL_SERVO_PHASES][4];
	float dkk[SMOL_SERVO_PHASES], dkl[SMOL_SERVO_PHASES], dkb[SMOL_SERVO_PHASES];
	uint32_t km;
	float r_min;
	float r_add;
	// PWM ripple model of the current samples (model L, VBUS, the terminals)
	smol_isense_rip_t rip;
	// current demand limit (A): the user sets it after smol_ctl_prepare
	float i_max;
	// motor power limit (smol_ctl_set_p_max): the motor power kp R i_dem^2 + kt w i_dem (copper loss and mechanical power, kp 1.5 for 3-phase, 1 for 2-phase) is at most P.
	// p_c4 = 4 kp R P (W Ohm, 0: no power limit), p_h = 1 / (2 kp R) (1/Ohm, 0: R not known). Core 0 can change p_c4 in the run (one float).
	float p_c4;
	float p_h;
	// friction feedforward: A, A per rad/s, speed of the full Coulomb part (rad/s). drag_wsi = 1 / drag_ws (no division in the loop).
	bool drag_on;
	float drag_c, drag_b, drag_ws;
	float drag_wsi;
	// torque current feedforward on phi = np theta - det_th0: harmonics 1, 2, det_h, 2 det_h, det_h / 2, 3 det_h / 2 (zero if off). det_h 4: double angles of harmonic 2.
	// det_sub (even det_h >= 6): one sincos at det_h / 2 (det_hs), det_h and 2 det_h from double angles, 3 det_h / 2 from the angle sum. Else h_a[4..5], h_b[4..5] are 0.
	bool det_on;
	bool det_h4;
	bool det_sub;
	uint32_t det_h;
	uint32_t det_hs;
	float h_a[6], h_b[6];
	// change of the detent feedforward in one loop per rad/s of w: hd_a[i] cos + hd_b[i] sin of harmonic i (h np / f_loop times h_a, -h_b)
	float hd_a[6], hd_b[6];
	// phi minus the phase of the output frame (rev): theta0 - det_th0. Its cos and sin turn the output frame to phi (smol_ctl_det_y).
	float det_dph;
	// det_dph in Q32 (smol_ctl_det_y)
	uint32_t det_dq;
	float det_cd, det_sd;
} smol_ctl_k_t;

/**
 * LQG gains and Kalman noise values (smol_ctl_prepare)
 */
typedef struct {
	// J_0 / k_t (A per rad/s^2), k_t / J_0 (rad/s^2 per A)
	float j_kt;
	float c0;
	// current model of one loop, the same for the q and the d axis: i+ = ke_a i + ke_b (p + v_e), v_e constant
	float ke_a, ke_b;
	// sample-wise current filter (notes/foc-servo.md 9), for each axis [i, v_e]:
	// prediction t_m(k-1) -> t_m(k): i+ = ke_a i + ke_b v_e + kp_a p(k-km-3) + kp_b p(k-km-2). State of the controller t_m -> t_s: i_s = kc_a i + kc_b v_e + kc_ua p(k-km-2) + kc_ub p(k-km-1).
	// Process noise per loop (i i, i v_e, v_e v_e) and of b (A^2). Start variance of v_e (V^2).
	float kp_a, kp_b;
	float kc_a, kc_b, kc_ua, kc_ub;
	float cq_ii, cq_ie, cq_ee, cq_b;
	float cp0_e;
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
	// LQR q axis (f0..f3, g) for J_0 and current only (d axis and current mode: fc0, fc1, gc)
	float lq_f[4];
	float lq_g;
	// 1 / lq_g
	float lq_gi;
	float lc_f[2];
	float lc_g;
} smol_ctl_gain_t;

/**
 * Core 1 state
 */
typedef struct {
	// current baseline of each sample (A) and its variance in the baseline window (A^2): the user sets them (settle), before smol_ctl_kf_init()
	float base[SMOL_SERVO_PHASES][2];
	float base_var[SMOL_SERVO_PHASES][2];
	// the current of each terminal for the overcurrent check (smol_isense_check_a: the valid samples minus the baseline, A)
	float a[SMOL_SERVO_PHASES];
	// sample-wise current filter (notes/foc-servo.md 9): the weight of the measurement of each terminal (1/A^2), index ok as smol_ctl_k_t.kk: 0 none (0), 1 sample 0 (1 / r0), 2 sample 1 (1 / r1), 3 the mean (4 / (r0 + r1)). Posterior at the mean sample time t_m: i_d, i_q, b (A), the voltage errors are ved, ve.
	// Covariance of [i_d, v_ed, i_q, v_eq, b]: 00 01 02 03 04 11 12 13 14 22 23 24 33 34 44. The voltages p(k-1) .. p(k-4) (d, q; index 0 = p_d, p_q).
	float cw[SMOL_SERVO_PHASES][4];
	float ci_d, ci_q, cb;
	// diagnostic (trace): the measurement of each terminal in this loop (A): its valid sample, or the mean of both, minus the baseline, the PWM ripple and the offset correction oc (the z of the current filter).
	// The mean values if the terminal has no valid sample (the ok bits of smol_isense_sel_t). The real terminal currents sum to 0 (3-phase wye and 2-phase shared terminal), thus the sum is the sum of the 3 sense errors.
	// tm_ph: the electrical angle at the mean sample time t_m (Q32, the angle of the current filter update).
	float tz[SMOL_SERVO_PHASES];
	uint32_t tm_ph;
	// online offset estimate (smol_ctl_cfg_t off_est): the fixed-frame vector o1, o2 (A), the correction of each terminal measurement oc[p] = kc[p] . o (A),
	// the applied fixed-frame voltage of the last loop u1, u2 (V, after the |u| limit, minus psi d/dt (cos, sin) with off_src 4),
	// the gain of the next update with the gate o_gk (off_gate, 0: closed), the output angle of the last loop o_pc, o_ps (cos, sin),
	// psi / T of the next loop o_kq (0 after the FOC start: no last angle)
	float o1, o2;
	float oc[SMOL_SERVO_PHASES];
	float u1, u2;
	float o_gk;
	float o_pc, o_ps;
	float o_kq;
	float cP[15];
	float ph_d[4], ph_q[4];
	// encoder: reference set, last reading valid, last raw angle, its 14 bits, the unwrapped angle (counts), invalid readings in sequence, invalid readings (the user clears it)
	bool have_ref;
	bool valid;
	uint32_t last;
	uint32_t raw14;
	int32_t ang;
	// INL of the last valid reading (counts): the measured angle is ang - inl_m (at the encoder time, t_enc before the state time)
	float inl_m;
	uint32_t bad_run;
	uint32_t w_bad;
	// Kalman estimate at the state time t_s: angle est_i + est_f (counts), i_q (A, from the current filter), speed w (rad/s), load i_l (A), delta = J / J_0 - 1, i_d (A), voltage errors ve, ved (V, q and d). Voltages of the last loop p_q, p_d (V: the applied, limited voltage without the decoupling and EMF terms).
	int32_t est_i;
	float est_f;
	float kq;
	float w;
	float kl;
	float dj;
	float kd;
	float ve, ved;
	// change of the detent and ripple feedforward in one loop at the speed w (A, smol_ctl_det_y): the preview of the inductive voltage feedforward
	float ddet;
	float p_q, p_d;
	// output frame of this loop (smol_ctl_frame): electrical angle at the output time (Q32, 2^32 = 1 rev), its sin and cos
	uint32_t fr_ph;
	float fr_s, fr_c;
	// covariance of [theta (rad), w, i_l, delta]: 00 01 02 03 11 12 13 22 23 33
	float P[10];
	// rounding compensation of the P33 random walk (Kahan sum, _kf_predict)
	float p33_c;
	// stick state: on, filtered encoder innovation (rad), stick entries, loops in the stick state
	bool stk;
	float stk_y;
	uint32_t stk_n;
	uint32_t stk_l;
	// hold integrator current (A)
	float i_h;
	// pulse correction: phase (0 wait, 1 pulse, 2 coast to the stop), loop counter of the phase, loops in the stick state, width (loops), e_x (counts) and i_l (A) at the pulse start,
	// step model a for e_x < 0 and e_x > 0 (counts per loop^2), height (A), a step to measure, pulse count
	uint8_t p_ph;
	bool p_meas;
	uint32_t p_k;
	uint32_t p_sl;
	float p_n;
	float p_ex;
	float p_kl;
	float p_a[2];
	float p_i;
	uint32_t p_cnt;
	// loops with i_dem at the motor power limit (less than i_max)
	uint32_t p_lim_n;
} smol_ctl_state_t;

extern smol_ctl_k_t smol_ctl_k;
extern smol_ctl_gain_t smol_ctl_g;
extern smol_ctl_state_t smol_ctl_s;

// currents of one loop (A): the current filter posterior at the mean sample time, in the fixed frame (i1, i2) and in the frame of the estimate (i_q, i_d)
typedef struct {
	float i1, i2;
	float iq, id;
} smol_ctl_meas_t;

// result of smol_ctl_control(): the current demand (A), the voltage amplitude (V), true if |u| was at the limit.
// Parts of the motion law (A, 0 in the current law): the acceleration feedforward J_0 (1 + delta) a_ref / k_t, the friction on the reference speed (drag_ff)
typedef struct {
	float i_dem;
	float um;
	bool sat;
	float i_a;
	float i_fr;
} smol_ctl_res_t;

/**
 * Core 0
 */
// sine table (once)
void smol_ctl_sin_init(void);
// parameters and LQG gains from the motor parameters m and the tuning c at VBUS vb (V). Prints with the prefix tag. Returns -1 if the design has no solution. Not smol_ctl_k.i_max.
int smol_ctl_prepare(const smol_motor_param_t* m, const smol_ctl_cfg_t* c, float vb, const char* tag);
// motor power limit p_w (W, <= 0: no power limit) after smol_ctl_prepare. Core 0 can call it in the run. Returns false if R is not known (then no power limit).
bool smol_ctl_set_p_max(float p_w);
// state to zero
void smol_ctl_reset(void);
// the J estimate and its sd (g cm^2), from the core 1 values (read without a lock: approximate)
void smol_ctl_j_est(float* j, float* sd);

/**
 * Core 1
 */
// AS5047D raw reading: even parity (bit 15), no error flag (bit 14). An invalid reading keeps the last angle.
void smol_ctl_enc_update(uint32_t raw);
// Kalman start: angle from the encoder (INL removed), all other states and the last voltages zero, delta 0 (J = J_0), the start covariance
void smol_ctl_kf_init(void);
// Kalman measurement update: the sample-wise current filter (each valid sample, smol_isense_sel.h, notes/foc-servo.md 9) and the encoder.
// Returns the terminal with |current| > abort_a (A, smol_ctl_s.a[]: smol_isense_check_a of the samples) before the update, else -1.
int smol_ctl_measure(const float amps[SMOL_SERVO_PHASES][2], const smol_isense_sel_t* sel, float abort_a, smol_ctl_meas_t* m);
// output frame of this loop: the electrical angle of the estimate at the output time (t_out). Call it once in each loop after smol_ctl_measure(), before smol_ctl_det_y() and smol_ctl_control().
void smol_ctl_frame(void);
// torque current feedforward (A) at the output time: detent and ripple per electrical period (spin test). Uses the output frame of smol_ctl_frame().
float smol_ctl_det_y(void);
/**
 * LQR law, decoupling and EMF, |u| limit, output, then the Kalman prediction.
 * cur_only: current law on i_set (A, limit i_max). Else motion law on the reference acceleration acc (counts per loop^2), position error ex (reference - estimate, counts) and reference speed w_ref (rad/s).
 * i_det: the detent and ripple feedforward (A). The module adds the friction (drag_ff): on w_ref in the motion law and in the filter.
 * pv: the plan of the next 2 loops for the inductive voltage feedforward (l_ff): acc at k+1, k+2 (counts per loop^2), w_ref at k+1, k+2 (rad/s).
 * The output uses the frame of smol_ctl_frame() of this loop.
 */
void smol_ctl_control(bool cur_only, float i_set, float acc, float ex, float w_ref, float i_det, const float pv[4], smol_bridge_out_t* out, smol_ctl_res_t* r);
// winding voltages (V, fixed frame) to the duties of the 3 PWM periods of the next loop. we: electrical speed of the frame (rad/s), um: |(u1, u2)|.
void smol_ctl_out_uv(smol_bridge_out_t* out, float u1, float u2, float we, float um);

#ifdef SMOL_CTL_BENCH
// bench of the current filter (core 0, the FOC off): cycles of _cf_update, smol_ctl_measure, smol_isense_ripple (minimum, mean of n calls)
void smol_ctl_bench(uint32_t n, uint32_t c_min[3], float c_mean[3]);
#endif
