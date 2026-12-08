#include "smol_motor_dyn.h"

#include "smol_config.h"
#include "smol_motor_id.h"
#include "smol_motor_jstore.h"
#include "smol_motor_pstore.h"
#include "smol_cal_mem.h"
#include "smol_foc.h"
#include "smol_servo.h"
#include "smol_servo_parameters.h"
#include "smol_servo_loop.h"
#include "smol_isense_sel.h"
#include "pico_debug.h"

#include "hardware/sync.h"
#include "hardware/timer.h"
#include "pico.h"

#include <inttypes.h>
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/**
 * Stage 2 of the motor identification. See smol_motor_dyn.h and notes/motor-id-dynamic.md.
 *
 * Frames (2-phase motor, shared terminal s, winding 1 from terminal a to s, winding 2 from terminal c to s, a < c):
 *  - Winding currents i1, i2 from the 3 terminal currents (least squares with i_a = i1, i_c = i2, i_s = -(i1 + i2)). The terminal currents come from the valid samples (smol_isense_sel.h).
 *  - Electrical angle theta_e = np * theta_enc - theta0 (in revolutions here). theta_e = 0 is the axis of winding 1.
 *  - Park: i_d = i1 cos + i2 sin, i_q = -i1 sin + i2 cos. The motor torque is k_t i_q with k_t = np psi_m.
 *  - Output: winding voltages u1, u2. The shared terminal is at -(u1 + u2) / 2 from the zero duty (cc 625), terminal a at that + u1, c at that + u2. All 3 stay in cc 25..1225 (the range of the offset table).
 *    In cc 409..857 both current samples are valid, outside one sample (smol_isense_sel.h).
 *  - seq 1 swaps the terminals a and c (the field turns in the other direction).
 *
 * Frames (3-phase wye motor, phases A, B, C on the terminals ta, tb, tc, dyn_set phases 3):
 *  - Clarke (amplitude invariant): i1 = i_alpha = (2 i_a - i_b - i_c) / 3, i2 = i_beta = (i_b - i_c) / sqrt(3). theta_e = 0 is the axis of phase A, B is at +120 deg el.
 *  - R, L and psi_m are per-phase values (R = R_line / 2, L = L_line / 2 for the synchronous inductance). The motor torque is k_t i_q with k_t = 1.5 np psi_m. The power is 1.5 (u_d i_d + u_q i_q).
 *  - Output: u_a = u1, u_b = -u1 / 2 + sqrt(3) / 2 u2, u_c = -u1 / 2 - sqrt(3) / 2 u2, plus the common voltage of the design doc figure 12 (_out_k): the phase with the largest |u| is at +-sqrt(3) / 2 |(u1, u2)| from the zero duty.
 *  - seq 1 swaps B and C (ta = A, tb = C, tc = B).
 *
 * Detent: the harmonics det_h and 2 det_h per electrical period (default 4 for 2-phase, 6 for 3-phase: 12 slots, 8 poles).
 *
 * Core 1 rules (smol_motor_dyn_step and its helpers): RAM only, float only, no libm, no memset or memcpy (tools/check_core1_ram.py). The sin table comes from core 0.
 */

#define DYN_FLOOP ((float)SMOL_SERVO_LOOP_FREQ_HZ)
// speed-level detent fit: the highest detent frequency of a level (Hz), and the largest spread of the levels (part of the amplitude)
#define DYN_DET_FMAX (75.0)
// speed-level detent fit: only levels with a detent frequency up to this (board 2, 42BLF01: the level at 60 Hz gave 10 % more than the levels at 12..36 Hz)
#define DYN_DET_FIT_FMAX (40.0)
// speed ramps: J is set only if J > 0 and the sd of the mean is at most this part of J
#define DYN_J_SD_MAX (0.1)
// J pulses (no J needed, current loop only): band w_lo..w_hi (w_hi = DYN_JP_W_HI x the EMF speed, w_lo = DYN_JP_W_LO x w_hi), up/down cycles per direction (start, largest),
// shortest segment (loops, against noise at the threshold), longest segment (s), tries, target time of one pulse (s), largest current (part of i_run), abort speed (part of the EMF speed)
#define DYN_JP_W_HI (0.5f)
#define DYN_JP_W_LO (0.25f)
#define DYN_JP_CYC (8u)
#define DYN_JP_CYC_MAX (16u)
#define DYN_JP_MIN (10u)
#define DYN_JP_MAX_S (0.5f)
#define DYN_JP_TRY (5u)
#define DYN_JP_T (0.02)
#define DYN_JP_I_MAX (0.6f)
#define DYN_JP_W_ABORT (0.9f)
// J pulse fit: window length (loops), friction terms (tau_c sgn(w) + B w, the same model as the speed levels and the coasts), harmonics per electrical period (at most DYN_JW_NH, sin and cos of each:
// 1, det_h, 2 det_h, and the torque ripple of the phase count: 3-phase 2, 3 and 9, 2-phase 2, 4 and 8; see _jw_harm),
// number of terms (J, the friction terms, the position terms, 2 per turn, 1 for the split J)
#define DYN_JW_LOOPS (40u)
#define DYN_JW_NF (2u)
#define DYN_JW_NH (6u)
#define DYN_JW_NPOS (2u * DYN_JW_NH)
#define DYN_JW_P (1u + DYN_JW_NF + DYN_JW_NPOS + 2u + 1u)
// J pulse checks: J forward / back, the largest difference (part of J) for a result. Warnings: rms of the residual (part of i_up - i_dn), forward / back difference in sd and part of J.
// A sense error that changes sign with the direction makes J forward and back different, but the mean is correct. A torque term that is not in the fit makes the residual larger.
#define DYN_JP_FB_MAX (0.25)
#define DYN_JP_RES_WARN (0.1)
#define DYN_JP_FB_SD (3.0)
#define DYN_JP_FB_REL (0.05)
// J pulse noise model. Encoder noise: second differences theta(k + 2L) - 2 theta(k + L) + theta(k) (L = DYN_JW_LOOPS) at rest in the hold after each direction
// (the noise of the speed change of one window pair), after DYN_JN_SKIP loops, in blocks of DYN_JN_BLK loops (the scatter of the blocks gives the sd of the noise variance).
// Hold length (s). The noise variance is at least DYN_JN_QMIN counts^2 (quantization of 3 readings, 6 / 12), times the square of the encoder step (smol_enc_step_counts: 4.096 counts for the quadrature encoder).
// HAC sd (Newey-West, Bartlett weights): correlated residuals of the window pairs up to DYN_JW_HAC_L pairs apart.
// Largest bias correction: the encoder noise part of sum (dw^2) at most DYN_JN_CORR_MAX, else the speed change per window is too small against the noise.
#define DYN_JP_HOLD_S (0.25f)
#define DYN_JN_SKIP (1000u)
#define DYN_JN_BLK (400u)
#define DYN_JN_NBLK (24u)
#define DYN_JN_QMIN (0.5)
#define DYN_JW_HAC_L (16u)
#define DYN_JN_CORR_MAX (0.5)
#define DYN_DET_SD_MAX (0.1)
// input current limit: this part of the USB PD contract current, and the bridge efficiency for the input current of a motor power (P / (eff VBUS))
#define DYN_DT (1.0f / DYN_FLOOP)
// PWM period (s): the time between the 3 output periods of one loop
#define DYN_T_PWM (DYN_DT / (float)SMOL_SERVO_PWM_PER_LOOP)
_Static_assert(SMOL_SERVO_LOOP_PERIOD_CLOCKS == SMOL_SERVO_PWM_PER_LOOP * SMOL_SERVO_BRIDGE_PWM_PERIOD_CLOCKS, "3 PWM periods per loop");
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
// output range of the current loop: the cc range of the offset table (smol_isense_sel.h). Outside cc 409..857 only one current sample is valid.
#define DYN_CC_MIN ((float)SMOL_ISENSE_OUT_CC_MIN)
#define DYN_CC_MAX ((float)SMOL_ISENSE_OUT_CC_MAX)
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
#define DYN_SEG_MAX (72u)
#define DYN_TAIL_LOOPS (200u)
// speed ramps: end angle window (turns): the angle passed ph_end by less than this. Larger than the motion of one loop at the highest ramp speed.
#define DYN_RAMP_PH_WIN (0.005f)
// speed ramps: number of end angles per direction (one per up segment), spread over the turn
#define DYN_RAMP_NPH (10u)
// coast: angle samples (counts, INL removed, relative to the first sample), 0.2 s
#define DYN_COAST_N (4000u)
#define DYN_COAST_INVALID (-1e9f)
/*
 * Angle alignment (enc_align, ST_ALIGN): theta0 without an index (quadrature encoder after a boot), or as a check (AS5047D).
 * Open-loop voltage vector (the spin drive, amplitude i R) at fixed field angles. The rotor d axis goes to the field angle.
 * N = 2 det_h + 1 hold angles th_k = k / N rev el., k = 0..N-1, over one full electrical period. Up pass: the field steps from hold to hold in the + direction
 * (each hold from below), down pass: in the - direction (each hold from above). At each hold: a settle time, then a measure window (mean encoder angle).
 * The mean of below and above removes the friction lag. N equal steps over one electrical period put each error harmonic h < N (per electrical period) at N phases
 * that sum to zero: the mean removes the detent (det_h, 2 det_h) and the angle error of the open-loop voltage (bridge switch timing: harmonics 1, 2, ...).
 * The steps of 1 / N rev el. also spread the encoder quantization. theta0 = np theta_enc - th (circular mean of the 2 N windows).
 * The rotor moves by at most approx. half an electrical period (1 / (2 np) turn) at the amplitude ramp, then by one electrical period and one step.
 */
#define DYN_AL_HOLDS_MAX (17u)
#define DYN_AL_SEG_MAX (6u * DYN_AL_HOLDS_MAX + 3u)
#define DYN_AL_RAMP_S (0.2f)
#define DYN_AL_MOVE_S (0.1f)
#define DYN_AL_SETTLE_S (0.1f)
#define DYN_AL_MEAS_S (0.1f)
#define DYN_AL_END_S (0.1f)
// default current amplitude: this part of the limit (the rated motor current, else DYN_SPIN_I_MAX_DEF)
#define DYN_AL_I_REL (0.5f)
// largest difference of one window result to the mean (rev el.): more means the rotor did not follow the field
#define DYN_AL_SPREAD_MAX (0.1)
/*
 * Loop timing: smol_servo_loop_timing() (smol_servo_loop.h, notes/timing-review.md). t = 0: the bridge PWM wrap of the loop (now_clocks).
 * Current frame: the encoder age minus the mean age of the 3 terminal currents (143.9 us). Output frame: the encoder age plus the output time (279.0 us). The encoder age has the 45 us mean ANGLEUNC sample age (smol_servo.h).
 * The current skew of the terminals (A -43.2, B -26.6, C -9.9 us) is a first-order correction in _current_loop (_k.ske, smol_servo_loop_skew_matrix, dyn_set skew).
 */

typedef enum {
	DYN_SPIN = 0,
	DYN_RUN,
	DYN_ALIGN,
} dyn_mode_t;

/**
 * Parameters. Core 0 changes them only while no dyn test runs. The tests update some of them (theta0, inl, psi, tau_c, b, j). t_adv: only dyn_set (0: the loop timing).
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
	// angle advance of the output frame (the voltage), s: the encoder age plus the output time. 0: the timing value (_t_out_timing). dyn_set t_adv_us sets it.
	// The current frame has its own advance (_k.t_cur, the encoder age minus the current age).
	float t_adv;
	// friction from the encoder speed (coasts): the mechanical values
	float tau_c;
	float b;
	// friction from the measured current at constant speeds (speed levels). The current sense has a speed-dependent error (sample times), thus these values are the friction that the measured current shows. The speed ramps (J) use them.
	float tau_ci;
	float b_i;
	float j;
	// sd of j from the J pulses or the ramps (kg m^2): the statistical sd and the systematic differences (forward and back, up and down, against the J before). 0: not known.
	float j_sd;
	float i_max;
	float f_i;
	float f_w;
	// test setting: constant d-axis current (A) in the speed levels. 0: normal. Not 0: the test prints the results, but sets no parameters.
	float id_run;
	// current sample skew correction in the dq transform (1: on, 0: off, a test setting)
	uint32_t skew;
	// PWM ripple correction of the current samples (smol_isense_rip_t, model L, 1: on, 0: off, a test setting)
	uint32_t pwm_rip;
	// current estimate (a test setting): 0: the mean of the valid samples of each terminal, Clarke, skew correction (smol_isense_currents). 1 to 4: the sample-wise Kalman update (_kf_update):
	// 1: the noise variance of each sample from the baseline, with the common offset b. 2: one variance for all samples (the mean), with b. 3: as 1, without b. 4: as 2, without b.
	uint32_t kf;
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
	.t_adv = 0.0f,
	.tau_c = 2e-3f,
	.tau_ci = 2e-3f,
	.b_i = 1e-4f,
	.b = 1e-4f,
	// 0: not known. The J pulses (id_jpulse, in id_dyn) measure it, or dyn_set j_gcm2
	.j = 0.0f,
	.i_max = 1.0f,
	.f_i = 400.0f,
	.f_w = 30.0f,
	.skew = 1,
	.pwm_rip = 1,
	.kf = 0,
};

// derived values for core 1, from _p at the start of each test
static struct {
	// 2-phase: winding terminals ta, tc and the shared terminal ts (tb = ts). 3-phase: phases A, B, C on ta, tb, tc.
	bool three;
	uint32_t ta, tb, ts, tc;
	// power and torque factor of the frame: 1 (2-phase), 1.5 (3-phase)
	float kp;
	// detent harmonic (float of _p.det_h). det_sub: an even det_h >= 6, the speed levels also fit det_h / 2 (det_hs) and 3 det_h / 2.
	float det_h;
	bool det_sub;
	float det_hs;
	float cc_per_v;
	float ulim;
	// terminal current abort limit, A (see DYN_ABORT_A)
	float abort_a;
	float kp_i, ki_i;
	float kp_w, ki_w;
	// current limit of the speed loop and the J pulses (A): i_max
	float i_run;
	// motor power limit (see smol_ctl_k_t p_c4, p_h): 4 kp R P (0: no limit), 1 / (2 kp R)
	float p_c4, p_h;
	float kt;
	float pll_k1, pll_k2;
	float k_w;
	// detent feedforward from the spin test (see _res.det_*): y = a0 sin 4phi + b0 cos 4phi + a1 sin 8phi + b1 cos 8phi, phi = np theta - det_th0
	bool det_on;
	float det_a[2], det_b[2];
	float det_th0_rev;
	// angle advances from the encoder reading (s): current frame (the time of the current samples), output frame (the effective time of the voltage)
	float t_cur, t_out;
	// current skew correction (2 x 2, s): i12 at the current frame time = i12 - w_e ske i12
	float ske[4];
	// the part of the skew correction of each terminal for 1 s (smol_servo_loop_skew_terms), for the sample times of the selected samples. Zero with skew off.
	float ske_p[SMOL_SERVO_PHASES][4];
	// PWM ripple model of the current samples (model L, VBUS, the terminals)
	smol_isense_rip_t rip;
	// sample-wise current filter (_kf_update, _p.kf): frame advance of sample j of terminal p from the encoder reading (s: the encoder age minus the sample age),
	// terminal vector of terminal p (the terminal current is kf_c[p] . i12, i12 in the frame of _out_uv), random walk of i_d and i_q per loop (A^2), lower limit of the sample variance (A^2).
	// kf_dt[p][j]: kf_adv[p][j] - t_cur (s), the time of the sample after the current frame time
	bool kf;
	float kf_dt[SMOL_SERVO_PHASES][2];
	bool kf_r_eq, kf_no_b;
	float kf_adv[SMOL_SERVO_PHASES][2];
	float kf_c[SMOL_SERVO_PHASES][2];
	float kf_q;
	float kf_r_min;
} _k;

typedef struct {
	// speed target (rev/s, mechanical) and ramp rate (rev/s^2, 0 = step)
	float w;
	float ramp;
	uint32_t loops;
	// accumulate the means for loops acc0 <= k < acc1 of the segment
	uint32_t acc0;
	uint32_t acc1;
	// speed levels: accumulate whole turns only: from acc0 until the encoder turned this number of turns (0: all loops acc0..acc1)
	uint32_t turns;
	// speed levels with L (id_speed_l): d-axis current of this segment (A), added to _c.id_ref
	float id_ref;
	// L_q ramps (id_speed_lq): 1 = |w| up, 2 = |w| down, 0: not a ramp of this test
	uint32_t lq;
	// speed ramps: this segment is a ramp between 2 holds (J)
	bool j_use;
	// speed ramps: the hold continues (up to loops_max) until the shaft angle (turns, mod 1, in the direction of the motion) passes ph_end, then the tail.
	// The ramps then start at angles spread over the turn: a position torque does not add to the mean J (see _prepare_ramps).
	bool ph_on;
	float ph_end;
	uint32_t loops_max;
	// bridge off (all terminals float): the rotor coasts, core 1 records the angle
	bool coast;
	// J pulses: torque current command (A, without the detent feedforward). The segment ends when end_dir w >= w (rad/s), at the earliest after DYN_JP_MIN loops,
	// end_dir 0: after loops. jp_type 0: start; 1: up; 2: down; 3: stop; 4: hold (encoder noise at rest). jp_dir: the direction of the motion (1, -1).
	float iq_cmd;
	int32_t end_dir;
	uint32_t jp_type;
	int32_t jp_dir;
} dyn_seg_t;

// J pulse fit window (core 1): DYN_JW_LOOPS loops from the stage start, weight u = (k + 0.5) / DYN_JW_LOOPS in the window. The pair of windows (a, a + 1):
// J (mean speed of a + 1 - mean speed of a) = the integral of the net torque with the weight u in a and 1 - u in a + 1 (a hat function, exact for any motion).
// The mean speed of a window is from the encoder at the window starts.
typedef struct {
	// i_q without the detent part: sums with the weight u and 1 - u
	float i[2];
	// position terms per electrical period: sin, cos of the harmonics _c.jw_h of the electrical angle (detent model error and torque ripple);
	// sin, cos of the shaft angle (1 per turn): the same sums
	float det[DYN_JW_NPOS][2];
	float rev[2][2];
	// encoder at the first valid reading of the window (counts, raw), loop of it in the window
	int32_t ang;
	uint16_t raw;
	uint8_t k;
	// DYN_JW_VALID: ang is set. DYN_JW_CYC: all loops in up and down segments. DYN_JW_NEG: the motion is back.
	uint8_t flags;
} dyn_jw_t;
#define DYN_JW_VALID (1u)
#define DYN_JW_CYC (2u)
#define DYN_JW_NEG (4u)

typedef struct {
	uint32_t n;
	// means: u_d, u_q, i_d, i_q (measured, with the detent part), w (rad/s mech.)
	float ud, uq, id, iq, w;
	// sums of w i_q and w i_d (the friction from the energy, the speed terms of the voltage equations), and of i_q without the detent feedforward
	float wiq, wid, iqn;
	// sum of w^2 (L_q ramps)
	float w2;
	// detent (speed levels): sums of w i_q sin, w i_q cos of the detent harmonics h, 2h, h / 2, 3h / 2 (the last two only with det_sub), and of w^3 sin, w^3 cos (the J term without dw/dt, see _eval_speed)
	float hs[4], hc[4], w3s[4], w3c[4];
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

// test configuration (core 0 sets it before the test)
static struct {
	dyn_mode_t mode;
	// spin
	float spin_i;
	float spin_v;
	float spin_w;
	uint32_t spin_turns;
	uint32_t spin_b[9];
	// angle alignment: segments (end loop, field angle and amplitude at the start and the end, measure window or -1), hold angles (rev el.), current, voltage
	uint32_t al_nseg;
	uint32_t al_b[DYN_AL_SEG_MAX];
	float al_th0[DYN_AL_SEG_MAX], al_th1[DYN_AL_SEG_MAX];
	float al_a0[DYN_AL_SEG_MAX], al_a1[DYN_AL_SEG_MAX];
	int8_t al_win[DYN_AL_SEG_MAX];
	uint32_t al_nh;
	float al_th[DYN_AL_HOLDS_MAX];
	float al_i;
	float al_v;
	uint32_t al_meas;
	// run
	uint32_t nseg;
	bool ramps;
	bool coast;
	// d-axis current reference of the run (A): _p.id_run in the speed levels, else 0
	float id_ref;
	// speed levels with L (id_speed_l): the d-axis step (A) of the level pairs, 0: normal speed levels
	float l_id;
	// L_q ramps (id_speed_lq)
	bool lq;
	// speed levels: record the trace (_trc)
	bool trace;
	// torque map (id_tmap): bin i_q and w by the shaft angle (_tq_*), angle advance (loops)
	bool tmap;
	float tq_adv;
	// J pulses: abort speed (rad/s)
	bool pulse;
	float jp_w_abort;
	// J pulse fit: harmonics per electrical period of the position terms (ascending), their number
	uint32_t jw_h[DYN_JW_NH];
	uint32_t jw_nh;
	// core 1 plan of the harmonics: jw_h[j] = jw_h[jw_pa[j]] + jw_h[jw_pb[j]] (a complex product of 2 harmonics before j), or jw_pa[j] = 0xff: sin, cos of the angle
	uint8_t jw_pa[DYN_JW_NH], jw_pb[DYN_JW_NH];
} _c;

// The buffers of the stages (dyn_mem_t) are in the shared calibration memory (smol_cal_mem.h, owner SMOL_CAL_MEM_DYN, claimed in _prepare_common).
// One layout for all dyn stages: the dumps of each stage stay valid after a dyn sequence, until id_cal, id_xt or id_sq claims the memory.

// spin bins: count, sum of q1 = i_q and q2 = i_d in the encoder frame (theta0 = 0), for each direction

// speed level trace (speed levels and torque map with id_trace 1, dyn_speed_dump): per constant-speed segment, DYN_TR_N box means over _tr_dec[s] loops from _tr_k0[s] (1 mech. rev)
// channels (int16): phase currents sample 0 and 1 after the baseline A0 A1 B0 B1 C0 C1 (0.1 mA), duties A B C (cc x10, the output of the loop),
// i_d i_q (0.1 mA, i_q with the detent part), u_d u_q (mV), speed (rad/s x100), frame angle at the bin start (rev x 65536, uint16)
#define DYN_TR_SEG (8u)
#define DYN_TR_N (256u)
#define DYN_TR_CH (15u)
// the J pulse fit windows use the memory of the trace: a J pulse run clears the trace
typedef union {
	int16_t trc[DYN_TR_SEG][DYN_TR_N][DYN_TR_CH];
	dyn_jw_t jw[(DYN_TR_SEG * DYN_TR_N * DYN_TR_CH * sizeof(int16_t)) / sizeof(dyn_jw_t)];
} dyn_tj_t;
#define _trc (_tj.trc)
#define _jw (_tj.jw)
#define DYN_JW_N (sizeof(_tj.jw) / sizeof(_tj.jw[0]))
static uint32_t _tr_k0[DYN_TR_SEG], _tr_dec[DYN_TR_SEG];
static volatile uint32_t _tr_cnt[DYN_TR_SEG];
static float _tr_acc[DYN_TR_CH - 1u];
static uint32_t _tr_m;

// torque map (id_tmap, dyn_tmap_dump): per constant-speed segment, sums per shaft angle bin over whole turns. Currents: bin of the raw reading minus the INL,
// plus w tq_adv (default _k.t_cur: the angle at the time of the current samples); loops, i_q (with the detent part), i_q without the detent feedforward.
// Speeds: bin of the raw reading minus the INL (the angle of the reading); loops with a valid reading in the last loop, w (filter, rad/s), angle change (counts per loop, no filter lag)
#define DYN_TQ_SHIFT (7u)
#define DYN_TQ_N (DYN_CPT >> DYN_TQ_SHIFT)
#define DYN_TQ_TURNS (20u)

// the buffers of the stages, in the shared calibration memory
typedef struct {
	dyn_seg_t seg[DYN_SEG_MAX];
	dyn_seg_acc_t acc[DYN_SEG_MAX];
	uint16_t bin_n[2][DYN_BINS];
	float bin_q1[2][DYN_BINS];
	float bin_q2[2][DYN_BINS];
	float coast[DYN_COAST_N];
	dyn_tj_t tj;
	uint32_t tq_n[DYN_TR_SEG][DYN_TQ_N];
	float tq_iq[DYN_TR_SEG][DYN_TQ_N];
	float tq_iqn[DYN_TR_SEG][DYN_TQ_N];
	float tq_w[DYN_TR_SEG][DYN_TQ_N];
	uint32_t tq_nr[DYN_TR_SEG][DYN_TQ_N];
	float tq_dr[DYN_TR_SEG][DYN_TQ_N];
} dyn_mem_t;
_Static_assert(sizeof(dyn_mem_t) <= SMOL_CAL_MEM_BYTES, "the dyn buffers fit in the shared calibration memory");
_Static_assert(SMOL_CAL_MEM_BYTES - sizeof(dyn_mem_t) < 8u, "SMOL_CAL_MEM_BYTES is the size of dyn_mem_t (the largest user), rounded up to 8");
#define _dm (*(dyn_mem_t*)smol_cal_mem)
#define _seg (_dm.seg)
#define _acc (_dm.acc)
#define _bin_n (_dm.bin_n)
#define _bin_q1 (_dm.bin_q1)
#define _bin_q2 (_dm.bin_q2)
#define _coast (_dm.coast)
#define _tj (_dm.tj)
#define _tq_n (_dm.tq_n)
#define _tq_iq (_dm.tq_iq)
#define _tq_iqn (_dm.tq_iqn)
#define _tq_w (_dm.tq_w)
#define _tq_nr (_dm.tq_nr)
#define _tq_dr (_dm.tq_dr)
static float _tr_ph0;
static float _tr_amps[SMOL_SERVO_PHASES][2];

// core 1 state
static struct {
	uint32_t n;
	bool aborted;
	uint32_t abort_phase;
	float abort_a;
	// current baseline of each sample (A), the sum of the squares (the sample variance for the current filter)
	float base_sum[SMOL_SERVO_PHASES][2];
	float base_sq[SMOL_SERVO_PHASES][2];
	float base[SMOL_SERVO_PHASES][2];
	uint32_t base_n;
	// terminal currents of the last loop (smol_isense_currents keeps them for a terminal without a valid sample), the sample time of each value relative to the mean sample time (s)
	float a[SMOL_SERVO_PHASES];
	float a_dt[SMOL_SERVO_PHASES];
	// skew correction of this loop: _k.ske plus the sample times of the selected samples
	float ske[4];
	// sample-wise current filter: state i_d, i_q, b (A, b: the offset common to all samples), covariance (p00 p01 p02 p11 p12 p22, A^2),
	// noise variance of each sample (A^2, the baseline window). Statistics: residual of each sample after the last update of the loop (z - h x): sum (A), sum of squares (A^2), count
	float kf_x[3];
	float kf_p[6];
	float kf_r[SMOL_SERVO_PHASES][2];
	// 1 / kf_r (1/A^2)
	float kf_ri[SMOL_SERVO_PHASES][2];
	float kf_nu[SMOL_SERVO_PHASES][2];
	float kf_nu2[SMOL_SERVO_PHASES][2];
	uint32_t kf_nn[SMOL_SERVO_PHASES][2];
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
	// angle tracking filter (counts): estimate est_i + est_f, speed w (counts per loop), acceleration feedforward a_ff (counts per loop^2: the speed reference ramp of the last loop)
	int32_t est_i;
	float est_f;
	float w;
	float a_ff;
	// spin
	float th_cmd;
	float spin_isq[2];
	uint32_t spin_n[2];
	// encoder angle (unwrapped counts) at the first and the last valid reading of the forward part at constant speed: the direction check
	bool spin_a0_set, spin_a1_set;
	int32_t spin_a0, spin_a1;
	// angle alignment: segment, sums of the unwrapped encoder angle and the valid readings of each measure window
	uint32_t al_seg;
	int64_t al_sum[2u * DYN_AL_HOLDS_MAX];
	uint32_t al_n[2u * DYN_AL_HOLDS_MAX];
	// current and speed loop
	float xd, xq, xw;
	float w_ref;
	uint32_t seg;
	uint32_t seg_n;
	uint32_t sat;
	// torque map: angle of the last loop (counts, unwrapped), valid in the last loop
	int32_t tq_ang;
	bool tq_prev;
	// coast
	bool coasting;
	bool coast_ref;
	int32_t coast_ang0;
	uint32_t coast_raw0;
	float coast_inl0;
	uint32_t coast_n;
	uint32_t win;
	// J pulses: the speed was above _c.jp_w_abort, a segment timeout, the segment types at these events, the loop of the stage (fit windows),
	// the sum of the loops and the number of the up and down segments
	bool jp_over, jp_timeout;
	uint32_t jp_over_type, jp_to_type;
	// fit windows: loop count of the direction, its direction, the window store of the direction was full. Forward uses the first half, back the second half.
	uint32_t jw_m;
	int32_t jw_dir;
	bool jw_full;
	uint32_t jp_tu, jp_nu, jp_td, jp_nd;
	// speed ramps: the end angle of the segment is reached (ph_on)
	bool ph_ok;
	// encoder noise at rest (hold segments, type 4): ring of the last 2 DYN_JW_LOOPS + 1 angles (counts), its fill, the sample count of the block,
	// sums of the squared second differences (counts^2) and the counts per block
	int32_t jn_ring[2u * DYN_JW_LOOPS + 1u];
	uint32_t jn_fill, jn_blk, jn_bn;
	int64_t jn_s2[DYN_JN_NBLK];
	uint32_t jn_cnt[DYN_JN_NBLK];
	// loops with the q current demand at the motor power limit (less than i_run)
	uint32_t p_lim;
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

// limits of the q current demand (A): i_run, and the motor power kp R i^2 + kt wm i at most P at the speed wm (rad/s mech., see smol_ctl_control).
// hi: the positive limit, lo: the magnitude of the negative limit.
static __force_inline void _i_lims(float wm, float* hi, float* lo) {
	*hi = _k.i_run;
	*lo = _k.i_run;
	if (_k.p_c4 > 0.0f) {
		const float b = _k.kt * wm;
		const float d = _sqrt(b * b + _k.p_c4);
		*hi = __builtin_fminf((d - b) * _k.p_h, *hi);
		*lo = __builtin_fminf((d + b) * _k.p_h, *lo);
	}
}

// iq_ref in -lo .. hi. Counts the loops at the motor power limit (_d.p_lim). Returns true at a limit.
static __force_inline bool _i_clamp(float* iq_ref, float hi, float lo) {
	if (*iq_ref > hi) {
		*iq_ref = hi;
		if (hi < _k.i_run)
			_d.p_lim += 1u;
		return true;
	}
	if (*iq_ref < -lo) {
		*iq_ref = -lo;
		if (lo < _k.i_run)
			_d.p_lim += 1u;
		return true;
	}
	return false;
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

// angle tracking filter (2nd order): prediction in each loop, correction with a valid reading (INL removed).
// The prediction uses the acceleration of the speed reference (a_ff): without it, the filter lags in a ramp by alpha / wn^2 in angle and 2 zeta alpha / wn in speed
// (notes/timing-review.md 11: approx. 6.6e-3 rad el. at 73 rev/s^2 on the 17HS16, a d-axis voltage error that follows the sign of the ramp).
static void __not_in_flash_func(_pll)(void) {
	float pred = _d.est_f + _d.w + 0.5f * _d.a_ff;
	_d.w += _d.a_ff;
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
// sin and cos of the detent harmonics h (sc[0], sc[1]), 2h (sc[2], sc[3]), h / 2 (sc[4], sc[5]) and 3h / 2 (sc[6], sc[7], both 0 without det_sub)
// at the rotor angle phi (electrical, from det_th0) plus the advance adv_s (s). One _sincos call: with det_sub at h / 2, the others from the double angles and the angle sum.
static void __not_in_flash_func(_det_sc)(float adv_s, float sc[8]) {
	const uint32_t mi = (uint32_t)_d.est_i & 0x3fffu;
	const uint32_t x = (_p.np * mi) & 0x3fffu;
	const float ph = ((float)x + (float)_p.np * (_d.est_f + _d.w * adv_s * DYN_FLOOP)) * (1.0f / (float)DYN_CPT) - _k.det_th0_rev;
	float s4, c4, s3 = 0.0f, c3 = 0.0f;
	if (_k.det_sub) {
		_sincos(_k.det_hs * _wrap1(ph), &s3, &c3);
		s4 = 2.0f * s3 * c3;
		c4 = c3 * c3 - s3 * s3;
	}
	else
		_sincos(_k.det_h * _wrap1(ph), &s4, &c4);
	sc[0] = s4;
	sc[1] = c4;
	sc[2] = 2.0f * s4 * c4;
	sc[3] = c4 * c4 - s4 * s4;
	sc[4] = s3;
	sc[5] = c3;
	sc[6] = s3 * c4 + c3 * s4;
	sc[7] = c3 * c4 - s3 * s4;
}

static float __not_in_flash_func(_det_y_sc)(const float sc[8]) {
	if (!_k.det_on)
		return 0.0f;
	return _k.det_a[0] * sc[0] + _k.det_b[0] * sc[1] + _k.det_a[1] * sc[2] + _k.det_b[1] * sc[3];
}

static float __not_in_flash_func(_det_y)(float adv_s) {
	if (!_k.det_on)
		return 0.0f;
	float sc[8];
	_det_sc(adv_s, sc);
	return _det_y_sc(sc);
}

// duty limits of the output (the cc limits, DYN_CC_MIN and DYN_CC_MAX)
#define DYN_DUTY_MIN (DYN_CC_MIN / DYN_CC_FULL)
#define DYN_DUTY_MAX (DYN_CC_MAX / DYN_CC_FULL)
_Static_assert(DYN_CC_ZERO * 2.0f == DYN_CC_FULL, "duty 0.5 is cc zero");

// clamp to the duty limits. NaN passes: smol_duty_to_cc gives 0 (as before with the cc clamp).
static __force_inline float _clamp_duty(float d) {
	if (d < DYN_DUTY_MIN)
		return DYN_DUTY_MIN;
	if (d > DYN_DUTY_MAX)
		return DYN_DUTY_MAX;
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

// winding voltages (2-phase) or alpha, beta voltages (3-phase) to the duties of the 3 PWM periods of the next loop.
// Output of each PWM period: the frame angle of (u1, u2) is at period k1, the mean time of the 3 periods (notes/timing-review.md 3).
// Periods k0 and k2 are one PWM period earlier and later: their voltage vectors turn by -we T_pwm and +we T_pwm (we: electrical speed of the frame, rad/s).
// sin and cos to the third and second order: at |we T_pwm| 0.1 rad (955 Hz electrical) the errors are below 1e-7 and 5e-6.
// The terminal voltages are linear in (u1, u2): x are those of period k1, y those of the vector turned by +90 deg el. Period k0 is c x - s y, k2 is c x + s y.
// Straight-line code (no loops, no arrays): the 3 periods cost core 1 time in each loop.
static void __not_in_flash_func(_out_uv)(smol_bridge_out_t* out, float u1, float u2, float we) {
	_Static_assert(SMOL_SERVO_PWM_PER_LOOP == 3, "periods k0, k1, k2");
	const float d = we * DYN_T_PWM;
	const float d2 = d * d;
	const float s = d * (1.0f - d2 * (1.0f / 6.0f));
	const float c = 1.0f - 0.5f * d2;
	const float g = _k.cc_per_v * (1.0f / DYN_CC_FULL);
	const bool three = _k.three;
	float x0, x1, x2, y0, y1, y2;
	size_t t0, t1, t2;
	if (three) {
		// terminals A, B, C: Clarke of (u1, u2) and of (-u2, u1)
		x0 = u1;
		x1 = -0.5f * u1 + 0.86602540f * u2;
		x2 = -0.5f * u1 - 0.86602540f * u2;
		y0 = -u2;
		y1 = 0.5f * u2 + 0.86602540f * u1;
		y2 = 0.5f * u2 - 0.86602540f * u1;
		t0 = _k.ta;
		t1 = _k.tb;
		t2 = _k.tc;
	}
	else {
		// terminals S (shared), A, C: S = -(u1 + u2) / 2, A = S + u1, C = S + u2
		x0 = -0.5f * (u1 + u2);
		x1 = 0.5f * (u1 - u2);
		x2 = -x1;
		y0 = x2;
		y1 = x0;
		y2 = -x0;
		t0 = _k.ts;
		t1 = _k.ta;
		t2 = _k.tc;
	}
	const float cx0 = c * x0, cx1 = c * x1, cx2 = c * x2;
	const float sy0 = s * y0, sy1 = s * y1, sy2 = s * y2;
	// 3-phase: amplitude of the phase voltages |(u1, u2)| (amplitude-invariant Clarke). The turned vectors of k0 and k2 have the same length (c^2 + s^2 = 1 - d^4 / 12).
	const float h = three ? 0.86602540f * _sqrt(u1 * u1 + u2 * u2) : 0.0f;
	_out_k(out, 0, t0, t1, t2, cx0 - sy0, cx1 - sy1, cx2 - sy2, g, three, h);
	_out_k(out, 1, t0, t1, t2, x0, x1, x2, g, three, h);
	_out_k(out, 2, t0, t1, t2, cx0 + sy0, cx1 + sy1, cx2 + sy2, g, three, h);
}

typedef struct {
	float ud, uq, id, iq;
} dyn_dq_t;

/**
 * dq current loop: PI with the decoupling and the EMF as feedforward, limit |u| <= ulim (the integrators stop while the output is at the limit).
 * ph_i: frame angle of the measured currents (rev, the rotor angle at the time of the current samples), ph_u: frame angle of the output voltage (rev, the rotor angle at the effective output time).
 * kf_frame: ph_i is the frame of the current filter (_e_phase(_k.t_cur)). With the filter on (kf 1..4), the loop then uses i_d, i_q of the filter state, not i1m, i2m.
 * we: electrical speed (rad/s). Returns the winding voltages and the dq values (i_d, i_q in the current frame, u_d, u_q in the output frame).
 */
static void __not_in_flash_func(_current_loop)(float i1m, float i2m, float ph_i, float ph_u, float we, float id_ref, float iq_ref, bool kf_frame, float* u1, float* u2, dyn_dq_t* dq) {
	float id, iq;
	float s, c;
	const bool kf = _k.kf && kf_frame;
	if (kf) {
		// the current filter: i_d, i_q of its state (ph_i is the filter frame _e_phase(_k.t_cur)). No skew correction.
		id = _d.kf_x[0];
		iq = _d.kf_x[1];
	}
	else {
		// the terminal currents at the frame time (first order in w_e times the sample skew, with the sample times of the selected samples of this loop)
		const float i1 = i1m - we * (_d.ske[0] * i1m + _d.ske[1] * i2m);
		const float i2 = i2m - we * (_d.ske[2] * i1m + _d.ske[3] * i2m);
		_sincos(ph_i, &s, &c);
		id = i1 * c + i2 * s;
		iq = -i1 * s + i2 * c;
	}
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
	if (kf || (ph_u != ph_i))
		_sincos(ph_u, &s, &c);
	*u1 = ud * c - uq * s;
	*u2 = ud * s + uq * c;
	dq->ud = ud;
	dq->uq = uq;
	dq->id = id;
	dq->iq = iq;
}

/**
 * Sample-wise current filter (_p.kf, notes/timing-review.md 15). A Kalman filter with the state x = [i_d, i_q, b] (A): the dq current (the frame of _e_phase(0), theta0) and b, an offset common to all samples.
 * Each valid sample (smol_isense_sel.h) is one measurement update, in the time order of the samples (A0, A1, B0, B1, C0, C1). Measurement of sample j of terminal p:
 *   z = amps - base - r = c_p . R(theta_k) [i_d, i_q] + b + noise.
 *   amps: the sample after the offset table (smol_servo_loop.c, in volts). base: the baseline of the sample. r: the PWM ripple of the sample (smol_isense_ripple, a real current, known from the duties).
 *   c_p: the terminal vector (_k.kf_c). theta_k: the frame angle at the time of the sample (the angle filter at the current frame time plus w_e _k.kf_dt[p][j]). noise: variance _d.kf_r[p][j].
 * The rotation is exact at each sample time: no first-order skew correction, and a sample without its pair needs no time offset. A terminal without a valid sample gives no update.
 * Model in the loop: i_d, i_q and b are constant during the samples of one loop (approx. 42 us). Thus the order of the updates does not change the result, and with a ramp of the current
 * the estimate is the current at the information-weighted mean sample time (the current frame time if all samples are valid with the same variance).
 * Between the loops: i_d and i_q are a random walk with the variance _k.kf_q per loop: the largest change of the current in one loop (|u| <= ulim, thus |di| <= ulim T / L). The filter thus
 * follows each change of the current without a lag, and the estimate of a loop comes from the samples of this loop. The estimate of the last loop is the prior: it is only significant
 * in a direction that the samples of the loop do not measure. b: constant in the test (no random walk). Its prior is the baseline (0) with the variance of one sample.
 * The form of the update and its float error: _kf_update.
 */
// at the end of the settle phase (core 1). The statistics are zero from _prepare_common (memset of _d on core 0).
static void __not_in_flash_func(_kf_init)(void) {
	float rm = 0.0f;
	for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
		for (size_t j = 0; j < 2u; ++j) {
			const float mu = _d.base[p][j];
			float v = _d.base_sq[p][j] / (float)_d.base_n - mu * mu;
			if (v < _k.kf_r_min)
				v = _k.kf_r_min;
			_d.kf_r[p][j] = v;
			rm += v;
		}
	}
	rm *= 1.0f / (2.0f * (float)SMOL_SERVO_PHASES);
	for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
		for (size_t j = 0; j < 2u; ++j) {
			if (_k.kf_r_eq)
				_d.kf_r[p][j] = rm;
			_d.kf_ri[p][j] = 1.0f / _d.kf_r[p][j];
		}
	}
	_d.kf_x[0] = _d.kf_x[1] = _d.kf_x[2] = 0.0f;
	_d.kf_p[0] = _d.kf_p[3] = _k.kf_q;
	_d.kf_p[1] = _d.kf_p[2] = _d.kf_p[4] = 0.0f;
	// without b: variance 0, thus b stays 0 (its gain is 0)
	_d.kf_p[5] = _k.kf_no_b ? 0.0f : rm;
}

/**
 * h0, h1 of sample j of terminal p (h = [c_p . R(theta) e_d, c_p . R(theta) e_q, 1], R(theta) e_d = (c, s), R(theta) e_q = (-s, c)).
 * The frame angle at the sample: the current frame angle (s_ref, c_ref) plus de = w_e (t_k - t_cur). |t_k - t_cur| <= 21 us (A0, C1), thus |de| <= 0.1 rad up to w_e 4800 rad/s:
 * cos de = 1 - de^2 / 2 + de^4 / 24, sin de = de (1 - de^2 / 6), error < 1e-7 for |de| <= 0.1 rad.
 */
static inline void __not_in_flash_func(_kf_h)(uint32_t p, uint32_t j, float s_ref, float c_ref, float we, float* h0, float* h1) {
	const float de = we * _k.kf_dt[p][j];
	const float d2 = de * de;
	const float cd = 1.0f - 0.5f * d2 + d2 * d2 * (1.0f / 24.0f);
	const float sd = de * (1.0f - d2 * (1.0f / 6.0f));
	const float s = s_ref * cd + c_ref * sd;
	const float c = c_ref * cd - s_ref * sd;
	const float c1 = _k.kf_c[p][0], c2 = _k.kf_c[p][1];
	*h0 = c1 * c + c2 * s;
	*h1 = -c1 * s + c2 * c;
}

/**
 * ar[p][j]: sample j of terminal p minus its PWM ripple. z = ar - base: the measurement.
 * Form of the update: each valid sample adds its information, in the time order of the samples: J += h h^T / r, g += h (z - h . x-) / r (x-: the prior state).
 * Then one step per loop: P+ = (I + P- J)^-1 P-, x+ = x- + P+ g. There is no process noise between the samples of one loop, thus this gives the same x+ and P+
 * as the scalar covariance update of each sample in turn (K = P h / (h P h + r), x += K nu, P -= K h P), with no division and no chain of dependent steps for each sample:
 * the loop time, notes/timing-review.md 15. The condition of I + P- J is approx. the prior variance over the variance of the estimate (approx. 3e3): float error approx. 2e-4 of the change.
 */
static void __not_in_flash_func(_kf_update)(const float ar[SMOL_SERVO_PHASES][2], const smol_isense_sel_t* sel, float* i1, float* i2) {
	const float x0 = _d.kf_x[0], x1 = _d.kf_x[1], x2 = _d.kf_x[2];
	// prediction to this loop: random walk of i_d, i_q
	const float p00 = _d.kf_p[0] + _k.kf_q, p01 = _d.kf_p[1], p02 = _d.kf_p[2];
	const float p11 = _d.kf_p[3] + _k.kf_q, p12 = _d.kf_p[4], p22 = _d.kf_p[5];
	// the frame angle at the current frame time (the frame of _current_loop), and the electrical speed (rad/s) for the angle of each sample
	float s_ref, c_ref;
	_sincos(_e_phase(_k.t_cur), &s_ref, &c_ref);
	const float we = (float)_p.np * _d.w * _k.k_w;
	// information of the samples: J (symmetric, h2 = 1), g
	float j00 = 0.0f, j01 = 0.0f, j02 = 0.0f, j11 = 0.0f, j12 = 0.0f, j22 = 0.0f;
	float g0 = 0.0f, g1 = 0.0f, g2 = 0.0f;
	for (uint32_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
		const uint8_t ok = sel->ok[p];
		for (uint32_t j = 0; j < 2u; ++j) {
			if (!(ok & (1u << j)))
				continue;
			float h0, h1;
			_kf_h(p, j, s_ref, c_ref, we, &h0, &h1);
			const float w = _d.kf_ri[p][j];
			const float wnu = w * (ar[p][j] - _d.base[p][j] - (h0 * x0 + h1 * x1 + x2));
			const float wh0 = w * h0, wh1 = w * h1;
			j00 += wh0 * h0;
			j01 += wh0 * h1;
			j02 += wh0;
			j11 += wh1 * h1;
			j12 += wh1;
			j22 += w;
			g0 += h0 * wnu;
			g1 += h1 * wnu;
			g2 += wnu;
		}
	}
	// A = I + P J (P, J symmetric)
	const float a00 = 1.0f + p00 * j00 + p01 * j01 + p02 * j02;
	const float a01 = p00 * j01 + p01 * j11 + p02 * j12;
	const float a02 = p00 * j02 + p01 * j12 + p02 * j22;
	const float a10 = p01 * j00 + p11 * j01 + p12 * j02;
	const float a11 = 1.0f + p01 * j01 + p11 * j11 + p12 * j12;
	const float a12 = p01 * j02 + p11 * j12 + p12 * j22;
	const float a20 = p02 * j00 + p12 * j01 + p22 * j02;
	const float a21 = p02 * j01 + p12 * j11 + p22 * j12;
	const float a22 = 1.0f + p02 * j02 + p12 * j12 + p22 * j22;
	// A^-1 = adj(A) / det(A)
	const float c00 = a11 * a22 - a12 * a21, c01 = a02 * a21 - a01 * a22, c02 = a01 * a12 - a02 * a11;
	const float c10 = a12 * a20 - a10 * a22, c11 = a00 * a22 - a02 * a20, c12 = a02 * a10 - a00 * a12;
	const float c20 = a10 * a21 - a11 * a20, c21 = a01 * a20 - a00 * a21, c22 = a00 * a11 - a01 * a10;
	const float di = 1.0f / (a00 * c00 + a01 * c10 + a02 * c20);
	// P+ = A^-1 P (symmetric: the mean of the 2 off-diagonal values)
	const float q00 = di * (c00 * p00 + c01 * p01 + c02 * p02);
	const float q01 = 0.5f * di * ((c00 * p01 + c01 * p11 + c02 * p12) + (c10 * p00 + c11 * p01 + c12 * p02));
	const float q02 = 0.5f * di * ((c00 * p02 + c01 * p12 + c02 * p22) + (c20 * p00 + c21 * p01 + c22 * p02));
	const float q11 = di * (c10 * p01 + c11 * p11 + c12 * p12);
	const float q12 = 0.5f * di * ((c10 * p02 + c11 * p12 + c12 * p22) + (c20 * p01 + c21 * p11 + c22 * p12));
	const float q22 = di * (c20 * p02 + c21 * p12 + c22 * p22);
	// x+ = x- + P+ g
	const float y0 = x0 + q00 * g0 + q01 * g1 + q02 * g2;
	const float y1 = x1 + q01 * g0 + q11 * g1 + q12 * g2;
	const float y2 = x2 + q02 * g0 + q12 * g1 + q22 * g2;
	_d.kf_x[0] = y0; _d.kf_x[1] = y1; _d.kf_x[2] = y2;
	_d.kf_p[0] = q00; _d.kf_p[1] = q01; _d.kf_p[2] = q02;
	_d.kf_p[3] = q11; _d.kf_p[4] = q12; _d.kf_p[5] = q22;
	// residual statistics in every 16th loop (the loop time: approx. 2 us in each loop, notes/timing-review.md 15)
	for (uint32_t p = 0; p < (((_d.n & 15u) == 0u) ? SMOL_SERVO_PHASES : 0u); ++p) {
		const uint8_t ok = sel->ok[p];
		for (uint32_t j = 0; j < 2u; ++j) {
			if (!(ok & (1u << j)))
				continue;
			float h0, h1;
			_kf_h(p, j, s_ref, c_ref, we, &h0, &h1);
			const float e = ar[p][j] - _d.base[p][j] - (h0 * y0 + h1 * y1 + y2);
			_d.kf_nu[p][j] += e;
			_d.kf_nu2[p][j] += e * e;
			_d.kf_nn[p][j] += 1u;
		}
	}
	// i12 at the current frame angle (the frame of _current_loop)
	*i1 = y0 * c_ref - y1 * s_ref;
	*i2 = y0 * s_ref + y1 * c_ref;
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
		_out_uv(out, 0.0f, 0.0f, 0.0f);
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
	_out_uv(out, v * c - x * s, v * s + x * c, we);
	return SMOL_MOTOR_ID_RUN;
}

static smol_motor_id_step_t __not_in_flash_func(_align_step)(uint32_t m, smol_bridge_out_t* out) {
	uint32_t k = _d.al_seg;
	while ((k < _c.al_nseg) && (m >= _c.al_b[k]))
		k += 1u;
	_d.al_seg = k;
	if (k >= _c.al_nseg) {
		_out_uv(out, 0.0f, 0.0f, 0.0f);
		return SMOL_MOTOR_ID_DONE;
	}
	const uint32_t m0 = (k == 0u) ? 0u : _c.al_b[k - 1u];
	const float f = (float)(m - m0) / (float)(_c.al_b[k] - m0);
	const float th = _c.al_th0[k] + f * (_c.al_th1[k] - _c.al_th0[k]);
	const float amp = _c.al_a0[k] + f * (_c.al_a1[k] - _c.al_a0[k]);
	const int32_t w = _c.al_win[k];
	if ((w >= 0) && _d.valid) {
		_d.al_sum[w] += (int64_t)_d.ang;
		_d.al_n[w] += 1u;
	}
	float s, c;
	_sincos(th, &s, &c);
	const float v = amp * _c.al_v;
	_out_uv(out, v * c, v * s, 0.0f);
	return SMOL_MOTOR_ID_RUN;
}

// coast reference (id_coast_ref): during coasts, half bridge 0 (terminal A) on, the others off. No current can flow while the EMF keeps the floating
// terminals inside the rails, and the shared terminal B is then V_A + the EMF of winding A-B (an EMF and encoder delay check on the scope, notes/timing-review.md 12).
// 0 (default): all half bridges off, the floating terminals go to VBUS. 1: A at 50 % duty. 2: A low (static). 3: A high (static).
static volatile uint32_t _coast_ref = 0u;

static void __not_in_flash_func(_coast_out)(smol_bridge_out_t* out) {
	smol_bridge_out_off(out);
	if (_coast_ref != 0u) {
		const float duty = (_coast_ref == 1u) ? 0.5f : ((_coast_ref == 2u) ? 0.0f : 1.0f);
		for (size_t k = 0; k < SMOL_SERVO_PWM_PER_LOOP; ++k) {
			out->duty[k][0] = duty;
			out->enable[k][0] = true;
		}
	}
}

static smol_motor_id_step_t __not_in_flash_func(_run_step)(float i1, float i2, smol_bridge_out_t* out) {
	{
		// end angle: before the tail starts, extend the segment by one loop until the shaft angle passes ph_end
		dyn_seg_t* se = &_seg[_d.seg];
		if (se->ph_on && !_d.ph_ok && (_d.seg_n + DYN_TAIL_LOOPS + 2u >= se->loops)) {
			bool reached = (se->loops >= se->loops_max);
			if (!reached && _d.valid) {
				const float ph = (float)((uint32_t)_d.ang & (DYN_CPT - 1u)) * (1.0f / (float)DYN_CPT);
				float d = ((se->w >= 0.0f) ? (ph - se->ph_end) : (se->ph_end - ph));
				d -= floorf(d);
				reached = (d < DYN_RAMP_PH_WIN);
			}
			if (reached)
				_d.ph_ok = true;
			else
				se->loops = _d.seg_n + DYN_TAIL_LOOPS + 3u;
		}
	}
	if (_d.seg_n >= _seg[_d.seg].loops) {
		_d.seg += 1u;
		_d.seg_n = 0;
		_d.ph_ok = false;
		_d.tq_prev = false;
		if (_d.seg >= _c.nseg) {
			if (_d.coasting)
				smol_bridge_out_off(out);
			else
				_out_uv(out, 0.0f, 0.0f, 0.0f);
			return SMOL_MOTOR_ID_DONE;
		}
	}
	const dyn_seg_t* sg = &_seg[_d.seg];
	dyn_seg_acc_t* ac = &_acc[_d.seg];
	if (sg->coast) {
		_d.a_ff = 0.0f;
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
		_coast_out(out);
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
	// acceleration feedforward of the angle filter (counts per loop^2), used from the next loop
	_d.a_ff = acc_ref * ((float)DYN_CPT * DYN_DT * DYN_DT);
	const float wm = _d.w * _k.k_w;
	const float e = DYN_TWO_PI * _d.w_ref - wm;
	const float y_ff = _det_y(_k.t_out);
	float iq_ref = _k.kp_w * e + _d.xw + _p.j * DYN_TWO_PI * acc_ref / _k.kt + y_ff;
	float i_hi, i_lo;
	_i_lims(wm, &i_hi, &i_lo);
	if (!_i_clamp(&iq_ref, i_hi, i_lo))
		_d.xw += _k.ki_w * e;
	const float we = (float)_p.np * wm;
	float u1, u2;
	dyn_dq_t dq;
	const uint32_t sat0 = _d.sat;
	_current_loop(i1, i2, _e_phase(_k.t_cur), _e_phase(_k.t_out), we, _c.id_ref + sg->id_ref, iq_ref, true, &u1, &u2, &dq);
	_out_uv(out, u1, u2, we);
	// the torque current without the detent part (the means then need no complete detent periods), the detent at the time of the current samples
	float dsc[8];
	_det_sc(_k.t_cur, dsc);
	const float iq_net = dq.iq - _det_y_sc(dsc);
	const uint32_t k = _d.seg_n;
	if (_c.trace && (_d.seg < DYN_TR_SEG) && (_tr_dec[_d.seg] > 0u) && (k >= _tr_k0[_d.seg]) && (_tr_cnt[_d.seg] < DYN_TR_N)) {
		if (_tr_m == 0u)
			_tr_ph0 = _e_phase(_k.t_out);
		float v[DYN_TR_CH - 1u];
		for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
			v[2u * p] = _tr_amps[p][0] * 1e4f;
			v[2u * p + 1u] = _tr_amps[p][1] * 1e4f;
			// period k1: the duty at the frame angle of dq
			v[6u + p] = out->duty[1][p] * (DYN_CC_FULL * 10.0f);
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
		if (_c.tmap && _d.valid && (_d.seg < DYN_TR_SEG)) {
			// the currents: at the angle of the current samples, raw minus INL plus the encoder delay times the speed (counts per loop).
			// The speeds come from the encoder: at the angle of the reading (no advance), then the torque k_t i_q - J w dw/dtheta has the same angle for both parts.
			const float a0 = (float)_d.raw14 - _inl(_d.raw14);
			const float a = a0 + _d.w * _c.tq_adv;
			int32_t ai = (int32_t)a, ar = (int32_t)a0;
			if (a < (float)ai)
				ai -= 1;
			if (a0 < (float)ar)
				ar -= 1;
			const uint32_t b = ((uint32_t)ai & (DYN_CPT - 1u)) >> DYN_TQ_SHIFT;
			const uint32_t br = ((uint32_t)ar & (DYN_CPT - 1u)) >> DYN_TQ_SHIFT;
			_tq_n[_d.seg][b] += 1u;
			_tq_iq[_d.seg][b] += dq.iq;
			_tq_iqn[_d.seg][b] += iq_net;
			if (_d.tq_prev) {
				_tq_nr[_d.seg][br] += 1u;
				_tq_w[_d.seg][br] += wm;
				_tq_dr[_d.seg][br] += (float)(_d.ang - _d.tq_ang);
			}
		}
		_d.tq_prev = _d.valid;
		_d.tq_ang = _d.ang;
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
		ac->w2 += wm * wm;
		ac->iqn += iq_net;
		const float w3 = wm * wm * wm;
		for (size_t h = 0; h < 4u; ++h) {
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

// J pulses: constant torque current per segment, no speed loop (no J needed). A segment ends at a speed threshold (see dyn_seg_t).
static smol_motor_id_step_t __not_in_flash_func(_pulse_step)(float i1, float i2, smol_bridge_out_t* out) {
	const float wm = _d.w * _k.k_w;
	if (_absf(wm) > _c.jp_w_abort) {
		_d.jp_over = true;
		_d.jp_over_type = _seg[_d.seg].jp_type;
		_out_uv(out, 0.0f, 0.0f, 0.0f);
		return SMOL_MOTOR_ID_DONE;
	}
	const dyn_seg_t* sg = &_seg[_d.seg];
	uint32_t k = _d.seg_n;
	bool end = false;
	if (k >= sg->loops) {
		if (sg->end_dir != 0) {
			_d.jp_timeout = true;
			_d.jp_to_type = sg->jp_type;
			_out_uv(out, 0.0f, 0.0f, 0.0f);
			return SMOL_MOTOR_ID_DONE;
		}
		end = true;
	}
	else if ((sg->end_dir != 0) && (k >= DYN_JP_MIN) && ((float)sg->end_dir * wm >= sg->w))
		end = true;
	if (end) {
		if (sg->jp_type == 1u) {
			_d.jp_tu += k;
			_d.jp_nu += 1u;
		}
		else if (sg->jp_type == 2u) {
			_d.jp_td += k;
			_d.jp_nd += 1u;
		}
		_d.seg += 1u;
		_d.seg_n = 0;
		k = 0;
		if (_d.seg >= _c.nseg) {
			_out_uv(out, 0.0f, 0.0f, 0.0f);
			return SMOL_MOTOR_ID_DONE;
		}
		sg = &_seg[_d.seg];
	}
	float iq_ref = sg->iq_cmd + _det_y(_k.t_out);
	float i_hi, i_lo;
	_i_lims(wm, &i_hi, &i_lo);
	(void)_i_clamp(&iq_ref, i_hi, i_lo);
	float u1, u2;
	dyn_dq_t dq;
	const float we = (float)_p.np * wm;
	_current_loop(i1, i2, _e_phase(_k.t_cur), _e_phase(_k.t_out), we, 0.0f, iq_ref, true, &u1, &u2, &dq);
	_out_uv(out, u1, u2, we);
	float dsc[8];
	_det_sc(_k.t_cur, dsc);
	const float iq_net = dq.iq - _det_y_sc(dsc);
	// encoder noise at rest: second differences over the window length in the hold
	if ((sg->jp_type == 4u) && (k >= DYN_JN_SKIP) && _d.valid) {
		const uint32_t nr = 2u * DYN_JW_LOOPS + 1u;
		_d.jn_ring[_d.jn_fill % nr] = _d.ang;
		_d.jn_fill += 1u;
		if ((_d.jn_fill >= nr) && (_d.jn_blk < DYN_JN_NBLK)) {
			const uint32_t i0 = _d.jn_fill % nr, i1 = (_d.jn_fill + DYN_JW_LOOPS) % nr, i2 = (_d.jn_fill - 1u) % nr;
			const int32_t d2 = _d.jn_ring[i0] - 2 * _d.jn_ring[i1] + _d.jn_ring[i2];
			_d.jn_s2[_d.jn_blk] += (int64_t)d2 * (int64_t)d2;
			_d.jn_cnt[_d.jn_blk] += 1u;
			if (++_d.jn_bn >= DYN_JN_BLK) {
				_d.jn_bn = 0;
				_d.jn_blk += 1u;
			}
		}
	}
	else if (_d.jn_fill != 0u) {
		// a new hold or a reading not valid: a new ring and a new block
		_d.jn_fill = 0;
		if ((_d.jn_bn != 0u) && (_d.jn_blk < DYN_JN_NBLK))
			_d.jn_blk += 1u;
		_d.jn_bn = 0;
	}
	// the hold is not in the fit windows (it would fill the store)
	if (sg->jp_type == 4u) {
		_d.seg_n = k + 1u;
		return SMOL_MOTOR_ID_RUN;
	}
	// fit windows: each direction has one half of the store
	if (sg->jp_dir != _d.jw_dir) {
		_d.jw_dir = sg->jp_dir;
		_d.jw_m = 0;
	}
	const uint32_t m = _d.jw_m;
	const uint32_t wi = m / DYN_JW_LOOPS, kw = m - wi * DYN_JW_LOOPS;
	if (wi >= DYN_JW_N / 2u)
		_d.jw_full = true;
	else {
		dyn_jw_t* a = &_jw[wi + ((sg->jp_dir < 0) ? DYN_JW_N / 2u : 0u)];
		// the sums start at 0: _prepare_jpulse clears the store, and each direction writes each window once per try
		if (kw == 0u)
			a->flags = (uint8_t)(DYN_JW_CYC | ((sg->jp_dir < 0) ? DYN_JW_NEG : 0u));
		if ((sg->jp_type != 1u) && (sg->jp_type != 2u))
			a->flags &= (uint8_t)~DYN_JW_CYC;
		if (!(a->flags & DYN_JW_VALID) && _d.valid) {
			a->ang = _d.ang;
			a->raw = (uint16_t)_d.raw14;
			a->k = (uint8_t)kw;
			a->flags |= DYN_JW_VALID;
		}
		const float u = ((float)kw + 0.5f) * (1.0f / (float)DYN_JW_LOOPS), v = 1.0f - u;
		a->i[0] += u * iq_net;
		a->i[1] += v * iq_net;
		const uint32_t mi = (uint32_t)_d.est_i & 0x3fffu;
		// sin and cos of the harmonics in _c.jw_h: the plan of _jw_harm (complex products of 2 harmonics before, or sin and cos of the angle)
		float pt[DYN_JW_NPOS];
		for (uint32_t j = 0; j < _c.jw_nh; ++j) {
			const uint32_t pa = _c.jw_pa[j];
			if (pa == 0xffu)
				_sincos((float)((_c.jw_h[j] * _p.np * mi) & 0x3fffu) * (1.0f / (float)DYN_CPT), &pt[2u * j], &pt[2u * j + 1u]);
			else {
				const uint32_t pb = _c.jw_pb[j];
				const float sa = pt[2u * pa], ca = pt[2u * pa + 1u], sb = pt[2u * pb], cb = pt[2u * pb + 1u];
				pt[2u * j] = sa * cb + ca * sb;
				pt[2u * j + 1u] = ca * cb - sa * sb;
			}
		}
		for (uint32_t h = 0; h < 2u * _c.jw_nh; ++h) {
			a->det[h][0] += u * pt[h];
			a->det[h][1] += v * pt[h];
		}
		float rs, rc;
		_sincos((float)mi * (1.0f / (float)DYN_CPT), &rs, &rc);
		a->rev[0][0] += u * rs;
		a->rev[0][1] += v * rs;
		a->rev[1][0] += u * rc;
		a->rev[1][1] += v * rc;
	}
	_d.jw_m = m + 1u;
	_d.seg_n = k + 1u;
	return SMOL_MOTOR_ID_RUN;
}

smol_motor_id_step_t __not_in_flash_func(smol_motor_dyn_step)(const float amps[SMOL_SERVO_PHASES][2], const smol_isense_sel_t* sel, smol_bridge_out_t* out, uint32_t mag_raw) {
	const uint32_t n = _d.n;
	_d.n = n + 1u;
	_enc_update(mag_raw);
	_pll();
	// PWM ripple of each sample (smol_isense_ripple, a real current), once for the sample mean method and the current filter: ar = amps - r
	float ar[SMOL_SERVO_PHASES][2];
	{
		float r[SMOL_SERVO_PHASES][2];
		smol_isense_ripple(sel, &_k.rip, r);
		for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
			ar[p][0] = amps[p][0] - r[p][0];
			ar[p][1] = amps[p][1] - r[p][1];
		}
	}
	// sample mean method (kf 0): terminal currents from the valid samples (smol_isense_sel.h). A terminal without a valid sample: -(the other 2), or the value of the last loop.
	// The current filter (kf 1..4) does not need them (the loop time: notes/timing-review.md 15).
	if (!_k.kf) {
		smol_isense_currents(ar, _d.base, sel, NULL, _d.a, _d.a_dt);
		smol_isense_skew(_k.ske, _k.ske_p, _d.a_dt, _d.ske);
	}
	const float* const a = _d.a;
	if (!_d.settled) {
		// all 3 terminals at the zero duty (see DYN_SETTLE_LOOPS)
		_out_uv(out, 0.0f, 0.0f, 0.0f);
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
				for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
					_d.base_sum[p][0] = _d.base_sum[p][1] = 0.0f;
					_d.base_sq[p][0] = _d.base_sq[p][1] = 0.0f;
				}
			}
		}
		const uint32_t k = n - _d.win0;
		// baseline of each sample: all terminals at cc 625, both samples valid
		if (k >= DYN_SETTLE_LOOPS - DYN_BASE_LOOPS) {
			for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
				_d.base_sum[p][0] += amps[p][0];
				_d.base_sum[p][1] += amps[p][1];
				_d.base_sq[p][0] += amps[p][0] * amps[p][0];
				_d.base_sq[p][1] += amps[p][1] * amps[p][1];
			}
			_d.base_n += 1u;
		}
		if (k + 1u >= DYN_SETTLE_LOOPS) {
			for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
				_d.base[p][0] = _d.base_sum[p][0] / (float)_d.base_n;
				_d.base[p][1] = _d.base_sum[p][1] / (float)_d.base_n;
			}
			_kf_init();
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
	// abort check: the terminal current (kf 0), or the samples as in the overcurrent check of the loop (kf 1..4: smol_isense_check_a, the smaller magnitude of 2 valid samples)
	for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
		const float ap = _k.kf ? smol_isense_check_a(ar[p], _d.base[p], sel->ok[p]) : a[p];
		if (!_d.coasting && (_absf(ap) > _k.abort_a)) {
			_d.aborted = true;
			_d.abort_phase = p;
			_d.abort_a = ap;
			smol_bridge_out_off(out);
			return SMOL_MOTOR_ID_ABORT;
		}
	}
	float i1, i2;
	if (_k.kf) {
		// the filter replaces the mean of the samples and the skew correction: i12 at the current frame angle. _current_loop uses i_d, i_q of the filter directly.
		_kf_update(ar, sel, &i1, &i2);
	}
	else if (_k.three) {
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
	if (_c.mode == DYN_ALIGN)
		return _align_step(m, out);
	if (_c.trace) {
		for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
			_tr_amps[p][0] = amps[p][0] - _d.base[p][0];
			_tr_amps[p][1] = amps[p][1] - _d.base[p][1];
		}
	}
	return _c.pulse ? _pulse_step(i1, i2, out) : _run_step(i1, i2, out);
}

/**
 * Core 0
 */
static const char _tn[3] = {'A', 'B', 'C'};

// results that a later test uses
static struct {
	// psi_m is from the speed levels
	bool psi_valid;
	bool spin_valid;
	// theta0 is from the spin test, the angle alignment or dyn_set (the FOC servo needs it)
	bool theta0_valid;
	// angle alignments since the boot (enc_align)
	uint32_t align_n;
	// detent from the spin test: needed torque current y(phi) = a sin(h phi) + b cos(h phi), h = 4, 8, phi = np theta_m - det_th0 (theta_m from the INL-corrected encoder angle)
	float det_a[2];
	float det_b[2];
	float det_th0;
	// detent harmonic of the spin result (det_h of that test)
	uint32_t det_h;
	// harmonics 1 and 2 per electrical period of the same torque current (the same phi). Only the FOC servo uses them (smol_motor_dyn_get_param), not the tests here.
	float rip_a[2];
	float rip_b[2];
	// detent sub-harmonics det_h / 2 and 3 det_h / 2 (same phi, only for an even det_h >= 6, else 0): from the spin test, then from the speed levels. Only the FOC servo uses them, not the tests here.
	float dsub_a[2];
	float dsub_b[2];
	// friction current of the spin test (A): the start current of the J pulses
	float spin_fric;
	// k_t (N m/A) of the J measurement (J pulses, speed ramps): a new psi_m scales J (J / k_t is the measured value). 0: J from dyn_set (kg m^2)
	float j_kt;
	// source of J (dyn_j_src_t)
	uint32_t j_src;
	// coast results since the start of the sequence
	uint32_t coast_n;
	double coast_tau[2];
	double coast_b[2];
	uint32_t coast_nd[2];
} _res;

// source of J (_res.j_src): not known, dyn_set, a result of this boot, or a stored result (smol_motor_jstore, the start value of id_dyn)
typedef enum {
	J_SRC_NONE = 0,
	J_SRC_SET,
	J_SRC_PULSES,
	J_SRC_RAMPS,
	J_SRC_ST_PULSES,
	J_SRC_ST_RAMPS,
} dyn_j_src_t;

static const char* const _j_src_names[] = {"not known", "dyn_set", "J pulses", "ramps", "stored J pulses result", "stored ramps result"};

typedef enum {
	ST_SPIN = 0,
	ST_SPEED,
	ST_RAMPS,
	ST_COAST_F,
	ST_COAST_B,
	ST_JPULSE,
	ST_TMAP,
	ST_SPEED_L,
	ST_SPEED_LQ,
	ST_ALIGN,
} dyn_stage_t;

static const char* const _stage_names[] = {"spin test", "speed levels", "speed ramps", "coast forward", "coast back", "J pulses", "torque map", "speed levels with L", "L_q ramps", "angle alignment"};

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
	// angle alignment current amplitude (A), 0: the default (DYN_AL_I_REL of the limit)
	float al_i;
	// coast settings
	float coast_w;
	uint32_t coast_reps;
	// J pulses: try (0: the start currents), the currents of the next try (A), run the same stage again
	uint32_t jp_try;
	float jp_i_up, jp_i_dn;
	uint32_t jp_cyc;
	// speed bands of the J pulses and the ramps (rev/s, low, high), 0: the default (a part of the EMF speed). id_jpulse / id_ramps arguments, id_dyn sets 0.
	float jp_band[2], rp_band[2];
	// J pulses: start currents of try 1 (A, i_up > 0: use them, else from the spin friction). Ramps: ramp rate (rev/s^2, 0: the default).
	float jp_i0[2];
	float rp_rate;
	// torque map: speeds (rev/s, signed), their number, turns per speed
	float tq_w[DYN_TR_SEG];
	uint32_t tq_nw, tq_turns;
	// angle advance of the bins (us, < 0: the current frame advance _k.t_cur)
	float tq_adv_us;
	// speed levels with L (id_speed_l): d-axis current of the level pairs (A)
	float speed_l_id;
	// L_q ramps (id_speed_lq): ramp time (ms) and up/down pairs per direction
	float lq_ms;
	float lq_band[2];
	uint32_t lq_reps;
	// speed levels and torque map: record the trace (_trc, dyn_speed_dump). id_trace sets it. Off by default: it adds approx. 4.7 us to each loop while it records (notes/timing-review.md 16.6).
	bool trace;
	bool repeat;
} _seq = {
	.tq_turns = DYN_TQ_TURNS,
	.tq_adv_us = -1.0f,
	.speed_l_id = 0.5f,
	.lq_ms = 20.0f,
	.lq_reps = 12,
	// 0: the EMF speed limit of the motor (_w_emf)
	.coast_w = 0.0f,
	.coast_reps = 3,
	.spin_i = 0.5f,
	.spin_w = 0.2f,
	.spin_turns = 1,
};

static dyn_stage_t _cur_stage;

// core 0: age of the encoder reading that core 1 uses (values[1], s) at t = 0
static double _enc_age_s(void) {
	smol_loop_timing_t lt;
	smol_servo_loop_timing(&lt);
	return 1e-9 * (double)lt.enc_age_ns;
}

// core 0: mean age of the 3 terminal currents at t = 0 (ns)
static double _i_age_ns(void) {
	smol_loop_timing_t lt;
	smol_servo_loop_timing(&lt);
	return ((double)lt.i_age_ns[0] + (double)lt.i_age_ns[1] + (double)lt.i_age_ns[2]) / 3.0;
}

// core 0: advance of the current frame from the reading (s): the encoder age minus the mean age of the current samples
static double _t_cur_timing(void) {
	return _enc_age_s() - 1e-9 * _i_age_ns();
}

// core 0: advance of the output frame from the reading (s): the encoder age plus the effective output time and the gate driver delay
static double _t_out_timing(void) {
	smol_loop_timing_t lt;
	smol_servo_loop_timing(&lt);
	return 1e-9 * (double)(lt.enc_age_ns + lt.u_time_ns);
}

// core 0: sd of _t_out_timing (s): the TMC6200 edge delay model (clock tolerance, analog part). The encoder age and the PWM part are exact.
static double _t_out_timing_sd(void) {
	smol_loop_timing_t lt;
	smol_servo_loop_timing(&lt);
	return 1e-9 * (double)lt.u_time_sd_ns;
}

// core 0: the output advance in use: dyn_set t_adv_us, else the timing value
static float _t_adv(void) {
	return (_p.t_adv > 0.0f) ? _p.t_adv : (float)_t_out_timing();
}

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
float smol_motor_dyn_p_avail(void) {
	const uint32_t mv = smol_usb_pd_contract_mv();
	const uint32_t ma = smol_usb_pd_contract_ma();
	if ((mv == 0u) || (ma == 0u))
		return 0.0f;
	const float p = (1e-3f * (float)mv) * (1e-3f * (float)ma) - SMOL_MOTOR_DYN_BOARD_W;
	// a contract below the board power: no motor power (a small positive value keeps the limit on)
	return (p > 1e-3f) ? p : 1e-3f;
}

// true if a motor power p_w (W) is in the motor power limit of the PD contract, else an error message
static bool _pd_ok(float p_w, const char* what) {
	const float p = smol_motor_dyn_p_avail();
	if ((p > 0.0f) && (p_w > p)) {
		err_println("motor dyn: %s: motor power approx. %.2f W: more than the motor power limit %.2f W (PD contract %" PRIu32 " mV %" PRIu32 " mA, minus %.2f W board power)", what, p_w, p,
			smol_usb_pd_contract_mv(), smol_usb_pd_contract_ma(), SMOL_MOTOR_DYN_BOARD_W);
		return false;
	}
	return true;
}

// speed (rev/s, mech.) with the EMF at 75 % of the |u| limit (the speed loop needs the rest), at most 30 rev/s. Call after _prepare_common().
// It scales the test speeds to the motor: a BLDC with few pole pairs needs a higher mechanical speed than a stepper for the same EMF.
// |u| limit (V) at the VBUS vb: all 3 terminals in cc 25..1225 (DYN_CC_MIN..MAX), no margin.
// 3-phase: max - min of the phase voltages is sqrt(3) |u| <= (1225 - 25) / 1250 VBUS (0.55 VBUS). 2-phase: |u| <= sqrt(2) (625 - 25) / 1250 VBUS (0.68 VBUS).
static float _ulim_at(float vb) {
	if (_p.phases == 3u)
		return 0.57735027f * (DYN_CC_MAX - DYN_CC_MIN) / DYN_CC_FULL * vb;
	return 1.41421356f * (DYN_CC_ZERO - DYN_CC_MIN) / DYN_CC_FULL * vb;
}

static float _w_emf_u(float ulim) {
	const float w = 0.75f * ulim / ((float)_p.np * _p.psi * DYN_TWO_PI);
	return (w > 30.0f) ? 30.0f : w;
}

// EMF speed limit of the prepared test (_k.ulim from _prepare_common)
static float _w_emf(void) {
	return _w_emf_u(_k.ulim);
}

// EMF speed limit at the present VBUS, for the command checks (_k.ulim is 0 before the first test, or from an older VBUS)
static float _w_emf_now(void) {
	return _w_emf_u(_ulim_at(smol_adc_vbus()));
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
	_c.tmap = false;
	_c.l_id = 0.0f;
	_c.lq = false;
	float vb = smol_adc_vbus();
	if (!(vb > 5.0f)) {
		err_println("motor dyn: VBUS %.2f V too low", vb);
		return -1;
	}
	_p.vbus = vb;
	_k.three = (_p.phases == 3u);
	_k.det_h = (float)_p.det_h;
	_k.det_sub = ((_p.det_h % 2u) == 0u) && (_p.det_h >= 6u);
	_k.det_hs = (float)(_p.det_h / 2u);
	_k.cc_per_v = DYN_CC_FULL / vb;
	if (_k.three) {
		_k.ta = 0u;
		_k.tb = _p.seq ? 2u : 1u;
		_k.tc = _p.seq ? 1u : 2u;
		_k.ts = _k.tb;
		_k.kp = 1.5f;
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
	}
	_k.ulim = _ulim_at(vb);
	_k.abort_a = DYN_ABORT_RATED * 1.41421356f * smol_config_motor_i_rated(0.0f);
	if (_k.abort_a < DYN_ABORT_A)
		_k.abort_a = DYN_ABORT_A;
	if (_k.abort_a > 0.9f * SMOL_ISENSE_FAULT_A)
		_k.abort_a = 0.9f * SMOL_ISENSE_FAULT_A;
	const float wc = DYN_TWO_PI * _p.f_i;
	_k.kp_i = _p.l * wc;
	_k.ki_i = _p.r * wc * DYN_DT;
	_k.kt = (float)_kt_d((double)_p.psi);
	_k.t_cur = (float)_t_cur_timing();
	_k.t_out = _t_adv();
	if (_p.skew) {
		smol_servo_loop_skew_matrix(_k.three, _k.ta, _k.tb, _k.tc, _i_age_ns(), _k.ske);
		smol_servo_loop_skew_terms(_k.three, _k.ta, _k.tb, _k.tc, _k.ske_p);
	}
	else {
		_k.ske[0] = _k.ske[1] = _k.ske[2] = _k.ske[3] = 0.0f;
		memset(_k.ske_p, 0, sizeof(_k.ske_p));
	}
	// PWM ripple of the current samples: model L (2-phase: winding, 3-phase: per phase), VBUS
	{
		smol_edge_delay_t ed;
		smol_servo_edge_delay(&ed);
		smol_isense_rip_init(&_k.rip, _p.pwm_rip != 0u, _k.three, _k.ta, _k.tb, _k.tc, vb, _p.l, ed.mean_ns);
	}
	// sample-wise current filter (_kf_update)
	{
		_k.kf = (_p.kf != 0u);
		_k.kf_r_eq = (_p.kf == 2u) || (_p.kf == 4u);
		_k.kf_no_b = (_p.kf == 3u) || (_p.kf == 4u);
		smol_loop_timing_t lt;
		smol_servo_loop_timing(&lt);
		const double enc = _enc_age_s();
		for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
			// sample 0 is PWM / 4 before the mean time of the 2 samples of the terminal, sample 1 PWM / 4 after it
			_k.kf_adv[p][0] = (float)(enc - 1e-9 * (double)lt.i_age_ns[p] - (double)SMOL_ISENSE_SAMPLE_DT_S);
			_k.kf_adv[p][1] = (float)(enc - 1e-9 * (double)lt.i_age_ns[p] + (double)SMOL_ISENSE_SAMPLE_DT_S);
			_k.kf_dt[p][0] = _k.kf_adv[p][0] - _k.t_cur;
			_k.kf_dt[p][1] = _k.kf_adv[p][1] - _k.t_cur;
		}
		// terminal vectors: 3-phase, the inverse amplitude-invariant Clarke (A: (1, 0), B: (-1/2, sqrt 3 / 2), C: (-1/2, -sqrt 3 / 2)). 2-phase: ta i1, tc i2, ts -(i1 + i2).
		if (_k.three) {
			_k.kf_c[_k.ta][0] = 1.0f; _k.kf_c[_k.ta][1] = 0.0f;
			_k.kf_c[_k.tb][0] = -0.5f; _k.kf_c[_k.tb][1] = 0.86602540f;
			_k.kf_c[_k.tc][0] = -0.5f; _k.kf_c[_k.tc][1] = -0.86602540f;
		}
		else {
			_k.kf_c[_k.ta][0] = 1.0f; _k.kf_c[_k.ta][1] = 0.0f;
			_k.kf_c[_k.tc][0] = 0.0f; _k.kf_c[_k.tc][1] = 1.0f;
			_k.kf_c[_k.ts][0] = -1.0f; _k.kf_c[_k.ts][1] = -1.0f;
		}
		// random walk of i_d, i_q per loop: the largest change in one loop, |u| <= ulim
		const float di = _k.ulim * DYN_DT / _p.l;
		_k.kf_q = di * di;
		// lower limit of the sample variance: the ADC quantization noise, LSB^2 / 12 (LSB in A: ADC_REF_VOLTAGE / 4095 at the sense gain)
		const float lsb = ADC_REF_VOLTAGE / 4095.0f / (smol_drv_isense_gain() * ISENSE_R);
		_k.kf_r_min = lsb * lsb * (1.0f / 12.0f);
	}
	// current limit of the speed loop and the J pulses: i_max. The motor power limit of the PD contract applies in each loop (_i_lims).
	_k.i_run = _p.i_max;
	{
		const float p = smol_motor_dyn_p_avail();
		_k.p_h = (_p.r > 0.0f) ? 1.0f / (2.0f * _k.kp * _p.r) : 0.0f;
		_k.p_c4 = ((p > 0.0f) && (_k.p_h > 0.0f)) ? 2.0f * p / _k.p_h : 0.0f;
		if (mode == DYN_RUN) {
			if (_k.p_c4 > 0.0f)
				info_println("motor dyn: current limit %.3f A, motor power limit %.2f W (PD contract %" PRIu32 " mV %" PRIu32 " mA, minus %.2f W board power)", _k.i_run, p,
					smol_usb_pd_contract_mv(), smol_usb_pd_contract_ma(), SMOL_MOTOR_DYN_BOARD_W);
			else
				warn_println("motor dyn: current limit %.3f A, no motor power limit (%s)", _k.i_run, (p > 0.0f) ? "R not known" : "no PD contract current");
		}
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
	// the stage buffers: the shared calibration memory (zero after a change of the owner, the buffers of the earlier dyn stages stay)
	if (!smol_cal_mem_claim(SMOL_CAL_MEM_DYN))
		return -1;
	memset(&_d, 0, sizeof(_d));
	memset(&_c, 0, sizeof(_c));
	_c.mode = mode;
	return 0;
}

/**
 * Start J from the store (smol_motor_jstore): the ramps record, else the J pulses record, of the same motor model (np, phases). J / k_t is the measured value:
 * J scales with the k_t of the present psi_m. Only if J is not known (_p.j <= 0). Returns true if J is now set from the store.
 */
static bool _j_from_store(void) {
	if (_p.j > 0.0f)
		return false;
	static const smol_jstore_kind_t order[2] = {SMOL_JSTORE_RAMPS, SMOL_JSTORE_PULSES};
	for (int i = 0; i < 2; ++i) {
		const smol_jstore_rec_t* r = smol_motor_jstore_get(order[i]);
		if (!r)
			continue;
		if ((r->np != _p.np) || (r->phases != _p.phases) || !(r->kt > 0.0f) || !(r->j > 0.0f)) {
			info_println("motor dyn: stored %s result not used: motor model np %" PRIu32 ", %" PRIu32 "-phase (now np %" PRIu32 ", %" PRIu32 "-phase)",
				smol_motor_jstore_name(order[i]), r->np, r->phases, _p.np, _p.phases);
			continue;
		}
		const float kt = (float)_kt_d((double)_p.psi);
		const float sc = kt / r->kt;
		_p.j = r->j * sc;
		_p.j_sd = r->sd * sc;
		_res.j_kt = kt;
		_res.j_src = (order[i] == SMOL_JSTORE_RAMPS) ? J_SRC_ST_RAMPS : J_SRC_ST_PULSES;
		info_println("motor dyn: J start value %.2f g cm^2, sd %.2f g cm^2, from the stored %s result (J %.2f g cm^2 at k_t %.4f N m/A, now k_t %.4f N m/A, %" PRIu32 " results)",
			1e7 * (double)_p.j, 1e7 * (double)_p.j_sd, smol_motor_jstore_name(order[i]), 1e7 * (double)r->j, (double)r->kt, (double)kt, r->count);
		return true;
	}
	return false;
}

// the speed loop of the speed levels, the ramps and the coast need J (the gain J w_w / k_t, the acceleration feedforward). Without J: the stored J (start value).
static bool _need_j(const char* what) {
	if ((_p.j > 0.0f) || _j_from_store())
		return true;
	err_println("motor dyn: %s: J is not known: run id_jpulse (J pulses, in id_dyn) or dyn_set j_gcm2", what);
	return false;
}

// the speed loop needs the rotor frame: without theta0 the frame is wrong, and the loop can turn the rotor fast in the other direction
static bool _need_theta0(const char* what) {
	if (_res.theta0_valid)
		return true;
	err_println("motor dyn: %s: theta0 is not known: run %s first, or dyn_set theta0_deg", what,
		(smol_enc_type() == SMOL_ENC_QUAD) ? "enc_align (angle alignment, after each boot) or id_spin" : "id_spin (spin test)");
	return false;
}

// set psi_m; a measured J scales with k_t (J / k_t is the measured value: the model then predicts the same acceleration)
static void _set_psi(float psi) {
	_p.psi = psi;
	if (_res.j_kt > 0.0f) {
		const float kt = (float)_kt_d((double)psi);
		const float j0 = _p.j;
		const float sc = kt / _res.j_kt;
		_p.j *= sc;
		_p.j_sd *= sc;
		_res.j_kt = kt;
		if (_absf(_p.j - j0) > 1e-4f * j0)
			info_println("motor dyn: J %.4g -> %.4g kg m^2 (k_t %.4f N m/A from psi_m %.4f mWb)", (double)j0, (double)_p.j, (double)kt, 1e3 * (double)psi);
	}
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

static void _al_add(float t_s, float th0, float th1, float a0, float a1, int32_t win) {
	if (_c.al_nseg >= DYN_AL_SEG_MAX)
		return;
	const uint32_t k = _c.al_nseg;
	const uint32_t loops = (uint32_t)(t_s * DYN_FLOOP + 0.5f);
	_c.al_b[k] = ((k == 0u) ? 0u : _c.al_b[k - 1u]) + ((loops > 0u) ? loops : 1u);
	_c.al_th0[k] = th0;
	_c.al_th1[k] = th1;
	_c.al_a0[k] = a0;
	_c.al_a1[k] = a1;
	_c.al_win[k] = (int8_t)win;
	_c.al_nseg = k + 1u;
}

static int _prepare_align(float i_amp) {
	const float i_lim = smol_config_motor_i_rated(DYN_SPIN_I_MAX_DEF);
	if (!(i_amp > 0.0f))
		i_amp = DYN_AL_I_REL * i_lim;
	if ((i_amp < 0.05f) || (i_amp > i_lim)) {
		err_println("motor dyn: angle alignment %.3f A not possible (0.05..%.2f A%s)", i_amp, i_lim,
			(smol_config()->motor_i_rated_ma > 0) ? " (rated motor current)" : " (cfg_set motor_i_rated_ma not set)");
		return -1;
	}
	if (_prepare_common(DYN_ALIGN) != 0)
		return -1;
	_c.al_i = i_amp;
	_c.al_v = i_amp * _p.r;
	_c.al_meas = (uint32_t)(DYN_AL_MEAS_S * DYN_FLOOP + 0.5f);
	// N = 2 det_h + 1: all harmonics up to 2 det_h cancel (at least 5 holds: the bridge error harmonics 1..4 for det_h 0..1)
	uint32_t nh = 2u * _p.det_h + 1u;
	nh = (nh < 5u) ? 5u : nh;
	if (nh > DYN_AL_HOLDS_MAX) {
		warn_println("motor dyn: angle alignment: det_h %" PRIu32 " needs %" PRIu32 " holds, the limit is %u: the detent harmonic 2 det_h does not cancel", _p.det_h, nh, (unsigned)DYN_AL_HOLDS_MAX);
		nh = DYN_AL_HOLDS_MAX;
	}
	_c.al_nh = nh;
	const float d = 1.0f / (float)nh;
	for (uint32_t k = 0; k < nh; ++k)
		_c.al_th[k] = (float)k * d;
	// up pass: each hold from below (window 2 k)
	_al_add(DYN_AL_RAMP_S, -d, -d, 0.0f, 1.0f, -1);
	for (uint32_t k = 0; k < nh; ++k) {
		const float th = _c.al_th[k];
		_al_add(DYN_AL_MOVE_S, th - d, th, 1.0f, 1.0f, -1);
		_al_add(DYN_AL_SETTLE_S, th, th, 1.0f, 1.0f, -1);
		_al_add(DYN_AL_MEAS_S, th, th, 1.0f, 1.0f, (int32_t)(2u * k));
	}
	// one step past the last hold (1 rev el. = hold 0 again), then the down pass: each hold from above (window 2 k + 1)
	_al_add(DYN_AL_MOVE_S, _c.al_th[nh - 1u], 1.0f, 1.0f, 1.0f, -1);
	for (uint32_t j = nh; j-- > 0u;) {
		const float th = _c.al_th[j];
		_al_add(DYN_AL_MOVE_S, th + d, th, 1.0f, 1.0f, -1);
		_al_add(DYN_AL_SETTLE_S, th, th, 1.0f, 1.0f, -1);
		_al_add(DYN_AL_MEAS_S, th, th, 1.0f, 1.0f, (int32_t)(2u * j + 1u));
	}
	_al_add(DYN_AL_END_S, 0.0f, 0.0f, 1.0f, 0.0f, -1);
	if (_c.al_nseg != 6u * nh + 3u) {
		err_println("motor dyn: angle alignment: segment table error (%" PRIu32 " segments)", _c.al_nseg);
		return -1;
	}
	if (!_pd_ok(_k.kp * _c.al_v * i_amp, "angle alignment"))
		return -1;
	info_println("motor dyn: angle alignment, open loop %.3f A (%.3f V), %" PRIu32 " hold angles over one electrical period (%.2f deg el. apart), up and down, approx. %.1f s, %s, encoder %s",
		i_amp, _c.al_v, nh, 360.0 * (double)d, (float)_c.al_b[_c.al_nseg - 1u] / DYN_FLOOP, _motor_str(), smol_enc_name());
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

// torque map: the speed loop holds each speed of _seq.tq_w for _seq.tq_turns whole turns. Core 1 sums i_q and w per shaft angle bin (_tq_*),
// and the trace (_trc) records the first turn of each speed (box means in time). The result sets no parameters.
static int _prepare_tmap(void) {
	if (!_need_theta0("torque map") || !_need_j("torque map") || (_prepare_common(DYN_RUN) != 0))
		return -1;
	memset(_seg, 0, sizeof(_seg));
	memset(_acc, 0, sizeof(_acc));
	memset(_tq_n, 0, sizeof(_tq_n));
	memset(_tq_iq, 0, sizeof(_tq_iq));
	memset(_tq_iqn, 0, sizeof(_tq_iqn));
	memset(_tq_w, 0, sizeof(_tq_w));
	memset(_tq_nr, 0, sizeof(_tq_nr));
	memset(_tq_dr, 0, sizeof(_tq_dr));
	_d.tq_prev = false;
	// the angle advance of the current bins (loops): the rotor angle at the time of the current samples. id_tmap_adv sets it, < 0: the current frame advance _k.t_cur (the encoder age minus the current age).
	// Not t_adv: t_adv is the advance of the output frame (encoder age plus output time).
	_c.tq_adv = ((_seq.tq_adv_us >= 0.0f) ? 1e-6f * _seq.tq_adv_us : _k.t_cur) * DYN_FLOOP;
	_c.ramps = false;
	_c.id_ref = 0.0f;
	float w0 = 0.0f;
	for (uint32_t i = 0; i < _seq.tq_nw; ++i) {
		const float w = _seq.tq_w[i];
		float ramp = fabsf(w - w0);
		ramp = (ramp < 5.0f) ? 5.0f : ramp;
		const float acc = (float)_seq.tq_turns / fabsf(w);
		_add_level(w0, w, ramp, 0.5f, 1.2f * acc + 0.2f);
		_seg[_c.nseg - 1u].turns = _seq.tq_turns;
		w0 = w;
	}
	_add_level(w0, 0.0f, (fabsf(w0) > 5.0f) ? fabsf(w0) : 5.0f, 0.2f, 0.0f);
	for (uint32_t s = 0; s < DYN_TR_SEG; ++s) {
		_tr_cnt[s] = 0u;
		_tr_dec[s] = 0u;
		_tr_k0[s] = 0u;
		if ((s < _seq.tq_nw) && (_seg[s].acc1 > _seg[s].acc0)) {
			const uint32_t len = (uint32_t)(DYN_FLOOP / fabsf(_seg[s].w) + 0.5f);
			_tr_dec[s] = (len + DYN_TR_N - 1u) / DYN_TR_N;
			_tr_k0[s] = _seg[s].acc0;
		}
	}
	_tr_m = 0u;
	for (size_t c = 0; c < DYN_TR_CH - 1u; ++c)
		_tr_acc[c] = 0.0f;
	_c.trace = _seq.trace;
	_c.tmap = true;
	float total = 0.0f;
	for (uint32_t s = 0; s < _c.nseg; ++s)
		total += (float)_seg[s].loops / DYN_FLOOP;
	info_println("motor dyn: torque map: %" PRIu32 " speeds, %" PRIu32 " turns each, approx. %.1f s, %u angle bins (INL removed, angle advance %.1f us), speed loop %.0f Hz, J %.4g kg m^2",
		_seq.tq_nw, _seq.tq_turns, total, (unsigned)DYN_TQ_N, 1e6 * (double)_c.tq_adv / DYN_FLOOP, _p.f_w, _p.j);
	return 0;
}

/**
 * Speed levels. l_id > 0 (id_speed_l): each level is a pair of segments with i_d = +l_id and -l_id (no ramp between them).
 * The q-axis voltage difference gives the synchronous L at speed: u_q = R i_q + w_e (L i_d + psi), thus L = (du_q - R di_q) / (w_e di_d), first order free of the delay.
 * The delay fit then uses this L (notes/timing-review.md 5.3). The result sets no parameters.
 */
static int _prepare_speed(float l_id) {
	if (!_need_theta0("speed levels") || !_need_j("speed levels") || (_prepare_common(DYN_RUN) != 0))
		return -1;
	memset(_seg, 0, sizeof(_seg));
	memset(_acc, 0, sizeof(_acc));
	_c.ramps = false;
	_c.id_ref = _p.id_run;
	_c.l_id = l_id;
	if (_c.l_id > 0.0f)
		info_println("motor dyn: speed levels with L: level pairs at i_d %+.3f A and %+.3f A", _c.l_id, -_c.l_id);
	if (_c.id_ref != 0.0f)
		warn_println("motor dyn: speed levels with a constant i_d of %.3f A (test setting dyn_set id_run_ma): the results set no parameters", _c.id_ref);
	// levels: 0.5, 1, 1.5, 2.5 rev/s up to the EMF speed w_top (_w_emf), then 0.4, 0.6, 0.8, 1.0 w_top above 3 rev/s.
	// With the output range cc 25..1225 (smol_isense_sel.h), 20 V: 17HS16 (np 50) w_top approx. 7 rev/s (before, with cc 409..857: 2.4 rev/s), 42BLF01 (np 4) w_top 30 rev/s (the limit of _w_emf, before 16 rev/s). 8 levels: the low levels for the detent and the friction (friction: detent frequency <= DYN_DET_FMAX, detent fit: <= DYN_DET_FIT_FMAX), the high levels for psi_m and R.
	float lv[8];
	size_t nl = 0;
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
			if (_c.l_id > 0.0f) {
				_seg[_c.nseg - 1u].id_ref = _c.l_id;
				_add_level(w, w, ramp, 0.3f, 1.2f * acc);
				_seg[_c.nseg - 1u].turns = turns;
				_seg[_c.nseg - 1u].id_ref = -_c.l_id;
			}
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
	info_println("motor dyn: speed levels, %" PRIu32 " segments, approx. %.1f s, current loop %.0f Hz, speed loop %.0f Hz, i_max %.2f A, VBUS %.2f V, |u| limit %.2f V",
		_c.nseg, total, _p.f_i, _p.f_w, _k.i_run, _p.vbus, _k.ulim);
	return 0;
}

// speed band (rad/s) from the command (rev/s, both > 0) or the default: w_hi = def_hi of the EMF speed, w_lo = def_lo w_hi
static void _band(const float b[2], float def_hi, float def_lo, float* w_lo, float* w_hi) {
	if ((b[0] > 0.0f) && (b[1] > b[0])) {
		*w_lo = DYN_TWO_PI * b[0];
		*w_hi = DYN_TWO_PI * b[1];
	}
	else {
		*w_hi = DYN_TWO_PI * def_hi * _w_emf();
		*w_lo = def_lo * *w_hi;
	}
}

static int _prepare_ramps(void) {
	if (!_need_theta0("ramps") || !_need_j("ramps") || (_prepare_common(DYN_RUN) != 0))
		return -1;
	memset(_seg, 0, sizeof(_seg));
	memset(_acc, 0, sizeof(_acc));
	_c.ramps = true;
	const float f = DYN_FLOOP;
	// w_lo <-> w_hi, hold 40 ms. J from each ramp (the integral of the torque over the segment).
	// w_hi 0.8 of the EMF speed (_w_emf), w_lo = w_hi / 4. 17HS16: approx. 0.5 <-> 2.0 rev/s (at 2.5 rev/s the acceleration current plus the detent feedforward reach the voltage limit).
	// ramp: 500 rev/s^2 at w_hi 2 rev/s, in proportion to w_hi (the same ramp time, 3 ms), but the acceleration current at most 0.35 i_run (J start value)
	float w_lo, w_hi;
	_band(_seq.rp_band, 0.8f, 0.25f, &w_lo, &w_hi);
	// rev/s from here
	w_lo /= DYN_TWO_PI;
	w_hi /= DYN_TWO_PI;
	float ramp = 500.0f * w_hi / 2.0f;
	const float ramp_i = 0.35f * _k.i_run * _k.kt / (DYN_TWO_PI * _p.j);
	ramp = (ramp > ramp_i) ? ramp_i : ramp;
	if (_seq.rp_rate > 0.0f)
		ramp = (_seq.rp_rate > ramp_i) ? ramp_i : _seq.rp_rate;
	const uint32_t seg_loops = (uint32_t)(((w_hi - w_lo) / ramp + 0.04f) * f + 0.5f);
	for (int sgn = 1; sgn >= -1; sgn -= 2) {
		_add_level((sgn > 0) ? 0.0f : w_lo, (float)sgn * w_lo, 5.0f, 0.2f, 0.0f);
		for (uint32_t i = 0; i < DYN_RAMP_NPH; ++i) {
			// after the up ramp: a hold at w_hi (not used for J) that ends at the angle (i + 0.5) / DYN_RAMP_NPH turn (at most 1.2 turns): each cycle starts at an other angle.
			// The sum of a position torque harmonic m per turn over the cycles is then 0 (m not a multiple of DYN_RAMP_NPH). The J integrals of the ramps
			// keep their length (a long hold in the integral adds the friction model error times the hold time).
			_add_seg((float)sgn * w_hi, ramp, seg_loops, 0u, 0u, true);
			const uint32_t h0 = DYN_TAIL_LOOPS + 20u;
			_add_seg((float)sgn * w_hi, ramp, h0, 0u, 0u, false);
			dyn_seg_t* su = &_seg[_c.nseg - 1u];
			su->ph_on = true;
			su->ph_end = ((float)i + 0.5f) / (float)DYN_RAMP_NPH;
			su->loops_max = h0 + (uint32_t)(1.2f / w_hi * f);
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

/**
 * L_q ramps (id_speed_lq): up and down ramps over the same band (the band of the speed ramps), lq_reps pairs in each direction. The ramp current J alpha / k_t
 * changes the sign between the up and the down ramp, thus i_q changes at the same speeds. The d-axis equation u_d - R i_d = psi (eps0 w_e + c1 w_e^2) - w_e L_q i_q
 * then gives L_q and the delay term c1 separately (on the speed levels, i_q is the friction current, and w_e L_q i_q is even in w like the delay term: notes/timing-review.md 5.3).
 * Means over the middle half of each ramp (the same speeds up and down, no corner transient). Sets no parameters.
 */
static int _prepare_lq(void) {
	if (!_need_theta0("L_q ramps") || !_need_j("L_q ramps") || (_prepare_common(DYN_RUN) != 0))
		return -1;
	memset(_seg, 0, sizeof(_seg));
	memset(_acc, 0, sizeof(_acc));
	_c.lq = true;
	const float f = DYN_FLOOP;
	float w_lo, w_hi;
	_band(_seq.lq_band, 0.8f, 0.25f, &w_lo, &w_hi);
	w_lo /= DYN_TWO_PI;
	w_hi /= DYN_TWO_PI;
	float ramp = (w_hi - w_lo) / (1e-3f * _seq.lq_ms);
	const float ramp_i = 0.3f * _k.i_run * _k.kt / (DYN_TWO_PI * _p.j);
	ramp = (ramp > ramp_i) ? ramp_i : ramp;
	const uint32_t r = (uint32_t)((w_hi - w_lo) / ramp * f + 0.5f);
	// the middle half of each ramp: the up and the down ramps have the same speeds (and the corner transient is out)
	const uint32_t a0 = (uint32_t)(0.25f * (float)r + 0.5f);
	const uint32_t a1 = (uint32_t)(0.75f * (float)r + 0.5f);
	uint32_t reps = _seq.lq_reps;
	if (4u * reps + 4u > DYN_SEG_MAX)
		reps = (DYN_SEG_MAX - 4u) / 4u;
	for (int sgn = 1; sgn >= -1; sgn -= 2) {
		_add_level((sgn > 0) ? 0.0f : w_lo, (float)sgn * w_lo, 5.0f, 0.3f, 0.0f);
		for (uint32_t i = 0; i < reps; ++i) {
			_add_seg((float)sgn * w_hi, ramp, r, a0, a1, false);
			_seg[_c.nseg - 1u].lq = 1u;
			_add_seg((float)sgn * w_lo, ramp, r, a0, a1, false);
			_seg[_c.nseg - 1u].lq = 2u;
		}
	}
	_add_level(-w_lo, 0.0f, 5.0f, 0.2f, 0.0f);
	float total = 0.0f;
	for (uint32_t s = 0; s < _c.nseg; ++s)
		total += (float)_seg[s].loops / f;
	info_println("motor dyn: L_q ramps %.2f <-> %.2f rev/s at %.0f rev/s^2 (%.1f ms, ramp current %.1f mA), %" PRIu32 " pairs per direction, %" PRIu32 " segments, approx. %.1f s",
		w_lo, w_hi, ramp, 1e3f * (float)r / f, 1e3f * _p.j * DYN_TWO_PI * ramp / _k.kt, reps, _c.nseg, total);
	return 0;
}

static void _add_jp(float iq, int32_t end_dir, float thr, uint32_t loops, uint32_t type, int32_t dir) {
	if (_c.nseg >= DYN_SEG_MAX)
		return;
	_seg[_c.nseg] = (dyn_seg_t){.w = thr, .loops = loops, .iq_cmd = iq, .end_dir = end_dir, .jp_type = type, .jp_dir = dir};
	_c.nseg += 1u;
}

// J pulse fit: the harmonics per electrical period of the position terms: 1, det_h, 2 det_h (detent model error) and the torque ripple of the phase count
// (3-phase: 2, 3 and 9; 2-phase: 2, 4 and 8). Ascending, each once, at most DYN_JW_NH.
static void _jw_harm(void) {
	const uint32_t h = _p.det_h;
	const uint32_t r3[] = {2u, 3u, 9u}, r2[] = {2u, 4u, 8u};
	uint32_t c[8], n = 0;
	c[n++] = 1u;
	c[n++] = h;
	c[n++] = 2u * h;
	const uint32_t* r = (_p.phases == 3u) ? r3 : r2;
	const uint32_t nr = 3u;
	for (uint32_t i = 0; i < nr; ++i)
		c[n++] = r[i];
	_c.jw_nh = 0;
	for (uint32_t pass = 0; pass < n; ++pass) {
		// the smallest value above the last one
		uint32_t best = UINT32_MAX;
		const uint32_t last = (_c.jw_nh > 0u) ? _c.jw_h[_c.jw_nh - 1u] : 0u;
		for (uint32_t i = 0; i < n; ++i)
			if ((c[i] > last) && (c[i] < best))
				best = c[i];
		if ((best == UINT32_MAX) || (_c.jw_nh >= DYN_JW_NH))
			break;
		_c.jw_h[_c.jw_nh++] = best;
	}
	// plan for core 1: each harmonic as the sum of 2 harmonics before it (fewer operations than a rotation per harmonic step)
	for (uint32_t j = 0; j < _c.jw_nh; ++j) {
		_c.jw_pa[j] = 0xffu;
		_c.jw_pb[j] = 0xffu;
		for (uint32_t a = 0; (a < j) && (_c.jw_pa[j] == 0xffu); ++a)
			for (uint32_t b = 0; b <= a; ++b)
				if (_c.jw_h[a] + _c.jw_h[b] == _c.jw_h[j]) {
					_c.jw_pa[j] = (uint8_t)a;
					_c.jw_pb[j] = (uint8_t)b;
					break;
				}
	}
}

// J pulses: J from current pulses, without a speed loop (no J needed). Per direction: up to w_lo, then cycles up (i_up) to w_hi and down (i_dn) to w_lo, then stop and hold.
// The fit (_eval_jpulse) uses the friction model tau_c sgn(w) + B w: at each speed there are windows with acceleration and deceleration, thus J is separate from the friction.
// Try 0: i_up = 1.5 x the friction current of the spin test (only a start value), i_dn = 0 (the friction decelerates the rotor). The next tries use the measured friction.
static int _prepare_jpulse(void) {
	if (!_res.theta0_valid) {
		err_println("motor dyn: J pulses: theta0 is not known: run id_spin (spin test) first");
		return -1;
	}
	if (_prepare_common(DYN_RUN) != 0)
		return -1;
	memset(_seg, 0, sizeof(_seg));
	memset(&_tj, 0, sizeof(_tj));
	for (uint32_t s = 0; s < DYN_TR_SEG; ++s)
		_tr_cnt[s] = 0;
	_c.pulse = true;
	const float f = DYN_FLOOP;
	float w_lo, w_hi;
	_band(_seq.jp_band, DYN_JP_W_HI, DYN_JP_W_LO, &w_lo, &w_hi);
	float i_up = _seq.jp_i_up, i_dn = _seq.jp_i_dn;
	if (_seq.jp_try == 0u) {
		const float fr = (_res.spin_valid && (_res.spin_fric > 0.0f)) ? _res.spin_fric : 0.0f;
		i_up = (fr > 0.0f) ? 1.5f * fr : 0.2f * _k.i_run;
		i_dn = 0.0f;
		if (_seq.jp_i0[0] > 0.0f) {
			i_up = _seq.jp_i0[0];
			i_dn = _seq.jp_i0[1];
		}
		_seq.jp_cyc = DYN_JP_CYC;
	}
	const float i_max = DYN_JP_I_MAX * _k.i_run;
	i_up = (i_up > i_max) ? i_max : ((i_up < 0.02f) ? 0.02f : i_up);
	i_dn = (i_dn > 0.9f * i_up) ? 0.9f * i_up : ((i_dn < -i_up) ? -i_up : i_dn);
	_seq.jp_i_up = i_up;
	_seq.jp_i_dn = i_dn;
	_c.jp_w_abort = DYN_JP_W_ABORT * DYN_TWO_PI * _w_emf();
	_jw_harm();
	const uint32_t tmax = (uint32_t)(DYN_JP_MAX_S * f);
	for (int32_t d = 1; d >= -1; d -= 2) {
		const float df = (float)d;
		_add_jp(df * i_up, d, w_lo, tmax, 0u, d);
		for (uint32_t c = 0; c < _seq.jp_cyc; ++c) {
			_add_jp(df * i_up, d, w_hi, tmax, 1u, d);
			_add_jp(df * i_dn, -d, -w_lo, tmax, 2u, d);
		}
		_add_jp(-df * i_up, -d, 0.0f, tmax, 3u, d);
		_add_jp(0.0f, 0, 0.0f, (uint32_t)(DYN_JP_HOLD_S * f), 4u, d);
	}
	info_println("motor dyn: J pulses (try %" PRIu32 "): %.2f <-> %.2f rev/s, up %.1f mA, down %.1f mA, %" PRIu32 " cycles each direction, no speed loop, k_t %.4f N m/A", _seq.jp_try + 1u,
		w_lo / DYN_TWO_PI, w_hi / DYN_TWO_PI, 1e3f * i_up, 1e3f * i_dn, _seq.jp_cyc, _k.kt);
	return 0;
}

// coast-down: speed loop to w (rev/s, sign = direction), hold, then the bridge off. The angle of the coast gives tau_c and B without the current sense.
static int _prepare_coast(float w) {
	if (!_res.spin_valid)
		warn_println("motor dyn: coast: no detent from the spin test: the fit uses no detent torque");
	if (!_need_theta0("coast") || !_need_j("coast") || (_prepare_common(DYN_RUN) != 0))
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

// least squares y = sum c_j x_j (m <= 4 regressors, x[j][i]), with the sd of each c from the residual. Returns false if singular.
static bool _lsqn(const double* const* x, size_t m, const double* y, size_t n, double* c, double* sd, double* rms) {
	double a[4][5] = {{0}};
	for (size_t i = 0; i < n; ++i)
		for (size_t j = 0; j < m; ++j) {
			for (size_t k = 0; k < m; ++k)
				a[j][k] += x[j][i] * x[k][i];
			a[j][m] += x[j][i] * y[i];
		}
	// inverse of the normal matrix (Gauss-Jordan on [A | I]), then c = A^-1 b
	double inv[4][8] = {{0}};
	for (size_t j = 0; j < m; ++j) {
		for (size_t k = 0; k < m; ++k)
			inv[j][k] = a[j][k];
		inv[j][m + j] = 1.0;
	}
	for (size_t p = 0; p < m; ++p) {
		size_t best = p;
		for (size_t r = p + 1; r < m; ++r)
			if (fabs(inv[r][p]) > fabs(inv[best][p]))
				best = r;
		if (!(fabs(inv[best][p]) > 1e-300))
			return false;
		for (size_t k = 0; k < 2 * m; ++k) {
			const double t = inv[p][k];
			inv[p][k] = inv[best][k];
			inv[best][k] = t;
		}
		const double d = inv[p][p];
		for (size_t k = 0; k < 2 * m; ++k)
			inv[p][k] /= d;
		for (size_t r = 0; r < m; ++r) {
			if (r == p)
				continue;
			const double f = inv[r][p];
			for (size_t k = 0; k < 2 * m; ++k)
				inv[r][k] -= f * inv[p][k];
		}
	}
	for (size_t j = 0; j < m; ++j) {
		c[j] = 0.0;
		for (size_t k = 0; k < m; ++k)
			c[j] += inv[j][m + k] * a[k][m];
	}
	double ss = 0;
	for (size_t i = 0; i < n; ++i) {
		double e = y[i];
		for (size_t j = 0; j < m; ++j)
			e -= c[j] * x[j][i];
		ss += e * e;
	}
	*rms = (n > 0) ? sqrt(ss / (double)n) : 0.0;
	const double s2 = (n > m) ? ss / (double)(n - m) : 0.0;
	for (size_t j = 0; j < m; ++j)
		sd[j] = sqrt(fmax(inv[j][m + j], 0.0) * s2);
	return true;
}

/**
 * L_q ramps (id_speed_lq, _prepare_lq): segment means, then (u_d - R i_d) / psi = eps0 w_e + c1 w_e^2 - (L_q / psi) w_e i_q.
 * The up and the down ramps have the same speeds, but i_q differs by 2 J alpha / k_t: thus L_q and c1 (the delay, t_d = t_out - c1) separate. Sets no parameters.
 */
static bool _eval_lq(void) {
	const double np = (double)_p.np;
	const double r_fit = (double)_p.r;
	const double psi = (double)_p.psi;
	static double x1[DYN_SEG_MAX], x2[DYN_SEG_MAX], x3[DYN_SEG_MAX], x0[DYN_SEG_MAX], y[DYN_SEG_MAX], yl[DYN_SEG_MAX];
	size_t n = 0;
	double diq_sum = 0, wiq_up = 0, wiq_dn = 0;
	uint32_t n_up = 0, n_dn = 0;
	for (uint32_t s = 0; s < _c.nseg; ++s) {
		const dyn_seg_acc_t* a = &_acc[s];
		if ((_seg[s].lq == 0u) || (a->n < 50u))
			continue;
		if (a->sat * 100u > a->n) {
			warn_println("motor dyn: L_q ramps: segment %" PRIu32 ": %" PRIu32 " of %" PRIu32 " loops at the voltage limit, not used", s, a->sat, a->n);
			continue;
		}
		const double k = 1.0 / (double)a->n;
		const double we = np * (double)a->w * k;
		const double we2 = np * np * (double)a->w2 * k;
		const double weiq = np * (double)a->wiq * k;
		const double ud = (double)a->ud * k, id = (double)a->id * k, iq = (double)a->iq * k;
		x0[n] = 1.0;
		x1[n] = we;
		x2[n] = we2;
		x3[n] = -weiq / psi;
		y[n] = (ud - r_fit * id) / psi;
		yl[n] = y[n] + (double)_p.l * weiq / psi;
		if (_seg[s].lq == 1u) {
			diq_sum += (we >= 0.0) ? iq : -iq;
			wiq_up += fabs(weiq);
			n_up += 1u;
		}
		else {
			diq_sum -= (we >= 0.0) ? iq : -iq;
			wiq_dn += fabs(weiq);
			n_dn += 1u;
		}
		info_println("motor dyn: L_q ramps: seg %2" PRIu32 " %s w %+7.3f rev/s, i_q %+8.2f mA, u_d %+8.4f V, i_d %+7.2f mA", s, (_seg[s].lq == 1u) ? "up  " : "down", we / np / (2.0 * M_PI), 1e3 * iq, ud, 1e3 * id);
		n += 1;
	}
	if ((n < 8u) || (n_up == 0u) || (n_dn == 0u)) {
		err_println("motor dyn: L_q ramps: only %u ramps", (unsigned)n);
		return false;
	}
	info_println("motor dyn: L_q ramps: %u ramps, mean |i_q| up - down %+.1f mA (the ramp current times 2), mean |w_e i_q| up %.3f, down %.3f A rad/s", (unsigned)n, 1e3 * diq_sum / (0.5 * (double)(n_up + n_dn)), wiq_up / n_up, wiq_dn / n_dn);
	const double t_out = (double)_k.t_out;
	const double t_exp = _t_out_timing();
	const double t_exp_sd = _t_out_timing_sd();
	double c[4], sd[4], rms;
	// L_q free
	const double* xa[3] = {x1, x2, x3};
	if (_lsqn(xa, 3, y, n, c, sd, &rms))
		info_println("motor dyn: L_q ramps: L_q free: L_q %.4f mH (sd %.4f), delay t_d %.1f us (sd %.1f, t_d - timing %+.1f us, timing sd %.3f us), eps0 %.3f deg el., rms %.2f mV",
			1e3 * c[2], 1e3 * sd[2], 1e6 * (t_out - c[1]), 1e6 * sd[1], 1e6 * (t_out - c[1] - t_exp), 1e6 * t_exp_sd, c[0] * 180.0 / M_PI, 1e3 * rms * psi);
	// L_q free, with a constant (a d-axis voltage offset)
	const double* xb[4] = {x0, x1, x2, x3};
	if (_lsqn(xb, 4, y, n, c, sd, &rms))
		info_println("motor dyn: L_q ramps: L_q free and a constant: L_q %.4f mH (sd %.4f), t_d %.1f us (sd %.1f, t_d - timing %+.1f us, timing sd %.3f us), constant %.2f mV, rms %.2f mV",
			1e3 * c[3], 1e3 * sd[3], 1e6 * (t_out - c[2]), 1e6 * sd[2], 1e6 * (t_out - c[2] - t_exp), 1e6 * t_exp_sd, 1e3 * c[0] * psi, 1e3 * rms * psi);
	// L fixed (the model L, as in the speed-level fit)
	const double* xc[2] = {x1, x2};
	if (_lsqn(xc, 2, yl, n, c, sd, &rms))
		info_println("motor dyn: L_q ramps: model L %.4f mH fixed: t_d %.1f us (sd %.1f, t_d - timing %+.1f us, timing sd %.3f us), rms %.2f mV", 1e3 * (double)_p.l, 1e6 * (t_out - c[1]), 1e6 * sd[1], 1e6 * (t_out - c[1] - t_exp), 1e6 * t_exp_sd, 1e3 * rms * psi);
	// delay fixed at the timing value: L_q only (with eps0)
	static double yt[DYN_SEG_MAX];
	for (size_t i = 0; i < n; ++i)
		yt[i] = y[i] - (t_out - t_exp) * x2[i];
	const double* xd[2] = {x1, x3};
	if (_lsqn(xd, 2, yt, n, c, sd, &rms))
		info_println("motor dyn: L_q ramps: delay at the timing value: L_q %.4f mH (sd %.4f), rms %.2f mV. No parameters set", 1e3 * c[1], 1e3 * sd[1], 1e3 * rms * psi);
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
	// quadrature encoder (smol_enc_uses_inl false): an optical disc, no INL correction. The fit is only a diagnostic (printed below), the INL stays 0.
	const bool inl_used = smol_enc_uses_inl();
	float inl_fit[SMOL_INL_N];
	for (int i = 0; i < SMOL_INL_N; ++i) {
		inl_fit[i] = inl[i];
		if (!inl_used)
			inl[i] = 0.0f;
	}
	// pass 2: harmonics of the mean torque current (detent) on the angle without the INL
	const int dh = (int)_p.det_h;
	// the sub-harmonics dh / 2 and 3 dh / 2 only for an even dh >= 6 (dh 4: dh / 2 is the ripple harmonic 2)
	const bool dsub = ((dh % 2) == 0) && (dh >= 6);
	const int nh = dsub ? 6 : 4;
	const int harm_e[6] = {1, 2, dh, 2 * dh, dh / 2, 3 * dh / 2};
	double ha[6] = {0}, hb[6] = {0};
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
		for (int h = 0; h < nh; ++h) {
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
	_res.spin_fric = (float)fabs(i_fric);
	info_println("motor dyn: spin: theta0 %.2f deg el. (before %.2f), mean i_q forward %.2f mA, back %.2f mA: friction %.2f mA = %.3f mN m (k_t %.4f N m/A from psi %.2f mWb), offset %.2f mA",
		th0 * 180.0 / M_PI, 360.0 * (double)_p.theta0, 1e3 * iqm[0], 1e3 * iqm[1], 1e3 * i_fric, 1e3 * kt * i_fric, kt, 1e3 * (double)_p.psi, 0.5e3 * (iqm[0] + iqm[1]));
	for (int h = 0; h < nh; ++h) {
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
	info_println("motor dyn: spin: encoder INL 1/turn %.2f counts at %.1f deg, 2/turn %.2f counts at %.1f deg, 4/turn %.2f counts at %.1f deg (a sin(h phi + phase)), 3/turn (not used) %.2f counts%s",
		hypot(inl_fit[0], inl_fit[1]), atan2(inl_fit[0], inl_fit[1]) * 180.0 / M_PI, hypot(inl_fit[2], inl_fit[3]), atan2(inl_fit[2], inl_fit[3]) * 180.0 / M_PI,
		hypot(inl_fit[4], inl_fit[5]), atan2(inl_fit[4], inl_fit[5]) * 180.0 / M_PI, fabs(k_inl) * hypot(la[3], lb[3]),
		inl_used ? "" : " (fit only, not used: quadrature encoder, INL 0)");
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
		_res.dsub_a[h] = dsub ? (float)(2.0 * ha[h + 4] / nb) : 0.0f;
		_res.dsub_b[h] = dsub ? (float)(2.0 * hb[h + 4] / nb) : 0.0f;
	}
	_res.det_th0 = (float)th0;
	_res.det_h = _p.det_h;
	_res.spin_valid = true;
	_res.theta0_valid = true;
	info_println("motor dyn: spin: parameters set: theta0 %.2f deg el., INL. Detent (h %d, %d) kept for the coast fit", 360.0 * th0_rev, dh, 2 * dh);
	return true;
}

/**
 * Detent from the speed levels (core 0). For each level, over whole turns (angle weight dtheta = w dt):
 * a_h = 2 <c(phi) sin(h phi) w> / <w>, b_h = 2 <c(phi) cos(h phi) w> / <w>, c = i_q - J dw/dt / k_t: the torque current of the detent.
 * The friction and the mean of the J term are 0 over whole turns. The J term without dw/dt: the integral of dw/dt w sin(h phi) dt = -(h np / 2) integral of w^3 cos(h phi) dt.
 * Sets _res.det_a, _res.det_b (J from _p.j) if no test i_d, and a spin result (det_th0) exists. With det_sub also _res.dsub_a, _res.dsub_b (h / 2, 3h / 2).
 * The speed levels have the current in q (as the FOC servo). The spin test has 1 A, mostly in d: on board 2 its h 3 does not agree with the FOC servo (notes/stage2-lqg-plan.md 1.30).
 * Also prints the fit with J free (harmonic h only).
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
		if (f <= DYN_DET_FIT_FMAX)
			sidx[n++] = sidx_all[i];
	}
	if (n < 2u) {
		info_println("motor dyn: speed: detent: %u levels with a detent frequency <= %.0f Hz: the detent from the spin test stays", (unsigned)n, (double)DYN_DET_FIT_FMAX);
		return false;
	}
	static double ar[DYN_SEG_MAX][2], br[DYN_SEG_MAX][2], xa[DYN_SEG_MAX][2], xb[DYN_SEG_MAX][2];
	double am[2] = {0, 0}, bm[2] = {0, 0};
	// sub-harmonics h / 2 and 3h / 2 (only with det_sub): means and the sums of the squares (no per-level arrays)
	double as[2] = {0, 0}, bs[2] = {0, 0}, ss[2] = {0, 0};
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
			if (_k.det_sub) {
				const double ks = (double)_k.det_hs * (double)(2 * h + 1);
				const double av = 2.0 * (double)a->hs[h + 2] / sw + j * 2.0 * ks * np / (2.0 * kt) * (double)a->w3c[h + 2] / sw;
				const double bv = 2.0 * (double)a->hc[h + 2] / sw - j * 2.0 * ks * np / (2.0 * kt) * (double)a->w3s[h + 2] / sw;
				as[h] += av;
				bs[h] += bv;
				ss[h] += av * av + bv * bv;
			}
		}
	}
	for (int h = 0; h < 2; ++h) {
		am[h] /= (double)n;
		bm[h] /= (double)n;
		as[h] /= (double)n;
		bs[h] /= (double)n;
		ss[h] = sqrt(fmax(ss[h] / (double)n - as[h] * as[h] - bs[h] * bs[h], 0.0));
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
	info_println("motor dyn: speed: detent mean: h %u %.2f mA, phase %+.1f deg, sd of the levels %.2f mA; h %u %.2f mA, phase %+.1f deg. Spin test: h %u %.2f mA, phase %+.1f deg",
		(unsigned)_p.det_h, 1e3 * hypot(am[0], bm[0]), atan2(bm[0], am[0]) * 180.0 / M_PI, 1e3 * sd, 2u * (unsigned)_p.det_h, 1e3 * hypot(am[1], bm[1]), atan2(bm[1], am[1]) * 180.0 / M_PI,
		(unsigned)_p.det_h, 1e3 * hypot(a0, b0), atan2(b0, a0) * 180.0 / M_PI);
	if (_k.det_sub) {
		const double hs = (double)_k.det_hs;
		info_println("motor dyn: speed: detent sub-harmonics mean: h %.0f %.2f mA, phase %+.1f deg, sd of the levels %.2f mA; h %.0f %.2f mA, phase %+.1f deg, sd %.2f mA. Spin test: h %.0f %.2f mA, phase %+.1f deg; h %.0f %.2f mA, phase %+.1f deg",
			hs, 1e3 * hypot(as[0], bs[0]), atan2(bs[0], as[0]) * 180.0 / M_PI, 1e3 * ss[0], 3.0 * hs, 1e3 * hypot(as[1], bs[1]), atan2(bs[1], as[1]) * 180.0 / M_PI, 1e3 * ss[1],
			hs, 1e3 * hypot((double)_res.dsub_a[0], (double)_res.dsub_b[0]), atan2((double)_res.dsub_b[0], (double)_res.dsub_a[0]) * 180.0 / M_PI,
			3.0 * hs, 1e3 * hypot((double)_res.dsub_a[1], (double)_res.dsub_b[1]), atan2((double)_res.dsub_b[1], (double)_res.dsub_a[1]) * 180.0 / M_PI);
	}
	// only the plain speed levels set the detent: not at a test i_d, not the level pairs at +-i_d (speed levels with L)
	if ((_c.id_ref != 0.0f) || (_c.l_id > 0.0f))
		return false;
	if (sd > DYN_DET_SD_MAX * hypot(am[0], bm[0])) {
		warn_println("motor dyn: speed: detent: the levels do not agree (sd more than %.0f %% of the amplitude): the detent from the spin test stays", 100.0 * DYN_DET_SD_MAX);
		return false;
	}
	for (int h = 0; h < 2; ++h) {
		_res.det_a[h] = (float)am[h];
		_res.det_b[h] = (float)bm[h];
		_res.dsub_a[h] = _k.det_sub ? (float)as[h] : 0.0f;
		_res.dsub_b[h] = _k.det_sub ? (float)bs[h] : 0.0f;
	}
	return true;
}

// torque map: per speed the mean i_q, and the angle profile of i_q without the mean: rms, peak to peak (mA). The data: dyn_tmap_dump.
static bool _eval_tmap(void) {
	const double kt = _kt_d((double)_p.psi);
	for (uint32_t s = 0; (s < _seq.tq_nw) && (s < DYN_TR_SEG); ++s) {
		double n = 0, siq = 0, sw = 0, nw = 0;
		uint32_t nb = 0;
		for (uint32_t b = 0; b < DYN_TQ_N; ++b) {
			if (_tq_n[s][b] == 0u)
				continue;
			nb += 1u;
			n += (double)_tq_n[s][b];
			siq += (double)_tq_iq[s][b];
			sw += (double)_tq_w[s][b];
			nw += (double)_tq_nr[s][b];
		}
		if (nb == 0u) {
			warn_println("motor dyn: torque map: speed %.2f rev/s: no samples", (double)_seq.tq_w[s]);
			continue;
		}
		// mean of the bin means (each bin has the same weight), rms and peak to peak of the bin means
		double mb = 0;
		for (uint32_t b = 0; b < DYN_TQ_N; ++b)
			if (_tq_n[s][b] > 0u)
				mb += (double)_tq_iq[s][b] / (double)_tq_n[s][b];
		mb /= (double)nb;
		double ss = 0, lo = 1e9, hi = -1e9;
		for (uint32_t b = 0; b < DYN_TQ_N; ++b) {
			if (_tq_n[s][b] == 0u)
				continue;
			const double d = (double)_tq_iq[s][b] / (double)_tq_n[s][b] - mb;
			ss += d * d;
			lo = fmin(lo, d);
			hi = fmax(hi, d);
		}
		info_println("motor dyn: torque map: speed %+.2f rev/s (mean %+.3f): mean i_q %+.2f mA (%+.3f mN m), angle profile rms %.2f mA, peak to peak %.2f mA, %" PRIu32 " of %u bins, %.0f samples",
			(double)_seq.tq_w[s], (nw > 0.0) ? sw / nw / DYN_TWO_PI : 0.0, 1e3 * siq / n, 1e3 * kt * siq / n, 1e3 * sqrt(ss / (double)nb), 1e3 * (hi - lo), nb, (unsigned)DYN_TQ_N, n);
	}
	info_println("motor dyn: torque map: dyn_tmap_dump prints the angle bins%s", _c.trace ? ", dyn_speed_dump the first turn of each speed" : " (no trace: id_trace 1 records it)");
	return true;
}

static bool _eval_speed(void) {
	const double np = (double)_p.np;
	// R_eff (with R_dt)
	const double r_fit = (double)_p.r;
	// static: the core 0 stack is 4 KB (PICO_STACK_SIZE), an overflow goes into the core 1 stack
	static double we[DYN_SEG_MAX], wm[DYN_SEG_MAX], ud[DYN_SEG_MAX], uq[DYN_SEG_MAX], id[DYN_SEG_MAX], iq[DYN_SEG_MAX];
	// means of w_e i_q, w_e i_d (rad/s A), and the friction current <w i_q> / <w> (A)
	static double weiq[DYN_SEG_MAX], weid[DYN_SEG_MAX], iqf[DYN_SEG_MAX];
	// segment index of each used level, and its d-axis current reference (A)
	static uint32_t sidx[DYN_SEG_MAX];
	static double idr[DYN_SEG_MAX];
	size_t n = 0;
	info_println("motor dyn: speed: seg  w rev/s  u_d V  u_q V  i_d mA  i_q mA  sat (%" PRIu32 " loops at the voltage limit in all). Means over whole turns, i_q with the detent part. Friction current: <w i_q> / <w> if the detent frequency is <= %.0f Hz, else the mean of i_q - detent feedforward", _d.sat, (double)DYN_DET_FMAX);
	for (uint32_t s = 0; s < _c.nseg; ++s) {
		const dyn_seg_acc_t* a = &_acc[s];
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
		idr[n] = (double)_seg[s].id_ref;
		we[n] = np * wm[n];
		ud[n] = a->ud * k;
		uq[n] = a->uq * k;
		id[n] = a->id * k;
		iq[n] = a->iq * k;
		info_println("motor dyn: speed: %2" PRIu32 " %+7.3f %+7.4f %+7.4f %+8.2f %+8.2f %4" PRIu32 "  friction current %+8.2f mA", s, wm[n] / (2.0 * M_PI), ud[n], uq[n], 1e3 * id[n], 1e3 * iq[n], a->sat, 1e3 * iqf[n]);
		n += 1;
	}
	if (n < 4) {
		err_println("motor dyn: speed: only %u levels", (unsigned)n);
		return false;
	}
	// speed levels with L: L from the level pairs (+i_d, -i_d at the same speed): u_q = R i_q + w_e (L i_d + psi), thus L = (du_q - R di_q) / (w_e di_d). Least squares over the pairs.
	double l_fit = (double)_p.l;
	bool l_meas = false;
	if (_c.l_id > 0.0f) {
		double sxy = 0, sxx = 0;
		uint32_t np_l = 0;
		for (size_t i = 0; i + 1 < n; ++i) {
			if ((sidx[i + 1] != sidx[i] + 1u) || !(idr[i] > 0.0) || !(idr[i + 1] < 0.0) || (fabs(wm[i + 1] - wm[i]) > 0.02 * fabs(wm[i]) + 0.05))
				continue;
			const double x = 0.5 * (we[i] + we[i + 1]) * (id[i] - id[i + 1]);
			const double y = (uq[i] - uq[i + 1]) - r_fit * (iq[i] - iq[i + 1]);
			info_println("motor dyn: speed: L pair seg %" PRIu32 "/%" PRIu32 ": w %+.3f rev/s, di_d %.1f mA, du_q %.2f mV, R di_q %.2f mV: L %.4f mH",
				sidx[i], sidx[i + 1], 0.5 * (wm[i] + wm[i + 1]) / (2.0 * M_PI), 1e3 * (id[i] - id[i + 1]), 1e3 * (uq[i] - uq[i + 1]), 1e3 * r_fit * (iq[i] - iq[i + 1]), 1e3 * y / x);
			sxy += x * y;
			sxx += x * x;
			np_l += 1u;
		}
		if ((np_l >= 2u) && (sxx > 0.0)) {
			l_fit = sxy / sxx;
			l_meas = true;
			info_println("motor dyn: speed: L at speed %.4f mH from %" PRIu32 " level pairs (model L %.4f mH, not changed: dyn_set l_mh to use it). The fits below use this L", 1e3 * l_fit, np_l, 1e3 * (double)_p.l);
		}
		else
			warn_println("motor dyn: speed: only %" PRIu32 " level pairs: no L at speed, the fits use the model L", np_l);
	}
	static double yq[DYN_SEG_MAX], yd[DYN_SEG_MAX], x2[DYN_SEG_MAX], sg[DYN_SEG_MAX];
	for (size_t i = 0; i < n; ++i) {
		// the time means of the products (the speed ripple is large on a motor with a large detent)
		yq[i] = uq[i] - l_fit * weid[i];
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
	// d axis (output frame): u_d - R i_d + w_e L i_q = psi w_e eps, eps = eps0 + w_e (t_out - t_d). t_out: the output advance of the test (_k.t_out).
	// The L error adds w_e (L_model - L) i_q. i_q has the sign of w (friction), thus this term is even in w like the delay term, and the fit cannot separate them (notes/timing-review.md 5.3).
	// Thus t_d sets no parameter: the output advance comes from the loop timing (_t_out_timing). The print gives the L sensitivity of t_d and the L that gives the timing value.
	const double t_out = (double)_k.t_out;
	const double t_exp = _t_out_timing();
	static double yl[DYN_SEG_MAX];
	for (size_t i = 0; i < n; ++i) {
		yd[i] = (ud[i] - r_fit * id[i] + l_fit * weiq[i]) / psi;
		yl[i] = weiq[i] / psi;
	}
	double eps0 = 0, c1 = 0, rmsd = 0;
	const bool okd = _lsq2(we, x2, yd, n, &eps0, &c1, &rmsd);
	const double t_d = t_out - c1;
	// dt_d / dL = -g: g is the w_e^2 coefficient of the fit of w_e i_q / psi
	double g0 = 0, g = 0, rmsg = 0;
	const bool okg = _lsq2(we, x2, yl, n, &g0, &g, &rmsg);
	info_println("motor dyn: speed: frame error eps0 %.3f deg el., speed term %.2f us: delay t_d %.1f us (output advance %.1f us, timing %.1f us, current advance %.1f us), rms %.2f mV%s",
		eps0 * 180.0 / M_PI, 1e6 * c1, 1e6 * t_d, 1e6 * t_out, 1e6 * t_exp, 1e6 * (double)_k.t_cur, 1e3 * rmsd * psi, okd ? "" : " (singular)");
	if (okd && okg && (fabs(g) > 1e-9))
		info_println("motor dyn: speed: t_d - timing %+.1f us (timing sd %.3f us). L sensitivity of t_d %.1f us/mH (%s L %.3f mH): t_d = timing at L %.3f mH. t_d sets no parameter",
			1e6 * (t_d - t_exp), 1e6 * _t_out_timing_sd(), -1e3 * g, l_meas ? "measured" : "model", 1e3 * l_fit, 1e3 * (l_fit + (t_d - t_exp) / g));
	// Iron-loss term (notes/timing-review.md 11.3, 11.4): with the iron-loss resistance in parallel with the magnetizing branch, the loss current i_fe (in phase with the EMF) does not flow through L,
	// thus u_d - R i_d + w_e L i_q = psi w_e eps + w_e L i_fe. The hysteresis part of i_fe has the sign of w and a constant size: the term a |w_e|, a = L i_fe / psi = sin delta,
	// delta the lag of the PM flux in the stator iron. The eddy part of i_fe is proportional to w_e: L / R_fe adds to c1 like a delay, and this fit cannot separate it.
	// The a and c1 terms separate only if the levels cover a speed ratio of approx. 5 or more. Sets no parameter.
	{
		static double wa[DYN_SEG_MAX];
		double w_lo = INFINITY, w_hi = 0.0;
		for (size_t i = 0; i < n; ++i) {
			wa[i] = fabs(we[i]);
			w_lo = fmin(w_lo, wa[i]);
			w_hi = fmax(w_hi, wa[i]);
		}
		const double* xf[3] = {we, wa, x2};
		double c[4], sd[4], rmsf = 0;
		if ((n < 4u) || !(w_lo > 0.0) || (w_hi < 5.0 * w_lo))
			info_println("motor dyn: speed: no iron-loss fit: %u levels, speed ratio %.1f (5 or more needed)", (unsigned)n, (w_lo > 0.0) ? w_hi / w_lo : 0.0);
		else if (!_lsqn(xf, 3, yd, n, c, sd, &rmsf))
			info_println("motor dyn: speed: iron-loss fit singular");
		else
			info_println("motor dyn: speed: with the iron-loss term a |w_e|: t_d %.1f us (sd %.1f, t_d - timing %+.1f us), iron-loss current a psi / L %.1f mA (sd %.1f, %s L %.3f mH), flux lag %.2f deg el., eps0 %.3f deg el., rms %.2f mV (without the term %.2f mV). Sets no parameter",
				1e6 * (t_out - c[2]), 1e6 * sd[2], 1e6 * (t_out - c[2] - t_exp), 1e3 * c[1] * psi / l_fit, 1e3 * sd[1] * psi / l_fit, l_meas ? "measured" : "model", 1e3 * l_fit,
				asin(fmax(-1.0, fmin(1.0, c[1]))) * 180.0 / M_PI, c[0] * 180.0 / M_PI, 1e3 * rmsf * psi, 1e3 * rmsd * psi);
	}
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
	else if (_c.l_id > 0.0f) {
		info_println("motor dyn: speed: speed levels with L: no parameters set");
	}
	else {
		_set_psi((float)psi);
		if (okd) {
			double th = (double)_p.theta0 + eps0 / (2.0 * M_PI);
			th -= floor(th);
			_p.theta0 = (float)th;
		}
		if (okf) {
			_p.tau_ci = (float)tau_c;
			_p.b_i = (float)b;
		}
		if (det_ok)
			info_println("motor dyn: speed: parameters set: detent from the speed levels (the feedforward of the next tests, the coast fit and the FOC servo)");
		_res.psi_valid = true;
		info_println("motor dyn: speed: parameters set: psi_m %.4f mWb, theta0 %.2f deg el., current friction tau_ci %.3f mN m, B_i %.4f mN m s (output advance %.1f us, not changed)",
			1e3 * _p.psi, 360.0 * _p.theta0, 1e3 * _p.tau_ci, 1e3 * _p.b_i, 1e6 * (double)_t_adv());
	}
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

// J pulse fit: the mean speed (rad/s) of window a, from the encoder readings at the starts of a and a + 1. false: a reading is not valid.
static bool _jw_speed(uint32_t a, double* w) {
	// the two halves of the store (forward, back) are not consecutive in time
	if ((a + 1u >= DYN_JW_N) || (a + 1u == DYN_JW_N / 2u))
		return false;
	const dyn_jw_t* x = &_jw[a];
	const dyn_jw_t* y = &_jw[a + 1u];
	if (!(x->flags & DYN_JW_VALID) || !(y->flags & DYN_JW_VALID) || ((x->flags ^ y->flags) & DYN_JW_NEG))
		return false;
	const double d = (double)(y->ang - x->ang) - (_inl_d(y->raw) - _inl_d(x->raw));
	const double n = (double)DYN_JW_LOOPS + (double)y->k - (double)x->k;
	*w = d * 2.0 * M_PI / (double)DYN_CPT / (n * (double)DYN_DT);
	return true;
}

// J pulse fit: one row for the windows (a, a + 1). Terms: J (split: J forward at 0, J back at DYN_JW_P - 1), friction tau_c sgn(w) + B w, DYN_JW_NPOS per electrical period, 2 per turn.
// y = k_t integral of i_q. false: the row is not usable (not in the cycles, other directions, a reading not valid, the speed out of the band).
static bool _jw_row(uint32_t a, double kt, double w_lo, double w_hi, bool split, double* x, double* y) {
	const dyn_jw_t* p = &_jw[a];
	const dyn_jw_t* q = &_jw[a + 1u];
	if (!(p->flags & DYN_JW_CYC) || !(q->flags & DYN_JW_CYC) || ((p->flags ^ q->flags) & DYN_JW_NEG))
		return false;
	double wa, wb;
	if (!_jw_speed(a, &wa) || !_jw_speed(a + 1u, &wb))
		return false;
	const bool neg = (p->flags & DYN_JW_NEG) != 0u;
	const double sg = neg ? -1.0 : 1.0;
	if ((sg * wa < 0.5 * w_lo) || (sg * wb < 0.5 * w_lo))
		return false;
	const double dt = (double)DYN_DT, tw = (double)DYN_JW_LOOPS * dt;
	for (uint32_t r = 0; r < DYN_JW_P; ++r)
		x[r] = 0.0;
	const uint32_t jc = (split && neg) ? (DYN_JW_P - 1u) : 0u;
	x[jc] = wb - wa;
	(void)w_hi;
	// friction: tau_c sgn(w) + B w, w the mean of the two window speeds
	x[1] = sg * tw;
	x[2] = 0.5 * tw * (wa + wb);
	const uint32_t d0 = 1u + DYN_JW_NF;
	for (uint32_t h = 0; h < DYN_JW_NPOS; ++h)
		x[d0 + h] = ((double)p->det[h][0] + (double)q->det[h][1]) * dt;
	for (uint32_t h = 0; h < 2u; ++h)
		x[d0 + DYN_JW_NPOS + h] = ((double)p->rev[h][0] + (double)q->rev[h][1]) * dt;
	*y = kt * ((double)p->i[0] + (double)q->i[1]) * dt;
	return true;
}

/**
 * J pulse fit result: J (split: forward, back), friction tau_c (N m) and B (N m s), rms of the residual (A), number of rows.
 * sd_ols: sd from the residuals as independent rows (for comparison). sd: HAC sd (correlated residuals, see DYN_JW_HAC_L) of the J terms, with sd_v (the part from the sd of the encoder noise variance).
 * corr: the encoder noise part of sum (dw^2) of the J terms (the bias correction). used[r]: the term had data (a term without data is not in the fit).
 */
typedef struct {
	double c[DYN_JW_P];
	double sd_ols[DYN_JW_P];
	double sd[DYN_JW_P];
	double sd_v[DYN_JW_P];
	double corr[DYN_JW_P];
	bool used[DYN_JW_P];
	double rms_a;
	size_t n;
} dyn_jw_fit_t;

/**
 * J pulse noise model: the encoder noise at rest (_d.jn_*). v: variance of the second difference over DYN_JW_LOOPS loops (counts^2, at least DYN_JN_QMIN),
 * sd: sd of v from the scatter of the blocks, nb: number of blocks with at least half the block length, n: number of samples. false: fewer than 2 blocks.
 */
static double _jn_qmin(void) {
	const double q = (double)smol_enc_step_counts();
	return DYN_JN_QMIN * q * q;
}

static bool _jn_noise(double* v, double* sd, uint32_t* nb, uint32_t* n) {
	double s = 0.0, q = 0.0;
	uint64_t st = 0;
	uint32_t ct = 0, k = 0;
	for (uint32_t b = 0; b < DYN_JN_NBLK; ++b) {
		if (_d.jn_cnt[b] < DYN_JN_BLK / 2u)
			continue;
		const double m = (double)_d.jn_s2[b] / (double)_d.jn_cnt[b];
		s += m;
		q += m * m;
		st += (uint64_t)_d.jn_s2[b];
		ct += _d.jn_cnt[b];
		k += 1u;
	}
	*nb = k;
	*n = ct;
	if (k < 2u) {
		*v = _jn_qmin();
		*sd = _jn_qmin();
		return false;
	}
	const double mb = s / (double)k;
	const double vb = fmax(0.0, (q - (double)k * mb * mb) / (double)(k - 1u));
	*v = fmax((double)st / (double)ct, _jn_qmin());
	*sd = sqrt(vb / (double)k);
	return true;
}

/**
 * Least squares over all rows (core 0), with the encoder noise in the speed change (errors in the variables). Gauss-Jordan on the normal equations, the terms without data are removed.
 * v_dw: variance of the noise of dw of one row ((rad/s)^2), sd_vdw its sd. The noise of dw makes sum (dw^2) too large and J too small by the part n v_dw / sum (dw^2).
 * The fit removes this part from the normal matrix (bias-compensated least squares). The noise of dw is not correlated with the noise of the mean speed (the friction terms) of the row.
 * sd of J: sandwich M^-1 S M^-1 with the score g = x e + v_dw c_J (J column of the row), S with Bartlett weights over DYN_JW_HAC_L rows (the rows share windows and readings,
 * and a position torque that is not in the fit makes the residuals correlated), plus the part of sd_vdw. false: too few rows, a singular fit, or no positive dw^2 after the correction.
 */
static bool _jw_fit(uint32_t nw, double kt, double w_lo, double w_hi, bool split, double v_dw, double sd_vdw, dyn_jw_fit_t* r) {
	static double m[DYN_JW_P][2u * DYN_JW_P];
	double v[DYN_JW_P] = {0}, x[DYN_JW_P], y;
	const uint32_t np = split ? DYN_JW_P : (DYN_JW_P - 1u);
	const uint32_t jb = split ? (DYN_JW_P - 1u) : 0u;
	memset(m, 0, sizeof(m));
	memset(r, 0, sizeof(*r));
	size_t n = 0, nj[2] = {0, 0};
	for (uint32_t a = 0; a + 2u < nw; ++a) {
		if (!_jw_row(a, kt, w_lo, w_hi, split, x, &y))
			continue;
		for (uint32_t i = 0; i < np; ++i) {
			v[i] += x[i] * y;
			for (uint32_t k = 0; k < np; ++k)
				m[i][k] += x[i] * x[k];
		}
		nj[(_jw[a].flags & DYN_JW_NEG) ? 1 : 0] += 1u;
		n += 1u;
	}
	if (n < 4u * np)
		return false;
	// rows per J column: unsplit all rows in column 0, split forward in 0, back in DYN_JW_P - 1
	const double nc0 = split ? (double)nj[0] : (double)n, nc1 = split ? (double)nj[1] : 0.0;
	if (m[0][0] > 0.0)
		r->corr[0] = nc0 * v_dw / m[0][0];
	if (split && (m[jb][jb] > 0.0))
		r->corr[jb] = nc1 * v_dw / m[jb][jb];
	m[0][0] -= nc0 * v_dw;
	if (split)
		m[jb][jb] -= nc1 * v_dw;
	if ((m[0][0] <= 0.0) || (m[jb][jb] <= 0.0))
		return false;
	// a term without data: its row and column zero, the coefficient 0
	double dmax = 0.0;
	for (uint32_t i = 0; i < np; ++i)
		dmax = fmax(dmax, m[i][i]);
	uint32_t nu = 0;
	for (uint32_t i = 0; i < np; ++i) {
		r->used[i] = (m[i][i] > 1e-12 * dmax);
		if (!r->used[i]) {
			for (uint32_t k = 0; k < np; ++k) {
				m[i][k] = 0.0;
				m[k][i] = 0.0;
			}
			m[i][i] = 1.0;
			v[i] = 0.0;
		}
		else
			nu += 1u;
	}
	if (!r->used[0] || (split && !r->used[jb]))
		return false;
	// scale (equilibration), then the inverse
	double sc[DYN_JW_P];
	for (uint32_t i = 0; i < np; ++i)
		sc[i] = 1.0 / sqrt(m[i][i]);
	for (uint32_t i = 0; i < np; ++i) {
		for (uint32_t k = 0; k < np; ++k) {
			m[i][k] *= sc[i] * sc[k];
			m[i][np + k] = (i == k) ? 1.0 : 0.0;
		}
	}
	for (uint32_t c = 0; c < np; ++c) {
		uint32_t pr = c;
		for (uint32_t i = c + 1u; i < np; ++i)
			if (fabs(m[i][c]) > fabs(m[pr][c]))
				pr = i;
		if (fabs(m[pr][c]) < 1e-12)
			return false;
		if (pr != c)
			for (uint32_t k = 0; k < 2u * np; ++k) {
				const double t = m[c][k];
				m[c][k] = m[pr][k];
				m[pr][k] = t;
			}
		const double pv = m[c][c];
		for (uint32_t k = 0; k < 2u * np; ++k)
			m[c][k] /= pv;
		for (uint32_t i = 0; i < np; ++i) {
			if ((i == c) || (m[i][c] == 0.0))
				continue;
			const double f = m[i][c];
			for (uint32_t k = 0; k < 2u * np; ++k)
				m[i][k] -= f * m[c][k];
		}
	}
	// inverse M^-1 = S M'^-1 S (in place of M'^-1), coefficients c = M^-1 v
	for (uint32_t i = 0; i < np; ++i)
		for (uint32_t k = 0; k < np; ++k)
			m[i][np + k] *= sc[i] * sc[k];
	for (uint32_t i = 0; i < np; ++i) {
		double t = 0.0;
		for (uint32_t k = 0; k < np; ++k)
			t += m[i][np + k] * v[k];
		r->c[i] = r->used[i] ? t : 0.0;
	}
	// residuals; HAC for the J terms (t = 0, jb): z_t = (M^-1 g)_t, ring of the last DYN_JW_HAC_L rows
	const uint32_t tj[2] = {0u, jb};
	const uint32_t nt = split ? 2u : 1u;
	double zr[DYN_JW_HAC_L][2];
	uint32_t ar[DYN_JW_HAC_L], nr = 0, hd = 0;
	double hac[2] = {0.0, 0.0}, rss = 0.0;
	for (uint32_t a = 0; a + 2u < nw; ++a) {
		if (!_jw_row(a, kt, w_lo, w_hi, split, x, &y))
			continue;
		double e = y;
		for (uint32_t i = 0; i < np; ++i)
			e -= r->c[i] * x[i];
		rss += e * e;
		const uint32_t jc = (split && (_jw[a].flags & DYN_JW_NEG)) ? jb : 0u;
		double z[2];
		for (uint32_t t = 0; t < nt; ++t) {
			double zt = 0.0;
			for (uint32_t k = 0; k < np; ++k)
				zt += m[tj[t]][np + k] * x[k] * e;
			zt += m[tj[t]][np + jc] * v_dw * r->c[jc];
			z[t] = zt;
			hac[t] += zt * zt;
			for (uint32_t q = 0; q < nr; ++q) {
				const uint32_t d = a - ar[q];
				if (d <= DYN_JW_HAC_L)
					hac[t] += 2.0 * (1.0 - (double)d / (double)(DYN_JW_HAC_L + 1u)) * zt * zr[q][t];
			}
		}
		// ring: the oldest entry is replaced
		uint32_t q = nr;
		if (nr < DYN_JW_HAC_L)
			nr += 1u;
		else {
			q = hd;
			hd = (hd + 1u) % DYN_JW_HAC_L;
		}
		ar[q] = a;
		zr[q][0] = z[0];
		zr[q][1] = z[1];
	}
	const double s2 = rss / (double)(n - nu);
	for (uint32_t i = 0; i < np; ++i)
		r->sd_ols[i] = r->used[i] ? sqrt(fabs(m[i][np + i]) * s2) : 0.0;
	// the J terms: d c_t / d v_dw = sum over the J columns j of (M^-1)_tj n_j c_j
	for (uint32_t t = 0; t < nt; ++t) {
		const uint32_t i = tj[t];
		const double dv = m[i][np] * nc0 * r->c[0] + (split ? m[i][np + jb] * nc1 * r->c[jb] : 0.0);
		r->sd_v[i] = fabs(dv) * sd_vdw;
		r->sd[i] = sqrt(fmax(hac[t], 0.0) + r->sd_v[i] * r->sd_v[i]);
	}
	r->rms_a = sqrt(rss / (double)n) / (kt * (double)DYN_JW_LOOPS * (double)DYN_DT);
	r->n = n;
	return true;
}

/**
 * J pulses: least squares over the window pairs: k_t integral of i_q = J dw + (tau_c sgn(w) + B w) dt + detent terms + per turn terms (see _jw_row).
 * At each speed there are windows with acceleration and with deceleration. Thus J is separate from the friction.
 * The fit removes the bias from the encoder noise in dw (noise measured at rest in the holds, _jn_noise). The sd of J is the HAC sd plus the part of the sd of the noise variance.
 * Checks: the noise part of sum dw^2 at most DYN_JN_CORR_MAX, J > 0, sd of J at most DYN_J_SD_MAX J, J forward and back within DYN_JP_FB_MAX J. Warnings: forward and back differ, a large residual.
 * Else the next try (_seq.repeat) with currents from the measured friction, or with more cycles. The rules use only measured values.
 */
static bool _eval_jpulse(void) {
	const double kt = _kt_d((double)_p.psi);
	const float i_up = _seq.jp_i_up, i_dn = _seq.jp_i_dn;
	const bool last = (_seq.jp_try + 1u >= DYN_JP_TRY);
	_seq.repeat = false;
	float bw_lo, bw_hi;
	_band(_seq.jp_band, DYN_JP_W_HI, DYN_JP_W_LO, &bw_lo, &bw_hi);
	const double w_hi = (double)bw_hi, w_lo = (double)bw_lo;
	float n_up = i_up, n_dn = i_dn;
	uint32_t n_cyc = _seq.jp_cyc;
	const char* why = NULL;
	const double tu = (_d.jp_nu > 0u) ? 1e3 * (double)_d.jp_tu * (double)DYN_DT / (double)_d.jp_nu : 0.0;
	const double td = (_d.jp_nd > 0u) ? 1e3 * (double)_d.jp_td * (double)DYN_DT / (double)_d.jp_nd : 0.0;
	if (_d.jp_over) {
		// up (or start): too much current. Down: i_dn did not decelerate the rotor.
		why = "the speed was above the limit";
		if (_d.jp_over_type == 2u)
			n_dn = i_dn - 0.5f * (i_up - i_dn);
		else
			n_up = 0.7f * i_up;
	}
	else if (_d.jp_timeout) {
		if (_d.jp_to_type == 2u) {
			why = "the down current did not decelerate the rotor in time";
			n_dn = i_dn - 0.5f * (i_up - i_dn);
		}
		else {
			why = "the up current did not accelerate the rotor to the speed in time (more friction than current)";
			n_up = 1.5f * i_up;
		}
	}
	const uint32_t nw = DYN_JW_N;
	static dyn_jw_fit_t f, fs, f0;
	bool ok = false;
	// encoder noise at rest -> noise of dw of one row: (2 pi / CPT)^2 v / (L dt)^2
	double nv, nsd;
	uint32_t nb, nn;
	const bool n_ok = _jn_noise(&nv, &nsd, &nb, &nn);
	const double cw = 2.0 * M_PI / (double)DYN_CPT / ((double)DYN_JW_LOOPS * (double)DYN_DT);
	const double v_dw = cw * cw * nv, sd_vdw = cw * cw * nsd;
	info_println("motor dyn: J pulses: encoder noise at rest: second difference over %u loops %.2f counts^2 (sd %.2f, %u blocks, %u samples%s), %.2f counts rms for white noise; noise of dw %.3f rad/s per window pair",
		(unsigned)DYN_JW_LOOPS, nv, nsd, (unsigned)nb, (unsigned)nn, n_ok ? "" : ", too few: the value is the quantization limit with a sd of 100 %", sqrt(nv / 6.0), sqrt(v_dw));
	if (why == NULL) {
		ok = _jw_fit(nw, kt, w_lo, w_hi, false, v_dw, sd_vdw, &f) && _jw_fit(nw, kt, w_lo, w_hi, true, v_dw, sd_vdw, &fs);
		if (ok && !_jw_fit(nw, kt, w_lo, w_hi, false, 0.0, 0.0, &f0))
			f0.c[0] = 0.0;
		if (!ok) {
			why = "too few usable windows or a singular fit";
			// a full store has enough windows: the pulses are long, thus the next try has fewer cycles
			n_cyc = _d.jw_full ? ((n_cyc + 1u) / 2u) : (2u * n_cyc);
		}
	}
	if (ok) {
		const double j = f.c[0], sdj = f.sd[0], jf = fs.c[0], jb = fs.c[DYN_JW_P - 1u];
		const double sdf = fs.sd[0], sdb = fs.sd[DYN_JW_P - 1u];
		// friction current at the band limits (A)
		const double tc = f.c[1], bv = f.c[2];
		const double fa_lo = (tc + bv * w_lo) / kt, fa_hi = (tc + bv * w_hi) / kt;
		const double fhi = fmax(fa_lo, fa_hi), flo = fmin(fa_lo, fa_hi);
		const uint32_t d0 = 1u + DYN_JW_NF;
		char pos[96];
		{
			size_t o = 0;
			pos[0] = 0;
			for (uint32_t i = 0; (i < _c.jw_nh) && (o < sizeof(pos)); ++i)
				o += (size_t)snprintf(pos + o, sizeof(pos) - o, "%s%" PRIu32 ": %.1f", (i > 0u) ? ", " : "", _c.jw_h[i], 1e3 * hypot(f.c[d0 + 2u * i], f.c[d0 + 2u * i + 1u]) / kt);
		}
		const double rev = hypot(f.c[d0 + DYN_JW_NPOS], f.c[d0 + DYN_JW_NPOS + 1u]) / kt;
		info_println("motor dyn: J pulses: J %.4g kg m^2 (%.2f g cm^2), sd %.2f g cm^2; forward %.2f (sd %.2f), back %.2f (sd %.2f) g cm^2; %u window pairs%s, rms of the residual %.2f mA, mean time up %.1f ms, down %.1f ms",
			j, 1e7 * j, 1e7 * sdj, 1e7 * jf, 1e7 * sdf, 1e7 * jb, 1e7 * sdb, (unsigned)f.n, _d.jw_full ? " (window store full)" : "", 1e3 * f.rms_a, tu, td);
		info_println("motor dyn: J pulses: noise model: without the encoder noise correction J %.2f g cm^2; the noise is %.1f %% of sum dw^2 (forward %.1f %%, back %.1f %%); sd of J: %.2f from the noise variance, %.2f with correlated residuals (HAC, %u pairs), %.2f for independent residuals (g cm^2)",
			1e7 * f0.c[0], 100.0 * f.corr[0], 100.0 * fs.corr[0], 100.0 * fs.corr[DYN_JW_P - 1u], 1e7 * f.sd_v[0], 1e7 * sqrt(fmax(0.0, sdj * sdj - f.sd_v[0] * f.sd_v[0])), (unsigned)DYN_JW_HAC_L, 1e7 * f.sd_ols[0]);
		info_println("motor dyn: J pulses: friction tau_c %.3f mN m, B %.4f mN m s: friction current %.1f mA at %.2f rev/s, %.1f mA at %.2f rev/s. Position torque (detent model error and ripple), per electrical period: %s mA (det_h %" PRIu32 "); 1 per turn %.2f mA",
			1e3 * tc, 1e3 * bv, 1e3 * fa_lo, w_lo / (2.0 * M_PI), 1e3 * fa_hi, w_hi / (2.0 * M_PI), pos, _p.det_h, 1e3 * rev);
		const double dfb = fabs(jf - jb), sfb = sqrt(sdf * sdf + sdb * sdb);
		const bool c_n = (f.corr[0] <= DYN_JN_CORR_MAX);
		const bool c_j = c_n && (j > 0.0) && (sdj <= DYN_J_SD_MAX * j);
		const bool c_fb = (dfb <= DYN_JP_FB_MAX * fabs(j));
		if (c_j && (dfb > DYN_JP_FB_SD * sfb) && (dfb > DYN_JP_FB_REL * fabs(j)))
			warn_println("motor dyn: J pulses: J forward and back differ by %.1f %% (%.1f sd): an error that changes with the direction (for example the current sense). The mean is used",
				100.0 * dfb / j, dfb / sfb);
		if (c_j && (f.rms_a > DYN_JP_RES_WARN * (double)(i_up - i_dn)))
			warn_println("motor dyn: J pulses: the rms of the residual (%.1f mA) is more than %.0f %% of i_up - i_dn: a torque that is not in the fit (it adds noise to J, the sd includes it)",
				1e3 * f.rms_a, 100.0 * DYN_JP_RES_WARN);
		if (c_j && c_fb) {
			_p.j = (float)j;
			// sd for the model: the statistical sd (HAC) and half the difference forward and back (a systematic error of the test)
			_p.j_sd = (float)sqrt(sdj * sdj + 0.25 * dfb * dfb);
			_res.j_kt = (float)kt;
			_res.j_src = J_SRC_PULSES;
			info_println("motor dyn: J pulses: parameter set: J %.4g kg m^2, sd %.2f g cm^2 (statistical %.2f, (forward - back) / 2 %.2f) (k_t %.4f N m/A: J scales with a new psi_m)",
				(double)_p.j, 1e7 * (double)_p.j_sd, 1e7 * sdj, 0.5e7 * dfb, kt);
			smol_motor_jstore_put(SMOL_JSTORE_PULSES, _p.j, _p.j_sd, (float)kt, _p.np, _p.phases);
			return true;
		}
		why = !c_n ? "the encoder noise is too large against the speed change per window pair"
			: (!c_j ? ((j > 0.0) ? "the sd of J is more than the limit" : "J not more than 0") : "J forward and back differ by more than the limit");
		if (!c_n) {
			// a larger speed change per window: a larger difference of the currents
			const float g = i_up - i_dn;
			n_up = i_up + 0.5f * g;
			n_dn = (i_dn > 0.0f) ? fmaxf(0.0f, i_dn - 0.5f * g) : i_dn;
		}
		else if ((j > 0.0) && (flo > 0.0)) {
			// currents from the measured friction for the target time DYN_JP_T: up the largest friction plus i_a, down the smallest friction minus i_a (at least 0)
			const double i_a = j / kt * (w_hi - w_lo) / DYN_JP_T;
			n_up = (float)(fhi + i_a);
			n_dn = (float)fmax(0.0, fmin(flo - i_a, 0.8 * flo));
			// the encoder noise in dw: a smaller current difference gives a smaller dw per window and a larger sd. Thus the difference does not decrease,
			// and after a sd above the limit it increases.
			const float g = (i_up - i_dn) * ((c_n && (j > 0.0) && !c_j) ? 1.5f : 1.0f);
			if (n_up - n_dn < g)
				n_up = n_dn + g;
		}
		// no large change of the currents: more data
		if ((fabsf(n_up - i_up) <= 0.1f * i_up) && (fabsf(n_dn - i_dn) <= 0.1f * i_up) && !_d.jw_full)
			n_cyc = 2u * n_cyc;
	}
	if (n_cyc > DYN_JP_CYC_MAX)
		n_cyc = DYN_JP_CYC_MAX;
	if (last) {
		err_println("motor dyn: J pulses: %s, after %u tries: J is not set (dyn_set j_gcm2)", why, (unsigned)DYN_JP_TRY);
		return false;
	}
	info_println("motor dyn: J pulses: %s: next try with up %.1f mA, down %.1f mA, %" PRIu32 " cycles", why, 1e3f * n_up, 1e3f * n_dn, n_cyc);
	_seq.jp_i_up = n_up;
	_seq.jp_i_dn = n_dn;
	_seq.jp_cyc = n_cyc;
	_seq.jp_try += 1u;
	_seq.repeat = true;
	return true;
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
		// the friction from the measured current (speed levels): the current sense error at speed then cancels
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
	const double sd_m = sd / sqrt((double)nj);
	if (!(j > 0.0) || (sd_m > DYN_J_SD_MAX * j)) {
		// keep the start value: a J <= 0 makes the speed loop gain negative (board 1, 17HS16: J -16.9 g cm^2, the coast ran in the wrong direction)
		warn_println("motor dyn: ramps: J %.2f g cm^2 (sd of the mean %.2f) not usable (J <= 0 or sd of the mean more than %.0f %% of J): the start value %.2f g cm^2 stays",
			1e7 * j, 1e7 * sd_m, 100.0 * DYN_J_SD_MAX, 1e7 * (double)_p.j);
		return true;
	}
	// sd for the model: the sd of the mean, half the difference up and down (friction error or a speed-dependent torque), half the difference against the J before (J pulses or the last ramps)
	const double j_prev = (double)_p.j;
	const uint32_t src_prev = _res.j_src;
	const double d_ud = 0.5 * (j_up - j_dn), d_pr = (j_prev > 0.0) ? 0.5 * (j - j_prev) : 0.0;
	_p.j = (float)j;
	_p.j_sd = (float)sqrt(sd_m * sd_m + d_ud * d_ud + d_pr * d_pr);
	_res.j_kt = (float)kt;
	_res.j_src = J_SRC_RAMPS;
	info_println("motor dyn: ramps: parameter set: J %.4g kg m^2, sd %.2f g cm^2 (sd of the mean %.2f, (up - down) / 2 %.2f, (J - J before) / 2 %.2f, J before %.2f g cm^2 from: %s)",
		(double)_p.j, 1e7 * (double)_p.j_sd, 1e7 * sd_m, 1e7 * d_ud, 1e7 * d_pr, 1e7 * j_prev, _j_src_names[src_prev]);
	smol_motor_jstore_put(SMOL_JSTORE_RAMPS, _p.j, _p.j_sd, (float)kt, _p.np, _p.phases);
	return true;
}

/**
 * Coast model: J theta'' = -s_det k_t y_det(theta) - tau_c sgn - B omega. The detent y_det is from the spin test, s_det is a scale factor. RK4 with the loop period from the sample i0 on.
 * p: theta offset (rad), omega at i0 (rad/s), tau_c (N m), B (N m s), s_det, J (kg m^2).
 * s_det: the open-loop spin test gives the detent with a small error (42BLF01 sim: +2.5 % at 0.2 rev/s, probably the inertial torque of the rotor oscillation).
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
		// one iteration takes up to approx. 0.4 s on core 0 (board 2: 1908 samples, 3 fits of approx. 3.7 s). The main loop does not run during the fit:
		// a PPS contract needs a Request at least every 10 s, else the source removes VBUS (board reset). The evaluation runs from smol_servo_loop_idle_core0(), not from the PD code.
		smol_usb_pd_run();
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
	// s_det free if there is a detent from the spin test (else its column is zero)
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
		// the coast gives the torques divided by J only. The detent relative to the friction does not need J or k_t: with the Coulomb friction current of the speed levels (tau_ci from the measured current),
		// the detent in current units = s_det |y_det| tau_ci / tau_c. Not B: B_i of the speed levels is from 2.5 rev/s and less (sim 42BLF01: -5 % at 15 rev/s with B).
		const double wm = ((double)_coast_rad(i1) - (double)_coast_rad(i0)) / t_fit;
		const double ya = hypot((double)_res.det_a[0], (double)_res.det_b[0]);
		const double fr_c = (double)_p.tau_ci, fr_p = p[2];
		if (fr_p > 0.0)
			info_println("motor dyn: coast: detent h %u from the coast and the speed-level friction current: %.2f mA (model %.2f mA x s_det %.4f x tau_ci / tau_c %.4f, mean speed %.2f rev/s); J that agrees with the speed-level friction: %.4g kg m^2",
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

// core 0: statistics of the sample-wise current filter of the last test
static void _kf_print(void) {
	char line[200];
	size_t o = 0;
	for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
		for (size_t j = 0; j < 2u; ++j) {
			const uint32_t k = _d.kf_nn[p][j];
			const float mu = (k > 0u) ? _d.kf_nu[p][j] / (float)k : 0.0f;
			const float v = (k > 1u) ? (_d.kf_nu2[p][j] / (float)k - mu * mu) : 0.0f;
			o += (size_t)snprintf(line + o, sizeof(line) - o, " %c%u %.2f/%.2f/%.2f (%" PRIu32 ")", _tn[p], (unsigned)j, 1e3f * mu, 1e3f * _sqrt(v > 0.0f ? v : 0.0f), 1e3f * _sqrt(_d.kf_r[p][j]), k);
			if (o >= sizeof(line))
				o = sizeof(line) - 1u;
		}
	}
	info_println("motor dyn: current filter: b %.2f mA (sd %.2f), i_d %.1f mA (sd %.2f), i_q %.1f mA (sd %.2f) at the end. Residual of each sample after the loop update (every 16th loop), mean/sd/noise sd (baseline) mA (samples):%s",
		1e3f * _d.kf_x[2], 1e3f * _sqrt(_d.kf_p[5]), 1e3f * _d.kf_x[0], 1e3f * _sqrt(_d.kf_p[0]), 1e3f * _d.kf_x[1], 1e3f * _sqrt(_d.kf_p[3]), line);
}

static double _wrap_half(double x) {
	x -= floor(x + 0.5);
	return x;
}

/**
 * Angle alignment result: theta0 = np theta_enc - th of each measure window (theta_enc from the mean unwrapped angle, INL removed), the circular mean.
 * The detent feedforward (det_th0) follows the rotor: for the quadrature encoder without a theta0 of this boot (the encoder zero is the PIO start),
 * det_th0 moves with theta0 (the stored det_th0 is relative to theta0 = 0, see _pstore_pack). Else theta0 is a correction in the same encoder frame (as foc_cal_theta0): det_th0 stays.
 */
static bool _eval_align(void) {
	const uint32_t nh = _c.al_nh;
	const uint32_t nw = 2u * nh;
	const double np = (double)_p.np;
	double t0[2u * DYN_AL_HOLDS_MAX];
	double cs = 0.0, sn = 0.0;
	for (uint32_t w = 0; w < nw; ++w) {
		if (_d.al_n[w] < _c.al_meas / 2u) {
			err_println("motor dyn: angle alignment: window %" PRIu32 " has %" PRIu32 " valid encoder readings of %" PRIu32 ": no result", w, _d.al_n[w], _c.al_meas);
			return false;
		}
		const double pm = (double)_d.al_sum[w] / (double)_d.al_n[w];
		const int64_t ri = (int64_t)floor(pm);
		const uint32_t raw = (uint32_t)(((ri % (int64_t)DYN_CPT) + (int64_t)DYN_CPT) % (int64_t)DYN_CPT);
		const double pc = pm - _inl_d(raw);
		const double e = np * pc / (double)DYN_CPT - (double)_c.al_th[w / 2u];
		t0[w] = e - floor(e);
		cs += cos(2.0 * M_PI * t0[w]);
		sn += sin(2.0 * M_PI * t0[w]);
	}
	double mean = atan2(sn, cs) / (2.0 * M_PI);
	mean -= floor(mean);
	double dmax = 0.0;
	for (uint32_t w = 0; w < nw; ++w) {
		const double d = fabs(_wrap_half(t0[w] - mean));
		dmax = (d > dmax) ? d : dmax;
	}
	double fric = 0.0;
	for (uint32_t k = 0; k < nh; ++k) {
		// from below the rotor lags (a smaller angle), from above it leads: half the difference is the friction angle
		const double fk = 0.5 * _wrap_half(t0[2u * k + 1u] - t0[2u * k]);
		fric += fk / (double)nh;
		info_println("motor dyn: angle alignment: hold %.2f deg el.: theta0 %.2f (from below), %.2f (from above) deg el., friction angle %.2f deg el.",
			360.0 * (double)_c.al_th[k], 360.0 * t0[2u * k], 360.0 * t0[2u * k + 1u], 360.0 * fk);
	}
	const bool quad_new = (smol_enc_type() == SMOL_ENC_QUAD) && !_res.theta0_valid;
	info_println("motor dyn: angle alignment: theta0 %.2f deg el. (before %.2f, %s), largest difference of a window %.2f deg el., mean friction angle %.2f deg el., circular mean length %.3f",
		360.0 * mean, 360.0 * (double)_p.theta0, _res.theta0_valid ? "known" : "not known", 360.0 * dmax, 360.0 * fric, sqrt(cs * cs + sn * sn) / (double)nw);
	if (dmax > DYN_AL_SPREAD_MAX) {
		err_println("motor dyn: angle alignment: the rotor did not follow the field (window difference %.1f deg el., limit %.1f). A higher current (enc_align <mA>), a free rotor, "
			"or the phase sequence (a wrong sequence moves the rotor against the field: id_spin) can be the cause. theta0 not changed.", 360.0 * dmax, 360.0 * DYN_AL_SPREAD_MAX);
		return false;
	}
	if (quad_new) {
		double dt = 2.0 * M_PI * (mean - (double)_p.theta0) + (double)_res.det_th0;
		dt -= 2.0 * M_PI * floor(dt / (2.0 * M_PI));
		_res.det_th0 = (float)dt;
	}
	const float t = (float)mean;
	_p.theta0 = (t >= 1.0f) ? 0.0f : t;
	_res.theta0_valid = true;
	_res.align_n += 1u;
	return true;
}

void smol_motor_dyn_evaluate(void) {
	__dmb();
	bool ok = false;
	if (_d.settle_timeout)
		err_println("motor dyn: the rotor did not stop in %.1f s (settle phase, encoder angle not within %.0f counts for %u loops): test stopped", (float)_d.settle_end / DYN_FLOOP, (double)DYN_STILL_COUNTS, DYN_SETTLE_LOOPS);
	else if (_d.settle_end > DYN_SETTLE_LOOPS + 200u)
		info_println("motor dyn: settle phase %.0f ms (the rotor moved at the start)", 1e3f * (float)_d.settle_end / DYN_FLOOP);
	dbg_println("motor dyn: settle %" PRIu32 " loops, current baseline (sample 0 / sample 1) A %.2f / %.2f B %.2f / %.2f C %.2f / %.2f mA", _d.settle_end,
		1e3f * _d.base[0][0], 1e3f * _d.base[0][1], 1e3f * _d.base[1][0], 1e3f * _d.base[1][1], 1e3f * _d.base[2][0], 1e3f * _d.base[2][1]);
	if (_k.kf && _d.settled)
		_kf_print();
	if (_d.settle_timeout) {
	}
	else if (_d.aborted) {
		err_println("motor dyn: abort in loop %" PRIu32 ": terminal %c %.3f A (limit %.2f A)", _d.n, _tn[_d.abort_phase], _d.abort_a, _k.abort_a);
	}
	else if (_c.mode == DYN_SPIN)
		ok = _eval_spin();
	else if (_c.mode == DYN_ALIGN)
		ok = _eval_align();
	else
		ok = _c.lq ? _eval_lq() : _c.tmap ? _eval_tmap() : (_c.pulse ? _eval_jpulse() : (_c.coast ? _eval_coast() : (_c.ramps ? _eval_ramps() : _eval_speed())));
	if (_d.p_lim > 0u)
		warn_println("motor dyn: %" PRIu32 " loops with the current demand at the motor power limit %.2f W: the results of these loops have less current than the test command", _d.p_lim,
			0.5 * (double)_k.p_c4 * (double)_k.p_h);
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
		case ST_SPEED: r = _prepare_speed(0.0f); break;
		case ST_SPEED_L: r = _prepare_speed(_seq.speed_l_id); break;
		case ST_SPEED_LQ: r = _prepare_lq(); break;
		case ST_RAMPS: r = _prepare_ramps(); break;
		case ST_JPULSE: r = _prepare_jpulse(); break;
		case ST_TMAP: r = _prepare_tmap(); break;
		case ST_COAST_F: r = _prepare_coast(_seq.coast_w); break;
		case ST_COAST_B: r = _prepare_coast(-_seq.coast_w); break;  // -0.0f: backward at the EMF speed limit
		case ST_ALIGN: r = _prepare_align(_seq.al_i); break;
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
	_seq.jp_try = 0;
	_seq.repeat = false;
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

/*
 * Stored motor model (smol_motor_pstore.h, /motor_param.bin). Core 0.
 * _ps_saved: the record of the file (or of the model at boot, if there is no file). A model change that stays the same for DYN_PSTORE_HOLD_US starts the file write,
 * when no test runs and the loop is off (smol_motor_dyn_core0_run). The hold time keeps a series of dyn_set commands in one write.
 */
#define DYN_PSTORE_HOLD_US (1000000u)

static void _print_param(void);

// the model at boot, before the stored model (dyn_pstore clear sets it again)
static dyn_param_t _p_def;
static bool _ps_init = false;
static smol_pstore_rec_t _ps_saved;
static smol_pstore_rec_t _ps_pend;
static uint32_t _ps_t;
// the last file write failed: _ps_saved is the model in RAM, not the file
static bool _ps_write_err = false;

static void _pstore_pack(smol_pstore_rec_t* r) {
	memset(r, 0, sizeof(*r));
	r->phases = _p.phases;
	r->seq = _p.seq;
	r->shared = _p.shared;
	r->np = _p.np;
	r->det_h = _p.det_h;
	r->flags = (_res.theta0_valid ? SMOL_PSTORE_THETA0 : 0u) | (_res.spin_valid ? SMOL_PSTORE_SPIN : 0u) | (_res.psi_valid ? SMOL_PSTORE_PSI : 0u);
	r->r = _p.r;
	r->r_dt = _p.r_dt;
	r->l = _p.l;
	r->psi = _p.psi;
	r->theta0 = _p.theta0;
	for (int i = 0; i < SMOL_INL_N; ++i)
		r->inl[i] = _p.inl[i];
	r->t_adv = _p.t_adv;
	r->tau_c = _p.tau_c;
	r->b = _p.b;
	r->tau_ci = _p.tau_ci;
	r->b_i = _p.b_i;
	r->j = _p.j;
	r->j_sd = _p.j_sd;
	r->j_kt = _res.j_kt;
	// a result of this boot is a stored result after the next restart. The record has the stored value, thus a read record gives the same record again (no new write).
	r->j_src = (_res.j_src == J_SRC_PULSES) ? J_SRC_ST_PULSES : (_res.j_src == J_SRC_RAMPS) ? J_SRC_ST_RAMPS : _res.j_src;
	for (int h = 0; h < 2; ++h) {
		r->det_a[h] = _res.det_a[h];
		r->det_b[h] = _res.det_b[h];
		r->rip_a[h] = _res.rip_a[h];
		r->rip_b[h] = _res.rip_b[h];
		r->dsub_a[h] = _res.dsub_a[h];
		r->dsub_b[h] = _res.dsub_b[h];
	}
	r->det_th0 = _res.det_th0;
	if (smol_enc_type() == SMOL_ENC_QUAD) {
		// quadrature encoder (no index): theta0 is not valid after a boot (the encoder zero is the PIO start). The record has theta0 0 (not known) and
		// det_th0 relative to theta0. Thus the angle alignment of each boot does not change the record (no file write), and the next alignment moves det_th0 again.
		if (_res.theta0_valid)
			r->det_th0 = (float)((double)_res.det_th0 - 2.0 * M_PI * (double)_p.theta0);
		r->theta0 = 0.0f;
		r->flags &= ~SMOL_PSTORE_THETA0;
	}
	r->det_h_res = _res.det_h;
	r->spin_fric = _res.spin_fric;
}

static bool _finite_all(const float* v, int n) {
	for (int i = 0; i < n; ++i)
		if (!isfinite(v[i]))
			return false;
	return true;
}

// the record has values that the tests and the FOC servo can use
static bool _pstore_valid(const smol_pstore_rec_t* r) {
	if (((r->phases != 2u) && (r->phases != 3u)) || (r->seq > 1u) || (r->shared > 2u) || (r->np < 1u) || (r->np > 1000u))
		return false;
	if ((r->det_h < 1u) || (r->det_h > 32u) || (r->det_h_res > 32u) || (r->j_src > J_SRC_ST_RAMPS))
		return false;
	if (!_finite_all(&r->r, (int)((offsetof(smol_pstore_rec_t, j_src) - offsetof(smol_pstore_rec_t, r)) / sizeof(float))))
		return false;
	if (!_finite_all(r->det_a, (int)((offsetof(smol_pstore_rec_t, det_h_res) - offsetof(smol_pstore_rec_t, det_a)) / sizeof(float))))
		return false;
	if (!_finite_all(r->rip_a, (int)((sizeof(smol_pstore_rec_t) - offsetof(smol_pstore_rec_t, rip_a)) / sizeof(float))))
		return false;
	return (r->r > 0.0f) && (r->l > 0.0f) && (r->psi > 0.0f) && (r->j >= 0.0f) && (r->j_sd >= 0.0f) && (r->theta0 >= 0.0f) && (r->theta0 <= 1.0f);
}

static void _pstore_apply(const smol_pstore_rec_t* r) {
	_p.phases = r->phases;
	_p.seq = r->seq;
	_p.shared = r->shared;
	_p.np = r->np;
	_p.det_h = r->det_h;
	_p.r = r->r;
	_p.r_dt = r->r_dt;
	_p.l = r->l;
	_p.psi = r->psi;
	// a theta0 near 1 rev can round to 1.0f (float of a value in [0, 1)): the same angle as 0
	_p.theta0 = (r->theta0 >= 1.0f) ? 0.0f : r->theta0;
	// quadrature encoder: no INL correction (a stored INL is from an AS5047D run)
	for (int i = 0; i < SMOL_INL_N; ++i)
		_p.inl[i] = smol_enc_uses_inl() ? r->inl[i] : 0.0f;
	_p.t_adv = r->t_adv;
	_p.tau_c = r->tau_c;
	_p.b = r->b;
	_p.tau_ci = r->tau_ci;
	_p.b_i = r->b_i;
	_p.j = r->j;
	_p.j_sd = r->j_sd;
	_res.theta0_valid = (r->flags & SMOL_PSTORE_THETA0) != 0u;
	_res.spin_valid = (r->flags & SMOL_PSTORE_SPIN) != 0u;
	_res.psi_valid = (r->flags & SMOL_PSTORE_PSI) != 0u;
	_res.j_kt = r->j_kt;
	_res.j_src = r->j_src;
	for (int h = 0; h < 2; ++h) {
		_res.det_a[h] = r->det_a[h];
		_res.det_b[h] = r->det_b[h];
		_res.rip_a[h] = r->rip_a[h];
		_res.rip_b[h] = r->rip_b[h];
		_res.dsub_a[h] = r->dsub_a[h];
		_res.dsub_b[h] = r->dsub_b[h];
	}
	_res.det_th0 = r->det_th0;
	if (smol_enc_type() == SMOL_ENC_QUAD) {
		// quadrature encoder: theta0 needs the angle alignment of this boot (enc_align, or foc_start does it). det_th0 relative to theta0 (see _pstore_pack).
		if (_res.theta0_valid)
			_res.det_th0 = (float)((double)r->det_th0 - 2.0 * M_PI * (double)r->theta0);
		_p.theta0 = 0.0f;
		_res.theta0_valid = false;
	}
	_res.det_h = r->det_h_res;
	_res.spin_fric = r->spin_fric;
}

static void _pstore_print_state(void) {
	smol_pstore_rec_t r;
	_pstore_pack(&r);
	const bool same = (memcmp(&r, &_ps_saved, sizeof(r)) == 0);
	info_println("motor model store: file %s, theta0 %s, spin test result %s, psi_m %s, J %.2f g cm^2 (%s)%s%s",
		smol_motor_pstore_exists() ? "present" : "not present", _res.theta0_valid ? "known" : "not known", _res.spin_valid ? "known" : "not known",
		_res.psi_valid ? "from the speed levels" : "not measured", 1e7 * (double)_p.j, _j_src_names[_res.j_src],
		same ? "" : ", model changes not written yet (the write follows when no test runs and the loop is off)",
		_ps_write_err ? ", the last file write failed: the file does not have the model in use (the next model change writes again)" : "");
}

int smol_motor_dyn_pstore_load(void) {
	if (!_ps_init)
		_p_def = _p;
	smol_pstore_rec_t r;
	const int e = smol_motor_pstore_read(&r);
	int ret = 0;
	if (e == 1)
		info_println("motor model store: no stored model (the calibration: id_spin, id_dyn)");
	else if (e < 0)
		ret = -1;
	else if (!_pstore_valid(&r)) {
		err_println("motor model store: the stored model has values that are not possible, not used");
		ret = -1;
	}
	else {
		_pstore_apply(&r);
		info_println("motor model store: stored model in use");
		_print_param();
	}
	if (ret != 0)
		err_println("motor model store: no stored model in use (the next model change writes a new file)");
	// _ps_saved: at boot the model now in use (no write of the default model or of the read record), after a read record that record.
	// A later load without a usable record keeps _ps_saved: a model change that is not written yet stays pending.
	if (!_ps_init || ((e == 0) && (ret == 0))) {
		_pstore_pack(&_ps_saved);
		_ps_pend = _ps_saved;
		_ps_write_err = false;
	}
	_ps_init = true;
	return ret;
}

// core 0, no sequence: write the file after a model change
static void _pstore_run(bool may_write) {
	if (!_ps_init)
		return;
	smol_pstore_rec_t r;
	_pstore_pack(&r);
	if (memcmp(&r, &_ps_saved, sizeof(r)) == 0) {
		_ps_pend = r;
		return;
	}
	const uint32_t now = timer0_hw->timerawl;
	if (memcmp(&r, &_ps_pend, sizeof(r)) != 0) {
		_ps_pend = r;
		_ps_t = now;
		return;
	}
	if (!may_write || ((uint32_t)(now - _ps_t) < DYN_PSTORE_HOLD_US))
		return;
	const int w = smol_motor_pstore_write(&r);
	if (w > 0)
		return;
	// written, or an error: no new try until the next model change (the model stays in RAM)
	_ps_saved = r;
	_ps_write_err = (w < 0);
	if (w < 0)
		warn_println("motor model store: the model is in use, but not saved");
}

// dyn_pstore clear: delete the file, and use the default model (the model before the file read, the test settings stay)
static void _pstore_clear(void) {
	// the file stays: the model in RAM stays too (a restart would read the file)
	if (smol_motor_pstore_remove() != 0)
		return;
	const dyn_param_t keep = _p;
	_p = _p_def;
	_p.vbus = keep.vbus;
	_p.i_max = keep.i_max;
	_p.f_i = keep.f_i;
	_p.f_w = keep.f_w;
	_p.id_run = keep.id_run;
	_p.skew = keep.skew;
	_p.pwm_rip = keep.pwm_rip;
	_p.kf = keep.kf;
	_res.theta0_valid = false;
	_res.spin_valid = false;
	_res.psi_valid = false;
	_res.j_kt = 0.0f;
	_res.j_src = J_SRC_NONE;
	memset(_res.det_a, 0, sizeof(_res.det_a));
	memset(_res.det_b, 0, sizeof(_res.det_b));
	memset(_res.rip_a, 0, sizeof(_res.rip_a));
	memset(_res.rip_b, 0, sizeof(_res.rip_b));
	memset(_res.dsub_a, 0, sizeof(_res.dsub_a));
	memset(_res.dsub_b, 0, sizeof(_res.dsub_b));
	_res.det_th0 = 0.0f;
	_res.det_h = 0u;
	_res.spin_fric = 0.0f;
	_pstore_pack(&_ps_saved);
	_ps_pend = _ps_saved;
	_ps_write_err = false;
	info_println("motor model store: default model in use (the calibration: id_spin, id_dyn)");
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
	if (!_seq.active) {
		// stored J results and the stored motor model: the file write when no test runs
		// not during the FOC theta0 calibration: the loop is off between its passes, and the result comes at its end
		const bool may_write = !smol_motor_id_sequence_active() && (smol_servo_loop_state() == SMOL_LOOP_OFF) && !smol_foc_cal_active();
		smol_motor_jstore_core0_run(may_write);
		_pstore_run(may_write);
		return;
	}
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
	if (_seq.repeat) {
		// J pulses: the next try of the same stage
		_seq.repeat = false;
		if (_start_stage(_seq.list[_seq.idx]) != 0)
			smol_motor_dyn_cancel();
		return;
	}
	_seq.idx += 1u;
	_seq.jp_try = 0;
	if (_seq.idx >= _seq.n) {
		_seq.active = false;
		info_println("motor dyn: sequence done");
		return;
	}
	if (_start_stage(_seq.list[_seq.idx]) != 0)
		smol_motor_dyn_cancel();
}

int smol_motor_dyn_set_theta0(float theta0_rev) {
	if (_seq.active || !(fabsf(theta0_rev) < 1e6f))
		return -1;
	const float t = theta0_rev - floorf(theta0_rev);
	_p.theta0 = (t >= 1.0f) ? 0.0f : t;
	_res.theta0_valid = true;
	return 0;
}

bool smol_motor_dyn_theta0_valid(void) {
	return _res.theta0_valid;
}

int smol_motor_dyn_align_start(float i_amp) {
	_seq.al_i = i_amp;
	static const dyn_stage_t l[] = {ST_ALIGN};
	return _seq_start(l, 1);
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
	m->t_adv = _t_adv();
	m->tau_ci = _p.tau_ci;
	m->b_i = _p.b_i;
	m->j = _p.j;
	m->j_sd = _p.j_sd;
	m->det_valid = _res.spin_valid;
	for (int h = 0; h < 2; ++h) {
		m->det_a[h] = _res.det_a[h];
		m->det_b[h] = _res.det_b[h];
		m->rip_a[h] = _res.rip_a[h];
		m->rip_b[h] = _res.rip_b[h];
		m->dsub_a[h] = _res.dsub_a[h];
		m->dsub_b[h] = _res.dsub_b[h];
	}
	m->det_th0 = _res.det_th0;
	m->det_h = _res.det_h;
	*psi_measured = _res.psi_valid;
	return 0;
}

static void _print_param(void) {
	info_println("motor dyn: parameters: %s (phases %" PRIu32 ", seq %" PRIu32 ", shared %c), np %" PRIu32 ", R %.3f Ohm (R_dt %.3f), L %.3f mH, psi_m %.4f mWb (k_t %.4f N m/A), theta0 %.2f deg el., t_adv %.1f us (%s), current advance %.1f us, det_h %" PRIu32,
		_motor_str(), _p.phases, _p.seq, _tn[_p.shared % 3u], _p.np, _p.r, _p.r_dt, 1e3f * _p.l, 1e3f * _p.psi, (float)_kt_d((double)_p.psi), 360.0f * _p.theta0, 1e6f * _t_adv(), (_p.t_adv > 0.0f) ? "dyn_set" : "timing", 1e6 * _t_cur_timing(), _p.det_h);
	info_println("motor dyn: parameters: INL %.2f %.2f %.2f %.2f %.2f %.2f counts, tau_c %.3f mN m, B %.4f mN m s (coast), tau_ci %.3f mN m, B_i %.4f mN m s (current), J %.4g kg m^2 (%s), i_max %.2f A, f_i %.0f Hz, f_w %.0f Hz, id_run %.3f A, skew %s, PWM ripple correction %s, current estimate %s (kf %" PRIu32 ")",
		_p.inl[0], _p.inl[1], _p.inl[2], _p.inl[3], _p.inl[4], _p.inl[5], 1e3f * _p.tau_c, 1e3f * _p.b, 1e3f * _p.tau_ci, 1e3f * _p.b_i, _p.j, _j_src_names[_res.j_src], _p.i_max, _p.f_i, _p.f_w, _p.id_run, _p.skew ? "on" : "off", _p.pwm_rip ? "on" : "off", _p.kf ? "sample-wise Kalman" : "sample mean", _p.kf);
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
	else if (!strcmp(name, "psi_mwb")) _set_psi((float)(1e-3 * v));
	else if (!strcmp(name, "theta0_deg")) {
		_p.theta0 = (float)(v / 360.0 - floor(v / 360.0));
		_res.theta0_valid = true;
	}
	else if (!strcmp(name, "t_adv_us")) _p.t_adv = (float)(1e-6 * v);
	else if (!strcmp(name, "tau_c_mnm")) _p.tau_c = (float)(1e-3 * v);
	else if (!strcmp(name, "b_mnms")) _p.b = (float)(1e-3 * v);
	else if (!strcmp(name, "tau_ci_mnm")) _p.tau_ci = (float)(1e-3 * v);
	else if (!strcmp(name, "b_i_mnms")) _p.b_i = (float)(1e-3 * v);
	else if (!strcmp(name, "j_gcm2")) {
		_p.j = (float)(1e-7 * v);
		_p.j_sd = 0.0f;
		_res.j_kt = 0.0f;
		_res.j_src = (v > 0.0) ? J_SRC_SET : J_SRC_NONE;
	}
	else if (!strcmp(name, "i_max")) _p.i_max = (float)v;
	else if (!strcmp(name, "f_i")) _p.f_i = (float)v;
	else if (!strcmp(name, "f_w")) _p.f_w = (float)v;
	else if (!strcmp(name, "id_run_ma")) _p.id_run = (float)(1e-3 * v);
	else if (!strcmp(name, "skew")) _p.skew = (v != 0.0) ? 1u : 0u;
	else if (!strcmp(name, "pwm_rip")) _p.pwm_rip = (v != 0.0) ? 1u : 0u;
	else if (!strcmp(name, "kf")) _p.kf = ((v >= 0.0) && (v <= 4.0)) ? (uint32_t)v : 0u;
	else if (!strcmp(name, "inl")) {
		for (int i = 0; i < SMOL_INL_N; ++i)
			_p.inl[i] = 0.0f;
		(void)v;
	}
	else
		return -1;
	return 0;
}

// speed band arguments "w_lo w_hi" (rev/s): none: the default (0, 0). 0 < w_lo < w_hi <= 0.8 of the EMF speed. false: not valid (a warning).
// speed band arguments "w_lo w_hi" (rev/s), then up to nx more values (x, 0 if not given): none: the default band (0, 0). 0 < w_lo < w_hi <= 0.8 of the EMF speed.
// false: not valid (a warning with the usage text).
static bool _band_args(const char* args, float b[2], double* x, int nx, const char* usage) {
	double v[4] = {0.0, 0.0, 0.0, 0.0};
	const int n = _args_f(args, v, 2 + nx);
	for (int i = 0; i < nx; ++i)
		x[i] = v[2 + i];
	if (n == 0) {
		b[0] = b[1] = 0.0f;
		return true;
	}
	const double w_max = 0.8 * (double)_w_emf_now();
	if ((n < 2) || !(v[0] > 0.0) || !(v[1] > v[0]) || (v[1] > w_max)) {
		warn_println("usage: %s (rev/s, 0 < w_lo < w_hi <= %.2f, 0.8 of the EMF speed with psi_m %.4f mWb)", usage, w_max, 1e3 * (double)_p.psi);
		return false;
	}
	b[0] = (float)v[0];
	b[1] = (float)v[1];
	return true;
}

bool smol_motor_dyn_command(const char* cmd, const char* args) {
	if (!strcmp(cmd, "enc_align")) {
		// enc_align [current mA]: angle alignment, theta0 from fixed field angles (needed after each boot with the quadrature encoder). Default: half the rated motor current.
		double v[1] = {0.0};
		if ((_args_f(args, v, 1) < 0) || !(v[0] >= 0.0)) {
			warn_println("usage: enc_align [current mA, 0: %.0f %% of the rated motor current]", 100.0 * (double)DYN_AL_I_REL);
			return true;
		}
		smol_motor_dyn_align_start((float)(1e-3 * v[0]));
	}
	else if (!strcmp(cmd, "id_spin")) {
		// id_spin [current mA] [speed mrev/s] [turns], default 500 200 1: spin test. Limit of the commanded current: config motor_i_rated_ma, else DYN_SPIN_I_MAX_DEF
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
	else if (!strcmp(cmd, "id_jpulse")) {
		// id_jpulse [w_lo w_hi [i_up i_dn]]: J pulses, J from current pulses (needs theta0 from the spin test, no J). Speed band in rev/s (default: a part of the EMF speed),
		// start currents of try 1 in mA (default: from the spin friction, i_dn 0). The next tries change the currents by the rules of _eval_jpulse.
		double x[2];
		if (!_band_args(args, _seq.jp_band, x, 2, "id_jpulse [w_lo w_hi [i_up_ma i_dn_ma]]"))
			return true;
		_seq.jp_i0[0] = (float)(1e-3 * x[0]);
		_seq.jp_i0[1] = (float)(1e-3 * x[1]);
		static const dyn_stage_t l[] = {ST_JPULSE};
		_seq_start(l, 1);
	}
	else if (!strcmp(cmd, "id_speed")) {
		static const dyn_stage_t l[] = {ST_SPEED};
		_seq_start(l, 1);
	}
	else if (!strcmp(cmd, "id_coast_ref")) {
		// id_coast_ref [0..3]: during coasts, 0 all off (default), terminal A on and the others off: 1 A at 50 % duty, 2 A low, 3 A high. RAM only.
		static const char* const names[4] = {"off: all half bridges off", "terminal A at 50 % duty, B and C off", "terminal A low, B and C off", "terminal A high, B and C off"};
		double v[1] = {(double)_coast_ref};
		if ((_args_f(args, v, 1) < 0) || !(v[0] >= 0.0) || !(v[0] <= 3.0) || (v[0] != (double)(uint32_t)v[0])) {
			warn_println("usage: id_coast_ref [0..3] (now %" PRIu32 ")", _coast_ref);
			return true;
		}
		_coast_ref = (uint32_t)v[0];
		info_println("motor dyn: coast reference %" PRIu32 ": %s", _coast_ref, names[_coast_ref]);
	}
	else if (!strcmp(cmd, "id_speed_lq")) {
		// id_speed_lq [ramp ms] [pairs] [w_lo w_hi]: up and down ramps between w_lo and w_hi (rev/s, default 0.2 .. 0.8 of the EMF speed): L_q and the delay separately (notes/timing-review.md 11). Sets no parameters.
		double v[4] = {(double)_seq.lq_ms, (double)_seq.lq_reps, 0.0, 0.0};
		const int n = _args_f(args, v, 4);
		const double w_max = 0.8 * (double)_w_emf_now();
		if ((n < 0) || (n == 3) || !(v[0] >= 5.0) || !(v[0] <= 500.0) || !(v[1] >= 2.0) || !(v[1] <= 17.0) || ((n == 4) && (!(v[2] > 0.0) || !(v[3] > v[2]) || (v[3] > w_max)))) {
			warn_println("usage: id_speed_lq [ramp ms 5..500] [pairs per direction 2..17] [w_lo w_hi rev/s, w_hi <= %.2f] (now %.0f ms, %" PRIu32 ")", w_max, (double)_seq.lq_ms, _seq.lq_reps);
			return true;
		}
		_seq.lq_ms = (float)v[0];
		_seq.lq_reps = (uint32_t)v[1];
		_seq.lq_band[0] = (n == 4) ? (float)v[2] : 0.0f;
		_seq.lq_band[1] = (n == 4) ? (float)v[3] : 0.0f;
		static const dyn_stage_t l[] = {ST_SPEED_LQ};
		_seq_start(l, 1);
	}
	else if (!strcmp(cmd, "id_speed_l")) {
		// id_speed_l [mA]: speed levels with level pairs at +i_d and -i_d: L at speed, then the delay fit with this L (notes/timing-review.md 5.3). Sets no parameters.
		double v[1] = {1e3 * (double)_seq.speed_l_id};
		if ((_args_f(args, v, 1) < 0) || !(v[0] >= 50.0) || !(v[0] <= 1e3 * (double)_p.i_max)) {
			warn_println("usage: id_speed_l [mA] (50 .. i_max %.0f mA, now %.0f mA)", 1e3 * (double)_p.i_max, 1e3 * (double)_seq.speed_l_id);
			return true;
		}
		_seq.speed_l_id = (float)(1e-3 * v[0]);
		static const dyn_stage_t l[] = {ST_SPEED_L};
		_seq_start(l, 1);
	}
	else if (!strcmp(cmd, "id_tmap")) {
		// id_tmap <w1> [w2 ... w8]: torque map at these speeds (rev/s, signed, 0.2 <= |w| <= 0.8 of the EMF speed). Turns per speed: id_tmap_turns (default DYN_TQ_TURNS).
		double v[DYN_TR_SEG];
		const int n = _args_f(args, v, DYN_TR_SEG);
		const double w_max = 0.8 * (double)_w_emf_now();
		bool ok = (n >= 1);
		for (int i = 0; ok && (i < n); ++i)
			ok = (fabs(v[i]) >= 0.2) && (fabs(v[i]) <= w_max);
		if (!ok) {
			warn_println("usage: id_tmap <w1> [w2 ... w%u] (rev/s, signed, 0.2 <= |w| <= %.2f), turns per speed: id_tmap_turns <n> (now %" PRIu32 ")", (unsigned)DYN_TR_SEG, w_max, _seq.tq_turns);
			return true;
		}
		for (int i = 0; i < n; ++i)
			_seq.tq_w[i] = (float)v[i];
		_seq.tq_nw = (uint32_t)n;
		static const dyn_stage_t l[] = {ST_TMAP};
		_seq_start(l, 1);
	}
	else if (!strcmp(cmd, "id_tmap_turns")) {
		double v[1] = {(double)_seq.tq_turns};
		if ((_args_f(args, v, 1) != 1) || !(v[0] >= 1.0) || !(v[0] <= 200.0)) {
			warn_println("usage: id_tmap_turns <1..200> (now %" PRIu32 ")", _seq.tq_turns);
			return true;
		}
		_seq.tq_turns = (uint32_t)v[0];
		info_println("motor dyn: torque map: %" PRIu32 " turns per speed", _seq.tq_turns);
	}
	else if (!strcmp(cmd, "id_tmap_adv")) {
		// id_tmap_adv <us>: angle advance of the current bins of the torque map (the encoder age minus the current age, not t_adv: t_adv is the output frame), < 0: the timing value
		double v[1] = {(double)_seq.tq_adv_us};
		if (_args_f(args, v, 1) != 1) {
			warn_println("usage: id_tmap_adv <us> (< 0: the current frame advance %.1f us from the timing; t_adv %.1f us is the output frame; now %.1f)", 1e6 * _t_cur_timing(), 1e6 * (double)_t_adv(), (double)_seq.tq_adv_us);
			return true;
		}
		_seq.tq_adv_us = (float)v[0];
		info_println("motor dyn: torque map: angle advance of the current bins %.1f us (%s)", (v[0] < 0.0) ? 1e6 * _t_cur_timing() : v[0], (v[0] < 0.0) ? "timing" : "set");
	}
	else if (!strcmp(cmd, "id_trace")) {
		// id_trace <0|1>: the speed levels and the torque map record the trace (dyn_speed_dump). Off by default (loop time).
		double v[1] = {_seq.trace ? 1.0 : 0.0};
		if ((_args_f(args, v, 1) != 1) || !((v[0] == 0.0) || (v[0] == 1.0))) {
			warn_println("usage: id_trace <0|1> (the trace of the speed levels and the torque map for dyn_speed_dump, approx. 4.7 us more loop time while it records; now %u)", _seq.trace ? 1u : 0u);
			return true;
		}
		_seq.trace = (v[0] != 0.0);
		info_println("motor dyn: trace of the speed levels and the torque map %s", _seq.trace ? "on" : "off");
	}
	else if (!strcmp(cmd, "dyn_tmap_dump")) {
		if (!smol_cal_mem_is(SMOL_CAL_MEM_DYN)) {
			warn_println("motor dyn: no data (the calibration memory holds the data of another test)");
			return true;
		}
		// dyn_tmap_dump: the angle bins of the last torque map. Per speed and bin: loops, mean i_q, mean i_q without the detent feedforward (0.01 mA), mean w of the filter,
		// mean w from the angle change per loop (rad/s x 1000)
		info_println("motor dyn: tmap dump: %" PRIu32 " speeds, %u bins of %u counts, np %u, theta0 %.5f rev, k_t %.5f N m/A, J %.4g kg m^2, det_h %u, advance %.1f us, loop %.0f Hz",
			_seq.tq_nw, (unsigned)DYN_TQ_N, 1u << DYN_TQ_SHIFT, (unsigned)_p.np, (double)_p.theta0, _kt_d((double)_p.psi), (double)_p.j, (unsigned)_p.det_h, 1e6 * (double)_c.tq_adv / DYN_FLOOP, DYN_FLOOP);
		for (uint32_t s = 0; (s < _seq.tq_nw) && (s < DYN_TR_SEG); ++s) {
			info_println("motor dyn: tmap speed %" PRIu32 " %.3f", s, (double)_seq.tq_w[s]);
			for (uint32_t b = 0; b < DYN_TQ_N; ++b) {
				const double m = (double)_tq_n[s][b];
				const double r = (m > 0.0) ? 1.0 / m : 0.0;
				const double rr = (_tq_nr[s][b] > 0u) ? 1.0 / (double)_tq_nr[s][b] : 0.0;
				info_println("motor dyn: tq %" PRIu32 " %" PRIu32 " %" PRIu32 " %.0f %.0f %.0f %.0f", s, b, _tq_n[s][b],
					1e5 * (double)_tq_iq[s][b] * r, 1e5 * (double)_tq_iqn[s][b] * r, 1e3 * (double)_tq_w[s][b] * rr,
					1e3 * (double)_tq_dr[s][b] * rr * 2.0 * M_PI / (double)DYN_CPT * (double)DYN_FLOOP);
			}
		}
	}
	else if (!strcmp(cmd, "id_ramps")) {
		// id_ramps [w_lo w_hi [rate]]: speed ramps between these speeds (rev/s, default: a part of the EMF speed), ramp rate rev/s^2 (default: see _prepare_ramps)
		double x[1];
		if (!_band_args(args, _seq.rp_band, x, 1, "id_ramps [w_lo w_hi [rate]]"))
			return true;
		_seq.rp_rate = (float)x[0];
		static const dyn_stage_t l[] = {ST_RAMPS};
		_seq_start(l, 1);
	}
	else if (!strcmp(cmd, "id_coast")) {
		// id_coast [coasts per direction] [speed mrev/s], default 3 0: the coasts. Speed 0: the EMF speed limit of the motor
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
	else if (!strcmp(cmd, "id_coast1")) {
		// id_coast1 [speed mrev/s, signed]: one coast, from this speed (0: the EMF speed limit, forward). For dyn_dump of each coast.
		double v[1] = {0.0};
		if (_args_f(args, v, 1) < 0) {
			warn_println("usage: id_coast1 [speed mrev/s, signed]");
			return true;
		}
		_seq.coast_w = (float)(1e-3 * v[0]);
		static const dyn_stage_t l[] = {ST_COAST_F};
		_seq_start(l, 1);
	}
	else if (!strcmp(cmd, "id_dyn")) {
		// id_dyn [full]: spin test, J pulses, speed levels, speed ramps, coasts.
		// The J pulses only give the start J (bootstrap). Without "full" they do not run if a measured J is known: a result of this boot, or a stored result (smol_motor_jstore).
		const bool full = (args != NULL) && (0 == strcmp(args, "full"));
		if ((args != NULL) && (args[0] != '\0') && !full) {
			warn_println("usage: id_dyn [full] (full: also the J pulses when a measured J is known)");
			return true;
		}
		bool jp = true;
		if (!full) {
			if ((_p.j > 0.0f) && (_res.j_src >= J_SRC_PULSES))
				jp = false;
			else if ((_p.j <= 0.0f) && _j_from_store())
				jp = false;
			if (!jp)
				info_println("motor dyn: id_dyn: no J pulses, start J %.2f g cm^2 from: %s (id_dyn full: with the J pulses)", 1e7 * (double)_p.j, _j_src_names[_res.j_src]);
		}
		dyn_stage_t l[16] = {ST_SPIN, ST_JPULSE, ST_SPEED, ST_RAMPS};
		uint32_t n = 4;
		if (!jp) {
			l[1] = ST_SPEED;
			l[2] = ST_RAMPS;
			n = 3;
		}
		_seq.jp_band[0] = _seq.jp_band[1] = 0.0f;
		_seq.rp_band[0] = _seq.rp_band[1] = 0.0f;
		_seq.jp_i0[0] = _seq.jp_i0[1] = 0.0f;
		_seq.rp_rate = 0.0f;
		for (uint32_t i = 0; i < _seq.coast_reps; ++i) {
			l[n++] = ST_COAST_F;
			l[n++] = ST_COAST_B;
		}
		_seq_start(l, n);
	}
	else if (!strcmp(cmd, "dyn_jstore")) {
		// dyn_jstore: print the stored J results. dyn_jstore clear <pulses|ramps|all>: delete records (the file write follows when the loop is off).
		// dyn_jstore load: read the file again (the J in use does not change)
		if ((args == NULL) || (args[0] == '\0'))
			smol_motor_jstore_print();
		else if (!strcmp(args, "clear pulses"))
			smol_motor_jstore_clear(SMOL_JSTORE_PULSES);
		else if (!strcmp(args, "clear ramps"))
			smol_motor_jstore_clear(SMOL_JSTORE_RAMPS);
		else if (!strcmp(args, "clear all"))
			smol_motor_jstore_clear(-1);
		else if (!strcmp(args, "load"))
			smol_motor_jstore_load();
		else
			warn_println("usage: dyn_jstore [clear pulses|clear ramps|clear all|load]");
		info_println("motor dyn: J in use %.2f g cm^2 (sd %.2f), from: %s", 1e7 * (double)_p.j, 1e7 * (double)_p.j_sd, _j_src_names[_res.j_src]);
	}
	else if (!strcmp(cmd, "dyn_pstore")) {
		// dyn_pstore: the state of the stored motor model. dyn_pstore load: read the file again and use it. dyn_pstore clear: delete the file and use the default model.
		const bool idle = !_seq.active && !smol_motor_id_sequence_active() && (smol_servo_loop_state() == SMOL_LOOP_OFF);
		if ((args == NULL) || (args[0] == '\0'))
			_pstore_print_state();
		else if (!idle)
			err_println("motor model store: dyn_pstore %s only while no test runs and the loop is off", args);
		else if (!strcmp(args, "load"))
			smol_motor_dyn_pstore_load();
		else if (!strcmp(args, "clear"))
			_pstore_clear();
		else
			warn_println("usage: dyn_pstore [load|clear]");
	}
	else if (!strcmp(cmd, "dyn_dump")) {
		if (!smol_cal_mem_is(SMOL_CAL_MEM_DYN)) {
			warn_println("motor dyn: no data (the calibration memory holds the data of another test)");
			return true;
		}
		// dyn_dump [step] [count]: the angle samples of the last coast (counts, INL removed), each step-th sample, the first count samples (default all)
		double v[2] = {10, 0};
		_args_f(args, v, 2);
		const uint32_t st = (v[0] >= 1.0) ? (uint32_t)v[0] : 1u;
		const uint32_t nd = ((v[1] >= 1.0) && ((uint32_t)v[1] < _d.coast_n)) ? (uint32_t)v[1] : _d.coast_n;
		info_println("motor dyn: coast dump: %" PRIu32 " samples, raw0 %" PRIu32 ", INL0 %.2f counts, np %u, theta0 %.5f rev", _d.coast_n, _d.coast_raw0, _d.coast_inl0, (unsigned)_p.np, (double)_p.theta0);
		for (uint32_t i = 0; i < nd; i += st)
			info_println("motor dyn: coast %4" PRIu32 " %.2f", i, _coast[i]);
	}
	else if (!strcmp(cmd, "dyn_speed_dump")) {
		if (!smol_cal_mem_is(SMOL_CAL_MEM_DYN)) {
			warn_println("motor dyn: no data (the calibration memory holds the data of another test)");
			return true;
		}
		// dyn_speed_dump: the trace of the last speed levels or torque map (id_trace 1). Channels: see _trc.
		uint32_t n_tr = 0u;
		for (uint32_t s = 0; s < DYN_TR_SEG; ++s)
			n_tr += _tr_cnt[s];
		if (n_tr == 0u)
			warn_println("motor dyn: speed dump: no trace recorded (id_trace 1 before the speed levels or the torque map)");
		info_println("motor dyn: speed dump: %u segments, %u bins, loop %.0f Hz, VBUS %.3f V, cc/V %.3f, np %u, theta0 %.5f rev, t_adv %.3g s, base A %.5f B %.5f C %.5f A, terminals a %u b %u c %u",
			DYN_TR_SEG, DYN_TR_N, DYN_FLOOP, _p.vbus, _k.cc_per_v, (unsigned)_p.np, _p.theta0, _k.t_out, 0.5f * (_d.base[0][0] + _d.base[0][1]), 0.5f * (_d.base[1][0] + _d.base[1][1]), 0.5f * (_d.base[2][0] + _d.base[2][1]), (unsigned)_k.ta, (unsigned)_k.tb, (unsigned)_k.tc);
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
		if (!smol_cal_mem_is(SMOL_CAL_MEM_DYN)) {
			warn_println("motor dyn: no data (the calibration memory holds the data of another test)");
			return true;
		}
		// dyn_spin_dump: the bins of the last spin test, at constant speed only. Per bin: the bin number, then for forward and back: samples, mean q1, mean q2 (A).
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
			warn_println("usage: dyn_set <phases|seq|det_h|shared|np|r|r_dt|l_mh|psi_mwb|theta0_deg|t_adv_us|tau_c_mnm|b_mnms|tau_ci_mnm|b_i_mnms|j_gcm2|i_max|f_i|f_w|id_run_ma|skew|pwm_rip|kf|inl> <value> (not while a test runs; inl clears the INL)");
		else
			_print_param();
	}
	else
		return false;
	return true;
}
