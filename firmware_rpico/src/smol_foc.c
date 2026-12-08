#include "smol_foc.h"

#include "smol_ctl.h"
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
#include "hardware/timer.h"
#include "pico.h"

#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/**
 * FOC servo. See smol_foc.h and notes/foc-servo.md.
 *
 * Controller: the shared LQG controller (smol_ctl.c, its header comment has the model, the frames, the output and the timing). This file has the mode logic:
 * the settle and the current baseline, the setpoints, the trajectory, the motion queue, the feedforward selection, the faults, the status windows and the trace.
 * Units on core 1: position in encoder counts (16384 per turn, integer part and fraction), trajectory speed in counts per loop, estimated speed in rad/s (mechanical).
 *
 * Core 1 rules (smol_foc_step and its helpers): RAM only, float only, no libm, no memset or memcpy (tools/check_core1_ram.py).
 * Core 0 to core 1: the parameters (_k, smol_ctl_k) only while the state is not CONTROL. The setpoints with a sequence lock (_cmd_seq odd: core 0 writes).
 */

#define FOC_FLOOP ((float)SMOL_SERVO_LOOP_FREQ_HZ)
#define FOC_CPT (16384u)
#define FOC_TWO_PI (6.28318530718f)
// counts per loop for 1 rad/s (1 / smol_ctl k_w): a multiplication, no division in the loop
#define FOC_W_TO_V ((float)FOC_CPT / (FOC_TWO_PI * FOC_FLOOP))
// reference plan (notes/stage2-lqg-plan.md 1.33): the trajectory runs FOC_LEAD loops ahead of the control. The control uses the entry of its own loop,
// the inductive voltage feedforward also the next FOC_LEAD entries. Ring of 4 entries (index & 3).
// FOC_LEAD 3: the position mode and the speed mode set the central differences of an entry when the next entry is written (M4 of servo-timing-analysis-2026-12-03.md),
// thus the preview entries e1 and e2 are complete.
#define FOC_LEAD 3u
#define FOC_LEAD_NS ((uint32_t)((double)FOC_LEAD * 1.0e9 / (double)SMOL_SERVO_LOOP_FREQ_HZ + 0.5))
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
#define FOC_WIN_F (18u)
// trace: samples of FOC_TRACE_COLS values (1536 samples)
#define FOC_TRACE_N (1536u)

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
// LQG tuning of the shared controller (smol_ctl.h): the defaults of smol_ctl.h
static smol_ctl_cfg_t _lqg = SMOL_CTL_CFG_DEFAULT;

void smol_foc_enc_defaults(void) {
	if (smol_enc_type() == SMOL_ENC_QUAD) {
		_lqg.kf_x = smol_enc_step_counts() / sqrtf(12.0f);
		_lqg.kf_xs = 0.0f;
	}
}
static struct {
	// limits: i_q (A), trajectory speed (rev/s) and acceleration (rev/s^2), jerk of the speed ramp (rev/s^3, 0: no limit), following error (rev), speed trip (rev/s)
	float i_max;
	float v_max;
	float a_max;
	float jerk;
	float follow;
	float w_trip;
	// central differences of w_ref and acc in the position mode and the speed mode (FOC_LEAD, servo-timing-analysis-2026-12-03.md M4)
	bool cdiff;

	// status window, loops
	uint32_t win_loops;
} _cfg = {
	.i_max = 1.0f,
	// at 20 V, |u| max is approx. 4.6 V: 3 rev/s is at the voltage limit (17HS16 sim, psi_m 4.5 mWb)
	.v_max = 2.5f,
	.a_max = 50.0f,
	// speed steps without a jerk limit change the current by the full acceleration current in one loop: audible clicks (stage2-lqg-plan.md 1.24, 1.25)
	.jerk = 100000.0f,
	.follow = 0.25f,
	.w_trip = 8.0f,
	.cdiff = true,
	.win_loops = 2000u,
};

// true after foc_set i_max: _cfg.i_max applies, not the config motor_i_rated_ma (RAM only, a reboot clears it)
static bool _i_max_set = false;

/**
 * The current demand limit of the FOC servo (amplitude of the current vector, the peak current of each phase), A:
 * foc_set i_max if set, else the config motor_i_rated_ma, else the default _cfg.i_max. The config motor_i_rated_ma is also the upper limit of foc_set i_max.
 * src: the source, for the log. The motor power limit of the PD contract applies too (_p_max_pd).
 */
static float _i_max_eff(const char** src) {
	const float rated = smol_config_motor_i_rated(0.0f);
	if (_i_max_set) {
		if ((rated > 0.0f) && (_cfg.i_max > rated)) {
			*src = "foc_set, limit config motor_i_rated_ma";
			return rated;
		}
		*src = "foc_set";
		return _cfg.i_max;
	}
	if (rated > 0.0f) {
		*src = "config motor_i_rated_ma";
		return rated;
	}
	*src = "default, config motor_i_rated_ma not set";
	return _cfg.i_max;
}

// the motor power limit of the running servo: the PD contract (mV, mA) of the last limit
static struct {
	uint32_t mv;
	uint32_t ma;
} _ipd;

/**
 * The motor power limit from the PD contract in effect (smol_motor_dyn_p_avail: contract power minus the board power), to smol_ctl_set_p_max.
 * Core 1 limits the current demand in each loop so that the motor power kp R i^2 + kt w i stays in this limit (smol_ctl_control).
 * at_start: the log line of foc_start, else the warning of a contract change.
 */
static void _p_max_pd(bool at_start) {
	_ipd.mv = smol_usb_pd_contract_mv();
	_ipd.ma = smol_usb_pd_contract_ma();
	const float p = smol_motor_dyn_p_avail();
	const bool r_ok = smol_ctl_set_p_max(p);
	if (!r_ok)
		warn_println("foc: model R not known: no motor power limit");
	else if (!(p > 0.0f))
		warn_println("foc: no PD contract current: no motor power limit");
	else if (at_start)
		info_println("foc: motor power limit %.2f W (PD contract %" PRIu32 " mV %" PRIu32 " mA, minus %.2f W board power)", p, _ipd.mv, _ipd.ma, SMOL_MOTOR_DYN_BOARD_W);
	else
		warn_println("foc: PD contract now %" PRIu32 " mV %" PRIu32 " mA: motor power limit %.2f W", _ipd.mv, _ipd.ma, p);
}

// derived values for core 1 (core 0 writes them before the CONTROL request). The controller parameters: smol_ctl_k.
static struct {
	bool ready;
	// counts per loop, counts per loop^2, counts per loop^3 (no limit: 2 a_max), counts, rad/s
	float v_max;
	float a_max;
	float jerk;
	float follow;
	float w_trip;
	bool cdiff;
} _k;

// the shared controller (smol_ctl.h): parameters and state (short names in this file)
#define _ck smol_ctl_k
#define _cs smol_ctl_s

// setpoint from core 0 (sequence lock)
static volatile uint32_t _cmd_seq;
static volatile uint32_t _cmd_type;
static volatile float _cmd_f;
static volatile int32_t _cmd_x;

// status windows: [0] loops, [1] sum e_x, [2] sum e_x^2, [3] max |e_x|, [4] sum w (rad/s), [5] sum i_q ref, [6] sum i_q, [7] sum i_d, [8] sum |u|, [9] position (counts from the start), [10] target (counts from the start), [11] trajectory speed (rev/s),
// [12] sum i1, [13] sum i2 (winding currents in the fixed frame), [14] sum of the estimated load i_l, [15] sum of the estimated q voltage error v_e, [16] sum of delta (the print adds 1: a sum of values near 1 loses the delta resolution in long windows), [17] sum of the estimated d voltage error v_ed
// Core 1 accumulates in the slot _win_count % FOC_WIN_RING and sets the next slot to zero, one element per loop (constant work in each loop, _win_add).
// At the window end core 1 only increments _win_count. Core 0 reads a slot after _win_count (DMB), at most FOC_WIN_RING - 2 windows back.
static float _win_f[FOC_WIN_RING][FOC_WIN_F];
static volatile uint32_t _win_sat[FOC_WIN_RING];
static volatile uint32_t _win_bad[FOC_WIN_RING];
static volatile uint32_t _win_mode[FOC_WIN_RING];
// loops since foc_start at the end of the window
static volatile uint32_t _win_n[FOC_WIN_RING];
static volatile uint32_t _win_count;
static volatile uint32_t _win_loops;

// trace: x_ref, x (counts from the trace start, the estimate of this loop before the prediction: x = x_ref - ex), w (rad/s), i_q ref, i_q (A), J / J_0 (1 + delta, negative in the stick state of the filter),
// the encoder angle (counts from the trace start, INL removed, at the encoder time: t_enc before x), the parts of i_q ref (A): acceleration feedforward, detent and ripple feedforward, friction feedforward, load estimate i_l,
// i_d (A, the current filter, the same time as i_q), the measurement of terminals 0, 1, 2 (A, smol_ctl_state_t.tz: the z of the current filter, their sum is the sum of the 3 sense errors),
// the compare values of terminals 0, 1, 2 at their samples of this loop (one column each, an integer: cc0 + 2048 cc1 + 4194304 ok, cc0 and cc1 of samples 0 and 1 (smol_isense_sel_t, 2047: off), ok: the valid samples, 1 sample 0, 2 sample 1),
// the online offset estimate o1, o2 (A, fixed frame, smol_ctl_state_t, 0 with off_est 0),
// the electrical angle at the mean sample time t_m of the terminal measurements (smol_ctl_state_t.tm_ph / 256, an integer: 2^24 = one electrical turn, absolute: theta0 removed).
// i_q ref minus these parts is the LQR feedback (plus the hold integrator, if hold_ki > 0). Core 0 arms it, core 1 starts at the next setpoint (or at once) and records each _tr_dec-th loop.
// Core 1 writes the sample of each loop (constant work, _trace_add): to slot _tr_n while the trace runs, else to the spare slot FOC_TRACE_N. Core 1 owns _tr_n (it sets 0 at the start).
#define FOC_TRACE_COLS (21u)
static float _tr[FOC_TRACE_N + 1][FOC_TRACE_COLS];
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
	// sum for the current baseline of each sample (A, smol_ctl_s.base)
	float base_sum[SMOL_SERVO_PHASES][2];
	float base_sq[SMOL_SERVO_PHASES][2];
	uint32_t base_n;
	bool win_set;
	uint32_t win0;
	int32_t still_ref;
	float still_f;
	float win_ang;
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
	// trajectory (FOC_LEAD loops ahead of the control): reference position xr_i + xr_f (counts), speed v (counts per loop), acceleration (counts per loop^2)
	int32_t xr_i;
	float xr_f;
	float v;
	float acc;
	// reference of this loop (the entry of the plan ring for the control): position, speed, acceleration
	int32_t xd_i;
	float xd_f;
	float vd;
	float accd;
	// plan ring: index of the entry of this loop
	uint32_t rk;
	// controller
	float iq_last;
	uint32_t sat;
	// status window: saturated loops since the start, the counts of w_sat and of the encoder errors (smol_ctl_s.w_bad) at the window start, the next element to set to zero
	uint32_t w_sat;
	uint32_t sat0, bad0;
	uint32_t wz;
	// trace
	bool tr_on;
	uint32_t tr_k;
	int32_t tr_x0;
} _s;

// plan ring (see FOC_LEAD): the reference of each loop. t_mot, p_mot: the motion queue time and position (motion mode log).
typedef struct {
	int32_t xr_i;
	float xr_f;
	float v;
	float acc;
	uint32_t t_mot;
	int64_t p_mot;
} foc_ref_t;
static foc_ref_t _rf[4];

/**
 * Core 1 helpers (the same as smol_ctl.c)
 */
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

static void __not_in_flash_func(_fault)(foc_fault_t f, float v, smol_bridge_out_t* out) {
	_s.fault_v = v;
	_s.fault = f;
	_s.phase = FOC_PH_FAULT;
	smol_bridge_out_off(out);
}

// settle: zero winding voltage (all terminals at 50 % duty) until the rotor is still, then the current baseline. Returns true at the end.
// The baseline is the mean of the last FOC_BASE_LOOPS loops of a window of FOC_SETTLE_LOOPS in which the filtered angle stays within FOC_STILL_COUNTS.
static bool __not_in_flash_func(_settle_step)(uint32_t n, const float amps[SMOL_SERVO_PHASES][2], smol_bridge_out_t* out) {
	smol_ctl_out_uv(out, 0.0f, 0.0f, 0.0f, 0.0f);
	if (_cs.have_ref) {
		if (!_s.win_set) {
			_s.still_ref = _cs.ang;
			_s.still_f = 0.0f;
		}
		_s.still_f += ((float)(_cs.ang - _s.still_ref) - _s.still_f) * (1.0f / FOC_STILL_TAU);
		if (!_s.win_set || (_absf(_s.still_f - _s.win_ang) > FOC_STILL_COUNTS)) {
			_s.win_set = true;
			_s.win0 = n;
			_s.win_ang = _s.still_f;
			_s.base_n = 0;
			for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
				_s.base_sum[p][0] = _s.base_sum[p][1] = 0.0f;
				_s.base_sq[p][0] = _s.base_sq[p][1] = 0.0f;
			}
		}
	}
	const uint32_t k = n - _s.win0;
	// baseline of each sample and its variance (the current filter noise, smol_ctl.c): all terminals at cc 625, both samples valid
	if (k >= FOC_SETTLE_LOOPS - FOC_BASE_LOOPS) {
		for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
			for (size_t j = 0; j < 2u; ++j) {
				_s.base_sum[p][j] += amps[p][j];
				_s.base_sq[p][j] += amps[p][j] * amps[p][j];
			}
		}
		_s.base_n += 1u;
	}
	if (_s.win_set && (k + 1u >= FOC_SETTLE_LOOPS)) {
		const float ni = 1.0f / (float)_s.base_n;
		for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
			for (size_t j = 0; j < 2u; ++j) {
				const float mu = _s.base_sum[p][j] * ni;
				_cs.base[p][j] = mu;
				_cs.base_var[p][j] = __builtin_fmaxf(_s.base_sq[p][j] * ni - mu * mu, 0.0f);
			}
		}
		return true;
	}
	if (n + 1u >= FOC_SETTLE_MAX)
		_fault(FOC_FAULT_SETTLE, 0.0f, out);
	return false;
}

// reference to the current estimate (start, and the mode changes): position = the estimated angle, speed = the estimated speed (limit v_max)
// The plan entries of this loop and of the next loop: the estimate moved on at the speed v. The trajectory state: the reference of the next loop.
static void __not_in_flash_func(_ref_to_est)(void) {
	const float v = _clampf(_cs.w * FOC_W_TO_V, _k.v_max);
	for (uint32_t j = 0; j < FOC_LEAD; ++j) {
		const float xf = _cs.est_f + (float)j * v;
		int32_t ki = (int32_t)xf;
		if (xf < (float)ki)
			ki -= 1;
		foc_ref_t* const e = &_rf[(_s.rk + j) & 3u];
		e->xr_i = _cs.est_i + ki;
		e->xr_f = xf - (float)ki;
		e->v = v;
		e->acc = 0.0f;
		e->t_mot = 0u;
		e->p_mot = 0;
		_s.xr_i = e->xr_i;
		_s.xr_f = e->xr_f;
	}
	_s.v = v;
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
				_s.xt = _cs.est_i;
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

// status window: the same work in each loop (no copy at the window end, see _win_f)
static void __not_in_flash_func(_win_add)(float ex, float wm, float iq_ref, float iq, float id, float um, float i1, float i2) {
	const uint32_t wc = _win_count;
	const uint32_t slot = wc % FOC_WIN_RING;
	float* const wa = _win_f[slot];
	wa[0] += 1.0f;
	wa[1] += ex;
	wa[2] += ex * ex;
	const float ax = _absf(ex);
	wa[3] = (ax > wa[3]) ? ax : wa[3];
	wa[4] += wm;
	wa[5] += iq_ref;
	wa[6] += iq;
	wa[7] += id;
	wa[8] += um;
	// the end values: the values of the last loop of the window
	wa[9] = (float)(_cs.est_i - _s.x0) + _cs.est_f;
	wa[10] = (float)(_s.xt - _s.x0);
	wa[11] = _s.vd * (FOC_FLOOP / (float)FOC_CPT);
	wa[12] += i1;
	wa[13] += i2;
	wa[14] += _cs.kl;
	wa[15] += _cs.ve;
	wa[16] += _cs.dj;
	wa[17] += _cs.ved;
	_win_sat[slot] = _s.w_sat - _s.sat0;
	_win_bad[slot] = _cs.w_bad - _s.bad0;
	_win_mode[slot] = (uint32_t)_s.mode;
	_win_n[slot] = _s.n;
	// one element of the next slot to zero: a window has at least 100 loops, thus the next slot is zero at the window end
	const uint32_t z = _s.wz;
	_win_f[(wc + 1u) % FOC_WIN_RING][z] = 0.0f;
	_s.wz = (z + 1u < FOC_WIN_F) ? (z + 1u) : 0u;
	// window end: the next slot becomes the accumulator
	const bool end = (wa[0] >= (float)_win_loops);
	_s.sat0 = end ? _s.w_sat : _s.sat0;
	_s.bad0 = end ? _cs.w_bad : _s.bad0;
	__dmb();
	_win_count = wc + (uint32_t)end;
}

// trace: the same work in each loop (see _tr). Slot n keeps the sample of the loop with tr_k == 0, then n advances.
static __force_inline uint32_t _tr_cc(uint32_t cc) {
	return (cc < 2047u) ? cc : 2047u;
}

static void __not_in_flash_func(_trace_add)(float ex, float wm, float iq_ref, float iq, float i_a, float i_det, float i_fr, float id, const smol_isense_sel_t* sel) {
	const uint32_t n = _tr_n;
	const bool on = _s.tr_on;
	float* const t = _tr[on ? n : FOC_TRACE_N];
	// x of this loop (the same time as x_ref and ex): smol_ctl_control() ends with the prediction, so _cs.est_* is then the estimate of the next loop.
	// In the speed and torque modes ex is 0 and x_ref is the estimate.
	const float xr = (float)(_s.xd_i - _s.tr_x0) + _s.xd_f;
	t[0] = xr;
	t[1] = xr - ex;
	t[2] = wm;
	t[3] = iq_ref;
	t[4] = iq;
	const float jj = 1.0f + _cs.dj;
	t[5] = _cs.stk ? -jj : jj;
	t[6] = (float)(_cs.ang - _s.tr_x0) - _cs.inl_m;
	t[7] = i_a;
	t[8] = i_det;
	t[9] = i_fr;
	t[10] = _cs.kl;
	t[11] = id;
	t[12] = _cs.tz[0];
	t[13] = _cs.tz[1];
	t[14] = _cs.tz[2];
	// exact in a float: the integer is less than 2^24
#pragma GCC unroll 3
	for (uint32_t p = 0; p < SMOL_SERVO_PHASES; ++p)
		t[15u + p] = (float)(_tr_cc(sel->cc0[p]) | (_tr_cc(sel->cc[p][p]) << 11) | ((uint32_t)(sel->ok[p] & 3u) << 22));
	t[18] = _cs.o1;
	t[19] = _cs.o2;
	t[20] = (float)(_cs.tm_ph >> 8);
	const uint32_t k = _s.tr_k;
	const uint32_t adv = (on && (k == 0u)) ? 1u : 0u;
	_s.tr_k = (on && (k + 1u < _tr_dec)) ? (k + 1u) : 0u;
	const uint32_t n1 = n + adv;
	_s.tr_on = on && (n1 < FOC_TRACE_N);
	__dmb();
	_tr_n = n1;
}

void __not_in_flash_func(smol_foc_step)(const float amps[SMOL_SERVO_PHASES][2], const smol_isense_sel_t* sel, smol_bridge_out_t* out, uint32_t mag_raw) {
	if (!_k.ready || (_s.phase == FOC_PH_FAULT)) {
		smol_bridge_out_off(out);
		return;
	}
	const uint32_t n = _s.n;
	_s.n = n + 1u;
	smol_ctl_enc_update(mag_raw);
	SMOL_LOOP_GPIO_MARK();
	if (_cs.bad_run > FOC_ENC_BAD_MAX) {
		_fault(FOC_FAULT_ENCODER, (float)_cs.bad_run, out);
		return;
	}
	if (_s.phase == FOC_PH_SETTLE) {
		if (_settle_step(n, amps, out)) {
			_s.phase = FOC_PH_RUN;
			smol_ctl_kf_init();
			_s.x0 = _cs.est_i;
			_s.mode = FOC_POS;
			_s.xt = _cs.est_i;
			_ref_to_est();
		}
		return;
	}
	// terminal currents, Clarke, Park, Kalman measurement update (smol_ctl.c)
	smol_ctl_meas_t mi;
	const int p_ab = smol_ctl_measure(amps, sel, FOC_ABORT_A, &mi);
	SMOL_LOOP_GPIO_MARK();
	if (p_ab >= 0) {
		_fault(FOC_FAULT_CURRENT, _cs.a[p_ab], out);
		return;
	}
	const float wm = _cs.w;
	if (_absf(wm) > _k.w_trip) {
		_fault(FOC_FAULT_SPEED, wm, out);
		return;
	}
	if (_take_cmd() && _tr_arm) {
		_tr_arm = false;
		_s.tr_on = true;
		_s.tr_k = 0u;
		_tr_n = 0u;
	}
	if (_tr_now) {
		_tr_now = false;
		_s.tr_on = true;
		_s.tr_k = 0u;
		_tr_n = 0u;
	}
	_s.tr_x0 = (_s.tr_on && (_tr_n == 0u) && (_s.tr_k == 0u)) ? _cs.est_i : _s.tr_x0;

	// reference
	float ex = 0.0f;
	uint32_t t_mot = 0;
	int64_t p_mot = 0;
	if (_s.mode == FOC_MOTION) {
		// the motion queue at the state time of this loop (bus time)
		t_mot = smol_usb_time_bus_ns32_safe(smol_servo_loop_start_clocks()) + (uint32_t)_ck.t_ref_ns + FOC_LEAD_NS;
		float mv, ma;
		smol_motion_step(t_mot, &p_mot, &mv, &ma);
		const int64_t x = _s.org + p_mot;
		_s.xr_i = (int32_t)(x >> 16);
		_s.xr_f = (float)(uint32_t)(x & 0xffff) * (1.0f / 65536.0f);
		_s.v = mv;
		_s.acc = ma;
		_s.xt = _s.xr_i;
	}
	else if (_s.mode == FOC_POS)
		_traj_step();
	else if (_s.mode == FOC_SPEED) {
		// jerk limited ramp: the target acceleration at = sign(e) min(a_max, a_s), a_s: the acceleration that a ramp down with the jerk limit ends at w_set
		// (discrete: the speed change of the ramp down from a is a^2 / 2j + a / 2). The acceleration moves to at by at most jerk per loop. The last step ends at w_set.
		const float e = _s.w_set - _s.v;
		const float ae = _absf(e);
		const float jm = _k.jerk;
		const float as = __builtin_fminf(_sqrt(2.0f * jm * ae + 0.25f * jm * jm) - 0.5f * jm, _k.a_max);
		const float at = __builtin_copysignf(as, e);
		float a = _s.acc + _clampf(at - _s.acc, jm);
		a = ((a * e > 0.0f) && (_absf(a) > ae)) ? e : a;
		_s.v += a;
		_s.acc = a;
		_s.xr_i = _cs.est_i;
		_s.xr_f = _cs.est_f;
	}
	else {
		_s.v = 0.0f;
		_s.acc = 0.0f;
		_s.xr_i = _cs.est_i;
		_s.xr_f = _cs.est_f;
	}
	// plan ring: the new entry (FOC_LEAD loops ahead), the entry of this loop for the control, the next entries for the preview
	const uint32_t rk = _s.rk;
	{
		foc_ref_t* const e = &_rf[(rk + FOC_LEAD) & 3u];
		e->xr_i = _s.xr_i;
		e->xr_f = _s.xr_f;
		e->v = _s.v;
		e->acc = _s.acc;
		e->t_mot = t_mot;
		e->p_mot = p_mot;
		// central differences (M4). Position mode: x_n = x_n-1 + v_n, thus v_n is the speed at t_n - T/2 and acc_n = v_n - v_n-1 the acceleration at t_n - T.
		// The entry before the new one gets w = (v_n-1 + v_n) / 2 and acc = acc_n. Speed mode: v_n is the speed at t_n, acc_n the change from t_n-1:
		// the entry before gets acc = (acc_n-1 + acc_n) / 2. The motion mode has exact values.
		foc_ref_t* const ep = &_rf[(rk + FOC_LEAD - 1u) & 3u];
		const bool m_pos = _k.cdiff && (_s.mode == FOC_POS), m_spd = _k.cdiff && (_s.mode == FOC_SPEED);
		const float vc = 0.5f * (ep->v + _s.v);
		const float ac = 0.5f * (ep->acc + _s.acc);
		ep->v = m_pos ? vc : ep->v;
		ep->acc = m_pos ? _s.acc : (m_spd ? ac : ep->acc);
	}
	_s.rk = (rk + 1u) & 3u;
	const foc_ref_t* const e0 = &_rf[rk];
	const foc_ref_t* const e1 = &_rf[(rk + 1u) & 3u];
	const foc_ref_t* const e2 = &_rf[(rk + 2u) & 3u];
	const bool pos_ref = (_s.mode == FOC_MOTION) || (_s.mode == FOC_POS);
	// speed and torque modes: the reference position is the estimate (ex 0)
	_s.xd_i = pos_ref ? e0->xr_i : _cs.est_i;
	_s.xd_f = pos_ref ? e0->xr_f : _cs.est_f;
	_s.vd = e0->v;
	_s.accd = e0->acc;
	if (pos_ref) {
		ex = (float)(_s.xd_i - _cs.est_i) + (_s.xd_f - _cs.est_f);
		if (_absf(ex) > _k.follow) {
			_fault(FOC_FAULT_FOLLOW, ex, out);
			return;
		}
	}

	// output frame of this loop, feedforward: detent and ripple (all modes). The module adds the friction (not in the torque mode), then the LQR law, the output and the Kalman prediction (smol_ctl.c).
	SMOL_LOOP_GPIO_MARK();
	smol_ctl_frame();
	const float y_det = smol_ctl_det_y();
	SMOL_LOOP_GPIO_MARK();
	const bool torque = (_s.mode == FOC_TORQUE);
	const float w_ref = _s.vd * _ck.k_w;
	const float pv[4] = {e1->acc, e2->acc, e1->v * _ck.k_w, e2->v * _ck.k_w};
	smol_ctl_res_t r;
	smol_ctl_control(torque, _s.iq_set + y_det, _s.accd, ex, w_ref, y_det, pv, out, &r);
	SMOL_LOOP_GPIO_MARK();
	const float i_dem = r.i_dem;
	_s.iq_last = i_dem;
	_s.w_sat += r.sat ? 1u : 0u;

	_win_add(ex, wm, i_dem, mi.iq, mi.id, r.um, mi.i1, mi.i2);
	_trace_add(ex, wm, i_dem, mi.iq, r.i_a, y_det, r.i_fr, mi.id, sel);
	if (_s.mode == FOC_MOTION)
		smol_motion_core1_log(e0->t_mot, e0->p_mot, ex, i_dem);
	SMOL_LOOP_GPIO_MARK();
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

static void _print_cfg(void) {
	info_println("foc: config: LQR lqr_i %.3f A, lqr_x %.1f counts, lqr_w %.2f rev/s, lqr_u %.2f V. Kalman kf_v %.3f V, kf_t %.3f A, kf_l %.2f A/sqrt(s), kf_e %.3f V/sqrt(s), kf_i %.3f A, kf_b %.3f A/sqrt(s), kf_x %.2f counts, kf_xs %.1f us, kf_j %.3f /sqrt(s), j_sd %.2f",
		_lqg.lqr_i, _lqg.lqr_x, _lqg.lqr_w, _lqg.lqr_u, _lqg.kf_v, _lqg.kf_t, _lqg.kf_l, _lqg.kf_e, _lqg.kf_i, _lqg.kf_b, _lqg.kf_x, _lqg.kf_xs, _lqg.kf_j, _lqg.j_sd);
	const char* i_src = "";
	const float i_max = _i_max_eff(&i_src);
	info_println("foc: config: i_max %.2f A (%s, the motor power limit of the PD contract applies too), v_max %.2f rev/s, a_max %.1f rev/s^2, jerk %.0f rev/s^3, cdiff %d, follow %.3f rev, w_trip %.1f rev/s, det_ff %d, rip_ff %d, drag_ff %d, j_adapt %d, j_gate %.2f rev/s, emf_a %d, l_ff %.2f, off_est %d (tau %.2f s, from %.1f Hz el., gate %d, src %d), j_cal %d, j_an %.0f rev/s^2, j_wth %.2f rev/s, j_ww %.2f rev/s, j_lo %.1f, stick %d (k %.2f, y %.1f counts, hold_ki %.2f A/s per count, hold_tau %.1f ms, hold_tol %.2f counts), pulse %d (k %.2f, tol %.2f counts, settle %.1f ms), i_delay %d, skew %d, pwm_rip %d, window %.0f ms",
		i_max, i_src, _cfg.v_max, _cfg.a_max, _cfg.jerk, (int)_cfg.cdiff, _cfg.follow, _cfg.w_trip, (int)_lqg.det_ff, (int)_lqg.rip_ff, (int)_lqg.drag_ff, (int)_lqg.j_adapt, (double)_lqg.j_gate, (int)_lqg.emf_a, (double)_lqg.l_ff, (int)_lqg.off_est, (double)_lqg.off_tau, (double)_lqg.off_wmin, _lqg.off_gate, _lqg.off_src, (int)_lqg.j_cal, (double)_lqg.j_an, (double)_lqg.j_wth, (double)_lqg.j_ww, (double)_lqg.j_lo, (int)_lqg.stick, (double)_lqg.stick_k, (double)_lqg.stick_y, (double)_lqg.hold_ki, (double)_lqg.hold_tau, (double)_lqg.hold_tol, (int)_lqg.pulse, (double)_lqg.pulse_k, (double)_lqg.pulse_tol, (double)_lqg.pulse_ms, (int)_lqg.i_delay, (int)_lqg.skew, (int)_lqg.pwm_rip, 1e3f * (float)_cfg.win_loops / FOC_FLOOP);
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
		if (smol_enc_type() == SMOL_ENC_QUAD)
			err_println("foc: theta0 is not known: the quadrature encoder needs an angle alignment after each boot (enc_align; foc_start does it when theta0 is not known)");
		else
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
	_k.ready = false;
	__dmb();
	// parameters and LQG gains of the shared controller (smol_ctl.c)
	if (smol_ctl_prepare(&m, &_lqg, vb, "foc") != 0)
		return -1;
	const char* i_src = "";
	_ck.i_max = _i_max_eff(&i_src);
	info_println("foc: current limit %.2f A (%s)", _ck.i_max, i_src);
	_p_max_pd(true);
	_k.v_max = _cfg.v_max * (float)FOC_CPT / FOC_FLOOP;
	_k.a_max = _cfg.a_max * (float)FOC_CPT / (FOC_FLOOP * FOC_FLOOP);
	_k.jerk = (_cfg.jerk > 0.0f) ? (_cfg.jerk * (float)FOC_CPT / (FOC_FLOOP * FOC_FLOOP * FOC_FLOOP)) : (2.0f * _k.a_max);
	_k.follow = _cfg.follow * (float)FOC_CPT;
	_k.w_trip = FOC_TWO_PI * _cfg.w_trip;
	_k.cdiff = _cfg.cdiff;
	memset(&_s, 0, sizeof(_s));
	smol_ctl_reset();
	memset(_win_f, 0, sizeof(_win_f));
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
	if (_ck.three)
		snprintf(mstr, sizeof(mstr), "3-phase A %c %c", "ABC"[_ck.tb], "ABC"[_ck.tc]);
	else
		snprintf(mstr, sizeof(mstr), "shared %c", "ABC"[m.shared]);
	info_println("foc: motor: %s, np %" PRIu32 ", R %.3f Ohm, L %.3f mH, psi_m %.4f mWb (k_t %.4f N m/A), theta0 %.2f deg el., t_adv %.1f us, J %.4g kg m^2, tau_ci %.3f mN m, B_i %.4f mN m s",
		mstr, m.np, m.r, 1e3f * m.l, 1e3f * m.psi, _ck.kt, 360.0f * m.theta0, 1e6f * m.t_adv, m.j, 1e3f * m.tau_ci, 1e3f * m.b_i);
	info_println("foc: |u| max %.2f V", _ck.ulim);
	_print_cfg();
	return 0;
}

// foc_start with the quadrature encoder and no theta0 of this boot: the angle alignment runs first, then core 0 starts the servo (smol_foc_core0_run)
static bool _align_then_start = false;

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

static bool _cal_busy(void);
static int _args_f(const char* args, double* v, int n);

static bool _check_run(void) {
	if (_cal_busy())
		return false;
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
	info_println("foc: %.2f s %s: x %.4f rev (target %.4f, v_ref %.3f rev/s), e_x mean %.2f rms %.2f max %.2f counts, w %.3f rev/s, i_q %.1f mA (ref %.1f), i_d %.1f mA, load %.1f mA, v_e %.3f V, v_ed %.3f V, |u| %.2f V, i1 %.1f i2 %.1f mA, sat %" PRIu32 ", enc bad %" PRIu32 ", J %.1f g cm^2",
		t_s, (md < 4u) ? _mode_names[md] : "?", f[9] / (float)FOC_CPT, f[10] / (float)FOC_CPT, f[11], em, er, f[3], f[4] / n / FOC_TWO_PI, 1e3f * f[6] / n, 1e3f * f[5] / n, 1e3f * f[7] / n, 1e3f * f[14] / n, f[15] / n, f[17] / n, f[8] / n, 1e3f * f[12] / n, 1e3f * f[13] / n,
		_win_sat[slot], _win_bad[slot], 1e7f * _ck.j0 * (1.0f + f[16] / n));
}

static void _core0_run(void);
static void _cal_run(void);

void smol_foc_core0_run(void) {
	if (_align_then_start && !smol_motor_dyn_sequence_active() && (smol_servo_loop_state() == SMOL_LOOP_OFF)) {
		_align_then_start = false;
		if (smol_motor_dyn_theta0_valid())
			_start();
		else
			err_println("foc: the angle alignment gave no theta0: the servo does not start");
	}
	_core0_run();
	_cal_run();
	smol_motion_core0_run();
}

bool smol_foc_is_running(void) {
	return _running;
}

void smol_foc_ref(int32_t* xi, float* xf) {
	*xi = *(volatile int32_t*)&_s.xr_i;
	*xf = *(volatile float*)&_s.xr_f;
}

bool smol_foc_motion_request(bool on) {
	if (!_running || (smol_servo_loop_state() != SMOL_LOOP_CONTROL) || (_s.phase != FOC_PH_RUN))
		return false;
	_send_cmd(on ? FOC_CMD_MOTION : FOC_CMD_MOTION_OFF, 0.0f, 0);
	return true;
}

/**
 * theta0 calibration from the d-axis voltage error v_ed (foc_cal_theta0, notes/theta0-ved-board1-2026-12-07.md). Core 0 only: the status windows of core 1.
 * A theta0 error e puts the EMF part psi w_e sin(e) into the d axis. Its sign changes with the direction. A timing error (angle w_e dt) gives a d-axis part
 * psi w_e^2 dt with the same sign in both directions, thus the difference of the two directions is the theta0 error only.
 * One pass: foc_start, speed +v, then -v. At each speed: wait until the reference is at the speed, CAL_SETTLE_S for the slow v_ed estimate (kf_e), then the mean
 * of v_ed, w, i_d over CAL_MEAS_S. e = asin((v_ed(+v) - v_ed(-v)) / (2 psi w_e)), w_e = n_p (w(+v) - w(-v)) / 2. Then speed 0, stop, theta0 - e.
 * The next pass starts with the new theta0 and checks it. The end: |e| <= CAL_TOL_DEG in a pass (its correction is also applied), or the pass limit.
 * An abort (fault, stop, speed error, voltage limit) sets the start theta0 again. The motor model store writes the new theta0 after the end (smol_motor_dyn.c).
 */
#define CAL_SETTLE_S (1.5f)
#define CAL_MEAS_S (2.0f)
#define CAL_TOL_DEG (0.3f)
#define CAL_PASSES (3u)
// the default speed: the EMF at this part of |u| max, and at most this part of v_max and of w_trip
#define CAL_EMF_FRAC (0.5f)
#define CAL_VMAX_FRAC (0.9f)
#define CAL_WTRIP_FRAC (0.6f)
// the measured mean speed: at most this relative error. The stop: speed below this (rev/s).
#define CAL_W_TOL (0.05f)
#define CAL_W_STILL (0.05f)
// time limits: the ramp (in addition to v / a_max), the stop, the start (settle and baseline)
#define CAL_RAMP_EXTRA_S (2.0f)
#define CAL_STOP_S (3.0f)
#define CAL_START_S (5.0f)

typedef enum {
	CAL_OFF = 0,
	CAL_START,
	CAL_RAMP,
	CAL_SETTLE,
	CAL_MEAS,
	CAL_STOP,
	CAL_WAIT_OFF,
} cal_state_t;

static struct {
	cal_state_t st;
	// the speed of the + segment (rev/s, 0: the default at the first start), the segment (0: +v, 1: -v)
	float v;
	uint32_t seg;
	uint32_t pass, passes;
	// windows in this state, and the window counts of the settle and the measurement
	uint32_t nwin, n_settle, n_meas, n_ramp, n_stop;
	// timer at the start of the state CAL_START (us, the time limit of the FOC start)
	uint32_t t0_us;
	// theta0 (rev): at the start of the calibration, and now
	float th_start, th;
	float psi;
	uint32_t np;
	// sums of the window means in the measurement: v_ed (V, both halves), w (rev/s), i_d (A), saturated loops
	float s_ved[2], s_w, s_id;
	uint32_t n_half[2], sat;
	// the results of the segments of this pass: v_ed, w (rev/s), i_d (A), v_ed of the halves
	float ved[2], w[2], id[2], ved_h[2][2];
	// the last error (deg el.)
	float e_deg;
} _cal;

bool smol_foc_cal_active(void) {
	return _cal.st != CAL_OFF;
}

static void _cal_abort(const char* why) {
	err_println("foc: cal theta0: abort in pass %" PRIu32 ": %s. theta0 %.2f deg el. again (the start value)", _cal.pass + 1u, why, 360.0f * _cal.th_start);
	if (smol_servo_loop_state() == SMOL_LOOP_CONTROL)
		smol_servo_loop_request_state(SMOL_LOOP_OFF);
	smol_motor_dyn_set_theta0(_cal.th_start);
	_cal.st = CAL_OFF;
}

static void _cal_speed(float v_rev_s) {
	_send_cmd(FOC_CMD_SPEED, v_rev_s * (float)FOC_CPT / FOC_FLOOP, 0);
	_cal.nwin = 0;
	_cal.st = CAL_RAMP;
}

// the start of a pass: foc_start with the theta0 of the motor model
static void _cal_start_pass(void) {
	_cal.seg = 0;
	if (_start() != 0) {
		_cal_abort("foc_start failed");
		return;
	}
	_cal.t0_us = timer0_hw->timerawl;
	_cal.st = CAL_START;
}

// core 0, each new status window while the calibration runs (f: the window sums, see _win_f)
static void _cal_win(uint32_t slot) {
	const float* const f = _win_f[slot];
	const float n = (f[0] > 0.0f) ? f[0] : 1.0f;
	const float w_m = f[4] / n / FOC_TWO_PI;
	const float vt = (_cal.seg == 0u) ? _cal.v : -_cal.v;
	_cal.nwin += 1u;
	switch (_cal.st) {
		case CAL_RAMP:
			if ((_win_mode[slot] == (uint32_t)FOC_SPEED) && (fabsf(f[11] - vt) <= 1e-3f * fmaxf(1.0f, fabsf(vt)))) {
				_cal.nwin = 0;
				_cal.st = CAL_SETTLE;
			}
			else if (_cal.nwin > _cal.n_ramp)
				_cal_abort("the speed reference does not reach the speed");
			break;
		case CAL_SETTLE:
			if (_cal.nwin >= _cal.n_settle) {
				_cal.nwin = 0;
				_cal.s_ved[0] = _cal.s_ved[1] = _cal.s_w = _cal.s_id = 0.0f;
				_cal.n_half[0] = _cal.n_half[1] = 0u;
				_cal.sat = 0u;
				_cal.st = CAL_MEAS;
			}
			break;
		case CAL_MEAS: {
			const uint32_t h = (_cal.nwin <= _cal.n_meas / 2u) ? 0u : 1u;
			_cal.s_ved[h] += f[17] / n;
			_cal.n_half[h] += 1u;
			_cal.s_w += w_m;
			_cal.s_id += f[7] / n;
			_cal.sat += _win_sat[slot];
			if (_cal.nwin < _cal.n_meas)
				break;
			const uint32_t s = _cal.seg;
			const float nn = (float)(_cal.n_half[0] + _cal.n_half[1]);
			_cal.ved_h[s][0] = _cal.s_ved[0] / (float)(_cal.n_half[0] ? _cal.n_half[0] : 1u);
			_cal.ved_h[s][1] = _cal.s_ved[1] / (float)(_cal.n_half[1] ? _cal.n_half[1] : 1u);
			_cal.ved[s] = (_cal.s_ved[0] + _cal.s_ved[1]) / nn;
			_cal.w[s] = _cal.s_w / nn;
			_cal.id[s] = _cal.s_id / nn;
			info_println("foc: cal theta0: pass %" PRIu32 ", %+.2f rev/s: v_ed %.3f V (halves %.3f, %.3f), w %.3f rev/s, i_d %.1f mA, sat %" PRIu32,
				_cal.pass + 1u, vt, _cal.ved[s], _cal.ved_h[s][0], _cal.ved_h[s][1], _cal.w[s], 1e3f * _cal.id[s], _cal.sat);
			if (_cal.sat > 0u) {
				_cal_abort("the output reached the voltage limit (use a lower speed)");
				break;
			}
			if (fabsf(_cal.w[s] - vt) > CAL_W_TOL * fabsf(vt)) {
				_cal_abort("the mean speed is not at the reference");
				break;
			}
			if (s == 0u) {
				_cal.seg = 1u;
				_cal_speed(-_cal.v);
				break;
			}
			const float odd = 0.5f * (_cal.ved[0] - _cal.ved[1]);
			const float even = 0.5f * (_cal.ved[0] + _cal.ved[1]);
			const float we = (float)_cal.np * FOC_TWO_PI * 0.5f * (_cal.w[0] - _cal.w[1]);
			const float r = odd / (_cal.psi * we);
			if (!(fabsf(r) < 0.5f)) {
				_cal_abort("the d-axis voltage difference is too large (more than 30 deg el.)");
				break;
			}
			_cal.e_deg = asinf(r) * (360.0f / FOC_TWO_PI);
			info_println("foc: cal theta0: pass %" PRIu32 ": odd %.3f V, even %.3f V, error %+.2f deg el., theta0 %.2f -> %.2f deg el.",
				_cal.pass + 1u, odd, even, _cal.e_deg, 360.0f * _cal.th, 360.0f * _cal.th - _cal.e_deg);
			_send_cmd(FOC_CMD_SPEED, 0.0f, 0);
			_cal.nwin = 0;
			_cal.st = CAL_STOP;
			break;
		}
		case CAL_STOP:
			if ((f[11] == 0.0f) && (fabsf(w_m) < CAL_W_STILL)) {
				smol_servo_loop_request_state(SMOL_LOOP_OFF);
				_cal.st = CAL_WAIT_OFF;
			}
			else if (_cal.nwin > _cal.n_stop)
				_cal_abort("the rotor does not stop");
			break;
		default:
			break;
	}
}

// core 0, each main loop after _core0_run: the states without windows (start, stop), and the end of the FOC (fault, stop)
static void _cal_run(void) {
	switch (_cal.st) {
		case CAL_OFF:
			return;
		case CAL_START:
			if (!_running) {
				_cal_abort("the FOC start failed");
				return;
			}
			if (_s.phase == FOC_PH_RUN) {
				if (!(_cal.v > 0.0f)) {
					// the default speed: the EMF at CAL_EMF_FRAC of |u| max, and the limits of v_max and w_trip
					const float v_emf = CAL_EMF_FRAC * _ck.ulim / (_cal.psi * (float)_cal.np * FOC_TWO_PI);
					_cal.v = fminf(v_emf, fminf(CAL_VMAX_FRAC * _cfg.v_max, CAL_WTRIP_FRAC * _cfg.w_trip));
					info_println("foc: cal theta0: speed %.2f rev/s (EMF %.2f V, |u| max %.2f V)", _cal.v, _cal.psi * (float)_cal.np * FOC_TWO_PI * _cal.v, _ck.ulim);
				}
				const float tw = (float)_cfg.win_loops / FOC_FLOOP;
				_cal.n_settle = (uint32_t)ceilf(CAL_SETTLE_S / tw);
				_cal.n_meas = (uint32_t)ceilf(CAL_MEAS_S / tw);
				if (_cal.n_meas < 2u)
					_cal.n_meas = 2u;
				_cal.n_ramp = (uint32_t)ceilf((2.0f * _cal.v / _cfg.a_max + CAL_RAMP_EXTRA_S) / tw);
				_cal.n_stop = (uint32_t)ceilf((_cal.v / _cfg.a_max + CAL_STOP_S) / tw);
				_cal_speed(_cal.v);
			}
			else if ((uint32_t)(timer0_hw->timerawl - _cal.t0_us) > (uint32_t)(CAL_START_S * 1e6f))
				_cal_abort("the FOC start does not end");
			return;
		case CAL_WAIT_OFF:
			if (_running || (smol_servo_loop_state() != SMOL_LOOP_OFF))
				return;
			_cal.th -= _cal.e_deg / 360.0f;
			_cal.th -= floorf(_cal.th);
			if (smol_motor_dyn_set_theta0(_cal.th) != 0) {
				_cal_abort("theta0 cannot be set (a dyn test runs)");
				return;
			}
			_cal.pass += 1u;
			if ((fabsf(_cal.e_deg) <= CAL_TOL_DEG) || (_cal.pass >= _cal.passes)) {
				const bool ok = (fabsf(_cal.e_deg) <= CAL_TOL_DEG);
				if (ok)
					info_println("foc: cal theta0: done: theta0 %.2f deg el. (start %.2f), the last error %+.2f deg el. (%" PRIu32 " passes, limit %.2f). The motor model store writes it.",
						360.0f * _cal.th, 360.0f * _cal.th_start, _cal.e_deg, _cal.pass, CAL_TOL_DEG);
				else
					warn_println("foc: cal theta0: the pass limit: theta0 %.2f deg el. (start %.2f), the last error %+.2f deg el. is above the limit %.2f (%" PRIu32 " passes). The motor model store writes it.",
						360.0f * _cal.th, 360.0f * _cal.th_start, _cal.e_deg, CAL_TOL_DEG, _cal.pass);
				_cal.st = CAL_OFF;
				return;
			}
			_cal_start_pass();
			return;
		default:
			// a running state: the FOC ended without the stop of the calibration (fault, stop command, driver off)
			if (!_running)
				_cal_abort("the FOC stopped (fault or stop)");
			return;
	}
}

static bool _cal_busy(void) {
	if (_cal.st == CAL_OFF)
		return false;
	warn_println("foc: cal theta0 runs (stop ends it)");
	return true;
}

// foc_cal_theta0 [rev/s] [passes]
static void _cal_cmd(const char* args) {
	double v[2] = {0.0, (double)CAL_PASSES};
	const int na = _args_f(args, v, 2);
	if ((na < 0) || !(v[0] >= 0.0) || !(v[1] >= 1.0) || (v[1] > 10.0)) {
		warn_println("usage: foc_cal_theta0 [rev/s, 0: default] [passes 1..10, default %u]", (unsigned)CAL_PASSES);
		return;
	}
	if (_cal.st != CAL_OFF) {
		warn_println("foc: cal theta0: runs (stop ends it)");
		return;
	}
	if (_running || (smol_servo_loop_state() != SMOL_LOOP_OFF) || smol_motion_active()) {
		warn_println("foc: cal theta0: the servo or a test runs (stop first)");
		return;
	}
	smol_motor_param_t m;
	bool psi_ok = false;
	if (smol_motor_dyn_get_param(&m, &psi_ok) != 0) {
		err_println("foc: cal theta0: theta0 is not known: run id_spin first (the calibration needs a start value within 30 deg el.)");
		return;
	}
	if (!psi_ok)
		warn_println("foc: cal theta0: psi_m is not measured (no id_speed): the error uses the default %.3f mWb", 1e3f * m.psi);
	if (!(m.psi > 0.0f) || (m.np == 0u)) {
		err_println("foc: cal theta0: psi_m or n_p is not valid");
		return;
	}
	const float vs = (float)v[0];
	if ((vs > 0.0f) && ((vs > _cfg.v_max) || (vs >= _cfg.w_trip))) {
		warn_println("foc: cal theta0: %.2f rev/s is above v_max %.2f or w_trip %.2f rev/s (foc_set)", vs, _cfg.v_max, _cfg.w_trip);
		return;
	}
	memset(&_cal, 0, sizeof(_cal));
	_cal.v = vs;
	_cal.passes = (uint32_t)v[1];
	_cal.psi = m.psi;
	_cal.np = m.np;
	_cal.th_start = _cal.th = m.theta0;
	info_println("foc: cal theta0: start, theta0 %.2f deg el., %" PRIu32 " passes at most, the end at |error| <= %.2f deg el. Each pass: +v, -v (settle %.1f s, mean %.1f s each)",
		360.0f * m.theta0, _cal.passes, CAL_TOL_DEG, CAL_SETTLE_S, CAL_MEAS_S);
	_cal_start_pass();
}

static void _core0_run(void) {
	if (_dumping) {
		const uint32_t nt = _tr_n;
		for (uint32_t k = 0; (k < 32u) && (_dump_i < nt); ++k, _dump_i += _dump_step) {
			const float* const tp = _tr[_dump_i];
			info_println("foc: trace %4" PRIu32 " %.2f %.2f %.3f %.4f %.4f %.4f %.2f %.4f %.4f %.4f %.4f %.4f %.4f %.4f %.4f %.0f %.0f %.0f %.4f %.4f %.0f", _dump_i, tp[0], tp[1], tp[2], tp[3], tp[4], tp[5], tp[6], tp[7], tp[8], tp[9], tp[10], tp[11], tp[12], tp[13], tp[14], tp[15], tp[16], tp[17], tp[18], tp[19], tp[20]);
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
				1e3f * (float)_s.n / FOC_FLOOP, 500.0f * (_cs.base[0][0] + _cs.base[0][1]), 500.0f * (_cs.base[1][0] + _cs.base[1][1]), 500.0f * (_cs.base[2][0] + _cs.base[2][1]), (float)_s.x0 / (float)FOC_CPT);
			info_println("foc: current sample noise (sd, mA, the current filter weights): A0 %.1f A1 %.1f B0 %.1f B1 %.1f C0 %.1f C1 %.1f",
				1e3f * sqrtf(_cs.base_var[0][0]), 1e3f * sqrtf(_cs.base_var[0][1]), 1e3f * sqrtf(_cs.base_var[1][0]), 1e3f * sqrtf(_cs.base_var[1][1]), 1e3f * sqrtf(_cs.base_var[2][0]), 1e3f * sqrtf(_cs.base_var[2][1]));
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
	// a new PD contract (a new contract, or a Source with less free power): the motor power limit follows it
	{
		const uint32_t ma = smol_usb_pd_contract_ma();
		const uint32_t mv = smol_usb_pd_contract_mv();
		if ((ma != 0u) && (mv != 0u) && ((ma != _ipd.ma) || (mv != _ipd.mv)))
			_p_max_pd(false);
	}
	if (smol_servo_loop_state() != SMOL_LOOP_CONTROL) {
		// _start() requested CONTROL and core 1 did not take it yet: wait (core 0 can run before the next loop)
		if (smol_servo_loop_request_pending())
			return;
		// stop, or the loop left CONTROL (TMC6200 disabled, overcurrent fault)
		info_println("foc: stopped (loop state %s)", smol_servo_loop_state_name(smol_servo_loop_state()));
		_running = false;
		_k.ready = false;
		return;
	}
	const uint32_t wc = _win_count;
	// slot wc accumulates, slot wc + 1 is set to zero: core 0 reads at most FOC_WIN_RING - 2 windows back
	if (wc - _win_read > FOC_WIN_RING - 2u)
		_win_read = wc - (FOC_WIN_RING - 2u);
	while (_win_read != wc) {
		__dmb();
		if (_log_on)
			_print_win(_win_read);
		if ((_cal.st >= CAL_RAMP) && (_cal.st <= CAL_STOP))
			_cal_win(_win_read % FOC_WIN_RING);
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
	if (!strcmp(name, "lqr_i") && pos) _lqg.lqr_i = (float)v;
	else if (!strcmp(name, "lqr_x") && pos) _lqg.lqr_x = (float)v;
	else if (!strcmp(name, "lqr_w") && pos) _lqg.lqr_w = (float)v;
	else if (!strcmp(name, "lqr_u") && pos) _lqg.lqr_u = (float)v;
	else if (!strcmp(name, "kf_v") && pos) _lqg.kf_v = (float)v;
	else if (!strcmp(name, "kf_t") && pos) _lqg.kf_t = (float)v;
	else if (!strcmp(name, "kf_l") && pos) _lqg.kf_l = (float)v;
	else if (!strcmp(name, "kf_e") && pos) _lqg.kf_e = (float)v;
	else if (!strcmp(name, "kf_i") && (v >= 0.0)) _lqg.kf_i = (float)v;
	else if (!strcmp(name, "kf_b") && (v >= 0.0)) _lqg.kf_b = (float)v;
	else if (!strcmp(name, "kf_x") && pos) _lqg.kf_x = (float)v;
	else if (!strcmp(name, "kf_xs") && (v >= 0.0) && (v <= 1000.0)) _lqg.kf_xs = (float)v;
	else if (!strcmp(name, "kf_j")) _lqg.kf_j = (float)v;
	else if (!strcmp(name, "j_sd") && (v <= 3.0)) _lqg.j_sd = (float)v;
	else if (!strcmp(name, "i_max") && (v > 0.0)) {
		_cfg.i_max = (float)v;
		_i_max_set = true;
	}
	else if (!strcmp(name, "v_max") && (v > 0.0)) _cfg.v_max = (float)v;
	else if (!strcmp(name, "a_max") && (v > 0.0)) _cfg.a_max = (float)v;
	else if (!strcmp(name, "jerk") && (v >= 0.0)) _cfg.jerk = (float)v;
	else if (!strcmp(name, "cdiff")) _cfg.cdiff = (v != 0.0);
	else if (!strcmp(name, "follow") && (v > 0.0)) _cfg.follow = (float)v;
	else if (!strcmp(name, "w_trip") && (v > 0.0)) _cfg.w_trip = (float)v;
	else if (!strcmp(name, "det_ff")) _lqg.det_ff = (v != 0.0);
	else if (!strcmp(name, "rip_ff")) _lqg.rip_ff = (v != 0.0);
	else if (!strcmp(name, "drag_ff")) _lqg.drag_ff = (v != 0.0);
	else if (!strcmp(name, "j_adapt")) _lqg.j_adapt = (v != 0.0);
	else if (!strcmp(name, "emf_a")) _lqg.emf_a = (v != 0.0);
	else if (!strcmp(name, "l_ff") && (v >= 0.0)) _lqg.l_ff = (float)v;
	else if (!strcmp(name, "off_est")) _lqg.off_est = (v != 0.0);
	else if (!strcmp(name, "off_tau") && (v >= 0.01)) _lqg.off_tau = (float)v;
	else if (!strcmp(name, "off_wmin") && (v >= 0.0)) _lqg.off_wmin = (float)v;
	else if (!strcmp(name, "off_gate") && ((v == 0.0) || (v == 1.0) || (v == 2.0))) _lqg.off_gate = (int)v;
	else if (!strcmp(name, "off_src") && ((v == 0.0) || (v == 4.0))) _lqg.off_src = (int)v;
	else if (!strcmp(name, "j_gate") && (v >= 0.0)) _lqg.j_gate = (float)v;
	else if (!strcmp(name, "j_cal")) _lqg.j_cal = (v != 0.0);
	else if (!strcmp(name, "j_an") && (v >= 0.0)) _lqg.j_an = (float)v;
	else if (!strcmp(name, "j_wth") && (v >= 0.0)) _lqg.j_wth = (float)v;
	else if (!strcmp(name, "j_ww") && pos) _lqg.j_ww = (float)v;
	else if (!strcmp(name, "j_lo") && (v >= 0.0)) _lqg.j_lo = (float)v;
	else if (!strcmp(name, "stick")) _lqg.stick = (v != 0.0);
	else if (!strcmp(name, "stick_k") && pos) _lqg.stick_k = (float)v;
	else if (!strcmp(name, "stick_y") && pos) _lqg.stick_y = (float)v;
	else if (!strcmp(name, "hold_ki") && (v >= 0.0)) _lqg.hold_ki = (float)v;
	else if (!strcmp(name, "hold_tau") && (v >= 0.0)) _lqg.hold_tau = (float)v;
	else if (!strcmp(name, "hold_tol") && (v >= 0.0)) _lqg.hold_tol = (float)v;
	else if (!strcmp(name, "pulse")) _lqg.pulse = (v != 0.0);
	else if (!strcmp(name, "pulse_k") && pos) _lqg.pulse_k = (float)v;
	else if (!strcmp(name, "pulse_tol") && (v >= 0.0)) _lqg.pulse_tol = (float)v;
	else if (!strcmp(name, "pulse_ms") && (v >= 0.0)) _lqg.pulse_ms = (float)v;
	else if (!strcmp(name, "i_delay")) _lqg.i_delay = (v != 0.0);
	else if (!strcmp(name, "skew")) _lqg.skew = (v != 0.0);
	else if (!strcmp(name, "pwm_rip")) _lqg.pwm_rip = (v != 0.0);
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
		// foc_start: settle, baseline, then position hold. Quadrature encoder without theta0 of this boot: the angle alignment (enc_align) first.
		if (_cal_busy() || _align_then_start) {
		}
		else if ((smol_enc_type() == SMOL_ENC_QUAD) && !smol_motor_dyn_theta0_valid()) {
			info_println("foc: quadrature encoder, theta0 not known after the boot: angle alignment first, then foc_start");
			if (smol_motor_dyn_align_start(0.0f) == 0)
				_align_then_start = true;
		}
		else
			_start();
	}
	else if (!strcmp(cmd, "foc_cal_theta0")) {
		// foc_cal_theta0 [rev/s] [passes]: theta0 from the d-axis voltage error at +v and -v (see _cal_win). The servo must be off.
		_cal_cmd(args);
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
		// foc_speed <rev/s>: speed mode (ramp with a_max and jerk)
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
		smol_ctl_j_est(&j, &sd);
		info_println("foc: J estimate: J %.1f g cm^2, sd %.1f (start %.1f)%s", j, sd, 1e7f * _ck.j0, _ck.j_on ? "" : " (j_adapt 0: off)");
		if (_ck.o_on)
			info_println("foc: offset estimate: o1 %+.1f o2 %+.1f mA (fixed frame), terminals %+.1f %+.1f %+.1f mA", 1e3 * (double)_cs.o1, 1e3 * (double)_cs.o2, 1e3 * (double)_cs.oc[0], 1e3 * (double)_cs.oc[1], 1e3 * (double)_cs.oc[2]);
		if (_ck.stick)
			info_println("foc: stick state: %s, %" PRIu32 " entries, %.2f s in the stick state, hold integrator %.1f mA", _cs.stk ? "stick" : "slip", _cs.stk_n, (double)_cs.stk_l / FOC_FLOOP, 1e3 * (double)_cs.i_h);
		if (_ck.p_c4 > 0.0f)
			info_println("foc: motor power limit %.2f W: %" PRIu32 " loops with the current demand at the limit", 0.5 * (double)_ck.p_c4 * (double)_ck.p_h, _cs.p_lim_n);
		if (_ck.pls)
			info_println("foc: pulse correction: %" PRIu32 " pulses, step model %.4f (-) %.4f (+) counts per loop^2 (start %.4f), height %.0f mA (start %.0f), last width %.2f loops",
				_cs.p_cnt, (double)_cs.p_a[0], (double)_cs.p_a[1], (double)_ck.p_a0, 1e3 * (double)_cs.p_i, 1e3 * (double)_ck.p_i0, (double)_cs.p_n);
	}
#ifdef SMOL_CTL_BENCH
	else if (!strcmp(cmd, "ctl_bench")) {
		// ctl_bench [n]: cycles of the current filter with test values (bench build, the FOC off)
		double v[1] = {1000};
		_args_f(args, v, 1);
		if (_running) {
			warn_println("ctl_bench: stop the FOC first");
			return true;
		}
		uint32_t c_min[3];
		float c_mean[3];
		smol_ctl_bench((uint32_t)v[0], c_min, c_mean);
		info_println("ctl_bench: %u calls, cycles min / mean: _cf_update %u / %.1f, smol_ctl_measure %u / %.1f, smol_isense_ripple %u / %.1f",
			(unsigned)v[0], (unsigned)c_min[0], (double)c_mean[0], (unsigned)c_min[1], (double)c_mean[1], (unsigned)c_min[2], (double)c_mean[2]);
		smol_servo_loop_bench((uint32_t)v[0]);
	}
#endif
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
		// foc_trace [loops per sample] [now]: record FOC_TRACE_N (1536) samples from the next setpoint (or at once with "now")
		double v[1] = {1};
		const char* now = strstr(args, "now");
		if ((_args_f(args, v, 1) < 0 && !now) || (v[0] < 1.0)) {
			warn_println("usage: foc_trace [loops per sample] [now]");
			return true;
		}
		_tr_dec = (uint32_t)v[0];
		// core 1 owns _tr_n while the FOC runs (it sets 0 at the trace start). Else core 0 sets it (no stale trace in foc_dump).
		if (!_running)
			_tr_n = 0;
		__dmb();
		if (now)
			_tr_now = true;
		else
			_tr_arm = true;
		info_println("foc: trace: %u samples, each %.2f ms, start %s", (unsigned)FOC_TRACE_N, 1e3 * v[0] / (double)FOC_FLOOP, now ? "now" : "at the next setpoint");
	}
	else if (!strcmp(cmd, "foc_dump")) {
		// foc_dump [step]: the trace (see _tr)
		double v[1] = {1};
		_args_f(args, v, 1);
		_dump_step = (v[0] >= 1.0) ? (uint32_t)v[0] : 1u;
		_dump_i = 0;
		_dumping = true;
		info_println("foc: trace: %" PRIu32 " samples, each %.2f ms: index x_ref x (counts) w (rad/s) i_q_ref i_q (A) J/J_0 enc (counts, t_enc before x) i_acc i_det i_fric i_load i_d z_0 z_1 z_2 (A) cc_0 cc_1 cc_2 (cc0 + 2048 cc1 + 4194304 ok) o1 o2 (A) th_m (2^24 per el. turn)", (uint32_t)_tr_n, 1e3 * (double)_tr_dec / (double)FOC_FLOOP);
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
			warn_println("usage: foc_set <lqr_i|lqr_x|lqr_w|lqr_u|kf_v|kf_t|kf_l|kf_e|kf_i|kf_b|kf_x|kf_xs|kf_j|j_sd|i_max|v_max|a_max|jerk|cdiff|follow|w_trip|det_ff|rip_ff|drag_ff|j_adapt|j_gate|emf_a|l_ff|off_est|off_tau|off_wmin|off_gate|off_src|j_cal|j_an|j_wth|j_ww|j_lo|stick|stick_k|stick_y|hold_ki|hold_tau|hold_tol|pulse|pulse_k|pulse_tol|pulse_ms|i_delay|skew|pwm_rip|win_ms> <value> (A, counts, us, rev/s, V, A/sqrt(s), rev, rev/s^2, rev/s^3, 0/1, ms)");
		else
			_print_cfg();
	}
	else
		return false;
	return true;
}
