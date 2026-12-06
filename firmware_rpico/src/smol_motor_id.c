#include "smol_motor_id.h"

#include <string.h>

#include "smol_servo.h"
#include "smol_servo_parameters.h"
#include "pico_debug.h"
#include "smol_motor_id_math.h"
#include "smol_motor_id_kf.h"
#include "smol_motor_dyn.h"
#include "smol_isense_cal.h"
#include "smol_config.h"
#include "smol_cal_mem.h"

#include "hardware/sync.h"
#if defined(DEBUG_PWMA_COPY_GPIO) && defined(DEBUG_LOOP_IRQ_WITH_GPIO)
#include "smol_fast.h"
#endif
#include "pico/platform.h"

#include <inttypes.h>
#include <math.h>
#include <stdio.h>

/**
 * Motor identification tests for one terminal pair X->Y (loop state MOTOR_ID). The third terminal Z is off (floating).
 *
 * Freewheel of the DC test: X and Y low side on (duty 0). The current circulates through the 2 low side FETs and decays with L/R (approx. 1-2 ms).
 * A high side freewheel (duty 1) was tested first: the floating sense amplifiers then drift back to the bridge-off level within some ms, and the first switching event moves 2 channels by approx. 1.5 A. The low side freewheel keeps both terminals at GND.
 * Freewheel of the pulse test: X and Y switch at the same duty MOTOR_ID_PULSE_ZERO_CC / CC_FULL (0.5). The voltage across the pair is zero, and the current circulates alternately through the 2 low side and the 2 high side FETs. At duty 0.5, both samples are in the range where the amplifier error is small and stable (sample 0 in the high state, sample 1 in the low state, see notes/amplifier-recovery.md).
 *
 * Settle and baseline: the zero calibration (ZERO_CAL, bridge off) does not give the zero with the bridge on. On the bench, all 3 channels move by 0.2-0.4 V (2-4 A at gain 20) when the bridge switches on, also the channel of the floating terminal, and they drift for some ms. Thus each test starts with MOTOR_ID_SETTLE_LOOPS of freewheel without current. The mean of the second half is the baseline. All values are relative to the baseline.
 *
 * Pulse test (smol_motor_id_prepare_pulse): in one PWM period, the duty of one terminal goes up by W / (2 T), and the duty of the other terminal goes down by W / (2 T). The common mode duty stays at the zero point. The pair has U_bus across it for a total of W, and the current changes by U_bus * W / L.
 * In a phase-correct period, the output is high around counter 0 (the start and the end of the period) and low around TOP. Each of the 4 edges of the pair moves by W / 4.
 * One cycle is 12 loops (600 us). Each loop has 3 PWM periods. The pulse is in the middle period (k = 1) of the loop. All pulses have the width W.
 * - loop 0: X pulse (X up, Y down). The current X->Y goes from 0 to +d (plateau P1).
 * - loop 3: Y pulse (Y up, X down). The current goes back to approx. 0 (plateau P2).
 * - loop 6: Y pulse. The current goes to -d (plateau P3).
 * - loop 9: X pulse. The current goes back to approx. 0 (plateau P4).
 * The mean current is approx. zero, so the rotor does not move.
 * Each pulse disturbs the amplifiers (own edges, crosstalk, supply ripple that the pulse starts). The disturbance is synchronous with the pulses, so the average does not remove it. P1 and P4 follow an X pulse, P2 and P3 follow a Y pulse. Thus the differences P1 - P4 and P2 - P3 cancel the part of the disturbance that depends on the last pulse. Each difference is d.
 * The current decays with L/R between the pulses (decay factor a per 3 loops). The sum (P1 - P4) + (P2 - P3) is then 2 d * 2a / (1 + a^2), which is 2 d within 1 % for a > 0.87.
 * Core 1 adds the samples of each loop of the cycle (12 segments x 3 phases x 2 samples). The first cycle is not added.
 * Core 0 prints the mean waveform. The output delay (5 PWM periods) moves the plateaus relative to the segments. The waveform shows the alignment on the bench.
 *
 * DC test (smol_motor_id_prepare_dc): X duty d, Y duty 0, for a number of loops. The mean voltage d * U_bus drives a DC current X->Y of d * U_bus / R_pair. Core 1 adds the samples of the second half into segment 0. This test does not depend on the pulse timing, and it checks the output path.
 * Test option: Y duty d_y > 0. Then X and Y have the duty d_y in the settle phase (the baseline has the same common mode), and X has d, Y has d_y in the test. The current is (d - d_y) * U_bus / R_pair. With d_y, the terminal state at each sample hold (high or low) is set independently of the sample (notes/sample0-current.md).
 *
 * Square-wave test (smol_motor_id_prepare_sq, id_sq): R and L from one test, and the dead-time loss without a dead-time value (notes/motor-id-square-wave.md).
 * After the settle phase, an alignment phase (MOTOR_ID_SQ_ALIGN_LOOPS) drives level 1. The rotor goes to the position where the current of the pair gives no torque. All drive parts have the same current direction, so the rotor stays there. (A test with both directions moved a stepper rotor by 180 electrical degrees at each sign change, and the back-EMF changed the current.)
 * One cycle has 4 parts of H loops: drive V1, freewheel, drive V2, freewheel (levels n1, n2).
 * - Drive: the common mode stays at the zero point (cc 625). X gets cc 625 + n and Y cc 625 - n, thus the pair has the mean voltage V = 2 n / CC_FULL * U_bus. The current goes from approx. 0 to I_f = (V - V_e) / R_eff with tau_sw = L / R_eff. R_eff = R + R_dt: below the full-swing current, the dead-time loss is proportional to the current (a series resistance R_dt). V_e is a constant dead-time voltage error.
 * - Freewheel: X and Y at cc 0 (both low sides on, no edges). The current decays with tau_0 = L / R, without the dead-time loss.
 * Core 1 adds the samples of each loop of the cycle (4 H segments x 3 phases x 2 samples). The first cycle is not added.
 * Core 0: for each part, the mean of X0, X1, -Y0, -Y1 (the 4 time offsets give the same tau). Each part: fit c + a exp(-t / tau) with a free offset (the amplifier offset depends on the state and drifts). R_eff = (V1 - V2) / (I_f1 - I_f2): the difference of the levels cancels the offset and V_e. L = tau_sw R_eff. Freewheel: R = L / tau_0, R_dt = R_eff - R.
 * In the drive, sample 0 is in the high state and sample 1 in the low state. In the freewheel, both are in the low state. The ratio of sample 0 to sample 1 in the drive (level difference), divided by the ratio in the freewheel (difference of the fit amplitudes), is the gain of the high state relative to the low state. Core 0 prints it as a check only: the gains of the high and the low state are assumed equal and constant, thus no sample is corrected.
 * Check: after the start of a drive part, L di/dt = V - R_eff (i - c), with c the constant of the R_eff fit, gives L from the initial slope.
 * Incremental estimator (smol_motor_id_kf.h): core 1 runs a Kalman filter with the current and the pair parameters as states in each loop from cycle 1 on. Core 0 reads a copy of its state at the end of each cycle and can stop the test when the standard deviations of R and L are below a limit (notes/motor-id-square-wave.md 6.6). It has no back-EMF term yet.
 *
 * Recovery test (smol_motor_id_prepare_rec, id_rec): all 3 terminals get the same duty in all PWM periods, after the settle phase at duty 0 (all 3 low side on). The terminal voltages are equal, so no current flows, also with a motor. Each sample then shows only the amplifier error for this duty: the response to the own switching edges (ringing and recovery tail) and the common mode error of the terminal voltage. Core 1 adds the samples in 9 time bins of equal length, so that a slow drift is visible. The rotor must not turn. A connected, stationary motor gives the same result as a disconnected motor on the bench, because the timing differences between the phases are too small to drive a current.
 *
 * Calibration sweep (smol_motor_id_cal_start, id_cal): one run with all 3 terminals at the same duty, without a stop. The bridge switches at warm_cc for the warmup. Then MOTOR_ID_SETTLE_LOOPS at duty 0 give the start baseline (second half). Then the duty goes up from lo to hi, and then down from hi to lo, with loops_per_cc loops at each cc. Then MOTOR_ID_SETTLE_LOOPS at duty 0 give the end baseline. After each cc change, core 1 does not add the first MOTOR_ID_CAL_SKIP_LOOPS loops (output delay). The values are relative to ZERO_CAL, not to a baseline. Core 1 also adds the squares, so that core 0 can print the standard deviation of one loop. The mean of the up and the down value of a cc cancels a drift that is linear in time.
 * After the run, core 0 fits the current sense offset table to the mean values, writes /isense_cal.bin and uses the new table (smol_isense_cal.h). Then it prints the values of each cc.
 * With off_phase 0..2, that half bridge is off for the whole run: its terminal floats and follows the motor node (no current: the other 2 have the same duty). This measures the current sense error of a floating terminal (simulator-design.md 4.3.2). Core 0 then prints the values, but it does not write the table file. With off_phase 4, all 3 switch, and core 0 also only prints the values (a repeat for comparison with the table in use).
 *
 * Terminal sweep (smol_motor_id_xt_start, id_xt): the crosstalk of the edges of one terminal X into the samples of all terminals (notes/current-sample-selection.md 5.3, 5.4). The other 2 terminals stay at base_cc
 * (their edges are far from the holds). X steps from lo to hi and back, as in the calibration sweep. In each loop X has the cc of the step (even loops) or its mirror 2 base_cc - cc (odd loops),
 * thus the mean voltage of the windings is zero, and only a small triangle current flows (approx. 0.15 A peak to peak at 7 V and 2.4 mH). The mirror covers the zone of sample 1 (rise near the hold)
 * when the step covers the zone of sample 0 (fall near the hold). Warmup, settle and baseline: all 3 terminals at base_cc (no current).
 * Core 1 sorts each sample of terminal p by the cc of X in the PWM period of the sample (smol_isense_sel_t.cc), thus the output delay does not matter. Core 0 prints, for each cc of X, the count,
 * the mean minus the baseline and the standard deviation of A0 A1 B0 B1 C0 C1 (up and down together). No table file.
 *
 * Current sense table: in all tests except the calibration sweep, the loop subtracts the table value at the cc of each sample (smol_isense_cal.h, smol_servo_loop.c). Without a table, the values are relative to ZERO_CAL. The baseline subtraction stays: the table does not include the low-state drift.
 *
 * Abort: after the baseline, if the smaller magnitude of the 2 samples of a phase minus the baseline is above MOTOR_ID_ABORT_A, the test stops, and core 0 disables the TMC6200.
 */

// pulse test: loops per cycle. Recovery test: time bins.
#define MOTOR_ID_PULSE_SEGMENTS (12u)
#define MOTOR_ID_REC_BINS (9u)
// size of the sum arrays: the larger of the two
#define MOTOR_ID_SEGMENTS (MOTOR_ID_PULSE_SEGMENTS)
#define MOTOR_ID_PULSE_PERIOD (1u)
// pulse test: duty of X and Y in the settle phase and between the pulses, in PWM compare counts (MOTOR_ID_REC_CC_FULL = duty 1)
#define MOTOR_ID_PULSE_ZERO_CC (625u)
#define MOTOR_ID_ABORT_A (1.0f)
#define MOTOR_ID_W_NS_MIN (50u)
// the duty change W / (2 T) at the zero point must keep the edges away from the samples
#define MOTOR_ID_W_NS_MAX (8000u)
#define MOTOR_ID_CYCLES_MAX (4096u)
// 10 ms freewheel before the test, the second half is the baseline
#define MOTOR_ID_SETTLE_LOOPS (200u)
// DC test: duty of X 0..0.05, 2..20000 loops (1 s)
#define MOTOR_ID_DC_DUTY_MAX (0.05f)
// DC test option (Y duty): max duty of X and Y (cc 1225, notes/amplifier-recovery.md 3.4)
#define MOTOR_ID_DC_COMMON_MAX (0.98f)
#define MOTOR_ID_DC_LOOPS_MAX (20000u)
// recovery test: 18..20000 loops (1 s), MOTOR_ID_REC_BINS time bins
#define MOTOR_ID_REC_LOOPS_MIN (18u)
#define MOTOR_ID_REC_LOOPS_MAX (20000u)
// PWM compare value for duty 1 (phase-correct, the same as BRIDGE_PWM_CC_FULL in smol_servo_pwm.c). The recovery sweep steps in these counts.
#define MOTOR_ID_REC_CC_FULL (SMOL_SERVO_BRIDGE_PWM_PERIOD_CLOCKS / 2u)

typedef enum {
	MOTOR_ID_MODE_PULSE = 0,
	MOTOR_ID_MODE_DC,
	MOTOR_ID_MODE_REC,
	MOTOR_ID_MODE_CAL,
	MOTOR_ID_MODE_SQ,
	// stage 2 tests with motion (smol_motor_dyn.c)
	MOTOR_ID_MODE_DYN,
} motor_id_mode_t;

// square-wave test: 2 drive parts (V1, V2, the same current direction), each followed by a freewheel part (no edges), H loops per part
#define MOTOR_ID_SQ_LEVELS (2u)
#define MOTOR_ID_SQ_PARTS (2u * MOTOR_ID_SQ_LEVELS)
// alignment phase at level 1 before the cycles (0.5 s)
#define MOTOR_ID_SQ_ALIGN_LOOPS (10000u)
#define MOTOR_ID_SQ_HALF_LOOPS_MIN (20u)
#define MOTOR_ID_SQ_HALF_LOOPS_MAX (400u)
#define MOTOR_ID_SQ_SEGMENTS_MAX (MOTOR_ID_SQ_PARTS * MOTOR_ID_SQ_HALF_LOOPS_MAX)
// freewheel fit: first k (the common mode step of the change and the output delay)
#define MOTOR_ID_SQ_FREE_K0 (3u)
// time of sample 1 after sample 0 in one PWM period (counter 0 and TOP)
#define MOTOR_ID_SQ_SAMPLE1_S (0.5f / (float)SMOL_SERVO_BRIDGE_PWM_FREQ_HZ)
#define MOTOR_ID_SQ_CYCLES_MAX (1024u)
// duty difference 2 n / CC_FULL max MOTOR_ID_DC_DUTY_MAX (0.05): n max 31
#define MOTOR_ID_SQ_N_MAX (31u)
// the output that loop m computes shows in the samples of loop m + 2 (see the plateaus of the pulse test)
#define MOTOR_ID_SQ_DELAY_LOOPS (2u)
// minimum number of points in the exponential fit and in the slope fit
#define MOTOR_ID_SQ_FIT_MIN (10u)
#define MOTOR_ID_SQ_SLOPE_MIN (3u)
#define MOTOR_ID_SQ_SLOPE_MAX (8u)
/**
 * Square-wave test, incremental estimator (smol_motor_id_kf.h). Core 1 runs it in the servo loop from cycle 1 on.
 * - SKIP: loops after each part change without an update (as notes/motor-id-scripts/bemffit.py).
 * - Q_I: process noise of the current per loop (A^2). It allows a small model error.
 * - L0, R0, REL_SD0: start values and their relative standard deviation.
 * - R_MIN: floor of the measurement variance (A^2), if the noise of the settle phase is very small (the sim without noise).
 * - STOP_MIN_CYCLES: cycles before an early stop is possible.
 * - TRACE: result lines at the cycles 1, 2, 4, ... (powers of 2).
 */
#define MOTOR_ID_SQ_KF_SKIP (3u)
#define MOTOR_ID_SQ_KF_Q_I (1e-8f)
#define MOTOR_ID_SQ_KF_L0 (3e-3f)
#define MOTOR_ID_SQ_KF_R0 (1.5f)
#define MOTOR_ID_SQ_KF_REL_SD0 (0.5f)
#define MOTOR_ID_SQ_KF_R_MIN (1e-8f)
#define MOTOR_ID_SQ_KF_STOP_MIN_CYCLES (4u)
#define MOTOR_ID_SQ_KF_TRACE (11u)

// calibration sweep: loops after each cc change that core 1 does not add, the limits of the parameters
#define MOTOR_ID_CAL_SKIP_LOOPS (3u)
#define MOTOR_ID_CAL_LOOPS_MIN (MOTOR_ID_CAL_SKIP_LOOPS + 1u)
#define MOTOR_ID_CAL_LOOPS_MAX (2000u)
#define MOTOR_ID_CAL_WARM_S_MAX (120u)
#define MOTOR_ID_CAL_N_MAX (MOTOR_ID_REC_CC_FULL + 1u)
// terminal sweep: the largest |cc - base_cc| (7.6 V at 21 V)
#define MOTOR_ID_XT_DCC_MAX (450u)
// result lines that core 0 prints in one call of smol_motor_id_core0_run()
#define MOTOR_ID_CAL_PRINT_LINES (16u)

// calibration sweep. Core 0 writes the parameters and clears the sums before the MOTOR_ID request. Core 1 writes the sums in MOTOR_ID. Core 0 reads them after MOTOR_ID_DONE.
static struct {
	uint32_t lo;
	uint32_t n;
	uint32_t loops;
	uint32_t warm_loops;
	uint32_t warm_cc;
	// 0..2: this half bridge is off (floating terminal), else SMOL_SERVO_PHASES
	uint32_t off;
	// off_phase 4: all 3 switch, no table file (a repeat for comparison, the table in use stays)
	bool nosave;
	// terminal sweep: 0..2 the terminal X that sweeps (sums by the cc of X), else SMOL_SERVO_PHASES. base: the cc of the other terminals.
	uint32_t xt;
	uint32_t base;
	// core 0: result output
	bool printing;
	uint32_t print_i;
} _cal;

// the sums of the sweep, in the shared calibration memory (smol_cal_mem.h, owner SMOL_CAL_MEM_ID_CAL until the result output ends)
typedef struct {
	// [0] up, [1] down: sum and sum of squares of the samples. Terminal sweep: index the cc of X, up and down together in [0], sum[1][cc][p][0] the sample count.
	float sum[2][MOTOR_ID_CAL_N_MAX][SMOL_SERVO_PHASES][2];
	float sum_sq[2][MOTOR_ID_CAL_N_MAX][SMOL_SERVO_PHASES][2];
	// [0] start, [1] end
	float base_sum[2][SMOL_SERVO_PHASES][2];
} id_cal_mem_t;
_Static_assert(sizeof(id_cal_mem_t) <= SMOL_CAL_MEM_BYTES, "the sweep sums fit in the shared calibration memory");
#define _calm (*(id_cal_mem_t*)smol_cal_mem)

// terminal pairs X->Y, Z is the third terminal. In RAM: core 1 has no flash access.
static const uint8_t __not_in_flash("loop") _pair_x[3] = {0, 1, 2};
static const uint8_t __not_in_flash("loop") _pair_y[3] = {1, 2, 0};
static const uint8_t __not_in_flash("loop") _pair_z[3] = {2, 0, 1};
static const char _phase_names[3] = {'A', 'B', 'C'};

// core 0 writes them before the request of MOTOR_ID, core 1 reads them in MOTOR_ID
static motor_id_mode_t _mode = MOTOR_ID_MODE_PULSE;
static uint32_t _pair = 0;
static uint32_t _w_ns = 0;
// pulse: number of cycles. DC: number of loops.
static uint32_t _count = 0;
static const float _duty_zero = (float)MOTOR_ID_PULSE_ZERO_CC / (float)MOTOR_ID_REC_CC_FULL;
// pulse: duties of the terminal that goes up and of the terminal that goes down, and the pulse width that these integer compare values give
static float _duty_pulse_up = 0.0f;
static float _duty_pulse_dn = 0.0f;
static float _w_eff_s = 0.0f;
static float _duty_dc = 0.0f;
static float _duty_dc_y = 0.0f;
static float _duty_rec = 0.0f;
// square-wave test: n1, n2 in compare counts, H loops per half
static uint32_t _sq_n[2] = {0, 0};
static uint32_t _sq_half = 0;
// core 0 clears it, core 1 adds the samples minus the baseline, for each loop of the cycle. In the shared calibration memory (smol_cal_mem.h, owner SMOL_CAL_MEM_ID_SQ).
typedef struct {
	float sum[MOTOR_ID_SQ_SEGMENTS_MAX][SMOL_SERVO_PHASES][2];
} id_sq_mem_t;
_Static_assert(sizeof(id_sq_mem_t) <= SMOL_CAL_MEM_BYTES, "the square-wave sums fit in the shared calibration memory");
#define _sq_sum (((id_sq_mem_t*)smol_cal_mem)->sum)
/**
 * Square-wave test, encoder (AS5047D, 14 bits per turn): core 1 gives the newest raw reading before each step (smol_motor_id_set_mag).
 * The angle is unwrapped and relative to the first valid reading of the test (counts). Core 0 clears it, core 1 writes it, core 0 reads it after MOTOR_ID_DONE.
 */
static struct {
	uint32_t raw;
	bool have_ref;
	uint32_t last;
	int32_t ang;
	uint32_t bad;
	uint32_t good;
	// angle at the end of the settle phase and at the end of the alignment
	int32_t ang_settle;
	int32_t ang_align;
	// min and max in the alignment and in the added cycles
	int32_t align_min, align_max;
	int32_t cyc_min, cyc_max;
	// sum for each loop of the cycle (added cycles), and for each cycle (all cycles)
	int32_t seg_sum[MOTOR_ID_SQ_SEGMENTS_MAX];
	int32_t cyc_sum[MOTOR_ID_SQ_CYCLES_MAX + 1u];
} _sq_mag;

/**
 * Square-wave test, incremental estimator. Core 0 initializes _sq_kf before the MOTOR_ID request. Core 1 sets the measurement noise at the end of the settle phase and runs sqkf_step in each loop from cycle 1 on.
 * At the end of each cycle, core 1 copies the state into _sq_kf_snap (seq is odd during the copy). Core 0 reads the copy, calculates the result and sets _sq_kf_stop when the relative standard deviations of R and L are below _sq_kf_stop_rel. Core 1 then stops at the end of the current cycle.
 * Core 0 reads _sq_kf directly after MOTOR_ID_DONE.
 */
static sqkf_t _sq_kf;
// volatile: the compiler must not replace the copy loops of core 1 with a memcpy call (flash)
static struct {
	volatile uint32_t seq;
	volatile float x[SQKF_N];
	volatile float P[SQKF_N][SQKF_N];
	uint32_t updates;
	float nis_sum;
	uint32_t cycles;
} _sq_kf_snap;
static volatile bool _sq_kf_stop = false;
// core 0: stop limit (relative standard deviation, 0 = no early stop), last snapshot read, result trace
static float _sq_kf_stop_rel = 0.0f;
static uint32_t _sq_kf_seq_read = 0;
static uint32_t _sq_kf_stop_cycle = 0;
static uint32_t _sq_kf_trace_n = 0;
static struct {
	uint32_t cycles;
	sqkf_result_t res;
} _sq_kf_trace[MOTOR_ID_SQ_KF_TRACE];
// core 1: noise of y = (X - Y) / 2 in the settle phase (second half), both samples
static float _sq_noise_sum = 0.0f;
static float _sq_noise_sq = 0.0f;

// core 0 clears them, core 1 writes them in MOTOR_ID, core 0 reads them after MOTOR_ID_DONE
static float _sum[MOTOR_ID_SEGMENTS][SMOL_SERVO_PHASES][2];
static float _sum_sq[MOTOR_ID_SEGMENTS][SMOL_SERVO_PHASES][2];
static float _base_sum[SMOL_SERVO_PHASES][2];
static float _base[SMOL_SERVO_PHASES][2];
static uint32_t _loops = 0;
// pulse: added cycles. DC, recovery: added loops.
static uint32_t _added = 0;
// recovery: added loops in each time bin
static uint32_t _bin_n[MOTOR_ID_SEGMENTS];
static bool _aborted = false;
static uint32_t _abort_phase = 0;
static float _abort_a = 0.0f;
static uint32_t _abort_loop = 0;
static float _abort_amps[SMOL_SERVO_PHASES][2];

/**
 * Pulse duties for a pulse width of w_ns. The output is high for 2 * CC clocks in one period, and CC_FULL is half the period. A difference of n counts between X and Y gives 2 n clocks of U_bus across the pair.
 * n is an integer, so the PWM gives it without a rounding error. The up terminal gets (n + 1) / 2 counts, the down terminal n / 2 counts.
 */
static void _set_pulse_duties(uint32_t w_ns) {
	const float clk_hz = (float)SMOL_SERVO_BRIDGE_PWM_PERIOD_CLOCKS * (float)SMOL_SERVO_BRIDGE_PWM_FREQ_HZ;
	uint32_t n = (uint32_t)(0.5f * (float)w_ns * 1e-9f * clk_hz + 0.5f);
	_duty_pulse_up = (float)(MOTOR_ID_PULSE_ZERO_CC + (n + 1u) / 2u) / (float)MOTOR_ID_REC_CC_FULL;
	_duty_pulse_dn = (float)(MOTOR_ID_PULSE_ZERO_CC - n / 2u) / (float)MOTOR_ID_REC_CC_FULL;
	_w_eff_s = 2.0f * (float)n / clk_hz;
}

static int _check_pair(uint32_t pair) {
	if (pair > 2) {
		err_println("motor id: pair %" PRIu32 " not possible (0 = A->B, 1 = B->C, 2 = C->A)", pair);
		return -1;
	}
	return 0;
}

static void _clear(void) {
	for (size_t s = 0; s < MOTOR_ID_SEGMENTS; ++s) {
		for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
			for (size_t j = 0; j < 2; ++j) {
				_sum[s][p][j] = 0.0f;
				_sum_sq[s][p][j] = 0.0f;
			}
		}
	}
	for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
		for (size_t j = 0; j < 2; ++j) {
			_base_sum[p][j] = 0.0f;
			_base[p][j] = 0.0f;
		}
	}
	for (size_t s = 0; s < MOTOR_ID_SEGMENTS; ++s)
		_bin_n[s] = 0;
	_loops = 0;
	_added = 0;
	_aborted = false;
	_abort_phase = 0;
	_abort_a = 0.0f;
	_abort_loop = 0;
	__dmb(); // the parameters and the cleared sums must be in memory before core 1 sees the MOTOR_ID request
}

int smol_motor_id_prepare_pulse(uint32_t pair, uint32_t w_ns, uint32_t cycles) {
	if (_check_pair(pair) != 0)
		return -1;
	if ((w_ns < MOTOR_ID_W_NS_MIN) || (w_ns > MOTOR_ID_W_NS_MAX)) {
		err_println("motor id: pulse width %" PRIu32 " ns not possible (%u..%u ns)", w_ns, MOTOR_ID_W_NS_MIN, MOTOR_ID_W_NS_MAX);
		return -1;
	}
	if ((cycles < 1) || (cycles > MOTOR_ID_CYCLES_MAX)) {
		err_println("motor id: %" PRIu32 " cycles not possible (1..%u)", cycles, MOTOR_ID_CYCLES_MAX);
		return -1;
	}
	_mode = MOTOR_ID_MODE_PULSE;
	_pair = pair;
	_w_ns = w_ns;
	_count = cycles;
	_set_pulse_duties(w_ns);
	_clear();
	return 0;
}

int smol_motor_id_prepare_dc(uint32_t pair, float duty, float duty_y, uint32_t loops) {
	if (_check_pair(pair) != 0)
		return -1;
	if (!(duty >= 0.0f) || !(duty_y >= 0.0f) || (duty > MOTOR_ID_DC_COMMON_MAX) || (duty_y > MOTOR_ID_DC_COMMON_MAX)
		|| (duty - duty_y > MOTOR_ID_DC_DUTY_MAX) || (duty_y - duty > MOTOR_ID_DC_DUTY_MAX)) {
		err_println("motor id: DC duty X %.3f, Y %.3f not possible (0..%.2f, difference max %.2f)", duty, duty_y, MOTOR_ID_DC_COMMON_MAX, MOTOR_ID_DC_DUTY_MAX);
		return -1;
	}
	if ((loops < 2) || (loops > MOTOR_ID_DC_LOOPS_MAX)) {
		err_println("motor id: %" PRIu32 " DC loops not possible (2..%u)", loops, MOTOR_ID_DC_LOOPS_MAX);
		return -1;
	}
	_mode = MOTOR_ID_MODE_DC;
	_pair = pair;
	_count = loops;
	_duty_dc = duty;
	_duty_dc_y = duty_y;
	_clear();
	return 0;
}

int smol_motor_id_prepare_rec(float duty, uint32_t loops) {
	if (!(duty >= 0.0f) || (duty > 1.0f)) {
		err_println("motor id: recovery duty %.3f not possible (0..1)", duty);
		return -1;
	}
	if ((loops < MOTOR_ID_REC_LOOPS_MIN) || (loops > MOTOR_ID_REC_LOOPS_MAX)) {
		err_println("motor id: %" PRIu32 " recovery loops not possible (%u..%u)", loops, MOTOR_ID_REC_LOOPS_MIN, MOTOR_ID_REC_LOOPS_MAX);
		return -1;
	}
	_mode = MOTOR_ID_MODE_REC;
	_pair = 0;
	_count = loops;
	_duty_rec = duty;
	_clear();
	return 0;
}

int smol_motor_id_prepare_sq(uint32_t pair, uint32_t n1, uint32_t n2, uint32_t half_loops, uint32_t cycles, float stop_rel_sd) {
	if (_check_pair(pair) != 0)
		return -1;
	if ((n1 < 1u) || (n2 < 1u) || (n1 > MOTOR_ID_SQ_N_MAX) || (n2 > MOTOR_ID_SQ_N_MAX) || (n1 == n2)) {
		err_println("motor id: square wave n1 %" PRIu32 ", n2 %" PRIu32 " cc not possible (1..%u, n1 and n2 different)", n1, n2, MOTOR_ID_SQ_N_MAX);
		return -1;
	}
	if ((half_loops < MOTOR_ID_SQ_HALF_LOOPS_MIN) || (half_loops > MOTOR_ID_SQ_HALF_LOOPS_MAX)) {
		err_println("motor id: square wave half %" PRIu32 " loops not possible (%u..%u)", half_loops, MOTOR_ID_SQ_HALF_LOOPS_MIN, MOTOR_ID_SQ_HALF_LOOPS_MAX);
		return -1;
	}
	if ((cycles < 1u) || (cycles > MOTOR_ID_SQ_CYCLES_MAX)) {
		err_println("motor id: square wave %" PRIu32 " cycles not possible (1..%u)", cycles, MOTOR_ID_SQ_CYCLES_MAX);
		return -1;
	}
	if (!(stop_rel_sd >= 0.0f) || (stop_rel_sd > 1.0f)) {
		err_println("motor id: square wave stop limit %.4f not possible (0..1)", stop_rel_sd);
		return -1;
	}
	if (!smol_cal_mem_claim(SMOL_CAL_MEM_ID_SQ))
		return -1;
	_mode = MOTOR_ID_MODE_SQ;
	_pair = pair;
	_count = cycles;
	_sq_n[0] = n1;
	_sq_n[1] = n2;
	_sq_half = half_loops;
	{
		const float vbus = smol_adc_vbus();
		const float v1 = 2.0f * (float)n1 / (float)MOTOR_ID_REC_CC_FULL * vbus;
		const float v2 = 2.0f * (float)n2 / (float)MOTOR_ID_REC_CC_FULL * vbus;
		const float dt = 1.0f / (float)SMOL_SERVO_LOOP_FREQ_HZ;
		sqkf_init(&_sq_kf, half_loops, v1, v2, dt, MOTOR_ID_SQ_DELAY_LOOPS, MOTOR_ID_SQ_KF_SKIP, MOTOR_ID_SQ_SAMPLE1_S / dt,
			MOTOR_ID_SQ_KF_R_MIN, MOTOR_ID_SQ_KF_Q_I, MOTOR_ID_SQ_KF_L0, MOTOR_ID_SQ_KF_R0, MOTOR_ID_SQ_KF_REL_SD0);
	}
	_sq_kf_snap.seq = 0;
	_sq_kf_snap.cycles = 0;
	_sq_kf_stop = false;
	_sq_kf_stop_rel = stop_rel_sd;
	_sq_kf_seq_read = 0;
	_sq_kf_stop_cycle = 0;
	_sq_kf_trace_n = 0;
	_sq_noise_sum = 0.0f;
	_sq_noise_sq = 0.0f;
	for (size_t s = 0; s < MOTOR_ID_SQ_SEGMENTS_MAX; ++s)
		for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p)
			for (size_t j = 0; j < 2; ++j)
				_sq_sum[s][p][j] = 0.0f;
	memset(&_sq_mag, 0, sizeof(_sq_mag));
	_sq_mag.align_min = INT32_MAX;
	_sq_mag.align_max = INT32_MIN;
	_sq_mag.cyc_min = INT32_MAX;
	_sq_mag.cyc_max = INT32_MIN;
	_clear();
	return 0;
}

void smol_motor_id_select_dyn(void) {
	_mode = MOTOR_ID_MODE_DYN;
}

bool __not_in_flash_func(smol_motor_id_uses_isense_cal)(void) {
	return _mode != MOTOR_ID_MODE_CAL;
}

static void __not_in_flash_func(_add)(uint32_t seg, const float amps[SMOL_SERVO_PHASES][2]) {
	for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
		for (size_t j = 0; j < 2; ++j) {
			float a = amps[p][j] - _base[p][j];
			_sum[seg][p][j] += a;
			_sum_sq[seg][p][j] += a * a;
		}
	}
}

static void __not_in_flash_func(_cal_add)(float sum[SMOL_SERVO_PHASES][2], const float amps[SMOL_SERVO_PHASES][2]) {
	for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p)
		for (size_t j = 0; j < 2; ++j)
			sum[p][j] += amps[p][j];
}

// calibration sweep: the cc of loop number n in the up or down part, t_up is the first loop of the up part
static uint32_t __not_in_flash_func(_cal_cc)(uint32_t n, uint32_t t_up, uint32_t sweep, uint32_t* dir, uint32_t* phase) {
	uint32_t q = n - t_up;
	*dir = q / sweep;
	q -= *dir * sweep;
	uint32_t i = q / _cal.loops;
	*phase = q - i * _cal.loops;
	return (*dir == 0) ? i : (_cal.n - 1u - i);
}

static smol_motor_id_step_t __not_in_flash_func(_cal_step)(const float amps[SMOL_SERVO_PHASES][2], const smol_isense_sel_t* sel, smol_bridge_out_t* out) {
	uint32_t n = _loops;
	_loops = n + 1;

	const uint32_t t_base0 = _cal.warm_loops;
	const uint32_t t_up = t_base0 + MOTOR_ID_SETTLE_LOOPS;
	const uint32_t sweep = _cal.n * _cal.loops;
	const uint32_t t_base1 = t_up + 2u * sweep;
	const uint32_t t_end = t_base1 + MOTOR_ID_SETTLE_LOOPS;

	// the samples of this loop
	if ((n >= t_base0 + MOTOR_ID_SETTLE_LOOPS / 2) && (n < t_up)) {
		_cal_add(_calm.base_sum[0], amps);
	}
	else if ((n >= t_up) && (n < t_base1)) {
		uint32_t dir = 0;
		uint32_t phase = 0;
		uint32_t i = _cal_cc(n, t_up, sweep, &dir, &phase);
		if (_cal.xt < SMOL_SERVO_PHASES) {
			// terminal sweep: each terminal by the cc of X in the PWM period of its samples
			for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
				const uint32_t c = sel->cc[p][_cal.xt];
				if (c >= MOTOR_ID_CAL_N_MAX)
					continue;
				for (size_t j = 0; j < 2; ++j) {
					_calm.sum[0][c][p][j] += amps[p][j];
					_calm.sum_sq[0][c][p][j] += amps[p][j] * amps[p][j];
				}
				_calm.sum[1][c][p][0] += 1.0f;
			}
			_added += 1;
		}
		else if (phase >= MOTOR_ID_CAL_SKIP_LOOPS) {
			_cal_add(_calm.sum[dir][i], amps);
			for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p)
				for (size_t j = 0; j < 2; ++j)
					_calm.sum_sq[dir][i][p][j] += amps[p][j] * amps[p][j];
			_added += 1;
		}
	}
	else if (n >= t_base1 + MOTOR_ID_SETTLE_LOOPS / 2) {
		_cal_add(_calm.base_sum[1], amps);
	}
	if (n + 1u >= t_end) {
		smol_bridge_out_off(out);
		return SMOL_MOTOR_ID_DONE;
	}

	// output for the next loop: warmup, duty 0, sweep, duty 0 (terminal sweep: base_cc, sweep, base_cc)
	uint32_t nn = n + 1u;
	uint32_t cc = (_cal.xt < SMOL_SERVO_PHASES) ? _cal.base : 0u;
	if (nn < t_base0) {
		cc = _cal.warm_cc;
	}
	else if ((nn >= t_up) && (nn < t_base1)) {
		uint32_t dir = 0;
		uint32_t phase = 0;
		cc = _cal.lo + _cal_cc(nn, t_up, sweep, &dir, &phase);
		if (_cal.xt < SMOL_SERVO_PHASES) {
			if (nn & 1u)
				cc = 2u * _cal.base - cc;
			const float dx = (float)cc / (float)MOTOR_ID_REC_CC_FULL;
			const float db = (float)_cal.base / (float)MOTOR_ID_REC_CC_FULL;
			for (size_t k = 0; k < SMOL_SERVO_PWM_PER_LOOP; ++k) {
				for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
					out->duty[k][p] = (p == _cal.xt) ? dx : db;
					out->enable[k][p] = true;
				}
			}
			return SMOL_MOTOR_ID_RUN;
		}
	}
	float d = (float)cc / (float)MOTOR_ID_REC_CC_FULL;
	for (size_t k = 0; k < SMOL_SERVO_PWM_PER_LOOP; ++k) {
		for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
			out->duty[k][p] = (p == _cal.off) ? 0.0f : d;
			out->enable[k][p] = (p != _cal.off);
		}
	}
	return SMOL_MOTOR_ID_RUN;
}

void __not_in_flash_func(smol_motor_id_set_mag)(uint32_t raw) {
	_sq_mag.raw = raw;
}

/**
 * Square-wave test: update the unwrapped encoder angle from the raw reading. A reading is valid with even parity (bit 15) and no error flag (bit 14). An invalid reading keeps the last angle.
 */
static void __not_in_flash_func(_sq_mag_update)(void) {
	uint32_t raw = _sq_mag.raw & 0xffffu;
	if ((__builtin_popcount(raw) & 1) || (raw & 0x4000u)) {
		_sq_mag.bad += 1u;
		return;
	}
	_sq_mag.good += 1u;
	uint32_t a = raw & 0x3fffu;
	if (!_sq_mag.have_ref) {
		_sq_mag.have_ref = true;
		_sq_mag.last = a;
		_sq_mag.ang = 0;
		return;
	}
	int32_t d = (int32_t)a - (int32_t)_sq_mag.last;
	if (d > 8192)
		d -= 16384;
	else if (d < -8192)
		d += 16384;
	_sq_mag.ang += d;
	_sq_mag.last = a;
}

smol_motor_id_step_t __not_in_flash_func(smol_motor_id_step)(const float amps[SMOL_SERVO_PHASES][2], const smol_isense_sel_t* sel, smol_bridge_out_t* out) {
	if (_mode == MOTOR_ID_MODE_CAL)
		return _cal_step(amps, sel, out);
	if (_mode == MOTOR_ID_MODE_DYN)
		return smol_motor_dyn_step(amps, sel, out, _sq_mag.raw);

	uint32_t n = _loops;
	_loops = n + 1;

	// settle and baseline, see the file comment
	if (n < MOTOR_ID_SETTLE_LOOPS) {
		if (n >= MOTOR_ID_SETTLE_LOOPS / 2) {
			for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p)
				for (size_t j = 0; j < 2; ++j)
					_base_sum[p][j] += amps[p][j];
			if (_mode == MOTOR_ID_MODE_SQ) {
				for (size_t j = 0; j < 2; ++j) {
					const float yv = 0.5f * (amps[_pair_x[_pair]][j] - amps[_pair_y[_pair]][j]);
					_sq_noise_sum += yv;
					_sq_noise_sq += yv * yv;
				}
			}
		}
		if (n == MOTOR_ID_SETTLE_LOOPS - 1) {
			const float k = 1.0f / (float)(MOTOR_ID_SETTLE_LOOPS - MOTOR_ID_SETTLE_LOOPS / 2);
			for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p)
				for (size_t j = 0; j < 2; ++j)
					_base[p][j] = _base_sum[p][j] * k;
			if (_mode == MOTOR_ID_MODE_SQ) {
				// variance of one y value, the measurement noise of the estimator
				const float kn = 0.5f * k;
				const float mean = _sq_noise_sum * kn;
				float var = _sq_noise_sq * kn - mean * mean;
				_sq_kf.r = (var > MOTOR_ID_SQ_KF_R_MIN) ? var : MOTOR_ID_SQ_KF_R_MIN;
			}
		}
	}
	else if (_mode != MOTOR_ID_MODE_REC) {
		// abort check after the baseline: the bridge goes off at once. Not in the recovery test: it has no differential voltage, and its amplifier errors are larger than the limit.
		// The valid samples of this loop (smol_isense_check_a): both valid, the smaller magnitude, else the valid sample.
		for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
			float a = smol_isense_check_a(amps[p], _base[p], sel->ok[p]);
			if (a > MOTOR_ID_ABORT_A) {
				_abort_phase = p;
				_abort_a = a;
				_abort_loop = n;
				for (size_t q = 0; q < SMOL_SERVO_PHASES; ++q) {
					_abort_amps[q][0] = amps[q][0] - _base[q][0];
					_abort_amps[q][1] = amps[q][1] - _base[q][1];
				}
				_aborted = true;
				smol_bridge_out_off(out);
				return SMOL_MOTOR_ID_ABORT;
			}
		}
	}

	// m: loop number after the settle phase, m_next: the loop number of the output that this loop computes
	int32_t m = (int32_t)n - (int32_t)MOTOR_ID_SETTLE_LOOPS;
	int32_t m_next = m + 1;

	if (_mode == MOTOR_ID_MODE_PULSE) {
		if (m >= 0) {
			uint32_t cycle = (uint32_t)m / MOTOR_ID_PULSE_SEGMENTS;
			uint32_t seg = (uint32_t)m % MOTOR_ID_PULSE_SEGMENTS;
			// cycle 0 is not added: its first segments have the samples from before the first pulse
			if (cycle >= 1) {
				_add(seg, amps);
				if (seg == MOTOR_ID_PULSE_SEGMENTS - 1)
					_added = cycle;
			}
			if ((cycle >= _count) && (seg == MOTOR_ID_PULSE_SEGMENTS - 1)) {
				smol_bridge_out_off(out);
				return SMOL_MOTOR_ID_DONE;
			}
		}
	}
	else if (_mode == MOTOR_ID_MODE_SQ) {
		_sq_mag_update();
		const int32_t ang = _sq_mag.ang;
		if (m == -1)
			_sq_mag.ang_settle = ang;
		if ((m >= 0) && (m < (int32_t)MOTOR_ID_SQ_ALIGN_LOOPS)) {
			if (ang < _sq_mag.align_min)
				_sq_mag.align_min = ang;
			if (ang > _sq_mag.align_max)
				_sq_mag.align_max = ang;
			if (m == (int32_t)MOTOR_ID_SQ_ALIGN_LOOPS - 1)
				_sq_mag.ang_align = ang;
		}
		if (m >= (int32_t)MOTOR_ID_SQ_ALIGN_LOOPS) {
			const uint32_t period = MOTOR_ID_SQ_PARTS * _sq_half;
			const uint32_t mc = (uint32_t)m - MOTOR_ID_SQ_ALIGN_LOOPS;
			uint32_t cycle = mc / period;
			uint32_t seg = mc - cycle * period;
			if (cycle <= MOTOR_ID_SQ_CYCLES_MAX)
				_sq_mag.cyc_sum[cycle] += ang;
			// cycle 0 is not added: it starts at the alignment current
			if (cycle >= 1) {
				for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p)
					for (size_t j = 0; j < 2; ++j)
						_sq_sum[seg][p][j] += amps[p][j] - _base[p][j];
				_sq_mag.seg_sum[seg] += ang;
				{
					const uint32_t px = _pair_x[_pair];
					const uint32_t py = _pair_y[_pair];
					const float y0 = 0.5f * ((amps[px][0] - _base[px][0]) - (amps[py][0] - _base[py][0]));
					const float y1 = 0.5f * ((amps[px][1] - _base[px][1]) - (amps[py][1] - _base[py][1]));
					if (sqkf_step(&_sq_kf, seg, y0, y1)) {
						// end of a cycle: copy the state for core 0
						_sq_kf_snap.seq += 1u;
						__dmb();
						for (size_t a = 0; a < SQKF_N; ++a) {
							_sq_kf_snap.x[a] = _sq_kf.x[a];
							for (size_t b = 0; b < SQKF_N; ++b)
								_sq_kf_snap.P[a][b] = _sq_kf.P[a][b];
						}
						_sq_kf_snap.updates = _sq_kf.updates;
						_sq_kf_snap.nis_sum = _sq_kf.nis_sum;
						_sq_kf_snap.cycles = _sq_kf.cycles;
						__dmb();
						_sq_kf_snap.seq += 1u;
					}
				}
				if (ang < _sq_mag.cyc_min)
					_sq_mag.cyc_min = ang;
				if (ang > _sq_mag.cyc_max)
					_sq_mag.cyc_max = ang;
				if (seg == period - 1u)
					_added = cycle;
			}
			if (((cycle >= _count) || ((cycle >= 1u) && _sq_kf_stop)) && (seg == period - 1u)) {
				smol_bridge_out_off(out);
				return SMOL_MOTOR_ID_DONE;
			}
		}
	}
	else if (_mode == MOTOR_ID_MODE_REC) {
		if (m >= 0) {
			uint32_t bin = ((uint32_t)m * MOTOR_ID_REC_BINS) / _count;
			_add(bin, amps);
			_bin_n[bin] += 1;
			_added = (uint32_t)m + 1;
			if ((uint32_t)m + 1 >= _count) {
				smol_bridge_out_off(out);
				return SMOL_MOTOR_ID_DONE;
			}
		}
		// all 3 terminals: same duty, low side on in the settle phase
		float d = (m_next >= 0) ? _duty_rec : 0.0f;
		for (size_t k = 0; k < SMOL_SERVO_PWM_PER_LOOP; ++k) {
			for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
				out->duty[k][p] = d;
				out->enable[k][p] = true;
			}
		}
		return SMOL_MOTOR_ID_RUN;
	}
	else {
		if (m >= 0) {
			if ((uint32_t)m >= _count / 2) {
				_add(0, amps);
				_added = (uint32_t)m + 1 - _count / 2;
			}
			if ((uint32_t)m + 1 >= _count) {
				smol_bridge_out_off(out);
				return SMOL_MOTOR_ID_DONE;
			}
		}
	}

	// output for the next loop: freewheel, then the pulses or the DC duty
	uint32_t x = _pair_x[_pair];
	uint32_t y = _pair_y[_pair];
	uint32_t z = _pair_z[_pair];
	const float zero = ((_mode == MOTOR_ID_MODE_PULSE) || (_mode == MOTOR_ID_MODE_SQ)) ? _duty_zero : _duty_dc_y;
	for (size_t k = 0; k < SMOL_SERVO_PWM_PER_LOOP; ++k) {
		out->duty[k][x] = zero;
		out->duty[k][y] = zero;
		out->duty[k][z] = 0.0f;
		out->enable[k][x] = true;
		out->enable[k][y] = true;
		out->enable[k][z] = false;
	}
	if (m_next >= 0) {
		if (_mode == MOTOR_ID_MODE_PULSE) {
			uint32_t next_seg = (uint32_t)m_next % MOTOR_ID_PULSE_SEGMENTS;
#if defined(DEBUG_PWMA_COPY_GPIO) && defined(DEBUG_LOOP_IRQ_WITH_GPIO)
			// scope marker for the latency check: a gap of approx. 0.54 us (measured) in the loop IRQ signal, in the loop that calculates the output of segment 0
			if (next_seg == 0) {
				gpio_out_put_fast(DEBUG_LOOP_IRQ_WITH_GPIO, 0);
				for (int i = 0; i < 20; ++i)
					__asm volatile("nop");
				gpio_out_put_fast(DEBUG_LOOP_IRQ_WITH_GPIO, 1);
			}
#endif
			if ((next_seg == 0) || (next_seg == 9)) {
				out->duty[MOTOR_ID_PULSE_PERIOD][x] = _duty_pulse_up;
				out->duty[MOTOR_ID_PULSE_PERIOD][y] = _duty_pulse_dn;
			}
			else if ((next_seg == 3) || (next_seg == 6)) {
				out->duty[MOTOR_ID_PULSE_PERIOD][x] = _duty_pulse_dn;
				out->duty[MOTOR_ID_PULSE_PERIOD][y] = _duty_pulse_up;
			}
		}
		else if (_mode == MOTOR_ID_MODE_SQ) {
			// alignment: level 1. Then part q of the cycle: even = drive at level q / 2, odd = freewheel.
			uint32_t q = 0;
			if ((uint32_t)m_next >= MOTOR_ID_SQ_ALIGN_LOOPS)
				q = (((uint32_t)m_next - MOTOR_ID_SQ_ALIGN_LOOPS) % (MOTOR_ID_SQ_PARTS * _sq_half)) / _sq_half;
			uint32_t nh = _sq_n[q / 2u];
			uint32_t cc_x = MOTOR_ID_PULSE_ZERO_CC + nh;
			uint32_t cc_y = MOTOR_ID_PULSE_ZERO_CC - nh;
			// freewheel: both low sides on
			if (q & 1u) {
				cc_x = 0u;
				cc_y = 0u;
			}
			for (size_t k = 0; k < SMOL_SERVO_PWM_PER_LOOP; ++k) {
				out->duty[k][x] = (float)cc_x / (float)MOTOR_ID_REC_CC_FULL;
				out->duty[k][y] = (float)cc_y / (float)MOTOR_ID_REC_CC_FULL;
			}
		}
		else {
			for (size_t k = 0; k < SMOL_SERVO_PWM_PER_LOOP; ++k) {
				out->duty[k][x] = _duty_dc;
				out->duty[k][y] = _duty_dc_y;
			}
		}
	}

	return SMOL_MOTOR_ID_RUN;
}

static void _segment_stats(size_t s, float n, float m[SMOL_SERVO_PHASES][2], float sd[SMOL_SERVO_PHASES][2]) {
	for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
		for (size_t j = 0; j < 2; ++j) {
			m[p][j] = _sum[s][p][j] / n;
			float var = _sum_sq[s][p][j] / n - m[p][j] * m[p][j];
			sd[p][j] = sqrtf(fmaxf(var, 0.0f));
		}
	}
}

static void _print_segment(const char* label, unsigned s, float m[SMOL_SERVO_PHASES][2], float sd[SMOL_SERVO_PHASES][2]) {
	info_println("motor id: %s%u  %7.1f %7.1f %7.1f %7.1f %7.1f %7.1f  (%5.1f %5.1f %5.1f %5.1f %5.1f %5.1f)", label, s,
		1e3f * m[0][0], 1e3f * m[0][1], 1e3f * m[1][0], 1e3f * m[1][1], 1e3f * m[2][0], 1e3f * m[2][1],
		1e3f * sd[0][0], 1e3f * sd[0][1], 1e3f * sd[1][0], 1e3f * sd[1][1], 1e3f * sd[2][0], 1e3f * sd[2][1]);
}

/**
 * Automatic sequence (id_auto), core 0: incremental 2-phase / 3-phase classification with the pulse test.
 * One block is 6 runs: the 3 pairs, each at the 2 widths of _auto_w_ns. Each run gives one value of d. Core 0 keeps the mean and the variance of d over the blocks for each pair and width.
 * After each block: slope g = (d(W2) - d(W1)) / (W2 - W1) for each pair (the difference cancels the intercept), L = U_bus / g, s = L_max / (L_mid + L_min), and the standard deviations of g and s from the scatter of d (delta method).
 * Stop (from AUTO_MIN_BLOCKS on), when all of these are true with a margin of AUTO_K_SD standard deviations:
 *  - each pair is open (g below U_bus / SMOL_MOTOR_ID_L_OPEN_H) or closed (g above it)
 *  - if all 3 pairs are closed: s is above SMOL_MOTOR_ID_S_2PH or below SMOL_MOTOR_ID_S_3PH
 * At the block limit without a stop, the result is UNCLEAR, with the value of s.
 * Each run ends in MOTOR_ID_DONE. smol_motor_id_evaluate() stores d, and core 0 requests OFF. smol_motor_id_core0_run() then starts the next run.
 * A run that ends without a result (stop, fault, abort) cancels the sequence.
 */
#define AUTO_WIDTHS (2u)
#define AUTO_RUNS (SMOL_MOTOR_ID_PAIRS * AUTO_WIDTHS)
#define AUTO_MIN_BLOCKS (3u)
#define AUTO_MAX_BLOCKS (256u)
#define AUTO_K_SD (3.0f)
static const uint32_t _auto_w_ns[AUTO_WIDTHS] = {1000, 8000};
static struct {
	bool active;
	bool seen_running;
	bool have_result;
	// run in the block (0..AUTO_RUNS - 1): pair = run / AUTO_WIDTHS, width = run % AUTO_WIDTHS
	uint32_t run;
	uint32_t blocks;
	uint32_t max_blocks;
	uint32_t cycles;
	// Welford: mean and sum of the squared deviations of d over the blocks
	float d_mean[SMOL_MOTOR_ID_PAIRS][AUTO_WIDTHS];
	float d_m2[SMOL_MOTOR_ID_PAIRS][AUTO_WIDTHS];
	// effective pulse width of each width step (the same for all pairs)
	float w_s[AUTO_WIDTHS];
	float vbus_sum;
	uint32_t vbus_n;
} _auto;

static int _auto_start_run(void) {
	uint32_t pair = _auto.run / AUTO_WIDTHS;
	uint32_t w_ns = _auto_w_ns[_auto.run % AUTO_WIDTHS];
	_auto.seen_running = false;
	_auto.have_result = false;
	if (smol_motor_id_prepare_pulse(pair, w_ns, _auto.cycles) != 0)
		return -1;
	return smol_servo_loop_request_state(SMOL_LOOP_MOTOR_ID);
}

int smol_motor_id_auto_start(uint32_t cycles, uint32_t max_blocks) {
	if (_auto.active) {
		warn_println("motor id: the automatic sequence runs");
		return -1;
	}
	if ((cycles < 1u) || (cycles > MOTOR_ID_CYCLES_MAX)) {
		err_println("motor id: %" PRIu32 " cycles not possible (1..%u)", cycles, MOTOR_ID_CYCLES_MAX);
		return -1;
	}
	if ((max_blocks < AUTO_MIN_BLOCKS) || (max_blocks > AUTO_MAX_BLOCKS)) {
		err_println("motor id: %" PRIu32 " blocks not possible (%u..%u)", max_blocks, AUTO_MIN_BLOCKS, AUTO_MAX_BLOCKS);
		return -1;
	}
	memset(&_auto, 0, sizeof(_auto));
	_auto.cycles = cycles;
	_auto.max_blocks = max_blocks;
	_auto.active = true;
	const float block_s = (float)AUTO_RUNS * ((float)cycles * MOTOR_ID_PULSE_SEGMENTS + MOTOR_ID_SETTLE_LOOPS) / (float)SMOL_SERVO_LOOP_FREQ_HZ;
	info_println("motor id: automatic sequence, blocks of %u runs of %" PRIu32 " cycles (approx. %.2f s each), %u..%" PRIu32 " blocks, W %" PRIu32 " and %" PRIu32 " ns, current sense table %s",
		AUTO_RUNS, cycles, block_s, AUTO_MIN_BLOCKS, max_blocks, _auto_w_ns[0], _auto_w_ns[1],
		smol_isense_cal_valid() ? "in use" : "not in use");
	if (_auto_start_run() != 0) {
		_auto.active = false;
		return -1;
	}
	return 0;
}

/**
 * Recovery sweep (id_rec), core 0: the recovery test at the PWM compare values lo, lo + step, .. hi (0..MOTOR_ID_REC_CC_FULL, duty = cc / MOTOR_ID_REC_CC_FULL), in the same way as the automatic sequence. With step 1, the sweep uses each PWM value.
 */
static struct {
	bool active;
	bool seen_running;
	bool have_result;
	uint32_t cc;
	uint32_t hi;
	uint32_t step;
	uint32_t loops;
} _rec;

bool smol_motor_id_cal_printing(void) {
	return _cal.printing;
}

bool smol_motor_id_sequence_active(void) {
	return _auto.active || _rec.active || smol_motor_dyn_sequence_active();
}

void smol_motor_id_auto_cancel(void) {
	smol_motor_dyn_cancel();
	if (_auto.active) {
		_auto.active = false;
		warn_println("motor id: automatic sequence cancelled in block %" PRIu32 ", run %" PRIu32, _auto.blocks + 1u, _auto.run);
	}
	if (_rec.active) {
		_rec.active = false;
		warn_println("motor id: recovery sweep cancelled at cc %" PRIu32, _rec.cc);
	}
}

static int _rec_start_run(void) {
	_rec.seen_running = false;
	_rec.have_result = false;
	// _duty_to_cc() gives this cc again: cc / FULL * FULL + 0.5, truncated
	if (smol_motor_id_prepare_rec((float)_rec.cc / (float)MOTOR_ID_REC_CC_FULL, _rec.loops) != 0)
		return -1;
	return smol_servo_loop_request_state(SMOL_LOOP_MOTOR_ID);
}

int smol_motor_id_rec_start(uint32_t lo_cc, uint32_t hi_cc, uint32_t step_cc, uint32_t loops) {
	if (_auto.active || _rec.active) {
		warn_println("motor id: a sequence runs");
		return -1;
	}
	if ((lo_cc > hi_cc) || (hi_cc > MOTOR_ID_REC_CC_FULL) || (step_cc == 0u)) {
		err_println("motor id: recovery sweep cc %" PRIu32 "..%" PRIu32 " step %" PRIu32 " not possible (0..%u)", lo_cc, hi_cc, step_cc, (unsigned)MOTOR_ID_REC_CC_FULL);
		return -1;
	}
	_rec.cc = lo_cc;
	_rec.hi = hi_cc;
	_rec.step = step_cc;
	_rec.loops = loops;
	uint32_t runs = (hi_cc - lo_cc) / step_cc + 1u;
	info_println("motor id: recovery sweep, all 3 terminals at the same duty, cc %" PRIu32 "..%" PRIu32 " step %" PRIu32 " of %u, %" PRIu32 " runs (approx. %.1f s)",
		lo_cc, hi_cc, step_cc, (unsigned)MOTOR_ID_REC_CC_FULL, runs, (float)runs * (float)(loops + MOTOR_ID_SETTLE_LOOPS) / (float)SMOL_SERVO_LOOP_FREQ_HZ);
	info_println("motor id: rec lines: duty, cc, then A0 A1 B0 B1 C0 C1 in mA minus baseline: mean and sigma of the last time bin, drift = bin 1 - bin 8");
	_rec.active = true;
	if (_rec_start_run() != 0) {
		_rec.active = false;
		return -1;
	}
	return 0;
}

static void _evaluate_rec(void) {
	const size_t last = MOTOR_ID_REC_BINS - 1;
	if ((_bin_n[1] == 0) || (_bin_n[last] == 0)) {
		err_println("motor id: recovery test has not enough loops");
		return;
	}
	float m[SMOL_SERVO_PHASES][2];
	float sd[SMOL_SERVO_PHASES][2];
	float m1[SMOL_SERVO_PHASES][2];
	float sd1[SMOL_SERVO_PHASES][2];
	_segment_stats(last, (float)_bin_n[last], m, sd);
	_segment_stats(1, (float)_bin_n[1], m1, sd1);
	uint32_t cc = (uint32_t)(_duty_rec * (float)MOTOR_ID_REC_CC_FULL + 0.5f);
	info_println("motor id: rec %.4f cc %" PRIu32 " mean %.2f %.2f %.2f %.2f %.2f %.2f mA", _duty_rec, cc,
		1e3f * m[0][0], 1e3f * m[0][1], 1e3f * m[1][0], 1e3f * m[1][1], 1e3f * m[2][0], 1e3f * m[2][1]);
	info_println("motor id: rec %.4f cc %" PRIu32 " sigma %.2f %.2f %.2f %.2f %.2f %.2f mA", _duty_rec, cc,
		1e3f * sd[0][0], 1e3f * sd[0][1], 1e3f * sd[1][0], 1e3f * sd[1][1], 1e3f * sd[2][0], 1e3f * sd[2][1]);
	info_println("motor id: rec %.4f cc %" PRIu32 " drift %.2f %.2f %.2f %.2f %.2f %.2f mA", _duty_rec, cc,
		1e3f * (m1[0][0] - m[0][0]), 1e3f * (m1[0][1] - m[0][1]), 1e3f * (m1[1][0] - m[1][0]),
		1e3f * (m1[1][1] - m[1][1]), 1e3f * (m1[2][0] - m[2][0]), 1e3f * (m1[2][1] - m[2][1]));
	info_println("motor id: rec %.4f cc %" PRIu32 " base %.2f %.2f %.2f %.2f %.2f %.2f mA", _duty_rec, cc,
		1e3f * _base[0][0], 1e3f * _base[0][1], 1e3f * _base[1][0], 1e3f * _base[1][1], 1e3f * _base[2][0], 1e3f * _base[2][1]);
	if (_rec.active) {
		_rec.have_result = true;
		return;
	}
	// single run: baseline and all time bins
	info_println("motor id: rec baseline A %.3f %.3f B %.3f %.3f C %.3f %.3f A", _base[0][0], _base[0][1], _base[1][0], _base[1][1], _base[2][0], _base[2][1]);
	for (size_t b = 0; b < MOTOR_ID_REC_BINS; ++b) {
		if (_bin_n[b] == 0)
			continue;
		_segment_stats(b, (float)_bin_n[b], m, sd);
		info_println("motor id: rec bin %u (%" PRIu32 " loops) %.2f %.2f %.2f %.2f %.2f %.2f mA", (unsigned)b, _bin_n[b],
			1e3f * m[0][0], 1e3f * m[0][1], 1e3f * m[1][0], 1e3f * m[1][1], 1e3f * m[2][0], 1e3f * m[2][1]);
	}
}

int smol_motor_id_cal_start(uint32_t lo_cc, uint32_t hi_cc, uint32_t loops, uint32_t warm_s, uint32_t warm_cc, uint32_t off_phase) {
	if (_auto.active || _rec.active || _cal.printing) {
		warn_println("motor id: a sequence runs");
		return -1;
	}
	if ((lo_cc > hi_cc) || (hi_cc > MOTOR_ID_REC_CC_FULL) || (warm_cc > MOTOR_ID_REC_CC_FULL)) {
		err_println("motor id: calibration sweep cc %" PRIu32 "..%" PRIu32 ", warmup cc %" PRIu32 " not possible (0..%u)", lo_cc, hi_cc, warm_cc, (unsigned)MOTOR_ID_REC_CC_FULL);
		return -1;
	}
	if ((loops < MOTOR_ID_CAL_LOOPS_MIN) || (loops > MOTOR_ID_CAL_LOOPS_MAX) || (warm_s > MOTOR_ID_CAL_WARM_S_MAX)) {
		err_println("motor id: calibration sweep %" PRIu32 " loops per cc (%u..%u), warmup %" PRIu32 " s (0..%u) not possible",
			loops, MOTOR_ID_CAL_LOOPS_MIN, MOTOR_ID_CAL_LOOPS_MAX, warm_s, MOTOR_ID_CAL_WARM_S_MAX);
		return -1;
	}
	if (!smol_cal_mem_claim(SMOL_CAL_MEM_ID_CAL))
		return -1;
	_mode = MOTOR_ID_MODE_CAL;
	_pair = 0;
	_cal.lo = lo_cc;
	_cal.n = hi_cc - lo_cc + 1u;
	_cal.loops = loops;
	_cal.warm_loops = warm_s * SMOL_SERVO_LOOP_FREQ_HZ;
	_cal.warm_cc = warm_cc;
	_cal.off = (off_phase < SMOL_SERVO_PHASES) ? off_phase : SMOL_SERVO_PHASES;
	_cal.nosave = (off_phase == SMOL_SERVO_PHASES + 1u);
	_cal.xt = SMOL_SERVO_PHASES;
	_cal.base = 0u;
	for (size_t dir = 0; dir < 2; ++dir) {
		for (size_t i = 0; i < _cal.n; ++i) {
			for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
				for (size_t j = 0; j < 2; ++j) {
					_calm.sum[dir][i][p][j] = 0.0f;
					_calm.sum_sq[dir][i][p][j] = 0.0f;
				}
			}
		}
		for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p)
			for (size_t j = 0; j < 2; ++j)
				_calm.base_sum[dir][p][j] = 0.0f;
	}
	_clear();
	float secs = ((float)_cal.warm_loops + 2.0f * (float)MOTOR_ID_SETTLE_LOOPS + 2.0f * (float)_cal.n * (float)loops) / (float)SMOL_SERVO_LOOP_FREQ_HZ;
	if (_cal.off < SMOL_SERVO_PHASES)
		info_println("motor id: calibration sweep, terminal %c off (floating), the other 2 at the same duty, no table file", 'A' + (char)_cal.off);
	info_println("motor id: calibration sweep, %s at the same duty: warmup %" PRIu32 " s at cc %" PRIu32 ", baseline, cc %" PRIu32 "..%" PRIu32 " up and down, %" PRIu32 " loops per cc (first %u not used), baseline (approx. %.1f s)",
		(_cal.off < SMOL_SERVO_PHASES) ? "2 terminals" : "all 3 terminals", warm_s, warm_cc, lo_cc, hi_cc, loops, MOTOR_ID_CAL_SKIP_LOOPS, secs);
	return smol_servo_loop_request_state(SMOL_LOOP_MOTOR_ID);
}

int smol_motor_id_xt_start(uint32_t xt, uint32_t lo_cc, uint32_t hi_cc, uint32_t loops, uint32_t base_cc, uint32_t warm_s) {
	if (_auto.active || _rec.active || _cal.printing) {
		warn_println("motor id: a sequence runs");
		return -1;
	}
	// the step and the mirror on different sides of base_cc, all in 1..CC_FULL - 1, the voltage step at most MOTOR_ID_XT_DCC_MAX
	const bool below = (hi_cc < base_cc);
	const bool above = (lo_cc > base_cc);
	const uint32_t far = below ? lo_cc : hi_cc;
	const uint32_t dcc = (far > base_cc) ? far - base_cc : base_cc - far;
	if ((xt >= SMOL_SERVO_PHASES) || (lo_cc > hi_cc) || (lo_cc < 1u) || (hi_cc >= MOTOR_ID_REC_CC_FULL) || !(below || above) || (dcc > MOTOR_ID_XT_DCC_MAX)
		|| (2u * base_cc < lo_cc) || (2u * base_cc - lo_cc >= MOTOR_ID_REC_CC_FULL) || (2u * base_cc <= hi_cc) || (2u * base_cc - hi_cc < 1u)) {
		err_println("motor id: terminal sweep terminal %" PRIu32 " cc %" PRIu32 "..%" PRIu32 " base %" PRIu32 " not possible (terminal 0..2, the cc range on one side of base, mirror 2 base - cc in 1..%u, |cc - base| <= %u)",
			xt, lo_cc, hi_cc, base_cc, (unsigned)MOTOR_ID_REC_CC_FULL - 1u, (unsigned)MOTOR_ID_XT_DCC_MAX);
		return -1;
	}
	if ((loops < 2u) || (loops > MOTOR_ID_CAL_LOOPS_MAX) || (warm_s > MOTOR_ID_CAL_WARM_S_MAX)) {
		err_println("motor id: terminal sweep %" PRIu32 " loops per cc (2..%u), warmup %" PRIu32 " s (0..%u) not possible", loops, MOTOR_ID_CAL_LOOPS_MAX, warm_s, MOTOR_ID_CAL_WARM_S_MAX);
		return -1;
	}
	if (!smol_cal_mem_claim(SMOL_CAL_MEM_ID_CAL))
		return -1;
	_mode = MOTOR_ID_MODE_CAL;
	_pair = 0;
	_cal.lo = lo_cc;
	_cal.n = hi_cc - lo_cc + 1u;
	_cal.loops = loops;
	_cal.warm_loops = warm_s * SMOL_SERVO_LOOP_FREQ_HZ;
	_cal.warm_cc = base_cc;
	_cal.off = SMOL_SERVO_PHASES;
	_cal.nosave = false;
	_cal.xt = xt;
	_cal.base = base_cc;
	memset(_calm.sum, 0, sizeof(_calm.sum));
	memset(_calm.sum_sq, 0, sizeof(_calm.sum_sq));
	memset(_calm.base_sum, 0, sizeof(_calm.base_sum));
	_clear();
	float secs = ((float)_cal.warm_loops + 2.0f * (float)MOTOR_ID_SETTLE_LOOPS + 2.0f * (float)_cal.n * (float)loops) / (float)SMOL_SERVO_LOOP_FREQ_HZ;
	info_println("motor id: terminal sweep, terminal %c at cc %" PRIu32 "..%" PRIu32 " (even loops) and %" PRIu32 "..%" PRIu32 " (odd loops), the other 2 at cc %" PRIu32 ", up and down, %" PRIu32 " loops per cc, warmup %" PRIu32 " s (approx. %.1f s)",
		'A' + (char)xt, lo_cc, hi_cc, 2u * base_cc - hi_cc, 2u * base_cc - lo_cc, base_cc, loops, warm_s, secs);
	return smol_servo_loop_request_state(SMOL_LOOP_MOTOR_ID);
}

/**
 * Input of the table fit (smol_isense_cal_build): the mean of the up and the down value at point i, in A. Sample 0 relative to ZERO_CAL, sample 1 relative to the mean of the start and the end baseline. The standard deviation of one loop, up and down pooled.
 */
static void _cal_point(uint32_t i, float mean_a[SMOL_SERVO_PHASES][2], float sd_a[SMOL_SERVO_PHASES][2], void* ctx) {
	(void)ctx;
	const float n = (float)(_cal.loops - MOTOR_ID_CAL_SKIP_LOOPS);
	const float kb = 0.5f / (float)(MOTOR_ID_SETTLE_LOOPS - MOTOR_ID_SETTLE_LOOPS / 2);
	for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
		for (size_t j = 0; j < 2; ++j) {
			float mu = _calm.sum[0][i][p][j] / n;
			float md = _calm.sum[1][i][p][j] / n;
			float var = 0.5f * (_calm.sum_sq[0][i][p][j] / n - mu * mu + _calm.sum_sq[1][i][p][j] / n - md * md);
			float ref = (j == 1) ? kb * (_calm.base_sum[0][p][j] + _calm.base_sum[1][p][j]) : 0.0f;
			mean_a[p][j] = 0.5f * (mu + md) - ref;
			sd_a[p][j] = sqrtf(fmaxf(var, 0.0f));
		}
	}
}

static void _evaluate_cal(void) {
	const float kb = 1e3f / (float)(MOTOR_ID_SETTLE_LOOPS - MOTOR_ID_SETTLE_LOOPS / 2);
	smol_isense_cal_header_t h = {0};
	for (size_t b = 0; b < 2; ++b) {
		float (*s)[2] = _calm.base_sum[b];
		info_println("motor id: cal base %s %.1f %.1f %.1f %.1f %.1f %.1f mA", b ? "end" : "start",
			kb * s[0][0], kb * s[0][1], kb * s[1][0], kb * s[1][1], kb * s[2][0], kb * s[2][1]);
		for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
			for (size_t j = 0; j < 2; ++j) {
				float ma = kb * s[p][j];
				int16_t v = (int16_t)((ma > 0.0f) ? (ma + 0.5f) : (ma - 0.5f));
				if (b == 0)
					h.base_start_ma[p][j] = v;
				else
					h.base_end_ma[p][j] = v;
			}
		}
	}
	// the table file (smol_isense_cal.h), before the printout: the file is complete also if the printout stops
	h.cc_full = (uint16_t)MOTOR_ID_REC_CC_FULL;
	h.isense_gain = (uint16_t)smol_config()->isense_gain;
	h.vbus_mv = (uint16_t)(1e3f * smol_adc_vbus() + 0.5f);
	h.loops_per_cc = (uint16_t)_cal.loops;
	h.warm_s = (uint16_t)(_cal.warm_loops / SMOL_SERVO_LOOP_FREQ_HZ);
	h.warm_cc = (uint16_t)_cal.warm_cc;
	if (_cal.xt < SMOL_SERVO_PHASES) {
		info_println("motor id: xt lines: cc of terminal %c, the sample count of A B C, then A0 A1 B0 B1 C0 C1 in mA: the mean minus the baseline (mean of start and end), then the standard deviation of one sample (up and down together)",
			'A' + (char)_cal.xt);
		_cal.print_i = 0;
		_cal.printing = true;
		return;
	}
	if (_cal.off < SMOL_SERVO_PHASES)
		info_println("motor id: cal with terminal %c off: no table file", 'A' + (char)_cal.off);
	else if (_cal.nosave)
		info_println("motor id: cal with off_phase 4: no table file, the table in use stays");
	else
		smol_isense_cal_build(&h, _cal.lo, _cal.n, _cal_point, NULL);
	info_println("motor id: cal lines: cc, then A0 A1 B0 B1 C0 C1 in mA relative to ZERO_CAL, mean of %" PRIu32 " loops: up, down, then the standard deviation of one loop (up and down pooled)",
		_cal.loops - MOTOR_ID_CAL_SKIP_LOOPS);
	_cal.print_i = 0;
	_cal.printing = true;
}

static void _xt_print_lines(void) {
	const float kb = 0.5f / (float)(MOTOR_ID_SETTLE_LOOPS - MOTOR_ID_SETTLE_LOOPS / 2);
	for (uint32_t l = 0; (l < MOTOR_ID_CAL_PRINT_LINES) && (_cal.print_i < MOTOR_ID_CAL_N_MAX); ++_cal.print_i) {
		const uint32_t c = _cal.print_i;
		uint32_t nn[SMOL_SERVO_PHASES];
		uint32_t any = 0u;
		float m[SMOL_SERVO_PHASES][2];
		float sd[SMOL_SERVO_PHASES][2];
		for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
			nn[p] = (uint32_t)_calm.sum[1][c][p][0];
			any += nn[p];
			for (size_t j = 0; j < 2; ++j) {
				const float n = (nn[p] > 0u) ? (float)nn[p] : 1.0f;
				const float mu = _calm.sum[0][c][p][j] / n;
				const float var = _calm.sum_sq[0][c][p][j] / n - mu * mu;
				m[p][j] = 1e3f * (mu - kb * (_calm.base_sum[0][p][j] + _calm.base_sum[1][p][j]));
				sd[p][j] = 1e3f * sqrtf(fmaxf(var, 0.0f));
			}
		}
		if (any == 0u)
			continue;
		info_println("motor id: xt cc %" PRIu32 " n %" PRIu32 " %" PRIu32 " %" PRIu32 " mean %.1f %.1f %.1f %.1f %.1f %.1f sd %.1f %.1f %.1f %.1f %.1f %.1f mA", c, nn[0], nn[1], nn[2],
			m[0][0], m[0][1], m[1][0], m[1][1], m[2][0], m[2][1], sd[0][0], sd[0][1], sd[1][0], sd[1][1], sd[2][0], sd[2][1]);
		++l;
	}
	if (_cal.print_i >= MOTOR_ID_CAL_N_MAX) {
		_cal.printing = false;
		info_println("motor id: terminal sweep done");
	}
}

static void _cal_print_lines(void) {
	if (_cal.xt < SMOL_SERVO_PHASES) {
		_xt_print_lines();
		return;
	}
	const float n = (float)(_cal.loops - MOTOR_ID_CAL_SKIP_LOOPS);
	const float k = 1e3f / n;
	for (uint32_t l = 0; (l < MOTOR_ID_CAL_PRINT_LINES) && (_cal.print_i < _cal.n); ++l) {
		uint32_t i = _cal.print_i;
		float (*u)[2] = _calm.sum[0][i];
		float (*d)[2] = _calm.sum[1][i];
		// standard deviation of one loop: the variance of up and of down, each about its own mean, pooled
		float sd[SMOL_SERVO_PHASES][2];
		for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
			for (size_t j = 0; j < 2; ++j) {
				float mu = u[p][j] / n;
				float md = d[p][j] / n;
				float var = 0.5f * (_calm.sum_sq[0][i][p][j] / n - mu * mu + _calm.sum_sq[1][i][p][j] / n - md * md);
				sd[p][j] = 1e3f * sqrtf(fmaxf(var, 0.0f));
			}
		}
		info_println("motor id: cal cc %" PRIu32 " up %.1f %.1f %.1f %.1f %.1f %.1f dn %.1f %.1f %.1f %.1f %.1f %.1f sd %.1f %.1f %.1f %.1f %.1f %.1f mA", _cal.lo + i,
			k * u[0][0], k * u[0][1], k * u[1][0], k * u[1][1], k * u[2][0], k * u[2][1],
			k * d[0][0], k * d[0][1], k * d[1][0], k * d[1][1], k * d[2][0], k * d[2][1],
			sd[0][0], sd[0][1], sd[1][0], sd[1][1], sd[2][0], sd[2][1]);
		_cal.print_i = i + 1u;
	}
	if (_cal.print_i >= _cal.n) {
		_cal.printing = false;
		info_println("motor id: calibration sweep done");
	}
}

typedef struct {
	float vbus;
	// per pair: slope U_bus / L (A/s) and its standard deviation, L (H, 0 if g <= 0) and its standard deviation
	float g[SMOL_MOTOR_ID_PAIRS];
	float sd_g[SMOL_MOTOR_ID_PAIRS];
	float l[SMOL_MOTOR_ID_PAIRS];
	float sd_l[SMOL_MOTOR_ID_PAIRS];
	// the pair is open or closed with a margin of AUTO_K_SD standard deviations
	bool decided[SMOL_MOTOR_ID_PAIRS];
	bool any_open;
	bool all_decided;
	bool s_decided;
	float sd_s;
	smol_motor_class_t c;
} auto_stat_t;

// statistics of the blocks until now (_auto.blocks >= 1)
static void _auto_stats(auto_stat_t* st) {
	memset(st, 0, sizeof(*st));
	const float n = (float)_auto.blocks;
	st->vbus = _auto.vbus_sum / (float)_auto.vbus_n;
	const float dw = _auto.w_s[1] - _auto.w_s[0];
	const float g_open = st->vbus / SMOL_MOTOR_ID_L_OPEN_H;
	st->all_decided = true;
	for (size_t k = 0; k < SMOL_MOTOR_ID_PAIRS; ++k) {
		// variance of the mean of d: sample variance / n
		float var = 0.0f;
		if (_auto.blocks > 1u)
			for (size_t j = 0; j < AUTO_WIDTHS; ++j)
				var += _auto.d_m2[k][j] / ((n - 1.0f) * n);
		const float g = (_auto.d_mean[k][1] - _auto.d_mean[k][0]) / dw;
		const float sd_g = sqrtf(var) / dw;
		st->g[k] = g;
		st->sd_g[k] = sd_g;
		if (g > 0.0f) {
			st->l[k] = st->vbus / g;
			st->sd_l[k] = st->l[k] * sd_g / g;
		}
		st->decided[k] = fabsf(g - g_open) > AUTO_K_SD * sd_g;
		st->all_decided = st->all_decided && st->decided[k];
		st->any_open = st->any_open || (g < g_open);
	}
	st->c = smol_motor_id_classify(st->l);
	if (st->c.s > 0.0f) {
		// s = L1 / (L2 + L3) with L1 the largest: ds/dL1 = 1 / (L2 + L3), ds/dL2 = ds/dL3 = -L1 / (L2 + L3)^2
		size_t kmax = 0;
		for (size_t k = 1; k < SMOL_MOTOR_ID_PAIRS; ++k)
			if (st->l[k] > st->l[kmax])
				kmax = k;
		float den = 0.0f;
		float var_den = 0.0f;
		for (size_t k = 0; k < SMOL_MOTOR_ID_PAIRS; ++k) {
			if (k == kmax)
				continue;
			den += st->l[k];
			var_den += st->sd_l[k] * st->sd_l[k];
		}
		const float a = st->sd_l[kmax] / den;
		const float b = st->l[kmax] / (den * den);
		st->sd_s = sqrtf(a * a + b * b * var_den);
	}
	st->s_decided = (st->c.s - AUTO_K_SD * st->sd_s > SMOL_MOTOR_ID_S_2PH) || (st->c.s + AUTO_K_SD * st->sd_s < SMOL_MOTOR_ID_S_3PH);
}

// test time of the blocks until now, without the time between 2 runs
static float _auto_elapsed_s(void) {
	return (float)(_auto.blocks * AUTO_RUNS) * ((float)_auto.cycles * MOTOR_ID_PULSE_SEGMENTS + MOTOR_ID_SETTLE_LOOPS) / (float)SMOL_SERVO_LOOP_FREQ_HZ;
}

static void _auto_print_result(const auto_stat_t* st, bool stop) {
	for (size_t k = 0; k < SMOL_MOTOR_ID_PAIRS; ++k) {
		info_println("motor id: pair %c-%c d %.2f %.2f mA, slope %.3f +- %.3f mA/us, L %.3f +- %.3f mH, %s",
			_phase_names[_pair_x[k]], _phase_names[_pair_y[k]], 1e3f * _auto.d_mean[k][0], 1e3f * _auto.d_mean[k][1],
			1e-3f * st->g[k], 1e-3f * st->sd_g[k], 1e3f * st->l[k], 1e3f * st->sd_l[k],
			!st->decided[k] ? "open or closed not clear" : (st->l[k] > 0.0f) && (st->l[k] <= SMOL_MOTOR_ID_L_OPEN_H) ? "closed" : "open");
	}
	if (!stop) {
		if (!st->all_decided)
			info_println("motor id: result unclear, no decision after %" PRIu32 " blocks (%.2f s): open or closed not clear for a pair (L limit %.0f mH), point estimate %s, VBUS %.2f V",
				_auto.blocks, _auto_elapsed_s(), 1e3f * SMOL_MOTOR_ID_L_OPEN_H, smol_motor_type_name(st->c.type), st->vbus);
		else
			info_println("motor id: result unclear, no decision after %" PRIu32 " blocks (%.2f s): s %.3f +- %.3f (s - %.0f sd must be above %.2f or s + %.0f sd below %.2f), VBUS %.2f V",
				_auto.blocks, _auto_elapsed_s(), st->c.s, st->sd_s, AUTO_K_SD, SMOL_MOTOR_ID_S_2PH, AUTO_K_SD, SMOL_MOTOR_ID_S_3PH, st->vbus);
		return;
	}
	const smol_motor_class_t c = st->c;
	info_println("motor id: result %s after %" PRIu32 " blocks (%.2f s), s %.3f +- %.3f (2-phase > %.2f, 3-phase < %.2f), VBUS %.2f V",
		smol_motor_type_name(c.type), _auto.blocks, _auto_elapsed_s(), c.s, st->sd_s, SMOL_MOTOR_ID_S_2PH, SMOL_MOTOR_ID_S_3PH, st->vbus);
	if (c.type == SMOL_MOTOR_TYPE_2PH) {
		// not t: the log macros use a local variable t
		int ts = c.shared_terminal;
		int ta = (ts == 0) ? 1 : 0;
		int tb = (ts == 2) ? 1 : 2;
		info_println("motor id: shared terminal %c, coil %c-%c %.3f mH, coil %c-%c %.3f mH",
			_phase_names[ts], _phase_names[ta], _phase_names[ts], 1e3f * c.coil_h[0], _phase_names[tb], _phase_names[ts], 1e3f * c.coil_h[1]);
	}
	else if (c.type == SMOL_MOTOR_TYPE_3PH) {
		info_println("motor id: wye equivalent L-M: A %.3f mH, B %.3f mH, C %.3f mH", 1e3f * c.coil_h[0], 1e3f * c.coil_h[1], 1e3f * c.coil_h[2]);
	}
}

// after each block: returns true if the sequence is done (stop or block limit)
static bool _auto_block_done(void) {
	auto_stat_t st;
	_auto_stats(&st);
	info_println("motor id: block %" PRIu32 " L A-B %.3f +- %.3f, B-C %.3f +- %.3f, C-A %.3f +- %.3f mH, s %.3f +- %.3f",
		_auto.blocks, 1e3f * st.l[0], 1e3f * st.sd_l[0], 1e3f * st.l[1], 1e3f * st.sd_l[1], 1e3f * st.l[2], 1e3f * st.sd_l[2], st.c.s, st.sd_s);
	const bool stop = (_auto.blocks >= AUTO_MIN_BLOCKS) && st.all_decided && (st.any_open || st.s_decided);
	if (stop || (_auto.blocks >= _auto.max_blocks)) {
		_auto_print_result(&st, stop);
		return true;
	}
	return false;
}

typedef enum {
	SEQ_WAIT = 0,
	SEQ_NEXT,
	SEQ_CANCEL,
} seq_poll_t;

// state of one run of a sequence: a run that ends without a result (stop, fault, abort) cancels the sequence
static seq_poll_t _seq_poll(bool* seen_running, bool have_result) {
	smol_loop_state_t st = smol_servo_loop_state();
	if ((st == SMOL_LOOP_MOTOR_ID) || (st == SMOL_LOOP_MOTOR_ID_DONE)) {
		*seen_running = true;
		return SEQ_WAIT;
	}
	if (st == SMOL_LOOP_FAULT)
		return SEQ_CANCEL;
	// OFF before the run started: core 1 has not taken the request yet
	if (!*seen_running || (st != SMOL_LOOP_OFF))
		return SEQ_WAIT;
	return have_result ? SEQ_NEXT : SEQ_CANCEL;
}

// square-wave test: raw dump of the segment means (id_sq_dump), MOTOR_ID_CAL_PRINT_LINES lines per call of smol_motor_id_core0_run()
static struct {
	bool printing;
	uint32_t i;
} _sq_dump;

int smol_motor_id_sq_dump(void) {
	if ((_mode != MOTOR_ID_MODE_SQ) || (_added == 0) || !smol_cal_mem_is(SMOL_CAL_MEM_ID_SQ)) {
		warn_println("motor id: no square wave data");
		return -1;
	}
	info_println("motor id: sqd lines: segment (part = segment / %" PRIu32 ": drive V1, freewheel, drive V2, freewheel; loop k + %u in the part), A0 A1 B0 B1 C0 C1 mean minus baseline, mA, then the mean encoder angle relative to the end of the alignment (counts, 16384 per turn), %" PRIu32 " cycles", _sq_half, MOTOR_ID_SQ_DELAY_LOOPS, _added);
	_sq_dump.i = 0;
	_sq_dump.printing = true;
	return 0;
}

static void _sq_dump_lines(void) {
	const uint32_t period = MOTOR_ID_SQ_PARTS * _sq_half;
	const float kn = 1e3f / (float)_added;
	for (uint32_t l = 0; (l < MOTOR_ID_CAL_PRINT_LINES) && (_sq_dump.i < period); ++l) {
		const float (*v)[2] = _sq_sum[_sq_dump.i];
		float ang = (float)_sq_mag.seg_sum[_sq_dump.i] / (float)_added - (float)_sq_mag.ang_align;
		info_println("motor id: sqd %" PRIu32 " %.1f %.1f %.1f %.1f %.1f %.1f %.2f", _sq_dump.i,
			kn * v[0][0], kn * v[0][1], kn * v[1][0], kn * v[1][1], kn * v[2][0], kn * v[2][1], ang);
		_sq_dump.i += 1u;
	}
	if (_sq_dump.i >= period) {
		_sq_dump.printing = false;
		info_println("motor id: sqd done");
	}
}

/**
 * Square-wave test, core 0: read a new snapshot of the estimator (end of a cycle), keep the trace, set the stop request.
 */
static void _sq_kf_poll(void) {
	if ((_mode != MOTOR_ID_MODE_SQ) || (smol_servo_loop_state() != SMOL_LOOP_MOTOR_ID))
		return;
	const uint32_t s1 = _sq_kf_snap.seq;
	if ((s1 & 1u) || (s1 == _sq_kf_seq_read))
		return;
	__dmb();
	sqkf_t f = _sq_kf;
	for (size_t a = 0; a < SQKF_N; ++a) {
		f.x[a] = _sq_kf_snap.x[a];
		for (size_t b = 0; b < SQKF_N; ++b)
			f.P[a][b] = _sq_kf_snap.P[a][b];
	}
	f.updates = _sq_kf_snap.updates;
	f.nis_sum = _sq_kf_snap.nis_sum;
	f.cycles = _sq_kf_snap.cycles;
	__dmb();
	if (_sq_kf_snap.seq != s1)
		return; // core 1 wrote during the copy: read the next snapshot
	_sq_kf_seq_read = s1;
	sqkf_result_t res;
	sqkf_result(&f, &res);
	// trace at the cycles 1, 2, 4, ...
	if ((_sq_kf_trace_n < MOTOR_ID_SQ_KF_TRACE) && (f.cycles >= (1u << _sq_kf_trace_n))) {
		_sq_kf_trace[_sq_kf_trace_n].cycles = f.cycles;
		_sq_kf_trace[_sq_kf_trace_n].res = res;
		_sq_kf_trace_n += 1;
	}
	if ((_sq_kf_stop_rel > 0.0f) && !_sq_kf_stop && res.valid && (f.cycles >= MOTOR_ID_SQ_KF_STOP_MIN_CYCLES)
		&& (res.sd_r < _sq_kf_stop_rel * res.r) && (res.sd_l < _sq_kf_stop_rel * res.l)) {
		_sq_kf_stop_cycle = f.cycles;
		_sq_kf_stop = true;
	}
}

void smol_motor_id_core0_run(void) {
	_sq_kf_poll();
	smol_motor_dyn_core0_run();
	if (_cal.printing)
		_cal_print_lines();
	if (_sq_dump.printing)
		_sq_dump_lines();
	if (_auto.active) {
		seq_poll_t r = _seq_poll(&_auto.seen_running, _auto.have_result);
		if (r == SEQ_CANCEL) {
			smol_motor_id_auto_cancel();
		}
		else if (r == SEQ_NEXT) {
			_auto.run += 1;
			bool done = false;
			if (_auto.run >= AUTO_RUNS) {
				_auto.run = 0;
				_auto.blocks += 1;
				done = _auto_block_done();
			}
			if (done)
				_auto.active = false;
			else if (_auto_start_run() != 0)
				smol_motor_id_auto_cancel();
		}
	}
	if (_rec.active) {
		seq_poll_t r = _seq_poll(&_rec.seen_running, _rec.have_result);
		if (r == SEQ_CANCEL) {
			smol_motor_id_auto_cancel();
		}
		else if (r == SEQ_NEXT) {
			if (_rec.cc + _rec.step > _rec.hi) {
				_rec.active = false;
				info_println("motor id: recovery sweep done");
			}
			else {
				_rec.cc += _rec.step;
				if (_rec_start_run() != 0)
					smol_motor_id_auto_cancel();
			}
		}
	}
}

/**
 * Square-wave test, core 0: the mean current of part q (0..3) at loop k (k = 0 is MOTOR_ID_SQ_DELAY_LOOPS loops after the output change). Sample j of terminal t (0 X, 1 Y, 2 Z), or with j = 2 the mean of X0, X1, -Y0, -Y1 (t is then not used). In the mean value of a drive part, X0 and Y0 (high state) are divided by _sq_gain_hi. It is 1: the gains of the 2 states are assumed equal.
 */
// core 0: gain of sample 0 of X and Y in the high state relative to the low state. _sq_value divides sample 0 of a drive part by it in the mean value (j = 2).
static float _sq_gain_hi[2] = {1.0f, 1.0f};

static float _sq_value(uint32_t q, uint32_t k, uint32_t t, uint32_t j) {
	const uint32_t period = MOTOR_ID_SQ_PARTS * _sq_half;
	const uint32_t seg = (q * _sq_half + MOTOR_ID_SQ_DELAY_LOOPS + k) % period;
	const float kn = 1.0f / (float)_added;
	const uint32_t xyz[3] = {_pair_x[_pair], _pair_y[_pair], _pair_z[_pair]};
	if (j < 2u)
		return kn * _sq_sum[seg][xyz[t]][j];
	const float (*v)[2] = _sq_sum[seg];
	const float gx = (q & 1u) ? 1.0f : _sq_gain_hi[0];
	const float gy = (q & 1u) ? 1.0f : _sq_gain_hi[1];
	return 0.25f * kn * (v[xyz[0]][0] / gx + v[xyz[0]][1] - v[xyz[1]][0] / gy - v[xyz[1]][1]);
}

/**
 * Least squares of y_k = c + a exp(-t_k / tau), t_k = (k - k0) dt, k = k0..k1 - 1, for a fixed tau. y is _sq_value(q, k, t, j). Returns the sum of the squared residuals.
 */
static float _sq_fit_fixed_tau(uint32_t q, uint32_t t, uint32_t j, uint32_t k0, uint32_t k1, float dt, float tau, float* c, float* a) {
	float n = 0.0f, sb = 0.0f, sbb = 0.0f, sy = 0.0f, sby = 0.0f, syy = 0.0f;
	for (uint32_t k = k0; k < k1; ++k) {
		float b = expf(-(float)(k - k0) * dt / tau);
		float y = _sq_value(q, k, t, j);
		n += 1.0f;
		sb += b;
		sbb += b * b;
		sy += y;
		sby += b * y;
		syy += y * y;
	}
	float det = n * sbb - sb * sb;
	if (!(fabsf(det) > 0.0f)) {
		*c = sy / n;
		*a = 0.0f;
		return syy - sy * sy / n;
	}
	*c = (sbb * sy - sb * sby) / det;
	*a = (n * sby - sb * sy) / det;
	// residual: sum (y - c - a b)^2
	return syy - *c * sy - *a * sby;
}

/**
 * Exponential fit of the mean value (j = 2) of part q over k0..k1 - 1: golden-section search for tau (log scale, 0.1..50 ms) with the linear fit of c and a at each tau.
 */
static void _sq_fit(uint32_t q, uint32_t k0, uint32_t k1, float dt, float* tau, float* c, float* a, float* rms) {
	const float gr = 0.618034f;
	float lo = logf(1e-4f);
	float hi = logf(5e-2f);
	float x1 = hi - gr * (hi - lo);
	float x2 = lo + gr * (hi - lo);
	float f1 = _sq_fit_fixed_tau(q, 0, 2, k0, k1, dt, expf(x1), c, a);
	float f2 = _sq_fit_fixed_tau(q, 0, 2, k0, k1, dt, expf(x2), c, a);
	for (int i = 0; i < 40; ++i) {
		if (f1 < f2) {
			hi = x2;
			x2 = x1;
			f2 = f1;
			x1 = hi - gr * (hi - lo);
			f1 = _sq_fit_fixed_tau(q, 0, 2, k0, k1, dt, expf(x1), c, a);
		}
		else {
			lo = x1;
			x1 = x2;
			f1 = f2;
			x2 = lo + gr * (hi - lo);
			f2 = _sq_fit_fixed_tau(q, 0, 2, k0, k1, dt, expf(x2), c, a);
		}
	}
	*tau = expf(0.5f * (lo + hi));
	float sse = _sq_fit_fixed_tau(q, 0, 2, k0, k1, dt, *tau, c, a);
	*rms = sqrtf(fmaxf(sse, 0.0f) / (float)(k1 - k0));
}

// waveform line of part q: the mean value at some k
static void _sq_print_wave(uint32_t q) {
	static const uint32_t kw[] = {0, 1, 2, 3, 4, 6, 8, 12, 16, 24, 32, 48, 64, 96, 128, 160, 199};
	char buf[256];
	size_t len = 0;
	for (size_t i = 0; i < sizeof(kw) / sizeof(kw[0]); ++i) {
		if (kw[i] >= _sq_half)
			break;
		len += (size_t)snprintf(buf + len, sizeof(buf) - len, " %" PRIu32 ":%.1f", kw[i], 1e3f * _sq_value(q, kw[i], 0, 2));
		if (len >= sizeof(buf))
			break;
	}
	info_println("motor id: sq part %" PRIu32 " (%s) k:mA%s", q, (q & 1u) ? "freewheel" : "drive", buf);
}

/**
 * Square-wave test, core 0: rotor motion from the encoder. 1 count = 360 / 16384 degrees mechanical = 50 x that electrical (17HS16, 50 pole pairs).
 */
#define MOTOR_ID_SQ_MAG_EL_DEG (360.0f * 50.0f / 16384.0f)
static void _sq_print_mag(void) {
	if (_sq_mag.good == 0u) {
		warn_println("motor id: sq encoder: no valid reading (%" PRIu32 " not valid)", _sq_mag.bad);
		return;
	}
	const uint32_t H = _sq_half;
	const uint32_t period = MOTOR_ID_SQ_PARTS * H;
	const float c2e = MOTOR_ID_SQ_MAG_EL_DEG;
	info_println("motor id: sq encoder: %" PRIu32 " valid, %" PRIu32 " not valid readings. Counts (16384 per turn; 1 count = %.3f deg electrical), relative to the start of the test:",
		_sq_mag.good, _sq_mag.bad, c2e);
	info_println("motor id: sq encoder: end of settle %" PRId32 ", alignment min %" PRId32 " max %" PRId32 ", end of alignment %" PRId32 " (%.1f deg el. from settle), added cycles min %" PRId32 " max %" PRId32 " (%.1f deg el. peak-peak)",
		_sq_mag.ang_settle, _sq_mag.align_min, _sq_mag.align_max, _sq_mag.ang_align, c2e * (float)(_sq_mag.ang_align - _sq_mag.ang_settle),
		_sq_mag.cyc_min, _sq_mag.cyc_max, c2e * (float)(_sq_mag.cyc_max - _sq_mag.cyc_min));
	// mean angle of each part (synchronous motion): first 10 % and last 10 % of each part
	if (_added > 0u) {
		float pm[MOTOR_ID_SQ_PARTS][2];
		const uint32_t w = (H / 10u) ? (H / 10u) : 1u;
		float smin = 1e9f, smax = -1e9f;
		for (uint32_t s = 0; s < period; ++s) {
			float a = (float)_sq_mag.seg_sum[s] / (float)_added;
			smin = (a < smin) ? a : smin;
			smax = (a > smax) ? a : smax;
		}
		for (uint32_t q = 0; q < MOTOR_ID_SQ_PARTS; ++q) {
			float a0 = 0.0f, a1 = 0.0f;
			for (uint32_t k = 0; k < w; ++k) {
				a0 += (float)_sq_mag.seg_sum[q * H + k];
				a1 += (float)_sq_mag.seg_sum[q * H + H - 1u - k];
			}
			pm[q][0] = a0 / (float)(w * _added) - (float)_sq_mag.ang_align;
			pm[q][1] = a1 / (float)(w * _added) - (float)_sq_mag.ang_align;
		}
		info_println("motor id: sq encoder: mean over the cycles, relative to the end of the alignment (counts): drive V1 %+.2f..%+.2f, freewheel %+.2f..%+.2f, drive V2 %+.2f..%+.2f, freewheel %+.2f..%+.2f (start..end of part), peak-peak of the mean %.2f counts (%.2f deg el.)",
			pm[0][0], pm[0][1], pm[1][0], pm[1][1], pm[2][0], pm[2][1], pm[3][0], pm[3][1], smax - smin, c2e * (smax - smin));
	}
	// drift: mean angle of each cycle
	const uint32_t nc = (_count < MOTOR_ID_SQ_CYCLES_MAX) ? _count : MOTOR_ID_SQ_CYCLES_MAX;
	float cmin = 1e9f, cmax = -1e9f;
	for (uint32_t c = 0; c <= nc; ++c) {
		float a = (float)_sq_mag.cyc_sum[c] / (float)period - (float)_sq_mag.ang_align;
		cmin = (a < cmin) ? a : cmin;
		cmax = (a > cmax) ? a : cmax;
	}
	info_println("motor id: sq encoder: mean of each cycle relative to the end of the alignment: cycle 0 %+.2f, cycle 1 %+.2f, last %+.2f, min %+.2f, max %+.2f counts",
		(float)_sq_mag.cyc_sum[0] / (float)period - (float)_sq_mag.ang_align, (float)_sq_mag.cyc_sum[1] / (float)period - (float)_sq_mag.ang_align,
		(float)_sq_mag.cyc_sum[nc] / (float)period - (float)_sq_mag.ang_align, cmin, cmax);
}

static void _sq_kf_print_res(const char* label, uint32_t cycles, const sqkf_result_t* r) {
	if (!r->valid) {
		info_println("motor id: sq kf %s %" PRIu32 " cycles: no valid result", label, cycles);
		return;
	}
	info_println("motor id: sq kf %s %" PRIu32 " cycles: R %.4f (sd %.4f) Ohm, R_dt %.4f (sd %.4f) Ohm, L %.4f (sd %.4f) mH, V_e %.1f (sd %.1f) mV, offsets drive %.2f, freewheel %.2f mA, NIS %.2f",
		label, cycles, r->r, r->sd_r, r->r_dt, r->sd_r_dt, 1e3f * r->l, 1e3f * r->sd_l, 1e3f * r->v_e, 1e3f * r->sd_v_e, 1e3f * r->o_d, 1e3f * r->o_f, r->nis);
}

// core 0, after MOTOR_ID_DONE: the trace and the final result of the incremental estimator
static void _sq_kf_print(void) {
	info_println("motor id: sq kf: incremental estimator in the servo loop, measurement noise sd %.2f mA (settle phase), %" PRIu32 " updates", 1e3f * sqrtf(_sq_kf.r), _sq_kf.updates);
	for (uint32_t k = 0; k < _sq_kf_trace_n; ++k)
		_sq_kf_print_res("trace", _sq_kf_trace[k].cycles, &_sq_kf_trace[k].res);
	sqkf_result_t res;
	sqkf_result(&_sq_kf, &res);
	_sq_kf_print_res("result", _sq_kf.cycles, &res);
	if (_sq_kf_stop)
		info_println("motor id: sq kf stop: sd of R and L below %.3f %% at cycle %" PRIu32 ", test end at cycle %" PRIu32 " (limit %" PRIu32 ")",
			100.0f * _sq_kf_stop_rel, _sq_kf_stop_cycle, _sq_kf.cycles, _count);
	else
		info_println("motor id: sq kf stop: cycle limit %" PRIu32 " (stop limit %.3f %%%s)", _count, 100.0f * _sq_kf_stop_rel, (_sq_kf_stop_rel > 0.0f) ? ", not reached" : ", off");
}

static void _evaluate_sq(float vbus) {
	const uint32_t x = _pair_x[_pair];
	const uint32_t y = _pair_y[_pair];
	const uint32_t H = _sq_half;
	const float dt = 1.0f / (float)SMOL_SERVO_LOOP_FREQ_HZ;
	float v[MOTOR_ID_SQ_LEVELS];
	float i_f[MOTOR_ID_SQ_LEVELS];
	float tau[MOTOR_ID_SQ_LEVELS];
	float tau0[MOTOR_ID_SQ_LEVELS];
	// freewheel: amplitude of the mean value, and the amplitude of each sample of X and Y at the fixed tau0
	float a0[MOTOR_ID_SQ_LEVELS];
	float a0s[MOTOR_ID_SQ_LEVELS][2][2];
	// drive: end value of each sample of X, Y, Z (mean of the last quarter)
	float tail[MOTOR_ID_SQ_LEVELS][3][2];
	// initial slope (A/s) and the current at the middle of the slope window, valid if slope_n > 0
	float slope[MOTOR_ID_SQ_LEVELS];
	float i_mid[MOTOR_ID_SQ_LEVELS];
	uint32_t slope_n[MOTOR_ID_SQ_LEVELS];
	info_println("motor id: square wave pair %c->%c, n1 %" PRIu32 " n2 %" PRIu32 " cc (V1 %.3f V, V2 %.3f V), %" PRIu32 " loops per part (%.1f ms), drive and freewheel, one current direction, %" PRIu32 " cycles, VBUS %.2f V, BBM %" PRId32 " ns",
		_phase_names[x], _phase_names[y], _sq_n[0], _sq_n[1], 2.0f * (float)_sq_n[0] / (float)MOTOR_ID_REC_CC_FULL * vbus, 2.0f * (float)_sq_n[1] / (float)MOTOR_ID_REC_CC_FULL * vbus,
		H, 1e3f * (float)H * dt, _added, vbus, smol_drv_bbm_ns());
	_sq_print_mag();
	_sq_kf_print();
	// pass 1: the freewheel fits and the end values of the drive parts (raw samples), then the gain of the high state
	_sq_gain_hi[0] = 1.0f;
	_sq_gain_hi[1] = 1.0f;
	for (uint32_t lv = 0; lv < MOTOR_ID_SQ_LEVELS; ++lv) {
		const uint32_t qd = 2u * lv;
		const uint32_t qf = qd + 1u;
		v[lv] = 2.0f * (float)_sq_n[lv] / (float)MOTOR_ID_REC_CC_FULL * vbus;
		const uint32_t kt = H - H / 4u;
		for (uint32_t ti = 0; ti < 3u; ++ti)
			for (uint32_t j = 0; j < 2u; ++j)
				tail[lv][ti][j] = 0.0f;
		for (uint32_t k = kt; k < H; ++k)
			for (uint32_t ti = 0; ti < 3u; ++ti)
				for (uint32_t j = 0; j < 2u; ++j)
					tail[lv][ti][j] += _sq_value(qd, k, ti, j) / (float)(H - kt);
		float c0 = 0.0f, rms0 = 0.0f;
		_sq_fit(qf, MOTOR_ID_SQ_FREE_K0, H, dt, &tau0[lv], &c0, &a0[lv], &rms0);
		for (uint32_t ti = 0; ti < 2u; ++ti) {
			for (uint32_t j = 0; j < 2u; ++j) {
				float cs = 0.0f;
				_sq_fit_fixed_tau(qf, ti, j, MOTOR_ID_SQ_FREE_K0, H, dt, tau0[lv], &cs, &a0s[lv][ti][j]);
			}
		}
		info_println("motor id: sq freewheel %" PRIu32 ": tau %.3f ms, a %+.2f mA (at k %u), offset %+.2f mA, rms %.2f mA, a per sample X0 %+.2f X1 %+.2f Y0 %+.2f Y1 %+.2f mA",
			lv + 1u, 1e3f * tau0[lv], 1e3f * a0[lv], MOTOR_ID_SQ_FREE_K0, 1e3f * c0, 1e3f * rms0,
			1e3f * a0s[lv][0][0], 1e3f * a0s[lv][0][1], 1e3f * a0s[lv][1][0], 1e3f * a0s[lv][1][1]);
		info_println("motor id: sq drive %" PRIu32 " end values X0 %+.2f X1 %+.2f Y0 %+.2f Y1 %+.2f Z0 %+.2f Z1 %+.2f mA", lv + 1u,
			1e3f * tail[lv][0][0], 1e3f * tail[lv][0][1], 1e3f * tail[lv][1][0], 1e3f * tail[lv][1][1], 1e3f * tail[lv][2][0], 1e3f * tail[lv][2][1]);
	}
	/**
	 * Gain of the high state relative to the low state, for each terminal: sample 0 / sample 1 in the drive (high / low) divided by sample 0 / sample 1 in the freewheel (low / low).
	 * Level 1 minus level 2, so that the offsets cancel. Sample 1 is MOTOR_ID_SQ_SAMPLE1_S after sample 0: in the freewheel, the current decays by exp(-dt1 / tau_0) between them.
	 */
	const char* tn[2] = {"X", "Y"};
	const float tau0_mean = 0.5f * (tau0[0] + tau0[1]);
	for (uint32_t ti = 0; ti < 2u; ++ti) {
		float dd[2], df[2];
		for (uint32_t j = 0; j < 2u; ++j) {
			dd[j] = tail[0][ti][j] - tail[1][ti][j];
			df[j] = a0s[0][ti][j] - a0s[1][ti][j];
		}
		if (tau0_mean > 0.0f)
			df[1] *= expf(MOTOR_ID_SQ_SAMPLE1_S / tau0_mean);
		float rd = (fabsf(dd[1]) > 0.0f) ? dd[0] / dd[1] : 0.0f;
		float rf = (fabsf(df[1]) > 0.0f) ? df[0] / df[1] : 0.0f;
		float gh = (fabsf(rf) > 0.0f) ? rd / rf : 0.0f;
		// a check only: the gains of the high and the low state are assumed equal, thus _sq_gain_hi stays 1
		info_println("motor id: sq terminal %s (%c): sample 0 / sample 1, drive %.4f, freewheel %.4f, gain high / low state %.4f (check only, not used)",
			tn[ti], _phase_names[ti ? y : x], rd, rf, gh);
	}
	// pass 2: the drive fits. The drive starts near 0 A, thus the fit starts at k 2.
	for (uint32_t lv = 0; lv < MOTOR_ID_SQ_LEVELS; ++lv) {
		const uint32_t qd = 2u * lv;
		const uint32_t k0 = 2u;
		float c = 0.0f, a = 0.0f, rms = 0.0f;
		_sq_fit(qd, k0, H, dt, &tau[lv], &c, &a, &rms);
		i_f[lv] = c;
		slope_n[lv] = 0;
		{
			float xs[MOTOR_ID_SQ_SLOPE_MAX];
			float ys[MOTOR_ID_SQ_SLOPE_MAX];
			uint32_t ns = 0;
			for (uint32_t k = k0; (k < H) && (ns < MOTOR_ID_SQ_SLOPE_MAX); ++k) {
				xs[ns] = (float)k * dt;
				ys[ns] = _sq_value(qd, k, 0, 2);
				ns += 1u;
			}
			float b = 0.0f, i0 = 0.0f;
			if ((ns >= MOTOR_ID_SQ_SLOPE_MIN) && smol_motor_id_fit_line(xs, ys, ns, &b, &i0)) {
				slope[lv] = b;
				i_mid[lv] = i0 + b * 0.5f * (xs[0] + xs[ns - 1u]);
				slope_n[lv] = ns;
			}
		}
		info_println("motor id: sq drive %" PRIu32 " V %.3f V: I_f %+.2f mA, tau %.3f ms, a %+.1f mA, fit k %" PRIu32 "..%" PRIu32 ", rms %.2f mA, slope %.1f A/s (%" PRIu32 " points)",
			lv + 1u, v[lv], 1e3f * i_f[lv], 1e3f * tau[lv], 1e3f * a, k0, H - 1u, 1e3f * rms, slope_n[lv] ? slope[lv] : 0.0f, slope_n[lv]);
		_sq_print_wave(qd);
		_sq_print_wave(qd + 1u);
	}
	// I_f = V / R_eff + c: the difference of the 2 levels gives R_eff, c = offset - V_e / R_eff
	if (!((i_f[0] - i_f[1]) * (v[0] - v[1]) > 0.0f)) {
		err_println("motor id: sq no positive conductance (I_f %.2f / %.2f mA)", 1e3f * i_f[0], 1e3f * i_f[1]);
		return;
	}
	float r = (v[0] - v[1]) / (i_f[0] - i_f[1]);
	float c_off = 0.5f * ((i_f[0] - v[0] / r) + (i_f[1] - v[1] / r));
	info_println("motor id: sq R_eff %.4f Ohm (switching), constant (offset - V_e / R_eff) %.2f mA", r, 1e3f * c_off);
	float l_tau[MOTOR_ID_SQ_LEVELS];
	float l_slope[MOTOR_ID_SQ_LEVELS];
	float r0[MOTOR_ID_SQ_LEVELS];
	for (uint32_t lv = 0; lv < MOTOR_ID_SQ_LEVELS; ++lv) {
		l_tau[lv] = tau[lv] * r;
		r0[lv] = (tau0[lv] > 0.0f) ? l_tau[lv] / tau0[lv] : 0.0f;
		l_slope[lv] = (slope_n[lv] && (fabsf(slope[lv]) > 0.0f)) ? (v[lv] - r * (i_mid[lv] - c_off)) / slope[lv] : 0.0f;
	}
	float l_mean = 0.5f * (l_tau[0] + l_tau[1]);
	float r0_mean = 0.5f * (r0[0] + r0[1]);
	info_println("motor id: sq L from tau V1 %.3f, V2 %.3f mH, from the initial slope V1 %.3f, V2 %.3f mH",
		1e3f * l_tau[0], 1e3f * l_tau[1], 1e3f * l_slope[0], 1e3f * l_slope[1]);
	info_println("motor id: sq R without edges (L / tau_0) V1 %.4f, V2 %.4f Ohm, R_dt = R_eff - R: V1 %.4f, V2 %.4f Ohm",
		r0[0], r0[1], r - r0[0], r - r0[1]);
	info_println("motor id: sq result pair %c-%c R %.4f Ohm (without edges), R_eff %.4f Ohm (switching), L %.3f mH",
		_phase_names[x], _phase_names[y], r0_mean, r, 1e3f * l_mean);
}

void smol_motor_id_evaluate(void) {
	__dmb(); // read the sums after the MOTOR_ID_DONE read
	if (_mode == MOTOR_ID_MODE_DYN) {
		smol_motor_dyn_evaluate();
		return;
	}
	uint32_t x = _pair_x[_pair];
	uint32_t y = _pair_y[_pair];
	if (_aborted) {
		err_println("motor id: abort in loop %" PRIu32 ", phase %c %.3f A (limit %.1f A), minus baseline A %.3f %.3f B %.3f %.3f C %.3f %.3f A",
			_abort_loop, _phase_names[_abort_phase], _abort_a, MOTOR_ID_ABORT_A,
			_abort_amps[0][0], _abort_amps[0][1], _abort_amps[1][0], _abort_amps[1][1], _abort_amps[2][0], _abort_amps[2][1]);
		return;
	}
	if (_added == 0) {
		err_println("motor id: no samples");
		return;
	}
	if (_mode == MOTOR_ID_MODE_CAL) {
		_evaluate_cal();
		return;
	}
	if (_mode == MOTOR_ID_MODE_REC) {
		_evaluate_rec();
		return;
	}
	const float n = (float)_added;
	float vbus = smol_adc_vbus();
	if (!_auto.active)
		info_println("motor id: current sense table %s", smol_isense_cal_valid() ? "in use" : "not in use (no /isense_cal.bin)");
	if (!_auto.active)
		info_println("motor id: baseline (bridge on, no current) A %.3f %.3f B %.3f %.3f C %.3f %.3f A",
			_base[0][0], _base[0][1], _base[1][0], _base[1][1], _base[2][0], _base[2][1]);

	float m[SMOL_SERVO_PHASES][2];
	float sd[SMOL_SERVO_PHASES][2];

	if (_mode == MOTOR_ID_MODE_SQ) {
		_evaluate_sq(vbus);
		return;
	}

	if (_mode == MOTOR_ID_MODE_DC) {
		info_println("motor id: DC pair %c->%c, duty X %.4f Y %.4f, %" PRIu32 " loops, VBUS %.2f V", _phase_names[x], _phase_names[y], _duty_dc, _duty_dc_y, _count, vbus);
		info_println("motor id: A0 A1 B0 B1 C0 C1 mean mA minus baseline (sigma mA)");
		_segment_stats(0, n, m, sd);
		_print_segment("dc", 0, m, sd);
		// TOP sample: the middle of the low time of both legs, away from the edges of X near counter 0
		float i_x = m[x][1];
		float u = (_duty_dc - _duty_dc_y) * vbus;
		if (fabsf(i_x) > 0.0f)
			info_println("motor id: I(X) %.1f mA, I(Y) %.1f mA, I(Z) %.1f mA, mean voltage %.3f V, R pair %.3f Ohm", 1e3f * i_x, 1e3f * m[y][1], 1e3f * m[_pair_z[_pair]][1], u, u / i_x);
		else
			warn_println("motor id: no DC current on X");
		return;
	}

	if (!_auto.active)
		info_println("motor id: pulse pair %c->%c, W %" PRIu32 " ns (effective %.1f ns, cc %u + %.0f / - %.0f), %" PRIu32 " cycles, VBUS %.2f V, BBM %" PRId32 " ns",
		_phase_names[x], _phase_names[y], _w_ns, 1e9f * _w_eff_s, MOTOR_ID_PULSE_ZERO_CC,
		_duty_pulse_up * (float)MOTOR_ID_REC_CC_FULL - (float)MOTOR_ID_PULSE_ZERO_CC, (float)MOTOR_ID_PULSE_ZERO_CC - _duty_pulse_dn * (float)MOTOR_ID_REC_CC_FULL, _added, vbus, smol_drv_bbm_ns());
	if (!_auto.active)
		info_println("motor id: seg  A0 A1 B0 B1 C0 C1 mean mA minus baseline (sigma mA)");
	/**
	 * Plateaus: the output of segment s shows in the samples of segment s + 2 (the pulse period, with switching spikes). The segments s + 3 and s + 4 have no switching.
	 * P1: segments 3, 4 (after the X pulse in segment 0). P2: segments 6, 7 (after the Y pulse in segment 3).
	 * P3: segments 9, 10 (after the Y pulse in segment 6). P4: segments 0, 1 (after the X pulse in segment 9 of the cycle before).
	 * d = ((P1 - P4) + (P2 - P3)) / 2 for X, with P the mean of the 2 segments. Y carries the opposite current. The mean of X and Y is d.
	 * The third terminal Z carries no current. Its value shows the part of the disturbance that the plateau differences do not cancel.
	 */
	static const int8_t plateau_of_seg[MOTOR_ID_PULSE_SEGMENTS] = {4, 4, 0, 1, 1, 0, 2, 2, 0, 3, 3, 0};
	static const float weight[5] = {0.0f, 0.25f, 0.25f, -0.25f, -0.25f};
	// per phase and sample: d estimate. Per terminal X, Y, Z: plateau means P1..P4 (both samples).
	float dps[SMOL_SERVO_PHASES][2] = {{0.0f}};
	float pl[3][5] = {{0.0f}};
	const uint32_t xyz[3] = {x, y, _pair_z[_pair]};
	for (size_t s = 0; s < MOTOR_ID_PULSE_SEGMENTS; ++s) {
		_segment_stats(s, n, m, sd);
		size_t q = (size_t)plateau_of_seg[s];
		for (size_t ph = 0; ph < SMOL_SERVO_PHASES; ++ph)
			for (size_t j = 0; j < 2; ++j)
				dps[ph][j] += weight[q] * m[ph][j];
		for (size_t t = 0; t < 3; ++t)
			pl[t][q] += 0.25f * (m[xyz[t]][0] + m[xyz[t]][1]);
		if (!_auto.active)
			_print_segment("", (unsigned)s, m, sd);
	}
	float dx = 0.5f * (dps[x][0] + dps[x][1]);
	float dy = -0.5f * (dps[y][0] + dps[y][1]);
	float dz = 0.5f * (dps[xyz[2]][0] + dps[xyz[2]][1]);
	float d = 0.5f * (dx + dy);
	// at the zero point, each edge has a BBM time also without the pulse. The pulse only moves the edges, so the effective width has no BBM loss.
	float w = _w_eff_s;
	if (!_auto.active)
		info_println("motor id: d from X %.2f mA, from Y %.2f mA, mean %.2f mA, d / W %.3f mA/us, Z (no current) %.2f mA", 1e3f * dx, 1e3f * dy, 1e3f * d, 1e3f * d / (w * 1e6f), 1e3f * dz);
	if (!_auto.active)
		info_println("motor id: plateaus W %" PRIu32 " pair %c->%c P1 P2 P3 P4: X %.2f %.2f %.2f %.2f, Y %.2f %.2f %.2f %.2f, Z %.2f %.2f %.2f %.2f mA", _w_ns, _phase_names[x], _phase_names[y],
		1e3f * pl[0][1], 1e3f * pl[0][2], 1e3f * pl[0][3], 1e3f * pl[0][4], 1e3f * pl[1][1], 1e3f * pl[1][2], 1e3f * pl[1][3], 1e3f * pl[1][4],
		1e3f * pl[2][1], 1e3f * pl[2][2], 1e3f * pl[2][3], 1e3f * pl[2][4]);
	if (!_auto.active)
		info_println("motor id: d per sample W %" PRIu32 " pair %c->%c A0 %.2f A1 %.2f B0 %.2f B1 %.2f C0 %.2f C1 %.2f mA",
		_w_ns, _phase_names[x], _phase_names[y], 1e3f * dps[0][0], 1e3f * dps[0][1], 1e3f * dps[1][0], 1e3f * dps[1][1], 1e3f * dps[2][0], 1e3f * dps[2][1]);
	if (_auto.active) {
		// Welford update with the block in progress as sample n
		const uint32_t j = _auto.run % AUTO_WIDTHS;
		const float nb = (float)(_auto.blocks + 1u);
		const float delta = d - _auto.d_mean[_pair][j];
		_auto.d_mean[_pair][j] += delta / nb;
		_auto.d_m2[_pair][j] += delta * (d - _auto.d_mean[_pair][j]);
		_auto.w_s[j] = w;
		_auto.vbus_sum += vbus;
		_auto.vbus_n += 1u;
		_auto.have_result = true;
		return;
	}
	if (d > 0.0f)
		info_println("motor id: L %.3f mH", 1e3f * vbus * w / d);
	else
		warn_println("motor id: no positive current step");
}
