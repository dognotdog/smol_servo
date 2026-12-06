#pragma once

/**
 * Current measurement from the 2 ADC samples of each terminal: sample selection and sample time.
 * One method for all states that switch the bridge: the overcurrent check of the loop, the motor id abort check, the stage 2 tests (smol_motor_dyn.c) and the FOC (smol_foc.c).
 * See notes/current-sample-selection.md.
 *
 * Samples (notes/servo-loop-design.md, notes/amplifier-recovery.md): the ADC samples terminal p twice in its PWM period. Sample 0 is SMOL_SERVO_ADC_HOLD_DELAY_COUNT after counter 0
 * (the terminal is high around counter 0), sample 1 is the same time after TOP (the terminal is low around TOP). An edge of the terminal disturbs the amplifier for some us.
 * Valid samples, from the cc of the PWM period of the sample (cc) and of the period before (cc_prev):
 * - sample 0: cc >= SMOL_ISENSE_S0_CC_MIN and cc_prev >= SMOL_ISENSE_S0_CC_MIN. The fall comes after the sample, and the rise (in the period before) comes long enough before it.
 * - sample 1: cc <= SMOL_ISENSE_S1_CC_MAX. The rise comes after the sample.
 * - periods without edges: cc 0 in both periods (always low): sample 0 also. cc >= CC_FULL (always high): sample 1 also.
 * - a half bridge that is off (SMOL_ISENSE_CC_OFF, the terminal floats): both samples.
 * Thus both samples are valid in cc 409..857, and one sample is valid outside this window.
 * - no crosstalk guard: board 1 has crosstalk from the terminal B edges near the hold (a board 1 defect), board 2 does not. A guard caused aborts in the 3-phase output (notes/current-sample-selection.md 5.4).
 *
 * Terminal current: the mean of the valid samples, each minus its baseline. Its time: the mean time of the 2 samples if both are valid, else the time of the valid sample,
 * SMOL_ISENSE_SAMPLE_DT_S (PWM / 4, 4.17 us) earlier (sample 0) or later (sample 1). The current loops correct this time with the skew correction (smol_isense_skew).
 * A terminal without a valid sample (only after a step of more than 448 cc from one PWM period to the next): the sum of the 3 terminal currents is zero, thus -(the other 2), at the mean time of its samples.
 *
 * PWM ripple (smol_isense_rip_t): a sample is dt (smol_isense_rip_t) after the middle of the high time (sample 0, counter 0) or of the low time (sample 1, TOP), not at the middle.
 * With center-aligned PWM and the same cc in the period, the ripple current is zero at the middle. At the sample it is r = (1 / L) integral from the middle to the sample of (w(t) - mean w) dt,
 * w: the voltage that drives the terminal current (2-phase: the winding voltage, 3-phase: the phase voltage to the star point), mean w: the mean over the PWM period.
 * The terminal voltages follow from the cc of the 3 terminals in the period of the sample and VBUS. The correction subtracts r from each sample, thus the samples are the current without
 * the ripple at the sample time (the sample time does not change). With both samples in a zero vector (all terminals high or all low) r = -u dt / L for both samples.
 */

#include "smol_servo_parameters.h"

#include "pico.h"

#include <stdbool.h>
#include <stdint.h>

// sample 0 is valid if the cc of its period and of the period before are at least this value
#define SMOL_ISENSE_S0_CC_MIN (409u)
// sample 1 is valid if the cc of its period is at most this value
#define SMOL_ISENSE_S1_CC_MAX (857u)
// PWM compare value for duty 1 (the same as SMOL_BRIDGE_PWM_CC_FULL)
#define SMOL_ISENSE_CC_FULL (SMOL_SERVO_BRIDGE_PWM_PERIOD_CLOCKS / 2u)
// cc value of a half bridge that is off
#define SMOL_ISENSE_CC_OFF (0xffffu)
// output range of the current loops (stage 2, FOC): the cc range of the offset table (smol_isense_cal.h)
#define SMOL_ISENSE_OUT_CC_MIN (25u)
#define SMOL_ISENSE_OUT_CC_MAX (1225u)
// time of one sample relative to the mean time of the 2 samples of a terminal (s): PWM / 4
#define SMOL_ISENSE_SAMPLE_DT_S (0.25f / (float)SMOL_SERVO_BRIDGE_PWM_FREQ_HZ)
// The delay of the terminal edges after the PWM edges is the TMC6200 model (smol_servo_edge_delay, smol_servo_parameters.h): 370.8 ns (55.6 clocks) at BBMCLKS 4, at a phase current near zero (both edges hard switched).
// With load current, one edge of each period comes earlier (the diode commutates at the turn-off), thus the middle of the high time moves by half the advance: approx. 2 clocks with the DC test fit (sim t_off_ns 238, 30 ns before the hard edge), up to approx. 12 clocks if the advance is the full BBM time. Not measured with the scope.
// the hold is approx. 7 clocks (50 ns) before SMOL_SERVO_ADC_HOLD_DELAY_COUNT after counter 0 and TOP (scope fit: +2.55 us, notes/amplifier-recovery.md)
#define SMOL_ISENSE_HOLD_EARLY_CLOCKS (7)
// time of a sample after the middle of the high time (sample 0) or of the low time (sample 1) of the terminal: smol_isense_rip_t.dt (clocks),
// SMOL_SERVO_ADC_HOLD_DELAY_COUNT - SMOL_ISENSE_HOLD_EARLY_CLOCKS - the edge delay: 390 - 7 - 55.6 = 327.4 at BBMCLKS 4 (before: 333 with 50 clocks, 360 with 30 clocks)

// bits of smol_isense_sel_t.ok
#define SMOL_ISENSE_S0 (1u)
#define SMOL_ISENSE_S1 (2u)
#define SMOL_ISENSE_BOTH (3u)

// valid samples of each terminal in this loop (bits SMOL_ISENSE_S0, SMOL_ISENSE_S1). The loop sets it from the cc history.
typedef struct {
	uint8_t ok[SMOL_SERVO_PHASES];
	// cc[p][q]: the cc of terminal q in the PWM period of the samples of terminal p (SMOL_ISENSE_CC_OFF: off), for the ripple correction
	uint16_t cc[SMOL_SERVO_PHASES][SMOL_SERVO_PHASES];
	// cc0[p]: the cc of terminal p in the PWM period of its sample 0 (SMOL_ISENSE_CC_OFF: off). The cc of sample 1 is cc[p][p]. For the FOC trace.
	uint16_t cc0[SMOL_SERVO_PHASES];
} smol_isense_sel_t;

/**
 * Ripple model (core 0 sets it with smol_isense_rip_init): g[p][q] (A per clock at a terminal duty step of 1): the ripple current of terminal p per clock of terminal q high,
 * g = M VBUS / (L f_clk). M: 2-phase (shared terminal ts, windings ta - ts and tc - ts): rows ta: +1 ta, -1 ts. tc: +1 tc, -1 ts. ts: -1 ta, -1 tc, +2 ts.
 * 3-phase (wye): M = I - 1/3 (the phase voltage to the star point). L: the winding inductance (2-phase) or the synchronous inductance per phase (3-phase).
 */
typedef struct {
	bool on;
	float g[SMOL_SERVO_PHASES][SMOL_SERVO_PHASES];
	// time of a sample after the middle of the high time (sample 0) or of the low time (sample 1) of a terminal (clocks)
	float dt;
} smol_isense_rip_t;

// core 0: the ripple model for the topology (smol_servo_loop_skew_matrix terminals: 3-phase ta, tb, tc; 2-phase shared terminal tb), VBUS (V), L (H),
// the terminal edge delay (ns, smol_servo_edge_delay). on = false: no correction.
void smol_isense_rip_init(smol_isense_rip_t* m, bool on, bool three, uint32_t ta, uint32_t tb, uint32_t tc, float vbus, float l, float edge_ns);

/**
 * Core 1: ripple current r[p][j] (A) of sample j of terminal p (subtract it from the sample). All zero if the model is off or if a terminal is off in the period of the sample (floating).
 */
void smol_isense_ripple(const smol_isense_sel_t* sel, const smol_isense_rip_t* m, float r[SMOL_SERVO_PHASES][2]);

// valid samples from the cc of the period of the samples (cc) and of the period before (cc_prev). Always inline: core 1 calls it from RAM code, an out-of-line copy is in flash.
static inline __attribute__((always_inline)) uint8_t smol_isense_sel_cc(uint32_t cc_prev, uint32_t cc) {
#ifdef SMOL_ISENSE_SEL_ALL_VALID
	// test build (sim with an ideal amplifier): both samples always, the method before the selection
	(void)cc_prev;
	(void)cc;
	return SMOL_ISENSE_BOTH;
#endif
	if ((cc == SMOL_ISENSE_CC_OFF) || (cc_prev == SMOL_ISENSE_CC_OFF))
		return SMOL_ISENSE_BOTH;
	uint8_t ok = 0u;
	if (((cc >= SMOL_ISENSE_S0_CC_MIN) && (cc_prev >= SMOL_ISENSE_S0_CC_MIN)) || ((cc == 0u) && (cc_prev == 0u)))
		ok |= SMOL_ISENSE_S0;
	if ((cc <= SMOL_ISENSE_S1_CC_MAX) || (cc >= SMOL_ISENSE_CC_FULL))
		ok |= SMOL_ISENSE_S1;
	return ok;
}

/**
 * Core 1: terminal currents a[p] (A) from the samples amps[p][j] minus the baseline base[p][j] (NULL: no baseline) minus the PWM ripple (rip, NULL: no correction),
 * and the time of each value relative to the mean time of its 2 samples, dt[p] (s, NULL: not needed). Returns the bits (1 << p) of the terminals without a valid sample.
 * One such terminal: a[p] = -(the other 2), dt[p] = 0. Two or more: a[] and dt[] of these terminals do not change (the caller keeps the values of the last loop).
 */
uint32_t smol_isense_currents(const float amps[SMOL_SERVO_PHASES][2], const float base[SMOL_SERVO_PHASES][2], const smol_isense_sel_t* sel, const smol_isense_rip_t* rip, float a[SMOL_SERVO_PHASES], float dt[SMOL_SERVO_PHASES]);

/**
 * Core 1: current magnitude of one terminal for a limit check (overcurrent, abort), samples s[j] minus base[j] (NULL: no baseline).
 * Both samples valid: the smaller magnitude (a switching spike can affect one sample). One valid: its magnitude.
 * None: also the smaller magnitude of the 2 samples (the check before the selection), so that the check never skips a terminal.
 */
static inline float smol_isense_check_a(const float s[2], const float base[2], uint8_t ok) {
	// no branches: min, abs and selects (core 1 and core 0)
	const float a0 = __builtin_fabsf(s[0] - (base ? base[0] : 0.0f));
	const float a1 = __builtin_fabsf(s[1] - (base ? base[1] : 0.0f));
	const float mn = __builtin_fminf(a0, a1);
	return (ok == SMOL_ISENSE_S0) ? a0 : ((ok == SMOL_ISENSE_S1) ? a1 : mn);
}

/**
 * Core 1: skew correction of this loop (2 x 2, s, the form of smol_servo_loop_skew_matrix): ske plus dt[p] times the matrix ep[p] of terminal p for each terminal (smol_servo_loop_skew_terms).
 */
void smol_isense_skew(const float ske[4], const float ep[SMOL_SERVO_PHASES][4], const float dt[SMOL_SERVO_PHASES], float out[4]);
