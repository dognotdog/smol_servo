#pragma once

/**
 * Servo loop states and outputs. See smol_servo_loop.c.
 */

#include "smol_servo_parameters.h"

#include "pico.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/**
 * Loop states. Core 0 requests a state with smol_servo_loop_request_state(). Core 1 executes the state in each loop IRQ (the switch in smol_servo_loop_irq_handler()).
 * A bounded state (ZERO_CAL, MOTOR_ID) advances itself to its DONE state. Core 0 and core 1 code can check the state with smol_servo_loop_state().
 * To add a state: add it here, to _state_names[] and to the switch, and add its preconditions to smol_servo_loop_request_state().
 */
typedef enum {
	// bridge off
	SMOL_LOOP_OFF = 0,
	// current sense zero calibration, bridge off, DRV_EN low. Next: ZERO_CAL_DONE.
	SMOL_LOOP_ZERO_CAL,
	// the zero calibration sums are complete, bridge off. Core 0 evaluates them and requests OFF.
	SMOL_LOOP_ZERO_CAL_DONE,
	// motor identification: one run of a smol_motor_id.c test (pulse, DC, square wave, recovery or calibration sweep, set by the smol_motor_id_prepare_* call). Next: MOTOR_ID_DONE.
	SMOL_LOOP_MOTOR_ID,
	// the motor id run is complete or aborted, bridge off. Core 0 evaluates and prints the result and requests OFF.
	SMOL_LOOP_MOTOR_ID_DONE,
	// closed loop control: the FOC servo (smol_foc.c). Core 0 starts it with foc_start (smol_foc_command()), not with a direct request.
	SMOL_LOOP_CONTROL,
	// bridge PWM test pattern for a scope, until a new request
	SMOL_LOOP_PWM_TEST,
	// overcurrent in a state that switches the bridge, or a loop overrun (then core 1 stops at a breakpoint), bridge off. Core 0 disables the TMC6200 and requests OFF.
	SMOL_LOOP_FAULT,
	SMOL_LOOP_NUM_STATES,
} smol_loop_state_t;

/**
 * Half bridge outputs for the 3 bridge PWM periods of the next loop.
 * duty is the high side on time, 0 to 1. If enable is false, the half bridge is off (both FETs off, output floating).
 */
typedef struct {
	float duty[SMOL_SERVO_PWM_PER_LOOP][SMOL_SERVO_PHASES];
	bool enable[SMOL_SERVO_PWM_PER_LOOP][SMOL_SERVO_PHASES];
} smol_bridge_out_t;

/**
 * The PWM CC buffer words of one loop, from smol_pwm_prepare(): (enable cc << 16) | pwm cc for each PWM period k and half bridge p. Zero: the half bridge is off.
 * The loop calculates them at its end, so that smol_pwm_fill() at the start of the next loop only copies them.
 */
typedef struct {
	uint32_t word[SMOL_SERVO_PWM_PER_LOOP][SMOL_SERVO_PHASES];
} smol_bridge_cc_t;

// PWM compare value for duty 1 (phase-correct: CC_FULL is half the period, the output is high while COUNT < CC)
#define SMOL_BRIDGE_PWM_CC_FULL (SMOL_SERVO_BRIDGE_PWM_PERIOD_CLOCKS / 2)

/**
 * Compare value of a duty: duty CC_FULL + 0.5, rounded toward zero, 0 .. CC_FULL. NaN and a negative value give 0.
 * No branches on the ARM: VCVT (float to unsigned, round toward zero) gives 0 for a negative value and for NaN, then a min. The host build (sim) uses the same rule in C.
 */
static inline __attribute__((always_inline)) uint32_t smol_duty_to_cc(float duty) {
	const float c = duty * (float)SMOL_BRIDGE_PWM_CC_FULL + 0.5f;
#if defined(__arm__) && defined(__ARM_FP)
	float t = c;
	uint32_t u;
	__asm("vcvt.u32.f32 %1, %1\n\tvmov %0, %1" : "=r"(u), "+t"(t));
#else
	const uint32_t u = (c > 0.0f) ? ((c < 4294967040.0f) ? (uint32_t)c : UINT32_MAX) : 0u;
#endif
	return (u < SMOL_BRIDGE_PWM_CC_FULL) ? u : SMOL_BRIDGE_PWM_CC_FULL;
}

// all half bridges off. In RAM (__not_in_flash_func), so that core 1 can call an out-of-line copy. No memset.
static inline void __not_in_flash_func(smol_bridge_out_off)(smol_bridge_out_t* out) {
	for (size_t k = 0; k < SMOL_SERVO_PWM_PER_LOOP; ++k) {
		for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
			out->duty[k][p] = 0.0f;
			out->enable[k][p] = false;
		}
	}
}

/**
 * Core 0 interface
 */
const char* smol_servo_loop_state_name(smol_loop_state_t state);
// returns SMOL_LOOP_NUM_STATES for an unknown name
smol_loop_state_t smol_servo_loop_state_from_name(const char* name);
smol_loop_state_t smol_servo_loop_state(void);
// true from smol_servo_loop_request_state() until core 1 takes the request at its next loop. smol_servo_loop_state() gives the old state until then.
bool smol_servo_loop_request_pending(void);
/**
 * true in the states where the bridge switches (MOTOR_ID, CONTROL, PWM_TEST).
 * Flash writes are not allowed then: a flash erase or program on core 0 delays the peripheral accesses of core 1 by up to approx. 3 µs (notes/servo-loop-design.md 3.4).
 */
bool smol_servo_loop_bridge_switches(void);
// checks the preconditions, then requests the state from core 1. Returns 0 on success.
int smol_servo_loop_request_state(smol_loop_state_t state);
void smol_servo_loop_print_state(void);
/**
 * Test of the ADC sample timing: busy wait in system clocks at the end of the loop (0..SMOL_SERVO_LOOP_END_DELAY_MAX_CLOCKS), so that the loop end moves later. Core 0. Returns 0 on success.
 */
int smol_servo_loop_set_end_delay(uint32_t clocks);
uint32_t smol_servo_loop_end_delay(void);
// core 0: current sense offset table in MOTOR_ID and CONTROL on (default) or off (the zero calibration only, a test). Refused (-1) in CONTROL: the FOC baseline is measured with the setting of its start.
int smol_servo_loop_set_isense_table(bool on);
bool smol_servo_loop_isense_table(void);
// true if a table is in the loop form (loaded or built, smol_isense_cal.h)
bool smol_servo_loop_isense_table_ready(void);
// timer 1 (system clock) timestamp of the last bridge PWM wrap (DMA), in RAM for the IRQs
uint32_t smol_servo_loop_wrap_clocks(void);
// timer 1 timestamp of the PWM wrap that started the current servo loop (the loop start, now_clocks of the loop IRQ). The DMA stamp of smol_servo_loop_wrap_clocks
// changes at each bridge PWM wrap (3 in one loop), thus a read later in the loop can give the wrap of a later PWM period (servo-timing-analysis-2026-12-03.md M6).
uint32_t smol_servo_loop_start_clocks(void);
// Core 0: print the delay and the time of the loop end after the PWM wrap of the loop signal (min, mean, max in MOTOR_ID and CONTROL since the last set)
void smol_servo_loop_print_end_delay(void);

/**
 * Loop GPIO marks (SMOL_LOOP_MARKS, smol_servo_parameters.h): each mark toggles the loop GPIO (DEBUG_LOOP_IRQ_WITH_GPIO: set at the loop start, cleared at the loop end).
 * A FOC run loop has 10 marks: sensor reads, current samples, encoder, measurement, reference, frame and detent, control, FOC tail, state end, PWM prepare and cc history.
 */
#if defined(__arm__) && defined(SMOL_LOOP_MARKS) && defined(DEBUG_LOOP_IRQ_WITH_GPIO)
#include "hardware/structs/sio.h"
#define SMOL_LOOP_GPIO_MARK() (sio_hw->gpio_togl = 1u << DEBUG_LOOP_IRQ_WITH_GPIO)
#else
#define SMOL_LOOP_GPIO_MARK() ((void)0)
#endif

/**
 * Loop timing (notes/timing-review.md). t = 0: the bridge PWM wrap of the loop (now_clocks). One source for smol_motor_dyn.c and smol_foc.c.
 * - enc_age_ns: age at t = 0 of the encoder reading that the loop uses (smol_mag_get_reading_ages_ns [1]). AS5047D: SPI transport plus the AS5047D core delay plus the mean ANGLEUNC sample age, 170.49 us.
 *   Quadrature encoder (config encoder 1): the PIO delay model of smol_qenc.h, SMOL_QENC_AGE_NS (88 ns), the count is latched at t = 0.
 * - i_age_ns[p]: age at t = 0 of the current of terminal (ADC channel) p, the mean of its 2 samples. Terminal p is sampled in bridge PWM period p of the last loop,
 *   sample 0 HOLD_DELAY after counter 0, sample 1 HOLD_DELAY after TOP: age = LOOP - p PWM - PWM / 4 - HOLD_DELAY (6485, 3985, 1485 clocks).
 *   If only one sample is valid (smol_isense_sel.h), the current of the terminal is PWM / 4 older (sample 0) or newer (sample 1) in that loop. The current loops add this with smol_isense_skew.
 * - u_time_ns: mean effective time of the output of a loop after t = 0: smol_pwm_fill() of the next loop, output k0 starts 5 PWM periods after t = 0, the 3 periods have the same duty,
 *   and each center-aligned period has its volt-second centroid at its middle: 6.5 periods (108.3 us), plus the terminal edge delay edge_ns.
 * - edge_ns: the terminal edge delay after the PWM compare (smol_servo_edge_delay, TMC6200 model in smol_servo_parameters.h, the configured BBMCLKS).
 *   edge_sd_ns: its sd, a constant error (the TMC6200 clock tolerance and the analog part). edge_jitter_ns: the sd of the jitter of each edge (input synchronization).
 * - u_time_sd_ns: the sd of u_time_ns (edge_sd_ns; the PWM part is exact).
 */
typedef struct {
	int32_t enc_age_ns;
	int32_t i_age_ns[SMOL_SERVO_PHASES];
	int32_t u_time_ns;
	float u_time_sd_ns;
	float edge_ns;
	float edge_sd_ns;
	float edge_jitter_ns;
} smol_loop_timing_t;
// Terminal edge delay model (smol_servo_parameters.h, TMC_EDGE_*): mean, sd of the constant error, sd of the jitter of each edge (ns)
typedef struct {
	float mean_ns;
	float sd_ns;
	float jitter_ns;
} smol_edge_delay_t;
// Core 0: the edge delay at the configured BBMCLKS
void smol_servo_edge_delay(smol_edge_delay_t* d);
// Core 0: copy of the loop timing (constants of the hardware timing)
void smol_servo_loop_timing(smol_loop_timing_t* t);
// Core 0: print the loop timing (console loop_timing)
void smol_servo_loop_print_timing(void);
/**
 * Core 0: current sample skew correction for the dq transform (2 x 2, row major, s).
 * The currents of the terminals have different sample times. With the reference age t_ref_age_ns (the frame time of the current transform),
 * the stationary current vector at the reference time is i12 - w_e E i12 (first order in w_e times the skew, w_e signed rad/s).
 * three: 3-phase Clarke (i1 = (2 a - b - c) / 3, i2 = (b - c) / sqrt 3) on terminals ta, tb, tc; else 2-phase with the shared terminal tb (i1 = a_ta, i2 = a_tc, a_tb = -i1 - i2).
 */
void smol_servo_loop_skew_matrix(bool three, uint32_t ta, uint32_t tb, uint32_t tc, double t_ref_age_ns, float e[4]);
/**
 * Core 0: the part of the skew correction of each terminal p for a skew of 1 s (ep[p], 2 x 2, row major): E = sum over p of skew_p ep[p].
 * The current loops add the sample time of the selected samples of each loop with it (smol_isense_skew, smol_isense_sel.h).
 */
void smol_servo_loop_skew_terms(bool three, uint32_t ta, uint32_t tb, uint32_t tc, float ep[SMOL_SERVO_PHASES][4]);
