#pragma once

/**
 * Motor identification, inductance pulse test (loop state MOTOR_ID). See smol_motor_id.c.
 */

#include "smol_servo_loop.h"
#include "smol_isense_sel.h"

#include <stdbool.h>
#include <stdint.h>

typedef enum {
	SMOL_MOTOR_ID_RUN = 0,
	SMOL_MOTOR_ID_DONE,
	SMOL_MOTOR_ID_ABORT,
} smol_motor_id_step_t;

/**
 * Core 0: set the parameters and clear the sums. Call them only when the loop is not in MOTOR_ID. Return 0 on success.
 * pair: 0 = A->B, 1 = B->C, 2 = C->A.
 * Pulse test: w_ns is the pulse width, cycles is the number of 12-loop cycles to average.
 * DC test: duty is the duty of X, duty_y the duty of Y (0: the normal test; > 0: a test option, X and Y have duty_y in the settle phase), loops is the test duration.
 */
int smol_motor_id_prepare_pulse(uint32_t pair, uint32_t w_ns, uint32_t cycles);
int smol_motor_id_prepare_dc(uint32_t pair, float duty, float duty_y, uint32_t loops);
/**
 * Square-wave test (R, L and the dead-time loss): X at cc 625 + n, Y at cc 625 - n, one current direction. 0.5 s alignment at n1, then 4 parts per cycle: drive n1, freewheel (X and Y at cc 0), drive n2, freewheel. half_loops (20..400) per part, cycles (1..1024) to average. n1, n2: 1..31 compare counts, different.
 * The incremental estimator (smol_motor_id_kf.h) runs in the servo loop. stop_rel_sd > 0: the test stops at the end of the cycle after the relative standard deviations of R and L are below this value. cycles is then the hard limit. 0: no early stop.
 */
int smol_motor_id_prepare_sq(uint32_t pair, uint32_t n1, uint32_t n2, uint32_t half_loops, uint32_t cycles, float stop_rel_sd);
// core 0: print the segment means of the last square-wave test (all 6 samples, minus the baseline), some lines in each smol_motor_id_core0_run()
int smol_motor_id_sq_dump(void);
/**
 * Recovery test, for a disconnected motor: all 3 terminals get the same duty (0..1) for loops (18..20000) after the settle phase. The result is the amplifier error at this duty.
 */
int smol_motor_id_prepare_rec(float duty, uint32_t loops);

/**
 * Core 1: one loop of MOTOR_ID. amps are the phase currents of this loop (calibrated, positive into the motor terminal), 2 samples per terminal. sel: the valid samples (smol_isense_sel.h).
 * out is the bridge output for the next loop. The abort check and the stage 2 tests use sel. The stage 1 tests (pulse, DC, square wave) and the sweeps (id_rec, id_cal) record each sample:
 * their analysis uses the 2 sample times, and the sweeps measure the samples in all cc.
 */
/**
 * Core 1, before smol_motor_id_step(): the newest raw AS5047D reading (ANGLEUNC response with parity and error flag). The square-wave test records the rotor angle from it.
 */
void smol_motor_id_set_mag(uint32_t raw);
smol_motor_id_step_t smol_motor_id_step(const float amps[SMOL_SERVO_PHASES][2], const smol_isense_sel_t* sel, smol_bridge_out_t* out);
// core 0: the next MOTOR_ID run is a stage 2 test of smol_motor_dyn.c (its prepare function sets the test)
void smol_motor_id_select_dyn(void);

// Core 1: true if the loop subtracts the current sense offset table (smol_isense_cal.h) from the currents of this test. Not in the calibration sweep: it measures the table.
bool smol_motor_id_uses_isense_cal(void);

/**
 * Core 0: print the result after the loop state MOTOR_ID_DONE.
 */
void smol_motor_id_evaluate(void);

/**
 * Core 0: incremental 2-phase / 3-phase classification with the pulse test. Blocks of 6 runs (3 pairs, 2 widths) of `cycles` cycles each. After each block, core 0 calculates s and its standard deviation. The sequence stops when the result is clear by 3 standard deviations (from 3 blocks on), or after max_blocks (3..256) with the result UNCLEAR. Returns 0 if the first run started.
 */
int smol_motor_id_auto_start(uint32_t cycles, uint32_t max_blocks);
/**
 * Core 0: recovery sweep over the PWM compare values lo..hi in steps (0..1250, duty = cc / 1250), loops per value. Not automatic. The rotor must not turn (a connected, stationary motor gives the same result).
 */
int smol_motor_id_rec_start(uint32_t lo_cc, uint32_t hi_cc, uint32_t step_cc, uint32_t loops);
/**
 * Core 0: calibration sweep in one run without a stop: warm_s seconds at warm_cc, baseline, cc lo..hi up and hi..lo down with loops per cc, baseline. The values are relative to ZERO_CAL. After the run, core 0 writes the current sense offset table (/isense_cal.bin, see smol_isense_cal.h) and prints the values. The rotor must not turn.
 * off_phase 0..2: this half bridge is off for the whole run (its terminal floats and follows the motor node), the other two switch at the same duty. Then core 0 only prints the values (no table file). 4: all 3 switch, core 0 only prints the values (no table file, the table in use stays). Other values: all 3 switch, core 0 writes the table file.
 */
int smol_motor_id_cal_start(uint32_t lo_cc, uint32_t hi_cc, uint32_t loops, uint32_t warm_s, uint32_t warm_cc, uint32_t off_phase);
/**
 * Core 0: terminal sweep (smol_motor_id.c): terminal xt (0..2) at cc lo..hi up and down (even loops) and at the mirror 2 base_cc - cc (odd loops), the other 2 at base_cc, loops per cc.
 * Core 0 prints the samples of each terminal sorted by the cc of xt in their PWM period. The step and the mirror must be on different sides of base_cc. No table file. The rotor must not turn.
 */
int smol_motor_id_xt_start(uint32_t xt, uint32_t lo_cc, uint32_t hi_cc, uint32_t loops, uint32_t base_cc, uint32_t warm_s);
// cancels the automatic sequence and the recovery sweep
void smol_motor_id_auto_cancel(void);
// true while the automatic sequence or the recovery sweep runs (also between 2 runs, when the loop is OFF)
bool smol_motor_id_sequence_active(void);
// true while core 0 prints the result of the calibration sweep or the terminal sweep (it reads the sums in the shared calibration memory)
bool smol_motor_id_cal_printing(void);
// call it in the core 0 main loop
void smol_motor_id_core0_run(void);
