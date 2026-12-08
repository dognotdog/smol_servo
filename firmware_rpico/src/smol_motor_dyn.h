#pragma once

/**
 * Stage 2 of the motor identification: tests with motion (notes/servo-motor-model.md 7, notes/motor-id-dynamic.md).
 * The tests run in the loop state MOTOR_ID (smol_motor_id.c selects this module with smol_motor_id_select_dyn()).
 * Modes:
 *  - SPIN (spin test): open-loop voltage vector at a slow constant speed, one or more turns forward and back. Result: the electrical offset theta0 of the encoder, the encoder INL, the detent torque, the friction.
 *  - ALIGN (angle alignment, enc_align): open-loop field at 2 det_h + 1 angles over one electrical period, up and down (each angle from both directions). Result: theta0 (motion approx. 1.5 / np turn at most).
 *  - RUN (J pulses, speed levels, speed ramps, coasts): current loop (dq) and speed loop on the encoder angle.
 *    Speed levels: psi_m, the angle error (theta0, delay t_d), the friction from the measured current (tau_ci, B_i, with the current sense error at speed).
 *    Speed ramps: J (from the current friction, thus the current sense error cancels).
 *    Coast: the bridge goes off at a constant speed. A model fit of the angle (J fixed, detent from the spin test) gives the mechanical friction tau_c and B.
 * Each test starts with a settle phase at the zero duty: the rotor must be still (encoder), then the current baseline. If the rotor does not stop in 2 s, the test stops.
 * 2-phase motor on 3 terminals only (shared terminal from id_auto). The rotor must turn freely. Core 1: smol_motor_dyn_step(). Core 0: the rest.
 */

#include "smol_motor_id.h"
#include "smol_motor_param.h"
#include "smol_servo_loop.h"

#include <stdbool.h>
#include <stdint.h>

// core 1: one loop of the test. mag_raw is the newest raw AS5047D reading.
smol_motor_id_step_t smol_motor_dyn_step(const float amps[SMOL_SERVO_PHASES][2], const smol_isense_sel_t* sel, smol_bridge_out_t* out, uint32_t mag_raw);

// core 0: after MOTOR_ID_DONE in a dyn test (smol_motor_id_evaluate() calls it)
void smol_motor_dyn_evaluate(void);
// core 0: in each main loop (smol_motor_id_core0_run() calls it): the sequence
void smol_motor_dyn_core0_run(void);
// true while a dyn sequence runs (also between 2 runs)
bool smol_motor_dyn_sequence_active(void);
void smol_motor_dyn_cancel(void);
// core 0 at boot, after smol_fs_init() and smol_motor_jstore_load(): read /motor_param.bin and use the stored motor model (smol_motor_pstore.h). Returns 0 when the model is read or when there is no file.
int smol_motor_dyn_pstore_load(void);
/**
 * Console commands (also the sim): enc_align, id_spin, id_jpulse, id_speed, id_ramps, id_coast, id_dyn (spin, J pulses, speed, ramps, coasts), dyn_dump, dyn_spin_dump, dyn_param, dyn_set, dyn_jstore, dyn_pstore.
 * Returns false if cmd is not a dyn command.
 */
bool smol_motor_dyn_command(const char* cmd, const char* args);
/**
 * Core 0: copy the current parameters (the test results and the dyn_set values) for the FOC servo. Not while a dyn test runs.
 * Returns -1 if theta0 is not known (no spin test and no dyn_set theta0_deg). psi_measured: psi_m is from the speed levels (else the default value).
 */
int smol_motor_dyn_get_param(smol_motor_param_t* m, bool* psi_measured);
/**
 * Core 0: set theta0 (rev, wrapped to [0, 1)) and mark it known, as dyn_set theta0_deg. The FOC theta0 calibration (foc_cal_theta0) uses it.
 * The model store writes the file later (no test runs, the loop is off, no FOC calibration runs). Returns -1 while a dyn test runs.
 */
int smol_motor_dyn_set_theta0(float theta0_rev);
// core 0: theta0 is known (spin test, angle alignment or dyn_set). With the quadrature encoder it is not known after a boot until an angle alignment.
bool smol_motor_dyn_theta0_valid(void);
// board power (W, without the motor power) for the motor power limit
#define SMOL_MOTOR_DYN_BOARD_W (0.5f)
/**
 * Motor power limit (W) from the USB PD contract in effect: contract voltage times contract current, minus the board power SMOL_MOTOR_DYN_BOARD_W.
 * The motor power is kp R i^2 + kt w i (copper loss and mechanical power, kp 1.5 for 3 phases, 1 for 2 phases). The bridge loss is not in the model.
 * The motor tests and the FOC servo limit the current demand in each loop to this power. 0: no contract (no limit known).
 */
float smol_motor_dyn_p_avail(void);
/**
 * Core 0: start the angle alignment (enc_align): open-loop field at fixed angles, theta0 from the rest angles (see DYN_AL_* in smol_motor_dyn.c).
 * i_amp: current amplitude (A), 0: half the limit (rated motor current). The loop must be OFF. Returns 0 if the sequence started.
 */
int smol_motor_dyn_align_start(float i_amp);
