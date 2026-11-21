#pragma once

/**
 * FOC servo in the loop state CONTROL (notes/foc-servo.md).
 * - Controller: LQG for the currents and the motion. No PI loops and no angle PLL. All estimates in the loop (core 1). Gains from core 0 at foc_start (smol_lqg.c).
 *   Current filters: q and d axis [i, voltage error], measurements i_q and i_d. Mechanical Kalman filter [angle, speed, load, delta = J / J_0 - 1], measurement the encoder angle. LQR on the voltage.
 * - J estimate in the mechanical filter (foc_set j_adapt), sd from its covariance (notes/foc-servo.md 9). The motion part of the LQR is scaled by the estimated J / J_0.
 *   Decoupling and the EMF as feedforward on the estimated currents and speed.
 * - Modes: torque (i_q), speed (ramp of the speed reference), position (trajectory with a speed and an acceleration limit).
 * - Feedforward: acceleration (J), friction (tau_ci, B_i from step 2b), detent and ripple per electrical period (harmonics 4, 8 and 1, 2 from step 2a).
 * - Parameters: from the stage 2 tests (smol_motor_dyn_get_param()) at foc_start. Step 2a (or dyn_set theta0_deg) is necessary.
 * - Start: zero duty until the rotor is still, current baseline (as the stage 2 tests), then the position mode holds the start position.
 * - Faults (bridge off, then state OFF): current above the limit, encoder errors, following error, speed above the limit, the rotor does not stop at the start.
 * 2-phase motor on 3 terminals only. Core 1: smol_foc_step(). Core 0: the rest.
 */

#include "smol_servo_loop.h"
#include "smol_servo_parameters.h"

#include <stdbool.h>
#include <stdint.h>

// core 1, state CONTROL: one loop. amps: the terminal currents (zero calibration and table removed), mag_raw: the newest raw AS5047D reading.
void smol_foc_step(const float amps[SMOL_SERVO_PHASES][2], smol_bridge_out_t* out, uint32_t mag_raw);

// core 0: in each main loop: faults, stop, log and trace printing
void smol_foc_core0_run(void);

/**
 * Console commands (also the sim): foc_start, foc_iq, foc_speed, foc_pos, foc_move, foc_status, foc_log, foc_trace, foc_dump, foc_param, foc_set.
 * Returns false if cmd is not a foc command.
 */
bool smol_foc_command(const char* cmd, const char* args);
