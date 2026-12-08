#pragma once

/**
 * FOC servo in the loop state CONTROL (notes/foc-servo.md).
 * - Controller: LQG for the currents and the motion. No PI loops and no angle PLL. All estimates in the loop (core 1). Gains from core 0 at foc_start (smol_lqg.c).
 *   Current filters: q and d axis [i, voltage error], measurements i_q and i_d. Mechanical Kalman filter [angle, speed, load, delta = J / J_0 - 1], measurement the encoder angle. LQR on the voltage.
 *   Decoupling and the EMF as feedforward on the estimated currents and speed.
 * - J estimate in the mechanical filter (foc_set j_adapt), sd from its covariance (notes/foc-servo.md 7). The motion part of the LQR is scaled by the estimated J / J_0.
 * - Modes: torque (i_q), speed (ramp of the speed reference), position (trajectory with a speed and an acceleration limit), motion (timestamped segments, smol_motion.h).
 * - Feedforward: acceleration (J), friction (tau_ci, B_i from the speed levels), detent and ripple per electrical period (harmonics 4, 8 and 1, 2 from the spin test).
 * - Parameters: from the stage 2 tests (smol_motor_dyn_get_param()) at foc_start. The spin test (or dyn_set theta0_deg) is necessary.
 * - Start: zero winding voltage (all terminals at 50 % duty) until the rotor is still, current baseline (as the stage 2 tests), then the position mode holds the start position.
 * - Faults (bridge off, then state OFF): current above the limit, encoder errors, following error, speed above the limit, the rotor does not stop at the start.
 * 2-phase motor on 3 terminals only. Core 1: smol_foc_step(). Core 0: the rest.
 */

#include "smol_servo_loop.h"
#include "smol_isense_sel.h"
#include "smol_servo_parameters.h"

#include <stdbool.h>
#include <stdint.h>

// core 1, state CONTROL: one loop. amps: the terminal currents (A, 2 samples per terminal) with the zero calibration and, if valid, the offset table (smol_isense_cal.h) applied,
// sel: the valid samples (smol_isense_sel.h), mag_raw: the newest raw AS5047D reading.
void smol_foc_step(const float amps[SMOL_SERVO_PHASES][2], const smol_isense_sel_t* sel, smol_bridge_out_t* out, uint32_t mag_raw);

// core 0: in each main loop: faults, stop, log and trace printing. Also the motion queue (smol_motion_core0_run).
void smol_foc_core0_run(void);
// core 0, at boot after smol_enc_select(): the Kalman encoder noise defaults of the encoder source. AS5047D: kf_x 3 counts, kf_xs 90 us (SMOL_CTL_CFG_DEFAULT).
// Quadrature: kf_x = step / sqrt(12) (quantization, 1.18 counts at 4000 counts per turn), kf_xs 0 (no sample-and-hold: the count is latched at t = 0). foc_set changes them later.
void smol_foc_enc_defaults(void);
// core 0: true from foc_start until the servo stops (fault, stop)
bool smol_foc_is_running(void);
// reference position (counts: xi + xf, the frame of smol_ctl_s.est_i) for tests (sim plant_pos)
void smol_foc_ref(int32_t* xi, float* xf);
// core 0: motion mode on or off (smol_motion.c). Returns false if the servo is not in RUN. Core 1 answers with smol_motion_core1_enter() (on).
bool smol_foc_motion_request(bool on);
// core 0: true while foc_cal_theta0 runs (also between its passes, with the loop off)
bool smol_foc_cal_active(void);

/**
 * Console commands (also the sim): foc_start, foc_cal_theta0, foc_iq, foc_speed, foc_pos, foc_move, foc_status, foc_log, foc_trace, foc_dump, foc_param, foc_set.
 * Returns false if cmd is not a foc command.
 */
bool smol_foc_command(const char* cmd, const char* args);
