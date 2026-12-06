#pragma once

/**
 * Motor parameters for the FOC servo (smol_foc.c). The stage 2 tests (smol_motor_dyn.c) identify them, smol_motor_dyn_get_param() copies them.
 * Stored in /motor_param.bin (smol_motor_pstore.h): a restart keeps them. Units: SI, angles in revolutions unless the name says otherwise. The currents have the nominal current sense gain (notes/servo-motor-model.md 1).
 * 2-phase motor on 3 terminals: winding 1 from terminal a to the shared terminal, winding 2 from terminal c to the shared terminal (smol_motor_dyn.c).
 */

#include <stdbool.h>
#include <stdint.h>

// number of encoder INL coefficients: harmonics 1, 2 and 4 per turn, cos and sin
#define SMOL_INL_N (6)

typedef struct {
	// 2: 2-phase (the FOC servo supports only this), 3: 3-phase wye (smol_motor_dyn.c)
	uint32_t phases;
	// phase sequence: 1 swaps the terminals a and c (2-phase)
	uint32_t seq;
	// shared terminal 0..2, pole pairs
	uint32_t shared;
	uint32_t np;
	// winding resistance including the bridge loss (Ohm), inductance (H), magnet flux linkage (Wb)
	float r;
	float l;
	float psi;
	// electrical offset of the encoder (rev): theta_e = np theta_enc - theta0
	float theta0;
	// encoder INL (counts): inl[0] cos(phi) + inl[1] sin(phi) + inl[2] cos(2 phi) + inl[3] sin(2 phi) + inl[4] cos(4 phi) + inl[5] sin(4 phi), phi = 2 pi raw14 / 16384 (the raw encoder angle, without the INL correction)
	float inl[SMOL_INL_N];
	// angle advance of the frame (encoder delay plus output delay), s
	float t_adv;
	// friction that the measured current shows at constant speed (speed levels): tau_ci + b_i w (N m, N m s)
	float tau_ci;
	float b_i;
	// rotor inertia, kg m^2. j_sd: its sd from the calibration (statistical and the systematic differences of the test, kg m^2), 0: not known (dyn_set j_gcm2)
	float j;
	float j_sd;
	// detent from the spin test: needed torque current (A) det_a[h] sin(4 (h + 1) phi) + det_b[h] cos(4 (h + 1) phi), phi = np theta_m - det_th0 (rad)
	bool det_valid;
	float det_a[2];
	float det_b[2];
	float det_th0;
	// detent harmonic of the spin test (the FOC servo uses 4)
	uint32_t det_h;
	// harmonics 1 and 2 per electrical period of the same torque current (spin test): rip_a[h] sin((h + 1) phi) + rip_b[h] cos((h + 1) phi).
	// The cause is not known: a current sense offset or a real torque ripple (notes/foc-servo.md 4). For the torque, the feedforward is the same.
	float rip_a[2];
	float rip_b[2];
	// detent sub-harmonics of the spin test or the speed levels (only for an even det_h >= 6, else 0): dsub_a[0] sin(det_h / 2 phi) + dsub_b[0] cos(det_h / 2 phi) + dsub_a[1] sin(3 det_h / 2 phi) + dsub_b[1] cos(3 det_h / 2 phi).
	// Board 2 (42BLF01, det_h 6): h 3 69 mA, h 9 25 mA (notes/stage2-lqg-plan.md 1.28).
	float dsub_a[2];
	float dsub_b[2];
} smol_motor_param_t;
