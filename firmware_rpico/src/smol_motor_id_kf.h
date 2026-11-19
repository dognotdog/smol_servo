#pragma once

/**
 * Incremental estimator for the square-wave test (id_sq): a Kalman filter with the current and the pair parameters as states.
 * sqkf_step: core 1, one call per loop of the test (in the servo loop), in loop order. Each sample is one scalar update: no matrix inverse. sqkf_init, sqkf_result: core 0.
 *
 * Model (one loop step, zero-order hold, the same as notes/motor-id-scripts/bemffit.py mode 1 without the back-EMF):
 *   i[s+1] = a(s) i[s] + b u(s) + c(s)
 *   drive:     a = a_d = exp(-(R + R_dt) dt / L), u = V1 or V2, c = -b V_e
 *   freewheel: a = a_f = exp(-R dt / L),          u = 0,        c = 0
 *   b = (1 - a_d) / (R + R_dt)
 * The part of loop s is ((s - delay) mod 4H) / H: drive V1, freewheel, drive V2, freewheel.
 * Measurements of loop s (y = (X - Y) / 2 of sample j, minus the baseline):
 *   sample 0: y0 = i[s] + o(state)
 *   sample 1: y1 = i[s] + frac1 (i[s+1] - i[s]) + o(state)
 *   o_d in the drive, o_f in the freewheel (the amplifier offset depends on the state).
 * The first `skip` loops of each part give no update (amplifier recovery after the part change).
 *
 * States (scaled to approx. 1, so that float32 is sufficient):
 *   0 i (A), 1 A_d, 2 A_f with a = 1 - kappa A, 3 B with b = beta0 B, 4 C_d (V) with c_d = beta0 C_d, 5 o_d (A), 6 o_f (A).
 * The parameters are constants: only the current has process noise. The filter is an EKF, because a i and the sample-1 term are products of 2 states.
 */

#include <stdbool.h>
#include <stdint.h>

#define SQKF_N (7u)

typedef struct {
	// configuration
	uint32_t half;
	uint32_t period;
	uint32_t delay;
	uint32_t skip;
	float v[2];
	float dt;
	float kappa;
	float beta0;
	float frac1;
	float r;
	float q_i;
	// state
	float x[SQKF_N];
	float P[SQKF_N][SQKF_N];
	bool started;
	uint32_t updates;
	float nis_sum;
	uint32_t cycles;
} sqkf_t;

typedef struct {
	float r, r_dt, l, v_e, o_d, o_f;
	// standard deviations, multiplied by sqrt(max(1, nis))
	float sd_r, sd_r_dt, sd_l, sd_v_e;
	// mean normalized innovation squared (1 if the noise model is correct)
	float nis;
	bool valid;
} sqkf_result_t;

/**
 * half: loops per part. v1, v2: drive voltages (V). dt: loop period (s). delay: output delay (loops). skip: loops after each part change without an update.
 * r: variance of one measurement (A^2). q_i: process noise of the current per loop (A^2).
 * l0, r0: start values of L (H) and R (Ohm). rel_sd0: start standard deviation of the parameters, relative.
 */
void sqkf_init(sqkf_t* f, uint32_t half, float v1, float v2, float dt, uint32_t delay, uint32_t skip, float frac1, float r, float q_i, float l0, float r0, float rel_sd0);

// one loop: the update with the 2 samples of loop seg (0..4H-1), then the prediction to the next loop. Returns true at the end of a cycle (seg = 4H - 1).
bool sqkf_step(sqkf_t* f, uint32_t seg, float y0, float y1);

// the physical parameters and their standard deviations (delta method). valid is false if a parameter is out of its range.
void sqkf_result(const sqkf_t* f, sqkf_result_t* res);
