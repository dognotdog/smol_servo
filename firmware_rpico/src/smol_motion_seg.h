#pragma once

/**
 * Motion segment math (smol_motion_seg.c). Shared by the firmware (core 0), the simulator and the host app (motion_app).
 * No Pico SDK, double precision. Core 1 does not use it.
 *
 * A segment is a polynomial of degree 7 in the normalized time u = t / T, 0 <= u <= 1 (T: the segment duration).
 * Its start state is the end state of the previous segment, its end state comes from the host. The state has 4 values: position, velocity, acceleration, jerk.
 * The polynomial is the unique one of degree 7 with these 8 boundary values (septic Hermite). Thus the position and its first 3 derivatives are continuous at each segment boundary.
 * A segment of lower degree (for example a constant-jerk cubic) with the same boundary values is the same polynomial.
 *
 * Units on the wire and in the state: position nrev (1e-9 revolution), velocity nrev/s, acceleration nrev/s^2, jerk nrev/s^3, time ns.
 */

#include <stdbool.h>
#include <stdint.h>

#define SMOL_MOT_NREV_PER_REV (1000000000.0)

typedef struct {
	int64_t p;  // nrev
	int64_t v;  // nrev/s
	int64_t a;  // nrev/s^2
	int64_t j;  // nrev/s^3
} smol_mot_state_t;

// true if v, a and j are zero (the motion stops at this state)
bool smol_mot_state_at_rest(const smol_mot_state_t* s);

/**
 * Coefficients c[0..7] (nrev) of p(u) = sum c[k] u^k for a segment from s0 to s1 with the duration dur_s (s).
 */
void smol_mot_seg_coef(const smol_mot_state_t* s0, const smol_mot_state_t* s1, double dur_s, double c[8]);

/**
 * The state at the normalized time u (0..1): out[0] position (nrev), out[1] velocity (nrev/s), out[2] acceleration (nrev/s^2), out[3] jerk (nrev/s^3).
 */
void smol_mot_seg_eval(const double c[8], double dur_s, double u, double out[4]);

/**
 * The maximum absolute velocity, acceleration and jerk in the segment, from n + 1 samples (u = 0, 1/n, .., 1). n >= 1.
 * Single precision, for a limit check: in 100000 random segments the peaks agree with a double evaluation to 9e-5 (relative).
 * max[0] velocity, max[1] acceleration, max[2] jerk (nrev/s^k).
 */
void smol_mot_seg_peaks(const double c[8], double dur_s, uint32_t n, double max[3]);
