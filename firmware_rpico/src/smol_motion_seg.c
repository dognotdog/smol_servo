#include "smol_motion_seg.h"

#include <math.h>

bool smol_mot_state_at_rest(const smol_mot_state_t* s) {
	return (s->v == 0) && (s->a == 0) && (s->j == 0);
}

/**
 * Septic Hermite: the first 4 coefficients are the Taylor terms of the start state (derivatives in u: x T^k).
 * The last 4 solve the end conditions sum c_k = P1, sum k c_k = V1, sum k (k-1) c_k = A1, sum k (k-1) (k-2) c_k = J1
 * with the residuals r0..r3 of the first 4 terms. The inverse of the 4 x 4 matrix (rows [1 1 1 1], [4 5 6 7], [12 20 30 42], [24 60 120 210]) is constant.
 */
void smol_mot_seg_coef(const smol_mot_state_t* s0, const smol_mot_state_t* s1, double dur_s, double c[8]) {
	const double t = dur_s, t2 = t * t, t3 = t2 * t;
	c[0] = (double)s0->p;
	c[1] = (double)s0->v * t;
	c[2] = 0.5 * (double)s0->a * t2;
	c[3] = (1.0 / 6.0) * (double)s0->j * t3;
	// the displacement as the difference of the integers: no loss for large positions
	const double r0 = (double)(s1->p - s0->p) - (c[1] + c[2] + c[3]);
	const double r1 = (double)s1->v * t - (c[1] + 2.0 * c[2] + 3.0 * c[3]);
	const double r2 = (double)s1->a * t2 - (2.0 * c[2] + 6.0 * c[3]);
	const double r3 = (double)s1->j * t3 - 6.0 * c[3];
	c[4] = 35.0 * r0 - 15.0 * r1 + 2.5 * r2 - (1.0 / 6.0) * r3;
	c[5] = -84.0 * r0 + 39.0 * r1 - 7.0 * r2 + 0.5 * r3;
	c[6] = 70.0 * r0 - 34.0 * r1 + 6.5 * r2 - 0.5 * r3;
	c[7] = -20.0 * r0 + 10.0 * r1 - 2.0 * r2 + (1.0 / 6.0) * r3;
}

void smol_mot_seg_eval(const double c[8], double dur_s, double u, double out[4]) {
	double p = c[7], d1 = 7.0 * c[7], d2 = 42.0 * c[7], d3 = 210.0 * c[7];
	for (int k = 6; k >= 0; --k) {
		p = p * u + c[k];
		if (k >= 1)
			d1 = d1 * u + (double)k * c[k];
		if (k >= 2)
			d2 = d2 * u + (double)(k * (k - 1)) * c[k];
		if (k >= 3)
			d3 = d3 * u + (double)(k * (k - 1) * (k - 2)) * c[k];
	}
	const double it = 1.0 / dur_s;
	out[0] = p;
	out[1] = d1 * it;
	out[2] = d2 * it * it;
	out[3] = d3 * it * it * it;
}

void smol_mot_seg_peaks(const double c[8], double dur_s, uint32_t n, double max[3]) {
	// single precision: the hardware FPU of the RP2350 (core 0 push check). The double version took approx. 1.3 ms per segment.
	// Derivative coefficients on u, scaled by 1 / T^k: velocity, acceleration and jerk in units per second^k.
	const double it = 1.0 / dur_s;
	float d1[7], d2[6], d3[5];
	for (int k = 1; k <= 7; ++k)
		d1[k - 1] = (float)((double)k * c[k] * it);
	for (int k = 2; k <= 7; ++k)
		d2[k - 2] = (float)((double)(k * (k - 1)) * c[k] * it * it);
	for (int k = 3; k <= 7; ++k)
		d3[k - 3] = (float)((double)(k * (k - 1) * (k - 2)) * c[k] * it * it * it);
	if (n < 1u)
		n = 1u;
	const float du = 1.0f / (float)n;
	float m1 = 0.0f, m2 = 0.0f, m3 = 0.0f;
	for (uint32_t i = 0; i <= n; ++i) {
		const float u = (float)i * du;
		float v = d1[6], a = d2[5], j = d3[4];
		for (int k = 5; k >= 0; --k)
			v = v * u + d1[k];
		for (int k = 4; k >= 0; --k)
			a = a * u + d2[k];
		for (int k = 3; k >= 0; --k)
			j = j * u + d3[k];
		v = fabsf(v);
		a = fabsf(a);
		j = fabsf(j);
		if (v > m1)
			m1 = v;
		if (a > m2)
			m2 = a;
		if (j > m3)
			m3 = j;
	}
	max[0] = (double)m1;
	max[1] = (double)m2;
	max[2] = (double)m3;
}
