#include "smol_isense_sel.h"

/**
 * Current sample selection, see smol_isense_sel.h. Core 1 code: RAM only, float only, no libm (tools/check_core1_ram.py).
 */

void smol_isense_rip_init(smol_isense_rip_t* m, bool on, bool three, uint32_t ta, uint32_t tb, uint32_t tc, float vbus, float l, float edge_ns) {
	float M[SMOL_SERVO_PHASES][SMOL_SERVO_PHASES] = {{0}};
	if (three) {
		for (uint32_t p = 0; p < SMOL_SERVO_PHASES; ++p)
			for (uint32_t q = 0; q < SMOL_SERVO_PHASES; ++q)
				M[p][q] = ((p == q) ? 1.0f : 0.0f) - 1.0f / 3.0f;
	}
	else {
		M[ta][ta] = 1.0f; M[ta][tb] = -1.0f;
		M[tc][tc] = 1.0f; M[tc][tb] = -1.0f;
		M[tb][ta] = -1.0f; M[tb][tc] = -1.0f; M[tb][tb] = 2.0f;
	}
	const float clk_hz = (float)SMOL_SERVO_BRIDGE_PWM_PERIOD_CLOCKS * (float)SMOL_SERVO_BRIDGE_PWM_FREQ_HZ;
	const float k = (on && (l > 0.0f) && (vbus > 0.0f)) ? vbus / (l * clk_hz) : 0.0f;
	m->on = (k > 0.0f);
	m->dt = (float)SMOL_SERVO_ADC_HOLD_DELAY_COUNT - (float)SMOL_ISENSE_HOLD_EARLY_CLOCKS - edge_ns * 1e-9f * clk_hz;
	for (uint32_t p = 0; p < SMOL_SERVO_PHASES; ++p)
		for (uint32_t q = 0; q < SMOL_SERVO_PHASES; ++q)
			m->g[p][q] = k * M[p][q];
}

/**
 * Ripple of each sample: r[p][j] = sum_q g[p][q] d(cc[p][q], j). d: the clocks that terminal q is high in the interval before sample j, minus its duty times the interval dt:
 * sample 0 (j 0): high from -cc to +cc around counter 0, the interval ends at dt after counter 0: h = min(cc, dt).
 * sample 1 (j 1): high after 2 CC_FULL - cc, in the interval from TOP (CC_FULL) to TOP + dt: h = clamp(cc - (CC_FULL - dt), 0, dt).
 * Straight-line code (min, max, select): the same work in each call. A terminal with a cc of SMOL_ISENSE_CC_OFF in its period has no ripple (r 0).
 */
void __not_in_flash_func(smol_isense_ripple)(const smol_isense_sel_t* sel, const smol_isense_rip_t* m, float r[SMOL_SERVO_PHASES][2]) {
	const float dt = m->dt;
	const float c1 = (float)SMOL_ISENSE_CC_FULL - dt;
#pragma GCC unroll 3
	for (uint32_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
		const uint16_t* cc = sel->cc[p];
		const bool off = !m->on || (cc[0] == SMOL_ISENSE_CC_OFF) || (cc[1] == SMOL_ISENSE_CC_OFF) || (cc[2] == SMOL_ISENSE_CC_OFF);
		float x0 = 0.0f, x1 = 0.0f;
#pragma GCC unroll 3
		for (uint32_t q = 0; q < SMOL_SERVO_PHASES; ++q) {
			const float c = (float)cc[q];
			const float h0 = __builtin_fminf(c, dt);
			const float h1 = __builtin_fminf(__builtin_fmaxf(c - c1, 0.0f), dt);
			// d = h - dt c / CC_FULL in one expression (the same rounding as the calibration code before, with a fused multiply-subtract)
			const float d0 = h0 - dt * c * (1.0f / (float)SMOL_ISENSE_CC_FULL);
			const float d1 = h1 - dt * c * (1.0f / (float)SMOL_ISENSE_CC_FULL);
			x0 += m->g[p][q] * d0;
			x1 += m->g[p][q] * d1;
		}
		r[p][0] = off ? 0.0f : x0;
		r[p][1] = off ? 0.0f : x1;
	}
}

// the two other terminals of terminal p (no division)
_Static_assert(SMOL_SERVO_PHASES == 3, "smol_isense_currents: 3 terminals");
static const uint8_t __not_in_flash("isense") _other1[SMOL_SERVO_PHASES] = {1, 2, 0};
static const uint8_t __not_in_flash("isense") _other2[SMOL_SERVO_PHASES] = {2, 0, 1};

// the same work in each call (selects, no data-dependent branch): the sample choice and the sum-to-zero value of each terminal
uint32_t __not_in_flash_func(smol_isense_currents)(const float amps[SMOL_SERVO_PHASES][2], const float base[SMOL_SERVO_PHASES][2], const smol_isense_sel_t* sel, const smol_isense_rip_t* rip, float a[SMOL_SERVO_PHASES], float dt[SMOL_SERVO_PHASES]) {
	float r[SMOL_SERVO_PHASES][2];
	if (rip)
		smol_isense_ripple(sel, rip, r);
	uint32_t none = 0u;
	float x[SMOL_SERVO_PHASES], t[SMOL_SERVO_PHASES];
	for (uint32_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
		const uint8_t ok = sel->ok[p];
		const float s0 = amps[p][0] - (base ? base[p][0] : 0.0f) - (rip ? r[p][0] : 0.0f);
		const float s1 = amps[p][1] - (base ? base[p][1] : 0.0f) - (rip ? r[p][1] : 0.0f);
		const bool both = (ok == SMOL_ISENSE_BOTH), o0 = (ok == SMOL_ISENSE_S0), o1 = (ok == SMOL_ISENSE_S1);
		x[p] = both ? 0.5f * (s0 + s1) : (o0 ? s0 : (o1 ? s1 : 0.0f));
		t[p] = o0 ? -SMOL_ISENSE_SAMPLE_DT_S : (o1 ? SMOL_ISENSE_SAMPLE_DT_S : 0.0f);
		none |= (both || o0 || o1) ? 0u : (1u << p);
	}
	// one terminal without a valid sample: the sum of the 3 terminal currents is zero. 2 or 3 terminals without a valid sample: a[p] and dt[p] keep the value of the last call.
	for (uint32_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
		const bool use = (none == (1u << p));
		const bool valid = !(none & (1u << p));
		const float z = -(x[_other1[p]] + x[_other2[p]]);
		a[p] = use ? z : (valid ? x[p] : a[p]);
		if (dt)
			dt[p] = use ? 0.0f : (valid ? t[p] : dt[p]);
	}
	return none;
}

void __not_in_flash_func(smol_isense_skew)(const float ske[4], const float ep[SMOL_SERVO_PHASES][4], const float dt[SMOL_SERVO_PHASES], float out[4]) {
	for (uint32_t i = 0; i < 4u; ++i) {
		float e = ske[i];
		for (uint32_t p = 0; p < SMOL_SERVO_PHASES; ++p)
			e += dt[p] * ep[p][i];
		out[i] = e;
	}
}
