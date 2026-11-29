#include "smol_isense_sel.h"

/**
 * Current sample selection, see smol_isense_sel.h. Core 1 code: RAM only, float only, no libm (tools/check_core1_ram.py).
 */

static inline float _absf(float x) {
	return (x < 0.0f) ? -x : x;
}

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

// clocks that a terminal with this cc is high, minus its duty times the interval, from the middle of the high time to sample 0 (j 0) or from the middle of the low time to sample 1 (j 1)
static inline float _rip_d(uint32_t cc, uint32_t j, float dt) {
	const float c = (float)cc;
	float h;
	if (j == 0u)
		h = (c < dt) ? c : dt;
	else {
		// high after 2 CC_FULL - cc: in the interval from TOP (CC_FULL) to TOP + dt
		h = c - ((float)SMOL_ISENSE_CC_FULL - dt);
		h = (h < 0.0f) ? 0.0f : ((h > dt) ? dt : h);
	}
	return h - dt * c * (1.0f / (float)SMOL_ISENSE_CC_FULL);
}

void __not_in_flash_func(smol_isense_ripple)(const smol_isense_sel_t* sel, const smol_isense_rip_t* m, float r[SMOL_SERVO_PHASES][2]) {
	for (uint32_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
		r[p][0] = r[p][1] = 0.0f;
		if (!m->on)
			continue;
		bool off = false;
		for (uint32_t q = 0; q < SMOL_SERVO_PHASES; ++q)
			off = off || (sel->cc[p][q] == SMOL_ISENSE_CC_OFF);
		if (off)
			continue;
		for (uint32_t j = 0; j < 2u; ++j) {
			float x = 0.0f;
			for (uint32_t q = 0; q < SMOL_SERVO_PHASES; ++q)
				x += m->g[p][q] * _rip_d(sel->cc[p][q], j, m->dt);
			r[p][j] = x;
		}
	}
}

uint32_t __not_in_flash_func(smol_isense_currents)(const float amps[SMOL_SERVO_PHASES][2], const float base[SMOL_SERVO_PHASES][2], const smol_isense_sel_t* sel, const smol_isense_rip_t* rip, float a[SMOL_SERVO_PHASES], float dt[SMOL_SERVO_PHASES]) {
	float r[SMOL_SERVO_PHASES][2];
	if (rip)
		smol_isense_ripple(sel, rip, r);
	uint32_t none = 0u;
	for (uint32_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
		const uint8_t ok = sel->ok[p];
		const float s0 = amps[p][0] - (base ? base[p][0] : 0.0f) - (rip ? r[p][0] : 0.0f);
		const float s1 = amps[p][1] - (base ? base[p][1] : 0.0f) - (rip ? r[p][1] : 0.0f);
		float t = 0.0f;
		if (ok == SMOL_ISENSE_BOTH)
			a[p] = 0.5f * (s0 + s1);
		else if (ok == SMOL_ISENSE_S0) {
			a[p] = s0;
			t = -SMOL_ISENSE_SAMPLE_DT_S;
		}
		else if (ok == SMOL_ISENSE_S1) {
			a[p] = s1;
			t = SMOL_ISENSE_SAMPLE_DT_S;
		}
		else {
			none |= 1u << p;
			continue;
		}
		if (dt)
			dt[p] = t;
	}
	// one terminal without a valid sample: the sum of the 3 terminal currents is zero
	for (uint32_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
		if (none == (1u << p)) {
			const uint32_t q = (p + 1u) % SMOL_SERVO_PHASES;
			const uint32_t r = (p + 2u) % SMOL_SERVO_PHASES;
			a[p] = -(a[q] + a[r]);
			if (dt)
				dt[p] = 0.0f;
		}
	}
	return none;
}

float __not_in_flash_func(smol_isense_check_a)(const float s[2], const float base[2], uint8_t ok) {
	const float a0 = _absf(s[0] - (base ? base[0] : 0.0f));
	const float a1 = _absf(s[1] - (base ? base[1] : 0.0f));
	if (ok == SMOL_ISENSE_BOTH)
		return (a0 < a1) ? a0 : a1;
	if (ok == SMOL_ISENSE_S0)
		return a0;
	if (ok == SMOL_ISENSE_S1)
		return a1;
	// no valid sample (a large cc step): the check before the selection, the smaller magnitude, so that the limit check never skips a terminal
	return (a0 < a1) ? a0 : a1;
}

void __not_in_flash_func(smol_isense_skew)(const float ske[4], const float ep[SMOL_SERVO_PHASES][4], const float dt[SMOL_SERVO_PHASES], float out[4]) {
	for (uint32_t i = 0; i < 4u; ++i) {
		float e = ske[i];
		for (uint32_t p = 0; p < SMOL_SERVO_PHASES; ++p)
			e += dt[p] * ep[p][i];
		out[i] = e;
	}
}
