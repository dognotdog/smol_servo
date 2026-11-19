#include "smol_motor_id_kf.h"

#include <math.h>
#include <string.h>

#include "pico.h"

/**
 * Incremental estimator for the square-wave test. See smol_motor_id_kf.h.
 *
 * Scalar update: h = H P (a row), s = h H^T + r, K = h^T / s, x += K (y - pred), P -= h^T h / s.
 * With the optimal K, the Joseph form (I - K H) P (I - K H)^T + K r K^T expands to the same expression. The code computes the upper triangle and copies it, thus P stays symmetric. A floor on the diagonal keeps it positive.
 * Prediction: the Jacobian F is the identity except row 0 (the current). Thus only row and column 0 of P change: w = P F0^T, P00 = F0 w + q_i, P0j = w_j.
 * sqkf_step runs on core 1 in the servo loop: RAM only, float only (double is software emulation), no libm, no memset or memcpy. sqkf_init and sqkf_result run on core 0.
 */

#define SQKF_I 0
#define SQKF_AD 1
#define SQKF_AF 2
#define SQKF_B 3
#define SQKF_CD 4
#define SQKF_OD 5
#define SQKF_OF 6

#define SQKF_P_FLOOR (1e-12f)

void sqkf_init(sqkf_t* f, uint32_t half, float v1, float v2, float dt, uint32_t delay, uint32_t skip, float frac1, float r, float q_i, float l0, float r0, float rel_sd0) {
	memset(f, 0, sizeof(*f));
	f->half = half;
	f->period = 4u * half;
	f->delay = delay % f->period;
	f->skip = skip;
	f->v[0] = v1;
	f->v[1] = v2;
	f->dt = dt;
	f->frac1 = frac1;
	f->r = r;
	f->q_i = q_i;
	// scales: 1 - a = kappa A and b = beta0 B. With the start values, A_d = A_f = B = 1.
	f->kappa = r0 * dt / l0;
	f->beta0 = (1.0f - expf(-f->kappa)) / r0;
	f->x[SQKF_I] = 0.0f;
	f->x[SQKF_AD] = 1.0f;
	f->x[SQKF_AF] = 1.0f;
	f->x[SQKF_B] = 1.0f;
	f->x[SQKF_CD] = 0.0f;
	f->x[SQKF_OD] = 0.0f;
	f->x[SQKF_OF] = 0.0f;
	const float sd_i = 0.05f;   // A, until the first sample
	const float sd_c = 0.5f;    // V, constant voltage error of the drive
	const float sd_o = 0.05f;   // A, offsets
	f->P[SQKF_I][SQKF_I] = sd_i * sd_i;
	f->P[SQKF_AD][SQKF_AD] = rel_sd0 * rel_sd0;
	f->P[SQKF_AF][SQKF_AF] = rel_sd0 * rel_sd0;
	f->P[SQKF_B][SQKF_B] = rel_sd0 * rel_sd0;
	f->P[SQKF_CD][SQKF_CD] = sd_c * sd_c;
	f->P[SQKF_OD][SQKF_OD] = sd_o * sd_o;
	f->P[SQKF_OF][SQKF_OF] = sd_o * sd_o;
}

static void __not_in_flash_func(_update)(sqkf_t* f, const float H[SQKF_N], float innov) {
	float h[SQKF_N];
	for (uint32_t j = 0; j < SQKF_N; ++j) {
		float acc = 0.0f;
		for (uint32_t k = 0; k < SQKF_N; ++k)
			acc += H[k] * f->P[k][j];
		h[j] = acc;
	}
	float s = f->r;
	for (uint32_t j = 0; j < SQKF_N; ++j)
		s += h[j] * H[j];
	if (!(s > 0.0f))
		return;
	const float inv_s = 1.0f / s;
	for (uint32_t j = 0; j < SQKF_N; ++j)
		f->x[j] += h[j] * inv_s * innov;
	for (uint32_t j = 0; j < SQKF_N; ++j) {
		for (uint32_t k = j; k < SQKF_N; ++k) {
			float p = f->P[j][k] - h[j] * h[k] * inv_s;
			if ((j == k) && (p < SQKF_P_FLOOR))
				p = SQKF_P_FLOOR;
			f->P[j][k] = p;
			f->P[k][j] = p;
		}
	}
	f->updates += 1;
	f->nis_sum += innov * innov * inv_s;
}

bool __not_in_flash_func(sqkf_step)(sqkf_t* f, uint32_t seg, float y0, float y1) {
	const uint32_t t = (seg + f->period - f->delay) % f->period;
	const uint32_t part = t / f->half;
	const bool drive = ((part & 1u) == 0u);
	const uint32_t lv = part / 2u;
	const bool use = (t % f->half) >= f->skip;
	const uint32_t io = drive ? SQKF_OD : SQKF_OF;
	const float u = drive ? f->v[lv] : 0.0f;
	const float kappa = f->kappa;
	const float beta0 = f->beta0;
	const float fr = f->frac1;

	if (!f->started) {
		f->x[SQKF_I] = 0.5f * (y0 + y1);
		f->started = true;
	}

	if (use) {
		// sample 0
		float H[SQKF_N] = {1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
		H[io] = 1.0f;
		_update(f, H, y0 - (f->x[SQKF_I] + f->x[io]));
		// sample 1, frac1 loops later: linear interpolation to the predicted next current
		const float i = f->x[SQKF_I];
		const float a = 1.0f - kappa * (drive ? f->x[SQKF_AD] : f->x[SQKF_AF]);
		const float c = drive ? beta0 * f->x[SQKF_CD] : 0.0f;
		const float i_next = a * i + beta0 * f->x[SQKF_B] * u + c;
		H[SQKF_I] = 1.0f - fr + fr * a;
		H[SQKF_AD] = 0.0f;
		H[SQKF_AF] = 0.0f;
		H[SQKF_B] = 0.0f;
		H[SQKF_CD] = 0.0f;
		H[SQKF_OD] = 0.0f;
		H[SQKF_OF] = 0.0f;
		if (drive) {
			H[SQKF_AD] = -fr * kappa * i;
			H[SQKF_B] = fr * beta0 * u;
			H[SQKF_CD] = fr * beta0;
		}
		else {
			H[SQKF_AF] = -fr * kappa * i;
		}
		H[io] = 1.0f;
		_update(f, H, y1 - (i + fr * (i_next - i) + f->x[io]));
	}

	// prediction to the next loop
	{
		const float i = f->x[SQKF_I];
		const float a = 1.0f - kappa * (drive ? f->x[SQKF_AD] : f->x[SQKF_AF]);
		const float c = drive ? beta0 * f->x[SQKF_CD] : 0.0f;
		float F0[SQKF_N] = {a, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
		if (drive) {
			F0[SQKF_AD] = -kappa * i;
			F0[SQKF_B] = beta0 * u;
			F0[SQKF_CD] = beta0;
		}
		else {
			F0[SQKF_AF] = -kappa * i;
		}
		float w[SQKF_N];
		for (uint32_t j = 0; j < SQKF_N; ++j) {
			float acc = 0.0f;
			for (uint32_t k = 0; k < SQKF_N; ++k)
				acc += f->P[j][k] * F0[k];
			w[j] = acc;
		}
		float p00 = f->q_i;
		for (uint32_t k = 0; k < SQKF_N; ++k)
			p00 += F0[k] * w[k];
		f->P[0][0] = (p00 > SQKF_P_FLOOR) ? p00 : SQKF_P_FLOOR;
		for (uint32_t j = 1; j < SQKF_N; ++j) {
			f->P[0][j] = w[j];
			f->P[j][0] = w[j];
		}
		f->x[SQKF_I] = a * i + beta0 * f->x[SQKF_B] * u + c;
	}

	if (seg == f->period - 1u) {
		f->cycles += 1;
		return true;
	}
	return false;
}

// physical parameters from the states 1..4: out = {R, R_dt, L, V_e}. Returns false if the values are not physical.
static bool _phys(const sqkf_t* f, const double p[4], double out[4]) {
	const double x1 = (double)f->kappa * p[0];
	const double x2 = (double)f->kappa * p[1];
	const double b = (double)f->beta0 * p[2];
	if (!((x1 > 0.0) && (x1 < 1.0) && (x2 > 0.0) && (x2 < 1.0) && (b > 0.0)))
		return false;
	const double r_x = x1 / b;
	const double l = -r_x * (double)f->dt / log(1.0 - x1);
	const double r = -l * log(1.0 - x2) / (double)f->dt;
	out[0] = r;
	out[1] = r_x - r;
	out[2] = l;
	out[3] = -p[3] / p[2];
	return true;
}

void sqkf_result(const sqkf_t* f, sqkf_result_t* res) {
	memset(res, 0, sizeof(*res));
	double p[4] = {f->x[SQKF_AD], f->x[SQKF_AF], f->x[SQKF_B], f->x[SQKF_CD]};
	double v[4];
	if (!_phys(f, p, v))
		return;
	// gradient of each output by central differences, then var = g P g^T on the block of states 1..4
	double g[4][4];
	for (uint32_t k = 0; k < 4; ++k) {
		double step = 1e-4 * (fabs(p[k]) > 1e-3 ? fabs(p[k]) : 1e-3);
		double pp[4], pm[4], vp[4], vm[4];
		memcpy(pp, p, sizeof(pp));
		memcpy(pm, p, sizeof(pm));
		pp[k] += step;
		pm[k] -= step;
		if (!_phys(f, pp, vp) || !_phys(f, pm, vm))
			return;
		for (uint32_t o = 0; o < 4; ++o)
			g[o][k] = (vp[o] - vm[o]) / (2.0 * step);
	}
	const double nis = (f->updates > 0) ? (double)f->nis_sum / (double)f->updates : 0.0;
	const double scale = (nis > 1.0) ? nis : 1.0;
	double sd[4];
	for (uint32_t o = 0; o < 4; ++o) {
		double var = 0.0;
		for (uint32_t j = 0; j < 4; ++j)
			for (uint32_t k = 0; k < 4; ++k)
				var += g[o][j] * (double)f->P[1u + j][1u + k] * g[o][k];
		sd[o] = sqrt((var > 0.0 ? var : 0.0) * scale);
	}
	res->r = (float)v[0];
	res->r_dt = (float)v[1];
	res->l = (float)v[2];
	res->v_e = (float)v[3];
	res->o_d = f->x[SQKF_OD];
	res->o_f = f->x[SQKF_OF];
	res->sd_r = (float)sd[0];
	res->sd_r_dt = (float)sd[1];
	res->sd_l = (float)sd[2];
	res->sd_v_e = (float)sd[3];
	res->nis = (float)nis;
	res->valid = true;
}
