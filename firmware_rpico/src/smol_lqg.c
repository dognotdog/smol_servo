#include "smol_lqg.h"

#include <math.h>

/**
 * Core 0 only. See smol_lqg.h.
 * DARE with the structure-preserving doubling algorithm (SDA, Chu, Fan, Lin, Wang, Int. J. Control 2004): X = A^T X (I + G X)^-1 A + Q with G = B R^-1 B^T.
 *   A_k+1 = A_k (I + G_k H_k)^-1 A_k
 *   G_k+1 = G_k + A_k (I + G_k H_k)^-1 G_k A_k^T
 *   H_k+1 = H_k + A_k^T H_k (I + G_k H_k)^-1 A_k,  H_0 = Q, H_k -> X
 * Each step doubles the horizon: k steps cover 2^k loops. Thus A near I (slow poles at 20 kHz) needs no long iteration in software double. The servo gains need 10..15 steps (notes/foc-servo.md 6.2).
 * The work matrices are static: the core 0 stack (4 KB) is too small for them. Not reentrant (core 0 only).
 */

#define N SMOL_LQG_NMAX
#define SDA_STEPS_MAX (64)

static void _mul(int r, int k, int c, const double* a, const double* b, double* o) {
	for (int i = 0; i < r; ++i) {
		for (int j = 0; j < c; ++j) {
			double s = 0.0;
			for (int l = 0; l < k; ++l)
				s += a[i * k + l] * b[l * c + j];
			o[i * c + j] = s;
		}
	}
}

static void _tr(int r, int c, const double* a, double* o) {
	for (int i = 0; i < r; ++i)
		for (int j = 0; j < c; ++j)
			o[j * r + i] = a[i * c + j];
}

static void _cpy(int n, const double* a, double* o) {
	for (int i = 0; i < n; ++i)
		o[i] = a[i];
}

static void _eye(int n, double* o) {
	for (int i = 0; i < n * n; ++i)
		o[i] = 0.0;
	for (int i = 0; i < n; ++i)
		o[i * n + i] = 1.0;
}

static void _sym(int n, double* a) {
	for (int i = 0; i < n; ++i) {
		for (int j = i + 1; j < n; ++j) {
			const double s = 0.5 * (a[i * n + j] + a[j * n + i]);
			a[i * n + j] = s;
			a[j * n + i] = s;
		}
	}
}

// Gauss-Jordan with partial pivoting. Returns -1 if singular.
static int _inv(int n, const double* a, double* o) {
	static double w[N * N];
	_cpy(n * n, a, w);
	_eye(n, o);
	for (int c = 0; c < n; ++c) {
		int p = c;
		for (int r = c + 1; r < n; ++r)
			if (fabs(w[r * n + c]) > fabs(w[p * n + c]))
				p = r;
		const double pv = w[p * n + c];
		if (!(fabs(pv) > 1e-300))
			return -1;
		if (p != c) {
			for (int j = 0; j < n; ++j) {
				double t = w[c * n + j];
				w[c * n + j] = w[p * n + j];
				w[p * n + j] = t;
				t = o[c * n + j];
				o[c * n + j] = o[p * n + j];
				o[p * n + j] = t;
			}
		}
		const double s = 1.0 / pv;
		for (int j = 0; j < n; ++j) {
			w[c * n + j] *= s;
			o[c * n + j] *= s;
		}
		for (int r = 0; r < n; ++r) {
			if (r == c)
				continue;
			const double f = w[r * n + c];
			if (f == 0.0)
				continue;
			for (int j = 0; j < n; ++j) {
				w[r * n + j] -= f * w[c * n + j];
				o[r * n + j] -= f * o[c * n + j];
			}
		}
	}
	return 0;
}

// the largest absolute element (not the matrix 1-norm), for the convergence test
static double _norm1(int r, int c, const double* a) {
	double m = 0.0;
	for (int i = 0; i < r * c; ++i)
		m = fmax(m, fabs(a[i]));
	return m;
}

void smol_lqg_zoh(int n, int m, const double* ac, const double* bc, double t, double* ad, double* bd) {
	const int s = n + m;
	static double x[N * N], e[N * N], term[N * N], tmp[N * N];
	for (int i = 0; i < s * s; ++i)
		x[i] = 0.0;
	for (int i = 0; i < n; ++i) {
		for (int j = 0; j < n; ++j)
			x[i * s + j] = ac[i * n + j] * t;
		for (int j = 0; j < m; ++j)
			x[i * s + n + j] = bc[i * m + j] * t;
	}
	// scaling and squaring: scale by 2^-sq until the largest absolute row sum is not more than 0.5, Taylor to order 14, then square sq times
	double rs = 0.0;
	for (int i = 0; i < s; ++i) {
		double r = 0.0;
		for (int j = 0; j < s; ++j)
			r += fabs(x[i * s + j]);
		rs = fmax(rs, r);
	}
	int sq = 0;
	while ((rs > 0.5) && (sq < 40)) {
		rs *= 0.5;
		sq += 1;
	}
	const double sc = ldexp(1.0, -sq);
	for (int i = 0; i < s * s; ++i)
		x[i] *= sc;
	_eye(s, e);
	_eye(s, term);
	for (int k = 1; k <= 14; ++k) {
		_mul(s, s, s, term, x, tmp);
		for (int i = 0; i < s * s; ++i) {
			term[i] = tmp[i] / (double)k;
			e[i] += term[i];
		}
	}
	for (int k = 0; k < sq; ++k) {
		_mul(s, s, s, e, e, tmp);
		_cpy(s * s, tmp, e);
	}
	for (int i = 0; i < n; ++i) {
		for (int j = 0; j < n; ++j)
			ad[i * n + j] = e[i * s + j];
		for (int j = 0; j < m; ++j)
			bd[i * m + j] = e[i * s + n + j];
	}
}

int smol_lqg_dare(int n, int m, const double* a, const double* b, const double* q, const double* r, double* x) {
	if ((n < 1) || (n > N) || (m < 1) || (m > N))
		return -1;
	static double ak[N * N], gk[N * N], hk[N * N];
	static double ri[N * N], bt[N * N], t1[N * N], t2[N * N], w[N * N], wi[N * N], at[N * N];
	static double h1[N * N], g1[N * N], a1[N * N];
	if (_inv(m, r, ri) != 0)
		return -1;
	_cpy(n * n, a, ak);
	_tr(n, m, b, bt);
	_mul(n, m, m, b, ri, t1);
	_mul(n, m, n, t1, bt, gk);
	_sym(n, gk);
	_cpy(n * n, q, hk);
	for (int step = 1; step <= SDA_STEPS_MAX; ++step) {
		// W = I + G H
		_mul(n, n, n, gk, hk, w);
		for (int i = 0; i < n; ++i)
			w[i * n + i] += 1.0;
		if (_inv(n, w, wi) != 0)
			return -1;
		_tr(n, n, ak, at);
		// H1 = H + A^T H W^-1 A
		_mul(n, n, n, wi, ak, t1);
		_mul(n, n, n, hk, t1, t2);
		_mul(n, n, n, at, t2, h1);
		for (int i = 0; i < n * n; ++i)
			h1[i] += hk[i];
		// A1 = A W^-1 A
		_mul(n, n, n, ak, t1, a1);
		// G1 = G + A W^-1 G A^T
		_mul(n, n, n, wi, gk, t1);
		_mul(n, n, n, t1, at, t2);
		_mul(n, n, n, ak, t2, g1);
		for (int i = 0; i < n * n; ++i)
			g1[i] += gk[i];
		_sym(n, h1);
		_sym(n, g1);
		double d = 0.0;
		for (int i = 0; i < n * n; ++i)
			d = fmax(d, fabs(h1[i] - hk[i]));
		const double hn = _norm1(n, n, h1);
		_cpy(n * n, h1, hk);
		_cpy(n * n, g1, gk);
		_cpy(n * n, a1, ak);
		if (!(hn < 1e300) || (hn != hn))
			return -1;
		if (d <= 1e-13 * hn) {
			_cpy(n * n, hk, x);
			return step;
		}
	}
	return -1;
}

int smol_lqg_lqr(int n, int m, const double* a, const double* b, const double* q, const double* r, double* f) {
	static double x[N * N], bt[N * N], t1[N * N], t2[N * N], s[N * N], si[N * N];
	const int rc = smol_lqg_dare(n, m, a, b, q, r, x);
	if (rc < 0)
		return rc;
	_tr(n, m, b, bt);
	// S = R + B^T X B, F = S^-1 B^T X A
	_mul(m, n, n, bt, x, t1);
	_mul(m, n, m, t1, b, s);
	for (int i = 0; i < m * m; ++i)
		s[i] += r[i];
	if (_inv(m, s, si) != 0)
		return -1;
	_mul(m, n, n, t1, a, t2);
	_mul(m, m, n, si, t2, f);
	return rc;
}

int smol_lqg_kalman(int n, int p, const double* a, const double* h, const double* q, const double* r, double* k) {
	static double at[N * N], ht[N * N], x[N * N], t1[N * N], s[N * N], si[N * N];
	_tr(n, n, a, at);
	_tr(p, n, h, ht);
	// a priori covariance: dual DARE with A^T, H^T
	const int rc = smol_lqg_dare(n, p, at, ht, q, r, x);
	if (rc < 0)
		return rc;
	// K = X H^T (H X H^T + R)^-1
	_mul(n, n, p, x, ht, t1);
	_mul(p, n, p, h, t1, s);
	for (int i = 0; i < p * p; ++i)
		s[i] += r[i];
	if (_inv(p, s, si) != 0)
		return -1;
	_mul(n, p, p, t1, si, k);
	return rc;
}
