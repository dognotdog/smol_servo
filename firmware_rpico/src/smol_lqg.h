#pragma once

/**
 * Small dense matrix tools for the LQG gain design of the FOC servo (smol_foc.c). Core 0 only (double, flash).
 * Matrices are row-major arrays of double, dimension n <= SMOL_LQG_NMAX.
 * - smol_lqg_zoh(): exact discretization with a zero-order hold (matrix exponential).
 * - smol_lqg_dare(): the discrete algebraic Riccati equation X = A^T X A - A^T X B (R + B^T X B)^-1 B^T X A + Q (structure-preserving doubling).
 * - smol_lqg_lqr(): LQR gain F (u = -F x) from the DARE.
 * - smol_lqg_kalman(): steady-state Kalman gain K (filter form: x+ = x- + K (y - H x-)) from the dual DARE.
 */

#include <stdint.h>

#define SMOL_LQG_NMAX (6)

// Ad = exp(Ac T), Bd = int_0^T exp(Ac s) ds Bc. Ac n x n, Bc n x m (n + m <= SMOL_LQG_NMAX).
void smol_lqg_zoh(int n, int m, const double* ac, const double* bc, double t, double* ad, double* bd);

// X for A n x n, B n x m, Q n x n (symmetric, >= 0), R m x m (symmetric, > 0). Returns the number of doubling steps, or -1 (a size out of range, a singular matrix, an overflow, or no convergence in 64 steps).
int smol_lqg_dare(int n, int m, const double* a, const double* b, const double* q, const double* r, double* x);

// F m x n. Returns the DARE result.
int smol_lqg_lqr(int n, int m, const double* a, const double* b, const double* q, const double* r, double* f);

// K n x p, for A n x n, H p x n, process noise Q n x n, measurement noise R p x p. Returns the DARE result.
int smol_lqg_kalman(int n, int p, const double* a, const double* h, const double* q, const double* r, double* k);
