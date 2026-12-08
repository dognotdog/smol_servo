#include "smol_mag_period.h"

#include "smol_servo.h"
#include "smol_servo_parameters.h"
#include "pico_debug.h"

#include "hardware/sync.h"
#include "pico.h"

#include <inttypes.h>
#include <stdlib.h>
#include <string.h>

/**
 * Data: 2 reads per loop, read k = 2 m + i (m: loop, i: values[i]). Read time t_k = m P + i d (ns, relative): P the loop period,
 * d = ages[0] - ages[1] (25 us). Bit k of _chg: read k differs from read k - 1. Bit k of _ok: both reads are valid.
 * A change at k needs a sample in (t_{k-1}, t_k]. For a period T, the sample phase is u_0 mod T: each change gives an interval of phases.
 * The coverage of the phase bins (width MP_BIN_NS) gives the most changes that one phase explains. Exceptions: the changes that no sample explains.
 * Search: the window starts at MP_W0_LOOPS loops with T from MP_T_LO_NS to MP_T_HI_NS in MP_STEP0_NS steps. At each level, the T values with the
 * fewest exceptions give the next range (plus 4 steps on each side), the window is 4 times longer and the step 4 times smaller (at least 1 ns).
 * The range 70..130 us does not contain T / 2 or 2 T of a period of 90 us (T / 2 also explains all changes, with more samples without a change).
 */
#define MP_MAX_LOOPS (16384u)
#define MP_MAX_READS (2u * MP_MAX_LOOPS)
#define MP_DEF_LOOPS (16384u)
#define MP_MIN_LOOPS (512u)
#define MP_T_LO_NS (70000u)
#define MP_T_HI_NS (130000u)
#define MP_STEP0_NS (50u)
#define MP_W0_LOOPS (128u)
#define MP_BIN_NS (100u)
#define MP_MAX_BINS (MP_T_HI_NS / MP_BIN_NS + 2u)

typedef enum {
	MP_IDLE = 0,
	MP_START,
	MP_RUN,
	MP_DONE,
} mp_state_t;

static struct {
	volatile uint32_t state;
	uint32_t n_loops;
	uint32_t m;
	uint32_t prev;
	bool prev_ok;
	uint32_t t_first;
	uint32_t t_last;
} _mp;

static uint32_t _chg[MP_MAX_READS / 32u];
static uint32_t _ok[MP_MAX_READS / 32u];
// core 0 only: the coverage difference array
static int32_t _cov[MP_MAX_BINS + 1u];

static inline bool __not_in_flash_func(_valid)(uint32_t v) {
	// even parity over bits 0..15, no error flag (bit 14)
	uint32_t x = v & 0xffffu;
	x ^= x >> 8;
	x ^= x >> 4;
	x ^= x >> 2;
	x ^= x >> 1;
	return !(x & 1u) && !(v & 0x4000u);
}

void __not_in_flash_func(smol_mag_period_record)(const uint32_t values[2], uint32_t now_clocks) {
	uint32_t st = _mp.state;
	if (st == MP_START) {
		_mp.m = 0;
		_mp.prev_ok = false;
		_mp.t_first = now_clocks;
		_mp.state = st = MP_RUN;
	}
	if (st != MP_RUN)
		return;
	const uint32_t m = _mp.m;
	for (uint32_t i = 0; i < 2u; ++i) {
		const uint32_t k = 2u * m + i;
		const uint32_t v = values[i];
		const bool ok = _valid(v);
		const uint32_t bit = 1u << (k & 31u);
		if (ok && _mp.prev_ok)
			_ok[k >> 5] |= bit;
		if (ok && _mp.prev_ok && ((v & 0x3fffu) != (_mp.prev & 0x3fffu)))
			_chg[k >> 5] |= bit;
		_mp.prev = v;
		_mp.prev_ok = ok;
	}
	_mp.t_last = now_clocks;
	_mp.m = m + 1u;
	if (_mp.m >= _mp.n_loops) {
		__dmb();
		_mp.state = MP_DONE;
	}
}

static inline bool _bit(const uint32_t* b, uint32_t k) {
	return (b[k >> 5] >> (k & 31u)) & 1u;
}

static inline uint32_t _t_read(uint32_t k, uint32_t p_ns, uint32_t d_ns) {
	return (k >> 1) * p_ns + (k & 1u) * d_ns;
}

// coverage fit for one T over the reads 1..n-1: returns the exceptions, *phase: the best phase (ns, start of the best bin)
static uint32_t _eval(uint32_t t_ns, uint32_t n, uint32_t n_chg, uint32_t p_ns, uint32_t d_ns, uint32_t* phase) {
	const uint32_t nb = t_ns / MP_BIN_NS + 1u;
	memset(_cov, 0, (nb + 1u) * sizeof(_cov[0]));
	for (uint32_t k = 1; k < n; ++k) {
		if (!_bit(_chg, k))
			continue;
		const uint32_t a = _t_read(k - 1u, p_ns, d_ns) % t_ns;
		const uint32_t b = _t_read(k, p_ns, d_ns) % t_ns;
		const uint32_t ia = a / MP_BIN_NS, ib = b / MP_BIN_NS;
		if (ib >= ia) {
			_cov[ia] += 1;
			_cov[ib + 1u] -= 1;
		}
		else {
			// the interval wraps at T
			_cov[ia] += 1;
			_cov[nb] -= 1;
			_cov[0] += 1;
			_cov[ib + 1u] -= 1;
		}
	}
	int32_t c = 0, best = -1;
	uint32_t ibest = 0;
	for (uint32_t i = 0; i < nb; ++i) {
		c += _cov[i];
		if (c > best) {
			best = c;
			ibest = i;
		}
	}
	*phase = ibest * MP_BIN_NS;
	return n_chg - (uint32_t)best;
}

static void _fit(void) {
	const uint32_t n_loops = _mp.n_loops;
	const uint32_t n = 2u * n_loops;
	// loop period: the wrap time stamps (sysclk) must show no missed loop
	const uint32_t span = _mp.t_last - _mp.t_first;
	const uint32_t want = (n_loops - 1u) * (uint32_t)SMOL_SERVO_LOOP_PERIOD_CLOCKS;
	if (span != want) {
		err_println("mag_period: the loop wrap times span %" PRIu32 " clocks, %" PRIu32 " expected (missed loops): no result", span, want);
		return;
	}
	const uint32_t p_ns = 1000000000u / (uint32_t)SMOL_SERVO_LOOP_FREQ_HZ;
	int32_t ages[2];
	smol_mag_get_reading_ages_ns(ages);
	const uint32_t d_ns = (uint32_t)(ages[0] - ages[1]);
	uint32_t n_ok = 0, n_bad = 0;
	for (uint32_t k = 1; k < n; ++k)
		n_ok += _bit(_ok, k) ? 1u : 0u;
	n_bad = (n - 1u) - n_ok;
	uint32_t lo = MP_T_LO_NS, hi = MP_T_HI_NS, step = MP_STEP0_NS;
	uint32_t w = MP_W0_LOOPS;
	uint32_t e_min = 0, t_a = 0, t_b = 0, ph = 0, n_chg = 0, nw = 0;
	for (;;) {
		if (w > n_loops)
			w = n_loops;
		nw = 2u * w;
		n_chg = 0;
		for (uint32_t k = 1; k < nw; ++k)
			n_chg += _bit(_chg, k) ? 1u : 0u;
		if (n_chg < 8u) {
			err_println("mag_period: only %" PRIu32 " changes in the first %" PRIu32 " reads (the noise is too small at rest): no result. Turn the rotor, or use more loops", n_chg, nw);
			return;
		}
		e_min = UINT32_MAX;
		t_a = t_b = 0;
		for (uint32_t t = lo; t <= hi; t += step) {
			uint32_t phase;
			const uint32_t e = _eval(t, nw, n_chg, p_ns, d_ns, &phase);
			if (e < e_min) {
				e_min = e;
				t_a = t_b = t;
				ph = phase;
			}
			else if (e == e_min)
				t_b = t;
		}
		info_println("mag_period: window %" PRIu32 " loops, T %" PRIu32 "..%" PRIu32 " ns in %" PRIu32 " ns steps: %" PRIu32 " changes, fewest exceptions %" PRIu32 " at T %" PRIu32 "..%" PRIu32 " ns",
			w, lo, hi, step, n_chg, e_min, t_a, t_b);
		if ((w == n_loops) && (step == 1u))
			break;
		lo = (t_a > MP_T_LO_NS + 4u * step) ? t_a - 4u * step : MP_T_LO_NS;
		hi = (t_b + 4u * step < MP_T_HI_NS) ? t_b + 4u * step : MP_T_HI_NS;
		w *= 4u;
		step = (step >= 4u) ? step / 4u : 1u;
	}
	const double tc = 0.5 * ((double)t_a + (double)t_b);
	info_println("mag_period: %" PRIu32 " loops (%.0f ms), %" PRIu32 " reads, %" PRIu32 " invalid read pairs, %" PRIu32 " changes (%.1f %% of the reads), %" PRIu32 " changes without a sample",
		n_loops, 1e-6 * (double)n_loops * (double)p_ns, n, n_bad, n_chg, 100.0 * (double)n_chg / (double)(n - 1u), e_min);
	info_println("mag_period: ANGLEUNC sample period T %.3f us (fewest exceptions at %.3f..%.3f us), mean sample age T / 2 %.2f us (timing: SMOL_MAG_SAMPLE_PERIOD_NS %.1f us, SMOL_MAG_SAMPLE_AGE_NS %.1f us)",
		1e-3 * tc, 1e-3 * (double)t_a, 1e-3 * (double)t_b, 0.5e-3 * tc, 1e-3 * (double)SMOL_MAG_SAMPLE_PERIOD_NS, 1e-3 * (double)SMOL_MAG_SAMPLE_AGE_NS);
	(void)ph;
}

void smol_mag_period_core0_run(void) {
	if (_mp.state != MP_DONE)
		return;
	__dmb();
	_fit();
	_mp.state = MP_IDLE;
}

bool smol_mag_period_command(const char* cmd, const char* args) {
	if (strcmp(cmd, "mag_period"))
		return false;
	if (smol_enc_type() != SMOL_ENC_AS5047D) {
		warn_println("mag_period: only for the AS5047D (encoder %s): the quadrature count has no sample period", smol_enc_name());
		return true;
	}
	// mag_period [loops]: record the ANGLEUNC reads (default and max 16384 loops, 0.82 s), then the fit
	unsigned long v = MP_DEF_LOOPS;
	if (args && args[0]) {
		char* end = NULL;
		v = strtoul(args, &end, 10);
		if ((end == args) || (v < MP_MIN_LOOPS) || (v > MP_MAX_LOOPS)) {
			warn_println("usage: mag_period [loops %u..%u]", (unsigned)MP_MIN_LOOPS, (unsigned)MP_MAX_LOOPS);
			return true;
		}
	}
	if ((_mp.state == MP_START) || (_mp.state == MP_RUN)) {
		warn_println("mag_period: a recording is active");
		return true;
	}
	memset(_chg, 0, sizeof(_chg));
	memset(_ok, 0, sizeof(_ok));
	_mp.n_loops = (uint32_t)v;
	__dmb();
	_mp.state = MP_START;
	info_println("mag_period: recording %lu loops (%.0f ms) of ANGLEUNC reads, then the fit", v, 1e3 * (double)v / (double)SMOL_SERVO_LOOP_FREQ_HZ);
	return true;
}
