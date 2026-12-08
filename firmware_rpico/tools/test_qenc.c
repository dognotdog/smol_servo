/**
 * Host test for smol_qenc_word() (src/smol_qenc.h): quadrature count to the AS5047D frame format.
 * cc -std=c11 -Wall -I../src test_qenc.c -o /tmp/test_qenc && /tmp/test_qenc
 */
#include "smol_qenc.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static int _fails = 0;

#define CHECK(cond) do { if (!(cond)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); ++_fails; } } while (0)

static int _parity_even(uint32_t w) {
	return (__builtin_popcount(w & 0xffffu) & 1) == 0;
}

// expected angle: the center of the count cell, floor((p + 0.5) 16384 / CPR), p = count mod CPR
static uint32_t _expect(int64_t count) {
	int64_t p = count % (int64_t)SMOL_QENC_CPR;
	if (p < 0)
		p += SMOL_QENC_CPR;
	return (uint32_t)floor(((double)p + 0.5) * 16384.0 / (double)SMOL_QENC_CPR);
}

// unwrap of 14-bit angles as in smol_ctl_enc_update
static int64_t _unwrap(int64_t ang, uint32_t* last, uint32_t a) {
	int32_t d = (int32_t)a - (int32_t)*last;
	if (d > 8192)
		d -= 16384;
	else if (d < -8192)
		d += 16384;
	*last = a;
	return ang + d;
}

static void _run(const char* name, int64_t c0, int64_t step, int n) {
	smol_qenc_state_t s = {0};
	int64_t c = c0;
	uint32_t w = smol_qenc_word(&s, (uint32_t)c, 0);
	uint32_t last = w & 0x3fffu;
	int64_t ang = last;
	int bad = 0;
	for (int k = 0; k < n; ++k) {
		c += step;
		w = smol_qenc_word(&s, (uint32_t)c, 0);
		const uint32_t a = w & 0x3fffu;
		if (!_parity_even(w) || (w & 0x4000u))
			bad++;
		ang = _unwrap(ang, &last, a);
	}
	// the unwrapped angle change must be the count change times 16384 / CPR within one quantization step
	const double expect = (double)(c - c0) * 16384.0 / (double)SMOL_QENC_CPR;
	// the start angle: the PIO count is a signed 32-bit value
	const double got = (double)(ang - (int64_t)_expect((int32_t)(uint32_t)c0));
	printf("%-28s counts %+lld: angle %+.1f, expect %+.1f, bad words %d\n", name, (long long)(c - c0), got, expect, bad);
	CHECK(bad == 0);
	CHECK(fabs(got - expect) <= 16384.0 / (double)SMOL_QENC_CPR);
}

int main(void) {
	// all counts of one turn: the angle of each count, parity, no error flag
	{
		smol_qenc_state_t s = {0};
		uint32_t prev = 0;
		int mono = 1;
		for (int64_t c = 0; c < (int64_t)SMOL_QENC_CPR; ++c) {
			const uint32_t w = smol_qenc_word(&s, (uint32_t)c, 0);
			CHECK((w & 0x3fffu) == _expect(c));
			CHECK(_parity_even(w));
			CHECK((w & 0x4000u) == 0u);
			if ((c > 0) && ((w & 0x3fffu) <= prev))
				mono = 0;
			prev = w & 0x3fffu;
		}
		CHECK(mono);
		// one turn later: the same angle (exactly 16384 angle counts per CPR counts)
		CHECK((smol_qenc_word(&s, SMOL_QENC_CPR, 0) & 0x3fffu) == _expect(0));
		printf("one turn: count 0 -> %u, count 1 -> %u, count %u -> %u (step %.3f)\n", _expect(0), _expect(1), SMOL_QENC_CPR - 1u, _expect(SMOL_QENC_CPR - 1), (double)SMOL_QENC_STEP_COUNTS);
	}
	// negative start count: angle of count mod CPR
	{
		smol_qenc_state_t s = {0};
		CHECK((smol_qenc_word(&s, (uint32_t)-1, 0) & 0x3fffu) == _expect(-1));
		CHECK((smol_qenc_word(&s, (uint32_t)-4001, 0) & 0x3fffu) == _expect(-4001));
	}
	// speeds: forward and back, many turns. 120 counts per loop is 600 kHz per channel at 20 kHz.
	_run("forward 120/loop", 0, 120, 200000);
	_run("back 37/loop", 17, -37, 200000);
	// across the 32-bit wrap of the PIO count
	_run("forward across 2^31", 2147483647LL - 50000LL, 7, 20000);
	_run("forward across 2^32 wrap", 4294967295LL - 50000LL, 13, 20000);
	// large jumps (loop not running): the modulo path
	{
		smol_qenc_state_t s = {0};
		(void)smol_qenc_word(&s, 5, 0);
		const uint32_t c = 5u + 123456789u;
		CHECK((smol_qenc_word(&s, c, 0) & 0x3fffu) == _expect((int64_t)c));
		const uint32_t c2 = c - 987654321u;
		CHECK((smol_qenc_word(&s, c2, 0) & 0x3fffu) == _expect((int64_t)c - 987654321LL));
	}
	// error register: the flag is set once per change, the parity stays even
	{
		smol_qenc_state_t s = {0};
		(void)smol_qenc_word(&s, 10, 0);
		uint32_t w = smol_qenc_word(&s, 11, 0);
		CHECK((w & 0x4000u) == 0u);
		w = smol_qenc_word(&s, 12, (uint32_t)-1);
		CHECK((w & 0x4000u) != 0u);
		CHECK(_parity_even(w));
		CHECK((w & 0x3fffu) == _expect(12));
		w = smol_qenc_word(&s, 13, (uint32_t)-1);
		CHECK((w & 0x4000u) == 0u);
	}
	// delay model value
	printf("delay model: %d ns (X8 %u cycles)\n", (int)SMOL_QENC_AGE_NS, (unsigned)SMOL_QENC_DELAY_CYCLES_X8);
	CHECK(SMOL_QENC_AGE_NS == 88);

	printf("%s: %d failures\n", (_fails == 0) ? "PASS" : "FAIL", _fails);
	return (_fails == 0) ? 0 : 1;
}
