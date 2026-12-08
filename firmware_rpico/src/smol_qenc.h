#pragma once

#include <stdbool.h>
#include <stdint.h>

/**
 * Quadrature encoder input (incremental A/B encoder, for example the optical 1000 lines per turn encoder of the 23HS45-4204D-E1000).
 * The encoder replaces the AS5047D when the config key "encoder" is 1 (smol_config.h). Board: J11-5 ENCA (GPIO 4), J11-7 ENCB (GPIO 5), 1 kOhm series, 680 Ohm to GND at J11.
 *
 * Path:
 * - PIO (quadrature_encoder.pio) at clkdiv 1 (clk_sys): a 4-state decoder. It writes the signed count to RX FIFO register 0 (FJOIN_RX_PUT) after each change,
 *   and the error count (illegal transitions, both inputs changed between two reads) to RX FIFO register 1.
 * - A DMA channel copies register 0 to RAM at each bridge PWM wrap (PWMA DREQ, the same DREQ as the loop time stamp now_clocks). The loop thus gets the count at t = 0.
 * - Core 1 (smol_qenc_word): the count to the AS5047D frame format of the loop: 14-bit angle (16384 counts per turn), bit 14 error flag, bit 15 even parity.
 *   SMOL_QENC_CPR counts are exactly 16384 angle counts: one encoder count is 16384 / CPR = 4.096 angle counts (CPR 4000). The angle is the center of the count cell.
 *   There is no index: the angle is relative to the count at the PIO start, and the encoder has no INL correction (smol_motor_dyn.c sets the INL to 0).
 *
 * Delay model (clk_sys 150 MHz, 6.67 ns per cycle), from an edge at the GPIO pad to the count in RX FIFO register 0:
 * - Pad and Schmitt input: a few ns, not modelled.
 * - Input synchronizer: SMOL_QENC_SYNC_CYCLES (2 flip-flops at clk_sys).
 * - Wait for the next 'in pins' of the PIO: 0..L cycles, uniform. Between edges the PIO loops in a no-change state: L = 6 (state 11) or 7 (other states).
 *   Mean SMOL_QENC_WAIT_MEAN_X4 / 4 = 3.25 cycles.
 * - PIO work from 'in pins' to the end of the rxfifo[0] write: forward 9 cycles, backward 7 (6 for state 11 -> 10). Mean of both directions SMOL_QENC_WORK_MEAN_X8 / 8 = 7.875 cycles.
 * - Total mean: approx. 13.1 cycles = 88 ns (forward approx. 95 ns, backward approx. 80 ns). Range approx. 8..18 cycles (53..120 ns).
 * - The DMA latch and the now_clocks latch use the same DREQ. Their order in the DMA arbitration is not known: approx. +-3 cycles (+-20 ns), not modelled.
 * - The encoder's own delay (optical sensor, comparator, line driver) is not in the data sheet: SMOL_QENC_SENSOR_DELAY_NS = 0.
 * The age of the reading at t = 0 is thus SMOL_QENC_AGE_NS (approx. 88 ns), against 170.49 us for the AS5047D path.
 *
 * Rate limit: the PIO must read each input state at least once. The longest PIO pass is 11 cycles (73 ns, illegal transition), plus 1 cycle of synchronizer jitter.
 * Thus each state must be stable for at least SMOL_QENC_MIN_STATE_CYCLES cycles (80 ns): max. 12.5 M edges/s, or approx. 3.1 MHz per channel at 90 deg phase.
 * At 600 kHz per channel, a state lasts 417 ns at 90 deg phase (5.2 times the limit). The decoder tolerates a phase error of up to approx. 73 deg at 600 kHz.
 * The rpico-mpg setting (clkdiv 15, 10 MHz) gives 1.1 us per pass: too slow above approx. 200 kHz per channel.
 */

#define SMOL_QENC_CPR (4000u)
#define SMOL_QENC_CLK_HZ (150000000u)
#define SMOL_QENC_SYNC_CYCLES (2u)
#define SMOL_QENC_WAIT_MEAN_X4 (13u)
#define SMOL_QENC_WORK_MEAN_X8 (63u)
#define SMOL_QENC_MIN_STATE_CYCLES (12u)
#define SMOL_QENC_SENSOR_DELAY_NS (0)
// mean delay in cycles times 8 (105: 13.125 cycles)
#define SMOL_QENC_DELAY_CYCLES_X8 (8u * SMOL_QENC_SYNC_CYCLES + 2u * SMOL_QENC_WAIT_MEAN_X4 + SMOL_QENC_WORK_MEAN_X8)
#define SMOL_QENC_AGE_NS ((int32_t)((SMOL_QENC_DELAY_CYCLES_X8 * 1000000000ull / 8u + SMOL_QENC_CLK_HZ / 2u) / SMOL_QENC_CLK_HZ) + SMOL_QENC_SENSOR_DELAY_NS)
// one encoder count in angle counts (16384 per turn): the quantization step
#define SMOL_QENC_STEP_COUNTS (16384.0f / (float)SMOL_QENC_CPR)

_Static_assert((SMOL_QENC_CPR >= 4u) && (SMOL_QENC_CPR <= 65536u), "the angle conversion needs (2 CPR - 1) 8192 < 2^32");

// core 1 state of the count to angle conversion
typedef struct {
	// last count of the PIO
	uint32_t last;
	// count modulo SMOL_QENC_CPR, 0..CPR - 1
	uint32_t pos;
	// last error count register value (RX FIFO register 1)
	uint32_t err_reg;
	// false until the first call: then pos starts at count mod CPR
	bool started;
} smol_qenc_state_t;

/**
 * The count to the AS5047D frame format (pure function of the state, also for host tests). count: the PIO count, err_reg: the PIO error register.
 * The error flag (bit 14) is set if the error register changed since the last call: the consumers then keep the last angle for this reading.
 * The count can change by any amount between two calls (a large change takes the slow modulo path).
 */
static inline uint32_t smol_qenc_word(smol_qenc_state_t* s, uint32_t count, uint32_t err_reg) {
	int32_t p;
	if (s->started) {
		// the difference is mod 2^32: correct across the wrap of the 32-bit count
		p = (int32_t)s->pos + (int32_t)(count - s->last);
	}
	else {
		s->started = true;
		s->err_reg = err_reg;
		p = (int32_t)((int64_t)(int32_t)count % (int64_t)SMOL_QENC_CPR);
	}
	s->last = count;
	if ((uint32_t)p >= SMOL_QENC_CPR) {
		// one step in each direction covers the normal case (less than 1 turn per call), the modulo the rest
		if (p < 0)
			p += (int32_t)SMOL_QENC_CPR;
		else
			p -= (int32_t)SMOL_QENC_CPR;
		if ((uint32_t)p >= SMOL_QENC_CPR) {
			p %= (int32_t)SMOL_QENC_CPR;
			if (p < 0)
				p += (int32_t)SMOL_QENC_CPR;
		}
	}
	s->pos = (uint32_t)p;
	// the center of the count cell: floor((pos + 1/2) 16384 / CPR). Constant divisor: multiply and shift, no library call.
	uint32_t a = ((2u * (uint32_t)p + 1u) * 8192u) / SMOL_QENC_CPR;
	if (err_reg != s->err_reg) {
		s->err_reg = err_reg;
		a |= 0x4000u;
	}
	// even parity in bit 15 (no __builtin_parity: it can be a library call in flash)
	uint32_t x = a;
	x ^= x >> 8;
	x ^= x >> 4;
	x ^= x >> 2;
	x ^= x >> 1;
	return a | ((x & 1u) << 15);
}

// core 1 init (from flash, before core 1 runs from RAM only): PIO program, state machine and DMA. pin_a: input A, pin_a + 1: input B. Returns 0 on success.
int smol_qenc_init(unsigned pin_a);
// core 1: the reading of this loop (the count latched at t = 0) in the AS5047D frame format
uint32_t smol_qenc_reading(void);
// core 0 diagnostics: the count now (not the latched count), the latched count, the number of illegal transitions, the angle of the last reading (0..16383)
int32_t smol_qenc_count_now(void);
int32_t smol_qenc_count_latched(void);
uint32_t smol_qenc_errors(void);
uint32_t smol_qenc_last_angle(void);
