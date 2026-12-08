
#include "smol_mag_period.h"
#include "smol_servo.h"
#include "smol_servo_parameters.h"
#include "smol_fast.h"
#include "pico_debug.h"
#include "smol_servo_loop.h"
#include "smol_motor_id.h"
#include "smol_isense_cal.h"
#include "smol_isense_sel.h"
#include "smol_foc.h"
#include "smol_usb_time.h"

#include "hardware/dma.h"
#include "hardware/irq.h"
#include "hardware/exception.h"
#include "hardware/pwm.h"
#include "pico/stdlib.h"
#include "pico/platform.h"

#include <stdint.h>
#include <assert.h>
#include <inttypes.h>
#include <math.h>
#include <string.h>

static uint32_t _loop_irq_number = -1;

static int _timer1_sample_dma_channel = -1;
static uint32_t _timer1_sample_dma_buf[1] __aligned(4);
// the DMA stamp at the start of the current loop (smol_servo_loop_start_clocks)
static uint32_t _loop_start_clocks;


static inline void irq_set_pending_fast(uint num) {
    nvic_hw->ispr[num/32] = 1 << (num % 32);
}

// the parentheses are necessary: != binds more tightly than &. Without them, the result was (0 != ispr) & (1 << n), thus 0 for each n that is not a multiple of 32.
static inline bool irq_get_pending_fast(uint num) {
	return 0u != (nvic_hw->ispr[num / 32u] & (1u << (num % 32u)));
}

void __not_in_flash_func(smol_servo_signal_loop)(void) {
	assert_fast(_loop_irq_number != -1);
	irq_set_pending_fast(_loop_irq_number);
}

/**
 * Loop state, see smol_servo_loop.h.
 * - core 0 writes _req_state (smol_servo_loop_request_state).
 * - core 1 writes _state. It takes _req_state when _req_state changes. It also advances _state itself: ZERO_CAL to ZERO_CAL_DONE, and a bridge state to FAULT.
 * A request of the same state again has no effect. Core 0 requests OFF after each ZERO_CAL_DONE and FAULT.
 */
static volatile smol_loop_state_t _req_state = SMOL_LOOP_OFF;
static volatile smol_loop_state_t _state = SMOL_LOOP_OFF;
// core 1 only: the last request that core 1 took
static smol_loop_state_t _req_taken = SMOL_LOOP_OFF;
// overcurrent values for the log, core 1 writes them before FAULT
static volatile uint32_t _fault_phase = 0;
static volatile float _fault_a = 0.0f;
// the FAULT is a loop overrun (the loop IRQ was pending again at the loop end), not an overcurrent
static volatile bool _fault_overrun = false;

// states that switch the bridge
static bool __not_in_flash_func(_switches_bridge)(smol_loop_state_t state) {
	return (state == SMOL_LOOP_MOTOR_ID) || (state == SMOL_LOOP_CONTROL) || (state == SMOL_LOOP_PWM_TEST);
}

// outputs for the next loop. Zero: all half bridges off.
static smol_bridge_out_t _bridge_out;
// _bridge_out as PWM CC buffer words (smol_pwm_prepare at the loop end). Zero: all half bridges off.
static smol_bridge_cc_t _bridge_cc;

// current sense calibration. Core 0 writes it only while no bridge state runs (a bridge state needs a valid calibration).
static float _cal_zero_v[SMOL_SERVO_PHASES][2];
static float _cal_amps_per_volt = 0.0f;
// the inverse: sense voltage per A (-gain R). The offset table (mA, smol_isense_cal.h) back to the sense voltage that id_cal measured.
static float _cal_volts_per_amp = 0.0f;
static volatile bool _cal_valid = false;

static bool _loop_started = false;

// test delay at the loop end, in system clocks (smol_servo_loop_set_end_delay). Core 0 writes it, core 1 reads it.
static volatile uint32_t _end_delay_clocks = 0;
// loop end after the wrap timestamp, in system clocks, in MOTOR_ID and CONTROL. Core 1 writes them, core 0 sets _end_stat_reset.
static volatile bool _end_stat_reset = true;
static volatile uint32_t _end_min, _end_max, _end_n;
static volatile uint64_t _end_sum;

/**
 * Current sense offset table (smol_isense_cal.h) in MOTOR_ID and CONTROL, not in the calibration sweep (id_cal measures the table).
 * The table value depends on the cc of the PWM period of the sample. The ADC samples phase k in bridge PWM period k of the last 3 periods before the loop IRQ, and the output latency is 5 periods (notes/servo-loop-design.md 3.1, 3.3). Thus in loop m:
 * - phase 0 is sampled in the period of output (m - 3, k 1), phase 1 in (m - 3, k 2), phase 2 in (m - 2, k 0). Sample 1 (TOP) uses the cc of this period.
 * - sample 0 (counter 0) uses the cc of the period before (the rising edge is in that period): (m - 3, k p) for phase p.
 * The pulse test agrees: a pulse in period k 1 of the output for segment s shows in the samples of segment s + 2, in phase 0 at TOP and in phase 1 at counter 0 of the next period.
 * The cc history is a ring of 3 loop outputs: smol_pwm_prepare at the end of loop m writes the cc of its output into slot _cc_w (the slot of loop m - 3), then _cc_w goes to the next slot.
 * Thus at the start of loop m, slot _cc_w holds the output of loop m - 3, and slot _cc_w + 1 (mod 3) the output of m - 2. ISENSE_CC_OFF: the half bridge is off (no table value, the terminal floats).
 * The sample selection (smol_isense_sel.h) uses the same cc: sample 1 the cc of its period, sample 0 the cc of its period (the fall) and of the period before (the rise).
 */
#define ISENSE_CC_OFF (SMOL_ISENSE_CC_OFF)
static uint16_t _cc_ring[3][SMOL_SERVO_PWM_PER_LOOP][SMOL_SERVO_PHASES];
static uint32_t _cc_w = 0u;

// sense voltage per ADC count (the same as smol_servo_adc.c)
#define ISENSE_V_PER_COUNT (ADC_REF_VOLTAGE / 4095.0f)
// the nominal zero in ADC counts
#define ISENSE_ZERO_COUNTS (VSENSE_NOMINAL_ZERO_V / ISENSE_V_PER_COUNT)
// zero calibration in 1/16 ADC counts (the ADC reading at zero current without switching) and the current per 1/16 count (A). Core 0 sets them with _cal_valid false.
static float _cal_zero16[SMOL_SERVO_PHASES][2];
static float _cal_amps_per_c16 = 0.0f;
// the offset table is in the loop form (smol_isense_cal_fold): the knots hold zero + table. Else the loop uses the zero knot only.
static volatile bool _cal_tab = false;
// console cal_use: the table on (default) or off. Core 0 writes it only while the loop is not in CONTROL.
static volatile bool _cal_use = true;

/**
 * Core 0, only while no bridge state runs: the offset table (smol_isense_cal.h) to the loop form with the zero calibration (zero + table value in 1/16 ADC counts), and the zero knot.
 * After a zero calibration, and after a table load or build (smol_servo_loop_isense_table_changed).
 */
static void _cal_fold(void) {
	_cal_tab = false;
	__dmb(); // the loop must see the flag before the table changes
	// table value e (mA, the same scale as the current): sense voltage 1e-3 e (-gain R), in 1/16 counts
	const float s16 = 16.0f * 1e-3f * _cal_volts_per_amp / ISENSE_V_PER_COUNT;
	const bool tab = smol_isense_cal_fold(_cal_zero16, s16);
	__dmb(); // the table must be in memory before the loop sees the flag
	_cal_tab = tab;
}

void smol_servo_loop_isense_table_changed(void) {
	_cal_fold();
}

int smol_servo_loop_set_isense_table(bool on) {
	if (_state == SMOL_LOOP_CONTROL)
		return -1;
	_cal_use = on;
	return 0;
}

bool smol_servo_loop_isense_table(void) {
	return _cal_use;
}

bool smol_servo_loop_isense_table_ready(void) {
	return _cal_tab;
}

// valid current samples of this loop (smol_isense_sel.h), from the cc history before the push of this loop
static smol_isense_sel_t _isense_sel;
// selection count per terminal and selection (index: the ok bits, 0 = no valid sample) since the last start of MOTOR_ID or CONTROL. Core 1 writes, core 0 reads.
static volatile uint32_t _sel_n[SMOL_SERVO_PHASES][4];

/**
 * The current samples of this loop, one pass for each terminal, no branches (selects). h3, h2: the cc of the outputs of loops m - 3 and m - 2.
 * Sample 1 of phase p uses period (m - 3, k p + 1) for phases 0 and 1, (m - 2, k 0) for phase 2. Sample 0 uses (m - 3, k p).
 * - the valid samples (smol_isense_sel_cc) and the cc of all terminals in the period of the samples (ripple correction), into sel.
 * - the terminal currents (A) from the ADC counts: (16 count - offset(cc)) A per 1/16 count. offset: the loop form of the offset table (smol_isense_cal.h, zero calibration plus table value,
 *   linear interpolation, 1/16 counts). The zero knot (zero only) for a half bridge that is off, a cc outside the table, or table false.
 * The loop calls it once at its start, and all later stages use these values (the overcurrent check, the motor id tests, stage 2, the FOC).
 * The PWM ripple is not a sensor error: it is a real current. The stages that need the mean current of a PWM period subtract it (smol_isense_currents), the limit checks do not.
 */
static inline __attribute__((always_inline)) void __not_in_flash_func(_isense_pass)(const uint16_t h3[SMOL_SERVO_PWM_PER_LOOP][SMOL_SERVO_PHASES], const uint16_t h2[SMOL_SERVO_PWM_PER_LOOP][SMOL_SERVO_PHASES],
	const uint16_t counts[SMOL_SERVO_PHASES][2], bool table, smol_isense_sel_t* sel, float amps[SMOL_SERVO_PHASES][2]) {
	const smol_isense_cal_t* const c = &smol_isense_cal_image;
	const uint32_t lo = c->h.lo_cc, span = ((uint32_t)c->h.n_knots - 1u) << SMOL_ISENSE_CAL_STEP_SHIFT;
	const float k16 = _cal_amps_per_c16;
#pragma GCC unroll 3
	for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
		const uint16_t* const h1 = (p < 2) ? h3[p + 1] : h2[0];
		const uint32_t cc1 = h1[p], cc0 = h3[p][p];
		for (size_t q = 0; q < SMOL_SERVO_PHASES; ++q)
			sel->cc[p][q] = h1[q];
		sel->cc0[p] = (uint16_t)cc0;
		sel->ok[p] = smol_isense_sel_cc(cc0, cc1);
		const bool on = table && (cc0 != ISENSE_CC_OFF) && (cc1 != ISENSE_CC_OFF);
#pragma GCC unroll 2
		for (size_t j = 0; j < 2; ++j) {
			const uint32_t d = (j ? cc1 : cc0) - lo;
			const bool in = on && (d <= span);
			const uint32_t k = in ? (d >> SMOL_ISENSE_CAL_STEP_SHIFT) : SMOL_ISENSE_CAL_KNOT_OFF;
			const int32_t f = (int32_t)(d & (SMOL_ISENSE_CAL_STEP_CC - 1u));
			const uint16_t* const t = (const uint16_t*)&c->e_ma[p][j][k];
			// the zero knot and the one after it are equal: any f gives the zero
			const int32_t ofs = (int32_t)t[0] + ((((int32_t)t[1] - (int32_t)t[0]) * f) >> SMOL_ISENSE_CAL_STEP_SHIFT);
			amps[p][j] = (float)(((int32_t)counts[p][j] << 4) - ofs) * k16;
		}
	}
}

#ifdef SMOL_CTL_BENCH
// bench build: the code before the loop form (reference), on a cc history h. The table must be in the file form (smol_isense_cal_unfold).
static void __no_inline_not_in_flash_func(_bench_old)(const uint16_t h[3][SMOL_SERVO_PWM_PER_LOOP][SMOL_SERVO_PHASES], const uint16_t counts[SMOL_SERVO_PHASES][2], bool table,
	smol_isense_sel_t* sel, float amps[SMOL_SERVO_PHASES][2]) {
	float isense_values[SMOL_SERVO_PHASES][2];
	for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
		isense_values[p][0] = counts[p][0] * ISENSE_V_PER_COUNT;
		isense_values[p][1] = counts[p][1] * ISENSE_V_PER_COUNT;
	}
	for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
		const uint16_t* const h1 = (p < 2) ? h[2][p + 1] : h[1][0];
		const uint16_t cc = h1[p];
		const uint16_t cc_prev = h[2][p][p];
		for (size_t q = 0; q < SMOL_SERVO_PHASES; ++q)
			sel->cc[p][q] = h1[q];
		sel->cc0[p] = cc_prev;
		sel->ok[p] = smol_isense_sel_cc(cc_prev, cc);
	}
	for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
		for (size_t j = 0; j < 2; ++j) {
			float v = isense_values[p][j] - _cal_zero_v[p][j];
			if (table) {
				uint16_t cc1 = ((p < 2) ? h[2][p + 1] : h[1][0])[p];
				uint16_t cc0 = h[2][p][p];
				uint16_t cc = (j == 0) ? cc0 : cc1;
				if ((cc1 != ISENSE_CC_OFF) && (cc0 != ISENSE_CC_OFF) && smol_isense_cal_in_range(cc))
					v -= 1e-3f * (float)smol_isense_cal_e_ma((uint32_t)p, (uint32_t)j, cc) * _cal_volts_per_amp;
			}
			amps[p][j] = v * _cal_amps_per_volt;
		}
	}
}

static void __no_inline_not_in_flash_func(_bench_new)(const uint16_t h[3][SMOL_SERVO_PWM_PER_LOOP][SMOL_SERVO_PHASES], const uint16_t counts[SMOL_SERVO_PHASES][2], bool table,
	smol_isense_sel_t* sel, float amps[SMOL_SERVO_PHASES][2]) {
	_isense_pass(h[2], h[1], counts, table, sel, amps);
}

// one random cc history (1 in 16 cc off) and ADC counts
static void _bench_input(uint32_t* x, uint16_t h[3][SMOL_SERVO_PWM_PER_LOOP][SMOL_SERVO_PHASES], uint16_t counts[SMOL_SERVO_PHASES][2]) {
	for (size_t a = 0; a < 3; ++a)
		for (size_t k = 0; k < SMOL_SERVO_PWM_PER_LOOP; ++k)
			for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
				*x = *x * 1664525u + 1013904223u;
				h[a][k][p] = ((*x >> 28) == 0u) ? ISENSE_CC_OFF : (uint16_t)((*x >> 8) % 1251u);
			}
	for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p)
		for (size_t j = 0; j < 2; ++j) {
			*x = *x * 1664525u + 1013904223u;
			counts[p][j] = (uint16_t)(1200u + (*x >> 8) % 1700u);
		}
}

// PWM prepare and cc history: the cc word of one output (reference, as smol_duty_to_cc before the change)
static uint32_t _bench_cc_ref(float duty, bool en) {
	float c = duty * (float)SMOL_BRIDGE_PWM_CC_FULL + 0.5f;
	uint32_t cc = 0u;
	if (!(c > 0.0f))
		cc = 0u;
	else if (c >= (float)SMOL_BRIDGE_PWM_CC_FULL)
		cc = SMOL_BRIDGE_PWM_CC_FULL;
	else
		cc = (uint32_t)c;
	return en ? (((uint32_t)SMOL_BRIDGE_PWM_CC_FULL << 16) | cc) : 0u;
}

/**
 * Bench (core 0, interrupts off, DWT cycles): PWM prepare with the cc history slot of one loop (before the ring: prepare and a shift push, 513 cycles mean), n random outputs (duty -0.1 .. 1.1, 1 in 16 NaN, 1 in 8 off).
 * Prints the cycles, and the number of cc words and history values that differ from the reference.
 */
static void _bench_prepare(uint32_t n) {
	smol_bridge_out_t out;
	smol_bridge_cc_t cc;
	static uint16_t h[SMOL_SERVO_PWM_PER_LOOP][SMOL_SERVO_PHASES];
	volatile uint32_t* const cyc = (volatile uint32_t*)0xE0001004u;
	uint32_t x = 99u, c_min = UINT32_MAX, n_bad = 0u;
	uint64_t c_sum = 0;
	for (uint32_t it = 0; it < n; ++it) {
		for (size_t k = 0; k < SMOL_SERVO_PWM_PER_LOOP; ++k)
			for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
				x = x * 1664525u + 1013904223u;
				const float d = -0.1f + 1.2f * (float)(x >> 8) * (1.0f / 16777216.0f);
				out.duty[k][p] = ((x & 15u) == 0u) ? __builtin_nanf("") : d;
				out.enable[k][p] = ((x >> 4) & 7u) != 0u;
			}
		const uint32_t irq = save_and_disable_interrupts();
		const uint32_t t0 = *cyc;
		smol_pwm_prepare(&out, &cc, h);
		const uint32_t t1 = *cyc;
		restore_interrupts(irq);
		c_min = (t1 - t0 < c_min) ? t1 - t0 : c_min;
		c_sum += t1 - t0;
		for (size_t k = 0; k < SMOL_SERVO_PWM_PER_LOOP; ++k)
			for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
				const uint32_t w = _bench_cc_ref(out.duty[k][p], out.enable[k][p]);
				const uint16_t hv = out.enable[k][p] ? (uint16_t)(w & 0xffffu) : ISENSE_CC_OFF;
				n_bad += ((cc.word[k][p] != w) || (h[k][p] != hv)) ? 1u : 0u;
			}
	}
	info_println("loop_bench: PWM prepare and cc history slot, %u loops: cycles min / mean %u / %.1f, values not equal to the reference %u",
		(unsigned)n, (unsigned)c_min, (double)c_sum / (double)n, (unsigned)n_bad);
}

/**
 * Bench (core 0, interrupts off, DWT cycles): the current sample pass of the loop, old (volts, zero, then the table calls) and new (_isense_pass, ADC counts, loop form of the table),
 * n random cc histories and ADC counts, with the zero calibration and the table of the board. Run 1: the table in the file form, the old code (cycles, outputs).
 * Run 2: the loop form, the new code on the same inputs (cycles, the largest difference). The driver is in flash: only the 2 timed functions are in RAM.
 */
void smol_servo_loop_bench(uint32_t n) {
	_bench_prepare(n);
	uint16_t h[3][SMOL_SERVO_PWM_PER_LOOP][SMOL_SERVO_PHASES];
	uint16_t counts[SMOL_SERVO_PHASES][2];
	float a0[SMOL_SERVO_PHASES][2], a1[SMOL_SERVO_PHASES][2];
	smol_isense_sel_t s0, s1;
	if (smol_servo_loop_bridge_switches()) {
		warn_println("loop_bench: not while the bridge switches");
		return;
	}
	const bool table = _cal_tab;
	if (!_cal_valid) {
		warn_println("loop_bench: no zero calibration");
		return;
	}
	volatile uint32_t* const cyc = (volatile uint32_t*)0xE0001004u;
	*(volatile uint32_t*)0xE000EDFCu |= (1u << 24); // DEMCR TRCENA
	*(volatile uint32_t*)0xE0001000u |= 1u; // DWT CYCCNTENA
	uint32_t c_min[2] = {UINT32_MAX, UINT32_MAX};
	uint64_t c_sum[2] = {0, 0};
	float d_max = 0.0f, d_sum = 0.0f;
	uint32_t n_sel = 0u, n_d = 0u;
	// one pass for each input: the old code with the file form, then the new code with the loop form (unfold and fold are outside the timed part)
	uint32_t x = 12345u;
	for (uint32_t it = 0; it < n; ++it) {
		_bench_input(&x, h, counts);
		_cal_tab = false;
		__dmb();
		smol_isense_cal_unfold();
		uint32_t irq = save_and_disable_interrupts();
		uint32_t t0 = *cyc;
		_bench_old(h, counts, table, &s0, a0);
		uint32_t t1 = *cyc;
		restore_interrupts(irq);
		_cal_fold();
		irq = save_and_disable_interrupts();
		uint32_t t2 = *cyc;
		_bench_new(h, counts, table, &s1, a1);
		uint32_t t3 = *cyc;
		restore_interrupts(irq);
		const uint32_t c[2] = {t1 - t0, t3 - t2};
		for (int i = 0; i < 2; ++i) {
			c_min[i] = (c[i] < c_min[i]) ? c[i] : c_min[i];
			c_sum[i] += c[i];
		}
		for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
			if ((s0.ok[p] != s1.ok[p]) || memcmp(s0.cc[p], s1.cc[p], sizeof(s0.cc[p])))
				++n_sel;
			for (size_t j = 0; j < 2; ++j) {
				const float d = fabsf(a1[p][j] - a0[p][j]);
				d_max = (d > d_max) ? d : d_max;
				d_sum += d;
				++n_d;
			}
		}
	}
	info_println("loop_bench: %u passes, table %s, zero cal %s: cycles min / mean: old %u / %.1f, new %u / %.1f. Current difference max %.3f mA, mean %.3f mA, selection differences %u",
		(unsigned)n, table ? "on" : "off", _cal_valid ? "valid" : "not valid", (unsigned)c_min[0], (double)c_sum[0] / (double)n, (unsigned)c_min[1], (double)c_sum[1] / (double)n,
		1e3 * (double)d_max, 1e3 * (double)d_sum / (double)n_d, (unsigned)n_sel);
}
#endif

/**
 * Current sense zero calibration (state ZERO_CAL).
 *
 * The TMC6200 amplifier offset scales with the gain, so a new calibration is necessary at each power-up and after each gain change (datasheet 6.2). DRV_EN must be low: then no current flows, and each ADC sample is the zero of its channel.
 * Core 0 clears the sums and the loop count, then requests ZERO_CAL. Core 1 skips some loops for the ADC and the amplifier to settle, then adds up the 6 samples (3 phases, counter 0 and TOP). It adds the ADC counts and their squares in integer sums (uint32, uint64), so that the sums are exact. Float sums of the squares lost the variance: the variance is a small difference of 2 large numbers (a channel at 2.03 V gave sigma 0, notes/terminal-a-table-2026-12-05.md 19). After ZERO_CAL_LOOPS, core 1 goes to ZERO_CAL_DONE. Core 0 then evaluates the sums (_zero_cal_evaluate) and requests OFF.
 */
// loops to skip at the start (10 ms)
#define ZERO_CAL_SKIP_LOOPS (200u)
// loops to average (approx. 205 ms)
#define ZERO_CAL_SAMPLE_LOOPS (4096u)
#define ZERO_CAL_LOOPS (ZERO_CAL_SKIP_LOOPS + ZERO_CAL_SAMPLE_LOOPS)
// permitted amplifier input offset. The datasheet (6, 6.2.1) gives "a few to a few 10mV" for VINOFS. The output offset is VINOFS times the gain.
#define ZERO_CAL_MAX_INPUT_OFFSET_V (0.05f)
// permitted standard deviation of the samples of one zero
#define ZERO_CAL_MAX_SIGMA_V (0.02f)

// core 0 clears them in OFF, core 1 writes them in ZERO_CAL. ADC counts (12 bit): the sum is at most 4096 * 4095 (uint32), the sum of the squares at most 4096 * 4095^2 (uint64).
static uint32_t _zero_sum[SMOL_SERVO_PHASES][2];
static uint64_t _zero_sum_sq[SMOL_SERVO_PHASES][2];
static uint32_t _zero_cal_loops = 0;

/**
 * One loop of ZERO_CAL, core 1. Returns true when the sums are complete.
 */
static bool __not_in_flash_func(_zero_cal_step)(const uint16_t counts[SMOL_SERVO_PHASES][2]) {
	uint32_t n = _zero_cal_loops;
	if (n >= ZERO_CAL_SKIP_LOOPS) {
		for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
			for (size_t j = 0; j < 2; ++j) {
				const uint32_t c = counts[p][j];
				_zero_sum[p][j] += c;
				_zero_sum_sq[p][j] += (uint64_t)(c * c);
			}
		}
	}
	_zero_cal_loops = n + 1;
	return n + 1 >= ZERO_CAL_LOOPS;
}

/**
 * Bridge PWM test pattern (state PWM_TEST), for a scope on the PWM and EN pins. All 3 half bridges switch with the same duty (no differential voltage), 94/88/82 % in the 3 PWM periods of a loop. It does not need the TMC6200 enabled. With DRV_EN high, the bridge outputs switch, too.
 */
static const float __not_in_flash("loop") _pwm_test_duty[SMOL_SERVO_PWM_PER_LOOP] = {0.94f, 0.88f, 0.82f};

/**
 * Overcurrent check with the calibration from core 0. Positive current flows into the motor terminal.
 * The valid samples of this loop (smol_isense_check_a): both valid, the smaller of the 2 magnitudes (a switching spike can affect one sample), else the valid sample.
 * amps: the corrected samples of the loop (_isense_pass), with the PWM ripple (the instantaneous current).
 */
static bool __not_in_flash_func(_overcurrent)(const float amps[SMOL_SERVO_PHASES][2]) {
	if (!_cal_valid)
		return false;
	for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
		float a = smol_isense_check_a(amps[p], NULL, _isense_sel.ok[p]);
		if (a > SMOL_ISENSE_FAULT_A) {
			_fault_phase = p;
			_fault_a = a;
			return true;
		}
	}
	return false;
}

void __not_in_flash_func(smol_servo_loop_irq_handler)(void) {
#ifdef DEBUG_LOOP_IRQ_WITH_GPIO
	gpio_out_put_fast(DEBUG_LOOP_IRQ_WITH_GPIO, 1);
#endif
	// only execute on core 1
	assert_fast(get_core_num() == 1);
#ifdef DEBUG_USB_TIME_TEST
	smol_usb_time_test_probe(SMOL_USB_TIME_TEST_CORE1_ISR);
#endif
	irq_clear(_loop_irq_number);

	/**
	 * Fill previously computed PWM values with some assumptions about latency:
	 *        0     1     2     3     4     5     6     7 ...
	 * PHASE: 0     1     2     0     1     2     0     1
	 * PWM:   |w    |w    |w    |w    |w    |w    |w    |w
	 * LOOP:   |w------|         |w------|         |w------|
	 * 
	 * The LOOP might execute up to almost the end of the 3rd phase, and PWM values will be latched in an interrupt callback, so the callback at PH[0] will latch values for PH[1]. Since the PWM IRQ is higher priority than the servo loop, the  next value to apply that is written out at the beginning of LOOP is for PH[2].
	 * 
	 * Thus, we have a 5 PWM cycle latency from sampling sensor inputs to applying PWM signals.
	 */

	smol_pwm_fill(&_bridge_cc, 2);

	/**
	 * There are a few things to sample at the beginning of the loop to have available.
	 * - `now_clocks` current PWM wrap sytem timestamp
	 * - magnetic encoder reads
	 * - current sensor reads
	 * The sample ages are constants of the hardware timing (smol_servo_loop_timing), the loop does not measure them.
	 */

	// ADC values are at highest sample rate, so do that first
	uint16_t isense_counts[SMOL_SERVO_PHASES][2];
	smol_adc_get_isense_counts(isense_counts);

	uint32_t now_clocks = _timer1_sample_dma_buf[0];
	_loop_start_clocks = now_clocks;

	uint32_t mag_reading_values[2];
	smol_mag_get_reading_values(mag_reading_values);
	// mag_period: the ANGLEUNC changes for the sample period fit (only while a recording is active)
	smol_mag_period_record(mag_reading_values, now_clocks);
	SMOL_LOOP_GPIO_MARK();

	/**
	 * This is our core servo loop. We need to figure out what the next set of 3 PWM cycles should look like.
	 * The state (calibration, identification, control) calculates _bridge_out. The end of this loop converts it to _bridge_cc (smol_pwm_prepare), and the next loop copies that to the PWM with smol_pwm_fill().
	 */
	smol_loop_state_t req = _req_state;
	if (req != _req_taken) {
		_req_taken = req;
		_state = req;
		if ((req == SMOL_LOOP_MOTOR_ID) || (req == SMOL_LOOP_CONTROL))
			for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p)
				for (size_t j = 0; j < 4; ++j)
					_sel_n[p][j] = 0u;
	}
	smol_loop_state_t state = _state;
	// the valid current samples of this loop (all states that switch the bridge use them) and the corrected current samples, for all later stages.
	// No offset table in the id_cal sweep (it measures the table), and not after cal_use 0.
	float amps[SMOL_SERVO_PHASES][2];
	const uint32_t w = _cc_w;
	_isense_pass(_cc_ring[w], _cc_ring[(w == 2u) ? 0u : w + 1u], isense_counts, _cal_tab && _cal_use && ((state != SMOL_LOOP_MOTOR_ID) || smol_motor_id_uses_isense_cal()), &_isense_sel, amps);
	if ((state == SMOL_LOOP_MOTOR_ID) || (state == SMOL_LOOP_CONTROL))
		for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p)
			_sel_n[p][_isense_sel.ok[p]] += 1u;
	SMOL_LOOP_GPIO_MARK();
	switch (state) {
		case SMOL_LOOP_ZERO_CAL:
			smol_bridge_out_off(&_bridge_out);
			if (_zero_cal_step(isense_counts)) {
				__dmb(); // the non-volatile sums must be in memory before core 0 sees ZERO_CAL_DONE and reads them
				_state = SMOL_LOOP_ZERO_CAL_DONE;
			}
			break;
		case SMOL_LOOP_MOTOR_ID: {
			// [1] is the newer angle reading (approx. 25 us before the loop start, see smol_servo_mag.c)
			smol_motor_id_set_mag(mag_reading_values[1]);
			smol_motor_id_step_t r = smol_motor_id_step(amps, &_isense_sel, &_bridge_out);
			if (r != SMOL_MOTOR_ID_RUN) {
				// an abort switches the bridge off at once, a normal end in the next loop
				if (r == SMOL_MOTOR_ID_ABORT)
					smol_pwm_all_off();
				__dmb(); // the sums must be in memory before core 0 sees MOTOR_ID_DONE and reads them
				_state = SMOL_LOOP_MOTOR_ID_DONE;
			}
			break;
		}
		case SMOL_LOOP_CONTROL: {
			// FOC servo (smol_foc.c). It switches the bridge off itself after a fault, and core 0 then requests OFF.
			smol_foc_step(amps, &_isense_sel, &_bridge_out, mag_reading_values[1]);
			break;
		}
		case SMOL_LOOP_PWM_TEST:
			for (size_t k = 0; k < SMOL_SERVO_PWM_PER_LOOP; ++k) {
				for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
					_bridge_out.duty[k][p] = _pwm_test_duty[k];
					_bridge_out.enable[k][p] = true;
				}
			}
			break;
		case SMOL_LOOP_OFF:
		case SMOL_LOOP_ZERO_CAL_DONE:
		case SMOL_LOOP_MOTOR_ID_DONE:
		case SMOL_LOOP_FAULT:
		default:
			smol_bridge_out_off(&_bridge_out);
			break;
	}

	/**
	 * Overcurrent in the states that switch the bridge: bridge off, state FAULT.
	 * Not in ZERO_CAL: the bridge is off, and core 0 writes the calibration at the end of ZERO_CAL. Thus core 1 never reads the calibration while core 0 writes it, and the read needs no barrier.
	 */
	SMOL_LOOP_GPIO_MARK();
	if (_switches_bridge(state) && _overcurrent(amps)) {
		smol_pwm_all_off();
		smol_bridge_out_off(&_bridge_out);
		// the fault values and _state are volatile, thus the compiler keeps their order. Core 0 uses the values only for the log.
		_state = SMOL_LOOP_FAULT;
	}

	// after all changes of _bridge_out: the CC words for the fill of the next loop, and the cc for the current sense table
	smol_pwm_prepare(&_bridge_out, &_bridge_cc, _cc_ring[w]);
	_cc_w = (w == 2u) ? 0u : w + 1u;
	SMOL_LOOP_GPIO_MARK();

	uint32_t end_delay = _end_delay_clocks;
	if (end_delay > 0)
		busy_wait_at_least_cycles(end_delay);
	if (_end_stat_reset) {
		_end_min = UINT32_MAX;
		_end_max = 0;
		_end_n = 0;
		_end_sum = 0;
		_end_stat_reset = false;
	}
	if ((state == SMOL_LOOP_MOTOR_ID) || (state == SMOL_LOOP_CONTROL)) {
		uint32_t dt_end = smol_time32(timer1_hw) - now_clocks;
		if (dt_end < _end_min)
			_end_min = dt_end;
		if (dt_end > _end_max)
			_end_max = dt_end;
		_end_sum += dt_end;
		_end_n += 1;
	}

	/**
	 * Overrun check: the loop IRQ is pending again at the loop end, thus this loop took longer than the loop period. The next loop would start late
	 * (the ADC read then gets samples of other periods, and a loop can be lost). Bridge off first: all half bridges off now (PWM and the CC buffers),
	 * and the CC words of the next fill are zero, thus a continue in the debugger does not switch the bridge on again. State FAULT: core 0 disables
	 * the TMC6200 and logs the overrun if core 1 stops at the breakpoint (without a debugger: HardFault, then lockup in _exception_dummy_handler).
	 */
	if (irq_get_pending_fast(_loop_irq_number)) {
		smol_pwm_all_off();
		for (size_t k = 0; k < SMOL_SERVO_PWM_PER_LOOP; ++k)
			for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p)
				_bridge_cc.word[k][p] = 0u;
		smol_bridge_out_off(&_bridge_out);
		_fault_overrun = true;
		_state = SMOL_LOOP_FAULT;
		__breakpoint();
	}
#ifdef DEBUG_LOOP_IRQ_WITH_GPIO
	gpio_out_put_fast(DEBUG_LOOP_IRQ_WITH_GPIO, 0);
#endif
}


int smol_servo_loop_set_end_delay(uint32_t clocks) {
	if (clocks > SMOL_SERVO_LOOP_END_DELAY_MAX_CLOCKS)
		return -1;
	_end_delay_clocks = clocks;
	_end_stat_reset = true;
	smol_adc_irq_time_reset();
	return 0;
}

void smol_servo_loop_print_end_delay(void) {
	uint32_t n = _end_n;
	if (n == 0) {
		info_println("loop end delay %" PRIu32 " clocks, no MOTOR_ID loops", _end_delay_clocks);
		return;
	}
	float k = 1e6f / (float)SMOL_SERVO_LOOP_FREQ_HZ / (float)SMOL_SERVO_LOOP_PERIOD_CLOCKS;
	info_println("loop end delay %" PRIu32 " clocks, loop end after the wrap: min %.3f mean %.3f max %.3f us (%" PRIu32 " loops)", _end_delay_clocks, k * (float)_end_min, k * (float)((double)_end_sum / (double)n), k * (float)_end_max, n);
	smol_adc_print_irq_timing();
}

uint32_t __not_in_flash_func(smol_servo_loop_wrap_clocks)(void) {
	return *(volatile uint32_t*)&_timer1_sample_dma_buf[0];
}

uint32_t __not_in_flash_func(smol_servo_loop_start_clocks)(void) {
	return _loop_start_clocks;
}

#define LOOP_CLK_HZ ((double)SMOL_SERVO_LOOP_FREQ_HZ * (double)SMOL_SERVO_LOOP_PERIOD_CLOCKS)

void smol_servo_edge_delay(smol_edge_delay_t* d) {
	const double t_clk = 1e9 / TMC_FCLK_HZ;
	const double clocks = TMC_EDGE_LOGIC_CLOCKS + (double)smol_drv_bbmclks();
	// the clock error is the same for all counted clocks: uniform +-TMC_FCLK_TOL
	const double s_clk = clocks * t_clk * TMC_FCLK_TOL / sqrt(3.0);
	d->mean_ns = (float)(clocks * t_clk + TMC_EDGE_ANALOG_NS);
	d->sd_ns = (float)sqrt(s_clk * s_clk + TMC_EDGE_ANALOG_SD_NS * TMC_EDGE_ANALOG_SD_NS);
	d->jitter_ns = (float)(t_clk / sqrt(12.0));
}

void smol_servo_loop_timing(smol_loop_timing_t* t) {
	int32_t ages[2];
	smol_mag_get_reading_ages_ns(ages);
	t->enc_age_ns = ages[1];
	for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
		const int32_t c = SMOL_SERVO_LOOP_PERIOD_CLOCKS - (int32_t)p * SMOL_SERVO_BRIDGE_PWM_PERIOD_CLOCKS - SMOL_SERVO_BRIDGE_PWM_PERIOD_CLOCKS / 4 - SMOL_SERVO_ADC_HOLD_DELAY_COUNT;
		t->i_age_ns[p] = (int32_t)(1e9 * (double)c / LOOP_CLK_HZ + 0.5);
	}
	smol_edge_delay_t e;
	smol_servo_edge_delay(&e);
	t->edge_ns = e.mean_ns;
	t->edge_sd_ns = e.sd_ns;
	t->edge_jitter_ns = e.jitter_ns;
	t->u_time_ns = (int32_t)(1e9 * (double)(5 * SMOL_SERVO_BRIDGE_PWM_PERIOD_CLOCKS + 3 * SMOL_SERVO_BRIDGE_PWM_PERIOD_CLOCKS / 2) / LOOP_CLK_HZ + (double)e.mean_ns + 0.5);
	t->u_time_sd_ns = e.sd_ns;
}

void smol_servo_loop_print_timing(void) {
	smol_loop_timing_t lt;
	smol_servo_loop_timing(&lt);
	const double ti = (lt.i_age_ns[0] + lt.i_age_ns[1] + lt.i_age_ns[2]) / 3.0;
	info_println("loop timing (t = 0: the loop PWM wrap): encoder age %.2f us, output time %.2f us (sd %.1f ns). Current ages A B C: %.2f %.2f %.2f us (mean %.2f)",
		1e-3 * lt.enc_age_ns, 1e-3 * lt.u_time_ns, (double)lt.u_time_sd_ns, 1e-3 * lt.i_age_ns[0], 1e-3 * lt.i_age_ns[1], 1e-3 * lt.i_age_ns[2], 1e-3 * ti);
	info_println("loop timing: terminal edge delay %.1f ns after the PWM compare (TMC6200 model: (%.1f + BBMCLKS %" PRId32 ") clocks at %.1f MHz + %.0f ns), sd %.1f ns (clock +-%.0f %%, analog %.1f ns), jitter of each edge sd %.1f ns",
		(double)lt.edge_ns, TMC_EDGE_LOGIC_CLOCKS, smol_drv_bbmclks(), 1e-6 * TMC_FCLK_HZ, TMC_EDGE_ANALOG_NS, (double)lt.edge_sd_ns, 100.0 * TMC_FCLK_TOL, TMC_EDGE_ANALOG_SD_NS, (double)lt.edge_jitter_ns);
	info_println("loop timing: current frame advance (encoder age - mean current age) %.2f us, output frame advance (encoder age + output time) %.2f us",
		1e-3 * (lt.enc_age_ns - ti), 1e-3 * (lt.enc_age_ns + lt.u_time_ns));
	// copy: core 1 can write during the print
	uint32_t sn[SMOL_SERVO_PHASES][4];
	for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p)
		for (size_t j = 0; j < 4; ++j)
			sn[p][j] = _sel_n[p][j];
	info_println("loop timing: current samples (smol_isense_sel.h; a sample alone is %.2f us earlier (sample 0) or later (sample 1) than the mean sample time), loops since the last start of MOTOR_ID or CONTROL, both / sample 0 / sample 1 / none: A %" PRIu32 " %" PRIu32 " %" PRIu32 " %" PRIu32 ", B %" PRIu32 " %" PRIu32 " %" PRIu32 " %" PRIu32 ", C %" PRIu32 " %" PRIu32 " %" PRIu32 " %" PRIu32,
		1e6 * (double)SMOL_ISENSE_SAMPLE_DT_S, sn[0][3], sn[0][1], sn[0][2], sn[0][0], sn[1][3], sn[1][1], sn[1][2], sn[1][0], sn[2][3], sn[2][1], sn[2][2], sn[2][0]);
}

// the matrices C (2 x 3) and M (3 x 2) of the current transform on the terminal index
static void _skew_cm(bool three, uint32_t ta, uint32_t tb, uint32_t tc, double C[2][3], double M[3][2]) {
	for (int r = 0; r < 2; ++r)
		for (int p = 0; p < 3; ++p)
			C[r][p] = M[p][r] = 0.0;
	if (three) {
		C[0][ta] = 2.0 / 3.0; C[0][tb] = -1.0 / 3.0; C[0][tc] = -1.0 / 3.0;
		C[1][tb] = 0.57735026919; C[1][tc] = -0.57735026919;
		M[ta][0] = 1.0;
		M[tb][0] = -0.5; M[tb][1] = 0.86602540378;
		M[tc][0] = -0.5; M[tc][1] = -0.86602540378;
	}
	else {
		C[0][ta] = 2.0 / 3.0; C[0][tb] = -1.0 / 3.0; C[0][tc] = -1.0 / 3.0;
		C[1][tc] = 2.0 / 3.0; C[1][tb] = -1.0 / 3.0; C[1][ta] = -1.0 / 3.0;
		M[ta][0] = 1.0;
		M[tc][1] = 1.0;
		M[tb][0] = -1.0; M[tb][1] = -1.0;
	}
}

void smol_servo_loop_skew_terms(bool three, uint32_t ta, uint32_t tb, uint32_t tc, float ep[SMOL_SERVO_PHASES][4]) {
	double C[2][3], M[3][2];
	_skew_cm(three, ta, tb, tc, C, M);
	for (int p = 0; p < 3; ++p) {
		// C[:, p] M[p, :] J for a skew of 1 s of terminal p, J: [x y; z w] J = [y -x; w -z]
		ep[p][0] = (float)(C[0][p] * M[p][1]);
		ep[p][1] = (float)-(C[0][p] * M[p][0]);
		ep[p][2] = (float)(C[1][p] * M[p][1]);
		ep[p][3] = (float)-(C[1][p] * M[p][0]);
	}
}

void smol_servo_loop_skew_matrix(bool three, uint32_t ta, uint32_t tb, uint32_t tc, double t_ref_age_ns, float e[4]) {
	smol_loop_timing_t lt;
	smol_servo_loop_timing(&lt);
	// C (2 x 3) and M (3 x 2) on the terminal index, D = diag(skew), E = C D M J, J = [0 -1; 1 0] (d i12 / dt = w_e J i12)
	double C[2][3], M[3][2];
	_skew_cm(three, ta, tb, tc, C, M);
	double cdm[2][2] = {{0}};
	for (int r = 0; r < 2; ++r)
		for (int c = 0; c < 2; ++c)
			for (int p = 0; p < 3; ++p)
				// skew of terminal p: sample time minus the reference time = t_ref_age - age_p
				cdm[r][c] += C[r][p] * 1e-9 * (t_ref_age_ns - (double)lt.i_age_ns[p]) * M[p][c];
	// times J: [x y; z w] J = [y -x; w -z]
	e[0] = (float)cdm[0][1];
	e[1] = (float)-cdm[0][0];
	e[2] = (float)cdm[1][1];
	e[3] = (float)-cdm[1][0];
}

uint32_t smol_servo_loop_end_delay(void) {
	return _end_delay_clocks;
}

void smol_irq_init(void) {
	assert(get_core_num() == 1);

	_loop_irq_number = user_irq_claim_unused(true);

	irq_set_exclusive_handler(_loop_irq_number, smol_servo_loop_irq_handler);

	irq_set_priority(ADC_IRQ, SMOL_ADC_IRQ_PRIORITY);
	irq_set_priority(BRIDGE_PWM_WRAP_IRQ, SMOL_PWM_IRQ_PRIORITY);
	irq_set_priority(_loop_irq_number, SMOL_LOOP_IRQ_PRIORITY);

	irq_set_enabled(_loop_irq_number, true);
	irq_set_enabled(ADC_IRQ, true);
	irq_set_enabled(BRIDGE_PWM_WRAP_IRQ, true);

}

static void __not_in_flash_func(_exception_dummy_handler)(void) {
 assert_fast(0);
}

static void _timer1_sample_dma_init(void) {
	assert(get_core_num() == 1);

	/**
	 * Ok, so how do we actually read that 64 bit timer correctly from an interrupt?
	 * 
	 * The registers come in [H,L] pairs, but we have to read the L registers first. To make this work via DMA, we thus have to have a READ RING config. However, that leaves us with having to reset the write address after every transfer.
	 * 
	 * OR... we only use DMA for the lower 32 bits. At 150MHz, the wrap around time is ~28s which is plenty for short term deltas, and additionally we can always reconstruct the full time with the help of a close software 64bit read.
	 */

	_timer1_sample_dma_channel = dma_claim_unused_channel(true);

	dma_channel_config_t config = dma_channel_get_default_config(_timer1_sample_dma_channel);

	channel_config_set_transfer_data_size(&config, DMA_SIZE_32);
	channel_config_set_read_increment(&config, false);
	channel_config_set_write_increment(&config, false);
	channel_config_set_dreq(&config, pwm_get_dreq(PWMA_SLICE));
	// do not chain to other channel
	channel_config_set_chain_to(&config, _timer1_sample_dma_channel);
	channel_config_set_enable(&config, true);
	channel_config_set_high_priority(&config, true);

    dma_channel_configure(
    	_timer1_sample_dma_channel, 
    	&config, 
    	_timer1_sample_dma_buf, 
    	&timer1_hw->timerawl,
    	dma_encode_endless_transfer_count(),
    	true
    );

}

void smol_servo_loop_init(void) {

	for (size_t i = 0; i < PICO_NUM_VTABLE_IRQS; ++i) {
		int prio = irq_get_priority(i);
		assert(prio > 1);
	}

	// NOTE: initially this was for debugging, now it's for catching XIP accesses post init.
	for (size_t i = MIN_EXCEPTION_NUM; i < MAX_EXCEPTION_NUM; ++i) {
		exception_set_exclusive_handler(i, _exception_dummy_handler);
		// int prio = exception_get_priority(i);
		// assert(prio > 1);
	}

	_timer1_sample_dma_init();

#ifdef DEBUG_LOOP_IRQ_WITH_GPIO
	// output for the loop IRQ timing, see smol_servo_loop_irq_handler()
	gpio_init(DEBUG_LOOP_IRQ_WITH_GPIO);
	gpio_set_dir(DEBUG_LOOP_IRQ_WITH_GPIO, true);
#endif

	smol_mag_init();
	smol_adc_init();
	smol_pwm_init();
	smol_irq_init();
}

/**
 * Core 0 part
 */
static const char* const _state_names[SMOL_LOOP_NUM_STATES] = {
	[SMOL_LOOP_OFF] = "off",
	[SMOL_LOOP_ZERO_CAL] = "zero_cal",
	[SMOL_LOOP_ZERO_CAL_DONE] = "zero_cal_done",
	[SMOL_LOOP_MOTOR_ID] = "motor_id",
	[SMOL_LOOP_MOTOR_ID_DONE] = "motor_id_done",
	[SMOL_LOOP_CONTROL] = "control",
	[SMOL_LOOP_PWM_TEST] = "pwm_test",
	[SMOL_LOOP_FAULT] = "fault",
};

// states that need the TMC6200 enabled and a valid zero calibration
static bool _drives_bridge(smol_loop_state_t state) {
	return (state == SMOL_LOOP_MOTOR_ID) || (state == SMOL_LOOP_CONTROL);
}

const char* smol_servo_loop_state_name(smol_loop_state_t state) {
	return (state < SMOL_LOOP_NUM_STATES) ? _state_names[state] : "?";
}

smol_loop_state_t smol_servo_loop_state_from_name(const char* name) {
	for (size_t i = 0; i < SMOL_LOOP_NUM_STATES; ++i) {
		if (0 == strcmp(_state_names[i], name))
			return (smol_loop_state_t)i;
	}
	return SMOL_LOOP_NUM_STATES;
}

// in RAM: core 1 code can call it, too
bool smol_servo_loop_bridge_switches(void) {
	smol_loop_state_t s = smol_servo_loop_state();
	return (s == SMOL_LOOP_MOTOR_ID) || (s == SMOL_LOOP_CONTROL) || (s == SMOL_LOOP_PWM_TEST);
}

smol_loop_state_t __not_in_flash_func(smol_servo_loop_state)(void) {
	return _state;
}

bool smol_servo_loop_request_pending(void) {
	// _req_taken is written only by core 1 (non-volatile there). Read it once here through a volatile access.
	return _req_state != *(volatile smol_loop_state_t*)&_req_taken;
}

int smol_servo_loop_request_state(smol_loop_state_t state) {
	const char* name = smol_servo_loop_state_name(state);
	if (!_loop_started) {
		err_println("loop state %s: the servo loop has not started yet (it starts at boot)", name);
		return -1;
	}
	if ((state >= SMOL_LOOP_NUM_STATES) || (state == SMOL_LOOP_ZERO_CAL_DONE) || (state == SMOL_LOOP_MOTOR_ID_DONE) || (state == SMOL_LOOP_FAULT)) {
		err_println("loop state %s: not possible, only the loop sets it", name);
		return -1;
	}
	if ((_state == SMOL_LOOP_FAULT) && (state != SMOL_LOOP_OFF)) {
		err_println("loop state %s: fault, request off first (stop)", name);
		return -1;
	}
	if ((state == SMOL_LOOP_ZERO_CAL) && smol_drv_is_enabled()) {
		err_println("loop state %s: the TMC6200 is enabled, set DRV_EN low first", name);
		return -1;
	}
	if (_drives_bridge(state)) {
		if (!smol_drv_is_enabled()) {
			err_println("loop state %s: the TMC6200 is not enabled (drv_en)", name);
			return -1;
		}
		if (!_cal_valid) {
			err_println("loop state %s: no valid current sense zero calibration", name);
			return -1;
		}
	}
	if (state == SMOL_LOOP_ZERO_CAL) {
		// OFF for 2 loops, then clear the calibration data. No bridge state runs: the TMC6200 is disabled.
		_req_state = SMOL_LOOP_OFF;
		busy_wait_us_32(2 * 1000000 / SMOL_SERVO_LOOP_FREQ_HZ);
		_cal_valid = false;
		for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
			for (size_t j = 0; j < 2; ++j) {
				_zero_sum[p][j] = 0u;
				_zero_sum_sq[p][j] = 0u;
			}
		}
		_zero_cal_loops = 0;
		__dmb(); // the cleared non-volatile sums and count must be in memory before core 1 sees the ZERO_CAL request
		info_println("isense zero calibration: start, gain %.0f, %u samples", smol_drv_isense_gain(), ZERO_CAL_SAMPLE_LOOPS);
	}
	_req_state = state;
	dbg_println("loop state request %s", name);
	return 0;
}

/**
 * Zero calibration, core 0 part: mean and standard deviation of the sums, limit check, then the calibration for the loop.
 */
static void _zero_cal_evaluate(void) {
	const uint64_t n = ZERO_CAL_SAMPLE_LOOPS;
	const float gain = smol_drv_isense_gain();
	const float max_offset_v = ZERO_CAL_MAX_INPUT_OFFSET_V * gain;
	bool ok = true;
	float zero[SMOL_SERVO_PHASES][2], zero16[SMOL_SERVO_PHASES][2];
	for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p) {
		float sigma[2];
		for (size_t j = 0; j < 2; ++j) {
			// the sums are in ADC counts. n^2 var = n sum(c^2) - sum(c)^2, exact in uint64 (at most 4096^2 * 4095^2), and not negative.
			const uint64_t s = _zero_sum[p][j];
			const uint64_t n2var = n * _zero_sum_sq[p][j] - s * s;
			const float var = (float)((double)n2var / (double)(n * n));
			// counts from the nominal zero
			const float mean_c = (float)((double)s / (double)n - (double)ISENSE_ZERO_COUNTS);
			zero16[p][j] = 16.0f * (ISENSE_ZERO_COUNTS + mean_c);
			const float mean_d = mean_c * ISENSE_V_PER_COUNT;
			sigma[j] = sqrtf(var) * ISENSE_V_PER_COUNT;
			zero[p][j] = VSENSE_NOMINAL_ZERO_V + mean_d;
			if ((fabsf(mean_d) > max_offset_v) || (sigma[j] > ZERO_CAL_MAX_SIGMA_V))
				ok = false;
		}
		// input offset: the output offset divided by the gain
		info_println("isense zero phase %u: counter 0 %.4f V (sigma %.4f V), TOP %.4f V (sigma %.4f V), input offset %.1f mV",
			(unsigned)p, zero[p][0], sigma[0], zero[p][1], sigma[1], 1000.0f * (0.5f * (zero[p][0] + zero[p][1]) - VSENSE_NOMINAL_ZERO_V) / gain);
	}
	if (!ok) {
		err_println("isense zero calibration: failed, permitted %.4f V +- %.3f V (input offset %.0f mV x gain %.0f), sigma max %.3f V",
			VSENSE_NOMINAL_ZERO_V, max_offset_v, 1000.0f * ZERO_CAL_MAX_INPUT_OFFSET_V, gain, ZERO_CAL_MAX_SIGMA_V);
		return;
	}
	for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p)
		for (size_t j = 0; j < 2; ++j) {
			_cal_zero_v[p][j] = zero[p][j];
			_cal_zero16[p][j] = zero16[p][j];
		}
	// positive current: into the motor terminal. The output falls for a positive current: CUR = VOFS - gain * (R * I + VINOFS) (TMC6200 datasheet 6). The pulse test on the bench agrees.
	_cal_amps_per_volt = -1.0f / (gain * ISENSE_R);
	_cal_volts_per_amp = -(gain * ISENSE_R);
	_cal_amps_per_c16 = (ISENSE_V_PER_COUNT / 16.0f) * _cal_amps_per_volt;
	// the offset table in the loop form with the new zero
	_cal_fold();
	__dmb(); // the non-volatile zeros and scale must be in memory before core 1 sees _cal_valid
	_cal_valid = true;
	info_println("isense zero calibration: done");
}

/**
 * Core 0 main loop: act on the states that the loop advanced to.
 */
static void _core0_run(void) {
	// nothing to do before the start, or when OFF is requested
	if (!_loop_started || (_req_state == SMOL_LOOP_OFF))
		return;

	smol_loop_state_t state = _state;
	switch (state) {
		case SMOL_LOOP_ZERO_CAL_DONE:
			__dmb(); // the non-volatile sums must be read after the ZERO_CAL_DONE read, not earlier by the compiler or the CPU
			_zero_cal_evaluate();
			smol_servo_loop_request_state(SMOL_LOOP_OFF);
			break;
		case SMOL_LOOP_MOTOR_ID_DONE:
			smol_motor_id_evaluate();
			smol_servo_loop_request_state(SMOL_LOOP_OFF);
			break;
		case SMOL_LOOP_FAULT:
			// the loop switched the bridge off. Switch the power stage off, too.
			smol_drv_disable();
			if (_fault_overrun)
				err_println("loop fault in state %s: loop overrun (the loop IRQ was pending again at the loop end), bridge off, TMC6200 disabled", smol_servo_loop_state_name(_req_state));
			else
				err_println("loop fault in state %s: overcurrent phase %u, %.2f A (limit %.1f A), TMC6200 disabled",
					smol_servo_loop_state_name(_req_state), (unsigned)_fault_phase, _fault_a, SMOL_ISENSE_FAULT_A);
			_fault_overrun = false;
			smol_servo_loop_request_state(SMOL_LOOP_OFF);
			break;
		case SMOL_LOOP_MOTOR_ID:
		case SMOL_LOOP_CONTROL:
			if (!smol_drv_is_enabled()) {
				// for example smol_drv_run() after a FAULT pin
				err_println("loop state %s: the TMC6200 was disabled", smol_servo_loop_state_name(state));
				smol_servo_loop_request_state(SMOL_LOOP_OFF);
			}
			break;
		default:
			break;
	}
}

void smol_servo_loop_print_state(void) {
	info_println("loop state %s, zero calibration %s, TMC6200 %s",
		smol_servo_loop_state_name(_state), _cal_valid ? "valid" : "not valid", smol_drv_is_enabled() ? "enabled" : "disabled");
}

bool smol_servo_loop_isense_zero_is_busy(void) {
	// core 0 requests OFF after the evaluation
	return _req_state == SMOL_LOOP_ZERO_CAL;
}

bool smol_servo_loop_isense_zero(float zero_v[3][2]) {
	if (!_cal_valid)
		return false;
	for (size_t p = 0; p < SMOL_SERVO_PHASES; ++p)
		for (size_t j = 0; j < 2; ++j)
			zero_v[p][j] = _cal_zero_v[p][j];
	return true;
}

void smol_servo_loop_isense_gain_changed(void) {
	// the zeros are not valid for the new gain. The gain change needs the TMC6200 disabled, so no bridge state runs.
	_cal_valid = false;
	if (_loop_started)
		smol_servo_loop_request_state(SMOL_LOOP_ZERO_CAL);
}

/**
 * Start the servo loop peripherals (MAG, PWM, ADC), then the zero calibration with DRV_EN low. A second call does only a new zero calibration.
 */
void smol_servo_loop_start(void) {
	if (smol_drv_is_enabled()) {
		err_println("servo loop start: the TMC6200 is enabled, set DRV_EN low first");
		return;
	}
	if (!_loop_started) {
		smol_mag_start();
		smol_pwm_start();
		smol_adc_start();
		_loop_started = true;
	}
	smol_servo_loop_request_state(SMOL_LOOP_ZERO_CAL);
}

static uint64_t t_idle = 0;

void __not_in_flash_func(smol_servo_loop_idle_core1)(void) {
	// our idle function on core 1 for when there's nothing else to do.
	// NOTE: do not use functions that use long critical sections disabling interrupts, like sleep_ms()! In fact, everything here should be RAM resident to avoid XIP stalls and thus IRQ jitter.
	tight_loop_contents();
	return;
}

// 1 Hz status lines on the console (bar, t_chip, vbus). Console command status_print 0/1.
static bool _status_print = true;

void smol_servo_loop_set_status_print(bool on) {
	_status_print = on;
}

void smol_servo_loop_idle_core0(void) {
	_core0_run();
	smol_motor_id_core0_run();
	smol_foc_core0_run();
	smol_isense_cal_core0_run();
	smol_mag_period_core0_run();

	uint64_t t_fast = smol_time64(timer0_hw);
	dbg_time_t tt = {.seconds = t_fast / 1000000u, .microseconds = t_fast % 1000000u};
	if (_status_print && (t_fast - t_idle > 1000000ull)) {
		t_idle = t_fast;
		dbg_println("bar %" PRIu32 ".%06" PRIu32, tt.seconds, tt.microseconds);
		// dbg_println("adc block %" PRIu32, smol_adc_block_index());
		// dbg_println("adc pwm counter %" PRIu32, pwm_get_counter(PWM_ADC_SLICE));
		dbg_println("t_chip %.3f", smol_chip_temperature_celsius());
		dbg_println("vbus %.3f, vdd %.3f", smol_adc_vbus(), smol_adc_vdd());

		// for (size_t i = 0; i < NUM_ADC_CHANNELS; ++i) {
		// 	if (i < 9)
		// 		dbg_println("v[%u] %.3f %.3f", i, smol_adc_last_voltage(i), smol_adc_last_voltage2(i));
		// 	else
		// 		dbg_println("v[%u] %.3f", i, smol_adc_last_voltage(i));
		// }

		// sleep_ms(300);
	}
}

