/**
 * Event engine and fake SDK functions of the host simulator. See sim_engine.h and notes/simulator-design.md, section 3.
 */
#include "sim_engine.h"
#include "sim_plant.h"

#include "sim_sdk.h"
#include "smol_servo.h"
#include "smol_servo_parameters.h"
#include "pico_debug.h"

#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PWM_PERIOD ((int64_t)SMOL_SERVO_BRIDGE_PWM_PERIOD_CLOCKS)
// PWM IRQ entry 0.17 us, loop IRQ entry 1.15 us after the PWM IRQ (servo-loop-design.md 3.4).
// With the ADC hold delay, the ADC FIFO IRQ comes 0.3 us after the wrap and runs first: the loop then ends 2.8 us later (measured 2026-11-17, servo-loop-design.md 3.3).
#define LOOP_IRQ_DELAY_CLOCKS (198 + ((SMOL_SERVO_ADC_HOLD_DELAY_COUNT > 0) ? 420 : 0))
// ADC FIFO IRQ of a block, after the start of its PWM period, with SMOL_SERVO_ADC_HOLD_DELAY_COUNT 0 (servo-loop-design.md 3.3). The hold delay adds to it.
#define ADC_PUBLISH_CLOCKS (2160)
#define MAX_IRQ (64)

int sim_core_num = 0;
int64_t sim_now = 0;
int64_t sim_core1_cycles = 0;
pwm_hw_t sim_pwm_hw;
nvic_hw_t sim_nvic_hw;
bool sim_adc_started = false;
bool sim_pwm_started = false;
uint32_t sim_adc_read_buf[3][2];
uint32_t sim_adc_time_buf[3][2];
uint64_t sim_n_wrap = 0;

static timer_hw_t _timer0;
static timer_hw_t _timer1;
static irq_handler_t _irq_handlers[MAX_IRQ];
static uint8_t _irq_prio[MAX_IRQ];
static int _next_user_irq = FIRST_USER_IRQ;
static int _next_dma = 0;
static volatile uint32_t* _wrap_ts_dst = NULL;
static bool _in_advance = false;

bool (*sim_event_hook)(int which, int sub, int phase) = NULL;
void (*sim_adc_hook)(int64_t t, int phase, int sample, uint32_t code) = NULL;
void (*sim_wrap_hook)(int64_t t, const uint32_t cc_a[3], const uint32_t cc_b[3]) = NULL;
void (*sim_exit_hook)(int code) = NULL;
FILE* sim_out = NULL;
FILE* sim_err = NULL;

void sim_exit(int code) {
	fflush(SIM_OUT);
	if (sim_exit_hook)
		sim_exit_hook(code);
	exit(code);
}

void sim_engine_abort_reset(void) {
	_in_advance = false;
	sim_core_num = 0;
}

// next events
static int64_t _t_wrap;
static int64_t _t_loop = -1;
static uint32_t _pending[3][2];
static uint32_t _pending_t[3][2];
typedef struct {
	int64_t t;
	int kind;	// 0 hold sample 0, 1 hold sample 1, 2 publish
	int phase;
} adc_ev_t;
#define MAX_ADC_EV (16)
static adc_ev_t _adc_ev[MAX_ADC_EV];
static int _n_adc_ev = 0;

// replay
static FILE* _replay = NULL;
static bool _replay_codes = false;
static double _replay_v[6];
static bool _replay_line = false;
// trace
static FILE* _trace = NULL;
static int64_t _trace_interval = 0;
static int64_t _t_trace = -1;
static FILE* _adc_log = NULL;

/**
 * Fake SDK functions
 */
void sim_breakpoint(const char* file, int line) {
	fprintf(SIM_ERR, "sim: breakpoint (assert_fast) at %s:%d, t %.6f s\n", file, line, (double)sim_now / SIM_CLK_HZ);
	sim_exit(3);
}

timer_hw_t* sim_timer0(void) {
	uint64_t us = (uint64_t)(sim_now / 150);
	_timer0.timelr = (uint32_t)us;
	_timer0.timehr = (uint32_t)(us >> 32);
	_timer0.timerawl = (uint32_t)us;
	_timer0.timerawh = (uint32_t)(us >> 32);
	return &_timer0;
}

// timer 1 runs at the system clock (smol_servo_loop.c)
timer_hw_t* sim_timer1(void) {
	uint64_t c = (uint64_t)(sim_now + ((sim_core_num == 1) ? sim_core1_cycles : 0));
	_timer1.timelr = (uint32_t)c;
	_timer1.timehr = (uint32_t)(c >> 32);
	_timer1.timerawl = (uint32_t)c;
	_timer1.timerawh = (uint32_t)(c >> 32);
	return &_timer1;
}

void sim_busy_wait_us(uint32_t us) {
	if (sim_core_num == 1) {
		sim_core1_cycles += (int64_t)us * 150;
		return;
	}
	sim_advance_to(sim_now + (int64_t)us * 150);
}

void sim_busy_wait_cycles(uint32_t cycles) {
	if (sim_core_num == 1) {
		sim_core1_cycles += cycles;
		return;
	}
	sim_advance_to(sim_now + cycles);
}

void irq_set_exclusive_handler(uint num, irq_handler_t handler) {
	if (num < MAX_IRQ)
		_irq_handlers[num] = handler;
}

void irq_set_priority(uint num, uint8_t priority) {
	if (num < MAX_IRQ)
		_irq_prio[num] = priority;
}

uint irq_get_priority(uint num) {
	return (num < MAX_IRQ) ? _irq_prio[num] : 0x80;
}

void irq_set_enabled(uint num, bool enabled) {
	(void)num;
	(void)enabled;
}

void irq_clear(uint num) {
	sim_nvic_hw.ispr[num / 32] &= ~(1u << (num % 32));
}

int user_irq_claim_unused(bool required) {
	(void)required;
	return _next_user_irq++;
}

uint16_t pwm_get_counter(uint slice) {
	(void)slice;
	int64_t t = (sim_now - (_t_wrap - PWM_PERIOD)) % PWM_PERIOD;
	if (t < 0)
		t += PWM_PERIOD;
	return (uint16_t)((t < PWM_PERIOD / 2) ? t : (PWM_PERIOD - 1 - t));
}

static void _adc_ev_add(int64_t t, int kind, int phase) {
	if (_n_adc_ev >= MAX_ADC_EV) {
		fprintf(SIM_ERR, "sim: ADC event queue full\n");
		sim_exit(4);
	}
	int i = _n_adc_ev++;
	while ((i > 0) && (_adc_ev[i - 1].t > t)) {
		_adc_ev[i] = _adc_ev[i - 1];
		--i;
	}
	_adc_ev[i] = (adc_ev_t){t, kind, phase};
}

// the hold is SMOL_SERVO_ADC_HOLD_DELAY_COUNT after counter 0 and TOP, minus hold_early_ns (measured 50 ns early)
static int64_t _hold_offset(void) {
	return (int64_t)SMOL_SERVO_ADC_HOLD_DELAY_COUNT - (int64_t)lround(sim_cfg.hold_early_ns * 0.15);
}

void pwm_set_mask_enabled(uint32_t mask) {
	if (!sim_pwm_started && (mask & (1u << PWMA_SLICE))) {
		sim_pwm_started = true;
		_t_wrap = sim_now + PWM_PERIOD;
		sim_n_wrap = 0;
		// sample 0 of period 0 is just before the first wrap
		_adc_ev_add(_t_wrap + _hold_offset(), 0, 0);
	}
}

int dma_claim_unused_channel(bool required) {
	(void)required;
	return _next_dma++;
}

void dma_channel_configure(uint channel, const dma_channel_config_t* config, volatile void* write_addr, const volatile void* read_addr, uint32_t transfer_count, bool trigger) {
	(void)channel;
	(void)config;
	(void)transfer_count;
	(void)trigger;
	// the wrap timestamp DMA of smol_servo_loop.c reads timer 1
	if (read_addr == (const volatile void*)&_timer1.timerawl)
		_wrap_ts_dst = (volatile uint32_t*)write_addr;
}

/**
 * Engine
 */
void sim_engine_init(void) {
	memset(&sim_pwm_hw, 0, sizeof(sim_pwm_hw));
	memset(&sim_nvic_hw, 0, sizeof(sim_nvic_hw));
	for (int i = 0; i < MAX_IRQ; ++i)
		_irq_prio[i] = 0x80;
	sim_now = 0;
	sim_plant_init(0.0);
}

static void _call_core1(irq_handler_t fn) {
	int prev = sim_core_num;
	sim_core_num = 1;
	sim_core1_cycles = 0;
	fn();
	sim_core_num = prev;
}

static void _trace_line(void) {
	sim_plant_state_t s;
	sim_plant_state(&s);
	fprintf(_trace, "%.4f,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.6f,%.4f,%.6f,%d%d%d%d%d%d\n",
		s.t / 150.0, s.u[0], s.u[1], s.u[2], s.i[0], s.i[1], s.i[2], s.e_a[0], s.e_a[1], s.e_a[2],
		s.theta_m, s.omega_m, s.torque,
		s.hs[0], s.ls[0], s.hs[1], s.ls[1], s.hs[2], s.ls[2]);
}

static bool _replay_next(void) {
	if (!_replay)
		return false;
	char line[256];
	while (fgets(line, sizeof(line), _replay)) {
		if ((line[0] == '#') || (line[0] == 'a') || (line[0] == 'l'))
			continue;
		double v[6];
		if (6 == sscanf(line, "%lf,%lf,%lf,%lf,%lf,%lf", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5])) {
			memcpy(_replay_v, v, sizeof(v));
			return true;
		}
	}
	fclose(_replay);
	_replay = NULL;
	info_println("sim: replay end");
	return false;
}

static void _on_wrap(int64_t t) {
	// the CC values that the firmware wrote before the wrap become active (double buffer)
	const uint32_t slices[3] = {PWMA_SLICE, PWMB_SLICE, PWMC_SLICE};
	uint32_t cc_a[3];
	uint32_t cc_b[3];
	for (int p = 0; p < 3; ++p) {
		uint32_t cc = sim_pwm_hw.slice[slices[p]].cc;
		cc_a[p] = cc & 0xffff;
		cc_b[p] = cc >> 16;
	}
	sim_plant_period((double)t, cc_a, cc_b);
	if (sim_wrap_hook)
		sim_wrap_hook(t, cc_a, cc_b);
	if (_wrap_ts_dst)
		*_wrap_ts_dst = (uint32_t)t;
	int phase = (int)(sim_n_wrap % 3);
	if ((phase == 0) && _replay)
		_replay_line = _replay_next();
	// ADC events of this period and sample 0 of the next period
	_adc_ev_add(t + PWM_PERIOD / 2 + _hold_offset(), 1, phase);
	_adc_ev_add(t + ADC_PUBLISH_CLOCKS + SMOL_SERVO_ADC_HOLD_DELAY_COUNT, 2, phase);
	_adc_ev_add(t + PWM_PERIOD + _hold_offset(), 0, (phase + 1) % 3);
	sim_n_wrap += 1;
	// PWM wrap IRQ
	if (_irq_handlers[BRIDGE_PWM_WRAP_IRQ])
		_call_core1(_irq_handlers[BRIDGE_PWM_WRAP_IRQ]);
	if (sim_nvic_hw.ispr[0] || sim_nvic_hw.ispr[1])
		_t_loop = t + LOOP_IRQ_DELAY_CLOCKS;
}

static void _on_adc(const adc_ev_t* e) {
	int p = e->phase;
	if (e->kind < 2) {
		uint32_t code = sim_adc_code(sim_plant_sense_v(p));
		if (_replay_line) {
			double v = _replay_v[2 * p + e->kind];
			code = _replay_codes ? (uint32_t)v : (uint32_t)lround(v * 4095.0 / 3.3);
		}
		if (sim_adc_hook)
			sim_adc_hook(e->t, p, e->kind, code);
		_pending[p][e->kind] = code;
		_pending_t[p][e->kind] = (uint32_t)e->t;
		if (_adc_log) {
			sim_plant_state_t s;
			sim_plant_state(&s);
			fprintf(_adc_log, "%.4f,%d,%d,%u,%.5f,%.5f,%.5f,%.4f\n", (double)e->t / 150.0, p, e->kind, code, code * 3.3 / 4095.0, s.i[p], s.e_a[p], s.u[p]);
		}
	}
	else if (sim_adc_started) {
		// ADC FIFO IRQ: the block of this phase goes to the read buffer
		for (int j = 0; j < 2; ++j) {
			sim_adc_read_buf[p][j] = _pending[p][j];
			sim_adc_time_buf[p][j] = _pending_t[p][j];
		}
	}
}

bool sim_advance_to(int64_t t_end) {
	bool stopped = false;
	if (_in_advance) {
		fprintf(SIM_ERR, "sim: nested time advance (a busy wait in an IRQ?)\n");
		sim_exit(4);
	}
	_in_advance = true;
	while (true) {
		int64_t t = t_end;
		int which = -1;
		if (sim_pwm_started && (_t_wrap < t)) { t = _t_wrap; which = 0; }
		if ((_n_adc_ev > 0) && (_adc_ev[0].t < t)) { t = _adc_ev[0].t; which = 1; }
		if ((_t_loop >= 0) && (_t_loop < t)) { t = _t_loop; which = 2; }
		if (_trace && (_t_trace < t)) { t = _t_trace; which = 3; }
		sim_plant_advance((double)t);
		sim_now = t;
		if (which < 0) {
			if (sim_event_hook)
				sim_event_hook(-1, 0, 0);
			break;
		}
		int sub = 0;
		int phase = 0;
		switch (which) {
			case 0:
				_on_wrap(t);
				_t_wrap += PWM_PERIOD;
				break;
			case 1: {
				adc_ev_t e = _adc_ev[0];
				memmove(&_adc_ev[0], &_adc_ev[1], (size_t)(_n_adc_ev - 1) * sizeof(_adc_ev[0]));
				_n_adc_ev -= 1;
				_on_adc(&e);
				sub = e.kind;
				phase = e.phase;
				break;
			}
			case 2: {
				_t_loop = -1;
				irq_handler_t h = NULL;
				for (int i = FIRST_USER_IRQ; i < MAX_IRQ; ++i)
					if (sim_nvic_hw.ispr[i / 32] & (1u << (i % 32)))
						h = _irq_handlers[i];
				if (h)
					_call_core1(h);
				break;
			}
			case 3:
				_trace_line();
				_t_trace += _trace_interval;
				break;
		}
		if (sim_event_hook && sim_event_hook(which, sub, phase) && (sim_now < t_end)) {
			stopped = true;
			break;
		}
	}
	_in_advance = false;
	return stopped;
}

void sim_run_ms(double ms) {
	int64_t t_end = sim_now + (int64_t)llround(ms * 150000.0);
	while (sim_now < t_end) {
		int64_t t = sim_now + SIM_CORE0_TICK_CLOCKS;
		if (t > t_end)
			t = t_end;
		sim_advance_to(t);
		smol_servo_loop_idle_core0();
	}
}

int sim_replay_open(const char* path, bool codes) {
	_replay = fopen(path, "r");
	_replay_codes = codes;
	_replay_line = false;
	return _replay ? 0 : -1;
}

int sim_trace_open(const char* path, uint32_t interval_clocks) {
	sim_trace_close();
	_trace = fopen(path, "w");
	if (!_trace)
		return -1;
	_trace_interval = interval_clocks ? interval_clocks : 1;
	_t_trace = sim_now;
	fprintf(_trace, "t_us,u_a,u_b,u_c,i_a,i_b,i_c,e_a,e_b,e_c,theta_m,omega_m,torque,gates\n");
	return 0;
}

void sim_trace_close(void) {
	if (_trace)
		fclose(_trace);
	_trace = NULL;
}

int sim_adc_log_open(const char* path) {
	sim_adc_log_close();
	_adc_log = fopen(path, "w");
	if (!_adc_log)
		return -1;
	fprintf(_adc_log, "t_us,phase,sample,code,v,i_true,e_true,u\n");
	return 0;
}

void sim_adc_log_close(void) {
	if (_adc_log)
		fclose(_adc_log);
	_adc_log = NULL;
}
