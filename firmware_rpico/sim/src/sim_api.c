/**
 * App API of the host simulator. See sim_api.h and notes/simulator-design.md, section 9.
 *
 * Thread model: the simulator thread holds _mu while it runs. It releases _mu when it waits (paused, no command) and at an event
 * when another thread waits for the lock (_waiters). The API functions that another thread calls take _mu.
 * Stepping: the event hook of the engine (_event_hook) stops the time at an event. In a command (a busy wait or sim_run_ms in the
 * command), the hook waits in the advance. A step without a command runs core 0 ticks. There, the advance returns (sim_advance_to
 * gives true) and the thread waits outside the advance, so that new commands can run at this time.
 * The time moves only in a command or in a step. With an empty command queue, SIM_MODE_RUN changes to SIM_MODE_PAUSED.
 */
#include "sim_api.h"
#include "sim_cmd.h"
#include "sim_engine.h"
#include "sim_plant.h"

#include "sim_sdk.h"
#include "smol_servo.h"
#include "pico_debug.h"

#include <math.h>
#include <pthread.h>
#include <sched.h>
#include <setjmp.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define EXPORT __attribute__((visibility("default")))

/**
 * Record streams: ring buffers with a min/max summary per block of BLOCK records
 */
#define BLOCK (256u)

typedef struct {
	int nf;
	uint64_t cap;
	uint64_t mask;
	uint64_t n;			// records since the start
	double* t;
	float* f;			// record-major: f[(i & mask) * nf + k]
	uint64_t bmask;
	float* bmin;		// per block: [(b & bmask) * nf + k]
	float* bmax;
} stream_t;

static stream_t _st[SIM_STREAM_COUNT];

static int _stream_alloc(stream_t* s, int nf, uint32_t log2) {
	memset(s, 0, sizeof(*s));
	if (log2 < 10)
		log2 = 10;
	s->nf = nf;
	s->cap = 1ull << log2;
	s->mask = s->cap - 1;
	s->bmask = s->cap / BLOCK - 1;
	s->t = malloc(s->cap * sizeof(double));
	s->f = malloc(s->cap * (size_t)nf * sizeof(float));
	s->bmin = malloc((s->cap / BLOCK) * (size_t)nf * sizeof(float));
	s->bmax = malloc((s->cap / BLOCK) * (size_t)nf * sizeof(float));
	return (s->t && s->f && s->bmin && s->bmax) ? 0 : -1;
}

static void _stream_free(stream_t* s) {
	free(s->t);
	free(s->f);
	free(s->bmin);
	free(s->bmax);
	memset(s, 0, sizeof(*s));
}

static inline uint64_t _lo(const stream_t* s) {
	return (s->n > s->cap) ? s->n - s->cap : 0;
}

static inline double _rt(const stream_t* s, uint64_t i) {
	return s->t[i & s->mask];
}

static inline float* _rf(const stream_t* s, uint64_t i) {
	return &s->f[(i & s->mask) * (uint64_t)s->nf];
}

static void _block_update(stream_t* s, uint64_t b) {
	float* mn = &s->bmin[(b & s->bmask) * (uint64_t)s->nf];
	float* mx = &s->bmax[(b & s->bmask) * (uint64_t)s->nf];
	for (int k = 0; k < s->nf; ++k) {
		mn[k] = INFINITY;
		mx[k] = -INFINITY;
	}
	for (uint64_t i = b * BLOCK; i < (b + 1) * BLOCK; ++i) {
		const float* r = _rf(s, i);
		for (int k = 0; k < s->nf; ++k) {
			if (r[k] < mn[k]) mn[k] = r[k];
			if (r[k] > mx[k]) mx[k] = r[k];
		}
	}
}

static uint64_t _data_gen = 0;

// append a record; a record at the same time as the last record replaces it
static void _append(stream_t* s, double t, const float* v) {
	if (!s->t)
		return;
	uint64_t i = s->n;
	if ((s->n > 0) && (_rt(s, s->n - 1) == t))
		i = s->n - 1;
	s->t[i & s->mask] = t;
	memcpy(_rf(s, i), v, (size_t)s->nf * sizeof(float));
	if (i == s->n)
		s->n += 1;
	if ((i + 1) % BLOCK == 0)
		_block_update(s, i / BLOCK);
	_data_gen += 1;
}

// first index in [lo, n) with t >= x (or t > x with strict)
static uint64_t _search(const stream_t* s, double x, bool strict) {
	uint64_t a = _lo(s);
	uint64_t b = s->n;
	while (a < b) {
		uint64_t m = a + (b - a) / 2;
		double tm = _rt(s, m);
		if (strict ? (tm <= x) : (tm < x))
			a = m + 1;
		else
			b = m;
	}
	return a;
}

static void _range_minmax(const stream_t* s, int k, uint64_t a, uint64_t b, float* mn, float* mx) {
	float lo = INFINITY;
	float hi = -INFINITY;
	uint64_t full = (s->n / BLOCK) * BLOCK;
	while (a < b) {
		if (((a % BLOCK) == 0) && (a + BLOCK <= b) && (a + BLOCK <= full)) {
			uint64_t blk = a / BLOCK;
			float bl = s->bmin[(blk & s->bmask) * (uint64_t)s->nf + k];
			float bh = s->bmax[(blk & s->bmask) * (uint64_t)s->nf + k];
			if (bl < lo) lo = bl;
			if (bh > hi) hi = bh;
			a += BLOCK;
		}
		else {
			float v = _rf(s, a)[k];
			if (v < lo) lo = v;
			if (v > hi) hi = v;
			a += 1;
		}
	}
	*mn = (lo <= hi) ? lo : NAN;
	*mx = (lo <= hi) ? hi : NAN;
}

/**
 * Log: ring of lines
 */
#define LOG_N (1u << 16)
static sim_api_log_line_t* _log = NULL;
static uint64_t _log_seq = 0;

typedef struct {
	int err;
	char buf[1024];
	size_t n;
} out_t;

static out_t _out_o = {0};
static out_t _out_e = {1};

static void _log_add(int level, const char* text) {
	if (!_log)
		return;
	sim_api_log_line_t* l = &_log[_log_seq % LOG_N];
	l->seq = _log_seq++;
	l->t = (double)sim_now;
	l->level = level;
	snprintf(l->text, sizeof(l->text), "%s", text);
}

static void _out_line(out_t* o) {
	o->buf[o->n] = 0;
	while ((o->n > 0) && ((o->buf[o->n - 1] == '\r') || (o->buf[o->n - 1] == '\n')))
		o->buf[--o->n] = 0;
	int level = 1;
	if (o->err)
		level = 4;
	else if (0 == strncmp(o->buf, "DBG ", 4))
		level = 0;
	else if (0 == strncmp(o->buf, "WRN ", 4))
		level = 2;
	else if (0 == strncmp(o->buf, "ERR ", 4))
		level = 3;
	_log_add(level, o->buf);
	o->n = 0;
}

static int _out_write(void* cookie, const char* data, int len) {
	out_t* o = cookie;
	for (int i = 0; i < len; ++i) {
		if (data[i] == '\n') {
			_out_line(o);
			continue;
		}
		if (o->n < sizeof(o->buf) - 1)
			o->buf[o->n++] = data[i];
	}
	return len;
}

/**
 * Events
 */
#define EV_N (1u << 16)
static sim_api_event_t* _ev = NULL;
static uint64_t _n_ev = 0;

/**
 * Thread state
 */
enum {
	JMP_NONE = 0,
	JMP_ABORT,
	JMP_FATAL,
	JMP_QUIT,
};

#define QUEUE_N (64)
#define CMD_LEN (256)

static pthread_mutex_t _mu = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t _cv = PTHREAD_COND_INITIALIZER;
static atomic_int _waiters = 0;
static pthread_t _thread;
static bool _thread_on = false;
static bool _created = false;
static jmp_buf _jmp;
static bool _jmp_ok = false;

static volatile int _mode = SIM_MODE_PAUSED;
static double _mode_arg = 0.0;
static int64_t _step_left = 0;
static volatile bool _quit = false;
static volatile bool _abort = false;
static bool _halted = false;
static bool _busy = false;
static bool _breakable = false;
static char _cmd_now[CMD_LEN];
static char _halt_reason[160];
static char _queue[QUEUE_N][CMD_LEN];
static int _q_head = 0;
static int _q_count = 0;
static int _last_which = -1;
static int _last_sub = 0;
static int _last_phase = 0;
static double _last_t = 0.0;
static uint64_t _n_counted = 0;

static int _fine_mode = SIM_FINE_RING;
static double _fine_t0 = 0.0;
static double _fine_t1 = 0.0;

static void _lock(void) {
	atomic_fetch_add(&_waiters, 1);
	pthread_mutex_lock(&_mu);
	atomic_fetch_sub(&_waiters, 1);
}

static void _unlock(void) {
	pthread_mutex_unlock(&_mu);
}

// simulator thread: let the waiting threads take the lock
static void _yield(void) {
	if (atomic_load_explicit(&_waiters, memory_order_relaxed) == 0)
		return;
	pthread_mutex_unlock(&_mu);
	while (atomic_load(&_waiters) > 0)
		sched_yield();
	pthread_mutex_lock(&_mu);
}

static void _jump(int code) {
	if (_jmp_ok)
		longjmp(_jmp, code);
}

/**
 * Hooks
 */
static void _fine_record(void) {
	if (_fine_mode == SIM_FINE_OFF)
		return;
	sim_plant_state_t s;
	sim_plant_state(&s);
	if ((_fine_mode == SIM_FINE_WINDOW) && ((s.t < _fine_t0) || (s.t > _fine_t1)))
		return;
	float v[SIM_FINE_NF];
	for (int p = 0; p < 3; ++p) {
		v[SIM_FINE_U + p] = (float)s.u[p];
		v[SIM_FINE_I + p] = (float)s.i[p];
		v[SIM_FINE_IW + p] = (float)s.i_winding[p];
		v[SIM_FINE_E + p] = (float)s.e_a[p];
		v[SIM_FINE_GATE + 2 * p] = s.hs[p] ? 1.0f : 0.0f;
		v[SIM_FINE_GATE + 2 * p + 1] = s.ls[p] ? 1.0f : 0.0f;
	}
	_append(&_st[SIM_STREAM_FINE], s.t, v);
}

static void _adc_record(int64_t t, int phase, int sample, uint32_t code) {
	sim_plant_state_t s;
	sim_plant_state(&s);
	float v[SIM_ADC_NF];
	double volts = code * 3.3 / 4095.0;
	double zero = sim_cfg.zero_v + 1e-3 * sim_cfg.zero_mv[phase];
	double k = sim_cfg.gain * sim_cfg.r_shunt;
	v[SIM_ADC_CODE] = (float)code;
	v[SIM_ADC_V] = (float)volts;
	v[SIM_ADC_I_TRUE] = (float)s.i[phase];
	v[SIM_ADC_E_TRUE] = (float)s.e_a[phase];
	v[SIM_ADC_U] = (float)s.u[phase];
	v[SIM_ADC_I_EST] = (k > 0.0) ? (float)((zero - volts) / k) : 0.0f;
	v[SIM_ADC_I_ERR] = v[SIM_ADC_I_EST] - v[SIM_ADC_I_TRUE];
	_append(&_st[SIM_STREAM_ADC + 2 * phase + sample], (double)t, v);
}

static void _wrap_record(int64_t t, const uint32_t cc_a[3], const uint32_t cc_b[3]) {
	sim_plant_state_t s;
	sim_plant_state(&s);
	float v[SIM_PERIOD_NF];
	for (int p = 0; p < 3; ++p) {
		v[SIM_PERIOD_CC_A + p] = (float)cc_a[p];
		v[SIM_PERIOD_CC_B + p] = (float)cc_b[p];
		v[SIM_PERIOD_I + p] = (float)s.i[p];
	}
	_append(&_st[SIM_STREAM_PERIOD], (double)t, v);
}

static bool _stop_now(int which) {
	bool counted = (which >= 0) && (which != 3);
	// before the PWM start, the ends of the core 0 ticks are the steps
	if ((which < 0) && !sim_pwm_started)
		counted = true;
	switch (_mode) {
		case SIM_MODE_STEP:
			if (counted && (--_step_left <= 0))
				_mode = SIM_MODE_PAUSED;
			break;
		case SIM_MODE_RUN_TO:
			if ((double)sim_now >= _mode_arg)
				_mode = SIM_MODE_PAUSED;
			break;
		default:
			break;
	}
	return _mode == SIM_MODE_PAUSED;
}

static bool _event_hook(int which, int sub, int phase) {
	if ((which >= 0) && (which != 3)) {
		_last_which = which;
		_last_sub = sub;
		_last_phase = phase;
		_last_t = (double)sim_now;
		_n_counted += 1;
		sim_api_event_t* e = &_ev[_n_ev++ % EV_N];
		*e = (sim_api_event_t){(double)sim_now, which, sub, phase, 0};
	}
	if (_quit)
		_jump(JMP_QUIT);
	if (_abort && _busy)
		_jump(JMP_ABORT);
	if (_stop_now(which)) {
		if (_breakable)
			return true;
		while ((_mode == SIM_MODE_PAUSED) && !_quit && !_abort)
			pthread_cond_wait(&_cv, &_mu);
		if (_quit)
			_jump(JMP_QUIT);
		if (_abort && _busy)
			_jump(JMP_ABORT);
		return false;
	}
	_yield();
	return false;
}

static void _exit_hook(int code) {
	snprintf(_halt_reason, sizeof(_halt_reason), "fatal simulator error, exit code %d", code);
	_jump(JMP_FATAL);
}

// assert() of the firmware files in this library (macOS libc name)
EXPORT void __assert_rtn(const char* func, const char* file, int line, const char* expr) {
	fprintf(SIM_ERR, "sim: assert failed: %s, %s:%d (%s)\n", expr, file, line, func ? func : "");
	fflush(SIM_ERR);
	snprintf(_halt_reason, sizeof(_halt_reason), "assert %s at %s:%d", expr, file, line);
	_jump(JMP_FATAL);
	abort();
}

/**
 * Simulator thread
 */
static bool _queue_pop(char* out) {
	if (_q_count == 0)
		return false;
	memcpy(out, _queue[_q_head], CMD_LEN);
	_q_head = (_q_head + 1) % QUEUE_N;
	_q_count -= 1;
	return true;
}

static void* _thread_main(void* arg) {
	(void)arg;
	pthread_mutex_lock(&_mu);
	static int64_t tick_end;
	static bool boot_done;
	tick_end = -1;
	boot_done = false;
	_jmp_ok = true;
	while (true) {
		int j = setjmp(_jmp);
		if (j != JMP_NONE) {
			sim_engine_abort_reset();
			fflush(SIM_OUT);
			fflush(SIM_ERR);
			if (j == JMP_QUIT)
				break;
			if (j == JMP_ABORT) {
				_log_add(4, "sim: command stopped");
				_abort = false;
				_q_count = 0;
			}
			if (j == JMP_FATAL) {
				_halted = true;
				_log_add(4, "sim: halted, reset the simulator");
			}
			_busy = false;
			_cmd_now[0] = 0;
			tick_end = -1;
		}
		if (_quit)
			break;
		if (_halted) {
			pthread_cond_wait(&_cv, &_mu);
			continue;
		}
		if (!boot_done) {
			boot_done = true;
			sim_boot();
			fflush(SIM_OUT);
			continue;
		}
		_abort = false;
		static char cmd[CMD_LEN];
		if (_queue_pop(cmd)) {
			_busy = true;
			snprintf(_cmd_now, sizeof(_cmd_now), "%s", cmd);
			char echo[CMD_LEN + 8];
			snprintf(echo, sizeof(echo), "> %s", cmd);
			_log_add(5, echo);
			int r = sim_command(cmd);
			fflush(SIM_OUT);
			fflush(SIM_ERR);
			if (r != 0) {
				_log_add(4, "sim: command failed, the queue is cleared");
				_q_count = 0;
			}
			_busy = false;
			_cmd_now[0] = 0;
			tick_end = -1;
			continue;
		}
		// no command: a run stops here. Only a step or a run to a time moves the time without a command.
		if (_mode == SIM_MODE_RUN)
			_mode = SIM_MODE_PAUSED;
		if (_mode == SIM_MODE_PAUSED) {
			pthread_cond_wait(&_cv, &_mu);
			continue;
		}
		// step without a command: core 0 ticks as in sim_run_ms
		if (tick_end <= sim_now)
			tick_end = sim_now + SIM_CORE0_TICK_CLOCKS;
		_breakable = true;
		bool stopped = sim_advance_to(tick_end);
		_breakable = false;
		if (!stopped && (sim_now >= tick_end)) {
			smol_servo_loop_idle_core0();
			fflush(SIM_OUT);
			tick_end = -1;
		}
	}
	_jmp_ok = false;
	pthread_mutex_unlock(&_mu);
	return NULL;
}

/**
 * API functions
 */
/**
 * Commanded edges of each half bridge (sim_plant_edge_hook), for the amplifier error curve.
 * The stream keeps the edges in use (field 0: type 1 rise, 2 fall, -1 driver off). The pending edge is not in the stream
 * until a new edge replaces it at or after its time (the plant can cancel it before its time).
 */
static stream_t _edge_st[3];
static struct {
	bool valid;
	int type;
	double t;
} _edge_pend[3];

static void _edge_hook(int p, int type, double t, double t_edge) {
	if ((p < 0) || (p >= 3))
		return;
	if ((type == 0) && _edge_pend[p].valid && (_edge_pend[p].t > t)) {
		_edge_pend[p].valid = false;
		return;
	}
	if (_edge_pend[p].valid && (_edge_pend[p].t <= t)) {
		float v = (float)_edge_pend[p].type;
		_append(&_edge_st[p], _edge_pend[p].t, &v);
	}
	_edge_pend[p].valid = false;
	if (type == -1) {
		float v = -1.0f;
		_append(&_edge_st[p], t_edge, &v);
	}
	else if (type > 0) {
		_edge_pend[p].valid = true;
		_edge_pend[p].type = type;
		_edge_pend[p].t = t_edge;
	}
}

// amplifier error of phase p at the time t from the edge history, and its table sigma. NaN: before the history.
static double _edge_error(int p, double t, double* sigma_a) {
	const stream_t* s = &_edge_st[p];
	uint64_t lo = _lo(s);
	int type = 0;
	double t_edge = 0.0;
	uint64_t k = _search(s, t, true);
	if (k > lo) {
		type = (int)_rf(s, k - 1)[0];
		t_edge = _rt(s, k - 1);
	}
	else if (lo > 0) {
		*sigma_a = NAN;
		return NAN;
	}
	if (_edge_pend[p].valid && (_edge_pend[p].t <= t) && (_edge_pend[p].t >= t_edge)) {
		type = _edge_pend[p].type;
		t_edge = _edge_pend[p].t;
	}
	return sim_plant_amp_error_at(p, type, t_edge, t, sigma_a);
}

/**
 * Records of the response model (sense mode 2, sim_plant_rec_hook): the final records of each channel.
 * Fields: type, a, lvl, th (sim_amp_rec_t). The records that are not final yet come from the plant (sim_plant_recent_recs).
 */
#define REC_NF (4)
#define RESP_RECS_MAX (96)
static stream_t _rec_st[3];

static void _rec_hook(int p, const sim_amp_rec_t* r) {
	if ((p < 0) || (p >= 3))
		return;
	stream_t* s = &_rec_st[p];
	double t = r->t;
	// _append replaces a record at the same time
	if ((s->n > 0) && (t <= _rt(s, s->n - 1)))
		t = nextafter(_rt(s, s->n - 1), INFINITY);
	float v[REC_NF] = {(float)r->type, r->a, r->lvl, r->th};
	_append(s, t, v);
}

// the response model error of phase p at the time t, and its sigma. NaN: before the history.
static double _resp_error(int p, double t, double* sigma_a) {
	double tau_min, tau_max;
	sim_plant_amp_resp_range(&tau_min, &tau_max);
	sim_amp_rec_t r[RESP_RECS_MAX];
	int n = 0;
	sim_amp_rec_t recent[64];
	int m = sim_plant_recent_recs(p, recent, 64);
	for (int k = m - 1; k >= 0; --k) {
		if ((recent[k].t <= t - tau_min) && (n < RESP_RECS_MAX))
			r[n++] = recent[k];
	}
	const stream_t* s = &_rec_st[p];
	uint64_t lo = _lo(s);
	uint64_t k = _search(s, t - tau_min, true);
	bool state = false;
	for (int j = 0; j < n; ++j)
		state = state || (r[j].t <= t);
	while ((k > lo) && (n < RESP_RECS_MAX)) {
		k -= 1;
		const float* f = _rf(s, k);
		double tr = _rt(s, k);
		r[n++] = (sim_amp_rec_t){tr, f[1], f[2], (int)f[0], f[3]};
		if (tr <= t) {
			if (((int)f[0] == SIM_REC_OFF) || (state && (t - tr > tau_max)))
				break;
			state = true;
		}
	}
	if ((n == 0) && (lo > 0)) {
		*sigma_a = NAN;
		return NAN;
	}
	return sim_plant_amp_resp_error(p, r, n, t, sigma_a);
}

// the columns of the error curve (band false: min., max. of the error) or of the +-1 sigma band (lo, hi)
static int _amp_cols(int phase, double t0, double t1, int ncol, bool band, float* col_lo, float* col_hi) {
	if ((phase < 0) || (phase >= 3) || (ncol <= 0) || (t1 <= t0) || !_edge_st[phase].t)
		return -1;
	double dt = (t1 - t0) / ncol;
	int sub = (int)ceil(dt / 4.0);
	if (sub < 1) sub = 1;
	if (sub > 16) sub = 16;
	double now = (double)sim_now;
	double adc_sigma = band ? sim_plant_adc_sigma_a() : 0.0;
	bool resp = ((int)sim_cfg.sense_mode == SIM_SENSE_RESPONSE);
	for (int c = 0; c < ncol; ++c) {
		float mn = INFINITY;
		float mx = -INFINITY;
		for (int j = 0; j < sub; ++j) {
			double t = t0 + dt * (c + (j + 0.5) / sub);
			if (t > now)
				break;
			double sigma;
			double e = resp ? _resp_error(phase, t, &sigma) : _edge_error(phase, t, &sigma);
			if (isnan(e))
				continue;
			double d = band ? sqrt(sigma * sigma + adc_sigma * adc_sigma) : 0.0;
			if ((float)(e - d) < mn) mn = (float)(e - d);
			if ((float)(e + d) > mx) mx = (float)(e + d);
		}
		col_lo[c] = (mn <= mx) ? mn : NAN;
		col_hi[c] = (mn <= mx) ? mx : NAN;
	}
	return 0;
}

static int _amp_curve(int phase, double t0, double t1, int ncol, float* col_min, float* col_max) {
	return _amp_cols(phase, t0, t1, ncol, false, col_min, col_max);
}

static int _amp_band(int phase, double t0, double t1, int ncol, float* lo, float* hi) {
	return _amp_cols(phase, t0, t1, ncol, true, lo, hi);
}

static int _create(const sim_api_config_t* cfg) {
	if (_created)
		return -1;
	sim_api_config_t c = {21, 22, 20};
	if (cfg) {
		if (cfg->fine_log2) c.fine_log2 = cfg->fine_log2;
		if (cfg->period_log2) c.period_log2 = cfg->period_log2;
		if (cfg->adc_log2) c.adc_log2 = cfg->adc_log2;
	}
	int r = _stream_alloc(&_st[SIM_STREAM_FINE], SIM_FINE_NF, c.fine_log2);
	r |= _stream_alloc(&_st[SIM_STREAM_PERIOD], SIM_PERIOD_NF, c.period_log2);
	for (int i = SIM_STREAM_ADC; i < SIM_STREAM_COUNT; ++i)
		r |= _stream_alloc(&_st[i], SIM_ADC_NF, c.adc_log2);
	for (int p = 0; p < 3; ++p) {
		r |= _stream_alloc(&_edge_st[p], 1, 20);
		r |= _stream_alloc(&_rec_st[p], REC_NF, 19);
		_edge_pend[p].valid = false;
	}
	_log = calloc(LOG_N, sizeof(sim_api_log_line_t));
	_ev = calloc(EV_N, sizeof(sim_api_event_t));
	if ((r != 0) || !_log || !_ev)
		return -2;
	sim_out = funopen(&_out_o, NULL, _out_write, NULL, NULL);
	sim_err = funopen(&_out_e, NULL, _out_write, NULL, NULL);
	setvbuf(sim_out, NULL, _IOLBF, 0);
	setvbuf(sim_err, NULL, _IOLBF, 0);
	sim_plant_defaults();
	sim_event_hook = _event_hook;
	sim_adc_hook = _adc_record;
	sim_wrap_hook = _wrap_record;
	sim_plant_step_hook = _fine_record;
	sim_plant_edge_hook = _edge_hook;
	sim_plant_rec_hook = _rec_hook;
	sim_exit_hook = _exit_hook;
	_created = true;
	return 0;
}

static void _destroy(void) {
	if (!_created)
		return;
	if (_thread_on) {
		_lock();
		_quit = true;
		pthread_cond_broadcast(&_cv);
		_unlock();
		pthread_join(_thread, NULL);
		_thread_on = false;
	}
	sim_event_hook = NULL;
	sim_adc_hook = NULL;
	sim_wrap_hook = NULL;
	sim_plant_step_hook = NULL;
	sim_plant_edge_hook = NULL;
	sim_plant_rec_hook = NULL;
	sim_exit_hook = NULL;
	if (sim_out) fclose(sim_out);
	if (sim_err) fclose(sim_err);
	sim_out = sim_err = NULL;
	for (int i = 0; i < SIM_STREAM_COUNT; ++i)
		_stream_free(&_st[i]);
	for (int p = 0; p < 3; ++p) {
		_stream_free(&_edge_st[p]);
		_stream_free(&_rec_st[p]);
	}
	free(_log);
	free(_ev);
	_log = NULL;
	_ev = NULL;
	_created = false;
}

static int _load_params(const char* path) {
	_lock();
	int r = sim_load_params(path);
	fflush(SIM_ERR);
	_unlock();
	return r;
}

static int _set_param(const char* name, const char* value) {
	_lock();
	// after the start, sense mode 1 needs the amplifier table now, mode 2 also the response model (start() checks it before)
	int mode = (int)atof(value);
	if (_thread_on && (0 == strcmp(name, "sense_mode")) && (mode != 0) &&
		(!sim_plant_amp_table_loaded() || ((mode == SIM_SENSE_RESPONSE) && !sim_plant_amp_resp_loaded()))) {
		fprintf(SIM_ERR, "sim: sense_mode %d needs the amplifier table%s (reset with this sense mode)\n", mode, (mode == SIM_SENSE_RESPONSE) ? " and the response model" : "");
		fflush(SIM_ERR);
		_unlock();
		return -2;
	}
	int r = sim_plant_set(name, value);
	if (r != 0) {
		fprintf(SIM_ERR, "sim: %s=%s: unknown parameter or bad value\n", name, value);
		fflush(SIM_ERR);
	}
	_unlock();
	return r;
}

static int _load_amp_table(const char* path) {
	_lock();
	int r = sim_plant_load_amp_table(path);
	if (r == 0)
		sim_cfg.sense_mode = SIM_SENSE_TABLE;
	else {
		fprintf(SIM_ERR, "sim: %s: cannot read the amplifier table (error %d)\n", path, r);
		fflush(SIM_ERR);
	}
	_unlock();
	return r;
}

static void _set_log_level(int level) {
	_lock();
	sim_log_level = level;
	_unlock();
}

static int _params_text(char* buf, int size) {
	_lock();
	FILE* f = fmemopen(buf, (size_t)size, "w");
	int n = 0;
	if (f) {
		sim_plant_print_params(f);
		n = (int)ftell(f);
		fclose(f);
	}
	_unlock();
	return n;
}

static int _start(void) {
	if (!_created || _thread_on)
		return -1;
	if (!sim_plant_sense_ready()) {
		_lock();
		fprintf(SIM_ERR, "sim: sense_mode %d needs the amplifier table (mode 2: and the response model)\n", (int)sim_cfg.sense_mode);
		fflush(SIM_ERR);
		_unlock();
		return -2;
	}
	pthread_attr_t attr;
	pthread_attr_init(&attr);
	pthread_attr_setstacksize(&attr, 16u << 20);
	_mode = SIM_MODE_PAUSED;
	int r = pthread_create(&_thread, &attr, _thread_main, NULL);
	pthread_attr_destroy(&attr);
	if (r != 0)
		return -3;
	_thread_on = true;
	return 0;
}

static int _command(const char* text, int run) {
	_lock();
	int n = 0;
	char* copy = strdup(text);
	char* save = NULL;
	for (char* c = strtok_r(copy, ";\n", &save); c; c = strtok_r(NULL, ";\n", &save)) {
		while (*c == ' ' || *c == '\t')
			++c;
		if (!*c)
			continue;
		if (_q_count >= QUEUE_N) {
			_log_add(4, "sim: command queue full");
			break;
		}
		snprintf(_queue[(_q_head + _q_count) % QUEUE_N], CMD_LEN, "%s", c);
		_q_count += 1;
		n += 1;
	}
	free(copy);
	if (run && (n > 0))
		_mode = SIM_MODE_RUN;
	pthread_cond_broadcast(&_cv);
	_unlock();
	return n;
}

static void _abort_command(void) {
	_lock();
	_q_count = 0;
	if (_busy)
		_abort = true;
	pthread_cond_broadcast(&_cv);
	_unlock();
}

static void _set_mode(int mode, double arg) {
	_lock();
	_mode_arg = arg;
	_step_left = (mode == SIM_MODE_STEP) ? (int64_t)fmax(1.0, arg) : 0;
	_mode = mode;
	pthread_cond_broadcast(&_cv);
	_unlock();
}

static void _set_fine(int mode, double t0, double t1) {
	_lock();
	_fine_mode = mode;
	_fine_t0 = t0;
	_fine_t1 = t1;
	_unlock();
}

static void _status(sim_api_status_t* st) {
	memset(st, 0, sizeof(*st));
	st->t = (double)sim_now;
	st->mode = _mode;
	st->booted = sim_booted();
	st->busy = _busy;
	st->queued = _q_count;
	st->halted = _halted;
	st->pwm_started = sim_pwm_started;
	st->n_events = _n_counted;
	st->n_wrap = sim_n_wrap;
	st->last_which = _last_which;
	st->last_sub = _last_sub;
	st->last_phase = _last_phase;
	st->last_event_t = _last_t;
	st->log_seq = _log_seq;
	st->data_gen = _data_gen;
	st->fine_mode = _fine_mode;
	st->fine_t0 = _fine_t0;
	st->fine_t1 = _fine_t1;
	snprintf(st->loop_state, sizeof(st->loop_state), "%s", sim_booted() ? smol_servo_loop_state_name(smol_servo_loop_state()) : "-");
	snprintf(st->command, sizeof(st->command), "%s", _cmd_now);
	snprintf(st->halt_reason, sizeof(st->halt_reason), "%s", _halt_reason);
}

static int _log_lines(uint64_t from, int n, sim_api_log_line_t* out) {
	if (!_log)
		return 0;
	uint64_t first = (_log_seq > LOG_N) ? _log_seq - LOG_N : 0;
	if (from < first)
		from = first;
	int k = 0;
	for (uint64_t s = from; (s < _log_seq) && (k < n); ++s)
		out[k++] = _log[s % LOG_N];
	return k;
}

static int _events(int n, sim_api_event_t* out) {
	if (!_ev)
		return 0;
	uint64_t have = (_n_ev < EV_N) ? _n_ev : EV_N;
	if ((uint64_t)n > have)
		n = (int)have;
	for (int k = 0; k < n; ++k)
		out[k] = _ev[(_n_ev - (uint64_t)n + (uint64_t)k) % EV_N];
	return n;
}

static void _plant(sim_api_plant_t* p) {
	sim_plant_state_t s;
	sim_plant_state(&s);
	memset(p, 0, sizeof(*p));
	p->t = s.t;
	for (int k = 0; k < 3; ++k) {
		p->u[k] = s.u[k];
		p->i[k] = s.i[k];
		p->e_a[k] = s.e_a[k];
		p->i_winding[k] = s.i_winding[k];
		p->hs[k] = s.hs[k];
		p->ls[k] = s.ls[k];
	}
	p->theta_m = s.theta_m;
	p->omega_m = s.omega_m;
	p->torque = s.torque;
}

static int _stream_fields(int stream) {
	return ((stream >= 0) && (stream < SIM_STREAM_COUNT)) ? _st[stream].nf : 0;
}

static uint64_t _stream_range(int stream, double* t_first, double* t_last) {
	*t_first = *t_last = 0.0;
	if ((stream < 0) || (stream >= SIM_STREAM_COUNT))
		return 0;
	const stream_t* s = &_st[stream];
	uint64_t lo = _lo(s);
	if (s->n == lo)
		return 0;
	*t_first = _rt(s, lo);
	*t_last = _rt(s, s->n - 1);
	return s->n - lo;
}

static int _query(int stream, int field, double t0, double t1, int ncol, int max_pts, double* pt_t, float* pt_v, float* col_min, float* col_max) {
	if ((stream < 0) || (stream >= SIM_STREAM_COUNT))
		return 0;
	const stream_t* s = &_st[stream];
	if ((field < 0) || (field >= s->nf) || (s->n == _lo(s)) || (t1 <= t0) || (ncol <= 0))
		return 0;
	uint64_t lo = _lo(s);
	uint64_t i0 = _search(s, t0, false);
	uint64_t i1 = _search(s, t1, true);
	if (i0 > lo)
		i0 -= 1;
	if (i1 < s->n)
		i1 += 1;
	if (i1 - i0 <= (uint64_t)max_pts) {
		int k = 0;
		for (uint64_t i = i0; i < i1; ++i, ++k) {
			pt_t[k] = _rt(s, i);
			pt_v[k] = _rf(s, i)[field];
		}
		return k;
	}
	uint64_t a = _search(s, t0, false);
	for (int c = 0; c < ncol; ++c) {
		double tc1 = t0 + (t1 - t0) * (c + 1) / ncol;
		uint64_t b = (c == ncol - 1) ? _search(s, t1, true) : _search(s, tc1, false);
		if (b > a)
			_range_minmax(s, field, a, b, &col_min[c], &col_max[c]);
		else
			col_min[c] = col_max[c] = NAN;
		a = b;
	}
	return -1;
}

static int _read_at(int stream, double t, double* t_rec, float* fields) {
	if ((stream < 0) || (stream >= SIM_STREAM_COUNT))
		return -1;
	const stream_t* s = &_st[stream];
	uint64_t i = _search(s, t, true);
	if (i <= _lo(s))
		return -1;
	i -= 1;
	*t_rec = _rt(s, i);
	memcpy(fields, _rf(s, i), (size_t)s->nf * sizeof(float));
	if ((stream == SIM_STREAM_FINE) && (i + 1 < s->n)) {
		double ta = _rt(s, i);
		double tb = _rt(s, i + 1);
		if (tb > ta) {
			double f = (t - ta) / (tb - ta);
			const float* b = _rf(s, i + 1);
			for (int k = 0; k < SIM_FINE_GATE; ++k)
				fields[k] = (float)(fields[k] + f * (b[k] - fields[k]));
			*t_rec = t;
		}
	}
	return 0;
}

static int _next_after(int stream, double t, double* t_rec) {
	if ((stream < 0) || (stream >= SIM_STREAM_COUNT))
		return -1;
	const stream_t* s = &_st[stream];
	uint64_t i = _search(s, t, true);
	if (i >= s->n)
		return -1;
	*t_rec = _rt(s, i);
	return 0;
}

static bool _differs(const stream_t* s, uint64_t a, uint64_t b, uint32_t mask) {
	const float* ra = _rf(s, a);
	const float* rb = _rf(s, b);
	for (int k = 0; k < s->nf; ++k)
		if ((mask & (1u << k)) && (ra[k] != rb[k]))
			return true;
	return false;
}

static int _find_change(int stream, double t, int forward, uint32_t mask, double* t_change) {
	if ((stream < 0) || (stream >= SIM_STREAM_COUNT))
		return -1;
	const stream_t* s = &_st[stream];
	uint64_t lo = _lo(s);
	if (s->n - lo < 2)
		return -1;
	if (forward) {
		uint64_t k = _search(s, t, true);
		if (k <= lo)
			k = lo + 1;
		for (; k < s->n; ++k) {
			if (_differs(s, k, k - 1, mask)) {
				*t_change = _rt(s, k);
				return 0;
			}
		}
	}
	else {
		uint64_t k = _search(s, t, false);
		while (k > lo + 1) {
			k -= 1;
			if (_differs(s, k, k - 1, mask)) {
				*t_change = _rt(s, k);
				return 0;
			}
		}
	}
	return -1;
}

static const sim_api_t _api = {
	.version = SIM_API_VERSION,
	.create = _create,
	.destroy = _destroy,
	.load_params = _load_params,
	.set_param = _set_param,
	.load_amp_table = _load_amp_table,
	.set_log_level = _set_log_level,
	.params_text = _params_text,
	.start = _start,
	.command = _command,
	.abort_command = _abort_command,
	.set_mode = _set_mode,
	.set_fine = _set_fine,
	.lock = _lock,
	.unlock = _unlock,
	.status = _status,
	.log_lines = _log_lines,
	.events = _events,
	.plant = _plant,
	.stream_fields = _stream_fields,
	.stream_range = _stream_range,
	.query = _query,
	.read_at = _read_at,
	.next_after = _next_after,
	.find_change = _find_change,
	.amp_curve = _amp_curve,
	.amp_band = _amp_band,
};

EXPORT const sim_api_t* sim_api_get(void) {
	return &_api;
}
