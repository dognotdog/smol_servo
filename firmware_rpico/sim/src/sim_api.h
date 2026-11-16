#pragma once

/**
 * App API of the host simulator (libsmol_sim_api.dylib). See notes/simulator-design.md, section 9.
 *
 * - The simulator is one global state. One process can load the library more than one time (dlopen of a copy) to get a new state.
 * - A simulator thread runs the commands and the time. It holds the API lock while it runs, and it releases the lock at the events.
 * - The functions in the section "with the lock" need the lock (sim_api_t.lock / unlock). The other functions lock by themselves.
 * - This header has only C types, so that Swift can import it.
 */

#include <stdbool.h>
#include <stdint.h>

#define SIM_API_VERSION (5)

// stepping modes (sim_api_t.set_mode)
typedef enum {
	SIM_MODE_PAUSED = 0,
	// run the commands. The simulator pauses when the command queue is empty (no run without a command).
	SIM_MODE_RUN = 1,
	// arg: the number of events (PWM wrap, ADC hold, ADC publish, loop IRQ). Without a command, the time moves with core 0 ticks.
	SIM_MODE_STEP = 2,
	// arg: the end time, clocks. The run stops at the first event at or after this time. Without a command, as SIM_MODE_STEP.
	SIM_MODE_RUN_TO = 3,
} sim_api_mode_t;

// fine recording of the plant (each integration knot)
typedef enum {
	SIM_FINE_OFF = 0,
	// always, the ring buffer keeps the last records
	SIM_FINE_RING = 1,
	// only in the time window t0..t1
	SIM_FINE_WINDOW = 2,
} sim_api_fine_t;

// record streams
typedef enum {
	// plant at each integration knot
	SIM_STREAM_FINE = 0,
	// one record per PWM period, at the wrap
	SIM_STREAM_PERIOD = 1,
	// ADC current samples: SIM_STREAM_ADC + 2 * phase + sample
	SIM_STREAM_ADC = 2,
	SIM_STREAM_COUNT = 8,
} sim_api_stream_t;

// fields of SIM_STREAM_FINE
enum {
	SIM_FINE_U = 0,		// terminal voltage A, B, C (V)
	SIM_FINE_I = 3,		// terminal current A, B, C (A, into the motor)
	SIM_FINE_IW = 6,	// winding current 0..2 (A)
	SIM_FINE_E = 9,		// amplifier error now A, B, C (A, the table at this time)
	SIM_FINE_GATE = 12,	// hs A, ls A, hs B, ls B, hs C, ls C (0 or 1)
	SIM_FINE_NF = 18,
};

// fields of SIM_STREAM_PERIOD
enum {
	SIM_PERIOD_CC_A = 0,	// CC A (PWM, H input) A, B, C
	SIM_PERIOD_CC_B = 3,	// CC B (enable, L input) A, B, C
	SIM_PERIOD_I = 6,		// terminal current at the wrap A, B, C
	SIM_PERIOD_NF = 9,
};

// fields of the ADC streams
enum {
	SIM_ADC_CODE = 0,	// ADC code
	SIM_ADC_V = 1,		// code * 3.3 / 4095, V
	SIM_ADC_I_TRUE = 2,	// terminal current at the hold, A
	SIM_ADC_E_TRUE = 3,	// amplifier error at the hold (without noise), A
	SIM_ADC_U = 4,		// terminal voltage at the hold, V
	SIM_ADC_I_EST = 5,	// current from the code with the true zero, gain and shunt, A
	SIM_ADC_I_ERR = 6,	// I_EST - I_TRUE: amplifier error, noise and quantization, A
	SIM_ADC_NF = 7,
};

typedef struct {
	// ring buffer sizes, log2 of the record count (0: default)
	uint32_t fine_log2;		// default 21 (2 M records, approx. 3 s of motor id)
	uint32_t period_log2;	// default 22 (4 M periods, 70 s)
	uint32_t adc_log2;		// default 20 per stream (6 streams, one record per 3 periods: 52 s)
} sim_api_config_t;

typedef struct {
	double t;					// simulated time, clocks
	int32_t mode;				// sim_api_mode_t
	int32_t booted;
	int32_t busy;				// a command runs
	int32_t queued;				// commands in the queue
	int32_t halted;				// a fatal error stopped the simulator: reset
	int32_t pwm_started;
	uint64_t n_events;
	uint64_t n_wrap;
	int32_t last_which;			// last event: 0 wrap, 1 ADC, 2 loop IRQ, -1 none
	int32_t last_sub;			// ADC: 0 hold 0, 1 hold 1, 2 publish
	int32_t last_phase;
	double last_event_t;
	uint64_t log_seq;			// sequence number of the next log line
	uint64_t data_gen;			// changes with each new record
	int32_t fine_mode;
	double fine_t0;
	double fine_t1;
	char loop_state[32];
	char command[160];			// the command that runs
	char halt_reason[160];
} sim_api_status_t;

typedef struct {
	uint64_t seq;
	double t;			// simulated time of the line, clocks
	int32_t level;		// 0 DBG, 1 INF, 2 WRN, 3 ERR, 4 simulator error, 5 command echo
	char text[244];
} sim_api_log_line_t;

typedef struct {
	double t;
	int32_t which;
	int32_t sub;
	int32_t phase;
	int32_t pad;
} sim_api_event_t;

// plant state now (copy of sim_plant_state_t with fixed sizes)
typedef struct {
	double t;
	double u[3];
	double i[3];
	double e_a[3];
	double i_winding[3];
	double theta_m;
	double omega_m;
	double torque;
	int32_t hs[3];
	int32_t ls[3];
} sim_api_plant_t;

typedef struct sim_api {
	int32_t version;

	// allocate the buffers. Before all other functions. Returns 0 on success.
	int (*create)(const sim_api_config_t* cfg);
	// stop the thread and free the buffers. After this call, dlclose the library.
	void (*destroy)(void);

	// configuration, before start
	int (*load_params)(const char* path);
	// also after the start: the plant reads most values at each step (not motor_type, shared_terminal, seed, theta0_deg, omega0).
	// After the start, sense_mode 1 without the amplifier table, or 2 without the table and the response model (amp_resp line), gives -2.
	int (*set_param)(const char* name, const char* value);
	int (*load_amp_table)(const char* path);
	void (*set_log_level)(int level);
	// the parameter list (name, value, help), one per line. Returns the length.
	int (*params_text)(char* buf, int size);
	// start the simulator thread: boot the firmware, mode paused. Returns 0 on success.
	int (*start)(void);

	// commands (the -e commands of smol_sim), separated by ";" or new lines. They go into a queue.
	// run != 0: also set SIM_MODE_RUN. Else the mode stays (paused: the first command stops at its first event).
	int (*command)(const char* text, int run);
	// stop the command that runs, and clear the queue
	void (*abort_command)(void);
	void (*set_mode)(int mode, double arg);
	void (*set_fine)(int mode, double t0, double t1);

	// with the lock
	void (*lock)(void);
	void (*unlock)(void);
	void (*status)(sim_api_status_t* st);
	// log lines with seq >= from, max. n. Returns the count.
	int (*log_lines)(uint64_t from, int n, sim_api_log_line_t* out);
	// the last n events, the oldest first. Returns the count.
	int (*events)(int n, sim_api_event_t* out);
	void (*plant)(sim_api_plant_t* p);
	int (*stream_fields)(int stream);
	// records in the buffer: count, first and last time. Returns the count.
	uint64_t (*stream_range)(int stream, double* t_first, double* t_last);
	/**
	 * Field values of the time range t0..t1 for a plot with ncol columns.
	 * If the range has max. max_pts records (with one record before and one after the range), the function writes them to
	 * pt_t and pt_v and returns the count. Else it writes the min. and max. of each column to col_min and col_max (NaN: no record) and returns -1.
	 */
	int (*query)(int stream, int field, double t0, double t1, int ncol, int max_pts, double* pt_t, float* pt_v, float* col_min, float* col_max);
	// the last record at or before t (fine stream: linear interpolation of the analog fields to t). Returns 0, or -1 if there is no record.
	int (*read_at)(int stream, double t, double* t_rec, float* fields);
	// the first record after t (for "next" navigation). Returns 0, or -1.
	int (*next_after)(int stream, double t, double* t_rec);
	/**
	 * The next (forward != 0) or previous change of the fields in mask (bit k: field k) after or before t:
	 * the time of the first record that differs from the record before it. Returns 0, or -1 if there is no change in the buffer.
	 */
	int (*find_change)(int stream, double t, int forward, uint32_t mask, double* t_change);
	/**
	 * The amplifier error (A) of a phase as a curve: the min. and max. of each of ncol columns in t0..t1 (NaN: no data).
	 * The function computes the error from the commanded edges (approx. 8 s of history) and the table, as the current sense does.
	 * Not limited to the integration knots. Returns 0, or -1.
	 */
	int (*amp_curve)(int phase, double t0, double t1, int ncol, float* col_min, float* col_max);
	/**
	 * The +-1 sigma band of a current sense sample around the amplifier error (A): in each of ncol columns in t0..t1,
	 * lo the min. of (error - sigma) and hi the max. of (error + sigma) (NaN: no data). sigma is the table sigma at this time
	 * and the ADC noise and quantization (the hold jitter is not in it). Returns 0, or -1.
	 */
	int (*amp_band)(int phase, double t0, double t1, int ncol, float* lo, float* hi);
} sim_api_t;

// the only exported symbol
const sim_api_t* sim_api_get(void);
