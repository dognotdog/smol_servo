#pragma once

/**
 * Event engine of the host simulator: PWM wraps, ADC holds, ADC FIFO IRQs, the loop IRQ. See notes/simulator-design.md, section 3.
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

// core 0 runs smol_servo_loop_idle_core0() after each tick of this length (sim_run_ms)
#define SIM_CORE0_TICK_CLOCKS (15000)

// simulated time, system clocks
extern int64_t sim_now;
// clocks of busy waits on core 1 in the IRQ that runs now
extern int64_t sim_core1_cycles;

void sim_engine_init(void);
// core 0: run the events up to the time t. Returns true if the event hook stopped the advance before t (sim_now < t).
bool sim_advance_to(int64_t t);
// core 0: run for ms, with a call of smol_servo_loop_idle_core0() every 100 us
void sim_run_ms(double ms);

// peripheral state (sim_periph.c and sim_engine.c)
extern bool sim_adc_started;
extern bool sim_pwm_started;
extern uint32_t sim_adc_read_buf[3][2];
extern uint32_t sim_adc_time_buf[3][2];
extern uint64_t sim_n_wrap;

/**
 * Replay of recorded ADC samples instead of the plant (open loop). CSV: one line per loop: a0,a1,b0,b1,c0,c1 in V (or ADC codes with codes=1).
 * The values of line k go to the ADC blocks of loop k after the start of the replay. After the last line, the plant gives the samples again.
 */
int sim_replay_open(const char* path, bool codes);

/**
 * Trace outputs (CSV)
 */
// plant state every interval clocks
int sim_trace_open(const char* path, uint32_t interval_clocks);
void sim_trace_close(void);
// one line per ADC current sample: time, phase, sample, code, volts, true current
int sim_adc_log_open(const char* path);
void sim_adc_log_close(void);

// log of the firmware (pico_debug.h): the level of the output, time of the last line
extern int sim_log_level;
extern int64_t sim_last_log_clocks;

/**
 * Hooks of the app API (sim_api.c, notes/simulator-design.md section 9). The CLI does not set them (NULL).
 */
// after each event: which 0 PWM wrap, 1 ADC (sub 0 hold of sample 0, 1 hold of sample 1, 2 FIFO publish), 2 loop IRQ, 3 trace;
// and at the end of each advance (which -1). A return of true stops the advance at this time.
extern bool (*sim_event_hook)(int which, int sub, int phase);
// each ADC current sample at its hold time (the plant is at the time t)
extern void (*sim_adc_hook)(int64_t t, int phase, int sample, uint32_t code);
// each PWM wrap, after the plant got the CC values of the new period
extern void (*sim_wrap_hook)(int64_t t, const uint32_t cc_a[3], const uint32_t cc_b[3]);
// a fatal simulator error: the hook must not return (longjmp). Without a hook: exit(code).
extern void (*sim_exit_hook)(int code);
void sim_exit(int code);
// after a longjmp out of an advance: the engine accepts a new advance
void sim_engine_abort_reset(void);

// text output of the simulator and the firmware log. NULL: stdout and stderr.
extern FILE* sim_out;
extern FILE* sim_err;
#define SIM_OUT (sim_out ? sim_out : stdout)
#define SIM_ERR (sim_err ? sim_err : stderr)
