#pragma once

/**
 * Event engine of the host simulator: PWM wraps, ADC holds, ADC FIFO IRQs, the loop IRQ. See notes/simulator-design.md, section 3.
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

// simulated time, system clocks
extern int64_t sim_now;
// clocks of busy waits on core 1 in the IRQ that runs now
extern int64_t sim_core1_cycles;

void sim_engine_init(void);
// core 0: run the events up to the time t
void sim_advance_to(int64_t t);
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
