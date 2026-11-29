#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#include "smol_servo_loop.h"

bool smol_core1_is_ram_only(void);

void smol_usb_pd_init(void);
void smol_usb_pd_run(void);
void smol_usb_pd_run_startup(void);
uint32_t smol_usb_pd_contract_mv(void);
uint32_t smol_usb_pd_contract_ma(void);

void smol_drv_init(void);
void smol_drv_log_status(void);
bool smol_drv_is_ready(void);
int smol_drv_enable(void);
int smol_drv_set_isense_gain(int32_t gain);
float smol_drv_isense_gain(void);
int smol_drv_set_amplifier_off(bool off);
int smol_drv_set_switching(int32_t bbmclks, int32_t drvstrength);
// BBMCLKS of the configuration
int32_t smol_drv_bbmclks(void);
// break-before-make time of the configuration (BBMCLKS clocks at the nominal TMC_FCLK_HZ, ns)
int32_t smol_drv_bbm_ns(void);
// test only: read (trim < 0) or lower the TMC6200 FCLKTRIM (driver disabled). Returns FCLKTRIM or -1.
int32_t smol_drv_fclktrim(int32_t trim);
void smol_drv_disable(void);
bool smol_drv_is_enabled(void);
void smol_drv_run(void);
void smol_mag_init(void);

void smol_adc_init(void);
void smol_pwm_init(void);
void smol_servo_loop_init(void);

void smol_mag_start(void);
void smol_pwm_start(void);
void smol_adc_start(void);
void smol_servo_loop_start(void);
void smol_servo_signal_loop(void);
// current sense zero calibration, see smol_servo_loop.c
bool smol_servo_loop_isense_zero_is_busy(void);
bool smol_servo_loop_isense_zero(float zero_v[3][2]);
void smol_servo_loop_isense_gain_changed(void);

void smol_servo_loop_idle_core0(void);
void smol_servo_loop_idle_core1(void);

bool smol_pwm_was_started(void);
void smol_pwm_prepare(const smol_bridge_out_t* out, smol_bridge_cc_t* cc);
void smol_pwm_fill(const smol_bridge_cc_t* cc, size_t starting_phase);
void smol_pwm_all_off(void);

float smol_chip_temperature_celsius(void);
float smol_adc_vbus(void);
float smol_adc_vdd(void);
float smol_adc_last_voltage(size_t channel);
float smol_adc_last_voltage2(size_t channel);
void smol_adc_get_isense_values(float values[3][2]);

void smol_mag_get_reading_values(uint32_t values[2]);
void smol_mag_get_reading_ages_ns(int32_t ages[2]);

float smol_sin(float x);

// debugging / watchdog
uint32_t smol_adc_block_index(void);
/**
 * Diagnostic of the ADC FIFO threshold IRQ: start and end time after the bridge PWM wrap, since the last reset.
 * Test: busy wait at the end of the IRQ (0..SMOL_ADC_IRQ_TAIL_DELAY_MAX_CLOCKS), so that the IRQ end moves later. Core 0. Returns 0 on success.
 */
void smol_adc_irq_time_reset(void);
void smol_adc_print_irq_timing(void);
int smol_adc_set_irq_tail_delay(uint32_t clocks);
uint32_t smol_adc_irq_tail_delay(void);
