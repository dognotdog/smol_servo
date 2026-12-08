#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#include "smol_servo_loop.h"

bool smol_core1_is_ram_only(void);
// diagnostic: print and clear the core 0 main loop call times (main.c)
void smol_main_prof_print(void);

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
// test only: read (trim < 0) or set (0..31) the TMC6200 FCLKTRIM. Returns FCLKTRIM or -1.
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
// core 0: build the sense voltage offset of the loop again (the zero calibration plus the offset table) after a change of the offset table (smol_isense_cal.h). Only while no bridge state runs.
void smol_servo_loop_isense_table_changed(void);
#ifdef SMOL_CTL_BENCH
// bench build: cycles of the current sample pass, old and new, and the largest difference (core 0, the loop not in a bridge state)
void smol_servo_loop_bench(uint32_t n);
#endif

void smol_servo_loop_idle_core0(void);
// 1 Hz status lines on the console (on at boot)
void smol_servo_loop_set_status_print(bool on);
void smol_servo_loop_idle_core1(void);

bool smol_pwm_was_started(void);
void smol_pwm_prepare(const smol_bridge_out_t* out, smol_bridge_cc_t* cc, uint16_t hist[SMOL_SERVO_PWM_PER_LOOP][SMOL_SERVO_PHASES]);
void smol_pwm_fill(const smol_bridge_cc_t* cc, size_t starting_phase);
void smol_pwm_all_off(void);

float smol_chip_temperature_celsius(void);
float smol_adc_vbus(void);
float smol_adc_vdd(void);
float smol_adc_last_voltage(size_t channel);
float smol_adc_last_voltage2(size_t channel);
void smol_adc_get_isense_values(float values[3][2]);
// the current sense samples in ADC counts (12 bit), the same samples as smol_adc_get_isense_values
void smol_adc_get_isense_counts(uint16_t counts[3][2]);

/**
 * AS5047D ANGLEUNC timing (notes/timing-review.md 12, 13):
 * - SMOL_MAG_CORE_DELAY_NS: the core delay from the angle to the register value at its update (datasheet 90..110 us, DAEC on board 1 approx. 95 +- 10 us).
 * - SMOL_MAG_SAMPLE_PERIOD_NS: the sample period of ANGLEUNC, an assumed value of 90 us. The register gets a new angle only once per period.
 *   Measured (mag_period, only 2 boards, thus not used here): board 1 90.24 us, board 2 88.18 us. The samples are not synchronized to the loop.
 *   Between two samples the register keeps the last value. Thus the SPI read at the latch gets a value of 0..T age, mean T / 2.
 * - SMOL_MAG_SAMPLE_AGE_NS: the mean sample age that the timing uses, T / 2 = 45 us. The variable part (0..T) is an angle error with the sd
 *   w T / sqrt(12) (the FOC encoder variance has this speed term).
 * smol_mag_get_reading_ages_ns: SPI latch time plus the core delay plus the mean sample age.
 */
#define SMOL_MAG_CORE_DELAY_NS (100000)
#define SMOL_MAG_SAMPLE_PERIOD_NS (90000)
#define SMOL_MAG_SAMPLE_AGE_NS (SMOL_MAG_SAMPLE_PERIOD_NS / 2)

void smol_mag_get_reading_values(uint32_t values[2]);
void smol_mag_get_reading_ages_ns(int32_t ages[2]);

/**
 * Encoder source (config key "encoder", smol_config.h). Core 0 selects it from the config before the core 1 init (smol_enc_select). It does not change until the next boot.
 * - SMOL_ENC_AS5047D: the AS5047D on MAG_SPI (14 bits per turn, absolute).
 * - SMOL_ENC_QUAD: the quadrature encoder on ENC_A_PIN, ENC_B_PIN (smol_qenc.h, SMOL_QENC_CPR counts per turn, no index). The AS5047D SPI is not used.
 * Both give the readings in the AS5047D frame format (smol_mag_get_reading_values): 16384 angle counts per turn, bit 14 error, bit 15 even parity.
 */
typedef enum {
	SMOL_ENC_AS5047D = 0,
	SMOL_ENC_QUAD = 1,
} smol_enc_t;
// core 0, before the core 1 init: latch the encoder source from the config
void smol_enc_select(void);
smol_enc_t smol_enc_type(void);
const char* smol_enc_name(void);
// the quantization step of one reading in angle counts (16384 per turn): 1 (AS5047D), 16384 / SMOL_QENC_CPR (quadrature)
float smol_enc_step_counts(void);
// false for the quadrature encoder: an optical disc has no INL that the firmware corrects (smol_motor_dyn.c sets the INL to 0)
bool smol_enc_uses_inl(void);
// console: "enc" prints the encoder source and its state. Returns false for another command.
bool smol_enc_command(const char* cmd, const char* args);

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
