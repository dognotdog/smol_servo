/**
 * Simulated peripherals: they replace smol_servo_adc.c, smol_servo_mag.c, smol_servo_drv.c, smol_config.c, smol_fs.c and pico_debug.c in the host simulator.
 * See notes/simulator-design.md, section 2.
 */
#include "sim_engine.h"
#include "sim_plant.h"

#include "sim_sdk.h"
#include "smol_servo.h"
#include "smol_servo_parameters.h"
#include "smol_servo_loop.h"
#include "smol_config.h"
#include "smol_qenc.h"
#include "smol_fs.h"
#include "pico_debug.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define ADC_COUNT_TO_VOLTAGE (ADC_REF_VOLTAGE / 4095.0f)

/**
 * Log (pico_debug.h)
 */
int sim_log_level = DEBUG_LEVEL_INF;
int64_t sim_last_log_clocks = 0;
const uint32_t dbg_one_million = 1000000u;

dbg_time_t dbg_time(void) {
	uint64_t us = (uint64_t)(sim_now / 150);
	dbg_time_t t = {.seconds = (uint32_t)(us / 1000000u), .microseconds = (uint32_t)(us % 1000000u)};
	return t;
}

int picobug_printf(dbg_id_t id, dbg_level_t level, const char* fmt, ...) {
	(void)id;
	if ((int)level < sim_log_level)
		return 0;
	sim_last_log_clocks = sim_now;
	va_list ap;
	va_start(ap, fmt);
	int n = vfprintf(SIM_OUT, fmt, ap);
	va_end(ap);
	return n;
}

void picobug_set_level(int id, dbg_level_t level) {
	(void)id;
	(void)level;
}

void picobug_process_core1_queue(void) {}

bool smol_core1_is_ram_only(void) {
	return true;
}

/**
 * ADC (smol_servo_adc.c)
 */
void smol_adc_init(void) {}

void smol_adc_start(void) {
	sim_adc_started = true;
}

void smol_adc_get_isense_counts(uint16_t counts[3][2]) {
	for (int i = 0; i < 3; ++i)
		for (int j = 0; j < 2; ++j)
			counts[i][j] = (uint16_t)sim_adc_read_buf[i][j];
}

void smol_adc_get_isense_values(float values[3][2]) {
	for (size_t i = 0; i < 3; ++i) {
		for (size_t j = 0; j < 2; ++j)
			values[i][j] = sim_adc_read_buf[i][j] * ADC_COUNT_TO_VOLTAGE;
	}
}

float smol_adc_last_voltage(size_t channel) {
	return (channel < 3) ? sim_adc_read_buf[channel][0] * ADC_COUNT_TO_VOLTAGE : 0.0f;
}

float smol_adc_last_voltage2(size_t channel) {
	return (channel < 3) ? sim_adc_read_buf[channel][1] * ADC_COUNT_TO_VOLTAGE : 0.0f;
}

float smol_adc_vbus(void) {
	uint16_t code = sim_adc_code(sim_cfg.vbus * ADC_VBUS_DIV);
	return code * ADC_COUNT_TO_VOLTAGE / ADC_VBUS_DIV;
}

float smol_adc_vdd(void) {
	uint16_t code = sim_adc_code(10.2 * ADC_VDD_DIV);
	return code * ADC_COUNT_TO_VOLTAGE / ADC_VDD_DIV;
}

float smol_chip_temperature_celsius(void) {
	return 30.0f;
}

uint32_t smol_adc_block_index(void) {
	return (uint32_t)sim_n_wrap;
}

void smol_adc_irq_time_reset(void) {}

void smol_adc_print_irq_timing(void) {
	info_println("adc irq timing: not simulated");
}

int smol_adc_set_irq_tail_delay(uint32_t clocks) {
	(void)clocks;
	return 0;
}

uint32_t smol_adc_irq_tail_delay(void) {
	return 0;
}

/**
 * Encoder (smol_servo_mag.c): AS5047D ANGLEUNC, 14 bits with the even parity bit 15, with the hardware timing (notes/timing-review.md 1.2):
 * - values[1] is latched at the CSn rise of MAG frame 1 of the last loop, 25.49 us before the loop wrap. values[0] at 50.49 us before the wrap.
 * - ANGLEUNC sample period (notes/timing-review.md 12.3): the register gets a new sample every mag_sample_us (0: a new sample at each read), at the times
 *   mag_sample_phase_us + j mag_sample_us of the sim time (not synchronized to the loop). The latch reads the last sample before the latch, the noise is the same until the next sample.
 * - The sample at u is the angle of mag_delay_us (AS5047D core delay) before u.
 * - The sim calls this at the loop entry. It takes the angle back from the plant state with the speed of now (constant speed over approx. 245 us).
 * smol_mag_get_reading_ages_ns returns the firmware values of smol_servo_mag.c (core delay 100 us plus the mean sample age 45 us), not the sim values:
 * a different mag_delay_us or mag_sample_us tests a wrong delay assumption.
 */
#define SIM_MAG_LATCH1_NS (25490.0)
#define SIM_MAG_LATCH0_NS (50490.0)
#define SIM_MAG_FW_AGE_NS (SMOL_MAG_CORE_DELAY_NS + SMOL_MAG_SAMPLE_AGE_NS)

void smol_mag_init(void) {}

void smol_mag_start(void) {}

static uint32_t _mag_angle(const sim_plant_state_t* s, double age_s) {
	// Offset in deg, INL amplitudes in counts, INL phases in deg.
	double th = s->theta_m - s->omega_m * age_s;
	double turns = th / (2.0 * M_PI) + sim_cfg.mag_offset_deg / 360.0;
	turns += (sim_cfg.mag_inl1_counts * sin(th + sim_cfg.mag_inl1_deg * M_PI / 180.0) + sim_cfg.mag_inl2_counts * sin(2.0 * th + sim_cfg.mag_inl2_deg * M_PI / 180.0)
		+ sim_cfg.mag_inl4_counts * sin(4.0 * th + sim_cfg.mag_inl4_deg * M_PI / 180.0)) / 16384.0;
	turns -= floor(turns);
	double c = turns * 16384.0;
	if (sim_cfg.mag_noise_counts > 0.0) {
		// Gaussian noise (Box-Muller) from a xorshift generator with the seed of the config, so that runs repeat
		static uint64_t x = 0;
		if (x == 0) {
			x = 0x9e3779b97f4a7c15ull ^ ((uint64_t)sim_cfg.seed * 0xbf58476d1ce4e5b9ull);
			if (x == 0)
				x = 1;
		}
		double r[2];
		for (int k = 0; k < 2; ++k) {
			x ^= x << 13;
			x ^= x >> 7;
			x ^= x << 17;
			r[k] = ((double)(x >> 11) + 0.5) / 9007199254740992.0;
		}
		c += sim_cfg.mag_noise_counts * sqrt(-2.0 * log(r[0])) * cos(2.0 * M_PI * r[1]);
		c = fmod(c + 16384.0, 16384.0);
	}
	uint32_t a = (uint32_t)c & 0x3fff;
	uint32_t par = (uint32_t)__builtin_popcount(a) & 1u;
	return a | (par << 15);
}

// the reading of the latch at latch_ns before now (now_ns: the sim time). With the sample period: the last sample before the latch.
static uint32_t _mag_reading(const sim_plant_state_t* s, double now_ns, double latch_ns) {
	// the last sample (j), from the sim time last_ns: a new sim run (sim time back, or a gap) clears it
	static int64_t last_j = INT64_MIN;
	static uint32_t last_v = 0;
	static double last_ns = 0.0;
	const double core_ns = sim_cfg.mag_delay_us * 1e3;
	const double ts_ns = sim_cfg.mag_sample_us * 1e3;
	if (!(ts_ns > 0.0))
		return _mag_angle(s, 1e-9 * (latch_ns + core_ns));
	const double tl = now_ns - latch_ns - sim_cfg.mag_sample_phase_us * 1e3;
	const int64_t j = (int64_t)floor(tl / ts_ns);
	if ((j != last_j) || (now_ns < last_ns) || (now_ns - last_ns > 1e6)) {
		last_j = j;
		last_v = _mag_angle(s, 1e-9 * (now_ns - sim_cfg.mag_sample_phase_us * 1e3 - (double)j * ts_ns + core_ns));
	}
	last_ns = now_ns;
	return last_v;
}

// quadrature encoder model (enc_quad 1): the count of the shaft angle at the loop wrap (minus the PIO delay model), the firmware conversion smol_qenc_word
static smol_qenc_state_t _qenc_st;

static uint32_t _qenc_reading(const sim_plant_state_t* s, double age_s) {
	const double th = s->theta_m - s->omega_m * age_s;
	const double c = floor((th / (2.0 * M_PI) + sim_cfg.mag_offset_deg / 360.0) * (double)SMOL_QENC_CPR);
	const int64_t ci = (int64_t)c;
	return smol_qenc_word(&_qenc_st, (uint32_t)(uint64_t)ci, 0u);
}

void smol_mag_get_reading_values(uint32_t values[2]) {
	sim_plant_state_t s;
	sim_plant_state(&s);
	if (sim_cfg.enc_quad != 0.0) {
		const double since_wrap_ns = (double)(uint32_t)((uint32_t)sim_now - smol_servo_loop_wrap_clocks()) * (1e9 / SIM_CLK_HZ);
		const uint32_t w = _qenc_reading(&s, 1e-9 * (since_wrap_ns + (double)SMOL_QENC_AGE_NS));
		values[0] = w;
		values[1] = w;
		return;
	}
	// time since the loop wrap (the wrap time stamp of smol_servo_loop.c, sysclk)
	const double since_wrap_ns = (double)(uint32_t)((uint32_t)sim_now - smol_servo_loop_wrap_clocks()) * (1e9 / SIM_CLK_HZ);
	const double now_ns = (double)sim_now * (1e9 / SIM_CLK_HZ);
	// the older latch first: both latches can read the same sample
	values[0] = _mag_reading(&s, now_ns, since_wrap_ns + SIM_MAG_LATCH0_NS);
	values[1] = _mag_reading(&s, now_ns, since_wrap_ns + SIM_MAG_LATCH1_NS);
}

void smol_mag_get_reading_ages_ns(int32_t ages[2]) {
	if (sim_cfg.enc_quad != 0.0) {
		ages[0] = SMOL_QENC_AGE_NS;
		ages[1] = SMOL_QENC_AGE_NS;
		return;
	}
	ages[0] = (int32_t)SIM_MAG_LATCH0_NS + SIM_MAG_FW_AGE_NS;
	ages[1] = (int32_t)SIM_MAG_LATCH1_NS + SIM_MAG_FW_AGE_NS;
}

/**
 * Encoder source (smol_servo_mag.c): the AS5047D model, or the quadrature encoder model with enc_quad 1.
 */
smol_enc_t smol_enc_type(void) {
	return (sim_cfg.enc_quad != 0.0) ? SMOL_ENC_QUAD : SMOL_ENC_AS5047D;
}

const char* smol_enc_name(void) {
	return (sim_cfg.enc_quad != 0.0) ? "quadrature (sim)" : "AS5047D";
}

float smol_enc_step_counts(void) {
	return (sim_cfg.enc_quad != 0.0) ? SMOL_QENC_STEP_COUNTS : 1.0f;
}

bool smol_enc_uses_inl(void) {
	return sim_cfg.enc_quad == 0.0;
}

/**
 * Configuration (smol_config.c)
 */
static smol_config_t _config = {
	.isense_gain = 20,
	.bbmclks = TMC_BBMCLKS,
	.drvstrength = TMC_DRVSTRENGTH,
	.motor_i_rated_ma = 2000,
	.encoder = 0,
};

const smol_config_t* smol_config(void) {
	return &_config;
}

float smol_config_motor_i_rated(float def_a) {
	return (_config.motor_i_rated_ma > 0) ? 1e-3f * (float)_config.motor_i_rated_ma : def_a;
}

bool smol_config_is_loaded(void) {
	return true;
}

/**
 * TMC6200 (smol_servo_drv.c)
 */
static bool _drv_enabled = false;

void smol_drv_init(void) {}
void smol_drv_log_status(void) {}

bool smol_drv_is_ready(void) {
	return true;
}

int32_t smol_drv_bbmclks(void) {
	return _config.bbmclks;
}

int32_t smol_drv_bbm_ns(void) {
	return (int32_t)(1e9 * (double)_config.bbmclks / TMC_FCLK_HZ + 0.5);
}

float smol_drv_isense_gain(void) {
	return (float)_config.isense_gain;
}

int smol_drv_enable(void) {
	if (smol_servo_loop_isense_zero_is_busy()) {
		err_println("TMC6200 enable: current sense zero calibration is busy");
		return -1;
	}
	sim_cfg.t_bbm_ns = (double)smol_drv_bbm_ns();
	sim_cfg.gain = (double)_config.isense_gain;
	_drv_enabled = true;
	sim_plant_set_driver(true);
	info_println("TMC6200 enabled (sim), BBM %d ns, gain %d, VBUS %.2f V", (int)smol_drv_bbm_ns(), (int)_config.isense_gain, sim_cfg.vbus);
	return 0;
}

int smol_drv_set_isense_gain(int32_t gain) {
	if (_drv_enabled)
		return -1;
	_config.isense_gain = gain;
	sim_cfg.gain = (double)gain;
	smol_servo_loop_isense_gain_changed();
	return 0;
}

int32_t smol_drv_fclktrim(int32_t trim) {
	(void)trim;
	warn_println("drv_fclk: not in the sim");
	return -1;
}

int smol_drv_set_switching(int32_t bbmclks, int32_t drvstrength) {
	if (_drv_enabled)
		return -1;
	_config.bbmclks = bbmclks;
	_config.drvstrength = drvstrength;
	return 0;
}

void smol_drv_disable(void) {
	_drv_enabled = false;
	sim_plant_set_driver(false);
}

bool smol_drv_is_enabled(void) {
	return _drv_enabled;
}

void smol_drv_run(void) {}
// no USB PD in the simulator (the coast fit calls it during the long evaluation)
void smol_usb_pd_run(void) {}

uint32_t smol_usb_pd_contract_mv(void) {
	return (uint32_t)lround(sim_cfg.vbus * 1000.0);
}

uint32_t smol_usb_pd_contract_ma(void) {
	return (uint32_t)lround(sim_cfg.pd_i * 1000.0);
}

/**
 * littlefs on a RAM block device (smol_fs.c)
 */
#define FS_BLOCK_SIZE (4096)
#define FS_BLOCK_COUNT (64)
static uint8_t _flash[FS_BLOCK_COUNT][FS_BLOCK_SIZE];
static lfs_t _lfs;
static bool _mounted = false;

static int _bd_read(const struct lfs_config* c, lfs_block_t block, lfs_off_t off, void* buffer, lfs_size_t size) {
	(void)c;
	memcpy(buffer, &_flash[block][off], size);
	return LFS_ERR_OK;
}

static int _bd_prog(const struct lfs_config* c, lfs_block_t block, lfs_off_t off, const void* buffer, lfs_size_t size) {
	(void)c;
	memcpy(&_flash[block][off], buffer, size);
	return LFS_ERR_OK;
}

static int _bd_erase(const struct lfs_config* c, lfs_block_t block) {
	(void)c;
	memset(_flash[block], 0xff, FS_BLOCK_SIZE);
	return LFS_ERR_OK;
}

static int _bd_sync(const struct lfs_config* c) {
	(void)c;
	return LFS_ERR_OK;
}

static const struct lfs_config _cfg = {
	.read = _bd_read,
	.prog = _bd_prog,
	.erase = _bd_erase,
	.sync = _bd_sync,
	.read_size = 16,
	.prog_size = 256,
	.block_size = FS_BLOCK_SIZE,
	.block_count = FS_BLOCK_COUNT,
	.cache_size = 256,
	.lookahead_size = 16,
	.block_cycles = 500,
};

lfs_t* smol_lfs(void) {
	return &_lfs;
}

void smol_fs_init(void) {
	memset(_flash, 0xff, sizeof(_flash));
	if (lfs_format(&_lfs, &_cfg) == 0 && lfs_mount(&_lfs, &_cfg) == 0)
		_mounted = true;
}

void smol_fs_run(void) {}

bool smol_fs_is_mounted(void) {
	return _mounted;
}
