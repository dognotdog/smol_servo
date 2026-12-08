#pragma once

#include <stdbool.h>
#include <stdint.h>

/**
 * smol-servo configuration, stored as a flat JSON object in /config.json on the littlefs flash filesystem.
 *
 * Example:
 * {
 *   "version": 1,
 *   "isense_gain": 20,
 *   "bbmclks": 4,
 *   "drvstrength": 2,
 *   "motor_i_rated_ma": 2000,
 *   "encoder": 0
 * }
 *
 * Rules:
 * - Only a flat object of "key": value pairs. A nested object or array as a value is ignored with a warning.
 * - A missing key, or a key with an invalid value, keeps its default value.
 * - An unknown key is ignored with a warning.
 * - On a JSON syntax error, all keys keep their default values.
 *
 * All functions run on core 0.
 */

#define SMOL_CONFIG_VERSION (1)

typedef struct {
	// TMC6200 current sense amplifier gain: 5, 10 or 20
	int32_t isense_gain;
	// TMC6200 break-before-make time (dead time): 0..15, 42 ns each (typ.)
	int32_t bbmclks;
	// TMC6200 gate driver current: 0..3
	int32_t drvstrength;
	// rated current of the motor, mA. 0: not set, else 100..5000. The firmware uses it as the amplitude of the current vector (the peak current of each phase). The common terminal then carries up to sqrt(2) times this value.
	// Users: the limit of the commanded id_spin current, and the terminal abort limit of the dyn tests (smol_motor_dyn.c). The FOC abort limit (FOC_ABORT_A) does not use it.
	int32_t motor_i_rated_ma;
	// encoder source (smol_servo.h, smol_enc_t): 0 the AS5047D (SPI), 1 the quadrature encoder on J11 (smol_qenc.h, AS5047D not used).
	// main() reads it once before the core 1 init: a change applies after a reboot (cfg_save, then reset).
	int32_t encoder;
} smol_config_t;

const smol_config_t* smol_config(void);

// read /config.json and apply the values. Call after smol_fs_init(). Not allowed while the driver is enabled. Returns 0 when the file was read without errors, or when there is no file.
int smol_config_load(void);
// true after the last smol_config_load() returned 0. smol_drv_enable() is blocked until then.
bool smol_config_is_loaded(void);
// write /config.json. Allowed only while core 1 runs from RAM only. Returns 0 on success.
int smol_config_save(void);
// set one key from a string value and apply it. Returns 0 on success.
int smol_config_set(const char* key, const char* value);
void smol_config_print(void);
// rated motor current, A, or def_a when motor_i_rated_ma is not set
float smol_config_motor_i_rated(float def_a);
