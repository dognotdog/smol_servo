#pragma once

#include <stdbool.h>
#include <stdint.h>

/**
 * Stored J results of the motor calibration (/motor_j.bin on littlefs), one record per method:
 * - pulses: the J pulses (id_jpulse). A bootstrap value: the speed loop of the speed levels, the ramps and the coasts needs a start J.
 *   id_dyn runs the J pulses only when no stored J can be used (or with "id_dyn full").
 * - ramps: the speed ramps (more accurate). id_dyn uses it as the start J when it exists, else the pulses record.
 * The start J only has to be accurate enough for the speed loop and for the start of the FOC Kalman filter, which then estimates J during the motion.
 * A new result of a method replaces the record of that method. Records are deleted only on demand (dyn_jstore clear).
 * J / k_t is the measured value: the user scales J with the k_t of the present psi_m. A record has the motor model of its measurement (np, phases):
 * the user does not use a record of another model.
 * All functions run on core 0. The flash write waits for smol_motor_jstore_core0_run(true) (loop state OFF, no sequence).
 */

typedef enum {
	SMOL_JSTORE_PULSES = 0,
	SMOL_JSTORE_RAMPS = 1,
	SMOL_JSTORE_N
} smol_jstore_kind_t;

typedef struct {
	// 1: valid, 0: empty
	uint32_t valid;
	// J (kg m^2), sd of J (kg m^2, 0: not known), k_t of the measurement (N m/A)
	float j;
	float sd;
	float kt;
	// motor model of the measurement
	uint32_t np;
	uint32_t phases;
	// results of this method stored since the last clear
	uint32_t count;
} smol_jstore_rec_t;

// method names for the log: "J pulses", "ramps"
const char* smol_motor_jstore_name(smol_jstore_kind_t k);
// read /motor_j.bin. Call after smol_fs_init(). Returns 0 when the file was read, or when there is no file (no records).
int smol_motor_jstore_load(void);
// the record of method k, NULL if empty
const smol_jstore_rec_t* smol_motor_jstore_get(smol_jstore_kind_t k);
// store a new result of method k (RAM; the file write follows in smol_motor_jstore_core0_run)
void smol_motor_jstore_put(smol_jstore_kind_t k, float j, float sd, float kt, uint32_t np, uint32_t phases);
// delete the record of method k, or all records (k < 0). The file write follows in smol_motor_jstore_core0_run.
void smol_motor_jstore_clear(int k);
void smol_motor_jstore_print(void);
// write the file if a record changed and may_write (the caller: loop state OFF, no sequence)
void smol_motor_jstore_core0_run(bool may_write);
