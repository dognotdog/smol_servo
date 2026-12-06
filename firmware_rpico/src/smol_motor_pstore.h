#pragma once

/**
 * Stored motor model: the parameters of smol_motor_dyn.c (the spin test, the speed levels, the J pulses, the ramps, the coasts, dyn_set), so that a restart keeps the calibration.
 *
 * File /motor_param.bin: header (magic, version, record size), one record, CRC (lfs_crc over the header and the record). The write uses a new file and a rename.
 * smol_motor_dyn.c fills the record (_pstore_pack) and uses a read record (_pstore_apply). This module only reads and writes the file.
 * The record is correct only for the same motor and the same encoder mounting (theta0, INL). After a change of the motor or the magnet: dyn_pstore clear, then a new calibration.
 * The test settings (i_max, f_i, f_w, id_run_ma, skew, pwm_rip, kf) are not in the record: a restart sets their defaults.
 */

#include <stdbool.h>
#include <stdint.h>

#include "smol_motor_param.h"

// flags of smol_pstore_rec_t.flags
#define SMOL_PSTORE_THETA0 (1u << 0)
#define SMOL_PSTORE_SPIN (1u << 1)
#define SMOL_PSTORE_PSI (1u << 2)

// A change of this record (fields, order, meaning, units) needs a new PSTORE_VERSION (smol_motor_pstore.c): a file of an old version is then not used,
// except version 1 (the record up to dsub_a, the read sets the new fields to 0).
typedef struct {
	// motor: phases 2 or 3, phase sequence, shared terminal, pole pairs, detent harmonic of the tests
	uint32_t phases;
	uint32_t seq;
	uint32_t shared;
	uint32_t np;
	uint32_t det_h;
	// SMOL_PSTORE_*: theta0 is known, the spin test result (det_*, rip_*) is known, psi_m is from the speed levels
	uint32_t flags;
	// R, R_dt (Ohm), L (H), psi_m (Wb), theta0 (rev), INL (counts), t_adv (s, 0: the timing value)
	float r;
	float r_dt;
	float l;
	float psi;
	float theta0;
	float inl[SMOL_INL_N];
	float t_adv;
	// friction: coasts (tau_c, b), current at constant speed (tau_ci, b_i), N m and N m s
	float tau_c;
	float b;
	float tau_ci;
	float b_i;
	// J and its sd (kg m^2), k_t of the J measurement (N m/A, 0: from dyn_set), source of J (smol_motor_dyn.c dyn_j_src_t, the stored values)
	float j;
	float j_sd;
	float j_kt;
	uint32_t j_src;
	// spin test: detent and ripple (A), det_th0 (rad), detent harmonic of the result, friction current (A)
	float det_a[2];
	float det_b[2];
	float det_th0;
	uint32_t det_h_res;
	float rip_a[2];
	float rip_b[2];
	float spin_fric;
	// version 2: detent sub-harmonics det_h / 2 and 3 det_h / 2 (A). A version 1 file has a record without these fields: the read sets them to 0.
	float dsub_a[2];
	float dsub_b[2];
} smol_pstore_rec_t;

// read /motor_param.bin into r. Returns 0: read, 1: no file, -1: error (no file system, wrong header, wrong CRC).
int smol_motor_pstore_read(smol_pstore_rec_t* r);
// write r to /motor_param.bin (core 0, only while the loop is off). Returns 0: written, 1: not now (the bridge switches), -1: error.
int smol_motor_pstore_write(const smol_pstore_rec_t* r);
// delete /motor_param.bin. Returns 0: deleted or no file, -1: error.
int smol_motor_pstore_remove(void);
// the file exists
bool smol_motor_pstore_exists(void);
