/**
 * Stored J results of the motor calibration, see smol_motor_jstore.h.
 *
 * File /motor_j.bin: header (magic, version, record count, record size), the records, CRC (lfs_crc over the header and the records).
 * The write uses a new file and a rename (littlefs replaces the old file in one step). A flash erase disables the interrupts of core 0 for up to several 10 ms
 * (no USB PD answers in this time), the same as the config and the current sense table.
 */

#include "smol_motor_jstore.h"

#include "smol_servo.h"
#include "smol_servo_loop.h"
#include "smol_fs.h"
#include "pico_debug.h"

#include <inttypes.h>
#include <stddef.h>
#include <string.h>

#define JSTORE_PATH "/motor_j.bin"
#define JSTORE_TMP_PATH "/motor_j.tmp"
#define JSTORE_MAGIC (0x4a4d5331u)  // "1SMJ" little endian
#define JSTORE_VERSION (1u)

typedef struct {
	uint32_t magic;
	uint32_t version;
	uint32_t n_rec;
	uint32_t rec_bytes;
} jstore_header_t;

static smol_jstore_rec_t _rec[SMOL_JSTORE_N];
// a record changed since the last file write
static bool _dirty = false;

static const char* const _names[SMOL_JSTORE_N] = {"J pulses", "ramps"};

const char* smol_motor_jstore_name(smol_jstore_kind_t k) {
	return ((unsigned)k < SMOL_JSTORE_N) ? _names[k] : "?";
}

static void _print_rec(smol_jstore_kind_t k) {
	const smol_jstore_rec_t* r = &_rec[k];
	if (r->valid != 1u)
		info_println("motor J store: %s: empty", _names[k]);
	else
		info_println("motor J store: %s: J %.2f g cm^2, sd %.2f g cm^2, k_t %.4f N m/A, np %" PRIu32 ", %" PRIu32 "-phase, %" PRIu32 " results since the last clear",
			_names[k], 1e7 * (double)r->j, 1e7 * (double)r->sd, (double)r->kt, r->np, r->phases, r->count);
}

void smol_motor_jstore_print(void) {
	for (int k = 0; k < SMOL_JSTORE_N; ++k)
		_print_rec((smol_jstore_kind_t)k);
	if (_dirty)
		info_println("motor J store: changes not written yet (the write follows when the loop is off)");
}

int smol_motor_jstore_load(void) {
	memset(_rec, 0, sizeof(_rec));
	_dirty = false;
	if (!smol_fs_is_mounted()) {
		warn_println("motor J store: no filesystem, no stored J");
		return -1;
	}
	lfs_t* lfs = smol_lfs();
	lfs_file_t file;
	int err = lfs_file_open(lfs, &file, JSTORE_PATH, LFS_O_RDONLY);
	if (err == LFS_ERR_NOENT) {
		info_println("motor J store: no %s, no stored J (id_dyn runs the J pulses)", JSTORE_PATH);
		return 0;
	}
	if (err < 0) {
		err_println("motor J store: open %s failed (%d)", JSTORE_PATH, err);
		return -1;
	}
	jstore_header_t h;
	smol_jstore_rec_t rec[SMOL_JSTORE_N];
	uint32_t crc_f = 0;
	int r = -1;
	if (lfs_file_read(lfs, &file, &h, sizeof(h)) != (lfs_ssize_t)sizeof(h))
		err_println("motor J store: %s is too short", JSTORE_PATH);
	else if ((h.magic != JSTORE_MAGIC) || (h.version != JSTORE_VERSION) || (h.n_rec != SMOL_JSTORE_N) || (h.rec_bytes != sizeof(smol_jstore_rec_t)))
		err_println("motor J store: %s has a wrong header (magic 0x%08" PRIx32 ", version %" PRIu32 ", %" PRIu32 " records of %" PRIu32 " bytes)", JSTORE_PATH, h.magic, h.version, h.n_rec, h.rec_bytes);
	else if ((lfs_file_read(lfs, &file, rec, sizeof(rec)) != (lfs_ssize_t)sizeof(rec)) || (lfs_file_read(lfs, &file, &crc_f, sizeof(crc_f)) != (lfs_ssize_t)sizeof(crc_f)))
		err_println("motor J store: %s is too short", JSTORE_PATH);
	else {
		uint32_t crc = lfs_crc(0xffffffffu, &h, sizeof(h));
		crc = lfs_crc(crc, rec, sizeof(rec));
		if (crc != crc_f)
			err_println("motor J store: %s has a wrong CRC", JSTORE_PATH);
		else
			r = 0;
	}
	lfs_file_close(lfs, &file);
	if (r != 0) {
		err_println("motor J store: no stored J in use (dyn_jstore clear all writes a new file)");
		return -1;
	}
	memcpy(_rec, rec, sizeof(_rec));
	info_println("motor J store: %s read", JSTORE_PATH);
	smol_motor_jstore_print();
	return 0;
}

const smol_jstore_rec_t* smol_motor_jstore_get(smol_jstore_kind_t k) {
	if (((unsigned)k >= SMOL_JSTORE_N) || (_rec[k].valid != 1u))
		return NULL;
	return &_rec[k];
}

void smol_motor_jstore_put(smol_jstore_kind_t k, float j, float sd, float kt, uint32_t np, uint32_t phases) {
	if ((unsigned)k >= SMOL_JSTORE_N)
		return;
	smol_jstore_rec_t* r = &_rec[k];
	const uint32_t count = (r->valid == 1u) ? r->count + 1u : 1u;
	r->valid = 1u;
	r->j = j;
	r->sd = sd;
	r->kt = kt;
	r->np = np;
	r->phases = phases;
	r->count = count;
	_dirty = true;
	info_println("motor J store: %s result stored: J %.2f g cm^2, sd %.2f g cm^2 (the file write follows when the loop is off)", _names[k], 1e7 * (double)j, 1e7 * (double)sd);
}

void smol_motor_jstore_clear(int k) {
	for (int i = 0; i < SMOL_JSTORE_N; ++i) {
		if ((k < 0) || (k == i)) {
			memset(&_rec[i], 0, sizeof(_rec[i]));
			info_println("motor J store: %s record deleted", _names[i]);
		}
	}
	_dirty = true;
}

static int _save(void) {
	if (!smol_fs_is_mounted()) {
		err_println("motor J store: no filesystem, not saved");
		return -1;
	}
	if (!smol_core1_is_ram_only()) {
		err_println("motor J store: core 1 init is not complete, flash write not allowed");
		return -1;
	}
	if (smol_servo_loop_bridge_switches()) {
		// not an error: the next call tries again
		return 1;
	}
	const jstore_header_t h = {.magic = JSTORE_MAGIC, .version = JSTORE_VERSION, .n_rec = SMOL_JSTORE_N, .rec_bytes = sizeof(smol_jstore_rec_t)};
	uint32_t crc = lfs_crc(0xffffffffu, &h, sizeof(h));
	crc = lfs_crc(crc, _rec, sizeof(_rec));
	lfs_t* lfs = smol_lfs();
	lfs_file_t file;
	int err = lfs_file_open(lfs, &file, JSTORE_TMP_PATH, LFS_O_WRONLY | LFS_O_CREAT | LFS_O_TRUNC);
	if (err < 0) {
		err_println("motor J store: open %s failed (%d)", JSTORE_TMP_PATH, err);
		return -1;
	}
	bool ok = (lfs_file_write(lfs, &file, &h, sizeof(h)) == (lfs_ssize_t)sizeof(h));
	ok = ok && (lfs_file_write(lfs, &file, _rec, sizeof(_rec)) == (lfs_ssize_t)sizeof(_rec));
	ok = ok && (lfs_file_write(lfs, &file, &crc, sizeof(crc)) == (lfs_ssize_t)sizeof(crc));
	err = lfs_file_close(lfs, &file);
	if (!ok || (err < 0)) {
		err_println("motor J store: write failed (%d)", err);
		lfs_remove(lfs, JSTORE_TMP_PATH);
		return -1;
	}
	err = lfs_rename(lfs, JSTORE_TMP_PATH, JSTORE_PATH);
	if (err < 0) {
		err_println("motor J store: rename failed (%d)", err);
		return -1;
	}
	info_println("motor J store: %s written, %u bytes", JSTORE_PATH, (unsigned)(sizeof(h) + sizeof(_rec) + sizeof(crc)));
	return 0;
}

void smol_motor_jstore_core0_run(bool may_write) {
	if (!_dirty || !may_write)
		return;
	const int r = _save();
	if (r > 0)
		return;
	// written, or an error: no new try in each call (the records stay in RAM)
	_dirty = false;
	if (r < 0)
		warn_println("motor J store: the records are in use, but not saved");
}
