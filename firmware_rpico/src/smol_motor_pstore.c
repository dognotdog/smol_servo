/**
 * Stored motor model, see smol_motor_pstore.h.
 *
 * The write uses a new file and a rename (littlefs replaces the old file in one step). A flash erase disables the interrupts of core 0 for up to several 10 ms
 * (no USB PD answers in this time), the same as the config, the current sense table and the J store.
 */

#include "smol_motor_pstore.h"

#include "smol_servo.h"
#include "smol_servo_loop.h"
#include "smol_fs.h"
#include "pico_debug.h"

#include <inttypes.h>
#include <stddef.h>
#include <string.h>

#define PSTORE_PATH "/motor_param.bin"
#define PSTORE_TMP_PATH "/motor_param.tmp"
#define PSTORE_MAGIC (0x504d5331u)  // "1SMP" little endian
// change it with each change of smol_pstore_rec_t (fields, order, meaning, units): rec_bytes finds only a change of the size
#define PSTORE_VERSION (2u)
// version 1: the record without dsub_a, dsub_b (at the end)
#define PSTORE_V1_BYTES ((uint32_t)offsetof(smol_pstore_rec_t, dsub_a))

typedef struct {
	uint32_t magic;
	uint32_t version;
	uint32_t rec_bytes;
} pstore_header_t;

int smol_motor_pstore_read(smol_pstore_rec_t* out) {
	if (!smol_fs_is_mounted()) {
		warn_println("motor model store: no filesystem, no stored model");
		return -1;
	}
	lfs_t* lfs = smol_lfs();
	lfs_file_t file;
	int err = lfs_file_open(lfs, &file, PSTORE_PATH, LFS_O_RDONLY);
	if (err == LFS_ERR_NOENT)
		return 1;
	if (err < 0) {
		err_println("motor model store: open %s failed (%d)", PSTORE_PATH, err);
		return -1;
	}
	pstore_header_t h;
	smol_pstore_rec_t rec;
	memset(&rec, 0, sizeof(rec));
	uint32_t crc_f = 0;
	int r = -1;
	if (lfs_file_read(lfs, &file, &h, sizeof(h)) != (lfs_ssize_t)sizeof(h))
		err_println("motor model store: %s is too short", PSTORE_PATH);
	else if ((h.magic != PSTORE_MAGIC) || !(((h.version == PSTORE_VERSION) && (h.rec_bytes == sizeof(smol_pstore_rec_t))) || ((h.version == 1u) && (h.rec_bytes == PSTORE_V1_BYTES))))
		err_println("motor model store: %s has a wrong header (magic 0x%08" PRIx32 ", version %" PRIu32 ", record of %" PRIu32 " bytes)", PSTORE_PATH, h.magic, h.version, h.rec_bytes);
	else if ((lfs_file_read(lfs, &file, &rec, h.rec_bytes) != (lfs_ssize_t)h.rec_bytes) || (lfs_file_read(lfs, &file, &crc_f, sizeof(crc_f)) != (lfs_ssize_t)sizeof(crc_f)))
		err_println("motor model store: %s is too short", PSTORE_PATH);
	else {
		uint32_t crc = lfs_crc(0xffffffffu, &h, sizeof(h));
		crc = lfs_crc(crc, &rec, h.rec_bytes);
		if (crc != crc_f)
			err_println("motor model store: %s has a wrong CRC", PSTORE_PATH);
		else {
			r = 0;
			if (h.version == 1u)
				info_println("motor model store: %s has version 1: no detent sub-harmonics (0 until the next spin test)", PSTORE_PATH);
		}
	}
	lfs_file_close(lfs, &file);
	if (r == 0)
		memcpy(out, &rec, sizeof(rec));
	return r;
}

int smol_motor_pstore_write(const smol_pstore_rec_t* rec) {
	if (!smol_fs_is_mounted()) {
		err_println("motor model store: no filesystem, not saved");
		return -1;
	}
	if (!smol_core1_is_ram_only()) {
		err_println("motor model store: core 1 init is not complete, flash write not allowed");
		return -1;
	}
	if (smol_servo_loop_bridge_switches()) {
		// not an error: the next call tries again
		return 1;
	}
	const pstore_header_t h = {.magic = PSTORE_MAGIC, .version = PSTORE_VERSION, .rec_bytes = sizeof(smol_pstore_rec_t)};
	uint32_t crc = lfs_crc(0xffffffffu, &h, sizeof(h));
	crc = lfs_crc(crc, rec, sizeof(*rec));
	lfs_t* lfs = smol_lfs();
	lfs_file_t file;
	int err = lfs_file_open(lfs, &file, PSTORE_TMP_PATH, LFS_O_WRONLY | LFS_O_CREAT | LFS_O_TRUNC);
	if (err < 0) {
		err_println("motor model store: open %s failed (%d)", PSTORE_TMP_PATH, err);
		return -1;
	}
	bool ok = (lfs_file_write(lfs, &file, &h, sizeof(h)) == (lfs_ssize_t)sizeof(h));
	ok = ok && (lfs_file_write(lfs, &file, rec, sizeof(*rec)) == (lfs_ssize_t)sizeof(*rec));
	ok = ok && (lfs_file_write(lfs, &file, &crc, sizeof(crc)) == (lfs_ssize_t)sizeof(crc));
	err = lfs_file_close(lfs, &file);
	if (!ok || (err < 0)) {
		err_println("motor model store: write failed (%d)", err);
		lfs_remove(lfs, PSTORE_TMP_PATH);
		return -1;
	}
	err = lfs_rename(lfs, PSTORE_TMP_PATH, PSTORE_PATH);
	if (err < 0) {
		err_println("motor model store: rename failed (%d)", err);
		return -1;
	}
	info_println("motor model store: %s written, %u bytes", PSTORE_PATH, (unsigned)(sizeof(h) + sizeof(*rec) + sizeof(crc)));
	return 0;
}

int smol_motor_pstore_remove(void) {
	if (!smol_fs_is_mounted()) {
		err_println("motor model store: no filesystem, not deleted");
		return -1;
	}
	if (!smol_core1_is_ram_only()) {
		err_println("motor model store: core 1 init is not complete, flash write not allowed");
		return -1;
	}
	const int err = lfs_remove(smol_lfs(), PSTORE_PATH);
	if ((err < 0) && (err != LFS_ERR_NOENT)) {
		err_println("motor model store: delete %s failed (%d)", PSTORE_PATH, err);
		return -1;
	}
	info_println("motor model store: %s deleted", PSTORE_PATH);
	return 0;
}

bool smol_motor_pstore_exists(void) {
	if (!smol_fs_is_mounted())
		return false;
	struct lfs_info info;
	return lfs_stat(smol_lfs(), PSTORE_PATH, &info) == 0;
}
