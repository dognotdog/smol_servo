#include "smol_servo.h"

#include "hardware/flash.h"
#include "pico/flash.h"
#include "pico/time.h"
#include "pico/platform/panic.h"


#include "pico_debug.h"
#include "smol_config.h"
#include "smol_motor_jstore.h"
#include "smol_motor_dyn.h"

#include "lfs.h"
#include "smol_fs.h"
#include "hardware/sync.h"
#include "hardware/structs/qmi.h"
#include "hardware/structs/pads_qspi.h"
#include "hardware/xip_cache.h"
#include "pico/bootrom.h"

#include <stddef.h>
#include <string.h>

extern char __flash_binary_start;
extern char __flash_storage_begin;
extern char __flash_storage_end;

#define FS_BLOCK_SIZE (FLASH_SECTOR_SIZE)
#define FS_TIMEOUT_MS (100)


// variables used by the filesystem
static lfs_t lfs;
static bool _mounted = false;

bool smol_fs_is_mounted(void) {
	return _mounted;
}

lfs_t* smol_lfs(void) {
	return &lfs;
}

volatile uint32_t smol_fs_flash_op = SMOL_FS_OP_NONE;
volatile uint32_t smol_fs_flash_seq = 0;

volatile uint32_t smol_fs_flash_step = SMOL_FS_STEP_NONE;

/**
 * Flash erase or program: the same steps as the SDK flash_range_erase() / flash_range_program() (hardware_flash/flash.c, SDK 2.2.0), but without the ROM connect_internal_flash.
 * - connect_internal_flash resets IO_QSPI and PADS_QSPI through RESETS. During this reset, APB accesses of core 1 wait up to approx. 2.2 us (PWM, ADC, also the ADC trigger DMA). This makes the realtime loop late (notes/servo-loop-design.md, section 3.4).
 * - The step is not necessary here: boot2 connected the QSPI pads to the QMI at boot, and the firmware does not change them.
 * - Other differences: the boot2 copy is made here, and QMI window 1 is always restored (no PSRAM on CS1).
 * - smol_fs_flash_step marks the step, for the core 1 bus probe (DEBUG_BUS_PROBE, smol_bus_probe.c).
 */
#define BOOT2_WORDS (64)
static uint32_t _boot2[BOOT2_WORDS];
static bool _boot2_ok = false;

static void __no_inline_not_in_flash_func(_rom_flash_op)(bool erase, uint32_t offs, const uint8_t* data, size_t count) {
	rom_flash_exit_xip_fn exit_xip = (rom_flash_exit_xip_fn)rom_func_lookup_inline(ROM_FUNC_FLASH_EXIT_XIP);
	rom_flash_range_erase_fn rom_erase = (rom_flash_range_erase_fn)rom_func_lookup_inline(ROM_FUNC_FLASH_RANGE_ERASE);
	rom_flash_range_program_fn rom_program = (rom_flash_range_program_fn)rom_func_lookup_inline(ROM_FUNC_FLASH_RANGE_PROGRAM);
	rom_flash_flush_cache_fn flush = (rom_flash_flush_cache_fn)rom_func_lookup_inline(ROM_FUNC_FLASH_FLUSH_CACHE);
	if (!_boot2_ok) {
		const volatile uint32_t* from = (const volatile uint32_t*)BOOTRAM_BASE;
		for (size_t i = 0; i < BOOT2_WORDS; ++i)
			_boot2[i] = from[i];
		_boot2_ok = true;
	}
	uint32_t pads[count_of(pads_qspi_hw->io)];
	smol_fs_flash_step = SMOL_FS_STEP_CLEAN;
	// commit pending writes to external RAM before the flush
	xip_cache_clean_all();
	for (size_t i = 0; i < count_of(pads_qspi_hw->io); ++i)
		pads[i] = pads_qspi_hw->io[i];
	uint32_t m1_timing = qmi_hw->m[1].timing, m1_rcmd = qmi_hw->m[1].rcmd, m1_rfmt = qmi_hw->m[1].rfmt;
	// no flash access after this point
	__compiler_memory_barrier();
	smol_fs_flash_step = SMOL_FS_STEP_EXIT_XIP;
	exit_xip();
	smol_fs_flash_step = SMOL_FS_STEP_ROM_OP;
	if (erase)
		rom_erase(offs, count, FLASH_BLOCK_SIZE, 0xd8);
	else
		rom_program(offs, data, count);
	smol_fs_flash_step = SMOL_FS_STEP_FLUSH;
	// also removes the CSn IO force of exit_xip
	flush();
	smol_fs_flash_step = SMOL_FS_STEP_XIP_SETUP;
	((void (*)(void))((intptr_t)_boot2 + 1))();
	smol_fs_flash_step = SMOL_FS_STEP_RESTORE;
	for (size_t i = 0; i < count_of(pads_qspi_hw->io); ++i)
		pads_qspi_hw->io[i] = pads[i];
	qmi_hw->m[1].timing = m1_timing;
	qmi_hw->m[1].rcmd = m1_rcmd;
	qmi_hw->m[1].rfmt = m1_rfmt;
	__compiler_memory_barrier();
	smol_fs_flash_step = SMOL_FS_STEP_NONE;
}

static void _op_begin(smol_fs_op_t op) {
	smol_fs_flash_op = op;
	smol_fs_flash_seq += 1;
	__dmb();
}

static void _op_end(void) {
	__dmb();
	smol_fs_flash_op = SMOL_FS_OP_NONE;
	smol_fs_flash_seq += 1;
}

static int _flash_read(const struct lfs_config *c, lfs_block_t block, lfs_off_t off, void *buffer, lfs_size_t size) {
	const uint8_t* flash_begin = &__flash_storage_begin;
	memcpy(buffer, flash_begin + block * c->block_size + off, size);

	return LFS_ERR_OK;
}

typedef struct {
	uintptr_t offs;
	const void* buffer;
	size_t size;
} _program_params_t;

static void _safe_prog(void* context) {
	_program_params_t* param = context;
	_rom_flash_op(false, param->offs, param->buffer, param->size);
}

static int _flash_prog(const struct lfs_config *c, lfs_block_t block, lfs_off_t off, const void *buffer, lfs_size_t size) {
	uintptr_t flash_begin = (uintptr_t)&__flash_binary_start;
	uintptr_t storage_begin = (uintptr_t)&__flash_storage_begin;
	uintptr_t flash_offs = (storage_begin - flash_begin) + block * c->block_size + off;

	_program_params_t param = {
		.offs = flash_offs,
		.buffer = buffer,
		.size = size,
	};

	_op_begin(SMOL_FS_OP_PROGRAM);
	int result = flash_safe_execute(_safe_prog, &param, FS_TIMEOUT_MS);
	_op_end();
	if (result != PICO_OK) {
		err_println("FLASH write failed with error %i", result);
		return LFS_ERR_IO;
	}

	const uint8_t* written_block = (const uint8_t*)flash_begin + flash_offs;

	result = memcmp(buffer, written_block, size);
	if (result != 0) {
		err_println("FLASH write verification failed.");		
		return LFS_ERR_CORRUPT;
	}

	return LFS_ERR_OK;
}

static void _safe_erase(void* context) {
	uintptr_t* offs = context;
	// one sector (ROM: block erase only for an aligned 64 KB range)
	_rom_flash_op(true, *offs, NULL, FLASH_SECTOR_SIZE);
}

static int _flash_erase(const struct lfs_config *c, lfs_block_t block) {
	assert(c->block_size == FS_BLOCK_SIZE);
	uintptr_t flash_begin = (uintptr_t)&__flash_binary_start;
	uintptr_t storage_begin = (uintptr_t)&__flash_storage_begin;
	uintptr_t flash_offs = (storage_begin - flash_begin) + block * c->block_size;

	_op_begin(SMOL_FS_OP_ERASE);
	int result = flash_safe_execute(_safe_erase, &flash_offs, FS_TIMEOUT_MS);
	_op_end();
	if (result != PICO_OK) {
		err_println("FLASH erase failed with error %i.", result);	
		return LFS_ERR_IO;
	}

	const uint8_t* erased_block = (const uint8_t*)flash_begin + flash_offs;

	for (size_t i = 0; i < c->block_size; ++i) {
		if (erased_block[i] != 0xFF) {
			err_println("FLASH erase verification failed.");
			return LFS_ERR_CORRUPT;
		}
	}

	return LFS_ERR_OK;
}

typedef struct {
	uint32_t offs;
	size_t n;
} _raw_erase_t;

static void _safe_raw_erase(void* context) {
	const _raw_erase_t* e = context;
	for (size_t o = 0; o < e->n; o += FLASH_SECTOR_SIZE)
		_rom_flash_op(true, e->offs + o, NULL, FLASH_SECTOR_SIZE);
}

int smol_fs_raw_program(uint32_t offs, const uint8_t* data, size_t n) {
	_program_params_t param = {.offs = offs, .buffer = data, .size = n};
	_op_begin(SMOL_FS_OP_PROGRAM);
	const int r = flash_safe_execute(_safe_prog, &param, FS_TIMEOUT_MS);
	_op_end();
	return r;
}

int smol_fs_raw_erase(uint32_t offs, size_t n) {
	_raw_erase_t e = {.offs = offs, .n = n};
	_op_begin(SMOL_FS_OP_ERASE);
	const int r = flash_safe_execute(_safe_raw_erase, &e, FS_TIMEOUT_MS * (uint32_t)(n / FLASH_SECTOR_SIZE));
	_op_end();
	return r;
}

static int _flash_sync(const struct lfs_config *c) {
	return LFS_ERR_OK;
}


// configuration of the filesystem. block_count is not a const expression, smol_fs_init() sets it.
static struct lfs_config _cfg = {
	// block device operations
	.read  = _flash_read,
	.prog  = _flash_prog,
	.erase = _flash_erase,
	.sync  = _flash_sync,

	// block device configuration
	.read_size = 16,
	.prog_size = FLASH_PAGE_SIZE,
	.block_size = FS_BLOCK_SIZE,
	.cache_size = FLASH_PAGE_SIZE,
	.lookahead_size = 16,
	.block_cycles = 500,
};

/**
 * Format deferral, see notes/littlefs-deferred-format.md.
 * A flash erase disables the core 0 interrupts, and core 0 cannot answer USB PD messages during that time. A format before the PD contract can cause a Hard Reset and a reboot loop.
 * Also, the build sets PICO_FLASH_ASSUME_CORE1_SAFE=1: a flash write is safe only after core 1 runs from RAM only.
 */
// the PD contract voltage must not change for this time before the format. This includes an EPR entry after the first SPR contract (EPR entry delay + SinkEPREnterTimer + PSTransitionTimer is approx. 1.7 s).
#define FS_FORMAT_PD_SETTLE_US (3000000)

static bool _format_pending = false;
// contract voltage at the last smol_fs_run(), and the time of its last change
static uint32_t _settle_mv = 0;
static uint64_t _settle_since_us = 0;

/**
 * Mount the filesystem. A mount only reads the flash.
 * If the mount fails, the format does not occur here. smol_fs_run() does the format later, see _format_pending.
 */
void smol_fs_init(void) {
	_cfg.block_count = (uintptr_t)(&__flash_storage_end - &__flash_storage_begin) / FS_BLOCK_SIZE;

	int err = lfs_mount(&lfs, &_cfg);
	_mounted = (err == 0);
	if (_mounted) {
		info_println("FS mounted, %u blocks of %u bytes", (unsigned)_cfg.block_count, (unsigned)_cfg.block_size);
		return;
	}

	// this occurs on the first boot, or when the FS is corrupt
	_format_pending = true;
	_settle_mv = smol_usb_pd_contract_mv();
	_settle_since_us = time_us_64();
	warn_println("FS mount failed (%d), format and config load deferred until the PD contract is stable for %u ms and core 1 runs from RAM", err, (unsigned)(FS_FORMAT_PD_SETTLE_US / 1000));
}

/**
 * Core 0 main loop function. Does the deferred format when all these conditions are true:
 * 1. A PD contract exists (smol_usb_pd_contract_mv() > 0).
 * 2. The contract voltage did not change for FS_FORMAT_PD_SETTLE_US.
 * 3. Core 1 runs from RAM only (smol_core1_is_ram_only()).
 * After the format, it mounts the FS and loads the config. main() does not load the config while the format is pending.
 * A failed format or mount after the format is fatal (panic()).
 */
void smol_fs_run(void) {
	if (!_format_pending)
		return;

	uint64_t now_us = time_us_64();
	uint32_t contract_mv = smol_usb_pd_contract_mv();
	if (contract_mv != _settle_mv) {
		_settle_mv = contract_mv;
		_settle_since_us = now_us;
		return;
	}
	if ((contract_mv == 0) || !smol_core1_is_ram_only())
		return;
	if (now_us - _settle_since_us < FS_FORMAT_PD_SETTLE_US)
		return;

	_format_pending = false;
	info_println("FS format start, PD contract %u mV", (unsigned)contract_mv);
	uint64_t start_us = time_us_64();
	int err = lfs_format(&lfs, &_cfg);
	uint32_t format_ms = (uint32_t)((time_us_64() - start_us) / 1000);
	// a failed format or mount is fatal: the flash does not operate correctly. The config is not loaded, so smol_drv_enable() stays blocked.
	if (err)
		panic("FS format failed (%d) after %u ms", err, (unsigned)format_ms);
	err = lfs_mount(&lfs, &_cfg);
	if (err)
		panic("FS mount after format failed (%d)", err);
	_mounted = true;
	info_println("FS formatted in %u ms and mounted, %u blocks of %u bytes", (unsigned)format_ms, (unsigned)_cfg.block_count, (unsigned)_cfg.block_size);

	// main() did not load the config, because the FS was not mounted
	smol_config_load();
	smol_motor_jstore_load();
	smol_motor_dyn_pstore_load();
}


