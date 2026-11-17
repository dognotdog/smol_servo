#pragma once

#include "lfs.h"

#include <stdbool.h>
#include <stdint.h>

lfs_t* smol_lfs(void);

// mount only. A necessary format is deferred to smol_fs_run().
void smol_fs_init(void);
// core 0 main loop: the deferred format, after the PD contract and the core 1 init
void smol_fs_run(void);
bool smol_fs_is_mounted(void);

/**
 * For core 1 (ADC IRQ period check, smol_servo_adc.c): the flash erase or program (flash_safe_execute) that core 0 runs now, and a sequence number.
 * A flash program on core 0 can delay a peripheral access of core 1 by up to approx. 3 µs (notes/servo-loop-design.md 3.4).
 */
typedef enum {
	SMOL_FS_OP_NONE = 0,
	SMOL_FS_OP_ERASE,
	SMOL_FS_OP_PROGRAM,
	SMOL_FS_OP_COUNT,
} smol_fs_op_t;
extern volatile uint32_t smol_fs_flash_op;
// +1 at the start and +1 at the end of each flash operation: odd while an operation runs
extern volatile uint32_t smol_fs_flash_seq;
