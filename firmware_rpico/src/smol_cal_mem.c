/**
 * Shared RAM of the calibration stages, see smol_cal_mem.h.
 */

#include "smol_cal_mem.h"

#include "smol_motor_id.h"
#include "smol_servo_loop.h"
#include "pico_debug.h"

#include <string.h>

_Static_assert((SMOL_CAL_MEM_BYTES % 8u) == 0u, "SMOL_CAL_MEM_BYTES is a multiple of 8");

uint64_t smol_cal_mem[SMOL_CAL_MEM_BYTES / 8u];

static smol_cal_mem_owner_t _owner = SMOL_CAL_MEM_NONE;

static const char* const _names[] = {"none", "id_cal", "id_sq", "dyn"};

bool smol_cal_mem_claim(smol_cal_mem_owner_t o) {
	const smol_loop_state_t st = smol_servo_loop_state();
	if ((st == SMOL_LOOP_MOTOR_ID) || (st == SMOL_LOOP_MOTOR_ID_DONE) || smol_motor_id_cal_printing()) {
		warn_println("calibration memory: in use (%s, %s), %s not started", _names[_owner],
			smol_motor_id_cal_printing() ? "result output" : "stage runs", _names[o]);
		return false;
	}
	// a new owner gets zero memory (as .bss after the boot): no data of the earlier owner in its buffers and dumps
	if (_owner != o)
		memset(smol_cal_mem, 0, sizeof(smol_cal_mem));
	_owner = o;
	return true;
}

bool smol_cal_mem_is(smol_cal_mem_owner_t o) {
	return _owner == o;
}
