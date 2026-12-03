#pragma once

/**
 * Shared RAM of the calibration stages: one stage at a time uses it.
 *
 * Users (each file defines its own layout and checks its size against SMOL_CAL_MEM_BYTES):
 * - smol_motor_id.c: the sums of the calibration sweep and the terminal sweep (id_cal, id_xt), the segment sums of the square-wave test (id_sq).
 * - smol_motor_dyn.c: the buffers of the spin test, the speed levels, the J pulses, the ramps, the coasts, the torque map and the L_q ramps.
 *   The dyn stages share one layout: the dumps after a dyn sequence (dyn_spin_dump, dyn_speed_dump, dyn_tmap_dump, dyn_dump) stay valid.
 * Not in it: the state that core 1 or core 0 use in all stages, the result tables (the current sense table, the motor parameters), the FOC trace and the motion log.
 *
 * A stage claims the memory in its prepare on core 0 (smol_cal_mem_claim). The claim fails while a stage uses it: loop state MOTOR_ID or MOTOR_ID_DONE
 * (the stage runs, or core 0 has not evaluated it yet), or core 0 still prints the calibration sweep result. A dump checks the owner (smol_cal_mem_is).
 */

#include <stdbool.h>
#include <stdint.h>

// the size of the largest user (smol_motor_dyn.c, dyn_mem_t): each user checks it with _Static_assert
#define SMOL_CAL_MEM_BYTES (158240u)

typedef enum {
	SMOL_CAL_MEM_NONE = 0,
	SMOL_CAL_MEM_ID_CAL,
	SMOL_CAL_MEM_ID_SQ,
	SMOL_CAL_MEM_DYN,
} smol_cal_mem_owner_t;

// 8-byte aligned, in .bss (RAM: core 1 writes it in the stages)
extern uint64_t smol_cal_mem[SMOL_CAL_MEM_BYTES / 8u];

// core 0, in the prepare of a stage: owner o takes the memory, zero if the owner changes. Returns false (and prints why) while a stage uses it.
bool smol_cal_mem_claim(smol_cal_mem_owner_t o);
// the memory holds the data of owner o (for the dumps)
bool smol_cal_mem_is(smol_cal_mem_owner_t o);
