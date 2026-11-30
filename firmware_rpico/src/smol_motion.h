#pragma once

/**
 * Motion queue (smol_motion.c, notes/motion-control.md): timestamped motion segments from the host, executed by the FOC servo on core 1 (FOC mode "motion").
 *
 * - Segment: duration and end state (position, velocity, acceleration, jerk). The start state is the end state of the segment before it.
 *   The firmware makes the polynomial of degree 7 with these boundary values (smol_motion_seg.h). Thus position, velocity, acceleration and jerk are continuous.
 * - Time: USB bus time (smol_usb_time.h), the same on all boards after the sync. A segment starts at the end of the segment before it.
 *   After a segment that ends at rest (v = a = j = 0), the next segment can start later (an explicit start time). The servo then holds the position.
 * - Positions: from the motion origin. mot_enable (BIN_MSG_MOT_ENABLE) sets the origin to the position reference of the servo (it must be at rest).
 * - Underrun: if the last queued segment ends and it does not end at rest, core 1 brakes at once (the brake acceleration) to zero speed,
 *   then holds the position. The state is then FAULT (fault UNDERRUN) until the next mot_enable.
 * - Core 0: push (checks, coefficients), status, the console and binary commands. Core 1: smol_motion_step() in each loop of the FOC mode "motion".
 */

#include "smol_motion_seg.h"

#include "pico.h"

#include <stdbool.h>
#include <stdint.h>

#define SMOL_MOT_QUEUE_N (32u)
// segment duration limits (ns). The maximum keeps the 32-bit bus time differences on core 1 valid.
#define SMOL_MOT_SEG_MIN_NS (1000000u)
#define SMOL_MOT_SEG_MAX_NS (1000000000u)
// an explicit start time (after rest): at least this long after now, at most SMOL_MOT_GAP_MAX_NS after now and after the end of the queue
#define SMOL_MOT_LEAD_MIN_NS (2000000)
#define SMOL_MOT_GAP_MAX_NS (1000000000)
// start time value: start at the end of the last queued segment
#define SMOL_MOT_START_CONTINUE (-1)
// log ring (core 1 writes one sample each log_dec loops)
#define SMOL_MOT_LOG_N (512u)

typedef enum {
	// not in motion mode
	SMOL_MOT_OFF = 0,
	// mot_enable sent, core 1 did not acknowledge yet
	SMOL_MOT_ENTER,
	// motion mode, at rest: holds the position until the next segment starts
	SMOL_MOT_HOLD,
	// a segment runs
	SMOL_MOT_RUN,
	// fault: brakes to zero speed
	SMOL_MOT_BRAKE,
	// fault: at rest, holds the position. mot_enable clears the fault.
	SMOL_MOT_FAULT,
	SMOL_MOT_NUM_STATES,
} smol_mot_st_t;

typedef enum {
	SMOL_MOT_FAULT_NONE = 0,
	// the queue ran out while the motion was not at rest
	SMOL_MOT_FAULT_UNDERRUN,
	// mot_abort while a segment ran
	SMOL_MOT_FAULT_ABORT,
	// the FOC servo stopped (FOC fault, stop, driver off)
	SMOL_MOT_FAULT_SERVO,
	// mot_enable: the servo was not in position hold at rest
	SMOL_MOT_FAULT_ENTER,
	SMOL_MOT_NUM_FAULTS,
} smol_mot_fault_t;

// push results
typedef enum {
	SMOL_MOT_OK = 0,
	// not in the state HOLD or RUN
	SMOL_MOT_ERR_STATE,
	SMOL_MOT_ERR_FULL,
	SMOL_MOT_ERR_DURATION,
	// start time: in the past, too near, too far, or not continuous after a segment that does not end at rest
	SMOL_MOT_ERR_START,
	// velocity, acceleration or jerk above the limit (mot_set)
	SMOL_MOT_ERR_LIMIT,
	// coefficients out of range
	SMOL_MOT_ERR_RANGE,
	// no USB bus time (no SOF)
	SMOL_MOT_ERR_TIME,
	SMOL_MOT_NUM_ERRS,
} smol_mot_err_t;

// limits and settings (mot_set, BIN_MSG_MOT_SET)
typedef enum {
	SMOL_MOT_SET_V_MAX = 0,   // nrev/s
	SMOL_MOT_SET_A_MAX = 1,   // nrev/s^2
	SMOL_MOT_SET_J_MAX = 2,   // nrev/s^3
	SMOL_MOT_SET_BRAKE = 3,   // nrev/s^2
	SMOL_MOT_SET_LOG_DEC = 4, // loops per log sample, 0: off
	SMOL_MOT_NUM_SETS,
} smol_mot_set_t;

typedef struct {
	uint32_t state;      // smol_mot_st_t
	uint32_t fault;      // smol_mot_fault_t
	uint32_t queued;     // segments in the queue (with the one that runs)
	uint32_t done;       // segments done since mot_enable
	int64_t now_ns;      // bus time now
	int64_t tail_end_ns; // end time of the last queued segment
	int64_t ref_nrev;    // position reference from the origin
	float err_counts;    // following error of the last loop (reference - estimate, counts)
	uint32_t log_count;  // log samples since mot_enable
	uint32_t pushed;     // segments accepted since mot_enable
} smol_mot_status_t;

typedef struct {
	uint32_t t_ns;   // low 32 bits of the bus time of the loop
	float ref;       // position reference from the origin (counts)
	float err;       // reference - estimate (counts)
	float iq;        // i_q demand (A)
} smol_mot_log_t;

/**
 * Core 0
 */
const char* smol_motion_state_name(uint32_t st);
const char* smol_motion_fault_name(uint32_t f);
const char* smol_motion_err_name(uint32_t e);
// enter motion mode, or clear a fault: the origin is the position reference now. Asynchronous: the state is ENTER until core 1 acknowledges.
smol_mot_err_t smol_motion_enable(void);
// leave motion mode (position hold of the FOC servo). Only at rest (HOLD with an empty queue, or FAULT).
smol_mot_err_t smol_motion_disable(void);
// brake now (fault ABORT if a segment runs), the queue is cleared
void smol_motion_abort(void);
// add a segment. start_ns: bus time, or SMOL_MOT_START_CONTINUE
smol_mot_err_t smol_motion_push(int64_t start_ns, uint32_t dur_ns, const smol_mot_state_t* end);
void smol_motion_status(smol_mot_status_t* s);
// true if the motion mode is on (state not OFF): the other FOC setpoint commands are not allowed
bool smol_motion_active(void);
int smol_motion_set(uint32_t which, double value);
double smol_motion_get(uint32_t which);
// log sample i (since mot_enable). Returns false if it is not (or no longer) in the ring.
bool smol_motion_log_get(uint32_t i, smol_mot_log_t* out);
// core 0 main loop: servo stop, state messages
void smol_motion_core0_run(void);
// console: mot_enable, mot_disable, mot_push, mot_move, mot_abort, mot_status, mot_set, mot_log. Returns false if cmd is not a motion command.
bool smol_motion_command(const char* cmd, const char* args);

/**
 * Core 1 (smol_foc.c, RAM)
 */
// the FOC command "motion on": ok if the servo was at rest in position hold (or in motion mode at rest). Resets the queue and the log.
void smol_motion_core1_enter(bool ok);
// the FOC servo leaves the motion mode
void smol_motion_core1_off(void);
// true in the states HOLD and FAULT (at rest)
bool smol_motion_core1_at_rest(void);
/**
 * One loop. t_ns: low 32 bits of the bus time of the loop state. Outputs: the position from the origin (counts, Q16 fixed point),
 * the velocity (counts per loop) and the acceleration (counts per loop^2).
 */
void smol_motion_step(uint32_t t_ns, int64_t* pos_q16, float* v, float* acc);
// the log sample of this loop (written each log_dec loops), and the following error for the status
void smol_motion_core1_log(uint32_t t_ns, int64_t pos_q16, float err, float iq);
