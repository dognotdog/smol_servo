#pragma once

#include <stdbool.h>
#include <stdint.h>

/**
 * mag_period: measurement of the AS5047D ANGLEUNC sample period without a scope (notes/timing-review.md 13).
 * - Core 1 (smol_mag_period_record, in each loop): for each of the 2 ANGLEUNC reads per loop, one bit "the value changed from the last read" and
 *   one bit "both reads have a correct parity and no error flag". The read times are fixed: the latch times of smol_servo_mag.c (25 us apart).
 * - Core 0 (smol_mag_period_core0_run): the register gets a new sample at u_j = u_0 + j T. A read can change only if a sample is between it and the
 *   last read. The fit finds T and u_0 so that the most changes have a sample in their interval. It works at rest (the sensor noise changes the
 *   value) and with a turning rotor.
 */

// core 1, in each loop: values from smol_mag_get_reading_values (values[0] is the older read), now_clocks: the loop wrap time stamp
void smol_mag_period_record(const uint32_t values[2], uint32_t now_clocks);
// core 0: the fit when the recording is complete
void smol_mag_period_core0_run(void);
// console: mag_period [loops]
bool smol_mag_period_command(const char* cmd, const char* args);
