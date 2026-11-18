#pragma once

/**
 * Bus probe of core 1 (DEBUG_BUS_PROBE in smol_servo_parameters.h), see smol_bus_probe.c.
 */

// core 1 idle loop: one probe
void smol_bus_probe_core1(void);
// core 0: print the results
void smol_bus_probe_print(void);
// core 0: clear the results (core 1 clears them at its next probe)
void smol_bus_probe_reset(void);
