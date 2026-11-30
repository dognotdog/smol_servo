// USB bus time of the simulator (smol_usb_time.h): the simulated time in ns. All instances (boards) start at time 0 and step together, thus they share the bus time.
#include "smol_usb_time.h"

#include "sim_engine.h"

#define SIM_NS_PER_CLOCK (1e9 / 150e6)

bool smol_usb_time_has_sof(void) {
	return true;
}

bool smol_usb_time_is_synced(void) {
	return true;
}

int64_t smol_usb_time_bus_ns64(uint64_t t_timer1) {
	return (int64_t)((double)t_timer1 * SIM_NS_PER_CLOCK);
}

int64_t smol_usb_time_bus_now64(void) {
	return smol_usb_time_bus_ns64((uint64_t)sim_now);
}

uint32_t smol_usb_time_bus_ns32_safe(uint32_t t_timer1) {
	// the 64-bit time of the 32-bit TIMER1 value: the value is in the past, less than 2^31 clocks before now
	const int64_t t64 = sim_now - (int64_t)(uint32_t)((uint32_t)sim_now - t_timer1);
	return (uint32_t)smol_usb_time_bus_ns64((uint64_t)t64);
}
