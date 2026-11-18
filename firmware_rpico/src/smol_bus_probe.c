#include "smol_bus_probe.h"

#include "smol_servo_parameters.h"

#ifdef DEBUG_BUS_PROBE

#include "smol_fs.h"
#include "pico_debug.h"

#include "hardware/structs/pwm.h"
#include "hardware/structs/dma.h"
#include "hardware/structs/sio.h"
#include "hardware/sync.h"

#include <inttypes.h>
#include <stdio.h>
#include <string.h>

/**
 * Bus probe (DEBUG_BUS_PROBE): core 1 times single reads on different bus targets in its idle loop, with the DWT cycle counter (core-local).
 * The interrupts are off only for the 4 timed reads. The probe records, for each target, the longest read, the core 0 flash step at that time (smol_fs.h), and the number of slow reads per flash step.
 * Targets:
 * - APB: the counter of PWM slice 0 (the bridge PWM slices and the ADC are on APB).
 * - AHB: the transfer count of DMA channel 11 (DMA registers, AHB peripheral port).
 * - SRAM: a word in the striped SRAM.
 * - SIO: the core-local timer of SIO (single cycle, the reference).
 */
#define PROBE_TARGETS (4)
#define PROBE_SLOW_CYCLES (40u)

static const char* const _target_name[PROBE_TARGETS] = {"APB pwm", "AHB dma", "SRAM", "SIO"};
static const char* const _step_name[SMOL_FS_STEP_COUNT] = {"none", "clean", "exit_xip", "rom_op", "flush", "xip_setup", "restore"};

typedef struct {
	uint32_t max;
	uint32_t max_step;
	uint32_t slow_n[SMOL_FS_STEP_COUNT];
	uint32_t slow_max[SMOL_FS_STEP_COUNT];
} _probe_t;

static _probe_t _probe[PROBE_TARGETS];
static volatile uint32_t _probe_n;
static volatile bool _probe_reset = true;
static volatile uint32_t _sram_word;

#define DWT_CTRL (*(volatile uint32_t*)0xE0001000u)
#define DWT_CYCCNT (*(volatile uint32_t*)0xE0001004u)
#define DEMCR (*(volatile uint32_t*)0xE000EDFCu)

void __not_in_flash_func(smol_bus_probe_core1)(void) {
	if (_probe_reset) {
		// no memset: it is in flash, and core 1 has no flash access
		volatile uint32_t* w = (volatile uint32_t*)_probe;
		for (size_t i = 0; i < sizeof(_probe) / sizeof(uint32_t); ++i)
			w[i] = 0;
		_probe_n = 0;
		DEMCR |= (1u << 24); // TRCENA
		DWT_CTRL |= 1u; // CYCCNTENA
		_probe_reset = false;
	}
	uint32_t dt[PROBE_TARGETS];
	uint32_t irq = save_and_disable_interrupts();
	uint32_t t0 = DWT_CYCCNT;
	(void)pwm_hw->slice[0].ctr;
	uint32_t t1 = DWT_CYCCNT;
	(void)dma_hw->ch[11].transfer_count;
	uint32_t t2 = DWT_CYCCNT;
	(void)_sram_word;
	uint32_t t3 = DWT_CYCCNT;
	(void)sio_hw->cpuid;
	uint32_t t4 = DWT_CYCCNT;
	restore_interrupts(irq);
	uint32_t step = smol_fs_flash_step;
	if (step >= SMOL_FS_STEP_COUNT)
		step = SMOL_FS_STEP_NONE;
	dt[0] = t1 - t0;
	dt[1] = t2 - t1;
	dt[2] = t3 - t2;
	dt[3] = t4 - t3;
	for (size_t i = 0; i < PROBE_TARGETS; ++i) {
		_probe_t* p = &_probe[i];
		if (dt[i] > p->max) {
			p->max = dt[i];
			p->max_step = step;
		}
		if (dt[i] > PROBE_SLOW_CYCLES) {
			p->slow_n[step] += 1;
			if (dt[i] > p->slow_max[step])
				p->slow_max[step] = dt[i];
		}
	}
	_probe_n += 1;
}

void smol_bus_probe_print(void) {
	info_println("bus probe: %" PRIu32 " probes, slow = more than %u cycles (a timed read includes approx. 2 cycles of the counter reads)", _probe_n, PROBE_SLOW_CYCLES);
	for (size_t i = 0; i < PROBE_TARGETS; ++i) {
		const _probe_t* p = &_probe[i];
		char line[200];
		int n = snprintf(line, sizeof(line), "max %" PRIu32 " (step %s), slow n/max per step:", p->max, _step_name[p->max_step]);
		for (size_t s = 0; s < SMOL_FS_STEP_COUNT; ++s) {
			if (p->slow_n[s] > 0)
				n += snprintf(line + n, sizeof(line) - (size_t)n, " %s %" PRIu32 "/%" PRIu32, _step_name[s], p->slow_n[s], p->slow_max[s]);
			if (n >= (int)sizeof(line))
				break;
		}
		info_println("bus probe: %-8s %s", _target_name[i], line);
	}
}

void smol_bus_probe_reset(void) {
	_probe_reset = true;
}

#endif
