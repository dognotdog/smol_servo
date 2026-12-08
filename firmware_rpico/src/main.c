/**
 * 
 */

#include <stdio.h>

#include "pico/stdlib.h"
#include "pico/binary_info.h"
#include "pico/critical_section.h"
#include "pico/multicore.h"

#include "hardware/i2c.h"
#include "hardware/structs/busctrl.h"
#include "hardware/structs/accessctrl.h"
#include "hardware/structs/powman.h"
#include "hardware/structs/watchdog.h"

#include "smol_servo.h"
#include "smol_fs.h"
#include "smol_bus_probe.h"
#include "smol_usb_time.h"
#include "smol_bin.h"
#include "smol_isense_cal.h"
#include "smol_config.h"
#include "smol_motor_jstore.h"
#include "smol_motor_dyn.h"
#include "smol_foc.h"
#include "smol_console.h"
#include "pico_debug.h"

#include "fusb302.h"
#include "tmc6200.h"


// open-drain output: low = output 0, high = input (the pull-up sets the level)
static void _od_set(uint pin, bool high) {
	gpio_set_dir(pin, high ? GPIO_IN : GPIO_OUT);
}

/**
 * I2C bus recovery: a watchdog reboot (for example picotool reboot) resets the RP2350 but not the FUSB302. The reset can come during a read, and the FUSB302 then holds SDA low until it gets the remaining clocks.
 * Bench 2026-11-30: after a warm reboot, the board sometimes did not start USB (1 of 3 tests, every test after the PD init came first in main()).
 * Thus: clock SCL until SDA is high (at most 9 clocks), then send a STOP. Approx. 50 us.
 * Returns the number of SCL clocks, -1 if SDA stays low.
 */
int g_fusb_i2c_recovery = 0;
static int _i2c_bus_recover(uint sda, uint scl) {
	gpio_init(sda);
	gpio_init(scl);
	gpio_pull_up(sda);
	gpio_pull_up(scl);
	gpio_put(sda, false);
	gpio_put(scl, false);
	_od_set(sda, true);
	_od_set(scl, true);
	busy_wait_us(5);
	int clocks = 0;
	while (!gpio_get(sda) && (clocks < 9)) {
		_od_set(scl, false);
		busy_wait_us(3);
		_od_set(scl, true);
		busy_wait_us(3);
		++clocks;
	}
	if (!gpio_get(sda))
		return -1;
	// STOP: SDA low while SCL is high, then SDA high
	_od_set(scl, false);
	busy_wait_us(3);
	_od_set(sda, false);
	busy_wait_us(3);
	_od_set(scl, true);
	busy_wait_us(3);
	_od_set(sda, true);
	busy_wait_us(3);
	return clocks;
}

void i2c_fusb_init(void) {
	g_fusb_i2c_recovery = _i2c_bus_recover(FUSB_I2C_SDA_PIN, FUSB_I2C_SCL_PIN);
    i2c_init(FUSB_I2C, 400 * 1000);
    gpio_set_function(FUSB_I2C_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(FUSB_I2C_SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(FUSB_I2C_SDA_PIN);
    gpio_pull_up(FUSB_I2C_SCL_PIN);
    // Make the I2C pins available to picotool
    bi_decl(bi_2pins_with_func(FUSB_I2C_SDA_PIN, FUSB_I2C_SCL_PIN, GPIO_FUNC_I2C));

}

void smol_hires_time_init(void) {
	// use a critical section to block IRQs, at least
	// this should not be called once the second core is up
	critical_section_t cr;
	critical_section_init(&cr);
	critical_section_enter_blocking(&cr);
	timer_hw_t *timer_us = timer0_hw;
	timer_hw_t *timer_sysclk = timer1_hw;



	// pause timers
	bool was_paused = timer_us->pause;
	timer_us->pause = 1;
	timer_sysclk->pause = 1;

	// set 2nd timer to sysclk
	timer_sysclk->source = 1;
	// set time to match 1MHz timer
	// read TIMELR first: it latches TIMEHR. TIMEHR is the high word.
	uint32_t time_us_lo = timer_us->timelr;
	uint32_t time_us_hi = timer_us->timehr;
	uint64_t time_us = ((uint64_t)time_us_hi << 32) | time_us_lo;
	// looking at runtime_init_clocks(), default is 150MHz, we'll just go with that
	uint64_t time_sysclk = time_us * 150u;
	timer_sysclk->timelw = time_sysclk;
	timer_sysclk->timehw = time_sysclk >> 32;

	// unpause both timers with hopefully negligible delay
	timer_us->pause = was_paused;
	timer_sysclk->pause = was_paused;

	critical_section_exit(&cr);
	critical_section_deinit(&cr);
}

#define LED_PIN 8

// Initialize the GPIO for the LED
void pico_led_init(void) {
    // A device like Pico that uses a GPIO for the LED will define PICO_DEFAULT_LED_PIN
    // so we can use normal GPIO functionality to turn the led on and off
    gpio_init(LED_PIN);
    gpio_set_dir(LED_PIN, GPIO_OUT);
}

// Turn the LED on or off
void pico_set_led(bool led_on) {
    // Just set the GPIO on or off
    gpio_put(LED_PIN, led_on);
}

// set by core 1 after its init: from then on core 1 has no XIP access, and core 0 can write the flash
static volatile bool _core1_ram_only = false;

bool smol_core1_is_ram_only(void) {
	return _core1_ram_only;
}

static void __not_in_flash_func(_core1_init)(void) {
	// // mess with AHB priorities
	// uint32_t prio = busctrl_hw->priority;
	// // increase Core1 bus priority
	// prio = BUSCTRL_BUS_PRIORITY_PROC1_BITS;
	// busctrl_hw->priority = prio;

	// core 1 init only. We are not starting the loop until later in main(), once the initialization from code in Flash memory is done, and all code is RAM-only that executes on core 1.
	smol_servo_loop_init();


	// disable FLASH access for CORE 1 so we don't get XIP data stalls
	hw_clear_bits(&accessctrl_hw->xip_main, 0xACCE0000 | ACCESSCTRL_XIP_MAIN_CORE1_BITS);
	__dmb();
	_core1_ram_only = true;

	while (1) {
		smol_servo_loop_idle_core1();
#ifdef DEBUG_USB_TIME_TEST
		smol_usb_time_test_probe(SMOL_USB_TIME_TEST_CORE1_IDLE);
#endif
#ifdef DEBUG_BUS_PROBE
		smol_bus_probe_core1();
#endif
	}
}

// core 0 main loop call times (diagnostic). Times: TIMER1 low 32 bits (150 MHz).
enum { PROF_CORE1_QUEUE, PROF_CONSOLE, PROF_USB_PD, PROF_DRV, PROF_FS, PROF_USB_TIME, PROF_BIN, PROF_IDLE_CORE0, PROF_SLOTS };
static const char* const _prof_name[PROF_SLOTS] = {"core1 queue", "console", "usb_pd", "drv", "fs", "usb_time", "bin", "idle_core0"};
#define PROF_LONG_TICKS (150u * 1000u) // 1 ms
#define PROF_EV_N (64u)
typedef struct {
	uint32_t slot, t0, dt;
} _prof_ev_t;
static uint32_t _prof_max[PROF_SLOTS], _prof_long[PROF_SLOTS], _prof_calls;
static _prof_ev_t _prof_ev[PROF_EV_N];
static uint32_t _prof_ev_count;

static inline uint32_t _prof_end(uint32_t slot, uint32_t t0) {
	uint32_t t1 = timer1_hw->timerawl;
	uint32_t dt = t1 - t0;
	if (dt > _prof_max[slot])
		_prof_max[slot] = dt;
	if (dt >= PROF_LONG_TICKS) {
		_prof_long[slot] += 1;
		_prof_ev_t* e = &_prof_ev[_prof_ev_count % PROF_EV_N];
		e->slot = slot;
		e->t0 = t0;
		e->dt = dt;
		_prof_ev_count += 1;
	}
	return t1;
}

void smol_main_prof_print(void) {
	// copy and clear first: the log output is slow
	static _prof_ev_t ev[PROF_EV_N];
	uint32_t mx[PROF_SLOTS], lg[PROF_SLOTS];
	uint32_t count = _prof_ev_count, calls = _prof_calls;
	for (uint32_t i = 0; i < PROF_EV_N; ++i)
		ev[i] = _prof_ev[i];
	for (uint32_t i = 0; i < PROF_SLOTS; ++i) {
		mx[i] = _prof_max[i];
		lg[i] = _prof_long[i];
		_prof_max[i] = _prof_long[i] = 0;
	}
	_prof_ev_count = _prof_calls = 0;
	uint32_t now = timer1_hw->timerawl;
	info_println("main loop: %" PRIu32 " passes, %" PRIu32 " calls of 1 ms or more, TIMER1 now %" PRIu32, calls, count, now);
	for (uint32_t i = 0; i < PROF_SLOTS; ++i)
		info_println("main loop: %-12s max %" PRIu32 " us, %" PRIu32 " calls of 1 ms or more", _prof_name[i], mx[i] / 150u, lg[i]);
	uint32_t n = (count < PROF_EV_N) ? count : PROF_EV_N;
	for (uint32_t k = 0; k < n; ++k) {
		const _prof_ev_t* e = &ev[(count - n + k) % PROF_EV_N];
		info_println("main loop call: %s, t0 %" PRIu32 ", %" PRIu32 " us", _prof_name[e->slot], e->t0, e->dt / 150u);
	}
}

int main(int argc, char const *argv[])
{
	smol_hires_time_init();

	/**
	 * USB PD first, before all other init and log output: VBUS is the only power supply.
	 * After a Hard Reset, the Source (Acroname USBHub3c) sent Hard Reset again 7..15 ms after the RP2350 start, unless the startup Soft_Reset came before (bench 2026-11-30, board 2). With this init order the Soft_Reset goes out approx. 3 ms after the start (before: approx. 4.6 ms, and a reboot loop in 4 of 6 tests).
	 * smol_usb_pd_init() sets AUTO_CRC. The init below takes approx. 1 ms, and the FUSB302 keeps the received messages in its RX FIFO. smol_usb_pd_run_startup() then replies.
	 */
#ifdef DEBUG_PD_BOOT_SILENT_MS
	busy_wait_ms(DEBUG_PD_BOOT_SILENT_MS);
#endif
	i2c_fusb_init();
	fusb302_init(FUSB_I2C, FUSB_INT_PIN);
	smol_usb_pd_init();

    stdio_init_all();
    pico_led_init();

    // Make the SPI pins available to picotool
    bi_decl(bi_3pins_with_func(DRV_MISO_PIN, DRV_MOSI_PIN, DRV_SLCK_PIN, GPIO_FUNC_SPI));
    // Make the CS pin available to picotool
    bi_decl(bi_1pin_with_name(DRV_NSS_PIN, "DRV_SPI CS"));

    tmc6200_spi_init(DRV_SPI, DRV_MOSI_PIN, DRV_NSS_PIN, DRV_SLCK_PIN, DRV_MISO_PIN);
	// TMC6200 registers with DRV_EN low, no log output (approx. 0.5ms). The enable waits for the PD contract.
	smol_drv_init();
	smol_usb_pd_run_startup();

	// reset cause of this boot: POWMAN CHIP_RESET has the HAD_* flags (HAD_POR = power-on reset), WATCHDOG REASON tells a watchdog reset
	info_println("reset cause: CHIP_RESET 0x%08x, WATCHDOG REASON 0x%x", powman_hw->chip_reset, watchdog_hw->reason);
	if (g_fusb_i2c_recovery != 0)
		warn_println("FUSB302 I2C bus recovery at boot: %d SCL clocks (-1: SDA stayed low)", g_fusb_i2c_recovery);
	smol_drv_log_status();

	// mount only: a format erases flash, and core 0 then cannot answer PD messages. smol_fs_run() does a necessary format later.
	smol_fs_init();
	// config file: applies the current sense gain to the TMC6200 (DRV_EN is still low). Without a mounted FS, smol_fs_run() loads the config after the deferred format.
	// current sense offset table (needs the gain from the config)
	if (smol_fs_is_mounted()) {
		smol_config_load();
		// encoder source before the stored motor model: the quadrature encoder has no stored theta0 (smol_motor_dyn.c)
		smol_enc_select();
		smol_isense_cal_load();
		// stored J results of the calibration (start J of id_dyn)
		smol_motor_jstore_load();
		// stored motor model (theta0, R, L, psi_m, INL, J, friction, detent): foc_start without a new calibration
		smol_motor_dyn_pstore_load();
	}

	// encoder source from the config (AS5047D or quadrature): before the core 1 init (smol_mag_init), then fixed until the next boot (again here: without a mounted FS the defaults).
	// The FOC Kalman filter gets the encoder noise defaults of that source.
	smol_enc_select();
	smol_foc_enc_defaults();

	multicore_reset_core1();
	multicore_launch_core1(_core1_init);

	bool led = false;
	bool loop_started = false;
	while (1) {
		uint32_t t_prof = timer1_hw->timerawl;
		_prof_calls += 1;
		picobug_process_core1_queue();
		t_prof = _prof_end(PROF_CORE1_QUEUE, t_prof);

		// servo loop start at boot, after the core 1 init: zero calibration with DRV_EN low, then the idle state OFF (bridge off)
		if (!loop_started && smol_core1_is_ram_only()) {
			smol_servo_loop_start();
			loop_started = true;
		}

		t_prof = timer1_hw->timerawl;
		int ch = getchar_timeout_us(0);
		if (ch >= 0) {
			smol_console_process_char(ch);
		}
		t_prof = _prof_end(PROF_CONSOLE, t_prof);

		smol_usb_pd_run();
		t_prof = _prof_end(PROF_USB_PD, t_prof);
		smol_drv_run();
		t_prof = _prof_end(PROF_DRV, t_prof);
		smol_fs_run();
		t_prof = _prof_end(PROF_FS, t_prof);
		smol_usb_time_run();
		t_prof = _prof_end(PROF_USB_TIME, t_prof);
		smol_bin_run();
		t_prof = _prof_end(PROF_BIN, t_prof);

		smol_servo_loop_idle_core0();
		_prof_end(PROF_IDLE_CORE0, t_prof);

		// pico_set_led(led = !led);
		// uint64_t t_fast = timer_time_us_64(timer1_hw);
		// dbg_time_t tt = {.seconds = t_fast / 1000000u, .microseconds = t_fast % 1000000u};
		// dbg_println("foo %" PRIu32 ".%06" PRIu32, tt.seconds, tt.microseconds);
		// sleep_ms(1000);
		// printf("foo\n");
	}
	return 0;
}