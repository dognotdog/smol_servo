#include "smol_console.h"
#include "smol_mag_period.h"
#include "smol_servo.h"

#include "pico_debug.h"
#include "smol_config.h"
#include "smol_motor_id.h"
#include "smol_motor_dyn.h"
#include "smol_foc.h"
#include "smol_motion.h"
#include "smol_bus_probe.h"
#include "smol_usb_time.h"
#include "smol_bin.h"
#include "smol_servo_parameters.h"
#include "smol_isense_cal.h"
#include "smol_servo_usb_pd.h"
#include "tmc6200.h"

#include <stdio.h>
#include <inttypes.h>
#include <stdlib.h>
#include <stddef.h>
#include <string.h>
#include <stdbool.h>

#define SMOL_CONSOLE_INPUT_BUF_BYTES (128)

static char _input_buf[SMOL_CONSOLE_INPUT_BUF_BYTES];
static size_t _input_cursor = 0;

static void _process_command(char* cmd, size_t cmd_len, char* args, size_t args_len) {
	dbg_println("process_command: %.*s", cmd_len, cmd);
	// the servo loop starts at boot (main.c). "state zero_cal" does a new zero calibration.
	if (0 == strcmp("stop", cmd)) {
		smol_motor_id_auto_cancel();
		smol_servo_loop_request_state(SMOL_LOOP_OFF);
	}
	else if (0 == strcmp("adc_irq_delay", cmd)) {
		// adc_irq_delay: print the ADC IRQ timing, adc_irq_delay <clocks>: set the test delay at the end of the ADC IRQ
		if (args[0] != 0) {
			char* end = NULL;
			unsigned long v = strtoul(args, &end, 10);
			if ((end == args) || (0 != smol_adc_set_irq_tail_delay((uint32_t)v))) {
				warn_println("usage: adc_irq_delay [clocks 0..%u]", (unsigned)SMOL_ADC_IRQ_TAIL_DELAY_MAX_CLOCKS);
				return;
			}
			info_println("ADC IRQ tail delay set to %" PRIu32 " clocks", smol_adc_irq_tail_delay());
			return;
		}
		smol_adc_print_irq_timing();
	}
#ifdef DEBUG_BUS_PROBE
	else if (0 == strcmp("bus_probe", cmd)) {
		// bus_probe: print the core 1 bus probe results (smol_bus_probe.c), bus_probe 0: clear them
		if (0 == strcmp("0", args)) {
			smol_bus_probe_reset();
			info_println("bus probe: cleared");
		}
		else
			smol_bus_probe_print();
	}
#endif
	else if (0 == strcmp("usb_time", cmd)) {
		// usb_time: print the USB SOF time base (smol_usb_time.c), usb_time <n>: calibrate now with n accepted triple reads, then print
		if (args[0] != 0) {
			char* end = NULL;
			unsigned long v = strtoul(args, &end, 10);
			if ((end == args) || !smol_usb_time_calibrate((uint32_t)v)) {
				warn_println("usage: usb_time [samples 1..%u], or no read accepted", (unsigned)SMOL_USB_TIME_CAL_MAX_SAMPLES);
				smol_usb_time_print_last_reads();
				return;
			}
		}
		smol_usb_time_print();
	}
	else if (0 == strcmp("binary", cmd)) {
		// binary: the USB console is binary (smol_bin.c) until the host closes the port or sends text mode
		if (!smol_bin_enter())
			warn_println("binary: USB is not connected");
	}
	else if (0 == strcmp("status_print", cmd)) {
		// status_print 0/1: the 1 Hz status lines off or on
		smol_servo_loop_set_status_print(0 != strcmp("0", args));
	}
	else if (0 == strcmp("loop_prof", cmd)) {
		// loop_prof: print and clear the core 0 main loop call times (main.c) and the SOF poll gaps (smol_usb_time.c)
		smol_main_prof_print();
		smol_usb_time_print_gaps();
	}
	else if (0 == strcmp("usb_err", cmd)) {
		// usb_err: print the USB bus error counters and the last bus events (smol_usb_time.c), usb_err clear: then set them to 0
		smol_usb_time_err_print(0 == strcmp("clear", args));
	}
	else if (0 == strcmp("usb_rx", cmd)) {
		// usb_rx: print the arrival of the last console OUT packet (USB IRQ stamp, smol_usb_time.c)
		smol_usb_time_print_rx();
	}
	else if (0 == strcmp("usb_sync", cmd)) {
		// usb_sync: print the SOF filter (smol_usb_time.c), usb_sync <host frame>: set the bus frame offset, then print
		if (args[0] != 0) {
			char* end = NULL;
			long long v = strtoll(args, &end, 10);
			if ((end == args) || !smol_usb_time_sync((int64_t)v)) {
				warn_println("usage: usb_sync [host frame number], after the first SOF");
				return;
			}
		}
		smol_usb_time_print_sync();
	}
#ifdef DEBUG_USB_TIME_PULSE_GPIO
	else if (0 == strcmp("usb_pulse", cmd)) {
		// usb_pulse: print, usb_pulse 1: start the bus time pulses (smol_usb_time.c), usb_pulse 0: stop them
		if (0 == strcmp("1", args))
			smol_usb_time_pulse_set(true);
		else if (0 == strcmp("0", args))
			smol_usb_time_pulse_set(false);
		else if (args[0] != 0) {
			warn_println("usage: usb_pulse [0|1]");
			return;
		}
		smol_usb_time_pulse_print();
	}
	else if (0 == strcmp("usb_pulse_at", cmd)) {
		// usb_pulse_at <bus ns>: one pulse at that bus time (smol_usb_time.c), usb_pulse_at: print its state
		if (args[0] != 0) {
			char* end = NULL;
			long long v = strtoll(args, &end, 10);
			if ((end == args) || !smol_usb_time_pulse_at((int64_t)v)) {
				warn_println("usage: usb_pulse_at [bus time ns], 1 ms to 2 s ahead, after the sync, usb_pulse off, one at a time");
				return;
			}
			info_println("usb pulse at: armed, bus time %lld ns, in %lld us", v, (v - smol_usb_time_bus_now64()) / 1000);
			return;
		}
		smol_usb_time_pulse_at_print();
	}
#endif
#ifdef DEBUG_USB_TIME_TEST
	else if (0 == strcmp("usb_time_test", cmd)) {
		// usb_time_test <s>: call smol_usb_time_bus_ns32_safe() from core 1 and from ISRs for s seconds, then print
		unsigned long v = strtoul(args, NULL, 10);
		if (!smol_usb_time_test_start((uint32_t)v))
			warn_println("usage: usb_time_test <seconds 1..3600>, after the first SOF, one test at a time");
	}
#endif
	else if (0 == strcmp("loop_end_delay", cmd)) {
		// loop_end_delay: print, loop_end_delay <clocks>: set the test delay at the loop end
		if (args[0] != 0) {
			char* end = NULL;
			unsigned long v = strtoul(args, &end, 10);
			if ((end == args) || (0 != smol_servo_loop_set_end_delay((uint32_t)v))) {
				warn_println("usage: loop_end_delay [clocks 0..%u]", (unsigned)SMOL_SERVO_LOOP_END_DELAY_MAX_CLOCKS);
				return;
			}
			// core 1 clears the statistics in its next loop, so print only the new delay
			info_println("loop end delay set to %" PRIu32 " clocks", smol_servo_loop_end_delay());
			return;
		}
		smol_servo_loop_print_end_delay();
	}
	else if (0 == strcmp("loop_timing", cmd)) {
		// loop_timing: the encoder age, the current ages and the output time, constants of the hardware timing (notes/timing-review.md)
		smol_servo_loop_print_timing();
	}
	else if (0 == strcmp("state", cmd)) {
		// state: print, state <name>: request a loop state
		if (args[0] == 0) {
			smol_servo_loop_print_state();
		}
		else {
			smol_loop_state_t state = smol_servo_loop_state_from_name(args);
			if (state == SMOL_LOOP_NUM_STATES)
				warn_println("unknown loop state: %s (off, zero_cal, motor_id (use id_pulse), control, pwm_test)", args);
			else
				smol_servo_loop_request_state(state);
		}
	}
	else if ((0 == strcmp("id_pulse", cmd)) || (0 == strcmp("id_dc", cmd))) {
		// id_pulse [pair 0..2] [w_ns] [cycles], defaults 0 500 64
		// id_dc [pair 0..2] [duty_permille] [loops] [duty_y_permille], defaults 0 20 2000 0
		// pair 0 = A->B, 1 = B->C, 2 = C->A
		bool pulse = (0 == strcmp("id_pulse", cmd));
		unsigned long v[4] = {0, pulse ? 500 : 20, pulse ? 64 : 2000, 0};
		char* p = args;
		for (size_t i = 0; i < (pulse ? 3u : 4u) && *p; ++i) {
			char* end = NULL;
			v[i] = strtoul(p, &end, 10);
			if (end == p) {
				warn_println("usage: id_pulse [pair 0..2] [w_ns] [cycles], id_dc [pair 0..2] [duty_permille] [loops] [duty_y_permille]");
				return;
			}
			p = end;
			while (*p == ' ')
				++p;
		}
		if (smol_servo_loop_state() == SMOL_LOOP_MOTOR_ID) {
			warn_println("%s: a motor id test runs", cmd);
			return;
		}
		int r = pulse ? smol_motor_id_prepare_pulse((uint32_t)v[0], (uint32_t)v[1], (uint32_t)v[2])
			: smol_motor_id_prepare_dc((uint32_t)v[0], (float)v[1] * 1e-3f, (float)v[3] * 1e-3f, (uint32_t)v[2]);
		if (r == 0)
			smol_servo_loop_request_state(SMOL_LOOP_MOTOR_ID);
	}
	else if (0 == strcmp("id_sq", cmd)) {
		// id_sq [pair 0..2] [n1_cc] [n2_cc] [half_loops] [cycles] [stop], defaults 0 12 6 160 256 0: square-wave test, R, L and the dead-time loss of the pair. X at cc 625 + n, Y at 625 - n, one current direction: alignment, then drive n1, freewheel at cc 0 (no edges), drive n2, freewheel.
		// stop: early stop when the standard deviations of R and L of the incremental estimator are below stop * 0.01 % (0 = no early stop, cycles is then the only limit)
		unsigned long v[6] = {0, 12, 6, 160, 256, 0};
		char* p = args;
		for (size_t i = 0; i < 6 && *p; ++i) {
			char* end = NULL;
			v[i] = strtoul(p, &end, 10);
			if (end == p) {
				warn_println("usage: id_sq [pair 0..2] [n1_cc 1..31] [n2_cc 1..31] [half_loops 20..400] [cycles 1..1024] [stop, 0.01 %% units, 0 = off]");
				return;
			}
			p = end;
			while (*p == ' ')
				++p;
		}
		if (smol_servo_loop_state() == SMOL_LOOP_MOTOR_ID) {
			warn_println("%s: a motor id test runs", cmd);
			return;
		}
		if (smol_motor_id_prepare_sq((uint32_t)v[0], (uint32_t)v[1], (uint32_t)v[2], (uint32_t)v[3], (uint32_t)v[4], 1e-4f * (float)v[5]) == 0)
			smol_servo_loop_request_state(SMOL_LOOP_MOTOR_ID);
	}
	else if (0 == strcmp("id_sq_dump", cmd)) {
		// id_sq_dump: the segment means of the last id_sq run
		smol_motor_id_sq_dump();
	}
	else if (smol_mag_period_command(cmd, args)) {
	}
	else if (smol_enc_command(cmd, args)) {
		// enc: the encoder source (AS5047D or quadrature) and its state
	}
	else if (smol_motor_dyn_command(cmd, args)) {
		// stage 2 (smol_motor_dyn.h): id_spin, id_jpulse, id_speed, id_ramps, id_coast, id_dyn, dyn_param, dyn_set
	}
	else if (smol_motion_command(cmd, args)) {
		// motion queue (smol_motion.h): mot_enable, mot_disable, mot_push, mot_move, mot_abort, mot_status, mot_set, mot_log
	}
	else if (smol_foc_command(cmd, args)) {
		// FOC servo (smol_foc.h): foc_start, foc_iq, foc_speed, foc_pos, foc_move, foc_status, foc_log, foc_trace, foc_dump, foc_param, foc_set
	}
	else if (0 == strcmp("id_auto", cmd)) {
		// id_auto [cycles] [max blocks], default 64 32: incremental pulse test of all pairs and 2-phase / 3-phase classification
		unsigned long cycles = 64;
		unsigned long blocks = 32;
		if (args[0]) {
			char* end = NULL;
			cycles = strtoul(args, &end, 10);
			if (end == args) {
				warn_println("usage: id_auto [cycles per run] [max blocks]");
				return;
			}
			if (end[0]) {
				const char* rest = end;
				blocks = strtoul(rest, &end, 10);
				if (end == rest) {
					warn_println("usage: id_auto [cycles per run] [max blocks]");
					return;
				}
			}
		}
		smol_motor_id_auto_start((uint32_t)cycles, (uint32_t)blocks);
	}
	else if (0 == strcmp("id_rec", cmd)) {
		// id_rec [lo_cc] [hi_cc] [step_cc] [loops], defaults 0 1250 1 1000: amplifier recovery sweep over the PWM compare values (duty = cc / 1250), all 3 terminals at the same duty. The rotor must not turn.
		unsigned long v[4] = {0, 1250, 1, 1000};
		char* p = args;
		for (size_t i = 0; i < 4 && *p; ++i) {
			char* end = NULL;
			v[i] = strtoul(p, &end, 10);
			if (end == p) {
				warn_println("usage: id_rec [lo_cc 0..1250] [hi_cc] [step_cc] [loops]");
				return;
			}
			p = end;
			while (*p == ' ')
				++p;
		}
		if (smol_servo_loop_state() == SMOL_LOOP_MOTOR_ID) {
			warn_println("%s: a motor id test runs", cmd);
			return;
		}
		smol_motor_id_rec_start((uint32_t)v[0], (uint32_t)v[1], (uint32_t)v[2], (uint32_t)v[3]);
	}
	else if (0 == strcmp("id_cal", cmd)) {
		// id_cal [lo_cc] [hi_cc] [loops_per_cc] [warm_s] [warm_cc] [off_phase], defaults 25 1225 100 10 625 3: calibration sweep up and down in one run, all 3 terminals at the same duty. The rotor must not turn.
		// off_phase 0..2: that half bridge is off (floating terminal), the other 2 switch, no table file. off_phase 4: all 3 switch, no table file (the table in use stays).
		unsigned long v[6] = {25, 1225, 100, 10, 625, 3};
		char* p = args;
		for (size_t i = 0; i < 6 && *p; ++i) {
			char* end = NULL;
			v[i] = strtoul(p, &end, 10);
			if (end == p) {
				warn_println("usage: id_cal [lo_cc 0..1250] [hi_cc] [loops_per_cc] [warm_s] [warm_cc] [off_phase 0..2 off, 3 save the table, 4 no table file]");
				return;
			}
			p = end;
			while (*p == ' ')
				++p;
		}
		if (smol_servo_loop_state() == SMOL_LOOP_MOTOR_ID) {
			warn_println("%s: a motor id test runs", cmd);
			return;
		}
		smol_motor_id_cal_start((uint32_t)v[0], (uint32_t)v[1], (uint32_t)v[2], (uint32_t)v[3], (uint32_t)v[4], (uint32_t)v[5]);
	}
	else if (0 == strcmp("id_xt", cmd)) {
		// id_xt [terminal] [lo_cc] [hi_cc] [loops_per_cc] [base_cc] [warm_s], defaults 1 200 440 100 625 2: terminal sweep, the crosstalk of the edges of one terminal into the samples (smol_motor_id.h). The rotor must not turn.
		unsigned long v[6] = {1, 200, 440, 100, 625, 2};
		char* p = args;
		for (size_t i = 0; i < 6 && *p; ++i) {
			char* end = NULL;
			v[i] = strtoul(p, &end, 10);
			if (end == p) {
				warn_println("usage: id_xt [terminal 0..2] [lo_cc] [hi_cc] [loops_per_cc] [base_cc] [warm_s]");
				return;
			}
			p = end;
			while (*p == ' ')
				++p;
		}
		if (smol_servo_loop_state() == SMOL_LOOP_MOTOR_ID) {
			warn_println("%s: a motor id test runs", cmd);
			return;
		}
		smol_motor_id_xt_start((uint32_t)v[0], (uint32_t)v[1], (uint32_t)v[2], (uint32_t)v[3], (uint32_t)v[4], (uint32_t)v[5]);
	}
	else if (0 == strcmp("drv_io", cmd)) {
		// TMC6200 input pin levels and status, also while a loop state runs
		tmc_state_t st;
		if (tmc6200_read_state(&st) != 0) {
			err_println("drv_io: read failed");
			return;
		}
		info_println("drv_io: UH %u UL %u VH %u VL %u WH %u WL %u DRV_EN %u, GSTAT 0x%08" PRIx32 ", GCONF 0x%08" PRIx32 ", SHORT_CONF 0x%08" PRIx32
			", DRV_CONF 0x%08" PRIx32 ", OTP_READ 0x%08" PRIx32 ", FACTORY_CONF 0x%08" PRIx32,
			st.IOIN.UH, st.IOIN.UL, st.IOIN.VH, st.IOIN.VL, st.IOIN.WH, st.IOIN.WL, st.IOIN.DRV_EN, st.GSTAT.reg, st.GCONF.reg, st.SHORT_CONF.reg,
			st.DRV_CONF.reg, st.OTP_READ.reg, st.FACTORY_CONF.reg);
	}
	else if (0 == strcmp("drv_fclk", cmd)) {
		// drv_fclk [trim 0..31]: TMC6200 FCLKTRIM (clock trim), test only. No argument: read.
		int32_t trim = -1;
		if (args[0]) {
			char* end = NULL;
			long v = strtol(args, &end, 10);
			if ((end == args) || (v < 0) || (v > 31)) {
				warn_println("usage: drv_fclk [trim 0..31]");
				return;
			}
			trim = (int32_t)v;
		}
		smol_drv_fclktrim(trim);
	}
	else if (0 == strcmp("drv_en", cmd)) {
		smol_drv_enable();
	}
	else if (0 == strcmp("drv_dis", cmd)) {
		smol_drv_disable();
		info_println("TMC6200 disabled");
	}
	else if (0 == strcmp("amp_off", cmd)) {
		// amp_off 1: current sense amplifiers off (test only, the ADC currents are not valid). amp_off 0: on. Not stored.
		if ((0 == strcmp("0", args)) || (0 == strcmp("1", args)))
			smol_drv_set_amplifier_off(args[0] == '1');
		else
			warn_println("usage: amp_off 0|1");
	}
	else if (0 == strcmp("pd_trace", cmd)) {
		// pd_trace: print the PD boot trace in flash. pd_trace clear: erase it (the next boots record again)
		if (0 == strcmp("clear", args))
			smol_usb_pd_trace_clear();
		else
			smol_usb_pd_trace_print();
	}
	else if (0 == strcmp("pd_req", cmd)) {
		// pd_req: print the source capabilities and the contract. pd_req <mV>: new contract at this voltage (9000 mV or more). pd_req max: boot default (highest voltage).
		if (args[0] == 0) {
			smol_usb_pd_print_status();
			return;
		}
		uint32_t mv = 0;
		if (0 != strcmp("max", args)) {
			char* end = NULL;
			unsigned long v = strtoul(args, &end, 10);
			while (end && (*end == ' '))
				++end;
			if ((end == args) || (end && (*end != 0)) || (v == 0)) {
				warn_println("usage: pd_req [<mV> | max]");
				return;
			}
			mv = (uint32_t)v;
		}
		if (smol_drv_is_enabled())
			warn_println("pd_req: the TMC6200 is enabled. Use drv_dis before a voltage change");
		smol_usb_pd_request_mv(mv);
	}
	else if (0 == strcmp("cfg", cmd)) {
		smol_config_print();
	}
	else if (0 == strcmp("cfg_set", cmd)) {
		// args: <key> <value>
		char* value = strchr(args, ' ');
		if (!value) {
			warn_println("usage: cfg_set <key> <value>");
			return;
		}
		*value++ = 0;
		if (smol_config_set(args, value) == 0)
			info_println("config: %s = %s (not saved)", args, value);
	}
	else if (0 == strcmp("cfg_save", cmd)) {
		smol_config_save();
	}
	else if (0 == strcmp("cfg_load", cmd)) {
		// a gain change can make the current sense table invalid
		smol_config_load();
		smol_isense_cal_load();
	}
	else if (0 == strcmp("cal_show", cmd)) {
		// current sense offset table (/isense_cal.bin, written by id_cal): header and knots
		smol_isense_cal_show();
	}
	else if (0 == strcmp("cal_load", cmd)) {
		smol_isense_cal_load();
	}
	else if (0 == strcmp("cal_use", cmd)) {
		// cal_use [0|1]: the current sense offset table in MOTOR_ID and CONTROL on (1, default) or off (0: the zero calibration only). Not while the FOC runs.
		if (args[0] != 0) {
			if (((args[0] != '0') && (args[0] != '1')) || (args[1] != 0)) {
				warn_println("usage: cal_use [0|1]");
				return;
			}
			if (0 != smol_servo_loop_set_isense_table(args[0] == '1')) {
				warn_println("cal_use: not while the FOC runs (stop first)");
				return;
			}
		}
		info_println("isense cal: table in the loop %s (table %s)", smol_servo_loop_isense_table() ? "on" : "off (zero calibration only)", smol_servo_loop_isense_table_ready() ? "loaded" : "not loaded");
	}
	else {
		warn_println("unknown command: %s", cmd);
	}
}

static void smol_console_process_input_line(char* line, size_t linelen) {
	dbg_println("process_line: %.*s", linelen, line);
	if (linelen == 0)
		return;
	char* cmd_end = strpbrk(line, " ");
	size_t args_len = 0;
	size_t cmd_len = 0;
 	if (!cmd_end) {
 		cmd_end = line + linelen;
 		cmd_len = linelen;
 	}
 	else {
 		cmd_len = cmd_end - line;
 		args_len = (linelen - cmd_len) - 1;
 		// terminate the command, so that it compares as a string. args stays terminated by the line end.
 		*cmd_end = 0;
 	}

 	static char empty_args[] = "";
 	_process_command(line, cmd_len, (args_len > 0) ? cmd_end + 1 : empty_args, args_len);
}

void smol_console_process_char(int ch) {
	bool is_newline = (ch == '\n') || (ch == '\r');
	if ((ch == '\b') && (_input_cursor > 0)) {
		--_input_cursor;
	}
	if (_input_cursor < SMOL_CONSOLE_INPUT_BUF_BYTES) {

		if (ch == '\b') {
			// already backspaced
		}
		else if (!is_newline) {
			_input_buf[_input_cursor] = ch;
			++_input_cursor;
		}
		printf("\r%.*s", _input_cursor, _input_buf);
		// if we're ending with a newline, 
		if (is_newline) {
			printf("\r\n");
			// terminate line
			_input_buf[_input_cursor] = 0;
			smol_console_process_input_line(_input_buf, _input_cursor);
			// reset input line buffer
			_input_cursor = 0;
			_input_buf[0] = 0;
		}
	}
	else {
		printf("\a");
	}
}