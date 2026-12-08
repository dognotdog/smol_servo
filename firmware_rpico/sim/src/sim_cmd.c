/**
 * Commands of the host simulator (the -e commands of smol_sim). See notes/simulator-design.md, section 8.
 * sim_main.c (CLI) and sim_api.c (app) use them.
 */
#include "smol_mag_period.h"
#include "sim_cmd.h"
#include "sim_engine.h"
#include "sim_plant.h"

#include "sim_sdk.h"
#include "smol_servo.h"
#include "smol_motor_id.h"
#include "smol_motor_dyn.h"
#include "smol_foc.h"
#include "smol_ctl.h"

// debug: the FOC reference position in counts (plant_ja)
static double _ja_ref(void) {
	int32_t xi;
	float xf;
	smol_foc_ref(&xi, &xf);
	return (double)xi + (double)xf;
}
#include "smol_motion.h"
#include "smol_isense_cal.h"
#include "smol_motor_jstore.h"
#include "smol_fs.h"
#include "pico_debug.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static bool _booted = false;

bool sim_booted(void) {
	return _booted;
}

void sim_boot(void) {
	if (_booted)
		return;
	_booted = true;
	if (!sim_plant_sense_ready()) {
		fprintf(SIM_ERR, "sim: sense_mode %d needs the amplifier table (-a or amp_table) and for mode 2 the response model (-r or amp_resp)\n", (int)sim_cfg.sense_mode);
		sim_exit(2);
	}
	sim_engine_init();
	smol_fs_init();
	smol_isense_cal_load();
	smol_motor_jstore_load();
	smol_motor_dyn_pstore_load();
	// smol_servo_loop_init() runs on core 1 on the board (main.c, _core1_init)
	sim_core_num = 1;
	smol_servo_loop_init();
	sim_core_num = 0;
	info_println("sim: boot, motor type %d, VBUS %.2f V, sense mode %d", (int)sim_cfg.motor_type, sim_cfg.vbus, (int)sim_cfg.sense_mode);
}

int sim_load_params(const char* path) {
	FILE* f = fopen(path, "r");
	if (!f) {
		fprintf(SIM_ERR, "sim: cannot open %s\n", path);
		return -1;
	}
	char line[256];
	int n = 0;
	while (fgets(line, sizeof(line), f)) {
		++n;
		char* h = strchr(line, '#');
		if (h)
			*h = 0;
		char name[64];
		char value[64];
		int k = sscanf(line, " %63[^= \t]%*[= \t]%63s", name, value);
		if (k <= 0)
			continue;
		if ((k == 2) && ((0 == strcmp(name, "amp_table")) || (0 == strcmp(name, "amp_resp")))) {
			// path relative to the directory of the parameter file
			char full[512];
			const char* slash = strrchr(path, '/');
			if ((value[0] != '/') && slash)
				snprintf(full, sizeof(full), "%.*s/%s", (int)(slash - path), path, value);
			else
				snprintf(full, sizeof(full), "%s", value);
			bool table = (0 == strcmp(name, "amp_table"));
			if ((table ? sim_plant_load_amp_table(full) : sim_plant_load_amp_resp(full)) != 0) {
				fprintf(SIM_ERR, "sim: %s:%d: cannot read the amplifier %s %s\n", path, n, table ? "table" : "response model", full);
				fclose(f);
				return -1;
			}
			// the table sets sense mode 1. The response model does not change the mode (sense_mode 2 selects it).
			if (table)
				sim_cfg.sense_mode = SIM_SENSE_TABLE;
			continue;
		}
		if ((k != 2) || (sim_plant_set(name, value) != 0)) {
			fprintf(SIM_ERR, "sim: %s:%d: unknown parameter or bad value\n", path, n);
			fclose(f);
			return -1;
		}
	}
	fclose(f);
	return 0;
}

static int _fs_put(const char* lfs_path, const char* host_path) {
	FILE* f = fopen(host_path, "rb");
	if (!f)
		return -1;
	lfs_file_t file;
	if (lfs_file_open(smol_lfs(), &file, lfs_path, LFS_O_WRONLY | LFS_O_CREAT | LFS_O_TRUNC) != 0) {
		fclose(f);
		return -2;
	}
	uint8_t buf[512];
	size_t n;
	while ((n = fread(buf, 1, sizeof(buf), f)) > 0)
		lfs_file_write(smol_lfs(), &file, buf, (lfs_size_t)n);
	lfs_file_close(smol_lfs(), &file);
	fclose(f);
	return 0;
}

static int _fs_get(const char* lfs_path, const char* host_path) {
	lfs_file_t file;
	if (lfs_file_open(smol_lfs(), &file, lfs_path, LFS_O_RDONLY) != 0)
		return -2;
	FILE* f = fopen(host_path, "wb");
	if (!f) {
		lfs_file_close(smol_lfs(), &file);
		return -1;
	}
	uint8_t buf[512];
	lfs_ssize_t n;
	while ((n = lfs_file_read(smol_lfs(), &file, buf, sizeof(buf))) > 0)
		fwrite(buf, 1, (size_t)n, f);
	lfs_file_close(smol_lfs(), &file);
	fclose(f);
	return 0;
}

// run until the loop is OFF and the log is quiet for 30 ms (the end of a test or a sequence), max. max_ms
static void _wait_idle(double max_ms) {
	double t = 0.0;
	while (t < max_ms) {
		sim_run_ms(1.0);
		t += 1.0;
		bool off = (smol_servo_loop_state() == SMOL_LOOP_OFF) && !smol_servo_loop_isense_zero_is_busy() && !smol_motor_id_sequence_active();
		if (off && (sim_now - sim_last_log_clocks > 30 * 150000))
			return;
	}
	warn_println("sim: wait_idle: timeout after %.0f ms, loop state %s", max_ms, smol_servo_loop_state_name(smol_servo_loop_state()));
}

static int _parse_u(char** p, unsigned long* v) {
	while (**p == ' ' || **p == '\t')
		++*p;
	if (!**p)
		return 0;
	char* end = NULL;
	*v = strtoul(*p, &end, 10);
	if (end == *p)
		return -1;
	*p = end;
	return 1;
}

// up to n unsigned arguments into v (the defaults stay for the missing ones). Returns -1 on a syntax error.
static int _args(char* args, unsigned long* v, int n) {
	char* p = args;
	for (int i = 0; i < n; ++i) {
		int r = _parse_u(&p, &v[i]);
		if (r < 0)
			return -1;
		if (r == 0)
			break;
	}
	return 0;
}

int sim_command(char* line) {
	char* h = strchr(line, '#');
	if (h)
		*h = 0;
	while (*line && isspace((unsigned char)*line))
		++line;
	size_t len = strlen(line);
	while (len && isspace((unsigned char)line[len - 1]))
		line[--len] = 0;
	if (!*line)
		return 0;
	char cmd[32] = {0};
	int k = 0;
	while (line[k] && !isspace((unsigned char)line[k]) && (k < 31)) {
		cmd[k] = line[k];
		++k;
	}
	char* args = line + k;
	while (*args && isspace((unsigned char)*args))
		++args;

	if (0 == strcmp(cmd, "set")) {
		char name[64], value[64];
		if ((2 != sscanf(args, "%63s %63s", name, value)) || (sim_plant_set(name, value) != 0)) {
			fprintf(SIM_ERR, "sim: set %s: unknown parameter or bad value\n", args);
			return -1;
		}
		return 0;
	}
	sim_boot();
	if (0 == strcmp(cmd, "wait")) {
		sim_run_ms(atof(args));
	}
	else if (0 == strcmp(cmd, "wait_idle")) {
		_wait_idle(*args ? atof(args) : 600000.0);
	}
	else if (0 == strcmp(cmd, "start")) {
		// encoder noise defaults of the FOC filter (firmware: main() after smol_enc_select)
		smol_foc_enc_defaults();
		smol_servo_loop_start();
	}
	else if (0 == strcmp(cmd, "drv_en")) {
		smol_drv_enable();
	}
	else if (0 == strcmp(cmd, "drv_dis")) {
		smol_drv_disable();
		info_println("TMC6200 disabled");
	}
	else if (0 == strcmp(cmd, "state")) {
		smol_loop_state_t s = smol_servo_loop_state_from_name(args);
		if (s == SMOL_LOOP_NUM_STATES) {
			smol_servo_loop_print_state();
			return *args ? -1 : 0;
		}
		smol_servo_loop_request_state(s);
	}
	else if ((0 == strcmp(cmd, "id_pulse")) || (0 == strcmp(cmd, "id_dc"))) {
		bool pulse = (0 == strcmp(cmd, "id_pulse"));
		unsigned long v[4] = {0, pulse ? 500 : 20, pulse ? 64 : 2000, 0};
		if (_args(args, v, pulse ? 3 : 4) < 0)
			return -1;
		int r = pulse ? smol_motor_id_prepare_pulse((uint32_t)v[0], (uint32_t)v[1], (uint32_t)v[2])
			: smol_motor_id_prepare_dc((uint32_t)v[0], (float)v[1] * 1e-3f, (float)v[3] * 1e-3f, (uint32_t)v[2]);
		if (r == 0)
			smol_servo_loop_request_state(SMOL_LOOP_MOTOR_ID);
	}
	else if (0 == strcmp(cmd, "id_sq")) {
		unsigned long v[6] = {0, 12, 6, 160, 256, 0};
		if (_args(args, v, 6) < 0)
			return -1;
		if (smol_motor_id_prepare_sq((uint32_t)v[0], (uint32_t)v[1], (uint32_t)v[2], (uint32_t)v[3], (uint32_t)v[4], 1e-4f * (float)v[5]) == 0)
			smol_servo_loop_request_state(SMOL_LOOP_MOTOR_ID);
	}
	else if (0 == strcmp(cmd, "id_sq_dump")) {
		smol_motor_id_sq_dump();
	}
	else if (smol_mag_period_command(cmd, args)) {
	}
	else if (smol_motor_dyn_command(cmd, args)) {
		// stage 2: id_spin, id_speed, id_ramps, id_heat, id_dyn, dyn_param, dyn_set
	}
	else if (smol_motion_command(cmd, args)) {
		// motion queue (smol_motion.h): mot_enable, mot_disable, mot_push, mot_move, mot_abort, mot_status, mot_set, mot_log
	}
	else if (smol_foc_command(cmd, args)) {
		// FOC servo: foc_start, foc_iq, foc_speed, foc_pos, foc_move, foc_status, foc_log, foc_trace, foc_dump, foc_param, foc_set
	}
	else if (0 == strcmp(cmd, "id_auto")) {
		// id_auto [cycles per run] [max blocks]
		unsigned long v[2] = {64, 32};
		if (_args(args, v, 2) < 0)
			return -1;
		smol_motor_id_auto_start((uint32_t)v[0], (uint32_t)v[1]);
	}
	else if (0 == strcmp(cmd, "id_rec")) {
		unsigned long v[4] = {0, 1250, 1, 1000};
		if (_args(args, v, 4) < 0)
			return -1;
		smol_motor_id_rec_start((uint32_t)v[0], (uint32_t)v[1], (uint32_t)v[2], (uint32_t)v[3]);
	}
	else if (0 == strcmp(cmd, "id_cal")) {
		unsigned long v[6] = {25, 1225, 100, 10, 625, 3};
		if (_args(args, v, 6) < 0)
			return -1;
		smol_motor_id_cal_start((uint32_t)v[0], (uint32_t)v[1], (uint32_t)v[2], (uint32_t)v[3], (uint32_t)v[4], (uint32_t)v[5]);
	}
	else if (0 == strcmp(cmd, "id_xt")) {
		unsigned long v[6] = {1, 200, 440, 100, 625, 2};
		if (_args(args, v, 6) < 0)
			return -1;
		smol_motor_id_xt_start((uint32_t)v[0], (uint32_t)v[1], (uint32_t)v[2], (uint32_t)v[3], (uint32_t)v[4], (uint32_t)v[5]);
	}
	else if (0 == strcmp(cmd, "loop_end_delay")) {
		smol_servo_loop_set_end_delay((uint32_t)strtoul(args, NULL, 10));
	}
	else if (0 == strcmp(cmd, "loop_timing")) {
		smol_servo_loop_print_timing();
	}
	else if (0 == strcmp(cmd, "cal_show")) {
		smol_isense_cal_show();
	}
	else if (0 == strcmp(cmd, "cal_load")) {
		smol_isense_cal_load();
	}
	else if (0 == strcmp(cmd, "cal_use")) {
		// as the console: cal_use [0|1], the offset table in the loop on or off (not while the FOC runs)
		if (args[0] != 0) {
			if (((args[0] != '0') && (args[0] != '1')) || (args[1] != 0))
				return -1;
			if (0 != smol_servo_loop_set_isense_table(args[0] == '1'))
				warn_println("cal_use: not while the FOC runs (stop first)");
		}
		info_println("isense cal: table in the loop %s (table %s)", smol_servo_loop_isense_table() ? "on" : "off (zero calibration only)", smol_servo_loop_isense_table_ready() ? "loaded" : "not loaded");
	}
	else if (0 == strcmp(cmd, "fs_put") || 0 == strcmp(cmd, "fs_get")) {
		char a[256], b[256];
		if (2 != sscanf(args, "%255s %255s", a, b))
			return -1;
		int r = (cmd[3] == 'p') ? _fs_put(a, b) : _fs_get(a, b);
		if (r != 0) {
			fprintf(SIM_ERR, "sim: %s %s: error %d\n", cmd, args, r);
			return -1;
		}
	}
	else if (0 == strcmp(cmd, "trace")) {
		char path[256];
		unsigned interval = 25;
		if (sscanf(args, "%255s %u", path, &interval) < 1 || sim_trace_open(path, interval) != 0)
			return -1;
	}
	else if (0 == strcmp(cmd, "trace_off")) {
		sim_trace_close();
	}
	else if (0 == strcmp(cmd, "adc_log")) {
		if (sim_adc_log_open(args) != 0)
			return -1;
	}
	else if (0 == strcmp(cmd, "adc_log_off")) {
		sim_adc_log_close();
	}
	else if (0 == strcmp(cmd, "replay")) {
		char path[256];
		unsigned codes = 0;
		if (sscanf(args, "%255s %u", path, &codes) < 1 || sim_replay_open(path, codes != 0) != 0)
			return -1;
	}
	else if (0 == strcmp(cmd, "plant_iq")) {
		// debug: true i_d, i_q (rotor frame) and speed, time means since the last plant_iq
		double tt, id, iq, w;
		sim_plant_iq_stats(&tt, &id, &iq, &w);
		info_println("sim: plant_iq: %.3f s, i_d %.3f mA, i_q %.3f mA, speed %.4f rev/s", tt, 1e3 * id, 1e3 * iq, w / 6.283185307179586);
	}
	else if (0 == strcmp(cmd, "plant_ja")) {
		// debug: regression on the FOC reference acceleration a_ref since the last plant_ja (1 ms windows). Slopes per rev/s^2 of a_ref: the true acceleration,
		// the true i_q, the filter current (kq after the loop: the prediction to the next state time) and i_l. The filter J error is about (filter - i_l) / true i_q - 1. The first call starts the sums.
		double n, rr, ra, ri, rk, rl, rm;
		sim_plant_ja_stats(&n, &rr, &ra, &ri, &rk, &rl, &rm);
		sim_plant_dbg_kq = &smol_ctl_s.kq;
		sim_plant_dbg_kqp = &smol_ctl_s.kq;
		sim_plant_dbg_kl = &smol_ctl_s.kl;
		sim_plant_dbg_ref = _ja_ref;
		if (rr > 0.0)
			info_println("sim: plant_ja: %.0f windows, rms a_ref %.1f rev/s^2, slopes: a %.4f, true i_q %.4f mA, measured %.4f mA, filter %.4f mA, i_l %.4f mA per rev/s^2, measured / true - 1 = %.4f (0 slope: no measured value), (filter - i_l) / true - 1 = %.4f", n, sqrt(rr / n),
				ra / rr, 1e3 * ri / rr, 1e3 * rm / rr, 1e3 * rk / rr, 1e3 * rl / rr, rm / ri - 1.0, (rk - rl) / ri - 1.0);
	}
	else if (0 == strcmp(cmd, "plant_pos")) {
		// debug: the true hold error (FOC reference - plant angle, the encoder frame without noise and INL, minus the mean truncation), e_x (reference - filter angle) and the filter error, counts
		sim_plant_state_t ps;
		sim_plant_state(&ps);
		// the encoder truncates the count: with noise the mean reading is 0.5 counts below the angle
		const double ct = ps.theta_m / (2.0 * M_PI) * 16384.0 + sim_cfg.mag_offset_deg / 360.0 * 16384.0 - 0.5;
		int32_t xi;
		float xf;
		smol_foc_ref(&xi, &xf);
		const double ref = (double)xi + (double)xf;
		const double est = (double)smol_ctl_s.est_i + (double)smol_ctl_s.est_f;
		double et = ref - ct, ex = ref - est;
		et -= 16384.0 * floor(et / 16384.0 + 0.5);
		ex -= 16384.0 * floor(ex / 16384.0 + 0.5);
		info_println("sim: plant_pos: e_true %.3f counts, e_x %.3f counts, filter error %.3f counts, speed %.4f rev/s, J/J_0 %.3f, i_l %.1f mA, %s", et, ex, et - ex, ps.omega_m / (2.0 * M_PI),
			1.0 + (double)smol_ctl_s.dj, 1e3 * (double)smol_ctl_s.kl, smol_ctl_s.stk ? "stick" : "slip");
	}
	else if (0 == strcmp(cmd, "echo")) {
		info_println("%s", args);
	}
	else if (0 == strcmp(cmd, "params")) {
		sim_plant_print_params(SIM_OUT);
	}
	else {
		fprintf(SIM_ERR, "sim: unknown command: %s\n", cmd);
		return -1;
	}
	return 0;
}

int sim_run_commands(char* text) {
	char* save = NULL;
	for (char* c = strtok_r(text, ";\n", &save); c; c = strtok_r(NULL, ";\n", &save)) {
		if (sim_command(c) != 0) {
			fprintf(SIM_ERR, "sim: command failed: %s\n", c);
			return -1;
		}
	}
	return 0;
}

int sim_run_script(const char* path) {
	FILE* f = fopen(path, "r");
	if (!f) {
		fprintf(SIM_ERR, "sim: cannot open %s\n", path);
		return -1;
	}
	char line[512];
	int n = 0;
	while (fgets(line, sizeof(line), f)) {
		++n;
		if (sim_command(line) != 0) {
			fprintf(SIM_ERR, "sim: %s:%d: command failed\n", path, n);
			fclose(f);
			return -1;
		}
	}
	fclose(f);
	return 0;
}
