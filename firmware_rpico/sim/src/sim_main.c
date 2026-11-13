/**
 * smol_sim: host simulator of the smol-servo loop. See notes/simulator-design.md, section 8.
 *
 * Usage: smol_sim [options] [script ...]
 *   -c file       parameter file (lines "name value", # comments)
 *   -s name=value parameter (after the files)
 *   -a file       measured amplifier error table (CSV, sim/tools/export_amp_table.py), sets sense_mode 1
 *   -e "cmds"     commands, separated by ";"
 *   -v            debug log
 *   -p            print the parameters and stop
 * The scripts and -e commands run in the order of the arguments.
 */
#include "sim_engine.h"
#include "sim_plant.h"

#include "sim_sdk.h"
#include "smol_servo.h"
#include "smol_motor_id.h"
#include "smol_isense_cal.h"
#include "smol_fs.h"
#include "pico_debug.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static bool _booted = false;

static void _boot(void) {
	if (_booted)
		return;
	_booted = true;
	if (((int)sim_cfg.sense_mode == SIM_SENSE_TABLE) && !sim_plant_amp_table_loaded()) {
		fprintf(stderr, "sim: sense_mode 1 needs the amplifier table (-a or amp_table)\n");
		exit(2);
	}
	sim_engine_init();
	smol_fs_init();
	smol_isense_cal_load();
	// smol_servo_loop_init() runs on core 1 on the board (main.c, _core1_init)
	sim_core_num = 1;
	smol_servo_loop_init();
	sim_core_num = 0;
	info_println("sim: boot, motor type %d, VBUS %.2f V, sense mode %d", (int)sim_cfg.motor_type, sim_cfg.vbus, (int)sim_cfg.sense_mode);
}

static int _load_params(const char* path) {
	FILE* f = fopen(path, "r");
	if (!f) {
		fprintf(stderr, "sim: cannot open %s\n", path);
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
		if ((k == 2) && (0 == strcmp(name, "amp_table"))) {
			// path relative to the directory of the parameter file
			char full[512];
			const char* slash = strrchr(path, '/');
			if ((value[0] != '/') && slash)
				snprintf(full, sizeof(full), "%.*s/%s", (int)(slash - path), path, value);
			else
				snprintf(full, sizeof(full), "%s", value);
			if (sim_plant_load_amp_table(full) != 0) {
				fprintf(stderr, "sim: %s:%d: cannot read the amplifier table %s\n", path, n, full);
				fclose(f);
				return -1;
			}
			sim_cfg.sense_mode = SIM_SENSE_TABLE;
			continue;
		}
		if ((k != 2) || (sim_plant_set(name, value) != 0)) {
			fprintf(stderr, "sim: %s:%d: unknown parameter or bad value\n", path, n);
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
		bool off = (smol_servo_loop_state() == SMOL_LOOP_OFF) && !smol_servo_loop_isense_zero_is_busy();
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

static int _command(char* line) {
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
			fprintf(stderr, "sim: set %s: unknown parameter or bad value\n", args);
			return -1;
		}
		return 0;
	}
	_boot();
	if (0 == strcmp(cmd, "wait")) {
		sim_run_ms(atof(args));
	}
	else if (0 == strcmp(cmd, "wait_idle")) {
		_wait_idle(*args ? atof(args) : 600000.0);
	}
	else if (0 == strcmp(cmd, "start")) {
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
		unsigned long v[3] = {0, pulse ? 500 : 20, pulse ? 64 : 2000};
		if (_args(args, v, 3) < 0)
			return -1;
		int r = pulse ? smol_motor_id_prepare_pulse((uint32_t)v[0], (uint32_t)v[1], (uint32_t)v[2])
			: smol_motor_id_prepare_dc((uint32_t)v[0], (float)v[1] * 1e-3f, (uint32_t)v[2]);
		if (r == 0)
			smol_servo_loop_request_state(SMOL_LOOP_MOTOR_ID);
	}
	else if (0 == strcmp(cmd, "id_auto")) {
		unsigned long v[1] = {2048};
		if (_args(args, v, 1) < 0)
			return -1;
		smol_motor_id_auto_start((uint32_t)v[0]);
	}
	else if (0 == strcmp(cmd, "id_rec")) {
		unsigned long v[4] = {0, 1250, 1, 1000};
		if (_args(args, v, 4) < 0)
			return -1;
		smol_motor_id_rec_start((uint32_t)v[0], (uint32_t)v[1], (uint32_t)v[2], (uint32_t)v[3]);
	}
	else if (0 == strcmp(cmd, "id_cal")) {
		unsigned long v[5] = {25, 1225, 100, 10, 625};
		if (_args(args, v, 5) < 0)
			return -1;
		smol_motor_id_cal_start((uint32_t)v[0], (uint32_t)v[1], (uint32_t)v[2], (uint32_t)v[3], (uint32_t)v[4]);
	}
	else if (0 == strcmp(cmd, "loop_end_delay")) {
		smol_servo_loop_set_end_delay((uint32_t)strtoul(args, NULL, 10));
	}
	else if (0 == strcmp(cmd, "cal_show")) {
		smol_isense_cal_show();
	}
	else if (0 == strcmp(cmd, "cal_load")) {
		smol_isense_cal_load();
	}
	else if (0 == strcmp(cmd, "fs_put") || 0 == strcmp(cmd, "fs_get")) {
		char a[256], b[256];
		if (2 != sscanf(args, "%255s %255s", a, b))
			return -1;
		int r = (cmd[3] == 'p') ? _fs_put(a, b) : _fs_get(a, b);
		if (r != 0) {
			fprintf(stderr, "sim: %s %s: error %d\n", cmd, args, r);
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
	else if (0 == strcmp(cmd, "echo")) {
		info_println("%s", args);
	}
	else if (0 == strcmp(cmd, "params")) {
		sim_plant_print_params(stdout);
	}
	else {
		fprintf(stderr, "sim: unknown command: %s\n", cmd);
		return -1;
	}
	return 0;
}

static int _run_commands(char* text) {
	char* save = NULL;
	for (char* c = strtok_r(text, ";\n", &save); c; c = strtok_r(NULL, ";\n", &save)) {
		if (_command(c) != 0) {
			fprintf(stderr, "sim: command failed: %s\n", c);
			return -1;
		}
	}
	return 0;
}

static int _run_script(const char* path) {
	FILE* f = fopen(path, "r");
	if (!f) {
		fprintf(stderr, "sim: cannot open %s\n", path);
		return -1;
	}
	char line[512];
	int n = 0;
	while (fgets(line, sizeof(line), f)) {
		++n;
		if (_command(line) != 0) {
			fprintf(stderr, "sim: %s:%d: command failed\n", path, n);
			fclose(f);
			return -1;
		}
	}
	fclose(f);
	return 0;
}

int main(int argc, char** argv) {
	setvbuf(stdout, NULL, _IOLBF, 0);
	sim_plant_defaults();
	for (int i = 1; i < argc; ++i) {
		const char* a = argv[i];
		if ((0 == strcmp(a, "-c")) && (i + 1 < argc)) {
			if (_load_params(argv[++i]) != 0)
				return 2;
		}
		else if ((0 == strcmp(a, "-s")) && (i + 1 < argc)) {
			char buf[128];
			snprintf(buf, sizeof(buf), "%s", argv[++i]);
			char* eq = strchr(buf, '=');
			if (!eq || (*eq = 0, sim_plant_set(buf, eq + 1) != 0)) {
				fprintf(stderr, "sim: -s %s: unknown parameter or bad value\n", argv[i]);
				return 2;
			}
		}
		else if ((0 == strcmp(a, "-a")) && (i + 1 < argc)) {
			int r = sim_plant_load_amp_table(argv[++i]);
			if (r != 0) {
				fprintf(stderr, "sim: -a %s: error %d\n", argv[i], r);
				return 2;
			}
			sim_cfg.sense_mode = SIM_SENSE_TABLE;
		}
		else if ((0 == strcmp(a, "-e")) && (i + 1 < argc)) {
			char* text = strdup(argv[++i]);
			int r = _run_commands(text);
			free(text);
			if (r != 0)
				return 1;
		}
		else if (0 == strcmp(a, "-v")) {
			sim_log_level = DEBUG_LEVEL_DBG;
		}
		else if (0 == strcmp(a, "-p")) {
			sim_plant_print_params(stdout);
			return 0;
		}
		else if (a[0] == '-') {
			fprintf(stderr, "usage: smol_sim [-c params] [-s name=value] [-a amp_table.csv] [-e \"cmd; cmd\"] [-v] [-p] [script ...]\n");
			return 2;
		}
		else if (_run_script(a) != 0) {
			return 1;
		}
	}
	sim_trace_close();
	sim_adc_log_close();
	if (getenv("SIM_STATS"))
		fprintf(stderr, "sim: %.6f s simulated, %llu steps, %llu clamp splits\n", (double)sim_now / 150e6, (unsigned long long)sim_plant_steps, (unsigned long long)sim_plant_splits);
	return 0;
}
