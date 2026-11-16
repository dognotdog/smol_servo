/**
 * smol_sim: host simulator of the smol-servo loop. See notes/simulator-design.md, section 8.
 *
 * Usage: smol_sim [options] [script ...]
 *   -c file       parameter file (lines "name value", # comments)
 *   -s name=value parameter (after the files)
 *   -a file       measured amplifier error table (CSV, sim/tools/export_amp_table.py), sets sense_mode 1
 *   -r file       response model of the amplifier (CSV, sim/tools/fit_amp_response.py), for sense_mode 2
 *   -e "cmds"     commands, separated by ";"
 *   -v            debug log
 *   -p            print the parameters and stop
 * The scripts and -e commands run in the order of the arguments. The commands are in sim_cmd.c.
 */
#include "sim_cmd.h"
#include "sim_engine.h"
#include "sim_plant.h"
#include "pico_debug.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

int main(int argc, char** argv) {
	setvbuf(stdout, NULL, _IOLBF, 0);
	sim_plant_defaults();
	for (int i = 1; i < argc; ++i) {
		const char* a = argv[i];
		if ((0 == strcmp(a, "-c")) && (i + 1 < argc)) {
			if (sim_load_params(argv[++i]) != 0)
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
		else if ((0 == strcmp(a, "-r")) && (i + 1 < argc)) {
			int r = sim_plant_load_amp_resp(argv[++i]);
			if (r != 0) {
				fprintf(stderr, "sim: -r %s: error %d\n", argv[i], r);
				return 2;
			}
		}
		else if ((0 == strcmp(a, "-e")) && (i + 1 < argc)) {
			char* text = strdup(argv[++i]);
			int r = sim_run_commands(text);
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
			fprintf(stderr, "usage: smol_sim [-c params] [-s name=value] [-a amp_table.csv] [-r amp_resp.csv] [-e \"cmd; cmd\"] [-v] [-p] [script ...]\n");
			return 2;
		}
		else if (sim_run_script(a) != 0) {
			return 1;
		}
	}
	sim_trace_close();
	sim_adc_log_close();
	if (getenv("SIM_STATS"))
		fprintf(stderr, "sim: %.6f s simulated, %llu steps, %llu clamp splits\n", (double)sim_now / 150e6, (unsigned long long)sim_plant_steps, (unsigned long long)sim_plant_splits);
	return 0;
}
