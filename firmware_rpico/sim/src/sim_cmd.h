#pragma once

/**
 * Commands of the host simulator (sim_cmd.c): the same commands for the CLI (sim_main.c) and the app API (sim_api.c).
 */

#include <stdbool.h>

// boot the simulated firmware (once). The first command that is not "set" does this.
void sim_boot(void);
bool sim_booted(void);
// parameter file: lines "name value", "amp_table path" and "amp_resp path". Returns 0 on success.
int sim_load_params(const char* path);
// one command line (see sim_cmd.c). Returns 0 on success.
int sim_command(char* line);
// commands, separated by ";" or new lines. Stops at the first error.
int sim_run_commands(char* text);
int sim_run_script(const char* path);
