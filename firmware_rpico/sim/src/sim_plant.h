#pragma once

/**
 * Plant model of the host simulator: bridge (TMC6200 single-line mode), motor network, mechanics and current sense.
 * See notes/simulator-design.md, section 4. Time is in system clocks (150 MHz), as double.
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#define SIM_CLK_HZ (150.0e6)
#define SIM_TERMINALS (3)
#define SIM_MAX_WINDINGS (3)
// table of the measured amplifier error: cc 25..1225
#define SIM_AMP_TABLE_LO (25)
#define SIM_AMP_TABLE_N (1201)

typedef enum {
	SIM_MOTOR_NONE = 0,
	// R-L load from each terminal to a neutral node, no rotor
	SIM_MOTOR_RL,
	SIM_MOTOR_WYE3,
	SIM_MOTOR_DELTA3,
	// 2 windings with a shared terminal (shared_terminal)
	SIM_MOTOR_STEPPER2,
} sim_motor_type_t;

typedef enum {
	// no amplifier error and no amplifier noise: the ADC noise, the quantization and the zero offsets stay
	SIM_SENSE_IDEAL = 0,
	// the measured amplifier error table (sim_plant_load_amp_table)
	SIM_SENSE_TABLE,
} sim_sense_mode_t;

/**
 * Parameters. All values are SI units (V, A, Ohm, H, Wb, s, kg m^2, N m), except where the name says _ns, _deg or _mv.
 * Each value is a double, so that one table (sim_plant_params) can set all of them by name.
 */
typedef struct {
	// supply and bridge
	double vbus;
	double r_on;
	double r_shunt;
	double v_diode;
	double r_diode;
	double t_bbm_ns;		// set from smol_drv_bbm_ns() when the driver is enabled
	double t_off_ns;
	double t_on_ns;
	double t_on_jitter_ns;
	double t_slew_ns;		// ramp time of a full VBUS step
	double g_leak;			// leak conductance of each node to 0 V
	double c_node;			// capacitance of each terminal (FET Coss, cable), F: the slope of the swing in the dead time

	// motor
	double motor_type;		// sim_motor_type_t
	double shared_terminal;	// stepper2: 0, 1 or 2
	double r_winding;
	double l_ls;			// leakage inductance of each winding
	double l_m;				// magnetizing inductance: L_jk += l_m cos(phi_j - phi_k)
	double l_2;				// saliency: L_jk += l_2 cos(2 theta_e - phi_j - phi_k)
	double psi_m;			// flux linkage amplitude of each winding, Wb
	double pole_pairs;
	double cog_nm;			// cogging torque amplitude
	double cog_harmonic;	// cogging periods per electrical revolution
	double inertia;
	double b_visc;
	double tau_coulomb;
	double tau_load;
	double locked;			// 1: rotor does not turn
	double theta0_deg;		// initial mechanical angle
	double omega0;			// initial speed, rad/s

	// current sense
	double sense_mode;		// sim_sense_mode_t
	double gain;			// set from smol_drv_isense_gain()
	double zero_v;			// nominal zero (VOFS)
	double zero_mv[SIM_TERMINALS];
	double hold_early_ns;	// the ADC hold is this much before counter 0 and TOP
	double hold_jitter_ns;
	double adc_noise_lsb;

	// integration
	double h_max_clocks;
	double seed;
} sim_plant_cfg_t;

typedef struct {
	const char* name;
	double* value;
	const char* help;
} sim_param_t;

extern sim_plant_cfg_t sim_cfg;
// integration statistics
extern uint64_t sim_plant_steps;
extern uint64_t sim_plant_splits;

void sim_plant_defaults(void);
// set a parameter by name ("r_winding", "zero_mv.1", ...). Returns 0 on success.
int sim_plant_set(const char* name, const char* value);
void sim_plant_print_params(FILE* f);
// read the measured amplifier error (CSV from sim/tools/export_amp_table.py). Returns 0 on success.
int sim_plant_load_amp_table(const char* path);
bool sim_plant_amp_table_loaded(void);

void sim_plant_init(double t);
// advance the plant to the time t (clocks)
void sim_plant_advance(double t);
// at a bridge PWM wrap: the latched CC values (A: PWM, B: enable) of the 3 half bridges for the period that starts at t
void sim_plant_period(double t, const uint32_t cc_a[SIM_TERMINALS], const uint32_t cc_b[SIM_TERMINALS]);
void sim_plant_set_driver(bool enabled);

/**
 * Sample of current sense channel p at the time of the plant (call sim_plant_advance(t) first).
 * Returns the ADC voltage (before quantization).
 */
double sim_plant_sense_v(int p);
// the ADC conversion of a voltage, with noise and 12-bit quantization
uint16_t sim_adc_code(double v);

typedef struct {
	double t;
	double u[SIM_TERMINALS];		// terminal voltages
	double i[SIM_TERMINALS];		// terminal currents, positive into the motor
	double e_a[SIM_TERMINALS];		// amplifier error now, A
	double theta_m;					// mechanical angle, rad (not wrapped)
	double omega_m;
	double torque;
	bool hs[SIM_TERMINALS];
	bool ls[SIM_TERMINALS];
	double i_winding[SIM_MAX_WINDINGS];
} sim_plant_state_t;

void sim_plant_state(sim_plant_state_t* s);
// app API (sim_api.c): call at each integration knot (after the source events at the time t, and at the end of an advance). NULL in the CLI.
extern void (*sim_plant_step_hook)(void);
/**
 * App API: call when the commanded edge of the half bridge p changes (for the amplifier error curve). NULL in the CLI.
 * type 1 (rise) or 2 (fall): a new edge at t_edge. The pending edge before it is in use if its time is at or before t.
 * type 0: the pending edge is cancelled (minimum pulse). type -1: driver off, no edge from t.
 */
extern void (*sim_plant_edge_hook)(int p, int type, double t, double t_edge);
// the amplifier error (A) at the time t for an edge of type 1 (rise) or 2 (fall) at t_edge (as the current sense uses it).
// sigma_a (if not NULL): the noise sigma of the table at this time (A).
double sim_plant_amp_error_at(int p, int type, double t_edge, double t, double* sigma_a);
// the sigma of the ADC noise and the quantization, as a current (A)
double sim_plant_adc_sigma_a(void);

// normal random number (sim_plant.c)
double sim_randn(void);
