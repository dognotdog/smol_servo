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
	// response model: DC level of the terminal plus the edge responses of all edges (sim_plant_load_amp_resp, simulator-design.md 4.3.2).
	// Also needs the table (noise sigma).
	SIM_SENSE_RESPONSE,
} sim_sense_mode_t;

/**
 * Parameters. All values are SI units (V, A, Ohm, H, Wb, s, kg m^2, N m), except where the name says _ns, _deg or _mv.
 * Each value is a double, so that one table (sim_plant_params) can set all of them by name.
 */
typedef struct {
	// supply and bridge
	double vbus;
	// input current of the PD contract, A (smol_usb_pd_contract_ma())
	double pd_i;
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
	double cog_offset_deg;	// electrical angle of a cogging equilibrium, deg (0: on the axis of winding 0)
	double inertia;
	double b_visc;
	double tau_coulomb;
	double tau_stribeck;	// Stribeck friction: extra friction at zero speed, N m (friction tau_c + tau_s exp(-(w / w_s)^2))
	double w_stribeck;		// Stribeck speed w_s, rad/s
	double cog2_nm;			// second cogging term (not in the detent model of the firmware), N m
	double cog2_harmonic;	// its periods per electrical revolution
	double tau_pos_nm;		// load torque that depends on the shaft angle (for example an eccentric coupling), N m
	double tau_pos_per_rev;	// its periods per mechanical revolution
	double tau_pos_deg;		// its phase, deg
	double sense_q_w;		// current sense error along the rotor q axis: an offset per mechanical speed, A per rad/s
	double sense_q_g;		// current sense error along the rotor q axis: a gain change per mechanical speed, 1 per rad/s
	double tau_load;
	double locked;			// 1: rotor does not turn
	double theta0_deg;		// initial mechanical angle
	double mag_noise_counts;	// encoder noise, rms counts
	double mag_offset_deg;	// encoder reading at theta_m = 0 (the axis of winding 0), mechanical deg
	double mag_inl1_counts;	// encoder INL: amplitude of the harmonic at 1 period per turn, counts
	double mag_inl1_deg;	// phase of that harmonic, deg
	double mag_inl2_counts;	// encoder INL: 2 periods per turn
	double mag_inl2_deg;
	double mag_inl4_counts;	// encoder INL: 4 periods per turn
	double mag_inl4_deg;
	double mag_delay_us;	// AS5047D core delay, us (default 100). The SPI transport age is in sim_periph.c
	double mag_sample_us;		// ANGLEUNC sample period, us (default 90.013, 0: a new sample at each read). Not 90.0: that is 3.6 reads of 25 us, the pattern
							// repeats every 9 loops, and the mean sample age is 40..50 us, from mag_sample_phase_us. A real sensor is not synchronized to the loop
	double mag_sample_phase_us;	// time of the first ANGLEUNC sample in the sim time, us
	double enc_quad;		// 1: quadrature encoder model (SMOL_QENC_CPR counts per turn, latched at the loop wrap, smol_qenc_word) instead of the AS5047D model. mag_offset_deg applies.
	double omega0;			// initial speed, rad/s
	// winding temperature (off if th_c is 0): C dT/dt = sum R i^2 - T / R_th, T is the rise above the start
	double th_c;			// heat capacity, J/K
	double th_r;			// thermal resistance to the ambient, K/W
	double th_alpha_r;		// R = R_0 (1 + alpha_r T)
	double th_alpha_psi;	// psi_m = psi_0 (1 - alpha_psi T), rotor at the winding temperature

	// current sense
	double sense_mode;		// sim_sense_mode_t
	double gain;			// set from smol_drv_isense_gain()
	double zero_v;			// nominal zero (VOFS)
	double zero_mv[SIM_TERMINALS];
	// sense modes 1 and 2: gain of the channel with its terminal at VBUS, relative to the gain at 0 V (linear in the terminal voltage, section 4.3.13)
	double gain_hi[SIM_TERMINALS];
	double hold_early_ns;	// the ADC hold is this much before counter 0 and TOP
	double hold_jitter_ns;
	double adc_noise_lsb;
	// response model (sense mode 2): floating terminal (half bridge off, driver on)
	double float_lo_ma[SIM_TERMINALS];	// offset to the DC error at 0 V (0 there), mA
	double float_hi_ma[SIM_TERMINALS];	// offset to the DC error at VBUS (d1f of the response file there), mA
	double float_tr_gain;	// scale of the edge responses of a floating terminal (1: as a driven terminal)
	// output voltage of a floating terminal (trace, app): 2nd-order filter of the zero-current node voltage, diode clamps
	double float_node_f0;	// Hz, 0: no filter (the zero-current node voltage)
	double float_node_zeta;
	double float_node_vd;	// clamp: this much below 0 V and above VBUS, V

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
// read the response model (CSV from sim/tools/fit_amp_response.py). Returns 0 on success.
int sim_plant_load_amp_resp(const char* path);
bool sim_plant_amp_resp_loaded(void);
// the data of the sense mode is loaded (mode 1: table, mode 2: table and response model)
bool sim_plant_sense_ready(void);

void sim_plant_init(double t);
// advance the plant to the time t (clocks)
void sim_plant_advance(double t);
// at a bridge PWM wrap: the latched CC values (A: PWM, B: enable) of the 3 half bridges for the period that starts at t
void sim_plant_period(double t, const uint32_t cc_a[SIM_TERMINALS], const uint32_t cc_b[SIM_TERMINALS]);
void sim_plant_set_driver(bool enabled);
// debug: time means of the true winding currents in the rotor frame (2-phase motor, axis of winding 0) and of the speed since the last call, then clear
void sim_plant_iq_stats(double* t, double* id, double* iq, double* w);
// debug: regression on the reference acceleration a_ref since the last call (sums over 1 ms window pairs: n, a_ref^2, a_ref a, a_ref i_q, a_ref i_filter, a_ref i_l)
extern const volatile float* sim_plant_dbg_kq;
extern const volatile float* sim_plant_dbg_kqp;
extern const volatile float* sim_plant_dbg_kl;
extern const volatile float* sim_plant_dbg_im;
extern double (*sim_plant_dbg_ref)(void);
void sim_plant_ja_stats(double* n, double* rr, double* ra, double* ri, double* rk, double* rl, double* rm);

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
	double t_w;						// winding temperature rise, K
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
/**
 * Response model (sense mode 2): the records of each channel. Commanded edges (a 1), driver off, and the moves and levels
 * of a floating terminal (amplitude a and level lvl as fractions of VBUS, t: the mid time of the move).
 */
typedef enum {
	SIM_REC_OFF = -1,		// driver off: no error from t
	SIM_REC_RISE = 1,		// commanded edges: t is the nominal VBUS / 2 time
	SIM_REC_FALL = 2,
	SIM_REC_FLOAT_RISE = 3,	// floating terminal: a move of the voltage
	SIM_REC_FLOAT_FALL = 4,
	SIM_REC_FLOAT_LEVEL = 5,	// floating terminal: the level only (start of the float, slow change)
} sim_rec_type_t;

typedef struct {
	double t;
	float a;
	float lvl;
	int type;
	float th;		// floating fall: the time since the last floating rise (or the start of the float), clocks. Else 0.
} sim_amp_rec_t;

// a record is final (no change, no record before it) when it is this much older than the plant time
#define SIM_REC_FINAL_CLOCKS (3000.0)
// App API: each final record of the channel p, in time order. NULL in the CLI.
extern void (*sim_plant_rec_hook)(int p, const sim_amp_rec_t* r);
// the records of the channel p that are not final yet, oldest first. Returns the count.
int sim_plant_recent_recs(int p, sim_amp_rec_t* out, int max);
// the time range of the response model, clocks after the record time (h is 0 outside)
void sim_plant_amp_resp_range(double* tau_min, double* tau_max);
// the error (A) of the response model at the time t from the records (newest first), as the current sense uses it.
// 0 if the sense mode is not 2. sigma_a (if not NULL): the noise sigma (A).
double sim_plant_amp_resp_error(int p, const sim_amp_rec_t* recs, int n, double t, double* sigma_a);

// the sigma of the ADC noise and the quantization, as a current (A)
double sim_plant_adc_sigma_a(void);

// normal random number (sim_plant.c)
double sim_randn(void);
