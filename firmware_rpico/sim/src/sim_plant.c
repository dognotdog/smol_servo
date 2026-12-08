/**
 * Plant model of the host simulator. See sim_plant.h and notes/simulator-design.md, section 4.
 *
 * Network: node 0..2 are the terminals A, B, C, node 3 is the neutral node (wye3 and rl). Each winding is a branch from node a to node b.
 * Each terminal is a piecewise linear source (FET ramp, swing of the terminal capacitance, diode clamp) or floats (_off_start).
 * The integration is trapezoidal, and each step ends at a source corner or an event (_step).
 */
#include "sim_plant.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define NODES (4)
#define NEUTRAL (3)
#define PWM_PERIOD_CLOCKS (2500.0)
#define PWM_CC_FULL (1250u)
#define ADC_LSB_V (3.3 / 4095.0)
#define ADC_CODE_MAX (4095)

sim_plant_cfg_t sim_cfg;
uint64_t sim_plant_steps = 0;
uint64_t sim_plant_splits = 0;
void (*sim_plant_step_hook)(void) = NULL;
void (*sim_plant_edge_hook)(int p, int type, double t, double t_edge) = NULL;
void (*sim_plant_rec_hook)(int p, const sim_amp_rec_t* r) = NULL;

static inline double _ns_to_clk(double ns) { return ns * 1e-9 * SIM_CLK_HZ; }

/**
 * Random numbers: xorshift64*, Box-Muller
 */
static uint64_t _rng = 0x9e3779b97f4a7c15ull;

static uint64_t _rng_next(void) {
	_rng ^= _rng >> 12;
	_rng ^= _rng << 25;
	_rng ^= _rng >> 27;
	return _rng * 0x2545f4914f6cdd1dull;
}

static double _randu(void) {
	return ((double)(_rng_next() >> 11) + 0.5) * (1.0 / 9007199254740992.0);
}

double sim_randn(void) {
	static bool have = false;
	static double next = 0.0;
	if (have) {
		have = false;
		return next;
	}
	double u1 = _randu();
	double u2 = _randu();
	double r = sqrt(-2.0 * log(u1));
	next = r * sin(2.0 * M_PI * u2);
	have = true;
	return r * cos(2.0 * M_PI * u2);
}

/**
 * Parameters
 */
#define P(n, h) {#n, &sim_cfg.n, h}
#define P3(n, h) {#n ".0", &sim_cfg.n[0], h}, {#n ".1", &sim_cfg.n[1], h}, {#n ".2", &sim_cfg.n[2], h}

static const sim_param_t _params[] = {
	P(vbus, "supply voltage, V"),
	P(pd_i, "input current of the USB PD contract, A"),
	P(r_on, "FET on resistance, Ohm"),
	P(r_shunt, "phase shunt, Ohm"),
	P(v_diode, "body diode forward voltage, V"),
	P(r_diode, "body diode resistance, Ohm"),
	P(t_bbm_ns, "break-before-make time (set from BBMCLKS at driver enable)"),
	P(t_off_ns, "FET turn-off delay after an input change"),
	P(t_on_ns, "FET turn-on delay after the BBM time"),
	P(t_on_jitter_ns, "sigma of the turn-on time"),
	P(t_slew_ns, "terminal ramp time for a full VBUS step"),
	P(g_leak, "leak conductance of each node, S"),
	P(c_node, "capacitance of each terminal (sets the swing in the dead time), F"),
	P(motor_type, "0 none, 1 rl, 2 wye3, 3 delta3, 4 stepper2"),
	P(shared_terminal, "stepper2: shared terminal 0..2"),
	P(r_winding, "winding resistance, Ohm"),
	P(l_ls, "leakage inductance of each winding, H"),
	P(l_m, "magnetizing inductance, H: L_jk += l_m cos(phi_j - phi_k)"),
	P(l_2, "saliency, H: L_jk += l_2 cos(2 theta_e - phi_j - phi_k)"),
	P(psi_m, "flux linkage amplitude, Wb"),
	P(pole_pairs, "pole pairs"),
	P(cog_nm, "cogging torque amplitude, N m"),
	P(cog_harmonic, "cogging periods per electrical revolution"),
	P(cog_offset_deg, "electrical angle of a cogging equilibrium (0: on the axis of winding 0), deg"),
	P(inertia, "rotor and load inertia, kg m^2"),
	P(b_visc, "viscous friction, N m s"),
	P(tau_coulomb, "Coulomb friction, N m"),
	P(tau_stribeck, "Stribeck friction: extra friction at zero speed, N m (friction tau_coulomb + tau_stribeck exp(-(w / w_stribeck)^2))"),
	P(w_stribeck, "Stribeck speed, rad/s"),
	P(cog2_nm, "second cogging term (not in the detent model of the firmware), N m"),
	P(cog2_harmonic, "periods per electrical revolution of the second cogging term"),
	P(tau_pos_nm, "load torque that depends on the shaft angle, N m: tau_pos_nm sin(tau_pos_per_rev theta_m + tau_pos_deg)"),
	P(tau_pos_per_rev, "periods per mechanical revolution of tau_pos_nm"),
	P(tau_pos_deg, "phase of tau_pos_nm, deg"),
	P(sense_q_w, "current sense error along the rotor q axis: offset per mechanical speed, A per rad/s"),
	P(sense_q_g, "current sense error along the rotor q axis: gain change per mechanical speed, 1 per rad/s"),
	P(tau_load, "load torque, N m"),
	P(locked, "1: the rotor does not turn"),
	P(theta0_deg, "initial mechanical angle, deg"),
	P(mag_noise_counts, "encoder noise, rms counts (Gaussian, 16384 counts per turn)"),
	P(mag_offset_deg, "encoder reading at theta_m = 0 (axis of winding 0), mechanical deg"),
	P(mag_inl1_counts, "encoder INL, 1 period per turn, amplitude in counts"),
	P(mag_inl1_deg, "phase of the 1/turn INL, deg"),
	P(mag_inl2_counts, "encoder INL, 2 periods per turn, amplitude in counts"),
	P(mag_inl2_deg, "phase of the 2/turn INL, deg"),
	P(mag_inl4_counts, "encoder INL, 4 periods per turn, amplitude in counts"),
	P(mag_inl4_deg, "phase of the 4/turn INL, deg"),
	P(mag_delay_us, "AS5047D core delay (datasheet 90..110 us): the latched angle is the angle of this much earlier, us. The SPI transport (latch 25.49 us before the loop wrap) is always in the model"),
	P(mag_sample_us, "ANGLEUNC sample period (default 90.013 us: the firmware value 90 us, not synchronized to the 25 us reads; measured: board 1 90.24, board 2 88.18 us): the latch reads the last sample, us (0: a new sample at each read)"),
	P(mag_sample_phase_us, "time of the first ANGLEUNC sample in the sim time, us"),
	P(enc_quad, "1: quadrature encoder model (4000 counts per turn, no noise, no INL, latched at the loop wrap) instead of the AS5047D model, set before start"),
	P(omega0, "initial speed, rad/s"),
	P(th_c, "winding heat capacity, J/K (0: no thermal model)"),
	P(th_r, "winding thermal resistance to the ambient, K/W"),
	P(th_alpha_r, "R = R_0 (1 + alpha_r T), 1/K"),
	P(th_alpha_psi, "psi_m = psi_0 (1 - alpha_psi T), 1/K"),
	P(sense_mode, "0 ideal, 1 table (needs the amplifier table), 2 response model (needs the table and amp_resp)"),
	P(gain, "amplifier gain (set from the driver)"),
	P(zero_v, "nominal amplifier zero, V"),
	P3(zero_mv, "zero offset of the channel, mV"),
	P3(gain_hi, "sense modes 1 and 2: gain with the terminal at VBUS / gain at 0 V (linear in the terminal voltage)"),
	P(hold_early_ns, "ADC hold before counter 0 and TOP"),
	P(hold_jitter_ns, "sigma of the ADC hold time"),
	P(adc_noise_lsb, "ADC noise sigma, LSB"),
	P3(float_lo_ma, "sense mode 2, floating terminal: offset to the DC error at 0 V (0 there), mA"),
	P3(float_hi_ma, "sense mode 2, floating terminal: offset to the DC error at VBUS (d1f there), mA"),
	P(float_tr_gain, "sense mode 2, floating terminal: scale of the edge responses"),
	P(float_node_f0, "floating terminal output voltage: f0 of the node filter, Hz (0: no filter)"),
	P(float_node_zeta, "floating terminal output voltage: damping of the node filter"),
	P(float_node_vd, "floating terminal output voltage: clamp below 0 V and above VBUS, V"),
	P(h_max_clocks, "max. integration step, clocks"),
	P(seed, "random seed"),
	{NULL, NULL, NULL},
};

void sim_plant_defaults(void) {
	sim_plant_cfg_t* c = &sim_cfg;
	memset(c, 0, sizeof(*c));
	c->vbus = 20.0;
	c->pd_i = 3.0;
	c->r_on = 6.0e-3;
	c->r_shunt = 5.0e-3;
	c->v_diode = 0.8;
	c->r_diode = 20.0e-3;
	c->t_bbm_ns = 168.0;
	c->t_off_ns = 30.0;
	c->t_on_ns = 100.0;
	c->t_on_jitter_ns = 8.0;
	c->t_slew_ns = 20.0;
	c->g_leak = 1.0e-6;
	// 2 x Coss of NVTFS5C658NL and the cable. 680 pF gives the sample-1 d of the board pulse tests (simulator-design.md 7.1)
	c->c_node = 680e-12;
	// 17HS16-2004S-C2, measured L at 15 kHz (motor-driver-model-analysis.md 1.3)
	c->motor_type = SIM_MOTOR_STEPPER2;
	c->shared_terminal = 1;
	c->r_winding = 1.1;
	c->l_ls = 0.0;
	c->l_m = 1.5e-3;
	c->l_2 = 0.05e-3;
	// 0.45 N m at 2 A (2 phases, I sqrt(2) peak sum): k_t = N psi_m, psi_m = 0.45 / (2 * 50) approx.
	c->psi_m = 4.5e-3;
	c->pole_pairs = 50;
	c->cog_nm = 0.01;
	c->cog_harmonic = 4;
	c->cog_offset_deg = 0.0;
	c->inertia = 54e-7;
	c->b_visc = 1e-4;
	c->tau_coulomb = 2e-3;
	c->tau_load = 0.0;
	c->locked = 1;
	c->theta0_deg = 0.0;
	c->mag_noise_counts = 0.0;
	c->mag_delay_us = 100.0;
	c->mag_sample_us = 90.013;
	c->mag_sample_phase_us = 0.0;
	c->omega0 = 0.0;
	c->th_c = 0.0;
	c->th_r = 5.0;
	c->th_alpha_r = 0.00393;
	c->th_alpha_psi = 0.0011;

	c->sense_mode = SIM_SENSE_IDEAL;
	c->gain = 20.0;
	c->zero_v = 5.0 / 3.0;
	c->zero_mv[0] = 6.0;
	c->zero_mv[1] = -9.0;
	c->zero_mv[2] = 3.0;
	for (int p = 0; p < SIM_TERMINALS; ++p)
		c->gain_hi[p] = 1.0;
	c->hold_early_ns = 50.0;
	c->hold_jitter_ns = 1.0;
	c->adc_noise_lsb = 1.0;
	// from the board: A off and floating in the B->C baseline at 625 cc, 15.2 V (amplifier-recovery.md 4): sample 0 -949 mA,
	// sample 1 +130 mA. Minus the edge responses of the A fit at cc 625 (simulator-design.md 4.3.2). B and C: not measured.
	for (int p = 0; p < SIM_TERMINALS; ++p) {
		c->float_lo_ma[p] = 0.0;
		c->float_hi_ma[p] = 0.0;
	}
	c->float_tr_gain = 1.0;
	// fit to the scope (floating A, 17HS16, 15.16 V, simulator-design.md 4.3.4): rms 0.7-1.0 V at cc 100-1100
	c->float_node_f0 = 135e3;
	c->float_node_zeta = 0.77;
	c->float_node_vd = 0.4;

	c->h_max_clocks = 1250.0;
	c->seed = 1.0;
}

int sim_plant_set(const char* name, const char* value) {
	for (const sim_param_t* p = _params; p->name; ++p) {
		if (0 == strcmp(p->name, name)) {
			char* end = NULL;
			double v = strtod(value, &end);
			if ((end == value) || (*end != '\0'))
				return -1;
			*p->value = v;
			return 0;
		}
	}
	return -1;
}

void sim_plant_print_params(FILE* f) {
	for (const sim_param_t* p = _params; p->name; ++p)
		fprintf(f, "%-18s %-12g %s\n", p->name, *p->value, p->help);
}

/**
 * Measured amplifier error table: columns cc, E (A0 A1 B0 B1 C0 C1, mA), sd (the same, mA)
 */
static bool _amp_table_ok = false;
static float _amp_e[SIM_AMP_TABLE_N][6];
static float _amp_sd[SIM_AMP_TABLE_N][6];
// SMOL_SERVO_ADC_HOLD_DELAY_COUNT of the measurement (a "hold,<count>" line, default 0): the hold of sample 0 was this much after counter 0
static double _amp_hold = 0.0;

int sim_plant_load_amp_table(const char* path) {
	FILE* f = fopen(path, "r");
	if (!f)
		return -1;
	char line[512];
	int n = 0;
	_amp_hold = 0.0;
	while (fgets(line, sizeof(line), f)) {
		if ((line[0] == '#') || (line[0] == 'c'))
			continue;
		if (0 == strncmp(line, "hold,", 5)) {
			_amp_hold = atof(line + 5);
			continue;
		}
		double v[13];
		int k = sscanf(line, "%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf",
			&v[0], &v[1], &v[2], &v[3], &v[4], &v[5], &v[6], &v[7], &v[8], &v[9], &v[10], &v[11], &v[12]);
		if (k != 13)
			continue;
		int i = (int)v[0] - SIM_AMP_TABLE_LO;
		if ((i < 0) || (i >= SIM_AMP_TABLE_N))
			continue;
		for (int c = 0; c < 6; ++c) {
			_amp_e[i][c] = (float)v[1 + c];
			_amp_sd[i][c] = (float)v[7 + c];
		}
		n += 1;
	}
	fclose(f);
	_amp_table_ok = (n == SIM_AMP_TABLE_N);
	return _amp_table_ok ? 0 : -2;
}

bool sim_plant_amp_table_loaded(void) {
	return _amp_table_ok;
}

// E and sd at cc, linear interpolation, clamped to cc 25..1225
static void _amp_table(double cc, int col, double* e_a, double* sd_a) {
	double x = cc - SIM_AMP_TABLE_LO;
	if (x < 0.0)
		x = 0.0;
	if (x > SIM_AMP_TABLE_N - 1)
		x = SIM_AMP_TABLE_N - 1;
	int i = (int)x;
	if (i >= SIM_AMP_TABLE_N - 1)
		i = SIM_AMP_TABLE_N - 2;
	double f = x - i;
	*e_a = 1e-3 * ((1.0 - f) * _amp_e[i][col] + f * _amp_e[i + 1][col]);
	*sd_a = 1e-3 * ((1.0 - f) * _amp_sd[i][col] + f * _amp_sd[i + 1][col]);
}

/**
 * Response model: d1 per channel, h_rise and h_fall per channel on knots (piecewise linear), tau in clocks after the record time
 */
#define RESP_KNOTS_MAX (2048)
static bool _resp_ok = false;
static int _resp_n = 0;
static double _resp_tau[RESP_KNOTS_MAX];
static float _resp_h[12][RESP_KNOTS_MAX];		// A: hr A, hf A, hr B, hf B, hr C, hf C, then the same for a floating terminal (hrf, hff)
static double _resp_d1[3];						// A
static double _resp_d1f[3];						// A, high level of a floating terminal
static bool _resp_float = false;				// the file has d1f and the floating columns (section 4.3.3)
// gate of the floating fall response (section 4.3.4): per channel t0, ts, tref, w0, w1, w2, w3 (us). See _fgate.
#define FGATE_N (7)
static double _fgate_p[3][FGATE_N];
static bool _fgate_on[3];

int sim_plant_load_amp_resp(const char* path) {
	FILE* f = fopen(path, "r");
	if (!f)
		return -1;
	char line[512];
	int n = 0;
	int ncol = 0;
	bool d1 = false;
	bool d1f = false;
	_resp_ok = false;
	_resp_float = false;
	for (int c = 0; c < 3; ++c)
		_fgate_on[c] = false;
	while (fgets(line, sizeof(line), f)) {
		double v[13];
		if (0 == strncmp(line, "fgate,", 6)) {
			int ch = -1;
			if ((1 + FGATE_N == sscanf(line + 6, "%d,%lf,%lf,%lf,%lf,%lf,%lf,%lf", &ch, &v[0], &v[1], &v[2], &v[3], &v[4], &v[5], &v[6]))
				&& (ch >= 0) && (ch < 3) && (v[1] > 0.0) && (v[2] > v[0]) && (v[3] <= v[4]) && (v[4] <= v[5]) && (v[5] <= v[6])) {
				for (int k = 0; k < FGATE_N; ++k)
					_fgate_p[ch][k] = v[k];
				_fgate_on[ch] = true;
			}
			continue;
		}
		if (0 == strncmp(line, "d1f,", 4)) {
			d1f = (3 == sscanf(line + 4, "%lf,%lf,%lf", &v[0], &v[1], &v[2]));
			for (int c = 0; d1f && (c < 3); ++c)
				_resp_d1f[c] = 1e-3 * v[c];
			continue;
		}
		if (0 == strncmp(line, "d1,", 3)) {
			d1 = (3 == sscanf(line + 3, "%lf,%lf,%lf", &v[0], &v[1], &v[2]));
			for (int c = 0; d1 && (c < 3); ++c)
				_resp_d1[c] = 1e-3 * v[c];
			continue;
		}
		if ((line[0] == '#') || (line[0] == 't'))
			continue;
		int k = sscanf(line, "%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5], &v[6],
			&v[7], &v[8], &v[9], &v[10], &v[11], &v[12]);
		if ((k != 7) && (k != 13))
			continue;
		// all rows have the same number of columns
		if ((n >= RESP_KNOTS_MAX) || ((n > 0) && ((v[0] <= _resp_tau[n - 1]) || (k != ncol)))) {
			fclose(f);
			return -2;
		}
		ncol = k;
		_resp_tau[n] = v[0];
		for (int c = 0; c < k - 1; ++c)
			_resp_h[c][n] = (float)(1e-3 * v[1 + c]);
		n += 1;
	}
	fclose(f);
	_resp_n = n;
	_resp_ok = d1 && (n >= 2);
	_resp_float = _resp_ok && d1f && (ncol == 13);
	return _resp_ok ? 0 : -3;
}

bool sim_plant_amp_resp_loaded(void) {
	return _resp_ok;
}

bool sim_plant_sense_ready(void) {
	int m = (int)sim_cfg.sense_mode;
	if (m == SIM_SENSE_TABLE)
		return _amp_table_ok;
	if (m == SIM_SENSE_RESPONSE)
		return _amp_table_ok && _resp_ok;
	return true;
}

void sim_plant_amp_resp_range(double* tau_min, double* tau_max) {
	*tau_min = _resp_ok ? _resp_tau[0] : 0.0;
	*tau_max = _resp_ok ? _resp_tau[_resp_n - 1] : 0.0;
}

/**
 * Gate of the floating fall response of the channel p (simulator-design.md 4.3.4). On the board, the dip after a floating fall
 * is large only after a long high time th, thus the response of a fall is h_ff(tau) (1 - w(tau) (1 - s(th))):
 *   s(th) = (1 - exp(-(th - t0) / ts)) / (1 - exp(-(tref - t0) / ts)) for th > t0, else 0 (s(tref) = 1).
 *   w(tau): 0 before w0, linear to 1 at w1, 1 to w2, linear to 0 at w3 (the time range of the dip).
 * fit_amp_response.py uses the same gate for the fit, thus the ADC hold values do not change. tau, th: clocks.
 */
static double _fgate(int p, double tau, double th) {
	if (!_fgate_on[p])
		return 1.0;
	const double* g = _fgate_p[p];
	double t = tau / (SIM_CLK_HZ * 1e-6);
	double w = 0.0;
	if ((t > g[3]) && (t < g[6]))
		w = (t < g[4]) ? (t - g[3]) / (g[4] - g[3]) : (t <= g[5]) ? 1.0 : (g[6] - t) / (g[6] - g[5]);
	if (w <= 0.0)
		return 1.0;
	double th_us = th / (SIM_CLK_HZ * 1e-6);
	double sg = (th_us > g[0]) ? (1.0 - exp(-(th_us - g[0]) / g[1])) / (1.0 - exp(-(g[2] - g[0]) / g[1])) : 0.0;
	return 1.0 - w * (1.0 - sg);
}

// h of the column c at tau (A), 0 outside the knots
static double _resp_h_at(int c, double tau) {
	if ((tau < _resp_tau[0]) || (tau > _resp_tau[_resp_n - 1]))
		return 0.0;
	int lo = 0;
	int hi = _resp_n - 1;
	while (hi - lo > 1) {
		int m = (lo + hi) / 2;
		if (_resp_tau[m] <= tau)
			lo = m;
		else
			hi = m;
	}
	double f = (tau - _resp_tau[lo]) / (_resp_tau[hi] - _resp_tau[lo]);
	return (1.0 - f) * _resp_h[c][lo] + f * _resp_h[c][hi];
}

/**
 * Half bridge state
 */
typedef enum {
	DIODE_FLOAT = 0,
	DIODE_LO,
	DIODE_HI,
} diode_t;

typedef enum {
	EDGE_NONE = 0,
	EDGE_RISE,
	EDGE_FALL,
} edge_t;

#define MAX_INPUT_EVENTS (8)
// records of the response model in each half bridge (time order)
#define REC_N (64)
#define FL_KNOTS (8)

typedef struct {
	double t;
	bool h;		// true: H input, false: L input
	bool level;
} input_event_t;

typedef struct {
	bool in_h;
	bool in_l;
	bool hs;
	bool ls;
	double t_hs_on;		// pending turn-on, < 0: none
	double t_ls_on;
	double t_hs_off;
	double t_ls_off;
	diode_t diode;			// both FETs off: the clamp of the current direction, or float
	// swing of the terminal capacitance after the FETs turn off
	bool swing;
	double sw_v0;
	double sw_t0;
	double sw_slope;		// V per clock
	double sw_t1;			// clamp time
	// source ramp of the FET that is on
	double ramp_v0;
	double ramp_v1;
	double ramp_t0;
	double ramp_t1;
	// input events of this PWM period
	input_event_t ev[MAX_INPUT_EVENTS];
	int n_ev;
	int i_ev;
	// sense
	// sense: the last commanded edge (H change while enabled), at its nominal VBUS / 2 time (_edge_delay0_clk),
	// and the next one until its nominal time. The amplifier error uses these times, not the simulated crossing:
	// the table is E against the commanded cc, and the simulated crossing moves with the current direction (simulator-design.md 7.5).
	edge_t edge;
	double t_edge;
	edge_t edge_next;
	double t_edge_next;
	// response model: the records in time order. The first rec_final records went to sim_plant_rec_hook.
	sim_amp_rec_t rec[REC_N];
	int rec_n;
	int rec_final;
	// floating terminal: the tracker of the terminal voltage
	bool fl_on;
	double fl_lvl;			// level of the last float record
	double fl_t_rise;		// mid time of the last rise move (or the start of the float)
	// the move now (fast steps in one direction): its knots (t, fraction of VBUS)
	bool mv;
	int mv_dir;
	bool mv_rec;
	int mv_n;
	double mv_t[FL_KNOTS];
	double mv_x[FL_KNOTS];
} hb_t;

typedef struct {
	int a;
	int b;
	double phi;
} winding_t;

static struct {
	double t;
	bool driver;
	hb_t hb[SIM_TERMINALS];
	double u[NODES];
	// output terminal voltages at the time t (_float_out): u has the step mean of a floating terminal
	double u_out[SIM_TERMINALS];
	// output voltage (trace, app): u_out, or for a floating terminal the node filter of u_out (V, V per clock)
	double u_node[SIM_TERMINALS];
	double v_node[SIM_TERMINALS];
	double i_term[SIM_TERMINALS];
	winding_t w[SIM_MAX_WINDINGS];
	int nw;
	double i[SIM_MAX_WINDINGS];
	double theta;
	double omega;
	double torque;
	// thermal model: temperature rise, energy since the last update, time of the last update, R and psi_m at T = 0
	double t_w;
	double th_e;
	double th_t;
	double th_r0;
	double th_psi0;
} _s;

static void _build_network(void) {
	_s.nw = 0;
	switch ((int)sim_cfg.motor_type) {
		case SIM_MOTOR_RL:
		case SIM_MOTOR_WYE3:
			for (int j = 0; j < 3; ++j)
				_s.w[_s.nw++] = (winding_t){j, NEUTRAL, 2.0 * M_PI * j / 3.0};
			break;
		case SIM_MOTOR_DELTA3:
			for (int j = 0; j < 3; ++j)
				_s.w[_s.nw++] = (winding_t){j, (j + 1) % 3, 2.0 * M_PI * j / 3.0};
			break;
		case SIM_MOTOR_STEPPER2: {
			int s = (int)sim_cfg.shared_terminal;
			int x = (s + 1) % 3;
			int y = (s + 2) % 3;
			if (x > y) {
				int t = x;
				x = y;
				y = t;
			}
			_s.w[_s.nw++] = (winding_t){x, s, 0.0};
			_s.w[_s.nw++] = (winding_t){y, s, 0.5 * M_PI};
			break;
		}
		case SIM_MOTOR_NONE:
		default:
			break;
	}
}

static bool _debug = false;

void sim_plant_init(double t) {
	_debug = (getenv("SIM_DEBUG") != NULL);
	_rng = 0x9e3779b97f4a7c15ull ^ ((uint64_t)sim_cfg.seed * 0x632be59bd9b4e019ull);
	if (_rng == 0)
		_rng = 1;
	memset(&_s, 0, sizeof(_s));
	_s.t = t;
	for (int p = 0; p < SIM_TERMINALS; ++p) {
		hb_t* hb = &_s.hb[p];
		hb->t_hs_on = hb->t_ls_on = hb->t_hs_off = hb->t_ls_off = -1.0;
		hb->edge = EDGE_NONE;
	}
	_s.theta = sim_cfg.theta0_deg * M_PI / 180.0;
	_s.omega = sim_cfg.locked ? 0.0 : sim_cfg.omega0;
	_s.th_t = t;
	_s.th_r0 = sim_cfg.r_winding;
	_s.th_psi0 = sim_cfg.psi_m;
	_build_network();
}

/**
 * Gate logic: TMC6200 single-line mode. H selects the FET, L enables the half bridge.
 */
static double _t_bbm_on(void) {
	double jitter = sim_cfg.t_on_jitter_ns * sim_randn();
	double d = sim_cfg.t_bbm_ns + sim_cfg.t_on_ns + jitter;
	if (d < sim_cfg.t_off_ns + 1.0)
		d = sim_cfg.t_off_ns + 1.0;
	return _ns_to_clk(d);
}

static void _gate_update(hb_t* hb, double t) {
	bool en = _s.driver && hb->in_l;
	bool want_hs = en && hb->in_h;
	bool want_ls = en && !hb->in_h;
	double t_off = _ns_to_clk(sim_cfg.t_off_ns);
	if (!want_hs) {
		hb->t_hs_on = -1.0;
		if (hb->hs && (hb->t_hs_off < 0.0))
			hb->t_hs_off = t + t_off;
	}
	if (!want_ls) {
		hb->t_ls_on = -1.0;
		if (hb->ls && (hb->t_ls_off < 0.0))
			hb->t_ls_off = t + t_off;
	}
	if (want_hs) {
		hb->t_hs_off = -1.0;
		if (!hb->hs && (hb->t_hs_on < 0.0))
			hb->t_hs_on = t + _t_bbm_on();
	}
	if (want_ls) {
		hb->t_ls_off = -1.0;
		if (!hb->ls && (hb->t_ls_on < 0.0))
			hb->t_ls_on = t + _t_bbm_on();
	}
}

/**
 * Terminal sources. Each terminal voltage is piecewise linear in time:
 *  - FET on: the source ramps linearly from the terminal voltage to the rail (t_slew_ns for a full VBUS step), through r_on + r_shunt.
 *  - swing: both FETs off with current. The current charges c_node: the voltage changes at -i / c_node until the diode clamp.
 *    The current at the start of the swing sets the slope (the dead time is short compared with L / R).
 *  - clamp: a body diode conducts (the rail -/+ v_diode, through r_diode + r_shunt) until the current is zero.
 *  - float: no current. KCL gives the voltage.
 * Each step ends at a corner of these sources, thus the mean source voltage of the step is exact.
 */
#define I_ZERO_A (1e-6)

static void _ramp_start(hb_t* hb, int p, double t, double v1) {
	double v0 = _s.u[p];
	double dur = _ns_to_clk(sim_cfg.t_slew_ns) * fabs(v1 - v0) / fmax(sim_cfg.vbus, 1.0);
	hb->ramp_v0 = v0;
	hb->ramp_v1 = v1;
	hb->ramp_t0 = t;
	hb->ramp_t1 = t + dur;
	hb->swing = false;
	hb->diode = DIODE_FLOAT;
}

static double _ramp_v(const hb_t* hb, double t) {
	if (t >= hb->ramp_t1)
		return hb->ramp_v1;
	if (t <= hb->ramp_t0)
		return hb->ramp_v0;
	return hb->ramp_v0 + (hb->ramp_v1 - hb->ramp_v0) * (t - hb->ramp_t0) / (hb->ramp_t1 - hb->ramp_t0);
}

static double _swing_v(const hb_t* hb, double t) {
	return hb->sw_v0 + hb->sw_slope * (fmin(t, hb->sw_t1) - hb->sw_t0);
}

// both FETs are off at the time t: swing to the clamp of the current direction, or float
static void _off_start(hb_t* hb, int p, double t) {
	double i = _s.i_term[p];
	hb->swing = false;
	if (fabs(i) <= I_ZERO_A) {
		hb->diode = DIODE_FLOAT;
		return;
	}
	// current into the motor: the low-side diode conducts
	hb->diode = (i > 0.0) ? DIODE_LO : DIODE_HI;
	double v_clamp = (i > 0.0) ? -sim_cfg.v_diode : sim_cfg.vbus + sim_cfg.v_diode;
	if (sim_cfg.c_node <= 0.0)
		return;
	double slope = -i / sim_cfg.c_node / SIM_CLK_HZ;	// V per clock
	double dur = (v_clamp - _s.u[p]) / slope;
	if (dur <= 0.0)
		return;
	hb->swing = true;
	hb->sw_v0 = _s.u[p];
	hb->sw_t0 = t;
	hb->sw_slope = slope;
	hb->sw_t1 = t + dur;
}

// gate events and swing ends at time t (that are due)
static void _gate_events(double t) {
	for (int p = 0; p < SIM_TERMINALS; ++p) {
		hb_t* hb = &_s.hb[p];
		if ((hb->t_hs_off >= 0.0) && (hb->t_hs_off <= t)) {
			hb->hs = false;
			hb->t_hs_off = -1.0;
			if (!hb->ls)
				_off_start(hb, p, t);
		}
		if ((hb->t_ls_off >= 0.0) && (hb->t_ls_off <= t)) {
			hb->ls = false;
			hb->t_ls_off = -1.0;
			if (!hb->hs)
				_off_start(hb, p, t);
		}
		if ((hb->t_hs_on >= 0.0) && (hb->t_hs_on <= t)) {
			hb->hs = true;
			hb->t_hs_on = -1.0;
			_ramp_start(hb, p, t, sim_cfg.vbus);
		}
		if ((hb->t_ls_on >= 0.0) && (hb->t_ls_on <= t)) {
			hb->ls = true;
			hb->t_ls_on = -1.0;
			_ramp_start(hb, p, t, 0.0);
		}
		if (hb->swing && (hb->sw_t1 <= t))
			hb->swing = false;
	}
}

static double _edge_delay0_clk(void);

/**
 * Records of the response model (sense mode 2). The plant always keeps them (the mode can change at any time).
 */
static void _rec_send(hb_t* hb, int k) {
	if (sim_plant_rec_hook)
		sim_plant_rec_hook((int)(hb - _s.hb), &hb->rec[k]);
}

static void _rec_drop_first(hb_t* hb) {
	if (hb->rec_final == 0)
		_rec_send(hb, 0);
	else
		hb->rec_final -= 1;
	memmove(&hb->rec[0], &hb->rec[1], (size_t)(hb->rec_n - 1) * sizeof(sim_amp_rec_t));
	hb->rec_n -= 1;
}

// insert in time order (after the records at the same time)
static sim_amp_rec_t* _rec_add(hb_t* hb, int type, double t, double a, double lvl) {
	if (hb->rec_n >= REC_N)
		_rec_drop_first(hb);
	int k = hb->rec_n;
	while ((k > hb->rec_final) && (hb->rec[k - 1].t > t))
		k -= 1;
	memmove(&hb->rec[k + 1], &hb->rec[k], (size_t)(hb->rec_n - k) * sizeof(sim_amp_rec_t));
	hb->rec[k] = (sim_amp_rec_t){t, (float)a, (float)lvl, type, 0.0f};
	hb->rec_n += 1;
	return &hb->rec[k];
}

// remove the newest record of the type after the time t (cancelled commanded edge, or a float move that changes). Returns true if found.
static bool _rec_remove_newest(hb_t* hb, int type, double t) {
	for (int k = hb->rec_n - 1; k >= hb->rec_final; --k) {
		if ((hb->rec[k].type == type) && (hb->rec[k].t > t)) {
			memmove(&hb->rec[k], &hb->rec[k + 1], (size_t)(hb->rec_n - 1 - k) * sizeof(sim_amp_rec_t));
			hb->rec_n -= 1;
			return true;
		}
	}
	return false;
}

// send the records that are final. Drop the old records: keep the newest record that is older than the response range.
static void _rec_flush(hb_t* hb, double t) {
	while ((hb->rec_final < hb->rec_n) && (hb->rec[hb->rec_final].t < t - SIM_REC_FINAL_CLOCKS)) {
		_rec_send(hb, hb->rec_final);
		hb->rec_final += 1;
	}
	double tau_max = _resp_ok ? _resp_tau[_resp_n - 1] : 7500.0;
	while ((hb->rec_n >= 2) && (hb->rec_final >= 1) && (hb->rec[1].t < t - tau_max - 100.0))
		_rec_drop_first(hb);
}

int sim_plant_recent_recs(int p, sim_amp_rec_t* out, int max) {
	if ((p < 0) || (p >= SIM_TERMINALS))
		return 0;
	const hb_t* hb = &_s.hb[p];
	int n = 0;
	for (int k = hb->rec_final; (k < hb->rec_n) && (n < max); ++k)
		out[n++] = hb->rec[k];
	return n;
}

/**
 * Floating terminal (simulator-design.md 4.3.2): the half bridge is off and the driver is on. The tracker makes the records of
 * the terminal voltage: a level record at the start, a move record for each fast move, a level record for a slow change.
 */
// a step of a move: the voltage changes by at least FL_STEP_MIN, at a rate of at least FL_RATE (fraction of VBUS per clock: 0.1 per us)
#define FL_RATE (0.1 / 150.0)
#define FL_STEP_MIN (0.002)
// a move with a smaller amplitude gives no record
#define FL_A_MIN (0.05)
// a short step with a smaller change does not end a move
#define FL_GAP_CLOCKS (30.0)
// a level change of this size without a move gives a level record
#define FL_DRIFT (0.02)

static inline double _fl_x(double u) {
	return (sim_cfg.vbus > 0.0) ? u / sim_cfg.vbus : 0.0;
}

// the time at the mid voltage of the move
static double _fl_mid_t(const hb_t* hb) {
	int n = hb->mv_n;
	double xm = 0.5 * (hb->mv_x[0] + hb->mv_x[n - 1]);
	for (int k = 0; k + 1 < n; ++k) {
		double x0 = hb->mv_x[k];
		double x1 = hb->mv_x[k + 1];
		if (((xm - x0) * (xm - x1) <= 0.0) && (x1 != x0))
			return hb->mv_t[k] + (hb->mv_t[k + 1] - hb->mv_t[k]) * (xm - x0) / (x1 - x0);
	}
	return 0.5 * (hb->mv_t[0] + hb->mv_t[n - 1]);
}

// at the end of each step t0..t1: u0 has the output voltages at t0, _s.u_out the output voltages at t1
static void _fl_track(double t0, double t1, const double u0[SIM_TERMINALS]) {
	for (int p = 0; p < SIM_TERMINALS; ++p) {
		hb_t* hb = &_s.hb[p];
		if (!_s.driver || hb->in_l) {
			hb->fl_on = false;
			hb->mv = false;
			_rec_flush(hb, t1);
			continue;
		}
		double x0 = _fl_x(u0[p]);
		double x1 = _fl_x(_s.u_out[p]);
		if (!hb->fl_on) {
			hb->fl_on = true;
			hb->mv = false;
			hb->fl_lvl = x0;
			hb->fl_t_rise = t0;
			_rec_add(hb, SIM_REC_FLOAT_LEVEL, t0, 0.0, x0);
		}
		double dx = x1 - x0;
		double dt = t1 - t0;
		bool fast = (fabs(dx) >= FL_STEP_MIN) && (fabs(dx) >= FL_RATE * dt);
		if (!fast) {
			if (!(hb->mv && (dt <= FL_GAP_CLOCKS) && (fabs(dx) < FL_STEP_MIN))) {
				hb->mv = false;
				if (fabs(x1 - hb->fl_lvl) >= FL_DRIFT) {
					hb->fl_lvl = x1;
					_rec_add(hb, SIM_REC_FLOAT_LEVEL, t1, 0.0, x1);
				}
			}
			_rec_flush(hb, t1);
			continue;
		}
		int dir = (dx > 0.0) ? SIM_REC_FLOAT_RISE : SIM_REC_FLOAT_FALL;
		if (hb->mv && (hb->mv_dir == dir)) {
			if (hb->mv_n < FL_KNOTS)
				hb->mv_n += 1;
			hb->mv_t[hb->mv_n - 1] = t1;
			hb->mv_x[hb->mv_n - 1] = x1;
		}
		else {
			hb->mv = true;
			hb->mv_dir = dir;
			hb->mv_rec = false;
			hb->mv_n = 2;
			hb->mv_t[0] = t0;
			hb->mv_x[0] = x0;
			hb->mv_t[1] = t1;
			hb->mv_x[1] = x1;
		}
		double a = fabs(hb->mv_x[hb->mv_n - 1] - hb->mv_x[0]);
		if (a >= FL_A_MIN) {
			// the move continues: its record changes (the mid time is after the start of the move)
			if (hb->mv_rec)
				_rec_remove_newest(hb, dir, hb->mv_t[0] - 1.0);
			double tm = _fl_mid_t(hb);
			sim_amp_rec_t* r = _rec_add(hb, dir, tm, a, x1);
			if (dir == SIM_REC_FLOAT_RISE)
				hb->fl_t_rise = tm;
			else
				r->th = (float)(tm - hb->fl_t_rise);
			hb->mv_rec = true;
			hb->fl_lvl = x1;
		}
		_rec_flush(hb, t1);
	}
}

// a commanded edge at the time t: H changes while the half bridge is enabled, or L enables it
static void _command_edge(hb_t* hb, double t, bool rise) {
	edge_t e = rise ? EDGE_RISE : EDGE_FALL;
	if ((hb->edge_next != EDGE_NONE) && (hb->t_edge_next <= t)) {
		hb->edge = hb->edge_next;
		hb->t_edge = hb->t_edge_next;
	}
	if ((hb->edge_next != EDGE_NONE) && (hb->t_edge_next > t) && (e == hb->edge)) {
		// the input reverts before the nominal edge time: no edge (minimum pulse)
		hb->edge_next = EDGE_NONE;
		_rec_remove_newest(hb, rise ? SIM_REC_FALL : SIM_REC_RISE, t);
		if (sim_plant_edge_hook)
			sim_plant_edge_hook((int)(hb - _s.hb), 0, t, t);
		return;
	}
	hb->edge_next = e;
	hb->t_edge_next = t + _edge_delay0_clk();
	_rec_add(hb, rise ? SIM_REC_RISE : SIM_REC_FALL, hb->t_edge_next, 1.0, rise ? 1.0 : 0.0);
	if (sim_plant_edge_hook)
		sim_plant_edge_hook((int)(hb - _s.hb), rise ? 1 : 2, t, hb->t_edge_next);
}

static void _input_events(double t) {
	for (int p = 0; p < SIM_TERMINALS; ++p) {
		hb_t* hb = &_s.hb[p];
		while ((hb->i_ev < hb->n_ev) && (hb->ev[hb->i_ev].t <= t)) {
			const input_event_t* e = &hb->ev[hb->i_ev++];
			bool en0 = _s.driver && hb->in_l;
			bool h0 = hb->in_h;
			if (e->h)
				hb->in_h = e->level;
			else
				hb->in_l = e->level;
			bool en1 = _s.driver && hb->in_l;
			if (en1 && (!en0 || (h0 != hb->in_h)))
				_command_edge(hb, e->t, hb->in_h);
			_gate_update(hb, e->t);
		}
	}
}

// the next input event, gate event or source corner after the time t
static double _next_event(double t) {
	double tn = INFINITY;
	for (int p = 0; p < SIM_TERMINALS; ++p) {
		const hb_t* hb = &_s.hb[p];
		if (hb->i_ev < hb->n_ev)
			tn = fmin(tn, hb->ev[hb->i_ev].t);
		if (hb->t_hs_on >= 0.0) tn = fmin(tn, hb->t_hs_on);
		if (hb->t_ls_on >= 0.0) tn = fmin(tn, hb->t_ls_on);
		if (hb->t_hs_off >= 0.0) tn = fmin(tn, hb->t_hs_off);
		if (hb->t_ls_off >= 0.0) tn = fmin(tn, hb->t_ls_off);
		if ((hb->hs || hb->ls) && (hb->ramp_t1 > t)) tn = fmin(tn, hb->ramp_t1);
		if (hb->swing) tn = fmin(tn, hb->sw_t1);
	}
	return tn;
}

/**
 * Motor: inductance matrix, its derivative, flux EMF, torque
 */
static void _motor_l(double L[SIM_MAX_WINDINGS][SIM_MAX_WINDINGS], double dL[SIM_MAX_WINDINGS][SIM_MAX_WINDINGS]) {
	double n = sim_cfg.pole_pairs;
	double te = n * _s.theta;
	bool rl = ((int)sim_cfg.motor_type == SIM_MOTOR_RL);
	for (int j = 0; j < _s.nw; ++j) {
		for (int k = 0; k < _s.nw; ++k) {
			double pj = _s.w[j].phi;
			double pk = _s.w[k].phi;
			if (rl) {
				L[j][k] = (j == k) ? sim_cfg.l_ls + sim_cfg.l_m : 0.0;
				dL[j][k] = 0.0;
				continue;
			}
			L[j][k] = ((j == k) ? sim_cfg.l_ls : 0.0) + sim_cfg.l_m * cos(pj - pk) + sim_cfg.l_2 * cos(2.0 * te - pj - pk);
			// dL / d theta_m
			dL[j][k] = -2.0 * n * sim_cfg.l_2 * sin(2.0 * te - pj - pk);
		}
	}
}

// torque at the rotor angle of the matrix cache (_mat_update)
static double _motor_torque(const double* i, const double dL[SIM_MAX_WINDINGS][SIM_MAX_WINDINGS], const double* sin_e, double sin_cog) {
	if (((int)sim_cfg.motor_type == SIM_MOTOR_RL) || ((int)sim_cfg.motor_type == SIM_MOTOR_NONE))
		return 0.0;
	double n = sim_cfg.pole_pairs;
	double tq = 0.0;
	for (int j = 0; j < _s.nw; ++j) {
		tq += -n * sim_cfg.psi_m * i[j] * sin_e[j];
		for (int k = 0; k < _s.nw; ++k)
			tq += 0.5 * i[j] * dL[j][k] * i[k];
	}
	tq -= sim_cfg.cog_nm * sin_cog;
	if (sim_cfg.cog2_nm != 0.0)
		tq -= sim_cfg.cog2_nm * sin(sim_cfg.cog2_harmonic * n * _s.theta);
	return tq;
}

static bool _invert3(int n, double a[SIM_MAX_WINDINGS][SIM_MAX_WINDINGS], double inv[SIM_MAX_WINDINGS][SIM_MAX_WINDINGS]) {
	double m[SIM_MAX_WINDINGS][2 * SIM_MAX_WINDINGS];
	for (int r = 0; r < n; ++r) {
		for (int c = 0; c < n; ++c) {
			m[r][c] = a[r][c];
			m[r][n + c] = (r == c) ? 1.0 : 0.0;
		}
	}
	for (int c = 0; c < n; ++c) {
		int piv = c;
		for (int r = c + 1; r < n; ++r)
			if (fabs(m[r][c]) > fabs(m[piv][c]))
				piv = r;
		if (fabs(m[piv][c]) < 1e-300)
			return false;
		if (piv != c)
			for (int k = 0; k < 2 * n; ++k) {
				double t = m[c][k];
				m[c][k] = m[piv][k];
				m[piv][k] = t;
			}
		double d = m[c][c];
		for (int k = 0; k < 2 * n; ++k)
			m[c][k] /= d;
		for (int r = 0; r < n; ++r) {
			if (r == c)
				continue;
			double f = m[r][c];
			for (int k = 0; k < 2 * n; ++k)
				m[r][k] -= f * m[c][k];
		}
	}
	for (int r = 0; r < n; ++r)
		for (int c = 0; c < n; ++c)
			inv[r][c] = m[r][n + c];
	return true;
}

static void _solve4(double a[NODES][NODES], double b[NODES], double x[NODES]) {
	double m[NODES][NODES + 1];
	for (int r = 0; r < NODES; ++r) {
		for (int c = 0; c < NODES; ++c)
			m[r][c] = a[r][c];
		m[r][NODES] = b[r];
	}
	for (int c = 0; c < NODES; ++c) {
		int piv = c;
		for (int r = c + 1; r < NODES; ++r)
			if (fabs(m[r][c]) > fabs(m[piv][c]))
				piv = r;
		if (piv != c)
			for (int k = 0; k <= NODES; ++k) {
				double t = m[c][k];
				m[c][k] = m[piv][k];
				m[piv][k] = t;
			}
		double d = m[c][c];
		for (int r = c + 1; r < NODES; ++r) {
			double f = m[r][c] / d;
			for (int k = c; k <= NODES; ++k)
				m[r][k] -= f * m[c][k];
		}
	}
	for (int r = NODES - 1; r >= 0; --r) {
		double s = m[r][NODES];
		for (int c = r + 1; c < NODES; ++c)
			s -= m[r][c] * x[c];
		x[r] = s / m[r][r];
	}
}

/**
 * Cache of the winding matrices. The rotor part (L, dL, sin) changes only with the rotor angle and the motor parameters,
 * the step part (G, K) also with h and the speed. A locked rotor thus calculates the trig values one time.
 */
typedef struct {
	double theta;
	double l_ls, l_m, l_2, pole_pairs, motor_type, cog_harmonic, cog_offset_deg, shared_terminal;
	double nw;
} rotor_key_t;

typedef struct {
	double h_clk;
	double omega;
	double r_winding;
} step_key_t;

static struct {
	bool rotor_valid;
	bool step_valid;
	rotor_key_t rotor_key;
	step_key_t step_key;
	double L[SIM_MAX_WINDINGS][SIM_MAX_WINDINGS];
	double dL[SIM_MAX_WINDINGS][SIM_MAX_WINDINGS];
	double sin_e[SIM_MAX_WINDINGS];		// sin(theta_e - phi_j)
	double sin_cog;
	double G[SIM_MAX_WINDINGS][SIM_MAX_WINDINGS];	// (L / h + Rm / 2)^-1
	double K[SIM_MAX_WINDINGS][SIM_MAX_WINDINGS];	// L / h - Rm / 2
	double Y0[NODES][NODES];						// A G A^T
} _mat;

static void _mat_update(double h_clk) {
	const rotor_key_t rk = {
		.theta = _s.theta,
		.l_ls = sim_cfg.l_ls, .l_m = sim_cfg.l_m, .l_2 = sim_cfg.l_2, .pole_pairs = sim_cfg.pole_pairs,
		.motor_type = sim_cfg.motor_type, .cog_harmonic = sim_cfg.cog_harmonic, .cog_offset_deg = sim_cfg.cog_offset_deg, .shared_terminal = sim_cfg.shared_terminal,
		.nw = _s.nw,
	};
	const int nw = _s.nw;
	if (!_mat.rotor_valid || (0 != memcmp(&rk, &_mat.rotor_key, sizeof(rk)))) {
		_mat.rotor_key = rk;
		_mat.rotor_valid = true;
		_mat.step_valid = false;
		const double te = sim_cfg.pole_pairs * _s.theta;
		memset(_mat.L, 0, sizeof(_mat.L));
		memset(_mat.dL, 0, sizeof(_mat.dL));
		for (int j = 0; j < nw; ++j)
			_mat.sin_e[j] = sin(te - _s.w[j].phi);
		_mat.sin_cog = sin(sim_cfg.cog_harmonic * (te - sim_cfg.cog_offset_deg * M_PI / 180.0));
		_motor_l(_mat.L, _mat.dL);
	}

	const step_key_t sk = {.h_clk = h_clk, .omega = _s.omega, .r_winding = sim_cfg.r_winding};
	if (_mat.step_valid && (0 == memcmp(&sk, &_mat.step_key, sizeof(sk))))
		return;
	_mat.step_key = sk;
	_mat.step_valid = true;
	const double h = h_clk / SIM_CLK_HZ;
	memset(_mat.G, 0, sizeof(_mat.G));
	memset(_mat.K, 0, sizeof(_mat.K));
	memset(_mat.Y0, 0, sizeof(_mat.Y0));
	if (nw > 0) {
		double M[SIM_MAX_WINDINGS][SIM_MAX_WINDINGS];
		for (int j = 0; j < nw; ++j) {
			for (int c = 0; c < nw; ++c) {
				double rm = _mat.dL[j][c] * _s.omega + ((j == c) ? sim_cfg.r_winding : 0.0);
				M[j][c] = _mat.L[j][c] / h + 0.5 * rm;
				_mat.K[j][c] = _mat.L[j][c] / h - 0.5 * rm;
			}
		}
		_invert3(nw, M, _mat.G);
	}
	// A[node][branch]: +1 at a, -1 at b
	for (int j = 0; j < nw; ++j) {
		for (int c = 0; c < nw; ++c) {
			double g = _mat.G[j][c];
			_mat.Y0[_s.w[j].a][_s.w[c].a] += g;
			_mat.Y0[_s.w[j].a][_s.w[c].b] -= g;
			_mat.Y0[_s.w[j].b][_s.w[c].a] -= g;
			_mat.Y0[_s.w[j].b][_s.w[c].b] += g;
		}
	}
}

/**
 * One trapezoidal step of h clocks, from _s.t to _s.t + h. The sources are linear inside the step (_next_event).
 * Branch: L (i' - i) / h + Rm (i + i') / 2 + e = v_mean, Rm = R + omega dL/dtheta
 *   ->  i' = G (A^T u + s),  G = (L / h + Rm / 2)^-1,  s = (L / h - Rm / 2) i - e
 * KCL for the end currents i', with u the mean node voltages of the step:
 *   (A G A^T + diag(g_src + g_leak)) u = g_src V_mean - A G s
 * Returns 1 after the step. If a diode current goes through zero inside the step, the function does not do the step
 * and returns the part of h_clk up to the zero: the caller then does the shorter step first.
 */
#define SPLIT_MIN_CLOCKS (0.02)
/**
 * Output voltages at the step end (_s.u_out). The trapezoidal step gives the mean node voltage of the step. A driven terminal has its
 * end value from the source, but a floating terminal has only the mean, and a step can be 1250 clocks long.
 * For the floating nodes (no source, and the neutral node), solve the instantaneous winding equations at the step end:
 *   L di/dt = v - Rm i - e (each winding), and the sum of di/dt at each floating node is 0 (no current, the leak is ignored).
 * The unknowns are di/dt and the floating node voltages. The model state (_s.u) keeps the step mean.
 */
#define FLOAT_MAX (SIM_MAX_WINDINGS + NODES)

static void _float_out(const double gs[SIM_TERMINALS], const double u1[NODES], const double i1[SIM_MAX_WINDINGS]) {
	const int nw = _s.nw;
	bool any = false;
	for (int p = 0; p < SIM_TERMINALS; ++p) {
		_s.u_out[p] = u1[p];
		if (gs[p] <= 0.0)
			any = true;
	}
	if (!any || (nw == 0))
		return;
	// floating nodes with a winding: their index in the unknowns
	int idx[NODES];
	int nf = 0;
	for (int p = 0; p < NODES; ++p) {
		idx[p] = -1;
		bool fl = (p == NEUTRAL) || (gs[p] <= 0.0);
		bool conn = false;
		for (int j = 0; j < nw; ++j)
			conn = conn || (_s.w[j].a == p) || (_s.w[j].b == p);
		if (fl && conn)
			idx[p] = nw + nf++;
	}
	const int n = nw + nf;
	const bool rl = ((int)sim_cfg.motor_type == SIM_MOTOR_RL);
	double m[FLOAT_MAX][FLOAT_MAX + 1];
	memset(m, 0, sizeof(m));
	for (int j = 0; j < nw; ++j) {
		double rhs = -(rl ? 0.0 : -sim_cfg.pole_pairs * _s.omega * sim_cfg.psi_m * _mat.sin_e[j]);
		for (int c = 0; c < nw; ++c) {
			m[j][c] = _mat.L[j][c];
			double rm = _mat.dL[j][c] * _s.omega + ((j == c) ? sim_cfg.r_winding : 0.0);
			rhs -= rm * i1[c];
		}
		int a = _s.w[j].a;
		int b = _s.w[j].b;
		if (idx[a] >= 0) m[j][idx[a]] -= 1.0; else rhs += u1[a];
		if (idx[b] >= 0) m[j][idx[b]] += 1.0; else rhs -= u1[b];
		m[j][n] = rhs;
	}
	for (int p = 0; p < NODES; ++p) {
		if (idx[p] < 0)
			continue;
		int r = idx[p];
		for (int j = 0; j < nw; ++j) {
			if (_s.w[j].a == p) m[r][j] += 1.0;
			if (_s.w[j].b == p) m[r][j] -= 1.0;
		}
	}
	// Gauss elimination with pivots; a singular system keeps the step mean
	double scale = 0.0;
	for (int r = 0; r < n; ++r)
		for (int c = 0; c < n; ++c)
			scale = fmax(scale, fabs(m[r][c]));
	for (int c = 0; c < n; ++c) {
		int piv = c;
		for (int r = c + 1; r < n; ++r)
			if (fabs(m[r][c]) > fabs(m[piv][c]))
				piv = r;
		if (fabs(m[piv][c]) <= 1e-12 * scale)
			return;
		if (piv != c)
			for (int k = 0; k <= n; ++k) {
				double t = m[c][k];
				m[c][k] = m[piv][k];
				m[piv][k] = t;
			}
		for (int r = c + 1; r < n; ++r) {
			double f = m[r][c] / m[c][c];
			for (int k = c; k <= n; ++k)
				m[r][k] -= f * m[c][k];
		}
	}
	double x[FLOAT_MAX];
	for (int r = n - 1; r >= 0; --r) {
		double acc = m[r][n];
		for (int c = r + 1; c < n; ++c)
			acc -= m[r][c] * x[c];
		x[r] = acc / m[r][r];
	}
	for (int p = 0; p < SIM_TERMINALS; ++p)
		if (idx[p] >= 0)
			_s.u_out[p] = x[idx[p]];
}

/**
 * Output voltage of a floating terminal (simulator-design.md 4.3.4): the zero-current node voltage (_float_out) copies the
 * driven terminals with fast edges, but on the board the floating node follows them slowly (winding L, node capacitance, losses).
 * A 2nd-order filter of the zero-current voltage (float_node_f0, float_node_zeta) with diode clamps (float_node_vd) gives the
 * output voltage. Only the outputs (trace, app) use it: the model state and the floating tracker (thus the response model) do not.
 * u0: the zero-current voltages at t0, linear to _s.u_out at t1. Sub steps of at most 4 clocks.
 */
#define NODE_SUB_CLOCKS (4.0)

static void _node_out(double t0, double t1, const double gs[SIM_TERMINALS], const double u0[SIM_TERMINALS]) {
	const sim_plant_cfg_t* c = &sim_cfg;
	const double w = 2.0 * M_PI * c->float_node_f0 / SIM_CLK_HZ;	// rad per clock
	const double lo = -c->float_node_vd;
	const double hi = c->vbus + c->float_node_vd;
	for (int p = 0; p < SIM_TERMINALS; ++p) {
		double u1 = _s.u_out[p];
		if ((gs[p] > 0.0) || (c->float_node_f0 <= 0.0)) {
			_s.u_node[p] = u1;
			_s.v_node[p] = 0.0;
			continue;
		}
		double x = _s.u_node[p];
		double v = _s.v_node[p];
		// settled: no change of the input, and the output is at the input
		if ((u0[p] == u1) && (fabs(x - fmin(fmax(u1, lo), hi)) < 1e-6) && (fabs(v) < 1e-9))
			continue;
		const double h = t1 - t0;
		const int n = (int)ceil(h / NODE_SUB_CLOCKS);
		const double dt = h / n;
		for (int k = 1; k <= n; ++k) {
			double uk = u0[p] + (u1 - u0[p]) * k / n;
			v += dt * (w * w * (uk - x) - 2.0 * c->float_node_zeta * w * v);
			x += dt * v;
			if (x < lo) {
				x = lo;
				v = fmax(v, 0.0);
			}
			else if (x > hi) {
				x = hi;
				v = fmin(v, 0.0);
			}
		}
		_s.u_node[p] = x;
		_s.v_node[p] = v;
	}
}

#define DIODE_ITERATIONS (4)
static struct {
	double t, id, iq, w;
} _iq_acc;
// debug: regression on the reference acceleration (sim_plant_ja_stats). Pointers to the FOC filter state and the reference function, NULL: off.
const volatile float* sim_plant_dbg_kq = NULL;
const volatile float* sim_plant_dbg_kqp = NULL;
const volatile float* sim_plant_dbg_kl = NULL;
// optional: the measured i_q of the FOC loop (a debug store in the firmware, not in the code base), NULL: the measured slope is 0
const volatile float* sim_plant_dbg_im = NULL;
double (*sim_plant_dbg_ref)(void) = NULL;
static struct {
	double n, rr, ri, rk, rl, ra, rm;
} _ja_acc;
// 1 ms windows: the time means of this window and the last window, the references at the ends of the last two windows
static struct {
	double t, a, iq, k, l, im;
	double p[5];
	double r0, r1;
	int n;
} _ja_w;

static double _step(double h_clk, bool allow_split) {
	const double t0 = _s.t;
	const double t1 = _s.t + h_clk;
	const int nw = _s.nw;
	const double n = sim_cfg.pole_pairs;
	const bool rl = ((int)sim_cfg.motor_type == SIM_MOTOR_RL);

	_mat_update(h_clk);
	double (*const G)[SIM_MAX_WINDINGS] = _mat.G;
	double s[SIM_MAX_WINDINGS] = {0};
	for (int j = 0; j < nw; ++j) {
		double ki = 0.0;
		for (int c = 0; c < nw; ++c)
			ki += _mat.K[j][c] * _s.i[c];
		double e = rl ? 0.0 : -n * _s.omega * sim_cfg.psi_m * _mat.sin_e[j];
		s[j] = ki - e;
	}
	double ags[NODES] = {0};
	for (int j = 0; j < nw; ++j) {
		for (int c = 0; c < nw; ++c) {
			ags[_s.w[j].a] += G[j][c] * s[c];
			ags[_s.w[j].b] -= G[j][c] * s[c];
		}
	}

	// sources: mean and end values
	const double g_fet = 1.0 / (sim_cfg.r_on + sim_cfg.r_shunt);
	const double g_dio = 1.0 / (sim_cfg.r_diode + sim_cfg.r_shunt);
	double u[NODES];
	double gs[SIM_TERMINALS];
	double vs[SIM_TERMINALS];
	double vs1[SIM_TERMINALS];
	diode_t diode0[SIM_TERMINALS];
	for (int p = 0; p < SIM_TERMINALS; ++p)
		diode0[p] = _s.hb[p].diode;
	for (int it = 0; it < DIODE_ITERATIONS; ++it) {
		double Y[NODES][NODES];
		double rhs[NODES];
		memcpy(Y, _mat.Y0, sizeof(Y));
		for (int p = 0; p < NODES; ++p) {
			Y[p][p] += sim_cfg.g_leak;
			rhs[p] = -ags[p];
		}
		for (int p = 0; p < SIM_TERMINALS; ++p) {
			const hb_t* hb = &_s.hb[p];
			gs[p] = 0.0;
			vs[p] = vs1[p] = 0.0;
			if (hb->hs || hb->ls) {
				gs[p] = g_fet;
				vs1[p] = _ramp_v(hb, t1);
				vs[p] = 0.5 * (_ramp_v(hb, t0) + vs1[p]);
			}
			else if (hb->swing) {
				gs[p] = g_fet;
				vs1[p] = _swing_v(hb, t1);
				vs[p] = 0.5 * (_swing_v(hb, t0) + vs1[p]);
			}
			else if (hb->diode == DIODE_LO) {
				gs[p] = g_dio;
				vs[p] = vs1[p] = -sim_cfg.v_diode;
			}
			else if (hb->diode == DIODE_HI) {
				gs[p] = g_dio;
				vs[p] = vs1[p] = sim_cfg.vbus + sim_cfg.v_diode;
			}
			Y[p][p] += gs[p];
			rhs[p] += gs[p] * vs[p];
		}
		_solve4(Y, rhs, u);
		// a floating terminal outside the rails: its diode conducts
		bool changed = false;
		for (int p = 0; p < SIM_TERMINALS; ++p) {
			hb_t* hb = &_s.hb[p];
			if (hb->hs || hb->ls || hb->swing || (hb->diode != DIODE_FLOAT))
				continue;
			if (u[p] > sim_cfg.vbus + sim_cfg.v_diode) {
				hb->diode = DIODE_HI;
				changed = true;
			}
			else if (u[p] < -sim_cfg.v_diode) {
				hb->diode = DIODE_LO;
				changed = true;
			}
		}
		if (!changed)
			break;
	}

	// winding currents, terminal currents (positive into the motor)
	double i_new[SIM_MAX_WINDINGS] = {0};
	for (int j = 0; j < nw; ++j) {
		double acc = 0.0;
		for (int c = 0; c < nw; ++c)
			acc += G[j][c] * (u[_s.w[c].a] - u[_s.w[c].b] + s[c]);
		i_new[j] = acc;
	}
	double i_term[SIM_TERMINALS] = {0};
	for (int j = 0; j < nw; ++j) {
		if (_s.w[j].a < SIM_TERMINALS) i_term[_s.w[j].a] += i_new[j];
		if (_s.w[j].b < SIM_TERMINALS) i_term[_s.w[j].b] -= i_new[j];
	}

	// a diode current through zero: split the step at the zero, or the diode stops after this step
	bool stop[SIM_TERMINALS] = {false};
	double split = 1.0;
	for (int p = 0; p < SIM_TERMINALS; ++p) {
		const hb_t* hb = &_s.hb[p];
		if (hb->hs || hb->ls || hb->swing || (hb->diode == DIODE_FLOAT))
			continue;
		double i0 = _s.i_term[p];
		double i1 = i_term[p];
		bool wrong = (hb->diode == DIODE_LO) ? (i1 < 0.0) : (i1 > 0.0);
		if (!wrong)
			continue;
		stop[p] = true;
		if (allow_split && (h_clk > SPLIT_MIN_CLOCKS) && (fabs(i0 - i1) > 0.0)) {
			double f = i0 / (i0 - i1);
			if ((f > 0.0) && (f < split))
				split = f;
		}
	}
	if (split < 1.0) {
		for (int p = 0; p < SIM_TERMINALS; ++p)
			_s.hb[p].diode = diode0[p];
		return split;
	}

	// terminal voltages at the step end: the source minus the drop, or the node voltage of a floating terminal
	double u1[NODES];
	for (int p = 0; p < NODES; ++p)
		u1[p] = u[p];
	for (int p = 0; p < SIM_TERMINALS; ++p) {
		hb_t* hb = &_s.hb[p];
		if (gs[p] > 0.0)
			u1[p] = vs1[p] - i_term[p] / gs[p];
		if (stop[p]) {
			hb->diode = DIODE_FLOAT;
			i_term[p] = 0.0;
		}
	}

	for (int p = 0; p < NODES; ++p)
		_s.u[p] = u1[p];
	double u_out0[SIM_TERMINALS];
	memcpy(u_out0, _s.u_out, sizeof(u_out0));
	_float_out(gs, u1, i_new);
	_fl_track(t0, t1, u_out0);
	_node_out(t0, t1, gs, u_out0);
	for (int j = 0; j < nw; ++j)
		_s.i[j] = i_new[j];
	for (int p = 0; p < SIM_TERMINALS; ++p)
		_s.i_term[p] = i_term[p];

	// mechanics: semi-implicit Euler
	const double h = h_clk / SIM_CLK_HZ;
	_s.torque = _motor_torque(_s.i, _mat.dL, _mat.sin_e, _mat.sin_cog);
	if (!sim_cfg.locked && (sim_cfg.inertia > 0.0)) {
		double load = sim_cfg.tau_load;
		if (sim_cfg.tau_pos_nm != 0.0)
			load += sim_cfg.tau_pos_nm * sin(sim_cfg.tau_pos_per_rev * _s.theta + sim_cfg.tau_pos_deg * M_PI / 180.0);
		double tq = _s.torque - load - sim_cfg.b_visc * _s.omega;
		// Coulomb friction with the Stribeck part: the largest value at zero speed
		const double f0 = sim_cfg.tau_coulomb + sim_cfg.tau_stribeck;
		double fw = sim_cfg.tau_coulomb;
		if ((sim_cfg.tau_stribeck != 0.0) && (sim_cfg.w_stribeck > 0.0)) {
			const double x = _s.omega / sim_cfg.w_stribeck;
			fw += sim_cfg.tau_stribeck * exp(-x * x);
		}
		if (fabs(_s.omega) < 1e-9) {
			// static friction
			if (fabs(tq) <= f0)
				tq = 0.0;
			else
				tq -= copysign(f0, tq);
		}
		else {
			tq -= copysign(fw, _s.omega);
		}
		double w_new = _s.omega + h * tq / sim_cfg.inertia;
		if (sim_plant_dbg_kq && sim_plant_dbg_ref && (nw == 2)) {
			const double te = sim_cfg.pole_pairs * _s.theta;
			const double iq = -_s.i[0] * sin(te - _s.w[0].phi) + _s.i[1] * cos(te - _s.w[0].phi);
			_ja_w.t += h;
			_ja_w.a += h * tq / sim_cfg.inertia;
			_ja_w.iq += h * iq;
			_ja_w.k += h * 0.5 * ((double)*sim_plant_dbg_kq + (double)*sim_plant_dbg_kqp);
			_ja_w.l += h * (double)*sim_plant_dbg_kl;
			if (sim_plant_dbg_im)
				_ja_w.im += h * (double)*sim_plant_dbg_im;
			if (_ja_w.t >= 1e-3) {
				const double T = _ja_w.t;
				const double m[5] = { _ja_w.a / T, _ja_w.iq / T, _ja_w.k / T, _ja_w.l / T, _ja_w.im / T };
				const double r2 = sim_plant_dbg_ref();
				if (_ja_w.n >= 2) {
					// a_ref over the last window and this window (rev/s^2), paired with the means of the two windows
					double d = r2 - 2.0 * _ja_w.r1 + _ja_w.r0;
					const double ar = d / 16384.0 / (T * T);
					_ja_acc.n += 1.0;
					_ja_acc.rr += ar * ar;
					_ja_acc.ra += ar * 0.5 * (m[0] + _ja_w.p[0]);
					_ja_acc.ri += ar * 0.5 * (m[1] + _ja_w.p[1]);
					_ja_acc.rk += ar * 0.5 * (m[2] + _ja_w.p[2]);
					_ja_acc.rl += ar * 0.5 * (m[3] + _ja_w.p[3]);
					_ja_acc.rm += ar * 0.5 * (m[4] + _ja_w.p[4]);
				}
				for (int j = 0; j < 5; ++j)
					_ja_w.p[j] = m[j];
				_ja_w.r0 = _ja_w.r1;
				_ja_w.r1 = r2;
				_ja_w.n += 1;
				_ja_w.t = _ja_w.a = _ja_w.iq = _ja_w.k = _ja_w.l = _ja_w.im = 0.0;
			}
		}
		// Coulomb friction stops the rotor, it does not reverse it
		if ((_s.omega != 0.0) && (w_new * _s.omega < 0.0) && (fabs(_s.torque - load) <= f0))
			w_new = 0.0;
		_s.omega = w_new;
		_s.theta += h * _s.omega;
	}
	else {
		_s.omega = 0.0;
	}
	if (nw == 2) {
		// time means of the true winding currents in the rotor frame (sim_plant_iq_stats)
		const double te = sim_cfg.pole_pairs * _s.theta;
		const double c = cos(te - _s.w[0].phi), sn = sin(te - _s.w[0].phi);
		_iq_acc.t += h;
		_iq_acc.id += h * (_s.i[0] * c + _s.i[1] * sn);
		_iq_acc.iq += h * (-_s.i[0] * sn + _s.i[1] * c);
		_iq_acc.w += h * _s.omega;
	}
	if (sim_cfg.th_c > 0.0) {
		// thermal model: energy of this step, update each 1 ms. R and psi_m change in steps (the step matrices are calculated again only then).
		double p = 0.0;
		for (int j = 0; j < nw; ++j)
			p += sim_cfg.r_winding * _s.i[j] * _s.i[j];
		_s.th_e += p * h;
		const double dt_th = (t1 - _s.th_t) / SIM_CLK_HZ;
		if (dt_th >= 1e-3) {
			_s.t_w += (_s.th_e - _s.t_w / sim_cfg.th_r * dt_th) / sim_cfg.th_c;
			_s.th_e = 0.0;
			_s.th_t = t1;
			sim_cfg.r_winding = _s.th_r0 * (1.0 + sim_cfg.th_alpha_r * _s.t_w);
			sim_cfg.psi_m = _s.th_psi0 * (1.0 - sim_cfg.th_alpha_psi * _s.t_w);
		}
	}
	_s.t = t1;
	return 1.0;
}

// max. change of the electrical angle in one step
#define MAX_STEP_RAD (0.02)

void sim_plant_iq_stats(double* t, double* id, double* iq, double* w) {
	*t = _iq_acc.t;
	*id = (_iq_acc.t > 0.0) ? _iq_acc.id / _iq_acc.t : 0.0;
	*iq = (_iq_acc.t > 0.0) ? _iq_acc.iq / _iq_acc.t : 0.0;
	*w = (_iq_acc.t > 0.0) ? _iq_acc.w / _iq_acc.t : 0.0;
	_iq_acc.t = _iq_acc.id = _iq_acc.iq = _iq_acc.w = 0.0;
}

void sim_plant_ja_stats(double* n, double* rr, double* ra, double* ri, double* rk, double* rl, double* rm) {
	*n = _ja_acc.n;
	*rm = _ja_acc.rm;
	*rr = _ja_acc.rr;
	*ra = _ja_acc.ra;
	*ri = _ja_acc.ri;
	*rk = _ja_acc.rk;
	*rl = _ja_acc.rl;
	memset(&_ja_acc, 0, sizeof(_ja_acc));
}

void sim_plant_advance(double t_end) {
	while (_s.t < t_end) {
		_input_events(_s.t);
		_gate_events(_s.t);
		if (sim_plant_step_hook)
			sim_plant_step_hook();
		double t_ev = fmin(_next_event(_s.t), t_end);
		double h = sim_cfg.h_max_clocks;
		double we = fabs(_s.omega) * sim_cfg.pole_pairs;
		if (we > 0.0)
			h = fmin(h, MAX_STEP_RAD / we * SIM_CLK_HZ);
		if (_s.t + h > t_ev)
			h = t_ev - _s.t;
		if (h <= 1e-9) {
			// an event at this time: the loop handles it
			if (_debug && (t_ev < _s.t - 1e-6))
				fprintf(stderr, "sim: event in the past: t %.3f, event %.3f\n", _s.t, t_ev);
			_s.t = fmax(_s.t, t_ev);
			continue;
		}
		double f = _step(h, true);
		sim_plant_steps += 1;
		if (_debug && ((sim_plant_steps % 5000000) == 0)) {
			fprintf(stderr, "sim: step %llu t %.4f h %.6f f %.6f t_ev %.4f\n", (unsigned long long)sim_plant_steps, _s.t, h, f, t_ev);
			for (int p = 0; p < SIM_TERMINALS; ++p) {
				const hb_t* b = &_s.hb[p];
				fprintf(stderr, "  %d in %d%d gates %d%d swing %d diode %d u %.4f i %.6f\n", p, b->in_h, b->in_l, b->hs, b->ls, b->swing, b->diode, _s.u[p], _s.i_term[p]);
			}
		}
		if (f < 1.0) {
			// the shorter step always runs (no second split)
			_step(fmax(h * f, SPLIT_MIN_CLOCKS), false);
			sim_plant_splits += 1;
		}
	}
	_input_events(_s.t);
	_gate_events(_s.t);
	if (sim_plant_step_hook)
		sim_plant_step_hook();
}

/**
 * PWM period: the input events of the 3 half bridges. Phase-correct PWM, period 2500 clocks: an output with compare value cc is high in [0, cc) and [2500 - cc, 2500).
 */
static void _add_channel(hb_t* hb, double t0, uint32_t cc, bool h) {
	bool level0 = (cc > 0);
	hb->ev[hb->n_ev++] = (input_event_t){t0, h, level0};
	if ((cc > 0) && (cc < PWM_CC_FULL)) {
		hb->ev[hb->n_ev++] = (input_event_t){t0 + cc, h, false};
		hb->ev[hb->n_ev++] = (input_event_t){t0 + PWM_PERIOD_CLOCKS - cc, h, true};
	}
}

static int _cmp_ev(const void* a, const void* b) {
	double d = ((const input_event_t*)a)->t - ((const input_event_t*)b)->t;
	return (d < 0) ? -1 : ((d > 0) ? 1 : 0);
}

void sim_plant_period(double t0, const uint32_t cc_a[SIM_TERMINALS], const uint32_t cc_b[SIM_TERMINALS]) {
	sim_plant_advance(t0);
	for (int p = 0; p < SIM_TERMINALS; ++p) {
		hb_t* hb = &_s.hb[p];
		// input events
		hb->n_ev = 0;
		hb->i_ev = 0;
		_add_channel(hb, t0, cc_a[p] & 0xffff, true);
		_add_channel(hb, t0, cc_b[p] & 0xffff, false);
		qsort(hb->ev, (size_t)hb->n_ev, sizeof(hb->ev[0]), _cmp_ev);
	}
	_input_events(t0);
	_gate_events(t0);
	if (sim_plant_step_hook)
		sim_plant_step_hook();
}

void sim_plant_set_driver(bool enabled) {
	_s.driver = enabled;
	for (int p = 0; p < SIM_TERMINALS; ++p) {
		hb_t* hb = &_s.hb[p];
		if (!enabled) {
			// DRV_EN low: all gates off at once
			hb->hs = hb->ls = false;
			hb->t_hs_on = hb->t_ls_on = hb->t_hs_off = hb->t_ls_off = -1.0;
			_off_start(hb, p, _s.t);
			hb->edge = EDGE_NONE;
			hb->edge_next = EDGE_NONE;
			hb->fl_on = false;
			hb->mv = false;
			_rec_add(hb, SIM_REC_OFF, _s.t, 0.0, 0.0);
			if (sim_plant_edge_hook)
				sim_plant_edge_hook(p, -1, _s.t, _s.t);
		}
		else {
			_gate_update(hb, _s.t);
		}
	}
}

/**
 * Current sense
 */
static double _edge_delay0_clk(void) {
	return _ns_to_clk(sim_cfg.t_bbm_ns + sim_cfg.t_on_ns + 0.5 * sim_cfg.t_slew_ns);
}

// amplifier error (A) and noise sigma (A) of channel p at the time t (simulator-design.md 4.3).
// Ideal: none. Table: E and sd of the measured table at the cc of the last commanded edge.
static void _amp_error_edge(int p, edge_t edge, double t_edge, double t, double* e_a, double* sigma_a);

static void _amp_error_mode(int p, double t, double* e_a, double* sigma_a);

// the error of the mode, plus the gain change with the terminal voltage (gain_hi, section 4.3.13): (k - 1) i, k = 1 + (gain_hi - 1) x, x = u / VBUS (0..1)
static void _amp_error(int p, double t, double* e_a, double* sigma_a) {
	_amp_error_mode(p, t, e_a, sigma_a);
	int m = (int)sim_cfg.sense_mode;
	if (((m == SIM_SENSE_TABLE) || (m == SIM_SENSE_RESPONSE)) && (sim_cfg.gain_hi[p] != 1.0) && (sim_cfg.vbus > 0.0)) {
		double x = fmin(1.0, fmax(0.0, _s.u_node[p] / sim_cfg.vbus));
		*e_a += (sim_cfg.gain_hi[p] - 1.0) * x * _s.i_term[p];
	}
}

static void _amp_error_mode(int p, double t, double* e_a, double* sigma_a) {
	*e_a = 0.0;
	*sigma_a = 0.0;
	if ((int)sim_cfg.sense_mode == SIM_SENSE_RESPONSE) {
		const hb_t* hb = &_s.hb[p];
		sim_amp_rec_t r[REC_N];
		int n = 0;
		for (int k = hb->rec_n - 1; k >= 0; --k)
			r[n++] = hb->rec[k];
		*e_a = sim_plant_amp_resp_error(p, r, n, t, sigma_a);
		return;
	}
	if ((int)sim_cfg.sense_mode != SIM_SENSE_TABLE)
		return;
	const hb_t* hb = &_s.hb[p];
	edge_t edge = hb->edge;
	double t_edge = hb->t_edge;
	if ((hb->edge_next != EDGE_NONE) && (t >= hb->t_edge_next)) {
		edge = hb->edge_next;
		t_edge = hb->t_edge_next;
	}
	// no commanded edge since the driver enable: the table has no cc
	if (edge == EDGE_NONE)
		return;
	_amp_error_edge(p, edge, t_edge, t, e_a, sigma_a);
}

double sim_plant_amp_error_at(int p, int type, double t_edge, double t, double* sigma_a) {
	double e = 0.0;
	double sigma = 0.0;
	if (((int)sim_cfg.sense_mode == SIM_SENSE_TABLE) && ((type == 1) || (type == 2)))
		_amp_error_edge(p, (type == 1) ? EDGE_RISE : EDGE_FALL, t_edge, t, &e, &sigma);
	if (sigma_a)
		*sigma_a = sigma;
	return e;
}

double sim_plant_adc_sigma_a(void) {
	// the quantization of a uniform 1 LSB step: sigma 1/sqrt(12) LSB
	double lsb = sqrt(sim_cfg.adc_noise_lsb * sim_cfg.adc_noise_lsb + 1.0 / 12.0);
	return lsb * ADC_LSB_V / (sim_cfg.gain * sim_cfg.r_shunt);
}

// interpolation between the table values at (cc_a, col_a) and (cc_b, col_b), at the fraction f
static void _amp_table_mix(double cc_a, int col_a, double cc_b, int col_b, double f, double* e_a, double* sd_a) {
	double ea, sa, eb, sb;
	_amp_table(cc_a, col_a, &ea, &sa);
	_amp_table(cc_b, col_b, &eb, &sb);
	*e_a = (1.0 - f) * ea + f * eb;
	*sd_a = (1.0 - f) * sa + f * sb;
}

static void _amp_error_edge(int p, edge_t edge, double t_edge, double t, double* e_a, double* sigma_a) {
	// The table value at cc is the error at the hold of a sample, in the steady state with all terminals at cc (simulator-design.md 4.3, 4.3.13).
	// The hold of sample 0 is hd = hold - hold_early after counter 0, the hold of sample 1 is hd after TOP. The H changes are at -cc (rise)
	// and +cc (fall) around counter 0, and at -(1250 - cc) (fall) and +(1250 - cc) (rise) around TOP. t_edge is the H change + d0 (the edge mid).
	// Thus for tau = t - t_edge after the last commanded edge:
	//   rise: sample 1 at cc = tau + 1250 - hd + d0 (if the rise mid is before the hold), sample 0 at cc = tau - hd + d0 (if the fall mid is after the hold)
	//   fall: sample 0 at cc = hd - d0 - tau (if the fall mid is before the hold), sample 1 at cc = 1250 + hd - d0 - tau (if the rise mid is after the hold)
	// With hold 0, only sample 0 has rises and only sample 1 has falls. With a hold delay, a time range has no table value
	// (390 counts: tau 316..682 clocks): there, linear between the 2 ends. Before the first and after the last range: the end value.
	const double lo = SIM_AMP_TABLE_LO;
	const double hi = SIM_AMP_TABLE_LO + SIM_AMP_TABLE_N - 1;
	const double hd = _amp_hold - _ns_to_clk(sim_cfg.hold_early_ns);
	const double d0 = _edge_delay0_clk();
	const double tau = t - t_edge;
	int c0 = 2 * p;
	int c1 = 2 * p + 1;
	// the first range in tau (col_a, cc from a0 to a1) and the second (col_b, cc from b0 to b1); cc(tau) = sa * tau + oa
	int col_a, col_b;
	double a0, a1, sa, oa, b0, b1, sb, ob;
	if (edge == EDGE_RISE) {
		col_a = c1; sa = 1.0; oa = PWM_CC_FULL - hd + d0; a0 = fmax(lo, oa); a1 = hi;
		col_b = c0; sb = 1.0; ob = d0 - hd; b0 = fmax(lo, hd - d0); b1 = hi;
	}
	else {
		col_a = c0; sa = -1.0; oa = hd - d0; a0 = fmin(hi, hd - d0); a1 = lo;
		col_b = c1; sb = -1.0; ob = PWM_CC_FULL + hd - d0; b0 = fmin(hi, PWM_CC_FULL - hd + d0); b1 = lo;
	}
	// a range is empty if it has no cc in lo..hi in its direction
	bool a_ok = (sa > 0.0) ? (a0 <= a1) : (a0 >= a1);
	double ca = sa * tau + oa;
	double cb = sb * tau + ob;
	double ta0 = (a0 - oa) / sa, ta1 = (a1 - oa) / sa;	// tau at the ends of the ranges
	double tb0 = (b0 - ob) / sb, tb1 = (b1 - ob) / sb;
	if (a_ok && (tau <= ta0))
		_amp_table(a0, col_a, e_a, sigma_a);
	else if (a_ok && (tau <= ta1))
		_amp_table(ca, col_a, e_a, sigma_a);
	else if (tau >= tb1)
		_amp_table(b1, col_b, e_a, sigma_a);
	else if (tau >= tb0)
		_amp_table(cb, col_b, e_a, sigma_a);
	else if (a_ok)
		_amp_table_mix(a1, col_a, b0, col_b, (tau - ta1) / (tb0 - ta1), e_a, sigma_a);
	else
		_amp_table(b0, col_b, e_a, sigma_a);
}

// response model (simulator-design.md 4.3.2, 4.3.3): e = d(state) + sum of g a h_dir(t - t_k) over the records (newest first).
// The state is the newest record at or before t: commanded rise d1, commanded fall 0, floating terminal d_float(lvl).
// d_float(x) = d1f x + float_lo + (float_hi - float_lo) x. The moves of a floating terminal use the floating columns (hrf, hff).
// Without the floating columns: d1 instead of d1f, and the driven columns.
// g is 1 for a commanded edge and float_tr_gain for a move of a floating terminal. A driver-off record ends the sum.
// A floating fall has the gate _fgate (a fgate row in the file).
// sigma: the table sd of the newest edge (commanded: at its cc, move: times a, without float_tr_gain), 0 for a level.
double sim_plant_amp_resp_error(int p, const sim_amp_rec_t* recs, int n, double t, double* sigma_a) {
	double e = 0.0;
	double sigma = 0.0;
	if (((int)sim_cfg.sense_mode == SIM_SENSE_RESPONSE) && _resp_ok && _amp_table_ok && (p >= 0) && (p < SIM_TERMINALS)) {
		double tau_min = _resp_tau[0];
		double tau_max = _resp_tau[_resp_n - 1];
		bool state = false;
		for (int k = 0; k < n; ++k) {
			const sim_amp_rec_t* r = &recs[k];
			double tau = t - r->t;
			if (tau < tau_min)
				continue;
			if (r->type == SIM_REC_OFF) {
				if (tau >= 0.0)
					break;
				continue;
			}
			bool cmd = (r->type == SIM_REC_RISE) || (r->type == SIM_REC_FALL);
			bool move = (r->type == SIM_REC_FLOAT_RISE) || (r->type == SIM_REC_FLOAT_FALL);
			bool rise = (r->type == SIM_REC_RISE) || (r->type == SIM_REC_FLOAT_RISE);
			double g = cmd ? 1.0 : sim_cfg.float_tr_gain * r->a;
			if (!state && (tau >= 0.0)) {
				state = true;
				if (cmd) {
					e += rise ? _resp_d1[p] : 0.0;
				}
				else {
					double x = fmin(fmax(r->lvl, 0.0), 1.0);
					double d1f = _resp_float ? _resp_d1f[p] : _resp_d1[p];
					e += d1f * x + 1e-3 * (sim_cfg.float_lo_ma[p] + (sim_cfg.float_hi_ma[p] - sim_cfg.float_lo_ma[p]) * x);
				}
				if (cmd || move) {
					double et, sd;
					_amp_error_edge(p, rise ? EDGE_RISE : EDGE_FALL, r->t, t, &et, &sd);
					// the noise does not use float_tr_gain: a floating terminal has the amplifier noise also without the edge responses (section 4.3.13)
					sigma = fabs(cmd ? 1.0 : r->a) * sd;
				}
			}
			if (tau > tau_max) {
				if (state)
					break;
				continue;
			}
			if (cmd || move) {
				double h = _resp_h_at(((move && _resp_float) ? 6 : 0) + 2 * p + (rise ? 0 : 1), tau);
				if (move && !rise && _resp_float)
					h *= _fgate(p, tau, r->th);
				e += g * h;
			}
		}
	}
	if (sigma_a)
		*sigma_a = sigma;
	return e;
}

// sense error along the rotor q axis (sense_q_w, sense_q_g) in the terminal current p: a q current e on the windings (unit vector u_j = -sin(theta_e - phi_j), torque direction)
static double _sense_q_err(int p) {
	const sim_plant_cfg_t* c = &sim_cfg;
	if (((c->sense_q_w == 0.0) && (c->sense_q_g == 0.0)) || (_s.nw < 2))
		return 0.0;
	double u[SIM_MAX_WINDINGS], uu = 0.0, iq = 0.0;
	const double te = c->pole_pairs * _s.theta;
	for (int j = 0; j < _s.nw; ++j) {
		u[j] = -sin(te - _s.w[j].phi);
		uu += u[j] * u[j];
		iq += _s.i[j] * u[j];
	}
	iq /= uu;
	const double e = c->sense_q_w * _s.omega + c->sense_q_g * _s.omega * iq;
	double it = 0.0;
	for (int j = 0; j < _s.nw; ++j) {
		if (_s.w[j].a == p)
			it += e * u[j];
		if (_s.w[j].b == p)
			it -= e * u[j];
	}
	return it;
}

double sim_plant_sense_v(int p) {
	const sim_plant_cfg_t* c = &sim_cfg;
	double t = _s.t + _ns_to_clk(c->hold_jitter_ns) * sim_randn();
	double e, sigma;
	_amp_error(p, t, &e, &sigma);
	double i = _s.i_term[p] + e + sigma * sim_randn() + _sense_q_err(p);
	double zero = c->zero_v + 1e-3 * c->zero_mv[p];
	return zero - c->gain * c->r_shunt * i;
}

uint16_t sim_adc_code(double v) {
	double code = v / ADC_LSB_V + sim_cfg.adc_noise_lsb * sim_randn();
	long k = lround(code);
	if (k < 0)
		k = 0;
	if (k > ADC_CODE_MAX)
		k = ADC_CODE_MAX;
	return (uint16_t)k;
}

void sim_plant_state(sim_plant_state_t* st) {
	memset(st, 0, sizeof(*st));
	st->t = _s.t;
	for (int p = 0; p < SIM_TERMINALS; ++p) {
		st->u[p] = _s.u_node[p];
		st->i[p] = _s.i_term[p];
		double sigma;
		_amp_error(p, _s.t, &st->e_a[p], &sigma);
		st->hs[p] = _s.hb[p].hs;
		st->ls[p] = _s.hb[p].ls;
	}
	for (int j = 0; j < _s.nw; ++j)
		st->i_winding[j] = _s.i[j];
	st->theta_m = _s.theta;
	st->omega_m = _s.omega;
	st->torque = _s.torque;
	st->t_w = _s.t_w;
}
