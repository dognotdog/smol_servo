#!/usr/bin/env python3
"""
Fit the response model of the current sense amplifier to the measured table (data/amp_cal16.csv).
See notes/simulator-design.md, section 4.3.2.

Model for each channel (A, B, C):
    e(t) = d(x) + sum over the past edges k of a_k * h_dir(t - t_k)
- x: the terminal voltage / VBUS. d(0) = d0 = 0 (ZERO_CAL), d(1) = d1.
- t_k: the mid time of the edge (commanded edge: H change + t_bbm + t_on + t_slew / 2). a_k: amplitude (1 for a full edge).
- h_rise, h_fall: the edge responses (A against the time since the edge), 0 for t < 0 and after TAU_MAX.

Data: in id_cal, the 3 half bridges switch at the same cc (steady state). Each table value is d of the state at the hold
plus the sum of the responses of all edges before the hold. The fit is a least squares on piecewise-linear knots of h,
with a roughness penalty that increases with the time (fast changes only near the edge), a decay to 0 at TAU_MAX,
and a soft prior for d1 (the static high level at D = 1, amplifier-recovery.md 3.2).

Floating terminal (4.3.3): the same fit on data/amp_float_cal.csv (one terminal floating, the others switch), per channel the
rows with that terminal off. Output: d1f and the columns hrfX, hffX.
Gate of the floating fall (4.3.4, FGATE): the scope shows the dip after a floating fall only after a long high time th.
The fall response is h_ff(tau) G(tau, th), G = 1 - w(tau) (1 - s(th)) (see _fgate in sim_plant.c). The fit uses G in the design,
thus h_ff is the response at s = 1 (th = tref). In id_cal, th = 2 cc (the time from the rise mid to the fall mid).

Hold delay (4.3.13): a "hold,<count>" line in the table (SMOL_SERVO_ADC_HOLD_DELAY_COUNT of the measurement) moves the holds
to <count> clocks after counter 0 and TOP. Without the line, the hold is at counter 0 and TOP (the table of 2026-11-16).

Output: data/amp_resp.csv. Usage: fit_amp_response.py [table.csv] [out.csv] [--float float.csv | --float none] [--plot file.png]
"""
import os
import sys
import numpy as np

T = 2500.0						# PWM period, clocks
CLK_NS = 1e9 / 150e6
DELAY0 = (168.0 + 100.0 + 0.5 * 20.0) / CLK_NS		# H change to the mid of the edge (sim defaults), clocks
HOLD_EARLY = 50.0 / CLK_NS		# the ADC hold is this much before counter 0 and TOP
HOLD = 0.0						# hold delay of the table (the "hold" line), clocks after counter 0 and TOP
TAU_MAX = 7500.0				# length of h (3 PWM periods, 50 us)
TAU_MIN = -48.0				# h starts at the H change (DELAY0 before the mid)
D1_STATIC = [760.0, 1350.0, 1400.0]		# mA, static high at D = 1 (no edges), A B C
D1_PRIOR_SD = float(os.environ.get("D1_PRIOR_SD", "1e6"))	# mA: d1 is the static level (the table alone cannot separate d1 and long tails)
LAM_ROUGH = float(os.environ.get("LAM_ROUGH", "0.01"))				# roughness weight (see _rough)
ROUGH_TAU = float(os.environ.get("ROUGH_TAU", "300.0"))	# clocks: the roughness weight is (tau / ROUGH_TAU)^2
LAM_DECAY = float(os.environ.get("LAM_DECAY", "0.05"))				# weight of h -> 0 after 2 periods
# gate of the floating fall, per channel: t0, ts, tref, w0, w1, w2, w3 (us). Channel A from the scope (simulator-design.md 4.3.4):
# no dip at th 4.0 and 8.3 us, -12.7 A at 12.0 us, -16.9 A at 14.7 us (s = 1.33), the dip at 1.2-3.4 us after the fall.
# B and C: not measured, no gate.
FGATE = {0: (8.5, 3.7, 12.0, 0.9, 1.3, 3.0, 3.6)}


def fgate(g, tau, th):
	"""G(tau, th) of the gate g (tau, th: clocks), as _fgate in sim_plant.c"""
	t = tau * CLK_NS / 1000.0
	if g is None or not (g[3] < t < g[6]):
		return 1.0
	w = (t - g[3]) / (g[4] - g[3]) if t < g[4] else 1.0 if t <= g[5] else (g[6] - t) / (g[6] - g[5])
	thu = th * CLK_NS / 1000.0
	s = (1 - np.exp(-(thu - g[0]) / g[1])) / (1 - np.exp(-(g[2] - g[0]) / g[1])) if thu > g[0] else 0.0
	return 1.0 - w * (1.0 - s)


def knots():
	# a knot pair at 0: h can jump at the mid of the edge, where d jumps
	k = list(np.arange(TAU_MIN, 0, 2)) + [-0.01] + list(np.arange(0, 400, 2)) + list(np.arange(400, 1500, 5)) + list(np.arange(1500, 3000, 25)) + list(np.arange(3000, TAU_MAX + 1, 100))
	return np.array(k, dtype=float)


def interp_row(kn, tau):
	"""weights of the knots for h(tau), piecewise linear"""
	w = np.zeros(len(kn))
	if tau < kn[0] or tau > kn[-1]:
		return w
	j = np.searchsorted(kn, tau, side="right") - 1
	j = min(j, len(kn) - 2)
	f = (tau - kn[j]) / (kn[j + 1] - kn[j])
	w[j] = 1 - f
	w[j + 1] = f
	return w


def edges_before(th, cc):
	"""(direction, tau) of all edges before the hold time th, newest first. direction 0 rise, 1 fall."""
	out = []
	for n in range(-6, 2):
		r = -cc + DELAY0 + n * T
		f = cc + DELAY0 + n * T
		for d, tm in ((0, r), (1, f)):
			tau = th - tm
			if TAU_MIN <= tau <= TAU_MAX:
				out.append((tau, d))
	out.sort()
	return [(d, tau) for tau, d in out]


def state_high(th, cc):
	"""the terminal is high at th: the newest edge with its mid before th is a rise"""
	e = [(tau, d) for d, tau in edges_before(th, cc) if tau >= 0]
	return bool(e) and min(e)[1] == 0


def design(cc_list, kn, gate=None):
	"""rows for sample 0 and sample 1 of each cc. Columns: d1, h_rise knots, h_fall knots. gate: FGATE of a floating fit."""
	nk = len(kn)
	rows = []
	for s in (0, 1):
		th = HOLD - HOLD_EARLY + (0.0 if s == 0 else 0.5 * T)
		for cc in cc_list:
			e = edges_before(th, cc)
			row = np.zeros(1 + 2 * nk)
			if state_high(th, cc):
				row[0] = 1.0			# the newest edge is a rise: the terminal is high
			for d, tau in e:
				wt = fgate(gate, tau, 2.0 * cc) if d == 1 else 1.0
				row[1 + d * nk:1 + (d + 1) * nk] += wt * interp_row(kn, tau)
			rows.append(row)
	return np.array(rows)


def _rough(kn):
	"""second difference of the slope (per clock), weight increases with tau"""
	nk = len(kn)
	R = []
	for j in range(1, nk - 1):
		d0 = kn[j] - kn[j - 1]
		d1 = kn[j + 1] - kn[j]
		r = np.zeros(nk)
		r[j - 1] = 1 / d0
		r[j] = -1 / d0 - 1 / d1
		r[j + 1] = 1 / d1
		wt = LAM_ROUGH * (max(kn[j], 0.0) / ROUGH_TAU) ** 2 * np.sqrt(0.5 * (d0 + d1))
		R.append(wt * r * 100.0)
	return np.array(R)


def fit_channel(cc, E0, E1, S0, S1, ch, kn, gate=None):
	nk = len(kn)
	A = design(cc, kn, gate)
	y = np.concatenate([E0, E1])
	sd = np.concatenate([S0, S1])
	w = 1.0 / np.sqrt((sd / np.sqrt(194.0)) ** 2 + 10.0 ** 2 + (0.05 * sd) ** 2)
	Aw = A * w[:, None]
	yw = y * w
	R = _rough(kn)
	Z = np.zeros((R.shape[0], 1 + 2 * nk))
	regs = []
	for d in (0, 1):
		Rr = Z.copy()
		Rr[:, 1 + d * nk:1 + (d + 1) * nk] = R
		regs.append(Rr)
		# decay: h -> 0 after 2 periods, stronger near TAU_MAX
		Dd = []
		for j, t in enumerate(kn):
			if t >= 2 * T:
				r = np.zeros(1 + 2 * nk)
				r[1 + d * nk + j] = LAM_DECAY * (1 + 4 * (t - 2 * T) / (TAU_MAX - 2 * T))
				Dd.append(r)
		regs.append(np.array(Dd))
	prior = np.zeros((1, 1 + 2 * nk))
	prior[0, 0] = 1.0 / D1_PRIOR_SD
	M = np.vstack([Aw] + regs + [prior])
	b = np.concatenate([yw] + [np.zeros(r.shape[0]) for r in regs] + [[D1_STATIC[ch] / D1_PRIOR_SD]])
	x, *_ = np.linalg.lstsq(M, b, rcond=None)
	res = A @ x - y
	return x[0], x[1:1 + nk], x[1 + nk:], res


def _float_data(path):
	"""board sweeps with one terminal floating (id_cal ... <off>): per channel the rows of off == channel.
	Same frame as the table: sample 0 relative to ZERO_CAL, sample 1 relative to the baseline of that run."""
	base = {}
	for line in open(path):
		if line.startswith("# off"):
			p = line.split()
			o = int(p[2])
			st = [float(v) for v in p[5:11]]
			en = [float(v) for v in p[12:18]]
			base[o] = [0.5 * (a + b) for a, b in zip(st, en)]
	d = np.genfromtxt(path, delimiter=",", comments="#", skip_header=0, names=None)
	d = d[~np.isnan(d[:, 0])]
	out = []
	for ch in range(3):
		a = d[d[:, 0] == ch]
		out.append((a[:, 1], a[:, 2 + 2 * ch], a[:, 3 + 2 * ch] - base[ch][2 * ch + 1], a[:, 8 + 2 * ch], a[:, 9 + 2 * ch]))
	return out


def _report(name, cc, d1, res):
	n = len(cc)
	r0, r1 = res[:n], res[n:]
	inner = (cc >= 150) & (cc <= 1050)
	print("%s: d1 %.0f mA, residual rms sample 0 %.1f mA, sample 1 %.1f mA (cc 150..1050: %.1f / %.1f mA), max %.0f mA"
		% (name, d1, np.sqrt(np.mean(r0 ** 2)), np.sqrt(np.mean(r1 ** 2)),
		np.sqrt(np.mean(r0[inner] ** 2)), np.sqrt(np.mean(r1[inner] ** 2)), np.max(np.abs(res))))


def main():
	args = [a for a in sys.argv[1:] if not a.startswith("--")]
	fl_path = "data/amp_float_cal.csv"
	if "--float" in sys.argv:
		fl_path = sys.argv[sys.argv.index("--float") + 1]
		if fl_path in args:
			args.remove(fl_path)
	plot = None
	if "--plot" in sys.argv:
		plot = sys.argv[sys.argv.index("--plot") + 1]
		if plot in args:
			args.remove(plot)
	src = args[0] if len(args) > 0 else "data/amp_cal16.csv"
	dst = args[1] if len(args) > 1 else "data/amp_resp.csv"
	global HOLD
	for line in open(src):
		if line.startswith("hold,"):
			HOLD = float(line.split(",")[1])
	data = np.loadtxt(src, delimiter=",", comments=("#", "hold", "cc"))
	if fl_path == "none":
		fl_path = None
	cc = data[:, 0]
	E = data[:, 1:7]
	S = data[:, 7:13]
	kn = knots()
	out = []
	names = "ABC"
	for ch in range(3):
		d1, hr, hf, res = fit_channel(cc, E[:, 2 * ch], E[:, 2 * ch + 1], S[:, 2 * ch], S[:, 2 * ch + 1], ch, kn)
		_report(names[ch], cc, d1, res)
		out.append((d1, hr, hf, res))
	# floating terminal (simulator-design.md 4.3.3): the same model, fit to the sweeps with that terminal floating
	fout = []
	if fl_path and os.path.exists(fl_path):
		for ch, (fcc, e0, e1, s0, s1) in enumerate(_float_data(fl_path)):
			d1, hr, hf, res = fit_channel(fcc, e0, e1, s0, s1, ch, kn, FGATE.get(ch))
			_report(names[ch] + " floating", fcc, d1, res)
			fout.append((d1, hr, hf, res))
	with open(dst, "w") as f:
		f.write("# response model of the sense amplifier, fit_amp_response.py from %s%s (simulator-design.md 4.3.2, 4.3.3)\n"
			% (src, (" and " + fl_path) if fout else ""))
		f.write("# e = d(x) + sum a_k h_dir(t - t_k). d0 = 0, d1 below. tau: clocks (150 MHz) after the mid of the edge. h: mA.\n")
		f.write("# d1f, hrf, hff: a floating terminal (its moves follow the driven terminals)\n")
		f.write("# fit: delay0 %.2f clk, hold_early %.2f clk, hold %.0f clk, tau_max %.0f clk\n" % (DELAY0, HOLD_EARLY, HOLD, TAU_MAX))
		f.write("d1,%s\n" % ",".join("%.1f" % o[0] for o in out))
		if fout:
			f.write("d1f,%s\n" % ",".join("%.1f" % o[0] for o in fout))
			f.write("# fgate: channel, t0, ts, tref, w0, w1, w2, w3 (us): gate of the floating fall response (simulator-design.md 4.3.4)\n")
			for ch, g in sorted(FGATE.items()):
				f.write("fgate,%d,%s\n" % (ch, ",".join("%g" % v for v in g)))
		f.write("tau,hrA,hfA,hrB,hfB,hrC,hfC%s\n" % (",hrfA,hffA,hrfB,hffB,hrfC,hffC" if fout else ""))
		for j, t in enumerate(kn):
			row = ",".join("%.1f,%.1f" % (o[1][j], o[2][j]) for o in out + fout)
			f.write("%.2f,%s\n" % (t, row))
	print("wrote", dst)
	if plot:
		import matplotlib
		matplotlib.use("Agg")
		import matplotlib.pyplot as plt
		fig, ax = plt.subplots(3, 2, figsize=(14, 10))
		for ch in range(3):
			d1, hr, hf, res = out[ch]
			n = len(cc)
			a = ax[ch][0]
			a.plot(kn * CLK_NS / 1000, hr, label="h_rise")
			a.plot(kn * CLK_NS / 1000, hf, label="h_fall")
			a.set_title("%s: h (d1 %.0f mA)" % (names[ch], d1))
			a.set_xlabel("us after the edge")
			a.set_ylabel("mA")
			a.grid(True)
			a.legend()
			a = ax[ch][1]
			a.plot(cc, E[:, 2 * ch], "b", lw=0.8, label="E0 table")
			a.plot(cc, E[:, 2 * ch] + res[:n], "c--", lw=0.8, label="E0 model")
			a.plot(cc, E[:, 2 * ch + 1], "r", lw=0.8, label="E1 table")
			a.plot(cc, E[:, 2 * ch + 1] + res[n:], "m--", lw=0.8, label="E1 model")
			a.set_title("%s: table and model" % names[ch])
			a.set_xlabel("cc")
			a.grid(True)
			a.legend()
		fig.tight_layout()
		fig.savefig(plot, dpi=90)
		print("wrote", plot)


if __name__ == "__main__":
	main()
