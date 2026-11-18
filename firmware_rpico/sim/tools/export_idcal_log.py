#!/usr/bin/env python3
"""
Export a board id_cal console log (lines "motor id: cal cc <cc> up <6> dn <6> sd <6> mA") to the amplifier table CSV of the
simulator (the same columns as export_amp_table.py, plus a "hold" line). See notes/simulator-design.md, section 4.3.13.

- E: the mean of the up and the down sweep, minus the mean of the 2 baselines of that sample (bridge on, duty 0).
  The up and the down value of a cc have the same mean time, thus the mean baseline removes a linear drift.
  Both samples are relative to the baseline (the table of export_amp_table.py has sample 0 relative to ZERO_CAL).
- sd: one loop, as printed.
- Missing cc lines (the host can lose console lines): optional fill from a cal_show printout of the same run
  (knots, linear between the knots; sample 0 minus the mean baseline; sd of the interval). The CSV comment gives the filled ranges.
- hold: SMOL_SERVO_ADC_HOLD_DELAY_COUNT of the firmware that measured the table (the sim needs it for the time from the edge).

Usage: export_idcal_log.py log.txt out.csv --hold 390 [--fill cal_show.txt] [--note "text"]
"""
import re
import sys

CC_LO, CC_HI = 25, 1225


def _opt(name, default=None):
	if name in sys.argv:
		i = sys.argv.index(name)
		v = sys.argv[i + 1]
		del sys.argv[i:i + 2]
		return v
	return default


def main():
	hold = _opt("--hold")
	fill = _opt("--fill")
	note = _opt("--note", "")
	if hold is None or len(sys.argv) != 3:
		sys.exit(__doc__)
	src, dst = sys.argv[1], sys.argv[2]
	base = {}
	rows = {}
	head = ""
	for line in open(src):
		m = re.search(r"cal base (start|end) ((?:-?[\d.]+ ){5}-?[\d.]+) mA", line)
		if m:
			base[m.group(1)] = [float(v) for v in m.group(2).split()]
		m = re.search(r"isense cal: table .*", line)
		if m:
			head = m.group(0)
		m = re.search(r"cal cc (\d+) up (.*) dn (.*) sd (.*) mA", line)
		if m:
			up, dn, sd = ([float(v) for v in m.group(k).split()] for k in (2, 3, 4))
			rows[int(m.group(1))] = (up, dn, sd)
	assert "start" in base and "end" in base, "no baseline lines"
	b = [0.5 * (s + e) for s, e in zip(base["start"], base["end"])]
	out = {}
	for cc, (up, dn, sd) in rows.items():
		out[cc] = ([0.5 * (u + d) - bb for u, d, bb in zip(up, dn, b)], sd)
	missing = [cc for cc in range(CC_LO, CC_HI + 1) if cc not in out]
	filled = []
	if missing:
		assert fill, "%d cc lines missing, use --fill" % len(missing)
		kn = []
		for line in open(fill):
			m = re.search(r"cc\s+(\d+) E\s+(.*?)(?: err\s+(.*) sd\s+(.*))?$", line.strip())
			if m and "isense cal: cc" in line:
				e = [float(v) for v in m.group(2).split()]
				s = [float(v) for v in m.group(4).split()] if m.group(4) else None
				kn.append((int(m.group(1)), e, s))
		for cc in missing:
			j = max(i for i in range(len(kn)) if kn[i][0] <= cc)
			j = min(j, len(kn) - 2)
			c0, e0, s0 = kn[j]
			c1, e1, _ = kn[j + 1]
			f = (cc - c0) / (c1 - c0)
			e = [(1 - f) * a + f * bb for a, bb in zip(e0, e1)]
			# the knot table has sample 0 relative to ZERO_CAL and sample 1 relative to the baseline
			e = [v - (b[k] if k % 2 == 0 else 0.0) for k, v in enumerate(e)]
			out[cc] = (e, s0)
		# ranges for the comment
		r0 = missing[0]
		for a, c in zip(missing, missing[1:] + [None]):
			if c != a + 1:
				filled.append((r0, a))
				r0 = c
	with open(dst, "w") as f:
		f.write("# from %s%s: E (mean of the up and down sweep minus the mean baseline of the sample), sd (one loop), mA. Both samples relative to the baseline.\n"
			% (src.split("/")[-1], (" (%s)" % head) if head else ""))
		f.write("# baseline (mean of start and end, relative to ZERO_CAL) A0 A1 B0 B1 C0 C1: %s mA\n" % " ".join("%.1f" % v for v in b))
		if filled:
			f.write("# cc %s: not in the log, linear between the knots of %s\n" % (", ".join("%d..%d" % r for r in filled), fill.split("/")[-1]))
		if note:
			f.write("# %s\n" % note)
		f.write("# hold: SMOL_SERVO_ADC_HOLD_DELAY_COUNT of the measurement (sample 0 hold after counter 0, sample 1 after TOP)\n")
		f.write("hold,%d\n" % int(hold))
		f.write("cc,eA0,eA1,eB0,eB1,eC0,eC1,sA0,sA1,sB0,sB1,sC0,sC1\n")
		for cc in range(CC_LO, CC_HI + 1):
			e, s = out[cc]
			f.write("%d," % cc + ",".join("%.1f" % v for v in e) + "," + ",".join("%.1f" % v for v in s) + "\n")
	print("wrote %s: %d cc from the log, %d filled" % (dst, len(rows), len(missing)))


if __name__ == "__main__":
	main()
