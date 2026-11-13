#!/usr/bin/env python3
"""
Export the measured amplifier error per cc (id_cal, notes/scope/cal16.npz) to the CSV of the simulator.
Columns: cc, E of A0 A1 B0 B1 C0 C1 (mA), sd of the same (mA, one loop). See notes/amplifier-recovery.md, sections 4 and 5.
Usage: export_amp_table.py [npz] [csv]
"""
import sys
import numpy as np

src = sys.argv[1] if len(sys.argv) > 1 else "../../notes/scope/cal16.npz"
dst = sys.argv[2] if len(sys.argv) > 2 else "data/amp_cal16.csv"
d = np.load(src)
cc, Y, S = d["cc"], d["Y"], d["Sd"]
assert cc[0] == 25 and len(cc) == 1201, "the simulator needs cc 25..1225"
with open(dst, "w") as f:
    f.write("# from %s: E (mean of the up and down sweep), sd (one loop), mA. Sample 0 relative to ZERO_CAL, sample 1 relative to the baseline.\n" % src)
    f.write("cc,eA0,eA1,eB0,eB1,eC0,eC1,sA0,sA1,sB0,sB1,sC0,sC1\n")
    for i in range(len(cc)):
        f.write("%d," % cc[i] + ",".join("%.1f" % v for v in Y[i]) + "," + ",".join("%.1f" % v for v in S[i]) + "\n")
print("wrote", dst)
