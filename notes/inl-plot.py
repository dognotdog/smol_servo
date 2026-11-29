#!/usr/bin/env python3
# Encoder INL correction from the spin test ("encoder INL" log lines). Usage: inl-plot.py <out.png> <log>...
# The model is the sum of a_h sin(h phi + p_h) counts, h = 1, 2, 4 per turn, phi = raw shaft angle. The firmware removes it from the reading.
# Top: the INL curve of each spin (thin) and of the torque map run (thick). Bottom: the amplitude of each harmonic for each spin.
import re
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

out, logs = sys.argv[1], sys.argv[2:]
pat = re.compile(r"encoder INL 1/turn (\S+) counts at (\S+) deg, 2/turn (\S+) counts at (\S+) deg, 4/turn (\S+) counts at (\S+) deg .*3/turn \(not used\) (\S+) counts")
rej = re.compile(r"INL 4/turn \((\S+) counts\) not used")
runs = {1: [], 2: []}
for f in sorted(logs):
    b = 1 if "board1" in f else 2
    txt = open(f, errors="replace").read()
    r4 = [float(m[1]) for m in rej.finditer(txt)]
    for k, m in enumerate(pat.finditer(txt)):
        v = [float(x) for x in m.groups()]
        runs[b].append(dict(name=f.replace(".log", ""), k=k, a=v[0:6:2], p=v[1:6:2], a3=v[6], a4rej=r4[k] if k < len(r4) else np.nan))
phi = np.linspace(0, 2 * np.pi, 721)
H = (1, 2, 4)


def curve(r):
    return sum(a * np.sin(h * phi + np.radians(p)) for h, a, p in zip(H, r["a"], r["p"]))


hl = {1: "board1-tmap-2026-11-25", 2: "board2-tmap2-2026-11-25"}
info = {1: "17HS16, np 50: 1 count = 0.022 deg shaft = 1.10 deg el.", 2: "42BLF01, np 4: 1 count = 0.022 deg shaft = 0.088 deg el."}
boards = [b for b in (1, 2) if runs[b]]
fig, ax = plt.subplots(2, len(boards), figsize=(6.5 * len(boards), 8.5), constrained_layout=True, squeeze=False)
fig.suptitle("Encoder INL correction from the spin test\n(sum of a sin(h phi + p), h = 1, 2, 4 per turn)")
for c, b in enumerate(boards):
    rs = runs[b]
    a0 = ax[0, c]
    for r in rs:
        a0.plot(np.degrees(phi), curve(r), color="0.75", lw=0.8)
    sel = [r for r in rs if r["name"] == hl[b]]
    r = sel[-1] if sel else rs[-1]
    a0.plot(np.degrees(phi), curve(r), color="#1f5fbf", lw=2.2, label=f"{r['name']} (spin {r['k'] + 1}{', used in the torque map' if sel else ', last spin'})")
    a0.plot([], [], color="0.75", lw=0.8, label=f"all other spins ({len(rs) - 1})")
    a0.axhline(0, color="0.4", lw=0.6)
    a0.set_xlim(0, 360)
    a0.set_xticks(np.arange(0, 361, 45))
    a0.set_xlabel("raw shaft angle (deg)")
    a0.set_ylabel("INL (counts of 16384)")
    a0.set_title(f"board {b}: {info[b]}")
    a0.grid(alpha=0.3)
    a0.legend(fontsize=8, loc="upper right")
    a1 = ax[1, c]
    x = np.arange(len(rs))
    series = [("1/turn", [r["a"][0] for r in rs], "#1f5fbf", "o"), ("2/turn", [r["a"][1] for r in rs], "#d9822b", "s")]
    if b == 1:
        series.append(("4/turn", [r["a"][2] for r in rs], "#3a9d5d", "^"))
    else:
        series.append(("4/turn, not used (= 1/el.)", [r["a4rej"] for r in rs], "#3a9d5d", "^"))
    series.append(("3/turn, not used", [r["a3"] for r in rs], "#8a5fbf", "v"))
    for lab, y, col, mk in series:
        a1.plot(x, y, mk, color=col, ms=6, label=f"{lab}: mean {np.nanmean(y):.1f}, sd {np.nanstd(y):.1f}")
    a1.set_xticks(x)
    a1.set_xticklabels([f"{r['name'].replace(f'board{b}-', '').replace('-2026-11-2', ' 2')}{f' #{r["k"] + 1}' if r['k'] else ''}" for r in rs], rotation=70, fontsize=6.5)
    a1.set_ylabel("amplitude (counts)")
    a1.set_title(f"board {b}: harmonic amplitude of each spin")
    a1.set_ylim(bottom=0)
    a1.grid(alpha=0.3, axis="y")
    a1.set_ylim(0, 19 if b == 1 else 40)
    a1.legend(fontsize=8, loc="center" if b == 1 else "upper left", bbox_to_anchor=(0.5, 0.66) if b == 1 else None, ncol=2)
fig.savefig(out, dpi=110)
for b in boards:
    for h in range(2):
        p = np.array([r["p"][h] for r in runs[b]])
        print(f"board {b} {H[h]}/turn phase: mean {np.degrees(np.angle(np.exp(1j * np.radians(p)).mean())):.1f} deg, spread (circ. sd) {np.degrees(np.sqrt(-2 * np.log(abs(np.exp(1j * np.radians(p)).mean())))):.1f} deg")
print(out)
