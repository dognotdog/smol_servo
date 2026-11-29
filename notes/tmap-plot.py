#!/usr/bin/env python3
# Torque map plot (id_tmap, dyn_tmap_dump, dyn_speed_dump). Usage: tmap-plot.py <log> <out.png> [title]
# Page 1: the turn-averaged torque per shaft angle bin for each speed, k_t i_q - J w dw/dtheta (the speed ripple part removed), with and without the detent model,
# and the harmonics per turn. Page 2: the first turn of each speed (trace, box means in time): torque from i_q, and the speed.
import re
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

log, out = sys.argv[1], sys.argv[2]
title = sys.argv[3] if len(sys.argv) > 3 else log
txt = open(log, errors="replace").read()

hd = re.search(r"tmap dump: (\d+) speeds, (\d+) bins of (\d+) counts, np (\d+), theta0 \S+ rev, k_t (\S+) N m/A, J (\S+) kg m\^2, det_h (\d+)", txt)
ns, nb, npp, kt, J, det_h = int(hd[1]), int(hd[2]), int(hd[4]), float(hd[5]), float(hd[6]), int(hd[7])
speeds = [float(m[1]) for m in re.finditer(r"tmap speed \d+ (\S+)", txt)][:ns]
# columns: loops, i_q, i_q without the detent model (A), w (rad/s): the speed from the angle change per loop if the log has it (no filter lag), else the filter speed
tq = np.zeros((ns, nb, 4))
raw_w = False
for m in re.finditer(r"motor dyn: tq (\d+) (\d+) (\d+) (-?\d+) (-?\d+) (-?\d+)(?: (-?\d+))?", txt):
    s, b = int(m[1]), int(m[2])
    raw_w = m[7] is not None
    tq[s, b] = [int(m[3]), int(m[4]) * 1e-5, int(m[5]) * 1e-5, int(m[7] if raw_w else m[6]) * 1e-3]
adv = re.search(r"advance (\S+) us", txt)
sub = f"angle: INL removed, current advance {float(adv[1]):.0f} us, w from the angle change" if adv else "angle: raw reading, w from the angle filter"

th = (np.arange(nb) + 0.5) / nb * 360.0
dth = 2 * np.pi / nb


def torque(s, col):
    # k_t i_q - J w dw/dtheta (N m), mean removed; bins without samples: nan
    n, iq, w = tq[s, :, 0], tq[s, :, col], tq[s, :, 3]
    ok = n > 0
    dw = (np.roll(w, -1) - np.roll(w, 1)) / (2 * dth)
    t = kt * iq - J * w * dw
    t[~ok] = np.nan
    return t - np.nanmean(t), kt * iq[ok].mean(), J * w * dw


fwd = [i for i, w in enumerate(speeds) if w > 0]
bwd = [i for i, w in enumerate(speeds) if w < 0]


def colors(k):
    return plt.cm.Blues(np.linspace(0.45, 0.95, max(k, 1)))


fig, ax = plt.subplots(3, 2, figsize=(13, 11), constrained_layout=True)
fig.suptitle(f"{title}: torque per shaft angle, mean of whole turns\n{sub}; k_t {kt:.4f} N m/A, J {J * 1e7:.1f} g cm², np {npp}")
for c, (idx, name) in enumerate([(fwd, "forward"), (bwd, "back")]):
    cl = colors(len(idx))
    for k, s in enumerate(idx):
        t, m, jt = torque(s, 1)
        tn, _, _ = torque(s, 2)
        lab = f"{speeds[s]:+.1f} rev/s (mean {m * 1e3:+.2f} mN m)"
        ax[0, c].plot(th, t * 1e3, color=cl[k], lw=1.5, label=lab)
        ax[1, c].plot(th, tn * 1e3, color=cl[k], lw=1.5, label=f"{speeds[s]:+.1f} rev/s")
    ax[0, c].set_title(f"{name}: k_t i_q - J w dw/dθ, mean removed")
    ax[1, c].set_title(f"{name}: the same, i_q without the detent model")
    for r in (0, 1):
        ax[r, c].set_xlabel("shaft angle (deg, raw encoder)")
        ax[r, c].set_ylabel("torque (mN m)")
        ax[r, c].set_xlim(0, 360)
        ax[r, c].set_xticks(np.arange(0, 361, 360 / npp) if npp <= 12 else np.arange(0, 361, 45))
        ax[r, c].grid(alpha=0.3)
        ax[r, c].legend(fontsize=7, loc="upper right")
    # harmonics per turn of the profile without the detent model
    hmax = min(4 * npp * 3 + 1, nb // 2)
    hh = np.arange(1, hmax)
    width = 0.8 / max(len(idx), 1)
    for k, s in enumerate(idx):
        tn, _, _ = torque(s, 2)
        tn = np.nan_to_num(tn)
        a = 2 * np.abs(np.fft.rfft(tn))[1:hmax] / nb
        ax[2, c].bar(hh + (k - len(idx) / 2 + 0.5) * width, a * 1e3, width=width, color=cl[k], label=f"{speeds[s]:+.1f} rev/s")
    for h in range(npp, hmax, npp):
        ax[2, c].axvline(h, color="0.6", lw=0.8, ls=":")
    ax[2, c].set_title(f"{name}: harmonics per turn, no detent model (dotted: k np)")
    ax[2, c].set_xlabel("harmonic per turn")
    ax[2, c].set_ylabel("amplitude (mN m)")
    ax[2, c].legend(fontsize=7)
    ax[2, c].grid(alpha=0.3, axis="y")
fig.savefig(out, dpi=110)

# page 2: first turn of each speed (instantaneous, box means in time)
segs = {}
for m in re.finditer(r"tseg (\d+) w (\S+) rev/s dec (\d+) k0 (\d+) n (\d+)", txt):
    segs[int(m[1])] = (float(m[2]), int(m[3]), int(m[5]))
sd = re.search(r"speed dump: \d+ segments, \d+ bins, loop (\d+) Hz", txt)
if sd is None:
    print(out, "(no dyn_speed_dump in the log: no page 2)")
    sys.exit(0)
loop = float(sd[1])
tr = {}
for m in re.finditer(r"motor dyn: tr (\d+) (\d+) ((?:-?\d+ ){14}\d+)", txt):
    s = int(m[1])
    tr.setdefault(s, []).append([int(x) for x in m[3].split()])
fig2, ax2 = plt.subplots(2, 2, figsize=(13, 8), constrained_layout=True)
fig2.suptitle(f"{title}: first turn of each speed (box means of 'dec' loops, no turn mean)")
for c, (idx, name) in enumerate([(fwd, "forward"), (bwd, "back")]):
    cl = colors(len(idx))
    for k, s in enumerate(idx):
        if s not in tr:
            continue
        r = np.array(tr[s], dtype=float)
        w0, dec, n = segs[s]
        t = np.arange(len(r)) * dec / loop
        frac = t * abs(w0)
        iq = r[:, 10] * 1e-4
        w = r[:, 13] * 1e-2
        dw = np.gradient(w, t)
        tor = kt * iq - J * dw
        ax2[0, c].plot(frac * 360, (tor - tor.mean()) * 1e3, color=cl[k], lw=1.2, label=f"{speeds[s]:+.1f} rev/s, box {dec / loop * 1e3:.2f} ms")
        ax2[1, c].plot(frac * 360, (w / (2 * np.pi) - w.mean() / (2 * np.pi)) / abs(w0) * 100, color=cl[k], lw=1.2, label=f"{speeds[s]:+.1f} rev/s")
    ax2[0, c].set_title(f"{name}: k_t i_q - J dw/dt, mean removed")
    ax2[0, c].set_ylabel("torque (mN m)")
    ax2[1, c].set_title(f"{name}: speed - mean speed")
    ax2[1, c].set_ylabel("% of the speed")
    for r_ in (0, 1):
        ax2[r_, c].set_xlabel("shaft angle from the start of the turn (deg, from the time)")
        ax2[r_, c].set_xlim(0, 360)
        ax2[r_, c].grid(alpha=0.3)
        ax2[r_, c].legend(fontsize=7, loc="upper right")
out2 = out.replace(".png", "-turn.png")
fig2.savefig(out2, dpi=110)
print(out, out2)
