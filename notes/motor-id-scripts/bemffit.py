"""Output-error fit of the square-wave dump (id_sq_dump) with back-EMF from the encoder angle.
usage: bemffit.py dump.npy H pair n1 n2 vbus angle_shift_loops [samples 4c|4|4f|1]

Current model (segment time, dt = 1 loop):
  L (i[s+1]-i[s])/dt = u(s) - Rx(s) i[s] - psi (cos(th[s+1]-thw) - cos(th[s]-thw))/dt
  u(s) = V_lv - V_e in drive parts (Rx = R + R_dt), 0 in freewheel parts (Rx = R).
  The part of segment s is (s - 2) // H (output delay 2 loops). The periodic steady state is exact.

samples 1: y[s] = (X1 - Y1) / 2 = i[s] + offset(state). Both sample-1 channels have the same gain (the old fit).
samples 4c (default): each of X0, X1, Y0, Y1 is a channel, and the gain of a terminal is the same in all states and samples
  (project assumption: the high-state and the low-state gains are equal and constant). Free: dg only.
samples 4: each of X0, X1, Y0, Y1 is a channel:
  y_c[s] = sign_c * g_c(state) * i(t_c) + off_c(state)
  sign +1 for X, -1 for Y. Sample 1 is 1/6 loop after sample 0 (half a PWM period): i(t) is interpolated.
  Gain of terminal T in the low state: g_X = 1 + dg, g_Y = 1 - dg (the mean low-state gain is the current unit).
  In the drive, sample 0 is in the high state: g = g_T * h_T. In the freewheel, both samples are in the low state.
  Offsets: one for each channel and state (8), solved linearly.
samples 4f: as 4, and the freewheel gain of terminal T is g_T * f_T (static low at cc 0, outside the id_cal table range 25..1225).
  The current is continuous at each part change, thus f_T is found."""
import numpy as np, sys
f, H, pair, n1, n2, vbus, shift = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]), int(sys.argv[4]), int(sys.argv[5]), float(sys.argv[6]), float(sys.argv[7])
mode = sys.argv[8] if len(sys.argv) > 8 else "4c"
nsamp = 1 if mode == "1" else 4
free_gain = (mode == "4f")
const_gain = (mode == "4c")
d = np.load(f); dt = 50e-6; P = 4 * H
X = [1, 3, 5][pair]; Y = [3, 5, 1][pair]
names = "ABC"
xn, yn = names[(X - 1) // 2], names[(Y - 1) // 2]
cnt = d[:, 7]; s_idx = np.arange(P)
# angle at the true time of segment s: the reading of segment s + shift (periodic, linear interpolation)
th = np.interp((s_idx + shift) % P, np.arange(P + 1), np.concatenate([cnt, [cnt[0]]])) * 2 * np.pi * 50 / 16384
part = ((s_idx - 2) % P) // H; drive = (part % 2 == 0); lv = part // 2
V = np.array([2 * n1 / 1250 * vbus, 2 * n2 / 1250 * vbus])
kpart = (s_idx - 2) % H; use = kpart >= 3
FRAC1 = 1.0 / 6.0
# channels: (column, sign, terminal 0 = X / 1 = Y, sample j)
chans = [(X, 1.0, 0, 0), (X + 1, 1.0, 0, 1), (Y, -1.0, 1, 0), (Y + 1, -1.0, 1, 1)]
ych = [d[:, c] / 1e3 for c, _, _, _ in chans]
y1 = (d[:, X + 1] - d[:, Y + 1]) / 2 / 1e3

def sim(p):
    R, Rdt, L, Ve, psi, thw = p[:6]
    c = np.cos(th - thw); dc = np.roll(c, -1) - c
    Rx = np.where(drive, R + Rdt, R); u = np.where(drive, V[lv] - Ve, 0.0)
    a = 1 - Rx * dt / L
    b = (u * dt - psi * dc) / L
    A = np.prod(a); i = 0.0
    for s in range(P): i = a[s] * i + b[s]
    i0 = i / (1 - A); out = np.empty(P); i = i0
    for s in range(P): out[s] = i; i = a[s] * i + b[s]
    return out

def gains(p):
    dg, hx, hy = p[6], p[7], p[8]
    g_lo = [1 + dg, 1 - dg]; h = [hx, hy]
    fr = [p[9], p[10]] if free_gain else [1.0, 1.0]
    return g_lo, h, fr

def resid(p, detail=False):
    m = sim(p)
    if nsamp == 1:
        A = np.column_stack([drive * 1.0, (~drive) * 1.0])[use]
        r = (y1 - m)[use]; c, _, _, _ = np.linalg.lstsq(A, r, rcond=None)
        return (r - A @ c, None) if detail else r - A @ c
    g_lo, h, fr = gains(p)
    mn = np.roll(m, -1)
    out = []; offs = []
    for (col, sg, t, j), y in zip(chans, ych):
        mi = m + (FRAC1 * (mn - m) if j == 1 else 0.0)
        g = np.where(drive, np.where(j == 0, g_lo[t] * h[t], g_lo[t]), g_lo[t] * fr[t])
        pred = sg * g * mi
        r = np.empty(P)
        oc = []
        for st in (True, False):
            sel = use & (drive == st)
            o = np.mean((y - pred)[sel]); oc.append(o)
            r[sel] = (y - pred)[sel] - o
        out.append(r[use]); offs.append(oc)
    return (np.concatenate(out), offs) if detail else np.concatenate(out)

SC = np.array([0.1, 0.05, 1e-4, 0.01, 1e-3, 0.05, 0.01, 0.01, 0.01, 0.01, 0.01])
def lm(p, free, it=80):
    p = np.array(p, float); lam = 1e-3; r = resid(p); cost = r @ r
    for _ in range(it):
        J = []
        for j in free:
            q = p.copy(); q[j] += SC[j] * 1e-3; J.append((resid(q) - r) / (SC[j] * 1e-3))
        J = np.array(J).T
        g = J.T @ r; Hm = J.T @ J
        while True:
            step = np.linalg.solve(Hm + lam * np.diag(np.diag(Hm) + 1e-12), -g)
            q = p.copy(); q[free] += step; rq = resid(q); cq = rq @ rq
            if cq < cost: p, r, cost = q, rq, cq; lam = max(lam / 3, 1e-7); break
            lam *= 4
            if lam > 1e8: return p, np.sqrt(cost / len(r))
        if np.max(np.abs(step) / SC[free]) < 1e-5: break
    return p, np.sqrt(cost / len(r))

def fmt(p, rr):
    s = f"R {p[0]:.4f} Rdt {p[1]:.4f} L {p[2]*1e3:.3f} mH Ve {p[3]*1e3:+.1f} mV"
    if p[4] != 0.0: s += f" psi {p[4]*1e3:.3f} mWb theta_w {np.degrees(p[5]):+.1f} deg el."
    if nsamp == 4:
        g_lo, h, fr = gains(p)
        if const_gain: s += f" | gain {xn} {g_lo[0]:.4f} {yn} {g_lo[1]:.4f} (all states)"
        else: s += f" | low gain {xn} {g_lo[0]:.4f} {yn} {g_lo[1]:.4f}, high / low {xn} {h[0]:.4f} {yn} {h[1]:.4f}"
        if free_gain: s += f", freewheel / drive low {xn} {fr[0]:.4f} {yn} {fr[1]:.4f}"
    return s + f" | rms {rr*1e3:.2f} mA"

dyn = [0, 1, 2, 3]; emf = [4, 5]; gn = ([6] if const_gain else [6, 7, 8] if nsamp == 4 else []) + ([9, 10] if free_gain else [])
p0 = [1.3, 0.15, 2.5e-3, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0]
pn, rn = lm(p0, dyn + gn)
print(f"{f} samples {mode} no EMF  : {fmt(pn, rn)}")
best = None
for t0 in np.radians(np.arange(-60, 61, 15)):
    q = list(pn); q[4] = 4.5e-3; q[5] = t0
    pe, re = lm(q, dyn + emf + gn)
    if best is None or re < best[1]: best = (pe, re)
pe, re = best
print(f"{f} samples {mode} with EMF: {fmt(pe, re)}")
if nsamp == 4:
    r, offs = resid(pe, True)
    n = int(use.sum())
    rms = [np.sqrt(np.mean(r[k * n:(k + 1) * n] ** 2)) * 1e3 for k in range(4)]
    lab = [f"{xn}0", f"{xn}1", f"{yn}0", f"{yn}1"]
    print("  rms per channel mA: " + ", ".join(f"{l} {v:.2f}" for l, v in zip(lab, rms)))
    print("  offsets mA (drive / freewheel): " + ", ".join(f"{l} {o[0]*1e3:+.1f} / {o[1]*1e3:+.1f}" for l, o in zip(lab, offs)))
