import re, sys, numpy as np
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
log, out = sys.argv[1], sys.argv[2]
rows = [l.split() for l in open(log) if " sbin " in l]
b = np.array([[float(x) for x in r[r.index("sbin")+1:]] for r in rows])
k, n0, q10, q20, n1, q11, q21 = b.T
NB, np_, CPT = 2048, 4, 16384
th0 = np.radians(207.36 - 360.0)            # theta0 of the last spin test (dyn_param)
inl = [2.81, -5.37, -7.45, 9.28, 0.0, 0.0]  # INL c1 s1 c2 s2 c4 s4 (counts, dyn_param)
c0, s0 = np.cos(th0), np.sin(th0)
ok = (n0 > 0) & (n1 > 0)
iqf = q20 * s0 + q10 * c0
iqb = q21 * s0 + q11 * c0
y = 0.5 * (iqf + iqb)                       # detent part: friction cancels in the mean of the 2 directions
phm = 2 * np.pi * (k + 0.5) / NB
phm = phm - 2 * np.pi / CPT * (inl[0]*np.cos(phm) + inl[1]*np.sin(phm) + inl[2]*np.cos(2*phm) + inl[3]*np.sin(2*phm))
the = np_ * phm - th0                        # electrical angle
def fit(hs):
    X = np.column_stack([f(h * the[ok]) for h in hs for f in (np.sin, np.cos)] + [np.ones(ok.sum())])
    c, *_ = np.linalg.lstsq(X, y[ok], rcond=None)
    Xa = np.column_stack([f(h * the) for h in hs for f in (np.sin, np.cos)] + [np.ones(len(the))])
    return Xa @ c, c
yf, cf = fit([1, 2, 6, 12])                  # the spin fit (harmonics 1, 2, h, 2h per electrical period)
yd, _ = fit([6, 12])                         # the detent model that the feedforward uses (h, 2h)
for i, h in enumerate([1, 2, 6, 12]):
    print(f"h {h:2d}: {1e3*np.hypot(cf[2*i], cf[2*i+1]):7.2f} mA")
r = y - yf
print(f"bins used {ok.sum()}, rms measured {1e3*np.std(y[ok]):.1f} mA, rms residual {1e3*np.std(r[ok]):.1f} mA")
# spectrum per mechanical turn
yy = np.where(ok, y - np.mean(y[ok]), 0.0)
sp = 2 * np.abs(np.fft.rfft(yy)) / ok.sum()
top = np.argsort(sp[1:200])[::-1][:10] + 1
print("largest harmonics per turn:", ", ".join(f"{m} ({1e3*sp[m]:.1f} mA)" for m in sorted(top)))

ink, ink2, grid = "#0b0b0b", "#52514e", "#e4e3df"
C1, C2, C3 = "#2a78d6", "#eb6834", "#1baf7a"
plt.rcParams.update({"font.size": 10, "axes.edgecolor": ink2, "axes.labelcolor": ink, "xtick.color": ink2, "ytick.color": ink2,
                     "axes.spines.top": False, "axes.spines.right": False, "figure.facecolor": "#fcfcfb", "axes.facecolor": "#fcfcfb"})
fig, ax = plt.subplots(3, 1, figsize=(11, 10), gridspec_kw={"height_ratios": [3, 1.6, 1.6]})
deg = np.degrees(phm)
a = ax[0]
a.plot(deg[ok], 1e3*y[ok], color=C1, lw=1.0, label="measured (spin test bins, mean of forward and back)")
a.plot(deg, 1e3*yf, color=C2, lw=2.0, label="spin fit: 1, 2, 6, 12 per el. period")
a.plot(deg, 1e3*yd, color=C3, lw=1.2, ls="--", label="detent feedforward model: 6, 12 per el. period")
a.set_ylabel("torque current i_q (mA)"); a.set_xlim(0, 360); a.set_xticks(range(0, 361, 45))
fig.suptitle("Board 2 (42BLF01): detent torque current over one turn, spin test", x=0.07, ha="left", color=ink, fontsize=12)
a.legend(loc="lower left", bbox_to_anchor=(0, 1.0), ncol=3, frameon=False, fontsize=9); a.grid(color=grid, lw=0.6)
a = ax[1]
a.plot(deg[ok], 1e3*r[ok], color=C1, lw=0.8)
a.set_ylabel("residual (mA)"); a.set_xlabel("shaft angle (deg)"); a.set_xlim(0, 360); a.set_xticks(range(0, 361, 45)); a.grid(color=grid, lw=0.6)
a.set_title(f"measured minus spin fit (rms {1e3*np.std(r[ok]):.1f} mA)", loc="left", color=ink2, fontsize=10)
a = ax[2]
m = np.arange(1, 121)
a.vlines(m, 0, 1e3*sp[1:121], color=C1, lw=2.0)
for mm in (4, 8, 12, 24, 36, 48):
    a.annotate(f"{mm}", (mm, 1e3*sp[mm]), textcoords="offset points", xytext=(0, 3), ha="center", fontsize=8, color=ink2)
a.set_yscale("log"); a.set_ylim(0.1, 400); a.set_xlim(0, 121)
a.set_xlabel("harmonic per turn (4 = 1 per el. period, 12 = 3, 24 = 6, 36 = 9)"); a.set_ylabel("amplitude (mA)"); a.grid(color=grid, lw=0.6)
a.set_title("spectrum of the measured detent current", loc="left", color=ink2, fontsize=10)
fig.tight_layout(); fig.savefig(out, dpi=130)
