#!/usr/bin/env python3
"""
3-phase terminal duties: the design doc offset (n17-servo-design.tex, figure 12), the firmware offset since 2026-12-01 (smol_foc.c and
smol_motor_dyn.c _out_k), and the firmware offset before (until commit 1d77044).

- Doc (figure 12, the pgfplots code): for winding amplitude 1, N = sqrt(3) - max(|A|, |B|, |C|) in the even 60 deg segments
  (segment index int(lambda / (pi/3) + 0.5)), N = max(|A|, |B|, |C|) in the odd segments. The middle of N is sqrt(3)/2.
  Footnote approximation: N = sqrt(3)/2 - (1 - sqrt(3)/2) cos(3 lambda).
  The offset is a zero-sequence voltage: it scales with the winding amplitude a, N(a) = mid + a (N(1) - sqrt(3)/2).
- Firmware since 2026-12-01: h = sqrt(3) / 2 a, N = h - max if max + min >= 0, else -h - min. The script checks that this is the doc offset.
- Firmware before: base = 0.5 - (max + min) / 2 of the 3 phase voltages.

Duty scale: the cc window 25..1225 of 1250 (duty 0.02..0.98). Amplitude: the firmware |u| limit ulim = (1200 / 1250) / sqrt(3) VBUS (no margin).
Output: three-phase-offset.png next to this script.
"""
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

LO, HI = 25 / 1250, 1225 / 1250
MID = 0.5 * (LO + HI)
A_MAX = (HI - LO) / np.sqrt(3)          # ulim / VBUS
S3 = np.sqrt(3)

lam = np.linspace(0, 2 * np.pi, 1441)
unit = np.array([np.cos(lam), np.cos(lam + 2 * np.pi / 3), np.cos(lam + 4 * np.pi / 3)])

# zero-sequence part of the offset for winding amplitude 1 (relative to the middle)
mabs = np.abs(unit).max(axis=0)
odd = (np.floor(lam / (np.pi / 3) + 0.5).astype(int) % 2) == 1
z_doc = np.where(odd, mabs, S3 - mabs) - S3 / 2
z_doc_approx = -(1 - S3 / 2) * np.cos(3 * lam)
z_old = -0.5 * (unit.max(axis=0) + unit.min(axis=0))
mx, mn = unit.max(axis=0), unit.min(axis=0)
z_fw = np.where(mx + mn >= 0, S3 / 2 - mx, -S3 / 2 - mn)
assert np.allclose(z_fw, z_doc), np.abs(z_fw - z_doc).max()

cols = ["tab:red", "tab:green", "tab:blue"]
names = ["A", "B", "C"]
xt = np.arange(0, 7) * np.pi / 3
xtl = [r"$0$", r"$\frac{\pi}{3}$", r"$\frac{2\pi}{3}$", r"$\pi$", r"$\frac{4\pi}{3}$", r"$\frac{5\pi}{3}$", r"$2\pi$"]

fig, ax = plt.subplots(3, 1, figsize=(9, 11), sharex=True)
a = A_MAX
for k, (title, z) in enumerate([("Design doc (figure 12) = firmware since 2026-12-01", z_doc), ("Firmware until 1d77044: middle of max and min at duty 0.5", z_old)]):
    p = ax[k]
    off = MID + a * z
    for i in range(3):
        p.plot(lam, off + a * unit[i], color=cols[i], label=f"terminal {names[i]}")
    p.plot(lam, off, color="gray", lw=1.5, label="offset N")
    p.axhline(LO, color="k", ls=":", lw=1)
    p.axhline(HI, color="k", ls=":", lw=1)
    p.axhline(MID, color="k", lw=0.4)
    p.set_ylim(-0.02, 1.02)
    p.set_ylabel("duty")
    p.set_title(f"{title}, |u| = ulim = {a:.3f} VBUS")
    p.legend(loc="upper right", fontsize=8, ncol=4)

p = ax[2]
p.plot(lam, z_doc, color="tab:purple", label="doc (figure 12), firmware now")
p.plot(lam, z_doc_approx, color="tab:purple", ls=":", label=r"doc footnote: $-(1-\sqrt{3}/2)\cos 3\lambda$")
p.plot(lam, z_old, color="tab:orange", label="firmware before: -(max + min) / 2")
p.axhline(0, color="k", lw=0.4)
p.set_ylabel("(N - middle) / amplitude")
p.set_title("Offset per winding amplitude (both scale linearly with the amplitude)")
p.legend(loc="upper right", fontsize=8, ncol=3)
p.set_xticks(xt)
p.set_xticklabels(xtl)
p.set_xlabel(r"electrical angle $\lambda$")
for p in ax:
    p.grid(True, lw=0.3)

fig.tight_layout()
out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "three-phase-offset.png")
fig.savefig(out, dpi=110)
print(out)
