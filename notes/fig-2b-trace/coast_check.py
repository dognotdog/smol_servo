# Coast (bridge off) energy model: 1/2 w^2 = C - (tau_c/J) |dtheta| - (B/J) int w dtheta - (1/J) int tau_cog dtheta  (+ encoder INL: w_m^2 = w^2 (1 + 2 e'(theta)))
import re, sys, numpy as np
CPT = 16384; NP = 4; FL = 20000.0
blocks = []; cur = None
for l in open(sys.argv[1]):
	m = re.search(r'coast dump: (\d+) samples, raw0 (\d+), INL0 ([-\d.]+)', l)
	if m:
		cur = dict(n=int(m[1]), raw0=int(m[2]), inl0=float(m[3]), c=[]); blocks.append(cur); continue
	m = re.search(r'motor dyn: coast +(\d+) (-?[\d.]+)$', l.strip())
	if m and cur is not None and int(m[1]) == len(cur['c']): cur['c'].append(float(m[2]))
blocks = [b for b in blocks if len(b['c']) > 1000]
print(len(blocks), 'coasts')
def design(b, mech, inl, k=10):
	c = np.array(b['c']); th = (c + b['raw0'] - b['inl0']) * 2 * np.pi / CPT
	w = (th[2*k:] - th[:-2*k]) / (2 * k / FL); thc = th[k:-k]
	i0 = 5; sgn = np.sign(w[i0]); end = np.argmax(np.abs(w) < 0.15 * abs(w[i0])); sl = slice(i0, end)
	w = w[sl]; t = thc[sl]; dth = np.abs(t - t[0]); iw = np.concatenate([[0], np.cumsum(np.abs(0.5 * (w[1:] + w[:-1])) * np.abs(np.diff(t)))])
	y = 0.5 * w * w
	cols = [np.ones_like(t), -dth, -iw]; names = ['C', 'tau_c/J', 'B/J']
	for h in (6, 12):
		ph = h * NP * t; cols += [np.cos(ph) / (h * NP), -np.sin(ph) / (h * NP)]; names += [f'a{h}/J', f'b{h}/J']  # -int(a sin + b cos) dth = a cos/(hN) - b sin/(hN), sign of travel below
	X = np.c_[tuple(cols)]
	if sgn < 0: X[:, 3:7] *= -1  # int tau dtheta with dtheta < 0
	extra = []
	for m in mech:
		X = np.c_[X, sgn * np.cos(m * t) / m, -sgn * np.sin(m * t) / m]; names += [f'Ma{m}', f'Mb{m}']
	for m in inl:
		X = np.c_[X, w * w * m * np.cos(m * t), -w * w * m * np.sin(m * t)]; names += [f'Ic{m}', f'Id{m}']
	return X, y, names, w
for label, mech, inl in (('A: friction, B, detent h6 h12', [], []), ('B: A + torque, mech. harmonics 3..30', range(3, 31), []), ('C: A + encoder INL 3..30', [], range(3, 31)), ('D: A + both', range(3, 31), range(3, 31))):
	print('==', label)
	for bi, b in enumerate(blocks):
		X, y, names, w = design(b, mech, inl)
		c, *_ = np.linalg.lstsq(X, y, rcond=None); r = y - X @ c
		tcJ = c[1]; a6 = np.hypot(c[3], c[4]) ; ph6 = np.degrees(np.arctan2(c[4], c[3]))
		# detent in current units with the 2b friction current (approx. 92 mA): A6/J / (tau_c/J) * 92 mA
		print(f'  coast {bi}: samples {len(y)}, start {w[0]/2/np.pi:+.2f} rev/s, tau_c/J {tcJ:7.1f} rad/s^2, B/J {c[2]:6.2f} 1/s, h6/J {a6:7.1f} rad/s^2 at {ph6:+6.1f} deg, '
			f'h6 = {a6/tcJ*92:6.1f} mA (friction 92 mA), resid rms {np.std(r)/np.mean(np.abs(w)):.3f} rad/s ({np.std(r):.2f} of 1/2 w^2)')
		if inl and not mech:
			k = names.index('Ic3'); amp = [np.hypot(c[k+2*j], c[k+2*j+1]) * CPT / (2*np.pi) for j in range(len(inl))]
			print('     INL amplitude (counts) m=3..30:', ' '.join(f'{m}:{a:.1f}' for m, a in zip(inl, amp) if a > 0.5))
		if mech and not inl:
			k = names.index('Ma3'); amp = [np.hypot(c[k+2*j], c[k+2*j+1]) / tcJ * 92 for j in range(len(mech))]
			print('     mech. torque (mA) m=3..30:', ' '.join(f'{m}:{a:.0f}' for m, a in zip(mech, amp) if a > 5))
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
plt.rcParams.update({'axes.grid': True, 'grid.color': '#e4e4e0', 'font.size': 9, 'axes.spines.top': False, 'axes.spines.right': False, 'figure.facecolor': '#fcfcfb', 'axes.facecolor': '#fcfcfb'})
C = ['#2a78d6', '#eb6834']
fig, ax = plt.subplots(2, 1, figsize=(11, 6.5))
res = []
for bi, b in enumerate(blocks):
	X, y, names, w = design(b, [], [])
	c, *_ = np.linalg.lstsq(X, y, rcond=None); r = y - X @ c
	cc = np.array(b['c']); th = (cc + b['raw0'] - b['inl0']) * 360.0 / CPT; th = th[10:-10][5:5 + len(y)]
	# torque residual: d r / d theta (rad/s^2 = torque/J), smoothed over 0.5 deg
	dr = np.gradient(r, np.radians(th)); k = 9; drs = np.convolve(dr, np.ones(k) / k, 'same')
	ax[0].plot(th, w / (2 * np.pi), color=C[bi], label=f'coast {bi}')
	ax[1].plot(th, r, color=C[bi], label=f'coast {bi}')
	res.append((th, -drs / c[1] * 92))
ax[0].set_ylabel('speed rev/s'); ax[1].set_ylabel('residual of 1/2 w^2 (rad^2/s^2)');
ax[1].set_xlabel('encoder angle, deg mech. (INL 1/2/4 per turn removed)')
for a in ax: a.legend(frameon=False, fontsize=8)
fig.suptitle('board 2 coasts from -15 rev/s: model A (friction, B, detent h6 h12) residual against the angle', x=0.01, ha='left')
fig.tight_layout(); fig.savefig('coast-residual.png', dpi=110)
