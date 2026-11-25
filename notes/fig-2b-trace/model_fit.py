# Model check with the 2b traces of two runs (different detent feedforward):
# k_t i_q = tau_f sgn(w) + J dw/dt + a6 sin6phi + b6 cos6phi + a12 sin12phi + b12 cos12phi, time domain, joint fit
import sys, numpy as np
src = open(sys.path[0] + '/plot_trace.py').read().split('hb, B = load')[0]; exec(src)
kt = 1.5 * 4 * 6.94e-3
runs = [load(f)[1] for f in sys.argv[1:3]]
def rows(D, segs):
	X = []; y = []; tag = []
	for s in segs:
		d = D[s]; t = d['t']; w = d['wm']; ph = d['th']
		a = np.gradient(w, t)
		X.append(np.c_[np.sign(d['w']) * np.ones_like(w), a / kt, np.sin(6*ph), np.cos(6*ph), np.sin(12*ph), np.cos(12*ph)]); y.append(d['iq'])
	return np.vstack(X), np.concatenate(y)
cols = ['tau_f mA', 'J (kg m^2)', 'a6', 'b6', 'a12', 'b12']
def fit(X, y, name):
	c, *_ = np.linalg.lstsq(X, y, rcond=None); r = y - X @ c
	print(f"{name:28s} friction {c[0]*1e3:6.1f} mA  J {c[1]:.2e}  h6 {np.hypot(c[2],c[3])*1e3:6.1f} mA {np.degrees(np.arctan2(c[3],c[2])):+5.1f} deg  h12 {np.hypot(c[4],c[5])*1e3:5.1f} mA  resid rms {np.std(r)*1e3:5.1f} mA of i_q rms {np.std(y)*1e3:5.1f} mA")
	return c
for lv, segs in (('all levels', range(8)), ('>= 1 rev/s', [1,2,3,5,6,7]), ('0.5 rev/s', [0,4])):
	print('==', lv)
	for i, D in enumerate(runs):
		fit(*rows(D, segs), f'run {i+1}')
	Xs, ys = zip(*(rows(D, segs) for D in runs)); fit(np.vstack(Xs), np.concatenate(ys), 'both runs')
# null method: h6 speed ripple vector per level in both runs
print('== h6 speed ripple (rev/s) per level: run 1, run 2, and the feedforward change for zero ripple (linear in the two runs)')
for s in range(8):
	v = []
	for D in runs:
		d = D[s]; ph = d['th']; A = np.c_[np.ones_like(ph), np.sin(6*ph), np.cos(6*ph)]
		c, *_ = np.linalg.lstsq(A, d['wm'] / (2*np.pi), rcond=None); v.append(complex(c[1], c[2]))
	t = -v[1] / (v[1] - v[0])
	print(f"  {runs[0][s]['w']:+.1f}  {abs(v[0]):.3f} {np.degrees(np.angle(v[0])):+6.1f}   {abs(v[1]):.3f} {np.degrees(np.angle(v[1])):+6.1f}   null at ff change x{t.real:+.2f}{t.imag:+.2f}j of the run1->run2 change")
print('== residual of the joint fit (>= 1 rev/s): amplitude per harmonic of the electrical angle, mA (h = 6 k: detent; mech. harmonics m = h * 4 ... not separable here)')
Xs, ys = zip(*(rows(D, [1,2,3,5,6,7]) for D in runs)); X = np.vstack(Xs); y = np.concatenate(ys)
c, *_ = np.linalg.lstsq(X, y, rcond=None); r = y - X @ c
ph = np.concatenate([np.concatenate([D[s]['th'] for s in [1,2,3,5,6,7]]) for D in runs])
out = []
for h in list(range(1, 13)) + [18, 24, 30, 36]:
	A = np.c_[np.sin(h*ph), np.cos(h*ph)]; k, *_ = np.linalg.lstsq(A, r, rcond=None); out.append(f'h{h} {np.hypot(*k)*1e3:.1f}')
print('  ' + ', '.join(out))
