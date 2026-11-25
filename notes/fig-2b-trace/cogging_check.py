# Cogging estimate from the 2b trace: k_t i_q - J dw/dt = tau_0 + harmonics 6 and 12 of the rotor electrical angle (in current units, mA)
import sys, numpy as np
sys.path.insert(0, sys.path[0])
import importlib.util
spec = importlib.util.spec_from_file_location('pt', sys.path[0] + '/plot_trace.py')
src = open(sys.path[0] + '/plot_trace.py').read().split('hb, B = load')[0]
exec(src)
h, D = load(sys.argv[1])
kt = 1.5 * 4 * 6.94e-3; J = float(sys.argv[2]) if len(sys.argv) > 2 else 2.4e-6
print(f'k_t {kt:.4f} N m/A, J {J:.2e} kg m^2. Model (spin): h6 256 mA at 0.2 deg (sin), h12 44 mA at 0.2 deg')
print(' w      | i_q harmonics: h6 mA, phase | h12 mA, phase | J dw/dt part h6 mA | cogging estimate h6 mA, phase | speed ripple h6 rev/s, phase')
def harm(y, ph, k):
	A = np.c_[np.ones_like(ph), np.sin(k*ph), np.cos(k*ph), np.sin(2*k*ph), np.cos(2*k*ph)]
	c, *_ = np.linalg.lstsq(A, y, rcond=None)
	return c
def fmt(a, b): return f'{np.hypot(a,b)*1e3:6.1f} {np.degrees(np.arctan2(b, a)):+7.1f}'
for s in range(8):
	d = D[s]; t = d['t'] + d['dec'] / 20000.0 / 2
	ph = d['th']
	w = d['wm']; dw = np.gradient(w, t)
	iq = d['iq']; ia = J * dw / kt
	cog = iq - ia
	ci = harm(iq, ph, 6); ca = harm(ia, ph, 6); cc = harm(cog, ph, 6); cw = harm(w / (2*np.pi), ph, 6)
	print(f"{d['w']:+.1f}   | {fmt(ci[1], ci[2])} | {fmt(ci[3], ci[4])} | {np.hypot(ca[1], ca[2])*1e3:6.1f} | {fmt(cc[1], cc[2])} mean {cc[0]*1e3:+6.1f} | {np.hypot(cw[1], cw[2]):.3f} {np.degrees(np.arctan2(cw[2], cw[1])):+7.1f}")
print('\nfriction current: time mean of i_q, angle-weighted mean <i_q w>/<w> (cogging and J terms are 0 over full cycles), mA')
for s in range(8):
	d = D[s]; w = d['wm']; iq = d['iq']
	print(f"{d['w']:+.1f}  time mean {iq.mean()*1e3:+7.1f}   <i_q w>/<w> {np.mean(iq*w)/np.mean(w)*1e3:+7.1f}   turns in trace {np.sum(w)*d['dec']/20000/(2*np.pi):.3f}")
