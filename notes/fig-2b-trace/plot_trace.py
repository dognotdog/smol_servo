# Graphs of the 2b speed level trace (dyn_speed_dump). Usage: python plot_trace.py board.log sim.log outdir
import re, sys, numpy as np
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
C = ['#2a78d6', '#eb6834', '#1baf7a', '#eda100', '#e87ba4', '#008300', '#6250d6', '#e34948']
plt.rcParams.update({'axes.edgecolor': '#999', 'axes.grid': True, 'grid.color': '#e4e4e0', 'lines.linewidth': 1.4,
	'font.size': 9, 'axes.spines.top': False, 'axes.spines.right': False, 'figure.facecolor': '#fcfcfb', 'axes.facecolor': '#fcfcfb'})

def load(fn):
	h = {}; seg = {}; tr = {}
	for l in open(fn):
		m = re.search(r'speed dump: .*VBUS ([\d.]+) V, cc/V ([\d.]+), np (\d+)', l)
		if m: h = dict(vbus=float(m[1]), ccv=float(m[2]), np=int(m[3]))
		m = re.search(r'tseg (\d+) w ([-\d.]+) rev/s dec (\d+)', l)
		if m: seg[int(m[1])] = (float(m[2]), int(m[3]))
		m = re.search(r'dyn: tr (\d+) (\d+) ((?:-?\d+ ){14}\d+)', l)
		if m: tr.setdefault(int(m[1]), []).append([float(x) for x in m[3].split()])
	out = {}
	for s, rows in tr.items():
		r = np.array(rows); w, dec = seg[s]
		d = dict(w=w, dec=dec, t=np.arange(len(r)) * dec / 20000.0)
		d['i0'] = r[:, 0:6:2] * 1e-4; d['i1'] = r[:, 1:6:2] * 1e-4  # A, B, C: sample 0 and 1
		d['i'] = 0.5 * (d['i0'] + d['i1'])
		d['cc'] = r[:, 6:9] * 0.1
		d['id'], d['iq'] = r[:, 9] * 1e-4, r[:, 10] * 1e-4
		d['ud'], d['uq'] = r[:, 11] * 1e-3, r[:, 12] * 1e-3
		d['wm'] = r[:, 13] * 0.01
		# frame angle at the bin start, unwrapped, moved to the bin middle
		ph = np.unwrap(r[:, 14] / 65536.0 * 2 * np.pi)
		dph = np.median(np.diff(ph)); d['th'] = ph + 0.5 * dph
		# phase voltages to the neutral from the duties (the common part removed)
		u = d['cc'] / h['ccv']; d['u'] = u - u.mean(axis=1, keepdims=True)
		out[s] = d
	return h, out

def dq(a, th):
	al = (2 * a[:, 0] - a[:, 1] - a[:, 2]) / 3; be = (a[:, 1] - a[:, 2]) / np.sqrt(3)
	c, s = np.cos(th), np.sin(th)
	return al * c + be * s, -al * s + be * c

hb, B = load(sys.argv[1]); hs, Sm = load(sys.argv[2]); od = sys.argv[3]
R = 1.10
names = 'ABC'
def seg_title(d): return f"{d['w']:+.1f} rev/s"

# 1. time traces of every level: phase currents, duty deviation, dq currents, dq voltages
for tag, D, hh in (('board2', B, hb), ('sim', Sm, hs)):
	fig, ax = plt.subplots(5, 8, figsize=(22, 12), sharex='col', sharey='row')
	for s in range(8):
		d = D[s]; t = d['t'] * abs(d['w'])  # mech. rev
		for p in range(3):
			ax[0, s].plot(t, d['i'][:, p] * 1e3, color=C[p], label=names[p])
			ax[1, s].plot(t, d['cc'][:, p] - 625, color=C[p], label=names[p])
		ax[2, s].plot(t, d['id'] * 1e3, color=C[0], label='i_d'); ax[2, s].plot(t, d['iq'] * 1e3, color=C[1], label='i_q')
		ax[3, s].plot(t, d['ud'] * 1e3, color=C[0], label='u_d'); ax[3, s].plot(t, d['uq'] * 1e3, color=C[1], label='u_q')
		ax[0, s].set_title(seg_title(d)); ax[4, s].plot(t, d['wm'] / (2 * np.pi), color=C[0]); ax[4, s].axhline(d['w'], color='#999', lw=0.8, ls='--'); ax[4, s].set_xlabel('mech. rev')
	for r, lab in enumerate(['phase current mA', 'duty - 625 (cc)', 'i_d, i_q mA', 'u_d, u_q mV', 'speed rev/s']):
		ax[r, 0].set_ylabel(lab)
		if r < 4: ax[r, 0].legend(loc='upper left', frameon=False, fontsize=8)
	fig.suptitle(f'2b speed levels, {tag}: 1 mech. rev per level (box means)', x=0.01, ha='left')
	fig.tight_layout(); fig.savefig(f'{od}/traces-{tag}.png', dpi=110); plt.close(fig)

# 2. DC parts and checks per level
def stats(D, hh):
	rows = []
	for s in range(8):
		d = D[s]
		idr, iqr = dq(d['i'], d['th']); udr, uqr = dq(d['u'], d['th'])
		pe = (d['u'] * d['i']).sum(axis=1).mean()          # electrical power into the motor
		pcu = R * ((d['i'] - d['i'].mean(axis=1, keepdims=True)) ** 2).sum(axis=1).mean()  # copper loss with R, no common mode
		rows.append(dict(w=d['w'], idc=d['i'].mean(0), i0dc=d['i0'].mean(0), i1dc=d['i1'].mean(0), ccdc=d['cc'].mean(0) - 625,
			irms=np.sqrt(((d['i'] - d['i'].mean(0)) ** 2).mean(0)),
			iq=d['iq'].mean(), iqr=iqr.mean(), id=d['id'].mean(), idr=idr.mean(),
			uq=d['uq'].mean(), uqr=uqr.mean(), ud=d['ud'].mean(), udr=udr.mean(),
			pe=pe, pcu=pcu, i0mi1=(d['i0'] - d['i1']).mean(0)))
	return rows
SB, SS = stats(B, hb), stats(Sm, hs)
for tag, st in (('board2', SB), ('sim', SS)):
	print(tag)
	print(' w      DC mA A/B/C          s0-s1 mA A/B/C       ac rms mA A/B/C     duty DC cc A/B/C     iq fw/py mA    id fw/py   uq fw/py mV   ud fw/py   P_el mW  P_cu mW')
	for r in st:
		f = lambda v, k=1e3: ' '.join(f'{x*k:+6.1f}' for x in v)
		print(f"{r['w']:+.1f}  {f(r['idc'])}  {f(r['i0mi1'])}  {f(r['irms'])}  {f(r['ccdc'],1)}  {r['iq']*1e3:+6.1f}/{r['iqr']*1e3:+6.1f}  {r['id']*1e3:+5.1f}/{r['idr']*1e3:+5.1f}  {r['uq']*1e3:+6.1f}/{r['uqr']*1e3:+6.1f}  {r['ud']*1e3:+5.1f}/{r['udr']*1e3:+5.1f}  {r['pe']*1e3:7.1f} {r['pcu']*1e3:7.1f}")

fig, ax = plt.subplots(2, 3, figsize=(15, 7.5))
x = np.arange(8); wl = [f"{r['w']:+.1f}" for r in SB]
for k, (tag, st) in enumerate((('board 2', SB), ('sim', SS))):
	a = ax[k, 0]
	for p in range(3):
		a.bar(x + (p - 1) * 0.27, [r['idc'][p] * 1e3 for r in st], 0.25, color=C[p], label=names[p])
	a.axhline(0, color='#999', lw=0.8); a.set_title(f'{tag}: DC part of each phase current (mean over 1 rev)'); a.set_ylabel('mA')
	a.set_xticks(x, wl); a.legend(frameon=False, fontsize=8)
	a = ax[k, 1]
	for p in range(3):
		a.bar(x + (p - 1) * 0.27, [r['ccdc'][p] for r in st], 0.25, color=C[p], label=names[p])
	a.axhline(0, color='#999', lw=0.8); a.set_title(f'{tag}: DC part of each duty - 625'); a.set_ylabel('cc'); a.set_xticks(x, wl)
	a = ax[k, 2]
	a.bar(x - 0.2, [r['pe'] * 1e3 for r in st], 0.38, color=C[0], label='P electrical, sum u_ph i_ph')
	a.bar(x + 0.2, [r['pcu'] * 1e3 for r in st], 0.38, color=C[1], label=f'P copper, R {R} Ohm, no common mode')
	a.set_title(f'{tag}: power into the motor vs copper loss'); a.set_ylabel('mW'); a.set_xticks(x, wl); a.legend(frameon=False, fontsize=8)
for a in ax[1]: a.set_xlabel('speed level, rev/s')
fig.tight_layout(); fig.savefig(f'{od}/dc-parts.png', dpi=110); plt.close(fig)

# 3. one level in detail, board vs sim: phase current against the electrical angle, and the voltage-current phase
fig, ax = plt.subplots(2, 4, figsize=(16, 7))
for col, s in enumerate((0, 3, 4, 7)):
	for row, (tag, D) in enumerate((('board 2', B), ('sim', Sm))):
		d = D[s]; a = ax[row, col]; th = np.degrees(d['th'] - d['th'][0])
		for p in range(3):
			a.plot(th, d['i'][:, p] * 1e3, color=C[p], label=f'i {names[p]} mA')
			a.plot(th, d['u'][:, p] * 1e3, color=C[p], ls='--', lw=1, label=f'u {names[p]} mV')
		a.set_title(f'{tag}, {seg_title(d)}'); a.set_xlim(0, 720 if d['w'] > 0 else -720) if False else None
		a.set_xlim(th[0], th[0] + (720 if th[-1] > th[0] else -720))
		if col == 0: a.legend(frameon=False, fontsize=7, ncol=2)
	ax[1, col].set_xlabel('frame angle, deg el. (2 el. periods)')
fig.suptitle('phase current (solid, mA) and phase voltage to the neutral (dashed, mV)', x=0.01, ha='left')
fig.tight_layout(); fig.savefig(f'{od}/phase-detail.png', dpi=110); plt.close(fig)

# 4. u_q fit with the total i_q (measured), and the power balance without the common mode of the phase currents
print('\nfit u_q = R i_q + w_e psi (+ L w_e i_d), total i_q from the trace')
for tag, st, hh in (('board2', SB, hb), ('sim', SS, hs)):
	we = np.array([r['w'] for r in st]) * 2 * np.pi * hh['np']
	iq = np.array([r['iq'] for r in st]); uq = np.array([r['uq'] for r in st])
	A = np.c_[iq, we]; (r_, psi), *_ = np.linalg.lstsq(A, uq, rcond=None)
	psi_f = np.linalg.lstsq(we[:, None], uq - R * iq, rcond=None)[0][0]
	print(f'{tag}: R free: R {r_:.3f} Ohm, psi {psi*1e3:.3f} mWb, rms {np.sqrt(np.mean((A@[r_,psi]-uq)**2))*1e3:.2f} mV; R {R} fixed: psi {psi_f*1e3:.3f} mWb')
for tag, D in (('board2', B), ('sim', Sm)):
	print(tag, 'common mode of the phase currents (mean of A B C) mA, P_el mW, P_cu (no common mode) mW, P_mech = 1.5 w_e psi i_q mW (psi 6.94)')
	for s in range(8):
		d = D[s]; cm = d['i'].mean(axis=1, keepdims=True); i = d['i'] - cm
		pe = (d['u'] * d['i']).sum(axis=1).mean(); pcu = R * (i ** 2).sum(axis=1).mean()
		we = d['w'] * 2 * np.pi * 4
		print(f"  {d['w']:+.1f}  cm {cm.mean()*1e3:+6.1f} (p-p {np.ptp(cm)*1e3:5.1f})  P_el {pe*1e3:6.1f}  P_cu {pcu*1e3:6.1f}  P_mech {1.5*we*6.94e-3*d['iq'].mean()*1e3:6.1f}  speed ripple rms {np.std(d['wm'])/abs(d['wm'].mean())*100:5.1f} %")
