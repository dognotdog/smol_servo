# pm_ana.py <log>: position-mode runs (gen_pm.py). Per run and speed level: position error e_x = x_ref - x (counts, 16384 per turn) in the cruise (+, -),
# the ramps (max) and the holds; e_x at 1x per turn (cruise); e_q and i_d rms in the cruise. Segments from the reference speed (derivative of x_ref).
import sys, re, numpy as np, os
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); from tt import parse
from seg import fit
def ero(m, n):
    out = m.copy()
    for k in range(1, n + 1): out[k:] &= m[:-k]; out[:-k] &= m[k:]
    return out
def analyse(L):
    res = {}
    for d in parse(L):
        dt = d['dt'] * 1e-3; xr = d['xr']; vr = np.gradient(xr, dt) / 16384; vm = np.max(np.abs(vr))
        lvl = min((1.5, 4.5, 8.5, 9.25, 24.0, 51.0), key=lambda v: abs(v - vm)); n3 = int(0.3 / dt) + 1
        ex = xr - d['x']; eq = 1e3 * (d['iq'] - d['iqr']); idd = 1e3 * d['id']
        cp = ero(np.abs(vr - lvl) < 0.01 * lvl, n3); cn = ero(np.abs(vr + lvl) < 0.01 * lvl, n3)
        hold = ero(np.abs(vr) < 1e-3, n3); ramp = ~ero(np.abs(np.abs(vr) - lvl) < 0.01 * lvl, 1) & ~ero(np.abs(vr) < 1e-3, 1)
        r = {}
        for nm, m in (('+', cp), ('-', cn)):
            thm = 2 * np.pi * (d['x'][m] % 16384) / 16384; t = np.arange(len(xr))[m] * dt
            c, _ = fit(ex[m], np.column_stack([np.ones_like(t), t, np.cos(thm), np.sin(thm)]))
            r[nm] = dict(rms=np.sqrt(np.mean(ex[m] ** 2)), mx=np.max(np.abs(ex[m])), mean=ex[m].mean(), h1=np.hypot(c[2], c[3]), eq=np.sqrt(np.mean(eq[m] ** 2)), id=np.sqrt(np.mean(idd[m] ** 2)), n=m.sum())
        r['ramp'] = np.max(np.abs(ex[ramp])); r['hold'] = np.sqrt(np.mean(ex[hold] ** 2)); r['holdmax'] = np.max(np.abs(ex[hold]))
        res[(d['run'], lvl)] = r
    return res
if __name__ == '__main__':
    R = analyse(sys.argv[1]); runs = []
    for (rn, v) in R:
        if rn not in runs: runs.append(rn)
    for v in sorted(set(v for _, v in R)):
        print('\nspeed %g rev/s (e_x in counts, 45.5 counts = 1 deg)' % v)
        for rn in runs:
            r = R.get((rn, v))
            if not r: continue
            print('  %-6s cruise +: rms %6.1f max %6.1f mean %+6.1f 1x %5.1f e_q %4.0f i_d %4.0f | cruise -: rms %6.1f max %6.1f mean %+6.1f 1x %5.1f e_q %4.0f i_d %4.0f | ramp max %6.1f | hold rms %5.2f max %5.1f' % (
                rn, r['+']['rms'], r['+']['mx'], r['+']['mean'], r['+']['h1'], r['+']['eq'], r['+']['id'], r['-']['rms'], r['-']['mx'], r['-']['mean'], r['-']['h1'], r['-']['eq'], r['-']['id'], r['ramp'], r['hold'], r['holdmax']))
