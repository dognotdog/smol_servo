# a1: per board and speed: e_q, i_d: mean, rms, the part periodic in the electrical angle (harmonics 1..12), per harmonic amplitude; the part periodic in the mechanical angle (per trace)
import numpy as np, sys
from seg import segs, fit, harm, NP
for b in (2, 1):
    S = [g for g in segs(b) if g['run'] != 'warm']
    print('=== board', b)
    for v in sorted(set(g['v'] for g in S), key=lambda v: (abs(v), v)):
        G = [g for g in S if g['v'] == v]
        th = np.concatenate([g['d']['th'][g['s']] for g in G])
        eq = 1e3 * np.concatenate([(g['d']['iq'] - g['d']['iqr'])[g['s']] for g in G])
        ed = 1e3 * np.concatenate([g['d']['id'][g['s']] for g in G])
        print('v %+6.2f n %d' % (v, len(th)))
        for nm, y in (('e_q', eq), ('i_d', ed)):
            ks = range(1, 13); c, r = fit(y, harm(th, ks))
            amp = np.hypot(c[1::2], c[2::2])
            top = sorted(zip(amp, ks), reverse=True)[:5]
            print('  %s mean %+6.1f rms %5.1f | el-angle part rms %5.1f, rest rms %5.1f | top harmonics %s' % (nm, y.mean(), np.sqrt(np.mean(y**2)), np.sqrt(np.mean((y - r - y.mean())**2)), np.sqrt(np.mean(r**2)), ' '.join('%dx:%.0f' % (k, a) for a, k in top)))
        # mechanical angle per trace: x counts mod 16384; harmonics 1..8 of mech plus el 1..12
        rr = []; ra = []
        for g in G:
            d = g['d']; s = g['s']; x = d['x'][s]; thm = 2 * np.pi * (x % 16384) / 16384; th1 = d['th'][s]
            y = 1e3 * (d['iq'] - d['iqr'])[s]
            X = np.column_stack([harm(th1, range(1, 13)), harm(thm, range(1, 9))[:, 1:]])
            _, r1 = fit(y, harm(th1, range(1, 13))); _, r2 = fit(y, X)
            rr.append(np.mean(r1**2) * len(y)); ra.append(np.mean(r2**2) * len(y))
        print('  e_q per trace: rest after el. harmonics rms %.1f, after el. + mech. 1..8 rms %.1f' % (np.sqrt(sum(rr) / len(th)), np.sqrt(sum(ra) / len(th))))
