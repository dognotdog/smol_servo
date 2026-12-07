# a6: terminal A residual: el. angle harmonics part, and its effect: regression of e_q and i_d on the residuals of the 3 terminals (per speed).
import numpy as np
from seg import segs, fit, harm
for b in (2, 1):
    S = [g for g in segs(b) if g['run'] != 'warm']
    print('=== board', b)
    for v in sorted(set(g['v'] for g in S), key=lambda v: (abs(v), v)):
        G = [g for g in S if g['v'] == v]
        cat = lambda k: np.concatenate([g['d'][k][g['s']] for g in G])
        th = cat('th'); idd = cat('id'); iq = cat('iq'); i1 = idd * np.cos(th) - iq * np.sin(th); i2 = idd * np.sin(th) + iq * np.cos(th)
        eq = 1e3 * (iq - cat('iqr')); ed = 1e3 * idd
        R = []
        for p in range(3):
            z = 1e3 * cat('z%d' % p); ok = cat('ok_%d' % p).astype(int); res = np.zeros_like(z)
            for st in (3, 1, 2):
                m = ok == st
                if m.sum() < 30: continue
                X = np.column_stack([1e3 * i1[m], 1e3 * i2[m], np.ones(m.sum())]); _, r = fit(z[m], X); res[m] = r
            R.append(res)
        R = np.array(R).T
        Xh = harm(th, range(1, 13)); _, r0 = fit(R[:, 0], Xh)
        out = 'v %+6.2f: T0 resid rms %.0f, el-angle part %.0f | ' % (v, np.sqrt(np.mean(R[:, 0] ** 2)), np.sqrt(np.mean((R[:, 0] - r0 - R[:, 0].mean()) ** 2)))
        for nm, y in (('e_q', eq), ('i_d', ed)):
            X = np.column_stack([R, np.ones(len(y))]); c, r = fit(y, X)
            out += '%s rms %.0f, coef T0 %+.2f T1 %+.2f T2 %+.2f, explained rms %.0f | ' % (nm, np.sqrt(np.mean(y ** 2)), c[0], c[1], c[2], np.sqrt(max(np.mean((y - y.mean()) ** 2) - np.mean(r ** 2), 0)))
        print(out)
