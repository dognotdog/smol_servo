# a5: per-terminal residual. Per board/speed/terminal and per sample state (both, sample 0 only, sample 1 only): fit z_p = a i1 + b i2 + c (i1, i2: fixed-frame posterior at t_m).
# Then the residual binned by the cc of the used sample (both: mean cc). Shows a duty-dependent sense error. Also the residual rms per state.
import numpy as np
from seg import segs, fit
for b in (2, 1):
    S = [g for g in segs(b) if g['run'] != 'warm']
    print('=== board', b)
    for v in sorted(set(g['v'] for g in S), key=lambda v: (abs(v), v)):
        G = [g for g in S if g['v'] == v]
        cat = lambda k: np.concatenate([g['d'][k][g['s']] for g in G])
        th = cat('th'); idd = cat('id'); iq = cat('iq'); i1 = idd * np.cos(th) - iq * np.sin(th); i2 = idd * np.sin(th) + iq * np.cos(th)
        print('v %+6.2f' % v)
        for p in range(3):
            z = 1e3 * cat('z%d' % p); ok = cat('ok_%d' % p).astype(int); c0 = cat('cc0_%d' % p); c1 = cat('cc1_%d' % p)
            cc = np.where(ok == 3, (c0 + c1) / 2, np.where(ok == 1, c0, c1))
            line = '  T%d ' % p
            res = np.zeros_like(z) * np.nan
            for st in (3, 1, 2):
                m = ok == st
                if m.sum() < 30: continue
                X = np.column_stack([1e3 * i1[m], 1e3 * i2[m], np.ones(m.sum())]); c, r = fit(z[m], X); res[m] = r
                line += '| %s n %4d gain %.3f rms %4.1f ' % ({3: 'both', 1: 's0', 2: 's1'}[st], m.sum(), np.hypot(c[0], c[1]), np.sqrt(np.mean(r ** 2)))
            # cc bins
            bins = list(range(25, 1226, 100)); bl = []
            for lo in bins[:-1]:
                m = (cc >= lo) & (cc < lo + 100) & np.isfinite(res)
                bl.append('%4d:%+5.0f' % (lo, res[m].mean()) if m.sum() > 20 else '%4d:  -  ' % lo)
            print(line); print('     resid by cc ' + ' '.join(bl))
