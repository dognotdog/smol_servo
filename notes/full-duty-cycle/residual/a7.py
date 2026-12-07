# a7: per terminal and sample state: the fitted constant (offset, mA) and gain, with a common gain fit: z = a i1 + b i2 + c_state.
import numpy as np
from seg import segs, fit
for b in (2, 1):
    S = [g for g in segs(b) if g['run'] != 'warm']
    print('=== board', b)
    for v in sorted(set(g['v'] for g in S), key=lambda v: (abs(v), v)):
        if abs(v) < 20 and b == 2 or abs(v) < 4 and b == 1: continue
        G = [g for g in S if g['v'] == v]
        cat = lambda k: np.concatenate([g['d'][k][g['s']] for g in G])
        th = cat('th'); idd = cat('id'); iq = cat('iq'); i1 = idd * np.cos(th) - iq * np.sin(th); i2 = idd * np.sin(th) + iq * np.cos(th)
        line = 'v %+6.2f ' % v
        for p in range(3):
            z = 1e3 * cat('z%d' % p); ok = cat('ok_%d' % p).astype(int)
            X = np.column_stack([1e3 * i1, 1e3 * i2] + [(ok == st).astype(float) for st in (3, 1, 2)])
            c, r = fit(z, X)
            line += '| T%d offset both %+5.1f s0 %+5.1f s1 %+5.1f mA ' % (p, c[2], c[3], c[4])
        print(line)
