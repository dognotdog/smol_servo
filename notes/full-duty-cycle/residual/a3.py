# a3: complex harmonic coefficients (pooled fit per board/speed; el. harmonics fit globally; mech harmonics per trace then averaged as complex numbers relative to... skip) of iq, iqr, idet, eq, id at the main el. harmonics.
# Ratio iq/iqr: gain and phase; equivalent delay = -phase / (k w_e).
import numpy as np
from seg import segs, fit, harm, NP
for b, KS in ((2, (1, 3, 6, 12)), (1, (1, 2, 4))):
    S = [g for g in segs(b) if g['run'] != 'warm']
    print('=== board', b)
    for v in sorted(set(g['v'] for g in S), key=lambda v: (abs(v), v)):
        G = [g for g in S if g['v'] == v]
        cat = lambda k: np.concatenate([(1e3 * g['d'][k])[g['s']] for g in G])
        th = np.concatenate([g['d']['th'][g['s']] for g in G])
        X = harm(th, range(1, 13)); Y = {k: cat(k) for k in ('iq', 'iqr', 'idet', 'id', 'il')}
        C = {}
        for k, y in Y.items():
            c, _ = fit(y, X); C[k] = c[1::2] - 1j * c[2::2]   # a cos + b sin = Re((a - jb) e^{j k th})
        we = 2 * np.pi * NP[b] * abs(v)
        line = 'v %+6.2f (f_el %.0f Hz): ' % (v, NP[b] * abs(v))
        for k in KS:
            q, r, dt = C['iq'][k - 1], C['iqr'][k - 1], C['idet'][k - 1]
            g = q / r; ph = np.angle(g)
            tau = -ph / (k * we) * np.sign(v) * 1e6
            line += '| %dx: iq %3.0f iqr %3.0f idet %3.0f id %3.0f, iq/iqr %.2f @ %+4.0f deg (%+4.0f us) ' % (k, abs(q), abs(r), abs(dt), abs(C['id'][k - 1]), abs(g), np.degrees(ph), tau)
        print(line)
