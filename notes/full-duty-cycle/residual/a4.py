# a4: mech harmonics per trace as complex coefficients, phase relative to the position ripple of the encoder (enc - linear fit) at the same harmonic, then averaged over traces.
import numpy as np
from seg import segs, fit, harm, NP
CPT = 16384
for b in (1, 2):
    S = [g for g in segs(b) if g['run'] != 'warm']
    print('=== board', b)
    for v in sorted(set(g['v'] for g in S), key=lambda v: (abs(v), v)):
        G = [g for g in S if g['v'] == v]; acc = {}
        for g in G:
            d = g['d']; s = g['s']; t = d['t'][s]
            x = d['x'][s]; enc = d['enc'][s]; thm = 2 * np.pi * (x % CPT) / CPT
            cols = [np.ones_like(t), t]
            for k in (1, 2): cols += [np.cos(k * thm), np.sin(k * thm)]
            ks_el = [k * NP[b] for k in range(1, 5)] if NP[b] == 50 else []
            for k in ks_el: cols += [np.cos(k * thm), np.sin(k * thm)]
            X = np.column_stack(cols)
            def cf(y):
                c, _ = fit(y, X); return c[2] - 1j * c[3], c[4] - 1j * c[5]
            ref = cf(enc / CPT * 360)  # deg mech
            for nm, y in (('enc deg', enc / CPT * 360), ('x deg', x / CPT * 360), ('x-enc deg', (x - enc) / CPT * 360), ('w rev/s', d['w'][s] / (2 * np.pi)), ('iq mA', 1e3 * d['iq'][s]), ('iqr mA', 1e3 * d['iqr'][s]), ('il mA', 1e3 * d['il'][s]), ('id mA', 1e3 * d['id'][s]), ('jj', d['jj'][s])):
                c = cf(y)
                for h in (0, 1):
                    a = acc.setdefault((nm, h), []); a.append(c[h] * np.exp(-1j * np.angle(ref[h])))
        print('v %+6.2f, %d traces' % (v, len(G)))
        for h in (0, 1):
            print('  mech %dx: ' % (h + 1) + ', '.join('%s %.3g @%+4.0f' % (nm, np.mean(np.abs(acc[(nm, hh)])), np.degrees(np.angle(np.mean(acc[(nm, hh)])))) for (nm, hh) in acc if hh == h))
