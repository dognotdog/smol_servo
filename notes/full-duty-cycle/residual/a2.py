# a2: high speeds. Per board/speed: fraction of samples with a terminal at the cc limit (<=26 or >=1224) and e_q rms with/without; the periodic part (el. harmonics + mech 1..8, per trace) of i_q, i_q_ref, i_det, i_acc, i_load, i_d, w; the mech harmonics of w and e_q.
import numpy as np
from seg import segs, fit, harm
for b in (2, 1):
    S = [g for g in segs(b) if g['run'] != 'warm']
    print('=== board', b)
    for v in sorted(set(g['v'] for g in S), key=lambda v: (abs(v), v)):
        G = [g for g in S if g['v'] == v]
        sat = []; eqa = []
        P = {}; MH = {'w': np.zeros(8), 'eq': np.zeros(8), 'id': np.zeros(8), 'iqr': np.zeros(8)}
        for g in G:
            d = g['d']; s = g['s']
            cc = np.concatenate([np.stack([d['cc0_%d' % p], d['cc1_%d' % p]], 1) for p in range(3)], 1)[s].astype(float)
            sat.append(((cc <= 26) | (cc >= 1224)).any(1)); eqa.append(1e3 * (d['iq'] - d['iqr'])[s])
            th = d['th'][s]; thm = 2 * np.pi * (d['x'][s] % 16384) / 16384
            X = np.column_stack([harm(th, range(1, 13)), harm(thm, range(1, 9))[:, 1:]])
            for k, y in (('iq', 1e3 * d['iq']), ('iqr', 1e3 * d['iqr']), ('idet', 1e3 * d['idet']), ('iacc', 1e3 * d['ia']), ('il', 1e3 * d['il']), ('ifr', 1e3 * d['ifr']), ('eq', 1e3 * (d['iq'] - d['iqr'])), ('id', 1e3 * d['id']), ('w', d['w'][s] * 0 + d['w'][s] / (2 * np.pi)) ):
                y = y[s] if len(y) == len(s) else y
                c, r = fit(y, X); per = y - r - c[0]
                a = P.setdefault(k, [0, 0, 0]); a[0] += np.sum(per ** 2); a[1] += np.sum(r ** 2); a[2] += len(y)
                if k in MH:
                    cm = c[25:]; MH[k] += np.hypot(cm[0::2], cm[1::2]) * len(y)
        sat = np.concatenate(sat); eqa = np.concatenate(eqa); n = len(sat)
        print('v %+6.2f: cc at limit %.1f %% of samples; e_q rms at limit %s, else %.0f' % (v, 100 * sat.mean(), '%.0f' % np.sqrt(np.mean(eqa[sat] ** 2)) if sat.any() else '-', np.sqrt(np.mean(eqa[~sat] ** 2))))
        print('   periodic / rest rms: ' + ', '.join('%s %.0f/%.0f' % (k, np.sqrt(a[0] / a[2]), np.sqrt(a[1] / a[2])) if k != 'w' else 'w %.3f/%.3f rev/s' % (np.sqrt(a[0] / a[2]), np.sqrt(a[1] / a[2])) for k, a in P.items()))
        print('   mech harmonics 1..8 amp: ' + ' | '.join('%s %s' % (k, ' '.join(('%.3f' if k == 'w' else '%.0f') % x for x in MH[k] / n)) for k in MH))
