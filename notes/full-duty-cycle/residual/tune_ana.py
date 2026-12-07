# tune_ana.py <board> <log>: per run (setting variant) and speed: e_q rms, i_d rms, speed sd, the main angle harmonics; standstill e_x rms; loop end max.
# Board 2: 6x i_q/i_q_ref gain and phase, e_q 6x, i_d 6x, i_d 3x. Board 1: mech 1x (per trace, mean |coef|): encoder position ripple, i_d, e_q; el. 4x e_q.
import sys, re, numpy as np
from seg import segs, fit, harm, NP
b = int(sys.argv[1]); L = sys.argv[2]
S = segs(b, L)
runs = []; st = {}; le = {}; cur = None
for l in open(L, errors='replace'):
    m = re.search(r'firmware setting: (\S+) ', l)
    if m: cur = m.group(1); runs.append(cur)
    m = re.search(r'foc: 2\.\d+ s position: .* e_x mean [-0-9.]+ rms ([0-9.]+) max ([0-9.]+) counts', l)
    if m and cur and cur not in st: st[cur] = (float(m.group(1)), float(m.group(2)))
    m = re.search(r'loop end after the wrap: min [0-9.]+ mean ([0-9.]+) max ([0-9.]+) us', l)
    if m and cur: le[cur] = (float(m.group(1)), float(m.group(2)))
print('run      standstill e_x rms/max (counts)  loop end mean/max (us)')
for r in runs: print('%-8s %5.2f / %5.2f                    %s' % (r, *st.get(r, (np.nan, np.nan)), '%.2f / %.2f' % le[r] if r in le else '-'))
speeds = sorted(set(g['v'] for g in S), key=lambda v: (abs(v), v))
for v in speeds:
    print('\nspeed %+g' % v)
    for r in runs:
        G = [g for g in S if g['v'] == v and g['run'] == r]
        if not G: continue
        cat = lambda k: np.concatenate([g['d'][k][g['s']] for g in G])
        th = cat('th'); eq = 1e3 * (cat('iq') - cat('iqr')); ed = 1e3 * cat('id'); w = cat('w') / (2 * np.pi)
        sdw = np.sqrt(np.mean(np.concatenate([(g['d']['w'][g['s']] / (2 * np.pi) - v) ** 2 for g in G])))
        line = '  %-8s e_q %4.0f i_d %4.0f speed rms err %.3f |' % (r, np.sqrt(np.mean(eq ** 2)), np.sqrt(np.mean(ed ** 2)), sdw)
        X = harm(th, range(1, 13))
        hc = lambda y: (lambda c: c[1::2] - 1j * c[2::2])(fit(y, X)[0])
        if b == 2:
            q, rr, d_, e_ = hc(1e3 * cat('iq')), hc(1e3 * cat('iqr')), hc(ed), hc(eq)
            g6 = q[5] / rr[5]
            line += ' 6x: iq/iqr %.2f @%+4.0f, e_q %3.0f, i_d %3.0f | 3x: i_d %3.0f e_q %3.0f' % (abs(g6), np.degrees(np.angle(g6)) * np.sign(v), abs(e_[5]), abs(d_[5]), abs(d_[2]), abs(e_[2]))
        else:
            A = {'pos': [], 'id': [], 'eq': [], 'iqr': []}
            for g in G:
                d = g['d']; s = g['s']; t = d['t'][s]; x = d['x'][s]; thm = 2 * np.pi * (x % 16384) / 16384
                cols = [np.ones_like(t), t, np.cos(thm), np.sin(thm), np.cos(2 * thm), np.sin(2 * thm)] + [f(k * 50 * thm) for k in range(1, 5) for f in (np.cos, np.sin)]
                Xm = np.column_stack(cols)
                for k, y in (('pos', d['enc'][s] / 16384 * 360), ('id', 1e3 * d['id'][s]), ('eq', 1e3 * (d['iq'] - d['iqr'])[s]), ('iqr', 1e3 * d['iqr'][s])):
                    c, _ = fit(y, Xm); A[k].append(np.hypot(c[2], c[3]))
            e4 = hc(eq)[3]
            line += ' mech 1x: pos %.2f deg, i_d %3.0f, e_q %3.0f, i_q_ref %3.0f | el 4x e_q %3.0f' % (np.mean(A['pos']), np.mean(A['id']), np.mean(A['eq']), np.mean(A['iqr']), abs(e4))
        print(line)
