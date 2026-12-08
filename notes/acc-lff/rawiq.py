"""Raw dq current from the trace terminal columns z_0..z_2 and th_m, against the filter i_q, i_d. usage: rawiq.py <log> [2|3]
2-phase: z_a = i1 + b, z_c = i2 + b, z_s = -(i1 + i2) + b. 3-phase: Clarke vectors. i_dq = R(-theta) i. Only samples with all 3 terminals ok."""
import sys, re, numpy as np
L = open(sys.argv[1], errors='replace').read().replace('\r', '').split('\n')
ph = int(sys.argv[2]) if len(sys.argv) > 2 else 2
rows = []; fw = None; D = []
for l in L:
    m = re.match(r'### \S+ firmware setting: (\S+)', l)
    if m: fw = m.group(1)
    if 'foc: trace: 1536 samples' in l: D.append((fw, {}))
    m = re.search(r'foc: trace +(\d+) (.*)$', l)
    if m and D:
        v = m.group(2).split()
        if len(v) >= 21:
            try: D[-1][1][int(m.group(1))] = [float(x) for x in v[:21]]
            except ValueError: pass
for perm in ([0, 1, 2], [0, 2, 1], [1, 0, 2], [1, 2, 0], [2, 0, 1], [2, 1, 0]) if ph == 2 else ([0, 1, 2],):
    out = []
    for fw, d in D:
        if len(d) < 1000: continue
        a = np.array([d[i] for i in sorted(d)])
        iq, idd, z, cc, th = a[:, 4], a[:, 11], a[:, 12:15], a[:, 15:18].astype(np.int64), a[:, 20] * 2 * np.pi / 2 ** 24
        ok = np.all(((cc >> 22) & 3) != 0, axis=1)
        if ph == 2:
            ta, ts, tc = perm
            K = np.zeros((3, 3)); K[ta] = [1, 0, 1]; K[tc] = [0, 1, 1]; K[ts] = [-1, -1, 1]
        else:
            K = np.array([[1, 0, 1], [-0.5, 0.8660254, 1], [-0.5, -0.8660254, 1]])
        sol = np.linalg.solve(K, z.T).T          # i1, i2, b
        c, s = np.cos(th), np.sin(th)
        rd = c * sol[:, 0] + s * sol[:, 1]; rq = -s * sol[:, 0] + c * sol[:, 1]
        k = ok & (np.abs(iq) > 0.0)
        A = np.c_[iq[k], np.ones(k.sum())]
        g, *_ = np.linalg.lstsq(A, rq[k], rcond=None)
        A2 = np.c_[idd[k], np.ones(k.sum())]
        gd, *_ = np.linalg.lstsq(A2, rd[k], rcond=None)
        out.append((fw, g[0], g[1], np.corrcoef(iq[k], rq[k])[0, 1], gd[0], gd[1], k.mean()))
    o = np.array([x[1:] for x in out])
    print('perm', perm, 'raw i_q / filter i_q slope median %.3f (%.3f-%.3f), offset %.3f A, corr %.3f | raw i_d / filter i_d slope %.3f, offset %.3f A | ok %.2f' % (
        np.median(o[:, 0]), o[:, 0].min(), o[:, 0].max(), np.median(o[:, 1]), np.median(o[:, 2]), np.median(o[:, 3]), np.median(o[:, 4]), np.median(o[:, 5])))
