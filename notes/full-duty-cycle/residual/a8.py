# a8 (board 2): the dq error that the state offset steps give in a weighted LS current estimate [i1, i2, b] (weights: both 2, one sample 1), as el. angle harmonics; compared to the observed i_d, e_q harmonics.
import numpy as np, sys
from seg import segs, fit, harm
sys.path.insert(0, '/Users/dog/Documents/electronics/stm32-nema17-servo/notes/full-duty-cycle'); from tt import KC
S = [g for g in segs(2) if g['run'] != 'warm']
for v in (24.0, 51.0, -51.0):
    G = [g for g in S if g['v'] == v]
    cat = lambda k: np.concatenate([g['d'][k][g['s']] for g in G])
    th = cat('th'); idd = cat('id'); iq = cat('iq'); i1 = idd * np.cos(th) - iq * np.sin(th); i2 = idd * np.sin(th) + iq * np.cos(th)
    OK = np.array([cat('ok_%d' % p).astype(int) for p in range(3)]).T
    D = np.zeros(OK.shape)
    for p in range(3):
        z = 1e3 * cat('z%d' % p); ok = OK[:, p]
        X = np.column_stack([1e3 * i1, 1e3 * i2] + [(ok == st).astype(float) for st in (3, 1, 2)]); c, _ = fit(z, X)
        off = {3: c[2], 1: c[3], 2: c[4]}; D[:, p] = np.vectorize(off.get)(ok)
    D -= D.mean(0)
    H = np.column_stack([KC, np.ones(3)])
    e1 = np.zeros(len(th)); e2 = np.zeros(len(th))
    for n in range(len(th)):
        w = np.where(OK[n] == 3, 2.0, np.where(OK[n] > 0, 1.0, 0.0))
        A = H.T @ (w[:, None] * H); g = H.T @ (w * D[n]); x = np.linalg.solve(A, g); e1[n], e2[n] = x[0], x[1]
    ed = e1 * np.cos(th) + e2 * np.sin(th); eq = -e1 * np.sin(th) + e2 * np.cos(th)
    Xh = harm(th, range(1, 13))
    def hc(y):
        c, _ = fit(y, Xh); return c[1::2] - 1j * c[2::2]
    pd, pq = hc(ed), hc(eq); od, oq = hc(1e3 * idd), hc(1e3 * (iq - cat('iqr')))
    print('v %+5.1f: predicted from offset steps rms d %.0f q %.0f mA' % (v, np.sqrt(np.mean(ed ** 2)), np.sqrt(np.mean(eq ** 2))))
    for k in (1, 2, 3, 4, 6):
        print('   %dx: predicted d %3.0f q %3.0f | observed d %3.0f q %3.0f | phase diff d %+4.0f q %+4.0f deg' % (k, abs(pd[k-1]), abs(pq[k-1]), abs(od[k-1]), abs(oq[k-1]), np.degrees(np.angle(od[k-1] / pd[k-1])), np.degrees(np.angle(oq[k-1] / pq[k-1]))))
