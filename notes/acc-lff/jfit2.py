"""J/k_t from the encoder in the speed-change traces (sca.py format). usage: jfit2.py <log> [--sim tag] [--plant b|a]
Per case: the encoder acceleration alpha (second difference of enc, then the same triangular smoothing as the current)
against i_net = i_q - i_det - i_fric, with a constant and a speed term. Regression alpha = k i_net + c + d w (alpha on the current:
the encoder quantization noise is in alpha, not in the regressor). J/k_t = 1 / k, relative to the model J_0 / k_t.
Time shift scan of the current against enc (enc is older than i_q): best residual. Window: from the first move sample to the end of the move."""
import sys, os, numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sca
CPT = 16384
a = sys.argv[1:]
tag = None; plant = 'b'
SPLIT = '--split' in a
POLY = '--poly' in a
a = [x for x in a if x != '--poly']
a = [x for x in a if x != '--split']
if '--sim' in a: i = a.index('--sim'); tag = a[i + 1]; a = a[:i] + a[i + 2:]
if '--plant' in a: i = a.index('--plant'); plant = a[i + 1]; a = a[:i] + a[i + 2:]
# model J_0 / k_t (A per rad/s^2): from the trace i_acc / (J/J_0) against the reference acceleration (per case)
def tri(y, n):
    k = np.convolve(np.ones(n), np.ones(n)); k /= k.sum()
    return np.convolve(y, k, 'same')
def fit(d):
    A = d['a']; dt = d['dt']; xr, x, w, iqr, iq, J, enc, ia, idt, ifr, kl, idd = A.T
    n = len(xr); t = np.arange(n) * dt
    vr = np.gradient(xr, dt) / CPT; mv = np.abs(vr) > 0.05
    if not mv.any(): return None
    nb = max(3, int(round(0.0008 / dt)))                       # triangle of 2 nb - 1 samples (approx. 1.6 ms)
    i0 = np.argmax(mv) + 2 * nb; i1 = n - np.argmax(mv[::-1]) + 4 * nb
    i0 = max(i0 - 6 * nb, 4 * nb); i1 = min(i1, n - 4 * nb)
    s = slice(i0, i1)
    al = np.zeros(n); al[1:-1] = (enc[2:] - 2 * enc[1:-1] + enc[:-2]) / dt ** 2 * 2 * np.pi / CPT
    ar = np.zeros(n); ar[1:-1] = (xr[2:] - 2 * xr[1:-1] + xr[:-2]) / dt ** 2 * 2 * np.pi / CPT
    als = tri(al, nb); ars = tri(ar, nb)
    g0 = np.dot((ia / J)[s], ars[s]) / np.dot(ars[s], ars[s])  # model A per rad/s^2 at J_0
    inet = iq - idt - ifr
    best = None
    for sh in np.arange(-400, 801, 20) * 1e-6:
        ii = tri(np.interp(t - sh, t, inet), nb)
        mot = (ii * w > 0)[s]
        ws = w[s] / 40.0
        F = np.c_[np.ones(i1 - i0), ws, ws ** 2, ws ** 3, np.tanh(ws * 40.0 / 3.0)] if POLY else np.c_[np.ones(i1 - i0), w[s]]
        M = np.c_[ii[s] * mot, ii[s] * ~mot, F] if SPLIT else np.c_[ii[s], F]
        c, *_ = np.linalg.lstsq(M, als[s], rcond=None)
        r = np.sqrt(np.mean((als[s] - M @ c) ** 2))
        if best is None or r < best[0]: best = (r, sh, c)
    r, sh, c = best
    # acceleration only from the model current: the same fit with the reference (check of the method: 1.0)
    return dict(jb=(1.0 / (c[1] * g0)) if SPLIT else np.nan, jk=1.0 / (c[0] * g0), sh=sh * 1e6, res=r / (2 * np.pi), jf=float(J[s].mean()), lab=d['lab'], fw=d['fw'],
                imax=float(np.abs(iq[s]).max()), wmax=float(np.abs(w[s]).max() / (2 * np.pi)))
R = []
for p in a:
    for d in sca.load(p):
        r = fit(d)
        if r is None: continue
        if tag: r['fw'] = tag
        R.append(r)
for r in R:
    print('%-8s %-9s J/k_t rel %5.3f  shift %+5.0f us  res %6.1f rev/s^2  filter J/J0 %.2f  |i_q| max %.2f A  |w| max %.1f rev/s' % (
        r['fw'], r['lab'], r['jk'], r['sh'], r['res'], r['jf'], r['imax'], r['wmax']))
print('median per setting and set:')
for fw in sorted(set(r['fw'] for r in R), key=lambda f: [r['fw'] for r in R].index(f)):
    for st in ('fast', 'slow'):
        S = [r for r in R if r['fw'] == fw and r['lab'].startswith(st)]
        if S and SPLIT: print('  %-8s %s n %2d  motoring J/k_t median %.3f (%.3f-%.3f), braking median %.3f (%.3f-%.3f)' % (fw, st, len(S), np.median([r['jk'] for r in S]), min(r['jk'] for r in S), max(r['jk'] for r in S), np.median([r['jb'] for r in S]), min(r['jb'] for r in S), max(r['jb'] for r in S)))
        elif S: print('  %-8s %s n %2d  J/k_t rel median %.3f (%.3f-%.3f)  shift median %+4.0f us  filter J/J0 %.2f' % (
            fw, st, len(S), np.median([r['jk'] for r in S]), min(r['jk'] for r in S), max(r['jk'] for r in S), np.median([r['sh'] for r in S]), np.mean([r['jf'] for r in S])))
