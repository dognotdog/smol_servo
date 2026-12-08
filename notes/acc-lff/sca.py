"""Speed-change analysis for gen_acc.py cases (fast and slow sets). usage: sca.py <log> [--sim <tag>] [--json out]
Per case: the change v1 -> v2 (the acceleration phase with |v| > 1 rev/s before and after it) and the 30 ms after it.
e = x_ref - x (counts, 16384 per rev). Signed means have the sign of the acceleration (+: x behind x_ref).
fb = i_q_ref minus the feedforward parts (i_acc + i_det + i_fric + i_load). lag: the shift of i_q_ref that fits i_q best in the change."""
import re, sys, json
import numpy as np
CPT = 16384
APK = {'fast': 2000.0, 'slow': 300.0}
LABS = ['%s C %d' % (s, i) for s in ('fast', 'slow') for i in range(1, 6)]
def load(path):
    L = open(path, errors='replace').read().replace('\r', '').split('\n')
    sim = not any(l.startswith('### ') for l in L)
    fw = 'sim' if sim else None; lab = None; D = []; cur = None; nsim = 0
    for l in L:
        m = re.match(r'### \S+ firmware setting: (\S+)', l)
        if m: fw = m.group(1)
        m = re.match(r'### [0-9.]+ s: say (\w+ C \d)', l)
        if m: lab = m.group(1)
        m = re.search(r'foc: trace: \d+ samples, each ([0-9.]+) ms: index', l)
        if m:
            if sim:
                cur = {'fw': fw, 'lab': LABS[nsim % 10], 'run': nsim // 10, 'r': {}}; nsim += 1; D.append(cur)
            if cur is not None: cur['dt'] = float(m.group(1)) * 1e-3
            continue
        if not sim and re.match(r'### [0-9.]+ s: send foc_dump', l): cur = {'fw': fw, 'lab': lab, 'r': {}}; D.append(cur); continue
        m = re.search(r'foc: trace +(\d+) (.*)$', l)
        if m and cur is not None and 'dt' in cur:
            v = m.group(2).split()
            if len(v) >= 12:
                try: cur['r'][int(m.group(1))] = [float(x) for x in v[:12]]
                except ValueError: pass
        if not sim and l.startswith('### ') and 'send' in l and 'foc_dump' not in l: cur = None
    out = []
    for d in D:
        if len(d['r']) < 1000 or not d.get('lab'): continue
        idx = sorted(d['r']); d['a'] = np.array([d['r'][i] for i in idx]); del d['r']; out.append(d)
    return out
def phases(ar, thr):
    m = np.abs(ar) > thr; r = []; i = 0
    while i < len(m):
        if m[i]:
            j = i
            while j < len(m) and m[j]: j += 1
            r.append((i, j)); i = j
        else: i += 1
    return r
def case(d):
    a = d['a']; dt = d['dt']; xr, x, w, iqr, iq, J, enc, ia, idt, ifr, kl, idd = a.T; n = len(xr)
    apk = APK[d['lab'].split()[0]]
    vr = np.gradient(xr, dt) / CPT; ar = np.convolve(np.gradient(vr, dt), np.ones(5) / 5, 'same')
    ph = phases(ar, 0.25 * apk)
    # merge phases split by noise (gap < 1 ms)
    mg = []
    for p in ph:
        if mg and (p[0] - mg[-1][1]) * dt < 1e-3: mg[-1] = (mg[-1][0], p[1])
        else: mg.append(p)
    k5 = max(5, int(0.002 / dt))
    ch = [(i, j) for i, j in mg if i >= k5 and j + k5 < n and abs(vr[i - k5]) > 1.0 and abs(vr[j + k5]) > 1.0]
    if len(ch) != 1: return None
    i0, i1 = ch[0]; i2 = min(i1 + int(0.030 / dt), n)
    if i2 - i1 < int(0.029 / dt): return None
    sg = np.sign(ar[i0:i1].mean()); e = xr - x; fb = iqr - (ia + idt + ifr + kl)
    k20 = int(0.020 / dt); pre = e[max(0, i0 - k20):i0]
    s = slice(i0, i1); s2 = slice(i1, i2)
    lags = np.arange(-200, 1001, 10)
    t = np.arange(n) * dt
    lg = [np.sqrt(np.mean((np.interp(t[s] - q * 1e-6, t, iqr) - iq[s]) ** 2)) for q in lags]
    # whole case: from the first acceleration phase to 30 ms after the last phase
    sa = slice(mg[0][0], min(mg[-1][1] + int(0.030 / dt), n))
    return {'lab': d['lab'], 'fw': d['fw'], 'v1': float(vr[i0 - k5]), 'v2': float(vr[i1 + k5]), 'tch': float((i1 - i0) * dt),
            'e_rms': float(np.sqrt(np.mean(e[s] ** 2))), 'e_max': float(np.abs(e[s]).max()), 'e_mean': float(sg * e[s].mean()),
            'a_rms': float(np.sqrt(np.mean(e[s2] ** 2))), 'a_max': float(np.abs(e[s2]).max()), 'a_mean': float(sg * e[s2].mean()),
            'pre_rms': float(np.sqrt(np.mean(pre ** 2))) if len(pre) > 5 else None,
            'case_max': float(np.abs(e[sa]).max()), 'fb_rms': float(np.sqrt(np.mean(fb[s] ** 2))),
            'dq_rms': float(np.sqrt(np.mean((iq - iqr)[s] ** 2))), 'dq_mean': float(sg * (iq - iqr)[s].mean()),
            'id_rms': float(np.sqrt(np.mean(idd[s] ** 2))), 'lag_us': int(lags[int(np.argmin(lg))]),
            'iqr_max': float(np.abs(iqr[sa]).max()), 'jj': float(J[s].mean())}
K = ['e_rms', 'e_max', 'e_mean', 'a_rms', 'a_max', 'pre_rms', 'case_max', 'fb_rms', 'dq_rms', 'id_rms', 'lag_us', 'iqr_max']
if __name__ == '__main__':
    a = sys.argv[1:]; js = None; tag = None
    if '--json' in a: i = a.index('--json'); js = a[i + 1]; a = a[:i] + a[i + 2:]
    if '--sim' in a: i = a.index('--sim'); tag = a[i + 1]; a = a[:i] + a[i + 2:]
    R = []
    for p in a:
        for d in load(p):
            r = case(d)
            if r is None: print('  no change found:', p.split('/')[-1], d['fw'], d['lab']); continue
            if tag: r['fw'] = tag
            R.append(r)
    for r in R:
        print('%-8s %-9s %5.1f->%5.1f %5.1f ms | change e rms %5.2f max %5.1f mean %+6.2f | after rms %5.2f max %5.1f | pre %s | case max %5.1f | fb %.3f dq %.3f id %.3f A | lag %4d us | iqr max %.2f' % (
            r['fw'], r['lab'], r['v1'], r['v2'], r['tch'] * 1e3, r['e_rms'], r['e_max'], r['e_mean'], r['a_rms'], r['a_max'],
            '%5.2f' % r['pre_rms'] if r['pre_rms'] is not None else '  -  ', r['case_max'], r['fb_rms'], r['dq_rms'], r['id_rms'], r['lag_us'], r['iqr_max']))
    print('means per setting and set:')
    for fw in sorted(set(r['fw'] for r in R), key=lambda f: [r['fw'] for r in R].index(f)):
        for st in ('fast', 'slow'):
            S = [r for r in R if r['fw'] == fw and r['lab'].startswith(st)]
            if not S: continue
            m = {k: np.nanmean([np.nan if r[k] is None else r[k] for r in S]) for k in K}
            print('  %-8s %s n %2d | change e rms %5.2f max %5.1f mean %+6.2f | after rms %5.2f max %5.1f | pre %5.2f | case max %5.1f | fb %.3f dq %.3f id %.3f | lag %4.0f us | iqr max %.2f' % (
                fw, st, len(S), m['e_rms'], m['e_max'], np.mean([r['e_mean'] for r in S]), m['a_rms'], m['a_max'], m['pre_rms'], m['case_max'], m['fb_rms'], m['dq_rms'], m['id_rms'], m['lag_us'], max(r['iqr_max'] for r in S)))
    if js: json.dump(R, open(js, 'w'))
