# tt.py <log> [np]: the per-terminal trace (21 columns). Per trace (constant speed):
#  E: the fixed-frame error vector, mean over whole electrical turns of R(th_m) (i_d, i_q - i_q_ref) (mA, deg)
#  o: the offset estimate at the trace end (mA, deg)
#  sum: the terminal sum z0+z1+z2 (all 3 valid): mean, 1x amplitude (mA) and phase against th_m (deg)
#  r_p: z_p - c_p . R(th_m) (i_d, i_q) - (mean sum)/3: mean and 1x amplitude / phase per terminal (mA, deg)
#  single: the time fraction of each terminal with one valid sample; cc range (5..95 %) per terminal
import sys, re, numpy as np
HDR = re.compile(r'foc: trace: (\d+) samples, each ([\d.]+) ms')
ROW = re.compile(r'foc: trace +(\d+) (.*)$')
def parse(path):
    out = []; cur = None; run = None
    for line in open(path, errors='replace'):
        m = re.search(r'firmware setting: (\S+)', line)
        if m: run = m.group(1)
        m = HDR.search(line)
        if m:
            cur = {'dt': float(m.group(2)), 'rows': [], 'run': run}; out.append(cur); continue
        m = ROW.search(line)
        if m and cur is not None:
            v = m.group(2).split()
            if len(v) == 21: cur['rows'].append([float(x) for x in v])
        if 'foc: trace end' in line: cur = None
    res = []
    for c in out:
        if not c['rows']: continue
        a = np.array(c['rows']); d = {'dt': c['dt'], 'run': c['run']}
        for i, k in enumerate(['xr', 'x', 'w', 'iqr', 'iq', 'jj', 'enc', 'ia', 'idet', 'ifr', 'il', 'id', 'z0', 'z1', 'z2']): d[k] = a[:, i]
        for p in range(3):
            v = a[:, 15 + p].astype(np.int64)
            d['cc0_%d' % p] = v & 2047; d['cc1_%d' % p] = (v >> 11) & 2047; d['ok_%d' % p] = v >> 22
        d['o1'] = a[:, 18]; d['o2'] = a[:, 19]; d['th'] = a[:, 20] / 16777216.0 * 2 * np.pi
        res.append(d)
    return res
KC = np.array([[1.0, 0.0], [-0.5, 0.8660254], [-0.5, -0.8660254]])
def whole_turns(th):
    u = np.unwrap(th); n = int(np.floor(abs(u[-1] - u[0]) / (2 * np.pi)))
    if n < 1: return np.ones(len(th), bool), 0
    end = np.flatnonzero(np.abs(u - u[0]) <= n * 2 * np.pi)[-1]
    m = np.zeros(len(th), bool); m[:end + 1] = True; return m, n
def h1(x, th, m):
    c = 2 * np.mean(x[m] * np.exp(-1j * th[m])); return 1e3 * abs(c), np.degrees(np.angle(c))
def ana(d):
    th = d['th']; m, nt = whole_turns(th)
    c, s = np.cos(th), np.sin(th)
    ed = d['id']; eq = d['iq'] - d['iqr']
    ea, eb = ed * c - eq * s, ed * s + eq * c
    E = 1e3 * np.array([ea[m].mean(), eb[m].mean()])
    ok = np.ones(len(th), bool)
    for p in range(3): ok &= d['ok_%d' % p] > 0
    S = d['z0'] + d['z1'] + d['z2']; mm = m & ok
    ia = d['id'] * c - d['iq'] * s; ib = d['id'] * s + d['iq'] * c
    r = {'w': np.median(d['w']) / (2 * np.pi), 'nt': nt, 'E': E, 'Emag': np.hypot(*E), 'Eang': np.degrees(np.arctan2(E[1], E[0])),
         'o': 1e3 * np.array([d['o1'][-1], d['o2'][-1]]), 'smean': 1e3 * S[mm].mean(), 's1': h1(S, th, mm), 'run': d['run'],
         'iq1': h1(eq, th - 0, m), 'id1': h1(ed, th, m)}
    r['rp'] = []; r['single'] = []; r['ccr'] = []
    for p in range(3):
        zp = d['z%d' % p] - (KC[p, 0] * ia + KC[p, 1] * ib) - S[mm].mean() / 3
        okp = d['ok_%d' % p]
        r['rp'].append((1e3 * zp[m & (okp > 0)].mean(), h1(zp, th, m & (okp > 0))))
        r['single'].append(np.mean((okp == 1) | (okp == 2)))
        cc = np.where(okp == 2, d['cc1_%d' % p], d['cc0_%d' % p])
        r['ccr'].append((np.percentile(cc[okp > 0], 5), np.percentile(cc[okp > 0], 95)))
    return r
if __name__ == '__main__':
    for d in parse(sys.argv[1]):
        r = ana(d)
        print('%-8s w %5.2f turns %3d | E %5.1f mA at %+5.0f deg | o %+6.1f %+6.1f | id1 %5.1f iq1 %5.1f | sum %+6.0f, 1x %5.1f at %+4.0f | r_p mean %s 1x %s | single %s | cc %s' % (
            r['run'], r['w'], r['nt'], r['Emag'], r['Eang'], r['o'][0], r['o'][1], r['id1'][0], r['iq1'][0], r['smean'], r['s1'][0], r['s1'][1],
            ' '.join('%+5.1f' % x[0] for x in r['rp']), ' '.join('%4.1f@%+4.0f' % x[1] for x in r['rp']),
            ' '.join('%.2f' % x for x in r['single']), ' '.join('%d-%d' % x for x in r['ccr'])))
