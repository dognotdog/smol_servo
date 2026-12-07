# rev_ana.py <log>: board 1 reverse-move tests (gen_rev.py). Per run: theta0 at the FOC start, the fault (which move), and per move (forward, reverse):
# e_x max |.| (counts) in the acceleration plus 0.3 s, i_d min / max (A) in the same part, i_q_ref min / max (A), cc min / max, cruise e_x rms and i_d mean (mA).
import sys, re, os, numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); from tt import parse
L = sys.argv[1]
th = {}; flt = {}; cur = None; last = None
for l in open(L, errors='replace'):
    m = re.search(r'firmware setting: (\S+)', l)
    if m: cur = m.group(1); last = None
    m = re.search(r'foc: motor: .* theta0 ([\d.]+) deg', l)
    if m and cur: th[cur] = float(m.group(1))
    m = re.search(r'send foc_move (-?[\d.]+)', l)
    if m: last = 'fwd' if float(m.group(1)) > 0 else 'rev'
    m = re.search(r'foc: fault: (\w+ \w+)', l)
    if m and cur: flt[cur] = '%s (%s)' % (last, m.group(1))
for d in parse(L):
    r = d['run']; dt = d['dt'] * 1e-3; vr = np.gradient(d['xr'], dt) / 16384; vm = np.max(np.abs(vr)); ex = d['xr'] - d['x']
    cc = np.stack([d['cc%d_%d' % (s, p)] for s in (0, 1) for p in range(3)])
    print('%-6s theta0 %.2f  fault: %s' % (r, th.get(r, np.nan), flt.get(r, 'none')))
    for nm, sg in (('fwd', 1), ('rev', -1)):
        i = np.flatnonzero(sg * vr > 0.05)
        if len(i) == 0: print('   %s: no samples' % nm); continue
        a = i[0]; full = np.flatnonzero(sg * vr[a:] >= 0.99 * vm)
        b = a + (full[0] if len(full) else len(vr) - a); s = slice(max(0, a - 1), min(len(vr), b + int(0.3 / dt)))
        cr = np.flatnonzero(sg * vr >= 0.99 * vm); cr = cr[(cr > b + int(0.3 / dt)) & (cr < i[-1] - int(0.3 / dt))]
        cs = ('cruise e_x rms %5.1f i_d mean %+5.0f mA' % (np.sqrt(np.mean(ex[cr] ** 2)), 1e3 * d['id'][cr].mean())) if len(cr) > 10 else 'no cruise'
        print('   %s: acc e_x max %6.0f  i_d %+.2f..%+.2f A  i_q_ref %+.2f..%+.2f A  cc %4d..%4d | %s' % (nm, np.max(np.abs(ex[s])), d['id'][s].min(), d['id'][s].max(), d['iqr'][s].min(), d['iqr'][s].max(), cc[:, s].min(), cc[:, s].max(), cs))
