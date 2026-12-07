# fdcu_ana.py <log>: table on/off comparison with the full-duty cycle (runfd.sh runs warm, on1, off1, off2, on2).
# Per window and constant-speed segment (from the ramp end + 0.3 s): speed sd, mean speed error, i_q - i_q_ref rms, i_d rms.
# Per window: i_q - i_q_ref rms and i_d rms over the samples with |cc - 625| >= 500 (high duty) and < 300 (low duty).
# Summary: mean of the on runs and of the off runs, change on - off in % of off, and the spread (max of |on1 - on2|, |off1 - off2|) in % of off.
import sys, re, numpy as np, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); from tt import parse
L = sys.argv[1]
EV = []; cur = None; run = None; AM = {}; CAL = {}
for l in open(L, errors='replace'):
    m = re.search(r'firmware setting: (\S+) .*a_max ([0-9.]+), cal_use (\d)', l)
    if m: run = m.group(1); AM[run] = float(m.group(2)); CAL[run] = int(m.group(3))
    m = re.search(r'^\S+ ([0-9.]+) foc: trace: 1536 samples, each [0-9.]+ ms, start', l)
    if m:
        if EV and not EV[-1][2]: EV.pop()
        t0 = float(m.group(1)); cur = []; EV.append([run, cur, False]); continue
    if 'process_line: foc_dump' in l and EV: EV[-1][2] = True
    m = re.search(r'^DBG ([0-9.]+) process_line: foc_speed (\S+)', l)
    if m and cur is not None: cur.append((float(m.group(1)) - t0, float(m.group(2))))
T = parse(L); EV = [e[:2] for e in EV if e[2]]; assert len(EV) == len(T), (len(EV), len(T))
R = {}  # key -> {run: value}
POOL = {}  # run -> {class: [eq, id] sample lists}, all windows
def put(k, rn, v): R.setdefault(k, {})[rn] = v
widx = {}
for (rn, ev), d in zip(EV, T):
    if rn not in AM: continue
    wi = widx.get(rn, 0) + 1; widx[rn] = wi; W = 'W%d' % wi
    dt = d['dt'] * 1e-3; t = np.arange(len(d['w'])) * dt; w = d['w'] / (2 * np.pi)
    cc = np.concatenate([np.stack([d['cc0_%d' % p], d['cc1_%d' % p]], 1) for p in range(3)], 1).astype(float)
    dev = np.abs(cc - 625).max(1); eq = 1e3 * (d['iq'] - d['iqr']); idd = 1e3 * d['id']
    rms = lambda x: np.sqrt(np.mean(x ** 2)) if len(x) > 5 else np.nan
    put((W, 'all', 'i_q err rms, |cc-625| >= 500'), rn, rms(eq[dev >= 500])); put((W, 'all', 'i_d rms, |cc-625| >= 500'), rn, rms(idd[dev >= 500]))
    put((W, 'all', 'i_q err rms, |cc-625| < 300'), rn, rms(eq[dev < 300])); put((W, 'all', 'i_d rms, |cc-625| < 300'), rn, rms(idd[dev < 300]))
    for cl, sel in (('|cc-625| >= 500', dev >= 500), ('300 <= |cc-625| < 500', (dev >= 300) & (dev < 500)), ('|cc-625| < 300', dev < 300)):
        P = POOL.setdefault(rn, {}).setdefault(cl, [[], []]); P[0].append(eq[sel]); P[1].append(idd[sel])
    tc = [te for te, v in ev] + [t[-1] + dt]; seen = {}
    for i, (te, v) in enumerate(ev):
        vp = ev[i - 1][1] if i else 0.0
        s = (t >= te + abs(v - vp) / AM[rn] + 0.3) & (t < tc[i + 1])
        if s.sum() < 5 or v == 0: continue
        n = seen.get(v, 0) + 1; seen[v] = n; S = 'set %+g #%d' % (v, n)
        put((W, S, 'speed sd'), rn, w[s].std()); put((W, S, 'speed err mean'), rn, w[s].mean() - v)
        put((W, S, 'i_q err rms'), rn, rms(eq[s])); put((W, S, 'i_d rms'), rn, rms(idd[s]))
runs = [r for r in widx if r != 'warm']; on = [r for r in runs if CAL[r] == 1]; of = [r for r in runs if CAL[r] == 0]
print('runs: on %s, off %s, a_max %s' % (on, of, sorted(set(AM.values()))))
print('%-4s %-12s %-30s %9s %9s %7s %7s' % ('win', 'segment', 'metric', 'on', 'off', 'chg %', 'spr %'))
for (W, S, K), v in R.items():
    if not all(r in v for r in on + of): continue
    a = np.mean([v[r] for r in on]); b = np.mean([v[r] for r in of])
    spr = max(abs(v[on[0]] - v[on[-1]]), abs(v[of[0]] - v[of[-1]]))
    if K == 'speed err mean':
        print('%-4s %-12s %-30s %+9.3f %+9.3f %7s %7s   (rev/s, spread %.3f)' % (W, S, K, a, b, '', '', spr))
    else:
        u = 1 if 'speed' in K else 0
        f = '%9.3f %9.3f' if u else '%9.0f %9.0f'
        print(('%-4s %-12s %-30s ' + f + ' %+7.0f %7.0f%s') % (W, S, K, a, b, 100 * (a - b) / b, 100 * spr / b, '  *' if abs(a - b) > spr else ''))
print('\npooled over all windows, per run (mA rms): i_q - i_q_ref / i_d, sample count')
for cl in ('|cc-625| >= 500', '300 <= |cc-625| < 500', '|cc-625| < 300'):
    line = '%-22s' % cl
    for r in on + of:
        a = np.concatenate(POOL[r][cl][0]); b = np.concatenate(POOL[r][cl][1])
        line += ' %s %3.0f/%3.0f (%d)' % (r, np.sqrt(np.mean(a ** 2)), np.sqrt(np.mean(b ** 2)), len(a))
    print(line)
