# probe_ana.py <log> [run index]: speed staircase per level (board times of the foc_speed commands): speed mean and sd, peak |w - w_set|, |cc - 625| max and p99 (all terminals, both samples),
# the fraction of samples with a terminal at the cc limit (<= 30 or >= 1220), i_q mean, i_d rms.
import sys, re, numpy as np
import os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); from tt import parse
L = sys.argv[1]; k = int(sys.argv[2]) if len(sys.argv) > 2 else -1
EV = []; cur = None; t0 = None
for l in open(L, errors='replace'):
    m = re.search(r'^\S+ ([0-9.]+) foc: trace: 1536 samples, each [0-9.]+ ms, start', l)
    if m: t0 = float(m.group(1)); cur = []; EV.append(cur); continue
    m = re.search(r'^DBG ([0-9.]+) process_line: foc_speed (\S+)', l)
    if m and cur is not None: cur.append((float(m.group(1)) - t0, float(m.group(2))))
T = parse(L); d = T[k]; ev = EV[k]
dt = d['dt'] * 1e-3; t = np.arange(len(d['w'])) * dt; w = d['w'] / (2 * np.pi)
cc = np.concatenate([np.stack([d['cc0_%d' % p], d['cc1_%d' % p]], 1) for p in range(3)], 1).astype(float)
dev = np.abs(cc - 625).max(1); lim = ((cc <= 30) | (cc >= 1220)).any(1)
print('samples %d, %.1f s' % (len(t), t[-1]))
tc = [te for te, v in ev] + [t[-1] + dt]
for i, (te, v) in enumerate(ev):
    s = (t >= te + 0.6) & (t < tc[i + 1])
    if s.sum() < 5: continue
    print('set %5.1f rev/s: w %6.2f sd %.2f, max |w - set| %.2f rev/s | |cc-625| max %3.0f p99 %3.0f p50 %3.0f | at limit %4.1f %% | i_q %+.3f A, i_d rms %.3f A' % (
        v, w[s].mean(), w[s].std(), np.abs(w[s] - v).max(), dev[s].max(), np.percentile(dev[s], 99), np.percentile(dev[s], 50), 100 * lim[s].mean(), d['iq'][s].mean(), np.sqrt(np.mean(d['id'][s] ** 2))))
