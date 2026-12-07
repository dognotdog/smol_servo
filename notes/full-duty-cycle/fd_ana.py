# fd_ana.py <log> <run name>: full-duty cycle, per window: |cc - 625| max and p99 (all terminals, both samples), time with a terminal outside cc 409..857 (one valid sample)
# and with |cc - 625| >= 500, the speed range, and per segment with a constant set speed (from the ramp end + 0.3 s, a_max of the run label): mean speed, speed sd, i_q - i_q_ref rms.
import sys, re, numpy as np
import os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); from tt import parse
L, RUN = sys.argv[1], sys.argv[2]
EV = []; cur = None; run = None
for l in open(L, errors='replace'):
    m = re.search(r'firmware setting: (\S+)', l)
    if m: run = m.group(1)
    m = re.search(r'firmware setting: %s .*a_max ([0-9.]+)' % re.escape(RUN), l)
    if m: AM = float(m.group(1))
    m = re.search(r'^\S+ ([0-9.]+) foc: trace: 1536 samples, each [0-9.]+ ms, start', l)
    if m:
        if EV and not EV[-1][2]: EV.pop()  # the last trace had no dump
        t0 = float(m.group(1)); cur = []; EV.append([run, cur, False]); continue
    if 'process_line: foc_dump' in l and EV: EV[-1][2] = True
    m = re.search(r'^DBG ([0-9.]+) process_line: foc_speed (\S+)', l)
    if m and cur is not None: cur.append((float(m.group(1)) - t0, float(m.group(2))))
T = parse(L); EV = [e[:2] for e in EV if e[2]]; assert len(EV) == len(T), (len(EV), len(T))
for (rn, ev), d in zip(EV, T):
    if rn != RUN: continue
    dt = d['dt'] * 1e-3; t = np.arange(len(d['w'])) * dt; w = d['w'] / (2 * np.pi)
    cc = np.concatenate([np.stack([d['cc0_%d' % p], d['cc1_%d' % p]], 1) for p in range(3)], 1).astype(float)
    dev = np.abs(cc - 625).max(1); one = ((cc < 409) | (cc > 857)).any(1)
    print('window: speeds %s | |cc-625| max %3.0f p99 %3.0f (cc %3.0f..%4.0f) | one-sample time %4.1f %%, |cc-625| >= 500: %4.1f %% | w %.2f..%.2f rev/s' % (
        ' '.join('%g' % v for te, v in ev), dev.max(), np.percentile(dev, 99), cc.min(), cc.max(), 100 * one.mean(), 100 * (dev >= 500).mean(), w.min(), w.max()))
    tc = [te for te, v in ev] + [t[-1] + dt]
    for i, (te, v) in enumerate(ev):
        vp = ev[i - 1][1] if i else 0.0
        s = (t >= te + abs(v - vp) / AM + 0.3) & (t < tc[i + 1])
        if s.sum() < 5 or v == 0: continue
        print('   set %+6.2f: w %+6.2f sd %.2f | |cc-625| max %3.0f | i_q - i_q_ref rms %3.0f mA' % (v, w[s].mean(), w[s].std(), dev[s].max(), 1e3 * np.sqrt(np.mean((d['iq'][s] - d['iqr'][s]) ** 2))))
