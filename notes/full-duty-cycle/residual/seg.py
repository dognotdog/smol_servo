# seg.py: constant-speed segments of the fdcu logs, with all trace columns. segs(board) -> list of dict(run, cal, v, d (trace dict), s (mask))
import sys, re, numpy as np
N = '/Users/dog/Documents/electronics/stm32-nema17-servo/notes'
sys.path.insert(0, N + '/full-duty-cycle'); from tt import parse
NP = {2: 4, 1: 50}
def segs(b, log=None):
    L = log or '%s/board%d-fdcu-2026-12-06.log' % (N, b)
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
    T = parse(L); EV = [e[:2] for e in EV if e[2]]; assert len(EV) == len(T)
    out = []; widx = {}
    for (rn, ev), d in zip(EV, T):
        if rn not in AM: continue
        wi = widx.get(rn, 0) + 1; widx[rn] = wi
        dt = d['dt'] * 1e-3; t = np.arange(len(d['w'])) * dt; d['t'] = t
        tc = [te for te, v in ev] + [t[-1] + dt]
        for i, (te, v) in enumerate(ev):
            vp = ev[i - 1][1] if i else 0.0
            s = (t >= te + abs(v - vp) / AM[rn] + 0.3) & (t < tc[i + 1])
            if s.sum() < 5 or v == 0: continue
            out.append(dict(run=rn, cal=CAL[rn], v=v, win=wi, d=d, s=s))
    return out
def fit(y, X):
    c, *_ = np.linalg.lstsq(X, y, rcond=None); r = y - X @ c; return c, r
def harm(th, ks):
    return np.column_stack([np.ones_like(th)] + [f(k * th) for k in ks for f in (np.cos, np.sin)])
