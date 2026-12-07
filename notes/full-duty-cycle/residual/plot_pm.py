# plot_pm.py: plots of the position-mode settings tests -> notes/plots/position-mode-2026-12-06.html (chart code and style from terminal-a-table-2026-12-05.html)
import json, os, re, sys, numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); from tt import parse
from pm_ana import analyse, ero
N = '/Users/dog/Documents/electronics/stm32-nema17-servo/notes'
TPL = open(N + '/plots/terminal-a-table-2026-12-05.html').read()
STYLE = TPL[TPL.find('<style>'):TPL.find('</style>') + 8]
JS = TPL[TPL.find('const tip'):TPL.find("chart('a'")]
COL = {'base1': 'var(--s1)', 'base2': 'var(--s1)', 'kfe1': 'var(--s2)', 'kfe3': 'var(--s3)', 'lff05': 'var(--s4)', 'lff0': 'var(--s5)'}
NAME = {'base1': 'base 1 (kf_e 0.1, l_ff 1)', 'base2': 'base 2', 'kfe1': 'kf_e 1', 'kfe3': 'kf_e 3', 'lff05': 'l_ff 0.5', 'lff0': 'l_ff 0'}
def ser(r, pts, **k):
    d = dict(name=NAME.get(r, r), color=COL.get(r, 'var(--t2)'), pts=[[round(float(a), 3), round(float(b), 3)] for a, b in pts]); d.update(k)
    if r == 'base2': d['hollow'] = 1; d['dash'] = 1
    return d
L1 = N + '/board1-pm2-2026-12-06.log'; L2 = N + '/board2-pm-2026-12-06.log'; LF = N + '/board1-pm-2026-12-06.log'
B2 = os.path.exists(L2)
def faults(L):
    o = {}; cur = None; spd = None
    for l in open(L, errors='replace'):
        m = re.search(r'firmware setting: (\S+) \(full duty pm_b\d_([\d.]+)\.txt', l)
        if m: cur = m.group(1); spd = float(m.group(2))
        if 'fault: following error' in l and cur: o.setdefault(cur, []).append(spd)
    return o
def runs_of(R):
    o = []
    for (rn, v) in R:
        if rn not in o: o.append(rn)
    return o
P = {}
R1 = analyse(L1); F1 = faults(L1)
def cruise(R, r):
    pts = []
    for (rn, v), x in R.items():
        if rn == r: pts += [(v, x['+']['rms']), (-v, x['-']['rms'])]
    return sorted(pts)
P['a'] = [ser(r, cruise(R1, r)) for r in runs_of(R1)]
# (b) one forward move at a speed level: e_x against the time from the move start
def move(L, r, lvl, t0=-0.2, t1=0.6):
    for d in parse(L):
        if d['run'] != r: continue
        dt = d['dt'] * 1e-3; vr = np.gradient(d['xr'], dt) / 16384
        if abs(np.max(np.abs(vr)) - lvl) > 0.02 * lvl: continue
        nz = np.flatnonzero(np.abs(vr) > 1e-3); a = nz[0]; b = a + np.flatnonzero(np.abs(vr[a:]) < 1e-3)[0]
        i0 = max(0, a + int(t0 / dt)); i1 = min(len(vr), b + int(t1 / dt)); ex = d['xr'] - d['x']
        return [((i - a) * dt, ex[i]) for i in range(i0, i1)]
    return None
def moves(L, rr, lvl):
    out = []
    for r in rr:
        m = move(L, r, lvl)
        if m: out.append(ser(r, m))
    return out
P['b'] = moves(L1, ['base1', 'kfe1', 'kfe3'], 4.5)
P['c'] = moves(L1, ['kfe1', 'kfe3'], 8.5)
# (d), (e) the fault of the warm run (board1-pm, reverse move to -9.25 rev/s)
f = [d for d in parse(LF) if len(d['xr']) < 1536][0]; dt = f['dt'] * 1e-3; n = len(f['xr']); i0 = n - int(0.45 / dt)
tt = [(i - n + 1) * dt for i in range(i0, n)]; ex = f['xr'] - f['x']
P['d'] = [dict(name='e_x', color='var(--s1)', pts=[[round(t, 3), round(float(ex[i]), 1)] for t, i in zip(tt, range(i0, n))])]
P['e'] = [dict(name=nm, color=c, dash=ds, pts=[[round(t, 3), round(float(f[k][i]), 3)] for t, i in zip(tt, range(i0, n))]) for nm, k, c, ds in
          (('i_q_ref', 'iqr', 'var(--t2)', 1), ('i_q', 'iq', 'var(--s1)', 0), ('i_d', 'id', 'var(--s3)', 0))]
vr = np.gradient(f['xr'], dt) / 16384; w = f['w'] / (2 * np.pi)
P['e2'] = [dict(name='reference speed', color='var(--t2)', dash=1, pts=[[round(t, 3), round(float(vr[i]), 2)] for t, i in zip(tt, range(i0, n))]),
           dict(name='speed (filter)', color='var(--s1)', pts=[[round(t, 3), round(float(w[i]), 2)] for t, i in zip(tt, range(i0, n))])]
def htab(R, F, rr):
    s = ''
    for r in rr:
        hs = [x['hold'] for (rn, v), x in R.items() if rn == r]; rm = [x['ramp'] for (rn, v), x in R.items() if rn == r]
        s += '<tr><td style="text-align:left">%s</td><td>%s</td><td>%.2f–%.2f</td><td>%.0f</td></tr>' % (NAME[r], ', '.join('%g' % v for v in F.get(r, [])) or 'none', min(hs), max(hs), max(rm))
    return s
T1 = htab(R1, F1, runs_of(R1))
if B2:
    R2 = analyse(L2); F2 = faults(L2)
    P['f'] = [ser(r, cruise(R2, r)) for r in runs_of(R2)]
    def fold(L, r, lvl, sgn=1):
        for d in parse(L):
            if d['run'] != r: continue
            dt = d['dt'] * 1e-3; vr = np.gradient(d['xr'], dt) / 16384
            if abs(np.max(np.abs(vr)) - lvl) > 0.02 * lvl: continue
            m = ero(np.abs(vr - sgn * lvl) < 0.01 * lvl, int(0.3 / dt) + 1); a = 360 * (d['x'][m] % 16384) / 16384; e = (d['xr'] - d['x'])[m]
            return [(lo + 5, e[(a >= lo) & (a < lo + 10)].mean()) for lo in range(0, 360, 10)]
    P['g'] = [ser(r, fold(L2, r, 51.0)) for r in ['base1', 'kfe1', 'kfe3', 'lff05', 'lff0']]
    T2 = htab(R2, F2, runs_of(R2))
def box(id_, title, note, wide=False):
    return '<div%s><h2>%s</h2><p class="note">%s</p><div id="%s"></div></div>' % (' class="wide"' if wide else '', title, note, id_)
TH = '<table><tr><th style="text-align:left">setting</th><th>fault at (rev/s)</th><th>hold e_x rms (counts)</th><th>ramp e_x max (counts)</th></tr>'
html = '<!doctype html><html lang="en"><head><meta charset="utf-8"><title>Position-mode settings tests, boards 1 and 2 (2026-12-06)</title>' + STYLE + '</head><body>'
html += '<h1>Position-mode settings tests, boards 1 and 2 (2026-12-06)</h1><p class="sub">Notes: <a href="../residual-errors-2026-12-06.md">residual-errors-2026-12-06.md</a> section 8. Logs: <code>board1-pm2-2026-12-06.log</code>, <code>board2-pm-2026-12-06.log</code>, fault trace <code>board1-pm-2026-12-06.log</code>. One FOC start per setting and speed. Per speed: hold 1 s, move +D, hold, move −D, hold (trapezoid, a_max 100 / 60 rev/s²). Position error e_x = x_ref − x, 16384 counts per turn, 45.5 counts = 1°. Cruise segments without the first and last 0.3 s. Trace: one loop every 13 ms.</p><div class="grid">'
html += box('a', '(a) Board 1: cruise e_x rms against the speed', 'Negative speed: the reverse move. A missing point is a following-error fault (table). Only kf_e 3 passes 9.25 rev/s. At 4.5 rev/s, kf_e 1 and 3 lower e_x from 11 to 2.2 counts.')
html += box('b', '(b) Board 1: e_x during the forward move at 4.5 rev/s', 'Time 0 is the move start. The base run oscillates at 1× per mechanical turn: the 1× part is 12 counts (0.26°), the peaks reach ±30 counts. kf_e 1 and 3 do not oscillate.')
html += box('c', '(c) Board 1: e_x during the forward move at 8.5 rev/s', 'kf_e 1 passes 8.5 rev/s but keeps a 1× oscillation of 4–6 counts. kf_e 3 has 0.5–1.3 counts at 1×.')
html += '<div><h2>(d) Board 1: faults, holds and ramps</h2><p class="note">Hold: e_x rms in the holds between the moves, range over the speeds. Ramp: maximum |e_x| during the accelerations, over all speeds that passed. A faster v_e (kf_e 3) makes the hold worse.</p>' + TH + T1 + '</table></div>'
html += box('d', '(e) Board 1 fault: e_x at the start of the reverse move to −9.25 rev/s', 'Warm run, base settings. Time 0 is the fault (|e_x| > 4096 counts, 0.25 turn). e_x is −15 counts at −7.6 rev/s, then grows to the limit in 0.1 s.')
html += box('e2', '(f) Board 1 fault: speed against the reference speed', 'The motor reaches −7.6 rev/s. Then the speed falls to −6.5 rev/s while the reference goes to −9.25 rev/s.')
html += box('e', '(g) Board 1 fault: currents', 'i_q_ref goes to the current limit (−2 A). i_q stays at −0.1 to −0.3 A, and i_d rises to +0.7 A: the output is at the voltage limit (cc 26 / 1225).', True)
if B2:
    html += box('f', '(h) Board 2: cruise e_x rms against the speed', 'Negative speed: the reverse move. No fault. At 51 rev/s, l_ff 0.5 and 0 lower e_x from 20 to 17–18 counts. kf_e 1 and 3 increase it to 22–26 counts.')
    html += box('g', '(i) Board 2: e_x against the mechanical angle, forward cruise at 51 rev/s', 'Mean per 10° bin. The angle is the trace position modulo one turn. The 1× part per turn is 28 counts (0.62°) with the base settings, 23–25 counts with l_ff 0 and 0.5, 30–36 counts with kf_e 1 and 3. The phase is the same in all runs (peak near 240°): the ripple is locked to the encoder angle. A time plot is not useful: the trace samples every 13 ms, thus 51 Hz aliases.')
    html += '<div><h2>(j) Board 2: faults, holds and ramps</h2><p class="note">As table (d).</p>' + TH + T2 + '</table></div>'
html += '</div><div id="tip"></div><script>const P=' + json.dumps(P) + ';\n' + JS
xs = "xl:'speed (rev/s), negative: reverse move',xn:'speed',"
tm = "thin:1,dec:3,xl:'time from the move start (s)',xn:'t',yl:'e_x (counts)',yn:'e_x',yu:'counts',"
html += "chart('a',P.a,{scatter:1," + xs + "yl:'cruise e_x rms (counts)',yn:'e_x',yu:'counts',xt:[-10,-5,0,5,10],yt:[0,2,4,6,8,10,12]});\n"
html += "chart('b',P.b,{" + tm + "xt:[0,0.5,1,1.5,2,2.5]});\n"
html += "chart('c',P.c,{" + tm + "xt:[0,0.5,1,1.5,2,2.5]});\n"
html += "chart('d',P.d,{thin:1,dec:3,xl:'time to the fault (s)',xn:'t',yl:'e_x (counts)',yn:'e_x',yu:'counts',xt:[-0.4,-0.3,-0.2,-0.1,0],yt:[-4000,-3000,-2000,-1000,0]});\n"
html += "chart('e2',P.e2,{thin:1,dec:3,xl:'time to the fault (s)',xn:'t',yl:'speed (rev/s)',yn:'speed',yu:'rev/s',xt:[-0.4,-0.3,-0.2,-0.1,0],yt:[-10,-8,-6,-4,-2,0]});\n"
html += "chart('e',P.e,{thin:1,w:1140,h:300,dec:3,xl:'time to the fault (s)',xn:'t',yl:'current (A)',yn:'I',yu:'A',xt:[-0.4,-0.3,-0.2,-0.1,0],yt:[-2,-1.5,-1,-0.5,0,0.5,1]});\n"
if B2:
    html += "chart('f',P.f,{scatter:1," + xs + "yl:'cruise e_x rms (counts)',yn:'e_x',yu:'counts',xt:[-60,-40,-20,0,20,40,60]});\n"
    html += "chart('g',P.g,{thin:1,dec:1,xl:'mechanical angle (deg)',xn:'angle',yl:'e_x (counts)',yn:'e_x',yu:'counts',xt:[0,60,120,180,240,300,360]});\n"
html += '</script></body></html>'
open(N + '/plots/position-mode-2026-12-06.html', 'w').write(html)
print('ok', len(html), 'board 2' if B2 else 'board 1 only')
