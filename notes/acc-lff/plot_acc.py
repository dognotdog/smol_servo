# plot_acc.py: plots of the l_ff speed-change test (2026-12-07) -> notes/plots/acc-lff-2026-12-07.html
# usage: plot_acc.py <sim log dir>   (the sim logs a_l{0,0.5,1}_s0.log, b_l{0,0.5,1}_s0.log of sx.sh)
# Chart code and style from plots/terminal-a-table-2026-12-05.html. Metrics from sca.py (same folder).
import json, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sca
N = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SIM = sys.argv[1]
TPL = open(N + '/plots/terminal-a-table-2026-12-05.html').read()
STYLE = TPL[TPL.find('<style>'):TPL.find('</style>') + 8]
JS = TPL[TPL.find('const tip'):TPL.find("chart('a'")]
LF = ['0', '0.5', '1']
COLL = {'0': 'var(--s5)', '0.5': 'var(--s4)', '1': 'var(--s1)'}
# data: D[src][lff] = list of (trace dict, case result); src b2, b1 (boards), s2, s1 (sim plants of board 2 and board 1)
D = {}
for src, path in (('b2', N + '/board2-acc-2026-12-07.log'), ('b1', N + '/board1-acc-2026-12-07.log')):
    D[src] = {l: [] for l in LF}
    for d in sca.load(path):
        l = d['fw'][3:] if d['fw'] and d['fw'].startswith('lff') else None
        if l in LF:
            r = sca.case(d)
            if r: D[src][l].append((d, r))
for src, pl in (('s2', 'a'), ('s1', 'b')):
    D[src] = {}
    for l in LF:
        D[src][l] = [(d, r) for d in sca.load('%s/%s_l%s_s0.log' % (SIM, pl, l)) for r in [sca.case(d)] if r]
def mean(src, l, st, k):
    v = [r[k] for d, r in D[src][l] if r['lab'].startswith(st) and r[k] is not None]
    return round(float(np.mean(v)), 2)
for src in D:
    print(src, {l: len(D[src][l]) for l in LF})
P = {}
X = [0, 0.5, 1]
def ser(name, color, src, st, k, **o):
    s = dict(name=name, color=color, pts=[[x, mean(src, l, st, k)] for x, l in zip(X, LF)]); s.update(o); return s
# (a), (b): change error rms against l_ff, board and sim, fast and slow, plus the board cruise level
for key, b, s, nm in (('a', 'b2', 's2', 'board 2'), ('b', 'b1', 's1', 'board 1')):
    P[key] = [ser(nm + ', fast', 'var(--s1)', b, 'fast', 'e_rms'), ser(nm + ', slow', 'var(--s2)', b, 'slow', 'e_rms'),
              ser('sim, fast', 'var(--s1)', s, 'fast', 'e_rms', hollow=1, dash=1), ser('sim, slow', 'var(--s2)', s, 'slow', 'e_rms', hollow=1, dash=1),
              ser(nm + ', cruise before the fast change', 'var(--t2)', b, 'fast', 'pre_rms', dash=1)]
# (c) lag and (d) bias of the fast change against l_ff
for key, k in (('c', 'lag_us'), ('d', 'e_mean')):
    P[key] = [ser('board 2', 'var(--s1)', 'b2', 'fast', k), ser('board 1', 'var(--s3)', 'b1', 'fast', k),
              ser('sim, board 2 plant', 'var(--s1)', 's2', 'fast', k, hollow=1, dash=1), ser('sim, board 1 plant', 'var(--s3)', 's1', 'fast', k, hollow=1, dash=1)]
# (e), (f): per-case fast change error, board, against l_ff (one series per case)
CC = ['var(--s1)', 'var(--s2)', 'var(--s3)', 'var(--s4)', 'var(--s5)']
for key, b in (('e', 'b2'), ('f', 'b1')):
    P[key] = []
    for i in range(5):
        lab = 'fast C %d' % (i + 1)
        rr = [r for d, r in D[b]['0'] if r['lab'] == lab][0]
        P[key].append(dict(name=('%g → %g rev/s' % (round(rr['v1'] * 2) / 2, round(rr['v2'] * 2) / 2)).replace('-', '−'), color=CC[i],
                           pts=[[x, round(float(np.mean([r['e_rms'] for d, r in D[b][l] if r['lab'] == lab])), 2)] for x, l in zip(X, LF)]))
# traces: time from the change start (ms), first run of each setting
def window(d, r, cols, t0=-0.020, t1=0.045, scale=1.0):
    a = d['a']; dt = d['dt']; xr = a[:, 0]
    vr = np.gradient(xr, dt) / sca.CPT; ar = np.convolve(np.gradient(vr, dt), np.ones(5) / 5, 'same')
    apk = sca.APK[r['lab'].split()[0]]
    ph = sca.phases(ar, 0.25 * apk); mg = []
    for p in ph:
        if mg and (p[0] - mg[-1][1]) * dt < 1e-3: mg[-1] = (mg[-1][0], p[1])
        else: mg.append(p)
    k5 = max(5, int(0.002 / dt)); n = len(xr)
    ch = [(i, j) for i, j in mg if i >= k5 and j + k5 < n and abs(vr[i - k5]) > 1.0 and abs(vr[j + k5]) > 1.0]
    i0 = ch[0][0]; t = (np.arange(n) - i0) * dt; s = (t >= t0) & (t <= t1)
    return t[s] * 1e3, cols(a)[s] * scale
def first(src, l, lab):
    return [(d, r) for d, r in D[src][l] if r['lab'] == lab][0]
e_of = lambda a: a[:, 0] - a[:, 1]
for key, src, lab in (('g', 'b2', 'fast C 3'), ('h', 's2', 'fast C 3'), ('i', 'b1', 'fast C 1'), ('j', 's1', 'fast C 1')):
    P[key] = []
    for l in LF:
        t, y = window(*first(src, l, lab), e_of)
        P[key].append(dict(name='l_ff ' + l, color=COLL[l], pts=[[round(float(a), 2), round(float(b), 1)] for a, b in zip(t, y)]))
# (k) board 2 i_q and i_q_ref, 6 -> 12 rev/s, l_ff 0 and 1
P['k'] = []
for l, c in (('0', 'var(--s5)'), ('1', 'var(--s1)')):
    d, r = first('b2', l, 'fast C 3')
    t, y = window(d, r, lambda a: a[:, 3], scale=1e3); P['k'].append(dict(name='i_q_ref, l_ff ' + l, color=c, dash=1, pts=[[round(float(a), 2), round(float(b))] for a, b in zip(t, y)]))
    t, y = window(d, r, lambda a: a[:, 4], scale=1e3); P['k'].append(dict(name='i_q, l_ff ' + l, color=c, pts=[[round(float(a), 2), round(float(b))] for a, b in zip(t, y)]))
def rng(key):
    ys = [p[1] for s in P[key] for p in s['pts']]; return min(ys), max(ys)
for k in 'ghijk': print(k, rng(k))
def box(id_, title, note, wide=False):
    return '<div%s><h2>%s</h2><p class="note">%s</p><div id="%s"></div></div>' % (' class="wide"' if wide else '', title, note, id_)
TITLE = 'Speed changes with l_ff 0, 0.5 and 1, boards 1 and 2 and sim (2026-12-07)'
html = '<!doctype html><html lang="en"><head><meta charset="utf-8"><title>' + TITLE + '</title>' + STYLE + '<style>.leg i.d{width:24px;border-top-width:3px}</style></head><body>'
html += '<h1>' + TITLE + '</h1><p class="sub">Notes: <a href="../acc-lff-2026-12-07.md">acc-lff-2026-12-07.md</a>. Logs: <code>board2-acc-2026-12-07.log</code>, <code>board1-acc-2026-12-07.log</code>, sim logs (seed 0). '
html += 'Error e = x_ref − x in encoder counts (16384 per turn, 45.5 counts = 1°). Fast set: peak acceleration 2000 rev/s². Slow set: 300 rev/s². '
html += 'Board points: mean of 10 cases (2 runs × 5 cases). Sim points: mean of 5 cases. Filled points and solid lines: board. Hollow points and dashed lines: sim.</p><div class="grid">'
html += box('a', '(a) Board 2 plant: change error rms against l_ff', 'With l_ff 1, the fast-change error of board 2 is at the cruise level (gray). The slow set is at the cruise level with all settings. The sim has a lower floor (1.5–2.4 counts).')
html += box('b', '(b) Board 1 plant: change error rms against l_ff', 'l_ff 1 halves the fast-change error of board 1. On the board, the slow set changes less than the spread between the runs.')
html += box('c', '(c) Current lag in the fast change against l_ff', 'The shift of i_q_ref that fits i_q best. l_ff 1 removes 420 µs (board 2) and 385 µs (board 1) of lag.')
html += box('d', '(d) Signed mean error in the fast change against l_ff', '+: the rotor is behind the reference. Board 2 has no bias with l_ff 1. Board 1 and its sim plant keep a bias of +3 to +5 counts. Board 1 with l_ff 0 has no bias, but the largest rms error.')
html += box('e', '(e) Board 2: fast change error rms per case', 'Mean of 2 runs per point. All cases improve with l_ff.')
html += box('f', '(f) Board 1: fast change error rms per case', 'Mean of 2 runs per point. The cases that start at 6 rev/s keep more error: the 1× per turn oscillation at 6 rev/s.')
html += box('g', '(g) Board 2: error against time, fast change 6 → 12 rev/s', 'First run of each setting. 0 ms: start of the change (reference acceleration above 25 % of the peak). The change takes approx. 3 ms at 2000 rev/s². In this run, l_ff 1 lowers the peak from 24 to 14 counts.', True)
html += box('h', '(h) Sim, board 2 plant: error against time, fast change 6 → 12 rev/s', 'Same case as (g). The sim has a lower cruise error than the board (see (a)).', True)
html += box('i', '(i) Board 1: error against time, fast change 1.5 → 6 rev/s', 'First run of each setting. After the change, the 1× per turn oscillation at 6 rev/s (period 167 ms) is the main error.', True)
html += box('j', '(j) Sim, board 1 plant: error against time, fast change 1.5 → 6 rev/s', 'Same case as (i).', True)
html += box('k', '(k) Board 2: i_q and i_q_ref against time, fast change 6 → 12 rev/s', 'Dashed: demand. Solid: measured. With l_ff 0, i_q lags the demand by approx. 0.43 ms. With l_ff 1, i_q follows the demand.', True)
html += '</div><div id="tip"></div><script>const P=' + json.dumps(P) + ';\n' + JS
lx = "xl:'l_ff',xn:'l_ff',xt:[0,0.25,0.5,0.75,1],"
tx = "thin:1,w:1140,h:300,dec:1,xl:'time from the change start (ms)',xn:'t (ms)',xt:[-20,-10,0,10,20,30,40],"
html += "chart('a',P.a,{" + lx + "yl:'error rms (counts)',yn:'e rms',yu:'counts',yt:[0,2,4,6,8,10,12]});\n"
html += "chart('b',P.b,{" + lx + "yl:'error rms (counts)',yn:'e rms',yu:'counts',yt:[0,4,8,12,16]});\n"
html += "chart('c',P.c,{" + lx + "yl:'lag of i_q (µs)',yn:'lag',yu:'µs',yt:[0,100,200,300,400,500]});\n"
html += "chart('d',P.d,{" + lx + "yl:'signed mean error (counts)',yn:'bias',yu:'counts',yt:[-2,0,2,4,6,8,10,12]});\n"
html += "chart('e',P.e,{" + lx + "yl:'error rms (counts)',yn:'e rms',yu:'counts',yt:[0,4,8,12,16,20]});\n"
html += "chart('f',P.f,{" + lx + "yl:'error rms (counts)',yn:'e rms',yu:'counts',yt:[0,4,8,12,16,20]});\n"
for k in 'ghij':
    lo, hi = rng(k); html += "chart('%s',P.%s,{%syl:'e = x_ref − x (counts)',yn:'e',yu:'counts',vl:[0]});\n" % (k, k, tx)
html += "chart('k',P.k,{" + tx.replace('dec:1', 'dec:0') + "yl:'current (mA)',yn:'i',yu:'mA',vl:[0]});\n"
html += '</script></body></html>'
open(N + '/plots/acc-lff-2026-12-07.html', 'w').write(html)
print('ok', len(html))
