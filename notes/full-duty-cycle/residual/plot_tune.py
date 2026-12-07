# plot_tune.py: plots of the kf_e / l_ff settings tests -> notes/plots/tune-2026-12-06.html (chart code and style from terminal-a-table-2026-12-05.html)
import json, numpy as np, re
from seg import segs, fit, harm
N = '/Users/dog/Documents/electronics/stm32-nema17-servo/notes'
TPL = open(N + '/plots/terminal-a-table-2026-12-05.html').read()
STYLE = TPL[TPL.find('<style>'):TPL.find('</style>') + 8]
JS = TPL[TPL.find('const tip'):TPL.find("chart('a'")]
COL = {'base1': 'var(--s1)', 'base2': 'var(--s1)', 'kfe1': 'var(--s2)', 'kfe3': 'var(--s3)', 'lff05': 'var(--s4)', 'lff0': 'var(--s5)'}
NAME = {'base1': 'base 1 (kf_e 0.1, l_ff 1)', 'base2': 'base 2', 'kfe1': 'kf_e 1', 'kfe3': 'kf_e 3', 'lff05': 'l_ff 0.5', 'lff0': 'l_ff 0'}
def ser(r, pts, **k):
    d = dict(name=NAME[r], color=COL[r], pts=[[round(float(a), 3), round(float(b), 3)] for a, b in pts]); d.update(k)
    if r == 'base2': d['hollow'] = 1; d['dash'] = 1
    return d
P = {}
S1 = segs(1, N + '/board1-tune2-2026-12-06.log'); S2 = segs(2, N + '/board2-tune-2026-12-06.log')
R1 = ['base1', 'base2', 'kfe1', 'kfe3']; R2 = ['base1', 'base2', 'kfe1', 'kfe3', 'lff05', 'lff0']
def rms_speed(S, r, v):
    G = [g for g in S if g['v'] == v and g['run'] == r]
    return np.sqrt(np.mean(np.concatenate([(g['d']['w'][g['s']] / (2 * np.pi) - v) ** 2 for g in G])))
def mech1(S, r, v, key, np_):
    out = []
    for g in [g for g in S if g['v'] == v and g['run'] == r]:
        d = g['d']; s = g['s']; t = d['t'][s]; thm = 2 * np.pi * (d['x'][s] % 16384) / 16384
        X = np.column_stack([np.ones_like(t), t, np.cos(thm), np.sin(thm), np.cos(2 * thm), np.sin(2 * thm)] + [f(k * np_ * thm) for k in range(1, 5) for f in (np.cos, np.sin)])
        y = {'pos': d['enc'][s] / 16384 * 360, 'id': 1e3 * d['id'][s]}[key]
        c, _ = fit(y, X); out.append(np.hypot(c[2], c[3]))
    return np.mean(out)
V1 = [-9.25, 1.5, 4.5, 9.25]; V2 = [-51.0, 1.5, 24.0, 51.0]
# (a) board 1 speed error rms; (b) position ripple 1x
P['a'] = [ser(r, [(v, rms_speed(S1, r, v)) for v in V1]) for r in R1]
P['b'] = [ser(r, [(v, mech1(S1, r, v, 'pos', 50)) for v in V1]) for r in R1]
# (c) board 1 speed deviation against the mechanical angle at +9.25 rev/s: per trace aligned on the 1x speed phase (max at 0 deg), 36 bins
def fold_speed(S, r, v):
    xs, ys = [], []
    for g in [g for g in S if g['v'] == v and g['run'] == r]:
        d = g['d']; s = g['s']; thm = 2 * np.pi * (d['x'][s] % 16384) / 16384; w = d['w'][s] / (2 * np.pi) - v
        c, _ = fit(w, np.column_stack([np.ones_like(thm), np.cos(thm), np.sin(thm)])); ph = np.arctan2(c[2], c[1])
        xs.append(np.degrees((thm - ph) % (2 * np.pi))); ys.append(w)
    x = np.concatenate(xs); y = np.concatenate(ys); b = np.arange(0, 361, 10)
    return [((lo + 5), y[(x >= lo) & (x < lo + 10)].mean()) for lo in b[:-1]]
P['c'] = [ser(r, fold_speed(S1, r, 9.25)) for r in ['base1', 'kfe1', 'kfe3']]
# (d) board 1 i_d 1x and (e) standstill e_x rms per run
P['d'] = [ser(r, [(v, mech1(S1, r, v, 'id', 50)) for v in V1]) for r in R1]
# board 2: (f) i_q and i_q_ref against the electrical angle at +51 rev/s (mean removed), 5 deg bins
def fold_el(S, r, v, k):
    G = [g for g in S if g['v'] == v and g['run'] == r]
    th = np.degrees(np.concatenate([g['d']['th'][g['s']] for g in G])) % 360; y = 1e3 * np.concatenate([g['d'][k][g['s']] for g in G]); y = y - y.mean()
    return [(lo + 2.5, y[(th >= lo) & (th < lo + 5)].mean()) for lo in range(0, 360, 5)]
P['f'] = [dict(name='i_q_ref (base 1)', color='var(--t2)', dash=1, pts=[[round(a, 2), round(float(b), 1)] for a, b in fold_el(S2, 'base1', 51.0, 'iqr')])] + [ser(r, fold_el(S2, r, 51.0, 'iq')) for r in ['base1', 'lff05', 'lff0']]
# (g) 6x gain i_q/i_q_ref against speed; (h) speed error rms; (i) i_d against the el. angle at +51
def g6(S, r, v):
    G = [g for g in S if g['v'] == v and g['run'] == r]
    th = np.concatenate([g['d']['th'][g['s']] for g in G]); X = harm(th, range(1, 13))
    cq, _ = fit(np.concatenate([g['d']['iq'][g['s']] for g in G]), X); cr, _ = fit(np.concatenate([g['d']['iqr'][g['s']] for g in G]), X)
    return abs((cq[11] - 1j * cq[12]) / (cr[11] - 1j * cr[12]))
P['g'] = [ser(r, [(abs(v), g6(S2, r, v)) for v in (1.5, 24.0, 51.0)]) for r in R2]
P['h'] = [ser(r, [(v, rms_speed(S2, r, v)) for v in V2]) for r in R2]
P['i'] = [ser(r, fold_el(S2, r, 51.0, 'id')) for r in ['base1', 'kfe3', 'lff05']]
P['j'] = [ser(r, [(v, mech1(S2, r, v, 'pos', 4)) for v in V2]) for r in R2]
# standstill table
def stand(L):
    o = {}; cur = None
    for l in open(L, errors='replace'):
        m = re.search(r'firmware setting: (\S+) ', l)
        if m: cur = m.group(1)
        m = re.search(r'foc: 2\.\d+ s position: .* e_x mean [-0-9.]+ rms ([0-9.]+) max ([0-9.]+) counts', l)
        if m and cur and cur not in o: o[cur] = (m.group(1), m.group(2))
    return o
T1 = stand(N + '/board1-tune2-2026-12-06.log'); T2 = stand(N + '/board2-tune-2026-12-06.log')
rows = ''.join('<tr><td style="text-align:left">%s</td><td>%s</td><td>%s</td><td>%s</td><td>%s</td></tr>' % (NAME[r], *(T1.get(r, ('-', '-'))), *(T2.get(r, ('-', '-')))) for r in R2)
def box(id_, title, note, wide=False):
    return '<div%s><h2>%s</h2><p class="note">%s</p><div id="%s"></div></div>' % (' class="wide"' if wide else '', title, note, id_)
html = '<!doctype html><html lang="en"><head><meta charset="utf-8"><title>kf_e and l_ff settings tests, boards 1 and 2 (2026-12-06)</title>' + STYLE + '</head><body>'
html += '<h1>kf_e and l_ff settings tests, boards 1 and 2 (2026-12-06)</h1><p class="sub">Notes: <a href="../residual-errors-2026-12-06.md">residual-errors-2026-12-06.md</a> section 7. Logs: <code>board1-tune2-2026-12-06.log</code>, <code>board2-tune-2026-12-06.log</code>. One full-duty cycle per setting (table on). Base: kf_e 0.1 V/√s, l_ff 1. Constant-speed segments from the ramp end + 0.3 s. Trace: one loop every 13 ms.</p><div class="grid">'
html += box('a', '(a) Board 1: speed error rms against the set speed', 'A faster v_e (kf_e 1, 3) lowers the speed error at 4.5 and 9.25 rev/s by 50–90 %. kf_e 3 is worse at 1.5 rev/s.')
html += box('b', '(b) Board 1: position ripple at 1× per mechanical turn (encoder)', 'The base runs oscillate ±4–9° at 4.5 and 9.25 rev/s. kf_e 1 and 3 remove most of it.')
html += box('c', '(c) Board 1: speed − set speed against the mechanical angle, +9.25 rev/s', 'Each trace is turned so that its 1× speed peak is at 0°. The angle has no absolute zero (the trace position has an offset).')
html += box('d', '(d) Board 1: i_d at 1× per mechanical turn', 'The i_d ripple that drives the oscillation (H3) drops from approx. 200 mA to 35–95 mA at 9.25 rev/s.')
html += box('f', '(e) Board 2: i_q against the electrical angle at +51 rev/s', 'Mean removed. The 6× ripple of i_q is 1.55 times the demand with l_ff 1, approx. 1 with l_ff 0.5 and 0.5 with l_ff 0. The demand is the same in all runs.', True)
html += box('g', '(f) Board 2: i_q / i_q_ref at 6× against the speed', 'Gain of the 6× harmonic. 1 is the demand. l_ff sets it. kf_e does not change it.')
html += box('h', '(g) Board 2: speed error rms against the set speed', 'l_ff 0.5 is best at 24 and 51 rev/s. kf_e helps at 1.5 rev/s and makes 24 and 51 rev/s worse.')
html += box('i', '(h) Board 2: i_d against the electrical angle at +51 rev/s', 'The 6× and 3× parts of i_d do not change with kf_e 3 or l_ff 0.5. kf_e 3 removes only the slow part (1× per turn).')
html += box('j', '(i) Board 2: position ripple at 1× per mechanical turn (encoder)', 'kf_e 1 and 3 increase the ripple at 51 rev/s from ±0.40° to ±0.53–0.58°.')
html += '<div><h2>(j) Standstill hold at the cycle start</h2><p class="note">e_x rms / max (counts), position mode, 2.4 s window. kf_e 3 makes the hold of board 1 worse.</p><table><tr><th style="text-align:left">setting</th><th>board 1 rms</th><th>board 1 max</th><th>board 2 rms</th><th>board 2 max</th></tr>' + rows + '</table></div>'
html += '</div><div id="tip"></div><script>const P=' + json.dumps(P) + ';\n' + JS
xs = "xl:'set speed (rev/s)',xn:'speed',"
html += "chart('a',P.a,{scatter:1," + xs + "yl:'speed error rms (rev/s)',yn:'error',yu:'rev/s',xt:[-10,-5,0,5,10],yt:[0,0.2,0.4,0.6,0.8,1,1.2]});\n"
html += "chart('b',P.b,{scatter:1," + xs + "yl:'position ripple 1× per turn (deg)',yn:'ripple',yu:'deg',xt:[-10,-5,0,5,10],yt:[0,2,4,6,8,10]});\n"
html += "chart('c',P.c,{thin:1,dec:2,xl:'mechanical angle, 1× speed peak at 0 (deg)',yl:'speed − set speed (rev/s)',xn:'angle',yn:'speed',yu:'rev/s',xt:[0,60,120,180,240,300,360],yt:[-2,-1.5,-1,-0.5,0,0.5,1,1.5,2]});\n"
html += "chart('d',P.d,{scatter:1," + xs + "yl:'i_d at 1× per turn (mA)',yn:'i_d',yu:'mA',xt:[-10,-5,0,5,10],yt:[0,50,100,150,200,250]});\n"
html += "chart('f',P.f,{thin:1,w:1140,h:320,dec:0,xl:'electrical angle (deg)',yl:'i_q − mean (mA)',xn:'angle',yn:'i_q',yu:'mA',xt:[0,60,120,180,240,300,360]});\n"
html += "chart('g',P.g,{scatter:1,xl:'speed (rev/s)',xn:'speed',yl:'i_q / i_q_ref at 6×',yn:'gain',yu:'',xt:[0,10,20,30,40,50,60],yt:[0,0.4,0.8,1.2,1.6]});\n"
html += "chart('h',P.h,{scatter:1," + xs + "yl:'speed error rms (rev/s)',yn:'error',yu:'rev/s',xt:[-60,-40,-20,0,20,40,60],yt:[0,0.05,0.1,0.15,0.2]});\n"
html += "chart('i',P.i,{thin:1,dec:0,xl:'electrical angle (deg)',yl:'i_d − mean (mA)',xn:'angle',yn:'i_d',yu:'mA',xt:[0,60,120,180,240,300,360]});\n"
html += "chart('j',P.j,{scatter:1," + xs + "yl:'position ripple 1× per turn (deg)',yn:'ripple',yu:'deg',xt:[-60,-40,-20,0,20,40,60],yt:[0,0.2,0.4,0.6,0.8]});\n"
html += '</script></body></html>'
open(N + '/plots/tune-2026-12-06.html', 'w').write(html)
print('ok', len(html))
