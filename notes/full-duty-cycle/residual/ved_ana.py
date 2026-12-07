# ved_ana.py <log>: board 1 theta0 check from v_ed (gen_ved.py runs). Status windows of 100 ms per constant-speed segment.
# Per run and segment: the mean of w, i_q, i_d, v_e, v_ed, |u| over the segment without its first SKIP s (v_ed settles slowly with kf_e 0.1),
# and v_ed of the first and second half (settle check).
# Per speed: odd part (v_ed(+v) - v_ed(-v)) / 2, even part (v_ed(+v) + v_ed(-v)) / 2, and the angle asin(odd / (psi w_e)) (sign as measured).
# The theta0 of each run comes from its 'foc: motor' line (dyn_set values stay stored, see the note). Over the runs: per speed, a line fit
# odd(theta0) = k (theta0 - t0z). t0z: the theta0 with no odd part. Runs without segments (other tests in the same log) are left out.
import sys, re, numpy as np
PSI = 3.9794e-3; NP = 50; SKIP = 1.5
L = sys.argv[1]
ST = re.compile(r'foc: ([\d.]+) s (\w+): .*v_ref ([-\d.]+) rev/s.*w ([-\d.]+) rev/s, i_q ([-\d.]+) mA .*i_d ([-\d.]+) mA.*v_e ([-\d.]+) V, v_ed ([-\d.]+) V, \|u\| ([\d.]+) V')
runs = {}; order = []; cur = None; seg = None; th = {}
for l in open(L, errors='replace'):
    m = re.search(r'firmware setting: (\S+) \(full duty (\S+)', l)
    if m:
        cur = m.group(1); order.append(cur); runs[cur] = {}; seg = None
        continue
    m = re.search(r'foc: motor: .* theta0 ([\d.]+) deg', l)
    if m and cur and cur not in th: th[cur] = float(m.group(1))
    m = re.search(r'say segment ([-+\d.]+) rev/s', l)
    if m and cur: seg = float(m.group(1)); runs[cur][seg] = []; continue
    if 'send foc_speed 0' in l: seg = None
    m = ST.search(l)
    if m and cur and seg is not None:
        runs[cur][seg].append([float(x) for x in m.group(1, 3, 4, 5, 6, 7, 8, 9)])
# columns: 0 t, 1 v_ref, 2 w, 3 i_q, 4 i_d, 5 v_e, 6 v_ed, 7 |u|
order = [r for r in order if runs[r]]
res = {}
for r in order:
    print('%s (theta0 %.2f deg el.)' % (r, th.get(r, float('nan'))))
    print('  seg rev/s   n  w rev/s  i_q mA  i_d mA   v_e V   v_ed V (1st half, 2nd half)  |u| V')
    res[r] = {}
    for sg, rows in runs[r].items():
        a = np.array(rows)
        if len(a) < 5: print('  %+5g: %d windows' % (sg, len(a))); continue
        a = a[a[:, 0] >= a[0, 0] + SKIP]; a = a[np.abs(a[:, 1] - sg) < 1e-3]
        if len(a) < 5: print('  %+5g: no steady windows' % sg); continue
        h = len(a) // 2; res[r][sg] = a[:, 6].mean()
        print('  %+5g  %3d  %7.3f  %6.1f  %6.1f  %6.3f  %6.3f (%6.3f, %6.3f)  %5.2f' % (sg, len(a), a[:, 2].mean(), a[:, 3].mean(), a[:, 4].mean(), a[:, 5].mean(), a[:, 6].mean(), a[:h, 6].mean(), a[h:, 6].mean(), a[:, 7].mean()))
    ved = res[r]
    print('  speed  odd V   even V  angle deg el.')
    for v in sorted({abs(s) for s in ved}):
        if v in ved and -v in ved:
            odd = (ved[v] - ved[-v]) / 2; ev = (ved[v] + ved[-v]) / 2; we = 2 * np.pi * v * NP
            print('  %4g   %+6.3f  %+6.3f  %+6.2f' % (v, odd, ev, np.degrees(np.arcsin(np.clip(odd / (PSI * we), -1, 1)))))
print('\nfit per speed over the runs: odd v_ed = k (theta0 - t0z). t0z: theta0 with no odd part (deg el.). k_th = psi w_e pi / 180 (V/deg)')
for v in sorted({abs(s) for r in order for s in res[r]}):
    xs, ys = [], []
    for r in order:
        if v in res[r] and -v in res[r]:
            xs.append(th[r]); ys.append((res[r][v] - res[r][-v]) / 2)
    if len(set(xs)) < 2: continue
    k, c = np.polyfit(xs, ys, 1); we = 2 * np.pi * v * NP
    rs = np.array(ys) - (k * np.array(xs) + c)
    print('  %4g rev/s: k %+.4f V/deg (k_th %.4f), t0z %6.2f deg el., residual rms %.3f V, n %d' % (v, k, PSI * we * np.pi / 180, -c / k, np.sqrt(np.mean(rs ** 2)), len(xs)))
