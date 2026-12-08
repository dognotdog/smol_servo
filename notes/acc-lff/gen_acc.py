"""Speed change cases (motion queue, septic segments) for the l_ff test of 2026-12-07.
Each case: rest -> v1, cruise 50 ms, v1 -> v2 (the analyzed change), cruise 70 ms, v2 -> rest.
Two sets per board: fast (peak acceleration 2000 rev/s^2, as stage2-lqg-plan.md 1.36) and slow (300 rev/s^2).
The jerk of a segment is limited to J_PK (longer segment if necessary).
Writes seq_b1.txt, seq_b2.txt (board runner lines, without the per-run settings) and sim_a.scn, sim_b.scn (sim tails)."""
import numpy as np
CASES = {2: [(3, 12), (12, 3), (6, 12), (12, 6), (8, -8)], 1: [(1.5, 6), (6, 1.5), (3, 6), (6, 3), (5, -5)]}
VMAX = {2: 13, 1: 7}
WTRIP = {2: 18, 1: 10}
SETS = [('fast', 2000.0, 4), ('slow', 300.0, 7)]     # name, peak acceleration (rev/s^2), trace loops per sample
J_PK = 2.5e6
T_CR1, T_CR2 = 0.050, 0.070
NR = 1e9
def coef(s0, s1, T):
    M = np.zeros((8, 8)); b = np.zeros(8)
    for k in range(8):
        for d in range(4):
            f = np.prod(range(k, k - d, -1)) if k >= d else 0
            M[d, k] = f if k == d else 0.0
            M[4 + d, k] = f
    sc = [1, T, T * T, T ** 3]
    b[:4] = [s0[d] * sc[d] for d in range(4)]; b[4:] = [s1[d] * sc[d] for d in range(4)]
    return np.linalg.solve(M, b)
def peaks(c, T):
    u = np.linspace(0, 1, 2001); P = np.polynomial.polynomial
    return (np.abs(P.polyval(u, P.polyder(c, 1))).max() / T, np.abs(P.polyval(u, P.polyder(c, 2))).max() / T ** 2,
            np.abs(P.polyval(u, P.polyder(c, 3))).max() / T ** 3)
def change(p0, v0, v1, apk):
    s0 = (p0, v0, 0, 0); T = 1.0
    for _ in range(4):
        s1 = (p0 + 0.5 * (v0 + v1) * T, v1, 0, 0); pk = peaks(coef(s0, s1, T), T)
        T = max(T * pk[1] / apk, T * np.sqrt(pk[2] / J_PK))
    s1 = (p0 + 0.5 * (v0 + v1) * T, v1, 0, 0)
    return T, s1, peaks(coef(s0, s1, T), T)
def board_case(p, v1, v2, apk):
    segs = []; info = []
    T, s, pk = change(p, 0, v1, apk); segs.append((T, s)); info.append(pk); p = s[0]
    s = (p + v1 * T_CR1, v1, 0, 0); segs.append((T_CR1, s)); p = s[0]
    T, s, pk = change(p, v1, v2, apk); segs.append((T, s)); info.append(pk); tch = T; p = s[0]
    s = (p + v2 * T_CR2, v2, 0, 0); segs.append((T_CR2, s)); p = s[0]
    T, s, pk = change(p, v2, 0, apk); segs.append((T, s)); info.append(pk); p = s[0]
    return segs, p, tch, info
for b in (2, 1):
    head = ['foc_set v_max %g' % VMAX[b], 'foc_set a_max 1500', 'foc_set w_trip %g' % WTRIP[b]]
    B = head + ['drv_en', 'sleep:0.3', 'foc_start', 'loop_end_delay 0', 'sleep:1.5', 'foc_status', 'mot_enable', 'sleep:0.3',
                'mot_set v_max %g' % VMAX[b], 'mot_set a_max 2100', 'mot_set j_max 3000000', 'sleep:0.3']
    S = head + ['foc_start', 'wait 1500', 'foc_status', 'mot_enable', 'wait 300', 'mot_set v_max %g' % VMAX[b], 'mot_set a_max 2100',
                'mot_set j_max 3000000', 'wait 100']
    p = 0.0; allpk = []
    for name, apk, tl in SETS:
        for i, (v1, v2) in enumerate(CASES[b]):
            segs, pend, tch, info = board_case(p, v1, v2, apk); allpk += info
            tot = sum(T for T, s in segs)
            print('board %d %s C %d: %g -> %g rev/s, change %.1f ms, case %.0f ms, trace %.0f ms' % (b, name, i + 1, v1, v2, tch * 1e3, tot * 1e3, 1536 * tl / 20.0))
            cm = ['mot_push c %d %d %d 0 0' % (round(T * 1e9), round(s[0] * NR), round(s[1] * NR)) for T, s in segs]
            B += ['say:%s C %d' % (name, i + 1), 'nowait:mot_push +40000000 1000000000 %d 0 0 0' % round(p * NR)] + ['nowait:' + c for c in cm] + \
                 ['wait:mot: push ok queued=6:3', 'sleep:0.25', 'nowait:foc_trace %d now' % tl, 'sleep:1.0', 'foc_dump', 'wait:foc: trace 1535 :40', 'sleep:0.5']
            S += ['foc_trace %d now' % tl, cm[0].replace('mot_push c', 'mot_push +20000000')] + cm[1:] + ['wait %d' % (1536 * tl / 20.0 + 100), 'foc_dump', 'wait 2000']
            p = pend
    B += ['loop_end_delay', 'sleep:0.3', 'mot_disable', 'sleep:0.3', 'foc_status', 'sleep:0.5']
    S += ['mot_disable', 'wait 300', 'foc_status', 'wait 500']
    vm, am, jm = np.max(allpk, axis=0)
    print('board %d peaks: v %.2f rev/s, a %.0f rev/s^2, j %.3g rev/s^3, end position %.2f rev' % (b, vm, am, jm, p))
    open('seq_b%d.txt' % b, 'w').write('\n'.join(B) + '\n')
    open('sim_%s.tail' % ('a' if b == 2 else 'b'), 'w').write('\n'.join(S) + '\n')
