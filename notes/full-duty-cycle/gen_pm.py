# gen_pm.py <board> [cruise s] [speed]: with a speed, only that speed (one FOC start). position-mode sequence for runfd.sh. One FOC start per speed (v_max is fixed at the FOC start, the trajectory cruises at v_max).
# Per speed one window (trace 260 loops per sample, 20 s): hold 1 s, foc_move +D, hold 1 s, foc_move -D, hold 1 s. D = v (cruise + v / a_max): cruise time at v_max.
# Speeds: the low, mid and high speeds of the full-duty cycle (gen_fd.py CYC). a_max and w_trip: the same safety limits as gen_fd.py.
import sys
LIM = {2: dict(a_max=60, w_trip=55), 1: dict(a_max=500, w_trip=12)}
CYC = {2: (1.5, 24, 51, 60), 1: (1.5, 4.5, 9.25, 100)}
b = int(sys.argv[1]); tc = float(sys.argv[2]) if len(sys.argv) > 2 else 5.5
VS = [float(sys.argv[3])] if len(sys.argv) > 3 else None
lo, mi, hi, a = CYC[b]; assert a <= LIM[b]['a_max']
seq = []
for v in (VS or (lo, mi, hi)):
    D = round(v * (tc + v / a), 3); tm = tc + 2 * v / a
    assert 1.0 + 2 * (tm + 1.0) + 0.5 < 19.97, (v, tm)
    seq += ['foc_set v_max %g' % v, 'foc_set a_max %g' % a, 'foc_set w_trip %g' % LIM[b]['w_trip'], 'drv_en', 'sleep:0.3', 'foc_start', 'loop_end_delay 0', 'sleep:1.8', 'foc_status']
    seq += ['say:position mode %g rev/s' % v, 'nowait:foc_trace 260 now', 'sleep:1.00', 'foc_move %g' % D, 'sleep:%.2f' % (tm + 1.0), 'foc_move %g' % -D, 'sleep:%.2f' % (tm + 1.0),
            'foc_status', 'foc_dump', 'wait:foc: trace 1535 :60', 'sleep:0.3', 'foc_status', 'loop_end_delay', 'sleep:0.3', 'stop', 'sleep:1.0']
seq += ['say:end']
print('\n'.join(seq))
