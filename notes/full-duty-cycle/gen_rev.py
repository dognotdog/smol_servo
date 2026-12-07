# gen_rev.py <fr|rf> [theta0 shift deg el.] [speed] [cruise s]: board 1 reverse-move test (one FOC start). fr: +D then -D, rf: -D then +D.
# A theta0 shift sets dyn_set theta0_deg (THETA0 + shift) before the FOC start (not stored: a power cycle loads the stored value).
# One trace (260 loops per sample, 20 s) over both moves. With NOSTOP=1 the runner continues after a fault: the dump has the samples up to the fault.
import sys
THETA0 = 233.92  # board 1 stored value (foc: motor line, 2 decimals)
order = sys.argv[1]; sh = float(sys.argv[2]) if len(sys.argv) > 2 else None
v = float(sys.argv[3]) if len(sys.argv) > 3 else 8.5; tc = float(sys.argv[4]) if len(sys.argv) > 4 else 5.5
a = 100.0; D = round(v * (tc + v / a), 3); tm = tc + 2 * v / a
s1, s2 = (1, -1) if order == 'fr' else (-1, 1)
seq = ['foc_set v_max %g' % v, 'foc_set a_max %g' % a, 'foc_set w_trip 12']
if sh is not None:
    seq += ['dyn_set theta0_deg %.2f' % (THETA0 + sh)]
seq += ['drv_en', 'sleep:0.3', 'foc_start', 'loop_end_delay 0', 'sleep:1.8', 'foc_status',
        'say:reverse test %s theta0 shift %s, %g rev/s' % (order, 'none' if sh is None else '%+g' % sh, v), 'nowait:foc_trace 260 now', 'sleep:1.00',
        'foc_move %g' % (s1 * D), 'sleep:%.2f' % (tm + 1.0), 'foc_move %g' % (s2 * D), 'sleep:%.2f' % (tm + 1.0),
        'foc_status', 'foc_dump', 'wait:foc: trace end:60', 'sleep:0.3', 'foc_status', 'loop_end_delay', 'sleep:0.3', 'stop', 'sleep:1.0', 'say:end']
print('\n'.join(seq))
