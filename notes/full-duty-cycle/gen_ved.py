# gen_ved.py [theta0 shift deg el. | =<theta0 deg el.>]: board 1 theta0 check from the d-axis voltage error v_ed (speed mode, one FOC start).
# Constant speed segments +v, -v for v in SPEEDS, with the status window printed each 100 ms (foc_log 100, the status line has v_ed since 2026-12-07).
# A constant theta0 error e gives a d-axis EMF part psi w_e sin(e): odd in the direction. A timing error gives an even part (w_e^2).
# A theta0 shift sets dyn_set theta0_deg (THETA0 + shift) before the FOC start, =<value> sets that value. The firmware stores a dyn_set change after 1 s:
# set the value in each run, read it from the 'foc: motor' line, and set the original value again at the end (restore_th.txt).
import sys
THETA0 = 233.92  # board 1 stored value (foc: motor line, 2 decimals)
SPEEDS = (1, 2, 4, 6, 8)
HOLD = 3.5
a1 = sys.argv[1] if len(sys.argv) > 1 else None
th = None if a1 is None else (float(a1[1:]) if a1.startswith('=') else THETA0 + float(a1))
seq = ['foc_set v_max 9', 'foc_set a_max 100', 'foc_set w_trip 12']
if th is not None:
    seq += ['dyn_set theta0_deg %.2f' % th]
seq += ['drv_en', 'sleep:0.3', 'foc_start', 'loop_end_delay 0', 'sleep:1.8', 'foc_status',
        'say:v_ed test, theta0 %s' % ('as stored' if th is None else '%.2f deg el.' % th), 'foc_log 100']
for v in SPEEDS:
    for s in (1, -1):
        seq += ['say:segment %+g rev/s' % (s * v), 'foc_speed %g' % (s * v), 'sleep:%.2f' % HOLD]
seq += ['foc_speed 0', 'sleep:1.0', 'foc_log 0', 'sleep:0.3', 'foc_status', 'loop_end_delay', 'sleep:0.3', 'stop', 'sleep:1.0', 'say:end']
print('\n'.join(seq))
