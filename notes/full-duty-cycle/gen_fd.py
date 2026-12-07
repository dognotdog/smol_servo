# gen_fd.py: sequences for the full-duty test (runfd.sh).
#  probe <board>: one 20 s trace (13 ms samples) with a speed staircase up to the full duty, then the stop.
#  cycle <board> [<low> <mid> <high> [a_max]] (default CYC): 4 windows as the tracking test (tk_seq): W1 hold and mid speed, W2 low then high, W3 reversals at high speed, W4 high-low-high.
#  Full duty: high 51 rev/s (board 2), 9.25 rev/s (board 1), approx. |cc - 625| 575 (probe of 2026-12-06).
# Safety (notes/full-duty-cycle-2026-12-06.md): a_max below the friction deceleration (board 2: 60 rev/s^2, board 1: 500 rev/s^2), so the motor never brakes
# into VBUS (72 uF, no overvoltage protection). v_max and w_trip keep the back-EMF below VBUS when the bridge stops (board 2 <= 55 rev/s, board 1 <= 12 rev/s: 21 V, the stored energy is approx. 0.007 J).
import sys
LIM = {2: dict(a_max=60, w_trip=55, v_max=54), 1: dict(a_max=500, w_trip=12, v_max=11)}
# default cycle: low, mid, high (rev/s), a_max (rev/s^2). Board 1: a_max 500 trips at 12 rev/s in the reversals at 9.25 rev/s (overshoot), thus 100.
CYC = {2: (1.5, 24, 51, 60), 1: (1.5, 4.5, 9.25, 100)}
def head(b, a_max):
    l = LIM[b]; assert a_max <= l['a_max']
    return ['foc_set v_max %g' % l['v_max'], 'foc_set a_max %g' % a_max, 'foc_set w_trip %g' % l['w_trip'], 'drv_en', 'sleep:0.3', 'foc_start', 'loop_end_delay 0', 'sleep:1.8', 'foc_status']
def ramp_t(a, b, a_max): return abs(b - a) / a_max
def win(name, steps, a_max, dec=260, tw=19.97):
    """steps: [(speed, hold s)], hold time counts from the command; the window ends with speed 0 and a wait for the stop"""
    s = ['say:%s' % name, 'nowait:foc_trace %d now' % dec, 'sleep:0.50']; t = 0.5; w = 0.0
    for v, h in steps:
        s += ['foc_speed %g' % v, 'sleep:%.2f' % h]; t += h; w = v
    s += ['foc_speed 0']; td = ramp_t(w, 0, a_max) + 1.0
    s += ['sleep:%.2f' % max(td, tw - t + 0.3), 'foc_status', 'foc_dump', 'wait:foc: trace 1535 :60', 'sleep:0.3']
    assert t + td < tw, (name, t, td)
    return s
def tail(): return ['foc_status', 'loop_end_delay', 'sleep:0.3', 'stop', 'sleep:0.5', 'say:end']
mode, b = sys.argv[1], int(sys.argv[2])
if mode == 'probe':
    lv = {2: [12, 24, 32, 38, 42, 46, 50], 1: [8, 8.5, 9, 9.25, 9.5, 9.75, 10]}[b]; a = LIM[b]['a_max']
    seq = head(b, a) + win('probe staircase', [(v, 2.3) for v in lv], a) + tail()
else:
    lo, mi, hi, a = CYC[b]
    if len(sys.argv) > 5: lo, mi, hi = (float(x) for x in sys.argv[3:6])
    if len(sys.argv) > 6: a = float(sys.argv[6])
    seq = head(b, a)
    seq += win('W1 hold and mid speed', [(mi, 9.0), (0, 3.5), (mi, 4.0)], a)
    seq += win('W2 low then high', [(lo, 7.0), (hi, 9.0)], a)
    seq += win('W3 reversals at high speed', [(hi, 3.4), (-hi, 3.4), (hi, 3.4), (-hi, 3.4)], a)
    seq += win('W4 high, low, high', [(hi, 5.5), (lo, 5.0), (hi, 5.0)], a)
    seq += tail()
print('\n'.join(seq))
