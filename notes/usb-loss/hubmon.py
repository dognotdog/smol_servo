"""hubmon.py <port> <seconds>: poll the Acroname hub port. Print a line when state, errors, data speed, CC states change,
or VBUS/VCONN move more than 0.5 V, and a summary line each 10 s (min/max VBUS, VCONN, current)."""
import sys, time, brainstem
from brainstem.result import Result
p = int(sys.argv[1]); T = float(sys.argv[2])
h = brainstem.stem.USBHub3c()
for k in range(5):
    if h.discoverAndConnect(brainstem.link.Spec.USB) == Result.NO_ERROR: break
    time.sleep(1)
else: print('hub connect failed'); sys.exit(1)
pt = h.hub.port[p]
def ts(): return time.strftime('%H:%M:%S') + ('%.3f' % (time.time() % 1))[1:]
prev = None; t_end = time.time() + T; t_sum = time.time() + 10; n = 0
mn = {'vb': 1e9, 'vc': 1e9, 'i': 1e9}; mx = {'vb': -1e9, 'vc': -1e9, 'i': -1e9}
while time.time() < t_end:
    try:
        vb = pt.getVbusVoltage().value / 1e6; i = pt.getVbusCurrent().value / 1e3; vc = pt.getVconnVoltage().value / 1e6
        st = pt.getState().value; er = pt.getErrors().value; ds = pt.getDataSpeed().value
        c1 = pt.getCC1State().value; c2 = pt.getCC2State().value
    except Exception as e:
        print(ts(), 'read error', e, flush=True); time.sleep(0.2); continue
    n += 1
    for k, v in (('vb', vb), ('vc', vc), ('i', i)): mn[k] = min(mn[k], v); mx[k] = max(mx[k], v)
    cur = (st, er, ds, c1, c2)
    if prev is None or cur != prev[0] or abs(vb - prev[1]) > 0.5 or abs(vc - prev[2]) > 0.5:
        print(ts(), 'state 0x%x errors 0x%x speed %d cc %d/%d VBUS %.2f V %.0f mA VCONN %.2f V' % (st, er, ds, c1, c2, vb, i, vc), flush=True)
        prev = (cur, vb, vc)
    if time.time() > t_sum:
        print(ts(), 'sum %d polls: VBUS %.2f..%.2f V, %.0f..%.0f mA, VCONN %.2f..%.2f V' % (n, mn['vb'], mx['vb'], mn['i'], mx['i'], mn['vc'], mx['vc']), flush=True)
        n = 0; mn = {k: 1e9 for k in mn}; mx = {k: -1e9 for k in mx}; t_sum = time.time() + 10
h.disconnect()
