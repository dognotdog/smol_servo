"""pd-test-matrix.py [A B C D E ...]: PD reboot loop test matrix, event-driven.
Each test ends as soon as VBUS > 15 V and the USB device is present, then holds HOLD_S to catch a late VBUS drop.
Every wait has a timeout. Output is unbuffered: one line per test."""
import sys, time, os, subprocess, brainstem
from brainstem.result import Result
DEV = {1: '/dev/cu.usbmodem12101', 2: '/dev/cu.usbmodem12201'}
SER = {1: '33FCAA4CC6FFFAB1', 2: '58F27A2B75136A06'}
POLL_S = 0.01      # VBUS poll period
OFF_V = 0.8        # port off: VBUS below this = board without power
OFF_HOLD_S = 0.3   # extra time at VBUS < OFF_V before port on (board rails discharge)
ON_TIMEOUT_S = 5   # VBUS > 15 V after power-on / Hard Reset
DEV_TIMEOUT_S = 8  # USB device present after the contract
HOLD_S = 1.0       # VBUS must stay > 15 V for this time at the end
CMD_TIMEOUT_S = 10 # picotool
h = brainstem.stem.USBHub3c(); assert h.discoverAndConnect(brainstem.link.Spec.USB) == Result.NO_ERROR
def vb(p): return h.hub.port[p].getVbusVoltage().value / 1e6
class Mon:
    """VBUS edge recorder (threshold 4 V) for port p, from t0."""
    def __init__(s, p): s.p = p; s.t0 = time.time(); s.last = None; s.edges = []; s.v = 0.0
    def poll(s):
        s.v = vb(s.p); lv = s.v > 4
        if lv != s.last:
            if s.last is not None: s.edges.append((round(time.time() - s.t0, 3), 'up' if lv else 'down'))
            s.last = lv
        return s.v
    def until(s, cond, timeout):
        """poll until cond(v) or timeout. Returns the time from t0, or None at timeout."""
        end = time.time() + timeout
        while time.time() < end:
            if cond(s.poll()): return round(time.time() - s.t0, 3)
            time.sleep(POLL_S)
        return None
    def dev(s, present, timeout):
        end = time.time() + timeout
        while time.time() < end:
            s.poll()
            if os.path.exists(DEV[s.p]) == present: return round(time.time() - s.t0, 3)
            time.sleep(POLL_S)
        return None
def finish(name, m, t_on, want_downs):
    t_dev = m.dev(True, DEV_TIMEOUT_S) if t_on is not None else None
    if t_dev is not None: m.until(lambda v: v < 15, HOLD_S)  # hold: ends early on a drop
    downs = sum(1 for e in m.edges if e[1] == 'down')
    ok = t_on is not None and t_dev is not None and m.v > 15 and downs == want_downs
    print(f'{"PASS" if ok else "FAIL"} {name}: 20 V at {t_on} s, device at {t_dev} s, end {m.v:.1f} V, VBUS edges {m.edges}', flush=True)
    return ok
def port_off(p):
    h.hub.port[p].setEnabled(False); m = Mon(p)
    t = m.until(lambda v: v < OFF_V, 3)
    if t is None: print(f'WARN port {p} off: VBUS still {m.v:.1f} V after 3 s', flush=True)
    time.sleep(OFF_HOLD_S)
def port_on(p, name):
    h.hub.port[p].setEnabled(True); m = Mon(p); m.last = False
    return finish(name, m, m.until(lambda v: v > 15, ON_TIMEOUT_S), 0)
def poweron(name, p): port_off(p); return port_on(p, name)
def hardreset(name, p):
    m = Mon(p); m.poll(); h.pd[p].request(0)
    if m.until(lambda v: v < 4, 1) is None:
        print(f'FAIL {name}: VBUS did not drop after the Hard Reset', flush=True); return False
    return finish(name, m, m.until(lambda v: v > 15, ON_TIMEOUT_S), 1)
def warm(name, p):
    m = Mon(p); m.poll()
    try: r = subprocess.run(['picotool', 'reboot', '-f', '--ser', SER[p]], capture_output=True, timeout=CMD_TIMEOUT_S).returncode
    except subprocess.TimeoutExpired: r = 'timeout'
    t_gone = m.dev(False, 3)
    if r != 0 or t_gone is None:
        print(f'FAIL {name}: picotool {r}, device gone at {t_gone} s', flush=True); return False
    return finish(name, m, 0.0, 0)
if __name__ == '__main__':
    for t in (sys.argv[1:] or ['A', 'B', 'C', 'D', 'E']):
        if t == 'A':
            for i in range(3): poweron(f'A{i+1} port 2 power-on, port 1 on', 2)
        elif t == 'B':
            port_off(1)
            for i in range(2): poweron(f'B{i+1} port 2 power-on, port 1 off', 2)
            port_on(1, 'B port 1 on again')
        elif t == 'C':
            for i in range(2): poweron(f'C{i+1} port 1 power-on, port 2 on', 1)
        elif t == 'D':
            for p in (1, 2):
                for i in range(2): warm(f'D{i+1} warm reboot port {p}', p)
        elif t == 'E':
            for p, q in ((2, 1), (1, 2)):
                for i in range(3): hardreset(f'E{i+1} Hard Reset port {p}, port {q} on', p)
                port_off(q)
                for i in range(3): hardreset(f'E{i+4} Hard Reset port {p}, port {q} off', p)
                port_on(q, f'E port {q} on again')
    h.disconnect()
