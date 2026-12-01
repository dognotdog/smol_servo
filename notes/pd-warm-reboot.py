import os, sys, time, subprocess
d, ser = sys.argv[1], sys.argv[2]
for k in range(int(sys.argv[3]) if len(sys.argv) > 3 else 2):
    t0 = time.time()
    while not os.path.exists(d) and time.time() - t0 < 10: time.sleep(0.02)
    time.sleep(1)
    try: r = subprocess.run(['picotool', 'reboot', '-f', '--ser', ser], capture_output=True, timeout=10).returncode
    except subprocess.TimeoutExpired: r = 'timeout'
    t0 = time.time(); ev = []; last = None
    while time.time() - t0 < 15:
        e = os.path.exists(d)
        if e != last: ev.append((round(time.time() - t0, 2), 'present' if e else 'gone')); last = e
        if e and len(ev) > 1: break
        time.sleep(0.02)
    print(f'warm reboot {k+1}: picotool {r}, {ev}', flush=True)
