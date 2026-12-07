# gen_cal.py <start theta0 deg el.> [rev/s]: board 1 test of foc_cal_theta0 (the firmware theta0 calibration from v_ed, 2026-12-07).
# Sets the start theta0 with dyn_set (the firmware stores it), then foc_cal_theta0 (default speed: EMF at half of |u| max). The runner sets the original value at the end (restore_th.txt).
import sys
th = float(sys.argv[1]); v = sys.argv[2] if len(sys.argv) > 2 else ''
seq = ['foc_set v_max 9', 'foc_set a_max 100', 'foc_set w_trip 12', 'dyn_set theta0_deg %.2f' % th, 'sleep:1.5', 'drv_en', 'sleep:0.3',
       'say:foc_cal_theta0 from %.2f deg el.%s' % (th, (' at %s rev/s' % v) if v else ''), ('foc_cal_theta0 %s' % v).strip(), 'sleep:1.0', 'loop_end_delay 0',
       'wait:foc: cal theta0: (done|the pass limit|abort):150', 'sleep:1.5', 'loop_end_delay', 'sleep:0.3', 'dyn_param', 'sleep:0.5', 'say:end']
print('\n'.join(seq))
