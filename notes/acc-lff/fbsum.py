# fbsum.py: per variant (fb_<v>_s<seed>.log): fast change e rms, signed mean, lag, per case; mean over seeds
import sys, glob, re, numpy as np
sys.path.insert(0, sys.argv[1]); import sca
D = sys.argv[1] + '/log'
V = {}
for f in sorted(glob.glob(D + '/fb_*_s*.log')):
    v = re.search(r'fb_(\w+?)_s\d', f).group(1)
    for d in sca.load(f):
        r = sca.case(d)
        if r: V.setdefault(v, []).append(r)
for v, R in V.items():
    pc = ' '.join('%5.2f/%+5.2f' % (np.mean([r['e_rms'] for r in R if r['lab'] == 'fast C %d' % i]), np.mean([r['e_mean'] for r in R if r['lab'] == 'fast C %d' % i])) for i in range(1, 6))
    print('%-9s n %2d | e rms %5.2f bias %+5.2f lag %4.0f us pre %4.2f after %4.2f dq %.3f fb %.3f | per case rms/bias: %s' % (v, len(R), np.mean([r['e_rms'] for r in R]), np.mean([r['e_mean'] for r in R]),
          np.mean([r['lag_us'] for r in R]), np.nanmean([r['pre_rms'] or np.nan for r in R]), np.mean([r['a_rms'] for r in R]), np.mean([r['dq_rms'] for r in R]), np.mean([r['fb_rms'] for r in R]), pc))
