import json, sys, numpy as np
R = json.load(open(sys.argv[1]))
# runs in log order: assign a run index each time fw changes
run = 0; prev = None
for r in R:
    if r['fw'] != prev: run += 1; prev = r['fw']
    r['run'] = run
for st in ('fast', 'slow'):
    print(st)
    for fw in ('lff0', 'lff0.5', 'lff1'):
        out = []
        for rn in sorted(set(r['run'] for r in R if r['fw'] == fw)):
            S = [r for r in R if r['fw'] == fw and r['run'] == rn and r['lab'].startswith(st)]
            out.append('run %d: change %5.2f (mean %+5.2f) after %5.2f pre %5.2f case max %5.1f lag %4.0f' % (rn, np.mean([s['e_rms'] for s in S]), np.mean([s['e_mean'] for s in S]), np.mean([s['a_rms'] for s in S]), np.mean([s['pre_rms'] for s in S if s['pre_rms'] is not None]), np.mean([s['case_max'] for s in S]), np.mean([s['lag_us'] for s in S])))
        print('  %-7s ' % fw + ' | '.join(out))
    # per case, change e rms per setting (mean of 2 runs)
    for c in range(1, 6):
        lab = '%s C %d' % (st, c); row = []
        for fw in ('lff0', 'lff0.5', 'lff1'):
            S = [r for r in R if r['fw'] == fw and r['lab'] == lab]
            row.append('%5.2f/%5.2f' % (np.mean([s['e_rms'] for s in S]), np.mean([s['pre_rms'] or np.nan for s in S])))
        v = [r for r in R if r['lab'] == lab][0]
        print('   %s %5.1f->%5.1f  change/pre l_ff 0, 0.5, 1: %s' % (lab, v['v1'], v['v2'], '  '.join(row)))
