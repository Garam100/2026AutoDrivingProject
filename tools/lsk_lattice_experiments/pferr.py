import sys
import numpy as np
# pferr.py TRACE.csv : localisation error statistics (development diagnostics)
rows = [l.strip().split(',') for l in open(sys.argv[1])]
h = rows[0]; R = [dict(zip(h, r)) for r in rows[1:]]
e = np.array([float(r['pos_err']) for r in R if r.get('pos_err') not in (None, 'nan')])
y = np.array([abs(float(r['yaw_err'])) for r in R if r.get('yaw_err') not in (None, 'nan')])
v = np.array([float(r['v']) for r in R if r.get('pos_err') not in (None, 'nan')])
if len(e):
    print('pos err m: median %.3f p90 %.3f max %.3f | yaw err rad: median %.3f p90 %.3f max %.3f | n %d' % (
        np.median(e), np.percentile(e, 90), e.max(), np.median(y), np.percentile(y, 90), y.max(), len(e)))
    for lo, hi in [(0, 2), (2, 4), (4, 6), (6, 10)]:
        m = (v >= lo) & (v < hi)
        if m.any():
            print('  v %d-%d m/s: pos err median %.3f p90 %.3f' % (lo, hi, np.median(e[m]), np.percentile(e[m], 90)))
