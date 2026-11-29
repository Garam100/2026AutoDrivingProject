"""trackerr.py PREFIX : plan tracking error (trace pos_err, yaw_err) by speed band over a benchmark set."""
import sys, glob, csv, numpy as np
rows = []
for f in glob.glob('/home/misys/shared_dir/claude_work/lattice_pp/results/' + sys.argv[1] + '_s*/debug/lattice_trace.csv'):
    for r in csv.DictReader(open(f)):
        try:
            rows.append((float(r['v']), abs(float(r['pos_err'])), abs(float(r['yaw_err'])), float(r['kmax']), float(r['Ld'])))
        except Exception:
            pass
a = np.array(rows)
for lo, hi in [(0, 1), (1, 3), (3, 5), (5, 7), (7, 10)]:
    m = (a[:, 0] >= lo) & (a[:, 0] < hi)
    if m.sum():
        print(f'v {lo}-{hi}: n {m.sum():6d} pos_err med {np.median(a[m, 1]):.3f} p90 {np.percentile(a[m, 1], 90):.3f} '
              f'yaw_err med {np.median(a[m, 2]):.3f} kmax med {np.median(a[m, 3]):.2f} Ld med {np.median(a[m, 4]):.2f}')
