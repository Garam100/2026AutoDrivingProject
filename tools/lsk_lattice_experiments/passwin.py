"""passwin.py RUN : every pass through the lap-line box x 5.5-6.6, y -13.6..-10.5: yaw, v, cmd, steer, lim per row (clean passes vs crash)."""
import sys, csv
R = list(csv.DictReader(open('/home/misys/shared_dir/claude_work/lattice_pp/results/' + sys.argv[1] + '/debug/lattice_trace.csv')))
inbox = lambda r: 5.5 < float(r['x']) < 6.6 and -13.6 < float(r['y']) < -10.5
prev = False
for r in R:
    b = inbox(r)
    if b and not prev: print('-- pass t', r['t'])
    if b: print(f"  y {float(r['y']):6.2f} yaw {float(r['yaw']):+.2f} v {float(r['v']):.2f} cmd {float(r['cmd']):.2f} st {float(r['steer']):+.3f} tight {float(r['tight']):+.2f} {r['lim']}")
    prev = b
