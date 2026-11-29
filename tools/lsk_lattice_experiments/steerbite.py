"""steerbite.py PREFIX... : how often the commanded steering asks for more lateral acceleration
(v^2 tan(steer)/L) than friction allows, overall and in the 1.5 s before collisions."""
import sys, glob, csv, math, os, re
L = 0.3302
for thr in (9.0, 10.0, 12.0):
    tot = bite = 0
    for pre in sys.argv[1:]:
        for f in glob.glob('results/' + pre + '_s*/debug/lattice_trace.csv'):
            for r in csv.DictReader(open(f)):
                v = float(r['v']); a = v * v * math.tan(abs(float(r['steer']))) / L
                tot += 1; bite += a > thr
    print(f'a_lat cmd > {thr}: {bite}/{tot} rows ({100*bite/tot:.2f}%)')
