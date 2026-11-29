"""laps.py PREFIX : per-run status and lap times."""
import sys, glob, json
for d in sorted(glob.glob('/home/misys/shared_dir/claude_work/lattice_pp/results/' + sys.argv[1] + '_s*')):
    try:
        j = json.load(open(d + '/summary.json'))
    except Exception:
        continue
    r = j.get('race') or {}
    print(d.split('/')[-1], j['status'], [round(l['time'], 1) for l in r.get('laps', []) if not l.get('partial')])
