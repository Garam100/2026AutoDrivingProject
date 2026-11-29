"""bench.py PREFIX... : one-line summary per benchmark set (runs named PREFIX_s<seed>_o<n>)."""
import sys, glob, json, os, numpy as np
root = '/home/misys/shared_dir/claude_work/lattice_pp/results/'
for pre in sys.argv[1:]:
    clean, coll, laps, runs, stopped = 0, 0, [], 0, []
    for d in sorted(glob.glob(root + pre + '_s*')):
        try:
            j = json.load(open(d + '/summary.json'))
        except Exception:
            continue
        runs += 1
        race = j.get('race') or {}
        lp = [l['time'] for l in race.get('laps', []) if l.get('total', 0) == 0 and not l.get('partial')]
        clean += len(lp); laps += lp
        if j['status'] == 'collision':
            coll += 1
    if runs:
        L = np.array(laps) if laps else np.array([np.nan])
        print(f'{pre:12s} runs {runs} collisions {coll} clean_laps {clean} lap median {np.nanmedian(L):.2f} '
              f'p25 {np.nanpercentile(L, 25):.2f} best {np.nanmin(L):.2f} laps<=13s {int((L <= 13).sum())}')
