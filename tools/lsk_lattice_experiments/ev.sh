#!/bin/bash
# ev.sh RUN... : obstacle layouts, lap times, collisions and stall events of finished runs
cd /home/leepl/shared_dir/claude_work/lattice_pp/results
for r in "$@"; do
  echo "== $r"
  grep -E 'lap [0-9]+ \[|lap [0-9]+ +[0-9.]+ s' $r/race.log | sed 's/.*obstacle_spawner\]: //; s/.*scorer\]: //' | cut -c1-170
  python3 - "$r" <<'EOF'
import json, glob, sys
f = glob.glob(sys.argv[1] + '/race/*.json')
if f:
    j = json.load(open(f[0])); print('collision_events', j['collision_events'])
EOF
  echo "no-path warnings: $(grep -c 'no path' $r/lattice.log)"
  grep 'recovery' $r/lattice.log | tail -4 | cut -c1-200
  cat $r/summary.json 2>/dev/null; echo
done
