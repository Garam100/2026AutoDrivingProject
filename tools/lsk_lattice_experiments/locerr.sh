#!/bin/bash
# locerr.sh RUN... : localisation error vs GT (development runs), timing, rviz lines in base log
for r in "$@"; do
  f=/home/leepl/shared_dir/claude_work/lattice_pp/results/$r
  echo "== $r"
  grep -o 'MATCHERR.*' $f/lattice.log | tail -6
  grep -o 'POSE.*' $f/lattice.log | tail -3 | cut -c1-220
  grep -o 'max_ms.*mean_ms [0-9.]*' $f/lattice.log | tail -1
  echo "rviz lines in base.log: $(grep -c rviz $f/base.log)"; grep rviz $f/base.log | tail -2 | cut -c1-160
  python3 -c "import json;j=json.load(open('$f/summary.json'));print(j['status'],j['race']['collision_events'] if j.get('race') else '')"
done
