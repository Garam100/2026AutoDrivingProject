#!/bin/bash
# pfe.sh RUN... : PF error lines and race status for pf_eval runs
for r in "$@"; do
  f=/home/leepl/shared_dir/claude_work/lattice_pp/results/$r
  echo "== $r"
  grep -o 'PFERR.*' $f/pfeval.log | tail -${N:-40}
  tail -2 $f/race.log
  [ -f $f/summary.json ] && python3 -c "import json;j=json.load(open('$f/summary.json'));print(j['status'],j.get('race',{}) and j['race'].get('laps'))"
done
