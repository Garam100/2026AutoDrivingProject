#!/bin/bash
# locstat.sh RUN... : collision line, localisation error stats and pose debug lines
L=/home/misys/shared_dir/claude_work/lattice_pp
for r in "$@"; do
  echo "== $r"
  grep -h 'collision #' $L/results/$r/race.log | sed 's/.*\[scorer\]: //'
  python3 $L/pferr.py $L/results/$r/debug/lattice_trace.csv
  grep POSE $L/results/$r/lattice.log | tail -3 | cut -c55-330
done
