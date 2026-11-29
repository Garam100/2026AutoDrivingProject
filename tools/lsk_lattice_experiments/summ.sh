#!/bin/bash
# summ.sh RUN... : collisions, laps and lap-0 layout per run
cd /home/leepl/shared_dir/claude_work/lattice_pp/results
for r in "$@"; do
  echo "== $r"
  grep -h 'lap [0-9]*  \|collision #' $r/race.log | grep scorer | sed 's/.*\[scorer\]: //' | head -12
  grep -h 'lap 0 \[' $r/race.log | sed 's/.*obstacles — //' | cut -c1-200
  echo "no_path $(grep -c 'no path' $r/lattice.log)"
done
