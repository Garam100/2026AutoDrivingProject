#!/bin/bash
# col.sh RUN... : collision lines, PF error summary, lattice timing
for r in "$@"; do
  f=/home/leepl/shared_dir/claude_work/lattice_pp/results/$r
  echo "== $r"
  grep -h 'collision #' $f/race.log | sed 's/.*scorer\]: //'
  grep -h ' lap [0-9]* .* s ' $f/race.log | grep scorer | sed 's/.*scorer\]: //' | tail -5
  grep -o 'PFERR.*' $f/pfeval.log 2>/dev/null | tail -1 | cut -c1-120
  grep -o 'max_ms.*mean_ms [0-9.]*' $f/lattice.log | tail -1
done
