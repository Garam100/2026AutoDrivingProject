#!/bin/bash
# cols.sh PREFIX : collision line of every run whose name starts with PREFIX
cd /home/misys/shared_dir/claude_work/lattice_pp/results
for r in $1*; do
  c=$(grep -h 'collision #' $r/race.log 2>/dev/null | sed 's/.*scorer\]: //')
  [ -n "$c" ] && echo "$r: $c"
done
