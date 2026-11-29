#!/bin/bash
for r in "$@"; do
  f=/home/leepl/shared_dir/claude_work/lattice_pp/results/$r/base.log
  echo "== $r resets $(grep -c 'Resetting to uniform' $f) concurrency $(grep -c 'Concurrency' $f)"
  grep 'particle_filter' $f | grep -v -i 'warn\|deprecat\|declar\|^\s*$' | tail -8 | cut -c1-200
done
