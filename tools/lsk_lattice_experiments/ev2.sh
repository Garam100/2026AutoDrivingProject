#!/bin/bash
# ev2.sh RUN [N] : first stall/recovery lines and the last N trace rows (run inside the container)
cd /home/misys/shared_dir/claude_work/lattice_pp/results
r=$1; n=${2:-25}
grep -E 'no path|recovery' $r/lattice.log | head -8 | cut -c60-300
python3 ../trace_tail.py $n 1 $r/debug/lattice_trace.csv 2>&1 | tail -$n
