#!/bin/bash
# tracewin.sh RUN FROM_END TO_END STEP : trace rows between FROM_END and TO_END lines before the end, every STEP-th
f=/home/leepl/shared_dir/claude_work/lattice_pp/results/$1/debug/lattice_trace.csv
n=$(wc -l < "$f")
awk -F, -v s=$((n - $2)) -v e=$((n - $3)) -v k=$4 'NR>=s && NR<=e && NR%k==0' "$f" | cut -d, -f1-8,11,12,16
