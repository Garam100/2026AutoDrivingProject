#!/bin/bash
# stallpose.sh RUN [LAP] : last trace pose (x y yaw wrapped) and that lap's obstacle ids
cd /home/leepl/shared_dir/claude_work/lattice_pp/results
r=$1; lap=${2:-0}
tail -1 $r/debug/lattice_trace.csv | awk -F, '{y=$4; while (y>3.14159) y-=6.28318; while (y<-3.14159) y+=6.28318; printf "--x0 %s --y0 %s --th0 %.3f ", $2, $3, y}'
grep "lap $lap \[" $r/race.log | grep -o 's[0-9]*d[-+0-9]*t[0-9]' | paste -sd, -
