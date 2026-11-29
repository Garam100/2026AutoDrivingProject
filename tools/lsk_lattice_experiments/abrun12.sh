#!/bin/bash
# abrun12.sh : v99 vs v102 (curvature smoothed for the speed limit) vs v103 (brake-only friction shaping), all at 0.95
cd /home/misys/shared_dir/claude_work/lattice_pp
export NO_RVIZ=1
while pgrep -f myrun.py >/dev/null; do sleep 10; done
bash lqx.sh qab12.txt > qab12.out 2>&1
echo AB12_DONE > ab12.out
