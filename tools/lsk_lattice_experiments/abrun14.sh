#!/bin/bash
# abrun13.sh : after ab12 : v99 at 0.95 (base) vs a_lat 10 vs speed_scale 1.0 vs hybrid-A* speed 0.6
cd /home/misys/shared_dir/claude_work/lattice_pp
export NO_RVIZ=1
while pgrep -f myrun.py >/dev/null; do sleep 10; done
bash lqx.sh qab14.txt > qab14.out 2>&1
echo AB14_DONE > ab14.out
