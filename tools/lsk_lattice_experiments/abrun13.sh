#!/bin/bash
# abrun13.sh : after ab12 : v102 at 0.95 (base) vs a_lat 10 vs speed_scale 1.0 vs hybrid-A* speed 0.6
cd /home/misys/shared_dir/claude_work/lattice_pp
export NO_RVIZ=1
until [ -f ab12.out ]; do sleep 20; done
bash lqx.sh qab13.txt > qab13.out 2>&1
echo AB13_DONE > ab13.out
