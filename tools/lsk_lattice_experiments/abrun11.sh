#!/bin/bash
# abrun11.sh : after ab10 : v101 at 0.95 (base) vs hybrid-A* recovery speed 0.6 vs speed_scale 1.0
cd /home/misys/shared_dir/claude_work/lattice_pp
export NO_RVIZ=1
until [ -f ab10.out ]; do sleep 20; done
bash lqx.sh qab11.txt > qab11.out 2>&1
echo AB11_DONE > ab11.out
