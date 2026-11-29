#!/bin/bash
# abrun10.sh : after ab9 : v99 vs v100 (friction-circle command shaping, a_fric 10 / 12), all at speed_scale 0.95
cd /home/misys/shared_dir/claude_work/lattice_pp
export NO_RVIZ=1
until [ -f ab9.out ]; do sleep 20; done
bash lqx.sh qab10.txt > qab10.out 2>&1
echo AB10_DONE > ab10.out
