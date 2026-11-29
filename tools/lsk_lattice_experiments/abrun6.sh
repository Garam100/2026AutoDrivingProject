#!/bin/bash
# abrun1.sh : interleaved final / v97 mppi (16 runs each)
cd /home/misys/shared_dir/claude_work/lattice_pp
export NO_RVIZ=1

bash lqx.sh qab6.txt > qab6.out 2>&1
echo AB6_DONE > ab6.out
