#!/bin/bash
# abrun1.sh : interleaved final / speed_scale 0.95 (16 runs each)
cd /home/misys/shared_dir/claude_work/lattice_pp
export NO_RVIZ=1

bash lqx.sh qab7.txt > qab7.out 2>&1
echo AB7_DONE > ab7.out
