#!/bin/bash
# abrun1.sh : interleaved final / final + a_lat 10 (16 runs each)
cd /home/misys/shared_dir/claude_work/lattice_pp
export NO_RVIZ=1

bash lqx.sh qab4.txt > qab4.out 2>&1
echo AB4_DONE > ab4.out
