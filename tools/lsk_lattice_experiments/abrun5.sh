#!/bin/bash
# abrun1.sh : interleaved final / v96 dev_curv (16 runs each)
cd /home/misys/shared_dir/claude_work/lattice_pp
export NO_RVIZ=1

bash lqx.sh qab5.txt > qab5.out 2>&1
echo AB5_DONE > ab5.out
