#!/bin/bash
# abrun1.sh : interleaved v89 / v94 (16 runs each)
cd /home/misys/shared_dir/claude_work/lattice_pp
export NO_RVIZ=1

bash lqx.sh qab2.txt > qab2.out 2>&1
echo AB2_DONE > ab2.out
