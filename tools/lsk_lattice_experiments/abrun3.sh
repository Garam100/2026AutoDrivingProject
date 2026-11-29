#!/bin/bash
# abrun1.sh : interleaved final(v89) / v95 (16 runs each)
cd /home/misys/shared_dir/claude_work/lattice_pp
export NO_RVIZ=1

bash lqx.sh qab3.txt > qab3.out 2>&1
echo AB3_DONE > ab3.out
