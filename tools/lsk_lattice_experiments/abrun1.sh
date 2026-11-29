#!/bin/bash
# abrun1.sh : interleaved v89 / v93 (16 runs each) after the v89 control set (pair11) has finished
cd /home/misys/shared_dir/claude_work/lattice_pp
export NO_RVIZ=1
until [ -f pair11.out ]; do sleep 20; done
bash lqx.sh qab1.txt > qab1.out 2>&1
echo AB1_DONE > ab1.out
