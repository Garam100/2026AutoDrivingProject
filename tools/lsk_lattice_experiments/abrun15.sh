#!/bin/bash
# abrun15.sh : after ab14 : v99 base vs v104 path consistency vs v105 wall cost 0.15
cd /home/misys/shared_dir/claude_work/lattice_pp
export NO_RVIZ=1
while pgrep -f myrun.py >/dev/null; do sleep 10; done
bash lqx.sh qab15.txt > qab15.out 2>&1
echo AB15_DONE > ab15.out
