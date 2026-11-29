#!/bin/bash
# abrun17.sh : v99 base vs v108 reduced-lock safe Hybrid A* pass
cd /home/misys/shared_dir/claude_work/lattice_pp
export NO_RVIZ=1
while pgrep -f myrun.py >/dev/null; do sleep 10; done
bash lqx.sh qab17.txt > qab17.out 2>&1
echo AB17_DONE > ab17.out
