#!/bin/bash
# abrun18.sh : v104 vs v111 (tight-gap limit applied along the whole path)
cd /home/misys/shared_dir/claude_work/lattice_pp
export NO_RVIZ=1
while pgrep -f myrun.py >/dev/null; do sleep 10; done
bash lqx.sh qab18.txt > qab18.out 2>&1
echo AB18_DONE > ab18.out
