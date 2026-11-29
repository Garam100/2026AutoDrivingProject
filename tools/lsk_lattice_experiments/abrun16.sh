#!/bin/bash
# abrun16.sh : after ab15 : v99 base vs v106 straight braking on no-path vs v107 also on tight braking
cd /home/misys/shared_dir/claude_work/lattice_pp
export NO_RVIZ=1
while pgrep -f myrun.py >/dev/null; do sleep 10; done
bash lqx.sh qab16.txt > qab16.out 2>&1
echo AB16_DONE > ab16.out
