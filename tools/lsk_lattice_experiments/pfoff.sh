#!/bin/bash
# pfoff.sh "opts1" "opts2" ... : offline PF replay variants on the lp71 recording
source /opt/ros/humble/setup.bash; cd /home/misys/forza_ws/race_stack; source install/setup.bash
for o in "$@"; do
  python3 /home/misys/shared_dir/claude_work/lattice_pp/pfoffline.py ${DATA:-/home/misys/shared_dir/claude_work/lattice_pp/results/lp71_scandiag_s2/scaneval.npz} stack_master/maps/berlin/berlin.yaml $o 2>&1 | head -2
done
