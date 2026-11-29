#!/bin/bash
# offline dispersion sweep at several update rates on a recording (scan + EKF odom + GT)
R=${R:-/home/misys/shared_dir/claude_work/lattice_pp/results/lp75_rec_s2}
O=$R/odomeval_early_fusion_odom.npy
source /opt/ros/humble/setup.bash; cd /home/misys/forza_ws/race_stack; source install/setup.bash
for disp in "dx=0.12 dy=0.08 dth=0.05" "dx=0.08 dy=0.08 dth=0.05" "dx=0.12 dy=0.05 dth=0.04"; do
  for ev in 2 6 10; do
    echo -n "$disp every=$ev : "
    python3 /home/misys/shared_dir/claude_work/lattice_pp/pfoffline.py $R/scaneval.npz stack_master/maps/berlin/berlin.yaml odom=$O every=$ev $disp 2>&1 | sed -n 2p
  done
done
