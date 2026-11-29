#!/bin/bash
# abrun8.sh : after the speed_scale 0.95 comparison (ab7) finishes: install the faster square_fit
# (identical results, backup kept), rebuild frenet_conversion, then interleave submission (hh89) / v99 (hh99)
cd /home/misys/shared_dir/claude_work/lattice_pp
export NO_RVIZ=1
until [ -f ab7.out ]; do sleep 20; done
R=/home/misys/forza_ws/race_stack
F=$R/utilities/libraries/frenet_conversion/frenet_conversion/square_fit.py
K=/home/misys/shared_dir/claude_work/backup_20261127; mkdir -p $K
cp $F $K/square_fit.py.orig
cp square_fit_fast.py $F
( cd $R && source /opt/ros/humble/setup.bash && source install/setup.bash && colcon build --packages-select frenet_conversion > $K/build_frenet.log 2>&1 )
echo "square_fit installed: $(sha256sum $F)" > ab8_setup.txt
bash lqx.sh qab8.txt > qab8.out 2>&1
echo AB8_DONE > ab8.out
