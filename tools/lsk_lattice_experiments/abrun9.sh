#!/bin/bash
# abrun9.sh : after ab8 : submission vs v99, both at speed_scale 0.95 (gg showed 0.95 >= 0.90)
cd /home/misys/shared_dir/claude_work/lattice_pp
export NO_RVIZ=1
until [ -f ab8.out ]; do sleep 20; done
bash lqx.sh qab9.txt > qab9.out 2>&1
echo AB9_DONE > ab9.out
