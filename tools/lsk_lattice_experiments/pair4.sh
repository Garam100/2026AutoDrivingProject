#!/bin/bash
# pair.sh : two benchmark sets back to back without rviz (v87 + ha_speed 0.6 -> lp119, lp120)
cd /home/misys/shared_dir/claude_work/lattice_pp
export NO_RVIZ=1
LATTICE_FILE=$PWD/lattice_v87.py bash lq.sh q119.txt > q119.out 2>&1
LATTICE_FILE=$PWD/lattice_v87.py bash lq.sh q120.txt > q120.out 2>&1
echo PAIR_DONE > pair.out
