#!/bin/bash
# pair.sh : two benchmark sets back to back without rviz (v82 -> lp113, v85 -> lp114)
cd /home/misys/shared_dir/claude_work/lattice_pp
export NO_RVIZ=1
LATTICE_FILE=$PWD/lattice_v82.py bash lq.sh q113.txt > q113.out 2>&1
LATTICE_FILE=$PWD/lattice_v85.py bash lq.sh q114.txt > q114.out 2>&1
echo PAIR_DONE > pair.out
