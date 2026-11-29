#!/bin/bash
# pair.sh : two benchmark sets back to back without rviz (v87 -> lp117, lp118)
cd /home/misys/shared_dir/claude_work/lattice_pp
export NO_RVIZ=1
LATTICE_FILE=$PWD/lattice_v87.py bash lq.sh q117.txt > q117.out 2>&1
LATTICE_FILE=$PWD/lattice_v87.py bash lq.sh q118.txt > q118.out 2>&1
echo PAIR_DONE > pair.out
