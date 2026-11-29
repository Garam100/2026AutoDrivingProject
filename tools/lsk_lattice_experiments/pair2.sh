#!/bin/bash
# pair.sh : two benchmark sets back to back without rviz (v74 -> lp115, v82 -> lp116)
cd /home/misys/shared_dir/claude_work/lattice_pp
export NO_RVIZ=1
LATTICE_FILE=$PWD/lattice_v74.py bash lq.sh q115.txt > q115.out 2>&1
LATTICE_FILE=$PWD/lattice_v82.py bash lq.sh q116.txt > q116.out 2>&1
echo PAIR_DONE > pair.out
