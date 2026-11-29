#!/bin/bash
# pair.sh : two benchmark sets back to back without rviz (v89 -> lp121, lp122)
cd /home/misys/shared_dir/claude_work/lattice_pp
export NO_RVIZ=1
LATTICE_FILE=$PWD/lattice_v89.py bash lq.sh q121.txt > q121.out 2>&1
LATTICE_FILE=$PWD/lattice_v89.py bash lq.sh q122.txt > q122.out 2>&1
echo PAIR_DONE > pair.out
