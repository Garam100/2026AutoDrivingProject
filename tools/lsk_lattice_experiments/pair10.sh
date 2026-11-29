#!/bin/bash
# pair6.sh : v93 twice without rviz (lp131, lp132)
cd /home/misys/shared_dir/claude_work/lattice_pp
export NO_RVIZ=1

LATTICE_FILE=$PWD/lattice_v93.py bash lq.sh q131.txt > q131.out 2>&1
LATTICE_FILE=$PWD/lattice_v93.py bash lq.sh q132.txt > q132.out 2>&1
echo PAIR10_DONE > pair10.out
