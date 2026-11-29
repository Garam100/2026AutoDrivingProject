#!/bin/bash
# pair6.sh : v91 twice without rviz (lp125, lp126)
cd /home/misys/shared_dir/claude_work/lattice_pp
export NO_RVIZ=1

LATTICE_FILE=$PWD/lattice_v91.py bash lq.sh q125.txt > q125.out 2>&1
LATTICE_FILE=$PWD/lattice_v91.py bash lq.sh q126.txt > q126.out 2>&1
echo PAIR7_DONE > pair7.out
