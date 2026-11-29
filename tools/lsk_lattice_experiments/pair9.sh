#!/bin/bash
# pair6.sh : v91 + stall_hold 3 twice without rviz (lp129, lp130)
cd /home/misys/shared_dir/claude_work/lattice_pp
export NO_RVIZ=1

LATTICE_FILE=$PWD/lattice_v91.py bash lq.sh q129.txt > q129.out 2>&1
LATTICE_FILE=$PWD/lattice_v91.py bash lq.sh q130.txt > q130.out 2>&1
echo PAIR9_DONE > pair9.out
