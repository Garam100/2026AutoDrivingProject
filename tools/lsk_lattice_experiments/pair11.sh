#!/bin/bash
# pair6.sh : v89 control twice without rviz (lp133, lp134)
cd /home/misys/shared_dir/claude_work/lattice_pp
export NO_RVIZ=1

LATTICE_FILE=$PWD/lattice_v89.py bash lq.sh q133.txt > q133.out 2>&1
LATTICE_FILE=$PWD/lattice_v89.py bash lq.sh q134.txt > q134.out 2>&1
echo PAIR11_DONE > pair11.out
