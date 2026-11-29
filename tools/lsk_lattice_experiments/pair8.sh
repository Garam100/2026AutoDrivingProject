#!/bin/bash
# pair6.sh : v92 twice without rviz (lp127, lp128)
cd /home/misys/shared_dir/claude_work/lattice_pp
export NO_RVIZ=1

LATTICE_FILE=$PWD/lattice_v92.py bash lq.sh q127.txt > q127.out 2>&1
LATTICE_FILE=$PWD/lattice_v92.py bash lq.sh q128.txt > q128.out 2>&1
echo PAIR8_DONE > pair8.out
