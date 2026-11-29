#!/bin/bash
# pair6.sh : v90 twice without rviz (lp123, lp124); waits until the v89 queue q122 is done
cd /home/misys/shared_dir/claude_work/lattice_pp
export NO_RVIZ=1
until grep -q QUEUE_DONE q122.out 2>/dev/null; do sleep 20; done
LATTICE_FILE=$PWD/lattice_v90.py bash lq.sh q123.txt > q123.out 2>&1
LATTICE_FILE=$PWD/lattice_v90.py bash lq.sh q124.txt > q124.out 2>&1
echo PAIR6_DONE > pair6.out
