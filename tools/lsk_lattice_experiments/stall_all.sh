#!/bin/bash
# stall_all.sh PREFIX : stop / creep time per run of a benchmark set
cd /home/misys/shared_dir/claude_work/lattice_pp/results
python3 ../stallstat.py $(ls -d ${1}_s* | xargs -n1 basename) 2>&1 | grep '=='
