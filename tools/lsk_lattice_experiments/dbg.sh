#!/bin/bash
# dbg.sh RUN [nsnap] [ntrace] : no-path snapshots and trace tail of one run
D=/home/misys/shared_dir/claude_work/lattice_pp/results/$1/debug
L=/home/misys/shared_dir/claude_work/lattice_pp
ls $D | wc -l
python3 $L/nopath.py ${2:-4} $D
python3 $L/trace_tail.py ${3:-12} 1 $D/lattice_trace.csv
