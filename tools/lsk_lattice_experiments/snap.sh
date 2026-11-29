#!/bin/bash
# snap.sh RUN OUTNAME [k] : render the k-th last no-path snapshot of a run and print the trace tail
L=/home/misys/shared_dir/claude_work/lattice_pp
D=$L/results/$1/debug
f=$(ls $D/*.npz | tail -${3:-1} | head -1)
echo "snapshot $f"
python3 $L/plotsnap.py $f $L/$2
python3 $L/trace_tail.py 14 1 $D/lattice_trace.csv
