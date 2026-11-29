#!/bin/bash
# tailtrace.sh N RUN... : last N trace rows (t,x,y,yaw,v,cmd,steer,Ld,tight,found,lim) of each run
n=$1; shift
for r in "$@"; do
  echo "== $r"
  tail -$n /home/leepl/shared_dir/claude_work/lattice_pp/results/$r/debug/lattice_trace.csv | cut -d, -f1-8,11,12,16
done
