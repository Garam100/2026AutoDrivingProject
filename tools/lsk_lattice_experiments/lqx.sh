#!/bin/bash
# lqx.sh QUEUEFILE : like lq.sh, but every line names its own driving code:
#   "NAME LATTICE_FILE SEED OBS POSE LAPS [-p k:=v ...]"   (interleaved A/B runs share the host conditions)
cd /home/misys/forza_ws/race_stack
source /opt/ros/humble/setup.bash; source .activate_forza.sh >/dev/null; source install/setup.bash
L=/home/misys/shared_dir/claude_work/lattice_pp
Q=$L/$1
while read -r N F S O P LAPS REST; do
  [ -z "$N" ] && continue
  rm -f /tmp/lattice_ring_*.npz /tmp/lattice_nopath_*.npz /tmp/lattice_mem_*.npy /tmp/lattice_trace.csv
  echo "=== $N $F seed=$S obs=$O pose=$P laps=$LAPS $REST $(date +%T)"
  LATTICE_FILE=$L/$F python3 $L/myrun.py $N --seed $S --obs $O --pose $P --laps $LAPS $REST 2>&1 | tail -1
  mkdir -p $L/results/$N/debug
  mv /tmp/lattice_ring_*.npz /tmp/lattice_nopath_*.npz /tmp/lattice_trace.csv $L/results/$N/debug/ 2>/dev/null
done < $Q
echo QUEUE_DONE
