#!/bin/bash
# resume15.sh : runs started on battery power (throttled CPU) are set aside, ab15 restarts from scratch, then ab16
cd /home/misys/shared_dir/claude_work/lattice_pp
while pgrep -f myrun.py >/dev/null || [ -f smoke.lock ]; do sleep 10; done
mkdir -p results/_battery_20261128
mv results/oo* results/_battery_20261128/ 2>/dev/null
mv qab15.out results/_battery_20261128/ 2>/dev/null
bash abrun15.sh
bash abrun16.sh
bash abrun17.sh
