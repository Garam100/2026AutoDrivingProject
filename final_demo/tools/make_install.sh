#!/bin/bash
# 이 스크립트는 이석규 담당
# usage: bash final_demo/tools/make_install.sh [OUTDIR]   ->  OUTDIR/install_final_demo.sh  (default /tmp)
# Packs every file this team changed or added (repository paths, listed below) behind install_head.sh.
# Run it from a checkout of the branch the demo image is built from, so the installer and the image agree.
set -e
R=$(cd "$(dirname "$0")/../.." && pwd)
OUT=$(cd "${1:-/tmp}" && pwd)
S=$(mktemp -d)
mkdir "$S/race_stack" "$S/maps" "$S/final_setting"
cd "$R"
tar cf - berlin_racing/*.py berlin_trajectory_driver.py sensor_speed_odom.py final_demo/*.sh final_demo/*.py \
  particle_filter/particle_filter/particle_filter.py particle_filter/config/localize.yaml | tar xf - -C "$S/race_stack"
cp -r stack_master/maps/berlin "$S/maps/"   # installed only when the container has no berlin map
# the professor's 12-11 distribution, unmodified; installed only when the container does not have it yet
tar cf - stack_master/config/SIM/sim.yaml utilities/nodes/race_manager/config/race_manager_params.yaml \
  utilities/nodes/race_manager/race_manager/scorer.py utilities/nodes/race_manager/race_manager/obstacle_spawner.py \
  utilities/nodes/race_manager/race_manager/report.py | tar xf - -C "$S/final_setting"
cp final_demo/tools/install_head.sh "$OUT/install_final_demo.sh"
tar czf - -C "$S" --owner=0 --group=0 --mode=u+rw,go+r . | base64 -w 76 >> "$OUT/install_final_demo.sh"
(cd "$S" && find . -type f | sort | xargs md5sum) > "$OUT/install_final_demo.payload.md5"
rm -rf "$S"
ls -la "$OUT/install_final_demo.sh"; wc -l < "$OUT/install_final_demo.payload.md5"
