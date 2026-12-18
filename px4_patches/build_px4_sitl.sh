#!/usr/bin/env bash
# Build the PX4 SITL binary used by `python -m safmc_sim.px4sitl`.
# PX4 v1.16.0 (the firmware on drone 6) from the official repository, plus one upstream EKF2 fix
# (commit 75f9a32 on release/1.16: optical flow can start when the range finder is the height reference).
# PX4's own build dependencies must be installed first: see docs/px4_sitl.md.
set -euo pipefail
DEST="${1:-$HOME/PX4-Autopilot}"
HERE="$(cd "$(dirname "$0")" && pwd)"
if [ ! -d "$DEST/.git" ]; then
  git clone --branch v1.16.0 --depth 1 --recurse-submodules --shallow-submodules \
    https://github.com/PX4/PX4-Autopilot.git "$DEST"
fi
cd "$DEST"
if git apply --check "$HERE/0001-ekf2-flow-start-range-hgt-ref.patch" 2>/dev/null; then
  git apply "$HERE/0001-ekf2-flow-start-range-hgt-ref.patch"
else
  echo "flow-start patch already applied (or does not apply): check src/modules/ekf2/EKF/aid_sources/optical_flow/optical_flow_control.cpp"
fi
make px4_sitl_default
echo "Built $DEST/build/px4_sitl_default/bin/px4. Point the sim at it with PX4_DIR=$DEST"
