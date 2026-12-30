#!/usr/bin/env bash
# SPDX-License-Identifier: MIT OR Apache-2.0
# Copyright (c) 2026 hxyulin <hxyulin@proton.me>
# Run a command in a built nav-2027 checkout's own environment, on loopback only:
#   scripts/with-nav.sh /path/to/nav-2027 ros2 launch launch/nav2027.launch.py robot:=0
# Uses that checkout's Pixi environment as it is: nothing there is installed or updated.
# NAV_PIXI_MANIFEST names another checkout's pixi.toml when a copy has no environment of its own.
set -eo pipefail
here="$(cd "$(dirname "$0")/.." && pwd)"
if [[ "$1" != --inside ]]; then
  [[ $# -ge 2 ]] || { echo "usage: $0 NAV_2027_CHECKOUT COMMAND..." >&2; exit 2; }
  nav="$(cd "$1" && pwd)"
  shift
  exec pixi run --as-is --manifest-path "${NAV_PIXI_MANIFEST:-$nav/pixi.toml}" \
    bash "$here/scripts/with-nav.sh" --inside "$nav" "$here" "$@"
fi
shift
export PIXI_PROJECT_ROOT="$1" # where nav_bringup looks for arenas/ and localization/
shift
cd "$PIXI_PROJECT_ROOT"
for setup in install/setup.bash localization/.trilio/install/setup.bash; do
  [[ -f "$setup" ]] || { echo "nav-2027 is not built: no $PIXI_PROJECT_ROOT/$setup" >&2; exit 1; }
  source "$setup"
done
cd "$1"
shift
export PYTHONDONTWRITEBYTECODE=1
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
export CYCLONEDDS_URI="${CYCLONEDDS_URI:-file://$here/config/cyclonedds-loopback.xml}"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-SYSTEM_DEFAULT}"
exec "$@"
