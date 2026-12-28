#!/usr/bin/env bash
# Run a command on the robot with everything set up. With launch arguments, start navigation:
#   ./robot.sh mode:=match motion:=true
#   ./robot.sh run nav_bringup preflight
#   ./robot.sh param set /nav_planner max_speed 0.5
set -eo pipefail
cd "$(dirname "$(readlink -f "$0")")"
pixi=$(command -v pixi || echo ~/.pixi/bin/pixi)
case "${1:-}" in
  *:=*) set -- launch nav_bringup robot.launch.py foxglove:=true "$@" ;;
esac
exec "$pixi" run bash -c 'source install/setup.bash
  source localization/.trilio/install/setup.bash
  source foxglove/.bridge/install/local_setup.bash; exec ros2 "$@"' _ "$@"
