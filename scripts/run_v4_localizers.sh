#!/usr/bin/env bash
# Bat dong thoi 3 node tb4_localizer (V4) tren laptop cho robot1, robot2, robot3
# Su dung:
#   ~/New_Era/ROS2-Learning/scripts/run_v4_localizers.sh            # Tu dinh vi Global Search (khong can initial_pose)
#   ~/New_Era/ROS2-Learning/scripts/run_v4_localizers.sh --with-init # Truyen san initial_pose R1, R2, R3 (du phong)
set -euo pipefail

export CYCLONEDDS_URI="file://$HOME/New_Era/ROS2-Learning/config/cyclonedds_multi.xml"
set +u
source /opt/ros/jazzy/setup.bash
source "$HOME/localizer_ws/install/setup.bash"
set -u

MAP_YAML="${MAP_YAML:-$HOME/New_Era/ROS2-Learning/maps/kltn_arena_v4.yaml}"
PARAMS_YAML="${PARAMS_YAML:-}"
WITH_INIT=0
if [[ "${1:-}" == "--with-init" ]]; then
  WITH_INIT=1
fi

PIDS=()
cleanup() {
  trap - INT TERM EXIT
  echo "[V4] Dang dung ca 3 node tb4_localizer..."
  for p in "${PIDS[@]}"; do kill "$p" 2>/dev/null || true; done
  wait 2>/dev/null || true
}
trap cleanup INT TERM EXIT

launch_one() {
  local ns="$1"
  local init_arg="$2"
  local extra=()
  if [[ -n "$PARAMS_YAML" ]]; then
    extra+=("params:=$PARAMS_YAML")
  fi
  if [[ "$WITH_INIT" -eq 1 ]]; then
    extra+=("initial_pose:=$init_arg")
  fi
  ros2 launch tb4_localizer localizer.launch.py \
    namespace:="$ns" map_yaml:="$MAP_YAML" "${extra[@]}" &
  PIDS+=("$!")
}

echo "[V4] Khoi chay 3 node tb4_localizer | map=$MAP_YAML | params=${PARAMS_YAML:-DEFAULT_MENTOR} (with_init=$WITH_INIT)"
launch_one robot1 "[-1.609,  1.228, 0.7349]"
launch_one robot2 "[-1.072,  0.635, 0.7349]"
launch_one robot3 "[ 0.557, -1.168, 0.7349]"

wait
