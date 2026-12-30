#!/usr/bin/env bash
# Bat dong thoi 3 node tb4_localizer (V4) tren laptop cho robot1, robot2, robot3
# Su dung:
#   ~/New_Era/ROS2-Learning/scripts/run_v4_localizers.sh            # Tu dinh vi Global Search (khong can initial_pose)
#   ~/New_Era/ROS2-Learning/scripts/run_v4_localizers.sh --with-init # Truyen san initial_pose R1, R2, R3 (du phong)
set -euo pipefail

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$HOME/New_Era/ROS2-Learning/config/cyclonedds_multi.xml"
set +u
source /opt/ros/jazzy/setup.bash
source "$HOME/localizer_ws/install/setup.bash"
set -u

MAP_YAML="${MAP_YAML:-$HOME/New_Era/ROS2-Learning/maps/kltn_arena_v4_r2.yaml}"
DEFAULT_PARAMS_YAML="$HOME/localizer_ws/install/tb4_localizer/share/tb4_localizer/config/localizer.yaml"
PARAMS_YAML="${PARAMS_YAML:-$DEFAULT_PARAMS_YAML}"
POSE_TOPIC="${POSE_TOPIC:-pose_kltn}"
ROBOTS="${ROBOTS:-robot1 robot2 robot3}"
LOG_FILE="${LOG_FILE:-$HOME/New_Era/ROS2-Learning/logs/live_v4_localizers.log}"
WITH_INIT=0
if [[ "${1:-}" == "--with-init" ]]; then
  WITH_INIT=1
fi

mkdir -p "$(dirname "$LOG_FILE")"
exec > >(tee "$LOG_FILE") 2>&1

# range_correction = [0.0, b, c] do thuc te ngay Day 08
declare -A RANGE_CORR=(
  [robot1]="[0.0, 0.99801, -0.009510]"  # Day 08 Formex (khop mentor robots.yaml trong 1.5 cm @ 5m)
  [robot2]="[0.0, 1.00040, -0.000316]"  # Day 08 Formex (khop mentor robots.yaml trong 0.5 cm @ 5m)
  [robot3]="[0.0, 1.00608, -0.009683]"  # Day 08 Formex (khop mentor robots.yaml trong 0.2 cm @ 5m)
  [robot4]="[0.0, 0.99553,  0.000005]"  # Day 08 auto-map kltn_arena_v4_r2 (on-wall 99.2% @ 501 beams; raw [0,1,0] da dat 98.6%)
  [robot5]="[0.0, 0.98160, -0.009620]"  # Cap nhat tu robots.yaml cua mentor (commit 67c43bf)
)
declare -A INIT_POSE=(
  [robot1]="[-0.762, -0.453, 1.8126]"
  [robot2]="[-0.063, -0.280, 1.8126]"
  [robot3]="[ 2.316,  0.306, 1.8126]"
  [robot4]="[ 2.782,  0.421, 1.8126]"  # cell (3,0)
  [robot5]="[-0.566,  1.759, 1.8126]"  # cell (1,1)
)

PIDS=()
cleanup() {
  trap - INT TERM EXIT
  echo "[V4] Dang dung cac node tb4_localizer..."
  for p in "${PIDS[@]}"; do kill "$p" 2>/dev/null || true; done
  wait 2>/dev/null || true
}
trap cleanup INT TERM EXIT

launch_one() {
  local ns="$1"
  local rc="${RANGE_CORR[$ns]:-[0.0, 1.0, 0.0]}"
  local init_arg="${INIT_POSE[$ns]:-}"
  local init_param="[0.0]"
  if [[ "$WITH_INIT" -eq 1 && -n "$init_arg" ]]; then
    init_param="$init_arg"
  fi
  ros2 run tb4_localizer localizer --ros-args \
    -r "__ns:=/$ns" \
    -r "__node:=localizer_kltn" \
    -r "pose:=$POSE_TOPIC" \
    -r "localizer/fix:=localizer_kltn/fix" \
    -r "localizer/stats:=localizer_kltn/stats" \
    -r "initialpose:=initialpose_kltn" \
    --params-file "$PARAMS_YAML" \
    -p "map_yaml:=$MAP_YAML" \
    -p "range_correction:=$rc" \
    -p "initial_pose:=$init_param" &
  PIDS+=("$!")
}

echo "[V4] Khoi chay tb4_localizer ($ROBOTS) | topic=/<ns>/$POSE_TOPIC | map=$MAP_YAML (with_init=$WITH_INIT)"
echo "[V4] Live log: $LOG_FILE"
for ns in $ROBOTS; do
  launch_one "$ns"
done

wait
