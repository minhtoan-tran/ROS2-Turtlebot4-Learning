#!/usr/bin/env bash
# Portable V4 Multi-Robot Fleet HMI Server launcher (works with or without ROS 2)
# Usage:
#   ./scripts/run_v4_hmi.sh
#   PORT=8090 ./scripts/run_v4_hmi.sh
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
if [[ -f "$REPO_DIR/config/cyclonedds_multi.xml" ]]; then
  export CYCLONEDDS_URI="file://$REPO_DIR/config/cyclonedds_multi.xml"
fi
if [[ -f /opt/ros/jazzy/setup.bash ]]; then
  set +u
  source /opt/ros/jazzy/setup.bash
  set -u
fi

PORT="${PORT:-8080}"
exec python3 "$REPO_DIR/hmi/fleet_hmi_server.py" --port "$PORT" "$@"
