#!/usr/bin/env bash
# Portable Desktop App Launcher for AMR Fleet Manager (V4)
# Works on ANY Linux/Ubuntu machine — with or without ROS 2 installed.
set -euo pipefail

HMI_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "$HMI_DIR/.." && pwd)"
PORT="${PORT:-8080}"
URL="http://127.0.0.1:${PORT}"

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

SERVER_PID=""
cleanup() {
  if [[ -n "$SERVER_PID" ]]; then
    kill "$SERVER_PID" 2>/dev/null || true
  fi
}
trap cleanup INT TERM EXIT

# Start backend only if port is not already serving
if ! python3 -c "import urllib.request; urllib.request.urlopen('${URL}/api/state', timeout=1)" >/dev/null 2>&1; then
  python3 "$HMI_DIR/fleet_hmi_server.py" --host 0.0.0.0 --port "$PORT" >/tmp/amr_fleet_hmi.log 2>&1 &
  SERVER_PID=$!
  for _ in $(seq 1 30); do
    if python3 -c "import urllib.request; urllib.request.urlopen('${URL}/api/state', timeout=1)" >/dev/null 2>&1; then
      break
    fi
    sleep 0.2
  done
fi

LAN_IP="$(hostname -I 2>/dev/null | awk '{print $1}')"
echo "[AMR Fleet Manager] Local: $URL"
[[ -n "$LAN_IP" ]] && echo "[AMR Fleet Manager] LAN Share (multi-user): http://${LAN_IP}:${PORT}"

# Open in frameless standalone Desktop App window
PROFILE_DIR="${XDG_CACHE_HOME:-$HOME/.cache}/amr-fleet-manager-app"
for browser in google-chrome google-chrome-stable chromium chromium-browser microsoft-edge brave-browser; do
  if command -v "$browser" >/dev/null 2>&1; then
    "$browser" --app="$URL" --user-data-dir="$PROFILE_DIR" --class="AMRFleetManager" --window-size=1440,900 >/dev/null 2>&1
    exit 0
  fi
done

# Fallback if no Chromium-based browser is installed
if command -v xdg-open >/dev/null 2>&1; then
  xdg-open "$URL" >/dev/null 2>&1 &
  if [[ -n "$SERVER_PID" ]]; then
    wait "$SERVER_PID"
  fi
else
  echo "Open $URL in your browser. Press Ctrl+C to stop."
  [[ -n "$SERVER_PID" ]] && wait "$SERVER_PID"
fi
