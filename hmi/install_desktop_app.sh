#!/usr/bin/env bash
# Cai dat shortcut Desktop App "AMR Fleet Manager" tren bat ky may Ubuntu/Linux nao
set -euo pipefail

HMI_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
APP_DIR="${XDG_DATA_HOME:-$HOME/.local/share}/applications"
DESKTOP_FILE="$APP_DIR/amr-fleet-manager.desktop"

chmod +x "$HMI_DIR/launch_desktop_app.sh" "$HMI_DIR/fleet_hmi_server.py"
mkdir -p "$APP_DIR"

cat > "$DESKTOP_FILE" <<EOF
[Desktop Entry]
Version=1.0
Type=Application
Name=AMR Fleet Manager (V4)
Comment=Multi-Robot Fleet SCADA & Real-to-Sim Replay HMI
Exec=$HMI_DIR/launch_desktop_app.sh
Icon=$HMI_DIR/static/icon.svg
Terminal=false
Categories=Development;Science;Robotics;
StartupWMClass=AMRFleetManager
EOF

chmod +x "$DESKTOP_FILE"
command -v update-desktop-database >/dev/null 2>&1 && update-desktop-database "$APP_DIR" 2>/dev/null || true

echo "[OK] Da cai dat Desktop App: $DESKTOP_FILE"
echo "     Tim 'AMR Fleet Manager' trong menu ung dung Ubuntu hoac chay: $HMI_DIR/launch_desktop_app.sh"
