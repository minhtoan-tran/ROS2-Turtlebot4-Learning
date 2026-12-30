@echo off
REM Portable Desktop App Launcher for Windows (Offline Replay & Analytics Mode)
setlocal
set "HMI_DIR=%~dp0"
set "PORT=8080"
set "URL=http://127.0.0.1:%PORT%"

echo [AMR Fleet Manager] Starting backend on %URL% ...
start /b "" python "%HMI_DIR%fleet_hmi_server.py" --host 0.0.0.0 --port %PORT%
timeout /t 2 /nobreak >nul

where msedge >nul 2>&1 && (
  start "" msedge --app=%URL% --window-size=1440,900
  goto :eof
)
where chrome >nul 2>&1 && (
  start "" chrome --app=%URL% --window-size=1440,900
  goto :eof
)
start "" %URL%
