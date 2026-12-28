#!/usr/bin/env bash
set -e
python3 - "$@" <<'PYEOF'
import glob, csv, os, sys, statistics

log_dir = os.path.expanduser('~/New_Era/ROS2-Learning/logs')
files = sorted(glob.glob(os.path.join(log_dir, 'fleet_dispatcher_*.csv')))
if not files:
    print('Chua co file log nao trong', log_dir)
    sys.exit(1)

if '--all-today' in sys.argv:
    today = os.path.basename(files[-1]).split('_')[-2]
    targets = [f for f in files if f'_{today}_' in os.path.basename(f)]
else:
    targets = [files[-1]]

for path in targets:
    rows = list(csv.DictReader(open(path)))
    ok = sum(1 for r in rows if r['status'] == 'OK')
    ctes = [float(r['cte_mean_m']) for r in rows]
    waits = [float(r['wait_lock_s']) for r in rows]
    dts = [float(r['delta_t_s']) for r in rows]
    d_tot = sum(float(r['d_grid_m']) for r in rows)
    lats = [float(r['scan_lat_max_ms']) for r in rows]
    print('=' * 86)
    print(f'FILE: {os.path.basename(path)}')
    print(f'  Success: {ok}/{len(rows)} | Total dist: {d_tot:.2f} m | Total wait: {sum(waits):.1f} s')
    print(f'  CTE mean: {statistics.mean(ctes)*100:.2f} cm | max: {max(ctes)*100:.2f} cm | Scan lat max: {max(lats):.1f} ms')
    print('-' * 86)
    print(f"  {'Robot':8s} | {'Task':10s} | {'St':3s} | {'d(m)':5s} | {'t_est':6s} | {'t_act':6s} | {'dt':6s} | {'wait':5s} | {'CTE(cm)':7s} | {'Lat(ms)':7s}")
    for r in rows:
        print(
            f"  {r['robot_ns']:8s} | {r['task_id']:10s} | {r['status']:3s} | "
            f"{float(r['d_grid_m']):5.2f} | {float(r['t_est_s']):6.1f} | {float(r['t_actual_s']):6.1f} | "
            f"{float(r['delta_t_s']):+6.1f} | {float(r['wait_lock_s']):5.1f} | "
            f"{float(r['cte_mean_m'])*100:7.2f} | {float(r['scan_lat_max_ms']):7.1f}"
        )
PYEOF
