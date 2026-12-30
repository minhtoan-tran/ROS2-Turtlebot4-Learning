#!/usr/bin/env bash
# Chay Central Fleet Dispatcher ban V4 (doc truc tiep /<ns>/pose 20 Hz tu tb4_localizer)
# Mac dinh bat ca 2 toi uu dieu phoi: --deadlock-timeout 15.0 & --early-release 0.70 (V4b).
# Neu muon doi chung thuan dinh vi voi V3 (V4a):
#   run_v4_fleet.sh --deadlock-timeout 2.5 --early-release 0.0
set -e
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$HOME/New_Era/ROS2-Learning/config/cyclonedds_multi.xml"

python3 "$HOME/New_Era/ROS2-Learning/scripts/central_dispatcher.py" \
  --direct --directed \
  --pose-source localizer \
  --grid-config "$HOME/New_Era/ROS2-Learning/config/grid_kltn_v4_r2_4x4.yaml" \
  --service-time 2.0 --max-w 0.35 --deadlock-timeout 15.0 --early-release 0.70 "$@"
