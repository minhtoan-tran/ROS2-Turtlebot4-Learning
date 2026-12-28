#!/usr/bin/env bash
set -e
export CYCLONEDDS_URI="file://$HOME/New_Era/ROS2-Learning/config/cyclonedds_multi.xml"

python3 "$HOME/New_Era/ROS2-Learning/scripts/central_dispatcher.py" \
  --direct --directed \
  --grid-config "$HOME/New_Era/ROS2-Learning/config/grid_kltn_boxes_4x4.yaml" \
  --service-time 2.0 --max-w 0.35 "$@"
