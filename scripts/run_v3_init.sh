#!/usr/bin/env bash
set -e
export CYCLONEDDS_URI="file://$HOME/New_Era/ROS2-Learning/config/cyclonedds_multi.xml"

python3 "$HOME/New_Era/ROS2-Learning/scripts/init_pose.py" --ns /robot1 --x -1.899 --y -0.135 --yaw 1.8801 --auto-spin --cov-xy 0.20 --cov-yaw 0.35 --spin-sec 15 &
python3 "$HOME/New_Era/ROS2-Learning/scripts/init_pose.py" --ns /robot2 --x -1.137 --y  0.109 --yaw 1.8801 --auto-spin --cov-xy 0.20 --cov-yaw 0.35 --spin-sec 15 &
python3 "$HOME/New_Era/ROS2-Learning/scripts/init_pose.py" --ns /robot3 --x  1.054 --y  0.809 --yaw 1.8801 --auto-spin --cov-xy 0.20 --cov-yaw 0.35 --spin-sec 15 &
wait
