#!/usr/bin/env bash
source /opt/ros/humble/setup.bash
python3 /home/nabin/autodrive_ws/track4_solution/pid_controller.py \
  --laps 10 \
  --base_speed 1.2 \
  --min_speed 0.85 \
  --max_throttle 0.12 \
  --curvature_gain 3.0 \
  --quiet \
  --log /home/nabin/autodrive_ws/track4_solution/test1_10laps_video.log
