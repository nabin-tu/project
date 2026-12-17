#!/usr/bin/env bash
source /opt/ros/humble/setup.bash
python3 /home/nabin/autodrive_ws/track4_solution/pid_controller.py \
  --laps 3 \
  --base_speed 2.2 \
  --min_speed 1.35 \
  --max_throttle 0.18 \
  --curvature_gain 2.0 \
  --quiet \
  --log /home/nabin/autodrive_ws/track4_solution/test2_fastest_lap_video.log
