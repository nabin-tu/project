# AutoDRIVE F1TENTH — Track 4 Autonomous Racing Solution

Complete ROS 2 (Humble) pipeline for **Track 4** in the AutoDRIVE F1TENTH simulator:
1. **Mapping (SLAM)** using `slam_toolbox`
2. **Global Path Planning** using inverse-squared-clearance **Dijkstra**
3. **Path Smoothing** using a **Periodic B-Spline** aligned to the vehicle spawn point
4. **Autonomous Control** using **Pure Pursuit** steering with bicycle-model latency compensation + **Feedforward/PID** speed control

---

## Results Summary

| Test | Objective | Result |
|---|---|---|
| **Test 1 — Stability** | 10 consecutive laps without collision | ✅ **10/10 laps completed (0 collisions)** — Best lap: **44.326 s** (`~46 s` avg, `0.02–0.19 m` path error) |
| **Test 2 — Fastest Lap** | Speed & controller optimization | ✅ **3/3 clean laps (0 collisions)** — Fastest lap: **26.257 s** (`25.602 s` peak) |
| **ROS 2 Bag (`rosbag`)** | Recorded autonomous run telemetry | ✅ `track4_rosbag/` (`5.7 MiB`, `133.86 s`, `20,455` messages across 6 topics) |

### Test 1 — 10-Lap Stability Log (`test1_10laps_results.log`)
| Lap | Lap Time (s) | Best Lap (s) | Collisions |
|---:|---:|---:|---:|
| 1 | 44.326 | **44.326** | 0 |
| 2 | 46.365 | 44.326 | 0 |
| 3 | 46.796 | 44.326 | 0 |
| 4 | 46.413 | 44.326 | 0 |
| 5 | 71.886 | 44.326 | 0 |
| 6 | 46.283 | 44.326 | 0 |
| 7 | 46.096 | 44.326 | 0 |
| 8 | 45.911 | 44.326 | 0 |
| 9 | 45.958 | 44.326 | 0 |
| 10 | 46.220 | **44.326** | 0 |

### Test 2 — Fastest Lap Log (`test2_fastest_lap_video.log`)
| Lap | Lap Time (s) | Best Lap (s) | Collisions |
|---:|---:|---:|---:|
| 1 | **26.257** | **26.257** | 0 |
| 2 | 26.871 | **26.257** | 0 |
| 3 | 26.896 | **26.257** | 0 |

---

## 1. Mapping (SLAM)
- **Tools**: `slam_toolbox` (`async_slam_toolbox_node`) + `nav2_map_server` (`map_saver_cli`)
- **Frames**: `map -> world -> f1tenth_1 -> lidar`, scan topic `/autodrive/f1tenth_1/lidar` (1081 beams, 270° FOV, 10 m max range).
- **Bridge Fixes**: Configured `python-socketio==4.2.0` and `python-engineio==3.13.0` for AutoDRIVE's Socket.IO v2 protocol, and hardened `autodrive_bridge.py` against missing optional telemetry keys in the custom Track 4 build.
- **Output Map**: `maps/F1Tenth_map.pgm` & `maps/F1Tenth_map.yaml` (`220 × 362` @ `0.05 m/pix`, origin `[-5.46, -9.12, 0]`).
- **Helper Driver**: `slam_driver.py`
- **Demo Video**: [Watch Mapping (SLAM) Video](https://youtu.be/xoNQgz57j14)

## 2. Global Path Planning (Dijkstra)
- **Script**: `path_planner.py`
- **Method**:
  1. Loads `maps/F1Tenth_map.pgm` and applies morphological closing on free space (`img > 250`).
  2. Computes the Euclidean Distance Transform (`distance_transform_edt`) to measure exact wall clearance at every cell.
  3. Identifies the inner track island (largest non-border obstacle component) and cuts a single virtual barrier from the island centroid across the right straight to enforce a full closed-loop traversal.
  4. Runs 8-connected **Dijkstra** over the safe corridor (`clearance >= 0.45 m`) using inverse-squared-clearance edge cost $c(y, x) = 1 / (d(y, x)^2 + 10^{-3})$, keeping the path centered between walls.
- **Output**: `maps/waypoints_raw.csv` (`747` ordered centerline points).

## 3. Path Smoothing (Periodic B-Spline)
- **Script**: `path_planner.py`
- **Method**:
  1. Fits a periodic cubic B-spline (`scipy.interpolate.splprep(..., s=0.5, per=True)`) to uniformly subsampled centerline waypoints and resamples `800` dense waypoints (`maps/waypoints_smooth.csv`).
  2. Computes analytic first and second derivatives along the spline to extract tangent heading $\psi$, curvature $\kappa = |x'y'' - y'x''| / (x'^2 + y'^2)^{3/2}$, and curvature-aware target speed.
  3. Rotates and orients index `0` to match the exact Track 4 spawn point `(-1.36, -7.58)` heading forward (`+X`).
- **Verified Safety**: Minimum wall clearance `0.500 m`, mean wall clearance `1.129 m`, max curvature `1.446`.
- **Preview**: `maps/F1Tenth_map_preview.png`
- **Demo Video**: [Watch Path Planning & Smoothing Video](https://youtu.be/O64z5Xy22HU)

![Track 4 Smoothed Waypoints](maps/F1Tenth_map_preview.png)

## 4. Autonomous Controller (Pure Pursuit + Feedforward/PID)
- **Script**: `pid_controller.py`
- **Steering Law**: Geometric **Pure Pursuit** (`wheelbase = 0.33 m`, `min_lookahead = 1.45 m`, `lookahead_speed_gain = 0.9`, `steering_sign = +1.0`) with a steering slew-rate limiter (`max_steering_rate = 1.8 /s`) and **bicycle-model latency compensation** to project the pose forward across sensor intervals.
- **Speed Law**: Curvature-lookahead velocity profiling (`speed_lookahead = 1.4 m`) driven by calibrated throttle feedforward (`0.048` throttle per m/s for `Track4_Sim`) plus a fresh-pose-gated corrective **Speed PID** (`Kp = 0.04, Ki = 0.005, Kd = 0.005`) with anti-windup and slew-rate limiting (`max_throttle_rate = 0.15 /s`).
- **Safety & Lap Timing**: Stops immediately on any wall collision (`front_min < 0.14 m`) and automatically resumes upon simulator reset; tracks lap count, individual lap times, and fastest lap directly in the terminal.

---

## How to Run (and Record Submission Videos)

1. **Start AutoDRIVE Bridge & Simulator**:
   ```bash
   source /opt/ros/humble/setup.bash
   source ~/autodrive_ws/install/setup.bash
   ros2 launch autodrive_f1tenth simulator_bringup_headless.launch.py
   # In a second terminal:
   /home/nabin/Track4_Sim/Track4_Sim.x86_64
   ```
2. **Run Test 1 (10-Lap Stability — clean terminal output for video)**:
   ```bash
   ./run_test1_10laps.sh
   ```
3. **Run Test 2 (Fastest Lap — clean terminal output for video)**:
   ```bash
   ./run_test2_fastest_lap.sh
   ```
4. **Inspect the Recorded ROS 2 Bag**:
   ```bash
   ros2 bag info track4_rosbag
   ```

## Videos
- **Mapping (SLAM)**: [Watch Video (YouTube)](https://youtu.be/xoNQgz57j14)
- **Path Planning & Smoothing**: [Watch Video (YouTube)](https://youtu.be/O64z5Xy22HU)
- **Test 1 (10 Laps Without Collision)**: [Watch Video (YouTube)](https://youtu.be/fY4VcS53Y1A)
- **Test 2 (Fastest Lap — 3 Laps, Best: 26.257 s)**: [Watch Video (YouTube)](https://youtu.be/GFrX47GE0Hs)
