#!/usr/bin/env python3
"""
Pure Pursuit + Feedforward/PID Trajectory Tracking Controller for AutoDRIVE F1TENTH (Track 4).
Based on the official f1tenth_pid_controller architecture:
  - Steering: Geometric Pure Pursuit (wheelbase=0.33m, min_lookahead=1.3m, steering_sign=+1.0)
    with slew-rate limiting (max_steering_rate=2.0/s) and bicycle-model latency compensation.
  - Speed: Curvature-lookahead speed profile (base_speed=1.1 m/s, min_speed=0.80 m/s)
    controlled by throttle feedforward (0.16/mps) + fresh-pose-gated Speed PID.
  - Safety: Zero reverse driving; immediate stop on collision (front_min < 0.14m),
    with automatic resume when the vehicle is reset in AutoDRIVE.
  - Timing: Built-in lap counter, stopwatch, and best-lap logger.
"""
import argparse
import csv
import math
import time
from collections import deque
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Float32, Int32


def normalize_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def yaw_from_quaternion(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class PID:
    def __init__(self, kp: float, ki: float, kd: float, integral_limit: float = 1.0, output_limit: float = 0.45):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.integral_limit = integral_limit
        self.output_limit = output_limit
        self._integral = 0.0
        self._prev_error = 0.0
        self._prev_valid = False

    def reset(self):
        self._integral = 0.0
        self._prev_error = 0.0
        self._prev_valid = False

    def update(self, error: float, dt: float) -> float:
        if dt <= 0.0:
            return 0.0
        p = self.kp * error
        tentative_i = max(-self.integral_limit, min(self.integral_limit, self._integral + error * dt))
        i = self.ki * tentative_i
        d = self.kd * ((error - self._prev_error) / dt) if self._prev_valid else 0.0
        out = p + i + d
        clamped = max(-self.output_limit, min(self.output_limit, out))
        if not (clamped != out and (error > 0) == (out > 0)):
            self._integral = tentative_i
        self._prev_error = error
        self._prev_valid = True
        return clamped


class Track4PidController(Node):
    def __init__(
        self,
        waypoints_csv: str,
        target_laps: int,
        base_speed: float,
        min_speed: float,
        max_throttle: float,
        curvature_gain: float,
        log_path: str,
        debug_logging: bool = True,
    ):
        super().__init__('pid_controller_node')
        self.waypoints = self._load_waypoints(waypoints_csv)
        self.target_laps = target_laps
        self.log_path = log_path
        self.debug_logging = debug_logging

        # Control loop parameters (from official pid_params.yaml)
        self.control_freq = 10.0
        self.control_dt = 1.0 / self.control_freq
        self.wheelbase_m = 0.33
        self.max_steering_rad = 0.5236
        self.steering_sign = 1.0
        self.min_lookahead_m = 1.45
        self.lookahead_speed_gain = 0.9
        self.max_steering_rate = 1.8
        self.latency_compensation = True
        self.max_prediction_sec = 0.6

        # Speed profile & feedforward + PID (calibrated for Track4_Sim throttle sensitivity)
        self.base_speed = base_speed
        self.min_speed = min_speed
        self.curvature_gain = curvature_gain
        self.speed_lookahead_m = 1.4
        self.throttle_ff_per_mps = 0.048
        self.max_throttle = max_throttle
        self.min_throttle = 0.03
        self.max_throttle_rate = 0.15
        self.speed_pid = PID(kp=0.04, ki=0.005, kd=0.005, integral_limit=0.5, output_limit=0.04)

        # State
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.has_ips = False
        self.has_imu = False
        self.has_lidar = False
        self.front_min = 10.0
        self.aligned_direction = False
        self.crashed = False

        # Pose history & latency tracking
        self._pose_history = deque(maxlen=8)
        self._speed_window_sec = 1.5
        self._speed_estimate = 0.0
        self._last_ips_time = None
        self._last_pid_ips_time = None
        self._last_pid_corr = 0.0
        self._prev_steering_norm = 0.0
        self._prev_throttle = 0.0
        self._nearest_idx_hint = None
        self._last_debug_log = 0.0

        # Lap tracking
        self.lap_count = 0
        self.best_lap = None
        self.start_xy = None
        self.prev_lap_xy = None
        self.lap_dist = 0.0
        self.lap_start_time = None

        # Subscribers & Publishers
        self.create_subscription(Point, '/autodrive/f1tenth_1/ips', self.ips_cb, 10)
        self.create_subscription(Imu, '/autodrive/f1tenth_1/imu', self.imu_cb, 10)
        self.create_subscription(LaserScan, '/autodrive/f1tenth_1/lidar', self.lidar_cb, 10)

        self.steering_pub = self.create_publisher(Float32, '/autodrive/f1tenth_1/steering_command', 10)
        self.throttle_pub = self.create_publisher(Float32, '/autodrive/f1tenth_1/throttle_command', 10)

        self.create_timer(self.control_dt, self.control_loop)
        self.get_logger().info(
            f'Pure-Pursuit + PID Controller ready: {len(self.waypoints)} waypoints | '
            f'base_speed={base_speed:.2f} m/s, min_speed={min_speed:.2f} m/s, target_laps={target_laps}'
        )

    def _load_waypoints(self, path: str) -> np.ndarray:
        rows = []
        with open(path, 'r') as f:
            for r in csv.DictReader(f):
                rows.append([float(r['x']), float(r['y']), float(r['yaw']), float(r['curvature'])])
        return np.array(rows, dtype=np.float64)

    def _reset_runtime_state(self):
        self.crashed = False
        self.aligned_direction = False
        self.speed_pid.reset()
        self._pose_history.clear()
        self._speed_estimate = 0.0
        self._last_pid_corr = 0.0
        self._prev_steering_norm = 0.0
        self._prev_throttle = 0.0
        self._nearest_idx_hint = None
        self.start_xy = None
        self.prev_lap_xy = None
        self.lap_dist = 0.0
        self.lap_start_time = None

    def ips_cb(self, msg: Point):
        now = time.time()
        nx, ny = float(msg.x), float(msg.y)

        # Auto-detect simulator reset while stopped after crash
        if self.crashed:
            jump = math.hypot(nx - self.x, ny - self.y)
            self.x, self.y = nx, ny
            if jump > 1.0 or (self.has_lidar and self.front_min >= 0.45):
                self._reset_runtime_state()
                self.get_logger().info(f'Reset detected at ({nx:.2f}, {ny:.2f}). Resuming controller...')
            return

        # Detect sudden teleport/reset while running
        if self.has_ips and self._last_ips_time is not None:
            dt_ips = max(0.05, now - self._last_ips_time)
            jump = math.hypot(nx - self.x, ny - self.y)
            if jump > max(2.5, 6.0 * dt_ips):
                self.x, self.y = nx, ny
                self._reset_runtime_state()
                self.get_logger().info(f'Teleport/reset detected ({jump:.2f}m). Resetting state...')
                return

        self.x, self.y = nx, ny
        self.has_ips = True
        self._last_ips_time = now

        # Windowed speed estimation (robust to irregular/low-rate IPS)
        self._pose_history.append((now, nx, ny))
        while len(self._pose_history) > 2 and (now - self._pose_history[0][0]) > self._speed_window_sec:
            self._pose_history.popleft()
        if len(self._pose_history) >= 2:
            t0, x0, y0 = self._pose_history[0]
            dt_w = now - t0
            if dt_w > 0.1:
                v = math.hypot(nx - x0, ny - y0) / dt_w
                if v < 6.0:
                    self._speed_estimate = v

        # Lap tracking
        if self.start_xy is None:
            self.start_xy = (nx, ny)
            self.prev_lap_xy = (nx, ny)
            self.lap_start_time = now
        else:
            self.lap_dist += math.hypot(nx - self.prev_lap_xy[0], ny - self.prev_lap_xy[1])
            self.prev_lap_xy = (nx, ny)
            d_start = math.hypot(nx - self.start_xy[0], ny - self.start_xy[1])
            elapsed = now - self.lap_start_time
            if self.lap_dist > 25.0 and d_start < 1.5 and elapsed > 8.0:
                self.lap_count += 1
                self.lap_start_time = now
                self.lap_dist = 0.0
                if self.best_lap is None or elapsed < self.best_lap:
                    self.best_lap = elapsed
                line = f'Lap {self.lap_count}/{self.target_laps} | Time: {elapsed:.3f}s | Best: {self.best_lap:.3f}s'
                if not self.debug_logging:
                    print()
                self.get_logger().info(line)
                with open(self.log_path, 'a') as f:
                    f.write(line + '\n')
                if self.lap_count >= self.target_laps:
                    self.get_logger().info(f'Completed {self.target_laps} clean laps! Best lap: {self.best_lap:.3f}s')
                    self.stop_vehicle()
                    rclpy.shutdown()

    def imu_cb(self, msg: Imu):
        self.yaw = yaw_from_quaternion(msg.orientation)
        self.has_imu = True

    def lidar_cb(self, msg: LaserScan):
        r = np.array(msg.ranges, dtype=np.float32)
        r = np.nan_to_num(r, nan=10.0, posinf=10.0, neginf=10.0)
        r = np.where(r <= 0.05, 10.0, r)
        n = len(r)
        mid = n // 2
        self.front_min = float(np.min(r[max(0, mid - 30):min(n, mid + 30)]))
        self.has_lidar = True

    def stop_vehicle(self):
        self._publish(0.0, 0.0)

    def _publish(self, throttle: float, steering: float):
        t = Float32()
        t.data = float(throttle)
        s = Float32()
        s.data = float(steering)
        self.throttle_pub.publish(t)
        self.steering_pub.publish(s)

    def _find_nearest_idx(self, x: float, y: float) -> int:
        n = len(self.waypoints)
        if self._nearest_idx_hint is None:
            dists = np.hypot(self.waypoints[:, 0] - x, self.waypoints[:, 1] - y)
            idx = int(np.argmin(dists))
        else:
            # Search local window [-30, +80] around hint to prevent jumping across narrow track sections
            indices = [(self._nearest_idx_hint + k) % n for k in range(-30, 81)]
            pts = self.waypoints[indices, :2]
            dists = np.hypot(pts[:, 0] - x, pts[:, 1] - y)
            best_local = int(np.argmin(dists))
            if dists[best_local] > 2.5:
                all_d = np.hypot(self.waypoints[:, 0] - x, self.waypoints[:, 1] - y)
                idx = int(np.argmin(all_d))
            else:
                idx = indices[best_local]
        self._nearest_idx_hint = idx
        return idx

    def _find_lookahead_idx(self, start_idx: int, lookahead_m: float) -> int:
        n = len(self.waypoints)
        acc = 0.0
        idx = start_idx
        for _ in range(n):
            nxt = (idx + 1) % n
            acc += math.hypot(
                self.waypoints[nxt, 0] - self.waypoints[idx, 0],
                self.waypoints[nxt, 1] - self.waypoints[idx, 1],
            )
            idx = nxt
            if acc >= lookahead_m:
                break
        return idx

    def _max_curvature_ahead(self, start_idx: int, dist_m: float) -> float:
        n = len(self.waypoints)
        acc = 0.0
        idx = start_idx
        max_k = float(self.waypoints[idx, 3])
        for _ in range(n):
            nxt = (idx + 1) % n
            acc += math.hypot(
                self.waypoints[nxt, 0] - self.waypoints[idx, 0],
                self.waypoints[nxt, 1] - self.waypoints[idx, 1],
            )
            idx = nxt
            k = float(self.waypoints[idx, 3])
            if k > max_k:
                max_k = k
            if acc >= dist_m:
                break
        return max_k

    def control_loop(self):
        if self.crashed:
            self.stop_vehicle()
            return
        if not (self.has_ips and self.has_imu):
            return

        now = time.time()
        if self._last_ips_time is None or (now - self._last_ips_time) > 1.5:
            self.stop_vehicle()
            return

        # Immediate stop on wall collision (no backing up / pushing through)
        if self.has_lidar and self.front_min < 0.14:
            self.crashed = True
            self.stop_vehicle()
            msg = f'CRASH DETECTED at ({self.x:.2f}, {self.y:.2f}), front_min={self.front_min:.3f}m. Stopped (reset in sim to resume).'
            self.get_logger().error(msg)
            with open(self.log_path, 'a') as f:
                f.write(msg + '\n')
            return

        # Auto-align waypoint direction once to match vehicle heading at startup/reset
        if not self.aligned_direction:
            idx0 = self._find_nearest_idx(self.x, self.y)
            nxt = (idx0 + 8) % len(self.waypoints)
            wp_yaw = math.atan2(
                self.waypoints[nxt, 1] - self.waypoints[idx0, 1],
                self.waypoints[nxt, 0] - self.waypoints[idx0, 0],
            )
            if abs(normalize_angle(wp_yaw - self.yaw)) > math.pi / 2.0:
                self.waypoints = self.waypoints[::-1].copy()
                self.waypoints[:, 2] = np.vectorize(normalize_angle)(self.waypoints[:, 2] + math.pi)
                self._nearest_idx_hint = len(self.waypoints) - 1 - idx0
                self.get_logger().info('Aligned waypoint loop direction to match vehicle heading (reversed).')
            else:
                self.get_logger().info('Aligned waypoint loop direction to match vehicle heading (forward).')
            self.aligned_direction = True

        # Bicycle-model latency compensation
        x_ctrl, y_ctrl, yaw_ctrl = self.x, self.y, self.yaw
        pose_age = min(max(0.0, now - self._last_ips_time), self.max_prediction_sec)
        if self.latency_compensation and pose_age > 1e-3 and self._speed_estimate > 1e-3:
            steer_prev_rad = self._prev_steering_norm * self.max_steering_rad * self.steering_sign
            yaw_rate = self._speed_estimate * math.tan(steer_prev_rad) / self.wheelbase_m
            yaw_ctrl = normalize_angle(self.yaw + yaw_rate * pose_age)
            yaw_mid = normalize_angle(self.yaw + 0.5 * yaw_rate * pose_age)
            travel = self._speed_estimate * pose_age
            x_ctrl = self.x + travel * math.cos(yaw_mid)
            y_ctrl = self.y + travel * math.sin(yaw_mid)

        idx = self._find_nearest_idx(x_ctrl, y_ctrl)

        # Pure Pursuit steering
        lookahead_m = max(self.min_lookahead_m, self.lookahead_speed_gain * self._speed_estimate)
        target_idx = self._find_lookahead_idx(idx, lookahead_m)
        tx, ty = self.waypoints[target_idx, 0], self.waypoints[target_idx, 1]

        dx_l = tx - x_ctrl
        dy_l = ty - y_ctrl
        local_x = math.cos(yaw_ctrl) * dx_l + math.sin(yaw_ctrl) * dy_l
        local_y = -math.sin(yaw_ctrl) * dx_l + math.cos(yaw_ctrl) * dy_l
        ld = math.hypot(local_x, local_y)
        if ld < 1e-3:
            steer_rad = 0.0
        else:
            alpha = math.atan2(local_y, local_x)
            steer_rad = math.atan2(2.0 * self.wheelbase_m * math.sin(alpha), ld)
        steer_rad = max(-self.max_steering_rad, min(self.max_steering_rad, steer_rad))

        steer_raw = max(-1.0, min(1.0, self.steering_sign * (steer_rad / self.max_steering_rad)))
        max_ds = self.max_steering_rate * self.control_dt
        steering = self._prev_steering_norm + max(-max_ds, min(max_ds, steer_raw - self._prev_steering_norm))
        self._prev_steering_norm = steering

        # Curvature-lookahead speed profile + Feedforward + fresh-pose Speed PID
        braking_curv = self._max_curvature_ahead(idx, self.speed_lookahead_m)
        target_speed = self.base_speed / (1.0 + self.curvature_gain * braking_curv)
        target_speed = max(self.min_speed, min(self.base_speed, target_speed))

        if self._last_pid_ips_time != self._last_ips_time:
            dt_pid = self.control_dt if self._last_pid_ips_time is None else max(0.05, self._last_ips_time - self._last_pid_ips_time)
            self._last_pid_ips_time = self._last_ips_time
            self._last_pid_corr = self.speed_pid.update(target_speed - self._speed_estimate, dt_pid)

        thr_ff = self.throttle_ff_per_mps * target_speed
        thr_raw = max(self.min_throttle, min(self.max_throttle, thr_ff + self._last_pid_corr))
        max_dt = self.max_throttle_rate * self.control_dt
        throttle = self._prev_throttle + max(-max_dt, min(max_dt, thr_raw - self._prev_throttle))
        throttle = max(self.min_throttle, min(self.max_throttle, throttle))
        self._prev_throttle = throttle

        self._publish(throttle, steering)

        if self.debug_logging and now - self._last_debug_log >= 1.0:
            self._last_debug_log = now
            dist_path = math.hypot(self.waypoints[idx, 0] - self.x, self.waypoints[idx, 1] - self.y)
            self.get_logger().info(
                f'idx={idx:3d} pos=({self.x:+.2f},{self.y:+.2f}) yaw={self.yaw:+.2f} '
                f'd_path={dist_path:.2f}m v={self._speed_estimate:.2f}/{target_speed:.2f} '
                f'curv={braking_curv:.2f} steer={steering:+.2f} thr={throttle:.3f} front={self.front_min:.2f}m'
            )
        elif not self.debug_logging and self.lap_start_time is not None and now - self._last_debug_log >= 0.2:
            self._last_debug_log = now
            cur_t = now - self.lap_start_time
            best_s = f'{self.best_lap:.3f}s' if self.best_lap is not None else '--'
            print(
                f'\rLap {self.lap_count + 1}/{self.target_laps} | '
                f'Lap Time: {cur_t:6.2f}s | Speed: {self._speed_estimate:4.2f} m/s | '
                f'Best Lap: {best_s}   ',
                end='',
                flush=True,
            )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--waypoints', default='/home/nabin/autodrive_ws/track4_solution/maps/waypoints_smooth.csv')
    parser.add_argument('--laps', type=int, default=10)
    parser.add_argument('--base_speed', type=float, default=1.2)
    parser.add_argument('--min_speed', type=float, default=0.85)
    parser.add_argument('--max_throttle', type=float, default=0.12)
    parser.add_argument('--curvature_gain', type=float, default=3.0)
    parser.add_argument('--quiet', action='store_true', help='Print only lap completion lines (ideal for demo videos)')
    parser.add_argument('--log', default='/home/nabin/autodrive_ws/track4_solution/lap_results.log')
    args, _ = parser.parse_known_args()

    rclpy.init()
    node = Track4PidController(
        args.waypoints,
        args.laps,
        args.base_speed,
        args.min_speed,
        args.max_throttle,
        args.curvature_gain,
        args.log,
        debug_logging=not args.quiet,
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_vehicle()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
