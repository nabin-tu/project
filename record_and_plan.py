#!/usr/bin/env python3
"""
Records a clean 1-lap IPS trajectory while the SLAM/Wall-Follower driver
completes a full loop of Track 4, then smooths it with a periodic B-spline
to generate waypoints_raw.csv and waypoints_smooth.csv.
"""
import csv
import math
import os
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from std_msgs.msg import Int32
from path_planner import smooth_waypoints, save_csv


class LapRecorder(Node):
    def __init__(self, out_dir: str):
        super().__init__('lap_recorder')
        self.out_dir = out_dir
        self.pts = []
        self.total_dist = 0.0
        self.done = False
        self.create_subscription(Point, '/autodrive/f1tenth_1/ips', self.ips_cb, 10)
        self.create_subscription(Int32, '/autodrive/f1tenth_1/lap_count', self.lap_cb, 10)
        self.get_logger().info('Recording 1-lap IPS trajectory...')

    def ips_cb(self, msg: Point):
        if self.done:
            return
        pt = (float(msg.x), float(msg.y))
        if not self.pts:
            self.pts.append(pt)
            return
        d = math.hypot(pt[0] - self.pts[-1][0], pt[1] - self.pts[-1][1])
        if d >= 0.25:
            self.total_dist += d
            self.pts.append(pt)
            # Check loop closure after travelling > 25m
            d_start = math.hypot(pt[0] - self.pts[0][0], pt[1] - self.pts[0][1])
            if self.total_dist > 25.0 and d_start < 0.8:
                self.finish()

    def lap_cb(self, msg: Int32):
        if not self.done and msg.data >= 1 and self.total_dist > 15.0:
            self.finish()

    def finish(self):
        self.done = True
        raw_pts = np.array(self.pts, dtype=np.float64)
        smooth_pts = smooth_waypoints(raw_pts, num_points=600, max_speed=0.55, min_speed=0.22)
        raw_csv = os.path.join(self.out_dir, 'waypoints_raw.csv')
        smooth_csv = os.path.join(self.out_dir, 'waypoints_smooth.csv')
        save_csv(raw_csv, raw_pts, ['x', 'y'])
        save_csv(smooth_csv, smooth_pts, ['x', 'y', 'yaw', 'curvature', 'target_speed'])
        self.get_logger().info(
            f'Loop closed! Total dist: {self.total_dist:.2f}m | '
            f'Saved {len(raw_pts)} raw & {len(smooth_pts)} smoothed waypoints.'
        )
        rclpy.shutdown()


def main():
    rclpy.init()
    node = LapRecorder('/home/nabin/autodrive_ws/track4_solution/maps')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
