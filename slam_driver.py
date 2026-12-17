#!/usr/bin/env python3
"""
Right-Wall Following SLAM Driver for Track 4.
Maintains a steady offset from the right wall so the car always drives
in one consistent direction around the closed track without turning around.
"""
import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32


class WallFollowerSlam(Node):
    def __init__(self):
        super().__init__('slam_driver')
        self.scan_sub = self.create_subscription(
            LaserScan, '/autodrive/f1tenth_1/lidar', self.scan_callback, 10
        )
        self.ips_sub = self.create_subscription(
            Point, '/autodrive/f1tenth_1/ips', self.ips_callback, 10
        )
        self.throttle_pub = self.create_publisher(
            Float32, '/autodrive/f1tenth_1/throttle_command', 10
        )
        self.steering_pub = self.create_publisher(
            Float32, '/autodrive/f1tenth_1/steering_command', 10
        )
        self.desired_dist = 1.15  # meters from right wall
        self.prev_err = 0.0
        self.reverse_until = 0.0
        self.reverse_steer = 0.0
        self.last_pos = None
        self.last_move_time = time.time()
        self.get_logger().info('Right-Wall Follower SLAM driver started.')

    def ips_callback(self, msg: Point):
        pos = (msg.x, msg.y)
        now = time.time()
        if self.last_pos is None:
            self.last_pos = pos
            self.last_move_time = now
            return
        if math.hypot(pos[0] - self.last_pos[0], pos[1] - self.last_pos[1]) > 0.08:
            self.last_pos = pos
            self.last_move_time = now
        elif now - self.last_move_time > 2.0 and now >= self.reverse_until:
            self.reverse_until = now + 1.2
            self.reverse_steer = -0.9
            self.last_move_time = now

    def get_range(self, ranges, angle_min, angle_inc, angle_rad):
        idx = int((angle_rad - angle_min) / angle_inc)
        idx = max(0, min(len(ranges) - 1, idx))
        val = ranges[idx]
        if math.isnan(val) or math.isinf(val) or val <= 0.05:
            return 10.0
        return float(val)

    def scan_callback(self, msg: LaserScan):
        ranges = msg.ranges
        amin = msg.angle_min
        ainc = msg.angle_increment

        # Right-side beams: -90 deg (-pi/2) and -45 deg (-pi/4)
        b = self.get_range(ranges, amin, ainc, -math.pi / 2.0)
        a = self.get_range(ranges, amin, ainc, -math.pi / 4.0)
        theta = math.pi / 4.0
        alpha = math.atan2(a * math.cos(theta) - b, a * math.sin(theta))
        dist = b * math.cos(alpha)
        lookahead = 0.9
        future_dist = dist + lookahead * math.sin(alpha)

        # Front clearance check
        front_min = min(
            self.get_range(ranges, amin, ainc, ang)
            for ang in np.linspace(-0.25, 0.25, 11)
        )

        now = time.time()
        if now < self.reverse_until:
            self._publish(-0.35, self.reverse_steer)
            return
        if front_min < 0.38:
            left_avg = float(np.mean([self.get_range(ranges, amin, ainc, ang) for ang in np.linspace(0.3, 1.4, 8)]))
            right_avg = float(np.mean([self.get_range(ranges, amin, ainc, ang) for ang in np.linspace(-1.4, -0.3, 8)]))
            self.reverse_until = now + 0.7
            self.reverse_steer = -0.9 if left_avg >= right_avg else 0.9
            self._publish(-0.35, self.reverse_steer)
            return

        err = self.desired_dist - future_dist
        d_err = err - self.prev_err
        self.prev_err = err

        if front_min < 1.2:
            # Turn toward whichever side has more open space
            left_avg = float(np.mean([self.get_range(ranges, amin, ainc, ang) for ang in np.linspace(0.3, 1.4, 8)]))
            right_avg = float(np.mean([self.get_range(ranges, amin, ainc, ang) for ang in np.linspace(-1.4, -0.3, 8)]))
            steering = 0.9 if left_avg >= right_avg else -0.9
            throttle = 0.25
        else:
            steering = float(np.clip(1.0 * err + 0.35 * d_err, -1.0, 1.0))
            throttle = 0.35 if abs(steering) < 0.35 else 0.26

        self._publish(throttle, steering)

    def _publish(self, throttle: float, steering: float):
        t_msg = Float32()
        t_msg.data = float(throttle)
        s_msg = Float32()
        s_msg.data = float(steering)
        self.throttle_pub.publish(t_msg)
        self.steering_pub.publish(s_msg)


def main(args=None):
    rclpy.init(args=args)
    node = WallFollowerSlam()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._publish(0.0, 0.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
