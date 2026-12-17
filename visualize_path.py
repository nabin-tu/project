#!/usr/bin/env python3
"""
Publishes waypoints_raw.csv (/raw_path) and waypoints_smooth.csv (/smoothed_path)
as nav_msgs/Path for live visualization in RViz2 alongside Track4_Sim.
"""
import csv
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped


class PathVisualizer(Node):
    def __init__(self):
        super().__init__('path_visualizer')
        qos = QoSProfile(
            depth=1,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            reliability=QoSReliabilityPolicy.RELIABLE,
        )
        self.raw_pub = self.create_publisher(Path, '/raw_path', qos)
        self.smooth_pub = self.create_publisher(Path, '/smoothed_path', qos)
        self.raw_msg = self._load_path('/home/nabin/autodrive_ws/track4_solution/maps/waypoints_raw.csv')
        self.smooth_msg = self._load_path('/home/nabin/autodrive_ws/track4_solution/maps/waypoints_smooth.csv')
        self.create_timer(1.0, self._publish)
        self._publish()
        self.get_logger().info('Publishing /raw_path and /smoothed_path in frame "world" for RViz2.')

    def _load_path(self, csv_path: str) -> Path:
        msg = Path()
        msg.header.frame_id = 'world'
        with open(csv_path, 'r') as f:
            for r in csv.DictReader(f):
                p = PoseStamped()
                p.header.frame_id = 'world'
                p.pose.position.x = float(r['x'])
                p.pose.position.y = float(r['y'])
                p.pose.position.z = 0.05
                p.pose.orientation.w = 1.0
                msg.poses.append(p)
        # Close loop visually
        if msg.poses:
            msg.poses.append(msg.poses[0])
        return msg

    def _publish(self):
        now = self.get_clock().now().to_msg()
        self.raw_msg.header.stamp = now
        self.smooth_msg.header.stamp = now
        self.raw_pub.publish(self.raw_msg)
        self.smooth_pub.publish(self.smooth_msg)


def main():
    rclpy.init()
    node = PathVisualizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
