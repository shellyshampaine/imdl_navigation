"""Remove the robot's own body and arm from the lidar scan.

The robot only appears in one range of angles, so close returns are dropped there and kept
everywhere else. Dropped beams become NaN, which Cartographer and Nav2 ignore.

Parameters (angles in degrees as seen from the lidar: 0 = robot front, positive = left):
  angle_from, angle_to (float): sector that contains the robot, angle_from < angle_to
  max_range (float, m):         returns closer than this inside the sector are dropped
  laser_yaw (float, rad):       lidar mounting angle, same value as the base_link -> laser TF

Topics:
  sub  scan (sensor_msgs/LaserScan)
  pub  scan_filtered (sensor_msgs/LaserScan)
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanSelfFilter(Node):

    def __init__(self):
        super().__init__('scan_self_filter')
        self.angle_from = self.declare_parameter('angle_from', -184.0).value
        self.angle_to = self.declare_parameter('angle_to', -96.0).value
        self.max_range = self.declare_parameter('max_range', 0.35).value
        self.laser_yaw = self.declare_parameter('laser_yaw', math.pi).value
        self.pub = self.create_publisher(LaserScan, 'scan_filtered', 10)
        self.sub = self.create_subscription(
            LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)

    def in_sector(self, beam_angle):
        angle = math.degrees(beam_angle + self.laser_yaw)
        return (angle - self.angle_from) % 360.0 <= self.angle_to - self.angle_from

    def on_scan(self, msg: LaserScan):
        for i, r in enumerate(msg.ranges):
            if r < self.max_range and self.in_sector(msg.angle_min + i * msg.angle_increment):
                msg.ranges[i] = math.nan
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ScanSelfFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
