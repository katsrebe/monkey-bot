#!/usr/bin/env python3
"""Wall guard: Monkey 1's reflex. Sits between your driving and the wheels.

    wasd_teleop.py --> /cmd_vel_raw --> [wall_guard] --> /cmd_vel --> robot
                                             ^
                                           /scan (lidar)
"""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist


# ===== DESIGN DECISIONS (Lesson 1) =====
# Lidar -> front corner = sqrt(0.15^2 + 0.185^2) = 0.24 m, plus braking margin
STOP_DISTANCE = 0.35
# Corner beam angle = atan(0.185 / 0.15) = 51 deg, plus a few degrees of safety
FRONT_HALF_ANGLE_DEG = 55.0


def wall_too_close(scan: LaserScan) -> bool:
    """True if any beam inside the front cone is closer than STOP_DISTANCE."""
    half = math.radians(FRONT_HALF_ANGLE_DEG)
    for i, r in enumerate(scan.ranges):
        angle = scan.angle_min + i * scan.angle_increment
        if abs(angle) <= half and r < STOP_DISTANCE:
            return True
    return False


class WallGuard(Node):
    def __init__(self):
        super().__init__('wall_guard')
        self.blocked = False
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Twist, '/cmd_vel_raw', self.on_cmd, 10)
        self.get_logger().info(
            f'wall_guard ready: stop at {STOP_DISTANCE} m, front cone +/-{FRONT_HALF_ANGLE_DEG} deg')

    def on_scan(self, scan):
        blocked = wall_too_close(scan)
        if blocked != self.blocked:
            self.get_logger().info('WALL AHEAD - forward blocked' if blocked else 'path clear')
        self.blocked = blocked

    def on_cmd(self, cmd):
        if self.blocked and cmd.linear.x > 0.0:
            cmd.linear.x = 0.0          # no forward; turning and reversing still allowed
        self.pub.publish(cmd)


def main():
    rclpy.init()
    rclpy.spin(WallGuard())
    rclpy.shutdown()


if __name__ == '__main__':
    main()
