#!/usr/bin/env python3
"""Drive the rover with WASD, like a game.

Hold W/S to drive forward/back, A/D to turn. Q/E = forward while turning.
Let go and the rover stops. Space = stop now. +/- = faster/slower.
V = Gazebo camera: chase / RTS.  F = free camera (stays where you leave it,
use the mouse freely; V brings the chase/RTS camera back). Ctrl+C = quit.
"""
import select
import subprocess
import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

# key: (forward, turn)   +1 forward / +1 turn left
KEYS = {
    'w': (1, 0), 's': (-1, 0),
    'a': (0, 1), 'd': (0, -1),
    'q': (1, 1), 'e': (1, -1),
    ' ': (0, 0),
}

# A terminal can't see "key released", only repeated key presses while held.
# If no press arrives for this long, we treat the key as released.
# (The first repeat comes about 0.5 s after the press, so this must be longer.)
RELEASE_TIMEOUT = 0.6

# Gazebo camera modes, cycled with V. Offset is in the robot's frame (metres):
# x = forward (negative = behind), y = left (negative = right), z = up. The camera always looks at the robot.
# pgain 1.0 = camera rigidly attached (no lag). Lower = smoother but laggy.
CAMERAS = [
    ('chase', -1.0, 0.0, 0.5),
    ('RTS',   -2.5, -2.5, 3.5),   # diagonal, 3/4 view from above-right
]


class WasdTeleop(Node):
    def __init__(self):
        super().__init__('wasd_teleop')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.speed = 0.4   # m/s
        self.turn = 1.5    # rad/s
        self.cmd = (0, 0)
        self.last_press = 0.0
        self.camera = 0

    def free_camera(self):
        # Asking Gazebo to follow a model that doesn't exist makes it drop the
        # current target, so the camera stays where it is and the mouse is yours.
        # (Pressing Esc inside the Gazebo window does the same.)
        self.send_track('track_mode: FOLLOW, follow_target: {name: "__free__"}')
        self.camera_name = 'free'

    def send_track(self, msg):
        # Gazebo's camera listens on its own (non-ROS) topic, so we use the gz CLI
        subprocess.Popen(['gz', 'topic', '-t', '/gui/track',
                          '-m', 'gz.msgs.CameraTrack', '-p', msg],
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def set_camera(self, index):
        name, x, y, z = CAMERAS[index]
        msg = ('track_mode: FOLLOW, follow_target: {name: "rover"}, '
               f'follow_offset: {{x: {x}, y: {y}, z: {z}}}, '
               'follow_pgain: 1.0, track_pgain: 1.0')
        self.send_track(msg)
        self.camera_name = name

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def handle_key(self, key):
        key = key.lower()
        if key in KEYS:
            self.cmd = KEYS[key]
            self.last_press = self.now()
        elif key in '+=':
            self.speed = min(self.speed + 0.1, 2.0)
        elif key in '-_':
            self.speed = max(self.speed - 0.1, 0.1)
        elif key == 'v':
            # From free cam, V returns to the last chase/RTS; otherwise it switches
            if self.camera_name != 'free':
                self.camera = (self.camera + 1) % len(CAMERAS)
            self.set_camera(self.camera)
        elif key == 'f':
            self.free_camera()

    def publish(self):
        if self.now() - self.last_press > RELEASE_TIMEOUT:
            self.cmd = (0, 0)
        msg = Twist()
        msg.linear.x = self.cmd[0] * self.speed
        msg.angular.z = self.cmd[1] * self.turn
        self.pub.publish(msg)
        sys.stdout.write(f'\rcam {self.camera_name:5} | speed {self.speed:.1f} m/s | v={msg.linear.x:+.1f} w={msg.angular.z:+.1f}   ')
        sys.stdout.flush()


def main():
    rclpy.init()
    node = WasdTeleop()
    node.set_camera(0)
    print(__doc__)
    old = termios.tcgetattr(sys.stdin)
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            # wait up to 50 ms for a key, so we publish at about 20 Hz
            ready, _, _ = select.select([sys.stdin], [], [], 0.05)
            if ready:
                node.handle_key(sys.stdin.read(1))
            node.publish()
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())  # stop the robot on exit
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        node.destroy_node()
        rclpy.try_shutdown()
        print()


if __name__ == '__main__':
    main()
