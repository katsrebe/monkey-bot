#!/usr/bin/env python3
"""Move Monkey Bot V2's neck and jaws in Gazebo.
Usage: ros2 run rover_description v2_jaws.py open|close|lift|lower|grab|drop
  grab = lower, open, (drive onto the banana yourself), then run: close, lift
  drop = lower, open
"""
import sys, time
import rclpy
from std_msgs.msg import Float64

LIFT, OPEN = 0.6109, 0.5236   # 35 and 30 degrees, from the CAD model
STEPS = {'open': [('jaws', OPEN)], 'close': [('jaws', 0.0)],
         'lift': [('neck', LIFT)], 'lower': [('neck', 0.0)],
         'grab': [('neck', 0.0), ('jaws', OPEN)], 'drop': [('neck', 0.0), ('jaws', OPEN)]}


def main():
    cmd = sys.argv[1] if len(sys.argv) > 1 else ''
    if cmd not in STEPS:
        print(__doc__); return
    rclpy.init()
    node = rclpy.create_node('v2_jaws')
    pubs = {t: node.create_publisher(Float64, t, 10) for t in
            ('/neck/lift', '/neck/upper', '/neck/wrist', '/jaws/left', '/jaws/right')}
    time.sleep(0.5)  # let the bridge see the publishers
    for part, value in STEPS[cmd]:
        topics = ('/neck/lift', '/neck/upper', '/neck/wrist') if part == 'neck' else ('/jaws/left', '/jaws/right')
        for _ in range(5):
            for t in topics:
                pubs[t].publish(Float64(data=value))
            time.sleep(0.1)
        time.sleep(1.0)
    node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
