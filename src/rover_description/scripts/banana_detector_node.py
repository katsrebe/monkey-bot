#!/usr/bin/env python3
"""ROS 2 node: finds bananas in the Monkey Bot V2 head camera (colour + shape, no training).
Subscribes /head_camera/image
Publishes  /bananas                (vision_msgs/Detection2DArray, pixel boxes, class "banana")
           /bananas/bearings       (std_msgs/Float32MultiArray, radians, + = left; nearest-looking first)
           /bananas/debug_image    (frame with boxes, view it in RViz)
Pair a bearing with the lidar /scan ray at the same angle to get the distance.
Needs: sudo apt install ros-jazzy-vision-msgs ros-jazzy-cv-bridge python3-opencv
Run:   python3 banana_detector_node.py      (banana_color.py must sit next to it)"""
import os, sys, math, cv2, rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray
from vision_msgs.msg import Detection2DArray, Detection2D, ObjectHypothesisWithPose
from cv_bridge import CvBridge
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from banana_color import find_bananas

class BananaDetector(Node):
    def __init__(self):
        super().__init__('banana_detector')
        self.declare_parameter('image_topic', '/head_camera/image')
        self.declare_parameter('hfov', 1.2)   # head camera horizontal field of view (rad), from the URDF
        self.br = CvBridge()
        self.pub = self.create_publisher(Detection2DArray, '/bananas', 10)
        self.bear = self.create_publisher(Float32MultiArray, '/bananas/bearings', 10)
        self.dbg = self.create_publisher(Image, '/bananas/debug_image', 2)
        self.create_subscription(Image, self.get_parameter('image_topic').value, self.on_image, 2)
        self.get_logger().info('banana_detector ready')

    def on_image(self, msg):
        frame = self.br.imgmsg_to_cv2(msg, 'bgr8'); h, w = frame.shape[:2]
        fx = (w / 2) / math.tan(self.get_parameter('hfov').value / 2)
        boxes = sorted(find_bananas(frame), key=lambda b: -b[3])   # lower in image = closer
        out = Detection2DArray(); out.header = msg.header; bearings = []
        for x0, y0, x1, y1 in boxes:
            cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
            b = math.atan2(w / 2 - cx, fx); bearings.append(b)
            d = Detection2D(); d.header = msg.header
            d.bbox.center.position.x = float(cx); d.bbox.center.position.y = float(cy)
            d.bbox.size_x = float(x1 - x0); d.bbox.size_y = float(y1 - y0)
            hyp = ObjectHypothesisWithPose(); hyp.hypothesis.class_id = 'banana'; hyp.hypothesis.score = 1.0
            d.results.append(hyp); out.detections.append(d)
            cv2.rectangle(frame, (x0 - 3, y0 - 3), (x1 + 3, y1 + 3), (0, 220, 0), 2)
            cv2.putText(frame, f'{math.degrees(b):+.0f} deg', (x0, y0 - 6), 0, 0.5, (0, 220, 0), 1)
        self.pub.publish(out); self.bear.publish(Float32MultiArray(data=bearings))
        self.dbg.publish(self.br.cv2_to_imgmsg(frame, 'bgr8', header=msg.header))

def main():
    rclpy.init(); rclpy.spin(BananaDetector()); rclpy.shutdown()

if __name__ == '__main__':
    main()
