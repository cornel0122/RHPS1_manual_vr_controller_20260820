#!/usr/bin/env python3
"""Show the HMD JPEG topic in a desktop window (subscribe-only; does not touch the ZED stream).

Use while run_zed_vulkan_hmd_overlay / run_zed_sdk_ros_bridge_local is running, e.g. for screen recording.
rqt_image_view cannot be used on the Operator PC: the compressed image_transport plugin is not installed.

    q or Esc in the window (or Ctrl+C) : quit        f : toggle fullscreen
"""
import argparse
import threading

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage

WINDOW = "RHPS1 head camera (HMD view)"


class Viewer(Node):
    def __init__(self, topic):
        super().__init__("rhps1_hmd_view_viewer")
        qos = QoSProfile(depth=2, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(CompressedImage, topic, self.on_image, qos)
        self.lock = threading.Lock()
        self.frame = None
        self.get_logger().info(f"Showing {topic}  (q/Esc: quit, f: fullscreen)")

    def on_image(self, msg):
        frame = cv2.imdecode(np.frombuffer(bytes(msg.data), dtype=np.uint8), cv2.IMREAD_COLOR)
        if frame is not None:
            with self.lock:
                self.frame = frame

    def latest(self):
        with self.lock:
            frame, self.frame = self.frame, None
        return frame


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--topic", default="/rtgr/local/zed/left/image_raw/compressed")
    parser.add_argument("--scale", type=float, default=1.0, help="window scale factor (e.g. 0.5)")
    args = parser.parse_args()

    rclpy.init()
    node = Viewer(args.topic)
    spin = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin.start()
    cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
    fullscreen = False
    try:
        while rclpy.ok():
            frame = node.latest()
            if frame is not None:
                if args.scale != 1.0:
                    frame = cv2.resize(frame, None, fx=args.scale, fy=args.scale, interpolation=cv2.INTER_AREA)
                cv2.imshow(WINDOW, frame)
            key = cv2.waitKey(15) & 0xFF
            if key in (ord("q"), 27):
                break
            if key == ord("f"):
                fullscreen = not fullscreen
                cv2.setWindowProperty(WINDOW, cv2.WND_PROP_FULLSCREEN,
                                      cv2.WINDOW_FULLSCREEN if fullscreen else cv2.WINDOW_NORMAL)
            if cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                break
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
