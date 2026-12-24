#!/usr/bin/env python3
"""Forward a few small ROS 2 topics between the robot domain and the local image domain.

One ROS 2 process can only use one RMW, so the forwarder runs as two processes that talk over
localhost UDP:

  robot side  (domain 200, rmw_zenoh)       local side (domain 201, CycloneDDS, localhost only)
    /rtgr/robot/camera_pose            ->     /rtgr/robot/camera_pose
    /rtgr/robot/right_hand_point_camera ->    /rtgr/robot/right_hand_point_camera
    /rtgr/robot/left_hand_point_camera  ->    /rtgr/robot/left_hand_point_camera
    /ana/experiment_state               ->    /ana/experiment_state (latched)
    /ana/experiment_trial_event         ->    /ana/experiment_trial_event
    /goal_beliefs                       <-    /goal_beliefs
    /left_goal_beliefs                  <-    /left_goal_beliefs

Images never pass through here. Start each side in its own ROS environment:

  rtgr_domain_forwarder.py --side robot
  rtgr_domain_forwarder.py --side local
"""
import argparse
import json
import socket

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.set_message import set_message_fields
from rosidl_runtime_py.utilities import get_message

# (topic, type, direction) ; direction "up" = robot -> local, "down" = local -> robot
TOPICS = [
    ("/rtgr/robot/camera_pose", "geometry_msgs/msg/PoseStamped", "up"),
    ("/rtgr/robot/right_hand_point_camera", "geometry_msgs/msg/PointStamped", "up"),
    ("/rtgr/robot/left_hand_point_camera", "geometry_msgs/msg/PointStamped", "up"),
    ("/rtgr/robot/right_hand_actual_point_camera", "geometry_msgs/msg/PointStamped", "up"),
    ("/rtgr/operator/grasp_events", "std_msgs/msg/String", "up"),
    ("/ana/experiment_state", "std_msgs/msg/String", "up"),
    ("/ana/experiment_trial_event", "std_msgs/msg/String", "up"),
    ("/goal_beliefs", "std_msgs/msg/String", "down"),
    ("/left_goal_beliefs", "std_msgs/msg/String", "down"),
]
# Latched on both sides, so a recogniser started later still gets the current condition.
LATCHED = {"/ana/experiment_state"}


class Forwarder(Node):
    def __init__(self, side, recv_port, send_port, stats_period):
        super().__init__(f"rtgr_domain_forwarder_{side}")
        self.side = side
        self.out_dir = "up" if side == "robot" else "down"
        self.dest = ("127.0.0.1", send_port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", recv_port))
        self.sock.setblocking(False)
        qos = QoSProfile(depth=5)
        latched_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.types = {}
        self.pubs = {}
        self.sent = {}
        self.received = {}
        for topic, type_name, direction in TOPICS:
            msg_type = get_message(type_name)
            self.types[topic] = msg_type
            topic_qos = latched_qos if topic in LATCHED else qos
            if direction == self.out_dir:
                self.create_subscription(msg_type, topic, lambda m, t=topic: self.forward(t, m), topic_qos)
                self.sent[topic] = 0
            else:
                self.pubs[topic] = self.create_publisher(msg_type, topic, topic_qos)
                self.received[topic] = 0
        self.create_timer(0.005, self.poll)
        if stats_period > 0:
            self.create_timer(stats_period, self.stats)
        self.get_logger().info(
            f"side={side}: forwarding {list(self.sent)} -> udp:{send_port}; publishing {list(self.pubs)} from udp:{recv_port}")

    def forward(self, topic, msg):
        data = json.dumps({"t": topic, "m": message_to_ordereddict(msg)}).encode()
        try:
            self.sock.sendto(data, self.dest)
            self.sent[topic] += 1
        except OSError:
            pass  # other side not running yet

    def poll(self):
        while True:
            try:
                data, _ = self.sock.recvfrom(65535)
            except BlockingIOError:
                return
            try:
                packet = json.loads(data)
                topic = packet["t"]
                if topic not in self.pubs:
                    continue
                msg = self.types[topic]()
                set_message_fields(msg, packet["m"])
                self.pubs[topic].publish(msg)
                self.received[topic] += 1
            except (ValueError, KeyError, TypeError, AttributeError) as exc:
                self.get_logger().warning(f"bad packet: {exc}")

    def stats(self):
        parts = [f"{t.split('/')[-1]} out {n}" for t, n in self.sent.items()]
        parts += [f"{t.split('/')[-1]} in {n}" for t, n in self.received.items()]
        self.get_logger().info(" | ".join(parts))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--side", choices=["robot", "local"], required=True)
    parser.add_argument("--robot-port", type=int, default=47201, help="UDP port the robot side listens on")
    parser.add_argument("--local-port", type=int, default=47202, help="UDP port the local side listens on")
    parser.add_argument("--stats", type=float, default=10.0, help="message count log period in s (0 = off)")
    args = parser.parse_args()
    recv_port, send_port = (args.robot_port, args.local_port) if args.side == "robot" else (args.local_port, args.robot_port)
    rclpy.init()
    node = Forwarder(args.side, recv_port, send_port, args.stats)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
