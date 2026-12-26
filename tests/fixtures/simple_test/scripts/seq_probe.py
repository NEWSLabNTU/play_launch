#!/usr/bin/env python3
"""Sample identity for unstamped types (#329): publishers and subscribers of
std_msgs/String and std_msgs/Float64, which carry no header.stamp.

`pub <node> <topic>`: publishes String at 20 Hz through rcl_publish.
`raw <node> <topic>`: publishes the same as serialized bytes, so rclpy goes
through rcl_publish_serialized_message.
`sub <node> <topic> [float64]`: takes every message (depth 100).
`drop <node> <topic>`: depth 1; on its 20th message it sleeps 0.5 s, so
the samples that arrive meanwhile overwrite each other and are never taken.
`slow <node> <topic>`: depth 10, sleeps 150 ms per message, so its takes
are ~0.5 s old (#349: late against a 100 ms `max_latency`).
"""

import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import serialize_message
from std_msgs.msg import Float64, String


def main():
    role, name, topic = sys.argv[1:4]
    rclpy.init()
    node = Node(name)
    qos = QoSProfile(
        depth={"drop": 1, "slow": 10}.get(role, 100),
        history=HistoryPolicy.KEEP_LAST,
        reliability=ReliabilityPolicy.RELIABLE,
    )
    if role in ("pub", "raw"):
        pub = node.create_publisher(String, topic, qos)
        count = [0]

        def tick():
            count[0] += 1
            msg = String(data=f"{name} {count[0]}")
            pub.publish(serialize_message(msg) if role == "raw" else msg)

        node.create_timer(0.05, tick)
    else:
        kind = Float64 if len(sys.argv) > 4 and sys.argv[4] == "float64" else String
        seen = [0]

        def take(_msg):
            seen[0] += 1
            if role == "drop" and seen[0] == 20:
                time.sleep(0.5)
            if role == "slow":
                time.sleep(0.15)

        node.create_subscription(kind, topic, take, qos)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
