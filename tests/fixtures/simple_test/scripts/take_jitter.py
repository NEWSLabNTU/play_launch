#!/usr/bin/env python3
"""Timers with a known take jitter (play_launch #185).

Both nodes publish on a 100 ms timer.

`late`: before every tenth tick the thread sleeps until 30 ms after the
tick's nominal instant, so its callback starts 30 ms late by construction;
that callback then works 20 ms before it publishes. Its take jitter is
30 ms, and its longest gap between publishes is 50 ms over the period.
`steady`: nothing is injected.
"""

import sys
import time

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

LATE_S = 0.030
WORK_S = 0.020


def main():
    role = sys.argv[1]
    rclpy.init()
    node = Node(f"take_{role}")
    pub = node.create_publisher(String, f"/take_jitter/{role}", 10)
    ticks = 0
    injected = False

    def tick():
        nonlocal ticks
        ticks += 1
        if injected:
            time.sleep(WORK_S)
        pub.publish(String(data=str(ticks)))

    timer = node.create_timer(0.1, tick)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while rclpy.ok():
            injected = role == "late" and ticks % 10 == 9
            if injected:
                time.sleep(max(0.0, timer.time_until_next_call() / 1e9 + LATE_S))
            executor.spin_once(timeout_sec=1.0)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
