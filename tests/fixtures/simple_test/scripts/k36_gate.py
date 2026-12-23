#!/usr/bin/env python3
"""A node that creates one subscription several times (rlm register K36).

The shape of upstream Autoware's `control_command_gate`: two helpers each
create a subscription on the same topic. Arguments:

  --subs N   subscriptions on `k36_in` created before the node spins
  --late M   more created from a timer, after the node's first spin
  --tf yes   first start a tf listener spinning its OWN node on its own
             thread, as C++ tf2_ros `TransformListener(spin_thread=true)`
             does (`transform_listener_impl_<hex>`), while this node is
             still creating its subscriptions
  --clients K  service clients on `k36_srv` (std_srvs/Trigger), before it
             spins
  --tf same  start rclpy's TransformListener(spin_thread=True) on THIS node
             first: rclpy spins the node itself on that thread, so the
             subscriptions created after it come after the node's first spin
"""

import argparse
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--subs", type=int, default=1)
    p.add_argument("--late", type=int, default=0)
    p.add_argument("--clients", type=int, default=0)
    p.add_argument("--tf", default="no")
    args, _ = p.parse_known_args()
    same = args.tf == "same"
    args.tf = args.tf == "yes"

    rclpy.init()
    listener_node = None
    if args.tf:
        from tf2_ros import Buffer, TransformListener

        listener_node = Node("transform_listener_impl_5f2a")
        # A fast timer keeps its thread entering rcl_wait every few ms, so
        # waits really happen while this node is being built (a blocked
        # wait alone would call rcl_wait once).
        listener_node.create_timer(0.005, lambda: None)
        buffer = Buffer()
        TransformListener(buffer, listener_node, spin_thread=True)
        # Let its thread enter rcl_wait before this node creates anything.
        time.sleep(0.5)

    node = Node("k36_gate")
    keep = []
    if same:
        from tf2_ros import Buffer, TransformListener

        keep.append(TransformListener(Buffer(), node, spin_thread=True))
        time.sleep(0.5)
    for _ in range(args.subs):
        keep.append(node.create_subscription(String, "k36_in", lambda _m: None, 10))
        if args.tf:
            time.sleep(0.05)

    if args.clients:
        from std_srvs.srv import Trigger

        for _ in range(args.clients):
            keep.append(node.create_client(Trigger, "k36_srv"))

    late = {"left": args.late}

    def create_late():
        if late["left"] > 0:
            keep.append(node.create_subscription(String, "k36_in", lambda _m: None, 10))
            late["left"] -= 1

    if args.late:
        node.create_timer(0.2, create_late)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if listener_node is not None:
            listener_node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
