"""Drives /lc_talker through configure and, a second later, activate: an
external lifecycle manager, as nav2's is, for the startup timeline (Health
page). Exits when done.

Each step is printed (flushed) as it happens, and each wait is bounded with
a logged retry, so a run where the node never activates says where the
driver stopped instead of hanging silently (#211)."""
import sys
import time

import rclpy
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from rclpy.node import Node

CALL_TIMEOUT_S = 5.0
ATTEMPTS = 6


def say(msg):
    print(f"lifecycle_driver: {msg}", file=sys.stderr, flush=True)


def main():
    rclpy.init()
    node = Node("lifecycle_driver")
    client = node.create_client(ChangeState, "/lc_talker/change_state")
    say("waiting for /lc_talker/change_state")
    waited = 0.0
    while not client.wait_for_service(timeout_sec=0.5):
        waited += 0.5
        if waited % 5.0 == 0:
            say(f"still waiting for the service after {waited:.0f} s")
    say(f"service available after {waited:.1f} s")
    names = {
        Transition.TRANSITION_CONFIGURE: "configure",
        Transition.TRANSITION_ACTIVATE: "activate",
    }
    for transition in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
        name = names[transition]
        for attempt in range(1, ATTEMPTS + 1):
            req = ChangeState.Request()
            req.transition.id = transition
            say(f"{name}: attempt {attempt}")
            future = client.call_async(req)
            rclpy.spin_until_future_complete(node, future, timeout_sec=CALL_TIMEOUT_S)
            if future.done():
                result = future.result()
                say(f"{name}: success={result.success if result else None}")
                break
            say(f"{name}: no response in {CALL_TIMEOUT_S:.0f} s, retrying")
            client.remove_pending_request(future)
        else:
            say(f"{name}: gave up after {ATTEMPTS} attempts")
            sys.exit(1)
        time.sleep(1.0)
    say("done")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
