#!/usr/bin/env python3
"""Service calls for the Health page's `call_unanswered` (phase 95).

`server <name> answer`: answers every std_srvs/Trigger request at once.
`server <name> silent`: takes a request and never answers it (its callback
blocks, so the executor never sends the response): a server that is alive
and deaf.
`server <name> die`: takes the first request and exits holding it: a server
that dies mid-call. Nothing restarts it, so later requests find no server.
`client <name>`: waits for the service (for as long as it takes: on a loaded
host discovery can take longer than any fixed bound, and a request sent
before the server is matched is lost), then sends a request every 0.5 s
without waiting for the response (`call_async`), as a send-and-poll client
does, and takes whatever responses arrive.

`--node <name>` and `--ns <namespace>`, after the other arguments, name the
node and its namespace (default `<name>_<role>` in `/calls`), so a contract
can name the node (`call_timeout.launch.xml`, #187). `--after-topic <topic>`
makes a client wait until that topic has a publisher, and half a second
more, before its first call: a test whose verdict depends on another
process already publishing does not race that process's start.
"""

import os
import sys
import time

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger


def main():
    args = sys.argv[1:]
    opts = {}
    for flag in ("--node", "--ns", "--after-topic"):
        if flag in args:
            i = args.index(flag)
            opts[flag] = args[i + 1]
            del args[i : i + 2]
    role, name = args[0], args[1]
    rclpy.init()
    node = Node(
        opts.get("--node", f"{name}_{role}"),
        namespace=opts.get("--ns", "/calls"),
    )
    if role == "server":
        mode = args[2]

        def handle(_request, response):
            if mode == "silent":
                while True:
                    time.sleep(3600)
            if mode == "die":
                os._exit(3)
            response.success = True
            return response

        node.create_service(Trigger, name, handle)
    else:
        client = node.create_client(Trigger, name)
        while not client.wait_for_service(timeout_sec=1.0):
            pass
        after = opts.get("--after-topic")
        if after:
            while node.count_publishers(after) == 0:
                time.sleep(0.1)
            time.sleep(0.5)
        node.create_timer(0.5, lambda: client.call_async(Trigger.Request()))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
