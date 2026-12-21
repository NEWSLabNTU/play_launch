"""E2E receiving side (tests/tests/e2e_receiver.rs).

  pub      publish diagnostic_msgs/DiagnosticArray on /diag at 20 Hz, each
           message different
  listen   subscribe to /diag and print the verdict the E2E library gives
           each sample, read in the callback through ctypes:
           `verdict <kind> fault=<n> counter=<n> lost=<n> late=<0|1>`
  status   print every message on /si/e2e_status
"""
import ctypes
import sys

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from std_msgs.msg import String


class Verdict(ctypes.Structure):
    _fields_ = [
        ("size", ctypes.c_uint32), ("kind", ctypes.c_int32), ("fault", ctypes.c_int32),
        ("data_id", ctypes.c_uint16), ("counter", ctypes.c_uint8), ("flags", ctypes.c_uint8),
        ("lost", ctypes.c_uint32), ("refused_so_far", ctypes.c_uint32),
        ("stamp_ns", ctypes.c_uint64), ("age_ns", ctypes.c_int64),
        ("publisher_gid", ctypes.c_uint8 * 24), ("topic", ctypes.c_char_p),
    ]


KIND = {1: "valid", 2: "refused", 3: "no_frame"}


def main():
    mode = sys.argv[1]
    rclpy.init()
    node = rclpy.create_node(f"e2e_probe_{mode}")
    if mode == "pub":
        pub = node.create_publisher(DiagnosticArray, "/diag", 10)
        n = [0]

        def tick():
            n[0] += 1
            msg = DiagnosticArray()
            msg.status = [DiagnosticStatus(name="probe", message=f"sample {n[0]}")]
            pub.publish(msg)

        node.create_timer(0.05, tick)
    elif mode == "listen":
        fn = getattr(ctypes.CDLL(None), "play_launch_e2e_last_verdict", None)

        def on_sample(_msg):
            if fn is None:
                print("verdict none", flush=True)
                return
            v = Verdict(size=ctypes.sizeof(Verdict))
            rc = fn(ctypes.byref(v))
            if rc != 0:
                print(f"verdict rc={rc}", flush=True)
                return
            late = 1 if v.flags & 1 else 0
            print(f"verdict {KIND.get(v.kind, v.kind)} fault={v.fault} counter={v.counter} "
                  f"lost={v.lost} late={late}", flush=True)

        node.create_subscription(DiagnosticArray, "/diag", on_sample, 10)
    elif mode == "status":
        node.create_subscription(
            String, "/si/e2e_status", lambda m: print(m.data, flush=True), 100)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
