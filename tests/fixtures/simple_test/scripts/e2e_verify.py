"""Check an E2E companion independently of play_launch_e2e (used by
tests/tests/e2e_protection.rs): header layout, CRC-32/ISO-HDLC by zlib,
length, counter sequence, timestamp against the wall clock, and that the
payload deserializes as TYPE.

usage: e2e_verify.py <companion topic> <pkg.msg.Type> <data_id> <frames> [<deadline s>]
exit 0 when <frames> frames passed, 1 on the first bad one or when the
deadline (default 30 s) passes first.
"""
import importlib
import struct
import sys
import time
import zlib

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from std_msgs.msg import UInt8MultiArray

topic, type_name, want_id, want_n = sys.argv[1], sys.argv[2], int(sys.argv[3], 0), int(sys.argv[4])
deadline_s = float(sys.argv[5]) if len(sys.argv) > 5 else 30.0
mod, cls = type_name.rsplit(".", 1)
msg_type = getattr(importlib.import_module(mod), cls)
qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)

rclpy.init()
node = Node("e2e_verify")
state = {"n": 0, "last": None, "fail": None, "sample": None}

def on(m):
    if state["fail"] or state["n"] >= want_n:
        return
    f = bytes(m.data)
    try:
        assert len(f) >= 19, f"short frame {len(f)}"
        data_id, counter, length, ts, crc = struct.unpack(">HBIQI", f[:19])
        payload = f[19:]
        assert data_id == want_id, f"data_id {data_id:#x} != {want_id:#x}"
        assert length == len(payload), f"length {length} != {len(payload)}"
        calc = zlib.crc32(payload, zlib.crc32(f[:15])) & 0xFFFFFFFF
        assert calc == crc, f"crc {crc:#010x} != computed {calc:#010x}"
        if state["last"] is not None:
            assert counter == (state["last"] + 1) % 256, f"counter {state['last']} -> {counter}"
        age_ms = (time.time_ns() - ts) / 1e6
        assert -5 < age_ms < 2000, f"timestamp {age_ms:.1f} ms old"
        assert payload[:4] == b"\x00\x01\x00\x00", f"encapsulation {payload[:4].hex()}"
        decoded = deserialize_message(payload, msg_type)
        state["sample"] = (counter, round(age_ms, 2), str(decoded)[:70])
        state["last"] = counter
        state["n"] += 1
    except Exception as e:  # noqa: BLE001
        state["fail"] = str(e)

node.create_subscription(UInt8MultiArray, topic, on, qos)
deadline = time.time() + deadline_s
while rclpy.ok() and time.time() < deadline and not state["fail"] and state["n"] < want_n:
    rclpy.spin_once(node, timeout_sec=0.2)
if state["fail"]:
    print(f"FAIL {topic}: {state['fail']}")
    sys.exit(1)
if state["n"] < want_n:
    print(f"FAIL {topic}: {state['n']}/{want_n} frames in {deadline_s:.0f} s")
    sys.exit(1)
print(f"OK {topic}: {state['n']} frames; last {state['sample']}")
