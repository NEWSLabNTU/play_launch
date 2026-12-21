"""nano-ros's CDR against this RMW's rmw_serialize, and through the
receiver's canonical form (deserialize, re-serialize).

python3 tests/cdr_equivalence.py   (RMW_IMPLEMENTATION picks the RMW)
"""
import json, os, sys
from pathlib import Path
from rclpy.serialization import serialize_message, deserialize_message
from rosidl_runtime_py.set_message import set_message_fields
from rosidl_runtime_py.utilities import get_message

cases = json.loads((Path(__file__).parent / "vectors/nano_ros_cdr.json").read_text())["cases"]
rmw = os.environ.get("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp (default)")
raw_diff = canon_diff = 0
for i, c in enumerate(cases, 1):
    cls = get_message(c["type"])
    msg = cls()
    set_message_fields(msg, c["value"])
    ours = serialize_message(msg)
    theirs = bytes.fromhex(c["hex"])
    canon = serialize_message(deserialize_message(theirs, cls))
    raw = "same" if ours == theirs else "DIFF"
    can = "same" if canon == ours else "DIFF"
    raw_diff += raw == "DIFF"
    canon_diff += can == "DIFF"
    line = f"{i:2} {c['type'].split('/')[-1]:18} raw {raw}  canonical {can}"
    if raw == "DIFF":
        line += f"\n     rmw   {ours.hex()}\n     nros  {c['hex']}"
    print(line)
print(f"{rmw}: raw differs in {raw_diff}/{len(cases)}, canonical in {canon_diff}/{len(cases)}")
sys.exit(1 if canon_diff else 0)
