#!/usr/bin/env python3
"""Print the FNV-1a 64 hash of a BPF source, as play_launch_bpf_helper's
build.rs computes it (`--source-hash`).

usage: bpf_source_hash.py <watch.bpf.c>

`just build-bpf-helper` and CI compare it with the installed helper's
`--source-hash`, so a helper compiled from another checkout's source is
refused at install time (#243).
"""

import sys


def fnv1a64(data: bytes) -> int:
    h = 0xCBF29CE484222325
    for b in data:
        h = ((h ^ b) * 0x100000001B3) & 0xFFFFFFFFFFFFFFFF
    return h


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    with open(sys.argv[1], "rb") as f:
        print(f"{fnv1a64(f.read()):016x}")
