#!/usr/bin/env python3
"""The most CPU time a node's middleware threads take in any sliding window.

    trace-cmd report trace.dat | middleware_cost.py <threads.txt> <events.jsonl> <window ms>...

`trace.dat` is a `sched_switch` trace of one CPU. `threads.txt` lists the
threads of the planned nodes on it, one `<node> <pid> <tid> <name>` a line.
`events.jsonl` is the run's `interception/events.jsonl`: the threads named in
it are the executors, and every other listed thread is middleware.
"""

import bisect
import re
import sys

SWITCH = re.compile(r"\s(\d+\.\d+): sched_switch:\s.*?:(\d+) \[.*==> .*:(\d+) \[")


def middleware(threads_file, events_file):
    with open(threads_file) as f:
        threads = {int(line.split(None, 3)[2]) for line in f}
    with open(events_file) as f:
        executors = {int(m[1]) for line in f if (m := re.search(r'"tid":(\d+)', line))}
    return threads - executors


def read_runs(lines, tids):
    """(start, end) of each time one of `tids` was on the CPU."""
    runs, since, on = [], None, None
    for line in lines:
        if "EVENTS DROPPED" in line:
            sys.exit("the trace lost events: use a larger buffer (-b)")
        m = SWITCH.search(line)
        if not m:
            continue
        now, prev, following = float(m[1]), int(m[2]), int(m[3])
        if on == prev and prev in tids:
            runs.append((since, now))
        since, on = now, following
    return runs


def most_in_any(runs, window):
    starts = [a for a, _ in runs]
    ends = [b for _, b in runs]
    total = [0.0]
    for a, b in runs:
        total.append(total[-1] + b - a)

    def before(t):
        i = bisect.bisect_right(starts, t)
        return total[i] - max(0.0, ends[i - 1] - t) if i else 0.0

    # The largest window starts where a run starts, or ends where one ends.
    return max(
        max(before(a + window) - before(a) for a in starts),
        max(before(b) - before(b - window) for b in ends),
    )


def main():
    if len(sys.argv) < 4:
        sys.exit(__doc__)
    runs = read_runs(sys.stdin, middleware(sys.argv[1], sys.argv[2]))
    if not runs:
        sys.exit("no middleware thread ran in this trace")
    for ms in map(float, sys.argv[3:]):
        print(f"most in any {ms:g} ms: {most_in_any(runs, ms / 1e3) * 1e6:.0f} us")


if __name__ == "__main__":
    main()
