#!/usr/bin/env python3
"""Per-switch cost of play_launch_bpf_helper's sched_switch program.

linux-guarantee-chain.md section 3's method: two threads on one CPU wake each
other over a pipe; the cost of the program is the time per switch with it
attached minus without, median of alternating runs, warm and cold (4 MiB
touched between switches), with this CPU watched and with another one watched.

usage: drive.py <ordinary|fifo> <name=helper[,name=helper...]> <bench> <cpu>
                <other-cpu> <reps> <out.json>

Each named helper must hold cap_bpf,cap_perfmon (`scripts/setcap_container.sh
<dir>`); naming two (say main's build and a branch's) alternates them in every
round, so drift on the host falls on both. `fifo` runs the bench as a node of
`play_launch launch --sched-apply strict` (source install/setup.bash, and set
PLAY_LAUNCH to the binary), so its threads are SCHED_FIFO without a privilege
of our own; that launch's CPU watch is off, so to the helper the bench is an
unplanned real-time process, the path that looks up a slot. `fifo` also times
`<name>-full`: FILL threads that ended just before hold every place in the
helper's table, so each switch searches all of it and finds none. The helper's
own totals are read to check that this happened. `ordinary` runs it plainly,
the path that only adds time. Build the bench with
`gcc -O2 -pthread -o bench bench.c`.
"""
import json, os, signal, statistics, subprocess, sys, tempfile, time

if len(sys.argv) != 8:
    sys.exit(__doc__)
mode, helper, bench, cpu, other, reps, out = sys.argv[1:8]
cpu, other, reps = int(cpu), int(other), int(reps)
WARM, COLD = 200_000, 3_000
FILL = 100  # more than the helper's SLOTS (watch.bpf.c)
# The kernel is still taking down the arm before for a moment after its helper
# ends; without this pause the bare arm, which starts at once, read 50 ns slow.
SETTLE_S = 1
PLAY = os.environ.get("PLAY_LAUNCH", "install/play_launch/lib/play_launch/play_launch")

wd = tempfile.mkdtemp(prefix="swbench-", dir=os.environ.get("SCRATCH", None))
os.mkfifo(os.path.join(wd, "cmd"))
if mode == "fifo":
    launch = os.path.join(wd, "b.launch.xml")
    open(launch, "w").write(
        f'<launch><node pkg="demo_nodes_cpp" exec="talker" name="bench" '
        f'launch-prefix="{bench} {wd} {cpu} fifo"/></launch>')
    sched = os.path.join(wd, "b.system.posix.yaml")
    open(sched, "w").write(
        "target: posix\npriority_assignment: manual\noverrides:\n"
        f"  bench: {{ sched_class: SCHED_FIFO, priority: 10, core: {cpu} }}\n")
    cfg = os.path.join(wd, "c.yaml")
    open(cfg, "w").write("realtime: { watch_cpus: off, partition_cpus: off }\n")
    proc = subprocess.Popen(
        [PLAY, "launch", "--disable-all", "--sched-apply", "strict", "--sched", sched,
         "--config", cfg, launch], cwd=wd, stdout=subprocess.DEVNULL,
        stderr=open(os.path.join(wd, "launch.err"), "w"), start_new_session=True)
else:
    proc = subprocess.Popen([bench, wd, str(cpu), "ordinary"], start_new_session=True)

def stop_proc():
    try:
        os.killpg(proc.pid, signal.SIGINT)
        proc.wait(timeout=20)
    except Exception:
        os.killpg(proc.pid, signal.SIGKILL)

try:
    start = time.time()
    while not os.path.exists(os.path.join(wd, "ready")):
        if proc.poll() is not None or time.time() - start > 90:
            sys.exit(f"bench never ready; see {wd}")
        time.sleep(0.2)
    res = os.path.join(wd, "result")

    def measure(rounds, cold, fill=0):
        n = len(open(res).read().split()) if os.path.exists(res) else 0
        with open(os.path.join(wd, "cmd"), "w") as f:
            f.write(f"{rounds} {cold} {fill}\n")
        while True:
            lines = open(res).read().split() if os.path.exists(res) else []
            if len(lines) > n:
                return float(lines[n])
            time.sleep(0.05)

    def with_watch(cpus, fn):
        if cpus is None:
            return fn()
        path, cpus, full = cpus
        h = subprocess.Popen([path], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
        h.stdin.write(json.dumps({"Start": {"cpus": cpus}}) + "\n")
        h.stdin.flush()
        line = h.stdout.readline()
        if "Ready" not in line:
            sys.exit(f"helper: {line!r}")
        try:
            result = fn()
            h.stdin.write(json.dumps({"Read": {"planned": []}}) + "\n")
            h.stdin.flush()
            u = json.loads(h.stdout.readline())["Usage"][0]
            named = sum(t["ns"] for t in u["real_time"])
            if full and u["unnamed_ns"] < 9 * named:
                sys.exit(f"the table was not full: unnamed {u['unnamed_ns']} ns, named {named} ns")
            if not full and u["unnamed_ns"]:
                sys.exit(f"a thread found no place: unnamed {u['unnamed_ns']} ns")
            return result
        finally:
            h.stdin.close()
            h.wait(timeout=10)

    helpers = dict(kv.split("=", 1) for kv in helper.split(","))
    arms = {"none": None}
    for name, path in helpers.items():
        arms[f"{name}-watched"] = (path, [cpu], False)
        arms[f"{name}-other"] = (path, [other], False)
        if mode == "fifo":
            arms[f"{name}-full"] = (path, [cpu], True)
    samples = {(a, c): [] for a in arms for c in ("warm", "cold")}
    measure(WARM, 0)  # warm up
    order = list(arms)
    for r in range(reps):
        k = r % len(order)
        for a in order[k:] + order[:k]:
            def both():
                fill = FILL if a.endswith("-full") else 0
                time.sleep(SETTLE_S)
                return measure(WARM, 0, fill), measure(COLD, 1, fill)
            w, c = with_watch(arms[a], both)
            samples[(a, "warm")].append(w)
            samples[(a, "cold")].append(c)
            print(f"rep {r} {a}: warm {w:.1f} cold {c:.1f}", flush=True)
    med = {f"{a}/{c}": statistics.median(v) for (a, c), v in samples.items()}
    added = {f"{a}/{c}": med[f"{a}/{c}"] - med[f"none/{c}"]
             for a in arms if a != "none" for c in ("warm", "cold")}
    json.dump({"mode": mode, "helper": helper, "median_ns": med, "added_ns": added,
               "samples": {f"{a}/{c}": v for (a, c), v in samples.items()}},
              open(out, "w"), indent=1)
    print(json.dumps(added))
finally:
    try:
        fd = os.open(os.path.join(wd, "cmd"), os.O_WRONLY | os.O_NONBLOCK)
        os.write(fd, b"quit\n")
        os.close(fd)
    except OSError:
        pass
    stop_proc()
