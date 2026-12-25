#!/usr/bin/env python3
"""Does `priority_assignment: response_time` keep limits a simpler rule misses?

The comparison of docs/design/linux-rt-mapper.md, section 5: two systems of four
nodes on one CPU, each run with the rule that breaks it and with `response_time`,
and B with `chain_aware` too, which keeps its limits. The rule that breaks a system
must miss a limit and the others none; where it misses nothing the comparison is
inconclusive. Rules that resolve to one plan are run once, and the difference of
their models is printed.

usage: mapper.py <play_launch> <out-dir> <cpu> <seconds per run> [system ...]
"""

import difflib, os, re, shutil, signal, subprocess, sys, time
from pathlib import Path

WARMUP_S = 10
# Work and stated budget in ms of lidar, detect and plan (a 10 Hz chain) and of
# ctrl beside it; ctrl's rate and limit; the chain's limit, from the scan's
# publication to the path's; the rule that breaks the system, and others to run.
SYSTEMS = {
    "a": dict(work=(2, 30, 5, 2), budget=(2.2, 31, 5.4, 2.2), hz=100, ctrl=10, plan=60,
              chain=200, breaks="chain_aware", keeps=("response_time",)),
    # System B of the design with ctrl at 33 Hz instead of 10 Hz. At 10 Hz ctrl
    # can delay the chain only once a period, so the miss the analysis allows for
    # never happens; at 33 Hz every phase between the two occurs each second.
    "b": dict(work=(2, 20, 5, 12), budget=(2.2, 20.8, 5.4, 12.6), hz=33, ctrl=60, plan=100,
              chain=45, breaks="deadline_monotonic", keeps=("chain_aware", "response_time")),
}
# UDPv4, since the locks of Fast DDS's shared memory make the nodes of one CPU wait
# for each other whatever their priorities.
DDS = {"RMW_IMPLEMENTATION": "rmw_fastrtps_cpp", "FASTDDS_BUILTIN_TRANSPORTS": "UDPv4"}
NODES = ("/p/lidar", "/p/detect", "/p/plan", "/c/ctrl")
WIRES = {"/p/lidar": ("", "scan"), "/p/detect": ("scan", "objects"),
         "/p/plan": ("objects", "path"), "/c/ctrl": ("", "cmd")}


def write(where: Path, s: dict, rule: str, cpu: int) -> None:
    where.mkdir(parents=True)
    launch = ["<launch>"]
    for node, work in zip(NODES, s["work"]):
        ns, name = node.rsplit("/", 1)
        rate = {"/p/lidar": 10, "/c/ctrl": s["hz"]}.get(node, 0)
        params = {"work_ms": float(work), "rate_hz": float(rate), "in": WIRES[node][0] or "none",
                  "out": WIRES[node][1], "file": f"{name}.txt"}
        launch.append(f'  <node pkg="rt_av_demo" exec="work_node" name="{name}" namespace="{ns}">')
        launch += [f'    <param name="{k}" value="{v}"/>' for k, v in params.items()]
        launch.append("  </node>")
    (where / "t.launch.xml").write_text("\n".join(launch + ["</launch>\n"]))
    kind = "type: rt_av_demo/msg/Stamped"
    (where / "t.contract.yaml").write_text(f"""nodes:
  /p/lidar:
    pub: {{ scan: {{}} }}
    paths: {{ sample: {{ trigger: {{ timer: {{ rate: 10Hz }} }}, output: [scan], max_latency: 50ms }} }}
  /p/detect:
    sub: {{ scan: {{ link: local }} }}
    pub: {{ objects: {{}} }}
    paths: {{ detect: {{ trigger: {{ input: [scan] }}, output: [objects], max_latency: 100ms }} }}
  /p/plan:
    sub: {{ objects: {{ link: local }} }}
    pub: {{ path: {{}} }}
    paths: {{ plan: {{ trigger: {{ input: [objects] }}, output: [path], max_latency: {s['plan']}ms }} }}
  /c/ctrl:
    pub: {{ cmd: {{}} }}
    paths: {{ tick: {{ trigger: {{ timer: {{ rate: {s['hz']}Hz }} }}, output: [cmd], max_latency: {s['ctrl']}ms }} }}
links: {{ local: {{ max_transport: 500us }} }}
event_chains:
  see: {{ trigger: {{ input: [/p/scan] }}, output: [/p/path], max_latency: {s['chain']}ms }}
topics:
  /p/scan: {{ {kind}, pub: [/p/lidar/scan], sub: [/p/detect/scan] }}
  /p/objects: {{ {kind}, pub: [/p/detect/objects], sub: [/p/plan/objects] }}
  /p/path: {{ {kind}, pub: [/p/plan/path] }}
  /c/cmd: {{ {kind}, pub: [/c/ctrl/cmd] }}
""")
    plan = ["target: posix", f"priority_assignment: {rule}",
            "resources: { rt_priority_band: { min: 10, max: 40 } }", "overrides:"]
    plan += [f"  {n}: {{ core: {cpu}, budget: {b}ms }}" for n, b in zip(NODES, s["budget"])]
    (where / "t.system.posix.yaml").write_text("\n".join(plan) + "\n")


def model(play: str, where: Path) -> list[str]:
    # Resolved in one place for every rule, since the model names its files' paths.
    at = where.parent / "resolve"
    at.mkdir(exist_ok=True)
    for f in ("t.launch.xml", "t.contract.yaml", "t.system.posix.yaml"):
        shutil.copy(where / f, at)
    env = dict(os.environ, **DDS)
    r = subprocess.run([play, "resolve", "t.launch.xml", "--sched", "t.system.posix.yaml",
                        "-o", str(where / "model.yaml")], cwd=at, env=env, capture_output=True, text=True)
    if r.returncode:
        sys.exit(f"{where}: {r.stdout}{r.stderr}")
    return (where / "model.yaml").read_text().splitlines()


def difference(a: list[str], b: list[str]) -> list[str]:
    return [l for l in difflib.unified_diff(a, b, lineterm="", n=0)
            if l[0] in "+-" and l[:3] not in ("+++", "---")]


def threads(where: Path) -> dict:
    """Each node's (policy, priority, CPUs), read from the kernel."""
    out = {}
    for name in (n.rsplit("/", 1)[1] for n in NODES):
        pid = (where / f"play_log/latest/node/{name}/pid").read_text().strip()
        seen = set()
        for t in Path(f"/proc/{pid}/task").iterdir():
            f = (t / "stat").read_text().rsplit(")", 1)[1].split()
            cpus = re.search(r"Cpus_allowed_list:\t(.*)", (t / "status").read_text())[1]
            seen.add(({"1": "FIFO"}.get(f[38], f"class {f[38]}"), int(f[37]), cpus))
        out[name] = sorted(seen)
    return out


def jobs(where: Path, name: str, stop: int) -> tuple[list[tuple[int, float, int]], int, int]:
    """(release, response in ms, releases skipped before it) of each job that counts, and
    how many were left out at the start and at the end."""
    lines = (where / f"{name}.txt").read_text().split("\n")
    end = next((l for l in lines if l.startswith("end")), None)
    if end is None or end != "end 0":
        sys.exit(f"{where}/{name}.txt is not complete: {end}")
    rows = [tuple(map(int, l.split())) for l in lines if l and not l.startswith("end")]
    start = rows[0][0] + WARMUP_S * 10**9
    # Nodes that shut down delay the jobs released meanwhile, so the last second
    # before `stop` is left out, by release: a late job is never the reason.
    end = stop - 10**9
    kept = [(r, d / 1e6, k) for r, d, k in rows if start <= r < end]
    return kept, sum(r < start for r, *_ in rows), sum(r >= end for r, *_ in rows)


def run(play: str, where: Path, s: dict, label: str, cpu: int, seconds: int) -> int:
    """Runs one arm and prints it. The number of limits missed."""
    # Interception and monitoring are off in every run: the nodes time themselves.
    env = dict(os.environ, ROS_DOMAIN_ID=str(60 + os.getpid() % 40), RT_AV_DEMO_BURN="cpu", **DDS)
    p = subprocess.Popen(
        [play, "launch", str(where / "t.launch.xml"), "--sched-apply", "strict",
         "--enforce-rules", "off", "--disable-all"],
        cwd=where, env=env, stdout=(where / "run.log").open("w"), stderr=subprocess.STDOUT)
    try:
        time.sleep(min(15, seconds / 2))
        if p.poll() is not None:
            sys.exit(f"the launch ended early: see {where}/run.log")
        held = threads(where)
        time.sleep(seconds - min(15, seconds / 2))
    finally:
        stop = time.monotonic_ns()
        p.send_signal(signal.SIGTERM)
        p.wait(30)
    print(f"{label}, {seconds} s, started {time.strftime('%F %T', time.localtime(time.time() - seconds))}")
    for name, seen in held.items():
        print(f"  {name:7}", ", ".join(f"{a} {b} on CPU {c}" for a, b, c in seen))
        if any(c != str(cpu) or a != "FIFO" for a, _, c in seen):
            sys.exit(f"{name} has a thread outside the plan")
    missed = 0
    for what, name, limit in (("ctrl", "ctrl", s["ctrl"]), ("chain", "plan", s["chain"])):
        rows, early, last = jobs(where, name, stop)
        v = sorted(d for _, d, _ in rows)
        skipped, over = sum(k for *_, k in rows), sum(d > limit for d in v)
        missed += over + skipped
        q = lambda f: v[min(len(v) - 1, int(len(v) * f))]
        print(f"  {what:7} limit {limit:3} ms   {len(v):7} jobs   p50 {q(.5):7.3f}  p99 {q(.99):7.3f}"
              f"  p99.9 {q(.999):7.3f}  max {v[-1]:7.3f} ms   late {over}   never ran {skipped}"
              f"   left out: first {WARMUP_S} s {early}, last 1 s {last}")
    sys.stdout.flush()
    return missed


def main() -> int:
    play, out, cpu, seconds = sys.argv[1], Path(sys.argv[2]).resolve(), int(sys.argv[3]), int(sys.argv[4])
    out = out / time.strftime("%Y%m%d-%H%M%S")
    bad = False
    for name in sys.argv[5:] or SYSTEMS:
        s = SYSTEMS[name]
        print(f"\nsystem {name}: work {s['work']} ms, ctrl at {s['hz']} Hz, CPU {cpu}")
        plans, runs = {}, []  # rule -> model; the rules of each run
        for rule in (s["breaks"], *s["keeps"]):
            write(out / name / rule, s, rule, cpu)
            plans[rule] = model(play, out / name / rule)
            for same in runs:
                # The platform file names the rule, so its hash always differs.
                diff = difference(plans[same[0]], plans[rule])
                if all(re.fullmatch(r"[+-]\s+sha256: [0-9a-f]{64}", l) for l in diff):
                    print(f"{same[0]} and {rule} give one plan, run once; their models differ in:")
                    print("\n".join("  " + l for l in diff))
                    same.append(rule)
                    break
            else:
                runs.append([rule])
        missed = {}
        for rules in runs:
            n = run(play, out / name / rules[0], s, " and ".join(rules), cpu, seconds)
            missed.update(dict.fromkeys(rules, n))
        print(f"system {name}: missed " + ", ".join(f"{n} with {r}" for r, n in missed.items()))
        if not missed[s["breaks"]]:
            print(f"system {name}: INCONCLUSIVE, {s['breaks']} missed nothing")
        bad |= not missed[s["breaks"]] or any(missed[r] for r in s["keeps"])
        sys.stdout.flush()
    print(f"\nfiles: {out}")
    return bad


sys.exit(main())
