#!/usr/bin/env python3
"""Does `priority_assignment: response_time` keep limits a simpler rule misses?

The comparison of docs/design/linux-rt-mapper.md, section 5. A and B are four nodes on
one CPU, each run with the rule that breaks it and with `response_time`, and B with
`chain_aware` too, which keeps its limits. C and D have several CPUs, given by hand or
chosen by `response_time`, and E one set of CPUs for all nodes. What breaks a system must miss a limit and the others none;
where it misses nothing the comparison is inconclusive. Arms that resolve to one plan
are run once, and the difference of their models is printed.

usage: mapper.py <play_launch> <out-dir> <cpu,...> <seconds per run> [system ...]
"""

import difflib, os, re, shutil, signal, subprocess, sys, time
from pathlib import Path

WARMUP_S = 10
# An executor's whole work between two callbacks, one node in the process, at most
# (docs/research/linux-rt-study.md, section 5). It holds the reading of the clock and the
# going to sleep. The runs of 2026-12-26 were planned without it (#344).
SLEEP_SETUP = "88us"
# UDPv4, since the locks of Fast DDS's shared memory make the nodes of one CPU wait
# for each other whatever their priorities.
DDS = {"RMW_IMPLEMENTATION": "rmw_fastrtps_cpp", "FASTDDS_BUILTIN_TRANSPORTS": "UDPv4"}


def one_cpu(work, budget, hz, ctrl, plan, chain) -> dict:
    """The design's four nodes: a 10 Hz chain of lidar, detect and plan, and ctrl beside
    it. Work and stated budget in ms, ctrl's rate and limit, plan's and the chain's limit,
    from the scan's publication to the path's."""
    return dict(
        nodes={
            "/p/lidar": dict(work=work[0], budget=budget[0], hz=10, out="scan", limit=50),
            "/p/detect": dict(work=work[1], budget=budget[1], sub="/p/scan", out="objects", limit=100),
            "/p/plan": dict(work=work[2], budget=budget[2], sub="/p/objects", out="path", limit=plan),
            "/c/ctrl": dict(work=work[3], budget=budget[3], hz=hz, out="cmd", limit=ctrl),
        },
        chains={"see": ("/p/scan", "/p/path", chain)},
        judged={"ctrl": ("ctrl", ctrl), "chain": ("plan", chain)},
        cpus=1,
    )


# An arm is a rule and where the nodes go: a CPU by its place in the list for each node,
# one set for all ("shared"), or left to the rule ("own", from `isolated_cpus`). The arm
# that breaks a system must miss a limit, `keeps` none; `also` is run and not judged.
SYSTEMS = {
    "a": one_cpu((2, 30, 5, 2), (2.2, 31, 5.4, 2.2), 100, 10, 60, 200)
    | dict(breaks=("chain_aware", 0), keeps=[("response_time", 0)]),
    # System B of the design with ctrl at 33 Hz instead of 10 Hz. At 10 Hz ctrl
    # can delay the chain only once a period, so the miss the analysis allows for
    # never happens; at 33 Hz every phase between the two occurs each second.
    "b": one_cpu((2, 20, 5, 12), (2.2, 20.8, 5.4, 12.6), 33, 60, 100, 45)
    | dict(breaks=("deadline_monotonic", 0), keeps=[("chain_aware", 0), ("response_time", 0)]),
    # Two controllers and a planner free on the same two CPUs. Whenever both controllers
    # run, the planner has none. Their rates share no short period, so that every
    # phase between them occurs.
    "c": dict(
        nodes={
            "/c/steer": dict(work=4.5, budget=4.8, hz=90, out="steer", limit=11),
            "/c/brake": dict(work=4.5, budget=4.8, hz=77, out="brake", limit=12),
            "/p/plan": dict(work=15, budget=15.6, hz=50, out="path", limit=18),
        },
        chains={},
        judged={"steer": ("steer", 11), "brake": ("brake", 12), "plan": ("plan", 18)},
        cpus=2,
        breaks=("chain_aware", "shared"),
        keeps=[("response_time", "own")],
    ),
    # Two camera chains, a planner and a controller, with a CPU for each subsystem by hand.
    # The cameras' CPU has time for both, and not within the limits.
    "d": dict(
        nodes={
            "/s/left": dict(work=2, budget=2.2, hz=10, out="left", limit=50),
            "/s/right": dict(work=2, budget=2.2, hz=9, out="right", limit=50),
            "/s/see_left": dict(work=40, budget=41, sub="/s/left", out="objects_left", limit=100),
            "/s/see_right": dict(work=40, budget=41, sub="/s/right", out="objects_right", limit=100),
            "/p/plan": dict(work=15, budget=15.6, hz=10, out="path", limit=60),
            "/c/ctrl": dict(work=2, budget=2.2, hz=100, out="cmd", limit=10),
        },
        chains={"left": ("/s/left", "/s/objects_left", 65), "right": ("/s/right", "/s/objects_right", 65)},
        judged={"left": ("see_left", 65), "right": ("see_right", 65), "plan": ("plan", 60),
                "ctrl": ("ctrl", 10)},
        cpus=3,
        by_hand={"/s/left": 0, "/s/right": 0, "/s/see_left": 0, "/s/see_right": 0, "/p/plan": 1,
                 "/c/ctrl": 2},
        breaks=("chain_aware", "by_hand"),
        also=[("response_time", "by_hand")],
        keeps=[("response_time", "own")],
    ),
    # C with less work, so that the analysis of nodes on one set of CPUs has a bound for
    # the planner to compare with. It has none in C, where the planner outlasts its period.
    "e": dict(
        nodes={
            "/c/steer": dict(work=3, budget=3.2, hz=90, out="steer", limit=11),
            "/c/brake": dict(work=3, budget=3.2, hz=77, out="brake", limit=12),
            "/p/plan": dict(work=9, budget=9.4, hz=50, out="path", limit=19),
        },
        chains={},
        judged={"steer": ("steer", 11), "brake": ("brake", 12), "plan": ("plan", 19)},
        cpus=2,
        keeps=[("chain_aware", "shared")],
    ),
}


def topic(node: str, name: str) -> str:
    return f"{node.rsplit('/', 1)[0]}/{name}"


def write(where: Path, s: dict, rule: str, place, cpus: list[int]) -> None:
    where.mkdir(parents=True)
    kind = "type: rt_av_demo/msg/Stamped"
    launch, nodes, topics = ["<launch>"], ["nodes:"], ["topics:"]
    subs = {n["sub"]: f"{node}/{n['sub'].rsplit('/', 1)[1]}" for node, n in s["nodes"].items() if "sub" in n}
    for node, n in s["nodes"].items():
        ns, name = node.rsplit("/", 1)
        heard = n.get("sub", "/none").rsplit("/", 1)[1]
        params = {"work_ms": float(n["work"]), "rate_hz": float(n.get("hz", 0)), "in": heard,
                  "out": n["out"], "file": f"{name}.txt"}
        launch.append(f'  <node pkg="rt_av_demo" exec="work_node" name="{name}" namespace="{ns}">')
        launch += [f'    <param name="{k}" value="{v}"/>' for k, v in params.items()]
        launch.append("  </node>")
        trigger = f"input: [{heard}]" if "sub" in n else f"timer: {{ rate: {n['hz']}Hz }}"
        nodes.append(f"  {node}:")
        if "sub" in n:
            nodes.append(f"    sub: {{ {heard}: {{ link: local }} }}")
        nodes += [f"    pub: {{ {n['out']}: {{}} }}",
                  f"    paths: {{ work: {{ trigger: {{ {trigger} }}, output: [{n['out']}], "
                  f"max_latency: {n['limit']}ms }} }}"]
        out = topic(node, n["out"])
        to = f", sub: [{subs[out]}]" if out in subs else ""
        topics.append(f"  {out}: {{ {kind}, pub: [{node}/{n['out']}]{to} }}")
    (where / "t.launch.xml").write_text("\n".join(launch + ["</launch>\n"]))
    links = ["links: { local: { max_transport: 500us } }"] if subs else []
    chains = [f"  {c}: {{ trigger: {{ input: [{a}] }}, output: [{b}], max_latency: {ms}ms }}"
              for c, (a, b, ms) in s["chains"].items()]
    chains = ["event_chains:"] + chains if chains else []
    (where / "t.contract.yaml").write_text("\n".join(nodes + links + chains + topics) + "\n")
    own = f", isolated_cpus: {cpus}" if place == "own" else ""
    plan = ["target: posix", f"priority_assignment: {rule}",
            f"resources: {{ rt_priority_band: {{ min: 10, max: 40 }}{own} }}", "overrides:"]
    for node, n in s["nodes"].items():
        at = {"own": "", "shared": f"cpus: {cpus}, "}.get(place)
        if at is None:
            at = f"core: {cpus[s['by_hand'][node] if place == 'by_hand' else place]}, "
        plan.append(f"  {node}: {{ {at}budget: {n['budget']}ms, sleep_setup: {SLEEP_SETUP} }}")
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


def threads(where: Path, nodes: list[str]) -> dict:
    """Each node's (policy, priority, CPUs), read from the kernel."""
    out = {}
    for name in nodes:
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


def run(play: str, where: Path, s: dict, label: str, cpus: list[int], seconds: int) -> int:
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
        held = threads(where, [n.rsplit("/", 1)[1] for n in s["nodes"]])
        time.sleep(seconds - min(15, seconds / 2))
    finally:
        stop = time.monotonic_ns()
        p.send_signal(signal.SIGTERM)
        p.wait(30)
    print(f"{label}, {seconds} s, started {time.strftime('%F %T', time.localtime(time.time() - seconds))}")
    for name, seen in held.items():
        print(f"  {name:9}", ", ".join(f"{a} {b} on CPU {c}" for a, b, c in seen))
        if len(seen) != 1 or any(
                a != "FIFO" or not {int(x) for x in c.split(",")} <= set(cpus) for a, _, c in seen):
            sys.exit(f"{name} has a thread outside the plan")
    missed = 0
    for what, (name, limit) in s["judged"].items():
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
    play, out, seconds = sys.argv[1], Path(sys.argv[2]).resolve(), int(sys.argv[4])
    cpus = [int(c) for c in sys.argv[3].split(",")]
    out = out / time.strftime("%Y%m%d-%H%M%S")
    bad = False
    for name in sys.argv[5:] or SYSTEMS:
        s = SYSTEMS[name]
        if len(cpus) < s["cpus"]:
            print(f"\nsystem {name}: SKIPPED, it needs {s['cpus']} CPUs and {len(cpus)} are given")
            bad = True
            continue
        here = cpus[: s["cpus"]]
        work = ", ".join(f"{n.rsplit('/', 1)[1]} {v['work']} ms" for n, v in s["nodes"].items())
        print(f"\nsystem {name}: {work}, on CPU {', '.join(map(str, here))}")
        how = {"own": " with CPUs of its own choice", "shared": " with one set of CPUs",
               "by_hand": " with CPUs by hand"}
        breaks = [s["breaks"]] if "breaks" in s else []
        plans, runs = {}, []  # arm -> model; the arms of each run
        for rule, place in (*breaks, *s.get("also", ()), *s["keeps"]):
            arm = rule + how.get(place, "")
            at = out / name / arm.replace(" ", "_")
            write(at, s, rule, place, here)
            plans[arm] = model(play, at)
            for same in runs:
                # The platform file names the rule, so its hash always differs.
                diff = difference(plans[same[0]], plans[arm])
                if all(re.fullmatch(r"[+-]\s+sha256: [0-9a-f]{64}", l) for l in diff):
                    print(f"{same[0]} and {arm} give one plan, run once; their models differ in:")
                    print("\n".join("  " + l for l in diff))
                    same.append(arm)
                    break
            else:
                runs.append([arm])
        missed = {}
        for arms in runs:
            n = run(play, out / name / arms[0].replace(" ", "_"), s, " and ".join(arms), here, seconds)
            missed.update(dict.fromkeys(arms, n))
        print(f"system {name}: missed " + ", ".join(f"{n} with {r}" for r, n in missed.items()))
        named = lambda arms: [rule + how.get(place, "") for rule, place in arms]
        for arm in named(breaks):
            if not missed[arm]:
                print(f"system {name}: INCONCLUSIVE, {arm} missed nothing")
                bad = True
        bad |= any(missed[k] for k in named(s["keeps"]))
        sys.stdout.flush()
    print(f"\nfiles: {out}")
    return bad


sys.exit(main())
