#!/usr/bin/env python3
"""Do the analysed response times bound the observed ones?

Runs the safety chain on one CPU, by fixed priority, and compares every
observed response with what `play_launch check --explain --host` computes for
the same contract and platform file. Then it adds a more urgent node the first
analysis does not know: that analysis must now be exceeded, or the comparison
could not have failed, and the analysis that does know it must hold.

usage: bound.py <play_launch> <out-dir> <cpu>[,<cpu>] [seconds]
Needs a CPU for each of the two runs: the two given, else <cpu> and <cpu> + 1.
Name both where the next one is the first one's SMT sibling or is offline.
"""

import json, os, re, signal, subprocess, sys, time
from pathlib import Path

NODES = {  # name: (exec, namespace, priority, burn ms, stated budget ms)
    "lidar": ("lidar_driver", "safety", 30, 2.0, 2.6),
    "detect": ("obstacle_detector", "safety", 20, 8.0, 8.8),
    "brake": ("brake_controller", "safety", 25, 3.0, 3.7),
    # At 20 ms the response times have no figure: with the kernel's limit counted, those of
    # detect and brake keep raising each other.
    "other": ("load_node", "other", 35, 10.0, 11.0),
}
WARMUP_S = 5


def write(where: Path, cpu: int, runs_other: bool, states_other: bool) -> None:
    where.mkdir(parents=True, exist_ok=True)
    runs = [n for n in NODES if n != "other" or runs_other]
    stated = [n for n in NODES if n != "other" or states_other]
    launch = ["<launch>"]
    for n in runs:
        exe, ns, _, burn, _ = NODES[n]
        launch.append(f'  <node pkg="rt_av_demo" exec="{exe}" name="{n}" namespace="/{ns}">')
        launch.append(f'    <param name="burn_ms" value="{burn}"/>')
        if n in ("lidar", "other"):
            # Not a multiple of the lidar's period, so every phase occurs.
            launch.append(f'    <param name="rate_hz" value="{50.0 if n == "lidar" else 2.7}"/>')
        launch.append("  </node>")
    (where / "t.launch.xml").write_text("\n".join(launch + ["</launch>\n"]))

    other = """
  /other/other:
    pub: { load_out: {} }
    paths: { work: { trigger: { timer: { rate: 2.7Hz } }, output: [load_out], max_latency: 100ms } }
""" if states_other else ""
    (where / "t.contract.yaml").write_text(f"""nodes:
  /safety/lidar:
    pub: {{ scan: {{}} }}
    paths: {{ sample: {{ trigger: {{ timer: {{ rate: 50Hz }} }}, output: [scan], max_latency: 20ms }} }}
  /safety/detect:
    sub: {{ scan: {{ link: local }} }}
    pub: {{ obstacles: {{}} }}
    paths: {{ detect: {{ trigger: {{ input: [scan] }}, output: [obstacles], max_latency: 100ms }} }}
  /safety/brake:
    sub: {{ obstacles: {{ link: local }} }}
    pub: {{ brake_cmd: {{}} }}
    paths: {{ brake: {{ trigger: {{ input: [obstacles] }}, output: [brake_cmd], max_latency: 100ms }} }}
{other}
links:
  local: {{ max_transport: 500us }}
event_chains:
  stop: {{ trigger: {{ input: [/safety/scan] }}, output: [/safety/brake_cmd], max_latency: 200ms }}
topics:
  /safety/scan: {{ type: rt_av_demo/msg/Stamped, pub: [/safety/lidar/scan], sub: [/safety/detect/scan] }}
  /safety/obstacles: {{ type: rt_av_demo/msg/Stamped, pub: [/safety/detect/obstacles], sub: [/safety/brake/obstacles] }}
  /safety/brake_cmd: {{ type: rt_av_demo/msg/Stamped, pub: [/safety/brake/brake_cmd] }}
""")
    plan = ["target: posix", "priority_assignment: manual",
            "resources: { rt_priority_band: { min: 10, max: 40 } }", "overrides:"]
    for n in stated if not runs_other else runs:
        _, ns, prio, _, budget = NODES[n]
        plan.append(f"  /{ns}/{n}: {{ sched_class: SCHED_FIFO, priority: {prio}, core: {cpu}, "
                    f"budget: {budget}ms }}")
    (where / "t.system.posix.yaml").write_text("\n".join(plan) + "\n")
    (where / "terms.yaml").write_text("""terms:
  kernel_blocking: { longest: 500us, source: assumed }
  timer_sleep: { longest: 100us, source: assumed }
  interrupts: { cost: 100us, period: 10ms, source: assumed }
  middleware_threads: { cost: 300us, period: 10ms, source: assumed }
  middleware_locks: { longest: 50us, source: assumed }
""")
    (where / "cfg.yaml").write_text("interception:\n  enabled: true\n  events: true\n")


def start(play: str, where: Path, domain: int) -> subprocess.Popen:
    # UDPv4: `strict` refuses nodes of different priorities that share a CPU and Fast DDS's
    # shared memory, whose locks make a more urgent one wait for a less urgent one.
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain), RT_AV_DEMO_BURN="cpu",
               RMW_IMPLEMENTATION="rmw_fastrtps_cpp", FASTDDS_BUILTIN_TRANSPORTS="UDPv4")
    return subprocess.Popen(
        [play, "launch", str(where / "t.launch.xml"), "--sched-apply", "strict",
         "--config", "cfg.yaml", "--disable-web-ui"],
        cwd=where, env=env, stdout=(where / "run.log").open("w"), stderr=subprocess.STDOUT)


def analysed(play: str, where: Path, host: Path) -> dict:
    """The figures of the table, in ms: per node, and the chain."""
    text = subprocess.run(
        [play, "check", str(where / "t.launch.xml"), "--explain", "--host", str(host),
         "--host", str(where / "terms.yaml"), "--ascii"],
        capture_output=True, text=True)
    text = text.stdout + text.stderr
    (where / "check.txt").write_text(text)
    out = {m[1]: float(m[2]) for m in re.finditer(
        r"/(\w+)/\w+  \[CPU \d+, priority \d+\]\s+(?:over )?([\d.]+) ms", text)}
    chain = re.search(r"event chain stop\s+(?:over )?([\d.]+) ms", text)
    if chain:
        out["chain"] = float(chain[1])
    for k in ("detect", "brake", "chain"):
        if k not in out:
            sys.exit(f"`check` gives no figure for {k}: see {where / 'check.txt'}")
    return out


def observed(where: Path) -> tuple[dict, int, list[str]]:
    run = where / "play_log/latest"
    names, seen, first = {}, {}, None
    for line in (run / "interception/events.jsonl").open():
        e = json.loads(line)
        if e["r"] == "t":
            names[e["h"]] = e["n"]
        elif e["r"] == "e" and e["d"] == "pub":
            seen.setdefault(e["h"], {})[(e["s"], e["ns"])] = e["t"]
            first = first or e["t"]
    at = {names[h]: v for h, v in seen.items() if h in names}
    scan, obstacles, cmd = (at[f"/safety/{t}"] for t in ("scan", "obstacles", "brake_cmd"))
    late = {k: t for k, t in scan.items() if t - first > WARMUP_S * 1e9}
    longest = lambda a, b: max((b[k] - t) / 1e6 for k, t in a.items() if k in b)
    out = {"detect": longest(late, obstacles),
           "brake": longest({k: v for k, v in obstacles.items() if k in late}, cmd),
           "chain": longest(late, cmd)}
    broken = []
    for r in json.loads((run / "interception/callbacks.json").read_text()):
        who = f"{r['node']}, {r['callback']}"
        if r["over_budget"]:
            broken.append(f"{who}: used {r['cpu_max_us'] / 1000:.2f} ms, past its budget")
        if r["blocked"]:
            broken.append(f"{who}: gave up the CPU, for up to {r['blocked_longest_us'] / 1000:.2f} ms")
    return out, len(late), broken


def main() -> int:
    play, out = sys.argv[1], Path(sys.argv[2]).resolve()
    cpus = [int(c) for c in sys.argv[3].split(",")]
    cpu, second = cpus[0], cpus[1] if len(cpus) > 1 else cpus[0] + 1
    online = os.sched_getaffinity(0) | {int(c) for c in cpus}
    if second not in online:
        sys.exit(f"CPU {second} is not available: name two CPUs, as in `just --set bound_cpus 4,6 bound`")
    seconds = int(sys.argv[4]) if len(sys.argv) > 4 else 30
    quiet, busy, unaware = out / "quiet", out / "busy", out / "unaware"
    write(quiet, cpu, False, False)
    write(busy, second, True, True)
    write(unaware, second, False, False)
    runs = [start(play, w, 60 + os.getpid() % 40 + i) for i, w in enumerate((quiet, busy))]
    time.sleep(seconds)
    for r in runs:
        r.send_signal(signal.SIGTERM)
    for r in runs:
        r.wait(30)
    host = quiet / "play_log/latest/host_model.json"
    bad = []

    def compare(what: str, seen: dict, bound: dict, chains: int) -> bool:
        holds = True
        print(f"{what} ({chains} chains, ms)")
        for k in ("detect", "brake", "chain"):
            # The observed responses include the message's transport, 0.5 ms stated.
            b = bound[k] + (0 if k == "chain" else 0.5)
            holds &= seen[k] <= b
            print(f"  {k:7} observed {seen[k]:7.2f}   analysed {b:7.2f}"
                  f"   {'ok' if seen[k] <= b else 'EXCEEDED'}")
        return holds

    for name, where in (("the chain alone", quiet), ("with a more urgent node", busy)):
        seen, n, broken = observed(where)
        bad += [f"{name}: a premise broke, so the bound says nothing: {b}" for b in broken]
        if n < 200:
            bad.append(f"{name}: only {n} chains observed")
        if not compare(name, seen, analysed(play, where, host), n):
            bad.append(f"{name}: a response exceeded its bound")
        if where is busy and compare("the same run against an analysis without that node", seen,
                                     analysed(play, unaware, host), n):
            bad.append("the added node was not noticed, so this comparison cannot fail")
    print("\n".join(bad) if bad else "every observed response is within its analysed time")
    return bool(bad)


sys.exit(main())
