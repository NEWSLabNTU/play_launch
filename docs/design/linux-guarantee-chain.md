# From a contract to a guarantee on Linux

**Status:** proposed, 2026-12-21. Nothing here is implemented.
**Goal:** a ROS-to-RT process on Linux whose guarantees rest on three things:
a Lean proof of the algorithm, static analysis of the build, and run-time
enforcement or monitoring of what the first two assume.
**Builds on:** [linux-realization-survey.md](../research/linux-realization-survey.md)
(kernel mechanisms and theory, 2026-11-20),
[host-model-and-rta.md](host-model-and-rta.md) (D1, D2), ros-contract's
`docs/design/proof-plan.md`, and the ledger
[linux-guarantees.toml](linux-guarantees.toml).
**Kernel facts:** read from the v7.2 source and documentation unless a
version is named. Current stable is 7.3.10; mainline is 7.4-rc7.

## 1. The rule

ros-contract's main theorem reads: if the checker certifies a build, then every trace
**on which the facts hold** satisfies the contract. On Linux the hard part is
the facts. So the process has one rule:

> **Every fact the theorem assumes is enforced, monitored or named as an
> assumption. A build that leaves one unclassified is not certified.**

| Class | Meaning | Example |
|---|---|---|
| **Enforced** | the kernel makes it true, and play_launch reads the setting back | CPU set, priority, cgroup limit |
| **Monitored** | it can fail; failure is detected within a stated time, and a reaction fits the hazard's interval | a job's CPU time, a page fault |
| **Assumed** | neither; the report names it | firmware interrupts, cache interference |

The verdict a user sees is the weakest link. *Certified* alone would hide
that a proof rests on a measured number, so a report gives both: the
verdict, and the facts it assumes.

## 2. Review of the properties

The 34 shared properties and H2, H4, H5 mix three kinds of statement.
(H1, H3, H6 and H7 became ros-contract's P19 to P22 in v0.3.64.) Sorting
them shows what is missing.

| Kind | Properties | Backed by |
|---|---|---|
| **Goals**: what the contract asks for | P1, P1b, P1c, P4a-P4e, P5a-P5d, P6, P12, P13 | theorem, then a monitor on the outcome |
| **Lemmas**: what a goal's proof uses | P1a, P2, P2a, P2b, P3, P7, P8, P14, P15 | theorem plus certificate |
| **Premises**: what must be true of this host | P16, P19-P22, H2, H4, H5 | enforcement or monitor |
| **About the method** | P9, P10, P11, P17, P18 | theorem and tests |

Goals and lemmas are well covered as a list. **The premises are not.** A
response-time theorem on Linux assumes six things no property states:

| New | Property | Why the proof fails without it | Best class on Linux |
|---|---|---|---|
| N1 | Each job uses no more than its stated execution time | C is the first term of every response time | Monitored; enforced for *others* by a reservation |
| N2 | A callback does not suspend, except where the contract says so | A sleep, a blocking service call or I/O inside a callback breaks ordinary response-time analysis, which then gives a bound that is too low | Monitored |
| N3 | Only planned threads run at or above a real-time node's priority on its CPUs, and interrupts stay within a stated amount | An unknown interferer is an unbounded term | Partition enforced; the remainder monitored |
| N4 | A real-time thread takes no page fault after startup | A fault can wait on I/O | Enforced by `mlockall`; monitored |
| N5 | The executor picks callbacks in the order the analysis assumes | P1a is proved for one dispatch rule, and stock rclcpp has another | Enforced for composables in our container (section 5); assumed for a node with its own `main()` |
| N6 | A monitor and its reaction run on time while the system is overloaded | P6 charges a detection time, which had no bound (issue 0136, done in W4) | Enforced by priority and placement |

Changes to existing rows:

- **P7 splits.** "Others are protected from an overrun" is a theorem the
  kernel implements (CBS). "The overrunning node still meets its deadline"
  is not. One row hides which is claimed.
- **P13 becomes a configured fact.** The fair server guarantees best-effort
  work about 50 ms per second per CPU from 6.12. The same 50 ms must be charged to P1.
- **P20 splits** into settings that can be read (kernel, throttling,
  frequency governor) and the kernel's longest non-preemptible section,
  which can only be measured. N4 leaves it.
- **H2 is absorbed by N3**, which is what the proof needs.
- **Memory and cache interference** gets a name. Today C silently assumes the
  co-runners it was measured with. Class: assumed, unless resctrl applies.

N1, N2, N3, N5 and N6 mean the same on an RTOS and belong in ros-contract. N4 is
Linux's.

## 3. What each kernel feature is worth

### Scheduler

| Feature | Gives | Use |
|---|---|---|
| `SCHED_FIFO` on a one-CPU set | the model fixed-priority analysis is proved for | **the base mechanism** |
| `SCHED_DEADLINE` | an overrun stays inside its reservation, per thread | P7 isolation only. It lost to FIFO on latency when measured (phase 60 W8) |
| Fair server (6.12+) | supply for best-effort work, above every FIFO priority | a term in P1, never ignored |
| PREEMPT_RT (mainline since 6.12) | makes most of the kernel preemptible | required for any certified latency |
| Priority-inheriting futex | bounded lock blocking | P2, for locks that use it; middleware locks mostly do not (*unverified per RMW*) |
| Hierarchical CBS | one reservation for a whole node | would replace per-thread reservations. **Not merged**: 7.4-rc7 still has the old `RT_GROUP_SCHED` |
| Proxy execution | inheritance through ordinary mutexes | **excluded by PREEMPT_RT** in 7.4-rc7; do not plan on it |
| `sched_ext` | a scheduler written in BPF | runs below the real-time classes, so it cannot give a guarantee |
| rseq slice extension | a few µs to finish a critical section | not a bound; ignore |

### cgroup v2

| Feature | Gives | Use |
|---|---|---|
| cpuset partition | exclusive CPUs, its own deadline root domain | N3 |
| **Remote partition (6.7+)** | a partition whose parent is not one | may remove our "top-level cgroup only" restriction, below |
| `cpu.max` | caps ordinary threads. The documentation says it does not control real-time bandwidth | best-effort nodes only |
| `memory.min`, `memory.max`, `pids.max` | protection and hard limits | H4. `memory.high` stalls the node it limits, so never on a real-time node |
| `cgroup.freeze`, `cgroup.kill` | stop or end a whole group | a containment action after a detected fault; not a timed one |

`provision_rt_cpuset.sh` records two findings: only a top-level partition
validates, and a process cannot move itself in. Remote partitions address
the first. If a root-owned systemd unit creates one *inside* the user's
delegated subtree, play_launch could start nodes in it without privilege.
Tested on 2026-12-24 (W3, #59): creating a remote partition needs
`CAP_SYS_ADMIN`, while a helper with `CAP_DAC_OVERRIDE` alone can make a
top-level one and start nodes in it. play_launch does the second.

### Kernel runtime verification (RV)

The kernel ships automata that run on scheduler events and react in the
kernel. They check, at no design cost to us, premises we need:

| Monitor | Checks | Serves | Since |
|---|---|---|---|
| `rtapp/pagefault` | a real-time thread faults | N4 | 6.17 |
| `rtapp/sleep` | a real-time thread waits on something that is not real-time safe, or is woken by a lower-priority thread | N2, P2 | 6.17 |
| `deadline/nomiss` | a deadline entity completes, or is throttled, before its deadline | P7 | 7.1 |
| `stall` | a ready thread runs within a threshold | P13, N6 | in 7.2 (first version not checked) |

`rtapp/sleep` will report every rclcpp node that waits on a non-futex
primitive. That is information, not noise: it is the list of waits the
analysis does not model. RV is a build option, so a distribution kernel may
lack it.

### eBPF

| Task | Suited? |
|---|---|
| Observe: CPU time per job, suspensions, foreign threads and interrupts on a CPU, scheduling changes | **Yes.** This is the one channel that sees threads the interceptor cannot: middleware, kernel, other processes |
| Decide in the kernel, so no verdict is lost when a buffer fills | **Yes**, with state in per-CPU maps |
| Refuse a scheduling change (BPF LSM, `task_setscheduler` hook) | Yes, where `bpf` is in the boot-time `lsm=` list. The hook does not see the requested CPU mask; a patch adding it was under review in May 2026 |
| Signal the offending process (`bpf_send_signal`) | Yes, but it signals the thread that is running and delivery is deferred, so it is a report, not a timed reaction |
| Enforce a deadline or a priority | **No.** Use the scheduler |

Cost: a program on `sched_switch` runs at every context switch, on the
CPUs we are protecting. The kernel runs it without allowing migration, and
its time is an interference term like any other. We found no published
figure for PREEMPT_RT, so it must be measured on each target.

Measured 2026-12-21 on a Neoverse-N1 at 5.15, not PREEMPT_RT: two threads that
wake each other over a pipe on one CPU, about 2000 ns a switch without a
program. Added per switch, median of six alternating runs:

| | warm cache | cold cache (4 MiB touched between switches) |
|---|---|---|
| CPU watched | 60 ns | 140 ns |
| another CPU watched | 35 ns | 160 ns |

At 10,000 switches a second that is at most 0.2% of a CPU. The limit set before
measuring was 1 us a switch. These are medians, not a bound: a first version
with hash maps cost 130 to 430 ns and raised the 99th percentile of two cold
switches by about 3 us; the final one's was not measured.

Measured again 2026-12-25 after the thread table changed (#217: 64 places
searched in one pass, given back once stale or planned), on an AMD
Threadripper 7960X at 6.8 PREEMPT_DYNAMIC, not PREEMPT_RT, with
`scripts/bpf_switch_cost/` (the same method; main's build and #217's
alternated in each of 15 rounds). Added per switch, warm cache, median:

| | ordinary threads | unplanned real-time threads |
|---|---|---|
| CPU watched, before #217 | 79 ns | 144 ns |
| CPU watched, #217 | 77 ns | 142 ns |
| another CPU watched, before #217 | 43 ns | 84 ns |
| another CPU watched, #217 | 30 ns | 96 ns |

The two builds do not differ beyond the spread of the runs (an interquartile
range of 40 to 220 ns). An unplanned real-time thread's switch costs about
65 ns more than an ordinary one's in both, its slot being found and updated.
On this host the cold runs (35 us a switch with the 4 MiB touched) spread by
0.8 to 6 us, more than any difference, so they give no figure; the table
above is warm only.

Measured on PREEMPT_RT 2026-12-25: Intel i9-13900H, performance core, 6.8.1
PREEMPT_RT, turbo, SMT and the deep idle states off, 15 alternating rounds.
"Full table" is the worst case of the search: 100 real-time threads that had just
ended held every place, so each switch looked at all of them and found none (64
with a planned check for each since #217; 8 before). The helper's totals confirm
that it found none. Added per switch, median:

| | ordinary, warm | ordinary, cold | unplanned real-time, warm |
|---|---|---|---|
| CPU watched, before #217 | 36 ns | 166 ns | 52 ns |
| CPU watched, #217 | 41 ns | 162 ns | 55 ns |
| CPU watched, full table, before #217 | - | - | 63 ns |
| CPU watched, full table, #217 | - | - | 316 ns |
| another CPU watched, before #217 | 15 ns | 119 ns | 21 ns |
| another CPU watched, #217 | 18 ns | 116 ns | 19 ns |

A switch took about 1.9 to 2.2 us without a program, and the interquartile range
of the runs was at most 27 ns warm and 57 ns cold. So #217 costs
nothing measurable with a nearly empty table, and with a full one the program adds
316 ns, under the 1 us limit. A table in between was not timed. It
takes more than 64 unplanned real-time threads on one CPU within 10 s to get
there. The cold runs of the real-time threads fell into two groups 7 us apart, with
and without the program, so they give no figure. These are medians, not a bound.

Measured again 2026-12-25 for #229 (the scan unrolled with index flags, all 64
places, no loop, so 5.15 loads it), on the Neoverse-N1 at 5.15.0-176-generic,
not PREEMPT_RT, with `scripts/bpf_switch_cost/`: the helper from before #219
(the last that loaded on 5.15) and #229's alternated in each of 15 rounds.
Added per switch, ordinary threads, warm cache, median:

| | before #219 | #229 |
|---|---|---|
| CPU watched | 110 ns | 116 ns |
| another CPU watched | 50 ns | 37 ns |

A switch took 2.0 to 2.15 us with or without a program, and the two builds do
not differ beyond the spread of the rounds. The host was shared (a load average
of 40 to 65 on 80 CPUs): the cold runs (about 120 us a switch) and every
real-time run, the unplanned and the full-table ones included, spread by 2 to
3 us between rounds, even with no program, so they give no figure here.

#229's scan on PREEMPT_RT, measured 2026-12-25 on the i9-13900H of the table for
#217, with the same method and settings (15 alternating rounds,
[output](../reports/rt-laptop/data/cpu-watch-switch-cost-229.txt)). Added per
switch, median:

| | ordinary, warm | ordinary, cold | unplanned real-time, warm |
|---|---|---|---|
| CPU watched, before #219 | 45 ns | 154 ns | 56 ns |
| CPU watched, #229 | 48 ns | 161 ns | 64 ns |
| CPU watched, full table, before #219 | - | - | 68 ns |
| CPU watched, full table, #229 | - | - | 372 ns |
| another CPU watched, before #219 | 22 ns | 99 ns | 23 ns |
| another CPU watched, #229 | 22 ns | 94 ns | 20 ns |

A switch took 2.0 to 2.2 us without a program. The build from before #219 is the
same binary as in the table for #217 and read within 9 ns of it warm, so the two
runs can be compared. With a nearly empty table #229 costs what the earlier builds
do, within the spread of the rounds (at most 17 ns warm). A full table costs 372 ns
against 316 ns for #217's loop, so unrolling the scan costs about 50 ns more in the
worst case, still under the 1 us limit. The cold runs of the real-time threads again
fell into groups 7 us apart, with and without the program, and give no figure.
These are medians, not a bound.

A trace-based timing model for ROS 2 built this way exists (arXiv
2311.13333): eBPF probes on ROS 2 functions plus `sched_switch` give each
callback's execution time. Its result is measured, not a bound.

BPF is not needed for execution time or suspension (W2). A callback starts at
the executor's `rcl_take` or `rcl_timer_call` and ends at the next of those or
at `rcl_wait`, calls the interceptor already sees or can. At each it reads the
thread's CPU clock and its count of voluntary context switches
(`getrusage`), about 0.5 us together, and only in real-time processes. Limits:

- a multi-threaded executor blocks on its own lock between callbacks, so
  suspension is not judged there;
- a callback that spins its own executor (a synchronous service call) ends, for
  this measure, where that inner wait begins;
- a timer of a node in a shared container has no known owner and is left out.

### Memory and hardware

| Feature | Use |
|---|---|
| `mlockall`, no transparent huge pages | N4. The first is done (W1), the second reported |
| `resctrl`: Intel cache and bandwidth allocation; Arm MPAM since 7.1 | bounds cache *capacity*. Its timing effect is measured |
| `rtla timerlat`, `osnoise`, `hwlat` | measure the kernel term and interrupt load; the source of P20's numbers |

### What each kernel can support

| Kernel | Example | Strongest honest claim |
|---|---|---|
| Before 6.12, not PREEMPT_RT | Orin 5.15-tegra, the 5.15 and 6.8 hosts | **Monitored only.** The kernel's longest non-preemptible section has no bound, so no latency is certified |
| 6.12+ with PREEMPT_RT | a target we do not have yet | **Certified given measured facts**: execution times and the kernel term |
| 7.1+ with PREEMPT_RT, RV and BTF | | the same, with N2, N4 and P7 also watched by the kernel |

No version of Linux gives a certified bound with no measured fact. A
requirement that needs one belongs on nano-ros.

## 4. Property to mechanism

| Property | Lean | Static analysis | Run time |
|---|---|---|---|
| P1 response time | fixed-priority analysis on reduced supply (section 6) | task set from plan and host model; certificate | response per job against R |
| N1 execution time | premise | `budget` stated for every real-time path | interceptor: CPU time per callback against `budget`. Reservation where others need protection |
| N2 no suspension | premise | blocking calls the contract states | interceptor: a thread that gives up the CPU inside a callback. RV `sleep` |
| N3 only planned work | supply term | partition and interrupt placement in the host model | partition readback; BPF: any other thread on the CPU, interrupt time per window |
| N4 no page fault | premise | host model | `mlockall`; RV `pagefault` or fault counters |
| N5 dispatch order | executor model | which executor the node uses | our executor by construction |
| N6 monitor on time | the monitor is a task in P1 | its cost and priority in the task set | a heartbeat the reaction side checks |
| P2 blocking | inheritance bound | longest section per lock, stated or measured | RV `sleep` |
| P4b chains | ros-contract theorems 1-3 | sum over analysed R, not over declared bounds | interceptor, as today |
| P5 outages | ros-contract milestone M9 | as today | interceptor, as today |
| P6 fault reaction | ros-contract milestone M6, needs N6 | detection + reaction + settling | hazard monitors |
| P7 isolation | CBS theorem | admission test | `SCHED_DEADLINE`; RV `nomiss` |
| P19 scheduling holds | premise | plan can be applied | apply, **read back every thread**, BPF on later changes |

## 5. Decision: which executor

This decides whether P1 can be proved for a ROS node at all. Stock rclcpp
takes a snapshot of ready callbacks and works through it by type and
registration order. nano-ros picks the most urgent ready callback after each
one. ros-contract's plan proves the second.

| Option | Proof | Cost |
|---|---|---|
| A. Model stock rclcpp too | a second dispatch theory in Lean; the bounds are looser | large, and tied to rclcpp versions |
| B. **Our own executor in `play_launch_container`, with nano-ros's rule** | the one theory serves both runtimes | we write and maintain an executor |
| C. One callback group per thread | reduces to plain thread-level analysis | only for nodes whose callbacks may run concurrently |

**Recommended: B for composables, C where the contract states
`concurrency:`, and no certified claim for a plain node with its own
`main()`.** We already build and ship the container, so B adds no new
dependency for users. A plain node stays monitored, and the report says so.

## 6. What Lean has to prove for Linux

Little that is new, if the platform is expressed as **supply**. Milestone M5
already needs response-time analysis on a processor that is not always
available. Linux's extra terms fit that shape:

    time available to a level in any window of length Δ
      ≥ Δ − fair server(Δ) − interrupts(Δ) − higher levels(Δ) − monitors(Δ)

Each subtracted term is a curve from the host model. The kernel's longest
non-preemptible section is a blocking term.

Requests to ros-contract:

1. State M4 and M5 over a general supply curve, not over nano-ros's levels.
2. Carry each premise's class (section 1) in the certificate, so the Lean
   checker refuses a build with an unclassified premise.
3. In M6, make the monitor's own response time a term of the detection time
   (N6).
4. Specify the premise monitors N1-N3 as automata in Lean. One generated
   transition table then drives both the Lean model and the BPF program, so
   the monitor that runs is the one that was proved sound. The BPF
   interpreter of that table stays trusted and small.

What stays outside the proof: that the kernel's scheduler matches the model
(RV checks parts of it), the measured numbers, and the BPF verifier and
compiler.

## 7. Privilege

One helper per privilege, as now. No capability on the main binary.

| Helper | Capability | Does |
|---|---|---|
| `play_launch_rt_helper` (exists) | `CAP_SYS_NICE` | apply scheduling, and read it back |
| `play_launch_bpf_helper` (new) | `CAP_BPF`, `CAP_PERFMON` | load programs compiled into it, attach them, **drop both capabilities**, then answer with totals read from shared memory |
| systemd unit (root, installed once) | none on our side | create the partition, place interrupts, tune the fair server |

- v7.2 checks exactly those two capabilities to load tracing and LSM
  programs. `CAP_SYS_ADMIN` is not needed.
- Before 6.4 a host that disables unprivileged BPF refuses every `bpf(2)` call
  without the capability, reading a map included. Memory-mapped array maps need
  none, which is what lets the helper drop both.
- The BPF helper takes no program from its caller. Otherwise it would hand
  every local user the right to read kernel memory.
- Partitions stay out of a helper: writing them needs file ownership in the
  cgroup tree, and a capability that bypasses that is as strong as root.

Each helper answers only for processes its caller owns (`ipc::caller`; until
issue 0135 the RT helper acted on any process for anyone). The BPF helper's
program sees every process on the machine, and other users' threads are what it
looks for, so it cannot be limited to the caller's own. It gives out what
`/proc` shows every user (thread ids, priorities, CPU time), and no names:
play_launch looks those up without privilege.

## 8. The process, end to end

1. **Resolve.** Launch file, contract and platform file into the model (today).
2. **Probe.** Read the host model; refuse a target the build was not made for.
3. **Classify.** List every premise with its class. An unclassified one stops here.
4. **Analyse.** Response times, chains, fault reactions, into a certificate.
5. **Check.** The Lean checker accepts it, or the build is reported *analysed*.
6. **Realize.** Partition, cgroups, memory locking, scheduling. **Read
   everything back** before any node is released.
7. **Watch.** Premise monitors and contract monitors, on the housekeeping
   CPUs, at a priority the analysis includes.
8. **Record.** The run bundle carries the certificate, the host model, the
   premises and every violation, so a later reader can see what was
   guaranteed in *this* run.

A premise that fails at run time does two things: it starts the hazard's
reaction, and it withdraws the certified verdict for the paths that rest on it.

## 9. Order of work

| | Work | Result | Needs |
|---|---|---|---|
| W0 | **Done 2026-12-21.** Helper fix (0135); scheduling read back, and compared each 5 s. It found issue 0137 on its first run | P19 enforced and checked | nothing |
| W1 | **Done 2026-12-21**, except comparing the host with the plan's facts, which needs a place for them in ros-contract's platform file. Host model probe; `mlockall` for real-time nodes; premise list in `check` | N4, P20; every premise has a class | nothing |
| W2 | **Done 2026-12-21.** The BPF helper watches unplanned threads and displaced ones; execution time and blocking per callback come from the interceptor, without privilege. Interrupt time is not counted | N1, N2, N3 monitored | W0 |
| W3 | **Built, measured on one laptop 2026-12-25.** `play_launch_partition_helper` makes a top-level partition for the run. No difference from `isolcpus` in the worst case in two runs per method (`docs/research/linux-rt-study.md`, section 4). Open: reservations | N3 enforced without starting everything as root | a host booted without `isolcpus` |
| W4 | **Done 2026-12-21**, for the monitor. The rules are judged on a thread above every real-time node, at most 2 ms of CPU time each 10 ms, and the longest wait is recorded (0136). A reaction is carried out by the nodes, so `check --explain` names those the plan leaves ordinary | N6 enforced by priority, monitored by its own delay | W0 |
| W5 | **Done 2026-12-21**, for stock rclcpp. Response times of every callback and chain, with each host term stated or named as missing (`check --explain --host`; section 11). nano-ros's dispatch rule joins the same crate when its engine moves here (0124) | P1, P4b *analysed* | W1, W2 |
| W6 | Container executor that runs the most urgent ready callback first | N5 | done, section 12 |
| W7 | Certificate accepted by ros-contract's checker | P1, P4b *certified* | W5, W6, ros-contract M3-M5 |

W0 to W2 are useful on today's kernels: they turn silent assumptions into
reported ones. W5 names what is missing there; a bound needs a 6.12+ PREEMPT_RT
machine, which we do not have.

**How to tell it works.** On `rt_av_demo`, whose costs are known by
construction, the analysed R must bound every observed response. Then break
one premise at a time (add a sleep, a foreign FIFO thread, a page fault, a
longer burn). Each must be reported by its own monitor. A premise whose
violation nothing reports is misclassified.

## 10. Corrections to the 2026-11-20 survey

- Arm MPAM reaches user space through resctrl from 7.1. The survey had the
  glue still in review.
- Proxy execution excludes PREEMPT_RT, not only `sched_ext`. In 7.4-rc7 the
  `sched_ext` exclusion is gone and the PREEMPT_RT one remains.
- `/sys/kernel/debug/sched/fair_server/cpuN/` is confirmed.
- The survey does not cover eBPF, the RV application monitors or remote
  partitions.

## 11. What W5 computes, and how it was tested

`src/ros-launch-resolve/rt-engine` holds the arithmetic and knows nothing of ROS
or Linux; its crate documentation states the model and why the bound holds.
`ros/sched_rta.rs` builds the threads and callbacks from the contract and the
plan, `ros/host_terms.rs` the terms of the host.

For stock rclcpp the bound is the CPU's longest busy window at the thread's
priority. It assumes only that the executor never waits while a callback is
ready, so it holds for any version's dispatch order, and it gives every callback
of a thread the same number. That is the price of option A in section 5; the
executor of W6 gives each callback its own.

A fact nobody stated is never read as zero: the result is then *unbounded* and
names it. A kernel without PREEMPT_RT is such a fact, so **no Linux host we have
gives a bound yet**.

**Against a simulator.** On 700 random task sets with chains, release jitter,
blocking and three dispatch orders, no simulated response passes its bound, and
some come within 2% of it. Leaving any one term out of the analysis is noticed.

**Against real nodes** (`just bound` in `examples/rt_av_demo`, Neoverse-N1, 5.15,
one CPU per run, 2026-12-21). Host terms were assumed, not measured, so this
shows the arithmetic fits, not that these numbers are guaranteed.

| Longest, ms | Observed | Analysed |
|---|---|---|
| Chain of three nodes, CPU 80% busy | 15.0 | 29.7 |
| The same with a more urgent node, 85% busy | 33.9 | 248.3 |
| That run against an analysis that does not know the node | 33.9 | 29.7, exceeded as it must be |

The bound loosens fast as the CPU fills, since a busy window then holds many
runs of each callback and rclcpp may pick any of them first.

**A premise broke first.** In the first run one chain took 700 ms. The brake node
had given up the CPU for 692 ms in a `printf`, waiting for the disk, and
`rt_callback_blocked` (W2) had reported that callback. The comparison now checks
the premise monitors before it judges a response.

## 12. What W6 enforces, and how it was tested

`RankedExecutor` in `play_launch_container` runs the most urgent ready callback
and looks again after each one. play_launch gives it the order
(`ros/callback_ranks.rs`, from the model alone, so a run and `check` agree). It
is nano-ros's rule without the four cases in which nano-ros runs a less urgent
callback first (NEWSLabNTU/nano-ros#7191), so an urgent callback waits for one
less urgent callback at most.

It has its own `rcl_wait` loop, because rclcpp's wait set differs between ROS
distributions. Its unit tests pass on Humble, Jazzy, Kilted, Lyrical and Rolling.

**Looking again was not enough.** Every thread of a real-time process gets the
same `SCHED_FIFO` priority, the middleware's receiving thread included. While the
executor stays busy that thread cannot run, so a message that had arrived was
invisible and a second less urgent callback ran first. The executor now yields to
threads of its own priority before each look.

One real-time composable takes three kinds of messages that cost 8 ms each and an
urgent one that costs 1 ms (Neoverse-N1, 5.15, 25 s a run, 2026-12-21). Longest
time from the publish of an urgent message to its answer:

| Executor | Observed, ms | Analysed, ms |
|---|---|---|
| Ours | 9.1 to 9.3 (4 runs) | 19.3 |
| Ours, without the yield | 9.2, 14.8, 16.7 | 19.3 |
| rclcpp's | 24.3 to 25.5 (7 runs) | 169.3 |

The analysed times use assumed host terms and one execution time of 9 ms for all
callbacks of the node, since a platform file states one per node.

An empty callback costs 5 us of CPU time in a node with one subscription and 29 us
in one with 40, with either executor. rclcpp waits once for all callbacks that are ready
together and this executor once for each, so a burst of n costs up to n - 1 more
of these.

**Not covered:** a node with its own `main()`, a container with several threads,
and `--container-mode stock` keep rclcpp's executor. Two timers of one node with
the same period cannot be told apart and share the more urgent rank. The rule is
not proved in Lean.

## Sources

Kernel v7.2:
[RV rtapp](https://www.kernel.org/doc/html/v7.2/trace/rv/monitor_rtapp.html),
[RV deadline](https://www.kernel.org/doc/html/v7.2/trace/rv/monitor_deadline.html),
[RV stall](https://www.kernel.org/doc/html/v7.2/trace/rv/monitor_stall.html),
[sched-deadline](https://www.kernel.org/doc/html/v7.2/scheduler/sched-deadline.html),
[cgroup v2](https://www.kernel.org/doc/html/v7.2/admin-guide/cgroup-v2.html),
[rseq](https://www.kernel.org/doc/html/v7.2/userspace-api/rseq.html);
source files `kernel/bpf/syscall.c`, `kernel/trace/bpf_trace.c`,
`kernel/sched/debug.c`, `init/Kconfig` (also at v7.4-rc7), `arch/arm64/Kconfig`.

[HCBS RFC v6](https://ratatoskr.run/cgroups/2026/06/17102630/t) ·
[LSM affinity-mask patch](https://lkml.iu.edu/2605.3/03462.html) ·
[capabilities(7)](https://man7.org/linux/man-pages/man7/capabilities.7.html) ·
[Trace-enabled timing model synthesis for ROS 2](https://arxiv.org/abs/2311.13333)

Seen only as search summaries, to be read before anything depends on them:
[monitors compiled to eBPF with a soundness proof](https://arxiv.org/abs/2609.13930) and
[proof-carrying eBPF with a Lean semantics, LPC 2026](https://lpc.events/event/20/contributions/2440/).
Both bear on request 4 of section 6.
