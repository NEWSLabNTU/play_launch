# From Contract to Linux Schedule: Inventory and a Foundation for Mixed Systems

**Status:** research, 2026-11-23. A companion to
[linux-realization-survey.md](linux-realization-survey.md), which catalogues
Linux mechanisms, their guarantees and their gaps, and to
[host-model-and-rta.md](../design/host-model-and-rta.md) (D1, D2). This
document does not repeat them. It:
- lays out what the contract can state and what each Linux mechanism can
  supply, side by side, with what connects them today;
- looks at what a real launch tree mixes in one system;
- proposes one theory that covers all of it, including the members nothing
  is known about.

Claims are labelled as in the survey: **THM** (theorem under stated
assumptions), **IMPL** (what the kernel does), **EMP** (known by
measurement). "Read today" was established by searching rlm v0.3.29
(`derive`, `sched`) and `ros-launch-resolve` for each key.

## 1. What the contract states

The contract describes **demand** (what arrives, what it costs, what may run
together) and **requirements** (bounds on what comes out). Scheduling-relevant
keys only:

| Key | Kind | Meaning | Read today by |
|---|---|---|---|
| `trigger: { timer: { rate } }` | fact | periodic release, period T | rlm `derive` (`rate_hz` = fastest timer) |
| `trigger.timer.jitter` | fact | release jitter J of a tick | checks only |
| `trigger: { input: [...] }`, `sync` | fact | released by arrivals; fan-in rate is the sum without `sync`, the min with it | rate derivation, checks |
| `trigger: aperiodic` / `once` | fact | no period, no separation | rate derivation (Unknown) |
| `sub.<e>.min_interarrival` | requirement | sporadic arrivals, T_min | **copied into the model; nothing reads it** |
| `sub.<e>.arrival_curve` | requirement | token bucket (ρ, σ): what the endpoint must absorb | **copied into the model; nothing reads it** |
| `sub.<e>.budget` + `budget_period` | requirement | the callback is a server (Q, P) | **copied into the model; nothing reads it** |
| `srv.<e>.min_interarrival`, `budget`, `budget_period` | requirement | the same for a server's callback | **copied into the model; nothing reads it** |
| `concurrency.exclusive` | fact | which paths of a node serialize; absent means all do | `derive` (`claims_concurrency`) |
| `cli.<e>.call: blocking` | fact | the callback waits for the response: blocking time | checks (`response-blocking`) |
| path `max_latency` | requirement | deadline D of take → publish | `derive` (node deadline = min over paths) |
| path `min_latency` | fact | best case, so jitter is falsifiable | checks (`jitter-range`) |
| path `max_jitter` | requirement | spread of latency | checks, chain vocabulary |
| path `miss` | requirement | weakly hard (m, K) and the action on a miss | sched chain vocabulary; `deadline_policy` not authorable |
| `srv.<e>.max_response` | requirement | deadline of a served request | `derive` (deadline fold) |
| `sub.<e>.max_age` | requirement | data age at receive | checks, runtime |
| `event_chains.<c>` | requirement | end-to-end latency, loss (`drop`) | checks (`scope-budget`, sampling feasibility) |
| `hazards.<h>.ftti`, `integrity` | requirement | fault-tolerant time interval; integrity level | checks; criticality derivation |
| `criticality` | consequence | derived from hazards; a label only where no hazard reaches | `derive`, mappers |
| `independence: { of, not_sharing }` | requirement | no shared process, container or cpus | checks (`independence-*`) |

The platform file (per target) adds the realizer's side:
- `priority_assignment` (the mapper);
- `reservations: off | required`;
- `resources`: `rt_priority_band`, `isolated_cpus`, `rr_timeslice`;
- `overrides` per node: `sched_class`, `priority`, `cpus`/`core`, `nice`,
  `uclamp_min`/`max`, and `budget` (the declared cost C);
- `supervision: { tick, switch }`.

The play_launch config adds `cgroups.limits` (memory, pids, oom group) by glob,
and the per-node and per-container cgroup tree.

**Reading of the inventory.** The contract already has a demand vocabulary
richer than the scheduler consumes:
- **Arrival curves, sporadic separation, servers:** arrival curves (ρ, σ),
  sporadic separation and server budgets are network-calculus and
  real-time-calculus vocabulary, and nothing on the Linux side turns them
  into a supply.
- **Deadlines:** the plan consumes one number per node (the minimum
  deadline) to rank priorities, and never compares it with a response
  time (the survey's first gap).

## 2. What Linux supplies

Each mechanism, stated as what it gives a thread or a group over an interval
of length t. That is its **supply**, the quantity every analysis needs.
Details and sources are in the survey (sections 2 to 5).

| Mechanism | Granularity | Supply it gives | Class |
|---|---|---|---|
| `SCHED_FIFO`/`RR` priority p on a partition | thread | everything not taken by higher priority, IRQ threads, kernel blocking, the fair server | THM given those terms, IMPL for the terms |
| `SCHED_DEADLINE` (Q, D, P) | thread | at least Q every P (CBS): linear bound (Q/P)(t − 2(P − Q)) | THM (periodic resource model), IMPL conformance |
| fair server (6.12+), default 50 ms per 1 s per CPU | CPU | `SCHED_OTHER` work gets at least that, and FIFO loses at most that | IMPL |
| RT throttle (< 6.12) | CPU or root | the same arithmetic, different mechanism | IMPL |
| EEVDF, `nice`, `cpu.weight` | thread, cgroup | a share w/W of the CPU while backlogged, within a lag bound | THM for EEVDF (lag bounded by the request size), IMPL diverges (placement, lag clamping) |
| `sched_runtime` on a fair task | thread | a slice request: latency of a wake-up, not a share | IMPL |
| `cpu.max` quota/period | cgroup | an **upper** bound (a shaper): never more than quota per period, nothing guaranteed | IMPL |
| `cpu.idle`, `SCHED_IDLE`, `SCHED_BATCH` | thread, cgroup | runs only on leftover, or without wake-up preemption | IMPL |
| `uclamp_min`/`max`, `cpu.uclamp.*` | thread, cgroup | frequency (and placement on big.LITTLE), so cost C itself changes | IMPL, cost EMP |
| cpuset, partitions (`root`, `isolated`) | cgroup | which CPUs; a partition is a root domain, the precondition for partitioned FIFO and DL | configured, read back |
| `nohz_full`, `rcu_nocbs`, IRQ affinity, `isolcpus=managed_irq` | CPU, boot | removes ticks, RCU callbacks, IRQs: shrinks the interference term | configured at boot, residual EMP (`osnoise`) |
| PREEMPT_RT (mainline 6.12) | kernel | threaded IRQs with priorities, sleeping spinlocks, PI rtmutexes: a bounded, measurable kernel blocking term | IMPL, bound EMP (`timerlat`) |
| PI futexes, proxy execution (partial) | lock | blocking bounded by the critical section, without bandwidth inheritance | THM for PI under FP; DL has no bandwidth inheritance |
| `memory.min`/`low`/`high`/`max`, `oom.group`, `oom_score_adj` | cgroup | memory protection and the fault unit | configured |
| `io.max`, `io.latency`, `io.cost`, `io.weight` | cgroup | I/O shaping and protection | best effort |
| resctrl CAT / MBA (x86), MPAM (arm64) | group | cache capacity; approximate memory bandwidth | configured (CAT), EMP otherwise |
| sched_ext (6.12) | system | a BPF scheduler replacing the fair class | IMPL; no RT guarantee claimed |
| RV monitors, `rtla` | kernel | checking at run time that the kernel behaves as modelled | EMP |

Two observations matter for the mapping:
1. **Only some mechanisms give a lower bound on supply.** FIFO (given its
   interference), DL, the fair server and EEVDF (given the competing
   weights) do. `cpu.max`, `uclamp_max`, `cpu.idle` and `SCHED_IDLE` only
   **bound from above**: they guarantee nothing to the thread they are
   applied to, but they bound what that thread takes from everyone else.
   Both kinds are useful, for opposite purposes (section 4.3).
2. **Granularities differ on every axis:**
   - the contract speaks of paths (callbacks);
   - the kernel schedules threads;
   - play_launch places processes and cgroups;
   - a launch tree groups by include.

   The mapping has to go through each step, and some steps lose information
   (section 3).

## 3. What a real launch tree mixes

Autoware's planning simulator, as resolved (a model from 2026-11-13):

| Member | Count | Unit the kernel sees |
|---|---|---|
| plain node | 34 | one process, about 11 threads |
| container, `component_container_mt` | 11 | one process, a thread pool shared by its composables |
| container, `component_container` | 4 | one process, one executor thread for all its composables |
| composable | 70 | callbacks inside a container's threads (a process of its own only under `isolated`) |
| with a contract | 0 | |

Composables per container: 19, 12, 7, 5, 4, 4, 3, 3, 3, 2, 2, 2, 1, 1, 1, 1.

What this means for a contract-to-schedule mapping:
- **Most members carry no contract, and never will.** Their cost, rate and
  thread count are unknown. Any analysis that needs every task's cost is
  unusable on such a tree, unless the unknown members are bounded by
  *mechanism* instead of by declaration.
- **A path is not a schedulable entity unless something makes it one.** In a
  `component_container`, every composable's callbacks run on one thread, so
  they are one task to the kernel. They are dispatched non-preemptively by
  the executor in its own order (Casini 2019 for rclcpp's semantics). In a
  `_mt` container they float over a pool of k threads: a global,
  non-preemptive schedule of callbacks over k servers.
  - A per-node priority means nothing there, and today the plan says so: a
    composable's task applies only under `--container-mode isolated`, and
    `check --explain` prints a note otherwise
    (`render_composable_task_note`).
- **A criticality boundary must be at least a thread boundary, and for
  memory faults a process boundary.** Two composables of different
  integrity in one single-threaded container cannot be told apart by any
  scheduler. `interference-shared-process` reports the process case.
- **Thread counts are larger than the contract's paths.** A plain node is
  about 11 threads: executor, DDS receive, discovery, event, logging. The
  per-TID sweep gives them all the node's policy, which is right for
  preemption and wrong for analysis (survey gap 5).
- **Containers set the granularity of everything process-wide:**
  `oom_score_adj`, the memory cgroup, the fault unit (`oom.group`), the
  cpuset. Under `observable` that is the container; under `isolated` it is
  the composable (phase 61, phase 66).

So a mixed tree has three populations, and a mapping must handle all three:
- **H: hard.** Members with a contract and a requirement that must be
  proved, or supervised within an FTTI.
- **S: soft.** Members with a contract whose bounds are checked by
  measurement or supervision only.
- **U: unknown.** No contract. Cost, rate and threads unknown. Most of
  Autoware.

## 4. A foundation: demand, supply, and one algebra

### 4.1 Contracts as assume-guarantee pairs

A node's contract is a pair (A, G) in the sense of contract-based design
(Benveniste et al., *Contracts for System Design*, 2018):
- A: what it assumes about its inputs and its resources;
- G: what it guarantees about its outputs.

A Linux configuration **realizes** the contract when the environment it
creates satisfies A, so that G follows. Composition and refinement then
have their standard meaning. A chain of nodes composes their contracts, and
a host model (D1) is part of the environment the assumptions are checked
against.

What this framing fixes is the *form* of every claim: "G holds, given A,
given this configuration, given these measured premises". That is the
survey's guarantee classes (proved, proved with measured premises,
supervised, measured, best effort), stated as which parts of A are declared,
configured or measured.

### 4.2 One algebra for demand and supply: real-time calculus

The quantities on both sides of sections 1 and 2 are already the objects of
network calculus (Le Boudec and Thiran, 2001) and real-time calculus
(Thiele, Chakraborty and Naedele, 2000). Both work in the (min, +) algebra
over functions of an interval length t:

- **Demand.** An arrival curve α(t) bounds how much work can arrive in any
  window of length t.

  | Contract | Arrival curve |
  |---|---|
  | timer at period T with jitter J | α(t) = C · ⌈(t + J)/T⌉ |
  | `min_interarrival` T_min | α(t) = C · ⌈t/T_min⌉ |
  | `arrival_curve` (ρ, σ) | α(t) = C · (σ + ρt), directly |
  | input trigger | its upstream's output curve; fan-in is the sum without `sync`, the min with it |
  | aperiodic, or a U member | no curve, unless a mechanism imposes one (4.3) |

  C is the cost, from `budget` or `measure`.

- **Supply.** A service curve β(t) bounds from below what a resource
  delivers in any backlogged window of length t.

  | Mechanism | Service curve |
  |---|---|
  | `SCHED_DEADLINE` (Q, P) | rate-latency β = (Q/P)·(t − 2(P − Q))⁺, the periodic resource model's linear bound (Shin and Lee 2003); Mok's bounded-delay partition is the same shape |
  | a dedicated CPU | β(t) = t, minus the interference curves of IRQ threads, the fair server and kernel blocking |
  | FIFO priority p | the **leftover** of the CPU after every higher priority: β_p = (β − Σ α_hp)⁺, the same leftover construction as fixed-priority RTA |
  | EEVDF weight w among total W | a rate-latency curve (w/W, lag/(w/W)) while the competing weights are known |
  | fair server | gives `SCHED_OTHER` at least a rate-latency curve, and takes the matching curve from FIFO |

- **The checks are three standard bounds:**

  | Bound | Formula | Contract requirement |
  |---|---|---|
  | delay | horizontal deviation h(α, β) | path `max_latency`, `max_response` |
  | backlog | vertical deviation v(α, β) | must fit the subscriber's QoS `depth`, or messages are dropped |
  | output curve | α ⊘ β | becomes the next hop's arrival curve |

  The delay check is what makes the contract key mean something; the
  backlog check is the loss half of `drop` that no rule checks today.

- **Chains compose by (min, +) convolution.** The service of a series of
  hops is β₁ ⊗ β₂ ⊗ …, and "pay bursts only once" makes the end-to-end
  bound tighter than the sum of per-hop delays. Sampling at timer
  boundaries (`state: true`, timer paths) adds a period per hop, as rlm
  already charges.

- **Hierarchy composes the same way.** A cgroup with a reservation is a
  component whose supply is a service curve, and the threads inside
  schedule over that curve rather than over the CPU (compositional
  scheduling, Shin and Lee; HCBS is this shape on Linux, unmerged).

**Why this rather than per-mechanism analyses.** Fixed-priority RTA, CBS
isolation, EDF demand-bound tests and periodic-resource compositional
analysis are each special cases of these bounds (THM: RTC subsumes the
classical tests for these models, with the usual pessimism at the
boundaries). One algebra means:
- **One checker.** It reads every demand key the contract has and every
  supply every mechanism gives, instead of one analysis per scheduling
  class.
- **Mixed classes in one system compose.** A FIFO hop followed by a DL hop
  followed by a network link is three service curves convolved, regardless
  of what produced each.
- **The vocabulary already in the contract gets a consumer.** That covers
  `arrival_curve`, `min_interarrival` and `budget`/`budget_period`.

The costs are the known ones. The curves are upper and lower *bounds*, so
the results are bounds with the usual pessimism; tighter exact tests (exact
FP-RTA, the EDF processor-demand criterion) remain useful as refinements for
the H population.

### 4.3 The unknown members, bounded by mechanism

The U population is what makes most published analyses unusable on a real
tree, and it is where the two kinds of mechanism in section 2 meet.
- **Upper-bound mechanisms turn an unknown member into a known
  interferer.**
  - Put each U member, or each U container, in a cgroup with `cpu.max`
    (quota q, period p). Its arrival curve on a CPU is then at most
    α_U(t) = q·⌈t/p⌉ + q, whatever it does. An arrival curve is imposed,
    not declared. `uclamp_max` and `cpu.idle` bound it further.
  - On a FIFO band U members already do not run at all while H members are
    runnable on that CPU. Their remaining interference reaches H through
    the fair server (a known curve), shared locks, memory, caches and the
    kernel. The first is in the algebra; the rest are the survey's
    measured premises.
- **Lower-bound mechanisms give the S members a supply without knowing U.**
  - EEVDF with weights gives an S member a share w/W of whatever FIFO leaves.
  - The fair server guarantees that leftover is at least about 5% per CPU.
  - A DL reservation gives a fixed curve whatever U does.
- **The resulting placement rule falls out of the algebra rather than being
  a policy:**

  | Population | Placement | What the analysis gets |
  |---|---|---|
  | H | FIFO on a partition, or DL, with known C | a service curve |
  | S | EEVDF with weights, or DL where a supply curve is needed | a service curve |
  | U | EEVDF, inside a `cpu.max` shaper sized by measurement or by intent | an arrival curve |

  A U member that is also a data source for H (a sensor driver nobody wrote
  a contract for) is the case to report. The H member's input then has no
  arrival curve, so the delay bound has no α: the check says "unbounded:
  input from an unknown member", which is exactly what `rate` derivation
  already reports as Unknown.
- **Where the kernel schedules threads but the tree places callbacks, the
  unit of analysis is the thread pool.**
  - A `component_container` is one server for all its composables. Their
    callbacks share it non-preemptively.
  - A `_mt` container of k threads is k servers shared globally.
  - A composable becomes its own unit only under `isolated`, or with
    `--dedicated-executors`.
  - The checker should place a requirement on the unit that actually
    exists, and refuse a per-composable bound in a shared single-threaded
    container. That is a refusal, not a pessimistic number.

### 4.4 Mixed criticality

Vestal's model (2007) gives each task a cost per criticality level and
asks that high-criticality deadlines hold even when low-criticality tasks
overrun. Linux has no bounded criticality mode change (survey gap 6). The
algebra gives the mixed-criticality guarantee a different way: through
**temporal isolation by construction**, with no mode change.
- H runs on FIFO or DL, and its service curve does not depend on U or S,
  except through the fair server, whose curve is known.
- S and U run on EEVDF, below every H thread on the same CPU.
- A U overrun therefore changes only the S supply, never the H supply.
  This is the "criticality-monotonic split" of the survey's integrity row,
  derived instead of asserted.

The price is the classic one: no capacity sharing between levels (an idle H
reservation is not lent to S, except through `SCHED_FLAG_RECLAIM`, which is
deferred).

## 5. What the mapping should become

In order, each building on D1 and D2 rather than replacing them.

1. **D2 in this algebra.** Implement the response-time check of
   host-model-and-rta.md as RTC bounds:
   - arrival curves from every demand key;
   - service curves from every mechanism the plan applies;
   - delay, backlog and output-curve bounds per hop;
   - (min, +) convolution along event chains.

   Exact FP-RTA stays as the refinement for H members. The output is a
   guarantee class per requirement, with its premises.
2. **Population classes in the plan.** H, S and U as a derived property of
   each member:
   - H: a requirement with an FTTI or an integrity level;
   - S: any other requirement;
   - U: no contract.

   Placement follows the table in 4.3, overridable in the platform file. U
   members get a `cpu.max` shaper only where an H or S bound depends on
   them, so a contract-free launch stays exactly as it is today.
3. **Units the kernel has.** The checker works on the schedulable unit
   that exists under the container mode in force: thread pool, process,
   composable. It refuses requirements the unit cannot carry.
4. **Consumers for the unread keys.** `arrival_curve`, `min_interarrival`
   and `budget`/`budget_period` become α and server parameters. Backlog
   against QoS `depth` becomes the check for message loss that `drop`
   promises.
5. **Imposed arrival curves recorded as premises.** A `cpu.max` sized from a
   measurement is a configured premise, read back from
   `/sys/fs/cgroup/.../cpu.max`, and stale when the host model changes
   (D3's mechanism).

## 6. Open questions

1. **EEVDF's lag bound on Linux.** The algorithm's bound is a theorem, but
   the implementation adds placement and lag clamping. Is the rate-latency
   curve for a weighted fair task usable as a premise, or only as a
   measurement?
2. **The DDS thread model.** Receive and event threads are demand that no
   contract states and every published analysis omits. Do they enter as a
   per-process arrival curve, measured, or stay a premise?
3. **Non-preemptive dispatch inside a container.** RTC handles
   non-preemptive blocking as an extra latency term. Is rclcpp's executor
   order (which differs between versions) stable enough to state, or is a
   container always analysed as one server with its composables' sum as
   demand?
4. **Who sizes a U shaper?** By measurement (`measure` already produces
   costs), by intent (a platform-file key), or by a default proportional to
   what is left after H and S? This decides whether a contract-free member
   can ever be part of a proved bound.
5. **nano-ros.** The same algebra applies to an RTOS realizer with smaller
   unknown terms. rlm's one-meaning rule suggests the curves live in rlm
   and each realizer supplies its service curves.

## References

- Benveniste, Caillaud, Nickovic, Passerone, Raclet, Reinkemeier,
  Sangiovanni-Vincentelli, Damm, Henzinger, Larsen. *Contracts for System
  Design*. Foundations and Trends in Electronic Design Automation, 2018.
- Le Boudec, Thiran. *Network Calculus*. Springer LNCS 2050, 2001.
- Thiele, Chakraborty, Naedele. "Real-time calculus for scheduling hard
  real-time systems". ISCAS 2000.
- Shin, Lee. "Periodic resource model for compositional real-time
  guarantees". RTSS 2003.
- Mok, Feng, Chen. "Resource partition for real-time systems". RTAS 2001.
- Stoica, Abdel-Wahab, Jeffay, Baruah, Gehrke, Plaxton. "A proportional
  share resource allocation algorithm for real-time, time-shared systems"
  (EEVDF). RTSS 1996.
- Vestal. "Preemptive scheduling of multi-criticality systems with varying
  degrees of execution time assurance". RTSS 2007.
- Casini, Blaß, Lütkebohle, Brandenburg. "Response-time analysis of ROS 2
  processing chains under reservation-based scheduling". ECRTS 2019.
- The survey's reference list for the kernel features.

Publication details are from memory and unverified, as in the survey.
