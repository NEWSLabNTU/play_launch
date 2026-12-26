# Choosing CPUs and priorities by analysis: the Linux real-time mapper

**Status:** decided, 2026-12-25 (section 8). S1, S2 and S5
are implemented (`ros/sched_search.rs`, `ros/sched_place.rs`); the rest is not.
**Read at:** play_launch 7ca5524e; ros-contract main 1d27bf4, which has the
proofs of ros-contract #124 and #129 that v0.3.68 does not.
**Builds on:** `linux-guarantee-chain.md` (the process), `linux-realization-map.md`
(which plans are proved), `host-model-and-rta.md` (the analysis), ros-contract's
`docs/scheduling.md` (the mappers) and `docs/design/shared-timing-analysis.md`
(who owns what).
**Tracks:** #46 (W3 and W5), #59, #124.

## 1. The problem

A plan is made and then judged, and the judgement changes nothing. The mapper
orders nodes by a rule; `check --explain` computes response times for that
order; if one passes its limit, the user gets a warning and has to find a better
order by hand. No built-in mapper reads a response time, and none chooses a CPU:
a node is on one only if `overrides.<node>.core` says so, and nothing reads
`resources.isolated_cpus`.

The rules fail on small systems. Four nodes on one CPU, checked with
`check --explain --host` (host terms assumed; bounds in ms):

**System A**: a 10 Hz chain lidar, detect, plan (2, 30 and 5 ms of work, 200 ms
allowed) and a 100 Hz controller outside it (2 ms of work, 10 ms allowed).

| | `chain_aware` | `deadline_monotonic` | Allowed |
|---|---|---|---|
| controller | **53.2** | 2.9 | 10 |
| chain | 44.7 | 64.1 | 200 |

**System B**: the same nodes with 2, 20 and 5 ms of work and 70 ms allowed for the
chain; the other node is 10 Hz, 12 ms of work, 45 ms allowed.

| | `chain_aware` | `deadline_monotonic` | Allowed |
|---|---|---|---|
| other node | 41.5 | 13.3 | 45 |
| chain | 33.7 | **84.1** | 70 |

Each rule breaks a system that the other one schedules. `chain_aware` puts every
feasible chain above all other work, whatever that work needs.
`deadline_monotonic` sees each node's own limit and not the chain's. Neither is a
defect of its rule: each is a good first guess.

## 2. What the proofs change

ros-contract's checker takes a claimed response time and tests it; `answer_sound` says a
claim that passes holds in every run that meets the premises. Two things follow
for a mapper.

**The search needs no proof.** However an order is found, the same check judges
it. So the mapper may use any heuristic, and a mistake in it can cost a bound but
not make a false one.

**The mapper should prefer plans the checker can state.** The proofs cover more
than play_launch's certificate writer uses. It writes format 1, and calls everything
else *bounded, not proved*:

| Linux configuration | Proofs at 1d27bf4 | The writer today |
|---|---|---|
| `SCHED_FIFO`, one callback a thread, periodic | proved | writes it |
| Callbacks ranked in one container thread (`RankedExecutor`) | one level, one slot for each queue, a rank for each callback; `waits` where a callback can wait one more pass | writes it (#240) |
| The executor's own work after a callback | format 4: each task's tail cost, and a bound to the end of the callback | not stated |
| Locks under a ceiling or priority inheritance | format 3 | charged as blocking, "not proved" |
| A callback released by a message | a task with a period and a jitter, if both are given | writes it; *bounded*, with the arithmetic checked (#234) |
| A plain mutex | refused, whoever takes it | NOT BOUNDED |
| `SCHED_RR`, a budget, real-time throttling, `SCHED_DEADLINE` | outside the model | says so |

Two rows need care:

- **Message-released callbacks.** Along a one-to-one route the consumer's releases
  keep the source's period, with a jitter of the upstream spread (worst less best
  response, plus the transit's spread). Stating that is standard. But the
  upstream response is itself a claim, and on one CPU it can depend on the
  consumer. ros-contract's `Check/Arrivals.lean` proves the propagation's fixed point and
  says that a run's arrivals satisfying it is **not proved there**. Until it is,
  such a certificate shows the numbers follow from the stated jitter, and the
  verdict stays *bounded*, with that reason. That holds for every callback on the CPU,
  a more urgent timer too: `Obeys.releases` in ros-contract's `Rta/Levels.lean` is a premise about
  every task. Where a callback and what sends its message run in one busy period, the
  analysis counts the message with its cause, and its bound can be lower than the
  stated jitter gives. The certificate leaves such a claim out: 2,884 of 11,681 on
  random systems, and Lean refuses exactly those.
- **Throttling.** With `sched_rt_runtime_us` at its default, no plan on that CPU
  is proved where the limit can engage (row R4 of the realization map). The mapper
  cannot fix this. It reports it.

### Locks: a placement that avoids the question

Every real-time bound on a stock RMW is NOT BOUNDED today, because the
middleware's mutexes have no protocol (#124). Placement removes part of that.

play_launch gives all threads of a process one policy, one priority and one CPU.
Take a mutex that only that process uses. Under `SCHED_FIFO` its holder can be
preempted only by a higher priority, which belongs to another process and never
takes the mutex. A preempted holder returns to the head of its priority's list, so
it runs again before its equals. So no thread of the process ever finds the mutex
held, **if no holder gives up the CPU while it holds it**. In ros-contract's model this is
the `hold` rule: a started job runs to completion against its own level.

The argument has four premises, and each can be watched:

| Premise | Why | Kept or watched by |
|---|---|---|
| No holder gives up the CPU | above | `interception.locks` (wall time against CPU time); `callbacks.json` for callbacks |
| The unit is on **one CPU** | on two CPUs, two threads of one priority run at once, and one can find the mutex held | step 2 of section 3 places every unit so; the affinity is read back. A unit whose override names several CPUs keeps the lock fact missing |
| **Every thread** of the process has the unit's priority | a thread below it can be preempted by its own process while it holds the mutex | the sweep. A thread started by one already swept inherits policy, priority and CPU. The gap is a thread started by one not swept yet: the sweep repeats until it finds nothing new, and `sched_changed` reports a later difference within 5 s. So the premise starts once the sweep has settled, and what runs before that has no bound |
| **`RankedExecutor` does not yield inside a callback** | a `sched_yield` sends the holder behind its equals | by its code: `let_equals_run` has one call, before `rcl_wait` and between callbacks, so a middleware call has returned by then. A test should pin it |

This is option 2 of #124, and it turns "no bound" into premises that can be
watched. It does not cover:

- a mutex shared **between** processes. Fast DDS's shared-memory transport has them,
  and with nodes of different priority on one CPU a more urgent receiver waited for a
  less urgent sender about once per message (S4,
  [study](../research/linux-rt-study.md), section 6). Placing units on one CPU is what
  brings this out, so the argument needs one more premise: **no lock is shared between
  processes**. `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` meets it on Fast DDS, and Cyclone DDS
  met it as it is.
- a holder that sleeps. In steady state 7 of 30 million holds did, on both DDSes, and no
  thread of the process was seen to wait for one. So the first premise is nearly kept,
  not kept: it has to be watched, and a proof on it holds only for runs where it held.
  While nodes join or leave, holders sleep for up to 338 ms, so nothing is claimed there.
- a container under `isolated`, whose composables are separate processes: each is
  its own case.

So it is a proposal for ros-contract (section 6). The measurement it needed is made (S4).

## 3. The method

    rank (ros-contract)  ->  place  ->  order  ->  analyse  ->  repair  ->  realize  ->  certify

Work is done in **units**: one process, or one container with everything in it,
since each gets one priority and one CPU.

1. **Rank.** `chain_aware_rank` from ros-contract, unchanged: the starting order.
2. **Place.** CPUs come from `resources.isolated_cpus`. An override's `core` is
   fixed, and a unit is always given exactly one CPU. Units are placed one after
   another, the one with the least slack first, each where the analysis of the plan so
   far keeps the most room: the most for the limit with the least, then for the next,
   and so on. (By the least alone, a unit that does not touch that limit went to a full
   CPU beside an empty one, #294.) (The first design kept the units of a chain together by a
   rule. The analysis already charges a hop to another CPU its jitter, so it decides.)
   A CPU with its SMT sibling online, or of another core type, is not avoided here: the
   search does not read which cores a host has. `check --host` reports it.
   **Units of different priorities that may exchange messages over Fast DDS's shared
   memory are never put on one CPU** (#245, S4): the more urgent one would wait for the
   less urgent. They get a CPU each. A unit that finds no such CPU gets none, with that
   reason in a warning, which `strict` makes an error, unless
   `FASTDDS_BUILTIN_TRANSPORTS` or the middleware rules shared memory out
   (`ros/shm_inversion.rs`, the rule `check` warns by). An override that puts them
   together stays, with the warning.
   **No placement helps against a best-effort peer.** One that is preempted while it
   holds such a lock stops a real-time node on any CPU (27 ms measured). So with shared
   memory possible and such a peer, no plan can be proved, and the warning stays.
3. **Order and analyse.** Analyse the starting order. **If every limit is met, it is
   the plan.** A system that works today keeps its order.
4. **Repair.** Otherwise, for each CPU that fails, fill the priorities from the
   bottom (Audsley's method): give the lowest free one to a unit that meets its
   limits with all the others above it. Of several, take the one with the most room
   left, and of equals the lowest in the starting order. (The first version took the
   lowest in the starting order of all that pass. That leaves the least room, and a
   host term that the platform file does not state comes on top.)
   A chain's limit is split into a limit for each hop first, in proportion to
   cost; if the chain still fails, its hops' limits are tightened and the step
   repeats, a fixed number of times.
5. **Judge the whole.** Analyse the complete plan again. Only this counts.
   If a limit is still missed, then for each failing CPU: with six units or fewer, try
   every order and take the one with the most room; with more, move one unit at a time to
   where it helps most, for as long as it helps.
6. **Move.** If a limit is still missed, move one unit to or from a CPU that fails, or
   exchange two, search the order again, and keep the best, for as long as it helps and
   up to a fixed number of plans.

Then the band, ties and overrides are applied as today, and if the band is too
narrow and levels are merged, the merged plan is analysed again.

**Audsley's method is exact only where a unit's response depends on which units are
above it and not on their order.** That holds for independent units on one CPU. It
fails where a message arrives from a unit below, or from another CPU, since its
jitter then depends on that unit's own response. So here it is a search heuristic,
and step 5 is what makes the answer right.

### Rules

- **"No order was found" is not "no order exists".** `check` says that none exists only
  where every order was tried and only one CPU has more than one unit.
- **Same inputs, same plan.** The search reads the contract, the platform file and
  the budgets. It never reads the running host: a plan that changed between two
  launches would make every measurement worthless. Host terms come from the
  platform file's `measured.<target>`, which `check` and `launch` both read. `--host`,
  which `launch` does not take, judges the plan and never changes it.
- **The stated release latency is taken as it is.** A verdict charges it only once a
  run's host model shows a PREEMPT_RT kernel. The search compares plans for the target
  the file states it for, so it charges it without that, and reports no bound.
- **One CPU for each unit.** The search never widens a unit's CPU set: the lock
  argument and the one-CPU analysis both rest on it.
- **A missing fact stays missing.** Without the lock fact nothing is bounded, but the
  known facts still give a window, which the engine carries beside the verdict. The
  search compares those windows, and every verdict stays NOT BOUNDED. The plan
  improves; the claim does not. A unit with no `budget` is not moved: it keeps
  its place in the starting order, and the report names it.
- **An exact tie stays a tie** (ros-contract design issue 53): two units with equal facts are
  one level. Equal means limit, cost and rate. The rule ties on fewer facts (two 10 Hz
  timers with different limits), and there the search may separate them. If that level fails, the report says so. Splitting it by name would let
  renaming a node decide who preempts whom.
- **An override is never changed.** If one makes a limit unreachable, the report
  names it.
- **`SCHED_RR` and reservations are never chosen.** The first is not provable, and
  the second lost to fixed priority when it was measured (phase 60, W8).

### What the user sees

`check --explain` prints, for each unit that moved, its place before and after and
the limit that forced it; for each limit, the bound and the room left; and for a
failure, the largest shares of the bound that breaks it, which is what to change.

## 4. Where it lives

| Piece | Owner | Why |
|---|---|---|
| `chain_aware_rank`, ties, the `SchedMapper` registry | ros-contract | unchanged, and shared with nano-ros |
| Arithmetic | `ros-launch-rt-engine` | exists |
| The search | `ros-launch-resolve`, a new `ros/sched_search.rs` | it needs the engine, which ros-contract must not depend on; layer 2 has no ROS |
| Building the CPU's task set from a plan | `ros/sched_rta.rs` | exists; it must be callable on a candidate plan |
| Certificates | `rt-engine/src/certificate.rs` | grows to formats 3 and 4 |

It is named by the platform file, `priority_assignment: response_time`, which
play_launch handles before it looks a name up in ros-contract's registry. A `SchedMapper`
sees only `MapperInput`, which has no host terms and no release structure, so the
search is a step after `chain_aware` and not one more entry in the registry. It
needs no new grammar.

**nano-ros must refuse the name, and say which name it refused**, as play_launch
refuses any name its registry does not hold. It must not fall back to another rule
in silence. It cannot meet the name today: it reads no v2 platform file, and a
platform file is for one `target:`. The rule is for when it does.

nano-ros can use the same search later: it is written over the engine's `Core`, and
only the building of that is Linux's.

## 5. How to tell it works

1. **Systems A and B** become fixtures. Both must be scheduled. Each must fail with
   the rule that fails today, or the test shows nothing.
2. **Against every order** (S2, done). Generated systems of 3 to 6 nodes on one CPU, with
   one chain or two and timers beside them. Systems that have an order that meets every
   limit, and how many of them each way solves:

   | Nodes | Such systems | `chain_aware` | Steps 1 to 5 as first built | With one unit moved at a time | With every order tried |
   |---|---|---|---|---|---|
   | 3 | 461 of 800 | 205 | 94% | 460 | 461 |
   | 4 | 396 of 800 | 162 | 89% | 396 | 396 |
   | 5 | 172 of 400 | 52 | 83% | 170 | 172 |
   | 6 | 39 of 120 | 14 | 82% | 39 | 39 |

   The first version's percentages are from a larger run of the same generator. Its misses
   were systems with a chain: a chain's limit is split into one per hop before the order is
   chosen, and no split is right for every order. It never called a plan right that the
   analysis rejects, and never chose one worse than `chain_aware`'s. For more than six
   nodes nothing says how often the search misses.

   **With a fork and a join** (#46). The same generator, with two branches between a
   chain's first node and a join that runs for each message or for each pair (`sync:`):

   | Nodes | Such systems | `chain_aware` | The search, one unit moved at a time |
   |---|---|---|---|
   | 4 | 177 of 800 | 18 | 177 |
   | 5 | 64 of 400 | 10 | 64 |
   | 6 | 13 of 80 | 3 | 13 |

   A fork needs no term of its own. The total counts the branch with the longest response
   times, never the sum, and that decides whether a plan is right. A chain's limit is
   shared out along that one branch only, and in these systems the search lost nothing by
   it. `chain_aware` ranks only the branch with the longest stated limits as part of the
   chain, which is why it does so much worse here than on a straight chain.
   **Against every placement too** (S5, done): the same generator with 1.8 times the
   load on two CPUs, against every placement with every order.

   | Nodes | Systems | Some placement and order works | Found |
   |---|---|---|---|
   | 3 | 400 | 192 | 192 |
   | 4 | 400 | 198 | 197 |
   | 5 | 80 | 31 | 31 |

   30 nodes on three CPUs took 2.5 s. Larger systems and more CPUs were not compared.
3. **Never worse.** A system whose starting order meets its limits keeps it exactly.
   The existing plan snapshots pin this.
4. **On the laptop** (S8, done). Two systems as real nodes with known costs, 20 minutes a run
   (`just mapper` in `examples/rt_av_demo`). The rule that breaks a system must miss a
   limit there, or the run is inconclusive; `response_time` must miss none.
   - System A: `chain_aware`, which must miss the controller's 10 ms, and
     `response_time`.
   - System B with other numbers: the other node at 33 Hz with 60 ms allowed, and 45 ms
     for the chain. `deadline_monotonic`, which must miss the chain's 45 ms,
     `chain_aware`, which keeps both limits, and `response_time`. The last two give
     the same plan, which the script checks and then runs once.

   Section 1's B cannot miss on a machine. Its chain and its other node both run at
   10 Hz, so that node delays the chain at most once a period: in an exact simulation
   over every phase the chain takes at most 37 ms of its 70 under `deadline_monotonic`.
   The 84 ms of section 1 is an upper bound that never occurs. At 33 Hz every phase
   between the two occurs each second, and the chain takes 49 ms. B stays as it is in
   the unit tests, which compare bounds.

   **Result** (2026-12-25, [output](../reports/rt-laptop/data/mapper-on-nodes.txt)).
   Longest response in ms, and how many jobs missed their limit:

   | | Other node: longest, limit | Chain: longest, limit | Missed |
   |---|---|---|---|
   | A, `chain_aware` | **32.8**, 10 | 35.3, 200 | 47,540 of 118,850 |
   | A, `response_time` | 2.1, 10 | 45.6, 200 | 0 |
   | B, `deadline_monotonic` | 14.3, 60 | **49.6**, 45 | 4,753 of 11,882 |
   | B, `chain_aware` and `response_time` | 39.4, 60 | 25.3, 45 | 0 |

   The missed jobs of A are 11,885 that ended late and 35,655 releases that never ran,
   since the job before them was still waiting. The first 10 s and the last 1 s of every
   run are left out alike. No job took longer than `check --explain` says it can.
5. **On the laptop, several CPUs** (#294, done 2026-12-26,
   [output](../reports/rt-laptop/data/mapper-several-cpus.txt)). 20 minutes a run, `just mapper
   c d e`:
   - System C: two controllers (90 and 77 Hz, 4.5 ms) and a planner (50 Hz, 15 ms). With
     `chain_aware` and one set of two CPUs the planner must miss.
   - System D: two camera chains, a planner and a controller on three CPUs. With a CPU for
     each subsystem by hand, a camera chain must miss, whatever the order.
   - System E: C with less work, on one set of CPUs. It must miss nothing, and tests the
     global analysis, which has no figure for C's planner.

   | | Missed |
   |---|---|
   | C, `chain_aware`, one set of CPUs | 29,727 of 59,427 of the planner |
   | C, `response_time`, its own CPUs | 0 (printed as 10, an error of the test node) |
   | D, `chain_aware`, CPUs by hand | 3,564 of 10,696 of the right camera |
   | D, `response_time`, CPUs by hand | 5,941 of 10,693 of the right camera |
   | D, `response_time`, its own CPUs | 0 |
   | E, `chain_aware`, one set of CPUs | 0 |

   So on D the placement decides and not the order. **36 jobs in C took longer than
   calculated**, 11.77 ms against 10.92, and none longer than its limit. The analysis did not
   count how late a timer can be set (#336). It does now, and so does the search where each
   node states `sleep_setup` (#344). With it, all five systems were run again for 2 minutes
   each: `response_time` with its own order and CPUs missed nothing in A to D. D gets another
   plan, in which every limit holds with the host's terms too. For C no plan was found that
   meets `brake`'s limit in the calculation: 21.5 ms with the host's terms, limit 12, and
   11.76 ms measured.
6. **Certificates.** Each new form is run through `rta-check` with a case that must
   be refused beside each that must pass.

## 6. Requests to ros-contract

1. **A lock whose takers are all on one level blocks nobody**, plain mutexes
   included, on one core, where no section suspends. It should follow from `hold`.
   Today `"plain"` is refused whoever takes it.
2. **A run's arrivals along a route meet the propagated jitter**, given each hop's
   checked response: the step `Check/Arrivals.lean` leaves out. With it, a chain on
   one CPU could be proved and not only bounded.
3. A question: is a unit's middleware work, stated as a task on the unit's own
   level with a slot of its own, the reading `answer_sound` wants?

## 7. Order of work

| | Work | Needs |
|---|---|---|
| S1 (done) | Fixtures A and B; `sched_rta` callable on a candidate plan; the order search on fixed CPUs (steps 1, 3 to 5) | nothing |
| S2 (done) | The comparison with every order | S1 |
| S3 (done) | Certificates for ranked callbacks in one thread | nothing |
| S4 (done) | Which middleware locks cross processes, and which holders sleep | a run on the laptop |
| S5 (done) | Placement (steps 2 and 6), `isolated_cpus` read | S1 |
| S6 (done) | Host terms from the platform file, in `check` and in the search | nothing |
| S7 | Certificates for message-released callbacks (done), tails (ros-contract v0.3.69), a lock whose takers share a level (ros-contract v0.3.70), and locks with a protocol once a user states one | S4, section 6 |
| S8 (done) | The laptop comparison: section 5, item 4 | S1 |

S1 and S8 answer the main question early: does a searched order beat the rules on a
real machine? It does, on the two systems of section 5.

## 8. Decisions

Taken in the review of 2026-12-25 (PR #230):

1. **Opt in.** `chain_aware` stays the recommended rule until S8 shows on real nodes
   that the searched order wins. **S8 has shown it** on two small systems, each on one
   CPU of one laptop. So the guide recommends `response_time` where every real-time node
   has a budget, and `chain_aware` where budgets are missing, since the analysis then has
   nothing to work with. It stays opt in. Three more systems on two and three CPUs agree
   (section 5, item 5). Not tested with real nodes: larger systems, the Orin.
2. **`priority_assignment: response_time`**, handled before the registry lookup, as
   section 4 says.
3. **It replaces #46's W3 and W5.** Of W3's `deadline_decomposition` mapper, the split
   of a chain's limit survives as part of step 4; S2 answers W5's synthesis spike.
   The pull request that implements S1 updates #46's list.
