# Changelog

Notable changes to `play_launch`. Versions follow [semantic versioning];
`0.x` still permits breaking changes in a minor release, and 0.9.0 uses that
allowance heavily.

[semantic versioning]: https://semver.org/

A pull request does not edit this file: it adds its entry as
`changelog.d/<issue-or-pr>-<slug>.md`, and `just changelog` folds those into
"Unreleased" when a release is cut (see `changelog.d/README.md`).

## Unreleased

## 0.46.0 - 2026-12-25

- **Fixed:** an event chain judged in a mode (`in_mode`) no longer routes through a node's
  node-level vertex when the chain's mode removes every path that takes one of the node's
  inputs. Such a route was charged the node's slowest path; on Autoware it gave
  `odometry_to_command` a 100 ms critical path at the vehicle command gate (#251). An input
  that no path running in those modes takes now makes no hop and starts no route. A chain
  left with no route is reported `chain-unrouted`, naming the mode and the input.

- **Changed:** changelog entries are written as fragments in
  `changelog.d/` and folded into this file by `just changelog` when a
  release is cut, so open pull requests no longer conflict on the
  Unreleased section; `just check` fails a branch that writes there.
- **Added:** `transport-runtime` judges a subscriber's link bound while the
  run goes (#141). Each take is matched to its publish by `header.stamp`
  and timed against the `max_transport` of the link the subscriber names,
  widened by the target's clock offset for that link (rlm v0.3.67). Within
  the offset of the bound a take is undecided; across a link whose clocks
  are neither synchronised nor bounded by an offset, or on an unstamped
  topic, the bound is `transport-unverified` (log only), never passed. The
  first take over the bound is the violation, and a subscriber with more is
  summarised with the count and the worst at the end of the run.
- **Changed:** `play_launch measure` writes a timer path's `jitter` as its
  take jitter alone, how late its callbacks started (#185). It wrote the
  larger of that and the path's publish gap, which also holds the spread of
  the callback's work; since rlm v0.3.68 a `min_rate` bound adds that spread
  itself, from `measured.paths`. Measure again a target whose platform file
  holds an older `jitter`, and copy its `paths:` too.
- **Added:** `on-timeout-runtime` reports a client's timeout reaction chain
  violated on a real run (#187). The model carries R, the route the static
  walk charged the reaction (`OnTimeoutContract::route_ms`, rlm v0.3.68),
  and no publish on the chain's outputs within R of the last attempt's
  timeout is a violation. A publish within it stays unverified, since
  nothing links a client's give-up to a later publish.
- **Changed:** ros-contract (rlm) v0.3.68 (#189). A rate bound now counts
  the publishing path's response spread (K53), and a path started by a QoS
  event lowers as event-triggered (K54). A path's `reads: [{ ep, selects }]`
  selector read carries none of the input's content, so no route, sampled
  hop or reaction branch passes through it (K56). Topic and service
  `visibility` (K55) parses but is not judged across the merged launch tree
  yet (#190).
- **Added:** topic visibility on the merged launch tree (rlm K55, #190).
  `check` and the model builder build rlm's `MergedView` of the merged
  launch tree (rlm #133) and take its answers: the findings of rlm's
  `findings_merged` (`export-violated`, `external-not-exported`,
  `closure-unknown`, `export-unused`; `visibility-and-exports` stays with
  the per-file rules) and, from `wiring_facts`, the model's `visibility`
  (the bounding launch file's scope key) and `closed` (`true`, `false` or
  `{ unknown_endpoints }`) on `TopicWiring` and `ServiceWiring`. A
  contract's root `exports:` closes its launch file; a launch node no
  contract fully states (none, no endpoint stated, or remapped to a name
  its contract never wires) makes the closure of the names around it
  unknown. Unknown closure is never closed, for any consumer.
  `ros::visibility::linux_localities` classes every name through rlm's
  `model::locality`, with nodes grouped by their container.
- **Changed:** the Health snapshot says how the graph comparison is going
  (#198): reads completed and failed, the last read's node count and time,
  how long the read in progress has run, and ticks with no ROS node yet
  (`/api/health/issues` field `graph`). The graph test waits on completed
  reads rather than a fixed 90 s, and on failure prints them, so a run whose
  reads stop is told from one whose reads found nothing.
- **Fixed:** `lossless-runtime` no longer says a subscriber "never took" a
  sample it took late (#199). A sample settled while the run goes on is
  reported as not taken so many milliseconds after its publish, which is
  all the engine saw; "never took" is kept for a sample still untaken when
  the run ends and every ring has been drained.
- **Changed:** `transport-runtime`'s end-of-run summary names the takes it
  did not judge (#208): those dropped while too many waited for their
  publish, and those whose publish was never read. A subscriber with any is
  summarised even with no take over the bound, so silence is not read as
  coverage.
- **Fixed:** the real-time CPU watch reports what it cannot name, and gives
  its places back (#217). Its table of unplanned real-time threads held 32
  per CPU and never freed one, so threads that had ended, or whose process
  had joined the plan, kept their places, and a new thread that found none
  was counted only in `rt_cpus.json`, where nothing judged it. It now holds
  64 per CPU and gives a place to another thread once its process is planned
  or its thread has not run for 10 s. `rt_cpus.json` keeps what a reused
  place counted. Time that still finds no place is the Health issue
  `rt_foreign_unnamed`, at the limits `rt_foreign_thread` uses for a named
  thread.
- **Changed:** the real-time guide gives the cost of the CPU watch as
  measured on PREEMPT_RT, its worst case included: 20 to 170 ns a context
  switch, and about 320 ns on a watched CPU with more than 64 unplanned
  real-time threads (#217).
- **Changed:** `interception.locks` is enabled on aarch64 (#223). It was
  refused everywhere but x86_64, although the library already forwards the
  condition-wait calls at aarch64's one symbol version (GLIBC_2.17, checked
  against glibc 2.35's and 2.39's aarch64 abilists) and reads no pthread
  internals. On another architecture the library no longer builds, instead of
  building with no version to ask for. A run that sets `interception.locks`
  with no real-time process to measure (no plan, `--sched-apply off`, or
  interception off) now warns which, where `locks.json` was simply not
  written. The graph page test skips when no browser it finds starts
  headless on a temporary profile, such as snap Chromium.
- **Fixed:** `check`'s chain lines name every step a route charges (#224).
  `chain-latency`, `chain-latest-route`, `chain-sampling-feasibility` and
  `jitter-feasibility` printed a route as its node names, which hid the
  path and where the sampling term was charged: Autoware's
  `system.emergency_stop` read `/system/mrm_handler -> /control/vehicle_cmd_gate
  = 165.33ms (… 133.33ms sampling_cost)`. The route now lists each
  `node/path` in order with the sampling it charged, e.g.
  `/system/mrm_handler/publish (+100.00ms sampling) ->
  /control/vehicle_cmd_gate/forward_emergency (+33.33ms sampling)`.
  Display only: no route or total changes.
- **Changed:** a subscriber's QoS deadline detects an omission (#228, rlm
  1d27bf4, to be released in v0.3.69). A deadline bounds the gap between two
  samples, so `deadline_missed` fires when a topic goes silent. A hazard
  `on: omission` whose reacting subscribers state only a deadline was
  refused as `hazard-unguarded`. It is now guarded, with the deadline as its
  detection time. Omission's interval is the shortest of the effective lease,
  the effective deadline and an evaluated `max_outage`. The run-time
  observer judges a guard's silence against the deadline too.
- **Fixed:** the real-time CPU watch loads on Linux 5.15 again (#229). #219's
  64-slot scan reached the kernel as a loop, which 5.15 refused ("back-edge
  from insn 38 to 39"), so the watch was off on aarch64 and on the Orin. The
  scan still tries all 64 slots, now unrolled by the compiler with index flags
  and no early exit: 3062 instruction slots with no loop, loaded on 5.15 aarch64. `just check` refuses
  a loop in the program on any kernel, and CI loads it. A watch that was
  granted (`--watch-cpus`) and does not run is now a warning and the Health
  issue `rt_cpus_not_watched`, where it used to be one info line in a run
  that looked watched.
- **Changed:** a callback that a message releases no longer costs its CPU the
  certificate for rlm's Lean checker (#234). `check --explain` states it by a period
  and a jitter, and says where Lean accepted the arithmetic of a bound. Every bound on
  such a CPU stays *bounded, not proved*, since no proof shows yet that a run keeps
  that jitter. A bound the certificate cannot state is left out and named.
- **Added:** `check` states composables that share a real-time container's thread as a
  certificate for rlm's Lean checker (#234). Their response times can now be proved, where
  every callback in the container is periodic and no other thread has its priority. They
  were only bounded before.
- **Added:** `check` compares the premises in the platform file's
  `requires.posix` with the host a run recorded (`--host host_model.json`)
  (#235, part 2). The premises are the real-time throttle (listed first),
  PREEMPT_RT, the kernel range, interrupts on the real-time cores, the CPU
  governor, locked memory, swap, cores and the tick. A premise the host does
  not meet is `warning[host-premise-unmet]`, naming the fact and where it was
  read. One the host model cannot answer is reported unchecked, never met.
  `check --explain` lists each premise with its verdict.
- **Added:** the host is read again every minute while a real-time run goes
  (#235, part 3). A premise weaker than at launch (a real-time CPU's
  governor, real-time throttling, interrupts on the real-time CPUs, idle
  states, swap under unlocked memory, huge pages) is a `rt_host_changed`
  warning on the Health page while the change lasts, and a throttle that
  engaged at any read fails the `throttling` premise in `premises.json` for
  the whole run.
- **Added:** `check` reads the host terms a response time charges from the
  platform file's `measured.posix` section (rlm host facts), so a plan and the
  host it was measured on travel together (#235, part 1). A term given with
  `--host` still wins, term by term; one the two state with different values
  is printed with both (`warning[host-term-differs]`). `check --explain` lists
  where each term was read and what the platform file states that is not
  charged yet. Interrupt rows are charged one load each, and the platform
  file's `kernel_blocking` and `interrupts_off_max` once per job.
- **Added:** `check` and `launch` warn (`shm-priority-inversion`) when Fast
  DDS's shared memory can make a real-time node wait for a less urgent one
  (#245, #124): a best-effort node it exchanges messages with, directly or
  through a common peer, or a less urgent real-time node on the same CPU. Its
  locks have no priority inheritance. On a test machine a real-time node
  alone on its CPU was stopped for up to 27 ms. The warning names the nodes
  and the ways out.
- **Changed:** `launch` and `up` with `--sched-apply strict` refuse to start when
  real-time nodes of different priorities share a CPU and may use Fast DDS's shared
  memory (`shm-priority-inversion`, #245). They only warned before, `up` also for a
  model whose CPUs were chosen under other DDS settings. **A start that `strict` let
  through before can be refused now**; set `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`, use
  Cyclone DDS, or start with `--sched-apply warn`.
- **Added:** `priority_assignment: response_time` chooses a CPU from
  `resources.isolated_cpus` for each real-time node or container without one
  (#46, #245). The response-time analysis decides, and units are moved while a
  limit is missed. Nodes that may exchange messages through Fast DDS's shared
  memory never share a CPU; with too few CPUs the rest get none, with a
  warning, and `--sched-apply strict` refuses. The other rules choose no CPU,
  as before.
- **Fixed:** `launch --sched-apply strict` now refuses a plan that could not be made
  as asked, such as one whose `rt_priority_band` is too small for its nodes. **A launch
  that `strict` let through before can be refused now**: `launch` always built its plan
  in warning mode, so it only warned. Use `--sched-apply warn` to start such a plan
  anyway.
- **Added:** `priority_assignment: response_time` in a platform file (#46). play_launch
  keeps `chain_aware`'s order if the response-time analysis meets every limit with it, and
  otherwise searches for an order that does. `check` prints which nodes moved, and warns
  with the limits still missed when no order was found. It moves nodes that have a `budget`
  and one CPU, and never changes an override. The other rules are unchanged.
- **Changed:** the real-time guide says what a CPU partition made by
  play_launch was measured to do: on one laptop, no difference from
  `isolcpus` in the worst case in two runs per method, for `cyclictest` and
  for the nodes of `rt_av_demo` (#59).
- **Added:** a service server's and client's `count` and `created` are
  judged at run time (#69, rlm K36), as publishers' and subscriptions'
  already were: each `ServiceServerInit` / `ServiceClientInit` is counted
  against its node's declaration, keyed by the service, with the same
  over-count, init under-count and created-after-first-spin rules.
- **Changed:** an `endpoint-count-runtime` refusal on an rclpy node says
  that if the node creates a `TransformListener(spin_thread=True)`, that
  spins it, so endpoints created after the listener come after the node's
  first spin.
- **Fixed:** the interception monitor's CPU time grew with the length of a
  run (#201): 2% to 45% of a core over 20 minutes at a constant 650
  events/s, past its 2 ms-per-period limit. Each callback end (`JobEnd`),
  lock report and field value made a new per-topic entry keyed by a value
  that is no topic (the callback's elapsed time), and every 10 ms sweep
  walked them all. They make no topic state now; on `rt_av_demo` the
  monitor stays at about 0.5% of a core.
- **Fixed:** timer-path verdicts in multi-threaded containers no longer
  include the executor-lock wait (#202, rlm K53). A thread of a
  multi-threaded executor whose timer callback has returned waits on the
  executor's lock until its next `rcl_wait`, and the callback's recorded
  window only closes there, so `path-latency-runtime` judged a controller
  that publishes 2.6 ms into its tick as taking up to 1324 ms. A timer
  path's response now runs from the callback's start to its latest publish
  of the path's outputs on its thread, as rlm defines it, and a callback
  that publishes none of them is not a job of the path (no verdict, no job
  counted). Which callbacks are a path's is told by the timer's id, not
  its thread (a multi-threaded executor runs one timer on many threads):
  a callback is the path's only if it published an output of the path no
  other timer published, so a diagnostic updater's ticks publishing
  `diagnostics` are not jobs of a controller path that lists it, and a
  path whose outputs all have several timers is reported unverified
  ("published by callbacks of more than one timer"). A job attributed
  through an output is held for 10 s after that output's first publish
  and judged only if the output still has one timer then (or at the end
  of the run), so a second timer that starts publishing within that time
  cannot be mistaken. `measure` reads the same:
  `measured.paths` for a timer path is start to the latest publish for
  `max` and the percentiles, start to the earliest for `min`, over the
  callbacks that published (its `n`), never the callback's elapsed time;
  the cost stays every callback's CPU time. In `callbacks.json`,
  `elapsed_max_us`, `blocked_longest_us` and `blocked_longest_cpu_us` are
  now `null` for a process whose executor has several threads, as
  `blocked` already was, since they hold the same wait. Unchanged, because
  the wait is not in them: `over_budget` and `rt_budget_exceeded` (CPU
  time; a thread waiting on the lock sleeps), `rt_callback_blocked`
  (already skipped such processes), `measured.timers` jitter (read from the
  callback's start), and a non-timer callback's end used to pair a
  restamped output with its take (a later callback on the thread cannot
  start before it). `events.jsonl` still records each callback's raw
  elapsed time.

- **Fixed:** `path-latency-runtime` judges paths it used to give up on
  (#186, the judging half). A path's verdict is reached at the end of the
  run: one whose node published before its first take (a validator's
  diagnostics, a gate's startup stop commands) used to be latched
  unverified after 20 such publishes, although thousands of its jobs
  paired later. Publishes before a path's first take, and those that ended
  another path's job, no longer count against it. A node that restamps,
  and a service handler (a request carries no stamp), are paired with
  their own take inside the same callback, where callback ends are
  recorded; service-request takes now start jobs. A path never triggered
  says "its trigger was never taken" instead of blaming its stamps, and a
  zero stamp no longer reads as a missing header.
- **Changed:** `max_outage`, `availability` and `outages` take the link's
  clock offset ε at run time (#99 step 3), as `lossless` already did. A take
  within ε of the subscriber's `max_latency` is undecided: the monitors
  judge with it on time (what they report, at rlm's breach instant) and with
  it late, and a bound only the late reading breaks is noted once at the end
  as `outage-unverified`, `availability-unverified` or
  `outages-unverified`, never a violation. A link that is not synchronised
  but has a stated ε is now timed; before, every take on it was on time.
- **Added:** what a client does once its timeout passes is judged at run
  time (`on-timeout-runtime`, rlm K52, #139), by rlm's one definition
  (`call_timeout_verdict`). A retry sent after an attempt's timeout but
  before its backoff is a violation at its send. What a run cannot show
  is noted once per client as `on-timeout-unverified`, never passed: a
  late retry without the client path's release jitter, a reaction chain
  (#187) and a mode. rlm's K52 traces run against the same judging code;
  the one recording a timeout before its deadline cannot arise here.
- **Changed:** `check`'s event chain routes cross a service call (rlm
  K51, through rlm's one definition `types::services::service_hops`): a
  client endpoint named in a path's `output` reaches the server path its
  request triggers, or, where none is triggered, the paths that read the
  latched request (`reads:` naming the server, else the node's timer
  paths), a hop of the sampled search; the response returns to a client
  path it triggers. The scheduler (rlm derive) already routed them, so
  `check` and the plan now take the same route. On the autoware-contract
  trees no chain moves today: none routes through a call yet.
- **Fixed:** a node's own take inside a callback no longer ends the
  callback's job (#186). The interception layer treated every `rcl_take`
  as the start of a new callback, but nodes also poll subscriptions from
  inside a callback (Autoware's `take_data()`, `take_and_update()`,
  `sub->take()`). A timer's job therefore ended at its first poll, and a
  poll that found nothing left no job open. A take now counts as a
  callback boundary only when an executor could have made it: its handle
  is in a wait set the process waited on. On an Autoware planning
  simulator run this left 18 timer paths, among them mrm_handler's,
  vehicle_cmd_gate's and behavior_path_planner's, with no publish inside
  their timer's job, so their `max_latency` was not judged. **Every reader
  of a job's cost changes for polling callbacks:** `callbacks.json` and
  Health's `rt_budget_exceeded` and `rt_callback_blocked` now charge the
  work after the poll to the callback that did it. Before, they charged it
  to the poll's own short job or to nothing, so their numbers were too
  low. Expect them to rise for any node that polls.
- **Changed:** rlm v0.3.67. The scheduler now routes an event chain
  through a service call (rlm K51), so a chain that crosses one is ranked
  as a chain rather than its nodes as unchained work. Four fixture plans
  move: `contract_chain_sampled_route` (`s.stop`), `contract_fault_latch`
  and `contract_fault_service` (`safety.stop`), and
  `contract_takeover_chain_budget` (`sys.estop`, `sys.estop_tight`).
- **Fixed:** a link's clock offset bound reaches a real run (#99). rlm
  v0.3.66 made clock agreement a bound (`measured.<target>.clock_offset.<link>`
  in the platform file, ε), and the run-time engine already reads it: a
  take is on time within `max_latency − ε`, late past `max_latency + ε` and
  undecided between, which leaves a `lossless` bound unverified rather
  than broken. But the model carried no ε, so a run read every link as
  before. `launch`, `resolve` and `up` now carry the resolve target's ε on
  the model's link (rlm `LinkContract::clock_offset_ms`).
- **Changed:** `play_launch measure` measures each timer path's take jitter:
  how late a callback started after its nominal instant, without its own run
  time (part of #185). A path's `measured.timers` entry now writes `jitter` as
  the larger of that and the longest publish gap less the period, which was
  the whole figure before; both are printed under the entry. Ticks that were
  all equally late used to read as almost no jitter. The lateness comes from
  rcl itself, so it is exact for a tick more than one period late too. A
  run recorded with an older version gets no `jitter` entry, only its publish
  gap as a comment: record it again.
- **Added:** each line of `runtime_violations.jsonl` says how late its
  own report can be (#148). `detection_delay_ms` runs from the instant up
  to which the contract monitor had judged everything before the sweep
  that found the violation, to when the violation was reported.
  `detection_bounded` is true when that is within
  `realtime.monitor_delay_ms` and the monitor ran at its planned real-time
  priority. A run that was late once no longer leaves its readers to
  guess which verdicts it affected; the run's figures stay in
  `run_info.json`.
- **Fixed:** a composable's reload no longer destroys the crashed
  process's log (#181). Under `--container-mode isolated` the container
  opens each composable's `load_node/<name>/out` and `err` afresh at every
  fork, so a composable respawn, a restart from the web UI or a resent
  load truncated the text that explained the crash. play_launch now keeps
  the previous process's files as `out.N`/`err.N` before every load it
  sends, as it already did for plain nodes (#0075).
- **Fixed:** a take of an intercepted publisher's sample could find no
  publish, and its subscriber's `max_publish_age` read as not judged
  (#173). Each topic's map from stamp to publish time was cleared whole
  when it reached 512 stamps, so a take read just after the clear lost the
  publish read just before it; on a 30 Hz topic, once every 17 seconds or
  so. The oldest stamp is now dropped instead. The same map serves
  `max_latency` and the event chain monitors, which lost the same takes.
  `publish-age-unverified` is now reported once per subscriber at the end
  of the run, with how many takes were judged and how many found no
  publish, and says "not judged" only when none was judged.
- **Added:** `interception/locks.json` gives each lock's and library's longest
  hold per phase of the run (startup, steady, a graph change, shutdown), and
  the call site that took the lock (#174). Before, one figure covered the
  whole run, and it was nearly always a startup hold. A second that touches
  two phases is never counted as steady. Cyclone DDS's own lock wrapper hides
  its sites, and the file says so. Still off by default, and still the largest
  seen, never a bound.
- **Added:** how long the middleware holds its locks, measured (#124, part
  (a)). With `interception.locks: wall` or `cpu`, the interceptor wraps the
  pthread mutex, read-write lock and condition-wait calls of the real-time
  processes, attributes each hold to the library that took the lock (Fast
  DDS, Cyclone DDS, an rmw, rcl), and play_launch writes
  `interception/locks.json`: per lock, the holds and the longest, as the
  largest seen, never a bound and never read into `middleware_locks`. A
  condition wait is not a hold. `wall` costs about 35 ns per lock and
  unlock pair; `cpu` also reads the holder's CPU time, about 750 ns. Off by
  default. Nothing changes how a lock behaves. The wrappers are their own
  preload library, `libplay_launch_locks.so`, put only into those processes
  and only when asked; the option is refused on any CPU but x86_64 until it
  is built and tested there.
- **Changed:** rlm v0.3.66.
  A platform file's `nice`, multi-CPU `cpus` and `uclamp` reach a launch
  (#39); they used to be accepted, warned about (`sched:not-carried`) and
  dropped. A priority tie runs under `SCHED_FIFO` and is reported as
  information, naming the tied nodes: no mapper derives `SCHED_RR` for it,
  since a round-robin slice that expires partway through a callback is
  outside what the response-time bound covers. Models are schema 7: a
  global parameter is its own kind (`ParamSource::Global`), applied as an
  inline value; a reader older than rlm v0.3.66, nano-ros's included,
  refuses a schema-7 model.
- **Changed:** a proved row that rlm's Lean checker did not judge reads
  `not yet proved (R1): proved once rlm's Lean checker accepts its
  certificate ...`, so the verdict column never shows a bare "proved" for
  an unchecked bound.
- **Added:** a host term may state several windows (#161).
  `terms.interrupts` and `terms.middleware_threads` take `windows: [{ cost,
  period }, ...]`, pairs measured on the same work, and each window of the
  response-time analysis is charged the least of them. On `rt_av_demo`'s
  trace, a short window keeps a rare burst's cost (1666 us in 10 ms) where
  the long window's rate (3882 us in 100 ms) keeps long windows low, so no
  one pair has to be chosen. A certificate states the one window that gives
  the same bounds; where a CPU's bounds take different windows, they are
  bounded, not proved.
- **Added:** `check` has rlm's Lean checker judge the plan's own proved
  response times. Each CPU's bounded verdicts are written as a certificate
  in rlm's `rta-check` format (`--certificates <file>`); with a checker
  (`--lean <rlm's proofs/ directory>`, or the one built in the pinned rlm
  checkout) a proved bound reads `rlm's Lean checker accepted its
  certificate` only for claims it answers `bounded`. A claim it does not
  accept is an error, `response-certificate-rejected`, naming the path, and
  the bound is lowered to bounded. With no checker the table says the
  plan's certificates were not checked, and no bound reads as accepted.

- **Added:** a server's `max_response` is judged at run time
  (`max-response-runtime`, #138): each request from the server's take to
  its response, paired by sequence number and writer, and one still
  unanswered when the bound passes. A client's `timeout` passing with no
  answer is written as a `call-timeout` observation naming the server's
  verdict (#139); it is the degraded path the contract declares, so it is
  never counted and never fails a strict run. A response taken after the
  timeout is counted. Whether `on_timeout` followed is not judged yet.
- **Added:** a node path's `max_latency` is judged at run time, job by
  job (`path-latency-runtime`, #140), from the records `measure` reads. An
  input-triggered path's job runs from the take of an input to the same
  thread's publish of an output carrying its stamp; a timer path's job is
  one callback of a timer that published its output (callback boundaries
  are recorded for real-time processes and under `--record-events`). A
  path no job explains is `path-latency-unverified`, logged once, never
  passed. About 200 ns per job.
- **Fixed:** Health's `monitor_late` tracks the whole run (#142). It gives
  the longest wait and the share of late sweeps, becomes a warning when 5%
  or more of the sweeps were late, and stays open while that holds. At the
  end of a run that judges a contract, `run_info.json` has a `detection`
  block, and a run whose monitor was ever late logs `detection not
  bounded: ...`. `health.jsonl` now journals a change of an open issue's
  severity and every issue still open at the end, in its last state; it
  used to hold only an issue's first state, which read as one that never
  refreshed.
- **Added:** a subscriber's `max_publish_age` is judged at run time
  (`publish-age-runtime`, #137). Each take is judged by its sample's
  publish instant minus its `header.stamp`, on the wall clock, against the
  subscriber's bound; the time from publish to take stays `max_latency`'s.
  A take read before its publish waits for it up to 1 s. No stamp, a stamp
  that is not wall-clock time, or a publish never observed is
  `publish-age-unverified`, logged once per subscription, never passed.
  The first 10 violations of a subscription are written one by one, the
  rest summarised, as for outages.
- **Added:** `measure` costs a timer-triggered path (#105). A run that
  records events from its start (`--record-events`) now records every
  process's timer callbacks too (the interceptor's `JobEnd`, `j` records in
  `events.jsonl`). A timer path's timers are those whose callback published
  one of its outputs on the callback's thread, and every callback of them is
  a sample: cost is CPU time, response is elapsed time. A timer path still
  unmeasured says why: no timer callbacks were recorded, or none published
  its outputs.
- **Added:** E2E protection stated in the contract (rlm v0.3.63, nano-ros
  #7325). `topics.<t>.e2e: { data_id }` protects a topic, a subscriber's
  `e2e: required` requires it, and the target's platform file states the
  carrier, `realization.topics.<t>.e2e.carrier: companion`. `launch` and
  `up` add every such topic to the E2E library's table, with or without an
  `e2e:` section (merged, Data IDs must agree), and write the table to
  `play_log/<ts>/e2e_topics.yaml`. A `native` carrier, an unstated carrier
  or a missing library refuses the launch before anything is spawned.
  `check` judges `e2e-data-id-duplicate` and `e2e-required-undeclared` over
  the whole launch tree, and `e2e-carrier-unstated`.
- **Changed:** ros-launch-manifest v0.3.63 (from v0.3.62). Also: a timer
  path that writes `reads: []` reads nothing (rlm #46); before, it was a
  default reader of every sampled subscription no path names.
- **Changed:** ros-launch-manifest v0.3.62 (from v0.3.61): rlm's
  guarantees ledger, no grammar change. `just check` now resolves every
  play_launch pointer in it (`scripts/check_guarantees.py`, at the pinned
  tag): a rule or monitor key named in non-test source, a symbol naming one
  definition.
- **Changed:** ros-launch-manifest v0.3.61 (from v0.3.60).
- **Added:** a fault reaction may be an input-triggered path that reads the
  faulty input (rlm v0.3.61, register K42, autoware-contract #123): a
  node that checks a polled queue in another input's callback.
  `reaction-unreachable` accepts it, `reaction-within` and the walk's
  first hop charge its trigger's next release (`read_wait_ms`), and the
  message names the wait.
- **Changed:** `sync-feasibility` judges an exact join by a common source,
  not by a window (rlm v0.3.61, register K43, autoware-contract #124). An
  exact join whose inputs have no common upstream topic, and no common
  timer release (one path publishing both), is reported; one whose input
  reaches a producer outside the tree is not judged.
- **Fixed:** a chain that starts at a guarded topic is that guard's
  reaction, and its first hop is now charged as the hazard walk charges it:
  a timer reaction its tick, a reading one its trigger's next release
  (autoware-contract #33: `system.gate_heartbeat_stop` was judged on the
  heartbeat timer's 100 ms latency alone).
- **Added:** a node key may hold `$(var …)` (rlm v0.3.61, design issue 62,
  autoware-contract #29); the value lookup substitutes it with the scope's
  arguments before resolving the node, and a value under an item the
  scope's conditions drop is recognised by its substituted path, so it is
  not read (Autoware's topic monitors: a 0 Hz error_rate under the
  subscription variant a row does not create).
- **Fixed:** a deviation of a cross-scope finding that names a node by its
  FQN (`sync-feasibility`, `sync-budget`) matches the contract's own key
  (`nodes.<key>.paths.<p>.sync`), in each scope the contract is bound to,
  as for a per-scope finding (autoware-contract #84).
- **Added:** `--contracts` is repeatable (autoware-contract #36): the
  roots are searched in the order given and the first that has a contract
  or platform file supplies it, so a deployment overrides single files of
  a shared set. `ContractSources::overlays` replaces `overlay`;
  `discover_overlay_roots`.
- Fixture `contract_v061`; tests
  `v061_exact_joins_reading_reactions_and_included_twice`,
  `contracts_roots_are_searched_in_order`.
- **Changed:** ros-launch-manifest v0.3.60 (from v0.3.59): an endpoint
  dropped by its `if:` leaves its node's paths' `reads`, `output` and
  `trigger.input`, and a path left with no trigger input goes with it
  (autoware-contract #85: the pose initializer's one initialize path reads
  the GNSS pose and the stop-check twist, each created only with its
  module). Fixture `contract_chain_modes` gains such a path;
  `chains_are_judged_in_their_modes_and_from_a_request` checks it.
- **Changed:** ros-launch-manifest v0.3.59 (from v0.3.58).
- **Added:** `in_mode:` (rlm v0.3.59, autoware-contract #122). An event
  chain judged at a node-internal mode routes over the graph without the
  node paths that run only at another value of a mode it fixes
  (`GlobalDataflowGraph::running_in`), for `chain-latency`,
  `chain-sampling-feasibility`, `jitter-feasibility`, `read-wait-unknown`
  and `path-exclusion`, in the nominal search and the walk alike. Hazard
  reaction routes and the scheduling derivation keep every mode's paths.
- **Added:** an event chain may start at a service request (rlm v0.3.59,
  autoware-contract #121): the chain walk starts at the server's take of the
  request (`from_service`), and `chain-unrouted` counts a served input as
  read. A chain walk now honours a subscriber's `fault_reaction` only at the
  chain's own input (a chain that starts at a guarded topic is its
  reaction); further on, the data goes on through the paths the message
  triggers or the cache it fills, so a request whose route crosses a
  guarded, sampled input (the MRM handler's availability) reaches the paths
  that read it.
- rlm v0.3.59 also substitutes `$(var …)` in topic, service and action keys
  (autoware-contract #83) and drops an endpoint whose `if:`/`unless:` is
  false (#85); both happen in `substitute_manifest` and `filter_manifest`,
  which the loader already calls. Fixture `contract_chain_modes`, tests
  `a_chain_is_judged_in_its_modes_and_may_start_at_a_request`,
  `chains_are_judged_in_their_modes_and_from_a_request`.
- **Added:** E2E protection for stock publishers (`e2e:` in `--config`,
  docs/guide/e2e-protection.md). play_launch puts a new preload library,
  `libplay_launch_e2e.so` (`src/play_launch_e2e`), into every node and
  container; each publisher of a listed topic gets a companion,
  `/si/e2e<topic>` (`std_msgs/msg/UInt8MultiArray`, the original's QoS),
  carrying every message as a frame: Data ID, counter, length, wall-clock
  timestamp and CRC-32/ISO-HDLC in a 19-byte big-endian header, then the
  message's CDR. The format is L4's profile A, as decided 2026-12-20. A
  table that does not parse, or a missing library, refuses the launch.
  Typed, serialized and loaned publishes, C++ and Python nodes and
  composables in every container mode are covered; intra-process delivery
  is not. A test-only build (`--features fault-injection`) corrupts chosen
  frames for a receiver's tests; the shipped library refuses it. Tests:
  `e2e_protection.rs`, which checks every frame with a verifier that shares
  no code with the library.
- **Fixed:** the interceptor skipped a preload listed after it in a Python
  process. rclpy loads rcl with `RTLD_LOCAL`, so the interceptor took every
  original from rcl's own handle; it now takes each symbol from the preload
  chain first (`next_first`). Found by the E2E test.
- **Fixed:** the CARLA mode of Autoware 2.1.0's e2e simulator resolves
  (autoware-contract #135). `<log message="…"/>` (ROS 2's `LogInfo`, XML
  and YAML) is a supported no-op: it starts nothing and has no children, so
  it is no longer a dropped action that fails `check`; its message is
  still performed, so an unresolvable substitution in it fails as under
  `ros2 launch`. A `$(eval …)` that raises `NameError` under the safe
  builtins is evaluated again as `PythonExpression.perform` does, with
  every builtin (`__import__('os').path.basename(...)`), and the widening
  is logged at `warn` (docs/audit/security.md S1). Tests
  `log_is_a_no_op_not_a_dropped_action`, `a_yaml_log_is_a_no_op_too`,
  `eval_reaches_a_builtin_outside_the_safe_set_as_ros2_launch_does`.
- **Changed:** ros-launch-manifest v0.3.58 (from v0.3.57).
- **Added:** `max(…)` and `min(…)` in a contract value (rlm v0.3.58): two
  values or more of one dimension, each a full value, so a subscriber
  reached by two routes states the larger of their bounds,
  `max_publish_age: 'max(190ms + 3 * $(var hop) ms, 225ms + 3 * $(var hop) ms)'`.
  rlm evaluates the call per scope instance as it evaluates `+`: an unknown
  argument makes it unknown, an argument's error is its error. Nothing in
  play_launch matches the expression's shape except `derivation_text`,
  which records a call as written. Test
  `publish_age_judges_the_larger_of_two_routes`.
- **Changed:** `pip install play_launch` installs a small front end
  (`py3-none-any`, about 70 KB) instead of six wheels carrying every
  distribution's binaries (~250 MB a release on PyPI). The binaries are one
  archive per distribution and CPU on the GitHub release; the first command
  downloads the one this host needs (15-35 MB), checks its size and sha256
  against the release's manifest, and installs it in
  `~/.local/share/play_launch/<version>/<distro>-<arch>/`
  (`PLAY_LAUNCH_HOME`). New: `play_launch install [--distro D] [--from
  <archive>]` (ahead of time, or offline from a file),
  `PLAY_LAUNCH_NO_DOWNLOAD=1`. `play_launch --version` downloads nothing.
  A locally built wheel still carries its payload. Modelled on scensim's
  release packages.
- **Added:** nightly builds. Each night the release workflow builds main
  when it moved, smoke-tests every distribution, puts the archives on a
  pre-release `nightly-<stamp>` (kept 14 days) and publishes the front end
  to PyPI as `X.(Y+1).0.devYYYYMMDDHHMM`: `pip install --pre --upgrade
  play_launch`.

## 0.45.0 - 2026-12-19

- **Fixed:** a subscriber's per-manifest `publish-age-*` finding is dropped
  where the model walk decides it by resolving the contract's node key to
  its FQN (`resolve_node_fqn`), not by joining it to the scope's
  namespace. A node whose `namespace` adds to the scope's (Autoware's
  traffic light decompressor under `camera_namespace`) was reported twice,
  once per judgement. Tests `a_node_outside_its_scope_namespace_is_reported_once`,
  `an_undecided_subscriber_keeps_its_finding`.
- **Changed:** `derived-rate-hierarchy` is an error, as `rate-hierarchy` is.
  A subscriber's `min_rate` above the derived rate is as certain a
  contradiction as a `max_rate` below it (the derived rate is the exact sum
  of the publishers' rates, unknown when any is), and was only a warning
  because it began as a census verdict (phase 70 W3). A `state` subscriber
  is exempt, as in the declared-rate form.
- **Changed:** ros-launch-manifest v0.3.57 (from v0.3.56).
- **Changed:** an external producer's `source_latency` read from a launch
  configuration no launch file sets is no longer `error[var-unset]` (rlm
  v0.3.57, register K38): a deployment without that producer (no camera
  driver) has no number to give. `parse_scope_instance` copies the
  evaluation onto the contract with `Resolution::annotate`, which records
  the unset configurations on the reference; model_builder lowers them into
  `TopicContract::source_latency_unset`, so the subscriber's
  `max_publish_age` is `publish-age-unbounded` (a warning) naming the
  configuration. A publisher's own `source_latency` keeps the error. Test
  `publish_age_names_an_unset_external_source_latency_configuration`.
- **Changed:** ros-launch-manifest v0.3.56 (from v0.3.55).
- **Added:** an external producer's `source_latency` read from the launch
  tree (rlm v0.3.56, register K38). `topics.<t>.external.source_latency`
  takes the endpoint form's bound syntax; each declaring scope evaluates it
  against the launch tree like any contract value, model_builder lowers the
  first scope's value into `TopicContract::source_latency_ms` and records
  its reads in `sources` under `source_latency_ms`. A reference that no
  scope gives a value (`TopicContract::source_latency_unknown`, and
  `PubContract::source_latency_unknown` for a publisher's) leaves the
  publish age unknown: no `publish-age-*` finding, never read as 0. Test
  `publish_age_reads_an_external_source_latency_from_the_launch_tree`.
- **Changed:** ros-launch-manifest v0.3.55 (from v0.3.54).
- **Added:** a subscriber's publish age (rlm v0.3.55, register K38).
  `sub.<e>.max_publish_age`, `pub.<e>.source_latency` and
  `topics.<t>.external.source_latency` reach the SystemModel, and
  `check` judges every `max_publish_age` on the resolved tree with rlm's
  `derive::publish_ages`: `publish-age-exceeds` and
  `publish-age-unbounded` (warnings) as cross-scope findings, so a
  subscriber whose publisher a remap binds in another contract is judged.
  Where the tree decides a subscriber, rlm's per-manifest finding for it is
  dropped. rlm's per-manifest `source-latency-forwarder`,
  `outages-unverified`, `outages-unproven` and `outage-aperiodic` reach
  the output as every rlm rule does. `sub.<e>.outages` reaches the model
  (`outages: { max, in_ms }`).
- **Added:** the run-time monitors of rlm v0.3.55. `outages-runtime`
  counts outage episodes per subscription: an episode starts where a gap
  between on-time takes passes the topic's nominal gap (rlm's
  `outage_nominal_gap_ms` over the producing timers of the whole tree),
  once per gap, and more than `max` starting in a half-open window of `in`
  is a violation; without a stated jitter or `max_latency` it is
  `outages-unverified`, logged once. rlm's `k39-*` traces run through the
  engine in `rlm_trace_conformance` (they were skipped). At an origin,
  `source-latency-runtime` times each publish against its `header.stamp`
  on the wall clock; a message with no stamp, or a stamp more than an hour
  from the wall clock (`use_sim_time`), is `source-latency-unverified`,
  logged once. An external topic's `source_latency` has no run-time
  monitor yet (#0131).
- **Changed:** ros-launch-manifest v0.3.54 (from v0.3.53).
- **Added:** an event chain's `route: earliest` (rlm v0.3.54,
  autoware-contract #119). `chain-latency`, `chain-sampling-feasibility`,
  `jitter-feasibility` and `path-exclusion` judge the route the chain's
  `route:` selects: the latest (the default, unchanged) or the earliest,
  the first output that reflects the input (`min` where routes are
  alternatives and over the ends, `max` still at a `sync:` path). Beside an
  earliest chain, `chain-latest-route` (info) names the latest route and
  its total when it is longer, so a slower full propagation stays visible.
  A chain only the reaction walk routes is judged on that walk's (latest)
  route, and `chain-latest-route` says so. The SystemModel carries
  `route`, so the shared scheduling derivation ranks the earliest route's
  paths, and the run-time `max-latency-runtime` and `max-jitter-runtime`
  judge only the first output carrying an input's stamp.
- **Changed:** ros-launch-manifest v0.3.53 (from v0.3.52).
  `links.<l>.max_transport` may read the launch tree
  (`$(var hop_same_host) ms`, `$(param …)`, `$(let …)`) like every other
  duration; it was refused as "required" on the parser's first pass. The
  value is evaluated per scope instance like the rest; until then the link
  has no number.
- **Fixed:** a `let:` entry is evaluated lazily. One the launch tree cannot
  answer (`param-node-unknown`, `param-unset`, ...) is an error only when
  a value declared in this launch configuration reads it, directly or
  through another entry, so an entry read only by an event chain whose
  `if:` is false (a LiDAR driver's parameter in a tree that launches no
  sensing) is no longer an error. A value under a dropped event chain or
  node path is not evaluated either (#0118 covered nodes, topics, services
  and actions only).
- **Fixed:** a `deviations[]` entry whose `at` lies under an item an
  `if:`/`unless:` drops in every scope of its contract is not
  `deviation-stale`: the finding cannot occur where the item is not
  declared. It is judged in the configurations that declare the item.

- **Fixed (#0115):** the reaction walk (`fault-reaction-time`,
  `degradation-level-time`, criticality's `reacts`) leaves a path that
  declares a `safe_state` through its `emits` only, not through its status
  outputs. Autoware 2.1.0's emergency stop was charged a 727 ms route
  round the status topics, ending in the gate's command watchdog and its
  settle; it is now the operator's 180 ms route and the operator's settle.
- **Fixed (#0116):** an event chain's critical path starts at a path that
  publishes, is triggered by, or (a sampled input) samples on its timer an
  input topic, and ends at a path that publishes an output topic. Its ends
  were nodes, so vehicle_cmd_gate's 10 Hz status timer was the 200 ms
  "route" of the odometry-to-command chain.
- **Fixed (#0117):** a client's `on_timeout: { enters }` (and
  `on_rejected`) may name a mode of an enclosing scope, where the hazard
  that walks the failure branch declares it.
- **Fixed (#0118):** a `$(param)`/`$(var)` under a node, topic, service or
  action the contract's own `if:`/`unless:` drops is not evaluated, so it
  is no longer `param-node-unknown` against a launch tree that rightly
  lacks the node.
- **Fixed (#0119):** `services.<s>: { type, external: server }` (and an
  action's) is kept when the merge filters conditions; rlm's cleanup
  dropped an entry with no endpoints before `collect_externals` read it,
  so every client of an external server was `dangling-entity` (error).
  Since ros-launch-manifest v0.3.45 rlm keeps them itself, and the
  play_launch wrapper is gone.
- **Changed:** ros-launch-manifest v0.3.45 (from v0.3.43). A watchdog's
  timer path is a fault reaction (rlm K34, design issue 60):
  `reaction-unreachable` only for a path that is neither triggered by the
  subscription nor a timer; `reaction-within` compares `within` with the
  hop `consequence::reaction_hop_ms` gives (`max_latency`, plus one period
  and the timer's jitter for a timer reaction); the reaction walk charges
  that period at the guard; `reaction-within-runtime` keeps `within`
  from the violation, which covers the tick by definition. A chain's route
  ends agree with rlm's `derive`: where no declared path accounts for an
  end, every path of the node may be it (and the node's fallback vertex is
  an end). The `contract_modes_bad` plan changes with it: `safety.stop`
  ends at `brake`, which publishes `/safety/brake_cmd`, no longer at
  `slow_stop`, which publishes only status.
- **Fixed (#0122):** the root scope's args include the defaults of the
  `<arg>`s the root launch file declares, as an included scope's do. A
  contract beside the root launch file that declares such an arg was
  refused `manifest-args` ("has no default and was not provided").
- **Changed:** ros-launch-manifest v0.3.46 (from v0.3.45). A safe state's
  settle may read its duration from the launch tree (`settle: { duration:
  $(let odd_speed) / $(let gate_decel), response: 100ms }`, or the bare
  `settle: <reference>`): rlm refused it as missing; it is evaluated per
  scope instance with every other read value, charged in the reaction walk
  as a written settle, and listed by `check --explain` under the values
  read from the launch tree (fixture `contract_settle_read`). An
  extension's worst-case proof can no longer hang `check`: rlm proves each
  claim in a child process it kills when a Z3 query overruns its timeout
  (5000 ms), and the claim is `worst-case-unknown` (a warning).

## 0.44.0 - 2026-12-06

- **Removed (phase 107, release R+1):** ros-launch-manifest v0.3.36. The
  phase 107 old spellings, deprecated in 0.43.0, are refused: each is a
  parse error naming its replacement, and `play_launch migrate --write`
  still rewrites every one of them. That covers `acknowledged:`,
  `on_violation:`, `state: true`, a hazard's `detection`, `not_sharing`,
  the old `drop:`/`miss:` shapes, a top-level `min_interarrival`, a
  timer's `param:`/`period_param:`, a mode's `min_dwell`/`exit`/`advance`/
  `requires_lost`, and every realization key written in a contract
  (`fault_reaction.mechanism`, `supervise.mechanism`/`early`/`resume`,
  `miss.action`, an input's `budget`/`budget_period`), which the platform
  file's `realization:` states instead. An old rule id in `deviations:` is
  `error[deviation-renamed]`, and an extension resolved only from the
  checker's own bundle is `error[bundled-extension-refused]` (ship
  `vehicle.braking.rlx` in `rlm/` beside the contract).
- **Removed:** the `timer-param` rule. It judged the refused `param:`
  binding only; a timer that reads its parameter
  (`rate: $(param p) Hz`) takes the launch value and cannot disagree.
- **Changed:** `play_launch migrate --help` names the phase 107 rewrites
  and says that a realization key moves to the platform file by hand.

## 0.43.0 - 2026-12-06

- **Changed (phase 107, release R):** ros-launch-manifest v0.3.34. The
  contract takes the standards' words and keeps only what the system must
  do; every old spelling still reads, with a `deprecated-spelling` warning
  naming the new one, and `play_launch migrate --write` rewrites it.
  `on_violation:` is `fault_reaction:`, `acknowledged:` is `deviations:`
  (MISRA Compliance:2020), a hazard's `detection` is `fdti`, a subscriber's
  `state: true` is `sampled: true`, `drop:` and `miss:` are both
  `{ max, in, max_consecutive }`, `independence[].not_sharing` is
  `coupling_factors`, an endpoint's `min_interarrival` sits in its
  `arrival_curve:`, a mode's `min_dwell:` is `dwell: { min, max }`, its
  `exit:`/`advance:` are `transitions: [{ to, guard: { holds } }]` and
  `requires_lost: [c]` is `requires: [{ lost: c }]`, and a timer reads its
  parameter as `rate: $(param p) Hz` or `period: $(param p) s`.
- **Changed:** how a target realizes a contract is its platform file's
  `realization:` (`fault_reaction.mechanism`, `supervise.mechanism`,
  `early`, `resume`, and `miss.action` as `deadline_policy`). The platform
  file's value wins over a contract's; a supervision whose mechanism
  neither states is `error[realization-unstated]`, and entries that are
  overridden, unusable or unmatched are reported. `migrate` prints the
  platform-file entry to write for each moved key.
- **Changed:** rule ids `ack-error`, `ack-stale` and `ack-renamed` are
  `deviation-error`, `deviation-stale` and `deviation-renamed`;
  `mode-exit-target` is `transition-target`, and `mode-exit-unwired` and
  `mode-advance-unwired` are `transition-unwired` (an old id in
  `deviations:` still matches this release). `check` prints a deviated
  finding as `deviation[<rule>]` in a `Deviations` section and counts it as
  `N deviated`; in `--format json` the group is `<deviations>` and the
  fields are `deviated` and `deviated_by` (were `acknowledged` and
  `acknowledged_by`); the model's `meta.diagnostics` line reads
  `[<rule>] deviated:`.
- **Deprecated:** resolving `vehicle.braking` from the checker's bundle
  (`warning[deprecated-bundled-extension]`); ship `vehicle.braking.rlx` in
  an `rlm/` directory beside the contract. A subscriber's or server's
  `budget`/`budget_period`: one input's reservation is the platform
  file's `realization.nodes.<node>.reservations.{sub,srv}.<endpoint>:
  { budget, period }` (ros-launch-manifest v0.3.35), which wins over the
  contract's; `overrides.<node>.budget` stays the whole node's. rlm's core grammar carries no integrity
  scale any more; ISO 26262's levels are read from its `iso26262`
  reference profile.

- **Fixed (#0114):** the capped RT and I/O helpers start under
  `RMW_IMPLEMENTATION=rmw_zenoh_cpp`. A capped binary ignores
  `LD_LIBRARY_PATH`, and librcl's load-time RMW check exited the helper when
  it could not load `libzenohc.so`, so `--sched` applied nothing. The helpers
  now run without `RMW_IMPLEMENTATION`/`RCL_ASSERT_RMW_ID_MATCHES`.
- **Fixed (#0112):** a process's output reaches the screen as `ros2 launch`
  routes it, as well as its `out`/`err` files: stderr by default (`log`),
  stdout and stderr for `output="screen"`, `both` and `full`, nothing for
  `own_log`, and `OVERRIDE_LAUNCH_PROCESS_OUTPUT` over every process. Each
  line reads `[<name>-<N>] <line>` on play_launch's stdout, as stock's do,
  and a respawn keeps its name. A container's line covers its composables.
  `output` rides on the model (ros-launch-manifest v0.3.30,
  `NodeInstance::output`), so `up` routes it too; both parsers fill it
  (pyexec C ABI 17, Python dump format 5). A console that does not keep up
  loses lines from the screen, never from the files, and never stalls a
  process.

- **Fixed (#0113):** `getcap` is found in `/usr/sbin` and `/sbin` when it is
  not on `PATH`. Started from a systemd user unit (or `env -i`), play_launch
  read a helper `play_launch setcap` had granted `cap_sys_nice` as
  unprivileged, so `--sched` applied no RT scheduling, and `verify` said
  `libcap2-bin` was not installed.

## 0.42.0 - 2026-11-26

- **New (phase 106 W1-W2): run part of a launch tree.** The usual launch
  command takes `--only <selector>` and `--exclude <selector>` (each
  repeatable) and `--no-deps`; `--start none` starts nothing. The whole tree
  is still resolved, so a kept node gets exactly the namespace, arguments
  and parameters the full launch gives it, and the rest are registered as
  Excluded: shown, startable later, never respawned, and counted by neither
  startup completion nor Health. A selector names a node (`/sensing/**`), a
  launch file (`sensing.launch.xml`, or `<pkg>/<file>`), or `pkg:`,
  `exec:`, `plugin:`, `container:` with a glob; a file included more than
  once must say which inclusion (`[<arg>=<value>]`, `[under=<pkg>/<file>]`,
  `[*]`), and the error lists the choices. A kept composable keeps its
  container. The startup log names the inputs the kept nodes lose and warns
  about a lifecycle manager, `/clock` or TF cut away; `run_info.json`
  records the selection. `resolve … --only … --explain` prints the marked
  tree without running anything.
- **New (phase 106 W4): on/off switches on the web UI's Launch page.** Each
  include and node gets a switch; switching edits a pending set, and the
  page shows what Apply would start and stop, the containers kept for
  their composables, the inputs cut and the warnings before anything
  happens. **Apply live** changes only what changed; **Apply fresh**
  restarts every kept member, so state left in kept nodes cannot hide a
  fault. **Copy command** gives the launch command with `--only`/`--exclude`
  for what is on. **Reload** re-reads the launch files and marks the nodes
  whose resolution changed; the next Apply restarts them with it. Each step
  is recorded in `selection.jsonl` in the run's log directory. A topic whose
  publishers are all switched off is not judged silent by runtime
  enforcement. Excluded members read "excluded" on the Health page's
  startup timeline and are not probed for parameters.
- **New (phase 106 W5): `play_launch export`.** Writes part of a launch
  tree as a launch file: `--form include` (the default) keeps an
  `<include>` of the original file wherever a whole include is selected, so
  it follows later edits inside it; `--form self-contained` writes every
  node flat with its parameter files, a snapshot; `--form command` writes
  one node's command line. Takes what `launch` takes plus `-o <dir>`; also
  `--model` for a recorded run's model, and `--again <file>` to regenerate
  from the command in the file's header. The written file is resolved again
  and checked against the selection; an include whose nodes come out
  different is written one level down. The Launch page's **Export…** writes
  into the run's log directory and offers a zip.
- **Phase 106 follow-ups.** `export --form include` writes the global
  parameters, remaps and environment in effect at each kept include in
  front of it, so an include that reads them (Autoware's map component and
  its vehicle parameters) stays an `<include>` instead of being opened.
  `export --form command` takes one composable node: a script that starts
  its container when the selection keeps it and loads the node with
  `ros2 component load`. Each `selection.jsonl` line carries `before`, the
  CPU and memory of what was running just before the step, and the run
  ends with an `end` line. The node panel's Info tab has **Restart with
  prefix** (`POST /api/nodes/:id/restart-with`), the web UI's `--prefix`.
  A node, container or composable a Reload finds joins the run switched
  off and appears in the Launch tree; the ones the current selection covers
  are marked pending on, and Apply starts them without restarting the
  launch.
- **New (phase 106 W3): bounded runs and a per-run launch prefix.**
  `--run-for <duration>` ends a launch after a time; `--fail-on
  health:<kind>[:<glob>]`, `--fail-on contract` and `--fail-on exit:<glob>`
  make it a test that exits with code 4 when a condition held, with the
  verdict in `run_info.json`; `--fail-fast` ends it at the first one.
  `--prefix '<selector>=<command>'` runs the matched nodes under a command
  (`xterm -e gdb -ex run --args`, `valgrind`) without editing the launch
  file; a composable's prefix goes on its container.
- **Security (#0111, phase 105 W1):** the web UI accepts a change (start,
  stop, restart, load, unload, the bulk actions) only from its own page.
  Any web page open in the same browser could send those requests before,
  since a body-less `POST` needs no CORS permission. A request whose `Host`
  is not this server (DNS rebinding) is refused when the UI is bound to a
  specific address. New `--web-token` (or `$PLAY_LAUNCH_WEB_TOKEN`)
  requires a token on every request; open the UI once with `?token=` and
  the browser keeps it in a cookie. A server bound to `0.0.0.0` or `[::]`
  without one warns that any host can control the launch. `[::]:PORT` is
  now accepted by `--web-addr`.
- **Fixed (#0111, phase 105 W2):** the web UI header's diagnostics badges
  never showed: they counted levels spelled `OK`/`WARNING`/... while the
  server sends `Ok`/`Warning`/.... The stderr log stream no longer stays
  open while another tab of the node panel is shown.
- **Fixed (#0111, phase 105 W3):** the web UI header stays current. Its
  node, container and composable counts were fetched once per connection,
  so they froze while nodes stopped or crashed; its diagnostics badges were
  known only after visiting the Diagnostics page. The counts, the issue
  and diagnostics badges, the event-recording state and the system metrics
  now arrive on the one global stream, sent when they change; the header
  polls nothing, and a tab holds one global connection instead of two.
- **Changed (#0111, phase 105 W4):** the web UI stops polling and
  streaming while its tab is hidden, and fetches at once when shown again.
  Node activity and the cards' stderr previews arrive on the global stream
  (the node list polled every 3 s under the activity sort, from a hidden
  list too). The diagnostics stream sends its table only when it changed,
  where it re-sent it every second.
- **Changed (#0111, phase 105 W5):** the web UI keeps its page and the
  selected node in the URL (`#/nodes/<member>`), so a reload stays and a
  link opens it; every clickable row, header and badge works from the
  keyboard, with a visible focus outline, and the panel divider moves with
  the arrow keys; a failed action shows a message instead of a blocking
  dialog, and a failed Start all or Stop all is reported at all. The theme
  no longer flashes on load. Launch-tree borders and hover states draw
  (their colours were never defined). On a phone the header stays one row
  and the node panel's close button is no longer hidden under it.
- **Changed (#0111, phase 105 W6):** the web UI keeps up with a node
  logging hundreds of lines a second: the log tab takes the lines of one
  frame in one update and skips laying out the lines off screen, and keeps
  a crashed process's last lines instead of clearing them. Member state
  changes are applied once per frame. The graph is laid out in a Web
  Worker, so a large graph no longer freezes the page.
- **Development (phase 105 W2):** ESLint now covers every web UI file and
  fails on any finding; `just check` fails when the TypeScript bindings
  differ from the Rust types; the health, entities, chains, startup, graph
  and diagnostics payloads are typed.

## 0.41.4 - 2026-11-23

- **Fixed (#0109):** a `.launch.py` node's `ParameterFile(…,
  allow_substs=True)` has its `$(…)` performed, as under `ros2 launch`.
  0.41.3 read it as written, and Nav2's `use_composition:=False` bringup
  died in controller_server on a params file holding `$(var …)`.
- **Fixed (#0110):** a node gets every remap rule, in launch_ros's order. A
  rule repeating an earlier rule's `from` was dropped, so a group's
  `<set_remap from="/tf" to="/tf"/>` lost to the node's own `/tf:=tf`.

## 0.41.3 - 2026-11-23

- **Fixed (#0108):** a `.launch.py` that brings its `LifecycleNode` up with
  `ChangeState` events, as slam_toolbox's launch files do on Jazzy (Nav2's
  `slam:=True`), parses, and play_launch drives the node to the state the
  launch asked for: active after a configure and an activate, inactive
  after a configure alone.
- **Fixed (#0106):** a `<param from=…>` file is read as written unless it
  sets `allow_substs="true"`, as `ros2 launch` reads it. A file holding a
  `$(var …)` for some other include to fill no longer fails the launch with
  `Undefined variable`; the node gets the text, as under stock.
- **Fixed (#0104):** a container started as a plain `Node` running one of
  `rclcpp_components`' container executables is a container. Nav2's
  composed bringup on Humble starts `nav2_container` that way, and every
  server stayed blocked on `ContainerNotFound`.
- **Fixed (#0105):** a composable node gets only its own sections of a
  parameter file, found as launch_ros finds them: section keys without a
  leading `/` and sections nested under a namespace count. Nav2's
  `nav2_params.yaml` reached every server whole, so map_server had no
  `yaml_filename` and bringup aborted.

## 0.41.2 - 2026-11-21

- **Fixed (#0103):** a composable whose LoadNode reply is lost no longer
  waits forever when its container then stops answering. The reply was
  handed to the ComponentEvent path, and with no event and no ListNodes
  answer the load stayed pending for good, with no `LOAD_FAILED` and no
  `STARTUP_SUMMARY`. It now fails as `container-busy` once
  `composable_node_loading.load_total_budget_secs` (600 s) is spent, as a
  load on a stock container already did. No resend: LoadNode is not
  idempotent.
- **Fixed (#0102):** a composable node's parameter file is read whatever
  its name. Nav2's `RewrittenYaml` performs to a temporary file with no
  `.yaml` extension, which reached every server as a literal
  `__param_file` parameter, so Nav2 ran on built-in defaults and its
  lifecycle manager aborted bringup.

## 0.41.1 - 2026-11-20

- **Fixed (#0101):** Nav2 with `use_composition:=True` comes up. A
  `target_container` given as a tuple of substitutions, as nav2_bringup's
  `navigation_launch.py` writes `(namespace, '/', container_name)`, is
  performed and joined; it used to become the tuple's text, and every
  composable stayed `Blocked(ContainerNotFound)`.
- **Fixed (#0101):** `OnProcessStart(on_start=<function>)` runs: the
  function is called with the start event and the launch context, and the
  actions it returns are part of the launch. The default parser dropped it
  without a warning, and `--parser python` dropped both the function and
  the list form.
- **Changed (#0101):** a container's composables load one at a time, in
  the order the launch file lists them, as `ros2 launch` loads them. They
  used to be sent together in no fixed order, so a component that waits
  for one listed before it (Nav2's lifecycle manager) could be constructed
  first and block a single-threaded container for good. Containers still
  load in parallel with each other.

## 0.41.0 - 2026-11-19

- **Fixed (#0099):** the default parser performs a substitution that a
  launch extension defines, such as ceilbot's `$(robot-value ...)` or any
  other registered with `@expose_substitution` under the
  `launch.frontend.launch_extension` entry points. It used to refuse the
  launch with `Unknown substitution type`, and only `--parser python`
  resolved it. The extension's own class performs it, loaded as `ros2
  launch` loads it, in the launch's context. A name that no extension
  exposes is still refused, now with the extensions that could not be
  imported named. The Python half's C ABI is version 15, so a
  `libplay_launch_parser_pyexec.so` from an older release does not load.

- **Fixed (#0100):** with the default parser, a launch file's own
  `OpaqueFunction` can wait for a service through
  `launch_ros.ros_adapters.get_ros_node(context)`, read
  `context.is_shutdown`, and call `ParameterFile.evaluate(context)`. These
  failed with `ModuleNotFoundError` or `AttributeError`. While a launch is
  resolved nothing runs, so a service is found and a request answered at
  once, and the wait returns. `evaluate` writes the parameter file with its
  substitutions performed, as `launch_ros` does.

## 0.40.0 - 2026-11-18

- **Changed (#0098):** `diagnostics.csv` records one row when a diagnostic
  first appears and each time its level changes, without key/value rows.
  It used to record every status every 100 ms with a row per key/value:
  88-97% of an Autoware run's log, about 0.5 GB an hour, and nobody who
  reported their use ever opened it. `diagnostics.record: all` restores
  the old record and `off` writes no file. The web UI and the Health page
  are unchanged, since they read diagnostics from memory.

- **Added (#0098):** `play_launch log list` shows each run under the log
  directory with its size by kind of file. `play_launch log prune` removes
  runs selected by `--before` (a date or an age such as `7d`), `--keep N` or
  `--max-total-mb`. With `--class` it removes only some kinds of file
  (`diagnostics`, `metrics`, `events`, `interception`, `node-logs`,
  `launcher-log`, `params`) and keeps the runs. Nothing is removed without
  `--yes`, and a run that a play_launch process is still writing is skipped.
  When the log directory holds more than 5 GB, each run says so at startup
  and names the command (`play_log.remind_mb`, 0 turns it off).
  `play_log.keep_runs` and `play_log.max_total_mb` prune at the start of
  each run. Both are unset by default, so nothing is removed automatically
  unless you set one.

- **Added (`check --against`, #0097, GitHub #25):** how close a recorded
  run came to each subscriber's silence bound. For every subscriber that
  states a QoS `deadline`, a QoS `lease_duration` or a `max_age`, the
  report gives the largest gap between messages, the 99.9th percentile
  gap, and the margin left under each bound. `silence-margin` warns when
  less than `--silence-margin` percent (default 20) is left.
  `silence-exceeded` warns when a gap is past its bound. `max_age` is
  judged on each message's age from its publish. The run must be recorded
  with `--record-events`.

- **Fixed (`check --deny`):** `--deny` ran before the findings from a
  recorded run (`--against`), from recovery and from the platform plan
  were added, so it could not make any of them an error. It now runs after
  every finding.

- **Fixed (parser, #0096):** an untyped parameter value produced by a
  substitution, such as `$(command 'xacro ...')`, that YAML cannot read is
  an error, `Failed to convert '...' using yaml rules`, as in `ros2 launch`.
  The default parser kept it as a string and started what `ros2 launch`
  refuses. Literal text in the launch file, a plain Python string, and any
  value with `type="str"` are still kept as strings.

## 0.39.0 - 2026-11-18

- **Fixed (parser, #0095):** Autoware 2.1.0's `<autoware_node>` launch
  action is supported by the default parser, in XML, YAML and a
  `.launch.py` that imports `AutowareNode`. It was skipped with
  `WARN Unsupported action type: autoware_node`, so its nodes were missing
  from the model (three in the golf cart's perception launch). As upstream:
  with `target` it is a component loaded into that container, its class from
  the `autoware_node_plugins` ament resource; without, a process; and a node
  built with Agnocast runs on it as a process when `use_agnocast` or
  `ENABLE_AGNOCAST=1` enables it and `mode` is not `rclcpp`.

- **Changed (parser):** a launch file tag that is no ROS 2 launch action is
  an error, `Unrecognized entity of the type: <tag>`, as in `ros2 launch`.
  It was dropped with a warning, with everything it would have started. A
  launch extension's action other than `<autoware_node>` therefore needs
  `--parser python`. A ROS 2 action the parser does not implement, such as
  `<log>`, is still dropped with a warning, and `check` still refuses it.

## 0.38.0 - 2026-11-17

- **Fixed (parser):** a missing parameter file under `allow_substs="true"`
  is reported as `Parameter file not found: <path> (node '<name>')`, without
  the `--parser python` hint, as #0088 does for includes. It read `IO error:
  IO error: Failed to load and resolve parameter file ...`. Reported by the
  golf cart after 0.37.0.

- **Fixed (#0082):** under `--container-mode observable` (the default), a
  `component_container_isolated` keeps stock's executor model: each
  component has an executor and a thread of its own, multi-threaded with
  `--use_multi_threaded_executor`. All of a container's components used to
  share one thread, which on the golf cart made an H.264 encoder beside a
  ZED X emit frames twice.

- **Fixed (#0091):** `--parser python` uses the Python package installed
  with the binary. An older `play_launch` package elsewhere on the path,
  such as one `pip install --user` left in `~/.local`, used to be imported
  instead whenever its record format matched, and its fixes were missing
  (here #0081's `OnProcessExit` shutdown handler).

- **Fixed (parser, #0093):** warnings the default parser raises for a
  `.launch.py` are printed (they were dropped), so a `.launch.py` reports
  what the same mistake in XML reports. The parser's Python half speaks C
  ABI 13.

- **Fixed (parser, #0092):** under the default parser, a `.launch.py` reads
  in `os.environ` what the launch's environment actions set, as under `ros2
  launch`: a `SetEnvironmentVariable` before an `OpaqueFunction`, an
  including XML file's `<set_env>`, scoped by `GroupAction`. A launch file's
  own `os.environ[...] = ...` reaches the processes started after it. Also
  fixed: when several `OpaqueFunction`s returned a fresh action each, all but
  the first could be dropped (logged as `Unsupported action type: timer`).

- **Fixed (#0084):** a launch is shut down as `ros2 launch` shuts it down.
  Each process gets SIGINT (it got SIGTERM), then SIGTERM once its action's
  `sigterm_timeout` has passed and SIGKILL after its `sigkill_timeout`, 5 s
  and 5 s when it declares none (it got a fixed 2 s, SIGTERM, 5 s, SIGKILL).
  The timeouts are the action's own (`ExecuteProcess(sigterm_timeout=...)`,
  Jazzy's XML and YAML attributes), else the `sigterm_timeout` /
  `sigkill_timeout` launch configuration, and they ride on the model, so
  `up` honours them too. play_launch still leaves the ROS graph first and
  signals the processes one at a time. A process left behind by one that
  has ended is stopped with SIGTERM, then SIGKILL, once every launched
  process is gone. The console says which signal it received.

- **Fixed (#0090):** an `on_exit` that is a function of the exit event, in
  an `OnProcessExit` handler or on the process itself, is honoured. The
  function is evaluated when the launch file is parsed, once for every exit
  code, and the launch ends on the codes it returns a shutdown for; the
  process does not respawn from that exit. A function that raises, or keeps
  state, cannot be evaluated this way and is reported with a warning. Both
  parsers; pyexec C ABI 14, Python dump format 4; rlm v0.3.29
  (`NodeInstance::{sigterm_timeout, sigkill_timeout,
  shutdown_on_exit_codes}`).

## 0.37.0 - 2026-11-17

- **Fixed (parser, #0088):** a missing include is reported as
  `Included launch file not found: <path> (included from <file>)`, for XML,
  YAML and Python targets, instead of a bare `IO error: No such file or
  directory`. The hint to re-run with `--parser python` is left out when the
  launch tree names a file that does not exist, since that parser fails on
  it too.

- **Fixed (parser, #0089):** a missing parameter file is judged as `ros2
  launch` judges it. A composable node's is an error naming the file and the
  node (`LoadComposableNodes` opens it; the default parser used to warn and
  resolve on). A plain node's is a warning and the node starts without it
  (the default parser used to fail), unless `allow_substs="true"`, where
  launch opens the file and fails.

- **Fixed (parser, #0086):** a `.launch.py` that performs a substitution
  itself, as Autoware 2.1.0's agnocast launch files do with
  `context.perform_substitution(EnvironmentVariable("ENABLE_AGNOCAST",
  default_value="0"))`, failed under the default parser with
  `AttributeError: ... has no attribute 'perform'`, so no 2.1.0 launch
  loaded. Every substitution the Python frontend provides now has a
  `perform(context)` with the behaviour `ros2 launch` gives it:
  `EnvironmentVariable` reads the launch environment and raises
  `SubstitutionFailure` when unset without a default, `PathJoinSubstitution`
  joins as `pathlib.Path` does, `ThisLaunchFileDir()` is the file's
  directory, and `FindExecutable`, `FindPackagePrefix`,
  `ExecutableInPackage` and `LaunchLogDir` give real paths instead of a
  placeholder. `SubstitutionFailure`, `AnySubstitution`, `AllSubstitution`,
  `LocalSubstitution` and `FindPackagePrefix` can now be imported.

- **Fixed (#0085, #0087, GitHub #27):** what a process starts in and under
  now matches `ros2 launch`.
  - `<unset_env>` (and Python `UnsetEnvironmentVariable`) removes the
    variable from the process even when it was inherited from the shell
    that started play_launch, such as `DISPLAY` or VirtualGL's `LD_PRELOAD`.
    Inside a scoped group it applies only there. `$(env X)` after the unset
    no longer sees the shell's value.
  - `launch-prefix` on `<node>`, `<node_container>` and `<executable>`
    (Python `prefix=`), or the `launch-prefix` launch configuration, is
    applied. On a container it stays in front of play_launch's own container
    binary, and the node's `cmdline` file shows it.
  - `cwd` (Python `cwd=`) is the process's working directory, so `ros2 bag
    record` writes where the launch file says. A `cwd` that does not exist
    fails the start, as in `ros2 launch`, and the error names the path.
  - The parser no longer warns that `shell`, `cwd` or `launch-prefix` are
    ignored. YAML's `shell: true` is read.
  - `--parser python` no longer leaves a launch file's top-level
    `<set_env>`/`<unset_env>` applied to every process play_launch starts.
  - Saved models carry these fields, so `play_launch up <model.yaml>` applies
    them. A model resolved by an earlier release carries none of them;
    resolve it again.

## 0.36.0 - 2026-11-17

**Breaking (contracts; rlm v0.3.27, phase 104 S3):** every spelling the S3
renames replaced is now refused, each with a parse error that names its
replacement and `play_launch migrate <contract> --write`, which rewrites
all of them. Run `migrate` on a contract written for 0.35 or earlier
before upgrading. The refusals:

| Refused | Write instead |
|---|---|
| `functions:` | `capabilities:` |
| a hazard's `enters:` | `leaves:` |
| a manifest-level `paths:` (and `paths.` in a mode override) | `event_chains:` |
| `min_rate_hz`, `max_rate_hz`, `rate_hz` (a bare number of Hz) | `min_rate`, `max_rate`, `rate`, with a unit (`100Hz`) |
| a contract's `supervision: { tick, switch }` | the same block in the target's platform file |
| `policy:` | `check --deny <rule>` |
| `integrity_levels:` | `use:` of a profile (`iso26262`, `iec61508`, or a local profile file) |
| `max_transport` on an endpoint or a service | a link: `links.<l>.max_transport` and `link: <l>` on the subscriber or client |
| `observes: <node>/<sub>` | `observes: { input: <node>/<sub> }` |
| `early.drop` | `early.decrease` |
| a mode under a client's `reaction:` | `enters:` (`error[reaction-names-mode]`) |

The old rule ids `enters-unknown-mode` and `enters-not-removed` in
`acknowledged:` match nothing (`ack-stale`); `migrate` rewrites them to
`leaves-unknown-mode` and `leaves-not-removed`. The v0.3.24 and v0.3.25
spellings were never published with a deprecation window: this release
removes the S3 old spellings outright, one release after 0.35 shipped the
v0.3.19 to v0.3.22 renames.

- **Added: `check --deny <rule>`** (repeatable): every finding of that rule
  is an error, a mode's re-run of it included, and a denied finding cannot
  be acknowledged. A rule's severity is the project's, not a fact of the
  system, so it is the checker's flag rather than a contract key.
- **Changed (contracts; rlm v0.3.24):** a client names the link its request
  leg crosses (`cli.<e>.link: <l>`), as a subscriber does. `measure`
  proposes a request leg's maximum as the link's `max_transport`.
- **Changed (contracts; rlm v0.3.25):** a supervised settle says what is
  measured. `observes:` is a map, `{ input, reached }`, where `reached` is a
  predicate in `when:`'s grammar (`{ field: twist.twist.linear.x, le: 0.01
  }`) that holds once the safe state is reached; the model carries it, so a
  realizer judges the settle without guessing the field. `early.decrease`
  is the least the observed field decreases by `within`, a quantity in any
  unit; the static check compares a speed with the extension's derived shed
  speed and warns that another quantity is unchecked. Messages say "a
  decrease of 0.1 m/s" and "the settle's response".
- **Changed (model schema 6, rlm v0.3.27):** `contracts.scope_paths` is
  `contracts.event_chains`, and a mode override's table `scope_paths` is
  `event_chains`; a response check no longer carries `drop_mps` (read
  `decrease`). Older models still load: the old names are read, and a
  `drop_mps` alone is read as the decrease. A reader before rlm v0.3.27
  refuses a schema-6 model by its version.
- **Fixed (contracts; rlm v0.3.26, #0083):** a contract's QoS enum values
  are checked. A value outside the ROS 2 set (`transient-local`) refuses the
  contract naming key, value and set; `system_default` is a warning; a
  `$(var <arg>)` must name a contract arg and is evaluated per scope. An
  unknown durability is no longer "compatible" with anything. An args
  failure (a required arg not passed, a value outside `choices:`) is
  `error[manifest-args]` naming file, line and scope, where the contract
  used to be dropped with a log line.
- **Fixed:** a node's `<param from>` file is recorded in the model's
  `meta.inputs`, so a model whose parameter file changed no longer reads as
  current to a consumer that re-resolves only stale models.
- **Changed: `play_launch migrate` repeats its passes until nothing
  changes**, so a rewrite that exposes another (`severity_levels:` to
  `integrity_levels:` to `use:`) finishes in one run.

## 0.35.1 - 2026-11-15

- **Fixed (contracts):** `independence`'s CPU half is judged only on a
  POSIX (or native) plan. A platform file for another target, such as a
  Zephyr image's, carries no Linux placement, and its realizer places the
  threads, so `check --target zephyr` reported every pair as sharing every
  CPU. Those pairs now stay unchecked there.

## 0.35.0 - 2026-11-15

- **Changed (contracts; rlm v0.3.22, phase 104 S3):** a supervised
  budget's `supervision: { tick, switch }` is read from the target's
  platform file (`<stem>.system.<target>.yaml`), resolved before the
  contracts load so the overrun rows use it; `check`, `resolve` and
  `launch`'s model all resolve it. A contract's root `supervision:` is
  deprecated: it reads for one release where no platform file states the
  terms, and `warning[deprecated-spelling]` says whether it was read. The
  four supervised fixtures carry the terms in a `bringup.system.posix.yaml`.
- **Changed (rlm v0.3.22):** a deprecation's schedule counts published
  releases (the rlm tags a play_launch release shipped), not rlm tags, so
  the S3 renames, spread over four tags, are in their first release.
- **Changed (contracts; rlm v0.3.21, phase 104 S3):** a rate is a value
  with its unit: `min_rate: 100Hz`, `max_rate:`, a topic's `rate:`, a
  timer's `trigger.timer.rate:` and an arrival curve's `rate:` (were
  `min_rate_hz: 100` and so on). A bare number is refused, and so is a
  period (`10ms`). The `_hz` keys read for one release as a number of Hz
  with `warning[deprecated-spelling]`; `play_launch migrate` rewrites them,
  numbers gaining `Hz` and `$(param ...) Hz` kept as written. Messages say
  `min_rate (10 Hz)`, diagnostic paths and the `--explain` value table name
  the new keys, and a mode override's resolved field and the model keep
  `*_rate_hz`. 118 fixtures, the examples and the guides are migrated,
  verdicts unchanged.
- **Changed (contracts; rlm v0.3.20, phase 104 S3):** an end-to-end
  requirement is written under `event_chains:` (was a manifest level's
  `paths:`; a node's internal `paths:` keep the word), as AUTOSAR TIMEX and
  the rule ids (`chain-latency`) already call it. A mode's `overrides:`
  names one under `event_chains.`. Diagnostic paths, budget-book keys and
  override targets say `event_chains.<c>...`; `paths:` reads for one release
  with `warning[deprecated-spelling]`, an `acknowledged:` path through it
  still matches, and `play_launch migrate` rewrites both. Fixtures, the
  examples and the guides are migrated (104 files, verdicts unchanged).
- **Changed (contracts; rlm v0.3.19, phase 104 S3):** one key per meaning.
  `functions:` is `capabilities:`; a hazard's `enters:` is `leaves:` (the
  mode its fault takes away, where `supervise.enters` names the level a miss
  enters), and its rules are `leaves-unknown-mode` and `leaves-not-removed`;
  a client's `on_timeout`, `then` and `on_rejected` name a mode with
  `enters:` and an event chain with `reaction:`. Each old spelling reads for
  one release with `warning[deprecated-spelling]`, and `play_launch migrate`
  rewrites it. A client's `enters:` naming no mode is
  `error[call-enters-unknown-mode]`. Diagnostics, `--explain`'s hazard
  sentence ("it leaves mode ...") and `fields.json` use the new words;
  every fixture is migrated, with `contract_s3_spellings` keeping the old
  ones.

## 0.34.0 - 2026-11-14

- **Added (contracts; rlm v0.3.18, milestone M1g, #24):** the
  fallback-sequence keys, in `check`, the run-time observer and `measure`.
  - A dwell range, `min_dwell: { duration: { min, max }, param }`: the
    levels below are charged `max`, `--explain` states both, and
    `dwell-param` accepts a parameter inside the range.
  - `advance: { holds: <function> }` on a dwelling level;
    `error[mode-advance-unwired]` when no node of the level takes the
    function's topic on a path trigger.
  - `requires_lost: [<function>]`: a hazard whose fault removes none of
    them skips the level (`--explain` says why), so a hazard that leaves
    the HPC running is no longer charged a dwell only HPC loss enters. The
    observer selects such a level only while one of them is lost.
    `error[requires-lost-at-mrc]` on the minimal risk condition.
  - `exit.to` a level above the exiting one: `mode-exit-target` accepts the
    re-entry, and the observer leaves the level and re-enters the one above
    when the exit's function holds.
  - `within: <duration>`, a level's own deadline: every level a hazard runs
    has a row; a level without a dwell is judged against the FTTI and its
    `within`, a dwelling level against its `within` only
    (`error[level-within]`; the observer and `measure` time the first
    publish on the level's output plus its settle). A dwelling level's row
    now has a total.
  - A predicate value read from the launch tree or `let:` in `when:` and
    `commands` (`le: $(let v_odd)`), in SI units, listed under "Values read
    from the launch tree". One the launch tree cannot answer is carried
    unjudged and named at observer startup.
- **Changed (`check --explain`, #24):** a WITHIN column when any level
  states one; SLACK is the least over the deadlines a row is judged by (a
  dwelling row's FTTI is shown as `-`, it is not judged against it); and a
  new "Binding rows" section prints, per hazard, the judged row with the
  largest share of its deadline and every level's deadline. Before,
  `--explain` gave only the minimal risk condition's total (still printed
  as `reaction_total`), which is not the binding row when a level above it
  is slower.

- **Removed (contracts; rlm v0.3.17, phase 104 S1):** a `max_transport`
  written on a subscriber is refused (exit 3), naming the link form:
  `links.<l>: { max_transport }` and `sub.<ep>.link: <l>`. It was
  deprecated in 0.33.0. `play_launch migrate <contract> --write` writes the
  link. `info[declared-not-charged]` names the link a subscriber's
  transport comes from.
- **Added (`check`, #22):** `warning[enters-not-removed]`, the rule text of
  rlm#10. A hazard's `enters:` must name a mode its fault takes away: the
  functions the fault removes, a redundant group's `m` counted (a group of
  n members losing k is removed only when `n - k < m`), must include at
  least one the mode `requires`. A 2-of-2 group written `m: 1` used to give
  the same rows as `m: 2`; it is now this warning. The ladder and the
  floor (`fallback-without-mrc`) still read the fault's removals without
  `m`, erring toward "can be taken away".
- **Fixed (`check`, #23):** the reaction walk no longer goes round a cycle
  closed by a state edge or a latched request (a dwelling level's exit
  back up, then the ladder down again). It used to follow the cycle until
  its depth limit and charge every lap's sampling; it now takes each path
  once on a branch and reports the cycle once, `info[reaction-cycle]` at
  the cycle's first path. Routes through such a cycle shrink to at most
  one lap.

## 0.33.1 - 2026-11-14

- **Fixed (`check`, #20):** a degradation level below a dwell is charged
  from the dwell's deadline along a timer path of the dwell's owner when
  one reaches the level's output: the owner's tick (period + release
  jitter) and that path on the first hop, then the route. It used to be
  `error[dwell-expiry]` whenever the node that detected the fault was not
  the owner. The error stands where no timer path of the owner reaches the
  level, and now says so; the warning that the owner's notice is
  undeclared is given only when no timer path of the owner publishes the
  dwell's output and none reaches the level below. Budgets below a dwell change
  where the owner's tick route now carries them.
- **Fixed (`check`, #21):** derived criticality follows a degradation
  level's command past the end of its reaction: every node that carries
  the reaction's output on to a topic the level `commands` takes the
  hazard's integrity (role `commands`), and so does that topic's arbiter,
  its one publisher. A node that feeds the same path from upstream (a QM
  controller beside the fallback) is not downstream of the level and
  inherits nothing. Schedules derived from contracts with `commands:`
  change accordingly.

## 0.33.0 - 2026-11-14

- **Removed (contracts; rlm v0.3.16, phase 104 S1):** a path's
  `tolerance` is refused naming `sync.max_interval`, the same quantity
  under one key. `play_launch migrate` folds it into an existing `sync:`;
  a path without one is reported, since adding `sync:` turns its derived
  output rate from the sum of its inputs into their minimum. `sync-budget`
  reads `sync.timeout` and `sync.max_interval`; `--export-graph` and the
  model no longer carry `tolerance_ms`.
- **Deprecated (contracts; rlm v0.3.16):** a `max_transport` written on a
  subscriber is `warning[deprecated-spelling]` (it was
  `info[transport-inline]`) and is refused at the next rlm release: name a
  link (`links.<l>: { max_transport }`, `sub.<ep>.link: <l>`). `migrate`
  writes the link, from a subscriber's value or a topic's (in one step;
  it used to move a topic's value onto the subscribers).

## 0.32.0 - 2026-11-13

- **Removed (contracts; rlm v0.3.15, phase 104 S1):** five spellings
  deprecated since rlm v0.1.59/v0.1.60 are refused, each naming its
  replacement: `external_topics:` (write `topics.<t>.external`), a topic's
  `max_transport` (state it on the subscriber, or name a `link:`), a path's
  `input:` (write `trigger: { input: [...] }`), `exit: { on }` (write
  `holds:`) and a mode named in a hazard's `reaction:`
  (`error[reaction-names-mode]`; write `enters:`). `links.<l>.monitor`,
  parsed and read by nothing, is refused too. `play_launch migrate
  <contract> --write` rewrites each. A contract using one exits 3.
- **Removed (`--export-graph`):** a topic's `max_transport_ms`; a
  subscriber edge's `max_transport_ms` is its own.
- **Fixed (run time, phase 103 D1):** a predicate naming a message
  constant (`not_equals: MANUAL`) was never judged at run time: the model
  carried the name and not the value, so a value function read as held
  and `safe-state-violated` never fired on such a level. The model now
  carries the value, read from the `.msg` at resolve time, and the observer
  compares the field with it; a constant that could not be resolved is
  reported once at startup.
- **Fixed (`check`, D2):** a predicate value of the wrong kind for its
  field (a bool on a `uint8`, an ordering on a string) is an error; it could
  never be true at run time.
- **Fixed (`check`, D3):** criticality derived from a hazard that enters a
  mode credits the nodes of every level of its fallback sequence (it read
  only a hazard that names an event chain, so the reacting nodes of a
  mode-form hazard derived no integrity). Schedules derived from such
  contracts change accordingly.
- **Changed (D4):** a hazard's `enters: M` is the mode the hazard takes
  away, and its reaction is M's fallback sequence (rlm v0.3.15 states it).
  The run-time observer and `measure` read every level of it, not only the
  last, so a higher level that answers in time is the reaction.
- **Changed (D5):** an omitted `on:` means omission, late, loss, reported
  and overrun (rlm `FaultKind::DEFAULT`), one definition for every
  realizer. `when:` beside an omitted `on:` is no longer
  `when-requires-reported`.
- **Fixed (`check`, D6):** an `independence` entry naming a node absent
  from the model (another host's) passed clean; it is
  `warning[independence-unchecked]`.
- **Fixed (`check`, D7):** a reaction route through an action keeps the
  settle in its fallback total and names the action; an action endpoint
  declared under a node's `srv:`/`cli:` is `error[action-as-service]`.
- **Added (`check`, D8):** `warning[fault-class-unobservable]` when `on:`
  asks for `repetition`/`resequencing` on a topic whose type carries no
  stamp.

## 0.31.0 - 2026-11-10

- **Added (contracts; rlm v0.3.13 and v0.3.14, phase 102): the safety
  model.** New keys: `modes.<m>.commands` (what a degradation level puts
  on the actuator topic), `hazards.<h>.requirement`, `functions.<f>.m` (an
  m-of-n redundant group), a root `independence:`, the map form
  `topics.<t>.external: { side, on_silence }`, and the fault classes
  `repetition`, `resequencing` and `insertion` in `on:`. New static rules:
  `arbiter-bypass`, `commands-unreached`, `commands-field-unknown`,
  `reaction-waits-on-traffic`, `independence-violated`,
  `independence-unchecked`, `interference-shared-process` and
  `recovery-credited` / `-unfit` / `-uncredited` (the last needs
  `check --against <run>`). A contract that uses one of these keys needs
  this release; 0.30 refuses it as an unknown key.
- **Added (runtime):** the observer reads the values of the fields a
  contract's predicates name (`interception/fields.json`, about 50 ns per
  field per publish). A mode is lost by value as well as by silence, and
  the level it falls to must hold what it commands: `safe-state-violated`,
  `final-element-silent`, `safe-state-unjudged`. Run-time
  `arbiter-bypass`, `insertion`, `repetition` and `resequencing`, and
  `hazard-recovered` says whether the guard came back inside the FTTI.
- **Added (`check --explain`):** each hazard is printed as one sentence
  (requirement, what it watches, its bound, the levels it reaches and what
  each commands), and every finding about a hazard ends
  `[requirement <id>]`.
- **Changed (`check`, `resolve`):** `--container-mode` (default
  `observable`) tells the independence rules whether composables share a
  process; `launch` passes the mode it runs.
- **Fixed (`startup_timeline.json`):** it was written once, at startup
  complete, before any first publish was known, so `check --against` could
  never credit a restart from a real run. It is now rewritten while its
  rows change.
- **Fixed (contracts):** a topic declared with only a type was dropped,
  and is now kept and wired from the launch file's remaps.
- **Fixed (both parsers, #0081):** `RegisterEventHandler(OnProcessExit(
  target_action=X, on_exit=[EmitEvent(event=Shutdown())]))` (or
  `on_exit=Shutdown()`) now ends the launch when X exits, as `ros2 launch`
  does; it was ignored and the launch ran on. X is marked required exactly
  as for `X(on_exit=Shutdown())`, whether the handler is registered before
  or after X. An untargeted `OnProcessExit` shutdown is warned about, not
  modelled.

## 0.30.0 - 2026-11-07

- **Visible:** `--export-graph` schema version 3: the phase 98 standard
  names. `scope_paths` is `event_chains`, a hazard's `guards` is
  `monitors`, a mode's `window_ms` is `min_dwell_ms`, a publisher edge's
  `on_demand` is `aperiodic`, and a path's `"spontaneous"` trigger is
  `"aperiodic"`; the shape is otherwise version 2's. A reader that
  required `version == 2` must accept 3.
- **Fixed (`consistency-runtime`, #0079):** a topic the model derives from
  a remap carries `type: ''`; the rule hashed the empty string as the
  declared type and reported every endpoint of such a topic as a
  mismatch (100 errors on Autoware's planning simulator in three
  minutes). An empty type is now undeclared, like an absent one.
- **Fixed (`graph-deviation-runtime`, #0080):** the rule judges only
  endpoints whose node a contract describes (in a contracted launch scope
  or named by a contract entry); an endpoint of a known, undescribed node
  is skipped, an unknown owner is judged as before. Autoware with 4 of 83
  launch scopes contracted: 481 warnings before, 39 after.
- **Changed (cpuset readiness):** on a cgroup v1 + v2 hybrid host both
  early not-ready reasons name the cpuset partition root
  (`cpuset.cpus.partition`) a reservation needs.
- **Tests:** `test-all` builds the `ros-launch-resolve` CLI before the
  suites, and the fixtures find the CLI in any colcon target directory,
  so a clone not named `play_launch` no longer skips the CLI tests and no
  suite runs an older resolver.

## 0.29.0 - 2026-11-05

- **Changed (`check-terms`; rlm v0.3.12, phase 99 T5 at R+2):** `tier` is
  a retired word in user-facing text (write task). TIER IV's `tier4_*`
  packages and the company's name are left out by the pattern, not by
  file; the self-test holds them as a negative control. The `migrate` help
  text of both CLIs and `rt-scheduling.md`'s legacy-schema section say
  task.

## 0.28.0 - 2026-11-05

- **Removed (`resolve --system`; rlm v0.3.11, phase 99 T4 at R+1):** a
  nano-ros `system.toml` that writes `[tiers.<name>]` or `[[component]]
  group_tiers` is refused, naming `[tasks.<name>]` / `group_tasks`, what
  the file wrote under the old key, and `migrate` (which still rewrites
  it). The 0.27 `warning[deprecated-spelling]` is gone.
- **Changed (model schema 5):** `system_model.yaml` writes the task table
  as `execution.tasks`; a model written before (schema 4, `execution.tiers`)
  still loads, through rlm's read-side rewrite. `scripts/compare_models.py`
  reads either.
- **Removed (`run_info.json`):** `sched_unapplied[]` rows carry `task` only;
  the key `tier` written beside it in 0.27 is gone.

## 0.27.0 - 2026-11-05

- **Changed (rlm v0.3.10, phase 99 T1/T2): a scheduling tier is a task.**
  Every message says task: the `--explain` scheduling block (`N task(s)`,
  `  task <name> prio=...`), a node's evidence (`derived((applied): task
  ...)`), the resolve summary, the apply log (`applied task '<name>'`), the
  `--sched-apply strict` refusals and the composable note. The model keeps
  its key `execution.tiers` (schema 4).
- **Deprecated (`resolve --system`):** a nano-ros `system.toml` that writes
  `[tiers.<name>]` or `[[component]] group_tiers` still resolves, with one
  `warning[deprecated-spelling]` per old key naming `[tasks.<name>]` /
  `group_tasks` and `migrate`; the next release refuses them.
- **Added (`migrate`):** a file named `*system.toml` (given, or found by a
  directory walk) gets the `system.toml` rewrites `tiers-tasks` and
  `group-tiers-group-tasks`; `--list` shows them. The summary line counts
  `file(s)`.
- **Changed (`run_info.json`):** `sched_unapplied[]` rows carry `task`; the
  old key `tier` is written beside it for this release only.

## 0.26.0 - 2026-11-05

- **Removed (`check`; rlm v0.3.9, phase 98 N6 at R+1):** the spellings
  0.25.0 read with a warning are refused (exit 3), each naming its new key
  and `migrate` (which still rewrites them): a hazard's `guards:`, a
  subscriber's `ingress:`, a publisher's `on_demand:` and `trigger:
  spontaneous`. A platform file's `mapper:` is refused naming
  `priority_assignment:`. An `acknowledged:` entry naming
  `fault-reaction-budget`, `degradation-level-budget` or `budget-overflow`
  is `error[ack-renamed]` naming the new id.
- **Changed (`check`; phase 98 N5 at R+2):** an `acknowledged:` entry naming
  an old S1-S5 id (`ladder-rung-budget`, `scope-budget`, ...) or a path
  through an S1-S5 key gets no rename message any more; it matches nothing
  and is `ack-stale` like any other. `migrate` still rewrites it.
- **Changed (model schema 4, rlm v0.3.9):** a written model says
  `monitors`, `arrival_curve`, `aperiodic` and trigger `kind: aperiodic`; a
  saved schema-3 model still loads. Readers of the model YAML other than
  rlm must accept the new names (nano-ros follows in its phase 534 W3).
- **Changed (`check --sched`):** the plan line reads `Scheduling (posix,
  priority_assignment=...)`.
- **Removed (chains; phase 98 M6):** `carried_hops`, format 1's name for
  `triggered_hops`, is no longer emitted in `chains.json` or
  `/api/chains/paths`.
- **Changed:** `just check-terms` also refuses the N6 old words in
  user-facing text.

## 0.25.0 - 2026-11-04

- **Changed (`check`; rlm v0.3.7, phase 98 N6 M1/M2/M4/M5):** the standard
  names for four more contract keys. A hazard's `monitors` (was `guards`),
  a subscriber's `arrival_curve` (was `ingress`), a publisher's `aperiodic`
  and `trigger: aperiodic` (were `on_demand` and `trigger: spontaneous`),
  and a platform file's `priority_assignment:` (was `mapper:`). The old
  spellings still work for this release with one `deprecated-spelling`
  warning each; `migrate --write` rewrites the contract keys. The model's
  field names are unchanged.
- **Changed (`check`; rlm v0.3.8, phase 98 N6 M3):** three rule ids name a
  time limit, not a budget: `fault-reaction-time` (was
  `fault-reaction-budget`), `degradation-level-time`
  (`degradation-level-budget`), `latency-bound-overflow`
  (`budget-overflow`). An `acknowledged:` entry naming an old id still
  matches for this release, warned as a deprecated spelling; `migrate`
  rewrites it.
- **Removed (`check`; rlm v0.3.6, phase 98 N4):** the old spellings 0.24.0
  read with a warning are refused, each naming its new key and `migrate`:
  `severity_levels:`, a hazard's `severity:`, a mode's `window:` and a
  profile's `severity_scale:`. An old rule id or path in `acknowledged:`
  is `error[ack-renamed]` naming the new one, not a silent `ack-stale`.
- **Changed (chains; phase 98 M6):** a carried edge is a triggered edge:
  `kind: "triggered"` on a hop, `triggered_hops` on a path, the Chains
  page. `chains.json` and `/api/chains/paths` carry `version: 2`;
  `carried_hops` is still emitted beside `triggered_hops` for this release.
- **Added:** `just check-terms` (a `just check` step) fails on a retired
  word in user-facing text.
- **Fixed (rolling):** the rclrs fix of 0.24.2 (rcl 10.5.3).

## 0.24.2 - 2026-11-04

- Fix: rclrs builds on ROS rolling with rcl 10.5.3, which stopped including
  `rmw/qos_profiles.h` from its public headers; the vendored rclrs wrapper
  includes it itself (ros2_rust 9ba36eb). v0.24.1 was tagged but never
  published (its arm64 rolling wheel failed).

## 0.24.1 - 2026-11-04

- **Fixed (`check`):** an event chain whose route the nominal dataflow
  graph does not walk (it crosses a service call, or a request the server
  latches for its next tick, as the safety island's `island.emergency_stop`
  does) is judged on the reaction walk from its inputs, the route the
  hazard rows charge. Before, only rlm's per-manifest flat sum judged it,
  charging every node and every subscriber hop of the manifest whether or
  not the chain crosses them (the island: 149 + 56 + 36 + 143 = 384 against
  210, a false `chain-latency`; the walked route is 188.33). A chain over
  its budget on that route is `chain-latency` naming the route; a chain
  neither walk reaches keeps the flat sum.
- **Changed (rlm v0.3.5):** no message or doc says a monitor holds a link
  (phase 97 P5 is not adopted): `transport-inline` says `check --against`
  holds the bound; `monitor:` stays in the grammar, parsed and not read.

## 0.24.0 - 2026-11-03

- **Added (`check`, `measure`; rlm v0.3.4, phase 97):** links, a
  transport measured, sourced and checked against runs. A contract names
  a link once (`links.<name>: { max_transport, clock, monitor }`) and a
  subscriber names the link its hop crosses (`sub.<ep>.link`); the link's
  number is charged wherever a written `max_transport` is, so totals do
  not move. New rules: `link-unsourced` (a link with no `source:`),
  `transport-inline` (info: a subscriber's written `max_transport`).
  `--explain` names the link and the number's source on a route's guard
  edge (`link 56.00ms (max_transport into '<sub>', sub-level; link
  'host_serial'; measured)`). `check --against <run>` reads the run's
  `interception/events.jsonl`: `transport-exceeded` (error: a message
  took longer than its link's bound) and `link-unmeasured` (warning: no
  sample, as for a subscriber on another host, whose clock is not
  comparable). `measure` prints a `links:` fragment proposing each link's
  bound as the observed publish -> take max x 1.2, with the run as
  `source.measured.run`. The model carries `SubContract.link` and
  `Contracts.links`.
- **Fixed (`check`; phase 97 P1):** the reaction walk's guard edge reads
  the transport by rlm's one precedence (`edge_transport_ms`) instead of
  an inline copy; no total moves.
- **Changed (`check`; rlm v0.3.3, phase 98):** the standard names. The
  contract keys and rule ids renamed by rlm v0.3.3 (integrity level,
  degradation level, minimal risk condition, dwell, event chain) are read
  and reported under the new names; the old ones still work for this
  release with a `deprecated-spelling` warning. See
  `docs/roadmap/phase-98-standard-names.md`.

## 0.23.0 - 2026-11-02

- **Added (`check`; rlm v0.3.2):** a supervision whose reaction hands its
  output back and resumes it, `supervise: { ..., resume: { after } }`.
  Once the reaction has run, the path that normally publishes its output
  takes it over again; silent for `after`, the reaction resumes it, once.
  Every overrun row whose fallback is this reaction is charged the gap
  once, `after` + the supervision's detection, in its ROUTE column and in
  the arithmetic (`+ resume gap 102.00ms (3 periods of <node>/<path>
  33.33ms + detection 2.00ms (...))`). `after` is `<n> periods` of the
  path whose safe state the reaction's walk ends at, read from its timer,
  or a duration; a periods count on a path with no timer is
  `supervised-fit`. The model is unchanged.

## 0.22.1 - 2026-11-02

- **Fixed (container, rolling):** play_launch_container builds against
  rclcpp on rolling, whose `rclcpp_components/component_manager.hpp` no
  longer includes `rclcpp/rclcpp.hpp`: the clone-VM manager names the
  single-threaded executor's header itself. 0.22.0 was tagged but never
  published (its rolling wheels failed to build); 0.22.1 is 0.22.0 plus
  this fix.

## 0.22.0 - 2026-11-02 (not published)

- **Added (`check`; rlm v0.3.1):** a supervised settle's response check,
  `supervise: { ..., early: { within, drop } }`. At command + `within` +
  the observation the vehicle must have shed at least `drop` or be at
  standstill, else the supervision's reaction starts then instead of at
  the end of the whole settle. Its own overrun row (`<rung> (<settle>.
  supervise.early)`) charges the rung up to the command + `within` + the
  observation + the detection + the reaction's route and settle; the
  settle's row stays. `supervised-early` refuses a `within` inside the
  settle's response or at or past its end, and a `drop` above the speed
  the nominal profile sheds by `within` (the extension's `derive
  settle.speed_lost`, bundled `vehicle.braking` 1.1.0); a written settle
  leaves `drop` unchecked (warning). The model carries it as
  `safe_state.supervise.early: { within_ms, drop_mps }`. Island phase 16
  (the floor's response check).
- **Changed (bundled extension):** `vehicle.braking` 1.1.0 (rlm v0.3.1)
  adds `settle.speed_lost`; its `settle.duration` is unchanged. Its sha256
  changes, so a contract that pins the old one with `--locked` is refused
  until `--update-lock`.
- **Removed (scheduling; rlm v0.3.0):** the legacy `system.toml`
  scheduling schema (`[tiers.*]` with `[[assign]]` rules) and its `.toml`
  bridge (phase 41.6, deprecated since phase 41). **A `.toml` platform file
  is refused** with a message naming the v2 form: `mapper: manual`, which
  now derives nothing, so its `overrides:` are the whole schedule. An
  override places a node in a tier of its own name.
- **Removed (scheduling; rlm v0.3.0):** the duration aliases
  (`budget_us`, `deadline_us`, `period_us`, `spin_period_us`,
  `time_slice_us`, `rr_timeslice_us`) and the bare-number leniency
  (phase 63 W6). **A platform file must write `budget: 8ms`**, not
  `budget_us: 8000`. A model saved by an older play_launch still loads.
- **Added (`resolve`; rlm v0.3.0):** each hazard in the model carries its
  rungs: per rung the route the checker charged (`route_ms`), the node
  that starts it and the topics it ends on (phase 85 D4), the same numbers
  as `check --explain`'s ROUTE column. An image can monitor the route
  instead of one dispatch.

## 0.21.0 - 2026-10-30

- **Fixed (Rust parser, #0078):** `nav2_bringup`'s launch files on Jazzy
  load. `LaunchDescription()` takes no arguments and has `add_action`,
  `add_entity` and `entities`, as in stock `launch` (`initial_entities` any
  iterable, keyword `deprecated_reason`); the mock required an `actions`
  list. A `PythonExpression` performs its parts when it is performed, not
  when it is built: `PythonExpression(['not ', LaunchConfiguration(...)])`
  built before the argument was declared became `not $(var ...)`, which
  `eval` refused, and its condition read the spelled-out text.

- **Fixed (`--parser python`, #0077):** a `<set_env>`
  (`SetEnvironmentVariable`) now reaches the processes in its scope, the
  included files' too, with a process's own `<env>` over it, as in `ros2
  launch` and the Rust parser. The Python dumper recorded only a process's
  own `<env>`, so an SROS2 enclave set around an include never reached its
  nodes. Fixture: `tests/fixtures/simple_test/launch/set_env.launch.xml`
  (`just compare-dumps`).

- **Added (`check`, `resolve`; rlm v0.2.6):** service calls on a reaction
  route (phase 95). A client states how long it waits and what it does then
  (`cli.<e>.timeout`, `on_timeout`, `on_rejected`, `max_transport`), a
  server what licenses a retry and refuses a stale request (`srv.<e>.
  idempotent`, `stale_after`), a service the request leg for every client
  (`services.<s>.max_transport`). The reaction walk charges a call the
  worse of its success branch (the request leg, the server's route, the
  wait for a blocking call's response) and its failure branch (`timeout x
  attempts + backoff x (attempts - 1)` + the route `on_timeout` falls to);
  a supervised rung takes no failure branch. Seven rules judge calls on a
  reaction route: `call-unbounded`, `call-retry-not-idempotent`,
  `call-retry-unbounded` (errors), `call-unbounded-floor`,
  `call-late-effect`, `call-rejected-unhandled`, `call-deadlock`
  (warnings). The facts reach the model (`cli_endpoints`, `srv_endpoints`).
  **A contract whose rung crosses a call with no stated wait, unsupervised,
  now fails `check`** (`error[call-unbounded]`) when a lower rung exists
  for `on_timeout:` to fall to. On a ladder's floor no timeout can bound
  the call, so the same finding is `warning[call-unbounded-floor]`, which
  `--strict` leaves a warning so a contract can acknowledge it: the safety
  island's emergency floor (`mrm_handler.cli.emergency_stop_operate`) on
  both hazards.

- **Added (interception, Health, `measure`):** the interceptor hooks
  service clients and servers and every request and response, and the
  Health page reports `call_unanswered` for a request still open past its
  client's contract `timeout:` (10 s without one). `interception/calls.json`
  counts each client's requests, answers and request legs; `measure` offers
  the leg's maximum as the client's `max_transport` and reports whether the
  middleware filled each request's source timestamp (it does under Fast DDS
  and Cyclone). A call hook costs 44 ns over the rcl call it wraps.

## 0.20.2 - 2026-10-27

- **Fixed (`resolve`):** an acknowledged finding keeps its place in the
  model's `meta.diagnostics`. It was appended at the end, so acknowledging
  one warning showed in a diff of the model as a removal and an addition;
  it is now one changed line. Per-scope diagnostics are also emitted in
  scope order rather than hash order.

- **Fixed (`check`, `resolve`):** four gaps the safety island found
  migrating its contract to phase 94's read form. (1) `check --explain`'s
  "Values read from the launch tree" listed the core keys only; it now
  lists every number read through a reference, an extension key's included
  (`decel: $(param target_acceleration) m/s^2`, `entry_speed: $(let
  odd_speed)`), in the contract's order, and a `$(let)` names its entry
  (`let odd_speed: 8.33 m/s, <contract>:<line>`) before what the entry
  read. (2) The model's `sources:` carry those reads too
  (`safe_state.settle.decel` on the path, `entry_speed` on the hazard). (3)
  A settle derivation recorded a read input as its reference
  (`($(param target_acceleration) m/s^2)`, `hazard.entry_speed: $(let
  odd_speed)`) where the bare and literal spellings record the parameter's
  name and the literal, so the same contract in the two forms gave
  different models; it records what the replaced spelling records now, and
  the island's contract unmigrated and migrated resolves to models that
  differ in `sources:`, the contract's hash and line numbers, and the two
  findings it acknowledges. (4) `acknowledged:` now applies to `resolve`
  and `launch` as well: an acknowledged finding reaches `meta.diagnostics`
  as `[<rule>] acknowledged: … (at <path>; acknowledged[<i>] in <file>:
  <reason>)`, not as a warning, and `resolve`'s summary counts it apart. The
  loader's `Loaded N manifest(s)` line no longer prints error and warning
  counts, which it took before acknowledgement, `--strict` and `--against`
  and which disagreed with the verdict; `check`'s summary is the count.

- **Added (`check`, `resolve`):** a contract can READ a number the launch
  tree already holds instead of retyping it (rlm v0.2.4, phase 94):
  `$(param [<node>] <name>) <unit>`, `$(var <name>) <unit>` and `$(let
  <name>)` from a root `let:`, combined with `+ - * /`, wherever a duration,
  a rate or a count is written. Every reference is evaluated per scope
  instance against the launch tree before any rule reads the contract, so
  `check bringup.launch.xml lidar_hz:=100` checks the system at 100 Hz where
  it used to check a contract still saying 50. A reference takes a unit,
  always (`$(param watchdog_ms) ms`): a parameter carries none. New rules:
  `param-unset` (no launch source sets it and the contract declares no
  `params.<p>.default`), `param-node-unknown`, `param-node-missing`,
  `param-not-number`, `param-dimension` (with the inverse suggested when it
  is one), `var-unset`, `value-range`; `source:` beside a reference is a
  parse error. A contract bound to several scopes names the instance
  (`camera.contract.yaml:7 [/sensing/right]: …`). `check --explain` prints
  each read value and where it came from, and the model carries the same
  provenance in `sources:` beside each number. An extension key typed
  `param` takes the read form (`decel: $(param target_acceleration)
  m/s^2`); the bare form stays legal and `migrate` rewrites it.
  `examples/rt_av_demo`'s contract reads its rates and leases; its derived
  schedule is byte-identical, and it now also names `use: { iso26262 }`,
  without which it no longer loaded.

- **Added (`check`, `resolve`):** `$(var <name> @<node>)`, and `$(var)`
  read the way `launch` runs configurations (phase 94 wave 2). Both parsers
  now record every change to the launch configurations in order (set, unset,
  a scoped group's push and pop, a reset), with the file and, for XML and
  YAML, the line, and each node's place in that log; the log crosses the
  pyexec boundary (C ABI 10 -> 11). `$(var x)` reads the state where the
  contract's launch file finished and is refused as `var-ambiguous` when that
  file assigned `x` more than one value; `$(var x @<node>)` reads the state
  where the node was declared. A configuration a scoped group set is
  `var-unset` outside it, and one an included file `<let>` reaches its
  includer. `check --explain` follows a parameter written as a substitution
  to its `<param>` line and on to the assignment it read (`<- <param>
  bringup.launch.xml:29 = $(var lidar_hz)` `<- lidar_hz = 100, command
  line`).

- **Added (`check`):** a contract can acknowledge a finding it keeps, with
  rlm v0.2.3's root `acknowledged:` list of `{ rule, at, reason }`. A
  warning or info whose rule id and path match an entry is printed as
  `ack[<rule>]` with the reason, in its own section, and counted apart:
  `(0 errors, 2 warnings, 1 acknowledged)`. An entry naming an error is
  `error[ack-error]` and the error still prints; an entry matching nothing
  is `warning[ack-stale]`, so an acknowledgement cannot outlive its
  finding. Exit codes and `--expect` are unchanged. Each cross-scope
  diagnostic now prints its path (`at <path>`), which is what an entry
  names; in `--format json` every element carries `acknowledged`, and the
  acknowledged ones form an `<acknowledged>` group with the `reason`
  (phase 85 D8).
- **Changed (`check`):** rlm v0.2.2. Every worst-case claim of every
  reference extension is proved: `rail.ebd`'s distance check no longer
  reports `worst-case-unknown` over `speed_error`, `acceleration`,
  `traction_cut_off` and `brake_build_up`, so `check --strict` accepts a
  contract using it. The prover first proves how each `where` binding
  moves between the two points it compares and gives the final query
  those facts. `rail.ebd` 1.0.1 names the braking distance (`braking`);
  the formula and every number are 1.0.0's. A wrong `worst_case:`
  direction is now refuted with a counterexample where it sometimes
  came back as "Z3 gave no model". The resolver suite is back to its
  pre-0.20.1 time, since the rail claims no longer run out their budget.
- **Added (`check --against <run-dir>`):** compare each contracted
  node's declared topic endpoints with the ones its code created in a run
  recorded with `--interception on`. An endpoint only one side has is a
  `contract-vs-code` warning: one the contract declares and the code never
  creates over-provisions everything sized from the contract, and one the
  code creates and the contract leaves out is missing from it. A message
  type the run contradicts is an error. Services, actions and QoS are not
  compared, since the run does not record them (phase 85 D6).
- **Added (`check --explain`):** the install prefix behind each launch
  file's package, and every later prefix on `AMENT_PREFIX_PATH` that
  registers the same package. A package registered twice is shadowed and
  noted: which copy is parsed depends on the order the shell sourced the
  prefixes, which is how a login shell checked 163 Autoware scopes where
  a plain one checked 169 (phase 85 I11).
- **Added (`check --sched --explain`):** a note naming every composable
  the plan gives a tier, with its container, since only
  `--container-mode isolated` applies it. Under `observable` (the default)
  and `stock` a composable runs at its container's tier; `up` already
  warned with the mode in force, and `check` now says so beside the
  derived table (phase 80, the last gate of #0035).

## 0.20.1 - 2026-10-25

- **Changed (`check`):** rlm v0.2.1, whose reference extension `rail.ebd`
  is 1.0.0, after ERA SUBSET-026-3 section 3.13: the dead time is the
  larger of traction cut-off and brake build-up, the train may accelerate
  through it from an under-read speed (`speed_error`, `acceleration`), the
  table is `a_safe` (gradient folded in) and the check is
  `stop_before_svl` against `distance_to_svl`. A contract shipping 0.1.0
  keeps it; one moving to `^1` renames `a_ebd` and `distance_to_eoa` and
  writes the two new keys. The distance check's worst cases over the
  speeds and times are past what Z3 decides and report
  `worst-case-unknown` (an error under `check --strict`); the settle's are
  proved.

## 0.20.0 - 2026-10-24

- **Changed (`check`, phase 91 E8), breaking:** a contract that writes
  `vehicle.braking`'s keys (`entry_speed`, `settle: { decel, jerk }`)
  without `use: { vehicle.braking: "^1" }`, or hazard severities with no
  profile and no `severity_levels:`, is refused:
  `error[deprecated-implicit-extension]` (0.19 warned). The extension is
  still loaded, so the rest of the check runs and reports as before.
  `play_launch migrate <dir> --write` adds the `use:` lines and gives a
  plain-number `entry_speed` its unit. The test fixtures are migrated.
- **Removed (packaging):** the `play_launch[<distro>]` extras (`humble`,
  `jazzy`, `kilted`, `lyrical`, `rolling`), no-ops since 0.18.2. pip
  warns that the extra does not exist and installs `play_launch` as
  before; drop the `[<distro>]` from install lines.

## 0.19.0 - 2026-10-23

- **Changed (`check`, phase 91 E8):** the vehicle keys are an extension.
  `hazards.<h>.entry_speed` and `settle: { decel, jerk }` are keys of
  `vehicle.braking`, which ships with the checker; the braking arithmetic
  is its rlx, not play_launch's. A contract that writes them without
  `use: { vehicle.braking: "^1" }` still checks, with the same verdicts and
  totals, plus `deprecated-implicit-extension` (a plain-number
  `entry_speed` is read as m/s); hazard severities on the implicit ISO
  26262 scale get the same warning. The next minor release requires the
  `use:` lines; `play_launch migrate --write` adds them and gives the
  entry speed its unit. The settle rules (`settle-param-unresolved`,
  `settle-entry-missing`, `settle-conflict`, `derive-conflict`) apply to any
  extension's settle; a settle parameter needs a numeric launch value on
  the node (it no longer also has to be declared under `params:`). An
  extension's `requires rlm` is enforced (`extension-invalid`).
- **Fixed (`check`):** an extension `check` now receives the keys of the
  safe state its hazard's reaction ends at (rail's stopping distance reads
  the brake build-up and the deceleration table); before, such a check
  could not be evaluated.
- **Added (`check`, phase 91 E9):** the reference extensions
  (`machine.iso13855`, `medical.occlusion`, `uav.descent`, `rail.ebd`,
  `process.pst`, from ros-launch-manifest, marked illustrative) each have a
  fixture whose `--explain` output is recorded and tested
  (`tests/fixtures/contract_ext_*/expected_explain.txt`); rail and the
  bundled vehicle example are new.
- **Changed (model, phase 91 E10):** a bound an extension derives is a
  plain number in the SystemModel with its source: a safe state's
  `settle_ms` carries a derived settle (the largest over the hazards whose
  reaction ends there, response included) with `settle_derived`; a hazard
  carries `ftti_derived`, `detection_ms` and `detection_derived`. The model
  no longer carries `settle_profile` or `entry_speed_mps`, and the runtime
  fault observer reads the settle from the model instead of recomputing it
  from the profile (which also left out the response).
- **Changed:** ros-launch-manifest v0.1.71 -> v0.2.0 (the extension
  system's release; `Cargo.lock` moves the rlm crates to 0.2.0).
- **Added (`check`, phase 91 E6):** severity profiles (ros-launch-manifest
  v0.1.71). `use: { iec61508: "^1" }` names a profile: the hazards'
  severities come from its scale and each node a hazard reaches takes the
  criticality its map names. Seven reference profiles ship with the checker
  (`iso26262`, `iec61508`, `iec61511`, `do178c`, `iec62304`, `iso13849`,
  `en50129`); a `<name>.profile.yaml` beside the contract or in a package
  resolves the same way. `iso26262` is the default scale and map, so adding
  it changes no derived criticality. Refused: two profiles, a profile
  beside `severity_levels:`, a level the profile lacks (`severity-unknown`
  names the profile).
- **Added (`check`, phase 91 E7):** extension packaging and identity. A
  package ships extensions in `share/<pkg>/rlm/` and registers the ament
  resource `rlm_extensions`; only registered packages are searched (the
  scan of every package's `share/` is gone). A key two used extensions
  declare must be qualified (`machine.stopping/device_response:`;
  `extension-key-ambiguous` otherwise). `check --update-lock` writes
  `rlm.lock` beside each contract (version and sha256 of every extension
  and profile it resolved); resolution then prefers the locked versions,
  and a change is `lock-drift` (a warning) or, under `check --locked`,
  `lock-mismatch` (an error). `--explain` lists each resolution with its
  full sha256 and file.
- **Changed:** ros-launch-manifest v0.1.70 -> v0.1.71 (profiles).
- **Added (`check`, phase 91 E5):** worst-case proofs (ros-launch-manifest
  v0.1.70, `rlx::prove`, over Z3). A `derive` or `check` stating
  `worst_case: increasing in x` is proved at the contract's point: proved
  claims print `worst case: proved ...` under the derivation's trace (and
  in `--explain`'s derived values); a refuted one is `worst-case-refuted`,
  an error with a counterexample the evaluator computed and, where one
  exists, the domain that would make it hold (`help: it holds on domain:
  land_speed <= descent_speed, land_speed > 0 m/s`); an undecided one is
  `worst-case-unknown`, a warning that the new `check --strict` makes an
  error. The prover assumes no sign an extension does not state, so the
  bundled examples now state theirs. A build without the `smt` feature
  (nano-ros's `nros-launch-resolve`) links no Z3 and reports every claim as
  `worst-case-unknown`.
- **Changed:** ros-launch-manifest v0.1.69 -> v0.1.70 (the prover above;
  a `domain:` interval on a table key bounds every entry's value).
- **Added (`check`, phase 91 E4):** domain extensions run
  (ros-launch-manifest v0.1.66). A contract names the extensions it uses,
  `use: { <name>: "<requirement>" }`, found in the `rlm/` directory beside
  it or `share/<pkg>/rlm/` under `AMENT_PREFIX_PATH` (the highest version
  the requirement accepts). Every key it writes for them is checked: a key
  no used extension declares is `extension-key-unknown`, a value the key's
  dimension refuses is `extension-value`, a `use:` that finds nothing is
  `extension-not-found`. Before the fault walk, a derived `hazard.detection`
  or `hazard.ftti` is written into the hazard with its derivation record
  (`detection-derived`, `ftti-derived`; a written one beside it is
  `derive-conflict`); a derived `settle.duration` is evaluated per hazard
  (`settle-derived`); after the walk, checks and reports run with the
  hazard's `reaction_total` (`extension-check`: an error when the check is
  the hazard's `deadline_by`, a warning otherwise; `extension-report`, no
  verdict). Each prints its trace. A `param` key in `hazard` reads the
  parameter from the node publishing the hazard's guard, in `settle` from
  the safe state's node. `deadline_by` naming an extension the contract does
  not use is `deadline-unresolved` (an error; it was the warning
  `deadline-unchecked` while nothing evaluated checks). Four of the design's
  examples run as fixtures (machinery, medical, UAV, process); the vehicle
  and rail examples wait for E8, since the core still owns `entry_speed` and
  `decel`/`jerk`.
- **Changed:** ros-launch-manifest v0.1.68 -> v0.1.69. A client's call mode
  (nano-ros RFC-0108 D8.3): `call: blocking | async` on a `cli:` endpoint
  reaches the SystemModel's `contracts.cli_endpoints`, and an
  `actions.<a>.call` reaches `contracts.action_cli_endpoints` for every
  client the action lists. A client that states none gets no entry.
- **Changed:** ros-launch-manifest v0.1.67 -> v0.1.68. An input's release
  bound (nano-ros RFC-0108 D1): `min_interarrival`, and `budget` +
  `budget_period`, on a `sub:` endpoint or a `srv:` server, reach the
  SystemModel's `SubContract` / `SrvContract` as `min_interarrival_ms`,
  `budget_ms` and `budget_period_ms`. A server that states only these (no
  `max_response`) now gets a `srv_endpoints` entry.
- **Changed:** ros-launch-manifest v0.1.65 -> v0.1.67. v0.1.66 adds `use:`
  and extension keys on a hazard and a settle (checked since phase 91 E4, the entry above);
  v0.1.67 adds `[tiers.<name>] above = "transport"`, which reaches the
  SystemModel's `execution.tiers` as written, for nano-ros issue 1967.

## 0.18.3 - 2026-10-17

- **Added:** a subscriber's `ingress: { rate_hz, burst }` reaches the
  SystemModel (`contracts.sub_endpoints.<e>.ingress`; ros-launch-manifest
  v0.1.64). It is what the subscriber is made to absorb, a token bucket, and
  a subscriber that states only `ingress` now gets a contract entry. For
  nano-ros phase-462 W6b, which derives the device's read-task budget from it.
- **Added:** a mode override's target reaches the SystemModel resolved to
  the model's own keys (`contracts.modes.<m>.overrides[].resolved`: the
  table, the key in it, the field; ros-launch-manifest v0.1.63). `target`
  stays as written, in the declaring scope's vocabulary, which a consumer of
  the model cannot resolve; the resolver already resolved it to apply the
  mode in its own checks, and now carries that answer out. One reading of a
  target (`override_site`) serves both this and `override-target-missing`.
  For nano-ros phase-462 W4, which lowers a mode onto an image's tables.
- **Fixed:** a respawned process (`respawn="true"`, or a restart from the
  web UI) truncated its member's `out` and `err`, so the log of the process
  that died -- usually the one saying why -- was lost (#0075). The earlier
  process's `out`, `err`, `pid` and `status` are now kept beside the live
  ones as `out.N`, `err.N`, `pid.N`, `status.N`, numbered in start order;
  `node/<name>/err` is still the live process's. The web UI's log view
  follows the new file after a respawn.
- **Fixed (tests):** the integration suite's web-UI tests panicked with
  "connection refused" when play_launch had not bound its port by the first
  poll, and the health parameters test asserted Fast DDS's participant limit
  while running on whatever `RMW_IMPLEMENTATION` the caller's shell set
  (#0076).
- **Added (`check`, phase 91 E1):** the core interface domain extensions
  will fill (ros-launch-manifest v0.1.65). A bound may carry a derivation record, `source: { derived: { by,
  version, sha256, inputs, trace } }`; it is charged like any bound, the
  SOURCE cell reads `derived by <extension> <version> (sha256 ...)`, and
  `--explain` prints each record's inputs and steps. `hazards.<h>.detection`
  (fault to detection when that is physics) is charged before the
  detection the checker derives, never in place of it. `deadline_by:
  <extension>/<check>` makes a check the hazard's requirement; extension
  checks are not evaluated yet, so it is `deadline-unchecked` (a warning,
  never a pass). A hazard with neither `ftti` nor `deadline_by` is
  `hazard-no-requirement`; none of the 79 hazards in the fixtures, examples
  and the island lacks an `ftti`. A settle derived twice (a braking profile
  and a derived duration) is `derive-conflict`. `--explain` prints each
  hazard's `reaction_total` (its floor's total), the value extension checks
  will read.
## 0.18.2 - 2026-10-16

One PyPI package again (phase 92): `pip install play_launch` on every
supported distribution and CPU, the distribution picked when the tool runs.
0.17.0's per-distribution packages never reached PyPI, and 0.18.0 and 0.18.1
were tagged but not published, so this is the first release since 0.16.0
that PyPI will carry.

- **Changed (packaging):** one project, six wheels, one per (Python, glibc,
  CPU): cp310/manylinux_2_35 for Humble, cp312/manylinux_2_39 for Jazzy and
  Kilted, cp314/manylinux_2_43 for Lyrical and Rolling, each for x86_64 and
  aarch64. A wheel carries one payload per distribution its Python serves,
  under `play_launch/dist/<distro>/`, and picks one from
  `PLAY_LAUNCH_ROS_DISTRO`, then `ROS_DISTRO`, then the only `/opt/ros/<d>`
  it carries. `python3 -m play_launch.payload` says which and why. The
  `play_launch_<distro>` packages and the meta package are gone; the
  `play_launch[<distro>]` extras still install, as no-ops, until 0.20.
- **Fixed (packaging):** every Jazzy-and-later wheel, 0.17.0's included,
  failed to start with `libz3.so.4: cannot open shared object file`. The
  wheel now carries libz3.
- **Fixed (Lyrical, Rolling):** play_launch segfaulted on its first LoadNode
  call. From Lyrical on, primitive and string C sequences are 32 bytes
  (ros2/rosidl#942) and `rosidl_runtime_rs` 0.6.0 laid them out as 24; the
  pinned fork now carries upstream's fix (rosidl_runtime_rs 0.7.0's
  layout). Any message with an array field was misread before.
- **Added (release):** CI installs each wheel in a plain container per
  distribution and CPU and runs a smoke test (`scripts/smoke_wheel.sh`)
  before anything is published. All three defects above were found by it.
- **Fixed (`isolated`):** a container stopped by itself (a web UI stop, a
  respawn, stock `ros2 launch`) signalled all its composables at once, and
  Fast DDS 2.6's teardown race then left orphaned shared-memory port files
  in 8 of 15 runs with 40 composables. It now staggers them 5 ms apart
  within 1 s, as play_launch does for a process group; none in 15.
- **Removed:** the sdist. Built from source it would give a tool with no
  payload; without one, an unsupported platform gets pip's own "no
  matching distribution".

## 0.18.1 - 2026-10-16

A supervised settle (phase 93, rlm v0.1.62): a fallback state's settle can
be `supervise:`d whole, and its overrun case is checked. Pins
`ros-launch-manifest` `v0.1.62`.

- **Added (`check`):** `safe_state.settle: { ..., supervise: { enters |
  reaction, mechanism, observes } }` lowers to a standstill deadline over
  the WHOLE settle (the derived profile or written duration, plus the
  response), from the safe state's command. `observes: <node>/<subscriber>`
  names the input standstill is seen on; the observation delay is derived
  from the contract (its period + its `max_transport`). The overrun row
  (`supervised-fit`) charges the time before the settle + the settle at the
  entry speed + the observation + the detection + the reaction's route and
  settle; when the rung itself already exceeds the FTTI, the rung's own
  row is the error and the overrun row is `info`. The settle's terms read
  LEVEL `supervised` (no `measured-unsupervised`), CHECKED BY `runtime
  monitor (settle-deadline: ...)`; the model carries
  `safe_state.supervise { response_ms, observe_ms, observes, reaction,
  mechanism }`.
- **Changed (`check`):** a supervised settle `response` alone stays
  `supervised-unlowered`, now pointing at the settle's own `supervise:`;
  0.18.0 also built an overrun row charging the response alone, which is
  gone.

## 0.18.0 - 2026-10-16

Supervised budgets (phase 93, rlm v0.1.61): a measured budget is either
supervised (a runtime monitor catches its miss and starts a fallback, and
the checker shows the overrun case still fits the FTTI) or reported as
unsupervised; a timer's period gets a feasible range. Phase 90 G3 (its
bound part) and G6 (rlm v0.1.60). Pins `ros-launch-manifest` `v0.1.61`.

- **Added (`check`, phase 93 S2):** `supervise: { reaction | enters,
  mechanism }` on a budget (rlm v0.1.61). Per supervised budget a rung or
  floor row charges, an OVERRUN row: the time before it + the budget + the
  detection delay (`supervision: { tick, switch }`; tick + switch for
  `mechanism: timer`, tick + the longest callback on the node's executor
  for `executor`) + the reaction's route and settle, against the FTTI
  (`supervised-fit`). A supervised budget no runtime monitor checks is
  refused (`supervised-unlowered`); a lowered one reaches the model as
  `contracts.node_paths.<p>.supervise { route_deadline_ms, reaction,
  mechanism }`. `--explain` has a LEVEL column (bound, supervised,
  unsupervised) in place of "measured, not a bound", and CHECKED BY of a
  supervised budget reads the lowering.
- **Added (`check`, phase 93 S2):** `measured-unsupervised`, per measured
  budget nothing supervises: a warning, or an error under `policy: {
  unsupervised_measured: error }`.
- **Added (`check`, phase 93):** `supervised-executor-long-callback`: a
  `mechanism: executor` supervision whose detection a callback with no
  analysed bound can delay (it is checked between callbacks; the
  supervised path's own late output is published before the check runs).
  Recommends `mechanism: timer`. Severity as `measured-unsupervised`.
- **Added (`check`, phase 93 S5):** `--explain` prints a feasible range
  per timer's period (MAX from the rows' slack and the checks the period
  reaches, MIN from the executor's utilisation); `period-range` refuses a
  `rate_hz: { value, source: allocated }` outside it.

- **Fixed (shutdown):** play_launch stops its nodes one process at a time
  (5 ms apart, at most 1 s, children before the process that forked them)
  instead of with one signal to the whole group. Nodes leaving the DDS
  domain all at once sometimes crashed or hung in Fast DDS's own teardown,
  and each one left its shared-memory files. On 40 nodes the crashes went
  from 3 runs in 15 to none; Autoware under `--container-mode isolated` now
  exits in about 4 s with no node SIGKILLed, where it took 7–9 s and killed
  up to 38.
- **Changed (wheel, phase 92 P1):** the wheel's distribution-linked files
  live under `play_launch/dist/<distro>/`, and the `play_launch` entry
  point picks the payload when it runs: `PLAY_LAUNCH_ROS_DISTRO`, then
  `ROS_DISTRO`, then the only `/opt/ros/<d>` the wheel carries. A
  distribution the wheel does not carry is an error that names the Python
  it needs. `python3 -m play_launch.payload` reports the choice, and
  `play_launch --version` names the ROS distribution the binary links. This
  is the first step toward one `pip install play_launch` for every
  distribution.
- **Changed (`check`, phase 90 G3):** a topic-level `max_transport` is
  deprecated: it is still read as the transport of every subscriber of the
  topic that states none, with one `warning[deprecated-spelling]` per topic
  naming those subscribers (or saying none reads it). `migrate` copies the
  value onto each such subscriber declared in the same contract
  (`topic-max-transport-subscribers`).
- **Changed (`check`, phase 90 G3):** `drop:` on a node path is a parse
  error (exit 3) naming `topics.<t>.drop`; `migrate` moves it to the topic
  the path's one output publishes (`node-path-drop-topic`). On a scope path
  it stays, the end-to-end loss budget.
- **Added (`check`, phase 90 G3):** `drop-tightness` (warning): a topic on
  a scope path's route permits a larger drop rate than the scope path. The
  route is the merged graph's, across contracts; rlm's per-manifest rule of
  the same id is superseded where a route is traced.
- **Changed (`check`, phase 90 G6):** `settle: { duration, response }`: a
  written settle's response is added to it as to a braking profile's
  (omitted: 0), and `--explain` prints `settle = written <d> + response
  <r>`. With a profile and a duration, `settle-conflict` compares the two
  totals. No contract that parsed changes its numbers.

## 0.17.0 - 2026-10-15

A tidier contract grammar (phase 90 G3, G4, G5, G7, rlm v0.1.59) with a
`migrate` verb that rewrites the old spellings, and budgets that say where
they come from (phase 10, rlm v0.1.58). Pins `ros-launch-manifest`
`v0.1.59`.

- **Changed (`check`, phase 90 G4, rlm v0.1.59):** a hazard that enters a
  mode writes `enters: <mode>`; `reaction:` names a scope path (one rung)
  in every context. A hazard's `reaction: <mode>` still checks exactly as
  before, with `warning[deprecated-spelling]` naming `enters:`. `exit: { on:
  <function> }` is now `exit: { holds: <function> }` (`on` names fault
  classes only); the old key parses with the same warning. New rule
  `enters-unknown-mode` (error): `enters:` naming no mode of the hazard's
  scope (it is never read as a path). `enters:` and `reaction:` together
  are a parse error.
- **Changed (`check`, phase 90 G5):** a written `criticality` on a node a
  hazard reaches is an error (`derivable-criticality`, was info;
  `criticality-mismatch`, was warning); the fix is to delete it. On a node
  no hazard reaches the label stands. The severity-to-criticality map is
  rlm's (`types::severity`), printed in its format reference.
- **Changed (`check`, phase 90 G3, rlm v0.1.59):** the `external_topics:`
  section and a path's legacy `input:` list are deprecated: a topic's
  external side is `topics.<name>.external`, a path's input trigger is
  `trigger: { input: [...] }`. Both still check exactly as before, with
  `warning[deprecated-spelling]` naming the kept spelling; rlm removes them
  in the next grammar release. The `wiring` rule and `endpoint-unwired`
  read a path's inputs in either spelling, so a migrated contract gives the
  same findings.
- **Removed (`check`, phase 90 G7, rlm v0.1.59):** `includes.<name>: {
  manifest: <file> }` (nothing loaded the file) and the inline `{ all_of:
  [...] }` hazard guard (the same group is `functions.<f>: { all_of }`,
  guarded by name). Either is now `error[manifest-parse]` (exit 3) with a
  message naming the replacement; nothing in the consumers wrote them.
- **New verb (`migrate`, phase 90 G8):** `play_launch migrate
  <contract|dir>` rewrites deprecated spellings to current ones as minimal
  textual edits (comments and layout kept): prints the diff, `--write`
  applies it, `--check` exits 1 when anything would change, `--list` prints
  the rewrite table (`hazard-reaction-enters`, `exit-on-holds`; G3 adds
  `path-input-trigger` and `external-topics-to-topics`, G7
  `guard-all-of-function`). Also on `ros-launch-resolve`. The play_launch
  fixtures and `rt_av_demo` are migrated, except the ones that keep an old
  spelling on purpose (`contract_spelling_deprecated`, `_g3`).

- **New (`check --explain`, phase 10 B7, B8):** where each budget comes
  from, and what checks it. A budget written in its map form `{ duration,
  source }` (rlm v0.1.58) states its provenance: `requirement`, `measured`,
  `derived` or `analysed`. `--explain` adds a SOURCES column to the
  fault-reaction table (the provenances of the stated budgets each row
  charges) and notes every TOTAL that contains a measured term as
  "measured, not a bound", and prints a new table, **Stated budgets**: every
  budget the contracts state, its value, its source (with the rule's
  arithmetic for a measured one) and what checks it -- the fault-reaction
  sum (naming the hazards), a rule that compares it with something
  (`scope-budget`, `reaction-within`, `window-param`, `max-age-param`,
  `window-expiry`, `jitter-feasibility`, `response-blocking`), a runtime
  monitor, or nothing. `declared-not-charged` now names what does check the
  `max_transport` it reports, from the same table, instead of saying
  "path and chain latencies do" for every one; a link from a publisher
  outside the tree (`external: pub`) is checked by nothing.
- **New rule (`check`, phase 10 B7):** `budget-rule` (error). A measured
  budget that states its observations, `source: { measured: { max, n,
  margin } }` or `{ measured: { margin, terms: { <name>: { max, n, period }
  } } }`, must be what they give: each term `period + max x (1 + margin)`,
  rounded up to the next ms, summed (a timer tick's period takes no
  margin).
- **New (`check`, phase 10 B2):** a derived settle includes the vehicle's
  response. `settle: { decel, jerk, response: 256ms }` writes the time from
  the braking command to the deceleration the profile assumes; the settle is
  `response + a/j + (v0 - v_r)/a`, `settle-derived` prints the profile and
  the response, and the rung totals (and `--explain`'s SETTLE column) carry
  the sum, with a `settle = profile + response` note per row.
- **New (`check`, phase 10 B1, rlm v0.1.58 keys):** a timer and a staleness
  bound are the numbers the image runs, as a window already was. A timer
  trigger may name the parameter that sets it, `trigger: { timer: { rate_hz:
  10, param: update_rate } }` (Hz) or `period_param:` (seconds), and
  `max_age: { duration: 500ms, param: <name> }` (seconds); both are
  resolved from the launch tree's parameter files like `window-param`, and a
  disagreement is `error[timer-param]` / `error[max-age-param]`. Before,
  a contract timer at 20 Hz over `update_rate: 10` checked clean.
- **Fix:** `launch`, `run` and `up` exit promptly after SIGTERM on a large
  system, and play_launch leaves nothing of its own behind. Under
  `isolated` on Autoware, shutdown took 4 s to 30 s after the nodes were
  gone, and sometimes never finished: destroying one of play_launch's own
  ROS clients announces it to every peer, and announcing to a peer that has
  already exited is slow, about a second each, queued on one lock. Now
  play_launch leaves the ROS graph FIRST: when shutdown begins, every
  holder of a ROS entity lets go, the context is finalized while every node
  is still alive (tens of milliseconds), and only then are the nodes
  signalled. Its participant is destroyed normally, so it cleans up after
  itself even when a third Ctrl-C SIGKILLs the nodes; only a SIGKILL of
  play_launch itself skips that.
- **Fix:** `play_launch_container --isolated` no longer SIGKILLs its
  composables at shutdown. Each was forked by a worker thread with
  `PR_SET_PDEATHSIG(SIGKILL)`, which fires when the forking THREAD exits,
  and the container joined its workers before stopping its children: every
  composable was killed a few milliseconds into handling its own SIGTERM, so
  none tore down its DDS participant. Children now get SIGTERM together and
  share one 5 s deadline before the workers are joined.
- **Fix:** no more `[QoSProfile.conversion]: History policy is unknown`
  errors while the web UI reads the graph. DDS discovery does not carry an
  endpoint's history policy, so the graph reports it as unknown; rclrs
  logged an error for each endpoint and reported `keep_last(0)`, which the
  Topics tab showed as `KL(0)`. The graph now says `unknown` and the tab
  shows no history badge.
- **Breaking (install):** one PyPI package per ROS distribution,
  `play_launch_humble`, `play_launch_jazzy`, `play_launch_kilted`,
  `play_launch_lyrical` and `play_launch_rolling`, all providing the
  `play_launch` command; install with `pip install "play_launch[<distro>]"`.
  `play_launch` itself is now a meta package without code. The wheels link
  one distribution's libraries, and no wheel tag can tell Jazzy from Kilted
  (both Ubuntu 24.04, Python 3.12) or Lyrical from Rolling (both 26.04,
  Python 3.14). Each wheel is tagged with the Python it needs (`cp310`,
  `cp312`, `cp314`) and its glibc, so pip refuses it on the wrong system.
  Upgrading from 0.16 with `pip install -U "play_launch[<distro>]"` works.
- **New:** Kilted, Lyrical and Rolling (on Ubuntu 26.04). `rcl_interception_sys`
  generates its struct layouts from the headers of the distribution being
  built against (Rolling changed `MessageMember`), so a new distribution is
  one more row in the release matrix. `just` builds for the sourced
  `$ROS_DISTRO`. The vendored `rclrs` generates its rcl bindings the same
  way for any distribution without checked-in ones (Lyrical, Rolling).
  `play_launch_container` links modern CMake targets (Rolling removed
  `ament_target_dependencies`) and reads the ament index itself (Rolling
  changed `ament_index_cpp::get_resource`).
- **Fix:** the aarch64 wheels needed `ros-<distro>-example-interfaces` and
  `ros-<distro>-test-msgs`, which a ROS base install lacks, and failed to
  start without them. Those interfaces serve only `rclrs`'s own tests and
  are no longer linked.
- **Fix:** with its bundled binary missing or not executable, the
  `play_launch` Python wrapper found itself on `PATH` and re-ran itself until
  it failed with "Argument list too long". It now skips its own entry point.
- **New:** data-flow chains without a contract. When a node publishes a
  message carrying the stamp of one it took on another topic, play_launch
  records that hop and the node's time for it, and joins the hops into
  chains (`GET /api/chains`, `interception/chains.json`). A node that keeps
  re-sending a stamp it took long ago is reported on the Health page as
  info. Needs `--interception on`.
  Hops no stamp carries are listed too, as sampled: the input the node took
  last on the thread that published, with its share of the output and the
  time since the node last took it. That says the data flowed, not what
  triggered the output. Each topic also gets a data age: how long before
  a publish the data behind it began, carried along both kinds of hop, with
  the share that went through a sampled hop and is therefore an estimate.
  A Chains page shows the paths between a source and a sink topic, each hop
  marked carried or sampled with its p50/p99, the sink's data age, and a
  contract's budget for the pair where one is declared.
- **New:** DDS help that changes nothing. A node the launch file puts on
  another `ROS_DOMAIN_ID`, RMW, discovery range or DDS config is reported
  by `check` and before the spawn. Messages larger than a UDP datagram are
  listed with the kernel's IP reassembly settings. A startup discovery
  storm is one issue that names the participant count and what
  `--container-mode observable` would hold. The Health page has a DDS
  report to paste into a bug report, also written as `dds_report.txt`.
- **Fix:** a delivery latency, hop time or data age above 10 s was reported
  as 12.5 s, the edge of the histogram's last bucket. It now reports the
  largest value seen.
- **New:** lifecycle activation on the startup timeline: when each lifecycle
  node was configured and activated, whoever drove it (with interception,
  from the node's own transition events; otherwise from play_launch's
  autostart). A node its launch asks to activate counts as ready only once
  active, and one still inactive a minute later is reported.
- **New:** TF on the Health page, read where it is published (no
  subscription to `/tf`): the frame tree with each edge's publisher, rate
  and last message, and issues for a frame under two parents, an edge sent
  by two nodes, a tree with more than one root, a dynamic transform that
  stopped, a static one sent at rate, and a dynamic one that never changes.
  Needs `--interception on`.
- **New:** discovery load: the DDS participants a run creates (processes,
  so each composable under `--container-mode isolated` counts) against the
  middleware's limit, and UDP datagrams the kernel dropped on the domain's
  ports.
- **New:** parameters against the launch, on the Health page. Once startup
  completes and every 10 minutes, play_launch asks each node for the
  parameters its launch file sets and reports values that differ (set at
  runtime, or overridden by the node) and values the node never declared,
  which ROS drops without a word — a misspelled name looks exactly like a
  launch that worked.
- **New:** time consistency: nodes split between simulated and wall-clock
  time, nodes on simulated time with nothing publishing `/clock`, and, with
  interception, a `/clock` that stops or goes backwards.
- **New:** resource trends on the Health page: each member's memory and
  open files fitted over the last 30 minutes, with a warning for steady
  growth (over 1 MiB a minute, or 20 more open files), plus thread counts
  and, where a member has a cgroup, CPU throttling and `memory.high`
  reclaim.
- **Performance:** resource monitoring costs about 0.3% of a core instead
  of about 9% on a 49-process launch. GPU usage is read once per tick
  instead of once per process (and now includes a container's forked
  children), and per-process figures come from one read of `/proc`.
- **Fix:** `--parser python` with nav2_bringup: the dumper merged every
  node's section of a substituted parameter file into each node, and dropped
  parameter files holding lists (`node_names`). Such files now stay
  parameter files and lists load (#0074).
- **Fix:** the Rust parser reads Jazzy's `PushROSNamespace` and
  `launch_ros.descriptions.ParameterFile` (#0072). It still cannot read
  launch files that define their own substitutions, such as nav2_bringup's;
  use `--parser python` for those (#0073).
- **Fix:** a process with `shell=True` (`ExecuteProcess(shell=True)`,
  `<executable shell="true">`) was run with its parts as argv instead of
  through the shell. `ros_gz_sim`'s `gz_sim.launch.py` is one: `gz sim` got
  its whole `gz_args` ("-r -s world.sdf") as a single argument and exited
  at once. Both parsers now record such a process as launch runs it:
  `/bin/sh -c "<the command line joined with spaces>"`.
- **Fix:** Jazzy. `rcl_interception_sys` had no Jazzy bindings, so nothing
  built there, and the published wheels were Humble builds that pip also
  installed on Jazzy, where they cannot run (they link Python 3.10 and
  Humble's libraries). The release now builds one package per
  distribution (see the install entry above).
- **Fix:** `pip install play_launch` failed on Jazzy (Ubuntu 24.04) with
  "Cannot uninstall lark 1.1.9, RECORD file not found": the `lark>=1.2`
  requirement made pip replace the Debian package, which it cannot remove.
  The Python requirements now start at the versions Ubuntu's apt ships
  (lark 1.1.1, packaging 21.3, PyYAML 5.4.1), so pip leaves them alone.
- **New:** host checks on the Health page, once a minute: which middleware
  is in effect and any DDS configuration variable it ignores (a
  `CYCLONEDDS_URI` beside the default Fast DDS), a Cyclone receive-buffer
  minimum above `net.core.rmem_max` (which stops every participant from
  starting), `/dev/shm` use and Fast DDS shared-memory files no process
  holds any more, free disk under the log directory, and swapping.
- **New:** a startup timeline on the Health page: one bar per member from
  spawn to ready (a node's first publisher or subscription when
  intercepting, a composable's load), with the first publish marked and the
  member that finished last highlighted. Also `GET /api/startup` and
  `startup_timeline.json` in the log directory. A member not ready 60 s
  after it was started is reported.
- **Fix:** subscribers of `/parameter_events` were reported as taking
  messages late during startup, when every node publishes its parameters
  at once. Event topics are no longer judged for delivery latency or for
  taking fewer messages than published.
- **New:** the Health page compares the ROS graph with the run, every 10 s:
  a node the launch named that has been up 30 s but is not discoverable; a
  node on the same `ROS_DOMAIN_ID` this run did not start (another launch, a
  stray `ros2 run`); two nodes sharing one name; and a subscription to a
  topic nobody publishes when a one-letter-off topic has a publisher (a remap
  typo). Without `--interception on`, nodes the launch did not name are
  counted per namespace rather than by name.
- **Fix:** the Graph page's data was rebuilt after every node state change,
  hundreds of times during a large launch's startup, on the web server's
  async workers. It is now read on a blocking thread, once when a page that
  shows it opens and every 10 s while it stays open.
- **New:** delivery latency per subscription, from publish to take, for
  every message with a `header.stamp` (or a top-level `stamp`). The Entities
  page has a latency column (p99, p50 below; the tooltip gives the max,
  sample count and the share of stamped takes matched), `endpoint_stats.json`
  gives the same over the whole run, and the Health page warns about a
  subscription whose p95 over the last 10–20 s is above both 100 ms and
  twice the topic's period. Needs interception (`--interception on`).
- **New:** the Health page watches logs. Per member: lines and bytes per
  second, ERROR and WARN lines per minute, and the most frequent messages
  with repeats collapsed (`lost connection to sensor 12` and `... 13` are one
  row with a count). It raises an issue for a member logging over 100 lines
  a second or 1 MiB a minute, more than ten ERROR lines a minute, or an
  ERROR message first seen after the run's first minute. Only newly written
  bytes are read, at most 1 MiB per file every two seconds.
- **Fix:** the node list read each member's entire stderr file on every
  refresh to show its last five lines; it now reads the last 64 KiB.
- **New:** exits are tracked. Each exit records its signal, how long the
  process had run, and — when the member has a cgroup — whether the kernel's
  OOM killer did it. Node cards show the last exit (`exit: SIGSEGV after
  12 s`) and a crash-loop badge; the Health page reports crash loops (three
  exits in five minutes, however fast the node comes back), OOM kills, and
  members that crashed and stayed down (a member you stopped is not one).
- **Fix:** `respawn` and `respawn_delay` were dropped on `<executable>` (XML
  and YAML, #0069) and on a `.launch.py` `Node`, `LifecycleNode`,
  `ExecuteProcess` and `ComposableNodeContainer` (#0070), so the process
  stayed dead after it exited where `ros2 launch` restarts it. All four
  frontends carry both now. The parser's pyexec C ABI moves 9 → 10: rebuild
  play_launch and its Python half together.
- **New:** a **Health** page, now the web UI's landing view: one list of what
  is wrong now (QoS pairs that never match, subscribers dropping messages,
  streams that stopped, a summary of endpoints that never carried a message,
  play_launch itself using over 10% of a core), with a count badge on the tab,
  recently resolved issues, and play_launch's own CPU per subsystem. Issues
  link to the page holding their evidence. Every issue opening and closing is
  appended to `play_log/<ts>/health.jsonl`. API: `GET /api/health/issues` and
  `/api/health/issues/stream`.
- **Fix:** the diagnostics monitor logged two debug lines per `/diagnostics`
  message into the run's `play_launch.log` (~270 MB an hour on Autoware) and
  flushed `diagnostics.csv` once per status. Now neither; the subscription
  also runs on its own ROS executor.
- **New:** an **Entities** page in the web UI, an htop for publishers and
  subscriptions: every endpoint with its message rate (1 s and 10 s), byte
  rate, message size, time since its last message and QoS, sortable and
  filterable, optionally grouped by topic. It flags QoS pairs that can never
  match (reliability, durability, deadline, liveliness, lease), subscribers
  taking clearly less than their topic publishes, streams that stopped, and
  endpoints that never carried a message. Backed by `GET /api/entities` and
  the SSE stream `/api/entities/stream`; needs interception (`--interception
  on`). On the Autoware planning simulator it cost play_launch about 1% of a
  core.
- **Changed:** `interception/events.jsonl` is no longer written by default.
  It is one line per message and roughly tripled play_launch's CPU on a busy
  system. Ask for it with `--record-events` or `interception.events: true`,
  or switch it on and off while the run goes from the web UI's "Record
  events" toggle (`POST /api/interception/events`). A run you mean to
  `play_launch measure` needs one of these now.
- **New:** `interception/endpoint_stats.json`: every publisher and
  subscription the run created, with message count, rate, mean message size
  and estimated bandwidth, busiest first. Endpoints that never carried a
  message are listed too, and the shutdown log says how many there were.
  Composables sharing a container are reported per node. Size is exact for
  serialized messages and sampled once a second per endpoint otherwise
  (`PLAY_LAUNCH_INTERCEPTION_SIZE_SAMPLE_MS`, 0 to turn it off). Needs
  interception with `stats` (the default when interception is on).
- **Fix:** traffic through rcl's serialized publish/take (rclcpp generic
  endpoints, `SerializedMessage` callbacks, rosbag2) and its loaned
  publish/take was not counted; topics carried only that way read as silent.
- **Fix:** `/rosout` was missing from the interception stats. rcl publishes
  it through a copy of the publisher handle, which the interceptor did not
  recognise.

## 0.16.0

A lifecycle node starts as the launch file says, and a timer's release
jitter is charged wherever its period is.

- **New:** a lifecycle node's `autostart` comes from the launch file (phase
  86). `<lifecycle_node>` is read in XML and YAML (it used to be dropped),
  Jazzy's `autostart` is honoured there and on `LifecycleNode(autostart=...)`,
  and `play_launch up` configures and activates such a node once it is up,
  as `ros2 launch` does. A `LifecycleNode` is now modelled as a lifecycle
  node (`lifecycle: true`) on every distro.
- **Changed:** a `system.toml` `[lifecycle] autostart` no longer reaches any
  node (phase 86 W0). The resolver used to copy it onto every node, lifecycle
  or not, overwriting what the launch file said. It is one realizer's boot
  policy (`ros-launch-manifest` `docs/model-boundary.md`); a node's
  `lifecycle_autostart` now comes from the launch file and the contract only.
- **Visible:** `ros-launch-manifest` v0.1.55. Models no longer carry
  `execution.features`, `execution.deploy.*.target` or `.extra` from a
  `system.toml`; nothing here read them. Older models still load.
- **Fix:** a timer's release `jitter:` (phase 85 D1) is now charged
  wherever the timer's period is. Two places charged the period alone: the
  detection of a `reported` fault whose verdict is published on a jittered
  timer (`reports every 100.00ms + 6.00ms jitter + 20.00ms`), and a scope
  path's critical path through a jittered timer boundary (its
  `sampling_cost`, and so `scope-budget`, `scope-sampling-feasibility` and
  `jitter-feasibility`). A contract that states no `jitter:` reads the same
  totals as before; one that does may see a reported fault's detection, and
  every total below it, grow by the jitter.
- **Fix:** `--parser python` no longer RUNS a plain `ExecuteProcess` while
  parsing (#0066). It records it, as the Rust parser does. Before, `resolve
  --parser python` started every command a launch file declared, and the
  processes were missing from the model.
- **Fix:** `on_exit=Shutdown()` is honoured everywhere `ros2 launch` honours
  it (#0063, #0064, #0065):
  - by `up <model.yaml>` (the model carries it, `ros-launch-manifest`
    v0.1.50);
  - in XML and YAML (`on_exit="shutdown"` on `<node>`, `<executable>`,
    `<node_container>`; any other value is refused with launch's message);
  - for `LifecycleNode` and `ComposableNodeContainer`.

  A process with the same executable or name as the required one no longer
  ends the launch.
- **Fix:** `--sched-apply strict` with no `--container-mode` uses `isolated`
  when a composable carries a scheduling tier, and says so (#0062). Since
  0.15.0 made `observable` the default it refused such launches outright. An
  explicit `--container-mode` is never overridden.
- **Fix:** `$(find-exec)` skips a non-executable file on `PATH`, as
  `shutil.which` does.
- **Visible:** `--composable-respawn` warns when the container mode cannot
  honour it (anything but `isolated`).
- **Fix:** a string parameter whose text looks like a list
  (`<param value="[a, b]" type="str"/>`) reaches the node as a string (#0067).
  It used to be spawned as a list.
- **Visible:** models are written at SystemModel schema 2
  (`ros-launch-manifest` v0.1.52), where a list parameter is a list rather
  than a string of YAML. Older models load unchanged and spawn as before. A
  tool built on an older `ros-launch-manifest` refuses a schema-2 model.
- **Fix:** the web UI's Launch page shows each include under its namespace
  when started with `up <model.yaml>`. Every scope used to arrive with an
  empty namespace. The model records it now (`ScopeInfo.ns`,
  `ros-launch-manifest` v0.1.54).
- Internal: the Autoware process-count tests fail when a composable does
  not load. Counting processes could not see it, which is how #0068 passed
  them.
- Internal: two integration test files found the `ros-launch-resolve` CLI
  only in `src/ros-launch-resolve/target/`, so under a colcon build their
  tests always skipped and still reported passed. They use the shared lookup
  now. One test they hid still expected schema 1, and
  `sched_apply_warn_smoke_launch` still expected a composable tier to apply
  under the `observable` default.
- Internal: the pyexec C ABI is 9. The captures carry `on_exit_shutdown` (8)
  and a `LifecycleNode`'s `lifecycle` / `lifecycle_autostart` (9, phase 86);
  an older object would drop them silently.

## 0.15.1

- **Fix:** the Rust parser honours `on_exit=Shutdown()` in a `.launch.py`, as
  `ros2 launch` does: when that process exits, the launch ends. `Shutdown`, an
  `EmitEvent` of `launch.events.Shutdown` (or a subclass, e.g. SSv2's
  `ShutdownOnce`), or a list holding either. It used to record no `on_exit` at
  all, so a stack outlived its required process.

## 0.15.0

Defaults now behave as `ros2 launch` does.

- **Visible:** `--container-mode observable` is the default. A container's
  composables run in its one process, as under `ros2 launch`; the old default,
  `isolated` (a process per composable), stays available for crash containment,
  per-node OOM, kill and cgroups. `--composable-respawn on-crash` and crash
  detection of composables are per process and need `--container-mode isolated`.

- **Visible:** interception runs only when there is something to enforce: a
  contract resolved, or `--enforce-rules` given explicitly. A plain launch has
  no LD_PRELOAD layer. The default `warn` used to intercept every launch, and
  each message was logged at debug into `play_launch.log`: a plain Autoware
  launch wrote 40 GB in five minutes. The per-message line is now trace.

- **Fix:** `$(find-pkg-share)`, `$(find-pkg-prefix)` and node executables
  resolve to the first prefix on `AMENT_PREFIX_PATH` that registers the package
  in its ament index, as `ament_index` does. `/opt/ros/<distro>` used to be
  searched first, so the ROS install shadowed every overlay (Autoware 1.5.0's
  binary got an older apt package's param file). `/opt/ros` is only guessed
  when no environment is sourced.

- **New:** `just test-stock-parity` checks `play_launch resolve` against
  stock `ros2 launch` itself, not against our own Python parser. It runs a
  real `LaunchService` with process spawning recorded instead of performed,
  so nothing is started. It compares node sets, parameters with their types,
  remaps, arguments, environment and conditions, over 18 small cases in
  `tests/stock_parity/cases/`. Each known difference is listed with its
  reason. `--file <launch> [args]` checks any launch file, and `test-all`
  runs it. See `tests/stock_parity/README.md`.

- **Visible:** an `<include>` no longer scopes launch configurations, in any
  frontend; a scoped `<group>` does. This is what `ros2 launch` does
  (`IncludeLaunchDescription` sets its arguments in the includer's context
  and runs the file there). Three consequences, each measured against stock
  `ros2 launch`:
  - an XML or YAML file included from XML or YAML now receives the
    include's `<arg>`s. A YAML target never did, so it ran on its own
    defaults whatever was passed;
  - an argument one include passes persists into a later sibling include
    that does not pass it, and what an included file declares or `<let>`s
    is visible to the includer afterwards. An XML target used to run
    isolated, so a launch that resolved before may resolve to different
    nodes now. The new result is the one `ros2 launch` starts;
  - a scoped `<group>` (the default, XML and YAML) now pops the launch
    configurations and environment set inside it. It used to restore only
    the namespace and remaps, so a `<let>` inside a group leaked out. The
    YAML frontend also honours `scoped: false` now.

  Wrap an include in `<group>` to keep its arguments from reaching later
  siblings.
- **Visible:** a `.launch.py` executes the way `launch` executes it: each
  action when it is reached, in order, in the context the actions before it
  left. The Python frontend used to do every action's work in its
  CONSTRUCTOR, which Python runs inside-out and before anything is
  returned, and replay the file's includes afterwards from a list. Measured
  against stock `ros2 launch`, that is now:
  - configurations a `.launch.py` sets (`SetLaunchConfiguration`, a
    `DeclareLaunchArgument` default, an include's arguments) reach the XML,
    YAML and Python files it includes, AS OF each include, and come back to
    the file that included it. They used to stay in the Python half, so an
    XML parent reading one failed with `Undefined variable`;
  - an include runs where it is reached, so the actions after it see what the
    included file declared, `<let>`, pushed or set — and a `TimerAction`
    around it delays what it starts;
  - `condition=` is honoured on every action — `GroupAction`,
    `IncludeLaunchDescription`, `SetLaunchConfiguration` and the rest — not
    only on nodes. A false condition on a group used to start its nodes
    anyway;
  - a scoped `GroupAction` pops configurations, the namespace and the
    environment, and `forwarding=False` resets them to the given
    `launch_configurations`;
  - a `PushRosNamespace` at the top of an included `.launch.py` applies to
    the includer's later actions, as an XML `<push-ros-namespace>` already
    did;
  - `SetRemap` and `SetEnvironmentVariable` apply to the nodes after them,
    containers and composables included; `ComposableNode(extra_arguments=)`
    reaches the LoadNode request; a container takes its own `parameters`,
    `remappings` and `arguments`; `ExecuteProcess` starts its process;
  - `OnProcessStart` and `OnStateTransition` actions run in place;
    `OpaqueFunction` gets a live `context` (`launch_configurations` reads
    and writes the launch context, `ros_namespace`, `global_params` and
    `ros_remaps` included);
  - `IfCondition`/`UnlessCondition` accept `true`/`1`/`false`/`0` and refuse
    anything else, as `launch` does. `yes` and `on` used to read as true and
    a typo as false. `LaunchConfiguration('x', default=...)` no longer SETS
    `x`; `LoadComposableNodes` no longer drops descriptions whose own
    condition is false (`launch_ros` only filters those in a container).
- **Visible:** `<set_parameter>`/`SetParameter` and `<set_remap>`/`SetRemap`
  are positional and keep `launch_ros`'s list semantics. A node declared
  before one does not get it (every node used to get the final set), and a
  scoped group pops one only if the list did not exist before the group; once
  it does, an append inside a group survives the group, as it does in
  `ros2 launch` (`PushLaunchConfigurations` copies the dict, not the list).
  Global remappings now reach containers and composable nodes too.
- **Visible:** substitutions follow `launch`'s grammar: quoted arguments
  lose their quotes, `\$` escapes, every substitution checks its arity, and
  `var` with a default, `find-exec`, `exec-in-pkg`, `file-content`,
  `equals`/`not-equals`/`not`/`and`/`or`/`any`/`all`, `if`, `param` and
  `launch_log_dir` are implemented. `$(eval)` returns Python's `str()`
  (`True`, not `true`); `$(command)` fails on any non-zero exit, honours
  `on_stderr` only for stderr, and no longer trims its output; `$(anon)` uses
  stock's name format and returns one name per argument.
- **Visible:** parameter values are typed as `launch_ros` types them. `type=`
  is honoured (`type="str"` on `1.0` stays a string), `value-sep` and nested
  `<param>` work, a quoted value (`'5'`) is the string inside, and a YAML
  launch file's native lists, booleans and nested `param:` are kept. A
  float written in exponent form (`1e-6`) is carried as `1.0e-6` so it
  re-types as a float.
- **Visible:** `args`, `ros_args` and `<executable cmd>` are split with
  `shlex` the way `ExecuteProcess` splits them, so quoted arguments survive
  and an executable's command is no longer one argv element.
- **Visible:** `if`/`unless` accept `true`/`1`/`false`/`0` (any case) and
  nothing else, as `launch` does; `yes`/`on` used to be true and a typo
  silently false. `if` with `unless` is an error.
- **Visible:** `<arg>` performs its default when declared and checks
  `<choice>`s; `<let>` errors on an unresolvable value instead of storing
  the raw text. `<group forwarding="false">` with `<keep>` (YAML: `keep:`)
  is implemented. Containers take their own `<param>`/`<remap>`/`<env>` and
  the global parameters, remaps and environment; a composable takes the
  global remaps. A YAML node's `env:` is honoured.
- The Python half's C ABI moves to **7**: `play_launch_py_exec` takes an
  include callback and exchanges the launch-context state at each include
  and at the end. A v6 pyexec object is refused by the loader by version.
- Nodes from an included YAML launch file are attributed to that file's
  scope, not to the includer's. A self-include through YAML is now caught as
  a circular include rather than recursing until the stack overflows.

## 0.14.0 - 2026-10-10

Phase 85, the structural items (`docs/roadmap/phase-85-what-the-island-left-open.md`).
ros-launch-manifest moves from v0.1.48 to v0.1.49 (an on-demand
publisher, a timer's release jitter, the `rlm:` grammar header; its crates
are now 0.1.8). Upgrading from 0.13.1: a contract that declares
`max_transport` on a guard edge now sees its routes grow by it (read
"Visible" below before moving a CI pin); a reader of `--export-graph`
must accept schema version 2; a `rlm:` header newer than this release is
refused (exit 3).

- **Visible:** a hazard's reaction route charges the guard edge's link
  (`max_transport` on the detecting subscriber, else its topic's), once,
  and not after a window's deadline (I1). A contract that states one sees
  its ROUTE and TOTAL grow by it: the Autoware Safety Island's routes
  grow by its 57 ms until its `call_mrm` drops to 149. `--explain` says
  where the link is charged, and `declared-not-charged` keeps only the
  declarations on no guard edge.
- A timer's `jitter:` is charged where a tick is waited for: the reaction
  walk's sampling hop and `window-expiry`'s notice (D1).
- `on_demand: true` on a publisher: no rate in the model, so no runtime
  rate monitor; `rate-hierarchy` refuses a rate required of it across
  scopes (D3).
- A contract whose `rlm:` header names a newer grammar is refused before
  its body is read, naming both releases (exit 3) (D5).
- **Visible:** `--export-graph` schema version 2: services, externals,
  detectors, path triggers and safe states, hazards, functions and modes;
  a node path's `input` is its effective trigger's inputs (I6). A reader
  that required `version == 1` must accept 2.

- A contract declaring an action with a client and no server anywhere is
  an error again: the cross-scope `dangling-entity` loop covered topics
  and services and dropped the per-manifest action check it replaced
  (#0059); phase 78's gate now runs for real (#0060).

### Run

- `play_launch run` exits on SIGTERM or Ctrl-C instead of hanging until
  SIGKILL: the first signal pulls every shutdown lever (`initiate_shutdown`,
  as `up` does) and the actors are shut down after the loop (#0061). Under
  systemd a run no longer waits out `TimeoutStopSec`.

### A crashed composable can be reloaded (`--composable-respawn`)

Under `--container-mode isolated` each composable is its own process, and one
that crashed used to stay `Failed` while its container, its siblings and the
web UI stayed up — a stack that looked healthy with, say, its planner dead.

- `--composable-respawn <off|inherit|on-crash>` (config
  `composable_node_loading.composable_respawn`), **default `off`**, so nothing
  changes unless asked. `inherit` reloads only under a `respawn="true"`
  container (composables have no respawn attribute of their own); `on-crash`
  always. The first reload waits the container's `respawn_delay`.
- Bounded: exponential backoff, and more than
  `composable_respawn_max_restarts` (5) crashes within
  `composable_respawn_window_secs` (300) leaves it `Failed` with an error line.
- The reload goes through the same path as `POST /api/nodes/<id>/load`, on the
  control socket and the LoadNode service alike. Previously `on-crash` worked
  only over the socket, and missed a crash that the ComponentEvent reported
  first.
- `/api/nodes` carries `restart_count` for composables (shown on the web UI
  card); SSE emits `composable_respawning`.
- `--disable-respawn` now also turns composable respawn off.

### Parser

- `<node_container respawn= respawn_delay=>` is carried by the Rust parser
  (it was accepted and dropped; the Python dump always carried it). A
  container declared `respawn="true"` now respawns under the default parser.

## 0.13.1 - 2026-10-06

Phase 85 "cheap first": what the Autoware Safety Island's CI needed from
`check`. User guide: `docs/guide/check-in-ci.md`. ros-launch-manifest
moves from v0.1.47 to v0.1.48 (a `/` in an endpoint key is refused;
suggestions read the key's shape; every unknown key reported at once).
Upgrading from 0.13.0 needs no change to a contract; a script that
compared `check`'s exit code with 1 for a refusal must accept 3.

- `--version` names the build: `play_launch 0.13.0 (v0.13.0-9-g<sha>, rlm
  v0.1.47)`, the git describe of the tree it was built from and the
  ros-launch-manifest tag it reads (I2).
- A contract refusal (`error[manifest-parse]`) ends with a line naming
  the checker and its rlm tag, saying the grammar may be newer than the
  binary (I3).
- **Visible:** a refused contract now exits **3**, not 1 (I4). A script
  that treated any non-zero `check` as "the contract has errors" is
  unaffected; one that compared with 1 for a refusal must accept 3.
- `check --expect <rule-id>` (repeatable): exit 0 only on exactly the
  expected errors, for negative tests (I4).
- **Visible:** no ANSI colour unless the stream is a terminal, and never
  with `NO_COLOR`; ASCII-only output (`->`, `--`, `-`/`|`/`+`) through a
  pipe or with `--ascii`; `--width N` wraps long lines; a load error is
  printed once (I5). A test or script that grepped `check`'s piped
  output for U+2192 or an em dash now sees `->` / `--`.
- `info[declared-not-charged]` for each `max_transport` the
  fault-reaction arithmetic does not charge yet (I7).
- `warning[endpoint-unwired]` for a `sub:`/`pub:` endpoint no topic wires
  (I8).

## 0.13.0 - 2026-09-29

Forty-six commits over 0.12.0. The headline is phases 83 and 84, asked for
by the Autoware Safety Island's takeover demo: a contract can now state a
takeover (a fault by value, a rung the system waits in and leaves, the
driver's answer, a settle that follows the speed), the checker refuses one
that cannot hold, and the observer sees a reaction that happens off the
host. Around them: phase 82 (a detector counts only for the fault classes
it can see), a fault reaction walked across a service, `play_launch
contract capture`, interception on `run`, and a sweep of the issue tracker
(#0031, #0034 to #0058). ros-launch-manifest moves from v0.1.37 to v0.1.47.

Upgrading from 0.12.0 needs no change to a launch file or a platform file.
A contract 0.12.0 accepted can now fail `check`, on purpose, in the cases
named under "Visible" below; read them before moving a CI pin. A contract
using the phase-83 keys is refused by 0.12.0 ("unknown key"), so a project
that writes them needs 0.13.0.

### A takeover the contract can state (phase 83)

rlm v0.1.46 adds five keys, each with the rule that reads it; every new
message starts with the contract's file and line.

| key | where | rules |
|---|---|---|
| `when` | hazard; function `{ of, when }` | `when-requires-reported`, `when-field-unknown` |
| `window` | mode: `10s` or `{ duration, param: <node>.<parameter> }` | `ladder-window-floor`, `window-param`, `window-unbound` |
| `exit` | windowed mode: `{ on: <function>, to: <mode> }` | `mode-exit-target`, `mode-exit-unwired` |
| `entry_speed` | hazard, m/s | `settle-entry-missing` |
| `settle` | safe_state: a duration, or `{ decel, jerk }` parameters | `settle-derived`, `settle-param-unresolved`, `settle-conflict` |

- `when-field-unknown` resolves the topic's `.msg` through
  `AMENT_PREFIX_PATH` and follows a dotted field; an unresolvable type is a
  warning, so the checker still needs no ROS install.
- `window-param` and the settle rules read the resolved LAUNCH parameter
  values, in ROS's precedence (`ManifestIndex.launch_params`), which the
  checker never had before.
- A derived settle is `v_r = a^2/(2j)`, then `sqrt(2 v0 / j)` or
  `a/j + (v0 - v_r)/a`: 2033.33 ms from 3.0 m/s, 2525.33 ms from 4.23 m/s at
  a = 2.5, j = 1.5. `settle-derived` prints the arithmetic.
- `ladder-rung-budget` is cumulative: each windowed rung passed on the way
  is charged its route and its window.
- An `exit` on a rung with no window is a parse error, not a rule.
- `check --explain` without a scheduling platform file now prints the
  fault-reaction arithmetic, one row per (hazard, rung): DETECT, WINDOWS,
  ROUTE, SETTLE, TOTAL, FTTI, SLACK, and each skipped rung with its reason.

Fixes that came with it:

- Ladder selection is per hazard (F1, #0057). A reported fault removes the
  value functions on its topic; an omission, late or loss fault removes both
  kinds. A rung that needs a removed function is skipped and not charged.
- A safe state commanded upstream (a velocity limit the planner carries)
  keeps its settle at the planner hop.
- An off-host sink is observed at its first host take (F2, #0058), in the
  live observer and in `measure`. A sink no host process publishes is judged
  by its host `Take`s and marked `"observed_at":"take"` in
  `runtime_violations.jsonl`; a host-published sink never is. The observer's
  settle for a braking profile is the checker's derived number.

### A window is a least time (phase 84)

rlm v0.1.47 changes the text only: a windowed rung lasts AT LEAST its
`duration`, and the rung below starts no sooner than the deadline and no
later than its own route after it. The late notice of the deadline (the
owner's tick) is the first hop of the route below, never a second charge.
No TOTAL moves.

- New rule `window-expiry`. The window's owner is the node its `param:`
  names, and its clock is its slowest timer path publishing the rung's
  output. Error if a rung charged the window has a route that does not start
  at the owner, or charges that first hop less than the owner's period;
  warning, once per window, if the owner declares no such timer.
- `check --explain` prints `window >=`, where the notice is charged, and per
  window the interval the rung ends in ("lasts at least 10000.00ms once on,
  and ends within 10110.00ms").

### What a detector may see (phase 82, #0046)

The FDTI covers every fault class a hazard claims: the slowest claimed class,
each the fastest mechanism that counts for it. An omitted `on:` claims every
class a detector can observe, so leaving the key out never reads faster than
naming the slowest class. `max_age` counts toward `omission` only when
`on_violation.mechanism` is `diagnostics` or `application`. `on:` takes a
list (`on: [omission, late]`). `hazard-unguarded` names only mechanisms that
count for the class it reports, and never recommends `min_rate_hz`.

### The fault-reaction walk

- A reaction crosses a service: a path whose output names a `cli:` endpoint
  hands it to the servers, and a server path triggered by its `srv:` carries
  it on. The hazard's criticality now reaches the node that acts, not only
  the one that notices.
- A server that latches the request and acts on its own timer, and a
  `state: true` subscriber past the guard, are sampling hops charged one
  period (`.../apply_brake (+33.33ms sampling)`).

### New and wired

- `play_launch contract capture` writes a first contract from a run bundle
  (#0044): structure and types only, absolute FQN keys, no requirement it
  cannot observe, and every refusal listed with its reason.
  `scripts/capture_manifest.py` is gone.
- `run --interception on` records a bundle `measure` can read (#0053).
- `endpoints.tsv` has a sixth column, the message type (#0047). Readers
  accept five or six columns.
- `just check` gains `check-rt-docs` (#0036) and `check-issue-index`.

### Visible: what now fails or refuses

- `check` summary: a manifest with a cross-scope error is counted "with
  errors". It used to print "1 clean, 0 with errors (4 errors, ...)" while
  exiting 1. The exit code is unchanged.
- `node-identity-unknown` (error, #0048): a contract key naming a node the
  launch tree does not have. It used to resolve to a plausible FQN that named
  nothing, and `check` reported clean. Action refs are reconciled the same
  way now (#0055).
- `run --enforce-rules <mode>` typed explicitly is refused (#0045): `run`
  has no contract to enforce. The default still runs.
- `--enforce-rules strict` with the interception library missing refuses to
  start (#0031); `warn` warns.
- A composable's scheduling tier under `--container-mode observable|stock`
  is warned about before spawn and refused under `--sched-apply strict`
  (#0035); `run_info.json` records the unapplied set.
- Phase 82's detection interval can be longer than 0.12.0's for a hazard
  with no `on:` or a `max_age` under `mechanism: qos`.
- The Autoware fixture's `comfortable_stop` rung is skipped for
  `mode_unavailable`, not failed (F1 reverses phase 75's headline).

### Parser

- `$(filename)` is the launch file's absolute path, as ROS 2 defines
  `ThisLaunchFile` (#0041); it was the basename. `ThisLaunchFile()` in a
  `.launch.py` no longer reaches the record as `$(this-launch-file)`.
- `$(dirname)` and `$(filename)` resolve inside what a `.launch.py` captures
  (#0034 residual): parameter values, arguments, remappings and
  parameter-file paths, which were stored unresolved and so never loaded.
- The IR builder records a dropped action, including inside an include
  (#0049).

### Fixed

- The rate-contradiction scan against a legacy `system.toml` reads declared
  rates again (#0056); phase 78 had silently emptied it.
- One derivation of the transport precedence (#0052, #0042): a
  subscriber's `max_transport` reaches the model, and the resolver calls
  rlm's `TopicView` instead of keeping a second copy.
- `just build` works on a clean checkout: the dead WASM crates are deleted,
  `cargo-ament-build>=0.1.11` accepts edition 2024, and layer 2 carries
  `COLCON_IGNORE`.
- The pyexec parallel-test flake (#0050) and the integration suite's bare
  spawns (#0051).

## 0.12.0 - 2026-09-22

Eleven commits over 0.11.0, in two phases. Phase 78 moves the derivation of
the scheduler's input out of this repository: the mapper's facts (a node's
rate, deadline, effective criticality, paths and chains) are derived from the
resolved model by ros-launch-manifest's new `derive` crate, the same function
nano-ros hands its RTOS realizer, and the private copy `sched_derive.rs` had
carried since Phase 41 is deleted. Phase 79 W1 to W3 make `--enforce-rules`
a gate that measures something: the documented default enforced nothing, a
strict run ended on the first `/rosout` warning, and a strict violation left
the nodes running. Two smaller parser fixes ride along.

Upgrading from 0.11.0 needs no change to a launch file, a contract or a
platform file. Read the two visible changes below if a consumer reads the
model's scope-scoped keys or a node's only rate fact is a promise.

### One derivation, two consumers (phase 78 W1 to W3)

The ros-launch-manifest pins move from v0.1.36 to v0.1.37 (types, check,
sched, model) and `ros-launch-manifest-derive` joins them. The model now
carries every fact the checker resolves per entity, lowered additively by
`model_builder::path_contract`: `PathContract.trigger` as the effective
trigger of every kind (a timer with its rate; `once`, `spontaneous` and
unclassified paths as themselves, where they used to collapse to `input: []`
and read as periodic), `sync` and `min_latency_ms`, `SubContract.buffer` for
a `state: true` subscription, `Contracts.severity_levels`, and
`Contracts.node_criticality`, the effective value phase 72 computes (the
hazard bucket where one reaches the node, the label where none does).
`NodeInstance.criticality` stays the advisory label. A model written by
0.11.0 still loads; its paths read as unclassified and rank nothing, which
is the deliberate answer to a stale model.

`derive_sched_plan` builds that model and hands it to
`ros_launch_manifest_derive::mapper_input_from_model` with the platform
file's per-node `budget` as `DeriveFacts::node_exec_ms`. `check --sched`,
`resolve --sched` and `launch --sched` all derive there, so all three give
the mapper the object nano-ros gives its realizer. W2 held the old
derivation and the crate against each other on every contract fixture (13
launches) before W3 deleted the copy: `mapper_input_from_dump`,
`extract_paths`, `extract_rate_hz`, `extract_path_facts`,
`extract_criticality`, `claims_concurrency`, `resolve_chains_derived`,
`budget_us_for` and `push_segment_node`, 571 lines. `mapper_input_via_model`
is the one entry. `manifest_graph`'s route stays, because the checker's
cross-scope rules (`scope-budget`, the sampling-cost rule) still walk it.
The plan the crate makes of every fixture launch is pinned byte for byte in
`resolve/snapshots/contract_fixtures.ranked_plans.txt`, and
`contract_derived_chain`'s section is asserted to be rlm's own snapshot
verbatim. `check --sched --explain` on `contract_derived_chain` and
`rt_workspace` is byte-identical to 0.11.0's.

Two rules the copy applied differently were resolved in the crate's favour: a
node's budget reaches a chain boundary only on a one-path node, as it already
reached a path; and a hazard that buckets to the no-requirement level leaves
the advisory label standing instead of removing it. `MapperNode::scope` keeps
the namespace the `.toml` bridge's `manual` mapper matches on; the crate
copies the model's file-scope key, and `mapper_input_via_model` corrects it
until the crate carries the namespace.

### Visible: scope-scoped model keys are `<scope id>/<name>`

The one change in the emitted model. Scope paths, hazards, functions, modes
and the references between them (a hazard's reaction, a mode's requires,
fallback and reaction) are keyed `bringup.launch.xml/points_to_cmd`, the
shape the model documents and the derive crate splits at the last `/`. This
resolver used to write `/bringup.launch.xml/points_to_cmd` through `fqn`, and
a consumer that split it found no scope and resolved no chain. A reader that
matched the old spelling must drop the leading slash; `resolve_merge`'s
assertion is inverted to match.

### Visible: `rate_hz` is a timer's rate, never a promise

`MapperNode.rate_hz` is the fastest timer trigger among the node's paths and
nothing else. A topic's `rate_hz` and a publisher's `min_rate_hz` stay in the
contract and the model as promises: `measure` and the runtime monitors read
them, `rate-mismatch` and `min-rate-mismatch` still warn when they disagree
with the timers, `derivable-rate` and `derivable-min-rate` stay infos. The
old derivation took the maximum over the topic's authored rate, the graph's
propagated rate and the publisher's promise, so a node two hops downstream of
the only timer ranked as if it had a period. Under `rate_monotonic` a node
whose only rate fact is a promise now lands on the default tier, where
`chain_aware` already put it. On the fixtures and the safety-island model
the schedule is unchanged, because every promise there equals the timer it
was copied from.

### Runtime enforcement is a gate (phase 79 W1 to W3)

- `--enforce-rules` implies interception (#0031). LD_PRELOAD interception
  is the rule engine's only event source and could only be switched on from
  the `--config` YAML, so the documented `warn` default observed nothing and
  a `strict` CI gate passed green on it. `interception.enabled` is now
  tristate; the mode implies it when the config does not decide, `up` logs
  which input decided ("Interception: enabled, implied by --enforce-rules
  Warn"), and `--interception on|off` switches it without a config file. An
  explicit `enabled: false` under `strict` refuses to start rather than pass
  with no measurement; under `warn` the run warns once that no rule can
  fire.
- Strict mode trips at a severity threshold, error by default (#0032). It
  used to end the run on the first violation of any severity, in practice
  the `graph-deviation-runtime` warning every node's `/rosout` publisher
  raises 57 ms in, before the error the contract was written for could
  collect its window. `--strict-on warning|error` sets the threshold;
  warnings are logged, written to `runtime_violations.jsonl` and counted as
  before. `/rosout`, `/rosout_agg` and `/parameter_events` are implicitly
  external, so graph deviation reports only topics an author could have
  declared. The exit error names the first violation that crossed the
  threshold ("runtime contract violated by rate-hierarchy-runtime on
  /pure_test/chatter").
- A strict violation tears the run down and exits non-zero (#0033). The
  strict watcher sent the shutdown watch channel only, one of the three
  steps the signal path sends, so the actors waited for a SIGTERM nobody
  sent and the supervisor hung with its nodes still driving.
  `signal_handler::initiate_shutdown` is now the one teardown, shared by
  Ctrl-C, `--on-startup-failure exit`, the `on_exit=Shutdown()` hook and
  the watcher; `play()` returns an error so the process exits non-zero; and
  a Running-state shutdown signals the pid itself (SIGTERM, five seconds,
  SIGKILL) instead of assuming someone else did. Pinned end to end: a 1 Hz
  talker against `min_rate_hz: 1000` under `strict` exits non-zero, names
  the violation, and leaves no node pid alive.

### Parser fixes

- `$(dirname)` is absolute, the way `ros2 launch` resolves it (#0034). A
  bare `f.launch.xml` gave `""` and `./f.launch.xml` gave `"."`, so
  `$(dirname)/../config/x.yaml` failed the parse or resolved against the
  cwd. Every frontend now absolutizes the current file with `abspath`
  semantics (symlinks kept, so `--symlink-install` trees resolve in
  `install/`); the Python frontend, which never set a current file, sets and
  restores it around execution so `ThisLaunchFileDir()` works from a root
  `.launch.py`.
- The parser's `ir` feature compiles again (#0040), and `just test-ir` runs
  its 43 tests under `just test-all` so it cannot rot unnoticed a second
  time.

## 0.11.0 — 2026-09-16

Seven commits over 0.10.0, and all of them are `<timer>`. A launch `<timer>`
used to delete its own subtree at parse time; once that was fixed it still
started every delayed member at once. So a launch tree whose bring-up order is
expressed as a stagger came up in the wrong order — on this repository's own
nav2 bringup, ten of seventeen nodes, including the three lifecycle managers
whose 3 s / 6 s / 11 s spacing is the entire reason the tree works — and
`check` called that clean. `<timer>` is now carried end to end: parsed on the
XML, YAML and Python frontends, honoured at spawn for nodes, containers and
composables alike, and a delay this parser cannot attribute fails `check` by
name instead of vanishing.

Upgrading from 0.10.0 needs no changes to a launch file. Read the breaking
section if you point CI at `check`.

### Breaking: a dropped action fails `check`

An action the parser does not implement used to be a `log::warn!` and exit 0.
It is a `dropped_actions` value on the record now, and `check` exits non-zero
on it. `--allow-unsupported-actions` downgrades it to a warning for a tree that
knowingly uses such an action; it never hides the finding. The gate runs before
the manifest load, because the no-manifest path returns `Ok(0)` early and that
is precisely the route `timer` took.

This can turn a green CI gate red, which is the point: the old exit 0 was
reported against a launch file the checker had mostly thrown away. The minimal
`<timer>` case resolved to one node instead of two, a real 17-node tree to 7,
and `check` passed on both.

### `<timer>` reaches the runtime

The parser records what a timer adds as `start_delay_secs` on every member its
body produced, after the fact rather than by threading a current delay through
each record constructor — which is what lets `<include>`, `<node_container>`
and the capture-based paths inherit it with no second implementation to keep in
sync. Nested timers accumulate, matching ROS 2, where the inner timer starts
when the outer fires. `period` takes substitutions. A timer does not scope its
body, because `TimerAction` is not a `GroupAction`.

`up` then waits the delay out. Two choices in `execution::start_delay` are
load-bearing:

- **It is not a gate in `startup_governor`.** That module's gates are policy —
  a memory floor, a runnable ceiling, a concurrency limit — and each has a
  deliberate bypass so a launch degrades rather than deadlocks. A `<timer>` is
  the launch file's semantics: bypassing it under memory pressure is not a
  degraded start, it is the wrong start. A member waits its deadline first and
  asks for admission second, so it holds no concurrency permit while waiting,
  and a member that is both delayed and in a later `startup.order` stage starts
  when both say it may.
- **The deadline is an absolute instant** taken once per launch, not a duration
  slept inside each actor. ROS measures a `TimerAction` from the start of the
  launch, so two nodes under one `<timer period="6.0">` must start together
  however much bookkeeping separated their construction. A duration would bias
  every delay by exactly the startup cost it is meant to be independent of, and
  would make each respawn of a delayed node wait the delay again; a deadline in
  the past costs nothing.

Requires `ros-launch-manifest` v0.1.36, which adds `NodeInstance::
start_delay_secs` (additive, skipped when absent). `commands/run.rs`, which had
not compiled since `dropped_actions` and `start_delay_secs` were added, builds
both by hand and is fixed with them empty — `run` has no launch file.

### A composable node under a `<timer>`

A `<timer>` around a `<composable_node>` has no process to defer: the composable
is loaded into a container that is already running. The deferral therefore sits
where the load is decided, in the container actor's composable supervisor.
`ComposableNodeMetadata` gains `start_after`, an absolute instant from the same
launch epoch as every node and container, and `select_auto_loads` splits the
auto-loadable composables into those due now and those a timer still holds.
Held entries keep their `Unloaded` state — "container running, load not
attempted" was already the exact truth — and one `select!` arm sleeps to the
earliest deadline still holding something back and runs the same pass again, so
one arm covers any number of deadlines with no state carried between them.

The wake-up is a `sleep_until` rather than a check on the existing 5 s
reconciliation tick: rounding a `<timer period="3.0">` up to a period chosen
for liveness sweeps would make the delay this runtime's number rather than the
launch file's. A container restart is free, because the whole auto-load pass
runs again on respawn.

The cases compose. A `<timer>` around the `<node_container>` delays the process
and its composables ride along; a `<timer>` around one `<composable_node>`
delays that load alone, while the container and its other composables come up
meanwhile. `model_builder` says nothing about a `<timer>` any more — that
diagnostic was true for exactly as long as this case was missing.

### A Python `TimerAction`'s delay, by object identity

A `.launch.py` timer's children were modelled and its delay was not, so the
record looked right and everything started at once. 0.10.0 called this
unrecoverable, reasoning that the only handle is capture order — assume a
timer's children are the last N captures — which breaks the moment a node is
built outside the argument list and passed in by name.

That is right about capture order and wrong that capture order is the only
handle: `TimerAction.__new__` is handed the actual mock objects. Each capturing
mock (`Node`, `LifecycleNode`, `ComposableNodeContainer`, `LoadComposableNodes`)
now takes a mark around its own capture call and stores the index span it
appended — the traverser's own argument, scoped to one constructor, where
nothing else can run in between. The timer walks its `actions` by identity,
through `GroupAction`, nested timers, helper functions and plain lists, and
stamps exactly those. `visit_entity` descends into a timer, so an
`OpaqueFunction` under one executes and whatever it captures is stamped too;
those nodes used to be missing from the model outright. `launch_ros`'s
`RosTimer` gets the same treatment — it discarded its period with no diagnostic
at all, and a non-float period raised `TypeError` and failed the file.

Four shapes still cannot be attributed and are named rather than guessed at:
one action object in two unrelated timers, or in a timer and started directly
(`ros2 launch` starts it twice, the model holds it once); a period that is not
a number when the file is read; and a child this parser cannot see into, such
as an `IncludeLaunchDescription`. Each names the nodes that lost a delay and
what the file should do instead, and `check` refuses on them.

Measured on a `demo_nodes_cpp` file shaped so any order-based rule gets it
backwards — the delayed node is captured first. Real `ros2 launch` starts the
three at +0.00 / +3.91 / +4.98 s; the model now says `None` / 4.0 / 5.0 with no
dropped actions, where before it said `None` / `None` / `None` and reported
three discarded delays. Loader ABI stays at 6. Analysis, including what remains
unsound, in `docs/design/python-timer-delay-attribution.md`.

### Fixed: the wheel's entry point forwards signals

`play_launch` from the wheel is a Python wrapper that spawns the Rust binary
and waits. It assumed signal delivery reached the binary on its own, which its
comment asserted as fact: "Ctrl-C delivers SIGINT to the whole foreground
process group". That is a terminal behaviour, not a general one. Under systemd,
`KillMode=mixed` — the default for a simple service — signals only the MainPID,
which is the wrapper. Nothing was forwarded, the Rust binary never learned it
should shut down, and the unit sat until `TimeoutStopSec` and was SIGKILLed.

Measured on an aarch64 robot running the launcher as a systemd user service:
every `systemctl --user stop` took the full 90 s and the nodes were killed
rather than asked to exit. For a vehicle that means skipping the shutdown path
that stops its motors.

SIGINT, SIGTERM and SIGHUP are now forwarded with `proc.send_signal()`,
handlers restored afterwards, and `ProcessLookupError` swallowed for a child
already gone. Forwarding is idempotent with group delivery: in a terminal the
binary receives the signal twice, and its staged shutdown already treats a
repeat as force-terminate, which is what a second Ctrl-C means. Installing a
handler is skipped where the platform or thread disallows it rather than
failing the run.

### Two places this parser accepts more than `ros2 launch`

Both run the dangerous way round for a drop-in replacement — a file that
`resolve`, `dump` and `check` all accept can still fail under `ros2 launch` —
and both are documented rather than changed.

- **`respawn_delay` with a substitution.** ROS 2's XML frontend parses it
  eagerly as a float, so a substitution reaches `float()` as a `Substitution`
  and the launch dies at start-up with `TypeError: '<' not supported between
  instances of 'str' and 'float'`. This parser evaluates first and converts
  afterwards. Found while migrating a robot's launch tree, where the file
  dumped seventeen nodes cleanly and then failed to start.
- **A lazily-evaluated timer period.** `TimerAction` resolves `period` when the
  timer fires, not when the launch description is built. If it is a
  substitution defined by an `<arg>` in an included file, that scope has
  usually been popped by then and `_wait_to_fire_event()` raises
  `SubstitutionFailure`; asyncio swallows it, `ros2 launch` reports success,
  and the children never start. This parser models them as present, which a
  static model cannot do better — but it means `dump` and `check` agreeing is
  not evidence the nodes will start.

## 0.10.0 — 2026-09-11

172 commits over 0.9.0. Four themes. The
contract vocabulary stops carrying consequences — a route, a rate, a deadline
and a criticality are now derived from the facts a contract states, and the
copies people used to write by hand are refused. A contract can say what
happens when a requirement is violated, and how fast, and the running system
is watched against it. The topic graph is read off the launch file's own
remaps, so a system with no contracts still has one to check. And a
container's resource and lifecycle behaviour becomes something you choose
rather than inherit.

Manifest crate `v0.1.11` → `v0.1.35`. `just test-all` green: 418 parser,
325 play_launch, 199 resolver, 165 integration.

### Breaking: contract spellings that are now errors

A contract still using any of these fails to parse with a message naming the
replacement; models written by earlier releases still load.

- **`chains:` / `segments:` / `via:`** — a route is derived, never written. State
  the requirement as a top-level `paths.<name>` with `trigger: { input: [...] }`,
  `output: [...]` and `max_latency:`; the route between the two ends comes from
  the nodes' own `trigger`/`output` facts. `chain-link`, `chain-budget`,
  `chain-shape` and `chain-sampling-feasibility` are replaced by `scope-budget`
  and `scope-sampling-feasibility`. The guide (`docs/guide/rt-scheduling.md`
  §1.7) shows the migration.
- **The nine `_ms` spellings** (`max_latency_ms`, `max_age_ms`, `jitter_ms`,
  `lifespan_ms`, `max_interval_ms`, `max_response_ms`, `max_transport_ms`,
  `timeout_ms`, `tolerance_ms`) — units live on the value:
  `max_latency: 12ms`. A bare number has no unit and is refused too.
- **Unknown keys are errors.** The parser had no unknown-key rejection
  anywhere: `max_latencyy: 5ms` silently deleted a budget, and `rate_hzz: 100`
  deleted the very declaration whose diagnostic would have pointed at the
  typo, while `check` reported `1 clean`. Measured across 42 contract files
  before choosing a hard error: exactly one key was dead. A "did you mean"
  suggestion is budgeted by key length, so `min_latency`/`max_latency` and
  `pub`/`sub` are never confused for each other.
- **Wrong types are errors.** `max_count: 5` as an integer, `rate_hz: "100"`
  as a string, `lifecycle: "true"`, a bare-scalar `output:` — each used to
  delete the declaration in silence. A quoted number gets its own wording.
- **Retired as write-only**, each parsed and copied and read by nothing:
  `semantics: age` on a chain (nothing ever branched on it), an endpoint's
  `jitter` (jitter is a path spread, `paths.<n>.max_jitter`), `exclude_patterns`
  (three mentions in the codebase, suppressed nothing; `external:` is the read
  way) and `correlation` (`sync:` present or absent is the same statement).
- **`criticality` is closed** to `high | medium | low`; `urgent` used to
  schedule a node as if nothing had been declared, via a debug log.
- A manifest that fails to parse now **fails `check`** (exit 1, no model
  emitted). It used to be a `warn!` that dropped the file whole and left every
  contract in it unchecked at exit 0.

### The route, the rates and the deadlines are derived

- **Topic rates propagate from timers.** A timer path publishes at its own
  rate; an input-triggered path at the SUM of its inputs' rates without
  `sync:` and the MIN with it. Any unknown contributor — `once`,
  `spontaneous`, an external publisher, a cycle — makes the answer `Unknown`
  with a reason, never zero. `rate-mismatch` (warning) when the author's number
  disagrees, `derivable-rate` (info) when it agrees; the same for a
  publisher's `min_rate_hz` (`derivable-min-rate` / `min-rate-mismatch`).
  Measured on `rt_workspace`: eight of the file's nine copies of `100` were
  consequences of the one timer, and deleting them leaves the derived
  schedule byte-identical.
- **`srv.<e>.max_response` is a deadline** and joins scheduling; a node
  declaring only that used to get `SCHED_OTHER` priority 0.
  `response-blocking` (warning) rules out a 5 ms promise beside a 20 ms
  callback in the same mutually-exclusive group.
- **The contract grammar is one table.** `field_table.rs` (102 rows, 18
  contexts) is what the parser consults and what the manifest crate's
  `docs/format-reference.md` is generated from, with a test that fails on
  drift. Before, six of 66 fields appeared nowhere in the 1752-line
  specification.
- **Which fields are actually read.** `scripts/field_census.py` classifies
  every read of every contract field as transport or consuming and gates
  `just check` against a baseline that fails in both directions; 166 fields,
  163 consumed, 3 write-only kept for nano-ros.
  `scripts/derivation_census.py` counts how often an authored number agrees
  with the derived one (24 authored topic rates: 10 agree, 0 genuinely
  disagree, 11 underivable because an external publisher is the only source).
- **`rate-hierarchy` checks the upper bounds** (`pub.max_rate_hz ≥
  topic.rate_hz ≥ sub.max_rate_hz`); `qos-match` applies the DDS matrix to
  `liveliness` and `lease_duration`, cross-scope too; `jitter-range` checks
  `max_latency − min_latency > max_jitter` when both bounds are declared and
  reports an absent floor as unverifiable rather than zero.
- **`play_launch measure` produces the floor** (`min_latency`) beside the
  budget, and `just jitter` in `examples/rt_av_demo` verifies the jitter
  vocabulary on a running system whose true spread is known by construction
  (observed 6.03 ms against 6.0).

### Fault detection and reaction

The contract could say a rate must hold and not what happens when it does
not. ISO 26262's number is the fault-tolerant time interval, and its three
supervision kinds are the three things a contract already declares.

- **`hazards.<h>`** with `ftti`, `severity`, `guards` (composed `all_of`) and a
  closed `on: omission | late | loss | reported`; **`sub.<e>.on_violation:
  { on, reaction, within, mechanism }`** on the subscriber that detects; and
  **`paths.<p>.safe_state: { emits, settle }`** on the reaction path. FDTI
  (the fastest detector among a guard's subscribers that react) and FRTI (a
  walk over reaction edges plus the sink's settle) are derived;
  `fault-reaction-budget` names every term. Verified on `rt_av_demo` with the
  lidar killed mid-run: 104 ms observed against 107 derived. On Autoware's
  real MRM chain, 1.5.0's own parameter numbers derive 500 + 244 + 1200 =
  1944 ms — fits a 2 s interval, fails 1.5 s, and nothing performed that sum
  before. `check --emit diagnostics-params` prints `diagnostic_updater`
  parameters from declared bounds: the adoption path for a system with no
  hazard analysis.
- **Criticality is a consequence of the hazards.** A node that feeds, detects
  or reacts for a hazard takes its severity (max over hazards).
  `severity_levels:` declares the scale (default ISO 26262's
  `[QM, ASIL_A..ASIL_D]`). `derivable-criticality` / `criticality-mismatch`
  compare the label to the derivation; a node no hazard reaches keeps its
  label. `rt_av_demo`'s three labels all derive; schedule byte-identical.
- **The fault observer runs live.** The rule engine watches every hazard's
  guards and sinks on the interception stream — DDS liveliness/deadline events
  or a silence tick detect, a provenance-free sink publish is the reaction —
  and writes `hazard-detected` / `hazard-reaction` / `hazard-recovered` to
  `runtime_violations.jsonl` while the system runs. Live and post-hoc agree to
  0.00 ms on `just fault`.
- **The contract's QoS reaches the running node.** `qos.deadline`,
  `liveliness` and `lease_duration` become rclcpp `qos_overrides.*` parameters
  on the model, applied where the node opted in and verified by VALUE at
  startup. `just fault`: DDS reports the lapse 99.3 ms after the last publish,
  from a number in the contract, no watchdog code in the detection path.
- **Operational modes.** `functions.<f>` names a guard group; `modes.<m>`
  carries `requires`, an ordered `fallback` ladder, `reaction` and
  `overrides`. A hazard's `reaction:` may name a mode, and then the ladder is
  the reaction: `ladder-rung-budget` (each rung against the FTTI in its own
  right), `ladder-unterminated` (a last rung requiring something the hazard's
  own guards remove is not a floor), `mode-requires-unguarded`. The checker
  runs once per mode whose overrides differ and reports only what the mode
  introduces (`mode:<rule>`). Runtime: `mode 'driving': LOST — falling to
  'stopped'`. On Autoware, `comfortable_stop` is proved unable to cover a 2 s
  interval the emergency floor beneath it can.

### The topic graph the launch file already states

The Autoware model resolved to 119 nodes and **0 topics** — `structure.topics`
came only from contracts, while 62 nodes carried 371 remaps nothing read.
Every graph rule was computing over an empty graph and reporting clean.

- **Derived from remaps.** `~/input/…` / `~/output/…` and a bare
  `/diagnostics` give a direction; a contract always wins; undecidable remaps
  are counted, not guessed. Autoware: 0 → 110 topics, 114 edges, and a
  19-node ancestor closure for `vehicle_cmd_gate`.
- **Verified on a running system.** `interception/endpoints.tsv` records every
  publisher and subscription CREATED; `scripts/verify_graph.py`
  (`just verify-graph`) grades the model against it: **256 of 269 inferred
  edges confirmed, 0 contradicted**; the 13 misses are six services Autoware
  spells like publishers, four dangling remaps in its own launch files, three
  conditional endpoints. `check` no longer returns early at "No manifests
  found" when a derived graph exists, and the global graph now has vertices
  for derived nodes (it had 114 edges between 0 vertices).
- **The interceptor could not see a remap.** `expand_topic_name` applied
  remap rules through a symbol rcl does not export, so on every installation
  the un-remapped expansion was used: `frontier_summary.json`,
  `stats_summary.json`, the Chrome trace and `measure` all named remapped
  topics wrongly on any launch file that remaps. Replaced with
  `rcl_node_resolve_name`; a fixture with a remap now asserts the remapped
  name present AND the un-remapped one absent.

### The Python half is loaded at runtime, not linked

The shipped resolver no longer pins a CPython. The parser core is pyo3-free at
the source level; the Python half is a separate `cdylib`
(`libplay_launch_parser_pyexec.so`, stable ABI) that the driver discovers and
`dlopen`s against whatever interpreter the machine has, and a panic on either
side of the boundary is caught at the C ABI rather than aborting the loader's
process. The two halves version their protocol (**Python ABI 5** at this
release); a mismatched object is refused rather than answered wrong — which is
how three gaps were found and closed in-release: the caller's namespace stack
and the includes a `.launch.py` returns (composables in an Autoware stack
landed at `/component_state_monitor/…` instead of
`/system/component_state_monitor/…`), the global parameters (#0028), and the
declared arguments (#0030).

### Other fixes

- **`on_exit=Shutdown()` is honoured** (#0025). It was detected at dump time
  and discarded, so a required node's exit never ended the launch; one
  scenario-test interpreter was found still spinning 40 hours after its
  scenario passed. Handlers cross the dump and get the same teardown the
  signal path uses.
- **A `Node` with no package** — an absolute `executable`, which launch_ros
  allows — made the dump die with a bare `TypeError` (#0026). A package-less
  node is a raw executable and gets no `--ros-args` at all; an empty
  `--ros-args` section is trimmed for every node (`/bin/sleep 3600 --ros-args`
  exits 1).
- String array parameters kept their Python `repr` quotes.
- `external:` on a service is honoured, and a client-only tree is no longer
  refused.
- `--container-mode clone-vm` (hidden, experimental): `clone(CLONE_VM)` per
  composable, measured 12.8 points cheaper on the golf cart stack than
  `isolated`; not a supported mode yet.
- CI's `just check` step had failed on every push since 2026-08-29 (the
  field census wanted sibling checkouts the runner lacked) while build, tests
  and parity passed beneath it; it now reads the pinned manifest from cargo's
  checkout and CI provides nano-ros.


### The bundle records the launcher, and names a load shortfall (#0023)

Every run verb now writes `play_log/<ts>/play_launch.log` — a header with the
play_launch version, argv and config, then the launcher's own log at debug
level regardless of the terminal's `RUST_LOG` (about 30 KB a run) — plus
`run_info.json` and a copy of `--config`. A bundle from a failed launch can
now say why it failed; before, every witness line lived only in the terminal
that ran it. At startup-complete the launcher compares the composables each
container DECLARED against the ones confirmed loaded and reports a shortfall
as an error naming the container and every missing node; `all nodes ready` is
printed only when there is none. Also fixed: stall detection never fired for a
constructor that sleeps (zero CPU was read as "no sample yet").

### `run` works inside a systemd user scope (#0024)

`play_launch run` under `systemd-run --user --scope` failed at spawn with a
bare `Operation not permitted`. It was a race, not the scope: `run` wired its
web server to a throwaway shutdown channel, treated the server's immediate
exit as the end of the run, and reaped the process-group anchor while a node
was still being spawned — the child's `setpgid` then named a group that no
longer existed. The anchor now outlives every spawn, `run`'s web server uses
the run's real shutdown channel (so `run` has a working web UI and monitoring
again), and any child-side step that fails now names itself in the node's
`err` file and in the `Unable to start:` message.

### Required arguments are checked through the Python frontend too

A `.launch.py` on either side of an include is now held to the same rule as
XML and YAML: the include must pass every argument the included file declares
without a default, and a declaration that nothing set is refused with
launch's `Required launch argument 'x' (description: 'y') was not provided`.
Before, the replay of a Python `IncludeLaunchDescription` handed the parent's
whole scope over as if it were the include's own arguments, and the
`DeclareLaunchArgument` stand-in never raised. Declarations now cross the
loader boundary (`declared_arguments` in the captures), which is **Python
ABI 4 → 5**. A declaration inside an `OpaqueFunction` is not demanded at
include time, as in launch. (#0030)

### An include must pass the included file's required arguments

An `<include>` of a file that declares an `<arg>` without a default is refused
unless the include names that argument itself, with `launch`'s own message —
`Included launch description missing required argument 'x' (description: 'y'),
given: [...]`. The Rust parser used to take the value from the parent's scope,
which `ros2 launch` never does, so a launch file it resolved could fail under
the stock tool. Declarations under a condition and inside nested includes are
not demanded, as in launch. XML and YAML included files. (#0029)

### Global parameters reach `.launch.py` files under the Rust parser

An XML `<set_parameter>`, or a `SetParameter` returned by an earlier
`.launch.py`, is now visible to the next file's `OpaqueFunction` as
`launch_configurations['global_params']`. Since the Python half became a
`dlopen`ed object it ran each file in a context seeded from the request, and
the request never carried the global parameters — so Autoware's vehicle-info
loader ran, its parameters stayed behind, and every sensor pipeline that reads
`gp["rear_overhang"]` died with a `KeyError`, which made the Rust parser
unusable on an Autoware stack. **Python ABI 3 → 4**; a v3 object paired with
this loader is refused rather than answered wrong. (#0028)

### A contract's `params:` holds the launch to it

A node whose contract declares `params:` (nano-ros phase 446 W2) has its
launch parameter values checked at resolve time, and how a disagreement is
treated depends on how the value reached the node:

- **Undeclared name, addressed to the node by name** -- an inline `<param>`,
  a global parameter, or a parameter-file section keyed by the node's FQN or
  bare name: an **error**. Someone meant this node, so `upate_rate` is a typo.
- **Undeclared name, through a wildcard key** (`/**`, `/*`, `/**/foo`, any
  key with a `*`): a **warning** in `meta.diagnostics`
  (`param-undeclared: ...; the node ignores it`). rclcpp ignores an
  undeclared override, and shared files such as Autoware's
  `vehicle_info.param.yaml` are loaded into many nodes that each read a subset.
- **Declared name, wrong type**: an **error** whatever the key (an integer
  is not a double; the message suggests `5.0` for `5`).

`use_sim_time`, `start_type_description_service` and `qos_overrides.*` are
exempt. A node with no `params:` is not checked. A file value is attributed
to its section key and the launch file that loaded it; the model keeps a
parameter file's content, not its path.

`params: {}` (nano-ros phase 446 F1, manifest `v0.1.35`) says the node
declares no parameters, and it reaches the model as an empty entry,
`node_params: { /<fqn>: {} }`, where a missing `params:` still gives no
entry. Every launch value for such a node is undeclared under the rules
above: by name an error, through a wildcard key a warning.



### Contracts state facts and requirements, never consequences

A contract says what the code does and what it must achieve; anything
computable from those is derived. Measured on `tests/fixtures/rt_workspace`,
the number 100 appeared **nine times** in a three-node contract — once as the
fact, three times as topic rates propagating from it, five as identical
`min_rate_hz` — plus five lines of `segments:` restating a route the graph
already defines.

**New vocabulary**, all optional (the retirements are listed under
"Breaking" above; every contract that used none of the retired spellings
resolves to a byte-identical model):

- `paths.<n>.max_jitter` and `min_latency` — jitter is a *spread*, and it is
  the one requirement that needs a best case as well as a worst one.
- `paths.<n>.miss` — deadline-miss tolerance (weakly-hard `n / w`) and
  handling (`continue` | `skip_next` | `abort`), kept as two independent
  things.
- `nodes.<n>.concurrency.exclusive` — which of a node's paths may not run
  concurrently. **Absent means every path serialises**, which is what both
  `rclcpp` and nano-ros already default to, so nothing is written unless an
  author claims *more* concurrency than the safe answer. Callback groups are
  derived from it, never authored.
- QoS `deadline` and `lease_duration` — ROS 2 supports eight QoS policies and
  this vocabulary modelled six. The two missing were exactly the
  runtime-enforced timing contracts.

**Two silent arithmetic defects fixed.** A node with two causal outputs was
charged the maximum over *all* its paths on every route, including routes that
never touched the expensive one — a route costing 20+10 ms was billed 45 ms,
and 110 ms when an unrelated sibling path was raised to 100 ms. And a scope
path omitted the sampling cost of any clock boundary it crossed: on
`rt_workspace` that is 10 ms of 25 ms, the part no priority assignment can
remove. Both were silent; neither had a diagnostic.

**Six write-only fields now have rules that can reject them** —
`jitter`, `lifespan`, and the sync window (`tolerance`, `max_interval`,
`timeout`) had a model copy, a merge check and a deprecation lint between them
and nothing that could fail. New rules: `jitter-feasibility`, `lifespan-age`,
`sync-budget`, `concurrency-decl`, `path-exclusion`.

**The mapper acts on it**, and two of its jobs are refusals rather than
derivations: a node that declares its callbacks may run concurrently gets no
`SCHED_DEADLINE` reservation (a reservation is per-thread, and the
thread-group leader cannot cover callbacks that may run elsewhere), and a
`miss.action` Linux cannot enforce is reported rather than silently downgraded
to what CBS happens to do. `SCHED_FLAG_DL_OVERRUN` — wired since 0.9.0 and
always off — now turns on when a contract declares miss handling.

`chains:`/`segments:` are **gone** (see "Breaking"). The mapper derives the
same schedule from a scope path, verified by provenance rather than by the
numbers agreeing: `rt_workspace`'s three-node system yields the same two
priorities under plain budget ranking with no chain at all, so a numeric
comparison passes while the derivation is not being used.

### cgroup per node and per container

One cgroup v2 group per node and per container, derived from the launch file's
own structure — a composable names its target container, that IS the group.
Off by default; needs delegation, which cannot be read off the cgroup path and
so is probed by attempting it.

```yaml
cgroups:
  limits:
    - match: ["/perception/**"]
      memory_high_mb: 4096
      pids_max: 2048
      oom_group: true
```

`memory.oom.group` makes the failure model **a choice**: `1` and an OOM kills
every member together, which is what a real ROS container does whether or not
anyone chose it; `0` and only the offender dies, which is what `--container-mode
isolated` forks to buy. Neither a real container nor plain processes offers the
choice.

Also fixes a number that was wrong in `metrics.csv` and the web UI: summing a
container's RSS with each child's counted every shared page once per process —
**173344 kB reported against 82172 kB charged, 210% of truth**. `memory.current`
on the group replaces the loop.

### A private load channel for the isolated container

`play_launch` no longer calls `LoadNode` on its own container: a `socketpair(2)`
created before the fork carries loads and status. Measured on a 44-node vehicle
stack, the three alarm classes went **18 / 18 / 5 → 0 / 0 / 0**, with the same
one genuine failure reported verbatim rather than as a timeout. Falls back to
`LoadNode` for containers we do not own, for an older container, and on
`composable_node_loading.control_socket: false`.

A load that goes missing is now answered with a **question** rather than a
timeout: protocol v2 adds `query`/`status`/`cancel`, and `unknown` is the only
answer that authorises a resend, which makes a double load unrepresentable
rather than unlikely.

### Parser fixes

- `if=`/`unless=` on `<composable_node>` were ignored (#7).
- `<node_container ros_args=...>` was dropped (#9).
- `<extra_arg>` was discarded (#0022).
- The `allow_substs` warning claimed a loss that never happened (#8).
- `<choice>` as a child of `<arg>` failed to parse — a regression against
  0.5.1 that made a real vehicle launch unreadable.
- Parameter values are serialised as YAML, not Python `repr`.

### Diagnostics

Five fixes, all found by asking why a four-hour vehicle run produced 405,480
diagnostic statuses of which not one was WARNING or STALE.

**A silent publisher now reads STALE.** Level 3 only ever arrives from a
publisher alive enough to declare it, so a crashed node used to leave its last
status in the registry reading OK for the rest of the run.
`diagnostics.stale_after_ms` (default 30 s, `0` disables) ages an entry that
stops updating. The default is deliberately loose because real systems mix
100 Hz sensors with 0.1 Hz housekeeping checks; tighten it per deployment.

**Level transitions are no longer rate limited.** The 100 ms debounce is exactly
Autoware's 10 Hz publish interval, so a diagnostic going OK -> ERROR -> OK
inside one window was dropped from both the registry and `diagnostics.csv`. The
debounce still suppresses a publisher repeating itself at the same level.

**The registry no longer retains history.** Every accepted status was pushed
onto a `Vec` read by nothing — `get_history` had no callers. `diagnostics.csv`
is the durable record and always was.

**The diagnostics view streams instead of polling.** New SSE endpoint
`/api/diagnostics/stream` pushes on every level change and once a second
otherwise; the table could previously sit five seconds behind the system.
`/api/diagnostics/{list,counts}` remain for one-shot callers.

**`/diagnostics_agg` is no longer subscribed by default.** It exists only if the
classic `diagnostic_aggregator` is deliberately launched, and Autoware does not
ship that package at all. `diagnostics.topics` still takes a list.

## 0.9.0 — 2026-08-18

The largest release so far: 863 commits since 0.8.2 (2026-04-09). The theme is
that **`system_model.yaml` is now the one user-facing artifact**, and that the
scheduling layer became something you can measure rather than assert.

Read the *Breaking changes* section before upgrading. Several of them change
behaviour silently rather than erroring.

### Breaking changes

**`replay` is now `up`.** `play_launch up <model.yaml>` spawns from a resolved
SystemModel. The old verb remains as a hidden variant that errors and names the
replacement, and will be deleted at 1.0.0. Migration guide:
`docs/guide/cli-migration-0.9.md`.

**`record.json` is no longer a user-facing artifact.** It survives only as an
in-memory intermediate. Removed with it:

- `dump --format record` and `--format` entirely — `dump` always emits a
  SystemModel
- `up --input-file record.json` — the model is required, as a positional
  `<model.yaml>` or `--model <path>`. This now fails clap parsing rather than
  silently misparsing.
- `resolve --record <path>` (record-reuse mode)
- `dump run` — `play_launch run` covers dump+replay of a single node

`scripts/compare_records.py` and `scripts/compare_parsers.sh` are retired;
`scripts/compare_models.py` is the parity tool. Fixture justfiles keep only
the model-based `compare-dumps`.

**`<node machine=>` is rejected.** It is ROS 1 roslaunch syntax with no ROS 2
equivalent — `launch_ros`'s `Node.parse()` has no such attribute and
`launch_xml` rejects it, so a launch file using it could never be run by
`ros2 launch`. `Deploy.host` is gone with it. Multi-host launches now use a
standard `<arg>` plus `if=` and partition at resolve time; see
`docs/guide/multi-host.md`.

The parser gained per-element attribute allowlists (`xml/attr_spec.rs`) that
**error** on unknown attributes and **warn** on known-but-unimplemented ones,
on both the XML and YAML frontends, guarded by a differential test against real
ROS 2. Long-standing back-compat aliases (`<group namespace=>`,
`<push-ros-namespace ns=>`) stay warnings so existing files keep working.

**Composable nodes no longer inherit the container's namespace.** A
`<node_container namespace="X">` names the container *process*; ROS 2 does not
push it onto the composable nodes loaded into it. play_launch used to, doubling
a segment:

```text
before: /system/system_monitor/system_monitor/cpu_monitor
after:  /system/system_monitor/cpu_monitor      (matches `ros2 launch`)
```

This changes the names those nodes register with. **If you address such a node
by name — a remap, a diagnostics config, an RViz display, a per-node scheduling
override — check it after upgrading.** 8 of 145 nodes on one Autoware stack.

**Parameter sources emit in ROS order.** An inline `<param>` no longer always
beats a `<param from="...">` file; position decides, matching `launch_ros`.
A launch file relying on the old precedence will see different parameter values.

**`KEY:=VALUE` launch arguments are no longer silently dropped** in cases where
they previously were.

**Model keys for un-named nodes carry a `-N` ordinal.** A `<node>` with no
`name=` is keyed `/ns/<exec>-1`. The suffix marks the key as executable-derived
— precisely the set whose key is *not* the node's ROS graph name. See
*Known limitations*.

**An unknown `sched_class` is an error.** It used to become `SCHED_OTHER`
silently.

**`delay_load_node_millis` is removed** from play_launch's config, rather than
being resurrected, now that `max_concurrent_load_node_spawn` does what it always
claimed to (see *Fixed*). A dead declaration survives in the developer binary's
config struct, read by nothing.

**`ros-launch-resolve` is not shipped in the wheel.** It is a
developer/integration binary for consumers that resolve launch trees without a
ROS runtime. `pip install play_launch` is the whole product.

### Added

**Unified SystemModel.** `dump` and `resolve` emit the same complete model —
structure, contracts, and scheduling — and both parsers produce the *same* model
regardless of which one built it. `up` spawns from it directly.

**New verbs.** `up`, `measure`, `verify`, `setcap`, `context`. The surface is
twelve verbs: `launch`, `run`, `up`, `resolve`, `dump`, `check`, `plot`,
`contract`, `context`, `setcap`, `verify`, `measure`.

**`play_launch measure <run-dir> --model <m.yaml>`** turns a recorded run into a
platform-file `overrides:` fragment. It measures **CPU time and response time
separately and keeps them apart**: `budget_us` becomes a CBS *runtime*, which is
CPU time, while take→publish elapsed time carries preemption, blocking and DDS
wakeup. On one validated run a callback's response max was 40.43 ms against
3.05 ms of CPU — a design that measured elapsed time would have declared a 40 ms
reservation for a 3 ms callback. Budgets take the observed **maximum**, not p99:
under CBS an overrun is throttled to the next replenishment. Paths that cannot
be measured are printed with the reason rather than omitted.

**The full Linux scheduling surface.** The apply layer moved from
`sched_setscheduler(2)` to `sched_setattr(2)`, which is the only one that can
express `SCHED_DEADLINE`, uclamp, or `sched_flags`. Typed placement makes a
priority on `SCHED_OTHER` or a CPU mask on `SCHED_DEADLINE` unrepresentable.
New override vocabulary: `cpus`, `nice`, `uclamp_min`/`uclamp_max`, `budget_us`,
plus `reservations: off|required`. `SCHED_DEADLINE` is derived from declared
budgets and rates. `play_launch verify` reports whether the required cpuset
partition exists; `scripts/provision_rt_cpuset.sh` creates one.

**Cost is authorable.** `budget_us` is the only source for a reservation's
runtime. Absent a declared budget the cost is ABSENT — the
`feasible ON INCOMPLETE EVIDENCE` diagnostic now fires for real instead of
silently reading a deadline as a cost.

**Edge-machine behaviour.** Children get `oom_score_adj +300`
(`PLAY_LAUNCH_OOM_SCORE_ADJ`) so the kernel picks a launched node over the
desktop session. Composable spawn admission is governed by `MemAvailable`
rather than a worker count, so a container no longer serialises six TensorRT
builds into waves. Optional staged startup (`startup.order`) holds sensor
drivers until their consumers appear **in the ROS graph** — not merely until
`spawn()` returns. Guide: `docs/guide/edge-machines.md`.

**The composable ready-wait is bounded by liveness, not time.** A first-run
TensorRT engine build takes however long that board's GPU takes (~33 s cold,
~45 s cached, measured on one Orin), so there is no correct fixed timeout — a
wrong one SIGKILLs a node partway through normal work and repeats every launch.
The container now polls while the child is alive and reports progress every 15 s;
`PLAY_LAUNCH_COMPONENT_READY_TIMEOUT_MS` (0 = default = no deadline) exists only
to bound a node that wedges.

**Interception artifacts.** `interception/events.jsonl` (per-message record,
read by `measure`, on by default), `interception/trace.json` (Chrome Trace Event
format — rows are nodes, flow arrows are messages), and
`interception/node_identity.tsv` (model key → pid → the node's real ROS name).

**Contract and scheduling shipping.** Platform files resolve through the same
provider-sidecar and user-overlay channels as contracts;
`play_launch contract eject` copies a resolved provider contract into the
overlay for editing; `play_launch check --sched --explain` prints the merged
plan with per-node provenance.

**Tooling.** `just bump-manifest <tag>` moves the pinned `ros-launch-manifest`
revision across all three manifests and all three lockfiles and verifies exactly
one revision resolves. `just test-parity` runs the cross-parser parity gates,
and `just test-all` now runs them. `just setcap` grants helper capabilities via
a throwaway container so the developer loop needs no password (rootless Docker
is refused rather than silently used).

### Fixed

**`Startup complete` could fire before anything had started** (issue 0016). The
readiness test asked "is nothing in flight?" when it meant "is everything done?"
— true at t=0 — and the progress task exits on completion, so it also silenced
every message that would have corrected it.

**A killed composable was reported as loaded** (issue 0019). The LoadNode
response means "spawn requested"; the container pre-assigns an id and returns
before the child is ready. A composable is now `Loaded` only when ListNodes
confirms it, and `Unavailable` — a container too busy to answer, which is the
normal state *while* a composable constructs — is no longer read as success.
This is what reported a SIGKILLed node as `84/84 loaded`.

**`max_concurrent_load_node_spawn` was dead config.** It was parsed, defaulted
and asserted in a unit test, and read by nothing: `dispatch_pending_loads`
drained its queue ungated, so all 84 composables of a 144-process launch hit
LoadNode at once. It is now enforced for `stock`/`observable` and deliberately
disabled for `isolated`, where LoadNode returns in milliseconds and a cap on
in-flight calls bounds nothing.

**`<choice>` was rejected as an unknown attribute.** It is a child entity of
`<arg>` in real ROS 2 (`declare_launch_argument.py:176`), and the YAML frontend
read it as an attribute — a regression against 0.5.1 that made some real launch
files unparseable.

**`$(eval)` conditional expressions returned `"false"`.** Expressions containing
` if `/` else ` were handled by the string-comparison evaluator instead of
delegating to Python.

**Quoting in `$(eval)`.** Escape-aware delimiter detection now runs before
unescaping, so `'ndt' == 'aruco'` is evaluated rather than raising.

**Scheduling correctness.** `band_violations` compared `SCHED_OTHER` tiers
against the RT band and "clamped" them into it, printing `SCHED_OTHER 10` — a
state Linux cannot represent, and fatal under `--sched-apply strict`. Demotion
left a stale mapper-derived priority. `class: real_time` shipped on best-effort
tiers. Application was never logged, so both halves of an A/B produced
byte-identical scheduling logs.

**`SCHED_FLAG_RESET_ON_FORK` on `SCHED_FIFO` broke the per-TID sweep**, because
the kernel resets scheduling in `sched_fork()`, which runs for *thread* creation
too. It is now set only for `SCHED_DEADLINE`, which the kernel requires it for.

**A declared `budget_us` never reached the chain** — cost lookup keyed by FQN
while overrides key by bare name.

**`model_builder` read the legacy `input:` field**, so every path written in
Vocabulary v2 (`trigger: { input: [...] }`) reached the model looking periodic.

**A stale `play_launch` Python install is refused at import** (issue 0020),
naming the offending `__file__`. Such an install emits container records without
`executable` and file scopes without `ScopeOrigin.path` — one produces an
unrecognisable serde error, the other no error at all.

**Capability messages say *why* a capability is missing** (issue 0015).
`setcap` records path, content hash and time, so the runtime distinguishes
"never granted" from "granted, and the binary has been replaced since" — the
latter being correct kernel behaviour that used to read as the former.

Also fixed: composable node container matching (5 nodes failed to find their
target), `<executable>` tags leaking `-p` ROS params to non-ROS processes, and
six integration tests left stale by a member rename.

### Known limitations

**A model key is not always a ROS graph name** (issue 0017). For a `<node>` with
no `name=`, the key is derived from the executable while the node registers its
compiled-in name — 17 of 145 on one Autoware stack. play_launch matches stock
`launch_ros` here and deliberately does not force `-r __node:=`, which would
rename the node away from its own default and break discovery for anything
addressing it by that name. `node_name.is_some()` is the discriminator, every
model now carries a diagnostic naming the affected keys, and the real name is
recorded in `interception/node_identity.tsv` when interception is enabled.

**Reservations lose to fixed priority on vanilla `rclcpp`.** Measured on one
CPU: RT off 217/1013 frames missed, `SCHED_FIFO` 9/1030, `SCHED_DEADLINE`
42/1038. The cause is CBS's sporadic release model versus an `rclcpp::spin()`
event loop; the "budgets too small" explanation was tested and rejected — larger
budgets were worse. Reported rather than tuned away:
`docs/reports/rt-mixed-criticality/reservations-result.md`.

**`--container-mode isolated` (the default) costs what fault isolation costs.**
It forks a process per composable: on a 12-core AGX Orin, 144 processes vs 60
under `observable`, 10.2 of 12 cores vs 3.9 during startup, 3.5 GiB vs 1.4. That
buys SIGSEGV containment, per-node `oom_score_adj`, memory cgroups and per-node
restart — none of which exist at thread granularity. Container mode is a safety
decision, not a performance one.

**`GET /api/launch-tree` degrades to empty** for a standalone `up --model <path>`
with no preceding launch step; there is no parsed dump to source it from.

**`play_launch context` still reads a `record.json`** as a developer tool for
old or hand-produced files. The model's `structure.scopes` lacks the
namespace/args granularity it needs.

### Notes

- Requires Ubuntu 22.04+ on x86_64 or aarch64. Wheels are published for both.
- The Rust parser remains the default; `--parser python` is the compatibility
  fallback. When the two disagree, Python's behaviour is correct.
- Pinned `ros-launch-manifest` v0.1.7.
