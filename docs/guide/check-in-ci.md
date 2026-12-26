# Checking contracts in CI

`play_launch check` is the contract gate. This page is what a CI script can
rely on: which binary ran, the exit status, the negative-test form, the JSON
report, and output that survives a log. (Phase 85 "cheap first", items
I2-I5, I7, I8.)

## Which checker ran: `--version`

```
$ play_launch --version
play_launch 0.13.0 (v0.13.0-9-gabc1234, ros-contract v0.1.47)
```

The crate version, then `git describe --tags --always --dirty` of the tree
the binary was built from (omitted when built outside a git checkout), then
the `ros-launch-manifest` tag whose grammar the checker reads. A bare semver
could not tell apart two binaries that both said `0.12.0` and disagreed on the
same contract: every commit between two release tags carries the old version
string and a newer grammar. Print it at the top of a CI log.

## Exit status

| status | meaning |
|---|---|
| 0 | no Error-severity diagnostic (with `--expect`: exactly the expected rules erred) |
| 1 | an Error-severity diagnostic; an `--expect` mismatch; a dropped launch action; or the launch file itself failed to parse |
| 3 | a contract file was **refused** (`error[manifest-parse]`): it was dropped whole and not checked at all |

3 wins over every other outcome, `--rule` and `--expect` included. 2 is not
used, because clap exits 2 on a command-line usage error.

A refusal keeps its message and ends with one line naming the checker:

```
error[manifest-parse]: could not parse contract .../bringup.contract.yaml:12: at
'nodes.sensor_node.pub.points_raw.max_rate': unknown key in `pub/sub/cli.<endpoint>` ...
Every contract in this file is now UNCHECKED -- the file is dropped, not partially read
  this checker: play_launch 0.13.0 (v0.13.0-9-gabc1234, ros-contract v0.1.47); the contract's grammar may be newer than this binary
```

An unknown key may be the author's typo, or a key a newer grammar knows. The
line says which grammar this binary reads, so the two can be told apart.

## A negative test: `--expect <rule-id>`

A contract variant meant to fail one rule used to be tested by comparing the
exit status with 1, and a refusal also exited 1, so a checker too old for the
grammar passed every negative test. State the expected verdict instead:

```bash
play_launch check stage2-rungBudget.launch.xml --expect degradation-level-time
```

`--expect` is repeatable. The exit is 0 only when every Error-severity
diagnostic comes from one of the expected rules, each expected rule fired at
least once, nothing was refused and no launch action was dropped. Otherwise
one line says what differed, and the exit is 1 (3 for a refusal):

```
expect: ok -- the errors are exactly [error[degradation-level-time] x1]
expect: FAILED -- expected error[degradation-level-time] did not fire; unexpected error[rate-hierarchy] x4
expect: FAILED -- 1 contract file(s) were refused (error[manifest-parse]), so the expected rule(s) [rate-hierarchy] were never checked
```

The rule set is taken before `--rule` filtering: `--rule` narrows what is
printed, `--expect` states the whole verdict.

## The JSON report: `--format json`

With `--format json`, diagnostics go to **stdout** as JSON (logs and the
summary stay on stderr). Stdout holds zero or more pretty-printed JSON
arrays, one per group, in this order:

1. contracts that failed to load (`"file": "<load>"`), when any did;
2. one array per checked contract scope that has a diagnostic
   (`"file"` is the scope label: `<pkg>/<file> (scope N) [<channel>: <path>]`);
3. cross-scope diagnostics (`"file": "<cross-scope>"`), when any;
4. deviated findings (`"file": "<deviations>"`), when any (see
   [Recording a deviation](#recording-a-deviation)). Their number is the
   count the summary prints as `N deviated`.

Each element:

| field | type | meaning |
|---|---|---|
| `file` | string | the group: `<load>`, `<cross-scope>`, or the scope label |
| `rule` | string | rule id, e.g. `degradation-level-time`, `manifest-parse` |
| `severity` | string | `error`, `warning` or `info` |
| `message` | string | the diagnostic text (may contain a newline: a refusal's checker line) |
| `path` | string | the dotted contract path the finding is about |
| `span` | object or null | `{ "start", "end" }` byte offsets into the contract, when known |
| `channel` | string | per-scope groups only: `overlay` or `provider` |
| `contract_path` | string | per-scope groups only: the contract file |
| `deviated` | bool | `true` only in the `<deviations>` group (`acknowledged` in earlier releases) |
| `reason` | string | `<deviations>` only: the entry's reason |
| `deviated_by` | object | `<deviations>` only: `{ "contract_path", "entry" }`, the file and the index of the entry that matched (`acknowledged_by` in earlier releases) |
| `scope` | number or string | `<deviations>` only: the scope id the finding belongs to, or `"<cross-scope>"` |

A refused file is an element with `"rule": "manifest-parse"` under
`"file": "<load>"`, and the exit status is 3. A reader that wants one value
should parse the stream as a sequence of arrays and concatenate them; the
verdict itself is the exit status. (There is no separate verdict object; this
documents the format as it is.)

## Recording a deviation

A warning that is true and kept on purpose (a reaction nothing guards,
because its guard is outside the system) makes every CI run say the same
thing, and a new warning then reads like the old ones. Record it in the
contract, once, with why. The list is `deviations:`, MISRA Compliance:2020's
word for a recorded, justified departure from a rule (it was `acknowledged:` <!-- terms: allow -->
before ros-contract v0.3.32; that spelling is refused since play_launch 0.44, and
`play_launch migrate` rewrites it):

```yaml
deviations:
  - rule: reaction-unguarded
    at: hazards.lost_pose.reaction
    reason: the MRM operator is watched by the vehicle's own watchdog
```

`rule` is the id in `warning[<rule>]` and `at` the path the diagnostic
reports: the `at <path>` line under a cross-scope diagnostic, the label
under a source excerpt, or `path` in `--format json`. Matching is exact on
both, except that an old rule id or a path through a renamed key still
matches for one release, with a warning naming the new spelling, and is
then `error[deviation-renamed]`, naming it, until `migrate` rewrites it. The list
sits at the contract's root; all three keys are required.

```
-- Deviations --
  deviation[endpoint-unwired]: bringup.contract.yaml:34: node '/dx/control_node' declares `sub: odom` ...
    at nodes.control_node.sub.odom -- deviations[0] in bringup.contract.yaml
    reason: odometry is read from a bag in this demo; nothing here publishes it

1 manifest(s) checked: 1 clean, 0 with errors (0 errors, 2 warnings, 1 deviated)
```

- A deviated warning or info is printed in that section and is no longer
  counted as a warning.
- **An error cannot be a deviation.** An entry naming one is
  `error[deviation-error]`, and the error is printed as before.
- **An entry that matches nothing is `warning[deviation-stale]`** (path
  `deviations[<i>]`): the finding is gone, or the rule or path is
  misspelled. A deviation cannot outlive its finding.
- Exit status and `--expect` are unchanged. `--expect` counts errors, and
  deviations touch none; a `deviation-error` is an error like any other,
  so it fails an `--expect` that does not name it.
- A diagnostic about one contract is matched only against that contract's
  entries. A cross-scope diagnostic (the dotted path is still the
  contract's own, e.g. `hazards.<h>.reaction`) is matched against every
  contract's entries, since it names no single file.
- `--rule` filters deviated findings like any other.
- `resolve` (and `launch`) apply the same entries. A deviated finding
  stays in the model's `meta.diagnostics` with `deviated` where the
  severity was, the entry and its reason (`[reaction-unguarded]
  deviated: … (at hazards.<h>.leaves; deviations[0] in
  bringup.contract.yaml: <reason>)`), so a tool that keeps the model's
  warnings no longer sees it as one; `resolve`'s summary counts it apart
  (`N warning(s), 1 deviated`). A `deviation-error` refuses the model like
  any error.

## Output that survives a log

- **Colour** only when the stream is a terminal, and never when `NO_COLOR` is
  set to a non-empty value.
- **ASCII** (`--ascii`, and on by itself when stderr is not a terminal): `->`
  for the route arrow, `--` for an em dash, `-` / `|` / `+` for section rules
  and source frames, `?` for anything else outside ASCII. Log lines go through
  the same filter.
- **Width** (`--width N`): every output line longer than N characters is
  broken at a space and continued with its indentation plus four spaces. Off
  unless given, so a script's `grep` sees each diagnostic on one line.
- A contract that fails to load is printed once (the loader's own WARN line
  is suppressed under `check`, which renders the diagnostic itself).
- JSON on stdout is not transliterated or wrapped.

## The `--explain` fault-reaction table

When the contract declares hazards, `--explain` prints one row per (hazard,
degradation level), in milliseconds:

| column | meaning |
|---|---|
| HAZARD | the hazard |
| DEGRADATION | the degradation level of its fallback sequence this row is for: a mode, or the event chain of a one-level reaction |
| ROLE | `level`, `dwell` (a level the system waits in for its `dwell`), `mrc` (the minimal risk condition, the last level), `overrun` (a supervised budget overrunning, below), or `skipped` (removed by the fault; the reason is in the notes under the table) |
| DETECT | how long until the fault is detected |
| DWELLS | the route and dwell of every degradation level with a `dwell` passed on the way to this one, up to its deadline |
| ROUTE | this degradation level's reaction route: ONE number, the sum of its hops (path latencies and sampling waits) |
| SETTLE | time for the system to settle in the degradation level, and how it was obtained (`derived` from parameters, or `literal` as stated); `unknown` when neither; `dwell >=N` for a dwell |
| TOTAL | DETECT + DWELLS + ROUTE + SETTLE |
| FTTI | the hazard's fault-tolerant time interval |
| SLACK | FTTI - TOTAL |

The per-hop breakdown of a ROUTE is in the matching `fault-reaction-time`
info above the table.

Which route a level is charged: the walk starts at the detecting
subscriber's `fault_reaction` and follows the paths the reaction triggers to
the level's output, keeping the longest branch. Two kinds of branch are not
the level's route and are left out. A path whose `safe_state` commands
another level's output (a comfortable stop's velocity limit, while the row
is the emergency stop's) is that level's reaction. And once a path has
commanded its safe state, the command travels as a message: a node that
only samples it on a timer (a monitor's diagnostics, a gate's status tick)
is not carrying it.

## The `--explain` timer-period table

`--explain` also prints, per timer path, its PERIOD and the range it may take
(phase 93 S5), with every limit named in the notes under the table:

- MAX: how far the period may grow. Each row above that charges the period
  (a sampling hop, a `reported` detection, a dwell owner's tick, a measured
  `tick: { period }` term) allows `period + SLACK / count`, where count is how
  many periods the row charges (read off the rows by re-running the
  arithmetic one millisecond longer). The checks a period reaches are then
  re-run with longer periods, and a rule that fires first (a publisher's or
  subscriber's `min_rate`, a dwell's expiry) is a limit of its own; so is
  a `max_outage` the node evaluates on that tick (its fault reaction's mechanism
  is `application` or `diagnostics`). A finding about a `source: derived` budget is not a limit:
  the budget is recomputed with the period, and the notes name it. `none`
  when nothing limits the period.
- MIN: the executor running the timer keeps up, `sum of work / period <= 1`
  over its timers (a container's composable nodes share one; any other node
  is its own). A timer's work is the measured work beside its tick in a
  measured budget (the terms other than `tick`), else its own measured or
  analysed `max_latency`, else the platform file's `budget` for the node.
  `unknown` when a timer on the executor states none.

A timer whose `rate` states `source: allocated` must lie inside the range:
`error[period-range]` otherwise, and `warning[period-range]` while the lower
end is unknown.

## Supervised budgets

A budget with `supervise: { reaction | enters }` (ros-contract v0.1.61) is a claim
that the runtime catches its miss and starts a fallback (phase 93). Which
mechanism catches it, and how a response check and a resume are tuned, is
the target's, so it is stated in the target's platform file (ros-contract v0.3.34;
a contract stating it is refused since play_launch 0.44).
`play_launch migrate <contract> --write` deletes such a key from the
contract and writes it into each platform file you name with
`--platform <file>`, one per target; without `--platform` it prints the
entry to write:

```yaml
# bringup.system.posix.yaml
realization:
  nodes:
    handler:
      supervise:
        paths.call_mrm.max_latency: { mechanism: timer }
      fault_reaction:
        availability: { mechanism: application }
      deadline_policy: { call_mrm: skip_next }
```

A node is keyed by its contract key or its FQN, a supervised bound by its
path below the node. A supervision whose mechanism neither file states is
`error[realization-unstated]`; a value both state is the platform file's
(`warning[realization-overridden]`); an entry that names a bound the
contract does not supervise is `error[realization-unusable]`, and one that
matches nothing in the launch tree `warning[realization-unmatched]`.
The rules that read it:

- `supervised-fit`: per supervised budget a degradation level or minimal risk condition row charges, an
  OVERRUN row (time before it + the budget + the detection delay + the
  reaction's route and settle) against the hazard's FTTI. `error` when it
  does not fit or cannot be computed, `info` with the arithmetic when it
  fits. The detection delay is `supervision.tick` + `supervision.switch`
  for the `timer` mechanism, and `supervision.tick` + the longest callback
  on the node's executor for `executor`.
- `supervised-unlowered` (error): a supervised budget no runtime monitor
  checks. Two kinds lower: an input-triggered node path's `max_latency`
  (the route deadline: due = the take + the budget), and a node path's
  supervised settle (the standstill deadline, below). A settle's `response`
  supervised on its own does not: it is one term of the settle.
- A supervised settle (ros-contract v0.1.62): `safe_state.settle: { decel, jerk,
  response, supervise: { enters | reaction, mechanism, observes } }` (the
  braking profile is the `vehicle.braking` extension's, below)
  supervises the WHOLE settle, from the safe state's command to standstill
  (the derived profile, or the written duration, plus the response). The
  platform arms due = command + settle + how late it sees standstill, and
  a vehicle not at standstill by then starts the reaction. `observes: {
  input: <node>/<subscriber>, reached: { field, <op>: <value> } }` names
  the input the safe state is seen on and, optionally, the predicate on
  its message that holds once it is reached (`{ field:
  twist.twist.linear.x, le: 0.01 }`), which the model carries for the
  realizer. The observation delay is derived from the contract, never
  written on the supervision: that input's period (the slowest of its
  topic's `rate` and its `min_rate`) + the transport of the subscriber's
  `link:`. No `observes`, no period or no transport: `supervised-unlowered`
  says which. The overrun row for the degradation level charges the time before the
  settle + the settle at the hazard's entry speed + the observation + the
  detection + the reaction's route and settle:

  ```
  odd_exit  comfortable_stop (nodes.<op>.paths.operate.safe_state.settle)  overrun ...
  before it 10454.00ms + settle 10939.67ms (profile 9996.67ms + response 943.00ms)
  + observation 156.00ms (/mrm_handler/kinematic_state: period 100.00ms + max_transport 56.00ms)
  + detection 2.00ms + reaction event chain 'island.emergency_stop' 188.33ms + settle 4484.33ms
  = 26224.33ms
  ```

  The settle's terms (its response, a written duration) take the level
  `supervised`, so `measured-unsupervised` does not fire for them; CHECKED
  BY reads `runtime monitor (settle-deadline: reaction ..., <mechanism>,
  standstill seen on <subscriber>)`. The overrun case contains the degradation level's
  own total: when the degradation level itself does not fit, the degradation level's own row is the
  error and the overrun row says so as `info`, not a second error. The
  model carries the lowering on the safe state (`safe_state.supervise:
  { response_ms, observe_ms, observes, reached, reaction, mechanism }`).
- A settle's response check (ros-contract v0.3.1, play_launch 0.22.0):
  `early: { within, decrease }` on a supervised settle's realization
  entry (`supervise: { ..., early }` in the contract before ros-contract v0.3.34). The settle's own due cannot tell a command that never took
  effect until the whole settle has passed; the response check asks the
  weaker question earlier: at command + `within` + the observation the
  observed field must have decreased by at least `decrease` (a quantity
  with its unit, `0.25 m/s` for a speed, against the value the platform
  saw when it armed) or `reached` must hold, else the same reaction starts
  then. It gets its own overrun row, named `<level> (<settle>.supervise.
  early)`: the time before the settle + `within` + the observation + the
  detection + the reaction's route and settle, so a vehicle that does not
  respond is charged at `within`, not at the settle's end; the settle's
  own row stays (a vehicle that slows, then fails to stop). For example
  (the island's minimal risk condition, phase 16):

  ```
  hazard 'hpc_loss', degradation level 'emergency_stop': if the vehicle has not responded by
  `nodes.<op>.paths.on_timer.safe_state.settle.supervise.early`, before it 744.33ms
  + response check at 1319.00ms (a decrease of 0.25 m/s by then, else a miss)
  + observation 136.00ms (...) + detection 2.00ms + reaction event chain 'island.floor_override'
  39.33ms + settle 4484.33ms = 6725.00ms
  ```

  `supervised-early` checks the check itself: an error when `within` lies
  inside the settle's `response` (the plant is not required to slow yet:
  a nominal stop would be a miss) or at or past the settle's end (it
  detects nothing earlier), and when a `decrease` written as a speed
  exceeds the speed the nominal profile sheds by `within`, which the settle's extension derives
  (`derive settle.speed_lost`, `vehicle.braking` 1.1.0: nothing during the
  response, then the jerk ramp, then the held deceleration); `info` with
  the margin when it fits. A written settle derives no shed speed, and a
  `decrease` of another quantity has no derivation to compare with: either
  is unchecked (a warning). The model carries it on the lowering:
  `safe_state.supervise.early: { within_ms, decrease }`, `decrease` in SI
  units.
- A reaction that hands its output back and resumes it (ros-contract v0.3.2,
  play_launch 0.23.0): `resume: { after }` on any supervision's
  realization entry (`supervise: { ..., resume }` in the contract before
  ros-contract v0.3.34). Once the reaction has run, the path that normally publishes
  its output takes it over again when it next runs; if that path then
  stays silent for `after`, the reaction resumes the output, once and for
  good. Every overrun row whose fallback is this reaction is charged the
  gap once, `after` + the supervision's detection; `after` is `<n>
  periods` of the path whose safe state the reaction's walk ends at (read
  from its timer) or a duration. A periods count on a path with no timer
  is `supervised-fit` (state a duration). For example (the island's minimal risk condition,
  whose direct path hands the braking command back to the emergency
  operator, 30 Hz):

  ```
  ... + reaction event chain 'island.floor_override' 39.33ms + resume gap 102.00ms
  (3 periods of /mrm_emergency_stop_operator/on_timer 33.33ms + detection 2.00ms
  (tick 1.00ms + switch 1.00ms (timer))) + settle 4484.33ms = 9992.33ms
  ```

  The gap is added to the row's ROUTE column. The model does not carry it.
- `supervised-executor-long-callback`: an `executor`-mechanism supervision
  whose detection a callback can delay. The executor checks the deadline in
  its spin loop, between callbacks, so detection is the tick + the longest
  callback on that executor, and that is a bound only when every callback
  on it has an analysed bound. A callback that is only measured (or
  supervised, or unstated) can run past it; and when the supervised path's
  own callback is the one that overruns, its late output is published
  before the check runs, so the miss is seen only when the callback
  completes, late by the overrun. Fix: the `timer` mechanism (an independent
  timer and thread, which catches a long or stuck callback), or `source:
  analysed` on every callback of the executor. A warning, or an error under
  `check --deny supervised-executor-long-callback`.
- `measured-unsupervised`: a measured budget nothing supervises, a warning,
  or an error under `check --deny measured-unsupervised`.

`--deny <rule>` (repeatable) makes every finding of that rule an error, in
CI and locally alike, and a denied finding cannot be a deviation. It
replaces a contract's `policy:` (refused since 0.36): a rule's severity is
the project's choice, not a fact of the system the contract describes.

## Service calls on a reaction route

A reaction route that crosses a service call (a handler calling an
operator's `operate`) is only as bounded as the call. In stock ROS 2 a call
can be lost to a missing server, a server that dies holding the request, a
lost request or response, a slow or refusing server, or a deadlock;
services report none of these, and rclcpp's client waits forever unless
the code gives up. So a client states the wait and what it does after it
(ros-contract v0.2.5):

```yaml
nodes:
  handler:
    concurrency: { exclusive: [] }        # the client's callback has a group of its own
    cli:
      operate:
        call: blocking
        timeout: $(param timeout_call_mrm_behavior) s
        on_timeout: { enters: emergency_stop }         # a mode (`reaction:` for an event chain)
        on_rejected: { enters: emergency_stop }        # what it does on success: false
        link: mrm_request                              # the request leg's transport
  operator:
    srv:
      operate: { idempotent: true, stale_after: 50ms }
services:
  /mrm/operate: { type: std_srvs/srv/Trigger, server: [operator/operate], client: [handler/operate] }
links:
  mrm_request: { max_transport: { duration: 1.5ms, source: requirement } }
```

`on_timeout` may retry: `{ retry: { attempts: 3, backoff: 10ms }, then: {
enters: emergency_stop } }`, `attempts` counting every try. The route
through the call is charged the WORSE of two branches: success (the request
leg, the server's route, and for a blocking call whose route continues at
the client, the wait for the response) and failure (`timeout x attempts +
backoff x (attempts - 1)` + the route of the degradation level `on_timeout` falls to).
A degradation level whose effect is supervised (`safe_state.settle: { ..., supervise }`,
above) takes no failure branch at the call: the supervisor bounds it. The
`--explain` route note names each call:

```
call /sys/handler/operate -> /comfort/operate: failure = 100.00 ms timeout (cli.operate)
  + 10.00 ms emergency_stop route = 110.00 ms; route = the failure branch 110.00 ms (success 20.00 ms)
```

and a degradation level budget that the failure branch breaks says so:
`reaction 2010.00ms (the call's failure branch: 2000.00 ms timeout
(cli.operate) + 10.00 ms emergency_stop route)`. Only calls a reaction
route crosses are judged; a start-up call or a parameter client is not:

- `call-unbounded` (error): no `timeout:` and `on_timeout:`, and no
  supervised degradation level, on a degradation level that has a lower degradation level for `on_timeout:` to
  fall to.
- `call-unbounded-mrc` (warning, also under `--strict`): the same on a
  fallback sequence's minimal risk condition (MRC), its last level. A timeout cannot help there, since there is no lower degradation level
  to fall to: supervise the minimal risk condition's effect, or guard its output
  (`reaction-unguarded`). A contract whose minimal risk condition really does fire and
  forget can record it as a deviation (`deviations:`, above).
- `call-retry-not-idempotent` (error): a retry, and a server that does not
  declare `idempotent: true`: a retry after a lost response runs the
  operation twice.
- `call-retry-unbounded` (error): a retry with no `attempts` or no `then:`.
- `call-late-effect` (warning): `on_timeout` falls to something that is not
  a lower degradation level of the call's own fallback sequence, and no server declares
  `stale_after:`: a request the client gave up on may still act, and two
  reactions then act at once.
- `call-rejected-unhandled` (warning): a blocking call after which the
  route continues at the client, and no `on_rejected:`.
- `call-deadlock` (warning): a blocking call from a node with no
  `concurrency:` declaration, so every callback serialises and the
  response can only be taken by the callback that waits for it. A
  multi-threaded executor does not prevent it, because the default
  callback group is mutually exclusive. It stays a warning because code
  that spins an executor of its own for the wait is safe, and a contract
  cannot show that; a deadlock that does happen shows on the Health page
  as `call_unanswered`.

At run time, with interception on, the Health page reports
`call_unanswered` for a request still open past its client's `timeout:`
(10 s when it states none), and `play_log/<ts>/interception/calls.json`
counts each client's requests and answers and times the request leg.
`play_launch measure <run-dir> --model <m.yaml>` offers the leg's observed
maximum as `measured.links.<l>.max` of the link the client names, for the
platform file of the target the run was on (see below), and says whether the middleware
filled each request's source timestamp. `stale_after` relies on that
timestamp, and the checker trusts it: Fast DDS and Cyclone fill it; on
another middleware, run `measure` once to confirm.

## Facts per target: `measured:` in the platform file

A contract is read for every target, so it states what the system must do
and how it is designed to do it, never what one board measured. What a run
measured goes in that target's platform file, `<stem>.system.<target>.yaml`,
beside `realization:`:

```yaml
target: posix
priority_assignment: rate_monotonic
measured:
  links:  { host_serial: { max: 46.42ms, n: 4800, run: play_log/2026-12-10_10-00 } }
  timers: { /control/loop/tick: { jitter: 1.8ms, n: 9000 } }
  paths:  { /perception/detector/detect: { max: 41.2ms, min: 6.1ms, n: 3000 } }
  ages:   { /control/loop/scan: { max: 88.0ms, n: 3000 } }
  discovery: { /control/loop/scan: { max: 180.0ms, n: 2 } }
```

`check` says which target it judged for on its first line (`Judged for
target 'posix' (...)`), and every finding that needs a fact uses that
target's. A link whose target measured nothing is `link-unsourced` (the
designed bound is unverified there); one measured over its designed
`max_transport` is `link-measured-exceeds`. A timer's `jitter` here is the
tolerance the run-time `min_rate` check reads (see below); with none, that check is
unverified and only logged. A path's `max` over its `max_latency` is
`path-measured-exceeds`, and a subscriber's `max` age over its `max_latency` is
`age-measured-exceeds`. A subscriber's `discovery` is how long it took to
match its publishers, an upper bound (from when both ends existed to the
publish of the first sample it took), and one over the target's
`discovery: { allowance }` is `discovery-measured-exceeds`; since a
publisher slow to send makes the bound long too, `check --against <run>`
is what tells a short allowance from a slow publisher. A path's `min` is
its best case on this target,
which `jitter-range` reads in place of a contract's `min_latency`. A link
may also state `configured:`, the bound its transport is set to, which a
designed `max_transport` must cover. `play_launch measure <run-dir> --model
<m.yaml>` prints every section from a run, raw and without a margin; an age
is timed from the stamp's first publish in the run, so a subscriber whose
stamps came from outside the run is listed as not measured. A contract that
still writes `source: { measured: ... }`, a timer `jitter`, a path's
`min_latency` or a link's `clock` gets `deprecated-spelling`, and `play_launch
migrate` prints the `measured:` entry for each. The root `version:` key is
read by nothing and deprecated too; `migrate --write` deletes it.

For a timer path, `measure` writes `jitter` as the take jitter J: how late a
callback started after its nominal instant, the largest start minus
`t_0 + k * period`. The callback's run time is not in it. This is the release
jitter the contract format defines, the J in a polled input's outage bound,
period + J, and what a wait for the timer is charged.

It also prints the **publish gap** as a comment: the longest gap between two
publishes, less the period. That includes how much the callback's own work
varies, so it is not the jitter. The run-time `min_rate` check judges publish
gaps, and adds that variation itself: the largest response of the path minus
its smallest. Copy `paths:` as well as `timers:` into the platform file, or
state the path's `max_latency`. With neither, the bound is unverified.

A path released by an input, rather than a timer, gets the same measure for
that input when it arrives once per cycle of a source timer. That holds when
the topic has one publishing path, and that path is a timer's or is released
by one input that arrives once per cycle in turn, back to a timer. The comment
`arrivals:` gives how late each take came after its tick's nominal instant on
that timer's grid, raw. An input taken twice in one cycle is reported as not
arriving once per cycle. Two limits apply. A take more than half a period late
is counted in the next cycle and reads as early, so the figure holds only for
lateness under half a period. And it is a spread from the least late take: the
tick's own instant is not seen, so a delay every take shares reads 0. It is a comment and never an entry: the lateness is
the source timer's `jitter` plus the upstream route's response spread (each
hop's `measured.paths` maximum less its minimum), which the platform file
already states. A lateness above that sum means one of those numbers is
wrong.

A run that did not record J (made with an older version, or with events
switched on after it started) gets no `jitter` entry: its publish gap is only a
comment, because it may be below J. Run it again to measure J. A `jitter`
that an earlier version wrote may be the publish gap, which counts the
callback's work twice in a `min_rate` bound and can hide a late node: measure
again.

J is read from the timer itself, on the timer's own clock, so under
`use_sim_time` it is simulated time. The comment also says when the latest
start was: one in the first second or so is start-up, when a node still being
built serves its first ticks late. It needs a run that recorded events from
its start (`--record-events`).

## Extensions: names, locks and deprecations

A contract names the extensions and the integrity profile it uses (the
scale its hazards' `integrity:` levels come from):
`use: { vehicle.braking: "^1", iso26262: "^1" }`. The seven reference
profiles ship with the checker; an extension is an rlx file in an `rlm/`
directory beside the contract or in a package that registers the ament
resource `rlm_extensions`. `vehicle.braking` (the braking profile:
`entry_speed` on a hazard, `settle: { decel, jerk }` on a safe state) is no
longer resolved from the checker's own bundle: a contract that relies on it
fails with `error[bundled-extension-refused]` (play_launch 0.43 warned).
Copy `vehicle.braking.rlx` into the `rlm/` directory beside the contract
(the file is the one the checker carried, so `rlm.lock` does not change). There is no integrity scale without a profile:
a contract with hazards names one in `use:`. Three
things belong in CI:

- **The lock.** `play_launch check --update-lock <launch>` writes
  `rlm.lock` beside each contract: the version and sha256 of every extension
  and profile it resolved. Commit it, and run CI with `--locked`: a changed
  extension, a vanished version or an unlocked `use:` entry is then an
  error (`lock-mismatch`, `lock-missing`) rather than the warning it is
  without the flag (`lock-drift`). `--explain` lists every resolution with
  its full sha256.
- **Implicit extensions are refused.** A contract that writes the braking
  keys without `use: { vehicle.braking: "^1" }`, or hazard integrity levels with
  no profile (`use: { iso26262: "^1" }`), fails with
  `error[deprecated-implicit-extension]` (play_launch 0.19 warned; 0.20
  refuses). `play_launch migrate <dir> --write` adds the `use:` lines (and gives a
  plain-number `entry_speed` its unit, `m/s`); `play_launch migrate <dir>
  --check` exits 1 while anything is left to rewrite.
- **Worst cases.** A derived value's direction is proved by Z3;
  `worst-case-unknown` is a warning that `check --strict` makes an error.

What an extension derives reaches the SystemModel as a plain number with
its source (`safe_state.settle_derived`, `hazards.<h>.ftti_derived`), so an
image built from the model never evaluates the extension.

## Two notices about what the arithmetic reads

- `info[declared-not-charged]`: a subscriber's `max_transport` declaration. The fault-reaction arithmetic (hazard detection, reaction
  routes, the table above) does not charge it yet; path and chain latencies
  do. One line per declaration, with the contract line. It goes away when
  phase 85 I1 charges the key on the guard edge.
- `warning[endpoint-unwired]`: an endpoint under a node's `sub:`/`pub:` that no
  topic wires (no `topics:` list in any scope names `<node>/<endpoint>`, and no
  topic derived from launch remaps carries it). Such an endpoint is in no graph
  edge and no count. An endpoint a path names as `input`/`output` is the
  `wiring` rule's and is not repeated here.
