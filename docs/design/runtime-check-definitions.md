# Each run-time check defined once, with its detection time

Status: **proposal**, reviewed by the play 142 manager (play_launch's
positions in section 6), sent to nros 241 as an ros-contract design proposal. Issue: play_launch #32. Blocks #33. No code yet.

## 1. The problem

ros-contract gives each timing key one meaning over a timed trace (`contract-semantics.md`
4.3, written as MTL in `dynamic.md`). Its conformance cases pin a **verdict**:
holds, violated, or unverified. They do not pin **when** a violation is known,
and two realizers judge the same keys:

- play_launch, on Linux, in a monitor thread that sweeps the children's rings
  every 10 ms (`interception/monitor.rs`) and feeds `runtime_enforcement`.
- nano-ros, on target, inside the executor's spin (`nros-node`'s
  `executor/monitor.rs`, `spin.rs`).

A safety argument charges the detection time: FTTI = FDTI + FRTI, and FDTI
includes how long the monitor takes to notice. nano-ros states one formula
(`nros-orchestration-ir/src/ftti_realized.rs`: `L + R_take + W + ε + R_mon`).
play_launch states none. So today the two realizers can agree on every verdict
in the suite and still report the same violation at different times, or never,
and no test notices.

## 2. The inventory

### 2.1 Which keys each realizer monitors

| Key | play_launch rule | nano-ros rule | ros-contract trace kind |
|---|---|---|---|
| `sub.max_outage` | `outage-runtime` | `silence-runtime` | `Outage` |
| `sub.max_latency` (a late take) | folded into outage (a late take is lost) | `late-take-runtime` | none of its own |
| `sub.availability` | `availability-runtime` | none | `Availability` |
| `sub.outages` | `outages-runtime` | none | `Outages` |
| `topics.lossless` | `lossless-runtime` | none | `Lossless` |
| `links.max_transport` (one take) | `transport-runtime` (take minus publish by stamp, widened by the link's ε; untimed link unverified, #141) | none | none |
| `pub.min_rate` | `rate-hierarchy-runtime` | `rate-hierarchy-runtime` | `MinRate` (nano-ros runs it) |
| `sub.min_rate` | `sub-rate-runtime` | none | `SubMinRate` |
| `max_rate` | `max-rate-runtime` | none | none |
| `arrival_curve`, `srv.min_interarrival` | `arrival-curve-runtime` | none | none |
| node path `max_latency` (one job) | `path-latency-runtime` (input path: take to the same thread's publish of the take's stamp; timer path: one callback, from `JobEnd`) | none | none |
| event chain `max_latency` | `max-latency-runtime` | `max-latency-runtime` (path), `route-latency-runtime` (route) | none |
| `max_jitter` | `max-jitter-runtime` | none (`release-jitter-runtime` is a timer's) | none |
| `miss` (event chain) | `miss-window-runtime`, `miss-consecutive-runtime` | `deadline-miss-runtime` (single misses only) | `Miss` |
| feedback loop `max_latency` | `loop-latency-runtime` (end of run only) | none | none |
| `sub.max_publish_age` | `publish-age-runtime` (each take, by its sample's publish instant minus its stamp; a take read before its publish is held up to 1 s) | none | none |
| `srv.max_response` | `max-response-runtime` (server take to its response, by sequence number and writer; unanswered when the bound passes) | none | none |
| `cli.timeout` | `call-timeout` (observation, not counted); `on_timeout` not judged yet (#139, ros-contract register pending) | none | none |
| `source_latency` | `source-latency-runtime` | none (recorded, not judged) | `SourceLatencyExternal` (ros-contract #109, for external topics) |
| `fault_reaction.within` | `reaction-within-runtime` | `route-deadline-runtime` | none |
| `hazards` (detect, react, recover), levels, `safe_state` | `hazard-*`, `level-within`, `mode-availability`, `safe-state-violated`, `final-element-silent` | `hazard-*`, `check_rung` | none |
| `count`, `created` | `endpoint-count-runtime` (PR #68) | none | `Creations` (ros-contract #106) |
| timer overrun, alive supervision, stack, mode switch | none | `timer-overrun-runtime`, `alive-supervision-runtime`, `stack-headroom-runtime`, `mode-switch-runtime` | none |

Two things stand out. The same key has different rule ids (`outage-runtime` /
`silence-runtime`), so a report cannot be compared by id. And of the 17
nano-ros rules, one runs ros-contract traces; play_launch runs seven trace kinds, all
verdict-only.

### 2.2 How long each takes to notice, as implemented

play_launch (constants: sweep `PERIOD` 10 ms, `monitor.rs:27`; `CPU_LIMIT` 2 ms
a period, a sweep cut short carries over, `monitor.rs:31`; `drop::SETTLE_NS`
1 s, over a link whose clocks are not synchronised only; a take whose publish
is unread is held, at most 1 s):

| Trigger | Detection after the breach |
|---|---|
| Silence (outage, availability, outages, rate gaps, hazard silence, final element, reaction within) | the first sweep that **begins** after the breach, plus that sweep: at most one period plus one sweep, unbounded if sweeps keep being cut short; plus the hold, when a take waits for its publish |
| An event that is itself the violation (late publish, arrival curve, source latency, creation count) | the ring wait: up to one period plus the sweep |
| Loss (`lossless`) | per subscription, the first complete sweep that **begins** after `pub + max_latency + ε` of that subscriber, plus that sweep: at most one period plus one sweep after the breach (#33, #96). Over a link whose clocks are not synchronised, where only a sample never taken is lost, at `pub + max(1 s, max_latency)` plus a sweep |
| Event chain `max_latency` | at the late output plus the ring wait; **a missing output is never reported** |
| Feedback loop | at the end of the run only |

nano-ros (from nros 241's survey, 2026-12-23): checks run at the top of each
spin, after dispatch, or at dispatch end; a verdict waits in a 4-deep queue
for a spin with slack, at most `REPORT_DEFER_MAX_US` = 1 s. Silence is judged
"within one pass" of the window end (the park is woken by
`silence_next_due_us`); a late take on the next spin; a route deadline within
one park granule, except a stuck callback under `mechanism: executor`, which is
caught only when it completes.

### 2.3 Defects the inventory found in play_launch

These are bugs against ros-contract's definitions today, independent of this proposal,
filed as issues (1 and 3 P1, the rest P2):

1. **Nothing is judged at the end of the run.** (#81) After stop, the monitor drains
   the rings with `observe` only, never `tick` (`monitor.rs:337-347`). Silence
   at the end of a run, the last second of lossless publishes, and pending
   chain activations are never judged. ros-contract's traces judge up to `end_ms`.
2. **An event chain's missing output is never a violation.** (#83) `max-latency-runtime`
   judges only when an output arrives. ros-contract's formula `□ (pub_in → ◇_[0,max] pub_out)`
   is broken at `t_in + max` with no output at all.
3. **Ring order decides some verdicts.** (#82) When the output's ring is read before
   the input's in one sweep, `check_max_latency` skips the instance silently
   and the miss monitor counts a false miss. Outage already holds such a take
   until its publish is read; the chain monitors need the same.
4. **A violation carries no emit time** (#84), and `timestamp_ns` means the breach for
   outage and outages but the event or tick time for every other rule.
5. **Detection is unbounded under a flood** (#85), because a sweep cut short by
   `CPU_LIMIT` keeps its old start and the next one begins later.

## 3. Proposal: what "defined once" means

Split each check into the part that is the contract's and the part that is the
realizer's.

### 3.1 ros-contract states the breach instant

For each key, next to its predicate, ros-contract states the **breach instant** `t_b`:
the earliest instant at which the trace up to then decides the violation. It
depends only on the trace and the contract, so it is the same for every
realizer, and ros-contract's reference judge can compute it.

| Key | `t_b` |
|---|---|
| `max_outage` | the last on-time take (or the creation, plus the discovery allowance on the first interval) plus `max_outage`, the time accruing only while expected |
| `availability` | the instant a window's down-time exceeds `(1 − min) · over` |
| `outages` | the start of the `max + 1`-th episode in a window |
| `lossless` | `pub + max_latency` of the subscriber that lost it |
| `pub.min_rate`, `sub.min_rate` | the last publish (or take) plus `1/f + tol` |
| event chain `max_latency` | `t_in + max_latency`, whether or not an output ever comes |
| `miss` | `t_in + max_latency` of the activation that breaks the window |
| feedback loop `max_latency` | the publication plus `max_latency` |
| `max_jitter`, `arrival_curve`, `min_interarrival`, `max_rate`, `source_latency` | the event that breaks it |
| `fault_reaction.within` | the violation plus `within` |
| `count` / `created` | the creation past `count`; for `init`, the first spin (under-count) or the late creation |

Across a link with a stated clock offset ε, a take within ε of `max_latency`
is undecided (ros-contract #108). `t_b` counts it on time, so the instant is one the
trace decides whatever it was. play_launch judges `max_outage`, `availability`
and `outages` twice, as ros-contract's `undecided` does: with the undecided takes on
time (what it reports) and with them late. A bound only the second breaks is
reported at the end of the run as `outage-unverified`,
`availability-unverified` or `outages-unverified`, never as a violation (#99).

`t_b` is a consequence, in the sense of `contract-primitives.md`: computed from
facts and requirements, never written. It belongs in ros-contract beside `judge_trace`,
which already holds the predicates as code.

### 3.2 Each realizer states its detection delay

The **detection delay** `D = t_report − t_b` is the realizer's. Most of it is
a property of the realizer's code, not of the host: play_launch's sweep
period and `CPU_LIMIT`, nano-ros's report deferral, "within one pass" and park
granule. `host-facts.md` §5 keeps such facts (pass facts, probed from the
binary) out of the platform file, so `D` is split (nros 241, early review):

- **The formula and its code-side terms** are stated by the realizer, per rule
  id, beside the list of term ids its analysis charges. They change with the
  realizer's code, not with the board.
- **The host-dependent terms** (the tick, a timer's jitter, the clock offset ε
  across a link) come from `measured.<target>`, as any charged term does.

Per trigger class, as the realizers stand today:

| Trigger class | play_launch (Linux): code terms | nano-ros: code terms | host terms |
|---|---|---|---|
| silence: decided by the clock | `sweep_period + sweep_max` (needs fix 5 to be a bound) | `park_granule + spin_max`, plus the report deferral | the tick, where the park rides on it |
| event: decided by an arrival | `sweep_period + sweep_max` (ring wait) | the next spin, plus the report deferral | ε, for a late take across a link |
| completion: decided when a callback ends (a stuck callback) | not applicable | the overrun, unbounded under `mechanism: executor` | none |

`D` runs from the breach to the monitor knowing, which is what an FDTI
charges: a reaction starts when the detector knows. The report deferral
(writing a note, nano-ros's 1 s batching) is a second term, `R`, which matters
to an outside observer and which the analysis adds only where a reaction goes
through the report (6.2).

**Where play_launch states it (#32 step 1).** `runtime_enforcement/detection.rs`
holds one row per rule id the engine emits as a violation: its trigger class
(clock or event), its code terms (`monitor.sweep_period`, the 10 ms
`interception::monitor::PERIOD`, and `monitor.sweep_max`, the 2 ms
`CPU_LIMIT`), and the ids of its host terms (`M.kernel_release_latency` for
the monitor thread's wake-up; also `M.clock_offset` for `lossless-runtime`,
decided at the far end's publish plus `max_latency`). Notes
(`*-unverified`, `*-unjudged`) detect nothing and have no row. A unit test
scans the engine for the rule ids it writes and fails on one with no row,
or on a row no source writes. In a debug build `RuleEngine::report` also
asserts the row of every violation it writes, which catches an id built at
run time in any test that emits it. Point 3 of section 4 runs as
`rlm_cases_are_known_within_the_stated_detection_delay`, described there.

A realizer may state **no bound** for a trigger class; the FDTI is then NOT
BOUNDED, naming it, as the response-time analysis does for a missing fact.
play_launch intends a bound for every class (#85 gives it one under a flood).

### 3.3 Each violation reports both instants

A realizer's violation record carries `breach_ns` (its own computation of
`t_b`) and `reported_ns`. play_launch's `RuntimeViolation` gains the second
and fixes the meaning of the first (defect 4).

Each record also says how late its own report can be (play_launch #148):
`detection_delay_ms` runs from the instant up to which the monitor had
judged everything before the sweep that found the violation, to
`reported_ns`. `detection_bounded` says whether that delay is within
`realtime.monitor_delay_ms` and the monitor ran at its planned real-time
priority. Both are per record, since a run-wide flag would mark every
verdict of a run that was late once. Both are absent when no monitor sweep
judged the record.

### 3.4 One rule id per key

ros-contract names the rule id of each key's monitor (`outage-runtime`, not
`silence-runtime`), next to the key in `dynamic.md`, so two realizers'
reports compare by id. A realizer-only rule (stack headroom) keeps its own.

## 4. The shared trace table

ros-contract's run-time cases (`conformance/*/case.json`) gain an optional
`breach_ms`: the expected `t_b`, which ros-contract's own judge must reproduce
(`judge_trace` returns the verdict and the breach). A realizer's adapter then
checks three things on each case:

1. the verdict, as today;
2. its reported breach equals `breach_ms` (a clock-free fact of the trace);
3. its monitor knows at most its stated `D` after it, with the trace replayed
   at the realizer's own cadence (sweeps every 10 ms for play_launch; spins
   for nano-ros).

In play_launch, point 3 replays each case that states `breach_ms` the way
the monitor thread does (`Monitor::sweep`): a sweep starts every `PERIOD`,
reads every event up to its start, then ticks at its start. The first
violation carrying rlm's breach must be written by a sweep that starts
within the rule's code bound of it. The test
`a_sweep_slower_than_the_stated_delay_fails_point_three` sweeps every 48 ms
against the stated 12 ms and expects the failure. Every family with a
stated breach is driven: K36 `Creations` through the creation monitor
(also realized for the verdict and the breach, which is the creation or
first spin that breaks the count), and K52 `CallTimeout` through
`on-timeout-runtime` (sends, responses paired with the latest send, and the
reaction's output publishes; a case whose outputs carry provenance would
be listed, since a trace cannot give the engine that). A case the engine
does not yet judge as rlm does is listed in `KNOWN_GAPS` with its issue and
must still fail; the list is empty since #346 (a late retry is judged
against ε, the client path's stated release jitter: the largest jitter its
sending timer paths state, unstated if any sending path states none).

Charging `D` in an FDTI is not needed (#32, comment of 2026-12-26):
ros-contract's FDTI charges the detectors in the nodes (`qos`,
`diagnostics`, `application`), and no contract reaction starts from
play_launch's report. A reaction driven by the realizer would need a new
mechanism (`platform`) in ros-contract, a design of its own.

Point 2 catches a monitor that decides at the wrong instant, which is what
defects 2 and 3 are. Point 3 catches a realizer whose stated delay is not
true. Every case also runs to its `end_ms`, so defect 1 fails it.

Both realizers report each (rule, endpoint) once, so a case pins the first
breach only, and one case has a second breach that must not move the first's
timing.

To start, the cases for the keys both realizers monitor: `max_outage`
(nano-ros's `silence-runtime`), the late take, `pub.min_rate`, and
`fault_reaction.within`. nros 241 named rules 1, 2 and 6 as nano-ros's next.

## 5. Who owns what

The shared timing note (section 12.3, Q12, signed off 2026-12-19) puts the
meaning of each run-time check and its detection-time formula in
play_launch's library. Since then, ros-contract's conformance suite has grown a
reference judge (`check::conformance::judge_trace`) that holds the predicates
as code, and both realizers already link it. This proposal puts `t_b` there,
in ros-contract, as a consequence of the contract, and keeps in play_launch's library
only what is analysis: how the stated delays enter an FDTI. Each realizer
states its own `D` formula in its own code (3.2). That amends Q12;
play_launch's position is in 6.1, and the amendment needs nros 241's sign-off
for ros-contract.

## 6. Open questions, with play_launch's position

play_launch's answers (play 142 manager, 2026-12-23). nros 241 decides for ros-contract.

1. **Where `t_b` lives.** In ros-contract's `judge_trace`. The meaning of a key is
   ros-contract's: ros-contract specifies, the realizers follow. play_launch's library keeps
   what is analysis. This amends shared-timing Q12, and **asks nros 241 to
   sign off that amendment**.
2. **The report deferral.** A separate term `R`, not part of `D`: `D` is the
   breach to the monitor knowing, which an FDTI charges; `R` is added only
   where a reaction goes through the report.
3. **Unbounded cases.** A realizer may state "no bound" for a trigger class,
   and the FDTI is then NOT BOUNDED, naming it (missing is never zero).
   play_launch intends a bound for every class; #85 is the flood case.
4. **The late take.** As ros-contract's `max_latency` row says: a late take counts as
   lost and is judged through `max_outage` and `lossless`, not by itself. A
   realizer may log it as info. **Question for nros 241**: should nano-ros's
   `late-take-runtime` become info?
5. **Dedup.** The table pins the first breach per (rule, endpoint), since both
   realizers report once; one case checks that a second breach does not
   change the first's timing.

## 7. Work, once agreed

- ros-contract: `breach_ms` in the case format; `judge_trace` returns it; `t_b` per key
  in `dynamic.md`; rule ids per key; cases for the four shared keys first.
- play_launch: fix defects 1-5 (issues first); `reported_ns`; adapter checks
  breach and delay; state `D` per rule id beside its charged ids, with host
  terms from `measured.<target>`.
- nano-ros: adapter for rules 1, 2, 3, 6; state `D`.
