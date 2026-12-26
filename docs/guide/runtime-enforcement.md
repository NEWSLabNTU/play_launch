# Runtime contract enforcement

`play_launch check` grades a contract against the launch file — the topics,
the endpoints, the arithmetic over declared rates and budgets. It cannot tell
you whether the system that came up actually publishes at 100 Hz, whether the
message on the wire is the type the contract names, or how long after a lidar
went quiet the brake command appeared. `--enforce-rules` does: it watches the
running system and reports each declared claim the run breaks, and in
`strict` it ends the run when one does.

It sees the run through **message interception**. `libplay_launch_interception.so`
is `LD_PRELOAD`ed into every process play_launch spawns and hooks four rcl
calls — `rcl_publisher_init`, `rcl_subscription_init`, `rcl_publish` and
`rcl_take` — writing a fixed-size record per event into a lock-free SPSC ring
in shared memory (one ring per child, `memfd` + `eventfd`), which a consumer
task in play_launch drains every 10 ms and feeds to the rule engine. That is
the engine's **only** event source: no interception, no rules, no matter what
`--enforce-rules` says. Everything in the "Preconditions" section below exists
because that sentence used to be true silently.

## Getting a violation on screen

The fixture is two `demo_nodes_cpp` nodes under `/pure_test`,
`tests/fixtures/simple_test/launch/pure_nodes.launch.xml`; the talker
publishes `/pure_test/chatter` at about 1 Hz. Write a contract that demands
more than that.

Contracts arrive through the overlay channel, a tree mirroring the launch
tree: `<overlay>/<pkg>/launch/<stem>.contract.yaml`. A launch file given as a
raw path resolves to the package name `_`, so this one goes at
`contracts/_/launch/pure_nodes.contract.yaml`:

```yaml
version: 1
nodes:
  talker:
    pub:
      chatter:
        min_rate: 1000Hz
  listener:
    sub:
      chatter: {}
topics:
  /pure_test/chatter:
    type: std_msgs/msg/String
    pub: [talker/chatter]
    sub: [listener/chatter]
```

```bash
play_launch launch \
  --contracts ./contracts \
  --enforce-rules warn \
  tests/fixtures/simple_test/launch/pure_nodes.launch.xml
```

Two lines matter. The first is printed before anything spawns and says where
the events are coming from:

```
INFO  Interception: enabled, implied by --enforce-rules Warn (1 declared topics, 0 externals to check against; ...)
```

The second lands about six seconds in — the rate rule needs half a second of
publishing to estimate a rate, and the talker's own first message takes a
while:

```
WARN  [runtime] topic '/pure_test/chatter' publisher '/pure_test/talker/chatter'
      measured rate 1.20 Hz < declared min_rate (1000 Hz) (rate-hierarchy-runtime)
```

and in the bundle, `play_log/<ts>/runtime_violations.jsonl`:

```json
{"rule_id":"rate-hierarchy-runtime","severity":"error","fqn":"/pure_test/chatter","message":"topic '/pure_test/chatter' publisher '/pure_test/talker/chatter' measured rate 1.20 Hz < declared min_rate (1000 Hz)","timestamp_ns":2174550538351001}
```

Run the same thing with `--enforce-rules strict` and it stops being a report:

```
WARN  [runtime] topic '/pure_test/chatter' publisher ... (rate-hierarchy-runtime)
WARN  [runtime] Strict enforcement violated (rate-hierarchy-runtime on /pure_test/chatter)
      — initiating shutdown
Error: --enforce-rules strict: runtime contract violation rate-hierarchy-runtime
       on /pure_test/chatter ended the run
```

Exit status 1, six seconds after startup, nodes gone. That is the CI shape:
the transcript names the rule and the topic, so a red build says what it
measured.

The same works from a resolved model, because the model carries the contracts
the resolve saw:

```bash
play_launch resolve --contracts ./contracts -o system_model.yaml \
  tests/fixtures/simple_test/launch/pure_nodes.launch.xml
play_launch up --enforce-rules strict system_model.yaml
```

Enforcement on `up` reads `contracts:` out of the model — a model resolved
without `--contracts` carries none. Under the default `--enforce-rules warn`
such a run has no interception layer at all, so no rule runs; written
explicitly (`--enforce-rules warn`), or with `--interception on`, the engine
still checks the structure (see `graph-deviation-runtime` below and
[Preconditions](#preconditions-the-mode-has-an-event-source-or-says-it-has-none)).

## The modes

`--enforce-rules <mode>`, default `warn`.

| mode | rules | `runtime_violations.jsonl` | exit |
|---|---|---|---|
| `off` | not evaluated; no engine is built | not written | unaffected |
| `warn` (default) | evaluated, each violation logged at `warn!` | written | unaffected — a violating run still exits 0 |
| `strict` | evaluated and logged | written | **non-zero** on the first violation at or above `error`, naming rule and FQN |
| `record-only` | evaluated and logged | **not written** | unaffected |

`record-only` is the odd one. Its purpose is to collect
`interception/events.jsonl` for an offline pass (`play_launch measure`, the
Chrome trace, `scripts/verify_graph.py`) without producing a violations
artifact — but it does build the engine and does evaluate the rules, so you
will still see `[runtime]` lines on the terminal. Only the JSONL is withheld.

`strict` is the CI mode, and it is the only one that can fail a pipeline.
`warn` is the mode to develop against: a violating run still exits 0, so the
first read of a new contract is a list rather than a stop.

## Preconditions: the mode has an event source, or says it has none

The engine watches interception and nothing else, so the two settings have to
agree. They are resolved in one place, by precedence, highest first:

1. `--interception on|off` on the command line
2. an explicit `interception: enabled:` in the `--config` YAML
3. implied **on** when `--enforce-rules` is anything but `off` **and** there
   is something to enforce: a contract resolved into the model, or
   `--enforce-rules` was written on the command line rather than left at its
   default
4. otherwise off

So a plain launch with no contract runs as `ros2 launch` would, with no
`LD_PRELOAD` layer and nothing written per message. That is deliberate: under
the old rule (implied whenever the mode was not `off`) a contract-free Autoware
stack wrote 40 GB of `play_launch.log` and 3.8 GB of `interception/` in five
minutes. A launch whose contract resolves is still enforced by default
(#0031).

The startup `info` line reports the answer *and the decider*, because those
are different questions — one tells you whether rules will run, the other
tells you which file to edit:

```
INFO  Interception: enabled (--interception on)
INFO  Interception: enabled, implied by --enforce-rules Warn (3 declared topics, 0 externals to check against; ...)
INFO  Interception: off (no contract to enforce and none asked for; `--interception on` records anyway)
```

`--interception off` (or `interception.enabled: false`) under a mode that
would have wanted interception warns that no runtime rule can fire, and under
`strict` it is an error before the first spawn.

### What a contract-free run no longer has

Because interception is off by default when no contract resolved, three things
that need it are absent from such a run unless you pass `--interception on`
(or write `--enforce-rules` explicitly, which also implies it):

- **The contract-independent rules.** `graph-deviation-runtime` and
  `qos-match-runtime` read no contract field — they compare the running
  system against the model and against itself — but they still need the
  event source, so they do not run.
- **`interception/events.jsonl`**, the per-message record
  `play_launch measure` reads. It is off unless asked for
  (`--record-events`, `interception.events: true`, or the web UI's "Record
  events" toggle while the run goes), and only takes effect on a run that
  intercepts.
- **`interception/endpoints.tsv`**, which `play_launch contract capture`
  reads to write a first contract for a system that has none. Since such a
  system has no contract by definition, the run you capture from must be made
  with `--interception on`.

A non-`off` mode can still end up with no event source two ways, and neither
is allowed to be quiet.

**You switched interception off deliberately.** Under `warn` or `record-only`
this warns, once, before spawning:

```
WARN  --enforce-rules warn has no event source: interception is disabled by
      --interception off. The runtime rule engine observes ONLY the LD_PRELOAD
      interception layer, so no rule will be evaluated and no
      runtime_violations.jsonl will be written. Pass `--interception on` (or drop
      the explicit disable) to enable it, or `--enforce-rules off` to stop asking
      for enforcement.
```

Under `strict` the same text is an **error before the first spawn** — exit
non-zero, no `play_log` bundle, no node started. A gate that exits 0 having
measured nothing is worse than one that fails.

**The library is not on disk.** `libplay_launch_interception.so` is a separate
build artifact (`just build-interception`; the wheel ships it in `lib/`).
play_launch looks only at `$PLAY_LAUNCH_INTERCEPTION_SO` when that is set;
otherwise at `<bin>/../lib/`, then in the source tree it was built in. Not
finding it gets the same ruling: a
warning under `warn`, a refusal before spawn under `strict`, naming the
library rather than just the mode.

Interception is not free, and turning a mode on is what asks for it: about
150 ns per publish or take (0.15% of a core at 10k msg/s, measured in phase
58 W2 — `CLOCK_THREAD_CPUTIME_ID` at 85 ns against `CLOCK_MONOTONIC`'s 17).
Recording every message to `interception/events.jsonl` (one ~110-byte line
each) costs more than that — roughly tripling play_launch's own CPU at high
rates — so it is off by default and enforcement does not need it. Ask for it
with `--record-events`, or switch it on and off while the run goes from the
web UI.

## What `strict` actually does

**It trips at `error`, not at `warning`.** The engine writes two severities,
and they mean different things: `error` is a claim the contract made and the
run broke; `warning` is something the tool noticed but cannot settle from the
launch tree alone. `graph-deviation-runtime` is warn-only by design — a
running graph is always a superset of what a launch file declares — so a gate
that tripped on warnings tripped 57 ms into every run, before any rule with a
measurement window had a chance to evaluate. Warnings keep their log line and
their JSONL record; what they no longer do is end a run. (The threshold is a
seam in the engine, not a flag: there is no `--strict-on` to lower it today.)

**The three rcl-internal topics are implicitly external.** Every ROS 2 node
creates `/rosout` and `/parameter_events` publishers before a line of user
code runs, and no author writes a requirement about them, so the runtime view
seeds `/rosout`, `/rosout_agg` and `/parameter_events` as known topics and
`graph-deviation-runtime` never fires on them. This is a seeding of the
*runtime* view only — the contracts' own `external:` marks are untouched,
and the static checker does not know about it.

**The teardown is a real teardown.** On the first violation at or above the
threshold the watcher calls the same `initiate_shutdown` the SIGTERM path and
`--on-startup-failure exit` call: SIGINT to the process group (then each
process's own `sigterm_timeout`/`sigkill_timeout`, as `ros2 launch`), the shutdown
broadcast, and the member handle's shutdown, in that order. It used to send
only the broadcast, which left every actor waiting on a child nobody had
signalled — the supervisor stayed alive with its nodes still running until an
outside SIGINT arrived.

**The exit message names the violation.** `play()` returns an error built from
the first violation that crossed the threshold, recorded before the flag is
published so the watcher can never see a trip with no reason beside it:

```
Error: --enforce-rules strict: runtime contract violation <rule-id> on <fqn> ended the run
```

Checked before `--on-startup-failure`'s own check, because a member that
failed during a strict teardown is a consequence of the teardown, not the
cause.

## The rules

Twenty-eight rule ids. "Contract field" is what a rule reads to have an opinion;
a rule with none is comparing the running system against itself.

| rule id | severity | reads | fires when |
|---|---|---|---|
| `graph-deviation-runtime` | warning | the model's topic set — `structure.topics` (declared `topics:` plus topics derived from the launch file's own remaps) and `contracts.externals` | a publisher or subscription is created on a topic that set does not contain. The three rcl-internal topics are exempt |
| `consistency-runtime` | error | `topics.<t>.type` | the runtime message type (from rosidl introspection) disagrees with the declared one |
| `qos-match-runtime` | error | — (observed QoS on both sides) | an observed publisher's reliability or durability cannot satisfy an observed subscriber's, at endpoint creation; and on every DDS `OFFERED_QOS_INCOMPATIBLE` / `REQUESTED_QOS_INCOMPATIBLE` |
| `rate-hierarchy-runtime` | error | `nodes.<n>.pub.<e>.min_rate` | a publisher left a gap between two publishes, or has been silent, longer than `1 / min_rate` plus the release jitter of the timer producing it. The gap counts only time while a mode publishes the topic, as an outage does, and starts at the publisher's first publish. Without a stated jitter the bound is unverified: logged once as `rate-unverified`, never counted as a violation |
| `max-rate-runtime` | error | `nodes.<n>.pub.<e>.max_rate`, `nodes.<n>.sub.<e>.max_rate` | an endpoint had two events closer together than `1 / max_rate`: a publisher's publishes, or one subscription's takes. This is "at most `1 + max_rate · Δ` events in any interval of length Δ", so two at the same instant breach it. Judged by the endpoint's own declaration; with its node not known yet, the most permissive declared `max_rate` on the topic |
| `outage-runtime` | error | `nodes.<n>.sub.<e>.max_outage`, `max_latency`; the platform file's `discovery.allowance` | a subscription went longer than `max_outage` with no on-time take, a take being on time when it comes within `max_latency` of its publish (every take is, with no `max_latency` or over a link whose clocks are not synced). The clock starts when the subscription is created, not at its first take, so a first sample that never arrives counts; the discovery allowance widens the first interval only. Reported once per interval, the moment it passes the bound. A subscription's first 10 episodes (`OUTAGE_EPISODES_WRITTEN`) are written one by one; later ones still count in the run's total, and are written as one summary per subscription (how many, and the longest that ended) at most once a minute and at the end of the run |
| `availability-runtime` | error | `nodes.<n>.sub.<e>.availability` | in some window of `over`, the time the subscription spent past its `max_outage` exceeded `(1 - min) × over`. Reported when the budget is spent, and again only after the window recovers |
| `outages-runtime` | error | `nodes.<n>.sub.<e>.outages`, `max_latency`; the producing timers' rate and release jitter | more than `max` outage episodes started in a window of `in`. An episode starts in a gap between on-time takes the moment the gap passes the topic's nominal gap: the fastest producing timer's period plus its jitter, plus the subscriber's `max_latency` (the discovery allowance widens the first gap). One episode per gap, however long; the window is half-open, so two starts exactly `in` apart never share one. Reported once, and again only after the window has recovered |
| `outages-unverified` | log only | `nodes.<n>.sub.<e>.outages` | the topic's nominal gap is unknown (a producing timer's jitter or the subscriber's `max_latency` is unstated), so an episode cannot be told from a healthy gap; never counted as a violation |
| `chain-outage-runtime` | error | `event_chains.<c>`, the `max_outage` of each subscriber of its outputs | an end subscription of the chain took no sample carrying a stamp the chain's input published after the last such sample, for longer than its `max_outage`: an outage of fresh data, even where the end kept taking (a node republishing a cached input). Judged from the end's first such take on; a take whose input publish is not read yet (waiting up to 1 s) is the furthest the end is judged to, so a stream of takes that never resolve cannot hold the verdict off. One episode at a time |
| `chain-outage-unverified` | log only | `event_chains.<c>` | 20 takes at the chain's end carried no stamp its input published (a node restamps, or the chain crosses a timer that does not carry it), so its outage on fresh data is not judged; once per chain, never counted as a violation |
| `source-latency-runtime` | error | `nodes.<n>.pub.<e>.source_latency` | a publisher published a sample later after the instant its `header.stamp` names than its `source_latency` allows. The publish is timed on the wall clock |
| `source-latency-unverified` | log only | `nodes.<n>.pub.<e>.source_latency` | the publisher's messages carry no `header.stamp`, or stamps more than an hour from the wall clock (a node on `use_sim_time`, or a stamp counted from boot), so the age is not observable and the bound is not judged |
| `source-latency-external-runtime` | error | `topics.<t>.external.source_latency`, the subscriber's `max_latency`, the target's `measured.<target>.clock_offset.<l>` for the link it names | a subscriber took a sample of a topic whose producer is outside the launch more than `source_latency + max_latency + ε` after its `header.stamp`, ε the target's bound on the offset between the two clocks. Which side was late cannot be told apart. Without a `max_latency`, a stated ε, or a wall-clock stamp, the take is `source-latency-unverified` (log only, once per subscription) |
| `publish-age-runtime` | error | `nodes.<n>.sub.<e>.max_publish_age` | a subscription took a sample that was published later after the instant its `header.stamp` names than the subscriber's `max_publish_age` allows. Each take is judged by its sample's publish, matched by stamp and timed on the wall clock, not by the take itself: the time from publish to take is `max_latency`'s, judged by `outage-runtime`. A take read before its publish waits for it, at most 1 s. A subscription's first 10 violations are written one by one; later ones still count in the run's total, and are written as one summary per subscription (how many, and the oldest) at most once a minute and at the end of the run |
| `publish-age-unverified` | log only | `nodes.<n>.sub.<e>.max_publish_age` | the topic's messages carry no `header.stamp`, a stamp is more than an hour from the wall clock (`use_sim_time`, or counted from boot), or the publish of a taken sample was never observed (an external producer, or a publish before the run began), so the publish age is not known; once per subscription, never counted as a violation and never passed |
| `max-response-runtime` | error | `nodes.<n>.srv.<e>.max_response` | a server answered a request later than its `max_response` after taking it, or had not answered it when the bound passed (reported then). The take and the response are paired in the server's process by the request's sequence number and writer |
| `max-response-unverified` | log only | `nodes.<n>.srv.<e>.max_response` | the server sent a response whose request it was not seen to take, so that response time is not known; once per server, never counted as a violation and never passed |
| `call-timeout` | observation (warning, not counted) | `nodes.<n>.cli.<e>.timeout` | a client got no response within its `timeout`, so its `on_timeout` follows. The timeout is the degraded path the contract declares and the static walk charges it, so this is written beside the violations but never counted and never fails a strict run. It names the server's `max_response` verdict so far, and how many responses the client took after its timeout (counted, not judged) |
| `on-timeout-runtime` | error | `nodes.<n>.cli.<e>.on_timeout` | what a client did once its `timeout` passed broke its `on_timeout` (ros-contract K52): a retry sent before its backoff ended, or, for `{ reaction: <chain> }`, no publish on the chain's outputs within R of the last attempt's timeout, R being the route the static check charged the reaction. A publish within R does not show the reaction held, since nothing links the client's give-up to it, so that case, a late retry without the client path's release jitter, and `{ enters: <mode> }` are `on-timeout-unverified` (log only, once per client), never passed |
| `lossless-runtime` | error / warning | `topics.<t>.lossless`, each subscriber's own `max_latency` | error: on a `lossless` topic, a subscriber did not take a sample within its own `max_latency` of the publish (never, or late; late counts as lost). Over a link whose clocks are not synchronised only a sample never taken counts. Each publish is matched to its takes by `header.stamp`, or for a type without one by its writer's GID and publication sequence number (Fast DDS, Zenoh), and decided at least 1 s after it, since the rings drain in turn; a subscription is charged from its creation plus the discovery allowance, and by sequence number only from the first sample it took from each writer (a writer that restarts has a new GID, so a new first). warning: a DDS `MESSAGE_LOST` event |
| `depends-on-runtime` | warning | `topics.<t>.depends_on` | a subscriber of the topic took a sample before its node had taken any sample of the topic it depends on, though one was published after the node's own subscription to that topic was created and the discovery allowance (`discovery: { allowance }`) passed: it could not use that sample. Once per subscription. Which sample of the other topic a given one needs is the application's, so only "none yet" is judged |
| `depends-on-unverified` | log only | `topics.<t>.depends_on` | a sample was taken before any sample of the topic it depends on could have reached its node (none published since its subscription to it was created and matched), or by a node interception could not name; once per topic, never counted as a violation |
| `transport-runtime` | error | `links.<l>.max_transport` (the link `nodes.<n>.sub.<e>.link` names), the target's `measured.<target>.clock_offset.<l>` | a subscription took a message later after its publish than its link's `max_transport`, plus the clock offset ε where the target states one. Each take is matched to its publish by `header.stamp`; a take read before its publish waits for it, at most 1 s. The first take over the bound is the subscriber's violation; at the end of the run a subscriber with more than one, or with takes not judged (dropped while 4096 waited for their publish, or whose publish was never read), is summarised with the counts and the worst |
| `late-take` | information (log only) | `nodes.<n>.sub.<e>.max_latency` | a subscriber took a message later than its `max_latency` after its publish (past `max_latency + ε` across a link whose target states ε). Not a violation by itself, as ros-contract defines: the take counts as not on time for `max_outage` and as lost on a `lossless` topic. The first late take of each subscription is logged with its latency, and the end of the run counts them with the worst; `--enforce-rules strict` never fails on it |
| `transport-unverified` | log only | `links.<l>.max_transport` | the link's clocks are not synchronised and the target states no clock offset, so only arrivals can be timed; or the topic's messages carry no `header.stamp` and the take no sample number from the middleware (Cyclone DDS gives none); or a take came within ε of the bound, within or over depending on how the clocks differ. Once per subscription, never counted as a violation and never passed |
| `arrival-curve-runtime` | error | `sub.<e>.arrival_curve`, `sub.<e>.min_interarrival`, `srv.<e>.min_interarrival` | a subscription took more messages in a window than its arrival curve allows, or two takes closer than its `min_interarrival`; a service server took two requests closer than its `min_interarrival` |
| `lossless-unmonitored` | log only | `topics.<t>.lossless` | the topic's messages carry no `header.stamp` and its publisher's middleware numbers no sample (play_launch reads Fast DDS's and Zenoh's numbers, Cyclone DDS gives none), so loss cannot be observed; the bound is unverified, never counted as a violation |
| `lossless-unverified` | log only | `topics.<t>.lossless` | a subscriber of the topic states no `max_latency`, so when a sample counts as lost is unknown; or, on a type without a stamp, its takes carry no sample number (Cyclone DDS, a content-filtered subscription, a take with no message info). Its samples are not judged (once per subscription), never given a constant bound |
| `max-latency-unverified` | log only | `nodes.<n>.sub.<e>.max_latency` | the topic's messages carry no `header.stamp`, and the take no sample number from the middleware (Fast DDS and Zenoh give one, Cyclone DDS does not), so a take cannot be timed against its publish; every take counts as on time for `max_outage`, never counted as a violation |
| `path-latency-runtime` | error | `nodes.<n>.paths.<p>.max_latency` | one job of a node path took longer than its `max_latency`. An input-triggered path's job runs from the take of one of its inputs to the publish, on the same thread, of one of its outputs carrying the same `header.stamp` (the latest such take). A timer path's job is one timer callback that publishes one of the path's outputs on its thread, from the callback's start to its latest such publish (ros-contract K53), not to the callback's end (in a multi-threaded executor that holds the thread's wait on the executor's lock, #202); a callback that publishes none of them is not a job of the path, nor is one whose only published outputs of the path are also published by another timer's callbacks (a path whose outputs all are such is `path-latency-unverified`). A job is judged once the output that attributed it has been published for 10 s, or at the end of the run. Callback boundaries are recorded for real-time processes, and for every process under `--record-events`. The first 10 violations of a path are written one by one; later ones still count in the run's total and are written as one summary per path at most once a minute and at the end of the run. With `miss` stated on the path, a late job is a counted miss, logged once at info, and the window decides (`path-miss-window-runtime`) |
| `path-miss-window-runtime`, `path-miss-consecutive-runtime` | error | `nodes.<n>.paths.<p>.miss` (with its `max_latency`) | more than `max` of the path's last `in` jobs, or a run of more than `max_consecutive`, took longer than its `max_latency`. With `miss` stated, `max_latency` is a weakly-hard deadline (ros-contract 4.3): one late job is a counted miss, not a violation. Jobs are the ones `path-latency-runtime` identifies, so an activation that published none of the path's outputs is not counted and the window is a lower bound on misses, said once per path (`path-miss-partial`, log only). A path with no identified job is `path-latency-unverified` |
| `path-latency-unverified` | log only | `nodes.<n>.paths.<p>.max_latency` | no job could be attributed to the path: its outputs carry no `header.stamp`; 20 of its stamped outputs carried no stamp it took on the publishing thread (the node restamps, or the work crosses threads); or, for a timer path, 20 outputs went by with no recorded timer callback publishing them (run with `--record-events`), or each output a timer callback published was published by callbacks of more than one timer. Once per path, never counted as a violation and never passed |
| `max-latency-runtime` | error | `paths.<p>.max_latency` (event chain) | the same `header.stamp` reaches the path's output topic later than the budget allows after its publish on the input topic; on a `route: earliest` chain (ros-contract v0.3.54) only the first output carrying the stamp is judged, a later one having come by a slower route. With `miss` stated on the chain, a late output (or one missing past its deadline) is a counted miss, logged once at info, and only `miss-window-runtime` / `miss-consecutive-runtime` are violations |
| `latency-unverified` | log only | `event_chains.<c>.max_latency`, `max_jitter` | 20 outputs of the chain carried no input's `header.stamp` (a node restamps, or the chain crosses a timer), so its latency cannot be observed; the bounds are unverified, never counted as a violation |
| `loop-latency-runtime` | error | `event_chains.<c>.max_latency` on a feedback loop (one topic at both ends) | at the end of the run, the longest time the topic's data took to come back to it around the loop exceeded the budget, measured on stamps the nodes carried. Where the loop crosses a sampled hop the time is attributed by estimate, so it is logged as `latency-unverified` instead and is never a violation |
| `deadline-runtime` | warning | `qos.deadline` (applied to the node as a `qos_overrides.*` parameter — phase 74) | DDS reports a missed deadline on either side |
| `liveliness-runtime` | error / warning | `qos.liveliness`, `qos.lease_duration` | error: DDS `LIVELINESS_LOST` on a publisher. warning: `LIVELINESS_CHANGED` on a subscription — the topic's publisher set changed shape |
| `hazard-detected` | error | `hazards.<h>.monitors`, `hazards.<h>.on`; threshold from the reacting subscriber's `qos.deadline`, `qos.lease_duration` or, under a `diagnostics` or `application` mechanism, `sub.<e>.max_outage` (ros-contract's omission detection time) | a guard topic goes silent past the threshold — or DDS reports it lost liveliness or missed its deadline first. Absent a declared detector, silence is not judged: `detection-unverified` is logged once per guard, never counted as a violation (no constant stands in for the missing detector). Silence produces no event, so it is judged on the consumer's 10 ms tick. With `repetition`, `resequencing` or `insertion` in `on:`, also a message whose stamp repeats or goes back from the same publisher, or a publisher the contract does not name |
| `hazard-reaction` | warning / error | `hazards.<h>.ftti`, `paths.<p>.safe_state.settle` | the first publish on the reaction path's output topic that carries no provenance from the dead guard. Warning when `reaction + settle` fits the FTTI (with the slack named), **error** when it exceeds it. The message also reports when the observer itself noticed, which is usually later than the node's own watchdog |
| `reaction-within-runtime` | error | `nodes.<n>.sub.<e>.fault_reaction.within` | the reaction came later than `within` after the violation (the guard's last publish plus the subscriber's `max_outage`, lease or deadline), or no reaction came in that time. The `within` is that of the subscriber that detected the fault: the one whose `max_outage`, lease or deadline ran out first on the silent guard (on a tie, the tightest of them) |
| `hazard-recovered` | warning | — | the guard resumes publishing, with how long it was out |
| `mode-availability` | warning / error | `modes.<m>.requires` / `fallback`, `functions.<f>` (`m`, `when`) | a mode becomes unavailable because a function it requires has a silent guard, has fewer than `m` live members, or its `when:` predicate holds on the latest value. Warning naming the degradation level it falls to, **error** when no degradation level of the fallback sequence is available either. Reported once per transition, not once per event |
| `safe-state-violated` | error | `modes.<m>.commands`; the bound from the checker's reaction time for that level | a message on a commanded topic breaks a predicate after the active level's bound, until the mode above it is available again. Once per entry of the level |
| `final-element-silent` | error / warning | `modes.<m>.commands`, `topics.<t>.external.on_silence` | error: a commanded topic goes silent (ten median gaps, at least 50 ms) while its level is active, and its consumer states nothing it does on silence. warning: silent past the external consumer's `on_silence.after`, so the consumer is in its own safe state rather than the commanded one |
| `safe-state-unjudged` | warning | `modes.<m>.commands` | an active level commands a topic no hazard's reaction route reaches, so there is no bound to judge from |
| `arbiter-bypass` | error | `modes.<m>.commands`, `topics.<t>.pub` | a publisher is created on a commanded topic by a node other than its one declared publisher |

**Is the discovery allowance long enough?** With interception and `stats` on,
each run writes `interception/discovery.json`, an upper bound per volatile
subscription on how long it took to match its publisher. It is counted from
when both ends existed, and it ends at the publish of the first sample the
subscription took (a volatile sample can only be delivered once matched); without a
stamp, it ends at the first take less the topic's observed publish period, and with neither it is
unverified. Humble reports no match event, so this is never the discovery
time itself, and a publisher that is slow to send makes it loose. A
`transient_local` subscription is left out, since it receives samples
published before it matched. Only a lower bound shows the allowance is
short: a reliable subscription that missed a sample its publisher sent after
both ends existed, and took a later one, matched after that sample, provided
its history could hold every sample from the missed one to the taken one
(`keep_all`, or a `keep_last` depth above their number). Otherwise a
subscription that first spins late may simply have found it overwritten. The
Health page reports `discovery_slow` when a lower bound exceeds the platform
file's `discovery: { allowance }`, and `discovery_unverified` (info) when
only the upper bound does. `check --against play_log/<run>` reports
`discovery-allowance-short` and `discovery-allowance-unverified` the same
way (`discovery-allowance-unstated` when no allowance is stated).

Three things about the table worth knowing before you read output against it.

**Not every FQN is a topic.** For the `hazard-*` and `mode-availability`
rows, the `fqn` field carries the hazard or mode key.

**Some rules repeat and some do not.** The measurement rules are deduplicated
by `(rule_id, fqn)` — a talker that is slow stays one line however long the
run. The DDS-sourced rules and the hazard/mode rules are not, because each
emission represents new occurrences the middleware counted or a new
transition in the system.

**Lifecycle nodes are gated.** `rate-hierarchy-runtime` and `outage-runtime`
skip an endpoint whose node declares `lifecycle: true` unless a transition
event has been observed putting it in `Active`. Ordinary nodes are always
enforceable.

**Each endpoint is judged by its own declaration.** A publish is judged by
its publisher's `min_rate`, and a take by its subscription's `max_outage`,
`max_latency`, `min_rate` and `arrival_curve`, and a request a server takes by that
server's `min_interarrival`. The endpoint is matched to the node that
created it. A publisher or subscription the contract does not declare is
judged by nothing. If the interceptor could not name an endpoint's node, the
endpoint is judged by the weakest bound any endpoint on that topic declares.
That way no endpoint is held to another's promise.

## `runtime_violations.jsonl`

`play_log/<ts>/runtime_violations.jsonl`, one JSON object per line, flushed on
write so a killed run still leaves a readable file. Written in `warn` and
`strict` only; created lazily, so **no file means no violation** rather than
nothing having run. Five fields:

| field | type | meaning |
|---|---|---|
| `rule_id` | string | one of the thirteen above |
| `severity` | `"warning"` \| `"error"` | `error` is what `strict` ends a run on |
| `fqn` | string | the topic FQN, or the hazard/mode key for the `hazard-*` and `mode-availability` rules |
| `message` | string | the rendered violation, with the measured value and the declared one |
| `timestamp_ns` | integer | `CLOCK_MONOTONIC` ns, taken from the interception event where one exists — the same clock as `interception/events.jsonl`, so the two join |

The engine also writes `play_log/<ts>/discovered_topic_types.tsv` on
shutdown — every `(topic, message type)` pair seen at runtime, whether or not
a contract mentioned it. It is the fastest way to backfill `type:` fields
while writing a first contract for an existing system.

## Limits

**`--enforce-rules` is REFUSED on `run`, and interception is not.** The two
were both inert until 2026-09-25 and were then settled differently, because
they fail for different reasons (issues #0045 and #0053).

`play_launch run --enforce-rules strict` now exits non-zero before anything is
spawned, naming the verb and the mode. It is refused rather than wired because
a contract cannot be looked up for it: both `ContractChannel` variants are
keyed by launch file — `<overlay>/<pkg>/launch/<stem>.contract.yaml` and
`<launch-file-dir>/<stem>.contract.yaml` — and `run` names a package and an
executable, so there is no key. Wiring an engine with an empty contract view
would report every topic as a graph deviation and nothing else: a gate with no
contract behind it. Use `launch` or `up` with a one-node launch file.

Interception has no such obstacle — it hooks rcl in whatever process is
spawned, and what it writes is keyed by node and topic rather than by scope —
so `play_launch run --interception on --record-events <pkg> <exec>` records a full bundle:
`events.jsonl`, `endpoints.tsv`, `node_identity.tsv` and the summaries. That
bundle is readable by `play_launch measure` and by
`play_launch contract capture`, which is the point: `run` is the verb for
iterating on one node, and it was the one that could not be measured.

Note the default differs from `launch`/`up` on purpose. There, an unset
`interception.enabled` means ON, because a non-`off` enforce mode implies an
event source. On `run` no engine is ever built, so nothing can imply anything,
and unset still means off — otherwise every plain `play_launch run` would pay
for a ring buffer in the name of an engine that does not exist. Ask for it
explicitly.

**The engine sees only what crosses rcl in a process play_launch spawned.**
A node you started by hand in another terminal, a node inside a container
play_launch did not fork, anything that talks over a raw DDS API rather than
rcl, and any message that never reaches `rcl_publish`/`rcl_take` are all
invisible. This is why `graph-deviation-runtime` is a warning: absence of an
endpoint in the interception stream is not proof the endpoint does not exist.

**A latency rule needs a `header.stamp`, or a sample number.**
`max-latency-runtime` matches a take to its publish by the stamp; a chain
of a message type without a `std_msgs/Header` is counted but never timed.
Per take, the on-time test of `outage-runtime`, `transport-runtime`,
`late-take` and `lossless-runtime` match such a type by the middleware's
own sample identity instead, the writer's GID and publication sequence
number, which Fast DDS and Zenoh give a take and Cyclone DDS does not
(#329, #349).

**When a publisher is expected to send.** `max_outage` accrues only while
the current mode's contract has a path publishing the topic active (ros-contract
contract-semantics 4.3). The model does not yet say which mode's paths are
active, so play_launch treats every subscriber as expected from its
creation.

**A rate rule needs a window.** Nothing fires in the first half second of a
topic's life, by construction — a measured rate over two messages is not a
rate.

**Interception costs what it costs.** ~150 ns per message, plus
`events.jsonl` growing with traffic while recording is on.

## Adjacent: blocking instead of reporting

`--block-unauthorized-endpoints` is the other half of
`graph-deviation-runtime`: instead of reporting an endpoint on an undeclared
topic, the `.so`'s `rcl_publisher_init` / `rcl_subscription_init` hooks refuse
to create it (`RCL_RET_TOPIC_INVALID`). The allowlist is written to
`play_log/<ts>/expected_graph.txt` from the merged contracts and handed to
every child. It is off by default and should stay off unless you know the
nodes handle an init failure — many crash. If no contract declares any topic
the feature disables itself with a warning, since an empty allowlist would
refuse every endpoint in the system.

## See also

- `docs/design/fault-reaction-primitives.md` — where `hazards:`,
  `fault_reaction:` and `safe_state:` come from, and the FDTI/FRTI arithmetic
  the `hazard-*` rules check live
- `docs/design/operational-modes.md` — `functions:`, `modes:` and the
  fallback sequence `mode-availability` walks
- `docs/roadmap/phase-36-runtime_enforcement.md` — the rule engine's origin
- `docs/roadmap/phase-79-runtime-enforcement-is-a-gate.md` — why the
  precondition, the severity threshold and the teardown are as described here
- `docs/guide/rt-scheduling.md` — the other consumer of the same contracts
