# Phase 107 - the contract's layers, and the standard's words

**Status (2026-12-06): complete. Release R shipped 2026-12-05 (play_launch
0.43.0); R+1 and R+2 shipped together 2026-12-06 (rlm v0.3.36), as S3's
did.** Every stage is taken: each new spelling landed, each old one read
with a `deprecated-spelling` warning for one published release, and is now
a parse error naming its replacement; `migrate` rewrites it for good. Decisions: all of
N1-N6; stage B moves `min_interarrival` only (no period-jitter-distance
form yet); a mode transition's guard tests a capability only; the safety
layer is a layer column (E option 1). The findings come from a review of
the contract grammar at rlm v0.3.30 (238 live field-table rows).

**R+1 and R+2, shipped (2026-12-06).** rlm v0.3.36 refuses every phase
107 old spelling, including each realization key written in a contract;
an old rule id in `deviations:` is `error[deviation-renamed]` and the
bundled `vehicle.braking` is `error[bundled-extension-refused]`.
play_launch pins it: `timer-param` is deleted (it judged only the refused
`param:` binding), `contract_param_bind` reads its timers, and the
deliberately-old fixtures' tests expect the refusals. As with S3, the
rule-id renames sit at rlm's `Stage::Refused`; moving them to `Retired`
(no message, the entry simply stale) is a later step.

**Release R, shipped (2026-12-05).** rlm v0.3.31 (A, E), v0.3.32 (B,
N1-N6), v0.3.33 (D, N7-N9), v0.3.34 (C) and v0.3.35 (one input's
reservation, `realization.nodes.<n>.reservations.{sub,srv}.<e>: { budget,
period }`, the home A1's deprecated `budget`/`budget_period` lacked:
`overrides.<node>.budget` reserves the whole node and has no period) are
tagged. play_launch pins v0.3.35: the readers follow the new paths and rule ids, the platform file's
`realization:` is folded into each contract before any rule reads a
mechanism (`manifest_loader::fold_realization`, with
`realization-unstated`/`-overridden`/`-unusable`/`-unmatched`), the fixture
corpus is migrated, and fixtures ship `vehicle.braking.rlx` in `rlm/`.
Kept on old spellings on purpose: the fixtures that test a refused or
deprecated spelling (`contract_spelling_deprecated*`,
`contract_s3_spellings`, `contract_*_removed`, `system_tasks_deprecated`)
and `contract_param_bind`, whose `timer-param` rule judges only the
deprecated `param:`/`period_param:` binding. Follow-up:

- `deadline_policy` needs no new apply code: the fold writes it as the
  path's `miss.action` (creating the `miss:`), and a path with a `miss:`
  already turns on `SCHED_FLAG_DL_OVERRUN` under a reservation
  (`sched_loader`, phase 60). What each policy word should do beyond
  detection (`skip_next`, `abort`) on Linux is not decided.
- rlm's own `state-consistency` message still says `state: true`.
- The reference extensions still derive `hazard.detection`; play_launch
  asks for `hazard.fdti` and does not warn on the old target, since a user
  cannot edit a pinned reference file.
- nano-ros and the safety island: bump and migrate (their contracts use
  `on_violation`, `state: true`, `acknowledged`, `not_sharing`,
  `min_interarrival` and modes; the island's also `supervise.early` and
  `resume`, which move to its platform file by hand).

rlm releases, in order: A and E, then B with N1-N6 (contract keys only),
then D with N7 and N8, then C. play_launch and nano-ros follow the last.

## Who does what

The split is the one phase 104 used:

- **rlm** is the runtime-agnostic specification. It owns every key, model
  field, rule id, extension and profile below, and `migrate`.
- **play_launch** is the Linux realizer. It follows each rlm release with a
  migrated corpus, the readers that change (`ros-launch-resolve`, the
  runtime observer, the scheduling apply layer) and its guides.
- **nano-ros** is the RTOS realizer. It follows with a tag bump, a `migrate`
  pass over its contracts and the model readers that change. Its readers
  today, by file count: `arrival_curve` 14, `degradation_levels` 4,
  `modes` 55, `supervis*` 28, `hazard` 92, `budget_period` 2.

A stage is done when all three have shipped it. rlm goes first in every
stage; the realizers never read a key rlm has not specified.

## What the review found

The line between core and extension is drawn at domain physics, not at use
case. Vehicle braking, presses, pumps, rail and drones are extensions (seven
reference extensions, `docs/extension-reference.md`), which is right. But
three other kinds of vocabulary sit in the core grammar:

1. **Functional-safety vocabulary**, about 74 of 238 rows: hazards,
   capabilities, modes, `independence`, `safe_state`, `on_violation`,
   `supervise`, `external.on_silence`, `requirement`. It is shared across
   ISO 26262, IEC 61508 and ISO 3691-4, so it is not one application's. It
   is one use case's: a ROS user without a hazard analysis needs none of
   it. The extension system cannot host it, because extensions may not add
   rules (`docs/design/extension-system.md`), and this vocabulary is mostly
   rules.
2. **Realization**: which detector checks a fault, how a run-time monitor
   is tuned, what an executor does on a deadline miss, and a scheduling
   server's reservation. These belong to a realizer's platform file, where
   `supervision: { tick, switch }` already went in v0.3.22.
3. **One standard's defaults**: the ISO 26262 integrity scale and its ASIL
   map are compiled into the core (`types/src/integrity.rs`) and printed in
   the generated format reference, and `vehicle.braking` is compiled into
   the checker (`types/src/extension.rs`, `BUNDLED`).

What is primitive, and stays as it is: entities and wiring (nodes, topics,
services, actions, endpoints, parameters, `if`/`unless`, includes); a
path's facts (`trigger`, `sync`, `output`, `concurrency`, `state`,
`buffer`); bounds and their one `<budget>` map form; QoS; links;
provenance (`source`); `let` and `$(param|var|let)`; acknowledgements;
client and server call semantics; the fault-class set.

Two statements in the review were wrong and are corrected here. The
platform file's `budget` is a reservation's runtime, sized from a measured
execution time, so it does not mean something different from the
contract's `budget`; the contract's copy is still realization and still
unread (stage A1). And `min_interarrival` is not sugar for a token bucket:
a minimum separation `d` admits at most `ceil(t/d)` events in `t`, a bucket
of burst 1 and rate `1/d` admits `1 + t/d`, so the bucket is looser
(stage B).

## Stages

| Stage | What | rlm | play_launch | nano-ros |
|---|---|---|---|---|
| A | Deletions and moves, no new meaning | keys, profile, bundling | fixtures, `sched_loader` | tag bump |
| B | One demand vocabulary | `arrival_curve` forms | `derive` readers, `measure` | arrival-curve readers |
| C | Realization to the platform file | platform schema | observer, apply layer | `deadline_policy` |
| D | Modes as guarded transitions | mode grammar, model | `levels.rs` | mode readers |
| N | The standard's words | renames, `migrate` | guides, messages | tag bump, `migrate` |
| E | The safety layer | **decide** | guides | none |

A before B before C before D. N rides with whichever stage touches each
key, so no key is renamed twice. E is last and may be nothing.

### A. Deletions and moves

**A1. A contract states no reservation.** `sub.<e>.budget`,
`sub.<e>.budget_period`, `srv.<e>.budget` and `srv.<e>.budget_period` name
a server's (Q, P), which is a realization choice, and nothing reads them:
rlm's `derive` and `sched` read only the platform file's `budget`. Removed
rows naming the platform file's `overrides:`; `migrate` reports each one
and writes nothing, because the platform file is per target and the
contract cannot say which target. nano-ros's two `budget_period` readers
move to the platform side.

**A2. No integrity scale in the core.** Delete
`DEFAULT_INTEGRITY_LEVELS` and the ASIL table the format reference prints;
the `iso26262` profile keeps both. A missing `use:` is already
`error[deprecated-implicit-extension]` (since play_launch 0.20), so the
default reaches nothing. The criticality map a scale gives is the
profile's; `criticality: high|medium|low` stays, as the scheduler's
vocabulary.

**A3. No extension compiled into the checker.** `vehicle.braking` leaves
`BUNDLED` and ships as a package registered under `rlm_extensions` like the
other six. Its file is not edited: every `rlm.lock` pins its hash.
play_launch's fixtures find it through the ament index (a test package
or the fixture copy, as `mobile.protective_stop` is found today).

**A4. One way to read a timer from a parameter.** `trigger.timer.param`
and `trigger.timer.period_param` are two keys for one fact. The value
grammar already reads a parameter with a unit (`rate: $(param r) Hz`).
Add `period:` beside `rate:` on a timer (one of the two), both taking
`$(param …)`, and remove `param` and `period_param`; `migrate` rewrites
them.

A also regenerates `docs/key-inventory.md`, which is stale.

### B. One demand vocabulary

Demand is stated four ways: `min_rate`/`max_rate` (endpoint bounds),
`arrival_curve: { rate, burst }` (a token bucket), `min_interarrival`
(sporadic), and `aperiodic` (unknown). The first is a requirement on an
endpoint and stays. The other three are one concept, an arrival curve,
with two standard forms:

- the token bucket of network calculus, `{ rate, burst }` (Cruz; Le Boudec
  and Thiran);
- the period-jitter-distance event model of compositional performance
  analysis, `{ period, jitter, min_interarrival }` (Richter, SymTA/S), of
  which a sporadic source is the case with only `min_interarrival`.

`min_interarrival` moves under `arrival_curve:`; `aperiodic` stays as the
statement that no curve is known. This is the input the curve-based
analysis in `docs/research/contract-to-linux-foundation.md` needs, and the
one nano-ros already reads (`arrival_curve`, model schema 4). Model
schema 7, read backward-compatibly.

**Decide:** whether the PJD form is wanted now, or only the move of
`min_interarrival`.

### C. Realization to the platform file

The contract says what must hold and by when; the platform file says which
mechanism checks it and how the realizer reacts. Moves:

- `on_violation.mechanism` and `supervise.mechanism`. Their values
  (`qos`, `diagnostics`, `application`, `executor`) are a realizer's. The
  static check needs the mechanism to derive a detection time, so it reads
  the platform file, which `check` already resolves before loading
  contracts (v0.3.22).
- `supervise.early` and `supervise.resume`: the run-time monitor's tuning.
  `supervise.observes` stays in the contract: what "the safe state is
  reached" means is a predicate on data, not a mechanism.
- `miss.action`: what the executor does on a miss. nano-ros already has
  the home (`ResolvedTask.deadline_policy`); play_launch's is
  `deadline_policy` too, which turns on the `SCHED_FLAG_DL_OVERRUN` already
  wired (phase 60).

Each moved key is a removed contract row naming the platform-file key, and
`migrate` moves it when the contract's directory has exactly one platform
file, else reports it. play_launch's runtime observer reads the moved
values from the model, which carries the platform file's supervision
already.

### D. Modes as guarded transitions

A mode has eleven keys, four of them special-case transitions added one
Autoware case at a time (`exit`, `advance` and `requires_lost` in v0.3.18
alone):

| Today | Is |
|---|---|
| `fallback: [a, b]` | the transitions taken on loss, in order |
| `exit: { holds: c, to: m }` | a transition to `m` guarded by `c` holding |
| `advance: { holds: c }` | a transition to the next level guarded by `c` holding, before the dwell ends |
| `requires_lost: [c]` | an availability condition: `c` lost |
| `min_dwell` (and its range form) | the least (and most) time before a transition |

Statecharts and hybrid automata name the primitive: a **transition** with a
**guard** (Harel; Alur and Henzinger). The word "guard" left hazards in
phase 98 precisely because it means this.

```yaml
modes:
  lane_hold:
    requires: [steering, { lost: main_computer }]   # was requires_lost
    dwell: { min: 4s, param: takeover_time }        # was min_dwell
    transitions:
      - { to: manual, guard: { holds: driver_ready } }       # was exit
      - { to: stopped, guard: { holds: stop_request } }      # was advance
    fallback: [stopped]
```

`fallback:` stays: it is the default transition list and the key every
rule reads. A guard holds or loses a capability; nothing else for now.
`modes.<m>.within` is reviewed in this stage. Rules keep their meaning and
take the new paths (`mode-exit-unwired`, `mode-advance-unwired` become one
`transition-unwired`). Model schema change; play_launch's
`runtime_enforcement/levels.rs` and nano-ros's mode readers move together.

**Decide:** whether a guard may be a field predicate (`when:`) as well as
a capability.

### N. The standard's words

The rule is rlm `docs/design/standard-names.md` §1: a concept a standard
names takes the standard's word; a word of our own stays only where none
exists. Its §5 and §6 (release R, R+1, R+2) apply; phase 104 shipped R+1
and R+2 in one release by decision, and the same choice is open here.

Proposed renames, each with its source:

| # | Today | Proposed | Source |
|---|---|---|---|
| N1 | `drop: { max_count, max_consecutive }` and `miss: { tolerate, consecutive }` | one weakly-hard shape for both: `{ max, in, max_consecutive }` | Bernat, Burns and Llamosí 2001: at most m misses in any K, at most n consecutive |
| N2 | `hazards.<h>.detection` (and the extension target `hazard.detection`) | `fdti` | ISO 26262-1:2018, fault detection time interval, beside `ftti` |
| N3 | `acknowledged:` | `deviations:` | MISRA Compliance:2020, deviation record |
| N4 | `independence.not_sharing` | `coupling_factors` | ISO 26262-9, dependent failure analysis |
| N5 | `on_violation:` | `fault_reaction:` | ISO 26262-1, fault reaction (time interval) |
| N6 | `state: true` on an input | `sampled: true` | cause-effect chain analysis (register communication); play_launch's chains already say sampled (phase 98 M6) |
| N7 | `min_dwell` | `dwell: { min, max }` | switched systems, dwell time (with D) |
| N8 | `exit`, `advance`, `requires_lost` | `transitions`, `guard`, `{ lost: }` | statecharts (with D) |
| N9 | "budget" for a time limit in prose (the `<budget>` map form, `event_chains`' text) | "bound" | `standard-names.md` M3 moved the rule ids; the prose kept the word |

Kept, because they are standard already or nothing standard fits: `ftti`,
`integrity`, `criticality`, hazard, safe state, `settle`, mode,
`fallback`, `capabilities`, `capabilities.<c>.m` (IEC 61508 MooN; writing
N would be a second copy of the member count), `supervise`, `max_latency`,
`max_age`, `min_interarrival`, `arrival_curve`, `jitter`, `deadline`,
`event_chains`, the platform file's `budget` (a CBS budget), `sync.policy`
(message_filters), `lifecycle`, `deadline_by` (no standard word; it is an
extension check).

**Decide:** which of N1-N6 to take. N1 and N2 have the clearest standard
word; N3 and N5 trade a known key for a standard one with real migration
cost; N6 is a rename of a key every contract with a feedback loop uses.

### E. The safety layer

**Decide** between:

1. **A layer column in the field table** (recommended). Each row says
   `core` or `safety`; the format reference prints the two apart, `check`
   says which layer a finding belongs to, and a contract without a hazard
   reads a grammar of about 160 rows. No contract changes.
2. **A `safety:` section** holding `hazards`, `capabilities`, `modes` and
   `independence`. Clearer on the page, but `on_violation`, `safe_state`
   and `supervise` sit on endpoints and paths and cannot move into it, so
   the layer is still spread across the file; every safety contract
   migrates.
3. **Nothing.** The vocabulary is cross-domain and its rules are
   specification; leave it in the core grammar.

An extension cannot be the answer: it may not add rules.

## Not in this phase

- Extension hooks outside the safety layer. An extension may declare keys
  in core contexts and check them, but may derive only `settle.duration`,
  `hazard.detection` and `hazard.ftti`. A domain whose quantities are not
  safety times (perception quality, localization accuracy) can check and
  cannot derive. Raise it when such an extension exists.
- The real-time-calculus analysis of
  `docs/research/contract-to-linux-foundation.md`. Stage B gives it its
  input; the analysis is its own phase.
- Identifiers such as `Δt` in extension files (an open item of the
  extension system).

## Gates

Per stage, before the next starts:

- rlm: every removed key has a `removed` row with its own message and a
  negative test; `migrate` rewrites or reports every case; the format
  reference and key inventory are regenerated.
- play_launch: `just check` and `just test-all` on the migrated corpus,
  with zero `deprecated-spelling` warnings; `check-terms` lists the
  retired words once a rename reaches R+2; the guides
  (`safety-function.md`, `fault-tolerance.md`, `rt-scheduling.md`) say the
  new words.
- nano-ros: its pull request bumps the rlm tag and passes its own gates;
  the rlm release that changes a model field is not published to PyPI in a
  play_launch release before that pull request is merged.
