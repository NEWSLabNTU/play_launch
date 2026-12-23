# Host facts in the platform file (draft for rlm)

**Status:** draft by play_launch (play 142), 2026-12-23, revised the same day
with nros 241's two rounds of comments, nros 118's mapping of nano-ros's board
facts, nros 241's review of d62c45b9 (answers to section 9, fixes a to e),
and nros 118's review of the same commit (five fixes, section 8 for
nano-ros), which nros 241 agreed to. To be signed by play_launch and nano-ros (nros 118) and reviewed
by rlm's owner (nros 241) before the grammar code lands (RFC-0151 D12).
Co-signed for nano-ros by nros 118 at 9e64c842. Its
home once agreed is rlm `docs/design/host-facts.md`, and this copy then goes.
Target tag: the one after the 2027-01-05 nros13 cut, if agreed by about
2027-01-08.

## 1. Why

A response-time bound rests on facts about the platform as well as the
contract: the kernel can hold a CPU, interrupts and middleware threads take
time, switching costs something, a partition has so many cores.

- play_launch reads these from files given to `check --host`: the
  `host_model.json` a run writes, plus a hand-written `terms:` file. So the
  plan says nothing about the host it was analysed for, `up` cannot refuse a
  different one, and the certificate (rlm #30) cannot cite these premises.
- nano-ros states facts of the same kind about a board, mixing stated and
  measured rows in one profile.

This note adds two optional sections to the platform file, keyed by the
**target**: `host` on play_launch's Linux target, the board's name on
nano-ros.

- `requires.<target>`: **premises** the platform must meet. They are checked
  and cited, never charged.
- `measured.<target>`: **terms** the analysis charges, each in one of four
  classes (section 3).

Both sections are optional, so this is a non-breaking grammar bump.

## 2. `requires.<target>`

The vocabulary is closed and owned by rlm: every key has a stable id that the
certificate cites, a type and a unit, and an unknown key is refused. There are
common keys, which both realizers state, and keys only one target has.

### 2.1 Common keys

**Durations.** Every duration key, here and in section 3, takes one type. A
number with a unit (`80us`, `1ms`, `2s`) is accepted, and so is a bare
integer, read in the unit the key's name states (`tick_us: 1000` is `1ms`).
Either way it is one value, so nano-ros's integer `<name>_us` keys convert
without a second spelling.

| id | key | type | meaning |
|---|---|---|---|
| R.cores | `cores` | integer, or `host` | cores the image may use; `host` means all the probe finds |
| R.rt_cores | `rt_cores` | list of core ids | cores the real-time work runs on, kept for it (Linux: isolated, or a cpuset partition). A list, so the probe checks the exact cores; `cores` is the count |
| R.priority_levels | `priority_levels` | integer | distinct priorities the scheduler offers the plan |
| R.tick_us | `tick_us` | duration, or `none` | the scheduler tick. A premise because it widens every timer's release jitter. `none` states a tickless target; absent means unstated, as everywhere |
| R.preemptive | `preemptive` | bool | a more urgent task preempts at once, up to the blocking terms of 3.1 |

### 2.2 Executor and kernel capabilities

These are premises about what the platform does. They decide which analysis
applies, and they charge nothing.

| id | key | type | meaning |
|---|---|---|---|
| R.cap.budgets | `capabilities.budgets` | bool | a task's CPU time can be capped (Linux: `SCHED_DEADLINE`; nano-ros: executor budgets) |
| R.cap.sporadic_server | `capabilities.sporadic_server` | bool | budgets replenish as a sporadic server |
| R.cap.arrival_waits_pass | `capabilities.arrival_waits_pass` | bool | an arrival waits for the executor's next pass, rather than being taken at once |

### 2.3 Linux (`requires.host.linux`)

| id | key | type | meaning |
|---|---|---|---|
| R.linux.kernel | `linux.kernel` | version range | e.g. `">= 6.12"` |
| R.linux.preempt_rt | `linux.preempt_rt` | bool | `/sys/kernel/realtime` reads 1 |
| R.linux.governor | `linux.governor` | enum | `performance` on `rt_cores` |
| R.linux.memlock | `linux.memlock` | `unlimited` or bytes | the hard RLIMIT_MEMLOCK real-time nodes start under |
| R.linux.swap | `linux.swap` | `off`, `on` | |
| R.linux.interrupts_off_rt_cores | `linux.interrupts_off_rt_cores` | bool | no device interrupt may run on `rt_cores` |
| R.linux.rt_throttle | `linux.rt_throttle` | `off` or `{ runtime, period }` | `sched_rt_runtime_us` / `sched_rt_period_us` before 6.12; the fair server's settings after |

nano-ros's own target-only keys, if any, are nros 118's to add (section 8).

## 3. `measured.<target>`: four classes

What the analysis does with a term decides its shape. A scalar where an
arrival model is needed would be unsound.

### 3.1 Blocking, and release latency

Two different things, charged differently:

| id | key | charged as |
|---|---|---|
| M.kernel_release_latency | `kernel_release_latency` | **release jitter**: a job's release is late by up to this, which delays the job and widens the interference window of every task above it. `rtla timerlat` (wake-up latency) measures this |
| M.kernel_blocking | `kernel_blocking` | **blocking**, once per job: the longest non-preemptible section that keeps a released job from running. Not what timerlat measures; absent means missing. On an RTOS, the kernel's critical sections |
| M.interrupts_off_max | `interrupts_off_max` | **blocking**, once per job: the longest time interrupts are masked. A charged term with provenance, not a premise |
| M.middleware_locks | `middleware_locks` | **blocking**, once per job, **only under a protocol that bounds it** (a ceiling or stack resource protocol). The protocol is a backend fact (section 5), and the check reads it. With no protocol stated, or one that does not bound it (a plain mutex has no bound), the term is unverified, not blocking |

Charging timerlat's maximum as blocking alone undercounts: it misses the
higher tasks' interference windows. play_launch does this today with its
`--host` term `kernel_blocking`, and it changes to release latency (section 8).

### 3.2 Interfering work

Each is a task in the analysis, with a cost, an arrival model and the level it
runs at. Every one of these numbers is a fact with its own provenance
(section 4): a cost, a period, a minimum interarrival time, a jitter.

- **Interrupt sources** are rows: `{ name, handler, min_interarrival }`.
  `handler` and `min_interarrival` each carry provenance. Each row is a
  sporadic task above every level. A row refuses unknown fields; `burst` may
  be added later. `name` is opaque per target (an IRQ name on Linux, a vector
  or a free name on a board). It must be unique within the target and stable,
  because the certificate cites a row by name.
- `middleware_threads` and `parameter_services` take one of two forms:
  - **sporadic**, `{ cost, min_interarrival, jitter, above }`, when the
    arrival is known. An absent `jitter` is missing, not 0.
  - **rate-limited**, `{ cost, window, above }`: at most `cost` of CPU time
    in any window of length `window`. Here the arrival model is a
    consequence of the definition, not a default: such work fits the task
    `(cost, period = window, jitter = window - cost)`, which allows the cost
    at the end of one window and again at the start of the next. The
    certificate names the form, and the derived jitter is never an
    assumption.

`above` is `all`, a level, or `own`. A level is the level the work runs at:
it is charged like any task there, delaying that level and every less urgent
one. `own` is play_launch's shorthand for the level of the thread it delays.
A node's parameter services run at the level its executor dispatches them at:
`own` on Linux, where a node has one thread; `above: <level>` on nano-ros,
where (with groups spanning tasks, nano-ros #7061) a node's callbacks can sit
at several levels while its services sit at one.

### 3.3 Overheads

Charged per mechanism, per release or per switch, as nano-ros already splits
them. Each is one duration with its own provenance (section 4).

| id | key | charged |
|---|---|---|
| M.ovh.release | `overheads.release` | per release |
| M.ovh.scheduling | `overheads.scheduling` | per scheduling decision |
| M.ovh.context_switch | `overheads.context_switch` | per switch |
| M.ovh.tick_handler | `overheads.tick_handler` | per tick |
| M.ovh.interrupt | `overheads.interrupt` | per interrupt: its entry and exit (nano-ros's `interrupt_us`) |
| M.ovh.ipi | `overheads.ipi` | per cross-core wake-up. Not charged on nano-ros yet: an IPI is a named gap on a multi-core image there |
| M.ovh.crpd | `overheads.crpd` | per preemption (cache-related) |
| M.ovh.monitor_check | `overheads.monitor_check` | per run-time check |
| M.ovh.pass_chores | `overheads.pass_chores` | per executor pass |
| M.ovh.idle_poll | `overheads.idle_poll` | per idle poll |

An overhead may be declared as covered by another term,
`included_in: kernel_release_latency` say, only where the measuring method
provably includes it. `run` says why. Any other overhead left unstated is
missing; the certificate never assumes inclusion. play_launch measures none
of these separately today, so on Linux each is either `included_in` with a
reason, or missing.

### 3.4 Supply

What a level is given, rather than what takes from it.

| id | key | shape |
|---|---|---|
| M.reservation_partition | `reservation_partition` | `{ cores }`: the cores of the root domain that `SCHED_DEADLINE` threads share (Linux) |
| M.supply | `supply.<level>` | `{ budget, period }`: a server a level runs under |

Today play_launch charges Linux's throttle and fair server as interfering work
above every level, which is sound without a supply curve. A `supply.<level>`
is recorded, and until the Lean model has general supply (shared timing note
section 6, M4/M5) a level with one gets no answer. The partition's `cores` is a
plain resource fact, and play_launch's global EDF test (#0129) reads it now.

## 4. Provenance, per term

One form for every `measured:` entry: links, timers and paths as well as these
sections. It extends rlm's `Observed` without breaking it. Its existing keys
stay valid, and it gains two optional fields:

```yaml
<term>: { max, min?, source, n?, run, conditions?, configured? }
```

- **The bound field follows the safe direction.** A cost (a duration that
  delays: a handler, a latency, a hold time) states `max`, required; `min` is
  optional, for a rule that reads a floor. A spacing (`min_interarrival`,
  `window`, `period`) states `min`, required, because the safe bound is the
  smallest gap; `max` is optional and informational. The checker refuses a
  spacing with only `max` and a cost with only `min`. A stated bound uses the
  same fields; existing files already say `max` for costs.
- `source` is `measured` or `stated` (a datasheet, a vendor, an analysed
  bound; its reference goes in `run`).
- A measured term has `n` and `run`. `configured` keeps its meaning (rlm K32).
- `conditions` records where it was measured: `runner`, `commit`, `build`,
  `load`, `kernel`, `cpu`, `clock_hz`. Conditions are premises (section 6).
- Provenance is per term, never per file, since one profile mixes stated and
  measured rows.
- Unstated never means 0, at any key. The check reports the term unverified
  (C2/C3, rlm #92/#98), and each verdict that needs it has no bound and names
  the id.

## 5. What does not belong here

- **Self-suspension**: a property of a callback or of runtime code.
- **Pass facts**: probed from the binary.
- **Per-callback execution time**: keyed by callback. It may later sit under
  `measured.<target>.callbacks`, but not now.
- **Clock offset between devices**: a network fact.
- **RMW lock protocols**: a backend fact. Their hold times per platform are
  measured terms (3.1).

## 6. Check semantics

- **Each realizer lists the ids it charges.** Only an absent term from that
  list leaves a verdict without a bound. A term the realizer does not model
  yet is listed as "not modelled by this realizer" in the certificate, as
  nano-ros's named gaps already are (`core-interference`, IPI). So adopting a
  new common key never unbinds an existing image.

- A `requires.<target>` premise the realizer's probe contradicts refuses:
  play_launch at `launch` / `up` before the first spawn, nano-ros at image
  build where the build can tell. It is never a warning.
- A premise nobody probes is listed in the certificate as a premise, with its
  id. It is never trusted silently.
- An absent `measured.<target>` term leaves each verdict that needs it
  without a bound, naming the id (play_launch prints `NOT BOUNDED`, as now).
- A probe reading that differs from a measured term does not override it.
  The run records both, and Health reports the difference.
- A term's `conditions` are premises. If the probe at `launch` / `up`
  contradicts them (another kernel, another CPU, another clock), that term is
  unverified for the run, and Health reports why. A verdict resting on it has
  no bound in that run.

## 7. Example (Linux)

```yaml
target: posix
requires:
  host:
    cores: host
    rt_cores: [2, 3]
    priority_levels: 99
    tick_us: none
    preemptive: true
    capabilities: { budgets: true, sporadic_server: false, arrival_waits_pass: false }
    linux:
      kernel: ">= 6.12"
      preempt_rt: true
      governor: performance
      memlock: unlimited
      swap: off
      interrupts_off_rt_cores: true
measured:
  host:
    kernel_release_latency:
      { max: 80us, source: measured, n: 86400000, run: "rtla timerlat 24h",
        conditions: { kernel: 6.12.8-rt, cpu: "Neoverse-N1", load: "stress-ng --cpu 8" } }
    # kernel_blocking unstated: missing, and every verdict says so.
    middleware_locks: { max: 30us, source: measured, n: 1000000, run: "lock probe" }
    interrupts:
      - name: nvme0q1
        handler: { max: 60us, source: measured, n: 50000, run: "osnoise" }
        min_interarrival: { min: 1ms, source: stated, run: "driver coalescing setting" }
    middleware_threads:
      cost: { max: 200us, source: measured, n: 100000, run: "callbacks.json" }
      window: { min: 10ms, source: stated, run: "measurement window" }
      above: all
    parameter_services:
      cost: { max: 100us, source: stated, run: "Neoverse-N1 bench" }
      window: { min: 100ms, source: stated, run: "one request per 100 ms, by the operator" }
      above: own
    overheads:
      context_switch: { included_in: kernel_release_latency, run: "timerlat wakes a thread, so a switch is in each sample" }
    reservation_partition: { cores: 2 }
```

(`middleware_locks` here is unverified unless the backend states a bounding
protocol: section 3.1.)

## 8. What each realizer does with it

**play_launch:**

- `launch` / `up` compare the probe (`host_model.json`) with
  `requires.host` before the first spawn.
- `check` reads `measured.host` instead of `--host`. `--host` stays, as an
  override while a target is being measured.
- The ledger's P20 ("checked before it runs") and the rest of W1 move.
- Terms it reads today, as they map:

  | today (`--host` terms file) | here |
  |---|---|
  | `kernel_blocking` (charged once, as blocking) | `kernel_release_latency`, charged as release jitter (fix a: the current charge undercounts) |
  | `middleware_locks` | `middleware_locks`, unverified without a bounding protocol (fix b) |
  | `interrupts` | `interrupts` rows |
  | `middleware_threads` | `middleware_threads` |
  | `parameter_services` | `parameter_services` |
  | `reservation_partition` | `reservation_partition` |

**nano-ros** (written by nros 118):

- `requires.<board>` comes from the board descriptor:
  - `cores` ← `[board.sched] cores`: a count, or `host` on the host board
    `linux`, where no bound is a guarantee.
  - `priority_levels` ← the kernel's priority count the board states
    (`[board.sched]`). A plan is refused against it.
  - `tick_us` ← the selected timing profile's `tick_us`.
  - `preemptive: true` on every supported RTOS kernel. Within one executor
    level, callbacks never preempt each other, but that is an executor fact,
    charged as blocking, not a platform premise.
  - `rt_cores`: not stated. An RTOS image uses every core it is placed on.
- Capabilities, from the kernel's `SchedCaps`:
  - `budgets` ← executor budgets (`kernel_budget`).
  - `arrival_waits_pass` ← the realized level's `arrival_waits_a_pass`.
  - `sporadic_server` ← the board's kernel capability.
- `measured.<board>` comes from the selected `[timing.profiles.<name>]`. It
  carries `source`, `run` and `conditions` per profile today; they move per
  term on adoption.
  - overheads: `release_us`, `scheduling_us`, `context_switch_us`,
    `tick_handler_us`, `interrupt_us`, `ipi_us`, `crpd_us`,
    `monitor_check_us`, `pass_chores_us`, `idle_poll_us` → `overheads.*`.
  - interrupt rows: `interrupts = [{name, handler_us, min_interarrival_us}]`
    → `interrupts`.
  - `middleware_threads` ← the backend's task costs the board states
    (nano-ros #7160), with `above` at the transport band's priority.
  - `middleware_locks` ← the RMW locks' hold times on the board. The protocol
    stays in `nros-rmw.toml`.
- Target-only keys with no common home: `drive_io_cost_us` (a CAN or drive
  transport's per-frame cost) and `conditions.clock_hz`.
- `supply.<level>`: none. An executor budget caps one callback, not a level,
  so nano-ros leaves `supply` unstated.
- Most boards charge no `interrupts_off_max` and no `middleware_locks` hold
  time today. They are listed as not modelled, so they unbind nothing.
- `kernel_release_latency`: not modelled by nano-ros for now. `release_us` is
  a per-job cost (`overheads.release`), and the release jitter nano-ros
  charges is the tick's widening of a timer's release.

## 9. Settled questions (nros 241, review of d62c45b9)

1. One provenance form for every `measured:` entry, extending `Observed`
   with optional `source` and `conditions`, keeping `max`/`min` (section 4).
2. `rt_cores` is a list (2.1).
3. `above` takes a level, the one the work runs at; `own` is play_launch's
   shorthand for the level of the thread it delays (3.2). No separate `at:`.
4. An overhead is inside another term only with `included_in`, justified in
   `run`; anything else is missing (3.3).

A spacing states `min` and a cost `max` (section 4; nros 241, review of
9e64c842).

nros 118's five fixes are in: `interrupts_off_max` is a charged blocking term
(3.1); `overheads.interrupt` covers entry and exit; `ipi` is marked not
charged on nano-ros yet; a realizer lists the ids it charges (6); and one
duration type takes a bare integer in the key's unit or a suffixed value
(2.1).

Ids are permanent once tagged: R.* and M.* above are the proposed ids, to be
checked by both realizers before the tag.
