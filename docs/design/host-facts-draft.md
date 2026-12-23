# Host facts in the platform file (draft for rlm)

**Status:** draft by play_launch (play 142), 2026-12-23, revised the same day
with nros 241's two rounds of comments and nros 118's mapping of nano-ros's
board facts. To be signed by play_launch and nano-ros (nros 118) and reviewed
by rlm's owner (nros 241) before the grammar code lands (RFC-0151 D12). Its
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

| id | key | type | meaning |
|---|---|---|---|
| R.cores | `cores` | integer, or `host` | cores the image may use; `host` means all the probe finds |
| R.rt_cores | `rt_cores` | list of core ids | cores the real-time work runs on, kept for it (Linux: isolated, or a cpuset partition) |
| R.priority_levels | `priority_levels` | integer | distinct priorities the scheduler offers the plan |
| R.tick_us | `tick_us` | duration | the scheduler tick. A premise because it widens every timer's release jitter; absent on a tickless target |
| R.preemptive | `preemptive` | bool | a more urgent task preempts at once, up to the blocking terms of 3.1 |
| R.interrupts_off_max | `interrupts_off_max` | duration | the longest time interrupts are masked |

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

### 3.1 Blocking

One longest duration, charged once per job. This is the model's blocking term.

| id | key |
|---|---|
| M.kernel_blocking | `kernel_blocking` |
| M.middleware_locks | `middleware_locks`: hold times of the RMW's locks on this platform. The protocol a lock follows is a backend fact, not a platform one (section 5) |

### 3.2 Interfering work

Each is a task in the analysis, with a cost, an arrival model and the level it
runs at.

- **Interrupt sources** are rows: `{ name, handler, min_interarrival }`. Each
  row is a sporadic task above every level. A row refuses unknown fields;
  `burst` may be added later. `name` is opaque per target (IRQ name on Linux,
  vector on a board).
- `middleware_threads` is `{ cost, period | min_interarrival, jitter?, above }`.
- `parameter_services` has the same shape, with `above: own`: it runs on the
  thread it delays.

`above` is `all`, a priority (it delays that level and those below), or `own`.
When `jitter` is absent, the cost can fall at the end of one period and the
start of the next, i.e. `period - cost`. That is how play_launch charges these
terms today, and what its simulator checks.

### 3.3 Overheads

Charged per mechanism, per release or per switch, as nano-ros already splits
them. Each is one duration with its own provenance (section 4).

| id | key | charged |
|---|---|---|
| M.ovh.release | `overheads.release` | per release |
| M.ovh.scheduling | `overheads.scheduling` | per scheduling decision |
| M.ovh.context_switch | `overheads.context_switch` | per switch |
| M.ovh.tick_handler | `overheads.tick_handler` | per tick |
| M.ovh.interrupt_entry | `overheads.interrupt_entry` | per interrupt |
| M.ovh.ipi | `overheads.ipi` | per cross-core wake-up |
| M.ovh.crpd | `overheads.crpd` | per preemption (cache-related) |
| M.ovh.monitor_check | `overheads.monitor_check` | per run-time check |
| M.ovh.pass_chores | `overheads.pass_chores` | per executor pass |
| M.ovh.idle_poll | `overheads.idle_poll` | per idle poll |

play_launch does not charge these separately today. On Linux they sit inside
the measured `kernel_blocking` and `middleware_threads`, or are missing, and
the certificate must say which.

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

Every term carries its own provenance, never one for the whole file, since one
profile mixes stated and measured rows. This is nano-ros's form:

```yaml
<term>:
  value: 80us          # for a measured term: max (and min, where a rule reads a floor)
  source: measured     # or stated
  n: 86400000          # measured only
  run: "rtla timerlat 24h"
  conditions: { runner, commit, build, load, kernel, cpu, clock_hz }
```

- `source: stated` comes from a datasheet, a vendor or an analysed bound.
  Its reference goes in `run`, and it has no `n`.
- A measured term keeps `n` and `max`.
- Unstated never means 0, at any key. The check reports the term unverified
  (C2/C3, rlm #92/#98), and each verdict that needs it has no bound and names
  the id.

Whether `measured:` entries outside these sections (links, timers, paths)
should take the same form, in place of `Observed` with `configured`, is open
question 1.

## 5. What does not belong here

- **Self-suspension**: a property of a callback or of runtime code.
- **Pass facts**: probed from the binary.
- **Per-callback execution time**: keyed by callback. It may later sit under
  `measured.<target>.callbacks`, but not now.
- **Clock offset between devices**: a network fact.
- **RMW lock protocols**: a backend fact. Their hold times per platform are
  measured terms (3.1).

## 6. Check semantics

- A `requires.<target>` premise the realizer's probe contradicts refuses:
  play_launch at `launch` / `up` before the first spawn, nano-ros at image
  build where the build can tell. It is never a warning.
- A premise nobody probes is listed in the certificate as a premise, with its
  id. It is never trusted silently.
- An absent `measured.<target>` term leaves each verdict that needs it
  without a bound, naming the id (play_launch prints `NOT BOUNDED`, as now).
- A probe reading that differs from a measured term does not override it.
  The run records both, and Health reports the difference.

## 7. Example (Linux)

```yaml
target: posix
requires:
  host:
    cores: host
    rt_cores: [2, 3]
    priority_levels: 99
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
    kernel_blocking:
      { value: 80us, source: measured, n: 86400000, run: "rtla timerlat 24h",
        conditions: { kernel: 6.12.8-rt, cpu: "Neoverse-N1", load: "stress-ng --cpu 8" } }
    middleware_locks: { value: 30us, source: measured, n: 1000000, run: "lock probe" }
    interrupts:
      - { name: nvme0q1, handler: { value: 60us, source: measured, n: 50000, run: "osnoise" },
          min_interarrival: 1ms }
    middleware_threads:
      { cost: { value: 200us, source: measured, n: 100000, run: "callbacks.json" },
        period: 10ms, above: all }
    parameter_services:
      { cost: { value: 100us, source: stated, run: "Neoverse-N1 bench" },
        period: 100ms, above: own }
    reservation_partition: { cores: 2 }
```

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
  | `kernel_blocking` | `kernel_blocking` |
  | `middleware_locks` | `middleware_locks` |
  | `interrupts` | `interrupts` rows |
  | `middleware_threads` | `middleware_threads` |
  | `parameter_services` | `parameter_services` |
  | `reservation_partition` | `reservation_partition` |

**nano-ros:** nros 118's mapping of `[board.sched]` onto these keys (cores,
`priority_levels`, `tick_us`, capabilities, overheads, interrupt rows), and any
board-only keys.

## 9. Open questions

1. Should provenance (section 4) replace `Observed` for every `measured:`
   entry, links and timers included, for one form? Or should host terms alone
   take it, while `Observed` stays where it is?
2. Should `rt_cores` be a list or a count? A list lets the probe check the
   exact cores.
3. Is `above: own` enough for `parameter_services` on nano-ros, where a node's
   services may run at another level?
4. Where Linux has no separate measurement of an overhead (3.3), should the
   certificate name it as "inside `kernel_blocking`", or as missing?
