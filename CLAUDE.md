# CLAUDE.md

Guide for Claude Code when working with this repository.

## Project Overview

ROS2 Launch Inspection Tool - Records and replays ROS 2 launch executions for performance analysis:
- **play_launch_parser** (Rust): Parses launch files into the resolved SystemModel (`system_model.yaml`, the ONE user-facing artifact — Phase 47 hard-removed `record.json` as a dump/replay artifact).
- **dump_launch** (Python): Alternative parser for maximum compatibility
- **play_launch** (Rust): Replays with resource monitoring
- **play_launch_analyzer** (Python): Analyzes and visualizes logs
- **play_launch_container** (C++): Custom component container with event publishing
- **play_launch_msgs** (C++): ROS 2 message definitions (ComponentEvent.msg)

## Launch File Parsing

**Default**: Rust parser (`play_launch_parser`, 3-12x faster, 381+ tests, 100% Autoware)
**Alternative**: `play_launch launch <pkg> <file> --parser python`

**CRITICAL RULE**: When Rust and Python parser behaviors differ, **Python's behavior is always correct**. Fix Rust, not Python. Validate with `just compare-dumps` in test workspaces.

**Model parity (Phase 46, moved onto models in Phase 47.B1)**: both parsers produce the SAME complete SystemModel — structure, contracts, and scheduling all apply on the shared scope table (`ScopeOrigin.path`, Phase 40.1) independent of which parser built it (`resolve --parser {rust,python}`). Parity comparison (`just compare-dumps`, `scripts/compare_models.py`) runs on the SystemModel itself — `record.json` and `scripts/compare_records.py` are retired (Phase 47.B2/B5).

### Parser Architecture

The parser evaluates conditions during parsing and processes only the selected path. Key rules:
- **A container's `namespace=` does NOT reach its composable nodes** (#0021).
  It names the container PROCESS and is never pushed onto the context, so a
  `<composable_node>` with no namespace of its own takes
  `context.current_namespace()`. Reading the container's resolved namespace
  instead doubled a segment for every composable in such a container
  (`/system/system_monitor/system_monitor/cpu_monitor`), and did so in the
  RUNNING system, not just the model — `LoadNodeRecord.namespace` is what goes
  into the LoadNode request, so a graph check could not see it and only stock
  `ros2 launch` disagreed. Fixture:
  `tests/fixtures/launch/test_container_namespace_scope.launch.xml`.
- **An `<include>` does not scope launch configurations; a scoped `<group>`
  does** — in every frontend. `IncludeLaunchDescription` sets its `<arg>`s in
  the includer's context and runs the file there, so an argument one include
  passes persists into a later sibling include that does not pass it, and an
  included file's `<let>`s are visible to the includer. `process_include`
  traverses XML and YAML targets in the includer's own traverser and context;
  scoped groups call `push_launch_configurations`/`pop_launch_configurations`.
  It used to isolate XML targets, and it dropped the arguments of YAML
  targets entirely. Fixtures and the stock-`ros2 launch` expectations:
  `tests/include_semantics.rs` in the parser crate.
- **A `.launch.py` EXECUTES, in order; its mocks do not act when
  constructed** (C ABI 7). Each mock records its arguments, and
  `pyexec/src/api/visit.rs` walks the returned description and executes
  each action when it is reached, against the context the actions before
  it left — conditions, scoped groups, `forwarding=False`, timers and
  `OpaqueFunction` included. An `IncludeLaunchDescription` is run by the
  traverser AT THAT POINT, through the `IncludeHost` callback
  (`play_launch_parser::exchange`): the Python half sends what it produced so
  far and its state, the traverser runs the target in that state and sends
  its state back. An include scopes nothing, so the file's final state is
  the includer's. The mocks used to do their work in their constructors —
  which Python runs inside-out, so a `GroupAction`'s condition or scope
  never reached its children — and replayed includes from a list after the
  file had finished, with its configurations left behind in the Python
  half. Fixtures: `tests/execution_semantics.rs`.
- **Global parameters and remappings are positional lists with
  `launch_ros`'s reference semantics.** A node gets the `<set_parameter>`s
  and `<set_remap>`s executed BEFORE it, carried on its capture or record
  (no back-filling with the final set). A scoped group saves the list INDEX
  (`LaunchContext`'s arena), so it pops a list it created and keeps appends
  to one that existed — `PushLaunchConfigurations` copies the dict shallowly,
  and `ros2 launch` runs nodes with those leaked entries.
- **An unset is not a missing key** (#0085). The context's environment
  overlay is `name -> Option<value>` (`EnvOverlay`): `Some` a `<set_env>`,
  `None` an `<unset_env>`, absent "inherited". launch's
  `context.environment` starts as a copy of `os.environ` and
  `UnsetEnvironmentVariable` deletes from it, so an unset removes the shell's `DISPLAY` too
  and `$(env X)` stops seeing it (`resolve_environment_variable`). Keep the
  `None` through push/pop, includes and `ContextState::environment_unset`
  (C ABI 12). What a process starts in and under — `env_unset`,
  `launch_prefix`, `cwd` — is resolved in ONE place,
  `actions/process.rs` (prefix: the action's own, else the `launch-prefix`
  configuration through `launch-prefix-filter`, as `Executable.prepare`),
  for every frontend; the Python dumper runs in play_launch's process, so it
  must put `os.environ` back after the walk.
- **Conditional substitutions** (IfElse, Equals, etc.): call `perform()` to evaluate → "true"/"false"
- **LaunchConfiguration substitutions**: call `__str__()` to preserve as `$(var name)` for replay-time
- **Parameter values are TEXT typed by YAML 1.1** (`param_value.rs`). A float
  keeps a dot and a signed exponent (`0.0`, `1.0e-6`); a string that would
  re-type as something else is YAML single-quoted (`'1.0'`, `'true'`), and
  the model (`lower_scalar`) and spawner (`str_to_yaml`) unquote it. An
  unquoted `[...]` is a list: the model carries it as a `StrList` (schema 2,
  #0067), each element quoted wherever YAML, flow syntax included, would
  re-shape it (`'5'`, `'a: b'`, `'a, b'`; #0068).
- **`<let>` statements**: sequential parse-time resolution — values resolved immediately, stored in record.json
- **Runtime fallback**: unresolved `$(var ...)` in executable names resolved at replay time (`src/execution/node_cmdline.rs`)
- **YAML params**: a `<param from=…>` file is read AS WRITTEN unless it sets `allow_substs="true"` (#0106), as launch_ros's `ParameterFile` (default `allow_substs=False`): a `$(var x)` in a file that did not opt in reaches the node as that string, and an undeclared variable there is no error. Opted in, substitutions are resolved and typed (`src/params.rs::load_and_resolve_param_file_checked()`; composables `extract_params_for_node`). A composable's file with a non-string mapping key (`11:`, `true:`) in a section the node takes is REFUSED (`params::refuse_non_string_keys`, both frontends), because `LoadComposableNodes` builds the request through launch_ros's `normalize_parameter_dict`, which raises `TypeError: 'int' object is not iterable`; a plain node's `--params-file` is read by rcl, which takes such a key as its text
- **`$(dirname)` is ABSOLUTE, for every invocation form** (#0034). `launch`
  takes `os.path.abspath` of the launch file's location and only then
  `os.path.dirname` (`IncludeLaunchDescription._get_launch_file_directory()`),
  so the parser absolutizes at `LaunchContext::set_current_file` — the choke
  point every frontend funnels through — and once at `traverse_file` before the
  `.py`/`.yaml`/XML split. Deriving the directory from the path as typed gave
  `""` for a bare `f.launch.xml` (turning `$(dirname)/../config/x.yaml` into
  `/../config/x.yaml`, a parse error naming a path nobody wrote) and `"."` for
  `./f.launch.xml`. It is `abspath`, NOT `fs::canonicalize`: canonicalizing
  resolves symlinks, and under `colcon build --symlink-install` a launch file
  in `share/` points back into the source tree, so `$(dirname)/../config/`
  would resolve into `src/` where `launch` stays in `install/`.
  `ScopeOrigin.path` keeps its canonicalized spelling, so the two differ under
  symlink-install. The Python frontend set no current file AT ALL until this
  fix, so `$(dirname)` in a root `.launch.py` was a hard error and in an
  included one silently meant the INCLUDING file's directory.

Implementation: `src/python/api/utils.rs` (substitution handling), `src/params.rs` (YAML resolution)

### Launch Tree Scoping (Phase 30)

The parser tracks which launch file each node originates from via a **scope table**, carried in the parser's in-memory `LaunchDump` intermediate (Phase 47: no longer written to disk as `record.json`) and in the SystemModel's `structure.scopes`. Each `<include>` creates a new scope entry with `(pkg, file, ns, args, parent)`. Nodes reference their scope via `scope: Option<usize>`.

- **Scope types**: `ScopeEntry`, `ScopeTable` in `record/types.rs` (parser) and `launch_dump.rs` (executor)
- **Both parsers**: Rust (`include.rs`, `xml_include.rs`, `python_exec.rs`) and Python (`visitor/entity.py`, `visitor/include_launch_description.py`) produce matching scope tables
- **record.json**: `scopes: [...]` (top-level) + `scope: N` (per node/container/load_node)
- **Scope stamping**: captures stamped with `scope_id` during include processing; records stamped in `entity.rs`
- **Member name mapping**: `node_scope_map` keyed by `name.or(exec_name)` to match actor system member names
- **CLI**: `play_launch context <system_model.yaml> --tree|--node <FQN>|--launch <pkg> <file>` (Phase 49: reads the SystemModel, not the retired record.json)
- **Web UI**: "Launch" page (`LaunchTreeView.js`, `LaunchPanel.js`) with tree view + detail panel
- **API**: `GET /api/launch-tree` returns `{ scopes, node_scopes }` (`node_scopes` keyed by canonical member id). `launch`/`run` source it from the in-memory `LaunchDump` they just parsed; standalone `up <model.yaml>` has no dump and sources it from the model's `structure.scopes` (`commands/up.rs::launch_tree_from_model`, Phase 49.B1). The model path folds `<group>` scopes into their file and carries no absolute `origin.path`; each include's namespace rides on `ScopeInfo.ns` (manifest `v0.1.54`, absent meaning `/`), which the Launch page groups by
- **Validation**: `scripts/compare_scopes.py` — self-consistency + cross-parser comparison

### Launch IR (feature-gated, DORMANT — no consumer)

**Nothing enables this feature.** `ir = []` is declared in the parser's own
`Cargo.toml` and no crate turns it on; `src/ros-launch-resolve` and the Python
crate both pass `default-features = false`, and there is no CLI flag, config
key or call into `build_ir_file`/`evaluate_ir` from outside the gated modules.
Its consumer was the WASM codegen/runtime pair, deleted 2026-09-23 (see below).
It is kept because it is coherent, tested and cheap to hold, not because
anything reads it — treat it as a preserved design artifact, and do not assume
a change there affects the product. It is 1,328 lines plus 43 tests.

The parser includes an optional IR layer (`--features ir` on the parser crate) that preserves the full launch structure (conditions, substitution expressions, groups, includes) without evaluating. IR types: `src/play_launch_parser/.../ir.rs`. IR tests: `just test-ir` (43 tests). The recipe exists because nothing ran them: the feature is off by default, so both IR files sat uncompilable on `main` from the `<timer>` work until issue #0040 — one of them having already been given the loop that READS the field its own initializer was never given. `just test-all` runs it.

### Scheduling Spec

- **Scheduling spec** (the `ros-launch-manifest` repo's `sched/` crate, a git dependency — see Repository Layout): portable scheduling schema shared with nano-ros. **Phase 41 v2 model (current default)**: a `<stem>.system.<target>.yaml` platform file names a `SchedMapper` (`rate_monotonic`, `deadline_monotonic`, or `manual`) that **derives** per-node priorities from launch+contract facts (rates/deadlines/`criticality`); `resources` supplies platform facts (e.g. `rt_priority_band`), `overrides` pins specific nodes (always beats derived). Platform files ship through the same provider-sidecar + user-overlay **channels** as contracts (Phase 40): `--sched <path>` explicit > overlay (`--contracts`/`$PLAY_LAUNCH_CONTRACTS`/XDG/`/etc`) > provider sidecar next to the launch file — auto-applied at `launch`/`run`/`up` when `--sched` is absent. `play_launch check --sched --explain` prints the merged plan with per-node provenance (override/derived/default); `play_launch contract eject <pkg> <file>` copies the resolved provider contract+platform file into the overlay tree for editing, and `play_launch contract capture <run-dir> --model <m.yaml>` writes a first contract's STRUCTURE from a recorded run for a system that has none (issue #0044) — both print or copy, neither invents a requirement (both verbs also exist on the developer-only `ros-launch-resolve` binary — same `ros_launch_resolve::verbs::*` implementation, two thin CLI wrappers). **The legacy `system.toml` scheduling schema is gone** (phase 41.6, ros-contract v0.3.0): a `.toml` platform file is refused naming the v2 form, and `mapper: manual` derives nothing, so a v2 file's `overrides:` are the whole schedule (nano-ros's own `system.toml` is a different format; its `[tasks.*]` (spelled `[tiers.*]` before ros-contract v0.3.10, refused since v0.3.11 naming the new key; `migrate` rewrites it) reach ros-contract through `--system` as `sched::TaskDef`); `--sched-apply off|warn|strict` unchanged (Phase 38: the apply sweep covers every TID, delegated to the CAP_SYS_NICE `play_launch_rt_helper` so `play_launch` itself stays unprivileged). User guide: `docs/guide/rt-scheduling.md`; schema: the manifest repo's `docs/scheduling.md`; design of record: `docs/superpowers/specs/2026-07-16-rt-config-v2-design.md`.
- **Phase 60 — the full Linux policy surface.** The apply layer is
  `sched_setattr(2)`, not `sched_setscheduler(2)`: the latter cannot express
  `SCHED_DEADLINE`, uclamp, or any `sched_flags` value. `libc` has neither the
  function nor `SYS_sched_setattr` on x86_64-gnu, so both, plus the 56-byte
  `SCHED_ATTR_SIZE_VER1` layout, are declared in `src/play_launch/src/sched.rs`
  with a unit test pinning every field offset.
  - **Typed placement** (`PosixSched`/`PosixAffinity`/`PosixPlacement` in the
    manifest crate's `sched/src/posix.rs`) names only the parameters each
    policy has, so a priority on `SCHED_OTHER` or a CPU mask on
    `SCHED_DEADLINE` is unrepresentable. Additive: `sched_class`/`priority`/
    `core` remain for one release. An unknown `sched_class` is now an **error**
    — it used to become `SCHED_OTHER` silently.
  - **Override vocabulary**: `cpus`, `nice`, `uclamp_min`/`uclamp_max`,
    `budget` (with a unit). `reservations: off|required` sits beside `mapper:` (policy,
    not a platform fact); `resources.rr_timeslice_us` is the host's global
    `SCHED_RR` slice.
  - **Cost is authorable, and a deadline is never a cost.** `budget` is the
    only source for a reservation's runtime. `resolve_chains` used to fill a
    boundary's `exec_ms` with the path's `max_latency_ms` — its *deadline* —
    which is why no execution time existed anywhere in the model. Absent a
    declared budget the cost is ABSENT, and the existing
    `feasible ON INCOMPLETE EVIDENCE` diagnostic finally fires for real. A
    regression test fails if a deadline is ever read as a cost again.
  - **`SCHED_DEADLINE`** is derived in `ros-launch-resolve`'s `sched_loader`
    (it needs the reservations mode, the budgets, and which nodes are
    containers — none visible to the mapper): runtime from `budget`, period
    from `1/rate_hz` propagated along a chain from its source, deadline
    declared-else-period. All-or-nothing within the RT band, scoped to nodes
    carrying a timing fact, **containers exempt** — every launch with
    composable nodes has container processes, in any `--container-mode`, so
    without the exemption nearly every system would hard-error. Reservation parameters ride the portable task head
    (`budget_us`/`deadline_us`/`period_us`) so `up`, which reads the model and
    never the platform file, can rebuild them.
  - **Reservations need a cpuset partition, and play_launch creates none for
    them.**
    A deadline thread's affinity may not be narrower than its root domain, so
    `taskset` cannot confine one. A partition only validates as a **top-level**
    cgroup, and cgroup v2's common-ancestor rule means nothing can migrate
    into one — a process must be *started* inside.
    `src/play_launch/src/execution/cpuset.rs` is read-only: it detects the
    partition and refuses clearly without one (`play_launch verify` reports
    it). Provisioning is `scripts/provision_rt_cpuset.sh`, run as root.
    For the other real-time nodes `play_launch_partition_helper` makes a
    partition for the run (`execution/partition.rs`), only after
    `play_launch setcap --partition-cpus`. It holds `CAP_DAC_OVERRIDE`, so it
    takes only numbers from its caller and links nothing but `libc`. A node is
    started THROUGH it (`join <n> <program>`): it moves itself in, gives up
    every capability and becomes the node. **It must never take a pid**: the
    kernel makes the group's files, `cgroup.kill` included, the user's, and a
    user can stop the helper between a check of a pid and its use until the
    pid is someone else's process.
    **The readback is load-bearing**: writing `partition = root` can succeed
    and read back `root invalid`, and a task there runs on the full root domain
    with no isolation at all.
  - **Two flags that look like hygiene and are not.**
    `SCHED_FLAG_RESET_ON_FORK` is set **only** for `SCHED_DEADLINE` (which the
    kernel refuses to `fork(2)` from without it). On `SCHED_FIFO` it breaks the
    per-TID sweep, because the kernel resets scheduling in `sched_fork()`,
    which runs for *thread* creation too — measured, and locked by a test.
    `uclamp_min` is a **no-op on RT policies** (they already default to
    1024/1024); `check` warns rather than silently doing nothing.
  - **F2 — a reservation is per-thread.** Sweeping one across a ROS node's ~11
    threads would turn an 8ms/100ms budget into 88% of a CPU at admission
    control, so the thread-group leader is reserved and siblings take
    `SCHED_FIFO`. Unsound for multi-threaded executors; refused where
    detectable, documented where not.
  - **Measured result (W8): reservations LOSE on vanilla rclcpp.** Three arms
    on one CPU — RT off 217/1013 missed, `SCHED_FIFO` 9/1030, `SCHED_DEADLINE`
    42/1038; best-effort cost −16% vs −5%. Reservations return most of the
    throughput and give up most of the determinism. The "budgets too small"
    explanation was tested and rejected (larger budgets were *worse*); the
    cause is CBS's sporadic release model versus an `rclcpp::spin()` event
    loop. Report:
    `docs/reports/rt-mixed-criticality/reservations-result.md`. Not yet
    authorable on a v2 path: `deadline_policy` (so `SCHED_FLAG_DL_OVERRUN` is
    wired but always off). Deferred: `SCHED_FLAG_RECLAIM`.

## Installation & Usage

```sh
just build                          # Full build: colcon + bundle + wheel
just build-cpp                      # C++ only (msgs + container)
just build-rust                     # Rust only (assumes C++ install/ exists)
just build-wheel                    # Bundle + wheel only (no colcon rebuild)
just build-interception             # Build interception .so (standalone, not in colcon)
just run launch <pkg> <launch_file> # Run with colcon build
play_launch launch <pkg> <launch>   # Run if installed via pip
play_launch up <model.yaml>         # Spawn from a resolved SystemModel (was `replay` before 0.9.0)
play_launch plot                    # Analysis
```

**Verb surface (0.9.0):** `play_launch` has thirteen verbs — `launch`, `run`,
`up`, `resolve`, `dump`, `check`, `plot`, `contract`, `context`, `setcap`,
`verify`, `measure` (Phase 58 W2), `log` (#0098: `list` and `prune` over the
runs in a log directory; pruning removes nothing without `--yes` and never
touches a run whose `run_info.json` names a live play_launch). RFC-0060 W3 briefly moved `resolve`/`dump`/`check`/`plot`/
`contract` off it onto `ros-launch-resolve`; that was reverted (Phase 56
amendment, D2/D5) because it left NO `play_launch` verb able to write the
`system_model.yaml` that `up` requires, and pointed users at a binary they
do not have.

**`ros-launch-resolve` is a developer/integration binary.** It exists so
nano-ros and other consumers can resolve launch trees without linking a ROS
runtime. It is NOT shipped in the wheel and must NEVER appear in `README.md`,
`docs/guide/`, or any error message a user can trigger — `pip install
play_launch` is the whole product as far as a user is concerned. Both CLIs are
thin wrappers over `ros_launch_resolve::verbs::*`; put shared logic there,
never in a CLI.

`replay` is the one removed verb: a hidden clap variant that errors naming
`up` — see `src/play_launch/src/commands/migrated.rs`. **Delete that module
at 1.0.0.**

## Architecture

**Execution Flow:** Load the SystemModel (`system_model.yaml`, from `resolve`/`dump`, or built in-memory by `launch`) → classify nodes → spawn async tasks → actor-based lifecycle → logs to `play_log/<timestamp>/`. `up` (renamed from `replay` in 0.9.0, see `docs/guide/cli-migration-0.9.md`) requires a SystemModel (positional `<model.yaml>` or `--model <path>`) — Phase 47 hard-removed the legacy `--input-file record.json` compat path (and `dump --format record`/`--format` entirely); `record.json` is no longer a user-facing artifact anywhere. `LaunchDump` (the parser's JSON-serializable record shape) still exists as an in-memory intermediate `resolve`/`launch` build the model from — it just never touches disk on the primary paths anymore.

**Key Concepts:**
- **Async/Tokio**: All background services run as async tasks
- **Actor Pattern**: Self-contained lifecycle management with respawn support
- **Virtual Members**: Composable nodes managed by container actors (LoadNode/Unload)

### Container Architecture

Custom C++ container (`src/play_launch_container/`) replaces stock `rclcpp_components`:

```
rclcpp_components::ComponentManager           (upstream)
  └── ObservableComponentManager              (ours: event publishing)
        └── CloneIsolatedComponentManager     (ours: fork+exec per-node isolation)
```

- **ObservableComponentManager**: publishes `ComponentEvent` on `~/_container/component_events` (reliable, transient_local, depth 100)
- **CloneIsolatedComponentManager**: fork()+exec() of `component_node` binary per composable node
  - Parameters: `request->parameters` serialized to temp YAML (`/**:` wildcard namespace), passed via `--params-file`
  - `extra_arguments`: `log_dir` and `executor_threads` are extracted and
    forwarded. `log_dir` is load-bearing — it is how each composable's stdout
    and stderr reach its own `out`/`err` under `play_log`, so the path is not
    removable. Of the two arguments upstream honours
    (`ComponentManager::create_node_options`): **`forward_global_arguments` is
    honoured** — `component_node` mirrors upstream by passing the composable's
    `--ros-args` through `NodeOptions::arguments()` and defaulting
    `use_global_arguments(false)`, so identity no longer rides on that flag and
    it becomes a real choice. `false` (the default) is additionally guaranteed
    here, since the child is a separate process whose argv the manager builds
    from scratch — no container argument can reach it. `true` is forwarded and
    warned about in upstream's own terms. **`use_intra_process_comms`
    deliberately is NOT read** — this mode
    gives each composable its own process holding exactly one node, so the
    intra-process path can never find a peer, and enabling it only builds
    machinery that is checked on every publish and always finds nothing. It is
    still honoured in `stock`/`observable`, where composables share a process
    and upstream `ComponentManager::create_node_options` reads it straight from
    the LoadNode request with no involvement from us. The value travels through
    the parser and model either way (#0022) — only the isolated path declines
    to consume it.
  - Ready pipe protocol: child writes `"OK name\n"` or `"ERR msg\n"`. The wait
    covers the node's CONSTRUCTOR, so it is bounded by **LIVENESS, not time**:
    poll in 1 s slices, `waitpid(WNOHANG)` each slice, give up the moment the
    child dies. There is no right fixed number — a first-run TensorRT engine
    build takes however long that board's GPU takes (~33 s cold, ~45 s even
    cached, measured on one Orin) — and a wrong one SIGKILLs a node partway
    through normal work, discards it (the `.engine` is written last) and repeats
    every launch. `PLAY_LAUNCH_COMPONENT_READY_TIMEOUT_MS` (0 = default = no
    deadline) exists only to bound a node that WEDGES rather than works.
    Safe only because the wait now REPORTS: the container logs
    `constructing for Ns (pid N, alive)` every 15 s, and play_launch logs
    `N composable(s) still constructing; longest '…' at Ns` per container every
    30 s. No new message type was needed — the container waits *while alive*, so
    "still Loading" already carries the liveness claim. Issue #0019, and the
    explanation for `motion_velocity_planner` in #0017.
- **Spawn admission is governed by MEMORY, not by a worker count.** The pool
  (`PLAY_LAUNCH_SPAWN_WORKERS`, default `clamp(nproc, 4, 32)`) is sized not to
  be the limit; `await_spawn_capacity()` holds a fork while `MemAvailable` is
  under a floor (1 GiB, capped at RAM/4, `PLAY_LAUNCH_SPAWN_MIN_AVAIL_MB`).
  A fixed count cannot tell a component that is slow because it is COMPUTING
  (a TensorRT build — worth throttling) from one slow because it is WAITING
  (costs nothing, yet held a slot). Measured: the old `kWorkerThreadCount = 4`
  turned six 20 s constructors into two waves (t+20s x4, t+40s x2); now they
  are one. Matters because `perception_preset:=camera_lidar_fusion` puts SIX
  TensorRT components in one container. Admission is mutex-serialised (else
  every worker reads the same `MemAvailable` and all fork at once) and bypasses
  after 120 s with a warning. Design: `docs/design/composable-load-admission.md`.
- **The global load cap is mode-aware.**
  `composable_node_loading.max_concurrent_load_node_spawn` protects containers
  that handle LoadNode ON THEIR EXECUTOR (`stock`, `observable` — see
  `tests/fixtures/sequential_loading`: "Container serializes all LoadNode
  requests"). It is DISABLED for `isolated`, which answers immediately with a
  pre-assigned id and paces its own spawns — there a cap on in-flight calls
  bounds nothing that costs anything.
- **A composable is `Loaded` only when ListNodes confirms it.** The LoadNode
  response means "spawn requested" — the container pre-assigns a unique_id and
  returns before the child is ready — so a missing `ComponentEvent` is NOT
  evidence of success. `Unavailable` (container executor too busy to answer) is
  the normal state *while* a composable constructs and must never be read as
  loaded; that is what reported a killed node as `84/84 loaded` (#0019).
- **We do not speak LoadNode to our own container** (phase 64). A
  `socketpair(2)` created before the fork carries loads and load status to
  `play_launch_container`; the fd is named in `PLAY_LAUNCH_CONTROL_FD`, framing
  is 4-byte LE length + JSON, and the protocol of record is
  `src/play_launch/src/ipc/container_protocol.rs`. The reason is measured:
  144 processes discovering each other jam the *rmw service layer*, not the
  container — one AutoSDV launch produced 14 `LoadNode service call timed out`
  and 8 `ComponentEvent LOADED not received` warnings for **zero** real
  failures. `LoadNode` remains exactly as it was for containers we do not own,
  and stays the fallback for ours: an older container never answers the hello,
  a mismatched protocol version closes the channel from both ends, and
  `composable_node_loading.control_socket: false` never opens one. Only
  `isolated` takes LOADS over the socket — `observable` gets status only,
  because `ComponentManager::on_load_node` adds the node to the executor and
  running that from the reader thread would race the manager's own bookkeeping.
  `UnloadNode` stays on the service (every papered-over mechanism was on the
  load path). The socket also carries what no timeout could infer: `accepted`
  (the pre-assigned id, without a service call) and `constructing` every 15 s
  while a child is alive, so a slow constructor is DISTINGUISHABLE from a
  wedged one. On that path `check_loading_timeouts` and `rescue_lost_loads` are
  skipped — they exist to reconstruct facts a congested rmw layer lost, and
  nothing is lost on an ordered stream. Both report channels stay live and
  every transition is guarded on `Loading`, so whichever arrives first wins and
  the log names it (`ComponentEvent LOADED for '…'` / `control channel LOADED
  for '…'`). Design: `docs/design/container-control-channel.md`.
- **Waiting for our container's LoadNode service is bounded by liveness, not
  time** (#310). Under `observable` loads still go over LoadNode, and under
  load the rmw layer can take longer than `service_call_timeout` (30 s) to
  discover a live container's `load_node` service: a full test suite failed
  a composable that way while its container was plainly up. So while our
  container's negotiated control channel is up the load keeps waiting
  (`ros_client::wait_for_load_service`), logs `LoadNode service not
  discovered after Ns; container alive (control channel up)` every 30 s, and
  gives up at `total_budget` as `service-not-discovered`; the channel's reader
  task flips `ControlChannel::alive()` at EOF, so a container that exits fails
  the load at once as `container-gone`. A stock container, and ours without a
  negotiated hello (none, or another protocol version), keep the 30 s
  `service-not-ready` bound.
- **Two binaries**: `component_container [--use_multi_threaded_executor] [--isolated]` and `component_node` (standalone single-node loader)
- **Design docs**: `docs/design/container-isolation.md`,
  `docs/design/container-control-channel.md`,
  `docs/archive/clone-vm-container-design.md`
- **Roadmap**: `docs/roadmap/phase-19-isolated_container.md`,
  `docs/roadmap/phase-64-isolated-container-ipc.md`

## Configuration

All features **enabled by default**: monitoring, diagnostics, web UI (http://127.0.0.1:8080).

Key flags: `--config <PATH>`, `--disable-monitoring`, `--disable-diagnostics`, `--disable-web-ui`, `--disable-all`, `--web-addr <IP:PORT>`, `--disable-respawn`, `--composable-respawn <off|inherit|on-crash>`, `--enable <FEATURE>`, `--container-mode <MODE>`.

**Container mode** (`--container-mode`, default `observable`, matching `ros2 launch`'s one process per container):
- `observable` — override all containers to use `play_launch_container` with `ComponentEvent` publishing
- `isolated` — use `play_launch_container` with `--isolated` (fork+exec per-node process isolation)
- `stock` — use the original container binary from the launch file (no override, no `ComponentEvent` subscription)

When mode is not `stock`, `prepare_container_contexts()` in `src/execution/context.rs` overrides the container's `package` and `executable`. If the original was `component_container_mt`, `--use_multi_threaded_executor` is prepended to args. If it was `component_container_isolated`, `observable` prepends `--dedicated-executors`, so each component keeps an executor and a thread of its own as stock gives it (#0082; without it every component shared the manager's one thread). Original `args` from the launch file are preserved, except the isolation flags, which `--container-mode` decides.

See `tests/fixtures/autoware/autoware_config.yaml` for an example config (not exhaustive — full field reference: `src/play_launch/src/cli/config.rs`).

**cgroup limits** (`cgroups` config section, phase 66, default: no limits):
```yaml
cgroups:
  limits:                          # first match wins; globs over node FQNs
    - match: ["/perception/**"]
      memory_high_mb: 4096         # -> memory.high  (throttle by reclaim)
      memory_max_mb: ~             # -> memory.max   (hard, ends in OOM)
      pids_max: 2048               # -> pids.max     (tasks incl. threads)
      oom_group: true              # -> memory.oom.group
```

One cgroup v2 group per node and per container, derived from the launch file's
own structure — a composable names its target container, that IS the group, and
since the C++ container forks its composables they inherit it, so per-container
grouping costs **zero** changes to `play_launch_container`.

- Needs delegation, and that **cannot be read off the cgroup path or the
  controller list** — a login shell and a `systemd-run --user --scope` both
  report `memory pids` and differ only on whether `mkdir` succeeds, so
  `execution/cgroup.rs::probe` attempts it, the way `cpuset.rs` probes the RT
  partition by readback. Started from a terminal play_launch cannot create
  cgroups at all, making **unavailable the DEFAULT path**: it degrades to
  exactly the previous behaviour and logs nothing. A user who configured
  `cgroups.limits` and cannot get them IS warned — configured intent is never
  dropped in silence.
- **Fixes a number that was wrong in `metrics.csv` and the web UI.**
  `resource_monitor.rs` summed a container's RSS with each child's, counting
  every shared page once per process — and under `isolated` the children are all
  the same `component_node` binary plus the same rclcpp/rmw/DDS libraries.
  Measured on one six-composable container: **173344 kB reported vs 82172 kB
  charged, 210% of truth**. `memory.current` on the group replaces the loop.
  (Phase 61's headline figures are unaffected — those came from `MemAvailable`
  deltas, which count shared pages once.)
- `memory.high` (throttle by reclaim), `memory.max` (hard, ends in OOM),
  `pids.max`, and **`memory.oom.group`** — the bit deciding whether a container
  is a FAULT UNIT. `1` and an OOM kills every member together, which is what a
  real ROS container does whether or not anyone chose it; `0` and only the
  offender dies, which is what `isolated` forks to buy. Neither a real container
  nor plain processes offers the choice. Measured:
  `oom.group=1 bystander=dead` / `oom.group=0 bystander=ALIVE`. Memory only — a
  segfault is contained to one process either way.
- Limits are written BEFORE the member is forked in; applied after, there is a
  window the process spent without them, and for `memory.max` that window is
  exactly when a constructor allocates most. Placement is at birth through the
  `pre_exec` hook that already writes `oom_score_adj`, writing `"0"` (cgroup v2
  reads it as "the calling process", so no integer formatting after `fork()`) —
  migrating a running process into a sibling group is `EPERM`, the
  common-ancestor rule `cpuset.rs` documents.
- `cgroup.subtree_control` is enabled ONE LEVEL AT A TIME; the tree is two deep,
  and enabling `+memory` only at the root leaves the leaf reading
  `memory.current: 0` with live members — a plausible value, not an error, so
  `memory_current()` treats a zero charge as ABSENT.
- `memory.events` counters are reported at shutdown for groups whose counters
  moved, and only those. **No performance claim**: process count, thread count
  and runqueue depth are untouched, and phase 61 measured process count as the
  driver of the startup storm.
- `cpu`/`io`/`cpuset` are enabled at the cgroup root and dropped at
  `user.slice`; a root-side `Delegate=cpu cpuset io memory pids` drop-in for
  `user@.service` would grant them (phase 66 W4). **PSI is absent from
  `5.15.148-tegra` entirely** (`/proc/pressure` does not exist), so nothing may
  be built on `memory.pressure` without a fallback — it would work on a desktop
  and degrade silently on the target.
- Guide: `docs/guide/edge-machines.md`. Design:
  `docs/design/cgroup-per-container.md`. Roadmap:
  `docs/roadmap/phase-66-cgroup-per-container.md`.

**Interception** (`interception` config section, default: decided per run):
- `enabled: true` — inject `LD_PRELOAD` interception .so into all child processes.
  Precedence: `--interception on|off` > `interception.enabled` > implied ON
  when `--enforce-rules` is not `off` AND there is something to enforce — a
  contract resolved into the model (`ContractView::model_has_contracts`, the
  model's `contracts` section, not the view, which lists every launch topic)
  or `--enforce-rules` was written explicitly
  (`cli::options::enforce_rules_given_explicitly`) — else off
  (`InterceptionSettings::decide`, fa366b23 + 5bb08f8d). A contract-free launch
  under the default mode therefore runs with no interception, as under
  `ros2 launch`: no `graph-deviation-runtime`/`qos-match-runtime`, no
  `events.jsonl`, no `endpoints.tsv` (so `contract capture` needs a run made
  with `--interception on`). The old "implied whenever not `off`" rule wrote
  40 GB of `play_launch.log` in five minutes on a contract-free Autoware.
  `run` never implies it (#0053).
- `frontier: true` — enable per-topic timestamp frontier tracking
- `stats: true` — enable per-topic message count/rate statistics
- `ring_capacity: 65536` — SPSC ring buffer capacity per child process
- `events: false` — write `interception/events.jsonl`, the per-message record
  `play_launch measure` reads (Phase 58 W2). **Off by default since
  2026-10-13**, and switchable while the run goes: `--record-events` (or
  `events: true`) starts it on; the web UI's "Record events" toggle, i.e.
  `POST /api/interception/events {"enabled": bool}`, starts and stops it at
  runtime (stopping flushes, restarting appends a segment that re-emits its
  topic names). It used to default ON on the argument that you decide to
  measure after the run; the runtime switch answers that, and the cost did
  not justify it — one ~110-byte JSON line per publish and per take, measured
  at ~145k events/s as play_launch going from 1.9% to 6.3% of a core plus
  ~15 MB/s of disk (tens of GB per hour on a vehicle). It needs interception
  (see `enabled` above) and `stats`; on a run with neither the API answers
  409.

**E2E protection** (`e2e` config section, default: off;
`docs/guide/e2e-protection.md`, `execution/e2e.rs`, crate
`src/play_launch_e2e`): `e2e: { config: <topic table>, library: <path> }`
puts `libplay_launch_e2e.so` into every node's and container's `LD_PRELOAD`
AFTER the interceptor's, with the table in `PLAY_LAUNCH_E2E_CONFIG`. Each
publisher of a listed topic gets a companion `/si/e2e<topic>`
(`UInt8MultiArray`, the original's QoS) carrying every message as a frame:
19-byte big-endian header (Data ID u16, counter u8, length u32, CLOCK_REALTIME
u64, CRC-32/ISO-HDLC u32), then the CDR. The format is a contract with the L4
safety island (profile A, decided 2026-12-20), so `just check` runs the
crate's tests in both CRC builds. Three things a later change must keep: the
order in `LD_PRELOAD` (interceptor first, so it never sees companions and
they cannot trip `graph-deviation-runtime` or an allowlist); the
interceptor's `next_first`, which takes each original from the preload chain
before rcl's own handle (rclpy loads rcl `RTLD_LOCAL`; resolving all-or-nothing
from the handle skipped the E2E hooks in every Python node); and a configured
section with an unreadable table or no library refuses the launch, since a
receiver that expects frames would otherwise see silence. Fault injection
(`PLAY_LAUNCH_E2E_FAULT`) exists only in a `--features fault-injection` build.
Since ros-contract v0.3.63 a contract states the same thing (`topics.<t>.e2e:
{ data_id }`, the carrier in the platform file's `realization.topics`):
`e2e::with_model` merges the model's protected topics into the section's
table (or builds one with no section), writes it to the run's
`e2e_topics.yaml`, and `e2e::preflight` refuses `native`, an unstated
carrier or a missing library before `create_log_dir`.
**The receiving side** (`docs/design/e2e-receiver.md`, `receiver.rs`):
each subscription to a listed topic gets a companion subscription, and
each sample taken a verdict (`valid` with late/repeated/lost flags,
`refused` with nano-ros's `FrameFault`, `no_frame`), read through
`play_launch_e2e_last_verdict` (thread-local: rclcpp, rclpy),
`play_launch_e2e_verdict_of` (by message info: rclrs runs a callback after
its take, so the thread-local was always empty there; crate
`src/play_launch_e2e_sys`), or `/si/e2e_status` JSON. The sample is
delivered either way. Three things a later change must keep: a sample
meets its frame by CDR in NORMAL FORM (`cdr.rs`: pads zero, nothing past
the last member, from introspection), because Fast DDS and zenoh leave
pads uninitialized, so two serializations of one message differ, and the
SENDER frames that normal form too; an empty sequence is not aligned by
any Humble RMW or nano-ros (the play_launch#28 claim otherwise was a
miscount, closed); and `match_wait` (200 µs default, per topic) is paid
only when nothing matching is queued, and not again after a `no_frame`
until a frame arrives, since a 4 ms path budget cannot afford more. The
release ships `lib/libplay_launch_e2e_fault.so` (the fault build) and
`share/play_launch_e2e/include/play_launch_e2e.h`.

When enabled, play_launch creates a shared memory ring buffer per child, injects `LD_PRELOAD` + fd env vars, and spawns a consumer tokio task that writes `frontier_summary.json` and `stats_summary.json` to `play_log/<ts>/interception/` on shutdown.

### RCL Interception Architecture

`libplay_launch_interception.so` (LD_PRELOAD) hooks `rcl_publish`/`rcl_take` to extract `header.stamp` from messages. Compiled-in plugins (`FrontierPlugin`, `StatsPlugin`) write `InterceptionEvent` to a zero-copy SPSC ring buffer shared with play_launch.

Standalone crates (not in colcon workspace):
- `src/vendor/rcl_interception_sys/` — bindgen FFI types for rcl/rosidl
- `src/play_launch_interception/` — cdylib: hooks, registry, introspection, plugins
- `src/spsc_shm/` — generic SPSC ring buffer over shared memory (memfd + eventfd)

Env vars (set by play_launch, consumed by the .so):
- `PLAY_LAUNCH_INTERCEPTION_SHM_FD` — shared memory fd for ring buffer
- `PLAY_LAUNCH_INTERCEPTION_EVENT_FD` — eventfd for wakeup signaling
- `PLAY_LAUNCH_INTERCEPTION_SO` — override path to the .so (for tests)

Build: `just build-interception` (requires ROS environment). Design: `docs/roadmap/phase-29-rcl_interception.md`.

## Log Directory Structure

```
play_log/<timestamp>/
├── play_launch.log                 # the launcher's OWN log (#0023): header (version, argv,
│                                   #   config), then play_launch=debug regardless of RUST_LOG
├── run_info.json                   # version, argv, cwd, pid, config path — what produced the bundle
├── host_model.json                 # the host as real-time work sees it, when the plan has any
├── threads.json                    # every thread of every planned process: name, kind,
│                                   #   policy, priority, CPUs, as the kernel has them
├── health.jsonl                    # every Health issue opened, escalated, closed, open at the end
├── premises.json                   # the response-time proof's run-time premises, with the
│                                   #   window they held over (realization map 5.3)
├── dds_report.txt                  # the DDS facts to paste (phase 89), each minute + at end
├── startup_timeline.json           # per member: spawn, first endpoint/publish, load, ready
├── config.yaml                     # copy of --config, when one was given
├── params_files/
├── interception/                   # when interception enabled
│   ├── frontier_summary.json       # per-topic frontier state
│   ├── stats_summary.json          # per-topic pub/take counts, rates
│   ├── events.jsonl                # per-message record read by `measure`; only when
│                                   #   asked for (--record-events / web UI toggle)
│   ├── chains.json                 # carried edges (a node re-sent a stamp it took),
│   │                               #   sampled edges, chains, data age per topic
│   │                               #   (phase 88), loop latency per topic on a
│   │                               #   feedback loop (`loops`, ros-contract v0.3.52)
│   ├── monitor.json                # how long an event waited to be judged (W4)
│   ├── callbacks.json              # each real-time callback: runs, CPU time, blocking
│   ├── locks.json                  # how long the middleware held each lock, per real-time
│   │                               #   process (`interception.locks`, #124): largest seen
│   │                               #   per phase of the run, with its call site (#174)
│   ├── calls.json                  # service clients/servers that called or served:
│   │                               #   requests, answers, open, request legs (phase 95)
│   ├── endpoint_stats.json         # every pub/sub created: messages, rate, est. bytes,
│                                   #   publish-to-take latency per subscription —
│                                   #   silent endpoints included, busiest first
│   ├── fields.json                 # each field a contract predicate reads: messages,
│   │                               #   changes, publishers, last value (phase 102 M0)
│   └── node_identity.tsv           # model key → PID → REAL ROS node name (#0017)
├── system_stats.csv, diagnostics.csv
└── node/<node_name>/{metadata.json, metrics.csv, out, err, pid, status, cmdline}
                    # + out.N, err.N, pid.N, status.N: the earlier processes of a
                    #   respawned member, N = 1, 2, ... in start order (#0075)
```

**`diagnostics.csv` records level changes only by default** (#0098,
`diagnostics.record: changes|all|off`). Recording every status with a row
per key/value was 88-97% of an Autoware run, about 0.5 GB an hour, and the
teams reading those runs never opened it. The registry the web UI and
Health read is fed the same in every mode, so do not route either through
the file.

**A respawn keeps the dead process's files** (#0075,
`execution::context::rotate_previous_incarnation`). Every spawn goes through
`NodeContext::to_exec_context`, which opens `out`/`err` with `File::create`;
before it does, the previous process's `out`/`err`/`pid`/`status` are renamed
to the next free `.N`. The plain names are always the LIVE process's, and a
first spawn renames nothing. A reader that holds a descriptor across a
respawn follows the renamed file: tail by path and compare inodes
(`web/sse.rs::reopen_if_replaced`, `health/logs.rs::FileState::ino`).

Composable nodes don't have separate directories — metadata in parent container's `metadata.json`.

## Development Practices

### Issues, pull requests and merging (2026-12-23)

- **GitHub issues are the tracker**:
  https://github.com/nano-ros-project/play_launch/issues. Labels are
  `area/*`, `bug`/`enhancement`, `P1`-`P3`, `status/blocked` (link what it
  waits on) and `status/held`. A multi-week effort gets a `kind/tracking`
  issue with a task list. `docs/issues/` is the old markdown tracker, kept as
  history; nothing new goes there (its README maps the moved numbers).
- **Every change goes through a pull request.** `main` requires the CI job
  `gate` (an aggregate of every other job) with the branch up to date with
  `main`. Anyone may arm auto-merge once the PR is ready; there is no merge
  queue. Merges are rebase or squash only, and history stays linear (a
  ruleset also forbids force-pushes and deleting `main`).
- **Submodules move in lockstep**: merge in the submodule first, on the
  tracking branch `.gitmodules` names, then bump the pin to the merged
  commit (see Submodules below; `just check-submodule-pins` runs in CI).
- A new required job goes under `gate`'s `needs`, never into the ruleset, and
  `ci.yml` takes no path filters: a required check that never runs blocks
  every PR.
- **Changelog entries are fragments.** A PR does not edit `CHANGELOG.md`;
  it adds `changelog.d/<issue-or-pr>-<slug>.md` holding its entry as it
  will read. `just changelog` folds them in at a release, and `just check`
  fails a branch that writes `## Unreleased` directly (`changelog.d/README.md`).

### Building & Testing
- **ALWAYS** use `just build` (never `colcon build` directly)
- **ALWAYS** use Bash tool's `timeout` parameter (never `timeout` command prefix)
- Temp files in `tmp/` (gitignored), never `/tmp`. Avoid writing large shell scripts in Bash tool — create files using Write/Edit tool instead of `cat` + EOF heredoc.
- **External source exploration**: download source repos to `external/` (gitignored) for deep exploration. Use `gh api` only for quick peeks or GitHub-specific features (issues, PRs, actions).
- **Standalone crates** (outside the workspace, with their own `[workspace]` in Cargo.toml) must have a `/target/` `.gitignore` — e.g. `play_launch_interception`, `rcl_interception_sys`, `spsc_shm`
- **Test CLI verbs against `install/play_launch/lib/play_launch/play_launch`,
  not whatever `play_launch` is on `PATH`.** A pip-installed copy in
  `~/.local/bin` shadows the build and fails a new verb with
  `error: unrecognized subcommand 'check'` — which reads as "the feature is
  missing" rather than "you ran last month's binary" (issue #0020).
- **A truncated pipeline is not a negative result.** `… | grep X | head -30` on
  a diagnostic that prints source excerpts drops later matches, and the absence
  then looks like a finding. Confirmed the hard way this session: a
  Vocabulary-v2 `trigger:` was briefly reported as silently ignored by
  `scope-budget` when the rule had fired all along, below the cut. Count the
  matches, or grep the whole output, before concluding something did not
  happen.

### Repository Layout (phase-55 W1)

`src/ros-launch-resolve/` (RFC-0060 layer 2: the resolver + `parser/`) lives
**in this repository as plain directories** — it used to be a submodule, and
the parser a submodule of that. Both were folded in by `git subtree` with
history; nano-ros pins this repo and builds
`cargo build -p ros-launch-resolve-cli` from the nested workspace.

It is still a **separate Cargo workspace**, listed in the root manifest's
`exclude`. That line is now the only thing keeping `[patch.crates-io]`
(`rclrs`, `rosidl_runtime_rs`) out of the resolver's dependency graph — the
submodule boundary that used to make the separation visible is gone. Never
add `src/ros-launch-resolve` to `members`. `just check-layer2-isolation`
(part of `just check`, plus a CI job on a runner with no ROS) fails if the
boundary breaks: no ROS crates in the graph, no ROS shared libraries linked,
and both launch frontends resolve with no ROS installed.

**`ros-launch-manifest` is a git dependency pinned by tag** (the repository was renamed `nano-ros-project/ros-contract` on 2026-12-23; its crates keep the `ros-launch-manifest-*` names, and GitHub redirects the old URL, but the manifests name the new one) (`v0.3.0`), not a
submodule — phase-55 W2. Layer 2 now has no submodules at all. **Three**
manifests name the tag and must move together:
`src/play_launch/Cargo.toml`, `src/ros-launch-resolve/Cargo.toml` and
`tests/Cargo.toml`. Naming the same tag is what makes cargo resolve ONE
instance; different revisions would give two same-named packages from
different sources, and `SystemModel` would become two incompatible types.

`tests/` is the one that drifts unnoticed — it sat at `v0.1.0` for five tags
because it is a separate workspace that uses the crate for one call
(`fixture_dir()`) and drives `play_launch` as a subprocess, so no types cross
the boundary and nothing fails to compile. The symptom is not an error but
silent staleness. **Bump all three, and commit the lockfiles**: a clean clone
builds from the lock, and `--locked` fails against the old revision. Use
`just bump-manifest <tag>` — it validates the tag on the remote BEFORE editing
anything, rewrites all three manifests, refreshes all three lockfiles (the ROOT
one via `just build-rust`, since bare cargo cannot resolve the colcon-generated
ROS message crates), and then VERIFIES that each lock names exactly one
revision and that it is the requested one. It deliberately does not commit, and
it names the two kinds of ambient lockfile churn (`[[patch.unused]]`, ROS
message crate versions) that a bump picks up but does not own.

There is no vendored copy in-tree any more. `src/ros-launch-resolve/
third-party/ros-launch-manifest/` was deleted (phase 60) — nothing built from
it, it had drifted from the compiled tag, and it was consulted during design
work as if it were authoritative. Read the real thing at the pinned tag, or in
`~/.cargo/git/checkouts/` where cargo already keeps it.

Its `tests/fixtures` are reached through
`ros_launch_manifest_check::fixture_dir()` (the crate's `testdata` feature),
never a relative path — a git dependency is checked out under
`~/.cargo/git/checkouts/` where no consumer can name it.

Building layer 2 in-tree inherits this repo's colcon-generated
`.cargo/config.toml` (cargo's config walk ignores workspace boundaries), which
shows up as harmless `[[patch.unused]]` churn in
`src/ros-launch-resolve/Cargo.lock`. Discard it; run the gate with
`--standalone` for a clean-clone-equivalent check.

### Submodules

Five submodules, all owned by us: `nano-ros-project/play_launch_container`,
`nano-ros-project/play_launch_msgs` and `nano-ros-project/rcl_interception_sys`
(our own), and `jerry73204/ros2_rust` and `jerry73204/rosidl_runtime_rs`
(forks of `ros2-rust/*` carrying our patches on branch `play_launch`). Every
one forbids merge commits, force-pushes and deleting its tracking branch.
Two rules, in order.

**1. Push the submodule commit BEFORE the superproject pins it, on the
submodule's tracking branch.** Each submodule names its tracking branch in
`.gitmodules` (`branch =`), and `just check-submodule-pins` (a CI step)
fails when a pin is not on it: a commit on a pull-request branch disappears
when that PR is squashed or rebased and its branch deleted. So the order is
merge in the submodule, then pin the merged commit. A pin naming
an unpushed commit is a repository that only builds on the machine that made
it: every clone and every CI run fails at
`git submodule update` with `reference is not a tree`, and the superproject
commit that introduced it has to be rewritten or reverted, because a pin cannot
point at nothing. Order is: commit in the submodule, push it, *then* stage the
new pointer in the superproject and push that.

Verify before pinning — a commit is pushed when a remote branch contains it:

```bash
git submodule foreach --quiet 'git fetch -q origin; sha=$(git rev-parse HEAD);
  git branch -r --contains $sha | grep -q . \
    && echo "$name  $sha  pushed" \
    || echo "$name  $sha  *** NOT PUSHED — do not pin ***"'
```

**We own every one of these repos, so a fast-forward push to the tracking
branch is ours to make** — no PR round-trip. The tracking branch is not always
`main`: `src/vendor/ros2_rust` tracks `origin/play_launch`, and
`rosidl_runtime_rs` carries a `play_launch` branch too. Check what the checkout
is actually on before pushing, and fast-forward only — a force-push to a branch
an older superproject commit pins breaks that commit's build forever.

**2. `just check-submodules` refuses; it never updates.** It reads column 1 of
`git submodule status` (`+` different commit, `-` uninitialized, `U`
conflicted) and gates `build` and `build-cpp`. It deliberately does NOT run
`git submodule update`, because that would discard work in a submodule someone
is mid-edit on — a worse failure than the one it prevents. Updating is always
an explicit, human `git submodule update --init --recursive`.
`SKIP_SUBMODULE_CHECK=1` when a mismatch is intentional.

The check exists because a stale submodule fails *quietly*: it builds, it
installs, and the binary is simply a commit behind, so a feature the Rust side
depends on is absent and the tests exercising it fail with ordinary-looking
assertions pointing anywhere but at the cause. Five phase-64 `load_policy`
tests were misread as a defect on `main` this way — `git pull` had moved the
`play_launch_container` pin onto the private-control-channel commit and the
local checkout stayed one behind. Worse, the wrong conclusion survived a check
that looked rigorous: stashing local changes and re-running "at baseline"
reproduced the same failures, which read as proof they were pre-existing. It
only proved the submodule was stale in both states. **A comparison is only as
good as the thing held constant.** Same family as issue #0020 (a stale pip
install shadowing the real one) and #0015 (a capability dropped by a rebuild):
the artifact looks right and behaves wrong.

### Process Management
- **NEVER** `kill -9` individual processes — kill the process group (PGID):
  ```bash
  PGID=$(ps -o pgid= -p $PID | tr -d ' '); kill -TERM -$PGID; sleep 2; kill -9 -$PGID
  ```
- Use `just kill-orphans` to clean up stray ROS processes

### Logging
- `error!`: unrecoverable | `warn!`: recoverable | `info!`: user-facing | `debug!`: technical
- Default `RUST_LOG=play_launch=info`. Enable debug: `RUST_LOG=play_launch=debug`
- **`info!` is only for end-users** — never promote `debug!` to `info!` just to make tests pass. Use `RUST_LOG` to control log visibility in tests instead (e.g. `cmd.env("RUST_LOG", "play_launch=debug")`)

## PyO3 and ROS2 Gotchas

- **Module functions**: use `module.getattr("fn")?.call0()?` (not `call_method0`)
- **launch_ros properties**: `target_container.expanded_node_namespace` (not a method call)
- **Node names**: check for leading `/` before prepending namespace to avoid `//`
- **SomeSubstitutionsType params**: accept `PyObject`, convert via `utils::pyobject_to_string()` — handles strings, substitutions, and lists
- **YAML substitutions**: always use `load_and_resolve_param_file()` (not raw `read_to_string`) to resolve `$(var ...)` and convert types

## Testing

```bash
just test              # Parser unit (371) + scope (9) + fast integration (6), ~3s
just test-all          # Everything: unit + all integration + cross-parser parity
just test-parity       # Cross-parser parity gates alone (Rust vs Python SystemModel)
just test-stock-parity # Against stock `ros2 launch` itself, spawning nothing (tests/stock_parity/)
just test-unit         # Parser unit tests only
just test-cpp          # Container C++ unit tests (control-channel JSON codec)
just test-integration  # All integration tests (simple + Autoware)
just test-ir           # Parser IR suite (--features ir, 43 tests; run by test-all)
just compare-scopes <pkg> <launch> [args...]    # Cross-parser scope comparison
play_launch context system_model.yaml --tree    # Launch tree inspection
```

Two crates: parser unit tests (`src/play_launch_parser/`) and integration tests (`tests/`, excluded from workspace). Integration tests use `ManagedProcess` RAII guard (`tests/src/process.rs`) for guaranteed cleanup via `setsid()` + `PR_SET_PDEATHSIG` + PGID kill on Drop.

**DDS isolation**: `play_launch_cmd()` in `tests/src/fixtures.rs` assigns a `ROS_DOMAIN_ID` per invocation that no other running test holds: `next_domain_id()` claims it with an exclusive `flock` on `tmp/ros_domains/<id>.lock`, released by the kernel when the test process exits. It used to hash PID + counter into 232 slots unclaimed, which with ~16 concurrent tests shares a domain roughly 40% of the time; the Health page's foreign-node check found it (another test's `play_launch` on its domain), and on its next run found `runtime_enforcement.rs` still choosing `pid % 200 + 30` for itself. A suite that builds its own `Command` must still take its domain from `next_domain_id()`.

Test workspaces: `tests/fixtures/{autoware,simple_test,sequential_loading,concurrent_loading,container_events,parallel_loading,rt_workspace}/` — 4 of them (`autoware`, `simple_test`, `container_events`, `rt_workspace`) have a `just compare-dumps` recipe (model-based parser parity, self-contained — resolves both parsers itself; Phase 47.B5 removed the `dump-rust`/`dump-python`/`dump-both`/`compare-dumps-record` record.json-based recipes). **`just test-all` runs the parity gates** (`just test-parity`), because a gate
nobody runs is a gate that rots: in that state one of them found #0021 — the
Rust parser gave a composable node the CONTAINER's namespace where ROS 2 gives
it the launch context's — a defect that had changed the RUNNING topology of a
144-node stack and had survived every automated check in the repo. Each fixture
is guarded separately and reports `SKIP: parity/<name>: <reason>` (repeated in
the final skipped-test report, since parity runs first and would otherwise
scroll past), so an Autoware-less machine gets a visible skip rather than a red
gate. `rt_workspace` is a real colcon workspace (`rt_demo` package) exercising RT scheduling + contract shipping; tests in `tests/tests/rt_workspace.rs` (excluded from `just test`, run by `just test-all`). **`just test-all` now builds `rt_workspace` and `io_stress` itself**, because a guarded test that skips still reports as PASSED — 27 of 108 integration tests were silently skipping on unbuilt fixtures, concealing 4 real failures. `test-all` also prints a "Silently-skipped tests" summary so a guard that starts always-skipping is visible rather than green.

## Key Recent Changes

- **2026-12-23**: **How often an endpoint is created, judged at run time**
  (ros-contract register K36, #66). A contract's `count` (absent: 1) and `created`
  (`init`, the default: exactly `count` by the node's first spin;
  `deferred`: at most `count` in all) are counted from the interceptor's
  publisher and subscription inits, keyed by the creating node
  (`runtime_enforcement/creation.rs`), and servers and clients from
  `ServiceServerInit`/`ServiceClientInit` (#69): `endpoint-count-runtime` (error) for
  an over-count, an `init` under-count at the first spin, and an `init`
  instance created after it. Each subscription instance keeps its own
  outage and loss monitors, named `(instance i)` where `count > 1`. Two
  things a later change must keep: a node's first spin is the interceptor's
  `FirstSpin`, sent the first time a wait set holds one of THAT node's
  subscriptions, clients or services (`play_launch_interception/src/spin.rs`),
  never any wait in the process, since a tf listener or a container's
  executor waits while the node is still being built
  (`endpoint_count.rs`'s tf case fails when it is any wait); and a node
  never seen to spin that way is `endpoint-count-unverified` (log only),
  never passed. Found on the way: `model_builder::fqn` joined a contract's
  absolute node key to its scope's namespace (`//k36_gate`), so the model
  path's endpoint bounds for such a key matched no endpoint ref.

- **2026-12-23**: **Best cases, reservations and clusters in the
  response-time analysis** (#0128, #0129, #0134, #0138; #0127 and #0130
  progress). `ros-launch-rt-engine` carries a best case beside the worst
  (`Callback::best`, `Verdict::best`; 0 where nothing states one), and
  `response-jitter` / `chain-response-jitter` judge `max_jitter` on the
  spread. `cluster::global_fp` (Bertogna-Cirinei) and `cluster::global_edf`
  (GFB density test) analyse several CPUs; `sched_rta` gives reserved nodes
  a response time in their partition (probe fact
  `reservation_partition_cpus`, or `terms.reservation_partition`) and
  charges each reservation to the fixed-priority threads. `global_fp` waits
  for #0137 to be reached from a plan. `terms.parameter_services` counts
  each node's parameter services. `read-wait-unknown` is a warning naming
  the total a lower bound where a chain fits. A reserved node's later
  threads are given their `SCHED_FIFO` for 15 s after the apply
  (`settle_reservation`). Four things a later change must keep: a missing
  best case is 0, which only loosens a jitter verdict; `window()` refuses a
  load of the whole CPU with anything more at once (else it stepped a
  nanosecond at a time towards the horizon) and treats its step backstop as
  no bound; `tests/bounded.rs` pins the single-callback bound to the
  textbook busy period on 1944 systems, so a change to the window
  arithmetic is checked against a second computation; and `just
  mutants-engine` must run its copies outside the repository, since one
  under `tmp/` shares colcon's target directory and gives meaningless
  results (the first run did).

- **2026-12-22**: **ros-contract v0.3.65: a reaction no fault starts, and the
  earliest route's two short bounds** (ros-contract #71, #79, K46; issue 0140).
  `reaction-unreachable` refuses a reaction path released by the input it
  reacts to when only the node's clock notices that input's silence
  (`mechanism: application`, `on:` omission or loss), and a timer path that
  does not read a `sampled: true` input; `manifest_loader::reaction_facts`
  computes ros-contract's `ReactionFacts` after the platform file is folded in, and
  `unreachable_why` names which reason applies. The reaction walk drops such
  a path where the fault is on its input, and charges a timer path named as
  the reaction its tick past the guard too. Both route searches
  (`critical_path_with`, `loop_route`) go through `longest_or_first`, ros-contract
  derive's rule: a vertex has a FIRST and a LAST instant, a read through a
  cache (or a hop no declared path accounts for) counts from the writer's
  LAST, and an input published inside the scope is charged its link
  (`ScopeSubgraph::source_delay`). The in-tree contracts this refused were
  fixed in what they claim, not only in the contract: `rt_av_demo`'s
  `brake_controller` gained the watchdog timer its contract implied (`just
  fault-detector` stops the detector's output and checks the brake within
  60-90 ms), and the Autoware MRM reactions are their nodes' 10 Hz timers with
  the tick taken out of `max_latency`. Two things a later change must keep:
  a timer path's tick is charged by the walk, so a `max_latency` must not
  fold it in again; and derive's five route tests are copied into
  `manifest_graph::longest_or_first_tests` with derive's answers, so a
  change to either search moves both.

- **2026-12-21**: **Real-time composables run by rank** (W6 of
  `docs/design/linux-guarantee-chain.md`, section 12). `RankedExecutor` in
  `play_launch_container` runs the most urgent ready callback and looks again
  after each one; `execution/callback_order.rs` writes the order
  (`callback_ranks.tsv`, `PLAY_LAUNCH_CALLBACK_RANKS`) from
  `ros/callback_ranks.rs`, which `check --explain` reads too, so each callback
  has a response time of its own. `realtime.executor: stock` turns it off. Four
  things a later change must keep: the executor yields to threads of its own
  priority before each look, or the middleware's receiving thread cannot
  deliver while it is busy, but never yields under `SCHED_DEADLINE`, where that
  gives up the budget; `cancel()` clears `spinning` on Humble and Jazzy and sets
  `cancel_requested_` on Rolling; an override that states only a `budget`
  schedules nothing (`SchedPlan::from_model`), since read as `SCHED_OTHER` it
  made `strict` pick `isolated` and took the composable off its container's
  real-time thread; and a change to the executor is built and tested on
  every distribution we ship, not on Humble alone.

- **2026-12-21**: **Response times before a run** (W5 of
  `docs/design/linux-guarantee-chain.md`, #0124, #0130).
  `check --explain [--host <file>]...` prints how long each real-time callback
  and event chain can take; rules `response-time`, `chain-response-time`
  (warnings: an upper bound past a limit proves nothing missed). The arithmetic
  is `src/ros-launch-resolve/rt-engine` (`ros-launch-rt-engine`: no ROS, no
  Linux, no sibling crate; nano-ros's engine joins it later),
  the tasks `ros/sched_rta.rs`, the host `ros/host_terms.rs`. Five things a
  later change must keep: a chain's missing facts come from every branch its
  total was decided over (`CriticalPath::decided`), since the search reads an
  unstated step as 0 and its branch then loses (#0139); a missing fact gives `NOT BOUNDED` with the fact
  named, never a number, and no kernel without PREEMPT_RT gives a bound; a
  callback that follows another on the same CPU is counted by what releases
  the first (by lateness alone the two raise each other without end at 80%
  load); a new term goes into `tests/attack.rs` with a check that leaving it out
  is noticed; and `just bound` in `examples/rt_av_demo` compares with real
  nodes, reading the premise monitors first, since its first run was late by
  a `printf` that waited 692 ms for the disk and not by the analysis.

- **2026-12-21**: **The contract is judged on a thread of its own** (W4 of
  `docs/design/linux-guarantee-chain.md`, #0136). `interception/monitor.rs`
  is the only reader of the children's rings: every 10 ms it feeds the
  `RuleEngine` and passes each event on to `run_interception_task`, which
  counts and writes as before. With a real-time plan it is `SCHED_FIFO` above
  every real-time node (`commands/up.rs::schedule_monitor`, the helper's
  `ApplyOwnThread`), on CPUs they leave free, and limited to 2 ms of CPU time
  a period. `interception/monitor.json` has the longest wait; Health
  `monitor_late`, `monitor_not_scheduled`. Four things a later change must
  keep: this thread waits for no ordinary one, so the engine writes no file,
  logs nothing itself (`runtime_enforcement/sink.rs`; never a `warn!` in the
  engine) and takes no lock it could block on; a full queue drops the event
  from the statistics and counts it, after it was judged; silence is judged
  only after every ring was read, and only up to the time that sweep began
  (`tick(began)`), or an unread event reads as silence; and the thread's
  process counts as planned in `cpu_watch`.

- **2026-12-21**: **Real-time CPUs and callbacks are watched** (W2 of
  `docs/design/linux-guarantee-chain.md`).
  `src/play_launch_bpf_helper` (standalone crate, needs clang, built into
  `install/` by `just build-bpf-helper`) attaches one program to
  `sched_switch`; `execution/cpu_watch.rs` tells it the planned processes and
  reads totals every 5 s: Health `rt_foreign_thread`, `rt_displaced`,
  `rt_cpus.json`. Four things a later change must keep: the helper drops
  `CAP_BPF` and `CAP_PERFMON` before it answers, so its maps must stay
  memory-mapped arrays (5.15 refuses every `bpf(2)` call without the
  capability); it takes no program and gives out no names;
  `play_launch setcap` grants it only with `--watch-cpus`; and a process is
  judged one reading late, since a node runs before its schedule, and so its
  place in the plan, is set. The cost per switch is in the design document:
  measure again after a change to `watch.bpf.c`.
  Callbacks: the interceptor hooks `rcl_wait` and `rcl_timer_call`
  (`play_launch_interception/src/jobs.rs`) and sends one `JobEnd` per callback
  in the processes `PLAY_LAUNCH_INTERCEPTION_JOBS` names, the real-time ones;
  `interception/jobs.rs` totals them into `interception/callbacks.json` and
  Health `rt_budget_exceeded`, `rt_callback_blocked`. A stated `budget` is now
  on a fixed-priority task in the model too, where it schedules nothing. A
  process whose wait set several threads wait on is marked, since its threads
  block on the executor's lock between callbacks.

- **2026-12-21**: **The host is read, and real-time memory is locked** (W1 of
  `docs/design/linux-guarantee-chain.md`). `execution/host_model.rs` probes
  `/proc` and `/sys` at launch when the plan has a real-time node
  (`play_log/<run>/host_model.json`, Health `rt_host`, `verify`).
  `src/play_launch_memlock` is a preload library that calls `mlockall` before
  `main()`, since an exec drops a lock; `execution/memory_lock.rs` injects it
  last in `LD_PRELOAD`, and the audit reads it back (`rt_memory_not_locked`)
  and counts disk faults (`rt_disk_fault`). `check --explain` lists the
  premises (`ros/premises.rs`). Three things a later change must keep:
  `realtime.lock_memory: auto` locks only under an UNLIMITED memlock limit,
  because `MCL_FUTURE` under a finite one makes a node's own `mmap` fail (the
  demo talker aborts at 100 MB); a container's variable is a list of node
  names, not `all`, since every composable it forks inherits it; and a premise
  that gains a mechanism or a monitor moves class in `premises.rs` and in the
  ledger in the same commit.

- **2026-12-21**: **The kernel is asked, not the helper** (W0 of
  `docs/design/linux-guarantee-chain.md`). `apply_sched` reads every thread
  back (`sched::deviations`) and a difference is `NotHeld`, a failed apply;
  it enters each planned process in `execution::sched_audit`, which the
  Health task compares every 5 s (`sched_changed`, `sched_not_applied`).
  Both helpers act only for the caller's own processes (`ipc::caller`,
  #0135). The first read-back found #0137: a run is built from the model,
  whose `TaskPlatformSpec` has no field for `nice`, a multi-CPU `cpus` or
  `uclamp`, so those overrides never reached a launch; they are now
  `sched:not-carried`, an error under `strict`. Two things a later change
  must keep: `deviations` mirrors `apply_to_tid` and `apply_reservation`
  (what is not set is not compared), so a new knob goes in both; and a
  scheduling test ends at the kernel, since the tests of these overrides
  stopped at `ResolvedTask.posix`, the type that was dropped.

- **2026-12-21**: **A guarantees ledger for Linux**
  (`docs/design/linux-guarantees.toml`, page `docs/guide/guarantees.md`).
  ros-contract's `docs/design/guarantees.toml` is the shared ledger, and one cell of
  it speaks for nano-ros and play_launch together. Ours gives the Linux
  verdict for each of ros-contract's properties, under ros-contract's ids, plus host
  properties ros-contract has no row for (`H2` CPU partition, `H4` memory limits,
  `H5` crash containment; the other four became ros-contract's P19-P22 in v0.3.64). `scripts/linux_guarantees.py` reads both, at the PINNED tag,
  and generates the page; `just check-guarantees` (in `just check`) gates
  it, `just gen-guarantees` rewrites it. Three things a later change must
  keep: titles, `lean` cells and evidence ros-contract already cites are merged from
  ros-contract, never copied here; a cell that contradicts an ros-contract `done` needs
  `disputes_rlm` (none today); and `issues` lists
  open GitHub issues (read with `gh`), so closing one fails the check until
  the cell is read again. A change that closes or opens a gap (a new monitor, a rule, an
  enforcement mode) updates its cell in the same commit.

- **2026-12-19**: **Back steps through the web UI** (`web/assets/js/router.js`).
  Every change a user makes to what a page shows is one history entry:
  the page, a selection (a member, a graph element, a launch-tree scope or
  node), a panel opening or closing, a graph box or launch-tree scope
  expanded or collapsed. The whole state rides in `history.state`; the
  hash keeps what a link needs (`#/graph/topic:/x`, `#/launch-tree/scope:3`).
  The graph's collapsed boxes are a store signal (`graphCollapsed`) for it,
  and a group's Expand/Collapse button reads it rather than a flag copied
  at selection. Two things a later change must keep: changes within 600 ms
  of the last pushed one replace it (a jump expands, selects and opens in
  one step; a touch tap opens the sheet 350 ms after selecting), and a
  popstate sets `lastKey` before restoring, so a restore pushes nothing.
  `graph_endpoints.rs` checks node -> topic -> Back -> Back -> Forward and
  a collapse undone by Back.

- **2026-12-19**: **The run-time monitors of ros-contract v0.3.55** (registers K38,
  K39; issues #0125, #0131). `outages-runtime`: `OutageMonitor` counts
  outage episodes (`check_episode`): one starts where a gap between
  on-time takes passes the topic's nominal gap
  (`consequence::outage_nominal_gap_ms` over the producing timers of the
  whole tree, `view::model_timer_producers`), once per gap, and more than
  `max` in a half-open window of `in` is a violation; `outages-unverified`
  (log only) without a jitter or `max_latency`. ros-contract's `k39-*` traces run
  in `rlm_trace_conformance`. `source-latency-runtime` times a publish at
  an origin against its stamp on the wall clock (the engine's
  `realtime_offset_ns`); no stamp, or one more than an hour off
  (`use_sim_time`), is `source-latency-unverified` (log only). Two things
  a later change must keep: the episode clock accrues whenever the
  publisher is expected, whether or not `max_outage` is stated; and an
  external topic's `source_latency` is not monitored (#0131 open).

- **2026-12-19**: **Earliest routes** (ros-contract v0.3.54, autoware-contract #119).
  An event chain's `route: earliest` judges its bounds on the route that
  delivers first. `manifest_graph::critical_path`, `critical_path_with` and
  `loop_route` take a `ChainRoute`: `replaces` picks the later arrival on
  a latest route and at a `sync:` path (`synchronises`), the earlier one on
  an earliest route, at every vertex, at a source (start vs. arrival) and
  over the ends; the route set is unchanged.
  `check_scope_path_critical_path` reads `PathDecl::chain_route()` and
  emits `chain-latest-route` (info) with the latest route beside an
  earliest verdict; `path-exclusion` walks the selected route;
  `model_builder` lowers `route` so ros-contract's `resolve_chains` ranks the
  same route; `ScopePathView::earliest` makes `check_max_latency` judge
  only the first output per input stamp (`chain_first_out`, the last
  `EARLIEST_STAMPS_KEPT` = 256 stamps). Without the key every verdict is
  unchanged (Autoware 2.1.0 with the deployment's hop arguments: 1/53/28
  and 1/29/20). With `route: earliest` and 100 ms on
  `velocity_limit_to_trajectory`, the chain is judged on velocity_smoother
  -> planning_validator, 85 ms (50 ms wait for the smoother's 20 Hz
  derived trigger + 15 + 10 hop + 10), and the 310 ms behavior path
  planner route is reported as info.

- **2026-12-19**: **Deployment link bounds, lazy lets, deviations under a
  dropped item** (ros-contract v0.3.53). `links.<l>.max_transport` reads the launch
  tree like any duration (ros-contract `LinkDecl::max_transport` is now
  `Option<Bound>`; `model_builder::link_contract` charges 0 for an
  unresolved one, which the value rules already report). ros-contract's
  `filter_manifest` records what each `if:`/`unless:` drops in
  `Manifest::undeclared` (event chains and node paths included);
  `contract_values::parse_scope_instance` reports
  `Resolution::errors_where(|p| !kept.undeclared_at(p))`, so a value under a
  dropped item is not read and a `let:` entry is an error only where a kept
  value reads it (`a_let_read_only_by_a_dropped_chain_is_not_evaluated`).
  `acknowledge::apply` skips `deviation-stale` for an entry whose `at` is
  undeclared in every scope of its contract
  (`an_entry_under_an_undeclared_item_is_not_stale`). On the Autoware 2.1.0
  contracts, planning_simulator goes from 2 errors / 31 warnings to 1 / 29
  (the scan-period let and the two lidar_to_control_cmd deviations);
  autoware.launch.xml is unchanged (1 / 53 / 28 deviated, the chain still
  judged at 449.52 ms).

- **2026-12-19**: **The graph view, rewritten** (phase 108,
  `docs/roadmap/phase-108-graph-view-v2.md`). `/api/graph` is version 2,
  node-centred (`ros/graph_builder.rs`: `read_graph` is the one rcl read,
  `assemble` is pure and unit-tested): each node's six endpoint lists equal
  `ros2 node info --include-hidden`, which they did not (an unnamed node
  listed nothing, actions showed as their `_action/*` parts, no service had
  a server or client), and `tests/tests/graph_endpoints.rs` compares them
  on every node of `graph_endpoints.launch.xml`. Hidden and infra names are
  flags, filtered on the page. Each node is matched to its member: the FQN
  map, then the interceptor's (process, node) pairs, then one unnamed member
  and one unclaimed node in a namespace (`match_members`); traffic is the
  Entities rows joined per (node, topic, direction). The node Topics tab,
  `/api/nodes/<id>/topics` (`GraphSnapshot::node_slice`) and the node
  cards' counts read the same snapshot. The page (`graph-model.js` scene,
  `graph-layout.js` ELK with fixed-side ports and its own edge routes,
  `GraphView.js` draws with Cytoscape as a preset) shows namespace boxes,
  container boxes holding their composables, ports, a vertex per topic,
  member state and traffic. Three things a later change must keep: an
  unnamed node's FQN-map entry is its launch key, not a ROS name, so it
  never counts as matched by name (and the parameter calls resolve it,
  `web::handlers::unnamed_fqn`); tf2_ros's `transform_listener_impl_<hex>`
  nodes (`is_helper`) are never a member's node, or a process that has one
  is ambiguous and its real node goes unmatched; and a `take_deficit` flag
  does not colour an edge or a topic (on Autoware it coloured most of them).
  The `cytoscape-expand-collapse` extension is gone; collapse is the scene's.
  Tests: `graph_endpoints.rs` also compares each topic's endpoints with
  `ros2 topic info -v`, checks traffic in a run with interception on, and
  opens the page in headless Chrome (`tests/web/graph_render.mjs`, which
  starts Chrome with no D-Bus: on a desktop session it otherwise waits out
  D-Bus's 25 s reply timeout before its first request); the scene, layout
  and node-card counts have `node --test` unit tests in `tests/web/`, run
  by `just check-web-ui`.

- **2026-12-19**: **Feedback loops** (ros-contract v0.3.52, ros-contract
  `docs/design/feedback-loops.md`, reviewed by nros 142 as RFC-0155's
  owner). An event chain whose one input topic is its one output is a
  feedback loop; `max_latency` bounds the time from a publication of the
  topic to the first later one that depends on it or on a newer one (the
  immediate-forward reading, which holds through a `latest` read's
  overwrite). Static: `manifest_graph::loop_route` splits the paths that
  publish the topic into a start (the stimulus, charged 0) and an end, so
  the route runs once around with sampled reads as hops (fewest kept), the
  same rule as ros-contract derive's `loop_path`;
  `a_feedback_loop_takes_the_same_route_in_both_derivations` pins the
  parity on `contract_feedback_loop` (152 ms). A loop of triggering hops
  alone is an algebraic loop: `causal-dag` names it, the loop chain is
  `chain-unrouted` naming the cycle (`loop_unrouted`), and the scheduler
  warns that it ranks the chain by nothing (derive's
  `SkippedChain::cycles`; it used to log a count at `debug!`). Fixture
  `contract_algebraic_loop`. Run time: the data-age tracker records a loop
  sample where an origin returns to a topic it passed (`chains.rs`,
  `Origin::path_ns`, `ChainSnapshot::loops`), and at the end of a run
  `RuleEngine::judge_loops` judges each loop chain: `loop-latency-runtime`
  on carried stamps, `latency-unverified` (log only) where a sampled hop
  made the sample an estimate. Two things a later change must keep: a loop
  chain is kept off the stamp-based chain monitors
  (`ScopePathView::is_loop`), since every publish on its topic is both an
  input and an output; and a chain with equal ends used to be a degenerate
  one-vertex route, so a test that wants a one-boundary chain now starts
  at a cache the timer reads (`index_with_two_independent_chains`).

- **2026-12-18**: **A path names the sampled inputs it reads, and a
  chain's stimulus costs the scheduler nothing** (ros-contract v0.3.50; design
  issue 65 and ros-launch-manifest#18, decided with nano-ros RFC-0155 D15;
  autoware-contract #31, #120). `paths.<p>.reads: [<sub>]` lands a sampled
  input on the paths that read it (ros-contract `paths_reading`; else the node's
  timer paths, as before), in `critical_path`'s sources and sampled edges
  and in the reaction walk (`reading_paths`). The read waits for the
  reader's next release, `GlobalDataflowGraph::read_wait_ms` over ros-contract's
  `consequence::read_wait_ms`: a timer's period plus jitter (its vertex
  cost, as before), or an input-triggered reader's trigger gap, charged on
  the edge (`waits`) or at the route's start (`ScopeSubgraph::start_wait`)
  and counted in the sampling cost; unknown is `read-wait-unknown` (info),
  never zero. The graph carries `topic_rate_hz` (derived, else written)
  for it. A source that arrives at no cost now joins the route (`>=`), so
  a chain's route names its stimulus, as ros-contract's `derive` does. The model
  carries `PathContract::reads`. The scheduler side: ros-contract marks the stimulus
  `ElementRole::Stimulus`, which `chain_feasibility` skips, so
  `sched:chain-infeasible` and "feasible ON INCOMPLETE EVIDENCE" no longer
  count it, and the ranking is unchanged. Fixture `contract_chain_reads`.
  A sampled subscription that also triggers a path (an rclcpp callback
  that stores the message; ros-contract's `sampled-triggering`, a warning) is two
  facts: the triggered path runs once per message and counts as any
  triggered path does (rate derivation, ranking), and the paths that read
  the cache take the data on, so the reaction walk follows both
  (`from_topic_walk`; fixture `contract_reaction_store`). On the nominal
  route too (ros-contract v0.3.51, RFC-0155 D3 as amended): `build_path_graph_with`
  makes a sampled edge's triggered consumers ordinary triggering hops in
  every search and adds the reads only in the sampled one, the same as ros-contract
  derive's `build_path_graph`; `a_storing_path_takes_the_same_route_in_both_derivations`
  pins the parity on `contract_chain_store_route`. So `sampled: true` on a
  subscription that also triggers a path does not break a route's loop
  through that path. Mid-route reads in derive and intra-node state are
  ros-launch-manifest#20.

- **2026-12-18**: **An event chain starts at the publication of its
  input** (autoware-contract #86). A path that publishes a chain's input
  topic inside the chain's scope is its stimulus
  (`ScopeSubgraph::stimulus_paths`): `critical_path` charges it nothing,
  neither its timer's period nor its budget, and takes nothing upstream of
  it. It used to be charged `period + exec`, so the LiDAR `scan_to_cloud`
  chains read 100 ms of sampling and were reported structurally
  infeasible. A clock after the stimulus (a timer reading the data as
  `sampled: true`) is still charged. The scheduler side followed in ros-contract
  v0.3.50 (entry above). The route still names the stimulus first,
  charged 0. Fixture `contract_chain_stimulus`.

- **2026-12-18**: **`migrate` fails on a contract it leaves refused**
  (nano-ros #7043). After the passes, each migrated contract is parsed
  (`parse_manifest_str`); one that still does not parse is `error:
  <file>:<line>: <error>` and exit 2, with or without `--write`. The exit
  code is not taken from ros-contract's `Migration::skipped`, which also carries
  "rewritten, check this" notes; those stay warnings, now with a line
  where the key is found (`skip_line`, `manifest_loader::contract_line`).

- **2026-12-18**: **An event chain is routed between its ends, through
  the fewest sampled reads, or reported unrouted** (autoware-contract #46,
  #47). `critical_path` keeps only the path vertices between the chain's
  ends (`between_ends`) and cuts a cycle among them at a depth-first walk's
  back edges; it used to give up on any cycle in the scope. With no route
  over triggered hops it searches again with the sampled reads
  (`build_path_graph_with(.., true)`, a hop into a `state: true`
  subscriber landing on the reader's timer paths) over the routes with the
  fewest reads (`fewest_reads`, a 0-1 breadth-first search both ways).
  The walk a chain falls back to when it crosses a service call
  (`walk_chain`) prefers the fewest sampled hops too (`keep_by`); a
  hazard's reaction walk keeps the longest branch, unchanged. A chain
  neither routes is `chain-unrouted` (warning), and the bounds table no
  longer says `chain-latency` judged it (`ManifestIndex::unrouted_chains`).
  Autoware: `lidar_to_control_cmd` routes sensing -> perception ->
  planning -> control (1044 ms) instead of a 3617 ms walk through the
  system's state loops; the `system.*` chains fit.

- **2026-12-18**: **The reaction walk is linear, and a level is charged
  its own safe state's route** (autoware-contract #78, #32).
  `walk_reaction_at` enumerated every simple route to keep the longest, so
  a ladder of K diamonds cost 2^K and the Autoware planning_simulator
  check went past 40 minutes; with ros-contract v0.3.49 (7384b7c, rate derivation,
  same shape) it is 9 s. Each `(node, path, sampled, commanded)` state is
  walked once per walk (`Lap::paths`, `topics`, `services`), cycles are
  cut where first met, and the old 16-hop cap is gone. Two route rules:
  a ladder level is walked with the other levels' outputs excluded
  (`walk_level_at`, `other_levels`), so a path whose `safe_state` emits
  onto another level's output ends that branch; and once a path on the
  branch has commanded its safe state, no further sampling hop is taken.
  Autoware's `mrm_supervision_lost` went from a 3039 ms route through
  planning to handler -> emergency stop operator -> gate (180 ms).
  Fixture `contract_level_route`; `the_reaction_walk_is_linear_in_the_graph`
  (a timed source, so it covers ros-contract v0.3.49's rate derivation too).

- **2026-12-17**: **Transmission quality stated in time** (ros-contract v0.3.48,
  nano-ros #6880, register K35). A subscriber's `max_age` is gone: it
  split into `max_latency` (one hop, publish to take; a later take counts
  as lost) and `max_outage` (the longest time with no on-time take), and a
  topic's and an event chain's `drop` are gone for `max_outage`,
  `availability: { min, over }` and `topics.<t>.lossless`. Static: the
  merged-graph `drop-tightness` is `outage-tightness`
  (`check_scope_path_outage_tightness`, ros-contract's `judge_outage_hop` with the
  route latency charged from the hop's take to the end's); the FDTI's
  omission and loss read `max_outage` (only where the node evaluates it,
  `diagnostics` or `application`) and late reads `max_latency`;
  `lifespan-age`, `measure`'s `measured.ages` and `--emit
  diagnostics-params` read `max_latency`; `max-age-param` is
  `max-outage-param`; `check --against`'s silence margins time the gap
  between on-time takes. Run time (`runtime_enforcement/outage.rs`):
  `outage-runtime` and `availability-runtime` per subscription, from its
  CREATION (`SubscriptionInit`), the platform file's `discovery: {
  allowance }` widening the first interval only; `lossless-runtime`
  settles each publish per subscription (`drop.rs::LossMonitor`).
  `max-age-runtime`, `drop-rate-runtime`, `drop-consecutive-runtime` and
  the chain `drop` monitor are deleted. Three things a later change must
  keep: a take whose publish has not been read yet is held, and the
  monitor is advanced no further than it, so no outage is reported that a
  pending take ends; a take is on time with no `max_latency`, over a link
  whose clocks are not synced, or with no stamp (logged once as
  `max-latency-unverified`); and "the publisher is expected to send" (the
  current mode has a path publishing the topic) is not derivable from the
  model yet, so every subscriber is expected from creation and only the
  conformance traces drive `RuleEngine::set_expected`.

- **2026-12-10**: **Contract semantics: the first register fixes, and
  facts per target** (ros-contract v0.3.37; design ros-contract
  `docs/design/contract-semantics.md`, register K1, K2, K4, K9, K10, K11,
  K12). One computation of each consequence lives in ros-contract
  (`types::consequence`): the topic-rate derivation the resolver used to
  carry (`derive_topic_rates` now implements ros-contract's `RateGraph` over the
  merged index) and the sampling cost. The merged graph's
  `sync-feasibility` is the authoritative copy (the per-manifest one is
  dropped like `dangling-entity`) and reads derived rates, a written rate
  only where nothing derives one. A contract is platform-agnostic: what a
  run measured lives in the target's platform file under `measured:`
  (links, timer jitter, path response, data age), `check` says which target
  it judged for, links are judged per target (`link-unsourced` means
  unverified there, `link-measured-exceeds` is fact against design), and a
  measured timer jitter is folded over the contract's
  (`manifest_loader::fold_measured`). `measure` prints a `measured: { links
  }` fragment, raw and without a margin. At run time `drop` is the window
  bound it is defined as (`runtime_enforcement/drop.rs`: each publish
  settles per subscription as taken or lost by stamp, 1 s settle;
  `drop-rate-runtime` for N of W, `drop-consecutive-runtime` for a run),
  and `min_rate` is a gap bound, `1 / min_rate` plus the producing timer's
  release jitter, checked on every publish and on silence from `tick`; with
  no jitter stated it is unverified, logged once (`rate-unverified`), never
  a violation, since no constant may stand in for a missing fact. Two things
  a later change must keep: `drop-unmonitored` and `rate-unverified` are log
  lines, not violations, so `--enforce-rules strict` does not fail on an
  unverifiable bound; and a subscription is charged for loss only from its
  first take, since before that it may not have been matched.
  Also (ros-contract v0.3.38): `rate-hierarchy`, per scope and merged, reads a
  written topic rate only where the graph derives none, since a publisher's
  `min_rate` below the rate its own timer produces is a loose bound, not an
  error; a derived rate is judged by `min-rate-mismatch` and
  `derived-rate-hierarchy` (the merged rule now runs after the derivation).
  `drop-tightness` calls ros-contract's one clause set (`judge_drop_route`, with the
  union-bound sum). Register K13's monitors: `max-jitter-runtime`,
  `arrival-curve-runtime` (a token bucket, the most permissive curve among a
  topic's subscribers) and `dwell-runtime` (the ceiling only).
  `measure` also prints `measured.timers` (largest gap minus period), and
  the resolver's tests run ros-contract's conformance suite at the pinned tag
  (`resolve/tests/rlm_conformance.rs`). `check`'s terminal output re-runs
  ros-contract's per-manifest rules only for spans; findings the loader adds (a
  target's link judgement, a realization note) are appended, or they showed
  in `--format json` and the totals but not on the terminal.
  Also (ros-contract v0.3.39, lexical D6 and D10): every quantity reads one number
  (the YAML 1.2 float, so `1e3ms`, `.5ms`, `5.ms`), an optional ASCII
  space and a unit from rlx's table; micro is `u` (`µs` is refused naming
  `us`), a duration takes `min`/`h`, and a unit power is digits only. A
  `$(var <name>)` name is stock `launch`'s argument less whitespace, after
  exactly `$(var `, in every position (substitution, QoS, conditions,
  value expressions).
  Also (ros-contract v0.3.40, F1a and K13): ros-contract's conformance suite carries
  run-time cases, and `runtime_enforcement::tests::rlm_trace_conformance`
  feeds each trace to the engine, so a monitor that disagrees with ros-contract's
  definition fails here. A subscriber's `min_rate` is judged at the take
  (`sub-rate-runtime`, `sub-rate-unverified`) with ros-contract's
  `sub_rate_tolerance_ms` (timer jitter plus the link's measured
  transport, `LinkContract::measured_max_ms`), and an event chain's `miss`
  window by `timing::MissMonitor` (`miss-window-runtime`,
  `miss-consecutive-runtime`). Two things a later change must keep: a
  `miss` counts activations only from the chain's first matched output,
  since a chain that does not carry stamps would otherwise miss every
  time; and the loader's measured-timer fold is ros-contract's
  `Measured::fold_timers`, not a copy. ros-contract's `docs/design/audit.md` filed
  K14 to K33, several of them in this repository (K15, K17, K23, K28 to
  K31).
  Also (ros-contract v0.3.41, nano-ros #6232): `migrate` deletes a realization key
  a contract can no longer state (`fault_reaction.mechanism`, a
  supervision's `mechanism`/`early`/`resume`, a miss's `action`) and
  writes it into each `--platform <file>` (ros-contract's
  `merge_platform_entries`), else prints it; it used to only report
  them, leaving a contract that still did not parse.
  Also (F6, ros-contract register K15, K17, K23, K28, K29, K31): the runtime
  monitors judge each endpoint by its own declaration. A publish or take
  is matched to its declared endpoint through the node that created it
  (`handle_owner`, from `EndpointOwner`), and an undeclared endpoint is
  judged by nothing. An event chain whose outputs never carry an input's
  stamp logs `latency-unverified`. A guard with no stated detector logs
  `detection-unverified` instead of being judged against ten median
  gaps. `fault_reaction.within` is monitored (`reaction-within-runtime`).
  `dwell-runtime` is deleted: `dwell` is static-only on Linux, since no
  topic carries the system's mode. Supervision's observation period reads
  the derived topic rate. Two things a later change must keep: an
  endpoint whose owner is unknown falls back to the weakest bound on its
  topic, never another endpoint's tighter one; and `final-element-silent`
  still uses ten median gaps where no `on_silence.after` is stated.
  Also (ros-contract v0.3.42, registers K18 to K33): the root `version:` key is
  deprecated and stripped from every fixture; a contract's `min_latency`
  and a link's `clock` are deprecated. `measure` writes the platform
  file's `measured.paths` (`max`, `min`) and `measured.ages` (an age timed
  from the stamp's first publish in the run), the loader folds
  `measured.paths` (`fold_paths`, the best case `jitter-range` reads) and
  calls `judge_measured_on_target` (`path-measured-exceeds`,
  `age-measured-exceeds`), and the model's `meta.target` names the target
  whose facts were folded. The merged-graph `drop-tightness` composes
  counts and skips a route through a resampling path (K18). At run time an
  event chain's `drop` and a server's `min_interarrival` are monitored
  (K21), and a commanded topic with `on_silence.after` is judged against it
  (K27, a `final-element-silent` warning past it). Found on the way: three
  `events.jsonl` readers (`link_samples`, `silence_margins`, `measure`'s
  timers) parsed a nested `{"e":{...}}` shape the writer never produces
  (it writes flat lines tagged `"r":"e"`/`"r":"t"`), so on a real run
  `measure`'s links and timers and `check --against`'s silence margins
  read nothing, while their unit tests passed on samples in the same wrong
  shape. A reader of that file parses `interception::measure::Record`'s
  shape, and a test sample is checked against a real run's line.
  Also (ros-contract v0.3.43, K26 and K16): ros-contract's 4.3 defines every key the
  checker judges. The merged-graph `qos-match` refuses an offered
  `deadline` longer than the requested one, through ros-contract's
  `qos::period_mismatches` (which also carries the lease check), and
  the merged `rate-hierarchy` judges `max_rate` against the effective
  topic rate (derived, else written; `check_cross_scope_max_rate`), a
  publisher's only on a topic it publishes alone. A lower bound still
  reads a written rate only where nothing derives one. K16: a
  subscriber's `max_age` is no liveness bound; only a subscriber with a
  `fault_reaction` judges silence.
  Also (ros-contract v0.3.45, K34): `fault_reaction.reaction` may be a timer path
  (a watchdog). `reaction-unreachable`, `reaction-within` and the
  reaction walk's first hop all go through ros-contract's
  `consequence::reaction_start`/`reaction_hop_ms`: a polled reaction
  costs one period plus jitter on top of `max_latency`, inside `within`.
  ros-contract's condition cleanup keeps an `external:` service or action (the
  #0119 wrapper is gone), and `manifest_graph.rs` takes the route ends
  `derive/src/graph.rs` takes (#0116 in both).

- **2026-12-06**: **The phase 107 old spellings are refused** (phase 107
  R+1 and R+2 in one release, by decision, as S3's; ros-contract v0.3.36). Each is
  a parse error naming its replacement and `play_launch migrate`, so
  `check` exits 3 on one: `acknowledged:`, a subscriber's `state:` and
  `on_violation:`, a top-level `min_interarrival`, a timer's
  `param:`/`period_param:`, `drop.max_count`/`miss.tolerate`/
  `miss.consecutive`, a hazard's `detection`, `not_sharing`, a mode's
  `min_dwell`/`exit`/`advance`/`requires_lost`, and in a contract every
  realization key (`fault_reaction.mechanism`, `supervise.mechanism`/
  `early`/`resume`, `miss.action`, an input's `budget`/`budget_period`),
  which only the platform file's `realization:` states now. An old rule id
  in `deviations:` is `error[deviation-renamed]`; resolving
  `vehicle.braking` from the checker's bundle is
  `error[bundled-extension-refused]`. `timer-param` is deleted: it judged
  only the refused binding, and the read form (`rate: $(param p) Hz`)
  cannot disagree with its launch value (`contract_param_bind` now reads
  its timers, and its ranked plan moved because the slow timer reads 2 Hz
  where it had declared 1 Hz). Three things a later change must keep: the
  `contract_spelling_deprecated*`, `contract_s3_spellings` and `*_removed`
  fixtures stay on their old spellings on purpose (their tests check the
  refusal and that `migrate --write` reaches the current twin); tests that
  edit `contract_supervised`'s settle write the edited text through
  `write_supervised_contract`, which moves `mechanism`/`early`/`resume`
  into the copied platform file, so a refused `early` is reported as a
  platform-file parse failure (exit 1), not a refused contract (exit 3);
  and `check_spellings` and ros-contract's spelling helpers stay, idle, for the next
  rename, while `migrate` keeps every phase 107 rewrite for good. The
  2026-12-05 entry below describes release R, when these still read.

- **2026-12-05**: **Phase 107 release R: the standard's words, and
  realization in the platform file** (ros-contract v0.3.31-v0.3.35; design
  `docs/roadmap/phase-107-contract-layering.md`). New spellings read
  everywhere, old ones with one `deprecated-spelling` warning (now printing
  `DeprecatedSpelling::note` for a key that moves rather than renames):
  `fault_reaction:`, `deviations:`, `fdti`, `sampled: true`,
  `{ max, in, max_consecutive }`, `coupling_factors`,
  `arrival_curve.min_interarrival`, `dwell: { min, max }`, `transitions:`,
  `requires: [{ lost }]`, and `rate: $(param p) Hz`. Rule ids moved:
  `deviation-*` (were `ack-*`), `transition-target`/`transition-unwired`
  (were `mode-exit-*`/`mode-advance-unwired`); `check` prints
  `deviation[<rule>]` and `N deviated`, JSON `<deviations>`/`deviated`/
  `deviated_by`. Three things a later change must keep: the model and its
  Rust field names did not move (`on_violation`, `detection_ms`,
  `min_dwell`), so `model_builder::model_field` maps the new contract keys
  onto them and diagnostic paths name the NEW key; the platform file's
  `realization:` (`sched_loader::platform_realization`, carried in
  `ContractSources::realization`) is folded into each contract by
  `manifest_loader::fold_realization` right after `filter_manifest`, before
  any rule reads a mechanism, an `early`, a `resume` or a miss's action, and
  it runs with no platform file too so `realization-unstated` fires; and a
  fixture ships `vehicle.braking.rlx` in `rlm/` beside its contract, since
  resolving it from the checker's bundle warns
  `deprecated-bundled-extension` (a test that copies a fixture must copy
  `rlm/` too). `timer-param` judges only the deprecated `param:` binding,
  so `contract_param_bind` keeps it. One input's reservation (a
  subscriber's or server's `budget`/`budget_period`) moves to
  `realization.nodes.<n>.reservations.{sub,srv}.<e>: { budget, period }`
  (v0.3.35), NOT `overrides.<node>.budget`, which reserves the whole node
  with no period of its own; the fold fills the same model fields
  (`budget_ms`/`budget_period_ms`), which nano-ros reads per callback.

- **2026-12-03**: **A process's output reaches the screen as `ros2 launch`
  routes it** (#0112, ros-launch-manifest v0.3.30, pyexec C ABI 17, dump
  format 5). `NodeInstance::output` carries the action's `output` (`None`
  = `log`, and an explicit `log` is `None` too); `execution/screen.rs`
  applies launch's table (`log`: stderr; `screen`/`both`/`full`: both;
  `own_log`: neither) with `OVERRIDE_LAUNCH_PROCESS_OUTPUT` over it, read
  at RUN time, never at resolve (the Python dumper hides it from
  `ExecuteLocal` during the walk). Three things a later change must keep:
  the `out`/`err` files stay the record — a routed stream is a pipe whose
  drain thread writes the file FIRST, and an unrouted one is the file
  itself, as before; the console copy goes through ONE bounded writer that
  DROPS on overflow, so a console nobody reads never blocks a process; and
  the actor must drop the `Command` right after `spawn()` (it holds the
  pipes' write ends, so no drain sees EOF while it lives), and on a failed
  spawn `screen::settle` the drains before `spawn_failure_detail` reads
  `err`. `[<name>-<N>]` is fixed per member (a respawn keeps it); a
  container is named after the launch file's executable, not the
  replacement.

- **2026-11-19**: **A launch extension's substitution is performed**
  (#0099, pyexec C ABI 15). `$(name …)` that is none of `launch`'s own
  parses as `Substitution::Call` and is performed through
  `PythonBackend::perform_substitution`: pyexec loads the
  `launch.frontend.launch_extension` entry points as stock's
  `Parser.load_launch_extensions` does and runs the class the extension
  registered with `@expose_substitution` on the stand-ins
  (`extension_impl.rs`, `api::launch_extensions`). Three things a later
  change must keep: the registry is the module
  `_play_launch_launch_extensions`, outside `launch.*`, because
  `register_modules` rebuilds the stand-ins for every file while an
  extension module is imported, and its decorators run, once; an
  extension performs against stand-ins installed only when absent
  (`executor::ensure_mocks`, the `__play_launch_mock__` marker), never
  replaced under a walk in progress; and the arguments are performed in
  Rust and crossed as text with the exported `ContextState`, so a
  `perform` reading `context.launch_configurations` sees the caller's.
  `launch.substitution` (the base class's module) is a stand-in now.

- **2026-11-17**: **`<autoware_node>`, and an unknown tag is an error**
  (#0095). Autoware 2.1.0's launch action (`autoware_agnocast_wrapper`) is
  executed as upstream's `AutowareNode.execute` does
  (`actions/autoware_node.rs`), deciding a component or a process and then
  handing a `LoadComposableNodeAction` or a `NodeAction` to the paths
  `<load_composable_node>` and `<node>` already take. In a `.launch.py`,
  pyexec runs any `launch.Action` subclass's own `execute(context)` and
  walks what it returns (`visit.rs`), so the upstream class runs on the
  stand-ins. Three things a later change must keep: the Agnocast switch and
  the plugin resource are read through the context
  (`resolve_environment_variable`), since on Humble `<set_env>` writes the
  `os.environ` upstream reads; a tag outside the dispatched set and outside
  `traverser::delay::STOCK_FRONTEND_ACTIONS` is refused
  (`Unrecognized entity of the type`), while a stock action the parser does
  not implement stays dropped-and-recorded for `check`, so a new stock
  action belongs in that list, not in the refusal; and the stock-parity
  `awnode*` cases need the extension copy under the parser crate's
  `tests/fixtures/autoware_node/python` (with its `dist-info` entry point,
  which is how stock's XML frontend finds the tag), reached through each
  case's `ENV` file.

- **2026-11-17**: **How a launch ends matches `ros2 launch`** (#0084,
  #0090; ros-contract `NodeInstance::{sigterm_timeout, sigkill_timeout,
  shutdown_on_exit_codes}`, pyexec C ABI 14, Python dump format 4).
  Shutdown sends the group SIGINT, still staggered and still after leaving
  the ROS graph (2026-10-15), and each actor runs launch's ladder on its own
  process from that SIGINT (`process/stop.rs::stop_at_shutdown`): the
  action's `sigterm_timeout`, SIGTERM, its `sigkill_timeout`, SIGKILL, 5 s
  each by default. An `on_exit` FUNCTION is evaluated at parse time for
  every exit code (0..=255 and `-1..=-64`; `pyexec/src/api/exit_probe.rs`,
  `python/play_launch/dump/exit_probe.py`, one rule on both sides) and the
  codes it shuts down on ride on the model; the runner ends the launch on
  them and the actor does not respawn from that exit
  (`member_actor/exit_policy.rs`). Three things a later change must keep:
  a function that raises or answers differently on a second pass (state)
  is REFUSED with a warning, never half-recorded; a function that shuts down
  on every code is `on_exit: shutdown`, which wins over codes; and the
  timeouts follow launch's default, `LaunchConfiguration('sigterm_timeout',
  default=5)`, so a launch argument of that name reaches every process (a 5
  is recorded as absent). After every actor ends, what is left in the group
  is SIGTERMed then SIGKILLed (`pgid::stop_leftovers`), since a shell's
  background job ignores the SIGINT that replaced the group SIGTERM.

- **2026-11-17**: **Every mock substitution performs, through the engine**
  (#0086). `context.perform_substitution` calls `perform(context)` strictly,
  as `launch` does, so a mock substitution without one fails the whole file
  (`EnvironmentVariable` lacked it, and no Autoware 2.1.0 launch loaded). A
  mock's `perform` takes its value from the parser's own evaluator,
  `pyexec/src/api/utils.rs::resolve_with_engine`/`resolve_call` over
  `Substitution::resolve`, never a second implementation, so the Python and
  XML spellings of one substitution cannot disagree; a failure is
  `SubstitutionFailure`. A new mock substitution needs both.

- **2026-11-16**: **The S3 old spellings are refused** (phase 104 S3 R+1
  and R+2 in one release, by decision; ros-contract v0.3.27, model schema 6). Each
  is a `removed` field-table row naming its replacement and `migrate`, so
  `check` exits 3 on one; the consumer refuses the one the parser cannot
  see, a mode under a client's `reaction:` (`error[reaction-names-mode]`
  in `value_rules::call_spellings`). Gone with them: `Manifest::policy`,
  `Manifest::supervision` (the platform file's `supervision:` is the only
  source, `supervision::platform`), `Manifest::integrity_levels` (a scale
  is a profile, `extensions::integrity_scale`), a service's
  `max_transport` and the walk's `"service"` request-leg fallback (a
  client's leg is its link's), and any `max_transport` written on an
  endpoint. The model's `contracts.scope_paths` is `event_chains` and
  `OverrideTable::ScopePaths` is `EventChains` (old names read through
  serde aliases); `EarlyCheckContract::drop_mps` is gone. Two things a
  later change must keep: the parse helpers that read an old spelling
  (`spelled_key`, `note_spelling`) and the consumer's warning loop over
  `deprecated_spellings` stay for the next rename, idle; and `migrate`
  still rewrites every S3 spelling, for good.

- **2026-11-16**: **QoS enum values are checked** (issue #0083, ros-contract
  v0.3.26). `reliability`/`durability`/`history`/`liveliness` take a value
  from the ROS 2 set (`system_default`, `best_available` included) or
  exactly `$(var <arg>)` naming a contract arg, evaluated per scope; the
  match is ros-contract's `qos::compatible` in both layers, and an unknown value is
  never compatible. An args failure is `error[manifest-args]` (counted as a
  refused contract), not a `warn!` that dropped the file.
- **2026-11-17**: **What a process starts in and under matches `ros2
  launch`** (#0085, #0087, GitHub #27; ros-contract v0.3.28 `NodeInstance::{env_unset,
  launch_prefix, cwd}`, pyexec C ABI 12, Python dump format 3). Two rules a
  later change must keep: **an unset is not a missing key** — the overlay
  records `None`, and the spawn removes `env_unset` from what play_launch
  passes down BEFORE laying the launch file's `env` on top
  (`NodeCommandLine::to_command`); and **the prefix survives container
  replacement** — `launch_prefix` words go in front of argv in
  `to_cmdline`, after `--container-mode` swapped in `play_launch_container`,
  so the `cmdline` file shows them. Under `shell=true` the prefix is folded
  into the shell's command line at parse time (launch prepends before
  joining), so the record carries none. `tests/tests/process_spawn.rs` runs
  stock `ros2 launch` beside play_launch on the same fixtures and compares
  each process's environment and cwd; all six fail on the pre-fix binary.
  The dumper used to leave a launch file's `<set_env>`/`<unset_env>` in
  play_launch's own `os.environ`, reaching every process; it restores it.

- **2026-11-15**: **The S3 relocations** (phase 104, ros-contract v0.3.24 and
  v0.3.25; decisions in ros-contract `docs/design/grammar-revision/README.md`, after
  "S3 decisions"). `policy:` is deprecated for `check --deny <rule>`
  (`verbs/check.rs::deny`, run after `--strict` and before `acknowledged:`,
  so a denied finding cannot be acknowledged); a client names a link
  (`cli.<e>.link`, resolved into `max_transport` by ros-contract's `apply_links`, so
  no reader here changed) and a client's or a service's own `max_transport`
  is deprecated; `integrity_levels:` is deprecated for `use:` of a profile;
  `observes:` is `{ input, reached }` and `early.drop` is `early.decrease`,
  a quantity of any dimension (`EarlyCheck::speed_mps()` for the one the
  extension's derive can judge). The deprecation warnings for these are
  consumer-side, in `value_rules::check_spellings`, beside the generic loop
  over `deprecated_spellings`. `migrate` now repeats passes until nothing
  changes. Two things a later change must keep: `vehicle.braking.rlx` is
  not edited for wording, since its hash is what every `rlm.lock` pins; and
  `docs/extension-reference.md` in ros-contract is generated from the `.rlx` files.

- **2026-11-15**: **The S3 renames** (phase 104, ros-contract v0.3.19 to v0.3.22;
  decisions in ros-contract `docs/design/grammar-revision/README.md`, "S3
  decisions"). One key per meaning: `capabilities:` (was `functions:`), a
  hazard's `leaves:` (was `enters:`, which `supervise.enters` uses for the
  opposite direction; rules `leaves-unknown-mode`, `leaves-not-removed`), a
  client's `enters: <mode>` beside `reaction: <chain>`, `event_chains:`
  (was a manifest level's `paths:`; a node's `paths:` keep the word), and
  rates as values with a unit (`min_rate: 100Hz`, `rate:`, never a bare
  number). Every old spelling reads for one release: ros-contract's parser notes
  it in `Manifest::deprecated_spellings` and `value_rules::check_spellings`
  is the one warning loop (plus the consumer-only case, a client's mode
  under `reaction:`); `migrate` rewrites each. Three things a later change
  must keep: diagnostic paths name the CURRENT key (`hazards.<h>.leaves`,
  `event_chains.<c>...`, `...min_rate`) while `site()` finds the line the
  file wrote, through ros-contract's `SpanIndex` aliases and `leaves_key`; the model
  and the Rust field names did not move (`*_rate_hz`, `scope_paths`,
  `HazardDecl::enters`, `Manifest::functions`), so `model_builder` maps the
  new contract keys onto them (`model_field`, a resolved override's
  `field`); and an override's rate value is carried in Hz by ros-contract, so
  `set_endpoint_field` still reads a number. v0.3.22 moved `supervision:
  { tick, switch }` to the target's platform file: `check`, `resolve` and
  the model path resolve it BEFORE `load_manifests`
  (`sched_loader::platform_supervision` into
  `ContractSources::supervision`), because the overrun rows are built while
  loading; a contract's copy is read only where no platform file states
  the terms. And a deprecation's schedule counts published releases (ros-contract
  `rule_names::PUBLISHED`): add the ros-contract tag there when a play_launch
  release that pins it is published, or the overdue tests drift.

- **2026-11-14**: **`tolerance` removed, an inline subscriber transport
  deprecated** (phase 104 S1's last two decisions, ros-contract v0.3.16). A path's
  `tolerance` is `sync.max_interval` under another name and is refused;
  `migrate` folds it only into an existing `sync:`, never adding one,
  because `sync:` turns a fan-in's derived rate from the SUM of its inputs
  into their MIN. A subscriber's own `max_transport` was deprecated at
  v0.3.16 and is refused since v0.3.17: links are the one spelling, and `migrate` writes one directly (from a
  topic's value too). A deprecation no field-table row can carry (the
  `Endpoint` row also serves a client's live `max_transport`) goes in ros-contract's
  `field_table::DEPRECATED_USES`, which the overdue test reads.

- **2026-11-13**: **The grammar review's defects, and the removal release**
  (phases 103 and 104 S1, ros-contract v0.3.15; design ros-contract
  `docs/design/grammar-revision/`). ros-contract is the runtime-agnostic
  specification, play_launch the Linux realizer, nano-ros the RTOS one: a
  meaning is stated once in ros-contract and both follow. Refused now, each naming
  its replacement (`migrate` rewrites them): `external_topics:`, a topic's
  `max_transport`, a path's `input:`, `exit.on`, `links.<l>.monitor`, and a
  mode in a hazard's `reaction:` (`reaction-names-mode`, the consumer's,
  since only it can tell a mode from a chain). Fixed: a constant predicate
  is judged at run time (the model carries its value, `constant_value`
  reads the `.msg`); a predicate value must fit its field; criticality is
  derived through the ladder (`resolve_ladder`), so a mode-form hazard's
  reacting nodes carry integrity; an absent node in `independence` is
  `independence-unchecked`; a route through an action keeps its settle and
  names it; `fault-class-unobservable` for stamp classes on an unstamped
  type. Two things a later change must keep: an omitted `on:` is
  `FaultKind::DEFAULT` read through `classes()`, never re-spelled in a
  realizer; and a hazard's `enters: M` is the mode it takes away, its
  reaction M's fallback levels (`reaction_paths`), while `supervise.enters`
  is the level entered.

- **2026-11-09**: **The safety model explained, extended and evaluated**
  (phase 102 M3-M5). `check --explain` prints each hazard as one sentence
  (`ros/hazard_sentence.rs`: requirement, monitors and classes, bound,
  levels reached with their charged time, each level's `commands`), and
  every finding about a hazard ends `[requirement <id>]`
  (`tag_requirements`, run at the end of `load_manifests` and again in
  `check` after the findings it adds; idempotent). `mobile.protective_stop`
  is an ros-contract reference extension (not bundled; fixtures ship a copy).
  Guides: `docs/guide/safety-function.md` (with Simplex as a pattern) and
  `docs/guide/fault-tolerance.md`. The evaluation is
  `docs/reports/safety-model/` (`generate.py` writes `results.md`). It
  found three defects, fixed: `startup_timeline.json` was written once at
  startup complete, before any first publish was known, so `check
  --against` could never credit a restart from a real run (now rewritten
  while its rows change); a contract topic declared with only a type was
  dropped by ros-contract's conditional cleanup and, once kept, not wired from the
  remaps (fixed in ros-contract v0.3.14, which play_launch pins, and in
  `derive_topics_from_remaps`); and `reaction-unguarded` called a
  mode a reaction. Two things a later change must keep: the sentence
  leaves out levels the fault removes and overrun rows; and a predicate
  value in upper snake case is a constant name even when quoted (a known
  gap, ros-contract).

- **2026-11-09**: **The safety model at run time** (phase 102 M2,
  `runtime_enforcement/levels.rs`). The observer reads `FieldValue`
  events: value functions are lost by value, `m` groups by count, and the
  level a lost mode falls to is ACTIVE until that mode returns; from the
  level's derived bound (`ModeWatch.bound_ms`, the largest
  `LevelRoute.route_ms` of its scope's hazards) its `commands` must hold
  (`safe-state-violated`) and its topics must not go silent unless their
  consumer says what it does then (`final-element-silent`). Publisher
  creation is judged (`arbiter-bypass`, `insertion`, node named from
  `NodeNameDeclared`), and `repetition`/`resequencing` per publisher, only
  where a hazard's `on:` names them. `launch`, `check --container-mode`
  and `resolve --container-mode` tell `independence` the real container
  mode (`ContractSources::process_per_composable`). Two things a later
  change must keep: `ContractView.fields` and the interceptor's list are
  both `interception::fields::declared_fields(model)`, so their order is
  the field index; and a level is entered in `recheck_modes`, which must
  run on a value change as well as a silence change.

- **2026-11-08**: **The safety model's static checks** (phase 102 M1, ros-contract
  v0.3.13). Keys: `modes.<m>.commands`, `hazards.<h>.requirement`,
  `functions.<f>.m`, `independence:`, `topics.<t>.external: { side,
  on_silence }`, and `on:` gains `repetition`/`resequencing`/`insertion`.
  Rules in `ros/safety_function.rs` (`arbiter-bypass`,
  `commands-unreached`, F4's `reaction-waits-on-traffic`),
  `ros/independence.rs` (`independence-violated`, `independence-unchecked`,
  `interference-shared-process`) and `ros/recovery.rs`
  (`recovery-credited`/`-unfit`/`-uncredited`); `commands-field-unknown` is
  `value_rules::check_predicate_field` with its own rule id. Three things a
  later change must keep: `process` assumes composables in one container
  share a process (the model has no container mode), and says so;
  `interference-shared-process` runs AFTER `derive_criticality_from_hazards`
  (run before it, every node reads as no integrity and the rule is silent);
  and `cpus` and recovery need the `check` verb's platform plan and
  `--against` run, so they live in `verbs/check.rs`, not `load_manifests`.

- **2026-11-07**: **The interceptor reads declared fields** (phase 102
  M0b, `play_launch_interception/src/fields.rs`,
  `interception/fields.rs`). The model's `when:` predicates (hazards and
  value functions) name `(topic, field)` pairs; `play()` hands them to every
  child in `PLAY_LAUNCH_INTERCEPTION_FIELDS` (`topic<TAB>path` per line, the
  line's position being the field's index on both sides), the dotted path
  is resolved once per publisher by introspection as `tf.rs` resolves TF,
  and each publish sends one `FieldValue` event (kind 29) per field: a
  number or bool as its value, a string as its FNV-1a hash. Scalars at a
  dotted path only, no sequences. `interception/fields.json` lists every
  declared field, seen or not. Cost measured at ~50 ns per field per
  publish (`field_hook_cost`); once any publisher in a process reads a
  field, every publish there also takes a read-locked map lookup. Nothing
  JUDGES the values yet: that is phase 100 F2 and phase 101's checks
  (M2). Same day, M0a: `contract_safe_ros` showed the walk charges nothing
  for a reaction that waits on another input's traffic, so phase 100 F4 is
  needed.

- **2026-11-05**: **N6 at R+1, model schema 4, S1-S5 ids retired** (phase
  98, ros-contract v0.3.9). A hazard's `guards:`, a subscriber's `ingress:`, a
  publisher's `on_demand:` and `trigger: spontaneous` are refused (exit 3)
  naming the new spelling and `migrate`; a platform file's `mapper:` is
  refused naming `priority_assignment:`; the M3 ids in `acknowledged:` are
  `error[ack-renamed]`. ros-contract's `rule_names` carries a `Stage` per rename:
  `acknowledge.rs` names the new spelling through `noticed`/`noticed_path`,
  which skip a `Retired` rename, so an S1-S5 old id is now plain
  `ack-stale`. The model is schema 4 (`monitors`/`MonitorContract`,
  `arrival_curve`/`ArrivalCurve`, `aperiodic`, `kind: aperiodic`; schema 3
  read for good). `--sched` prints `Scheduling (posix,
  priority_assignment=...)` and `check-terms` refuses `mapper=`;
  `carried_hops` is gone from `chains.json`. nano-ros reads the schema-4
  `arrival_curve` since its phase 534 W3 (PR #3115).

- **2026-11-04**: **The phase 98 old spellings are refused, and a gate
  keeps the old words out** (phase 98 N4/N5, ros-contract v0.3.6). `severity_levels:`,
  a hazard's `severity:`, a mode's `window:` and a profile's
  `severity_scale:` are parse errors naming the new key and `migrate`
  (which still rewrites them); a contract using one exits 3, refused. An
  old rule id or path in `acknowledged:` is `error[ack-renamed]` naming the
  new one (ros-contract `rule_names::accepted`, which maps no refused rename), not a
  silent `ack-stale`; that message goes at the next release, per the
  schedule. `just check-terms` (`scripts/check_terms.py`, a `just check`
  step; ros-contract has its own copy run by `cargo test`) fails on a retired word
  in the guides, the README, a Rust string literal (placeholders removed,
  `#[cfg(test)]` skipped), clap help or a web UI literal, after a
  self-test that injects one word per kind. History is not scanned. Its
  first run found `--explain`'s help naming RUNG/WINDOWS columns, "Contract
  scope path" on the Chains page (inside an htm `${...}`, which its first
  draft could not see) and v0.1.43 links in the RT guide. Also M6: a
  carried edge is a TRIGGERED edge (`kind: "triggered"`, `triggered_hops`,
  `TriggeredEdge`); `chains.json` and `/api/chains/paths` carry
  `version: 2`, and `carried_hops` stays one release.
  Same day, ros-contract v0.3.7 (N6 at release R): `monitors` (a hazard's
  `guards`), `arrival_curve` (`ingress`), `aperiodic` (`on_demand`,
  `trigger: spontaneous`) and the platform file's `priority_assignment:`
  (`mapper:`). An old spelling reads with one `deprecated-spelling`
  warning, from ros-contract's `Manifest::deprecated_spellings` (one loop in
  `value_rules.rs`, not a flag per key) or `PlatformFile::spelled_mapper`
  (a `sched_loader` warning). The MODEL's field names did not move, since
  nano-ros reads them; renaming them is a nano-ros PR and model schema 4.
  ros-contract v0.3.8 (M3): rule ids `fault-reaction-time`, `degradation-level-time`
  and `latency-bound-overflow` (were `...-budget` and `budget-overflow`);
  an old id in `acknowledged:` still matches this release, with a warning.

- **2026-11-03**: **The contract vocabulary takes the standards' words**
  (phase 98, ros-contract v0.3.3, design issue 57, ros-contract
  `docs/design/standard-names.md`). `hazards.<h>.severity` is `integrity`
  (an ASIL is an integrity level; ISO 26262's severity is the S0-S3 class
  it comes from), `severity_levels` is `integrity_levels`, a profile's
  `severity_scale` is `integrity_scale`; rung/ladder/floor are degradation
  level/fallback sequence/minimal risk condition (the model's `rungs` is
  `degradation_levels` of `LevelRoute`, roles `level`/`dwell`/`mrc`); a
  mode's `window:` is `min_dwell:`; a manifest-level path is an event
  chain. Nine rule ids moved (`degradation-level-budget`,
  `fallback-without-mrc`, `dwell-at-mrc`, `call-unbounded-mrc`,
  `dwell-expiry`, `dwell-param`, `dwell-unbound`, `chain-latency`,
  `chain-sampling-feasibility`, plus the two `integrity-*`). Three things a
  later change must keep: an old spelling reads for ONE release with a
  `deprecated-spelling` warning and is then refused naming the new one
  (the schedule is the design doc's section 6; the model rewrite, the
  `removed` rows and `migrate` stay for good); a renamed rule id goes in
  ros-contract's `types::rule_names` (`RENAMED_RULES`, and `RENAMED_KEYS` for a
  path through a renamed key), because `acknowledged:` names ids and paths
  and would otherwise turn every acknowledged finding into `ack-stale`; and
  a "floor" that is a rate's or `min_latency`'s keeps its name, only the
  fallback sense became the minimal risk condition. Model schema 3.

- **2026-10-31**: **The nano-ros seams close** (phase 96, ros-contract v0.3.0).
  The legacy `system.toml` scheduling schema and its `.toml` bridge are
  removed (phase 41.6), and with them every `_us`/`_ms` duration alias and
  the bare-number leniency (phase 63 W6): a duration is written with a
  unit everywhere (`budget: 8ms`), and a bare number asks for one. The
  model carries each hazard's rungs (phase 85 D4: `rungs[]` with the route
  the checker charged, its first node and output topics), so an image can
  monitor the same quantity. Three things a later change must keep: an
  authored file is refused, but a MODEL is read backward-compatibly
  (`SystemModel::from_yaml_str` rewrites a schema-4 model's
  `execution.tiers` to `execution.tasks` and the legacy `_us` keys before
  the typed read); `manual` is now overrides-only, and an override
  places a node in a task of its own name; and nano-ros mirrors ros-contract's task
  types, so a change to them is a nano-ros change too.

- **2026-10-27**: **A contract reads its numbers from the launch tree**
  (phase 94, ros-contract v0.2.4; `ros/contract_values.rs`). `$(param …) <unit>`,
  `$(var … [@<node>]) <unit>` and `$(let …)` are evaluated per scope
  instance BEFORE any rule reads the index: ros-contract's parser keeps each as an
  expression and leaves the key absent, and the contract is parsed a second
  time with the numbers in place, so no rule sees an expression. A
  configuration has no single value, so both parsers record a
  configuration log (`config_log`, each record's `config_seq`, each scope's
  `config_span`) and `$(var x)` is refused as `var-ambiguous` when the file
  assigned `x` twice. Four things a later change must keep: every
  assignment in `LaunchContext` goes through `assign_configuration` (a
  `set_configuration_literal` added elsewhere drops out of the log, and the
  replay test in `include_semantics.rs`, which checks the log against node
  names stock `ros2 launch` starts, is what notices); the Python dumper logs
  too (`dump/visitor/action.py`), because it recorded no configurations at
  all and `--parser python` read every `<let>` as unset; a field census
  pattern names each new reader, or `just check` calls `lets`/`value_refs`
  write-only; and `rt_av_demo` had not loaded on `main` since 0.20 made an
  implicit extension an error, which nothing ran to notice.

- **2026-10-26**: **A contract acknowledges a finding** (phase 85 D8, ros-contract
  v0.2.3, `ros/acknowledge.rs`). A root `acknowledged: [{ rule, at,
  reason }]` moves a matching warning or info out of the diagnostic lists
  into `ManifestIndex::acknowledged` (`ack[<rule>]`, counted apart); an
  entry on an error is `ack-error`, one on nothing `ack-stale`. Two things
  a later change must keep: `apply` runs in `check` AFTER `--strict` and
  `--against`, and is not idempotent (a second call reports every entry
  stale), so do not move it into `load_manifests`; and a cross-scope
  diagnostic carries no scope (`Diagnostic` has no field for one), so it
  is matched against every contract's entries -- a rule that wants
  per-file matching must emit per scope.

- **2026-10-27**: **Service calls on a reaction route** (phase 95, ros-contract
  v0.2.5/v0.2.6). A client states `timeout`/`on_timeout`/`on_rejected`, a
  server `idempotent`/`stale_after`; the walk records every call on every
  branch that reaches the sink (`ReactionWalk.calls`) and `judge_calls`
  charges each rung the worse of success and failure. Three things a later
  change must keep: `call-unbounded` is an error only where the rung has a
  lower rung for `on_timeout:` to fall to; on a floor no timeout can bound
  the call, so it is `call-unbounded-floor`, a warning that `--strict`
  leaves a warning so `acknowledged:` can take it (the island's floor
  crosses an unbounded async call; decision 5 at evaluation); rclcpp on Humble reaches the
  `_with_info` take hooks only through librcl's own PLT call, and a
  thread-local flag keeps the outer id-only hook from reporting a take
  twice; and a server take pairs with its send by (service, sequence
  number) and the source timestamp, never the writer GUID, which under
  Fast DDS differs between a request and its response's request id.

- **2026-10-23**: **The vehicle keys are an extension, and derived bounds
  reach the model** (phase 91 E8-E10, ros-contract v0.2.0). `entry_speed` and
  `settle: { decel, jerk }` are keys of `vehicle.braking`, bundled with the
  checker (ros-contract `types::extension::BUNDLED`); the braking arithmetic in
  `value_rules.rs` is gone and `extensions::derived_settle` carries the
  settle rules for any extension. Without `use:` the extension still
  loads implicitly (`implicit_loads`, a plain number read as m/s), and so
  does the ISO 26262 scale for bare severities, but since 0.20 that is
  `error[deprecated-implicit-extension]` (0.19 warned); `migrate` adds the
  lines, and every fixture is migrated. The model carries every derived
  bound as a number with a `DerivedSource` (`settle_ms` is the largest
  over the hazards whose reaction ends at the safe state, via
  `RungBudget.settle_at`), and the runtime observer reads it from there.
  Three things a later change must keep: the E8 gate
  (`sched_derive::every_fixture_checks_the_same_without_its_use_lines`)
  deletes each fixture's `use:` block when it names only `vehicle.braking`
  and `iso26262` and requires the same verdicts and totals plus the
  refusal, so a rule that reads a vehicle key by name instead of through
  the extension breaks it, and it fails if a fixture is left unmigrated; a
  `migrate` rewrite is one file's view, so it cannot know what another
  used extension declares (`rail.ebd` has an `entry_speed`) and reports
  that case instead of guessing; and an extension check gets the floor's
  safe state, which only the floor row records (`settle_at`).

- **2026-10-23**: **Severity profiles, ament packaging and `rlm.lock`**
  (phase 91 E6/E7, ros-contract v0.1.71). A contract's `use:` names an rlx
  extension or a profile (`types::profile`, seven bundled); the scale and
  criticality map a scope's hazards use come from ONE place,
  `extensions::severity_scale` (profile, else `severity_levels:` in
  thirds, else ISO 26262), which the phase-72 derivation and the model
  both read. Extensions are found beside the contract or in packages
  registered under the ament resource `rlm_extensions`, never by scanning
  `share/`. A qualified key `<ext>/<key>` reaches only its extension.
  `rlm.lock` (`ros/rlm_lock.rs`) is preferred whenever present; drift is a
  warning, an error under `check --locked`; `--update-lock` rewrites it.
  The lock mode rides `ContractSources.lock` into `ManifestIndex`, because
  resolution happens inside `load_manifests`. Two things a later change
  must keep: the reference profiles are bundled, so a name a test uses for
  "no such extension" must not be a profile's (`contract_ext_unknown` used
  `iec61511`); and the fixtures exercise only ASIL_B and ASIL_D, so the
  iso26262 gate's power on the other levels is ros-contract's unit test.

- **2026-10-22**: **A worst case is proved, not asserted** (phase 91 E5,
  ros-contract v0.1.70). An extension's `worst_case: increasing in x` is what lets
  the checker evaluate a derived bound at the contract's declared value and
  call it the worst; `rlx::prove` (Z3, feature `smt`) now proves each claim
  at the contract's point (`ros/extensions.rs::worst_case`): proved is a
  `worst case: proved ...` trace line, refuted is `worst-case-refuted` with
  a counterexample the EVALUATOR reproduced and the domain that would make
  it hold, undecided is `worst-case-unknown` (`check --strict` makes it an
  error). The prover assumes no sign an extension does not state, and four
  of the six reference extensions needed one. Two things a later change
  must keep: Z3's solver `timeout` is not honoured by nlsat, so every
  query runs under a watchdog that interrupts the context (`bounded`); and
  a "proved" requires the domain to admit two defined points, or an
  encoding that made everything undefined would prove anything.

- **2026-10-16**: **A respawn no longer destroys the dead process's log**
  (#0075). `to_exec_context` truncated `out`/`err`/`pid`/`status` on every
  spawn, respawns included, so the log explaining a crash was gone by the
  time anyone looked (carla-scenario-bridge 034: a bridge that `_exit(75)`s
  after a hung CARLA call). The previous process's files are renamed to
  `out.N`/`err.N`/`pid.N`/`status.N`; the web UI log stream and the Health
  log watcher follow the path by inode.
- **2026-10-15**: **play_launch leaves the ROS graph before its nodes stop**
  (`util/teardown.rs`). Destroying one of play_launch's ROS entities
  announces it to every peer, and under Fast DDS announcing to a peer that
  already exited waits ~1 s in `SharedMemTransport::find_port`; done at the
  end of a run, destructions queued on the rclrs node lock (shutdown 4–30 s,
  twice never). Leaking them was tried first and rejected: play_launch must
  destroy its own participant, so a third Ctrl-C still leaves nothing of
  ours in `/dev/shm`, and must assume nothing about what an RMW keeps. The
  ORDER fixes it instead: `initiate_shutdown` flips the watch channel and
  `MemberHandle::shutdown` (which takes the shared node; container actors
  abort their LoadNode/UnloadNode calls and drop clients and node), then
  waits for `teardown::left_ros_graph` — the rclrs `Context` reporting
  itself finalized through `ContextObserver`, an API added to our rclrs
  fork — and only then SIGTERMs the process group (2 s bound). Measured:
  33 ms on a 40-node launch, 200 ms on Autoware. A new holder of the node
  or of an entity must let go on shutdown, or the bound expires with a
  warning. Same day, in `play_launch_container`: `PR_SET_PDEATHSIG` fires
  when the forking THREAD exits, and the isolated manager joined its fork
  workers before stopping its children, so every composable was SIGKILLed
  ~4 ms into its own SIGTERM handling (strace); children are now stopped
  together first. Stock rclcpp nodes sometimes crash or hang in their own
  teardown when many participants leave at once — a Fast DDS 2.6 race
  (`EDP::unpairWriterProxy` segfault in two receive threads during
  `rcl_node_fini`), reproduced with 40 bare `demo_nodes_cpp` nodes and no
  launcher; each such node leaves its participant's files. **So the nodes
  are stopped one at a time** (`process::stop_process_group_staggered`):
  SIGTERM per process, 5 ms apart and at most 1 s for the whole group,
  deepest first, rescanning the group until nothing new appears. The
  `isolated` container applies the same rule to its own children
  (`terminate_children`, 2026-10-16), which covers a container stopped by
  itself — a web UI stop, a respawn, stock `ros2 launch`: with 40
  composables, all-at-once left orphaned port files in 8 of 15 runs,
  staggered in none. Bare nodes: 5 of 15 runs crashed one at
  once, 0 of 30 staggered; 40 nodes under play_launch: 3 of 15 → 0 of 15;
  Autoware `isolated`: exit 7.0–9.2 s with 0–38 SIGKILLs → 4.0 s with none,
  `observable` 4.4–7.0 s → 3.4–3.9 s. Only the first signal staggers; a
  second Ctrl-C is still one `killpg`. **Measuring shutdown under gdb or strace: either one
  slows the process enough to change the result** — a gdb stack sample
  inflates exit time by 8–30 s, and strace pushed 40 demo nodes past the
  5 s ladder.

- **2026-10-14**: **Phase 89: DDS help that touches nothing.** D1
  `ros_launch_resolve::ros::dds_env` (one implementation for `check`'s
  `warning[dds-env-split]`, a `warn!` before the first spawn, and Health's
  `dds_env_split`): a node whose `<env>` sets a discovery variable or DDS
  config file other than what the rest inherit, defaults applied. D2
  `large_udp_message` (`health/host.rs`): > 64 KiB to another member, with
  `ipfrag_time`/`ipfrag_high_thresh`; a warning only under Cyclone below
  Autoware's guide, since the transport in use is not observable. D3
  `discovery_pressure` (`health/discovery.rs`, `StartupDrops`): the
  domain's sockets read every 5 s until 30 s after startup complete; one
  issue with the participants, the `observable` count and the symptoms
  open at once, replacing `dds_udp_drops`. Autoware under `isolated`: ~5 M
  datagrams, 119 participants, 49 under observable, 19 `missing_node` as
  evidence. D4 `health/dds_report.rs`: `GET /api/health/dds_report`,
  `dds_report.txt`. D5: the busy Fast DDS listener in play_launch's own
  participant was absent from all nine runs since 01:18 while orphaned
  shm files grew 780 → 849, so orphans are not its cause; nothing changed.
  `interception::{live, endpoint_stats}` are `pub(crate)` now (Health
  reads `LiveRow`).

- **2026-10-14**: **Data-flow chains without a contract, C1: carried
  edges** (phase 88, `interception/chains.rs`, `health/chains.rs`). A node
  that took stamp `s` on A and published `s` on B is a real edge A →N→ B,
  timed take to publish; a node is `(ring, EndpointOwner hash)`, so
  composables in one container stay apart, and its takes and publishes
  share one ring, so unlike W5 no pending queue. Edges seen 20 times join
  into chains. `GET /api/chains`, `interception/chains.json`, and
  `stale_stamp` (info): a stamp taken once and re-sent at rate past ten
  periods. Autoware driven to a goal: the 8-topic planning chain live, and
  three stale stamps all of that shape (gear command, operation mode, the
  emergency stop operator's 47.7 s control command) — right for a state,
  wrong for data, which is why it is info. 84 ns per event.
  **C2, sampled edges**: a publish carrying no stamp its node took is
  attributed to that node's latest take on the same THREAD (node plus
  thread is the subscription guard), reported apart as `sampled` with its
  `share` of the output, ≥ 20 observations, never duplicating a carried
  triple. Its time runs from the node's latest take of the input on ANY
  thread, a LOWER bound on staleness: timed from the publishing thread's
  own take, a multi-threaded executor read 4–10 s for the behavior
  planner's status topics against 60–74 ms. Autoware: 623 sampled edges,
  the planner's path attributed to the map 0.73 / costmap 0.26.
  **C3, data age**: each publish carries an origin (time, source topic,
  estimated flag, last 8 topics) along carried hops and the ATTRIBUTED
  sampled input, resolved at the taking node's next publish from a
  64-stamp-per-topic map; `ages` per topic. Not the design's oldest-input
  rule (stuck states, and a feedback loop never refreshes); an origin that
  returns to a topic it passed starts anew there. `/rosout` and
  `/parameter_events` takes are never attributed inputs (a timer node read
  12 s of age from its startup `/parameter_events` take). Autoware:
  `control_cmd` p50 19.5 ms, p99 442 ms, from `kinematic_state`; an input
  that does not trigger (the controller's trajectory) is not in the age.
  150 ns per event. A publish whose stamped input's publish is not read
  yet (another process's ring) WAITS (`ChainBook::settle`, after each
  drain pass, 1 s expiry): without it a cross-process hop restarted the
  origin, and the scenario selector read 0 ms with 283 ms of planning
  behind it. **C4, the Chains page** (`ChainsView.js`,
  `GET /api/chains/paths?from=&to=`, `ChainSnapshot::paths`): paths over
  carried and sampled hops, per hop p50/p99 and kind, the sink's age, and a
  contract scope path's `max_latency` as a budget line
  (`WebState::scope_paths`). Found with it: a percentile in the latency
  histogram's open last bucket reported 12.5 s for anything past 10 s; it
  reports the largest sample now.

- **2026-10-14**: **Lifecycle activation on the startup timeline.** The
  interceptor reads each `lifecycle_msgs/TransitionEvent` a node publishes
  (`tf.rs::transition_layout`, event kind 22, so the consumer's `EventKind`
  lists it) and the consumer keeps first-inactive and first-active per
  node (`EndpointTracker::lifecycle_marks`); `lifecycle_autostart::spawn_all`
  takes an `OnReached` callback into the `StartupBook`. A lifecycle node with
  Jazzy `autostart` is ready when active. The external-manager path is
  tested (`test_startup_timeline_shows_lifecycle_activation`); the
  autostart-driver path only by unit test, since Humble has no launch-file
  autostart.

- **2026-10-14**: **TF and discovery load on the Health page**
  (`big-system-observability.md` §H, §N). TF is read IN the publishing
  process: `play_launch_interception/src/tf.rs` resolves a `TFMessage`'s
  layout once per publisher from introspection (sequences through the
  member's `size_function`/`get_const_function`, strings as pointer +
  length — identical first words in `rosidl_runtime_c__String` and
  libstdc++'s `std::string` — so C and C++ messages read alike), and
  `plugins/tf.rs` ships one `TfEdge` per (publisher, frame pair) a second
  (event kinds 20/21; the consumer's `EventKind` must list them, since a
  kind it does not know is undefined behaviour on `pop`). `health/tf.rs`
  rules; `health/discovery.rs` counts participants as PROCESSES (an
  `isolated` composable is one) against Fast DDS's 120-per-domain port
  mapping or Cyclone's `MaxAutoParticipantIndex`, and reads datagram drops
  on the domain's ports from `/proc/net/udp`. Autoware under `isolated`:
  119 participants, and ~5.2 M discovery datagrams dropped in its first
  minute.

- **2026-10-13**: **Parameters against the launch, and one time base**
  (`big-system-observability.md` §J, §I; `health/params.rs`). A probe, not
  `/parameter_events` (volatile, and subscribed after the nodes start):
  once startup completes and every 10 min, each named non-container node
  is asked for the names its launch sets plus `use_sim_time`, through
  `parameter_proxy::get_values`, which LISTS before it GETS — Humble's
  `get_parameters` returns an empty response when any requested name is
  undeclared, so one typo hid every value of that node. Expected values
  fold the model's `param_sources` in order, files matched by rcl's key
  rules. Issues: `param_drift`, `param_ignored` (info; names undeclared on
  3+ nodes are broadcasts, counted apart — Autoware sends its vehicle
  description to 72 nodes), `sim_time_mixed`, `sim_time_no_clock`,
  `clock_stalled`, `clock_backwards`. The interceptor now reads a top-level
  `clock: builtin_interfaces/Time` like a bare `stamp`, so `/clock`'s value
  reaches the consumer (`EndpointTracker::clock`). `run_health_task` takes
  a `HealthInputs` struct now. Autoware: no drift in 3970 values.

- **2026-10-13**: **Resource trends, and the monitor at 1/25th of its
  cost** (`big-system-observability.md` §K). The resource monitor was
  play_launch's largest own cost apart from the Fast DDS listener: 8.9% of
  a core on Autoware's 49 members. A per-phase profile of one 2 s tick
  (~180 ms CPU) put it in four places: NVML queried per process (87 ms),
  sysinfo's per-process refresh walking every thread (64 ms), namespace-wide
  socket counting (15 ms), and a full subprocess walk on every pid change
  (8 ms, and rviz2's crash loop changes the set every few seconds). Now:
  `GpuSnapshot` once per tick (which also finds an `isolated` container's
  children on the GPU, which the per-pid lookup never did),
  `proc_parser::read_proc_stat`/`read_proc_io_storage`, socket counts
  reused for 30 s, an incremental walk: 0.34%. `monitoring/trends.rs`
  fits RSS and fds over 30 min (`PLAY_LAUNCH_RESOURCE_TREND_WINDOW_S`)
  and Health reports `memory_growth`, `fd_growth`, `cpu_throttled`,
  `memory_high`. sysinfo still serves the system-wide figures.

- **2026-10-13**: **Host checks** (`big-system-observability.md` §L,
  `health/host.rs`), read every 60 s on a blocking thread and shown as a
  Host section on the Health page. The one that matters most here:
  `rmw_config_ignored`, a DDS config variable the RMW in effect never reads
  — exactly the Autoware fixture, which exports `CYCLONEDDS_URI` and runs
  Fast DDS because `RMW_IMPLEMENTATION` is unset. Orphaned Fast DDS
  shared-memory files are counted the way `fastdds shm clean` decides (a
  live owner holds a `flock` on the `_el`/`_sl` file), but by reading
  `/proc/locks` and matching inodes rather than taking the lock, which
  could race a node's own locking during startup; nothing is deleted.
  On this host: 773 orphaned (371 MiB) beside 98 in use.

- **2026-10-13**: **The startup timeline** (`health-page.md` W7,
  `health/startup.rs`). Per member: spawn, load start, load (from state
  events) and, when intercepting, first endpoint and first publish per node
  (`EndpointTracker::startup_marks`, joined by node FQN, else by model key —
  member ids carry a `node:`/`composable:` prefix the ring key does not).
  State-event times are taken AS EMITTED, through
  `member_actor::events::set_emit_hook`: taken where the forwarder receives
  them they read ~250 ms late, since it drains only after the spawn burst.
  `GET /api/startup`, `startup_timeline.json` at startup complete, a Gantt
  on the Health page, `never_ready` at 60 s (warning; not for a member with
  recent exits). Running it on Autoware found two things elsewhere:
  `/parameter_events` subscribers raised W5's `delivery_latency` through
  startup (excluded now, with the deficit rule), and a tab with the pre-W6
  JS kept the graph cost at 3.2% of a core against 0.33% reloaded.

- **2026-10-13**: **The graph against the run** (`health-page.md` W6,
  `health/graph.rs`). Every 10 s the health task reads node names and each
  topic's endpoints on `spawn_blocking` and reports `missing_node` (a named
  member up 30 s, same pid, absent from the graph), `foreign_node`,
  `duplicate_node` and `near_miss_topic`. What the run "accounts for": FQNs in
  the coordinator's map, nodes the interceptor saw our processes create
  (`EntitySnapshot.nodes`), play_launch's own, and — for members whose ROS
  name the run cannot know — one node per such member in its namespace.
  `MemberMetadata::ros_name_known` is that test (`node_name` falls back to
  the executable key for unnamed nodes, #0017; the first Autoware run read
  eleven of them as missing). The near-miss rule was narrowed by measurement:
  53 candidates on Autoware under a looser rule, all optional inputs, 0 now.
  `/api/graph` builds on `spawn_blocking`, and the web UI fetches it only
  while the Graph or Nodes page or a Topics tab is shown, every 10 s — it
  used to refetch 500 ms after every state event. Its first `test-all` run
  found the test suite's `ROS_DOMAIN_ID` allocator handing two concurrent
  tests one domain (see Testing); it claims domains with `flock` now.

- **2026-10-13**: **Delivery latency per subscription** (`health-page.md`
  W5, `interception/latency.rs`). The interceptor already reported a
  publish and each take with the message's `header.stamp`; the consumer now
  uses the stamp as a KEY — per topic the last 512 stamps map to their
  publish time (`CLOCK_MONOTONIC`, one clock across processes), and a take
  looks its own up, so it works under `use_sim_time`. Each child has its own
  ring and they drain in turn, so a take is often read BEFORE its publish:
  it waits in a pending queue retried after every drain pass
  (`EndpointTracker::settle`) and expires after 1 s, counting only against
  coverage. 64 log buckets, 10 µs to 10 s (~25% wide); a percentile reports
  its bucket's upper edge, capped at the largest sample. Entities gains a
  latency column, `endpoint_stats.json` a `latency` block, Health a
  `delivery_latency` warning (p95 over the last 10–20 s > max(100 ms, 2 ×
  the topic's period), ≥20 samples; p95 because with a few dozen samples
  the p99 is the single largest, and one late message after discovery
  flagged a subscriber that keeps up). Fixture `latency_probe.launch.xml`:
  fast subscriber p99 1 ms, one sleeping 150 ms at depth 10 p99 467 ms.
  Blind to unstamped types and rclcpp intra-process.

- **2026-10-13**: **#0070: the Python frontend carries `respawn`.** The
  `Node`/`LifecycleNode`/`ExecuteProcess`/`ComposableNodeContainer` mocks
  read `respawn` and `respawn_delay` from `**kwargs` (a substitution is
  performed when the action executes; a value launch cannot coerce to bool is
  refused), `NodeCapture`/`ContainerCapture` carry them, and `bridge.rs` no
  longer writes `respawn: None` (or a container's hard-coded `Some(false)`).
  Recorded the way the Python dumper records them, since the parity gate
  compares exactly: `respawn` is `true` or absent. **pyexec C ABI 9 → 10**
  (both sides): the new fields are serde-defaulted, so a v9 object would
  accept a v10 request and drop them silently — the shape the version exists
  to refuse.

- **2026-10-13**: **Logs on the Health page** (`health-page.md` W4,
  `health/logs.rs`). Every 2 s the health task reads what each member's
  `out`/`err` gained — never the whole file, at most 1 MiB per file per tick,
  and beyond that it counts bytes it did not read (`unread_bytes`), since
  reading a flood to measure it doubles its cost. Lines are classified by the
  rcutils prefix and reduced to a signature (digits, hex, quoted strings
  replaced; paths kept), top 50 per member. Issues: `log_flood` (>100
  lines/s over 30 s, or >1 MiB/min), `error_burst` (>10 ERROR/min),
  `new_error` (an ERROR signature first seen after the first minute, open for
  two). `/rosout` is deliberately not subscribed. Found on the way: the node
  list's `read_last_n_lines` read the whole stderr file for every member on
  every `/api/nodes` call; it reads the last 64 KiB now. Self cost gains a
  `logs` subsystem.

- **2026-10-13**: **Exits reach the Health page** (`health-page.md` W3).
  `StateEvent::Exited` carries `signal`, `at_ms`, `uptime_ms` and
  `oom_killed` (the member cgroup's `memory.events` `oom_kill` read at spawn
  and at exit — a fact, `None` without a cgroup, never a guess); the reducer
  keeps the last 20 per member (`state_reducer::ExitHistory`) and
  `/api/nodes` carries `last_exit` and `recent_exits`. Health's member rules:
  crash loop at ≥3 exits in 5 min (independent of the actor's 30 s streak
  reset, so a node crashing every 40 s is still caught), OOM kill for 10 min
  after it, `down` for a crash that stayed down — `MemberHandle` remembers
  which members a USER stopped, since both end in `Stopped` and only one is a
  problem — and `failed`. Its first integration test found #0069: the parser
  allowlisted `respawn` on `<executable>` and then dropped it. #0070 (the
  Python frontend drops `respawn` for `Node` and `ExecuteProcess`) is open.

- **2026-10-13**: **The Health page, and the diagnostics cost that was not**
  (`docs/design/health-page.md` W0–W2). `health/mod.rs`: a `HealthBook` of
  issues opened by the conditions sources report each second and closed after
  two absent reports, journalled to `play_log/<ts>/health.jsonl`; sources so
  far are the Entities flags (one issue per incompatible *topic*, one per
  deficient or stale endpoint, one summary for silent ones) and self cost.
  API `/api/health/issues` (+`/stream`) — `/api/health` stays the member
  summary the header strip reads. `util/self_cost.rs`: CPU per subsystem
  from `CLOCK_THREAD_CPUTIME_ID` around each subsystem's synchronous work, plus
  the rclrs threads by name (`pl-rclrs`, `pl-rclrs-diag`), logged every 30 s
  to `play_launch.log`. It disproved the "diagnostics costs ~30% of a core"
  finding of the same morning: diagnostics is 0.2–0.4%; the swings were an
  intermittent busy **Fast DDS shared-memory listener thread in play_launch's
  own participant** (gdb, run as the parent since `ptrace_scope=1`), in about
  half the day's earlier runs and none of the last ten, with diagnostics on or
  off. The Autoware fixture sets no `RMW_IMPLEMENTATION`, so its
  `cyclonedds.xml` does nothing and everything runs Fast DDS; `/dev/shm` held
  285 stale `fastrtps_port*` segments. Parked by choice. Note for anyone
  measuring: `perf` is blocked here (`perf_event_paranoid=4`) and a thread's
  CPU vanishes from `/proc/<pid>/task` when it exits — rclrs spawns a wait-set
  thread per `spin()` call — so per-thread sums undercount; compare process
  totals. Also fixed in the diagnostics path: per-message `debug!` (44k lines
  in 100 s), a CSV flush per status, and its own executor.

- **2026-10-13**: **The Entities page** (`docs/design/live-entity-monitor.md`,
  W1–W3). `interception/live.rs` adds an 11-slot one-second window per
  endpoint (10 complete seconds plus the one in progress — a 10-slot ring
  holds nine, which read 9.0 for 10.0 on Autoware), a 1 Hz `EntitySnapshot`
  on a `watch` channel (`LiveHandles`, handed to the task and to `WebState`),
  `GET /api/entities` and SSE `/api/entities/stream` (top 200 rows plus every
  flagged row unless `?all=1`), and `web/assets/js/components/EntitiesView.js`.
  QoS comes from a new `EndpointQos` event the `.so` sends from
  `rcl_*_get_actual_qos` at init, keyed like the stats; pairs are checked by
  DDS's request-versus-offered rule and confirmed by the middleware's own
  incompatible-QoS events where they arrive. A take-deficit advisory flags a
  reliable subscriber taking under 90% of its topic's publish rate — on
  Autoware these are mostly depth-1 latest-value pollers, which the message
  says. Measured on the full planning simulator (~2,200 events/s, 1,418
  endpoints): the monitor costs play_launch ~1% of a core, while
  play_launch's own `/diagnostics` subscriber costs ~30% (~1 ms per message
  at ~250 msg/s) and is on by default — the item to fix before an Orin.

- **2026-10-13**: **Per-endpoint traffic, and two paths the stats could not
  see.** `interception/endpoint_stats.json` lists every publisher and
  subscription a run created with its message count, rate and estimated
  bytes, busiest first and silent ones included; the shutdown log names how
  many never carried a message and the three busiest publishers. Keyed by
  `(ring, endpoint)`, seeded by the init event, and attributed to a node by
  a new `EndpointOwner` event, so composables in one container are told
  apart. Size is exact on the serialized paths and sampled elsewhere: each
  endpoint serializes one message a second through `rmw_serialize`
  (`PLAY_LAUNCH_INTERCEPTION_SIZE_SAMPLE_MS`), carried in the event's former
  padding as `payload_bytes`. Building it found two holes in the existing
  stats. The serialized publish/take pair was not hooked, so traffic through
  rclcpp's generic endpoints, `SerializedMessage` callbacks and rosbag2 read
  as silence; the loaned pair is hooked too. And the registry keyed an
  endpoint by its handle's ADDRESS, while rcl's rosout code copies the
  handle by value into a hash map, so every `/rosout` publish was looked up
  under an address no init call saw and `/rosout` was absent from every
  stats file. Keyed now by the `impl` pointer inside the handle, which every
  copy shares. Both verified by negative controls on
  `test_endpoint_stats_cover_every_message_path`. Not seen: rclcpp's
  intra-process transport, which bypasses rcl. Design:
  `docs/design/rcl-interception.md`.
  Found on the way, #0020's family again: `runtime_enforcement.rs` ran
  `target/release/play_launch` in preference to the install, and nothing
  writes there since the colcon config redirected cargo, so its seventeen
  tests had been exercising a binary from 2026-09-24. It surfaced only
  because the new `.so` sends event kinds that binary does not know. It and
  `contract_eject.rs` (an unused copy of the same helper) now use
  `fixtures::play_launch_bin()`.

- **2026-10-12**: **A lifecycle node's autostart comes from the launch file
  (phase 86 W1-W4).** `<lifecycle_node>` is dispatched like `<node>` in XML
  and YAML; Jazzy's `autostart` and `LifecycleNode(autostart=...)` resolve to
  `lifecycle_autostart: active`; `up` drives such a node through configure
  and activate after spawn (`execution/lifecycle_autostart.rs`, lifecycle
  nodes only). pyexec C ABI 9. Humble has neither the element nor the
  argument, so the Jazzy halves of the attribute differential and of
  `parity/lifecycle_autostart` skip on Humble and have not run.

- **2026-10-12**: **The Launch page off a model shows each include under
  its namespace.** `up <model.yaml>` already built the web launch tree from
  the model (Phase 49.B1), but the model's scope table had no namespace, so
  every scope arrived with `ns: ""`. The UI compares against `/`, so each
  scope got a blank namespace badge and namespace grouping was lost. Checked
  end-to-end against `launch` on `contract_merge`, before and after.
  `ScopeInfo.ns` (manifest `v0.1.54`) records the namespace in effect where
  a file was included. The include's nodes may set their own, so it cannot
  be recovered from them. The two paths still differ, by design: the model
  folds `<group>` scopes into their file and omits the absolute
  `origin.path`. `v0.1.53` does not exist: a tag of that name was pushed by
  mistake on `v0.1.52`'s commit and deleted.

- **2026-10-12**: **#0067 re-shaped any list element holding `: ` or `, `
  (#0068), and `test-all` was the first thing to run it.** Schema 2 renders
  a list as flow text, `[e1, e2]`, and v0.1.51 quoted an element only by the
  scalar rule. Inside `[...]` that is not enough: `a: b` reads back as a
  mapping. Autoware's `component_state_monitor` passes exactly that, and its
  `launch.map` reached LoadNode as a `string` the node refused. The
  Autoware process-count tests passed through it because they count
  processes, not loaded composables. They now also wait for startup to
  complete and fail on any composable that did not load, reading the
  bundle's `play_launch.log`: each `LOAD_FAILED`, and each composable the
  `STARTUP_SUMMARY` shortfall names without an allowed failure behind it,
  which catches a lost load too. Allowed: rclcpp's shutdown race, and the
  map loaders when the sample map is absent. Both checks were verified by
  negative controls. `ros-launch-manifest` v0.1.52 quotes
  any element that does not read back inside `[...]`. The same run found
  two more test copies of the `ros-launch-resolve` lookup the 2026-10-07
  consolidation missed (`contract_node_identity.rs`, `rt_workspace.rs`):
  they searched only `src/ros-launch-resolve/target/`, so under colcon about
  eighteen tests always skipped and still reported passed. Unhidden, one
  still expected schema 1.

- **2026-10-11**: **`on_exit=Shutdown()` reaches every path, and the Python
  dumper stops running processes.** A review of the 0.15 commits found
  `on_exit` honoured on one path of five (#0063–#0065). The flag now rides
  on the model (`ros-launch-manifest` v0.1.50, `NodeInstance.on_exit`), so
  `up <model.yaml>` sees what `launch` sees. Each member's own record decides
  whether it is required, which deleted the bare-name matching that let a
  same-stem bystander end a launch. XML and YAML parse `on_exit="shutdown"`
  with launch's own refusal for any other value. Making the vacuous
  `on_exit_shutdown.rs` check WHY the launch ended exposed something worse
  (#0066): the Python dumper's action visitor had no `ExecuteProcess` branch,
  so it fell through to stock `execute()` and STARTED every plain process
  during `resolve`, recording none. Its Python case had passed because the
  parse happened to take two seconds. `--sched-apply strict` without a mode
  now picks `isolated` when composables carry tiers (#0062). The stock-parity
  gate dropped `COUNT` lines and passed on a crashed comparator, and
  `parallel_loading.rs` had been running under `observable` since 0.15; both
  are fixed, each with a negative control. pyexec C ABI 7 -> 8.
  Same day, #0067: **SystemModel schema 2** (`ros-launch-manifest`
  v0.1.51). Schema 1 carried an inline list as a `Str` of its flow text, so
  a `type="str"` value that looked like a list (`[a, b]`) could not be told
  from one and was spawned as a list. The parser had kept them apart (it
  single-quotes such a string); `lower_scalar` threw the difference away.
  Now a list is a `StrList` with each element spelled as a YAML scalar
  that reads back as what it was, and a `Str` is always a string. A
  schema-1 model is upgraded in `SystemModel::from_yaml_str`, so a saved
  model spawns as it did. An older `ros-launch-manifest` refuses schema 2,
  so nano-ros must bump to read new models.

- **2026-10-10**: **An XML include into a YAML launch file dropped its
  arguments, and the reason was that includes had two wrong scoping models.**
  Reported from AutoSDV: `coach_pursuit.launch.xml` passes `launch_map:=false`
  and the rest to `autosdv.launch.yaml`, and play_launch resolved NDT,
  planning and stock control anyway, 164 nodes where 75 was right. The YAML
  branch of `process_include` checked the include's required arguments and
  never set them. The XML branch ran its target in an isolated child context.
  Neither is what `launch` does. Stock `ros2 launch` was the oracle, run on a
  3x3 parent/child frontend matrix: an include is not scoped at all, so
  `flag=false` passed to one include persists into its next sibling, and the
  parent sees the child's `<let>`. Only a scoped group pops configurations,
  and the parser's groups restored only namespace and remaps, so a `<let>`
  inside a group leaked out. The XML isolation had mostly hidden this. Both
  are fixed together, since fixing either alone regresses through the other.
  The YAML path also never entered the include chain (a YAML cycle
  overflowed the stack) and never stamped its records' scope. The Autoware
  parity gate is unchanged (119 = 119). Configurations a `.launch.py`
  sets did not yet cross the pyexec boundary; `09bd9546` (C ABI 7) fixed
  that, sending the state across at every include.

- **2026-10-09**: **`play_launch run` exits on a signal (#0061), and `just
  check` reports what failed.** `run` kept its own copy of the signal loop.
  It signalled the process group and the task channel but never called
  `member_handle.shutdown()`, so after SIGTERM the node's actor sat in
  `Stopped` (alive on purpose, so the web UI can restart it), the runner
  never completed, and `run` hung until SIGKILL. That is #0033's omission,
  in the one caller not using `signal_handler::initiate_shutdown`; it now
  does. **No test could see it**: `ManagedProcess` sends SIGTERM, waits two
  seconds and SIGKILLs, so a hang and a clean exit look the same, and the
  SIGKILL leaked the node, which lives in `run`'s anchor group and not the
  test's. `tests/tests/run_signal.rs` signals `run` alone, watches the exit
  through the new non-escalating `ManagedProcess::try_wait`, and asserts the
  node is gone. A test that delivers its own signal must not go through an
  escalating cleanup to observe it.
  Separately, `just check` no longer aborts at the first failing step.
  Every step runs, its output is kept in `tmp/check/<step>.log`, and the
  final report gives each failure's reproduce command and the decisive log
  tail, with cargo's ambient `[[patch.unused]]` noise and ANSI colour
  stripped. A tool that is not installed is reported as NOT RUN, which is
  neither a pass nor a failure. Set up this way, the gates surfaced
  `ament_clang_format` as never having been installed at all, and `tests/`
  is now formatted and clippy-gated with `+nightly`. The root
  `rustfmt.toml` uses nightly-only options that stable ignores.

- **2026-10-07**: **Three items the campaign left unfiled, and a stale binary
  that had been answering for the resolver.** (#0059) `load_manifests` drops
  every per-manifest `dangling-entity` diagnostic because the cross-scope index
  is authoritative for them — and that index's loop covered `index.topics` and
  `index.services` and never `index.actions`. ros-contract's own rule DOES check actions
  (an Error, "goals can't be processed"), so for actions alone the suppression
  removed a real check and nothing re-emitted it: a contract whose action
  nobody serves reported `1 clean, 0 with errors`, exit 0. Both halves are
  defensible alone, which is why it survived — the drop reads as
  deduplication and the replacement reads as complete. Third loop added,
  mirroring the service one (same severity, same `external: server` skip).
  Fixture `contract_action_unserved` carries **three** actions (unserved,
  served here, `external: server`) so the rule is falsifiable in both
  directions; a loop reporting every action with a client would pass a test
  asserting only the first. The ranked-plan snapshot gained the fixture and no
  existing plan moved — a wiring diagnostic must not reach scheduling.
  (#0060) Phase 78's acceptance list still claimed "No `min_rate_hz` read
  remains in any scheduling path" and named a `git grep` **nothing ever ran**.
  #0056 had restored one read deliberately: phase 78's narrowing had silenced
  `rate_priority_contradictions`, the one rule whose subject IS the authored
  promises. The claim is stamped superseded in place (the roadmap is
  deliberately outside `check-rt-docs`, which reads what a USER reads), and
  `just check-sched-rates` now enforces the invariant that survives — exactly
  one read, allowlisted **by function rather than line** with its reason, and
  failing in both directions so the licence cannot outlive the read. It
  corrected its own author on the first run (the read is in
  `declared_rate_facts`, not the caller I had listed) and was checked by
  injecting a second read.
  Also: the two copies of `python_test_guard` in `play_launch_parser`'s test
  files collapsed onto `play_launch_parser_pyexec::python_test_guard`, whose
  own doc comment had asserted since #0050 that it existed "rather than copied
  into each test module" while both copies remained.
  **Found on the way, and worse than any of the three**: `manifest_check.rs`
  and `contract_eject.rs` each located the `ros-launch-resolve` CLI by looking
  in `src/ros-launch-resolve/target/` only. Cargo's config walk ignores
  workspace boundaries, so building layer 2 in-tree picks up the
  colcon-generated `.cargo/config.toml` whose `target-dir` redirects to
  `build/.cargo_target/play_launch/` — and the old path held an eleven-gigabyte
  leftover with a binary a month old. Roughly fifteen tests had been asserting
  against last month's code, passing, while the skip message advised a
  `cargo build` that writes elsewhere; on a clean clone (no colcon config) the
  path is correct, so CI could never see it. One definition now lives in
  `fixtures::resolve_cli_bin` and takes the **newest** of both roots. This is
  #0020's family and the stale-submodule misdiagnosis's: the artifact looks
  right and is not the one just built. It cost me the first negative control of
  the session — a debug `eprintln!` that never printed is what exposed it,
  which is the argument for running a control rather than inferring one.

- **2026-09-29**: Phase 84 -- **a window is a least time** (manifest
  **`v0.1.47`**, text only). A `window:` rung lasts AT LEAST its duration; the
  WINDOWS term ends at the deadline and the rung below's own route, walked
  from the guard, is where the owner's late notice of the deadline is
  charged. `window-expiry` (in `check_fault_reaction`, `check_window_expiry`)
  keeps that honest: the route below must start at the node the window's
  `param:` names and charge it at least the period of that node's timer
  that publishes the rung's output. Never add the tick to WINDOWS: the
  route below already holds it.
- **2026-09-28**: Phase 83 -- **a takeover the contract can state** (manifest
  **`v0.1.46`**, workspace 0.1.7: `Manifest.functions` holds `FunctionDecl`).
  Four keys: `when:` on a hazard or a function (`{ of, when }`; on a function
  it is the predicate that LOSES it), `window:` on a mode (bound by `param:` to
  the parameter the image runs), `exit:` (only on a windowed rung, else a parse
  error) and `entry_speed` + `settle: { decel, jerk }`. The rules live in
  `resolve/src/ros/value_rules.rs` and `check_fault_reaction`; every new
  message starts with `<contract>:<line>`. Three things a later change must
  keep: **launch parameter values reach the checker** (`ManifestIndex.
  launch_params`, ROS precedence, `param_file_values` matching) -- `window-param`
  and the settle rules read them; **ladder selection is per hazard**
  (`removed_by`: `reported` removes value functions, silence removes both;
  a removed rung is neither checked nor charged, #0057 -- which is why the
  Autoware fixture's `comfortable_stop` is skipped, not failed, since phase
  83); and **an off-host
  sink is observed at its first host take**, labelled `observed_at: take`
  (#0058). `check --explain` without a platform file prints the per-rung
  fault-reaction table instead of a note. `when-field-unknown` reads `.msg`
  files from `AMENT_PREFIX_PATH` and only warns when it cannot, so layer 2
  still needs no ROS.
- **2026-09-23**: Phase 81 — **the documentation describes the code that
  exists** (manifest `v0.1.38` → **`v0.1.39`**). v0.1.38 fixed the hand-written
  docs' EXAMPLES and left the prose and the arithmetic unverified. A mechanical
  diff of the generated `format-reference.md` against the spec then found **six
  live fields the specification never mentioned** (`params:`,
  `concurrency.exclusive:`, the whole `functions:`/`modes:` vocabulary,
  `severity_levels:`, a subscriber's `buffer` and `on_violation`).
  **Two formulas were backwards, both in the direction that reads as correct.**
  A fan-in publishes at the **SUM** of its input rates without `sync:` — a
  callback fires once per message on EACH topic it is registered for — and at
  the min only with it; the docs asserted the min unconditionally, which
  understates a fan-in node's load by exactly the factor that decides whether
  it fits. And `sampling_cost_ms` is the sum of sampling PERIODS (what
  `scope-sampling-feasibility` judges), not of `P_i + C_i` (the traversal cost,
  what the mapper's feasibility check sums) — two different sums under one
  name. Claims with no implementation were deleted: a `max_age`-versus-budget
  consistency check that exists nowhere, `qos-match` "running per satisfiable
  arg model" when it has no arg logic at all, `consistency` merging three
  fields when it merges five, and example diagnostics that were invented
  rather than the strings the rules emit.
  **The guard could not see a class of example.** `sched/tests/docs_yaml.rs`,
  added in v0.1.38 precisely to stop this drift, matched a fence with
  `trim_end()` and no `trim_start()` — so every INDENTED fence was invisible,
  and three existed, two teaching a spelling the parser rejects. A guard that
  cannot see a class of input is worse than none, because its count reads as
  coverage: 40 blocks looked like the whole set and was five short. Now 49
  blocks, 45 parsed. Same family as the three defects this session found
  PINNED by tests asserting them and as #0040's uncompilable feature —
  **a silent behaviour in this tree usually arrives with something that
  blesses it**, so finding the defect and finding its blessing are one job.
  `docs/design-issues.md` is now readable as history (bodies and vocabulary
  untouched; status lines added), which surfaced **#50's reversal — a decision
  to drop `min_latency` that phase 67 reversed and nobody recorded**. Issues
  #0042–#0045 filed, of which **#0042** matters: a subscriber's
  `max_transport` is legal grammar the checker honours, `model::SubContract`
  has no transport field, so `derive` reads the topic's value alone and the two
  copies of one derivation disagree on route totals. Roadmap:
  `docs/roadmap/phase-81-the-docs-describe-the-code.md`.

- **2026-09-21**: **`$(dirname)` was not what `ros2 launch` resolves, and the
  IR feature had stopped compiling.** (#0034) `$(dirname)` came from
  `Path::parent()` on the launch path as typed, so a bare `f.launch.xml` gave
  `""` and `./f.launch.xml` gave `"."`. The first turned
  `$(dirname)/../config/x.yaml` into `/../config/x.yaml` and failed the parse
  naming a path the user never wrote — the natural thing to type from inside a
  `launch/` directory, and Autoware-style trees use `$(dirname)/../config/`
  pervasively. The oracle settles the shape of the fix: `launch` takes
  `os.path.abspath` FIRST and only then `os.path.dirname`, so `$(dirname)` is
  absolute for EVERY form, which makes the `"."` case a divergence too.
  Deliberately `abspath` and not `fs::canonicalize` — see the parser bullet
  above for why symlink resolution would break `--symlink-install`. Found on
  the way: the Python frontend never set a current file at all. Verified as a
  negative control (stash the source change, keep the tests: 6 of 7 fail, one
  with the reporter's message verbatim) rather than by the tests merely
  passing after.
  (#0040) `cargo test -p play_launch_parser --features ir` had not compiled
  since the `<timer>` work added `dropped_actions` to `LaunchTraverser`: three
  of five struct literals were updated and the two behind `--features ir` were
  not, because no default build compiles them. `ir_evaluator.rs` had even been
  given the loop that READS the field while its initializer never got it — a
  half-finished edit in a file nothing builds. **Nothing ran the suite**: no
  justfile recipe, no CI job, only a command in this file. So the fix ships
  with `just test-ir`, called by `just test-all`. 501 tests, 501 passed (458
  default + 43 IR). Same family as the stale-submodule misdiagnosis and #0020:
  the artifact looks right because the thing that would go red is never built.
  Planned with them: **phase 79** (runtime enforcement is a gate, or says it is
  not — #0031/#0032/#0033) and **phase 80** (the plan and what was applied —
  #0035). Phase 80's premise sharpened on verification: the composable
  co-location warning cannot fire on any user path, because `up` has only
  `SchedPlan::from_model` since 47.B3 and that leaves `chain_member_nodes`
  empty — while the comment above the call claims the opposite.

- **2026-09-11**: Issues #0023 and #0024 resolved — **a bundle can now say
  why a launch failed, and `run` no longer loses a race with itself.**
  (#0023) play_launch wrote no log of its own into `log_dir`, so the golf
  cart bundle in which six of 84 composable loads vanished could not answer
  what happened; every witness line was terminal-only. Every run verb now
  writes `play_log/<ts>/play_launch.log` (header: version, argv, config;
  then `play_launch=debug,ros_launch_resolve=debug` regardless of the
  terminal's `RUST_LOG` — measured ~30 KB a run; `PLAY_LAUNCH_LOG_FILE`
  overrides) plus `run_info.json` and a copy of `--config`; lines logged
  before the directory exists are buffered (4 MiB cap) and land first —
  chosen over creating the directory earlier, which would leave an empty
  bundle and a moved `latest` behind every failed parse. At
  startup-complete `commands/startup_reconcile.rs` compares DECLARED against
  `Loaded` per container and reports a shortfall at `error` naming the
  container and every missing FQN; `all nodes ready` prints only when there
  is none (exit code unchanged: `--on-startup-failure exit` already covers
  a Failed composable). The drop itself is not reproducible on `main` — the
  vehicle ran 0.9.0, before phase 64, and the request died inside DDS
  between `client.call()` and the service — but the seven places on the
  socket path where a frame or outcome could go missing with only a
  `debug!` (or nothing: `send_load` returned `Ok(seq)` for a frame the
  writer task never got) now warn or fail by name. Found on the way:
  **stall detection was inert for the case it exists for** — `note_report`
  took its first CPU sample only when `cpu_ms > 0`, and a constructor that
  SLEEPS reads `utime=0 stime=0` for its whole life, so `check_for_stalls`
  never ran; a `constructing` frame with a pid now counts as a sample.
  (#0024) `play_launch run` inside `systemd-run --user --scope` failed at
  spawn with a bare `Operation not permitted`. Not the scope and not
  `pre_exec`: strace shows std's own `setpgid(0, pgid)` in the child racing
  `wait4(anchor)` in the parent — `run` wired its web server to a throwaway
  shutdown channel, the server ended a millisecond after starting, `run`'s
  main loop read any finished background task as end-of-run, shutdown
  reaped the anchor zombie holding the process group, and a node still
  being spawned found no group (EPERM, not ESRCH, for a group with no
  member in the caller's session). `launch` hands its web server the real
  channel and was never affected; every `run` test used `--disable-all`,
  which has the same effect, so the suite was green. Reproduced 1/31 on an
  idle host, 3/3 with a 20 ms delay injected on `setpgid`; the reporter's
  loaded machine lost the race every time. Fixed three ways: the anchor is
  no longer reaped at shutdown (the group outlives every spawn; the sweep's
  `waitpid(-pgid)` reaps it), `run`'s web server is on the run's shutdown
  channel, and every child-side step (`setpgid`, `PR_SET_PDEATHSIG`, cgroup
  join, OOM bias, the container's control fd) names itself in the node's
  `err` file with one allocation-free `writev` rendered before the fork,
  which the parent reads back into `Unable to start: … — pre_exec:
  setpgid(0, N) failed: EPERM (errno 1)`. The `run` SIGTERM hang once named
  here as still open was fixed 2026-10-09 as #0061. Issues:
  `docs/issues/archived/0023-*`, `archived/0024-*`.

- **2026-09-08**: Phase 76 — **the topic graph the launch file already
  states.** Found while reviewing R6: the Autoware model resolved to 119
  nodes and **0 topics**, because `structure.topics` came only from
  contracts (four scopes of eighty-three) while **62 nodes carried 371
  remaps** nothing read. Every graph rule — criticality propagation,
  `scope-budget`, the fault-reaction walk — was computing over an empty
  graph and reporting clean. A remap carries no direction, but it carries a
  convention: `remap_direction` reads `input`/`in`, `output`/`out` and a
  bare `/diagnostics` in ONE place. A contract always wins, undecidable
  remaps are COUNTED not guessed (a wrong direction invents a causal edge
  every rule inherits; a missing one only leaves the graph sparse), and
  derived topics carry provenance so `dangling-entity` skips them.
  **Autoware: 0 → 110 topics, 48 wired both sides, 114 edges, a 19-node
  ancestor closure for `vehicle_cmd_gate`.** It immediately proved the R6
  review mechanically: `autonomous_emergency_braking` shares all 19 of its
  ancestors with the pipeline it would bound, and `vehicle_cmd_gate` is
  itself an ancestor of `mrm_emergency_stop_operator`. Ground truth for
  direction already exists in `interception/events.jsonl` and is the next
  step. Roadmap: `docs/roadmap/phase-76-graph-from-remaps.md`.
  Also: nano-ros PR #601 merged, so `node_concurrency` left the census
  baseline — the census noticed, because it fails in both directions.

- **2026-09-07**: Phase 75 — **operational modes**, the axis deferred in
  phases 67, 68 and 71 (manifest `v0.1.32` → **`v0.1.33`**). `functions.<f>`
  names a guard group; `modes.<m>` carries `requires` (fact), `fallback`
  (the ordered ladder), `reaction` and `overrides`. A hazard's `reaction:`
  may name a MODE, and then the ladder IS the reaction — phase 71's
  single-path form is the one-rung case, byte-identical. Three rules:
  `ladder-rung-budget` (each rung against the ftti in its own right — a
  graded reaction is a promise, not just a step toward the floor),
  `ladder-unterminated` (**a last rung requiring something the hazard's own
  guards remove is not a floor**), `mode-requires-unguarded`.
  `modes.<m>.overrides` is `contract-axes.md` §3.3's mitigation cashed in:
  every requirement keeps ONE value where declared, and a mode pins another
  by naming its contract path — no scalar becomes a map, so no reader
  changes. **A defect the good fixture caught at once**: override targets
  are dotted and scope-path names contain dots (`safety.stop`), so
  positional splitting fired `override-target-missing` on a CORRECT
  contract; the target is now read section-from-front, field-from-back.
  Runtime: `mode-availability` once per transition
  (`mode 'driving': LOST — falling to 'stopped'`, observed in `just
  fault`), and `terminal_reaction_path` shared with `measure`, which
  otherwise read a mode-shaped reaction as no reaction at all. **Autoware**:
  the real four-mode ladder proves `comfortable_stop` cannot cover a 2 s
  interval (500 + 4000 = 4500 ms) that the emergency floor beneath it can.
  **The checker runs per mode**: for each mode whose `overrides:` differ,
  the pass clones the index, applies them to the declaration AND the
  resolved copies the checks read, re-runs the requirement checks and DIFFS
  against the default — only what a mode introduces is reported
  (`mode:<rule>`). Two corrections: the re-run must not be called from
  inside the function it re-runs (that recursion had no floor), and an
  override `override-target-missing` rejects must not reach the arithmetic,
  or one override gets two answers. Roadmap:
  `docs/roadmap/phase-75-operational-modes.md`.

- **2026-09-06**: Phase 74 — **the contract's QoS reaches the running
  node** (manifest `v0.1.31` → **`v0.1.32`**). `contract-axes.md` §4 ruled
  "derive always, apply where accepted, report where it cannot be" and
  nothing applied. The resolver now writes `qos.deadline`/`liveliness`/
  `lease_duration` into the node's parameters on the model as rclcpp's
  `qos_overrides.<topic>.<entity>.<policy>` — into BOTH `params` and the
  ordered `param_sources`, because a spawn renders only the second (the
  first run's overrides never left the model while the acceptance report
  said "accepted"). `up` reports acceptance by VALUE: a node that opted in
  declares every `qos_overrides.*` parameter itself, so a name proves
  nothing. Two more defects on the way: `automatic` liveliness is asserted
  by the participant and cannot lapse for a silent publisher
  (`manual_by_topic` can); rclcpp takes a QoS event only when a callback is
  registered for it. `just fault` now: DDS reports the lapse **99.3 ms**
  after the last publish, from a number in the contract, no watchdog code
  in the detection path. Roadmap: `docs/roadmap/phase-74-contract-qos-applied.md`.

- **2026-09-06**: Phase 73 — **the fault observer runs live.**
  `runtime_enforcement::RuleEngine` already consumed every interception
  event including phase 36's DDS liveliness/deadline events; it lacked the
  hazard vocabulary and a clock. `ContractView` now carries a `HazardWatch`
  per model hazard; the engine emits `hazard-detected` (DDS event on a
  guard, or a silence **tick** — a dead topic never produces an event, so
  the interception consumer's 10 ms poll now calls `tick()` — judged
  against `max_age` or ten median periods), `hazard-reaction` (first sink
  publish after the fault with **no guard provenance**, the phase 71 W3
  rule) and `hazard-recovered`. **The first run found the reaction landing
  before the observer's own threshold** (106 ms vs 207 ms: the node's
  watchdog is faster than ten periods by construction), so sink publishes
  are buffered and detection looks back. `just fault` now checks live
  against post-hoc: **103.55 ms both**. Also this date: phase 72 (below) and
  nano-ros PR #601 (`work/phase-434-contract-seams`, from a separate clone)
  reading `node_concurrency`/`max_jitter_ms`/`miss` and serialising
  undeclared nodes' callbacks by default. Roadmap:
  `docs/roadmap/phase-73-live-fault-observer.md`.

- **2026-09-06**: Phase 72 — **criticality is a consequence of the
  hazards** (manifest `v0.1.30` → **`v0.1.31`**). `criticality-from-hazards
  .md` (Aug 7) argued the `high|medium|low` label is a bare ordering with no
  meaning and should be allocated inward from an outcome, the way every
  safety standard does it; phase 71's `hazards:` made that possible. A node
  that **feeds** a guard (its publishers and their upstream causal closure,
  state edges included), **detects** one (a subscriber with `on_violation`)
  or **reacts** (the walk to the safe state) takes the hazard's severity,
  max over hazards. `severity_levels:` declares the scale (default ISO
  26262's `[QM, ASIL_A..ASIL_D]`); out-of-scale is `severity-unknown`, not
  the silent `None` the old parser had. The model carries it as
  `Contracts.node_criticality`, and ros-contract's `derive` crate reads that before
  any label. Since phase 90 G5 a label on a node a hazard reaches is an
  error, `derivable-criticality` (agrees) / `criticality-mismatch`
  (disagrees), fixed by deleting it; the severity-to-criticality map is
  ros-contract's (`types::severity`, `Criticality::from_severity`). A node no hazard
  reaches keeps its label — the underivable case, which is why the key stays live as
  `Kind::Consequence` (the pinned list is now two). `rt_av_demo`'s three
  `high` labels all derive from `drive_blind`; schedule byte-identical.
  **Census blind spot found**: `hazards.<h>.severity` was write-only and
  reported consumed because every `Diagnostic.severity` read matches the
  name — the false-positive shape of a common field name. Roadmap:
  `docs/roadmap/phase-72-criticality-from-hazards.md`.

- **2026-09-06**: Phase 71 — **fault detection and reaction** (manifest
  `v0.1.29` → **`v0.1.30`**). The contract could say a rate must hold and
  not what happens when it does not. ISO 26262's number is the fault-tolerant
  time interval, and its three supervision kinds (alive, deadline, logical)
  were already the three things the contract declared — so the vocabulary is
  one requirement (`hazards.<h>.ftti`, with `guards` that compose as
  `all_of` and a closed `on: omission|late|loss|reported`), one reaction edge
  (`sub.<e>.on_violation: {on, reaction, within, mechanism}` on the
  subscriber that detects — the `cmd_vel` timeout of every mobile base), one
  fact (`paths.<p>.safe_state: {emits, settle}`), and everything else
  derived. **FDTI** = the fastest detector among a guard's subscribers that
  REACT; **FRTI** = a walk over reaction edges (an `on_violation` at the
  guard, then `on_violation` or ordinary input-triggered paths onward — a
  reaction is a real message) plus the sink's settle. Six rules;
  `fault-reaction-budget` names every term. **Two arithmetic defects caught
  by the first fixture**: a rate floor is not a detector (nothing fires when
  a period passes), and the reaction route is not the critical path (the
  dead lidar's sampling period was being charged). **Verified**: `just
  fault` in `rt_av_demo` kills the lidar's data mid-run — observed 104 ms
  against derived 107 (lease 100 + route 7) — after `measure` learned that
  a reaction is the first sink publish carrying **no upstream provenance**
  (a naive "first publish after" reported 11 ms: the brake answering the
  last scan). **Autoware**: overlay contracts with 1.5.0's own parameter
  numbers derive 500 + 244 + 1200 = 1944 ms across three real nodes in three
  launch files — fits 2 s, fails 1.5 s, and nothing performed that sum
  before. `check --emit diagnostics-params` prints `diagnostic_updater`
  parameters from declared bounds: the adoption path for a system with no
  hazard analysis. Roadmap: `docs/roadmap/phase-71-fault-reaction.md`.
  Design: `docs/design/fault-reaction-primitives.md`.

- **2026-09-06**: **The census's advice, taken — and it found a rule reading
  the copy.** The 18 `derivable-rate`/`derivable-min-rate` copies in our own
  fixtures are deleted (`rt_workspace`, `contract_derived_chain`,
  `contract_w1d`; `contract_rates` keeps two as the test). `rt_workspace`'s
  derived schedule is byte-identical. But `sync-feasibility` went SILENT on
  `contract_w1d`: the per-manifest rule reads `topics.<t>.rate_hz` — the
  declared copy — so deleting it where `derivable-rate` said to turned a
  real warning off. Exactly the census's class of defect (a consumer that
  reads transport), found by following the tool's own advice. The resolver
  now runs the same comparison on `derived_rate_hz`
  (`check_sync_feasibility_on_derived_rates`), only where an input's rate
  is derived but not declared, so the two never double-report.

- **2026-09-06**: Phase 70 W5 — **the jitter vocabulary verified on a
  running system.** `jitter-range` and `measure`'s floor were checked only
  by unit tests, and `rt_av_demo` could not be the oracle: a fixed `burn_ms`
  has ≈0 jitter, so no measurement can tell a correct rule from a vacuous
  one. `burn_jitter_ms` makes the detector alternate `burn∓j`, so the true
  spread is `2j` BY CONSTRUCTION — the same move that made it a cost oracle
  in phase 58. `just jitter` (in `examples/rt_av_demo/`) runs with `j=3`,
  measures (floor 5.01, p99 11.04, spread **6.03 ms vs 6.0 true**), writes
  three overlay contracts and checks each verdict against the run: a bound
  under the spread is REFUSED, one over it passes, and the same tight bound
  with no floor is reported unverifiable while the run visibly violates it —
  which is the whole argument for measuring the floor. Roadmap:
  `docs/roadmap/phase-70-consumer-census.md` §W5.

- **2026-09-06**: **The dlopen'd Python half lost the caller's namespace and
  dropped every include** — parity gate red on `main` (`composable: Rust=59
  Python=70`, nodes at `/component_state_monitor/...` on one side and
  `/system/component_state_monitor/...` on the other). 0897 W3 split the
  parser into a driver and a `pyexec` object that each statically link
  `play_launch_parser`, so each has its OWN thread-local `LaunchContext`;
  0935 carried `configs` in and `nodes/containers/load_nodes` out, and
  nothing else. Two gaps: (1) the request carried no `namespace_stack`, so
  every `Node`/`ComposableNodeContainer`/`ComposableNode` a `.launch.py`
  declared read `get_current_ros_namespace()` from the object's fresh
  context and landed at `/`; (2) `ExecCaptures` carried no `includes`, so
  every `IncludeLaunchDescription` died with the object's context —
  `component_state_monitor.launch.py` returns one container and ELEVEN
  includes, and the eleven were the missing composables. **ABI 2 → 3**, on
  purpose: both new fields are serde-defaulted, so a v2 object would ACCEPT
  a v3 request and answer it wrong, which is precisely the silent shape the
  version exists to refuse. This is #0021's class — a composable's namespace
  wrong in the RUNNING topology — and the parity gate is what caught it,
  which is why `just test-all` runs it. Three boundary tests in
  `pyexec/src/c_abi.rs` pin it.

- **2026-09-11**: issue #0028 — the same boundary, third gap: the request
  carried no **`global_parameters`**, so an XML `<set_parameter>` or a
  `SetParameter` from an earlier `.launch.py` (Autoware's vehicle-info loader)
  was invisible to the next file's `OpaqueFunction`, and every Autoware sensor
  pipeline died with `KeyError: 'rear_overhang'` — the golf-cart stack could
  not use the Rust parser at all. **ABI 3 → 4.** Pinned over the wire in
  `c_abi.rs` and through the real loader in `pyload/tests`; the in-process
  backend shares the host context and cannot see this class of bug, which is
  why the loader test exists.

- **2026-09-11**: issues #0029 and #0030 — **required include arguments.**
  launch's `IncludeLaunchDescription.execute` demands every no-default,
  non-conditional, non-opaque declaration of the included file among the
  include's OWN arguments; the parent's scope never counts. The Rust parser
  took values from the parent scope (0029, XML/YAML targets) and, on the
  Python path, handed the parent's whole scope over as the include's
  arguments while the `DeclareLaunchArgument` stand-in never raised for an
  unset argument (0030). Both now refuse with launch's own messages.
  Declarations cross the boundary in `ExecCaptures.declared_arguments`,
  **ABI 4 → 5**, with the executor stamping `opaque` around `OpaqueFunction`.
  One stated ordering difference: an included `.launch.py` whose required
  argument is neither passed nor in scope reports the `DeclareLaunchArgument`
  message, where launch reports the include's; both name the argument.

- **2026-09-06**: Phase 70 W4 — **the leftovers** (manifest `v0.1.26` →
  **`v0.1.29`**; `v0.1.27` ships with one failing test, use `.28`+).
  **`kind` column** on `field_table.rs`: `Meta | Fact | Requirement |
  ByEndpoint | Consequence` per live row, rendered in the format reference;
  a test pins the live consequences to exactly `topics.<t>.rate_hz`, so a
  new second-copy field cannot land without the census being told.
  **`criticality` is closed** (`high | medium | low`): `urgent` used to
  schedule a node as if nothing had been declared, via a debug log.
  **Cross-scope `qos-match`** now checks liveliness and the lease in the
  resolver's merged graph — the copy that sees a publisher and a subscriber
  in different files, which for a lease is the normal case. **The `_ms`
  spellings are retired**: nine aliases are parse errors naming the
  canonical form; 135 occurrences migrated across both repos;
  `deprecated-unit-suffix` deleted with them. Roadmap:
  `docs/roadmap/phase-70-consumer-census.md` §W4.

- **2026-09-06**: Phase 70 W3 — **the agreement metric.** `chains:` was
  retired on a provenance argument made by hand; nothing counted, so nothing
  could say when the next field had earned the same.
  `scripts/derivation_census.py` runs `check --format json` over every
  launch fixture and tallies the resolver's own verdicts per derivable field:
  agree (`derivable-*`), disagree (`*-mismatch`), underivable (no verdict —
  `once`, `spontaneous`, an external publisher, a cycle). A second derivable
  field landed with it: a publisher's `min_rate_hz` is the topic rate one hop
  earlier, so `derive_and_check_endpoint_rates` emits `derivable-min-rate` /
  `min-rate-mismatch` (attributed only where the topic has ONE publisher —
  with several the derived rate is their sum), and `derived-rate-hierarchy`
  keeps the subscriber requirement checked after `topics.<t>.rate_hz` is
  gone. **Result: 24 authored topic rates — 10 agree, 0 genuinely disagree
  (the 3 are in fixtures whose header says DELIBERATELY), 11 underivable.**
  The third column is the finding: the underivable ones sit on chains driven
  by `external: pub`, where the declaration is the only source of the number.
  So the retirement W3 licenses is narrower than `chains:`'s — delete the
  copies the `derivable-*` infos name, keep the declaration where the graph
  returns `Unknown`. Roadmap: `docs/roadmap/phase-70-consumer-census.md` §W3.

- **2026-09-06**: **Wrong types are errors, and `measure` produces the
  floor** (manifest `v0.1.25` → **`v0.1.26`**). Phase 69 made an unknown KEY
  an error; a wrong TYPE was still `None` — `max_count: 5`, `rate_hz: "100"`,
  `lifecycle: "true"`, a bare-scalar `output:`, a mapping where a string
  belongs all deleted the declaration in silence and `check` reported clean.
  Every typed helper in `types/src/parse.rs` now takes the context and
  returns `Result`; absent stays `None`, another type is a `ParseError`
  saying expected/found/where. Quoted number and quoted boolean get their own
  wording ("remove the quotes"); list elements must be scalars; `depth: -1`
  is rejected; `input:` keeps its single-name form. Nested blocks (`drop:`,
  `miss:`, `qos:`, `sync:`) now report at their own path. Separately:
  `jitter-range`'s info pointed at `play_launch measure` for the floor and
  `measure` had no notion of one. `Dist` gained `min`; the fragment prints
  `nodes.<n>.paths.<p>.min_latency: <best response>ms` per measured path as
  comments under a header saying it belongs in the CONTRACT — stdout stays
  pasteable under `overrides:`.

- **2026-09-06**: Phase 70 W2 — **the rulings** (manifest crate `v0.1.23` →
  **`v0.1.24`**). Every field W1 found unread got a decision, by one test:
  what would it *check* if it were read? No checkable claim → deletion.
  **Deleted**: `exclude_patterns` (three mentions, two contradictory
  documented meanings, neither implemented; `external:` is the read way) and
  `correlation` (`timestamp`/`latest` is `sync:` present/absent, which three
  rules and rate derivation read). Both are parse errors naming the
  replacement; old models still load (golden keeps `correlation:` on disk).
  **Implemented**: `rate-hierarchy` now checks the UPPER bounds
  (`pub.max_rate_hz >= topic.rate_hz >= sub.max_rate_hz`); `qos-match`
  applies the DDS matrix to `liveliness` and `lease_duration` (a publisher
  asserting less often than the subscriber's lease is one it will
  periodically declare dead); new `jitter-range` checks
  `max_latency − min_latency > max_jitter` when BOTH bounds are declared, and
  reports an absent `min_latency` as unverifiable (info) — the first draft
  read absence as zero and blocked model emission on `contract_w2`; an
  absent floor is unknown, not 0. **Kept**: the four
  model-side copies (`node_concurrency`, `srv_endpoints`, `max_response_ms`,
  `tolerance_ms`) exist for nano-ros, which does not read them yet; deleting
  them would re-open phase 68 W5's seam. Baseline is now four lines, all
  nano-ros's debt. `just check-field-census` still gates. Roadmap:
  `docs/roadmap/phase-70-consumer-census.md` §W2.

- **2026-09-09**: Phase 77 — **the inferred graph, measured; and the
  interceptor could not see a remap.** Phase 76 filled the topic graph from
  the launch file's remaps and nothing had checked an edge of it against a
  running system. `interception/endpoints.tsv` now records every publisher and
  subscription CREATED (from the two init hooks), and
  `scripts/verify_graph.py` grades the model against it —
  `just verify-graph` in the Autoware fixture. Endpoints rather than
  `events.jsonl` on purpose: that file records MESSAGES, and a subscription on
  a pipeline whose sensor is absent looks there exactly like one that does not
  exist. Measured on the same run: **982 endpoints created, 63 carrying a
  message** — grading by traffic would have called the other 919 missing.
  **The first thing it found was ours.** `expand_topic_name` expanded
  `~/input/odometry` and then applied remap rules through
  `rcl_get_global_arguments`, **a symbol rcl does not export** (it appears once
  in the whole tree, inside a doc comment in `rcl/remap.h`). The optional group
  was all-or-nothing, so it was `None` on every installation and the
  un-remapped expansion was used unchanged: the interceptor recorded
  `/control/control_evaluator/input/odometry` where `ros2 node info` said
  `/localization/kinematic_state`. Not just a verification problem — **every
  consumer keyed by topic** (frontier, stats, the Chrome trace, `measure`) was
  naming remapped topics wrongly on any launch file that remaps. It survived
  because **no fixture in the tree had a remap**; one does now, and the test
  asserts the remapped name present AND the un-remapped name absent (asserting
  only the first passes on a build that records both). Replacement is
  `rcl_node_resolve_name`, the one call rcl makes itself, tried for
  already-absolute names too since `-r /a:=/b` is legal and the old
  leading-slash fast path skipped it.
  **The verdict on phase 76: 256 of 269 inferred edges confirmed, ZERO
  contradicted.** The convention did not get one direction wrong. Of the 13
  real misses, **six are services** — `~/output/…/operate` is a service
  client and Autoware spells a client like a publisher, so the inference
  cannot separate them; the causality is real, only the kind is wrong, which
  errs toward more coupling and is the safe direction for an independence
  test. Four are dangling remaps in Autoware's own launch files, three
  conditional endpoints the run did not select. The verifier was checked
  against a deliberately corrupted model (five topics with their sides swapped
  gave nine contradictions and exit 1), so `contradicted 0` is a result rather
  than a rule that cannot fire.
  **Then: what does the graph say about Autoware? Nothing, twice, and both
  structural.** `check` returned at "No manifests found" before rendering any
  cross-scope diagnostic — right while the graph was empty, wrong once one
  exists that no manifest produced, because `causal-dag-global` needs no
  declared requirement to have an opinion. And **`build_global_graph` took its
  VERTEX set from the manifests only** while step 2 built edges from
  `index.topics`: 114 edges between **0 vertices**, dropped by every consumer
  that asks `graph.nodes` whether an endpoint exists. Phase 76 delivered edges
  and no vertices and reported clean. `ManifestIndex::derived_nodes` now seeds
  a vertex per derived node, carrying **structure only** — no paths, no
  costs, no concurrency — so cost rules still report incomplete evidence while
  reachability rules can walk. A third defect the grading found: the derived
  graph names an un-named node by the dump's un-numbered FQN while
  `structure.nodes` keys it from the executable **plus an ordinal** (#0017),
  so the model's own `structure.topics` named 26 endpoints on nodes absent
  from its own `structure.nodes` — and they graded as "the node wired
  nothing", which reads as a node that failed to start. With all three,
  Autoware's planning simulator
  reports **11 causal cycles from a tree with zero contracts**: six are the
  simulator closing the physical loop (the case the rule's own message calls
  legitimate), two are the service misclassification, and
  `vehicle_cmd_gate ↔ external_cmd_converter` is a genuine feedback pair and
  the candidate for a missing `state: true`. Roadmap:
  `docs/roadmap/phase-77-graph-verified.md`.

- **2026-09-05**: Phase 70 W1 — **the consumer census: which fields are
  actually read.** Phase 69 made the grammar enumerable, which says what is
  LEGAL; this says what is READ. The four fields retired in phases 67/68
  (`semantics: age`, an endpoint's `jitter`, `lifespan`, `max_response`) were
  each found by hand, after shipping, by the same procedure — grep the field,
  read every hit, notice they are all *transport*. `scripts/field_census.py`
  does that procedure: it classifies every `.<field>` read as **transport**
  (parse, serialize, model lowering, merge equality, deprecation lint, graph
  export, CLI reporting) or **consuming** (a check rule, mapper arithmetic,
  the executor, a runtime monitor). Zero consuming reads means write-only:
  delete it, or write the rule it waits for. `--check` gates `just check`
  against `scripts/field_census_baseline.txt`, and fails in BOTH directions —
  a baseline listing fields someone has since wired up hides the next one that
  goes unread.
  **140 fields: 131 consumed, 9 unread.** Four are new findings.
  `exclude_patterns` has **three mentions in the entire codebase** — the table
  row, the struct, the parse line — so a manifest that "deliberately does not
  describe" a node still gets `dangling-entity` for it: the suppression
  suppresses nothing. `correlation` is parsed, exported to the causal graph and
  lowered to a `model::Correlation` enum with no arithmetic branching on it —
  exactly `semantics: age`'s shape. `lease_duration` drops the liveliness half
  of QoS while `qos_match`/`qos_compat` check the other four policies.
  `max_rate_hz` has no rule while `min_rate_hz` has two, which is backwards for
  queue overrun — the OVER-FAST publisher is the one that overruns a
  subscriber.
  **Three decisions make the verdict trustworthy rather than merely
  automatic.** nano-ros is IN scope (it builds `MapperPath` from the model, so
  a model field only it reads is consumed) but its **vendored copy of this
  repository** is not — counting that would let a field look consumed
  downstream on the strength of the lowering code that is transport here.
  Tests are ignored, because a test can exercise a field the product never
  reads, which is how a vacuous test looks from outside. And the grep errs
  toward reporting MORE reads, so "write-only" is conservative while
  "consumed" is not proof — every finding was confirmed by hand.
  **A cross-repo correction the census forced.** The 2026-08-29 entry below
  records phase 68 W5 as having closed both contract seams with nano-ros
  reading `node_concurrency` and `max_jitter_ms` from the model. **That is not
  true of nano-ros in any branch as of 2026-09-05**: nothing there mentions
  `node_concurrency` or `claims_concurrency`, its phase 379 is a different
  phase (API parity with the ROS 2 client libraries), and its real reads of
  `model.contracts` are `node_paths`/`pub_endpoints`/`sub_endpoints` only. The
  seam is still open, and open in the way with teeth: absent `concurrency:`
  means everything serialises, while their `PlanCallbackGroup` infers groups
  and gives an uncoupled callback its own `Reentrant` — opposite defaults,
  each picked silently. Roadmap:
  `docs/roadmap/phase-70-consumer-census.md`.

- **2026-09-05**: **The shipped binary could not parse a single `.launch.py`
  file, or evaluate `$(eval ...)`, on `main`.** 0897 W3 split the parser into
  a driver that links no `libpython` and a `pyexec` cdylib it `dlopen`s at
  runtime — and nothing built the second artifact. `pyexec` lives in the
  parser's own cargo workspace (`src/ros-launch-resolve/parser`) while
  `play_launch` is one ament_cargo package in `src/`, so `colcon build` never
  reached it. The failure mode is the quiet one: the driver WARNS and carries
  on, and its message ends with "re-run with `--parser python`", so it reads
  as a parser limitation rather than a missing file.
  `just build-pyexec` builds it `--features extension-module,abi3` and places
  it beside the binary; `build-rust` and `build` call it, `bundle_wheel.sh`
  puts it in the wheel's `lib/` (which is `bin/../lib`, the driver's second
  search path), and `check-layer2-isolation` builds and places it too — that
  gate was failing 3/3 for exactly this reason, and its `libpython linked`
  check is NOT the same question (that one is `--parser python`'s
  `auto-initialize`, a separate and still-correct dependency).
  Both features are load-bearing: `extension-module` leaves the `Py_*` symbols
  undefined so they resolve against whatever interpreter was dlopened, and
  `abi3` restricts them to the stable ABI so a CPython other than the build's
  own works. Both the recipe and the gate assert `ldd` shows no libpython —
  a cdylib that quietly linked one would load only against its build
  interpreter, which is the pin 0897 W3 removed.

- **2026-09-05**: Phase 69 — **the contract grammar is enumerable, and an
  unknown key is an error** (manifest crate `v0.1.20` → **`v0.1.22`**).
  `types/src/parse.rs` is 1695 hand-written lines that, until now, had **no
  unknown-key rejection anywhere**. Measured on `contract_rates`:
  `max_latencyy: 5ms` silently deleted a budget and `rate_hzz: 100` silently
  deleted the declaration the `derivable-rate` rule reads — so **the one
  diagnostic pointing at the mistake was silenced by the mistake**, and
  `check` reported `1 clean, 0 with errors`, exit 0. The opposite ruling
  already existed one layer up: the launch XML parser's `attr_spec.rs`
  allowlists (2026-07-31) error on an unknown attribute.
  **The grammar lived in three places nothing compared** — the structs, the
  reader, and `docs/launch-manifest.md` §Format Reference. Of 66 struct
  fields, 22 were absent from that reference and **six appeared nowhere in
  the 1752-line document at all** (`lease_duration`, `min_latency`,
  `concurrency`, `exclusive`, `max_count`, `tolerate`). A "formal
  specification" was therefore not a writing task: nothing could tell you such
  a document was complete, because nothing enumerated the language.
  `types/src/field_table.rs` (102 rows, 18 contexts) is now the single source
  — `parse.rs` consults it at every schema-key context and
  `docs/format-reference.md` is **generated** from it with a test that fails
  on drift (`UPDATE_FORMAT_REFERENCE=1 cargo test -p
  ros-launch-manifest-types`). The ten author-keyed containers (`nodes:`,
  `topics:`, `pub:`, …) have **no `Context` variant at all**, so an allowlist
  structurally cannot reach them — the exemption is data, not an omission.
  **A worse defect was found while probing, and it inverts the value of any
  rejection**: a parse failure was a bare `warn!` that **dropped the file
  whole** and left `check` at exit 0, so one stray key stopped every contract
  in that file from being checked, silently — while the documented exit
  contract in `verbs/check.rs` claimed a manifest-load failure returned
  `Err(..)`. Fixing that was a *precondition*, not a follow-up:
  `ManifestIndex::load_diagnostics` is kept apart from `merge_diagnostics`
  because the file it names is ABSENT from `index.manifests`, so every
  per-manifest tally would otherwise count it as clean. It prints first,
  counts in `total_errors`, drives exit 1, and refuses model emission.
  "No manifests found" and "found, but none could be read" are now different
  verdicts.
  **The severity was measured before it was chosen.** Across 42 distinct
  contract files and 132 canonical key paths, **exactly one key was dead** —
  `srv.<endpoint>.request` in `manifest_ndt`, itself a second copy of the type
  already on `services.trigger_ndt.type`. One fixture fix, so a hard error
  rather than a deprecation window. (`sched/src/platform.rs` already carried
  `deny_unknown_fields`; the contract parser was the outlier.)
  **The check found a vacuous test on its first run.**
  `checker_tests::test_clean_pipeline` declared its scope path's two topics
  under **top-level `pub:`/`sub:` blocks that were never grammar**, so the
  path named topics that did not exist and `errs.is_empty()` passed for the
  absence of a check rather than the success of one — the same shape as phase
  68's three. It now shrinks the budget below the pipeline total and requires
  `scope-budget` to fire. `segments:` was found the same way: phase 68 named
  it in the `chains:` migration message but never rejected it.
  **Three details that mattered.** A removed key keeps its own dedicated
  message (`chains:`, `jitter:` name their replacement; the generic check is
  only the backstop). The "did you mean" suggestion is **budgeted by key
  length**, because the corpus holds four genuine near-miss pairs
  (`min_latency`/`max_latency`, `pub`/`sub`, `srv`/`sub`,
  `sync.tolerance`/`miss.tolerate`) an unbudgeted nearest-wins would confuse.
  And `parse_qos` took no `ctx`, so a bad QoS key reported at the document
  root.
  **Still open** (phase 70): the `kind`/`consumer` columns — deliberately NOT
  added blank, since a column nothing fills is the write-only field this
  campaign removes; **wrong TYPES are still silent** (`max_count: 5` as an
  integer, a bare-scalar `output:`, a quoted number in any `yaml_f64` field);
  free-string values (`qos.reliability`, `criticality`) accept anything; and
  `max_latency_ms` is still the **majority** spelling (14 files vs 10).
  Roadmap: `docs/roadmap/phase-69-contract-field-table.md`. Reference:
  the manifest repo's `docs/format-reference.md`.

- **2026-08-29**: Phases 67/68 complete — **`chains:`/`segments:` are gone; a
  route is derived, never written.** A contract now states an end-to-end
  requirement as a scope path — two ends and a budget — and the route between
  them is computed from the `trigger:`/`output:` facts the nodes already
  declare. A contract still carrying `chains:` is a parse error naming the
  replacement (manifest crate **`v0.1.5` → `v0.1.17`**; three manifests, via
  `just bump-manifest`).
  **`semantics: age` was deleted rather than migrated.** It looks like a lost
  requirement and is not: *nothing ever branched on `ChainSemantics`* — no
  check, no mapper, no arithmetic — so `age` and `reaction` produced identical
  results. It was a write-only field of exactly the kind `contract-axes.md` §2
  is about; a subscriber's `max_age:` is what states staleness, and
  `lifespan-age` reads it.
  **Equivalence was checked by PROVENANCE, never by the numbers**, and that
  distinction is the whole lesson of this phase. `rt_workspace`'s three-node
  system yields the same two priorities under plain budget ranking with no
  chain at all, so a numeric comparison passes while the derivation is not
  being used — `derived(chain_aware: non-chain budget_ms=5) -> prio 39` reads
  identically to `derived(chain_aware: points_to_cmd segment drain 2/2) ->
  prio 39` in every column except the one that matters. `rt_av_demo` is the
  fixture that carries the weight: three members in a real drain order, on two
  platform files.
  **Two silent defects found by walking the migration path, both of that same
  shape.** (1) `resolve_scope_paths` read the LEGACY `decl.input` while the
  `explicit-trigger` lint tells authors to write `trigger:` instead — so
  following the lint's own advice resolved a scope path to zero input topics,
  which does not fail. It produces a path with no route, the mapper falls back
  to budget ranking, and both scheduling warnings vanish while the priorities
  stay put. It now reads `effective_trigger()`. (2) A band-compression test
  claiming two DISTINCT chains never collapse kept passing with **zero chains
  reaching the mapper** — two distinct non-chain nodes also refuse to collapse,
  so it was right for the wrong reason. It now asserts the chains arrive before
  testing anything.
  **`chain-sampling-feasibility` was carried over, not dropped**, as
  `scope-sampling-feasibility`: sampling cost ALONE meeting the budget is
  structural infeasibility that no priority assignment can fix, which is a
  different and worse claim than a total over budget. It is emitted before
  `scope-budget` so the structural verdict reads first.
  **One retirement condition was deliberately not met.** The gate asked for one
  release shipped with the deprecation lint live; 0.10.0 was prepared but never
  tagged, so no user saw the window and 0.9 → next is a hard cut. Removed on
  request, recorded here rather than glossed.
  **Rate propagation and the service binding landed with it.**
  `derive_topic_rates` propagates from the timers that drive each topic, so
  `topics.<t>.rate_hz` is a consequence now: a timer path publishes at its own
  rate, an input-triggered path at the **SUM** of its inputs' rates without
  `sync:` (a callback fires once per message on *each* topic it is registered
  for) and at the **MIN** with it (one output per matched set). Taking the min
  in both cases is the natural-looking mistake and understates a fan-in node's
  load by exactly the factor that decides whether it fits. Any unknown
  contributor — `once`, `spontaneous`, an external publisher, a cycle — makes
  the answer `Unknown` **with a reason**, never zero. `rate-mismatch` (warning)
  fires when the author's number and the graph's disagree, `derivable-rate`
  (info) when they agree. Measured on `rt_workspace`: deleting all three
  `rate_hz` AND all five `min_rate_hz` leaves the derived schedule
  byte-identical under `rate_monotonic` — **eight of that file's nine copies of
  `100` were consequences of the one timer**.
  `max_response` was the last field carried into the model and read by nothing,
  and the hole was concrete: a node declaring only
  `srv: { lookup: { max_response: 5ms } }` reported `default (no timing facts)`
  and got `SCHED_OTHER` priority 0. It is a deadline, so it joins the
  node's deadline fold (since phase 78 in ros-contract's `derive` crate, which
  `sched_derive::mapper_input_via_model` calls over the resolved model). The
  companion `response-blocking` rule is a one-line
  blocking argument, not response-time analysis: callbacks default to one
  MUTUALLY EXCLUSIVE group in both rclcpp and nano-ros, so a 5 ms promise
  beside a 20 ms callback is ruled out by the node's own declarations —
  suppressed by phase 67's `concurrency:`, which is what it is for.
  **`EndpointProps.jitter` is retired too** (manifest `v0.1.18`), along with
  `PubContract.jitter_ms` — same finding as `semantics: age`: parsed, copied
  into the model, read by NOTHING anywhere, and its own documentation row said
  *"Not checked"* for its whole life. It was also in the wrong place: what
  destabilises a controller is how much the END-TO-END latency varies, which
  one publisher's spread does not determine. `max_jitter` on a path or scope
  path replaced it. Model-side removal is backward-compatible on read (no
  `deny_unknown_fields`), and the golden fixture deliberately KEEPS
  `jitter_ms:` on disk with a test asserting it is still there — that file is
  the evidence old models still load. **Nothing is left to retire.**
  **W5 closed both cross-repo seams, and both were worse than "not aligned
  yet" — they were UNOBSERVABLE.** nano-ros builds its `MapperPath` from the
  **model**, not the manifest, so a fact that never reaches
  `model::PathContract` cannot be seen from that side at all. `max_jitter` and
  `miss` did not (manifest `v0.1.19` carries them); `concurrency:` reached the
  model not at all (`v0.1.20`). The second seam is the one with teeth: an
  absent `concurrency:` means every path serialises — the safe answer, and what
  both `rclcpp` and nano-ros's `default_cbg_type` already do — but nano-ros's
  `PlanCallbackGroup` INFERS groups from causal coupling and gives an uncoupled
  callback its own **`Reentrant`** group. Opposite defaults, each picked
  silently, deciding whether summing a chain's latencies is sound and whether a
  per-thread reservation is. **Presence in `Contracts::node_concurrency` is the
  declaration and absent is not empty**: no entry means everything serialises,
  an entry with an EMPTY `exclusive` claims full concurrency — a bare `Vec`
  collapses the two, which is the easiest way to lose this by accident.
  Measured on the way: their phase 378 estimated 12 compile errors for a
  one-tag bump from a grep of field names; the real **nine-tag** bump produced
  **one**, because the Duration migration changed the CONTRACT's spelling while
  the model kept `max_latency_ms: Option<f64>` — and the model is all they
  read. Their side:
  `~/repos/nano-ros/docs/roadmap/phase-379-contract-seams-closed.md`. Still
  open there: the planner's group inference does not yet prefer a declaration
  over its own inference. Roadmap:
  `docs/roadmap/phase-68-contract-consequences.md` §W4. Design:
  `docs/design/contract-primitives.md`.

- **2026-08-26**: Phases 67/68 designed — **contracts carry facts and
  requirements, never consequences.** Design work only; no code. The rule:
  *a contract states what the code does and what it must achieve; anything
  computable from those two is derived.* A trigger is a fact, a budget is a
  requirement, and a route, a total, a downstream rate and a per-node deadline
  are consequences — every one written by hand is a second copy of something
  the tool already knows, and two copies can disagree. Measured on
  `rt_workspace`'s three-node contract: the number **100 appears nine times**
  (once as `trigger: { timer: { rate_hz: 100 } }`, three times as derivable
  `topics.*.rate_hz`, five as identical `min_rate_hz`), plus five lines of
  `segments:` restating a route the graph defines — roughly **a third** of the
  file is irreducible. The derivation already exists:
  `check_scope_path_critical_path` builds the dataflow graph, subgraphs between
  a scope path's endpoints, and is fork-join correct (a test pins
  `max(50,30)+20 = 70`, not the sum 100).
  **Two arithmetic defects found by measurement, both silent.** (1) The graph is
  node-keyed while the facts are path-keyed, so `GlobalNode::max_latency_ms`
  takes the max over ALL a node's paths regardless of which produced the
  traversed topic. On a two-output detector (`image` → `boxes` 20ms /
  `masks` 35ms), the route through `boxes` is charged **45ms against a true
  30ms**, and raising the unrelated `to_masks` to 100ms charges it **110ms** —
  one-for-one, on a route that never touches `masks`. Safe direction, no
  diagnostic, and it makes a per-route budget ungradeable for exactly the
  multi-output nodes that need one. Same root cause refuses cost outright when
  `path_count > 1`. (2) `scope-budget`'s subgraph starts AT the input topic, so
  an upstream timer boundary is outside the traced region by construction —
  **40% of the real total** on `rt_workspace` (chain form warns
  `25.00ms = 15.00ms event-segment + 10.00ms sampling_cost` against a 20ms
  budget; the scope-path form is clean). Plus **six declared facts no
  arithmetic reads**: `jitter`, `lifespan`, `max_response` have three read sites
  each — a `model_builder` copy, a merge-equality check, a deprecation lint.
  **Completeness survey** against AADL, AUTOSAR TIMEX, ISO 26262, the
  weakly-hard literature, CAST-32A, the published ROS 2 executor analysis,
  AMALTHEA and MARTE. Rulings, so they are not relitigated: ADOPT per-path
  attribution, sampling cost, jitter as a path/scope requirement, and the ROS 2
  QoS policies we describe but never ask for; DEFINE deadline-miss handling and
  validate by implementing; keep fault detection and reaction time (FTTI/FDTI/
  FRTI) on the list because **ISO 26262 requires it** — today every
  `min_rate_hz` we carry is a performance wish, since nothing says what happens
  when it is violated or how fast that must be noticed; DEFER operational modes
  and cross-chain synchronization/offset.
  **The executor axis turned out backwards from the objection.** "Callback
  group" reads as `rclcpp` vocabulary the RTOS side cannot share — but nano-ros
  already keys its scheduling on it: `ResolvedTier::members` is
  `(node_name, callback_group_id)` pairs, and it INFERS groups from causal
  coupling with declaration as an override (`PlanCallbackGroup::inferred`). So
  the concept is shared and only the SOURCE is missing, which is worse than an
  analysis gap: the two toolchains schedule the same system from different
  information. Adopted shape is an **exclusion relation between a node's paths**
  with the group derived from it; absent `concurrency:` means every path
  serializes, which is already what both realizations default to
  (`rclcpp`'s implicit group is `MutuallyExclusive`, so is nano-ros's
  `default_cbg_type`), so nothing is written unless an author claims MORE
  concurrency than the safe answer. This matters because today's summing
  analysis is sound ONLY because `--container-mode isolated` is the default;
  under `observable`/`stock` nodes share an executor and nothing says so.
  (Since 615d0de2 the default is `observable`, so the shared-executor case is
  now the default one.)
  **One ruling narrowed by reading the headers rather than assuming.** `rclcpp`
  lists `Deadline` and `LivelinessLeaseDuration` as overridable kinds, settable
  from outside as `qos_overrides.<topic>.<endpoint>.<policy>` parameters — but
  `QosOverridingOptions() = default` is documented *"no overrides allowed"*, so
  enforcement is opt-in by the node author and most nodes do not opt in. Scope
  is therefore **derive always, apply where accepted, report where it cannot
  be**, not the enforcement claim first written.
  **Phase split, and why retirement is last.** 67 is strictly ADDITIVE —
  vocabulary lands, nothing is consumed, and the acceptance criterion is that
  every existing contract resolves BYTE-IDENTICALLY (a phase 67 that changes a
  derived value has a defect in it; same criterion as the Duration migration's
  *"a unit suffix appearing, never a value moving"*). 68 consumes, then verifies
  on RUNNING systems, then retires. Retirement is gated on four conditions of
  which the load-bearing one is that old and new spellings resolve to identical
  models — while that holds it is provably lossless, and if it ever fails the
  divergence is a defect in the new path rather than a reason to keep the old.
  Verification leans on `examples/rt_av_demo` (`just ab`) because its
  **217 → 9 missed-frame** result was published from measurement, so a
  derivation that quietly degrades scheduling surfaces as frames rather than as
  a passing test; Autoware under `observable` is the only fixture that exercises
  the new exclusion diagnostic at all. Two of the mapper's jobs are REFUSALS,
  not derivations: an exclusive group is one schedulable entity rather than N,
  and a per-thread reservation is refused where exclusive paths span threads
  (phase 60 F2 already established a reservation is per-thread).
  **Cross-repo seams to raise with nano-ros before 67 freezes**: our platform
  file assigns per node while theirs assigns per `(node, callback_group)`, and
  `ResolvedTier` already carries `deadline_policy: Option<String>` — a home for
  68's `miss.action` that our platform file lacks. Design:
  `docs/design/contract-primitives.md` (the rule) and
  `docs/design/contract-axes.md` (the survey and rulings — kept separate on
  purpose). Roadmap: `docs/roadmap/phase-67-contract-primitives.md`,
  `docs/roadmap/phase-68-contract-consequences.md`.

- **2026-08-22**: Phase 64 W2 — **when a load is lost, and when it may be
  retried.** W1 removed five mechanisms and left a hole: on the socket path
  nothing gave up and nothing could be retried. The fix is not another timeout
  but a QUESTION — protocol v2 adds `query`/`status` (`queued | constructing |
  loaded | failed | unknown`, with pid, elapsed and `cpu_ms`) and `cancel`, so
  the supervisor asks the party that owns the child instead of inferring from
  silence. `unknown` is the only answer that authorises a resend, and it is a
  positive statement, not an expiry; a retry is **cancel → confirm → resend**,
  which makes a double load unrepresentable rather than unlikely. Timers
  (`ack_timeout_ms` 5 s, `report_timeout_secs` 45 s, `probe_interval_secs`
  15 s) only ever cause a question. Stall detection is **off by default**
  (`stall_after_secs: 0`) and needs evidence, not a clock: alive, past budget,
  AND burning no CPU — and even then zero CPU is not proof, because a
  constructor blocked on a service that has not come up yet behaves exactly the
  same, so `stall_action` defaults to `report`. `max_load_attempts` (2 = one
  resend) also bounds the restart cycle. Fixed on the way: `rescue_lost_loads`
  re-dispatched on a ListNodes `Absent` verdict, which for OUR container is
  ambiguous (`on_list_nodes` hides mid-construction ids) — that resend is now
  refused for our containers and kept for stock ones; and a stale
  `ComponentEvent LOAD_FAILED` from a cancelled attempt was claiming the
  freshly restarted load through W1's name-fallback matching, measured and
  fixed by restricting the fallback to entries with no socket tracking. The
  container's pending-id set became a map (phase, pid, plugin, start, cancel),
  a `queued` heartbeat closes the up-to-120 s silence at its memory gate, and
  `PLAY_LAUNCH_CONTROL_DROP` injects the two faults that are otherwise
  unreachable. Startup now names what it is still waiting for instead of
  repeating `1 pending`. Design:
  `docs/design/composable-load-lifecycle.md`.
- **2026-08-22**: Phase 64 W1 — **a private load channel for our own container.**
  play_launch no longer calls `composition_interfaces/srv/LoadNode` on
  `play_launch_container`: a `socketpair(2)` created before the fork carries
  `load` down and `accepted`/`loaded`/`load_failed`/`constructing`/`unloaded`/
  `crashed` back, length-framed JSON, fd handed down in
  `PLAY_LAUNCH_CONTROL_FD`. The motivating launch (AutoSDV, 54 nodes, 17
  containers, 93 composables, 12-core Orin) reported 14 LoadNode timeouts and 8
  ComponentEvent waits for **zero** real failures — the container answers a
  load from a pre-assigned id in microseconds; what was congested was the rmw
  service layer, during exactly the window load status matters. Five mechanisms
  built to survive that congestion (30 s timeout, triple retry, response-lost
  deferral, 10 s ComponentEvent wait, ListNodes verification) do not run on the
  socket path. A socketpair rather than a socket file because a unix path is
  capped at 108 bytes and needs a listener, a bind, a cleanup and a rendezvous
  timeout; the pair's lifetime is the process's, and EOF means the container is
  gone. `FD_CLOEXEC` is cleared only in the child being exec'd — clearing it in
  the parent (how the interception fds are passed) leaks the fd into every node
  spawned in the same window, and a leaked copy holds the socket open so EOF
  never arrives. `observable` gets status but not loads (loading there runs on
  the executor thread); `stock` gets no channel; three fallbacks — no hello,
  version mismatch, `control_socket: false` — all land on the unchanged
  LoadNode path. The container carries its own ~500-line JSON codec rather than
  adding an nlohmann/yaml-cpp rosdep key to every source build to parse six
  field types (`just test-cpp` covers it). Parameters now cross typed instead
  of `Parameter -> String -> Parameter`, which used to turn a `string`
  parameter valued `"true"` into a `bool`. **Measured A/B on the reporting
  stack** (AutoSDV bag-replay variant, 44 nodes / 15 containers / 84
  composables, same Orin, arms differing only by `control_socket`): the three
  alarm classes went **18 / 18 / 5 -> 0 / 0 / 0**, with the same one genuine
  failure in both arms, reported verbatim (`cudaErrorDevicesUnavailable`)
  rather than as a timeout. The zeros are structural — those five mechanisms
  are not reached on the socket path — and a composable that never finished
  constructing was reported honestly every 30 s with its pid and elapsed time
  instead of being timed out or falsely promoted. Design:
  `docs/design/container-control-channel.md`. Roadmap:
  `docs/roadmap/phase-64-isolated-container-ipc.md`.
- **2026-08-16**: Phase 61 W1 — **the edge startup storm, and the fix that
  wasn't.** A 144-process Autoware launch on a 12-core AGX Orin put **484 tasks
  in the runnable queue at load1 203** and held ~10 of 12 cores for 49 s; on the
  reporter's vehicle the OOM killer took their GNOME session. Reproduced on
  bench hardware (same 64 GiB Orin), with one honest gap: the *memory* storm
  needs sensors to reproduce, so the link from CPU storm to OOM (starved nodes,
  DDS/callback queues absorbing sensor backlog) is the one inference rather than
  a measurement.
  The obvious fix was implemented and **measured wrong**: pacing spawns to one
  per core doubled a 10.6 s startup for a ~10% cut in peak runnable tasks,
  because a wide launch costs what it costs by having those processes *exist*,
  not by starting them together — serialising just stretches the same CPU. An
  earlier variant was worse than nothing: a `2 * ncpu` runnable-task ceiling
  cannot tell "busy starting things" from "busy running the things we started",
  so already-running nodes held the gate shut until its 30 s bypass fired each
  time (startup unfinished at 190 s, peak load1 **217 vs the unpaced 183**).
  What actually moves it is the **process count**. `--container-mode isolated`
  (then the default; since 615d0de2 the default is `observable`) forks a
  process per composable: 144 processes vs 60 under
  `observable`, **10.2 of 12 cores vs 3.9** during startup, peak load1 190 vs
  **45**, 3.5 GiB vs **1.4**, and `observable` finishes *faster* (8.4 s vs
  10.7 s) with the same 84/84 loaded. **That is not a recommendation**: the cost
  is the documented price of fault isolation
  (`docs/design/container-isolation.md`). A SIGSEGV cannot be contained inside a
  process — one segfaulting composable takes down every node sharing its
  container, 3–10 in Autoware — and `oom_score_adj`, `memory` cgroups,
  `kill(pid)` and per-node restart are all process-granular, so the cheaper mode
  is the one that makes this phase's own OOM bias per-*container* instead of
  per-*node*; `observable` also gives up zero-copy IPC (~1–5 ms per pipeline
  stage). Container mode is a **safety decision, not a performance one**:
  `observable` on a bench, `isolated` on a vehicle. The real lever for a vehicle
  is per-node isolation granularity, which play_launch does not have (W3).
  So: both throughput gates ship **off**
  (with the tables recorded at the fields they govern, so the defaults aren't
  re-derived); the `MemAvailable` floor ships **on** because it never blocks
  until memory is actually short; children get `oom_score_adj +300`
  (`PLAY_LAUNCH_OOM_SCORE_ADJ` to override) so the kernel picks a node over the
  desktop — play_launch can only volunteer its own children, since *lowering*
  another process's score needs privilege it lacks; and `isolated` reports its
  cost when it would fork more than `4 * ncpu` processes. The memory floor is
  **absolute (1 GiB, capped at RAM/4)**, not a share of RAM: what it guards
  against is one more process allocating before the next sample, and the largest
  launch-owned process measured 274 MiB regardless of machine size — an earlier
  10%-of-RAM version gave a 64 GiB box 4 GiB it did not need and a 4 GiB board
  512 MiB, less than two of the processes it was protecting against. Two defects found on the way:
  `max_concurrent_load_node_spawn` was **dead config** (`dispatch_pending_loads`
  drained its queue ungated, so all 84 composables hit LoadNode at once) — now
  real, with `delay_load_node_millis` removed rather than resurrected; and
  `Startup complete` fired **before anything had started** (issue #0016 — the
  test asked "is nothing in flight?" when it meant "is everything done?", true
  at t=0, and the progress task exits on completion so it also silenced every
  message that would have corrected it). Separately, 0.9.0 **could not parse the
  reporter's launch file at all**: `<choice>` is a child entity of `<arg>` in
  real ROS 2 (`declare_launch_argument.py:176`), but `attr_spec.rs` gave `arg`
  no children, so the YAML frontend read it as an unknown attribute — a
  regression against the 0.5.1 they run. Guide:
  `docs/guide/edge-machines.md`. Roadmap:
  `docs/roadmap/phase-61-edge-startup-storm.md`.
  **W2 — staged startup** (`execution/startup_order.rs`): `startup.order` glob
  groups (and `defer_sources` from the topic graph) hold sensor drivers until
  their consumers are up, so nothing publishes into subscribers that do not
  exist yet. A stage waits for members to appear in the **ROS graph**, not for
  `spawn()` — which returns long before subscriptions exist. Correction to W1's
  note: the SystemModel does NOT carry the chain data to derive this for a plain
  launch (`structure.topics` comes from manifests; the golf cart resolves to 0
  topics), so explicit config is the working path. Surfaced a naming gap: **19
  of 144 model FQNs never appear in the ROS graph** — a node the launch did not
  name is keyed by its EXECUTABLE while it registers its compiled-in name
  (`…/autoware_ekf_localizer_node` vs `…/ekf_localizer`), because play_launch
  emits `__ns` but no `__node` remap. `node_name.is_none()` discriminates it
  exactly; the gate falls back to process-running for those. Off by default.
- **2026-08-13**: Phase 58 W2 — **cost is measured, not asked for.** New verb
  `play_launch measure <run-dir> --model <m.yaml>` turns a recorded run into a
  platform-file `overrides:` fragment on stdout (never written back). The
  roadmap sketch for this wave had a defect worth naming: it proposed
  measuring take→publish *elapsed* time and calling it cost. That is RESPONSE
  time — it carries preemption, blocking and DDS wakeup — while `budget_us`
  becomes a CBS **runtime**, which is CPU time; and the sketch's own
  mitigation ("measure on an idle system") does not fix it, because even idle
  that figure includes wakeup latency. So W2 measures **both** and keeps them
  apart: `InterceptionEvent` grew 40 → **56 bytes** with `cpu_ns`
  (`CLOCK_THREAD_CPUTIME_ID`, read in the two hooks that already existed) and
  `tid`. The tid is load-bearing, not bookkeeping — `cpu_ns` is per-thread, so
  a take and publish on different threads would still subtract to a
  plausible-looking number; such pairs are rejected, as are any where
  `cost > response` (a thread cannot consume more CPU than the wall time it
  spans). `budget_us` takes the observed **MAXIMUM**, p50/p99 as comments:
  under CBS an overrun is throttled to the next replenishment, so a p99 budget
  converts the slowest 1% of invocations into a full-period stall. Paths that
  cannot be measured are **printed with their reason** (timer-triggered,
  unstamped, not exercised) — omitting them would read as "costs nothing",
  the same absent-versus-zero confusion Phase 60 removed from the chain
  checker. Hot-path overhead was measured rather than assumed:
  `CLOCK_THREAD_CPUTIME_ID` is not in the vDSO, but costs **85 ns/call vs
  17 ns** for `CLOCK_MONOTONIC` — ~150 ns per message, 0.15% of a core at
  10k msg/s. New artifact `play_log/<ts>/interception/events.jsonl` (streamed,
  so a killed run still leaves a usable file; `interception.events` to
  disable). Also fixed on the way: `model_builder` lowered
  `PathContract.input` from the LEGACY `input:` field, so every path written
  in Vocabulary v2 (`trigger: { input: [...] }`) reached the model looking
  periodic — it now reads `effective_trigger()`. Validated against ground
  truth: `just measure` in `examples/rt_av_demo/` (nodes busy-burn exactly
  `burn_ms`, so the fixture is an oracle) — detect 8.0 declared → **8.08 ms**
  measured, brake 3.0 → **3.05 ms**, lidar's timer path reported as
  unmeasurable. Brake's *response* max on the same invocations was **40.43 ms**
  against 3.05 ms of CPU, which is the whole argument for measuring both: a
  design that measured elapsed time would have declared a 40 ms reservation
  for a 3 ms callback. One correction the first real run forced: the
  `cost > response` sanity check needs a tolerance, because on a CPU-bound
  callback the two deltas measure the same interval and clock-read skew puts
  cost a few hundred ns over (measured 621 ns max) — rejecting those discarded
  the expensive tail the budget comes from. Design:
  `docs/superpowers/specs/2026-08-13-measured-cost-design.md`. Roadmap:
  `docs/roadmap/phase-58-scheduling-derivation.md` §W2.
- **2026-08-12**: Phase 60 complete — the Linux scheduling realizer beyond
  `SCHED_FIFO`. Details in [Scheduling Spec](#scheduling-spec); the headline is
  that the apply layer moved to `sched_setattr(2)`, cost became authorable
  (`budget_us`) and the deadline-as-cost conflation was deleted,
  `SCHED_DEADLINE` is derived and applied, and **W8 measured that reservations
  lose to fixed priority on vanilla `rclcpp`** (217 → 9 misses under
  `SCHED_FIFO`, 217 → 42 under `SCHED_DEADLINE`) — reported rather than tuned
  away. Reproduce with `just ab` (two arms, unprivileged) or `sudo -E just ab3`
  (adds the deadline arm; needs root for the partition) in
  `examples/rt_av_demo/`. Manifest crate bumped `v0.1.4` → **`v0.1.5`** across
  all three manifests. Four times the design was wrong and measurement corrected it,
  which is the pattern worth carrying forward:
  `SCHED_FLAG_RESET_ON_FORK` on `SCHED_FIFO` silently breaks the per-TID sweep
  (`sched_fork()` runs for *thread* creation); a cpuset partition validates
  only as a **top-level** cgroup and cannot be migrated into; the model carried
  `SCHED_DEADLINE` with no runtime or period, so `up` would have refused every
  reservation it derived; and a declared `budget_us` failed to reach the chain
  because cost lookup keyed by FQN while overrides key by bare name. Roadmap:
  `docs/roadmap/phase-60-linux-sched-surface.md`. Design:
  `docs/superpowers/specs/2026-08-10-linux-sched-feature-surface-design.md`.
  Result: `docs/reports/rt-mixed-criticality/reservations-result.md`.
- **2026-08-11**: `just setcap` uses a throwaway container instead of `sudo`,
  so the edit-build-test loop needs no password. Every colcon build COPIES the
  helpers into `install/` (differing inodes, `nlink 1`) and a capability lives
  on the inode, so they are dropped on every build — and nothing can preserve
  them: the kernel's `killpriv` path strips `security.capability` on write, and
  copying it forward needs `CAP_SETFCAP`. Docker's DEFAULT bounding set already
  holds `CAP_SETFCAP`, granting a file capability needs only that (not the
  capability being granted), and a bind mount writes the xattr to the host
  inode. First run builds the image (~12s), then ~0.4s. `just build` reapplies
  automatically when it can do so without prompting. **Rootless Docker is
  refused, not silently used**: in a user namespace the xattr is namespaced
  (revision 3, carrying a rootid) and honored only inside it, so `getcap` would
  read correct while host processes still got `EPERM`. This is convenience via
  privilege you already hold — `docker` group membership is root-equivalent —
  so it is a DEVELOPER shortcut; the user-facing install path is still
  `sudo setcap`. Image: `docker/setcap.Dockerfile`.
- **2026-08-06**: Phase 58 planned — deriving scheduling from contracts.
  **Superseded in part**: W1 (make cost authorable) and W4 (reservations)
  moved to Phase 60 and are DONE. Finding (1) is fixed (cost is authorable);
  finding (4) was correct and is resolved by requiring a cpuset partition. W2
  (measure cost), W3 (deadline decomposition) and W5 (synthesis) remain.
  Study: `docs/research/scheduling-derivation-prior-art.md` (options A–G:
  Audsley OPA, deadline decomposition, reservations, LET, CP synthesis,
  compositional analysis, callback granularity). Four findings from the
  current code, all blocking or shaping that work: (1) **contracts declare
  budgets, never costs** — `sched_derive.rs` passes a path's
  `max_latency_ms` in as `exec_ms`, so no true execution time exists in the
  model and response-time analysis / reservation sizing / OPA are all
  unreachable; (2) `ResolvedChain` is sequences all the way down, so a
  diamond linearises correctly for *ranking* and wrongly for *costing*
  (fork-join needs max-over-branches, feasibility sums); (3) the mapper
  design's fan-in rule ("longest-path-to-sink") has never had an input that
  would distinguish it from declaration order, because `push_segment_node`
  (since phase 78 in ros-contract's `derive` crate, the rule the deleted private copy
  had) merges in declaration order and an authored chain never presents a
  fan-in;
  (4) **`sched_setattr(2)` returns EPERM when a thread's affinity mask does
  not include all CPUs** — our per-node affinity and `rt_av_demo`'s `taskset`
  are exactly that condition, so `SCHED_DEADLINE` and the current
  partitioning are mutually exclusive (deadline tasks need exclusive
  cpusets). Roadmap: `docs/roadmap/phase-58-scheduling-derivation.md`.
- **2026-08-05**: Phase 57 — mixed-criticality RT demo + Chrome timeline
  export. `examples/rt_av_demo/` is a standalone ROS 2 workspace (plain
  `rclcpp`, standard launch XML) whose lidar→detector→brake chain carries a
  60 ms deadline; `just ab` runs it twice (`--sched-apply off`, then
  `strict`) and compares. Measured: **272/1013 frames past deadline → 0/1039**,
  p99 106.6 → 13.3 ms, at a **26–37% cost to best-effort throughput**.
  Calibration changed two design assumptions: two CPUs cannot manufacture
  contention on a 32-thread host (CFS sleeper fairness serves a low-duty
  chain promptly while a spare CPU exists — zero misses at every load tried),
  so the workload is confined to ONE CPU; and the comparison must judge
  *steady state*, since discovery makes the first ~4 s miss by 150 ms
  regardless of scheduling. `just ab` refuses rather than reports when the
  baseline meets its deadline or when the helper lacks `CAP_SYS_NICE`.
  New: `interception.trace` config → `play_log/<ts>/interception/trace.json`
  in Chrome Trace Event format (rows = nodes, flow arrows = messages,
  correlated by `header.stamp`). Report:
  `docs/reports/rt-mixed-criticality/` (Typst; `just report` regenerates
  every figure and number from the run — no hand-typed values).
  Four scheduling defects fixed along the way: `band_violations` compared
  `SCHED_OTHER` tiers against the RT band and "clamped" them into it, so
  `check --explain` printed `SCHED_OTHER 10` (a state Linux cannot represent,
  and fatal in strict mode — it would have rejected valid platform files);
  demotion left a stale mapper-derived priority; `class: real_time` shipped
  on best-effort tiers in `system_model.yaml`; and **application was never
  logged**, so both halves of an A/B produced byte-identical scheduling logs
  and `chrt -p` was the only way to tell RT had applied. Note issue #0015
  (largely defanged 2026-08-11 — `just setcap` no longer prompts and `just
  build` reapplies for you, but the underlying inode fact is unchanged):
  any rebuild replaces `play_launch_rt_helper` and silently drops its
  capability — `just setcap` after every build.
- **2026-07-31**: Removed `<node machine=>` — it is ROS 1 roslaunch syntax,
  not ROS 2 (`launch_ros`'s `Node.parse()` has no such attribute;
  `launch_xml` rejects it; `ros2/design` #255 closed unmerged). The Rust
  parser accepted it while the Python parser rejected it, so the multihost
  fixture could not be loaded by `ros2 launch`. `Deploy.host` is gone from
  the model with it, and a launch-only resolve now produces no
  `execution.deploy` entries. Multi-host launches use a standard `<arg>` +
  `if=` condition and partition at resolve time
  (`play_launch resolve <launch> host:=robot1`) — see
  `docs/guide/multi-host.md`. The audit behind this fix found three more
  places the Rust parser accepted XML that stock ROS 2 rejects: `<group
  namespace=>`/`<group ns=>` (ROS 2 requires a `<push-ros-namespace>` child
  instead), `<push-ros-namespace ns=>` (ROS 2 accepts only `namespace=`),
  and a top-level `<arg value=>` (ROS 2 allows `value` only on an `<arg>`
  nested inside `<include>`). The first two are long-standing back-compat
  aliases this parser deliberately still reads, so — by human ruling, to
  keep existing launch files working — they stay WARNINGS rather than
  errors; the plain `machine=` case and the top-level `<arg value=>` case
  (a known attribute used in a context ROS 2 doesn't allow) are both hard
  errors, same as any genuinely unknown attribute. The parser now carries
  per-element attribute
  allowlists (`src/ros-launch-resolve/parser/crates/play_launch_parser/src/
  xml/attr_spec.rs`) that error on unknown attributes and warn on
  known-unsupported ones — including six `<node>` attributes ROS 2 accepts
  that this parser still doesn't implement (`exec_name`, `ros_args`,
  `launch-prefix`, `cwd`, `emulate_tty`, `shell`) — on both the XML and YAML
  frontends, guarded by a differential test against real ROS 2. Spec:
  `docs/superpowers/specs/2026-07-31-machine-attr-removal-design.md`.
- **2026-07-20**: Phase 47 (Wave B, 47.B2–B6) — hard removal of `record.json`
  as a user-facing artifact. `dump` no longer has `--format`/`DumpFormat` —
  it always emits the SystemModel; `dump run` (no SystemModel form) is
  removed (`play_launch run` covers single-node dump+replay-in-one).
  `replay` requires a SystemModel (positional `<model.yaml>` or `--model
  <path>`, mutually exclusive) — the deprecated `--input-file record.json`
  path is gone; `replay --input-file ...` now fails clap parsing
  (`error: unexpected argument`), not a silent misparse. `resolve --record
  <path>` (record-reuse mode) is removed along with it —
  `package_or_path` is a required positional now. `launch`'s internal
  round-trip is fully in-memory: parses straight into a `LaunchDump` (Rust
  parser: JSON round-trip in memory, no disk; Python parser: a private
  OS-temp scratch file, deleted before returning — not a `record.json` left
  for the user), builds the SystemModel via the same `resolve` pipeline
  (`commands::resolve::build_checked_model`), and calls the shared
  `commands::replay::play()` engine directly — no second CLI invocation, no
  file round-trip. `play()` now takes an owned `LaunchDump` + `Arc
  <SystemModel>` instead of a record.json path + optional model; standalone
  `replay` passes an empty dump (best-effort consumers — chain-colocation
  warnings, the web UI launch-tree scope map — degrade to empty, same
  documented limitation as before), `launch` passes the real one it just
  parsed (those consumers stay populated there). The container/composable
  record-path spawn builders (`prepare_container_contexts`/
  `prepare_composable_node_contexts`) and their static-equivalence gate
  (`execution::spawn_equivalence_test`) were DELETED (review fix) once the
  record.json artifact retirement left them with no reachable caller — the
  gate had become a vacuous skip (it needed a record.json it could no
  longer produce). `prepare_node_contexts` (the plain-node record-path
  builder) stays LIVE — `run` (single-node dump+replay) still uses it.
  Retired
  `scripts/compare_records.py` + `scripts/compare_parsers.sh`
  (`scripts/compare_models.py` from Phase 47.B1 is the parity tool now);
  fixture justfiles (`autoware`, `rt_workspace`, `simple_test`,
  `container_events`) dropped their `dump-rust`/`dump-python`/`dump-both`/
  `compare-dumps-record` recipes, keeping only the model-based
  `compare-dumps`. `scripts/count_processes.py` now reads a SystemModel
  YAML (`.yaml`/`.yml`) as primary input, with a legacy `.json` (record)
  fallback for old files. Migrated the 9 integration test files that
  dumped/compared via record.json (`autoware`, `simple_workspace`,
  `container_events`, `sequential_loading`, `concurrent_loading`,
  `mixed_loading`, `io_stress`, `parallel_loading`, `sched_apply`) onto
  `resolve`/model comparison; `rt_workspace.rs`'s deprecation-warning test
  was replaced with two hard-cut tests (`--input-file` rejected, no-model
  errors clearly). Residual record.json reader: `play_launch context
  record.json` — the CLI's last consumer, kept as a dev tool for old/
  hand-produced record.json files (the model's `structure.scopes` lacks
  the `ns`/`args`/file granularity `context` needs; migrating it is a
  data-model expansion out of scope for this wave). Design:
  `docs/roadmap/phase-47-cli_and_record_hard_removal.md` §B. Report:
  `.superpowers/sdd/p47-wB-report.md`.
- **2026-07-20**: Phase 46 (Unified SystemModel) complete — the SystemModel
  (`system_model.yaml`) is now the one user-facing artifact. `dump <launch>
  -o m.yaml` (default) and `resolve` emit the same complete model
  (structure+contracts+sched); `replay --model m.yaml`/`replay <model.yaml>`
  spawns from it directly, no `record.json` companion required. Both
  parsers produce the SAME complete model — contracts/sched apply on the
  shared scope table (`ScopeOrigin.path`, Phase 40.1) independent of parser
  (`resolve --parser {rust,python}`); a stale pre-40.1 Python install now
  fails loud instead of silently degrading. `record.json` is DEPRECATED
  compat/dev surface: `dump --format record` (parser-parity tooling,
  `just compare-dumps`/`scripts/compare_records.py`) and `replay
  --input-file record.json` (warns, still spawns, one-release grace) — no
  hard removal yet. `meta.record` binding + `verify_model_record_binding`
  removed. Design: `docs/design/unified-system-model.md`. Roadmap:
  `docs/roadmap/phase-46-unified_system_model.md`.
- **2026-03-19**: Phase 30 (Launch Tree Scoping) complete. Scope table in `record.json` tracks which launch file each node comes from. Both Rust and Python parsers produce matching scope tables (83 scopes, 119 entities for Autoware). New types: `ScopeEntry`, `ScopeTable` in `record/types.rs`; `scope: Option<usize>` on all record types. New CLI: `play_launch context record.json --tree|--node|--launch`. New web UI: "Launch" page with tree view, expand/collapse, per-node detail panel with logs/params/topics tabs. Cross-parser validation: `scripts/compare_scopes.py`. New API: `GET /api/launch-tree`.
- **2026-03-12**: Nodes with `name=None` in launch files use `exec_name` as the FQN map key and log-directory name (`node_cmdline.rs`, `builder.rs`). **They do NOT get a `__node` remap** — forcing one was bug `af7c524`, which renamed such nodes away from their compiled-in default and broke LifecycleNode service discovery; stock `launch_ros` emits `__node` only when the launch file declares a name (`node.py:493`). Consequence: for these nodes the model FQN is NOT the ROS graph name — issue #0017, **resolved 2026-08-18**: the rule for whether a key is a ROS name lives in ONE place (`ros_launch_resolve::ros::graph_identity`, `node_name.is_some()`), every model carries a `meta.diagnostics` line naming how many keys are executable-derived and therefore unjoinable against `ros2 node list`, and the REAL name is captured authoritatively by the interceptor into `play_log/<ts>/interception/node_identity.tsv` (`model key<TAB>pid<TAB>real FQN`) — read from the `rcl_node_t*` the publish/subscribe init hooks already hold, so no inference and no renaming. An un-named node's MODEL KEY is always numbered from `-1` (`model_builder.rs`), so `/sensing/imu/imu_corrector_node-1`; the ordinal counts collisions of that key, so an unrelated insertion elsewhere never renumbers it, and an explicitly named node keeps its bare key. The suffix marks a key as executable-derived — exactly the set whose key is NOT the node's ROS name — and never reaches the `__node` remap; the Python parser instead keys them by `launch`'s global console process label (`<exec>-<index>`) and deliberately keeps that, being ported from ROS launch — issue #0018. Web UI: graph panel close button in hint state (`GraphPanel.js`); "Last Activity" sort in Node page sorts by `stderr_last_modified` with 3s polling, container groups use max child activity in tree mode (`NodeList.js`). Build: `just build` now includes `just build-interception`; interception .so required in wheel bundle (`bundle_wheel.sh`); `install-wheel` picks newest `.whl`. CI: `release-wheel.yml` uses `just build`; all GitHub Actions bumped to v5 (Node.js 24).
- **2026-03-11**: Phase 29 (RCL Interception) integration complete — play_launch consumer wired into replay.rs, 5 integration tests passing (stats, frontier, disabled, defaults, toggles). Bug fix: `rcl_publish`/`rcl_take` hooks now fall back to `lookup_publisher_full()`/`lookup_subscription_full()` for messages without `header.stamp`, dispatching with `stamp: None` so StatsPlugin counts all messages.
- **2026-03-11**: Fixed `$(eval)` Python conditional expressions returning "false" — `needs_python_eval()` didn't recognize `" if "` / `" else "` keywords, so expressions like `'centerpoint_tiny' if ''=='' else ''` were handled by the Rust string comparison evaluator (which found `==` first), naively split on it, and returned "false". Fix: added `" if "` and `" else "` to the `needs_python_eval()` keywords list in `eval.rs` so conditional expressions delegate to Python eval.
- **2026-03-11**: Fixed composable node container matching — 5 nodes were failing to find their target containers:
  1. **`container.rs` (Python mock)**: `ComposableNodeContainer` was missing `#[getter]` for `name` and `namespace`, causing `LoadComposableNodes.extract_target_container()` to fall through to `__repr__()`, producing targets like `"ComposableNodeContainer(name='...', namespace='')"` instead of proper names. Fix: added `#[getter]` annotations.
  2. **`load_composable.rs` (Python mock)**: `extract_target_container()` wasn't combining ROS namespace (from `get_current_ros_namespace()`) with container's own namespace when building the target name. Fix: integrate ROS namespace using same logic as `capture_container()`.
  3. **`load_composable_node.rs` (XML path)**: `to_captures()` and `to_load_node_records()` were prepending `context.current_namespace()` to the resolved target name, but target is a reference by name, not a namespace-relative path. Fix: store raw resolved value. The builder handles matching via suffix fallback.
  4. **`builder.rs`**: Container matching used strict exact match only. When a relative target like `"pointcloud_container"` (no namespace prefix) normalized to `"/pointcloud_container"`, it wouldn't match a container at `"/pointcloud_container"` if the composable node was in a deep namespace. Fix: added suffix matching fallback — when exact match fails, find a container whose full name ends with `"/{target_name}"`.
- **2026-03-10**: Fixed two bugs affecting `<executable>` tags in launch XML:
  1. **`context.rs:to_exec_context()`**: Was bailing on all records where `exec_name` was `None`, but raw executables (from `<executable>` tags) legitimately have `package: None` and may lack `exec_name`. Fix: only require `exec_name` when `package` is `Some` (i.e., ROS nodes).
  2. **`record_conv.rs:into_record_json()`**: Global params backfill was injecting `-p key:=value` into `cmd` for ALL records in `self.records`, including raw executables. Raw executables don't understand ROS params, so these leaked params (e.g., `-p use_sim_time:=True`) were passed as arguments to non-ROS processes like CARLA. Fix: skip `-p` cmd injection when `node.package.is_none()`.
- **2026-03-03**: Rust 2024 edition migration — all Cargo.toml files updated to `edition = "2024"`. `std::env::set_var`/`remove_var` wrapped in `unsafe {}` (20 call sites). `clippy::collapsible_if` expanded to if-let chains; all ~120 instances fixed with `cargo clippy --fix`. Dead code cleanup: removed unused wrapper functions (`run_container`, `run_regular_node`), unused methods/fields, `MemberDetails` struct; kept semantic/test-used items with targeted `#[allow(dead_code)]`. colcon-cargo-ros2 0.4.0 migration — config now generated at `.cargo/config.toml` (auto-discovered by cargo) instead of `build/ros2_cargo_config.toml`. Removed `--config` flags from justfile (`check`, `generate-bindings`). Deleted `scripts/patch_cargo_config.sh` (colcon 0.4.0 generates `rosidl_runtime_rs = "0.6"` and patches `.cargo/config.toml` directly). Pinned `colcon-cargo-ros2>=0.4.0` in justfile `install-deps`, `docker/builder.Dockerfile`, and `.github/workflows/release-wheel.yml`.
- **2026-03-02**: Split `GraphView.js` (~2300 lines) into 6 modules in `web/assets/js/components/`: `graph-utils.js` (pure helpers), `graph-builders.js` (snapshot→Cytoscape elements), `graph-edges.js` (edge routing + port bundling), `graph-layout.js` (ELK integration + scrollbars), `graph-styles.js` (Cytoscape stylesheet), `GraphView.js` (component + event handlers). Public API unchanged (`export function GraphView`).
- **2026-03-01**: Phase 25 (Topic Introspection) — graph view animated ELK layout transitions, overlap fix, and SSE rebuild stability. `applyElkPositions` supports `animate` param (300ms slide via `ele.animation()`); initial load instant, subsequent layouts animated. `buildElkGraph` computes leaf/port dimensions from style formula (not stale `layoutDimensions()`). Branch edges use `haystack` curve-style to avoid invalid-endpoint warnings when port nodes overlap leaf nodes. SSE rebuild defers collapse via `setTimeout(0)` after `cy.json()` so expand-collapse extension can register new elements. `[GraphView]` console logs at all lifecycle points (init, update, rebuild, expand/collapse, layout, edges). New file: `GraphPanel.js`.
- **2026-02-27**: Phase 24 (Web UI Parameter Control) complete. ParameterProxy service client wrapper, ParamValue types with bidirectional ROS conversion, MemberHandle integration with FQN map, GET/POST `/api/nodes/:name/parameters` endpoints, SSE `/parameter_events` subscription, ParametersTab frontend with type-aware inputs (bool toggle, number/string inputs, range constraints), search/filter. New files: `ros/parameter_types.rs`, `ros/parameter_proxy.rs`, `web/assets/js/components/ParametersTab.js`.
- **2026-09-23**: **The WASM crates are deleted, and they were breaking the
  build.** `src/play_launch_wasm_{common,codegen,runtime}` were dropped from
  the workspace in February and kept on disk; nothing had touched them since
  2026-03-13, and their dependency path
  (`../play_launch_parser/src/play_launch_parser`) stopped existing when
  phase-55 moved the parser under `src/ros-launch-resolve/`. They were still
  colcon packages, so **every `colcon build` walked into them and died** on
  `current package believes it's in a workspace when it's not` — which is why
  `just build` did not work on a clean checkout, while reading like a local
  environment problem. `just build-cpp` passes with them gone. Their removal
  leaves the Launch IR (phase 22) with no consumer at all; it is kept and
  marked dormant above rather than deleted.
  Second, independent cause of the same broken build, fixed with it:
  `cargo-ament-build` parses `Cargo.toml` itself and 0.1.9 knows no edition
  past 2021, so on this repository (Rust 2024 since 2026-03-03) it failed with
  `unknown variant `2024``, which reads as a Rust toolchain problem and is not
  one. 0.1.11 accepts it; `just install-deps`, both CI workflows and the
  builder image now pin `cargo-ament-build>=0.1.11`.

- **2026-02-24**: Phase 22 (Launch Tree IR) phases 22.1–22.8 complete. IR preserves full launch structure (conditions, expressions, groups, includes). IR now feature-gated behind `--features ir` in the parser crate; WASM crates removed from workspace (kept on disk).
- **2026-02-18**: Phase 21 (build optimization) mostly complete: `scripts/bundle_wheel.sh` with artifact manifest, incremental build recipes (`build-cpp`, `build-rust`, `build-wheel`), proper wheel platform tag via `wheel tags`. Phase 20 (web UI modernization) planned: Preact + htm + SSE-driven state, vendored locally (no CDN), zero polling.
- **2026-02-17**: Phase 19 complete — fork()+exec() isolation, child death monitoring, parallel loading, event-driven container status. PR_SET_CHILD_SUBREAPER added to replay. Subprocess PID cache uses time-based 1s interval.
- **2026-02-16**: Fix container parameter passing in fork+exec isolation: `write_params_file()` now serializes `request->parameters` (not `extra_arguments`), uses `/**:` wildcard YAML namespace, enforces decimal points on double arrays. Smoke test (`tests/src/health.rs`) detects `ComponentEvent LOAD_FAILED` events. `component_node` supports `--use-intra-process-comms`. Autoware: 64/64 composable nodes load successfully.
- **2026-02-15**: Default `--container-mode isolated` (since 615d0de2 the default is `observable`) — replay overrides stock containers to `play_launch_container` with fork+exec isolation. `ComponentEvent` subscription conditional on mode (skipped for `stock`). Nextest failure output deferred to end (`--failure-output final`); isolated-container tests retry once for DDS flakes.
- **2026-02-08**: Phase 18 complete — ObservableComponentManager + play_launch_msgs packages.
- **2026-02-06**: Context unification investigation, namespace fix, YAML parameter loading for composable nodes. See `docs/roadmap/phase-17-context_unification.md`.
- **2026-02-01**: Phase 14 complete — Python launch file execution. Phase 15 — PyO3 type safety.
- **2026-01-27**: Phase 13 complete — Rust parser as default (3-12x speedup).

## Documentation

- **Roadmap**: `docs/roadmap/README.md` — all phases and progress
- **Design docs**: `docs/design/` — active design documents:
  - `container-isolation.md` — why containers, Linux isolation, RMW consequences
  - `context-unification.md` — parser LaunchContext unification (Phase 17)
  - `system-model.md` — the SystemModel artifact: layout, layers, producer/consumer split
  - `criticality-from-hazards.md` — deriving criticality (and reservations)
    from declared hazards instead of a `high|medium|low` label
  - `r6-mitigation-barriers-review.md` — R6 verified BEFORE implementing and
    sent back: "upstream of the barrier" is not a graph relation (it is
    dominance), a free `residual` produces decompositions ISO 26262 does not
    permit, and disjoint data ancestors is necessary but not sufficient
    (same container, same cgroup, same host). Measured: neither Autoware
    candidate barrier is independent, and the Autoware model has **119 nodes
    and 0 topics** — the graph R6 attenuates over does not exist. Deriving
    the topic graph from the 371 remaps is the prerequisite
  - `operational-modes.md` — **proposed**: the axis deferred in phases 67,
    68 and 71. A function is a named guard group, a mode is the functions it
    requires plus a fallback ladder, per-mode requirement values are
    `overrides:` over scalars that stay scalars (the §3.3 mitigation cashed
    in), and a hazard's `reaction` may name a mode. Measured against
    Autoware's diagnostic graph, whose three layers ARE this shape
  - `fault-reaction-primitives.md` — **implemented** (phase 71): FTTI as the one new
    requirement (on a hazard), `on_violation:` on the detecting subscriber
    with an EMV2-closed `on:` set, `safe_state` on the reaction path; FDTI and
    FRTI derived, five rules, eight keys each with a consumer. Surveys ISO
    26262 Part 6 supervision, AUTOSAR WdgM/E2E, AADL EMV2, STPA, ROS 2 QoS
    events, and Autoware's real MRM chain — whose parameter files already
    imply the arithmetic and nothing performs it
  - `contract-primitives.md` — **the rule**: a contract states what the code
    does and what it must achieve; anything computable from those is derived,
    never written. DECIDED
  - `contract-axes.md` — **the completeness pass**: which axes a safe system
    needs that we cannot express, which arithmetic is wrong, and the rulings on
    each. Survey of AADL, AUTOSAR TIMEX, ISO 26262, the weakly-hard literature,
    CAST-32A and the published ROS 2 executor analysis. The two are separate on
    purpose — the first says how to tell a fact from a consequence, the second
    says whether the facts we carry are enough
  - `unified-system-model.md` — Phase 46: the SystemModel as the ONE complete artifact (`record.json` retired to deprecated compat)
  - Manifest design docs live in the `ros-launch-manifest` repo's `docs/` (Phase 31; that repo is a git dependency, so read them at the pinned tag or in `~/.cargo/git/checkouts/`)
  - `container-control-channel.md` — phase 64: the private socketpair to our
    own container binary, why the LoadNode service was the wrong channel for
    it, and what falls back to LoadNode anyway
  - `composable-load-admission.md` — how many composables may come up at once:
    why the governor is memory rather than a count, and why the answer differs
    per container mode
  - `rcl-interception.md` — RCL interception architecture + graph discovery evolution
  - `record-format.md` — record.json format: current fields + Phase 30 extensions (scopes)
  - `parser-context.md` — parser LaunchContext: scope chain, namespacing, captures
  - `launch-context-tool.md` — context extraction tool design
  - `manifest-slides.md` — presentation slides for launch manifest + RCL interception
- **Archived designs**: `docs/design/archive/` — completed/abandoned designs
- **Research**: `docs/research/data-quality-semantics.md` — data loss, latency, sync semantics survey
- **Linux RT study**: `docs/research/linux-rt-study.md` — every real-time measurement and finding in one place, with its raw data; add new ones there
- **Launch Tree IR**: `docs/roadmap/phase-22-launch_tree_ir.md` — IR design (feature-gated behind `--features ir`)
- **Topic Introspection**: `docs/roadmap/phase-25-topic_introspection.md` — graph view, namespace grouping, ELK layout, edge bundling
- **RCL Interception**: `docs/roadmap/phase-29-rcl_interception.md` — LD_PRELOAD interceptor, SPSC shared memory, frontier/stats plugins
- **Launch Scoping**: `docs/roadmap/phase-30-launch_scoping.md` — scope table, context extraction, cross-parser validation
- **Launch Manifest**: `docs/roadmap/phase-31-launch_manifest.md` — manifest crate, parser/executor integration, audit
- **Contract vocabulary**: `docs/roadmap/phase-67-contract-primitives.md`
  (additive vocabulary; acceptance was a byte-identical model) and
  `docs/roadmap/phase-68-contract-consequences.md` (analysis, mapper,
  verification, then retirement — in that order, because retirement was gated
  on a running system agreeing). **Both complete**; W4's record of what the
  migration found is the part worth reading, since two of the defects were
  invisible to any check that compared numbers
- **Migration Guide**: `docs/guide/parser-migration.md` — Rust parser migration (v0.6.0+)
- **Multi-host Guide**: `docs/guide/multi-host.md` — running one launch file's nodes across multiple hosts (ROS 2 has no `<node machine=>`)
- **Edge Machines Guide**: `docs/guide/edge-machines.md` — what to change on a Jetson-class board, and why `--container-mode observable` (now the default) is worth more than everything else combined

## Parser Parity Status

Entity counts match between parsers (100% functional equivalence). Remaining cosmetic differences: CMD deduplication, params_files expansion, CMD ordering, XML whitespace, array quoting, boolean case, extra_args defaults. See `docs/roadmap/phase-17-context_unification.md`.

## Distribution

PyPI: `pip install play_launch` is a small pure-Python FRONT END
(`py3-none-any`, phase 109, after scensim's `pypi/`). The binaries link one
distribution's libraries, so each (distribution, CPU) is one PAYLOAD archive,
`play_launch-<version>-<distro>-<arch>.tar.xz` (`scripts/pack_payload.sh`:
`bin/lib/share` plus `payload.json`), on the GitHub release. The front end's
`manifest.json` (`scripts/make_manifest.py`, written in CI, gitignored) names
each with URL, size and sha256; on first use, or `play_launch install`, the
front end downloads this host's archive, checks size and sha256, unpacks it
into a scratch directory and renames it into
`$PLAY_LAUNCH_HOME/<version>/<distro>-<arch>/` (default
`~/.local/share/play_launch`; `python/play_launch/fetch.py`). Offline:
`play_launch install --from <archive>`; `PLAY_LAUNCH_NO_DOWNLOAD=1` forbids
the download. `--version` before an install downloads nothing. PyPI used to
carry every distribution in six wheels, ~250 MB a release against a 10 GB
quota. Which distribution: `payload.py` (`PLAY_LAUNCH_ROS_DISTRO` >
`ROS_DISTRO` > the only `/opt/ros/<d>` served, else an error);
`python3 -m play_launch.payload` says what is served, installed, and picked.
A locally built wheel (`just build`) still carries its payload inside, under
`play_launch/dist/<distro>/`, and that copy wins. The payload's `lib` and
prefix go on `LD_LIBRARY_PATH` and `AMENT_PREFIX_PATH` for children: the
container is found through the ament index and rosidl finds
play_launch_msgs' typesupport through `LD_LIBRARY_PATH`, so an RPATH cannot
replace them. Three things a later change must keep: an archive is checked
(size, sha256, then its `payload.json` distro, CPU and version against the
front end's) before anything is unpacked, and a member or link leaving the
payload is refused; a payload directory is complete or absent, never half
written; and the GitHub release must exist before PyPI's front end does.

`.github/workflows/release-wheel.yml`: `plan` (a tag builds its version; a
nightly `X.(Y+1).0.devYYYYMMDDHHMM`, skipped when main has not moved since
the last nightly), `build-payload` (distro x arch, each in its
distribution's container, one archive), `front-end` (manifest pointing at
this run's release tag, refusing a missing or doubled archive; the wheel),
`smoke-test` (front end installed, `play_launch install --from` the row's
archive, `scripts/smoke_wheel.sh`), then on a `v*` tag `release`, or for a
nightly `publish-nightly` (its own pre-release `nightly-<stamp>`; older
than 14 days deleted), and `publish-pypi` (trusted publishing, the front
end only). A nightly's tag is made in `plan`, while its commit is still
main's tip: the workflow token is refused (403) a tag on a commit main has
moved past, so a nightly that did not publish KEEPS its tag:
`nightly-cleanup` only says how to recover ("Re-run failed jobs", which
reuses `plan`'s tag, or a fresh `workflow_dispatch` with `nightly: true`),
and the 14-day pruning deletes a tag no release came of. Deleting it made
every rerun fail at `--verify-tag` (#214). Nightly: `schedule` 18:00 UTC, or a manual run with `nightly:
true`; `pip install --pre --upgrade play_launch` takes it. A new
distribution = a row in `build-payload` and `smoke-test`, its name in
`front-end`'s `--expect`, and its Python in `payload.DISTRO_PYTHON`. Local:
`just publish-pypi` refuses; release from CI.
