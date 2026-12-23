# play_launch Roadmap

**Work is tracked in GitHub issues** (since 2026-12-23): each effort with work
left has a tracking issue (label `kind/tracking`), with the remaining items as
its task list. The current main effort is
[#59, the Linux guarantee chain](https://github.com/nano-ros-project/play_launch/issues/59).
Phase docs stay in this directory as design and history; do not add status to
them or to this page. A new multi-week effort gets a tracking issue, and a
design doc under `docs/design/` when it needs one.

Phases with work left, and their tracking issues:

| Phase | Tracking issue |
|---|---|
| 17 | [#42](https://github.com/nano-ros-project/play_launch/issues/42) |
| 22 | [#43](https://github.com/nano-ros-project/play_launch/issues/43) |
| 31 | [#44](https://github.com/nano-ros-project/play_launch/issues/44) |
| 37 | [#45](https://github.com/nano-ros-project/play_launch/issues/45) |
| 58 | [#46](https://github.com/nano-ros-project/play_launch/issues/46) |
| 60 | [#47](https://github.com/nano-ros-project/play_launch/issues/47) |
| 61 | [#48](https://github.com/nano-ros-project/play_launch/issues/48) |
| 65 | [#49](https://github.com/nano-ros-project/play_launch/issues/49) |
| 66 | [#50](https://github.com/nano-ros-project/play_launch/issues/50) |
| 85 | [#51](https://github.com/nano-ros-project/play_launch/issues/51) |
| 95 | [#52](https://github.com/nano-ros-project/play_launch/issues/52) |
| 97 | [#53](https://github.com/nano-ros-project/play_launch/issues/53) |
| 100 | [#54](https://github.com/nano-ros-project/play_launch/issues/54) |
| 102 | [#55](https://github.com/nano-ros-project/play_launch/issues/55) |
| 104 | [#56](https://github.com/nano-ros-project/play_launch/issues/56) |
| 105 | [#57](https://github.com/nano-ros-project/play_launch/issues/57) |
| 108 | [#58](https://github.com/nano-ros-project/play_launch/issues/58) |

The table and entries below are the roadmap as it stood when tracking moved,
kept as history. Its status column is no longer maintained.

---

## All Phases

| # | Phase | Status | Completed |
|---|-------|--------|-----------|
| 1–7 | Core CLI, dump_launch, docs, testing, I/O, logging | ✅ | 2025 |
| 8 | Web UI | ✅ | 2025-12-18 |
| 9 | Web UI Status Refactoring | ✅ | 2026-01-17 |
| 10 | Async Actor Pattern | ✅ | 2026-01-01 |
| 11 | Web UI Actor Integration | ❌ Dropped | — |
| 12 | Container-Managed Composable Nodes | ✅ | 2026-01-13 |
| 13 | Rust Parser Migration | ✅ | 2026-01-27 |
| 14 | Python Launch File Execution | ✅ | 2026-01-31 |
| 14.5 | Namespace Accumulation Fixes | ✅ | 2026-02-02 |
| 15 | Python API Type Safety | ✅ | 2026-01-31 |
| 16 | YAML Parameter Loading & Global Params | ✅ | 2026-02-06 |
| 17 | Context Unification & Parser Parity | 🔄 17.1–17.6 done | — |
| 18 | Code Quality | ✅ | 2026-02-08 |
| 19 | Isolated Component Manager | ✅ | 2026-02-17 |
| 20 | Web UI Modernization (Preact + SSE) | ✅ | 2026-02-20 |
| 21 | Build System Optimization | ✅ | 2026-02-18 |
| 22 | Launch Tree IR & WASM | 🔄 22.1–22.8 done; 22.9–22.11 remaining | — |
| 23 | Code Quality (round 2) | ✅ | 2026-02-25 |
| 24 | Web UI Parameter Control | ✅ | 2026-02-27 |
| 25 | Runtime Graph & Topic Introspection | 🔄 25.1–25.9 done | — |
| 26 | Web UI Metrics Dashboard | ✅ | 2026-03-01 |
| 27 | Runtime Dependency Check | ✅ | 2026-03-03 |
| 28 | Parser Integration Test Coverage | ✅ | 2026-03-03 |
| 29 | [RCL Interception & Frontier Tracking](./phase-29-rcl_interception.md) | ✅ | 2026-03-11 |
| 30 | Launch Tree Scoping | ✅ | 2026-03-19 |
| 30b | Group Scopes | ✅ | 2026-03-20 |
| 31 | Launch Manifest | 🔄 31.1–31.5 done (types, checker, fixtures, executor loading, static check CLI) | — |
| 32 | [Manifest Features (args, conditions, service checks)](./phase-32-manifest_features.md) | ✅ 32.1–32.6 (32.4 dropped) | — |
| 33 | [Manifest v2](./phase-33-manifest_v2.md) | ✅ | — |
| 34 | [Manifest Format Redesign (v1 → topic-name format, cross-scope merge)](./phase-34-manifest_redesign.md) | ✅ 34.1–34.8 | — |
| 35 | [Graph-Aware Budget Checking (critical path over the merged dataflow graph)](./phase-35-graph_aware_budget.md) | ✅ 35.1–35.8 | — |
| 36 | Runtime Enforcement | ✅ 36.1–36.8 | 2026-05-11 |
| 37 | Crate Split by Dependency Class | 📋 Planned (redesigned 2026-10-10; W0–W6 not started) | — |
| 38 | Linux RT Scheduling Apply-Layer | ✅ 38.1–38.10 | 2026-07-15 |
| 39 | RT Example Workspace | ✅ 39.1–39.4 | 2026-07-15 |
| 40 | Contract Shipping (sidecar + overlay) | ✅ 40.1–40.7 | 2026-07-15 |
| 41 | RT Config v2 (derived scheduling) | 🔄 41.1–41.5 done, 41.6 gated | — |
| 42 | [Autoware System Model Study](./phase-42-autoware_system_model.md) | 🔄 42.1–42.4 (study) done; 42.5–42.6 (proposal/design) pending per its doc | — |
| 43 | Runtime Consumes the SystemModel | 🔄 43.1–43.3, 43.5 done; 43.4 re-scoped | — |
| 44 | Vocabulary v2 + Chain-Aware Mapper | 🔄 44.1–44.6, 44.8 done; 44.7 handoff | — |
| 45 | Scheduling SSoT Unification | ✅ 45.1/45.7/45.8 + 45.10 shipped; 45.2/45.3 (model embedding) reverted | 2026-07-19 |
| 46 | Unified SystemModel (one artifact) | ✅ 46.1–46.6 | 2026-07-20 |
| 47 | [CLI cleanup + hard record.json removal](./phase-47-cli_and_record_hard_removal.md) | ✅ A1–A2, B1–B6 | 2026-07-20 |
| 48 | [Detangle namespace from scope tree](./phase-48-scope_namespace_detangle.md) | ✅ minimal + full | 2026-07-20 |
| 49 | [Retire last record.json reader + replay --model degradations](./phase-49-context_model_and_replay_degradations.md) | 🔄 A + B1 shipped; B2/B3 accepted as degradations | 2026-07-21 |
| 50 | [FQN member identity + full web visibility](./phase-50-fqn-identity-and-web-visibility.md) | ✅ | 2026-07-25 |
| 51 | [State ownership refactor](./phase-51-state-ownership-refactor.md) | ✅ | 2026-07-25 |
| 52 | [Timing config + failure surfacing](./phase-52-config-and-failure-surfacing.md) | ✅ | 2026-07-25 |
| 53 | [Web UI organization](./phase-53-web-ui-organization.md) | ✅ | 2026-07-25 |
| 54 | [Parameter source ordering](./phase-54-param-source-ordering.md) | ✅ | 2026-08-02 |
| 55 | [Launch toolchain consolidation](./phase-55-launch-toolchain-consolidation.md) | ✅ | 2026-08-03 |
| 56 | [CLI verb reshape for 0.9.0](./phase-56-cli-verb-reshape.md) | ✅ | 2026-08-03 |
| 57 | [Mixed-criticality RT demo + Chrome timeline](./phase-57-rt-mixed-criticality-demo.md) | ✅ | 2026-08-05 |
| 58 | [Deriving scheduling from contracts](./phase-58-scheduling-derivation.md) | 🔄 W2, W3.a done; W3.b–d, W5 open | — |
| 59 | [Timing vocabulary](./phase-59-timing-vocabulary.md) | 📋 decided; executed as phase 63 | — |
| 60 | [Linux scheduling realizer](./phase-60-linux-sched-surface.md) | ✅ | 2026-08-12 |
| 61 | [Edge startup storm](./phase-61-edge-startup-storm.md) | 🔄 W1–W2 done; W3 is phase 65 | — |
| 62 | [Diagnostics observability](./phase-62-diagnostics-observability.md) | ✅ | 2026-08-21 |
| 63 | [Duration type campaign](./phase-63-duration-type-campaign.md) | 🔄 W1–W5 done; W6 blocked on nano-ros, Autoware | — |
| 64 | [Private load channel for the isolated container](./phase-64-isolated-container-ipc.md) | ✅ | 2026-08-22 |
| 65 | [Mixed isolation granularity](./phase-65-mixed-isolation-granularity.md) | 📋 proposed | — |
| 66 | [cgroup per container](./phase-66-cgroup-per-container.md) | ✅ | 2026-08-24 |
| 67 | [Contract primitives](./phase-67-contract-primitives.md) | ✅ | 2026-08-29 |
| 68 | [Contract consequences](./phase-68-contract-consequences.md) | ✅ | 2026-08-29 |
| 69 | [Contract field table](./phase-69-contract-field-table.md) | ✅ | 2026-09-05 |
| 70 | [Consumer census](./phase-70-consumer-census.md) | ✅ | 2026-09-06 |
| 71 | [Fault detection and reaction](./phase-71-fault-reaction.md) | ✅ | 2026-09-06 |
| 72 | [Criticality from hazards](./phase-72-criticality-from-hazards.md) | ✅ | 2026-09-06 |
| 73 | [Live fault observer](./phase-73-live-fault-observer.md) | ✅ | 2026-09-06 |
| 74 | [Contract QoS applied](./phase-74-contract-qos-applied.md) | ✅ | 2026-09-06 |
| 75 | [Operational modes](./phase-75-operational-modes.md) | ✅ | 2026-09-07 |
| 76 | [Topic graph from remaps](./phase-76-graph-from-remaps.md) | ✅ | 2026-09-08 |
| 77 | [Inferred graph, measured](./phase-77-graph-verified.md) | ✅ | 2026-09-09 |
| 78 | [One derivation, two consumers](./phase-78-one-derivation-two-consumers.md) | ✅ | 2026-09-22 |
| 79 | [Runtime enforcement is a gate](./phase-79-runtime-enforcement-is-a-gate.md) | ✅ | 2026-09-22 |
| 80 | [The plan and what was applied](./phase-80-the-plan-and-what-was-applied.md) | ✅ | 2026-10-26 |
| 81 | [The docs describe the code](./phase-81-the-docs-describe-the-code.md) | ✅ | 2026-09-23 |
| 82 | [What a detector may see](./phase-82-what-a-detector-may-see.md) | ✅ | 2026-09-25 |
| 83 | [A takeover the contract can state](./phase-83-a-takeover-the-contract-can-state.md) | ✅ | 2026-09-28 |
| 84 | [A window is a least time](./phase-84-a-window-is-a-least-time.md) | ✅ | 2026-09-29 |
| 85 | [What the island left open](./phase-85-what-the-island-left-open.md) | 🔄 | — |
| 86 | [Lifecycle autostart from the launch file](./phase-86-lifecycle-autostart-from-the-launch-file.md) | ✅ (Jazzy acceptance run) | 2026-10-22 |
| 87 | [The Health page](./phase-87-health-page.md) | ✅ | 2026-10-14 |
| 88 | [Data-flow chains without contracts](./phase-88-data-flow-chains.md) | ✅ C1–C4 | 2026-10-14 |
| 89 | [Helping with DDS without touching it](./phase-89-dds-assist.md) | ✅ | 2026-10-14 |
| 90 | [A tidy grammar](./phase-90-a-tidy-grammar.md) | ✅ Complete | — |
| 91 | [Domain extensions](./phase-91-domain-extensions.md) | ✅ Complete (0.19.0) | — |
| 92 | [One PyPI package](./phase-92-one-pypi-package.md) | ✅ Complete | — |
| 93 | [Supervised budgets](./phase-93-supervised-budgets.md) | ✅ toolchain (0.18.0/0.18.1) | 2026-10-16 |
| 94 | [Contract values read from the launch tree](./phase-94-contract-values.md) | ✅ (rlm v0.2.4) | 2026-10-27 |
| 95 | [Service calls on a reaction route](./phase-95-service-calls-on-a-reaction-route.md) | ✅ (rlm v0.2.6; decisions taken 2026-10-30, released 0.21.0) | 2026-10-30 |
| 96 | [Closing the nano-ros seams](./phase-96-closing-the-nano-ros-seams.md) | ✅ (rlm v0.3.0; nano-ros #2889, #2892, #2893) | 2026-11-01 |

---

## Active & Planned

### Phase 17: Context Unification (in progress)

17.1–17.6 complete (unified LaunchContext, global statics removed, 6 parity fixes). 17.7 remaining: 6 categories of parser parity gaps (namespace, exec_name, params_files, container ordering, global params in XML cmd, exec path fallback).

See [phase-17-context_unification.md](./phase-17-context_unification.md).

### Phase 22: Launch Tree IR (remaining items)

22.1–22.8 complete (IR types, builder, evaluator, WASM codegen/runtime, 18 round-trip tests). Remaining: 22.9 Python AST compiler, 22.10 Python WASM integration, 22.11 Autoware smoke tests.

See [phase-22-launch_tree_ir.md](./phase-22-launch_tree_ir.md).

### Phase 25: Runtime Graph & Topic Introspection (in progress)

25.1–25.9 complete (graph builder, topic/QoS endpoints, TopicsTab, node badges, Cytoscape.js graph view with ELK layout). 25.10 in progress.

See [phase-25-topic_introspection.md](./phase-25-topic_introspection.md).

### Phase 30: Launch Tree Scoping (complete)

Scope table in both Rust and Python parsers. 83 scopes / 119 entities for Autoware, both parsers match exactly. Context extraction tool (`scripts/launch_context.py`).

See [phase-30-launch_scoping.md](./phase-30-launch_scoping.md).
Design: [docs/design/record-format.md](../design/record-format.md), [docs/design/launch-context-tool.md](../design/launch-context-tool.md).

### Phase 30b: Group Scopes (complete)

ScopeEntry refactored: `origin: Option<ScopeOrigin>` (null for groups, object for files). Groups with namespace attribute create anonymous scope entries. Autoware: 83 file scopes, 0 group scopes (uses `<push-ros-namespace>` pattern). Cross-parser comparison passes.

See [phase-30b-group_scopes.md](./phase-30b-group_scopes.md).

### Phase 31: Launch Manifest (in progress — 31.1–31.5 done)

Per-launch-file manifest system. Describes expected communication graph: topics, services, actions, QoS, timing contracts. Manifest crate, parser integration, executor audit. Uses Phase 30 scope table as the bridge between manifests and the launch tree (then `record.json`, now the SystemModel's `structure.scopes`). Shipped: types, checker, fixtures, executor loading, integration tests, source spans, static check CLI (110 tests).

See [phase-31-launch_manifest.md](./phase-31-launch_manifest.md).
Design: `docs/launch-manifest.md` in the `ros-launch-manifest` crate — moved
there in phase 31, and since phase-55 W2 that crate is a git dependency pinned
by tag, so the file is no longer in this repo (find it under
`~/.cargo/git/checkouts/ros-launch-manifest-*/`).

### Phase 36: Runtime Enforcement (complete)

Closes the static → runtime contract loop. Extends Phase 29 LD_PRELOAD interception with an RMW-layer hook set (36.1) and adds a `RuleEngine` consumer that evaluates manifest contracts against live traffic (36.3). Also: QoS-negotiation visibility (36.2), `--enforce-rules` CLI flag (36.4), `GraphPlugin v2` warn-only (36.5), lifecycle-aware gating (36.6, transition-event subscriber 36.6.1), v3 blocking enforcement (36.7), and DDS event callbacks (36.8). All done per the phase doc's status line; the `RuleEngine` is what phase 73 later turned into the live fault observer.

See [phase-36-runtime_enforcement.md](./phase-36-runtime_enforcement.md).

### Phase 37: Crate Split by Dependency Class (planned)

Split the ROS-free parts of `play_launch` (~14k of its 43.6k lines) into neutrally named, `MIT OR Apache-2.0` crates that build without a ROS workspace, so they can be reused or published (`rcl-interception-event`, `linux-sched-attr`, `cgroup-delegate`, `process-group-supervisor`, `ros2-container-control`, `ros-launch-manifest-monitor`): the interception event layout (removing the duplicated `EventKind`), Linux scheduling (`sched_setattr`, `SCHED_DEADLINE`, cpuset probe), cgroup v2 delegation, process supervision, and the container control protocol; then the contract-aware enforcement engine. W0 first removes the module back-edges (mostly `cli::config` imported downward) and adds a `check-crate-layers` gate. Redesigned 2026-10-10: the 2026-05 plan split by feature, so its executor crate would have needed ROS anyway, and two of its seven parts were made obsolete or done by phases 47 and 55.

See [phase-37-crate_split.md](./phase-37-crate_split.md).

### Phase 38: Linux RT Scheduling Apply-Layer (complete)

Turns the shared scheduling spec (`ros-launch-manifest-sched` + `check --sched`) from validate-now into apply: `--sched <file.toml>` + `--sched-apply {off,warn,strict}` sets `SCHED_FIFO`/`SCHED_RR` + priority + CPU affinity from the resolved `posix` tier — **per thread** (`/proc/<pid>/task/*` sweep; later threads inherit). Composables scheduled via `ComponentEvent.pid` + start-time identity (38.9). **Non-root** via the ROS-free `play_launch_rt_helper` holding `CAP_SYS_NICE` only (38.10) — the main binary must never carry a file capability (`AT_SECURE` would drop `LD_LIBRARY_PATH` and its ROS libs). Verified on-kernel, unprivileged: `fifo=11/11` on every node. `SCHED_DEADLINE` deferred *at the time* — **Phase 60 shipped it** (`sched_setattr(2)` replaced `sched_setscheduler(2)`, reservations derived under `reservations: required`), so read this entry as phase-38 history, not as the current apply layer. User guide: [docs/guide/rt-scheduling.md](../guide/rt-scheduling.md).

See [phase-38-linux_rt_scheduling.md](./phase-38-linux_rt_scheduling.md).
Design: [apply-layer](../superpowers/specs/2026-07-06-linux-sched-apply-layer-design.md) · [RT helper (38.10)](../superpowers/specs/2026-07-14-rt-helper-design.md).

### Phase 39: RT Example Workspace (complete)

A small real colcon workspace (`tests/fixtures/rt_workspace/`, new `rt_demo` package: sensor node, FIFO-pinned control node, one composable) that is both the runnable example behind `docs/guide/rt-scheduling.md` and an integration fixture — committed `system.toml` + manifest validated in CI, sched-apply smoke on our own nodes. Shipped: `rt_demo` package (sensor/control/filter), committed contract sidecar + user-overlay example + `system.toml`, `tests/tests/rt_workspace.rs` (5 tests; skip when unbuilt; in `just test-all`).

See [phase-39-rt_workspace_example.md](./phase-39-rt_workspace_example.md).
Design: [docs/superpowers/specs/2026-07-15-rt-workspace-fixture-design.md](../superpowers/specs/2026-07-15-rt-workspace-fixture-design.md).

### Phase 40: Contract Shipping — Provider Sidecars + User Overlay (complete)

The manifest stays a separate file; its shipping changes. Provider channel: `<name>.contract.yaml` next to `<name>.launch.{xml,py,yaml}`, installed with the package. User overlay (general user-side source): `<overlay>/<pkg>/launch/<name>.contract.yaml` (`--contracts <dir>`) — primary use today is supplying contracts for packages that ship none (Autoware; its manifest set migrates to this layout in-phase). Precedence overlay > provider > legacy `--manifest-dir` (retired in-phase once the Autoware set — `NEWSLabNTU/autoware-contract`, 75 manifests — migrates to the overlay layout); document-level replacement in v1. Requires `ScopeOrigin.path` (additive record-format change). Embedding contracts inside launch files was investigated and rejected — see the [research note](../research/manifest-annex-in-launch-files.md).

See [phase-40-contract_shipping.md](./phase-40-contract_shipping.md).
Design: [docs/superpowers/specs/2026-07-15-contract-shipping-design.md](../superpowers/specs/2026-07-15-contract-shipping-design.md).

### Phase 41: RT Config v2 — Derived Scheduling (41.1–41.5 done, 41.6 gated)

Answers design feedback on the three-part RT config (scatter, format heterogeneity, hand-written `system.toml` conflicting with derivable context, hard-wired contract→sched mapping). Scheduling context is now derived from launch+contract via a pluggable `SchedMapper` (trait + built-ins: `manual`, `rate_monotonic`, `deadline_monotonic`); the platform file shrinks to platform facts + explicit overrides, unifies on YAML, is per-target (`<stem>.system.<target>.yaml`), and ships through the Phase 40 provider/overlay channels with overlay-root discovery (`$PLAY_LAUNCH_CONTRACTS` / XDG / `/etc`) — auto-applied at launch/replay when `--sched` is absent. `check --explain` shows the merged plan with per-node provenance; `contract eject` seeds overlays from installed providers (contract + platform file together). `tests/fixtures/rt_workspace/` exemplifies the v2 model (provider sidecar, Zephyr stub proving per-target coexistence, user overlay) alongside the kept `system.toml` bridge test; `docs/guide/rt-scheduling.md` is rewritten around v2. Legacy `system.toml` parses via the bridge — deprecated but supported until nano-ros migrates (41.6, gated on that track, not yet scheduled).

See [phase-41-rt_config_v2.md](./phase-41-rt_config_v2.md).
Design: [docs/superpowers/specs/2026-07-16-rt-config-v2-design.md](../superpowers/specs/2026-07-16-rt-config-v2-design.md).

---

### Phase 43: Runtime Consumes the SystemModel (43.1–43.3, 43.5 done; 43.4 re-scoped)

`replay --model system_model.yaml`: the checked artifact from `play_launch resolve` becomes the runtime's single source for identity, contracts (RuleEngine), and scheduling (AppliedTier). As planned, record.json stayed the spawn-info companion bound by sha256 in `meta.inputs`; phases 46/47 then made the model the ONE artifact and removed that binding. Landed 2026-07-17: RuleEngine view-struct with `from_model`, sched from `execution.tiers`/`bindings`, web-UI scopes from the model, model-path default for `launch`; 43.4 re-scoped (see the doc). Orthogonal to Phase 42 (content vs plumbing).

See [phase-43-runtime_consumes_system_model.md](./phase-43-runtime_consumes_system_model.md).
Design: [docs/design/system-model.md](../design/system-model.md) + nano-ros RFC-0050.

### Phase 44: Vocabulary v2 + Chain-Aware Mapper (44.1–44.6, 44.8 done; 44.7 handoff)

Linux implementation of the Phase 42 designs: additive contract vocabulary (explicit path triggers timer/input/once/spontaneous, `sync:`, `buffer:`, integrator-owned `chains:` with checked `via:` links) + the `chain_aware` mapper (clock-segmented chains — PiCAS drain-toward-sink within event segments, RM boundaries, criticality-RM/DM fallback) with 9 new checker rules (`explicit-trigger`, `inherited-rate`, `once-durability`, `sync-feasibility`, `queue-drain-rate`, `chain-shape`, `chain-link`, `chain-budget`, `chain-sampling-feasibility`). Validated on rt_workspace (`points_to_cmd` chain example, mapper switched to `chain_aware`) and at scale on Autoware planning_simulator (trigger annotation from the W3 census + 3 chains, closing the `/planning/trajectory` declaration gap by authoring the real bridge node `autoware_planning_validator`) — 2 real defects found and fixed: interior clock boundaries (`chain-link` rejected any boundary but the first — fixed via the boundary-consumption rule) and a group-nesting node-identity gap (a node behind a bare `<group>` resolved to a phantom FQN — fixed by indexing identity under the nearest ancestor file scope too). `docs/guide/rt-scheduling.md` gained a "Chains" authoring-workflow section (§1.7); `launch-manifest.md` gained the vocabulary-v2 field reference + all new rule severities. SystemModel layer-2 embedding: coordination note delivered ([system-model-vocab-v2-embedding.md](../design/system-model-vocab-v2-embedding.md)); the embedding itself is the Phase 43/SystemModel track's follow-up.

See [phase-44-vocab_v2_chain_mapper.md](./phase-44-vocab_v2_chain_mapper.md).
Designs: [vocabulary v2](../superpowers/specs/2026-07-17-contract-vocabulary-v2-design.md) · [chain-aware mapper](../superpowers/specs/2026-07-17-chain-aware-mapper-design.md).

### Phase 45: Scheduling SSoT Unification (45.1/45.7/45.8 + 45.10 shipped; 45.2/45.3 reverted)

Set out to make the SystemModel the single source of truth for scheduling: `resolve` runs the mapper once and embeds its complete output (resolved chains, per-path ranks, mapper identity) into the model, so runtime apply, `--explain`, analysis, monitoring, and nano-ros all read scheduling from the model instead of re-deriving it. **The embedding (45.2/45.3) landed and was reverted** (2026-07-20): the model carries the applied tiers/bindings, not the resolved plan, so `up --explain` is degraded by design (see `docs/guide/rt-scheduling.md` §1.3). 45.10 split the mapper core so nano-ros consumes it (their phase-296 W5). The diagnostic-renderer unification (Autoware's 111-line warning flood → ≤3) and the three FQN builders shipped.

See [phase-45-sched_ssot_unification.md](./phase-45-sched_ssot_unification.md).
Design: [docs/design/system-model-sched-ssot.md](../design/system-model-sched-ssot.md).

### Phase 46: Unified SystemModel — One Complete Artifact (complete)

Makes `system_model.yaml` the ONE user-facing artifact, retiring the Phase 43 two-artifact (model + `record.json`) split. `dump <launch> -o m.yaml` and `resolve` now emit the same complete model (structure + contracts + scheduling) for BOTH parsers — contracts/sched apply on the shared scope table (`ScopeOrigin.path`, Phase 40.1) independent of parser, so `--parser python` gets full parity with Rust, not a structure-only subset; a stale pre-40.1 Python install now fails loud instead of silently degrading. `replay --model system_model.yaml` spawns directly from the model (no `record.json` companion needed) — cmdline assembly (exec path, argv, injected env, materialized param files) relocated from parse-time into `record.json` to spawn-time from the model (46.3). (The `<node machine=>` → `execution.deploy[fqn].host` mapping added here for nano-ros #236 was REVERTED on 2026-07-31 — `machine=` is ROS 1 syntax, not ROS 2.) `record.json` is retired to a deprecated compat/dev surface: `dump --format record` (parser-parity tooling, `just compare-dumps`) and `replay --input-file record.json` without `--model` (warns, one release's grace) — no hard removal.

See [phase-46-unified_system_model.md](./phase-46-unified_system_model.md).
Design: [docs/design/unified-system-model.md](../design/unified-system-model.md).

---

## Reference

- **Phase 20** (Web UI Modernization): [phase-20-web_ui_modernization.md](./phase-20-web_ui_modernization.md) — Preact + htm architecture reference
- **Future ideas**: [future-considerations.md](./future-considerations.md)
- **Archived phase docs**: `archive/`

- **Phase 50** — ✅ FQN member identity + full web visibility (issue 0001 resolved, 0006 partial; 2026-07-25).
  [phase-50-fqn-identity-and-web-visibility.md](./phase-50-fqn-identity-and-web-visibility.md).
- **Phase 51** — ✅ state ownership refactor: reducer + container split (issues 0002/0003 resolved; 2026-07-25).
  [phase-51-state-ownership-refactor.md](./phase-51-state-ownership-refactor.md).
- **Phase 52** — ✅ timing config + failure surfacing (issues 0004/0005 resolved; 2026-07-25).
  [phase-52-config-and-failure-surfacing.md](./phase-52-config-and-failure-surfacing.md).
- **Phase 53** — ✅ web UI organization remainder (issue 0006 resolved; 2026-07-25).
  [phase-53-web-ui-organization.md](./phase-53-web-ui-organization.md).
- **Phase 54** — ✅ ordered parameter sources (issue 0007; the ordering was
  built then discarded three times before 2026-08-02 completed it end to end;
  54.1–54.5 landed 2026-07-27, nano-ros pin bump in that repo).
  [phase-54-param-source-ordering.md](./phase-54-param-source-ordering.md).
- **Phase 55** — ✅ launch toolchain consolidation (W0–W3 done, 2026-08-02/03):
  layer 2 (`src/ros-launch-resolve/`, with the parser inside it) folded into
  this repo by `git subtree`, its cargo workspace kept separate and gated by
  `just check-layer2-isolation`; `ros-launch-manifest` became a git dependency
  pinned by tag (`just bump-manifest`). RFC-0060 amended by nano-ros
  `9baebb2eb`.
  [phase-55-launch-toolchain-consolidation.md](./phase-55-launch-toolchain-consolidation.md).
  Design: [docs/design/launch-toolchain-topology.md](../design/launch-toolchain-topology.md).
  Counterpart: nano-ros phase-332.
- **Phase 56** — ✅ CLI verb reshape for 0.9.0: `replay` → `up`; the removed
  verb errors naming its replacement, and the hidden variant deletes at 1.0.0.
  The wave that moved `resolve`/`dump`/`check`/`plot`/`contract` onto
  `ros-launch-resolve` was **reverted** (Phase 56 amendment, D2/D5) — it left
  no `play_launch` verb able to write the `system_model.yaml` that `up`
  requires, and pointed users at a developer binary they do not have.
  [phase-56-cli-verb-reshape.md](./phase-56-cli-verb-reshape.md).
- **Phase 57** — ✅ mixed-criticality RT demo + Chrome timeline export. Proves
  the RT apply path does something: on one CPU the safety chain goes from
  272/1013 frames past its 60 ms deadline to 0/1039 (p99 106.6 → 13.3 ms), at
  a 26–37% cost to best-effort throughput. Verified against live processes with
  `chrt -p`, because both runs' logs were byte-identical until this phase added
  apply logging. Workspace: `examples/rt_av_demo/`. Report:
  [docs/reports/rt-mixed-criticality/](../reports/rt-mixed-criticality/).
  [phase-57-rt-mixed-criticality-demo.md](./phase-57-rt-mixed-criticality-demo.md).
- **Phase 58** — 🚧 deriving scheduling from contracts. Cost was unauthorable in
  the v2 platform schema, so `sched_derive.rs` substituted a path's *deadline*
  for its cost. W1 (authorable) and W4 (reservations) shipped in Phase 60;
  **W2 is done** — `play_launch measure` turns a run into `budget_us` from
  `CLOCK_THREAD_CPUTIME_ID` rather than asking an integrator to invent one,
  and reports response time beside it because the same rt_av_demo callback
  costs 3.05 ms of CPU and 40.43 ms of wall clock. Remaining: deadline
  decomposition (W3) and synthesis (W5). Study:
  [docs/research/scheduling-derivation-prior-art.md](../research/scheduling-derivation-prior-art.md).
  [phase-58-scheduling-derivation.md](./phase-58-scheduling-derivation.md).
- **Phase 66** — ✅ cgroup-per-container (W1, W2, W4 shipped; W3 closed by
    measurement): `isolated` already surrendered
    everything that makes a ROS container a container (shared address space,
    shared executor, one participant); cgroup v2 gives the resource and
    lifecycle half back to separate processes, and gives it back **better** —
    `memory.oom.group` turns the failure model into a per-container choice
    (`=1` all members die together, `=0` only the offender does) where both a
    real container and plain processes each give you one row and no say. The
    grouping needs no new config: the launch file already names each
    composable's target container, and a composable inherits its container's
    cgroup at fork, so per-container grouping costs **zero** changes to
    `play_launch_container`. Also fixes a wrong number — summing child RSS
    over-counts shared pages **2.4x**. Explicitly no performance claim: process
    count, thread count and runqueue depth are untouched.
    [phase-66-cgroup-per-container.md](./phase-66-cgroup-per-container.md).
  - **Phase 87** - ✅ the Health page: what is wrong with this run, now
    (2026-10-12 to 2026-10-14). Tier 1 of the big-system observability
    design (W0-W7: issue book, exits and crash loops, logs, delivery
    latency, graph against the run, startup timeline) and Tier 2's H, I, J,
    K, L, N plus lifecycle activation. Nearly every item changed on its
    first Autoware run: the "diagnostics costs 30%" finding was a busy Fast
    DDS listener in play_launch's own participant; the resource monitor's
    own cost fell from 8.9% to 0.34% of a core (NVML queried per process,
    sysinfo walking every thread); Humble's `get_parameters` returns
    nothing when one requested name is undeclared; Autoware under
    `isolated` drops ~5.2 M discovery datagrams at startup; and the test
    suite's domain allocator shared a domain between concurrent tests about
    40% of the time.
    [phase-87-health-page.md](./phase-87-health-page.md).
  - **Phase 88** - complete: data-flow chains without contracts (2026-10-14).
    Chains discovered from stamps a node carries from input to output
    (exact: Autoware's 8-topic planning chain, and old stamps re-sent) and
    from same-thread take-then-publish (sampled: the data flowed, the time a
    lower bound), data age propagated across nodes that restamp, and a
    Chains page from source to sink. A contract adds a budget, nothing more.
    [phase-88-data-flow-chains.md](./phase-88-data-flow-chains.md).
  - **Phase 89** - complete: helping with DDS without touching it
    (2026-10-14). play_launch never changes a user's DDS setting; it
    observes and names the fix: per-node DDS environment (`check` and
    Health), large messages against IP reassembly, one `discovery_pressure`
    issue (Autoware under `isolated`: 119 participants, 49 under
    observable, ~5 M datagrams dropped), a pasteable DDS report
    (`dds_report.txt`). Its own participant was left alone: the busy
    listener did not follow the orphaned segments.
    [phase-89-dds-assist.md](./phase-89-dds-assist.md).
  - **Phase 90** - complete: a tidy grammar (2026-10-17, shipped in 0.18.x). Stage 1 of 2: fold,
    rename and remove contract keys (one bound type underneath the readable
    keys; one place per fact; one meaning per key; derived-only
    criticality; one settle shape), with fix-its and a migration command.
    [phase-90-a-tidy-grammar.md](./phase-90-a-tidy-grammar.md).
  - **Phase 91** - complete (0.19.0, rlm v0.2.0; consumer PRs nano-ros #2502 and the safety island #11 open) (rlm v0.1.66:
    the core interface, rlx's front end, dimension checker and evaluator, and
    `use:`; Numbat rejected; v0.1.70: worst-case proofs; v0.1.71: severity
    profiles, ament-index packaging, qualified keys and `rlm.lock`; v0.2.0:
    the vehicle keys and the ASIL default moved out of the core, the
    reference extensions, derived bounds in the model, the extension
    reference and author's guide): domain extensions (2026-10-17). Stage 2: rlx
    extensions (a units-checked, total expression language with traced
    derivations and Z3-proved worst cases), YAML severity profiles, ament
    packaging, and the vehicle keys and the ASIL default moved out of the
    core. Design: rlm `docs/design/extension-system.md`.
    [phase-91-domain-extensions.md](./phase-91-domain-extensions.md).
  - **Phase 92** - complete (0.18.2 on PyPI): one PyPI package (2026-10-17).
    `pip install play_launch` again: one wheel per Python, glibc and CPU
    carries every ROS distribution sharing that tag, and the tool picks the
    payload at run time from `ROS_DISTRO`; the 0.17.0 per-distribution
    projects and the meta package are gone. CI smoke-tests every wheel in a
    plain container per distribution and CPU, which found libz3 missing
    from every Jazzy-and-later wheel and a sequence-layout crash on Lyrical
    and Rolling (`rosidl_runtime_rs`). Released as 0.18.2; no consumer needed a change.
    [phase-92-one-pypi-package.md](./phase-92-one-pypi-package.md).
  - **Phase 97** - P1-P4 done (2026-11-03, 0.24.0; follow-up 0.24.1): links,
    transport measured, sourced and checked against runs (rlm
    `docs/design/links.md`, refining issue 55). P1 one transport reader
    (#0042), P2 `links:`, P3 `measure` proposals, P4 `check --against`
    transport; P5 (a runtime link monitor) not adopted.
    [phase-97-links.md](./phase-97-links.md).
  - **Phase 108** - W1-W2 done 2026-12-19: the graph view, rewritten. A
    node-centred `/api/graph` (v2) whose endpoint lists equal `ros2 node
    info --include-hidden` (an unnamed node, actions, services and hidden
    names were wrong), members matched to ROS nodes (FQN map, interceptor,
    namespace), traffic per endpoint; the page draws namespace and container
    boxes, ports, topic vertices, member state and traffic.
    [phase-108-graph-view-v2.md](./phase-108-graph-view-v2.md).
  - **Phase 107** - complete 2026-12-06: release R shipped 2026-12-05 (rlm v0.3.31-v0.3.35, play_launch 0.43.0), R+1/R+2 2026-12-06 (rlm v0.3.36): the contract's layers and the
    standard's words. Deletions and moves (contract reservations, the core
    ISO 26262 default, the bundled `vehicle.braking`), one demand
    vocabulary, realization to the platform file, modes as guarded
    transitions, renames to standard terms, and a decision on the safety
    layer. rlm specifies, play_launch (Linux) and nano-ros (RTOS) follow.
    [phase-107-contract-layering.md](./phase-107-contract-layering.md).
  - **Phase 106** - done (W1-W5, 2026-11-24): running and exporting part of
    a launch tree. `--only`/`--exclude` on the usual launch command, an
    Excluded member state, bounded runs with a verdict, a per-run launch
    prefix, on/off switches on the web UI's Launch tree, and
    `play_launch export` to keep a pick as a launch file.
    [phase-106-launch-selection.md](./phase-106-launch-selection.md).
  - **Phase 105** - done (W1-W7, 2026-11-23; colour literals and library bumps left): web UI hardening and
    modernization (#0111). Mutations only from our own page, gates that
    lint every file and check bindings, a header that stays current, one
    multiplexed stream with shared hooks, CSS tokens, routing,
    accessibility, log-tab scale, cleanup.
    [phase-105-web-ui-hardening.md](./phase-105-web-ui-hardening.md).
  - **Phase 104** - S1-S3 done (rlm v0.3.15-v0.3.27, play_launch 0.32.0-0.36.0), S4 planned (2026-11-13): the contract grammar revision, in
    stages: removals (overdue aliases, `links.monitor`, `tolerance`, a
    deprecation registry), two meanings settled, one release of
    contract-key renames and relocations (`reaction`, `functions`, rates as
    `Hz` values, `early` into `vehicle.braking`, `supervision` to the
    platform file), then additions on demand (end-to-end protection,
    quoted strings, actions, transforms, several hosts). rlm specifies,
    play_launch (Linux) and nano-ros (RTOS) follow. Design: rlm
    `docs/design/grammar-revision/`.
    [phase-104-contract-grammar-revision.md](./phase-104-contract-grammar-revision.md).
  - **Phase 103** - complete (D1-D9, rlm v0.3.15, play_launch 0.32.0; 2026-11-13): defects the grammar review found
    in shipped behaviour, fixed before the revision: a constant predicate
    never judged at run time (fail-unsafe), criticality not derived for
    hazards that enter a mode, three meanings of entering a mode and of an
    omitted `on:`, independence passing on an absent node, action routes,
    and message text.
    [phase-103-contract-review-defects.md](./phase-103-contract-review-defects.md).
  - **Phase 102** - complete (M0-M4 built, M5 evaluated, 2026-11-09): the contract safety model's
    build order across phases 100 and 101 (foundations: a Safe-ROS fixture
    and an interceptor field reader; one rlm release for all grammar; then
    runtime checks, explain and guides, nano-ros) and its evaluation:
    expressiveness, detection by seeded defects, false positives on the
    island and Autoware, timing against fault injection, runtime cost,
    author burden, and agreement with nano-ros.
    [phase-102-safety-model-build-and-evaluation.md](./phase-102-safety-model-build-and-evaluation.md).
  - **Phase 101** - complete (built in phase 102, 2026-11-09): fault tolerance, when most of the
    system is safety critical (rlm `docs/design/fault-tolerance.md`, design
    issue 59; twelve case studies). Core: `m` on a redundant group (MooN), one
    `independence:` form, `on_silence` on an external subscriber, three
    `on:` classes. Derived: restart credit from `respawn`, standby,
    fail-operational, freedom from interference.
    [phase-101-fault-tolerance.md](./phase-101-fault-tolerance.md).
  - **Phase 100** - complete (built in phase 102, 2026-11-09): safety functions, from Safe-ROS
    and seven use cases (rlm `docs/design/safety-functions.md`, design
    issue 58). One new key, `modes.<m>.commands`: a commanded topic is a
    final element, its one publisher the arbiter, the invariant held for
    the whole level; plus `hazards.<h>.requirement`. Use-case specifics
    are extensions.
    [phase-100-safety-functions.md](./phase-100-safety-functions.md).
  - **Phase 99** - complete (T0-T5, rlm v0.3.10-v0.3.12, play_launch 0.27.0-0.29.0): tier rename (phase 98 N7,
    decided: rename, own phase). `tier` (rlm `TierDef`/`ResolvedTier`,
    the model's `execution.tiers`, nano-ros's `system.toml` `[tiers.*]`)
    takes the standard word for the unit; options task (recommended),
    scheduling context, executor; T0 is the user's pick. Same R / R+1 / R+2
    schedule, model schema 5 at R+1; nano-ros follows in its own phase.
    [phase-99-tier-rename.md](./phase-99-tier-rename.md).
  - **Phase 98** - complete (N0-N7; rlm v0.3.3-v0.3.12; N7 done as phase 99): standard names (rlm
    `docs/design/standard-names.md`, design issue 57). The vocabulary takes
    the standards' words: `severity` holding an ASIL becomes `integrity`;
    rung/ladder/floor/window/scope path become degradation level, degradation
    chain, minimal risk condition, dwell and event chain. Each old name is
    retired over three releases (warned alias, refused with the new name,
    listed in a `check-terms` gate); saved models keep loading.
    [phase-98-standard-names.md](./phase-98-standard-names.md).
  - **Phase 95** - ✅ (rlm v0.2.5/v0.2.6, 2026-10-27): service calls on a
    reaction route. A client states its wait and fallback (`timeout`,
    `on_timeout`, `on_rejected`), a server `idempotent`/`stale_after`; the
    walk charges a call the worse of its success and failure branches, six
    `call-*` rules judge calls on a route, and the Health page reports
    `call_unanswered` from new interception hooks. Decided at evaluation
    (2026-10-30, released in 0.21.0): `call-unbounded` is an error where a
    lower rung exists for `on_timeout:` to fall to, and
    `call-unbounded-floor` a warning on a floor, where no timeout can bound
    the call (the island's emergency stop); `call-deadlock` stays a
    warning, `stale_after` a trusted fact, actions are deferred.
    [phase-95-service-calls-on-a-reaction-route.md](./phase-95-service-calls-on-a-reaction-route.md).
  - **Phase 94** - ✅ (rlm v0.2.4, 2026-10-27): contract values read
    from the launch tree. `$(param …) <unit>`, `$(var …) <unit>` and `$(let …)`
    in any quantity, evaluated per scope instance before any rule reads the
    contract; `rt_av_demo` reads its rates and leases, schedule byte-identical,
    and `lidar_hz:=100` re-derives it. Wave 2: both parsers (and the Python
    dumper) record the configuration log, so `$(var x)` refuses a reassigned
    name (`var-ambiguous`), `$(var x @<node>)` reads it where the node was
    declared, and `--explain` follows a `<param>` to the assignment it read.
    [phase-94-contract-values.md](./phase-94-contract-values.md).
  - **Phase 93** - ✅ on the toolchain side (0.18.0, 0.18.1): supervised budgets (2026-10-15). A budget
    is a bound (analysed) or supervised: `supervise: { reaction, mechanism }`
    beside `source:` (rlm), an overrun row per supervised budget checked
    against the FTTI with its detection delay, a LEVEL column, and the
    lowering nano-ros's deadline monitor reads; a timer period's feasible
    range (S5). The island's S3, S4, S6, S7 and nano-ros's monitor remain
    there; no realizer reads `safe_state.supervise` yet. [phase-93-supervised-budgets.md](./phase-93-supervised-budgets.md).
  - **Phase 80** - ✅ (W1-W4 2026-09-22, `check` gate 2026-10-26): the plan and what was applied (2026-09-21). A
    composable's derived tier is printed by `check --sched --explain`, written
    into the model's `execution.bindings`, and then dropped for every
    composable under `--container-mode observable|stock` with no message
    anywhere - the guard at `component_events.rs:189-191` is correct (there is
    no pid to schedule) and silent. The one warning that covers a slice of it
    needs two or more chain members in a container AND a plan carrying
    `chain_member_nodes`, which `SchedPlan::from_model` never does
    (`sched_plan.rs:44-51`) - and since 47.B3 that is `up`'s only plan source,
    so it cannot fire on a user path at all. The refusal moves to where the
    container mode is known, before anything is spawned. Issue #0035.
    [phase-80-the-plan-and-what-was-applied.md](./phase-80-the-plan-and-what-was-applied.md).
  - **Phase 79** - ✅ (2026-09-22; roadmap updated 2026-10-22): runtime enforcement is a gate, or it says it is
    not. Three breaks compose into a CI mode that passes with no
    measurement behind it: interception is the rule engine's only event source
    and cannot be turned on from the CLI, so the default `--enforce-rules
    warn` enforces nothing and says so nowhere (#0031); `emit` flips
    `strict_violated` before reading `severity`, so a `/rosout`
    graph-deviation WARNING ends a run 57 ms in and the error-class rules are
    never evaluated (#0032); and the strict watcher sends the shutdown watch
    channel only, one of the three steps the signal path sends, so the actors
    wait for a SIGTERM nobody sent and the supervisor hangs with its nodes
    still driving (#0033). W4 writes the `--enforce-rules` guide that has
    never existed (#0036 item 4).
    [phase-79-runtime-enforcement-is-a-gate.md](./phase-79-runtime-enforcement-is-a-gate.md).
  - **Phase 81** - ✅ the documentation describes the code that exists
    (2026-09-23, rlm **v0.1.39**). v0.1.38 fixed the docs' EXAMPLES and left
    their prose and arithmetic unverified; a mechanical diff of the generated
    format reference against the spec then found **six live fields the
    specification never mentioned**. Two formulas were stated BACKWARDS, both
    in the direction that reads as correct: a fan-in publishes at the SUM of
    its input rates without `sync:` (not the min, which understates the load
    by exactly the factor that decides whether it fits), and sampling cost is
    the sum of sampling PERIODS, not of period-plus-computation. Claims with
    no implementation behind them were removed (a `max_age`-versus-budget
    check that exists nowhere; `qos-match` "runs per satisfiable arg model",
    which has no arg logic at all). The finding that outlives it: the doc test
    added in v0.1.38 to stop this drift matched a fence with `trim_end()` and
    no `trim_start()`, so every INDENTED fence was invisible — a guard that
    cannot see a class of input reads as coverage, and its block count was
    five short. Issues #0042-#0045 filed.
    [phase-81-the-docs-describe-the-code.md](./phase-81-the-docs-describe-the-code.md).
  - **Phase 82** - ✅ (2026-09-25): what a detector may see, and what a reaction
    may cross (2026-09-25, rlm **v0.1.43**). On the WG's L4 design, omitting a
    hazard's `on:` bought 10 ms of slack, because the FDTI took the MIN over
    every mechanism of every wanted class. W1-W3 (landed together): `on:` is
    a set, the FDTI is the max over the claimed classes of the min over each
    class's mechanisms, `hazard-unguarded` names only what counts for the
    class it reports plus the detectors declared in vain, and `max_age`
    counts toward an omission only under `mechanism: diagnostics |
    application`. Issue #0046 ruled. W4 (a sampling hop in the reaction walk)
    landed as `81bed6ac`.
    [phase-82-what-a-detector-may-see.md](./phase-82-what-a-detector-may-see.md).
  - **Phase 86** - ✅ (W0-W5 2026-10-12; Jazzy acceptance passed
    2026-10-22): a lifecycle node's autostart comes from the
    launch file (2026-10-10). `<lifecycle_node>` is dispatched (XML/YAML,
    Jazzy `autostart`), the Python `LifecycleNode` captures `autostart`, `up`
    drives `Active` nodes to active, and the rlm bump stops projecting
    nano-ros's system-wide `[lifecycle]`, `features` and `[deploy.*]` build
    fields into the model (rlm `docs/model-boundary.md`; nano-ros phase 486
    W5/W7).
    [phase-86-lifecycle-autostart-from-the-launch-file.md](./phase-86-lifecycle-autostart-from-the-launch-file.md).
  - **Phase 85** - in progress: what the island's board runs left open
    (2026-10-01). The Autoware Safety Island's S32K344 runs (phase8-W30,
    W31) sized `call_mrm` at 206 ms = link 57 + tick 118 + work 31, because
    0.13.0 charges no `max_transport` in the fault arithmetic (I1: charge it
    on the guard edge, not after a window's deadline; then `call_mrm` 149
    and the window ends within 10,149 ms). Design items, mostly rlm's: a
    timer jitter key (D1), a service-edge cost and budget separate from
    deadline/monitor (D2, with nano-ros), an on-demand topic with no
    minimum rate (D3; 2 start-up `rate-hierarchy-runtime` violations on the
    board), and route versus callback at run time (D4). Plus 6 open
    Dependabot alerts (T3, closed 2026-10-26). Extended 2026-10-05 with the checker's DX gaps
    from the island's survey (`docs/dx-ux-gaps-2026-10.md` there): a
    contract that states the grammar it needs (D5; the PATH 0.12.0 refuses
    the island contract with an unknown key and never names a version),
    contract-vs-code endpoint diff (D6), the rlm semantics the island's
    head comment had to explain (D7), acknowledged warnings (D8), param
    bindings (D9), `bounded_by:` (D10); `--version` with git describe and
    the rlm tag (I2), refusals naming the checker (I3), a parse refusal
    distinct from a rule failure and `--expect` (I4), ASCII / no colour /
    width when piped (I5), a complete `--export-graph` (I6), a
    `declared-not-charged` notice (I7), `endpoint-unwired` (I8), rlm
    refusing `/` in an endpoint key and better suggestions (I9, I10),
    install prefixes per scope (I11). Cheap first: I2-I5, I7-I10, T9
    (0.13.1). Structural on `phase85-rest` with rlm v0.1.49: I1 (the link
    charged on the guard edge), D1 (`jitter:`), D3 (`on_demand:`), D5
    (`rlm:` header), I6 (export v2), D7 (text); D2, D4, D8-D10 decided,
    not built; D6 (`check --against`) and I11 done 2026-10-26; D8
    (`acknowledged:`, rlm v0.2.3) done 2026-10-26; D9 is phase 94 and D2
    phase 95 (both done 2026-10-27).
    [phase-85-what-the-island-left-open.md](./phase-85-what-the-island-left-open.md).
  - **Phase 84** - complete: a window is a least time, and its notice is
    charged once (2026-09-29, rlm **v0.1.47**, text only). rlm said a
    `window:` rung lasts "at most" its duration; the number is the driver's
    guaranteed time, so it is a MINIMUM, and the rung below starts within its
    own route after the deadline. The arithmetic already charged the
    owner's late notice there (the island's `call_mrm` 110 ms holds the
    100 ms tick); new rule `window-expiry` checks that it does, and
    `check --explain` prints `window >=` and the interval the rung ends in.
    No TOTAL moves.
    [phase-84-a-window-is-a-least-time.md](./phase-84-a-window-is-a-least-time.md).
  - **Phase 83** - complete: a takeover the contract can state, and the
    checker can refuse (2026-09-28, rlm **v0.1.46**). Four keys for the
    Autoware Safety Island's RTSS@Work demo: `when:` (a fault, or the loss of
    a function, by value), `window:` (a timed rung bound to the parameter the
    image runs), `exit:` (the driver's answer, only on a windowed rung) and
    `entry_speed` + `settle: { decel, jerk }` (the settle derived per hazard
    from the braking profile: 2033.33 ms from 3.0 m/s, 2525.33 ms from the
    4.23 m/s phase 7 actually braked from). Twelve rules, a cumulative
    `ladder-rung-budget`, and `check --explain` prints the fault-reaction
    arithmetic per (hazard, rung). Fixes: ladder selection per hazard by
    fault class (#0057), and an off-host sink observed at its first host take
    (#0058). F1 reverses phase 75's Autoware headline: `comfortable_stop`
    requires the function the availability timeout removes, so it is skipped,
    not failed. The brief's failing variants do not fail at the decided
    30 km/h; the phase doc says by how much.
    [phase-83-a-takeover-the-contract-can-state.md](./phase-83-a-takeover-the-contract-can-state.md).
  - **Phase 78** - complete (0.12.0): one derivation of the mapper input, two
    consumers (2026-09-21). The resolver lowers every non-input trigger to
    `input: []` and drops the rate, so nano-ros rebuilds a timer's rate from
    the first output's `min_rate_hz` and the two toolchains agree on the
    island only because a redundant promise is present. The model gains the
    checker's per-path facts (`trigger`, `sync`, `min_latency_ms`, `buffer`,
    `severity_levels`, effective `node_criticality`) and `sched_derive`'s
    derivation moves to rlm's new `derive` crate, which both consumers call.
    [phase-78-one-derivation-two-consumers.md](./phase-78-one-derivation-two-consumers.md).
  - **Phase 77** — ✅ the inferred graph, measured (2026-09-09). Phase 76's
    edges were all inferences from a naming convention and nothing had checked
    one against a running system. `interception/endpoints.tsv` now records
    every publisher and subscription CREATED, and `scripts/verify_graph.py`
    (`just verify-graph` in the Autoware fixture) grades the model against it:
    **256 of 269 inferred edges confirmed, zero contradicted**; of the 13
    misses six are services spelled like publishers, four dangling remaps in
    Autoware's own launch files, three conditional endpoints the run did not
    select. The first thing it found was ours: the interceptor could not see a
    remap (`rcl_get_global_arguments` is not an exported symbol, so every
    topic-keyed consumer named remapped topics wrongly; fixed with
    `rcl_node_resolve_name`), and `build_global_graph` had 114 edges between
    zero vertices. With those fixed, Autoware's planning simulator reports 11
    causal cycles from a tree with zero contracts.
    [phase-77-graph-verified.md](./phase-77-graph-verified.md).
  - **Phase 76** — ✅ the topic graph the launch file already states. The
    Autoware model had 119 nodes and **0 topics**, so every graph rule was
    computing over nothing; 371 remaps described the wiring and nothing read
    them. Direction comes from the `~/input/`–`~/output/` convention, read in
    one place, counted where undecidable, and always beaten by a contract.
    0 → 110 topics, 114 edges — and it proves the R6 review mechanically.
    [phase-76-graph-from-remaps.md](./phase-76-graph-from-remaps.md).
  - **Phase 75** — ✅ operational modes, the axis deferred three times. A
    function is a named guard group, a mode is what it requires plus an
    ordered fallback ladder, and per-mode requirement values are `overrides:`
    over scalars that stay scalars. A hazard's `reaction` may name a mode:
    every rung is checked in its own right, the last rung must survive the
    fault, and `fault-reaction-budget` measures the floor. On Autoware,
    `comfortable_stop` is proved unable to cover a 2 s interval the
    emergency floor can. Live: `mode 'driving': LOST — falling to 'stopped'`.
    [phase-75-operational-modes.md](./phase-75-operational-modes.md).
  - **Phase 74** — ✅ the contract's QoS reaches the running node. Deadline,
    liveliness and lease become `qos_overrides` parameters on the model,
    applied where the node opted in, verified by VALUE afterwards. Three
    defects in the apply path found by the first runs (the map vs the ordered
    list a spawn renders; `automatic` liveliness cannot lapse; rclcpp takes
    a QoS event only with a callback registered). `just fault`: DDS reports
    the lapse at 99.3 ms from a number in the contract.
    [phase-74-contract-qos-applied.md](./phase-74-contract-qos-applied.md).
  - **Phase 73** — ✅ the fault observer runs live. `RuleEngine` watches
    every hazard's guards and sinks on the interception stream: DDS
    liveliness/deadline events or a silence tick detect, a provenance-free
    sink publish is the reaction, and both land in `runtime_violations.jsonl`
    while the system runs. The first run found the reaction landing BEFORE
    the observer's threshold — the watchdog is faster than ten periods — so
    detection looks back through a sink buffer. Live and post-hoc agree to
    0.00 ms on `just fault`.
    [phase-73-live-fault-observer.md](./phase-73-live-fault-observer.md).
  - **Phase 72** — ✅ criticality is a consequence of the hazards. A node
    that feeds, detects or reacts for a hazard takes its severity (max, never
    sum); the `high|medium|low` label becomes `Kind::Consequence`, reported
    redundant where it agrees and contradicted where it does not, and stands
    only where no hazard reaches. `rt_av_demo`'s three labels are all derived.
    [phase-72-criticality-from-hazards.md](./phase-72-criticality-from-hazards.md).
  - **Phase 71** — ✅ fault detection and reaction. One requirement
    (`hazards.<h>.ftti`), one reaction edge (`on_violation` on the detecting
    subscriber), one fact (`safe_state.settle`); FDTI and FRTI derived, six
    rules. Verified on `rt_av_demo` with the lidar killed mid-run (observed
    104 ms against a derived 107) and on Autoware's real MRM chain with its
    own parameter-file numbers (1944 ms: fits 2 s, fails 1.5 s).
    `check --emit diagnostics-params` is the adoption path.
    [phase-71-fault-reaction.md](./phase-71-fault-reaction.md).
  - **Phase 70** — ✅ the consumer census: which fields are actually READ
    (W1–W5 complete; the `kind` column, closed `criticality`, cross-scope
    liveliness, the `_ms` spellings retired, and the jitter vocabulary
    verified on a running system — `just jitter` in `rt_av_demo`, an oracle
    by construction: observed spread 6.03 ms against a true 6.0).
    Phase 69 says what is legal; this says what is acted on. The four fields
    retired in 67/68 were each found by hand after shipping, by the same
    procedure — `scripts/field_census.py` performs it, classifying every read
    as transport or consuming, and `--check` gates `just check`. **140 fields:
    131 consumed, 9 unread.** `exclude_patterns` has three mentions in the
    whole codebase and suppresses nothing; `correlation` is `semantics: age`'s
    shape exactly. It also forced a cross-repo correction: nano-ros does not
    read `node_concurrency`, so phase 68 W5's seam is still open. W2 ruled on
    all nine: two deleted, three given the rule each was waiting for
    (`rate-hierarchy` upper bounds, `qos-match` liveliness, `jitter-range`),
    four model-side copies kept for nano-ros and baselined as its debt. W3
    makes the retirement argument countable (`scripts/derivation_census.py`):
    of 24 authored topic rates, 10 agree with the graph, 0 genuinely disagree,
    and **11 are underivable** — external sources — so the deletion it
    licenses is the derivable copies only, never the field.
    [phase-70-consumer-census.md](./phase-70-consumer-census.md).
  - **Phase 69** — ✅ the field table: one source for the contract grammar.
    The manifest parser had **no unknown-key rejection anywhere**, so
    `max_latencyy: 5ms` deleted a budget and `rate_hzz: 100` deleted the
    declaration `derivable-rate` reads — silencing the diagnostic that pointed
    at the mistake, while `check` reported `1 clean`, exit 0. The grammar lived
    in three places nothing compared; **six of 66 fields appeared nowhere in
    the 1752-line specification**. `field_table.rs` is now the single source
    and `docs/format-reference.md` is generated from it. Severity was measured
    first: across 42 files and 132 key paths **exactly one key was dead**, so a
    hard error rather than a deprecation window. Found on the way: a parse
    failure silently dropped the whole file at exit 0, and a vacuous test whose
    scope path named topics that did not exist.
    [phase-69-contract-field-table.md](./phase-69-contract-field-table.md).
  - **Phase 68** — ✅ contract consequences: analysis, mapper, verification,
    retirement (W1–W4 done, 2026-08-29; manifest `v0.1.17`). Made the checker
    and mapper read what phase 67 added, then RETIRED the old paths after a
    running system agreed. Fixed a silent wrong answer measured on a two-output
    node — a route that never traverses `masks` was charged for it,
    `to_tracks` costing **45ms where the truth is 30ms** — plus the sampling
    cost missing from `scope-budget` (**40% of the real total** on
    `rt_workspace`) and six declared facts no arithmetic read. Two of the
    mapper's jobs are REFUSALS, not derivations: an exclusive group is one
    schedulable entity rather than N, and a per-thread reservation is refused
    where exclusive paths span threads. **`chains:`/`segments:` are gone** — a
    route is derived from `trigger:`/`output:` facts and a scope path states
    two ends and a budget; a contract still carrying `chains:` is a parse
    error naming the replacement. Equivalence was checked by PROVENANCE, not
    by the numbers: `rt_workspace` gives the same two priorities under plain
    budget ranking with no route at all, so a numeric gate passed while the
    derivation was not being used. The one-release deprecation window was
    deliberately skipped (0.10.0 was never tagged), recorded rather than
    glossed.
    [phase-68-contract-consequences.md](./phase-68-contract-consequences.md).
  - **Phase 67** — ✅ contract primitives: the vocabulary (2026-08-29). A
    contract states what the code does and what it must achieve; anything
    computable from those is derived. Measured, `rt_workspace`'s three-node
    contract wrote **100 nine times** and was about a third irreducible. Added
    jitter as a requirement (`max_jitter`/`min_latency`), deadline-miss
    handling (`miss:`), path exclusion (`concurrency:`, from which callback
    groups derive — nano-ros already keys its tiers on
    `(node, callback_group)`), and the two ROS 2 QoS policies we describe but
    never ask for. Strictly ADDITIVE: nothing removed, nothing consumed, and
    the acceptance criterion — every existing contract resolves
    BYTE-IDENTICALLY — was met.
    [phase-67-contract-primitives.md](./phase-67-contract-primitives.md).
  - **Phase 65** — 📋 mixed isolation granularity: phase 61's W3 made concrete
  after a second vehicle hit the cost. One container, per-composable policy:
  a short isolate list keeps fork+exec (segfault boundary, per-node OOM,
  restart) for the nodes that need it; the rest load as threads on the paths
  that already exist. 93 processes and ~110 DDS participants become ~8 and
  ~34 on the motivating stack.
  [phase-65-mixed-isolation-granularity.md](./phase-65-mixed-isolation-granularity.md).
- **Phase 64** — ✅ a private load channel for the isolated container
  (implemented 2026-08-22): play_launch spoke LoadNode over rmw to its own
  container binary, and a launch of ~150 fresh processes jams that layer
  exactly when load status matters — one AutoSDV launch produced 14 spurious
  30s LoadNode timeouts and 8 ComponentEvent waits, all false alarms confirmed
  loaded by ListNodes. Both ends of the conversation are ours; a
  `socketpair(2)` per container (W1) retires five timeout-and-fallback
  mechanisms on the default path, and W2 adds `query`/`status`/`cancel` so a
  lost load is asked about rather than inferred from silence. LoadNode
  remains for stock containers, which have no other interface. Measured A/B
  on the reporting stack: the three alarm classes went 18 / 18 / 5 → 0 / 0 / 0.
  [phase-64-isolated-container-ipc.md](./phase-64-isolated-container-ipc.md).
- **Phase 63** — 🚧 the duration type campaign: executing Phase 59 as a type
  change rather than a parser change, across ~455 Rust sites in two tag-pinned
  repositories. W1–W5 landed (the `Duration` type, the migration of both
  repos and every contract on disk); W6 (sunset of the deprecated names) is
  blocked on nano-ros and Autoware — though phase 70 W4 has since retired the
  `_ms` spellings as parse errors on this side.
  Chosen over the cheap parse-only option because that leaves every consumer
  holding a bare `f64` whose unit lives in a field name — the shape of the bug
  where a *deadline* was substituted for a *cost*.
  [phase-63-duration-type-campaign.md](./phase-63-duration-type-campaign.md).
- **Phase 59** — 📋 timing vocabulary: units move onto the value
  (`max_latency: 12ms`), because `budget_us: 8` meaning 8 ms is a 1000x error
  that type-checks. Split out of Phase 58 — independent work, and cheaper now
  than it will ever be again: the real corpus uses two renameable field names.
  [phase-59-timing-vocabulary.md](./phase-59-timing-vocabulary.md).
- **Phase 60** — ✅ completed the Linux scheduling realizer. The `posix`
  realizer emits exactly one policy: `SCHED_FIFO` for every ranked node,
  nothing at all for the rest. `SCHED_RR` parses and is never emitted,
  `SCHED_DEADLINE` has a *"not applied in v1"* warning, and `budget_us` /
  `deadline_policy` reach `system_model.yaml` and are consumed by nothing.
  Migrates the apply layer to `sched_setattr`, adds a typed `posix:` block,
  derives RR on ties and DEADLINE under an opt-in all-or-nothing rule, and
  makes `isolated_cpus` mean something. Absorbs Phase 58 W1+W4 — a
  reservation's runtime has no source until cost is authorable. Four findings
  shape it: a per-TID sweep multiplies a reservation ~11x; DEADLINE outranks
  every FIFO thread regardless of priority; a DEADLINE task cannot `fork()`
  without reset-on-fork, and isolated containers fork per composable; and an
  exclusive cpuset is **measurably** unreachable from an unprivileged session
  on stock Ubuntu, so the product path errors with a setup command while the
  A/B arm runs privileged. **Outcome:** the three-arm A/B says reservations
  LOSE to fixed priority on vanilla `rclcpp` (217 → 9 misses under
  `SCHED_FIFO`, 217 → 42 under `SCHED_DEADLINE`), at a best-effort cost of
  −16% vs −5% — CBS's sporadic release model does not match an
  `rclcpp::spin()` event loop. Reported, not tuned away.
  Result: [docs/reports/rt-mixed-criticality/reservations-result.md](../reports/rt-mixed-criticality/reservations-result.md).
  Design:
  [2026-08-10-linux-sched-feature-surface-design.md](../superpowers/specs/2026-08-10-linux-sched-feature-surface-design.md).
  [phase-60-linux-sched-surface.md](./phase-60-linux-sched-surface.md).
- **Phase 61** — ✅ W1: the edge startup storm. A 144-process Autoware launch
  on a 12-core AGX Orin put **484 tasks in the runnable queue at load1 203**
  and held ~10 of 12 cores for 49 s; on the vehicle the OOM killer took the
  operator's GNOME. Measured, and the obvious fix measured wrong: pacing the
  spawns doubled a 10.6 s startup for a 10% cut in peak runnable tasks,
  because the cost of a wide launch is the processes *existing*, not their
  starting together. What moves it is the process count — `--container-mode
  observable` brings the same system up on **3.9 cores instead of 10.2**,
  peak load1 45 vs 190, 1.4 GiB vs 3.5, and finishes *faster* (8.4 s vs
  10.7 s). So both throughput gates ship off, the `MemAvailable` floor ships
  on (it never blocks until memory is actually short), children get
  `oom_score_adj +300` so the kernel picks a node over the desktop, and
  `isolated` mode warns when it would fork more than `4 * ncpu` processes.
  Two defects found on the way: `max_concurrent_load_node_spawn` was dead
  config, and `Startup complete` fired before anything had started
  (issue #0016). Also unblocked the reporter's project: 0.9.0 could not parse
  `<arg><choice>` at all. **W2 done**: staged startup (`startup.order` glob
  groups hold producers until their consumers are in the ROS graph; off by
  default). W3, per-node isolation granularity, is not started and became
  phase 65.
  [phase-61-edge-startup-storm.md](./phase-61-edge-startup-storm.md).
- **Phase 62** — ✅ diagnostics observability (W1–W3 done). Four hours of a
  golf-cart Autoware stack produced 405,480 diagnostic statuses and not one
  WARNING or STALE — a monitor that could not represent the states in
  between. W1 fixed four registry and transport defects (the registry
  hoarded every status it ever saw behind a `get_history` with zero
  callers); W2 added node-card badges; W3 a level-over-time strip.
  [phase-62-diagnostics-observability.md](./phase-62-diagnostics-observability.md).
