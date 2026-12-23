# play_launch Issues

Bugs and frictions to fix — one file per issue, `NNNN-slug.md` with YAML
frontmatter (`id`, `title`, `status: open|resolved|wontfix`, `type`,
`severity`). These files ARE the issue tracker; numbering is local and
sequential, allocated by taking the next free `NNNN`. GitHub issues are not
used. (`0001`–`0006` carry a trailing `(GH #N)` from when numbering mirrored
github.com/NEWSLabNTU/play_launch/issues — historical, not a live link.)
Resolved issues move to `archived/`. Design direction lives in
`docs/design/`; implementation plans in `docs/roadmap/` phase docs.

An issue may also cover `ros-launch-manifest`, the one remaining external
repository (a git dependency pinned by tag since phase-55 W2) — it has no
tracker of its own. Name the repo in the issue body. `ros-launch-resolve` and
`play_launch_parser` are no longer separate repositories; they live in
`src/ros-launch-resolve/` here.

## Open

**#0137** -- `nice`, a multi-CPU `cpus` and `uclamp_*` overrides never reach a
launch. See `0137-nice-cpus-and-uclamp-overrides-never-reach-a-launch.md`.

**#0133** -- the newest PyPI release reads rlm v0.3.36 (L4's CI needs
v0.3.51+). See `0133-pypi-release-behind-rlm.md`.

**#0132** -- `launch_selection`'s exclude test hangs past 60 s under the full
suite. See `0132-launch-selection-hangs-under-load.md`.

**#0131** -- monitor `source_latency` at an origin (rlm v0.3.55). See
`0131-source-latency-runtime-monitor.md`.

**#0130** -- the Linux task-set builder and its terms. See
`0130-linux-task-set-builder.md`.

**#0127** -- differential, mutation and bounded testing of the analysis arithmetic. See
`0127-analysis-differential-and-mutation-testing.md`.

**#0126** -- linux monitors in the container, including availability and lossless. See
`0126-linux-monitors-availability-lossless.md`.

**#0125** -- each run-time check defined once, with its detection time and a shared test table. See
`0125-runtime-check-definitions.md`.

**#0124** -- one timing analysis library both realizers call. See
`0124-timing-analysis-library.md`.

**#0123** -- two container-loading tests (`container_executors`'s
`observable_keeps_component_container_isolateds_thread_per_component`,
`launch_export`'s `command_form_loads_one_composable_into_its_container`)
time out under the full suite's load and pass alone. See
`0123-container-tests-time-out-under-full-suite-load.md`.

**#0107** -- a YAML-frontend composable's `param: [{from: …}]` is dropped:
`parse_yaml_composable_nodes` reads only inline `name:` entries. See
`0107-yaml-composable-param-file-dropped.md`.

`just check-issue-index` fails if this section and the per-file `status:`
frontmatter disagree.

## Resolved

**#0129** -- multi-core clusters: global fixed priority (Bertogna-Cirinei)
and global EDF reservations (GFB) in the engine; reserved nodes are analysed
in their partition. See `archived/0129-multi-core-cluster-analysis.md`.

**#0138** -- a reserved node's later threads ran as ordinary threads: they
are looked at again for 15 s after the apply and given their `SCHED_FIFO`.
See `archived/0138-a-reserved-nodes-later-threads-are-ordinary.md`.

**#0128** -- best-case response times, so `max_jitter` is judged: the engine
carries a best case beside the worst, and `response-jitter` /
`chain-response-jitter` judge the spread. See
`archived/0128-best-case-response-times.md`.

**#0134** -- an unknown read wait was charged 0 ms and a chain could read as
fitting: `read-wait-unknown` now covers every branch the total was decided
over, and is a warning naming the total a lower bound where it fits. See
`archived/0134-unknown-read-wait-charged-zero.md`.

**#0122** -- a contract beside the root launch file could not read an arg
the root file declares with a default: the root scope kept only the
command-line arguments. It takes the configurations its run left now, as an
include's scope does. See `archived/0122-root-scope-args-miss-defaults.md`.

**#0121** -- `sync-budget` on a fusion that runs on every arrival
(gyro_odometer): intended for `sync:`, which states a message_filters
synchroniser; such a node writes no `sync:` and its acceptance window as
`max_age`. Wontfix. See `archived/0121-sync-budget-for-fire-on-every-arrival-fusion.md`.

**#0120** -- every `/diagnostics` publisher upstream of a guard takes the
hazard's integrity: intended (`feeds` is the upstream causal closure,
contract-theory.md). Wontfix. See
`archived/0120-diagnostics-publishers-take-hazard-integrity.md`.

**#0119** -- `services.<s>: { type, external: server }` was dropped by
rlm's empty-entity cleanup before `collect_externals` read it, so its
clients were `dangling-entity` errors. Kept now. See
`archived/0119-external-service-declaration-dropped.md`.

**#0118** -- a `$(param)` under a node the contract's `if:`/`unless:`
drops was evaluated and refused as `param-node-unknown`. Not read now.
See `archived/0118-dropped-node-param-evaluated.md`.

**#0117** -- a client's `on_timeout: { enters }` could name no mode of an
enclosing scope. Visible now. See
`archived/0117-client-enters-mode-of-enclosing-scope.md`.

**#0116** -- an event chain's critical path could start and end at paths
that neither read its input nor publish its output (a node-level end in a
path-level DP). See `archived/0116-chain-ends-were-nodes-not-paths.md`.

**#0115** -- the reaction walk left a `safe_state` path through its status
outputs and charged the longest route round them. It follows `emits`
now. See
`archived/0115-reaction-walk-takes-the-longest-route.md`.

**#0112** -- a process's output reached only its `out`/`err` files. What its
`output` routes to the screen (stderr by default; both streams for
`screen`/`both`/`full`; nothing for `own_log`; `OVERRIDE_LAUNCH_PROCESS_OUTPUT`
over all) is now also printed as `ros2 launch` prints it, `[<name>-<N>] <line>`.
The model carries `output` (ros-launch-manifest v0.3.30). See
`archived/0112-process-output-not-shown-as-ros2-launch-does.md`.

**#0114** -- the capped RT and I/O helpers exited at load under
`RMW_IMPLEMENTATION=rmw_zenoh_cpp`: a capped binary ignores `LD_LIBRARY_PATH`,
and librcl's load-time RMW check could not load `libzenohc.so`. They now run
without the RMW variables. See `archived/0114-capped-helpers-exit-under-rmw-zenoh.md`.

**#0113** -- `getcap` was looked up only on `PATH`, so under a systemd user
unit (no `/usr/sbin`) the RT helper read as unprivileged, `--sched` was
never applied, and `verify` said `libcap2-bin` was missing. It is found in
`/usr/sbin` or `/sbin` too. See `archived/0113-getcap-looked-up-only-on-path.md`.

**#0111** -- web UI: body-less POSTs any web page could send, header
figures that froze, ESLint skipping `components/`, and 13 smaller defects.
Fixed by phase 105 (W1-W7). See `archived/0111-web-ui-survey-2026-11.md`.

**#0110** -- a node's command line kept one remap rule per `from`, in hash
order, so a group's `<set_remap from="/tf" to="/tf"/>` lost to the node's
own `('/tf', 'tf')`. Every rule is passed in launch_ros's order now. See
`archived/0110-remaps-collapsed-by-from.md`.

**#0109** -- a `.launch.py` `ParameterFile(…, allow_substs=True)` was read
as written, so Nav2's servers got `$(var …)` in their parameters. The node
takes the file `ParameterFile.evaluate` gives. See
`archived/0109-python-parameter-file-opt-in-ignored.md`.

**#0108** -- a launch file that drives its `LifecycleNode` with
`EmitEvent(ChangeState(matches_action(node), …))`, as slam_toolbox's do on
Jazzy, failed at the import. The stand-ins exist now, and a configure plus
an activate makes the node autostart. See
`archived/0108-lifecycle-change-state-events.md`.

**#0106** -- a `<param from=…>` file was substituted whether or not it set
`allow_substs`, so a file holding `$(var x)` for another include to fill
refused the whole launch (`Undefined variable`). It is read as written
unless it opts in, as launch_ros's `ParameterFile` does, for nodes,
containers and composables. See `archived/0106-param-file-substituted-without-opt-in.md`.

**#0105** -- a composable given a Nav2-style parameter file received the
whole file: sections without a leading `/` (`amcl:`) and nested ones
(`global_costmap: global_costmap:`) were not recognised, and the XML
frontend selected no node at all. Both frontends now select a node's
sections as launch_ros's `to_parameters_list` does. See
`archived/0105-composable-param-file-sections.md`.

**#0104** -- a container started as a plain `Node` running
`component_container_isolated` (Nav2's Humble bringup) was not a container,
so every composable was blocked on `ContainerNotFound`. The model now marks
a named `rclcpp_components` container executable as a container. See
`archived/0104-plain-node-container.md`.

**#0103** -- a composable whose LoadNode reply was lost was handed to the
ComponentEvent path and, when the container then answered nothing,
re-verified forever: no failure, no startup summary, "N pending" for good.
It now fails as `container-busy` once `load_total_budget_secs` is spent,
as the direct path already did. See `archived/0103-*`.

**#0102** -- a composable's parameter file was expanded only when its
name ended in `.yaml`/`.yml`, so Nav2's `RewrittenYaml` (an extension-less
temporary file) reached every server as a literal `__param_file` and they
ran on their defaults. Read as YAML whatever its name, as
`LoadComposableNodes` does. See `archived/0102-*`.

**#0101** -- Nav2 with `use_composition:=True` did not come up: a tuple
`target_container` (`(namespace, '/', container_name)`) became its own
repr, a callable `OnProcessStart` `on_start` was dropped without a word
(and the Python dumper dropped both forms), and a container's composables
were loaded all at once in hash order, so Nav2's lifecycle manager could
deadlock a single-threaded container. All three fixed; loads go one at a
time per container in launch-file order. See `archived/0101-*`.

**#0100** -- under the Rust parser a launch file's own `OpaqueFunction`
could not import `launch_ros.ros_adapters` (`get_ros_node`, to wait for a
service), read `context.is_shutdown`, or call `ParameterFile.evaluate`
(ceilbot's `nav2_composed.launch.py`). All three are stand-ins now: the
node has no graph and a wait returns at once, and `evaluate` writes the
substituted copy `launch_ros` writes. See `archived/0100-*`.

**#0099** -- the Rust parser refused a substitution a launch extension
defines (`@expose_substitution` under the `launch.frontend.launch_extension`
entry points, e.g. ceilbot's `$(robot-value ...)`) with `Unknown
substitution type`, so the launch did not resolve. It is now performed by
the extension's own class, loaded as `launch` loads it, in the caller's
context (pyexec C ABI 15). See `archived/0099-*`.

**#0098** -- `play_log` filled disks: `diagnostics.csv` was 88-97% of an
Autoware run (about 0.5 GB an hour) and no run was ever removed. It now
records level changes only by default (`diagnostics.record`), a large
log directory is pointed out at startup, and `play_launch log list|prune`
removes old runs by date, count, size or kind of file. See
`archived/0098-*`.

**#0097** -- `check --against` did not report how close a recorded run
came to each subscriber's silence bound (`deadline`, `lease_duration`,
`max_age`): largest and 99.9th percentile inter-arrival gap, and the margin.
GitHub #25, L4 PL-11. Now reported, with `silence-margin` and
`silence-exceeded` warnings. See `archived/0097-*`.

**#0096** -- the default parser accepted an untyped parameter value from a
substitution (`$(command 'xacro ...')`) that YAML cannot read, where
`ros2 launch` refuses it (AutoSDV car A: `: ` in a URDF comment). It now
refuses the same cases stock does; literal text and a plain Python string
are still kept as strings. See `archived/0096-*`.

**#0094** -- three integration tests failed only when the whole suite ran.
Three are fixed (a report-channel race, a CPU-bound timeout, a stock
shutdown bound); the interception chains test did not fail again in 24
runs, 8 of them beside full CPU load, and now keeps the launcher's log for a recurrence. See
`archived/0094-*`.

**#0095** -- the Rust parser skipped Autoware 2.1.0's `<autoware_node>`
with a WARN, losing its nodes (three in golf cart perception). It is now
executed as upstream's action does, a component with `target` or a process
with the Agnocast transport environment, in XML, YAML and Python, checked
against stock `ros2 launch` running the real extension. A tag that is no
ROS 2 action is now refused, as launch refuses it. See `archived/0095-*`.

**#0090** -- a conditional `OnProcessExit` handler (an `on_exit` function,
e.g. shut down on exit code 2) was ignored, so a respawning node looped where
`ros2 launch` ends the launch. The function is evaluated at parse time for
every exit code, the codes it shuts down on ride on the model, and the
runtime ends the launch on them without respawning. A function that raises
or keeps state is refused with a warning. See `archived/0090-*`.

**#0084** -- shutdown started with SIGTERM and gave each process a fixed 2 s
and 5 s whatever it declared. It now sends SIGINT (still leaving the ROS graph
first and staggering the group), then SIGTERM and SIGKILL on the action's
`sigterm_timeout` and `sigkill_timeout` (5 s and 5 s by default), carried on
the model. See `archived/0084-*`.

**#0082** -- `observable` ran a `component_container_isolated` on one
thread for all its components. `play_launch_container --dedicated-executors`
now gives each an executor and a thread, as stock does, and `observable`
passes it for such a container. See `archived/0082-*`.

**#0091** -- `--parser python` seemed to ignore an `OnProcessExit` shutdown
handler: the binary imported a stale 0.30.0 `play_launch` package from
`~/.local` ahead of its own. A wheel's binary now imports the package it was
shipped with. See `archived/0091-*`.

**#0093** -- the dlopen'd `pyexec` object had no logger, so every warning
the Python frontend raised was dropped. The loader now hands it the host's
(C ABI 13, now 14). See `archived/0093-*`.

**#0092** -- the Rust parser did not write `SetEnvironmentVariable` to
`os.environ`, so a later `OpaqueFunction` read the old value. The Python
frontend now keeps `os.environ` and the launch environment as one, as
`launch` does. Fixed on the way: a reused object address discarded a
distinct action as executed twice. See `archived/0092-*`.

**#0089** -- a missing parameter file was judged backwards by the Rust
parser: a plain node's was an error and a composable's a warning, where
`ros2 launch` warns for the first and fails on the second. Both frontends now
judge as launch does. See `archived/0089-*`.

**#0088** -- a missing include was reported as a bare `IO error` with a hint
to try `--parser python`. It now names the file and the including file, and
leaves the hint out. See `archived/0088-*`.

**#0087** -- `<executable cwd=…>` was ignored by the Rust parser, so a process
ran in play_launch's own directory, and the parser warned that `shell=` was
ignored although it was honoured. `cwd` now reaches the process on every
frontend and both start paths, and the table no longer warns about `shell`,
`cwd` or `launch-prefix`. GitHub #27. See `archived/0087-*`.

**#0085** -- `<unset_env>` and `launch-prefix` never reached the spawned
process. An unset is now recorded as one (an inherited variable is removed
too), carried with the prefix on the model, and applied at spawn; a
container's prefix goes in front of play_launch's own container binary.
See `archived/0085-*`.

**#0086** -- the Rust parser's mock substitutions had no `perform()`, so
`context.perform_substitution(EnvironmentVariable(...))` raised
`AttributeError` and no Autoware 2.1.0 launch loaded under the default
parser. Every mock substitution now performs with stock semantics, its value
from the parser's own substitution engine. See `archived/0086-*`.

**#0083** -- the contract's QoS enum fields took any string and the match
passed a value it did not know, so a typo (`transient-local`) or a launch
reference (`$(var operation_mode_durability)`) was never checked. rlm
v0.3.26 refuses a value outside the ROS 2 set at parse, evaluates
`$(var <arg>)` per scope (an arg's `choices:` checked at parse), and both
matches refuse an unknown value; an args failure is now
`error[manifest-args]`, not a `warn!`. See `archived/0083-*`.

**#0081** -- `RegisterEventHandler(OnProcessExit(target_action=X,
on_exit=[EmitEvent(event=Shutdown())]))` was ignored by both parsers, so the
launch kept running after X exited where `ros2 launch` ends. Such a handler
now makes X required, as `X(on_exit=Shutdown())` does, whichever of the two
is executed first. GitHub #19. See `archived/0081-*`.

**#0080** -- `graph-deviation-runtime` judged every node's topics against the
contracts, so a system with partial contract coverage drew a warning for each
topic of each uncontracted node (481 on Autoware with 4 of 83 scopes
contracted). It now judges only nodes a contract describes, by the endpoint's
owner, counting every node of a contracted launch file: 39 remain, all from
those files. See `archived/0080-*`.

**#0079** -- `consistency-runtime` reported every topic the model derives
from remaps as a type mismatch: those topics carry no type, and the rule
hashed the empty string as the declared one (100 errors on Autoware in
three minutes). An empty type is now undeclared. See `archived/0079-*`.

**#0078** -- the Rust parser could not load `nav2_bringup`'s launch files on
Jazzy: the mock `LaunchDescription` required an `actions` list and had no
`add_action`, and a `PythonExpression` joined its parts when built, so one
made before its argument was declared read `not $(var ...)`. Both now match
stock `launch`. See `archived/0078-*`.

**#0077** -- the Python dumper dropped `<set_env>` (`SetEnvironmentVariable`):
a node got only its own `<env>`, so under `--parser python` a `<set_env>`
around an include (an SROS2 enclave, for one) never reached its processes.
Each process now starts from the `<set_env>`s in scope, its own `<env>` over
them, as in launch and the Rust parser. See `archived/0077-*`.

**#0073** -- the Rust parser could not load a launch file that defines its
own `launch.Substitution` (`nav2_common`'s `RewrittenYaml`, so every
`nav2_bringup` launch file). The mock `launch` now has the base classes and
the two `launch.utilities` helpers such a class calls, and a failing
`perform` is an error instead of a repr. See `archived/0073-*`.

**#0076** -- `test_health_compares_running_parameters_with_the_launch`
inherited the caller's `RMW_IMPLEMENTATION` (Cyclone has no participant
limit, so `limit` read `null`, not Fast DDS's 120), and the interception
suite's `http` helper panicked on a web UI not yet listening instead of
letting its polling loop retry -- the suite's "connection refused" flake.
Test-only; see `archived/0076-*`.

**#0075** -- a respawn (or a web UI restart) truncated the member's `out`
and `err`, so the dead process's log -- the one saying why it died -- was
lost. The previous process's `out`/`err`/`pid`/`status` are now kept as
`out.N`/`err.N`/... in start order; the plain names stay the live
process's. See `archived/0075-*`.

**#0074** -- the Python dumper merged every node's section of a substituted
parameter file (`ParameterFile(allow_substs=True)`, nav2_bringup) into each
node, and dropped files holding lists (`!!python/tuple`); Nav2's costmaps and
lifecycle managers aborted. See `archived/0074-*`.

**#0072** -- Jazzy's `launch_ros` names (`PushROSNamespace`,
`PopROSNamespace`, `ParameterFile` from `launch_ros.descriptions`) were
missing from the mocks, so `nav2_bringup` on Jazzy stopped the Rust parser.
See `archived/0072-*`.

**#0071** -- a `shell=True` process (`ExecuteProcess(shell=True)`,
`<executable shell="true">`) ran with its parts as argv; `ros_gz_sim`'s Gazebo
got its `gz_args` as one argument and exited. Both parsers now record
`/bin/sh -c "<joined command>"`, as launch runs it. See `archived/0071-*`.

**#0070** -- the Python frontend dropped `respawn` / `respawn_delay` on
`Node`, `ExecuteProcess` and `ComposableNodeContainer`: the mocks swallowed
them and `bridge.rs` wrote `respawn: None`, so a `.launch.py` process declared
to respawn stayed dead. The mocks now resolve both when the action executes
and the captures carry them (C ABI 10). See `archived/0070-*`.

**#0069** -- `<executable respawn="true">` (XML and YAML) was accepted by the
attribute allowlist and dropped, so the process stayed dead after it exited.
`ExecutableAction` now carries `respawn` / `respawn_delay`. Found by the
Health page's crash-loop test. See `archived/0069-*`.

**#0068** -- a list parameter whose string elements held `: ` or `, ` reached
the node re-shaped, a #0067 regression: an element was quoted only by the
scalar rule, so `[a: b]` read back as a mapping and Autoware's
`component_state_monitor` refused its `launch.map`. `ros-launch-manifest`
v0.1.52 quotes any element that does not read back inside `[...]`. See
`0068-*`.

**#0067** -- a string parameter whose text looked like a list (`type="str"`,
`value="[a, b]"`) was spawned as a list: the model carried a list as a `Str`
of its flow text. SystemModel schema 2 (`ros-launch-manifest` v0.1.51) makes
a list a `StrList` and a `Str` always a string, and upgrades a schema-1 model
on read. See `0067-*`.

**#0066** -- `--parser python` RAN every plain `ExecuteProcess` at parse time
and recorded none of them: the action visitor had no branch for it. It is
now recorded the way the Rust parser records it, and the dump starts nothing.
Found by tightening the vacuous `on_exit_shutdown.rs`. See `0066-*`.

**#0065** -- the `on_exit=Shutdown()` set was matched by bare name plus a
`-N`-stripping fallback, so a same-stem unnamed process could end the launch
early. Each member's own record now decides, and no name is matched. See
`0065-*`.

**#0064** -- `on_exit` was honoured only for `Node`/`ExecuteProcess` in a
`.launch.py`. XML, YAML, `LifecycleNode` and containers now carry it too, and
any value other than `shutdown` is refused with stock launch's message. See
`0064-*`.

**#0063** -- `play_launch up <model.yaml>` ignored `on_exit=Shutdown()`: the
flag lived only in the launch-time dump. The model carries it now
(`ros-launch-manifest` v0.1.50, `NodeInstance.on_exit`). See `0063-*`.

**#0062** -- `--sched-apply strict` refused every launch whose composables
carry a tier once `observable` became the default. With no mode given, strict
now uses `isolated` and says so; an explicit mode is never overridden. See
`0062-*`.

**#0061** -- `play_launch run` never exited on SIGTERM or SIGINT. Its
private copy of the signal loop signalled the process group and the task
channel but never `member_handle.shutdown()`, so the node's actor sat in
`Stopped` and the runner never completed -- #0033's omission in the one
caller not using `initiate_shutdown`. Every `run` test missed it because
`ManagedProcess` escalates to SIGKILL after two seconds, which also leaked
the node. See `0061-*`.

**#0060** -- phase 78's acceptance list still claimed no `min_rate_hz` read
remained in any scheduling path, and named a `git grep` nothing ever ran.
Issue #0056 had restored one read deliberately (the widened copy
`rate_priority_contradictions` needs). The claim is stamped superseded naming
that read, and `just check-sched-rates` now fails when a SECOND one appears --
allowlisted by function, with its reason, and failing in both directions. See
`0060-*`.

**#0059** -- `load_manifests` drops every per-manifest `dangling-entity`
diagnostic because the cross-scope index is authoritative for them, and that
index's loop covered topics and services only. rlm raises an Error for an
action with a client and no server; play_launch deleted it and re-emitted
nothing, so an unserved action reported `1 clean, 0 with errors`. Third loop
added, mirroring the service one. See `0059-*`.

**#0058** -- the hazard observers (live and `measure`) took a reaction only
from a host PUBLISH of a sink, so the Autoware Safety Island's braking
command, published on an MCU, read as "NOTHING reacted". Phase 83: a sink no
host process publishes is judged by its first host take, labelled
`observed_at: take` so the link hop is not credited to the island. See
`0058-*`.

**#0057** -- `ladder-rung-budget` checked and charged rungs the hazard's own
fault removes, so one ladder for a value fault and a silence fault failed on
the comfortable stop the silence fault can never reach. Phase 83: ladder
selection per hazard by fault class (a `reported` fault removes value
functions, a silence fault both kinds). See `0057-*`.

**#0046** -- a subscriber's `max_age` could not count toward the FDTI of an
`on: omission` hazard, `hazards.<h>.on` took exactly one class, and omitting
`on:` bought slack because the FDTI took the MIN over every mechanism of every
class. Ruled in phase 82 (rlm v0.1.43): `on:` is a set, the FDTI is the max
over the claimed classes of the min over each class's mechanisms, `max_age`
counts toward an omission only under `mechanism: diagnostics | application`,
and `hazard-unguarded` names only what counts for its class plus the
detectors declared in vain. See `0046-*`.

**#0042** -- a subscriber's `max_transport` was legal grammar the checker
honoured and the model could not carry, so the shared `derive` crate read the
topic's value alone and the two derivations took different routes. Carried in
rlm v0.1.42 and lowered here, with a forked fixture where the override decides
WHICH branch is the critical path -- both wrong precedences name the other
branch. The resolver's copy of the precedence survives, for reasons recorded
on the issue. See `0042-*`.

**#0043** -- rlm: an `include:` could not carry a condition in either spelling,
though the spec said carrying per-child conditions was what the entry was for.
Ruled implement-not-retire (the contract mirrors the launch file, and a
`<group>` is what an author writes `if=` on); shipped in rlm v0.1.41 with the
filter recursing into inline includes, which closed a pre-existing gap where a
conditional node inside a group survived with its condition still set. See
`0043-*`.

**#0032** -- `--enforce-rules strict` tripped on the first violation of ANY
severity, so the `graph-deviation-runtime` WARNING every node's `/rosout`
publisher raises ended a run 57 ms in, before the rate ERROR the contract was
written for could be measured. Strict now trips at a threshold, `error` by
default (`--strict-on warning` for the other reading), the exit names the
violation that tripped it, and the three rcl-internal topics are implicitly
external so they are not deviations at all. See `archived/0032-*`.

**#0031** -- `--enforce-rules warn`, the default, enforced nothing unless a
`--config` file set `interception.enabled: true`, and nothing said so; a strict
CI gate passed green on a run that observed nothing. Any mode but `off` now
implies interception and the log says which input decided; an explicit
`enabled: false` (or the new `--interception off`) makes a warn run warn that
no rule can fire and a strict run refuse to start. See `archived/0031-*`.

**#0033** -- under `--enforce-rules strict` the watcher flipped the run-level
watch channel and nothing else; both actors assumed the group SIGTERM had been
sent and sat in `child.wait()` on healthy children, so the nodes kept running
with their output no longer forwarded and the supervisor lived until an outside
signal. One `signal_handler::initiate_shutdown` now serves the signal path, the
startup-failure exit, the `on_exit=Shutdown()` hook and the strict watcher; a
strict violation ends the run non-zero; an actor still waiting 2 s after
shutdown began stops its child itself (SIGTERM, 5 s, SIGKILL). See
`archived/0033-*`.

**#0040** -- `cargo test -p play_launch_parser --features ir` did not compile on
`main`: `dropped_actions` was added to `LaunchTraverser` by the `<timer>` work
and the two struct literals behind `--features ir` were never updated, one of
them having already been given the loop that READS the field. No justfile
recipe and no CI job built the feature, so 43 tests had stopped running while
every default build stayed green. Fixed, with `just test-ir` and a `test-all`
call so it cannot rot again. See `archived/0040-*`.

**#0034** -- `$(dirname)` expanded to `""` for a bare launch filename and to
`"."` for `./f.launch.xml`, where `ros2 launch` gives an absolute directory in
both cases (`IncludeLaunchDescription._get_launch_file_directory()` takes
`os.path.abspath` before `os.path.dirname`), so `$(dirname)/../config/x.yaml`
became `/../config/x.yaml`. The parser now absolutizes the launch file's path
at `set_current_file` and at the traverser entry, with `abspath` rather than
`canonicalize` semantics so a `--symlink-install` share/ file still resolves
inside `install/`. Found on the way: the Python frontend never set a current
file at all, so `$(dirname)` in a root `.launch.py` was a hard error and in an
included one silently meant the including XML file's directory. See
`archived/0034-*`.

**#0024** — `play_launch run` inside a `systemd-run --user --scope` failed at
spawn with a bare `Operation not permitted` and an empty node log. Not the
scope, and not `pre_exec`: it was std's own `setpgid(0, pgid)` in the child,
naming a process group that had just been reaped — `run` wired its web server
to a throwaway shutdown channel, so the server ended a millisecond after
starting, the main loop read that as the end of the run, shutdown reaped the
anchor zombie holding the group, and a node still being spawned lost the race
(`strace`: `setpgid` unfinished, `wait4(anchor)`, `setpgid … = -1 EPERM`).
`launch` hands its web server the real channel and was never affected; the
reporter's loaded machine lost the race every time and an idle one wins it.
Fixed three ways: the anchor is no longer reaped at shutdown (the group outlives
every spawn), `run`'s web server is on the run's shutdown channel (so `run`
also has a web UI and monitoring past its first millisecond), and every
child-side step — `setpgid`, `PR_SET_PDEATHSIG`, the cgroup join, the OOM
bias, the container's control fd — now names itself in the node's `err` file
with an allocation-free `writev`, which the parent reads back into
`Unable to start: … — pre_exec: setpgid(0, N) failed: EPERM (errno 1)`.
See `archived/0024-*`.

**#0030** — required arguments through the Python frontend: the replay of a Python
`IncludeLaunchDescription` handed the parent's whole scope over as the include's own
arguments, and the `DeclareLaunchArgument` stand-in never raised. Declarations now
cross the loader boundary (**ABI 4 → 5**) with an `opaque` flag stamped around
`OpaqueFunction`; includes of `.launch.py` are held to #0029's rule, and an unset
required argument is refused with launch's message. See `0030-*`.

**#0023** — six of 84 composable loads never reached their container on a golf
cart `isolated` run (v0.9.0), and the bundle could not say why: play_launch
wrote no log of its own into `log_dir`, and nothing compared the 16 a container
DECLARED against the 10 it loaded. Now every run verb writes
`play_log/<ts>/play_launch.log` (header with version/argv/config, then
`play_launch=debug` regardless of `RUST_LOG` — measured at ~30 KB a run) plus
`run_info.json` and a copy of `--config`; lines logged before the directory
exists are buffered and land first. At startup-complete the launcher reconciles
declared vs loaded PER CONTAINER and reports a shortfall at `error`, naming the
container and every missing FQN; `all nodes ready` is printed only when there
is none. The drop itself: on `main` our container takes loads over the phase 64
socket, and the seven places on that path where a frame or an outcome could go
missing with only a `debug!` (or nothing — `send_load` returned `Ok(seq)` for a
frame the writer task never got) now warn or fail by name. What happened on the
vehicle is unrecoverable — the request left `client.call()` and never reached
the service, which is inside DDS — and every witness line was terminal-only.
See `archived/0023-*`.

**#0029** — the Rust parser satisfied an include's REQUIRED argument (an `<arg>` with
no default in the included file) from the parent scope, where `ros2 launch` and the
Python parser refuse the include: a file play_launch resolved failed under the stock
tool. Now checked before the included XML or YAML file is traversed, the way launch's
`get_launch_arguments` does it — unconditional declarations only, nested includes
answer for themselves — and refused with launch's own message. Found on the golf-cart
aruco sim. See `0029-*`.

**#0028** — the Rust parser died with `KeyError: 'rear_overhang'` on the golf-cart
stack. Not the vehicle-info file: the `global_params` dictionary was EMPTY in every
`.launch.py`, because since 0897 the Python half runs in a `dlopen`ed object with its
own context, and the `exec_file` request carried `configs` and `namespace_stack` but
never the global parameters — so an XML `<set_parameter>`, or the vehicle-info loader's
`SetParameter`s from a previous call, were invisible to the next file's
`OpaqueFunction`. The in-process backend every parser test uses shares the host context,
which is why no fixture caught it. Request gains `global_parameters`, **ABI 3 → 4**,
pinned on the object side and through the real loader. See `0028-*`.

**#0027** — the Rust parser rejected `$(eval '\'$(var x)\' == \'y\'')`, the
escaped-quote template every Autoware-style `pose_source` dispatch uses, evaluating
`''ndt' == 'aruco''`. Fixed in `e1fdc731` (delimiter decision made escape-aware,
unescape afterwards) before this was written up; written up because two stale binaries
(pip 0.8.2, a resolver built 2026-08-13) reproduced it in September and briefly read as
"still broken". Adds the XML-path fixture test that was missing. See `0027-*`.

**#0026** — a `Node` with no package (an absolute `executable`, which launch_ros
allows) made the dump die with a bare `TypeError: 'NoneType' object is not
iterable` naming neither the node nor the field. The record type and the Rust
spawn path both already modelled an optional package; only the dump visitor did
not. Containers, which genuinely need one, now say so instead. Fixing the crash
exposed a second half: `launch_ros` appends `--ros-args` to every node even with
nothing to put after it, and `/bin/sleep 3600 --ros-args` exits 1 — both command
builders now trim an empty ROS args section, and a package-less node (a raw
executable, per `from_raw_executable`) drops the section entirely, named or not.
See `0026-*`.

**#0025** — `on_exit=Shutdown()` was detected at dump time and deliberately
discarded, so a required node's exit never ended the launch. SSv2's
`scenario_test_runner` exits 0 and expects to take the interpreter with it; one
interpreter was found still spinning 40 hours after its scenario passed, its own
watchdog reporting "main unresponsive" because an idle node blocks in
`spin_once()`. Handlers are now carried through the dump, matched on canonical
member ids, and honoured with the same teardown the signal path uses. See
`0025-*`.

**#0015** — a rebuild drops the helpers' file capabilities, and every message
blamed the user for not running `setcap`. The loss is correct (a capability is
bound to a binary's CONTENTS; carrying it across a change would grant privilege
to unvetted code) and was kept. What was wrong was the reporting: `setcap` now
records path+hash+time, and the runtime distinguishes never-granted, rebuilt,
revoked, and unknown. Docs now lead with `play_launch setcap`, with the Docker
recipe marked a developer shortcut — a test fails if any runtime message
recommends it. See `0015-*`.

**#0017** — the model's node FQN is not the node's ROS name for any `<node>`
the launch file did not name; 17 of 145 on the golf cart stack, joined against
`ros2 node list` and silently missing. Fixed without renaming anything (forcing
`-r __node:=` is bug `af7c524`): the rule now lives once in
`ros::graph_identity`, every model carries a `meta.diagnostics` line naming the
count and examples, and the REAL name is captured authoritatively by the
interceptor into `interception/node_identity.tsv` — read from the `rcl_node_t*`
the publish/subscribe hooks already hold. See `0017-*`.

**#0021** — the Rust parser (the DEFAULT) gave a composable node the
CONTAINER's namespace where ROS 2 gives it the launch context's, doubling a
segment for every composable in a container declaring its own `namespace=`
(8 nodes in the golf cart stack). Not just a mislabel: play_launch sends that
namespace in the LoadNode request, so the nodes RAN at the wrong name — which
is why no graph check caught it, and only stock `ros2 launch` disagreed. Fixed
in `actions/container.rs`, with a fixture whose expectations are read off real
ROS 2. Golf cart parity went 137/145 to **145/145 PASS**. See `0021-*`.

**#0020** — `--parser python` died on any launch with a container
(`missing field `executable``) — not a defect in this tree, but a STALE pip
install shadowing the worktree on `sys.path`. Fixed by asking the module its
`DUMP_FORMAT_VERSION` at import, before it parses anything, and naming the
offending `__file__`: the pre-existing scope-path guard ran on the loaded dump,
which the stale install never produced. Unblocked the first real-corpus parity
run, which found #0021. See `0020-*`.

**#0019** — a composable whose CONSTRUCTOR ran past 30 s was SIGKILLed by the
isolated container mid-construction, and play_launch reported it as loaded
anyway. Both halves mattered: first-run TensorRT engine builds live in that
constructor (measured: Autoware's traffic light classifier ~33 s cold, ~45 s
even cached), and the `.engine` is written last, so the kill discarded the work
and recurred every launch. Meanwhile a LoadNode response means only "spawn
requested" under `isolated`, so `Startup complete: all nodes ready` was printed
over a dead node — which is what `84/84 loaded` meant on the golf cart, and the
explanation for #0017's unresolved `motion_velocity_planner`. Timeout made
raisable in the container submodule (`PLAY_LAUNCH_COMPONENT_READY_TIMEOUT_MS`,
default still 30 s); promotion to `Loaded` now requires ListNodes confirmation.
See `0019-*`.

**#0018** — the two parsers gave un-named nodes different model keys, and the
reference one was the unstable one: Python keys them by `launch`'s global
console process label (`talker-1`), so inserting any node earlier renumbers
every un-named node after it (measured: 2 of 5 identities survived), while
Rust's per-collision ordinal survived 5 of 5. Python keeps its scheme — it is
ported from ROS launch and reflects the original behaviour — and Rust keeps its
stable numbering but switches `#N` to `-N`, numbering un-named nodes from `-1`
so the suffix marks a key as executable-derived rather than authored. `-` is as
collision-proof as `#` was, since `validate_node_name` rejects both. Stability
is enforced by three tests: same-input determinism, unrelated-insertion
invariance, and an explicit assertion of the one case that DOES shift.
See `0018-*`.

**#0016** — `Startup complete: all nodes ready (nodes 12/44, containers 0/16,
composable 0/84)` two tenths of a second into a three-minute startup, followed
by no progress at all. The completion test asked "is nothing in flight?"
(`composable_pending == 0`) when it meant "is everything done?", and those
differ exactly at t=0 — a composable whose container has not started is
`Blocked`, counting as neither pending nor loaded nor failed. It survived on a
race (every container used to spawn within 100 ms) that phase-61's spawn gate
made it lose every time; any slow container reproduces it. Fixed by
`HealthSummary::startup_complete()`. See `0016-*`.

**#0014** — `test_isolated_external_subscriber` hard-coded `ROS_DOMAIN_ID=199`
while every other test gets a unique domain per invocation, so a stale
`ros2-daemon` failed it — and both diagnostic `ros2` calls piped stderr to
`/dev/null`, so the assertion confidently blamed DDS cross-process isolation
for something that was not it. Fixed with the shared domain allocator,
`--no-daemon`, captured stderr, and an assertion that reports observations
instead of naming a cause. Proven by planting daemons on the failing domains:
3/3 PASS where the old test was 3/3 FAIL. See `0014-*`.

**#0013** — orphaned `ros-launch-resolve` CLI helpers. Deleted: the crate is
`[[bin]]`-only with no `[lib]` and nothing can link it, and the verbs they
served stay in play_launch, which has live copies. Measurement found FOUR
dead `Args` structs, not the two annotated. 1934 → 1033 lines, no
`allow(dead_code)` left anywhere. See `0013-*`.

**#0007** — parameter source ORDERING was lost, so an inline `<param>` beat a
later `<param from=>`. Marked resolved by phase-54 in 2026-07, but the
ordering was discarded THREE times after the parser built it (model_builder,
`from_node_record`'s own return struct, and the YAML frontend never built it)
— the shipped behaviour was still the bug. Verified by reading the spawned
command line, fixed end to end 2026-08-02, regression-tested on both
frontends. Composable nodes remain unfixed and are called out at the site.
See `0007-*`.

**#0012** — the allowlists encoded Humble's surface exactly (so valid Jazzy
files hard-errored) and the differential oracle hard-coded `/opt/ros/humble`,
treating its absence as a skip — disabling drift detection on the machines
where drift was guaranteed. Fixed by making the tables the UNION across
supported distros, sourcing whatever ROS 2 is present, and making sanctioned
divergences DIRECTIONAL (more permissive than the oracle is allowed; less
permissive never is). See `0012-*`.

**#0010** — YAML validated only the top-level action mapping, so nested
`param`/`remap`/`env`/`composable_node` keys went unchecked and
`composable_node` had no YAML enforcement path at all. Fixed with
`validate_yaml_child_seq()` at all seven nesting sites; a non-mapping action
body now errors instead of silently no-op'ing. See `0010-*`.

**#0011** — `declare_argument`, `unset_env`, `pop-ros-namespace` fell through
`spec_for`'s None-means-skip and accepted any attribute. Fixed with measured
specs; the measurement also revealed two of them are not ROS 2 elements at
all. See `0011-*`.

**#0009** — PID-named scratch fixtures collided under `cargo test`. Fixed with
`tempfile`; proven by a before/after where the failure COUNT varied between
runs. See `0009-*`.

**#0008** — six integration tests used stale member names after phase-50's
canonical `<kind>:/<name>` ids, and 27 more silently skipped on unbuilt
fixtures (concealing 4 real failures). Originally misfiled as a real
unload-path 500; the unload path was never broken. Fixed by name-aware
helpers, `bare_member_name()` in `is_healthy`, repointing tests + docs at the
relocated `ros-launch-resolve` CLI, and making `just test-all` build the
fixtures and report remaining skips. See `0008-*`.

**#0006** — web UI organization. Fixed by phases 50+53 (nested ns tree,
facets, health strip, banner, backend dedup); membership SSE + CSS
bundling deferred by design. See `0006-*`. (GH #6)

**#0004** — hardcoded timeouts / flat CLI. Fixed by phase-52 LoadTimings
config+CLI knobs and grouped CommonOptions. See `0004-*`. (GH #4)

**#0005** — failure swallowing. Fixed by phase-52 --on-startup-failure,
typed LoadError, bounded event bridge (+51's emit). See `0005-*`. (GH #5)

**#0002** — composable state triple-write + duplicated BlockReason.
Fixed by phase-51 state reducer + model/ unification. See `0002-*`. (GH #2)

**#0003** — ContainerActor god struct. Fixed by phase-51 split
(actor/supervisor/ros_client/timing). See `0003-*`. (GH #3)

**#0001** — node page misses nodes (bare-name key collisions; orphaned
composables dropped). Fixed by phase-50 canonical member ids
(`kind:/ns/name[#N]`) end-to-end + model-key ordinal dedup. See `0001-*`.
(GH #1)
