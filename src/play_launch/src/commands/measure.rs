//! `play_launch measure` — turn a recorded run into declared costs (phase 58 W2).
//!
//! Reads `play_log/<ts>/interception/events.jsonl` plus the SystemModel that
//! run came from, and prints a platform-file fragment on stdout. It never
//! writes anything back: what a node is allowed to consume is the integrator's
//! decision, and a tool that edited the platform file would be making it.
//!
//! What comes out is what THIS machine did on THIS run. It is not a WCET, and
//! the header says so — the difference matters, because `budget_us` is used
//! downstream as an upper bound.

use eyre::{Context, bail};
use std::{
    collections::{BTreeMap, BTreeSet, HashMap},
    path::{Path, PathBuf},
};

use crate::interception::measure::{
    self, HazardObservation, HazardSpec, NotMeasured, Outcome, PathResult, PathSpec, Run,
};
use ros_launch_manifest_model::SystemModel;

/// Arguments for `play_launch measure`.
#[derive(clap::Args)]
pub struct MeasureArgs {
    /// Run directory (`play_log/<timestamp>`), or the `interception/` dir
    /// inside one, or the `events.jsonl` file itself.
    pub run_dir: PathBuf,

    /// SystemModel the run was launched from — supplies the declared paths
    /// the measurements are attributed to.
    #[arg(long, value_name = "PATH")]
    pub model: PathBuf,
}

pub fn handle_measure(args: &MeasureArgs) -> eyre::Result<()> {
    // Phase 95: the service calls the run made, from `calls.json`, which is
    // written whenever interception ran (no `--record-events` needed).
    let calls = find_calls(&args.run_dir);
    let events_path = match resolve_events_path(&args.run_dir) {
        Ok(p) => p,
        Err(e) => {
            let Some((calls_path, snap)) = calls else {
                return Err(e);
            };
            let model = read_model(&args.model)?;
            print!(
                "# play_launch measure\n#   run:   {}\n#   model: {}\n#   no events.jsonl: \
                 only the service calls are measured\n",
                calls_path.display(),
                args.model.display()
            );
            print!("{}", render_calls(&snap, &model));
            // Discovery needs no events either (#264).
            print!("{}", render_discovery(&args.run_dir, &model));
            return Ok(());
        }
    };
    let body = std::fs::read_to_string(&events_path)
        .wrap_err_with(|| format!("reading {}", events_path.display()))?;
    let run = measure::parse_run(&body);

    let model = read_model(&args.model)?;

    // Phase 97 P3: each declared link's bound, proposed from this run.
    let links = render_links(&body, &model, &events_path);
    print!("{links}");
    // rlm v0.3.37 (register K12): each timer path's tolerance on this target,
    // under the same `measured:` key when the links opened it.
    let timers = render_timers(&run, &model, &events_path);
    let mut opened = links.contains("\nmeasured:\n");
    print!("{}", under_measured(&timers, "timers", &mut opened));
    // Register K33: the data age each subscriber with a `max_latency` saw, for
    // the platform file's `measured.ages`.
    let ages = render_ages(&run, &model, &events_path);
    print!("{}", under_measured(&ages, "ages", &mut opened));
    // ros-contract v0.3.70 (#264): each subscriber's time to match, an
    // upper bound from the run's `discovery.json`.
    print!(
        "{}",
        under_measured(
            &render_discovery(&args.run_dir, &model),
            "discovery",
            &mut opened
        )
    );
    // play_launch #185: how late an input that arrives once per cycle of a
    // source timer was taken. A comment, never a key: it is the source
    // timer's `jitter` plus the route's response spread, both keys already.
    print!("{}", render_arrivals(&run, &model));

    let specs = path_specs(&model);
    if specs.is_empty()
        && let Some((_, snap)) = &calls
    {
        print!("{}", header(&run, &events_path, &args.model));
        print!("{}", render_calls(snap, &model));
        return Ok(());
    }
    if specs.is_empty() {
        bail!(
            "{} declares no node paths, so there is nothing to attribute measurements to.\n\
             Costs are measured per declared path (`paths:` on a node in the contract); \
             a model resolved without contracts carries none.",
            args.model.display()
        );
    }

    let results = measure::measure(&run, &specs);
    // Registers K19, K33: each path's response, worst and best case, for the
    // platform file's `measured.paths` (the best case is what `jitter-range`
    // reads as the path's `min_latency` on this target).
    let paths = render_measured_paths(&results, &events_path);
    print!("{}", under_measured(&paths, "paths", &mut opened));
    // #344: what waking play_launch's own executor for a timer costs.
    let target = model.meta.target.as_deref().unwrap_or("posix");
    let alarm = render_timer_alarm(&events_path, target);
    print!("{}", under_measured(&alarm, target, &mut opened));
    print!(
        "{}",
        render(&results, &run, &events_path, &args.model, &model)
    );
    if let Some((_, snap)) = &calls {
        print!("{}", render_calls(snap, &model));
    }

    // Phase 71: hazards. Observed fault → reaction, against the declared
    // fault-tolerant time interval. Only printed when the model declares any.
    let hazard_specs = hazard_specs(&model);
    if !hazard_specs.is_empty() {
        let observed = measure::observe_hazards(&run, &hazard_specs);
        print!("{}", render_hazards(&hazard_specs, &observed));
    }
    Ok(())
}

/// Everything `observe_hazards` needs, read off the model: this is the
/// consumer of `contracts.hazards`, `on_violation.within_ms`/`mechanism` (model fields) and
/// `safe_state.settle_ms` on the model side.
fn hazard_specs(model: &SystemModel) -> Vec<HazardSpec> {
    use ros_launch_manifest_model::DetectMechanism;
    let c = &model.contracts;
    c.hazards
        .iter()
        .map(|(key, h)| {
            let guards: Vec<String> = h.monitors.iter().flat_map(|g| g.members.clone()).collect();
            // Phase 75: the reaction may name a MODE, and the sinks are then
            // its fallback sequence's (phase 103 D4: every level, not only
            // the last, as the checker charges them).
            // rlm v0.3.18: only the levels the hazard runs (a level that
            // requires a loss this fault does not cause is not one).
            let sinks: Vec<String> = crate::runtime_enforcement::view::hazard_sinks(c, h);
            // The sink's settle: any node path whose safe_state emits onto a
            // sink topic.
            let settle_ms = c
                .node_paths
                .values()
                .filter_map(|p| {
                    let ss = p.safe_state.as_ref()?;
                    sinks
                        .iter()
                        .any(|t| {
                            model
                                .structure
                                .topics
                                .get(t)
                                .is_some_and(|w| w.publishers.contains(&ss.emits))
                        })
                        .then_some(ss.settle_ms)
                        .flatten()
                })
                .fold(None, |acc: Option<f64>, v| {
                    Some(acc.map_or(v, |a| a.max(v)))
                });
            // Reaction edges on the guards: per-hop promises and how they
            // are observed.
            let mut within = Vec::new();
            let mut via_diagnostics = false;
            for guard in &guards {
                let Some(w) = model.structure.topics.get(guard) else {
                    continue;
                };
                for sub in &w.subscribers {
                    if let Some(ov) = c
                        .sub_endpoints
                        .get(sub)
                        .and_then(|s| s.on_violation.as_ref())
                    {
                        if let Some(ms) = ov.within_ms {
                            within.push((sub.clone(), ms));
                        }
                        via_diagnostics |= ov.mechanism == DetectMechanism::Diagnostics;
                    }
                }
            }
            HazardSpec {
                key: key.clone(),
                guards,
                sinks,
                ftti_ms: h.ftti_ms,
                settle_ms,
                within,
                via_diagnostics,
                levels: crate::runtime_enforcement::view::level_deadlines(model, h),
            }
        })
        .collect()
}

fn render_hazards(specs: &[HazardSpec], observed: &[HazardObservation]) -> String {
    let mut out = String::new();
    out.push_str(
        "\n# Hazards — observed fault → reaction. The fault is the guard's last publish;\n\
         # the reaction is the first publish on the reaction's sink after it. The plant's\n\
         # settle is not observable from messages, so it is added from the contract.\n",
    );
    for spec in specs {
        let obs: Vec<&HazardObservation> = observed.iter().filter(|o| o.key == spec.key).collect();
        if obs.is_empty() {
            out.push_str(&format!(
                "#   {}: no guard went silent during this run — nothing to observe\n",
                spec.key
            ));
            continue;
        }
        for o in obs {
            let Some(react) = o.reaction_ms() else {
                out.push_str(&format!(
                    "#   {}: '{}' went silent at +{:.1}s and NOTHING reacted on {} before the run ended\n",
                    spec.key,
                    o.guard,
                    o.alive_ms / 1000.0,
                    spec.sinks.join(", ")
                ));
                continue;
            };
            let settle = spec.settle_ms.unwrap_or(0.0);
            let total = react + settle;
            let verdict = match spec.ftti_ms {
                Some(ftti) if total <= ftti => {
                    format!("fits ftti {ftti:.2}ms with {:.2}ms of slack", ftti - total)
                }
                Some(ftti) => format!("EXCEEDS ftti {ftti:.2}ms by {:.2}ms", total - ftti),
                None => "no ftti declared".to_string(),
            };
            out.push_str(&format!(
                "#   {}: '{}' went silent after {:.1}s; reaction on the sink {react:.2}ms later",
                spec.key,
                o.guard,
                o.alive_ms / 1000.0
            ));
            if o.observed_at_take {
                out.push_str(
                    " (observed_at: take -- the sink is published off-host, so this is its \
                     first host take and includes the link hop)",
                );
            }
            if let Some(d) = o.detection_ms() {
                out.push_str(&format!(" (reported on /diagnostics at {d:.2}ms)"));
            }
            out.push_str(&format!(
                "\n#     observed {react:.2}ms + settle {settle:.2}ms = {total:.2}ms — {verdict}\n"
            ));
            for (sub, w) in &spec.within {
                out.push_str(&format!("#     {sub} promised to react within {w:.2}ms\n"));
            }
            // rlm v0.3.18 (#6): each level's own deadline, from the fault to
            // the first publish on the level's output, plus its settle.
            for (l, at) in spec.levels.iter().zip(&o.levels_ns) {
                match at {
                    Some(t) => {
                        let seen = t.saturating_sub(o.fault_ns) as f64 / 1e6;
                        let settle = l.settle_ms.unwrap_or(0.0);
                        let total = seen + settle;
                        out.push_str(&format!(
                            "#     level '{}': entered {seen:.2}ms + settle {settle:.2}ms = \
                             {total:.2}ms -- {} its within {:.2}ms\n",
                            l.level,
                            if total <= l.within_ms {
                                "fits"
                            } else {
                                "EXCEEDS"
                            },
                            l.within_ms
                        ));
                    }
                    None => out.push_str(&format!(
                        "#     level '{}': nothing published on {} after the fault (within \
                         {:.2}ms not observed)\n",
                        l.level,
                        l.outputs.join(", "),
                        l.within_ms
                    )),
                }
            }
        }
    }
    out
}

fn read_model(path: &Path) -> eyre::Result<SystemModel> {
    let text =
        std::fs::read_to_string(path).wrap_err_with(|| format!("reading {}", path.display()))?;
    SystemModel::from_yaml_str(&text).wrap_err_with(|| format!("parsing {}", path.display()))
}

/// `calls.json` beside `events.jsonl` (phase 95): under the run directory,
/// its `interception/` subdirectory, or beside a file argument. `None` when
/// absent or unreadable.
fn find_calls(arg: &Path) -> Option<(PathBuf, crate::interception::CallSnapshot)> {
    let mut candidates = vec![arg.join("calls.json"), arg.join("interception/calls.json")];
    if let Some(dir) = arg.parent() {
        candidates.push(dir.join("calls.json"));
    }
    candidates.into_iter().find_map(|c| {
        let text = std::fs::read_to_string(&c).ok()?;
        let snap = serde_json::from_str(&text).ok()?;
        Some((c, snap))
    })
}

/// The contract key of the client `node` -> `service` (`nodes.<node>.cli.
/// <endpoint>`), from the service's wiring in the model; `None` when the
/// model does not list such a client.
fn client_key(model: &SystemModel, node: &str, service: &str) -> Option<String> {
    let wiring = model.structure.services.get(service)?;
    let prefix = format!("{}/", node.trim_end_matches('/'));
    wiring.client.iter().find_map(|r| {
        let ep = r.strip_prefix(&prefix)?;
        (!ep.contains('/')).then(|| format!("nodes.{}.cli.{ep}", node.trim_start_matches('/')))
    })
}

/// Phase 95: the request legs the run timed, as contract `max_transport`
/// comments, maximum first as for `budget_us`; and whether the middleware
/// filled each request's source timestamp (what `stale_after` needs).
fn render_calls(snap: &crate::interception::CallSnapshot, model: &SystemModel) -> String {
    let mut out = String::new();
    if snap.clients.is_empty() && snap.servers.is_empty() {
        return out;
    }
    out.push_str(
        "\n# Measured request legs -- observations of the target this run was on, so they\n\
         # belong in its platform file as `measured.links.<l>.max` for the link the client\n\
         # names (`cli.<e>.link: <l>`; rlm v0.3.37), beside the contract's designed\n\
         # `links.<l>.max_transport`, which a reaction route's success branch is charged. The\n\
         # leg is the client's send to the server's take, on one host's monotonic clock, for\n\
         # every request a server of this run was seen to take. The value is the observed\n\
         # MAXIMUM; p50/p99 are for judgement. Like budget_us, this is what this machine did\n\
         # on this run, not a bound:\n",
    );
    for c in &snap.clients {
        let label = format!("{} -> {}", c.node, c.service);
        let Some(leg) = &c.request_leg else {
            out.push_str(&format!(
                "#   {label}: not measured: {} sent, {} answered, and no server of this run \
                 was seen to take one\n",
                c.sent, c.answered,
            ));
            continue;
        };
        out.push_str(&format!(
            "#   {label}: request leg min {:.3} p50 {:.3} p99 {:.3} max {:.3} ms  n={}\n",
            leg.min_ms, leg.p50_ms, leg.p99_ms, leg.max_ms, leg.n
        ));
        match client_key(model, &c.node, &c.service) {
            Some(key) => out.push_str(&format!(
                "#   {key}.link -> measured.links.<l>.max: {:.3}ms\n",
                leg.max_ms
            )),
            None => out.push_str(
                "#     (the model lists no such client, so there is no contract key to name)\n",
            ),
        }
    }
    let taken: Vec<_> = snap.servers.iter().filter(|s| s.taken > 0).collect();
    if !taken.is_empty() {
        out.push_str(
            "#\n# Requests' source timestamps, as the middleware filled them (`srv.<e>.stale_after`\n\
             # refuses a request by it, so it must be there):\n",
        );
        for s in taken {
            out.push_str(&format!(
                "#   {} ({}): {} taken, source timestamp on {}, absent on {}\n",
                s.service, s.node, s.taken, s.source_timestamp_filled, s.source_timestamp_zero
            ));
        }
    }
    out
}

/// Accept a run directory, its `interception/` subdirectory, or the file.
fn resolve_events_path(arg: &Path) -> eyre::Result<PathBuf> {
    let candidates = [
        arg.to_path_buf(),
        arg.join("events.jsonl"),
        arg.join("interception/events.jsonl"),
    ];
    for c in candidates {
        if c.is_file() {
            return Ok(c);
        }
    }
    bail!(
        "no events.jsonl under {}.\n\
         `measure` reads the per-message record the interception layer writes, \
         which is off unless asked for: pass `--record-events` (or set \
         `interception.events: true` in the `--config` file), or switch it on \
         while the run goes with the web UI's \"Record events\" toggle. It also needs \
         interception itself, which a system with no contract does not run by \
         default: `--interception on`, or `interception.enabled: true` (with \
         `stats: true`, which produces the publish/take events).",
        arg.display()
    )
}

/// The edges the model routes over a declared link: each subscriber endpoint
/// that names one, on the topic `structure.topics` wires it to.
fn link_edges(model: &SystemModel) -> Vec<ros_launch_resolve::ros::link_samples::LinkEdge> {
    let mut out = Vec::new();
    for (topic, wiring) in &model.structure.topics {
        for ep in &wiring.subscribers {
            let Some(sub) = model.contracts.sub_endpoints.get(ep) else {
                continue;
            };
            let Some(link) = &sub.link else { continue };
            let Some((node, _)) = ep.rsplit_once('/') else {
                continue;
            };
            out.push(ros_launch_resolve::ros::link_samples::LinkEdge {
                link: link.clone(),
                topic: topic.clone(),
                sub_node: node.to_string(),
                bound_ms: sub.max_transport_ms.unwrap_or(0.0),
            });
        }
    }
    out
}

/// Phase 97 P3, amended by rlm v0.3.37 (contract-semantics.md section 7
/// decision 4): each declared link's observed transport, as a
/// `measured: { links: ... }` fragment for THIS target's platform file. The
/// observation is raw, with no margin (a margin is a design choice, in the
/// contract's `max_transport`), and the run is named. A link the run did not
/// cross is said to be unmeasured. Empty when the model declares no link.
fn render_links(events: &str, model: &SystemModel, events_path: &Path) -> String {
    use ros_launch_resolve::ros::link_samples::observe;
    if model.contracts.links.is_empty() {
        return String::new();
    }
    let edges = link_edges(model);
    let obs = observe(events, &edges);
    let run = events_path
        .parent()
        .and_then(|p| {
            if p.ends_with("interception") {
                p.parent()
            } else {
                Some(p)
            }
        })
        .unwrap_or(events_path)
        .display()
        .to_string();
    let mut out = String::from(
        "\n# links: what this run observed, publish -> take, for the platform file of the \
         target it ran on.\n# Only processes this run intercepted are seen, on one clock; a \
         subscriber on another host takes nothing here, and its link is reported \
         unmeasured.\nmeasured:\n  links:\n",
    );
    for (name, l) in &model.contracts.links {
        let o = obs.get(name);
        match o.and_then(|o| o.max_ms().map(|m| (m, o.samples_ms.len()))) {
            Some((max, n)) => out.push_str(&format!(
                "    {name}: {{ max: {max:.2}ms, n: {n}, run: \"{run}\" }}   # designed bound \
                 {:.2}ms{}\n",
                l.max_transport_ms,
                if max > l.max_transport_ms {
                    "; this run is OVER it (`check` reports link-measured-exceeds on this target)"
                } else {
                    ""
                }
            )),
            None => out.push_str(&format!(
                "    # {name}: unmeasured -- no message across it in this run (designed \
                 {:.2}ms). {}\n",
                l.max_transport_ms,
                if l.synced {
                    "Its clocks are synced: measure it at the receiver (the stamp's age)."
                } else {
                    "Its clocks are not synced: across hosts only the inter-arrival gap can be \
                     timed, and the transport cannot be measured from this record."
                }
            )),
        }
    }
    out
}

/// Each timer path's release jitter on this target, as
/// `measured.timers.<node>/<path>.jitter` for the platform file (rlm v0.3.37,
/// registers K9 and K12; play_launch #185): the take jitter J, how late a
/// callback started after its nominal instant.
///
/// The largest gap between two of the path's publishes, minus the period, is
/// printed under it as a comment and never written as the key: it holds the
/// spread of the callback's own work, which a `min_rate` bound adds itself,
/// from `measured.paths` (rlm v0.3.68, register K53). Nor may it stand in for
/// a J the run did not record, since it may be below J. Empty when no timer
/// path has either figure.
fn render_timers(recorded: &Run, model: &SystemModel, events_path: &Path) -> String {
    use crate::interception::measure::Dir;
    use ros_launch_manifest_sched::EffectiveTrigger;
    // (node FQN, topic FQN) -> publish times, ns.
    let mut pubs: HashMap<(&str, &str), Vec<u64>> = HashMap::new();
    for e in recorded.events.iter().filter(|e| e.d == Dir::Publish) {
        if let Some(topic) = recorded.topics.get(&e.h) {
            pubs.entry((&e.n, topic)).or_default().push(e.t);
        }
    }
    let specs = path_specs(model);
    let run = events_path
        .parent()
        .and_then(|p| {
            if p.ends_with("interception") {
                p.parent()
            } else {
                Some(p)
            }
        })
        .unwrap_or(events_path)
        .display()
        .to_string();
    let mut rows: Vec<String> = Vec::new();
    let mut unrecorded: Vec<String> = Vec::new();
    for (key, path) in &model.contracts.node_paths {
        let Some(EffectiveTrigger::Timer { rate_hz }) = path.trigger else {
            continue;
        };
        if rate_hz <= 0.0 {
            continue;
        }
        let Some((node, _)) = key.rsplit_once('/') else {
            continue;
        };
        let period_ns = 1e9 / rate_hz;
        let mut worst: Option<(f64, usize)> = None;
        for ep in &path.output {
            let Some(topic) = model
                .structure
                .topics
                .iter()
                .find(|(_, w)| w.publishers.contains(ep))
                .map(|(t, _)| t.as_str())
            else {
                continue;
            };
            let Some(times) = pubs.get_mut(&(node, topic)) else {
                continue;
            };
            times.sort_unstable();
            if times.len() < 2 {
                continue;
            }
            let max_gap = times.windows(2).map(|w| w[1] - w[0]).max().unwrap_or(0) as f64;
            let jitter_ms = ((max_gap - period_ns) / 1e6).max(0.0);
            let n = times.len();
            worst = Some(match worst {
                Some((j, m)) if j >= jitter_ms => (j, m),
                _ => (jitter_ms, n),
            });
        }
        let late = specs.iter().find(|s| s.key == *key).and_then(|s| {
            // A timer path's inputs are read, not what starts it.
            let spec = PathSpec {
                inputs: Vec::new(),
                ..s.clone()
            };
            measure::take_jitter(recorded, &spec)
        });
        match (late, worst) {
            (Some(l), gap) => {
                rows.push(format!(
                    "    {key}: {{ jitter: {:.2}ms, n: {}, run: \"{run}\" }}\n    \
                     #   p99 {:.2}ms; the latest start was {:.1}s after the first\n",
                    f64::from(l.max_us) / 1e3,
                    l.n,
                    f64::from(l.p99_us) / 1e3,
                    l.at_s
                ));
                if let Some((gap_ms, _)) = gap {
                    rows.push(format!(
                        "    #   publish gap: {gap_ms:.2}ms over the period\n"
                    ));
                }
            }
            (None, Some((gap_ms, n))) => unrecorded.push(format!(
                "#   {key}: publish gap {gap_ms:.2}ms over the period, n={n}; take jitter J \
                 was not recorded\n"
            )),
            (None, None) => {}
        }
    }
    let mut out = String::new();
    if !unrecorded.is_empty() {
        out = format!(
            "\n# timers without a `jitter`: the run did not record how late these timers' \
             callbacks started, and\n# the publish gap alone may be below that. Run again with \
             this version, recording events from the\n# start (`--record-events`), to measure \
             it:\n{}",
            unrecorded.concat()
        );
    }
    if rows.is_empty() {
        return out;
    }
    out + &format!(
        "\n# timers: each timer path's release jitter J on the target this run was on: how late a \
         callback started\n# after its nominal instant, without its own run time. A polled \
         input's outage bound is period + J. The\n# publish gap (the longest between two \
         publishes, less the period) also holds the spread of the\n# callback's work, which a \
         min_rate bound takes from `paths:`, so merge both under the platform\n# file's \
         `measured:`.\nmeasured:\n  timers:\n{}",
        rows.concat()
    )
}

/// The period of the source timer an endpoint's topic arrives once per
/// cycle of, ns (play_launch #185): the topic has one publishing path, and
/// that path is a timer's, or is released by exactly one input whose topic
/// arrives once per cycle in turn. `None` where any step has several
/// publishers or inputs, or no timer is reached.
fn cycle_period_ns(model: &SystemModel, topic: &str) -> Option<f64> {
    use ros_launch_manifest_sched::EffectiveTrigger;
    let topic_of = |ep: &str| {
        model
            .structure
            .topics
            .iter()
            .find(|(_, w)| w.publishers.iter().chain(&w.subscribers).any(|e| e == ep))
            .map(|(t, _)| t.as_str())
    };
    let mut topic = topic;
    // A walk of more steps than there are paths has gone round a loop.
    for _ in 0..=model.contracts.node_paths.len() {
        let wiring = model.structure.topics.get(topic)?;
        let mut publishing = model
            .contracts
            .node_paths
            .values()
            .filter(|p| p.output.iter().any(|ep| wiring.publishers.contains(ep)));
        let path = publishing.next()?;
        if publishing.next().is_some() {
            return None;
        }
        match &path.trigger {
            Some(EffectiveTrigger::Timer { rate_hz }) if *rate_hz > 0.0 => {
                return Some(1e9 / rate_hz);
            }
            Some(EffectiveTrigger::Input(eps)) if eps.len() == 1 => topic = topic_of(&eps[0])?,
            _ => return None,
        }
    }
    None
}

/// The arrival jitter of each input-triggered path's one input, where that
/// input arrives once per cycle of a source timer ([`cycle_period_ns`],
/// [`measure::arrival_jitter`]): on the source timer's grid, how late each
/// take came, raw. Printed as comments and never as a key: it is the source
/// timer's take jitter plus the upstream route's response spread, which
/// `measured.timers` and `measured.paths` already state, and a third
/// spelling of their sum could disagree with them (ros-contract's ruling on
/// #185). It falsifies them: a lateness above their sum means one is wrong.
fn render_arrivals(recorded: &Run, model: &SystemModel) -> String {
    use crate::interception::measure::{ArrivalUnmeasured, Dir};
    use ros_launch_manifest_sched::EffectiveTrigger;
    let mut rows: Vec<String> = Vec::new();
    for spec in path_specs(model) {
        let Some(path) = model.contracts.node_paths.get(&spec.key) else {
            continue;
        };
        let (Some(EffectiveTrigger::Input(eps)), [topic]) = (&path.trigger, &spec.inputs[..])
        else {
            continue;
        };
        if eps.len() != 1 {
            continue;
        }
        let Some(period_ns) = cycle_period_ns(model, topic) else {
            continue;
        };
        let takes: Vec<u64> = recorded
            .events
            .iter()
            .filter(|e| {
                e.d == Dir::Take
                    && e.n == spec.node
                    && recorded.topics.get(&e.h).is_some_and(|t| t == topic)
            })
            .map(|e| e.t)
            .collect();
        let period_ms = period_ns / 1e6;
        rows.push(match measure::arrival_jitter(&takes, period_ns) {
            Ok(j) => format!(
                "#   {}: {topic} taken up to {:.2}ms late on a {period_ms:.2}ms grid, \
                 p99 {:.2}ms, n={}; the latest {:.1}s after the first\n",
                spec.key,
                f64::from(j.max_us) / 1e3,
                f64::from(j.p99_us) / 1e3,
                j.n,
                j.at_s
            ),
            Err(ArrivalUnmeasured::TooFewTakes) => format!(
                "#   {}: {topic} taken {} time(s), too few to measure\n",
                spec.key,
                takes.len()
            ),
            Err(ArrivalUnmeasured::SeveralPerCycle) => format!(
                "#   {}: {topic} was taken more than once in a {period_ms:.2}ms cycle, so it \
                 does not arrive once per cycle\n",
                spec.key
            ),
        });
    }
    if rows.is_empty() {
        return String::new();
    }
    format!(
        "\n# arrivals: each input-triggered path whose one input arrives once per cycle of a \
         source timer, and\n# how late it took that input after the tick's nominal instant, \
         raw, the way a timer path's\n# `jitter` is measured. Not a key: it is the source timer's \
         `jitter` plus the route's\n# response spread (`measured.paths`, max less min per hop), \
         and a lateness above that sum\n# means one of them is wrong.\n{}",
        rows.concat()
    )
}

/// `block` (a `measured:` fragment opening `measured:\n  <section>:`)
/// printed under one `measured:` key: the first section opens it, the rest
/// continue it, so stdout holds a single mapping a platform file can take.
fn under_measured(block: &str, section: &str, opened: &mut bool) -> String {
    let head = format!("\nmeasured:\n  {section}:");
    if !block.contains(&head) {
        // Nothing measured: empty, or comments only.
        block.to_string()
    } else if *opened {
        block.replacen(&head, &format!("\n  {section}:"), 1)
    } else {
        *opened = true;
        block.to_string()
    }
}

/// The run directory a fragment's `run:` names.
fn run_label(events_path: &Path) -> String {
    events_path
        .parent()
        .and_then(|p| {
            if p.ends_with("interception") {
                p.parent()
            } else {
                Some(p)
            }
        })
        .unwrap_or(events_path)
        .display()
        .to_string()
}

/// `measured.paths.<node>/<path>: { max, min, n, run }` for every path this
/// run measured: the response, take to publish, raw and without a margin
/// (registers K19, K33). `min` is the best case, which replaces a
/// contract's deprecated `min_latency`.
fn render_measured_paths(results: &[PathResult], events_path: &Path) -> String {
    let run = run_label(events_path);
    let rows: Vec<String> = results
        .iter()
        .filter_map(|r| match &r.outcome {
            Outcome::Measured(s) => Some(format!(
                "    {}: {{ max: {}ms, min: {}ms, n: {}, run: \"{run}\" }}\n",
                r.key,
                ms(s.response.max),
                ms(s.response.min),
                s.responses
            )),
            Outcome::NotMeasured(_) => None,
        })
        .collect();
    if rows.is_empty() {
        return String::new();
    }
    format!(
        "\n# paths: each path's response, take to publish, on the target this run was on: \
         `max` is judged against\n# its `max_latency` (`path-measured-exceeds`), `min` is \
         its best case (`jitter-range`). Merge under the\n# platform file's \
         `measured:`.\nmeasured:\n  paths:\n{}",
        rows.concat()
    )
}

/// `measured.ages.<node>/<subscriber>: { max, n, run }` for every subscriber
/// with a `max_latency` (register K33; `max_age` before rlm v0.3.48). A take's age is timed from the first
/// publish of its stamp in this run, on the one monotonic clock every event
/// carries, so it covers stamps carried along a route; a stamp whose first
/// publish the run did not see (an external source) gives no sample, and a
/// subscriber with none is listed rather than written.
fn render_ages(run: &Run, model: &SystemModel, events_path: &Path) -> String {
    use crate::interception::measure::Dir;
    let mut origin: HashMap<(i32, u32), u64> = HashMap::new();
    for e in &run.events {
        if e.d == Dir::Publish && (e.s != 0 || e.ns != 0) {
            origin
                .entry((e.s, e.ns))
                .and_modify(|t| *t = (*t).min(e.t))
                .or_insert(e.t);
        }
    }
    let label = run_label(events_path);
    let mut rows: Vec<String> = Vec::new();
    let mut none: Vec<String> = Vec::new();
    for (sub_ref, c) in &model.contracts.sub_endpoints {
        // rlm v0.3.48: `age-measured-exceeds` judges an age against the
        // subscriber's `max_latency` (`max_age` before).
        if c.max_latency_ms.is_none() {
            continue;
        }
        let Some((node, _)) = sub_ref.rsplit_once('/') else {
            continue;
        };
        let Some(topic) = model
            .structure
            .topics
            .iter()
            .find(|(_, w)| w.subscribers.contains(sub_ref))
            .map(|(t, _)| t.as_str())
        else {
            continue;
        };
        let h = crate::runtime_enforcement::fnv1a(topic.as_bytes());
        let ages: Vec<u64> = run
            .events
            .iter()
            .filter(|e| e.d == Dir::Take && e.h == h && e.n == node)
            .filter_map(|e| origin.get(&(e.s, e.ns)).map(|&o| e.t.saturating_sub(o)))
            .collect();
        match ages.iter().max() {
            Some(&max) => rows.push(format!(
                "    {sub_ref}: {{ max: {}ms, n: {}, run: \"{label}\" }}\n",
                ms(max),
                ages.len()
            )),
            None => none.push(format!(
                "#   {sub_ref}: no take whose stamp this run saw published\n"
            )),
        }
    }
    let mut out = String::new();
    if !rows.is_empty() {
        out.push_str(&format!(
            "\n# ages: each subscriber's data age at the take, timed from its stamp's first \
             publish in this run;\n# judged against its `max_latency` (`age-measured-exceeds`). \
             Merge under the platform file's `measured:`.\nmeasured:\n  ages:\n{}",
            rows.concat()
        ));
    }
    if !none.is_empty() {
        out.push_str("\n# ages not measured:\n");
        out.push_str(&none.concat());
    }
    out
}

/// One row of the run's `interception/discovery.json` (#264).
#[derive(serde::Deserialize)]
struct DiscoveryRow {
    node: Option<String>,
    topic: String,
    bound_ms: Option<f64>,
    #[serde(default)]
    unverified: Option<String>,
}

#[derive(serde::Deserialize)]
struct DiscoveryFile {
    format: u32,
    subscriptions: Vec<DiscoveryRow>,
}

/// `measured.discovery.<node>/<subscriber>: { max, n, run }` (ros-contract
/// v0.3.70, #264): each subscriber's time to match its publishers, from the
/// run's `discovery.json`, the upper bound the run recorded (from when both
/// ends existed to the publish of the first sample taken, or the first take
/// less the publish period). Raw, with no margin, the largest over the
/// subscriber's instances; `discovery-measured-exceeds` judges it against
/// the target's `discovery.allowance`. A subscriber the model does not wire
/// is left out; one the run could not bound is listed, never written.
fn render_discovery(run_arg: &Path, model: &SystemModel) -> String {
    let dir = if run_arg.is_file() {
        run_arg.parent().unwrap_or(run_arg)
    } else {
        run_arg
    };
    let path = [
        dir.join("discovery.json"),
        dir.join("interception/discovery.json"),
    ]
    .into_iter()
    .find(|p| p.is_file());
    let Some(path) = path else {
        return String::new();
    };
    let file = match std::fs::read_to_string(&path)
        .ok()
        .and_then(|t| serde_json::from_str::<DiscoveryFile>(&t).ok())
    {
        Some(f) if f.format == 1 => f,
        _ => return format!("\n# discovery: {} could not be read\n", path.display()),
    };
    let label = run_label(&path);
    let mut bounds: BTreeMap<String, (f64, u64)> = BTreeMap::new();
    let mut none: BTreeMap<String, String> = BTreeMap::new();
    for row in &file.subscriptions {
        let Some(node) = row.node.as_deref() else {
            continue;
        };
        let Some(wiring) = model.structure.topics.get(&row.topic) else {
            continue;
        };
        for sub_ref in wiring
            .subscribers
            .iter()
            .filter(|r| r.rsplit_once('/').is_some_and(|(n, _)| n == node))
        {
            match row.bound_ms {
                Some(ms) => {
                    let e = bounds.entry(sub_ref.clone()).or_insert((0.0, 0));
                    e.0 = e.0.max(ms);
                    e.1 += 1;
                }
                None => {
                    none.entry(sub_ref.clone()).or_insert_with(|| {
                        row.unverified
                            .clone()
                            .unwrap_or_else(|| "no bound".to_string())
                    });
                }
            }
        }
    }
    let mut out = String::new();
    if !bounds.is_empty() {
        let rows: String = bounds
            .iter()
            .map(|(r, (max, n))| {
                format!("    {r}: {{ max: {max:.3}ms, n: {n}, run: \"{label}\" }}\n")
            })
            .collect();
        out.push_str(&format!(
            "\n# discovery: each subscriber's time to match its publishers, an UPPER bound \
             (from when both ends existed\n# to the publish of the first sample it took), raw; \
             judged against `discovery.allowance` (`discovery-measured-exceeds`).\n# Merge \
             under the platform file's `measured:`.\nmeasured:\n  discovery:\n{rows}"
        ));
    }
    let unbounded: Vec<_> = none
        .iter()
        .filter(|(r, _)| !bounds.contains_key(*r))
        .collect();
    if !unbounded.is_empty() {
        out.push_str("\n# discovery not measured:\n");
        for (r, why) in unbounded {
            out.push_str(&format!("#   {r}: {why}\n"));
        }
    }
    out
}

/// Lower the model's node paths into measurable specs: endpoint refs resolved
/// to the topic FQNs the interception layer actually sees.
fn path_specs(model: &SystemModel) -> Vec<PathSpec> {
    // Endpoint ref (`/node/endpoint`) → topic FQN. The contract names
    // endpoints; the wire carries topics; remapping sits between them, and
    // `structure.topics` is where the resolver recorded the outcome.
    let mut endpoint_topic: HashMap<&str, &str> = HashMap::new();
    for (topic, wiring) in &model.structure.topics {
        for ep in wiring.publishers.iter().chain(wiring.subscribers.iter()) {
            endpoint_topic.insert(ep.as_str(), topic.as_str());
        }
    }

    let topics_of = |endpoints: &[String]| -> Vec<String> {
        endpoints
            .iter()
            .filter_map(|e| endpoint_topic.get(e.as_str()).map(|t| t.to_string()))
            .collect()
    };

    model
        .contracts
        .node_paths
        .iter()
        .map(|(key, path)| {
            let (node, name) = split_path_key(key);
            PathSpec {
                key: key.clone(),
                node: node.to_string(),
                name: name.to_string(),
                inputs: topics_of(&path.input),
                outputs: topics_of(&path.output),
            }
        })
        .collect()
}

/// `/safety/detector/detect` → (`/safety/detector`, `detect`).
fn split_path_key(key: &str) -> (&str, &str) {
    match key.rsplit_once('/') {
        Some((node, name)) => (node, name),
        None => ("", key),
    }
}

// ---------------------------------------------------------------------------
// Rendering
// ---------------------------------------------------------------------------

fn ms(ns: u64) -> String {
    format!("{:.2}", ns as f64 / 1_000_000.0)
}

fn woken_rows(events_path: &Path) -> Vec<serde_json::Value> {
    use crate::interception::jobs::{FILE_NAME, NOTHING};
    let mut rows = std::fs::read(events_path.with_file_name(FILE_NAME))
        .ok()
        .and_then(|b| serde_json::from_slice::<Vec<serde_json::Value>>(&b).ok())
        .unwrap_or_default();
    rows.retain(|r| r["callback"] == NOTHING);
    rows
}

/// The wake-ups of each executor that ran no callback, from the run's
/// `callbacks.json` (#280). Their CPU time is in no budget.
fn woken_for_nothing(events_path: &Path) -> String {
    woken_rows(events_path)
        .iter()
        .map(|r| {
            format!(
                "# {}: its executor woke up {} times with no callback to run, for at most {:.0} \
                 us of CPU time.\n#   No budget below holds that.\n",
                r["node"].as_str().unwrap_or("?"),
                r["runs"],
                r["cost_max_us"].as_f64().unwrap_or(0.0).ceil()
            )
        })
        .collect()
}

/// The nodes that play_launch's executor ran in this run, from the order it was
/// given.
fn run_by_rank(events_path: &Path) -> BTreeSet<String> {
    let order = events_path
        .ancestors()
        .nth(2)
        .and_then(|run| {
            std::fs::read_to_string(run.join(crate::execution::callback_order::FILE_NAME)).ok()
        })
        .unwrap_or_default();
    order
        .lines()
        .filter_map(|l| Some(l.split('\t').next()?.to_string()))
        .collect()
}

/// What one timer costs play_launch's executor beside its callback (#344), for
/// `overheads.release`: the most a ring took, which each such executor logs as it
/// ends, and the most a round with nothing to run took. Empty where the run had
/// no such executor.
fn render_timer_alarm(events_path: &Path, target: &str) -> String {
    if run_by_rank(events_path).is_empty() {
        return String::new();
    }
    let logs = events_path
        .ancestors()
        .nth(2)
        .into_iter()
        // A composable with a process of its own logs in `load_node`.
        .flat_map(|run| ["node", "load_node"].map(|d| std::fs::read_dir(run.join(d))))
        .flatten()
        .flatten()
        .flatten()
        .flat_map(|d| [d.path().join("err"), d.path().join("out")]);
    let ring = logs
        .filter_map(|p| std::fs::read(p).ok())
        .filter_map(|text| {
            let text = String::from_utf8_lossy(&text).into_owned();
            let after = text.rsplit_once("the timer alarm rang ")?.1;
            let times = after.split_whitespace().next()?.parse::<u64>().ok()?;
            let us = after.split_once("at most ")?.1.split_whitespace().next()?;
            Some((times, us.parse::<f64>().ok()?))
        })
        .filter(|(times, _)| *times > 0)
        .reduce(|(n, longest), (times, us)| (n + times, longest.max(us)));
    let Some((rings, ring)) = ring else {
        return "\n# overheads.release: no alarm measured: nodes ran on play_launch's own executor, \
                and none logged that\n# its timer alarm rang. It does so when it ends by \
                itself, not when it is killed.\n"
            .into();
    };
    let round = woken_rows(events_path)
        .iter()
        .filter_map(|r| r["cost_max_us"].as_f64())
        .max_by(f64::total_cmp)
        .unwrap_or(0.0);
    format!(
        "\n# overheads.release: what waking play_launch's own executor for a timer takes: at most \
         {ring:.0} us for a ring, and\n# {round:.0} us for a round with nothing to run. That is \
         the longest of any executor in the run, so it can be\n# more than this one needs. Merge \
         under the platform file's `measured:`.\nmeasured:\n  {target}:\n    overheads:\n      \
         release: {{ max: {:.0}us, source: measured, n: {rings}, run: \"{}\" }}\n",
        (ring + round).ceil(),
        run_label(events_path)
    )
}

/// The container whose executor ran `node` in this run; `None` when the node had
/// a process of its own.
fn container_of<'a>(run: &Run, model: &'a SystemModel, node: &str) -> Option<&'a str> {
    // A composable with a process of its own has a ring of its own.
    let own = run.events.iter().any(|e| e.n == node);
    let of = model.structure.nodes.get(node)?;
    of.container.as_deref().filter(|_| !own)
}

/// The executor that ran `node` in this run: how the fragment names it, and
/// what it held (#280). Its work between callbacks grows with that.
fn executor_of(run: &Run, model: &SystemModel, node: &str) -> String {
    let nodes = &model.structure.nodes;
    match container_of(run, model, node) {
        Some(c) => format!(
            "container {c} as it was (nodes: {}, callbacks seen: {})",
            nodes
                .values()
                .filter(|n| n.container.as_deref() == Some(c))
                .count(),
            measure::callbacks_of(run, c)
        ),
        None => format!(
            "its own process as it was (callbacks seen: {})",
            measure::callbacks_of(run, node)
        ),
    }
}

fn render(
    results: &[PathResult],
    run: &Run,
    events_path: &Path,
    model_path: &Path,
    model: &SystemModel,
) -> String {
    let mut out = String::new();
    out.push_str(&header(run, events_path, model_path));
    out.push_str(&woken_for_nothing(events_path));
    let ranked = run_by_rank(events_path);

    // Group by node: `overrides` is node-keyed, costs are per path.
    let mut by_node: BTreeMap<&str, Vec<&PathResult>> = BTreeMap::new();
    for r in results {
        by_node.entry(r.node.as_str()).or_default().push(r);
    }

    let mut measured_any = false;
    let mut body = String::new();
    for (node, paths) in &by_node {
        let Some(budget_us) = measure::node_budget_us(paths) else {
            continue;
        };
        measured_any = true;
        body.push_str(&format!("  {}:\n", node_key(node)));
        for r in paths {
            if let Outcome::Measured(s) = &r.outcome {
                body.push_str(&format!(
                    "    # {}: cost p50 {} p99 {} max {} ms   n={}{}\n",
                    r.name,
                    ms(s.cost.p50),
                    ms(s.cost.p99),
                    ms(s.cost.max),
                    s.samples,
                    // A timer path counts every callback of its timer; say how
                    // many of them published, so a conditional publisher's
                    // quiet ticks are seen to be in the cost.
                    match (s.timer_published, &s.until_publish) {
                        (Some(k), _) =>
                            format!(" timer callbacks, {k} published one of its outputs"),
                        (_, Some(_)) => " callbacks".to_string(),
                        _ => String::new(),
                    },
                ));
                match (s.timer_published, &s.until_publish) {
                    (_, Some(p)) => body.push_str(&format!(
                        "    #   of which up to the publish: p50 {} p99 {} max {} ms; the rest is \
                         what the callback and\n    #   its executor do after it\n",
                        ms(p.p50),
                        ms(p.p99),
                        ms(p.max)
                    )),
                    (None, None) => body.push_str(
                        "    #   only up to the publish: this run recorded no message callbacks, so \
                         what the callback\n    #   does after it is missing. Record a new run\n",
                    ),
                    _ => {}
                }
                body.push_str(&match &s.between {
                    Some(b) => format!(
                        "    #   plus its executor's work before it: p50 {} p99 {} max {} us, in \
                         {}\n",
                        b.p50.div_ceil(1000),
                        b.p99.div_ceil(1000),
                        b.max.div_ceil(1000),
                        executor_of(run, model, node)
                    ),
                    None => {
                        "    #   without its executor's work before it: this run did not record \
                             that. Record a new run\n"
                            .to_string()
                    }
                });
                body.push_str(&format!(
                    "    #   response min {} p50 {} p99 {} max {} ms (cost + preemption + wakeup)\n",
                    ms(s.response.min),
                    ms(s.response.p50),
                    ms(s.response.p99),
                    ms(s.response.max),
                ));
                if s.impossible_rejected > 0 {
                    // Same thread, but more CPU than wall clock — the two
                    // readings did not bracket one invocation. Usually a take
                    // whose message waited before the publish that answered it.
                    body.push_str(&format!(
                        "    #   {} pair(s) ignored: CPU time exceeded elapsed time, so the take \
                         and publish did not bracket a single invocation\n",
                        s.impossible_rejected
                    ));
                }
                if s.cross_thread_rejected > 0 {
                    body.push_str(&format!(
                        "    #   {} pair(s) ignored: take and publish ran on different threads, \
                         so their CPU counters do not subtract\n",
                        s.cross_thread_rejected
                    ));
                }
            }
        }
        let callbacks = measure::by_callback(paths);
        for group in callbacks.iter().filter(|g| g.len() > 1) {
            let names: Vec<&str> = group.iter().map(|(r, _)| r.name.as_str()).collect();
            body.push_str(&format!(
                "    # {} are one callback, so budget counts it once\n",
                names.join(" and ")
            ));
        }
        if callbacks.len() > 1 {
            body.push_str(
                "    # budget is the SUM over this node's callbacks: a reservation needs it, since a\n\
                 \x20   # trace cannot say whether they run in the same period. It is also what a\n\
                 \x20   # callback counts that no path below names, such as a service's.\n",
            );
        }
        // Phase 59: emit the canonical spelling. `measure` writes a fragment
        // an integrator pastes into a platform file, so emitting the
        // deprecated name would keep seeding new files with the form the
        // deprecation lint then flags.
        body.push_str(&format!("    budget: {budget_us}us\n"));
        let each = measure::path_budgets_us(paths);
        if !each.is_empty() {
            body.push_str(
                "    # The longest of the callback that each path runs in.\n    budgets:\n",
            );
            for (path, us) in each {
                body.push_str(&format!("      {path}: {us}us\n"));
            }
        }
        let ring = container_of(run, model, node).unwrap_or(node);
        let on_ring = |n: &String| container_of(run, model, n) == Some(ring);
        if ranked.contains(*node) || ranked.iter().any(on_ring) {
            body.push_str(
                "    # No `sleep_setup`: play_launch's executor ran it, and sleeps until a point in \
                 time.\n",
            );
        } else if let Some(ns) = measure::longest_wait_work(run, ring).filter(|ns| *ns > 0) {
            body.push_str(&format!(
                "    # The most its executor used from the start of a wait to the next callback: \
                 going to\n    # sleep is part of that. Every node of one executor has the same.\n    \
                 sleep_setup: {}us\n",
                ns.div_ceil(1000)
            ));
        }
    }

    if measured_any {
        out.push_str("\noverrides:\n");
        out.push_str(&body);
    }

    let unmeasured: Vec<&PathResult> = results
        .iter()
        .filter(|r| matches!(r.outcome, Outcome::NotMeasured(_)))
        .collect();
    if !unmeasured.is_empty() {
        // Listed rather than omitted: an absent path reads as a path that
        // costs nothing, which is the one reading that must not happen.
        out.push_str("\n# Not measured — these carry real cost, it just wasn't observable:\n");
        for r in &unmeasured {
            let Outcome::NotMeasured(why) = &r.outcome else {
                continue;
            };
            out.push_str(&format!("#   {}: {}\n", r.key, explain(why)));
        }
    }

    if !measured_any {
        out.push_str("\n# Nothing was measurable in this run, so there is no fragment to paste.\n");
    }
    out
}

fn explain(why: &NotMeasured) -> String {
    match why {
        NotMeasured::NoInputTrigger => "timer-triggered, and the run recorded no timer callbacks \
             in its process. Record events from the start of the run (`--record-events`) to cost \
             it from its timer's callbacks."
            .to_string(),
        NotMeasured::NoTimerPublished { jobs } => format!(
            "timer-triggered: {jobs} timer callback(s) were recorded in its process, but none \
             published one of its outputs, so none can be told to be its timer"
        ),
        NotMeasured::Unstamped { messages } => format!(
            "{messages} message(s) carried no header.stamp, so publishes cannot be tied to the \
             takes that caused them"
        ),
        NotMeasured::NotObserved => {
            "declared, but no matching traffic in this run — not exercised".to_string()
        }
        NotMeasured::NoPairs { publishes, takes } => format!(
            "{publishes} publish(es) and {takes} take(s) seen, but none shared a stamp — the \
             declared cause-and-effect did not happen this way"
        ),
    }
}

/// Quote a node key when YAML would otherwise read it as something else.
/// Node FQNs start with `/`, which is plain-scalar-safe, but a name with a
/// colon is not.
fn node_key(node: &str) -> String {
    if node.contains(':') || node.is_empty() {
        format!("\"{node}\"")
    } else {
        node.to_string()
    }
}

fn header(run: &Run, events_path: &Path, model_path: &Path) -> String {
    let span_ns = {
        let times: Vec<u64> = run.events.iter().map(|e| e.t).collect();
        match (times.iter().min(), times.iter().max()) {
            (Some(lo), Some(hi)) => hi - lo,
            _ => 0,
        }
    };
    let mut h = format!(
        "# play_launch measure\n\
         #   run:   {}\n\
         #   model: {}\n\
         #   {} message events over {:.1} s\n",
        events_path.display(),
        model_path.display(),
        run.events.len(),
        span_ns as f64 / 1e9,
    );
    if run.malformed_lines > 0 {
        // One is normal — the file is written streaming, so a run that was
        // killed leaves a half-written final line.
        h.push_str(&format!(
            "#   {} unparseable line(s) skipped (a truncated last line is expected)\n",
            run.malformed_lines
        ));
    }
    h.push_str(
        "#\n\
         # budget is the observed MAXIMUM thread-CPU time of a path's whole callback, up to the\n\
         # executor's next wait, plus the maximum of the executor's work before a callback, from\n\
         # the start of its wait. That work grows with the nodes in the container, so measure\n\
         # again when those change. It includes the interceptor's own, which is the safe side.\n\
         # A SCHED_DEADLINE runtime is CPU time, not elapsed time. p50/p99 are\n\
         # shown for judgement, not for pasting: under CBS an invocation that exceeds its runtime\n\
         # is throttled to the next replenishment, so a p99 budget turns the slowest 1% of\n\
         # invocations into a full-period stall.\n\
         #\n\
         # This is what this machine did on this run, under this load. It is NOT a WCET.\n\
         # Thread-CPU time also misses work a node hands to another thread.\n",
    );
    h
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::interception::measure::{Dist, PathStats};

    /// Register K33: a subscriber's age is timed from its stamp's first
    /// publish in the run, on the monotonic clock: the stamp born at 1.000 s
    /// on `/src` and taken at 1.030 s on `/t` (carried by `/p`) is 30 ms old.
    /// A subscriber whose stamps the run never saw published is listed.
    #[test]
    fn ages_are_timed_from_the_stamps_first_publish() {
        use ros_launch_manifest_model::{SubContract, TopicWiring};
        let mut m = SystemModel::default();
        let h = crate::runtime_enforcement::fnv1a(b"/t");
        m.structure.topics.insert(
            "/t".into(),
            TopicWiring {
                msg_type: "std_msgs/msg/Header".into(),
                publishers: vec!["/p/out".into()],
                subscribers: vec!["/c/in".into(), "/d/in".into()],
                ..Default::default()
            },
        );
        for ep in ["/c/in", "/d/in"] {
            m.contracts.sub_endpoints.insert(
                ep.into(),
                SubContract {
                    max_latency_ms: Some(20.0),
                    ..SubContract::default()
                },
            );
        }
        let body = format!(
            "{{\"r\":\"e\",\"n\":\"/src\",\"d\":\"pub\",\"h\":1,\"s\":5,\"ns\":0,\"t\":1000000000,\"c\":0,\"tid\":1}}\n\
             {{\"r\":\"e\",\"n\":\"/p\",\"d\":\"pub\",\"h\":{h},\"s\":5,\"ns\":0,\"t\":1020000000,\"c\":0,\"tid\":1}}\n\
             {{\"r\":\"e\",\"n\":\"/c\",\"d\":\"take\",\"h\":{h},\"s\":5,\"ns\":0,\"t\":1030000000,\"c\":0,\"tid\":2}}\n\
             {{\"r\":\"e\",\"n\":\"/d\",\"d\":\"take\",\"h\":{h},\"s\":9,\"ns\":0,\"t\":1030000000,\"c\":0,\"tid\":3}}\n"
        );
        let run = measure::parse_run(&body);
        let out = render_ages(&run, &m, Path::new("r/interception/events.jsonl"));
        assert!(out.contains("/c/in: { max: 30"), "{out}");
        assert!(out.contains("#   /d/in: no take"), "{out}");
    }

    /// #264 (ros-contract v0.3.70): `measure` writes each subscriber's
    /// time to match, the largest bound over its instances, as
    /// `measured.discovery`, and a platform file loads it back with the
    /// number intact. A subscriber the run could not bound is listed; one
    /// the model does not wire is left out.
    #[test]
    fn discovery_bounds_become_measured_discovery() {
        use ros_launch_manifest_model::TopicWiring;
        let dir = tempfile::tempdir().unwrap();
        std::fs::create_dir_all(dir.path().join("interception")).unwrap();
        std::fs::write(
            dir.path().join("interception/discovery.json"),
            r#"{"format": 1, "subscriptions": [
  {"member": "c", "node": "/c", "topic": "/t", "bound_ms": 120.5, "how": "first_sample_publish"},
  {"member": "c2", "node": "/c", "topic": "/t", "bound_ms": 80.0, "how": "first_sample_publish"},
  {"member": "d", "node": "/d", "topic": "/t", "bound_ms": null, "unverified": "no sample taken"},
  {"member": "x", "node": "/x", "topic": "/other", "bound_ms": 9.0}
]}"#,
        )
        .unwrap();
        let mut m = SystemModel::default();
        m.structure.topics.insert(
            "/t".into(),
            TopicWiring {
                msg_type: "std_msgs/msg/String".into(),
                publishers: vec!["/p/out".into()],
                subscribers: vec!["/c/in".into(), "/d/in".into()],
                ..Default::default()
            },
        );
        let out = render_discovery(dir.path(), &m);
        assert!(out.contains("/c/in: { max: 120.500ms, n: 2"), "{out}");
        assert!(out.contains("#   /d/in: no sample taken"), "{out}");
        assert!(!out.contains("/x/"), "{out}");
        let fragment: String = out
            .lines()
            .filter(|l| !l.trim_start().starts_with('#'))
            .collect::<Vec<_>>()
            .join("\n");
        let platform = format!("target: posix\npriority_assignment: chain_aware\n{fragment}\n");
        let file = ros_launch_manifest_sched::parse_platform_file_yaml(&platform)
            .unwrap_or_else(|e| panic!("measure's own output must load:\n{e}\n---\n{platform}"));
        let measured = file.measured;
        let obs = &measured.discovery["/c/in"];
        assert!((obs.max.as_millis_f64() - 120.5).abs() < 1e-9, "{obs:?}");
        assert_eq!(obs.n, Some(2));
        // No file: nothing printed.
        assert_eq!(render_discovery(&dir.path().join("nope"), &m), "");
    }

    /// Phase 97 P3: a model with two links, one crossed by an intercepted
    /// subscriber and one not; the run names its own directory.
    #[test]
    fn measure_proposes_each_link_from_the_run_or_says_unmeasured() {
        use ros_launch_manifest_model::{LinkContract, SubContract, TopicWiring};
        let mut m = SystemModel::default();
        m.structure.topics.insert(
            "/t".into(),
            TopicWiring {
                msg_type: "std_msgs/msg/Header".into(),
                publishers: vec!["/p/out".into()],
                subscribers: vec!["/far/in".into(), "/board/in".into()],
                ..Default::default()
            },
        );
        for (ep, link) in [("/far/in", "wire"), ("/board/in", "serial")] {
            m.contracts.sub_endpoints.insert(
                ep.into(),
                SubContract {
                    link: Some(link.into()),
                    max_transport_ms: Some(40.0),
                    ..Default::default()
                },
            );
            m.contracts.links.insert(
                link.into(),
                LinkContract {
                    max_transport_ms: 40.0,
                    ..Default::default()
                },
            );
        }
        let events = r#"{"r":"t","h":7,"n":"/t"}
{"r":"e","n":"/p","d":"pub","h":7,"s":1,"ns":0,"t":1000000000,"c":0,"tid":1}
{"r":"e","n":"/far","d":"take","h":7,"s":1,"ns":0,"t":1046420000,"c":0,"tid":2}
"#;
        let out = render_links(
            events,
            &m,
            Path::new("play_log/2026-11-03/interception/events.jsonl"),
        );
        assert!(out.contains("measured:\n  links:\n"), "{out}");
        assert!(
            out.contains("    wire: { max: 46.42ms, n: 1, run: \"play_log/2026-11-03\" }"),
            "{out}"
        );
        assert!(
            !out.contains("margin"),
            "a margin is design, not observation: {out}"
        );
        assert!(out.contains("this run is OVER it"), "{out}");
        assert!(out.contains("# serial: unmeasured"), "{out}");
        assert!(out.contains("transport cannot be measured"), "{out}");
    }

    /// `render_timers` for a 10 Hz timer path whose callbacks each start at
    /// `.0`, work for `.1` and then publish, `.2` late (`None`: a run from
    /// before #185), all in us.
    fn timers_of(callbacks: &[(u64, u64, Option<u32>)]) -> String {
        use ros_launch_manifest_model::{PathContract, TopicWiring};
        let mut m = SystemModel::default();
        m.structure.topics.insert(
            "/t".into(),
            TopicWiring {
                msg_type: "std_msgs/msg/Header".into(),
                publishers: vec!["/p/out".into()],
                subscribers: vec![],
                ..Default::default()
            },
        );
        m.contracts.node_paths.insert(
            "/p/tick".into(),
            PathContract {
                trigger: Some(ros_launch_manifest_sched::EffectiveTrigger::Timer { rate_hz: 10.0 }),
                output: vec!["/p/out".into()],
                ..Default::default()
            },
        );
        let mut events = String::from("{\"r\":\"t\",\"h\":7,\"n\":\"/t\"}\n");
        for (start, work, late) in callbacks {
            let (end, work) = ((start + work) * 1000, work * 1000);
            let late = late.map_or(String::new(), |l| format!(",\"l\":{l}"));
            events.push_str(&format!(
                "{{\"r\":\"e\",\"n\":\"/p\",\"d\":\"pub\",\"h\":7,\"s\":0,\"ns\":0,\"t\":{end},\"c\":0,\"tid\":1}}\n\
                 {{\"r\":\"j\",\"n\":\"/p\",\"id\":3,\"t\":{end},\"e\":{work},\"c\":0,\"tid\":1{late}}}\n"
            ));
        }
        let path = Path::new("play_log/r/interception/events.jsonl");
        render_timers(&measure::parse_run(&events), &m, path)
    }

    /// play_launch #185: a 10 Hz timer at `/p` publishes `/a`, which `/q`'s
    /// path takes and republishes on `/b` for `/r`'s path. Both inputs
    /// arrive once per 100 ms cycle; `/r` took one sample 12 ms late. A
    /// second publisher on `/b` makes `/b` no longer once per cycle.
    #[test]
    fn an_input_arriving_once_per_cycle_reports_its_arrival_jitter() {
        use ros_launch_manifest_model::{PathContract, TopicWiring};
        use ros_launch_manifest_sched::EffectiveTrigger;
        let mut m = SystemModel::default();
        for (t, p, s) in [("/a", "/p/out", "/q/in"), ("/b", "/q/out", "/r/in")] {
            m.structure.topics.insert(
                t.into(),
                TopicWiring {
                    msg_type: "std_msgs/msg/Header".into(),
                    publishers: vec![p.into()],
                    subscribers: vec![s.into()],
                    ..Default::default()
                },
            );
        }
        let path = |trigger, output: &str| PathContract {
            trigger: Some(trigger),
            output: vec![output.into()],
            ..Default::default()
        };
        m.contracts.node_paths.insert(
            "/p/tick".into(),
            path(EffectiveTrigger::Timer { rate_hz: 10.0 }, "/p/out"),
        );
        for (key, input, out) in [("/q/relay", "/q/in", "/q/out"), ("/r/use", "/r/in", "/r/x")] {
            let mut p = path(EffectiveTrigger::Input(vec![input.into()]), out);
            p.input = vec![input.into()];
            m.contracts.node_paths.insert(key.into(), p);
        }
        let mut events = String::from(
            "{\"r\":\"t\",\"h\":1,\"n\":\"/a\"}\n{\"r\":\"t\",\"h\":2,\"n\":\"/b\"}\n",
        );
        let take = |n: &str, h: u32, ms: u64| {
            format!(
                "{{\"r\":\"e\",\"n\":\"{n}\",\"d\":\"take\",\"h\":{h},\"s\":0,\"ns\":0,\"t\":{},\"c\":0,\"tid\":1}}\n",
                ms * 1_000_000
            )
        };
        for k in 0..4u64 {
            events.push_str(&take("/q", 1, 100 * k + 3));
            let late = if k == 2 { 12 } else { 0 };
            events.push_str(&take("/r", 2, 100 * k + 5 + late));
        }
        let out = render_arrivals(&measure::parse_run(&events), &m);
        assert!(
            out.contains("#   /q/relay: /a taken up to 0.00ms late on a 100.00ms grid"),
            "{out}"
        );
        assert!(
            out.contains("#   /r/use: /b taken up to 12.00ms late on a 100.00ms grid"),
            "{out}"
        );
        assert!(!out.contains("\nmeasured:"), "never a key: {out}");

        m.structure
            .topics
            .get_mut("/b")
            .unwrap()
            .publishers
            .push("/z/out".into());
        m.contracts.node_paths.insert(
            "/z/tick".into(),
            path(EffectiveTrigger::Timer { rate_hz: 10.0 }, "/z/out"),
        );
        let out = render_arrivals(&measure::parse_run(&events), &m);
        assert!(!out.contains("/r/use"), "{out}");
    }

    /// A 10 Hz timer whose publishes are 100, 104 and 98 ms apart: the late one
    /// started 1 ms late and worked 3 ms. The key is the 1 ms, since a rate
    /// bound adds the work's spread itself (play_launch #185, rlm K53).
    #[test]
    fn a_timer_paths_jitter_leaves_the_callbacks_work_out() {
        let out = timers_of(&[
            (0, 0, Some(0)),
            (100_000, 0, Some(0)),
            (201_000, 3_000, Some(1_000)),
            (302_000, 0, Some(0)),
        ]);
        assert!(out.contains("measured:\n  timers:\n"), "{out}");
        for line in [
            "    /p/tick: { jitter: 1.00ms, n: 4, run: \"play_log/r\" }\n",
            "    #   p99 1.00ms; the latest start was 0.2s after the first\n",
            "    #   publish gap: 4.00ms over the period\n",
        ] {
            assert!(out.contains(line), "{line}: {out}");
        }
    }

    /// Ticks all 20 ms late publish evenly, so their gap shows nothing: the
    /// key must read J, or its release-jitter readers are charged too little.
    #[test]
    fn equally_late_ticks_have_no_gap_and_the_key_reads_their_jitter() {
        let out = timers_of(&[
            (20_000, 0, Some(20_000)),
            (120_000, 0, Some(20_000)),
            (220_000, 0, Some(20_000)),
        ]);
        for line in [
            "    /p/tick: { jitter: 20.00ms, n: 3, ",
            "    #   publish gap: 0.00ms over the period\n",
        ] {
            assert!(out.contains(line), "{line}: {out}");
        }
    }

    /// J needs one callback and the gap two publishes: a timer that fired once
    /// has its jitter written, with no gap under it.
    #[test]
    fn a_timer_that_fired_once_has_a_jitter_and_no_gap() {
        let out = timers_of(&[(7_000, 0, Some(7_000))]);
        assert!(
            out.contains("    /p/tick: { jitter: 7.00ms, n: 1, "),
            "{out}"
        );
        assert!(!out.contains("#   publish gap:"), "{out}");
    }

    /// A run that recorded no lateness writes no `jitter`: the publish gap may
    /// be below J, so it is a comment, and the `measured:` key is left to the
    /// next section to open.
    #[test]
    fn a_run_without_lateness_writes_no_timer_jitter() {
        let out = timers_of(&[(0, 0, None), (100_000, 0, None), (204_000, 0, None)]);
        assert!(
            out.contains("#   /p/tick: publish gap 4.00ms over the period, n=3; take jitter J was not recorded"),
            "{out}"
        );
        assert!(
            out.lines().all(|l| l.is_empty() || l.starts_with('#')),
            "{out}"
        );
        let mut opened = false;
        assert_eq!(under_measured(&out, "timers", &mut opened), out);
        assert!(!opened);
    }

    fn measured(node: &str, name: &str, max_ns: u64) -> PathResult {
        PathResult {
            key: format!("{node}/{name}"),
            node: node.into(),
            name: name.into(),
            outcome: Outcome::Measured(PathStats {
                samples: 10,
                responses: 10,
                cost: Dist {
                    min: 0,
                    p50: max_ns / 2,
                    p99: max_ns,
                    max: max_ns,
                },
                response: Dist {
                    min: 0,
                    p50: max_ns,
                    p99: max_ns * 2,
                    max: max_ns * 2,
                },
                cross_thread_rejected: 0,
                impossible_rejected: 0,
                timer_published: None,
                until_publish: None,
                between: None,
                callback: None,
            }),
        }
    }

    fn render_of(results: &[PathResult]) -> String {
        render(
            results,
            &Run::default(),
            Path::new("play_log/x/interception/events.jsonl"),
            Path::new("m.yaml"),
            &SystemModel::default(),
        )
    }

    /// #344: play_launch's executor sleeps until a point in time, so its nodes
    /// get no `sleep_setup`; what its alarm took is printed for
    /// the platform file.
    #[test]
    fn what_play_launchs_executor_ran_gets_an_alarm_and_no_sleep_setup() {
        let run_dir = tempfile::TempDir::new().unwrap();
        let write = |name: &str, text: &str| {
            let path = run_dir.path().join(name);
            std::fs::create_dir_all(path.parent().unwrap()).unwrap();
            std::fs::write(path, text).unwrap();
        };
        write(
            "interception/callbacks.json",
            &serde_json::json!([
                { "node": "/detector", "callback": crate::interception::jobs::NOTHING,
                  "runs": 3, "cost_max_us": 32.4 },
            ])
            .to_string(),
        );
        write(
            "node/detector/err",
            "[INFO] [1.2] [ranked_executor]: the timer alarm rang 654 times, for at most 13.4 us \
             of CPU time\n",
        );
        let run = Run {
            jobs: vec![measure::JobRecord {
                n: "/detector".into(),
                id: 1,
                k: 2,
                t: 10,
                e: 5,
                c: 5,
                tid: 1,
                l: None,
                w: Some(20_000),
            }],
            ..Run::default()
        };
        let text = |run_dir: &Path| {
            render(
                &[measured("/detector", "detect", 9_100_000)],
                &run,
                &run_dir.join("interception/events.jsonl"),
                Path::new("m.yaml"),
                &SystemModel::default(),
            )
        };
        let out = text(run_dir.path());
        assert!(out.contains("\n    sleep_setup: 20us\n"), "{out}");
        let alarm =
            || render_timer_alarm(&run_dir.path().join("interception/events.jsonl"), "posix");
        assert_eq!(alarm(), "", "no executor of play_launch's");
        write("callback_ranks.tsv", "/detector\ttimer\t100000000\t3\n");
        // It loads as a platform file, after another `measured:` section.
        let mut opened = true;
        let platform = format!(
            "target: posix\npriority_assignment: chain_aware\nmeasured:\n  paths: {{}}\n{}",
            under_measured(&alarm(), "posix", &mut opened)
        );
        let file = ros_launch_manifest_sched::parse_platform_file_yaml(&platform)
            .unwrap_or_else(|e| panic!("measure's own output must load:\n{e}\n---\n{platform}"));
        let overheads = file.measured.targets["posix"].overheads.as_ref().unwrap();
        let Some(ros_launch_manifest_types::host_facts::Overhead::Term(t)) = &overheads.release
        else {
            panic!("{overheads:?}")
        };
        assert_eq!(t.max.unwrap().as_nanos(), 46_000);
        let out = text(run_dir.path());
        assert!(!out.contains("sleep_setup: "), "{out}");
        assert!(
            out.contains("No `sleep_setup`: play_launch's executor"),
            "{out}"
        );
        // With a process of its own.
        write("node/detector/err", "");
        write(
            "load_node/detector/err",
            "[INFO] [1.2] [ranked_executor]: the timer alarm rang 7 times, for at most 9.0 us \
             of CPU time\n",
        );
        assert!(
            alarm().contains("max: 42us, source: measured, n: 7,"),
            "{}",
            alarm()
        );
        write("load_node/detector/err", "");
        // Killed: it logged nothing.
        assert!(alarm().contains("no alarm measured"), "{}", alarm());
        assert!(!alarm().contains("measured:\n"), "{}", alarm());
    }

    /// The fragment must parse as a PLATFORM FILE, not merely as YAML.
    ///
    /// This is the assertion whose absence shipped a broken verb.
    /// `fragment_is_pasteable_yaml_under_overrides` below checks the output is
    /// well-formed YAML, which it always was — and `deny_unknown_fields` on
    /// `PosixOverride` rejected it anyway, because the struct spelled the
    /// field `budget_us` while this renders the Phase 59 `budget: <n>us`:
    ///
    /// ```text
    /// overrides.lidar_driver: unknown field `budget`, expected one of
    /// `priority`, `core`, `sched_class`, `cpus`, `nice`, `uclamp_min`,
    /// `uclamp_max`, `budget_us`
    /// ```
    ///
    /// "Pasteable" is a claim about the consumer, so only the consumer can
    /// check it. Every other test here asserts on the string this module
    /// itself produces, which is self-consistent by construction and was
    /// wrong for exactly that reason.
    #[test]
    fn the_fragment_is_accepted_by_the_platform_file_loader() {
        let out = render_of(&[
            measured("/detector", "detect", 9_100_000),
            measured("/brake", "stop", 3_000_000),
        ]);
        let fragment: String = out
            .lines()
            .filter(|l| !l.trim_start().starts_with('#'))
            .collect::<Vec<_>>()
            .join("\n");

        // Exactly what an integrator does: paste it under a platform file's
        // head.
        let platform = format!("target: posix\npriority_assignment: chain_aware\n{fragment}\n");
        let file = ros_launch_manifest_sched::parse_platform_file_yaml(&platform)
            .unwrap_or_else(|e| panic!("measure's own output must load:\n{e}\n---\n{platform}"));

        let budget = |node: &str| {
            let ros_launch_manifest_sched::PlatformOverrideEntry::Posix(ov) =
                file.overrides.get(node).expect("override present")
            else {
                panic!("posix override");
            };
            ov.budget.map(|d| d.as_micros())
        };
        // And the value survives the round trip — a fragment that parses but
        // loses the number would be a subtler version of the same bug.
        assert_eq!(budget("/detector"), Some(9100));
        assert_eq!(budget("/brake"), Some(3000));
    }

    #[test]
    fn fragment_is_pasteable_yaml_under_overrides() {
        let out = render_of(&[measured("/detector", "detect", 9_100_000)]);
        assert!(out.contains("overrides:\n  /detector:\n"), "{out}");
        assert!(out.contains("budget: 9100us"), "{out}");
        // The pasteable part must parse as YAML on its own.
        let yaml_only: String = out
            .lines()
            .filter(|l| !l.trim_start().starts_with('#'))
            .collect::<Vec<_>>()
            .join("\n");
        let v: serde_yaml_ng::Value = serde_yaml_ng::from_str(&yaml_only).unwrap();
        // Canonical spelling: the value is a duration string now, not a bare
        // number, which is the phase-59 point — a reader cannot mistake its
        // unit.
        assert_eq!(
            v["overrides"]["/detector"]["budget"].as_str(),
            Some("9100us")
        );
    }

    /// #291: a node with two callbacks gets a figure for each path too, and the
    /// file reads them back.
    #[test]
    fn a_node_with_two_callbacks_gets_a_figure_for_each_path() {
        let out = render_of(&[
            measured("/detector", "detect", 9_100_000),
            measured("/detector", "report", 400_000),
        ]);
        let text = format!("target: posix\npriority_assignment: manual\n{out}");
        let file = ros_launch_manifest_sched::parse_platform_file_yaml(&text).unwrap();
        let ros_launch_manifest_sched::PlatformOverrideEntry::Posix(ov) =
            &file.overrides["/detector"]
        else {
            panic!("posix override");
        };
        assert_eq!(ov.budget.map(|d| d.as_micros()), Some(9500), "{out}");
        let each: Vec<_> = ov
            .budgets
            .iter()
            .map(|(p, d)| (p.as_str(), d.as_micros()))
            .collect();
        assert_eq!(each, [("detect", 9100), ("report", 400)], "{out}");
        let one = render_of(&[measured("/detector", "detect", 9_100_000)]);
        assert!(!one.contains("budgets:"), "{one}");
    }

    #[test]
    fn header_says_it_is_not_a_wcet() {
        let out = render_of(&[measured("/n", "p", 1_000_000)]);
        assert!(out.contains("NOT a WCET"), "{out}");
        assert!(out.contains("MAXIMUM"), "{out}");
    }

    /// Registers K19, K33: the response's worst and best case go to the
    /// platform file's `measured.paths`, which rlm's `Measured` reads, and
    /// nothing lands in `overrides:`.
    #[test]
    fn the_response_is_offered_to_the_platform_file_as_measured_paths() {
        let out = render_measured_paths(
            &[measured("/detector", "detect", 8_000_000)],
            Path::new("play_log/x/interception/events.jsonl"),
        );
        let v: serde_yaml_ng::Value = serde_yaml_ng::from_str(&out).unwrap();
        let facts: ros_launch_manifest_types::measured::Measured =
            serde_yaml_ng::from_value(v["measured"].clone()).unwrap();
        let p = &facts.paths["/detector/detect"];
        assert!(p.min.is_some(), "{out}");
        assert!(p.max >= p.min.unwrap(), "{out}");
        let all = render_of(&[measured("/detector", "detect", 8_000_000)]);
        assert!(!all.contains("min_latency"), "{all}");
    }

    #[test]
    fn response_is_reported_but_never_pasted() {
        let out = render_of(&[measured("/n", "p", 1_000_000)]);
        let response_line = out
            .lines()
            .find(|l| l.contains("response"))
            .expect("response reported");
        assert!(
            response_line.trim_start().starts_with('#'),
            "response must stay a comment — no field takes it: {response_line}"
        );
    }

    #[test]
    fn unmeasurable_paths_are_listed_with_reasons() {
        let out = render_of(&[
            measured("/n", "p", 1_000_000),
            PathResult {
                key: "/timer_node/tick".into(),
                node: "/timer_node".into(),
                name: "tick".into(),
                outcome: Outcome::NotMeasured(NotMeasured::NoInputTrigger),
            },
            PathResult {
                key: "/quiet/idle".into(),
                node: "/quiet".into(),
                name: "idle".into(),
                outcome: Outcome::NotMeasured(NotMeasured::NotObserved),
            },
        ]);
        assert!(out.contains("/timer_node/tick: timer-triggered"), "{out}");
        assert!(
            out.contains("/quiet/idle: declared, but no matching traffic"),
            "{out}"
        );
        // ...and they must NOT appear as an override with no budget.
        assert!(!out.contains("/timer_node:\n"), "{out}");
    }

    #[test]
    fn multi_path_node_sums_and_says_so() {
        let out = render_of(&[
            measured("/n", "a", 3_000_000),
            measured("/n", "b", 4_500_000),
        ]);
        assert!(out.contains("budget: 7500us"), "{out}");
        assert!(out.contains("SUM over this node's callbacks"), "{out}");
    }

    #[test]
    fn a_run_with_nothing_measurable_says_so_instead_of_printing_empty() {
        let out = render_of(&[PathResult {
            key: "/n/p".into(),
            node: "/n".into(),
            name: "p".into(),
            outcome: Outcome::NotMeasured(NotMeasured::Unstamped { messages: 42 }),
        }]);
        assert!(!out.contains("overrides:"), "{out}");
        assert!(out.contains("Nothing was measurable"), "{out}");
        assert!(
            out.contains("42 message(s) carried no header.stamp"),
            "{out}"
        );
    }

    #[test]
    fn path_key_splits_into_node_and_name() {
        assert_eq!(
            split_path_key("/safety/detector/detect"),
            ("/safety/detector", "detect")
        );
    }

    /// Phase 95: a timed request leg is printed as the client's contract
    /// key with the maximum; a client nothing answered says so; a server
    /// says whether the middleware filled the source timestamp.
    #[test]
    fn request_legs_are_offered_to_the_contract_as_a_link() {
        use crate::interception::{CallSnapshot, ClientRow, ServerRow, calls::Dist};
        let mut model = SystemModel::default();
        model.structure.services.insert(
            "/comfort/operate".into(),
            ros_launch_manifest_model::ServiceWiring {
                srv_type: "std_srvs/srv/Trigger".into(),
                server: vec!["/sys/comfort_op/operate".into()],
                client: vec!["/sys/handler/operate".into()],
                ..Default::default()
            },
        );
        let client = |node: &str, leg: Option<Dist>| ClientRow {
            node: node.into(),
            node_known: true,
            member: "m".into(),
            service: "/comfort/operate".into(),
            sent: 4,
            answered: u64::from(leg.is_some()) * 4,
            open: 0,
            oldest_open_ms: None,
            expired: 0,
            request_leg: leg,
            round_trip: None,
        };
        let snap = CallSnapshot {
            clients: vec![
                client(
                    "/sys/handler",
                    Some(Dist {
                        n: 4,
                        min_ms: 0.2,
                        p50_ms: 0.3,
                        p99_ms: 0.9,
                        max_ms: 1.25,
                    }),
                ),
                client("/sys/other", None),
            ],
            servers: vec![ServerRow {
                node: "/sys/comfort_op".into(),
                member: "m".into(),
                service: "/comfort/operate".into(),
                taken: 4,
                responded: 4,
                source_timestamp_filled: 4,
                source_timestamp_zero: 0,
            }],
        };
        let out = render_calls(&snap, &model);
        assert!(
            out.contains(
                "#   nodes.sys/handler.cli.operate.link -> measured.links.<l>.max: 1.250ms"
            ),
            "{out}"
        );
        assert!(
            out.contains("p50 0.300 p99 0.900 max 1.250 ms  n=4"),
            "{out}"
        );
        assert!(
            out.contains("/sys/other -> /comfort/operate: not measured: 4 sent, 0 answered"),
            "{out}"
        );
        assert!(out.contains("source timestamp on 4, absent on 0"), "{out}");
        // Every line is a comment: stdout stays pasteable under `overrides:`.
        assert!(
            out.lines().all(|l| l.is_empty() || l.starts_with('#')),
            "{out}"
        );
    }

    #[test]
    fn missing_events_file_names_the_config_that_produces_it() {
        let dir = tempfile::tempdir().unwrap();
        let err = resolve_events_path(dir.path()).unwrap_err().to_string();
        assert!(err.contains("interception.enabled: true"), "{err}");
    }

    /// #280: a budget is a fact about the executor it was measured in, so the
    /// fragment names the container and what it held.
    #[test]
    fn the_fragment_names_the_executor_and_what_it_held() {
        let model = SystemModel::from_yaml_str(
            "meta: { version: 1, generator: test }\nstructure:\n  scopes: {}\n  nodes:\n    \
             /box: { scope: a, package: p, executable: e }\n    \
             /a: { scope: a, package: p, executable: e, container: /box }\n    \
             /b: { scope: a, package: p, executable: e, container: /box }\n",
        )
        .unwrap();
        let job = |n: &str, id: u32| {
            format!(r#"{{"r":"j","n":"{n}","id":{id},"t":9,"e":4,"c":2,"tid":1,"w":3}}"#)
        };
        let run = measure::parse_run(&[job("/box", 1), job("/box", 2), job("/box", 2)].join("\n"));
        assert_eq!(
            executor_of(&run, &model, "/a"),
            "container /box as it was (nodes: 2, callbacks seen: 2)"
        );
        // With a process of its own it has events of its own.
        let own = format!(
            "{}\n{}",
            job("/a", 1),
            r#"{"r":"e","n":"/a","d":"pub","h":2,"s":5,"ns":0,"t":2,"c":0,"tid":1}"#
        );
        assert_eq!(
            executor_of(&measure::parse_run(&own), &model, "/a"),
            "its own process as it was (callbacks seen: 1)"
        );
    }
}
