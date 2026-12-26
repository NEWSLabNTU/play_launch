//! Each run-time rule's detection delay `D` (play_launch #32, rlm
//! `dynamic.md` "Breach instants, rule ids and detection delay").
//!
//! The breach instant `t_b` of a violation is rlm's: a consequence of the
//! trace and the contract (`check::conformance::breach`). The detection delay
//! `D = t_known − t_b`, from the breach to the monitor knowing, is this
//! realizer's. It is stated here once per rule id: the trigger class, the
//! code terms (this code's sweep, which change with play_launch, not with the
//! host) and the ids of the host terms, which come from `measured.<target>`
//! (`M.<term>` in rlm's host-fact ids). An FDTI that charges a rule charges
//! its `D`.
//!
//! Every rule id the engine can emit has a row, or is a note (`*-unverified`,
//! `*-unjudged`: said once, never a violation, so nothing is detected). The
//! test `every_emitted_rule_has_a_detection_delay` holds the engine to that,
//! and [`super::RuleEngine`] checks it on each violation it writes in a
//! debug build. `rlm_trace_conformance` replays each case whose breach rlm
//! states at the monitor's own cadence and checks the monitor knows within
//! `D` of it.

use std::time::Duration;

use crate::interception::monitor::{CPU_LIMIT, PERIOD};

/// What decides a violation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Trigger {
    /// The clock: a sweep's `tick` finds the bound has run out (silence, a
    /// missing output, a gap, a timeout).
    Clock,
    /// An arrival: an event read from the rings breaks the bound (a take
    /// too soon, a creation, a DDS status event, a late output).
    Event,
}

/// A code term of `D`: a property of play_launch's monitor, not of the host.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CodeTerm {
    /// `interception::monitor::PERIOD`: an event or a silence waits at most
    /// one period for the sweep that reads it.
    SweepPeriod,
    /// `interception::monitor::CPU_LIMIT`: the most CPU one sweep uses at
    /// real-time priority before the violation it finds is written. A sweep
    /// cut short resumes on the next period (#85), so this bounds a sweep
    /// only when the monitor runs at its planned priority
    /// (`detection_bounded`).
    SweepMax,
}

impl CodeTerm {
    pub fn duration(self) -> Duration {
        match self {
            CodeTerm::SweepPeriod => PERIOD,
            CodeTerm::SweepMax => CPU_LIMIT,
        }
    }

    pub fn id(self) -> &'static str {
        match self {
            CodeTerm::SweepPeriod => "monitor.sweep_period",
            CodeTerm::SweepMax => "monitor.sweep_max",
        }
    }
}

/// The monitor thread's wake-up: it sleeps to the next period at
/// real-time priority, so its release is late by the kernel's release
/// latency.
pub const HOST_RELEASE: &str = "M.kernel_release_latency";
/// A bound decided at the far end of a link (a loss: the far end's publish
/// plus `max_latency`) is `t_b ± ε`, ε the link's clock offset.
pub const HOST_CLOCK_OFFSET: &str = "M.clock_offset";

/// One rule's detection delay.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Delay {
    pub trigger: Trigger,
    /// Summed: [`Delay::code_bound`].
    pub code: &'static [CodeTerm],
    /// Ids of the host terms added to the code bound, from
    /// `measured.<target>`.
    pub host: &'static [&'static str],
}

impl Delay {
    /// The code terms' sum: `D` on a host whose host terms are zero, which
    /// is how a replayed trace runs.
    pub fn code_bound(&self) -> Duration {
        self.code.iter().map(|t| t.duration()).sum()
    }
}

const SWEEP: &[CodeTerm] = &[CodeTerm::SweepPeriod, CodeTerm::SweepMax];
const CLOCK: Delay = Delay {
    trigger: Trigger::Clock,
    code: SWEEP,
    host: &[HOST_RELEASE],
};
const EVENT: Delay = Delay {
    trigger: Trigger::Event,
    code: SWEEP,
    host: &[HOST_RELEASE],
};
/// Decided at the far end's publish plus `max_latency`, read one sweep
/// later (`drop::SampleMonitor::settle`, #33). Over a link whose clocks are
/// not synced and that states no ε there is no `t_b` (rlm: unverified), and
/// a never-taken sample waits `drop::SETTLE_NS` instead.
const FAR_END: Delay = Delay {
    trigger: Trigger::Clock,
    code: SWEEP,
    host: &[HOST_RELEASE, HOST_CLOCK_OFFSET],
};

/// The rows, one per rule id the engine emits as a violation. Sorted, so a
/// missing or doubled row is easy to see.
pub const ROWS: &[(&str, Delay)] = &[
    ("arbiter-bypass", EVENT),
    ("arrival-curve-runtime", EVENT),
    ("availability-runtime", CLOCK),
    ("call-timeout", CLOCK),
    ("chain-outage-runtime", CLOCK),
    ("consistency-runtime", EVENT),
    ("deadline-runtime", EVENT),
    ("depends-on-runtime", CLOCK),
    ("drop-rate-runtime", EVENT),
    ("endpoint-count-runtime", EVENT),
    ("final-element-silent", CLOCK),
    ("graph-deviation-runtime", EVENT),
    ("hazard-detected", CLOCK),
    ("hazard-reaction", EVENT),
    ("hazard-recovered", EVENT),
    ("level-within", CLOCK),
    ("liveliness-runtime", EVENT),
    ("loop-latency-runtime", EVENT),
    ("lossless-runtime", FAR_END),
    ("max-jitter-runtime", EVENT),
    ("max-latency-runtime", CLOCK),
    ("max-rate-runtime", EVENT),
    ("max-response-runtime", CLOCK),
    ("miss-consecutive-runtime", CLOCK),
    ("miss-window-runtime", CLOCK),
    ("mode-availability", CLOCK),
    ("on-timeout-runtime", CLOCK),
    ("outage-runtime", CLOCK),
    ("outages-runtime", CLOCK),
    ("path-latency-runtime", CLOCK),
    ("path-miss-consecutive-runtime", CLOCK),
    ("path-miss-window-runtime", CLOCK),
    ("publish-age-runtime", CLOCK),
    ("qos-match-runtime", EVENT),
    ("rate-hierarchy-runtime", CLOCK),
    ("reaction-within-runtime", CLOCK),
    ("safe-state-violated", CLOCK),
    ("source-latency-external-runtime", EVENT),
    ("source-latency-runtime", EVENT),
    ("sub-rate-runtime", CLOCK),
    ("transport-runtime", CLOCK),
];

/// A rule said once and never a violation: nothing is detected, so it has
/// no `D`.
pub fn is_note(rule_id: &str) -> bool {
    rule_id.ends_with("-unverified") || rule_id.ends_with("-unjudged")
}

/// The detection delay of `rule_id`, if it is a violation the engine knows.
pub fn delay(rule_id: &str) -> Option<&'static Delay> {
    ROWS.iter().find(|(id, _)| *id == rule_id).map(|(_, d)| d)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_rows_are_sorted_and_unique() {
        for w in ROWS.windows(2) {
            assert!(w[0].0 < w[1].0, "{} before {}", w[0].0, w[1].0);
        }
        assert!(ROWS.iter().all(|(id, _)| !is_note(id)));
    }

    /// Every rule id the engine's non-test code writes has a row or is a
    /// note, so a new monitor cannot land without its detection delay; and
    /// every row is a rule some source still writes. A rule id is a string
    /// literal passed first to an `emit*` or `note_violation` call, or one
    /// shaped like a rule id (`*-runtime`, the reaction rules), which
    /// catches the ids passed through a variable. An id built at run time
    /// is caught by `RuleEngine::report`'s debug check instead, in any test
    /// that emits it.
    #[test]
    fn every_emitted_rule_has_a_detection_delay() {
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src/runtime_enforcement");
        let mut written = std::collections::BTreeSet::new();
        let mut all = String::new();
        for e in std::fs::read_dir(&dir).unwrap() {
            let p = e.unwrap().path();
            if p.extension().is_none_or(|x| x != "rs") || p.ends_with("detection.rs") {
                continue;
            }
            let src = std::fs::read_to_string(&p).unwrap();
            // Not this module's tests, nor any module's.
            let code = match src.find("#[cfg(test)]\nmod tests") {
                Some(i) => &src[..i],
                None => &src[..],
            };
            all.push_str(code);
            for call in ["emit", "note_violation"] {
                for (i, _) in code.match_indices(call) {
                    let rest = &code[i + call.len()..];
                    let Some(open) = rest.find('(') else { continue };
                    if !rest[..open]
                        .chars()
                        .all(|c| c.is_ascii_lowercase() || c == '_')
                    {
                        continue;
                    }
                    let arg = rest[open + 1..].trim_start();
                    if let Some(arg) = arg.strip_prefix('"')
                        && let Some(end) = arg.find('"')
                    {
                        written.insert(arg[..end].to_string());
                    }
                }
            }
            for (i, _) in code.match_indices('"') {
                let rest = &code[i + 1..];
                let Some(end) = rest.find('"') else { continue };
                let lit = &rest[..end];
                let shaped = lit.len() > "-runtime".len()
                    && !lit.starts_with('-')
                    && lit
                        .chars()
                        .all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || c == '-')
                    && (lit.ends_with("-runtime")
                        || [
                            "final-element-silent",
                            "hazard-detected",
                            "hazard-reaction",
                            "hazard-recovered",
                            "level-within",
                            "safe-state-violated",
                        ]
                        .contains(&lit));
                if shaped {
                    written.insert(lit.to_string());
                }
            }
        }
        let missing: Vec<_> = written
            .iter()
            .filter(|r| delay(r).is_none() && !is_note(r))
            .collect();
        assert!(
            missing.is_empty(),
            "rule ids with no detection delay in detection::ROWS: {missing:?}"
        );
        let stale: Vec<_> = ROWS
            .iter()
            .map(|(id, _)| *id)
            .filter(|id| !all.contains(&format!("\"{id}\"")))
            .collect();
        assert!(stale.is_empty(), "no source emits {stale:?}");
    }
}
