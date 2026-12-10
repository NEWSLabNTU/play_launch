//! Run-time monitors for timing keys that had a definition and no monitor
//! (rlm `docs/design/dynamic.md`, register K13). Each is the key's formula
//! over the events the engine sees, kept free of the engine so a trace test
//! can hold it to the formula directly.

/// `paths.max_jitter` on an event chain: over the chain's observed
/// latencies ℓ, `max ℓ − min ℓ ≤ max_jitter`.
#[derive(Debug, Default, Clone)]
pub struct JitterSpread {
    min_ns: Option<u64>,
    max_ns: Option<u64>,
}

impl JitterSpread {
    /// Record one latency; returns the spread when it is past `bound_ns`.
    pub fn record(&mut self, latency_ns: u64, bound_ns: u64) -> Option<u64> {
        self.min_ns = Some(self.min_ns.map_or(latency_ns, |m| m.min(latency_ns)));
        self.max_ns = Some(self.max_ns.map_or(latency_ns, |m| m.max(latency_ns)));
        let spread = self.max_ns? - self.min_ns?;
        (spread > bound_ns).then_some(spread)
    }
}

/// `arrival_curve { rate, burst, min_interarrival }` at one subscription:
/// for every s ≤ t, the arrivals in [s, t] are at most
/// `burst + rate · (t − s)`, and consecutive arrivals are at least
/// `min_interarrival` apart.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ArrivalCurve {
    /// Arrivals per second; `None` when only `min_interarrival` is stated.
    pub rate_hz: Option<f64>,
    pub burst: Option<u32>,
    pub min_interarrival_ns: Option<u64>,
}

#[derive(Debug, Clone, PartialEq)]
pub enum ArrivalViolation {
    /// More arrivals in some window than `burst + rate · window` allows.
    Curve { burst: u32, rate_hz: f64 },
    /// Two arrivals `gap_ns` apart, under `min_interarrival`.
    Interarrival { gap_ns: u64, min_ns: u64 },
}

/// For an affine curve, `∀ s ≤ t: #arrivals[s, t] ≤ burst + rate · (t − s)`
/// is exactly a token bucket that holds `burst` tokens, refills at `rate`
/// and spends one per arrival, starting full: an arrival that finds less
/// than one token is the end of a window holding more than the curve
/// allows. Constant memory, whatever the run's length.
#[derive(Debug, Default, Clone)]
pub struct ArrivalMonitor {
    last_ns: Option<u64>,
    tokens: f64,
}

impl ArrivalMonitor {
    pub fn arrive(&mut self, t_ns: u64, curve: &ArrivalCurve) -> Vec<ArrivalViolation> {
        let mut out = Vec::new();
        if let (Some(min), Some(last)) = (curve.min_interarrival_ns, self.last_ns)
            && t_ns.saturating_sub(last) < min
        {
            out.push(ArrivalViolation::Interarrival {
                gap_ns: t_ns - last,
                min_ns: min,
            });
        }
        if let (Some(rate), Some(burst)) = (curve.rate_hz, curve.burst) {
            let cap = f64::from(burst);
            self.tokens = match self.last_ns {
                None => cap,
                Some(last) => {
                    (self.tokens + rate * (t_ns.saturating_sub(last)) as f64 / 1e9).min(cap)
                }
            };
            if self.tokens < 1.0 - 1e-9 {
                out.push(ArrivalViolation::Curve {
                    burst,
                    rate_hz: rate,
                });
                // Judge what follows afresh rather than report every later
                // arrival of the same burst.
                self.tokens = 0.0;
            } else {
                self.tokens -= 1.0;
            }
        }
        self.last_ns = Some(t_ns);
        out
    }
}

/// `modes.dwell { min, max }`: every visit to a mode lasts at least `min`
/// and, where stated, at most `max`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Dwell {
    pub min_ns: Option<u64>,
    pub max_ns: Option<u64>,
}

#[derive(Debug, Clone, PartialEq)]
#[allow(dead_code)] // `TooShort`: judged in tests; the engine monitors the ceiling only
pub enum DwellViolation {
    /// Left after `stayed_ns`, under `min`.
    TooShort { stayed_ns: u64, min_ns: u64 },
    /// Still in the mode, or left, after `stayed_ns`, over `max`.
    TooLong { stayed_ns: u64, max_ns: u64 },
}

impl Dwell {
    /// Judge a visit that ended (`left = true`) or is still going at `now`.
    pub fn judge(&self, entered_ns: u64, now_ns: u64, left: bool) -> Option<DwellViolation> {
        let stayed_ns = now_ns.saturating_sub(entered_ns);
        if let Some(max) = self.max_ns
            && stayed_ns > max
        {
            return Some(DwellViolation::TooLong {
                stayed_ns,
                max_ns: max,
            });
        }
        if left
            && let Some(min) = self.min_ns
            && stayed_ns < min
        {
            return Some(DwellViolation::TooShort {
                stayed_ns,
                min_ns: min,
            });
        }
        None
    }
}

/// An event chain's activations, for `miss` (register K13): each input
/// publish waits for an output carrying its stamp; it settles, in input
/// order, as on time, late, or missed when its deadline passes with none.
/// Activations count only once one output has matched one, since a chain
/// that does not carry stamps would otherwise read as missing every time.
#[derive(Debug, Default)]
pub struct MissMonitor {
    /// (stamp, activation time, output time), oldest first.
    pending: std::collections::VecDeque<(u64, u64, Option<u64>)>,
    armed: bool,
    window: super::drop::LossWindow,
}

/// Activations waiting beyond this settle early as missed.
const MISS_MAX_PENDING: usize = 4096;

impl MissMonitor {
    pub fn activate(&mut self, stamp: u64, t_ns: u64) {
        if self.pending.iter().any(|(s, _, _)| *s == stamp) {
            return;
        }
        self.pending.push_back((stamp, t_ns, None));
    }

    pub fn output(&mut self, stamp: u64, t_ns: u64) {
        if let Some(p) = self
            .pending
            .iter_mut()
            .find(|(s, _, out)| *s == stamp && out.is_none())
        {
            p.2 = Some(t_ns);
            self.armed = true;
        }
    }

    /// Settle every activation, in order, whose outcome is known by
    /// `now_ns`: an output came, or the deadline passed without one.
    pub fn settle(
        &mut self,
        now_ns: u64,
        max_ns: u64,
        bound: &super::drop::DropBound,
    ) -> Vec<super::drop::DropViolation> {
        let mut out = Vec::new();
        while let Some(&(_, t_in, done)) = self.pending.front() {
            let missed = match done {
                Some(t_out) => t_out.saturating_sub(t_in) > max_ns,
                None if now_ns.saturating_sub(t_in) > max_ns
                    || self.pending.len() > MISS_MAX_PENDING =>
                {
                    true
                }
                None => break,
            };
            self.pending.pop_front();
            if self.armed {
                out.extend(self.window.record(missed, bound));
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const MS: u64 = 1_000_000;

    #[test]
    fn jitter_spread_is_max_minus_min() {
        let mut j = JitterSpread::default();
        assert_eq!(j.record(10 * MS, 5 * MS), None);
        assert_eq!(j.record(14 * MS, 5 * MS), None);
        assert_eq!(j.record(16 * MS, 5 * MS), Some(6 * MS));
    }

    /// rate 10 Hz, burst 2: three arrivals within 100 ms are allowed
    /// (2 + 1), four are not.
    #[test]
    fn arrival_curve_bounds_every_window() {
        let c = ArrivalCurve {
            rate_hz: Some(10.0),
            burst: Some(2),
            min_interarrival_ns: None,
        };
        let mut m = ArrivalMonitor::default();
        for t in [0, 30, 100] {
            assert!(m.arrive(t * MS, &c).is_empty(), "t={t}");
        }
        let v = m.arrive(100 * MS, &c);
        assert!(
            matches!(v[..], [ArrivalViolation::Curve { burst: 2, .. }]),
            "{v:?}"
        );
    }

    #[test]
    fn arrival_curve_allows_the_rate_forever() {
        let c = ArrivalCurve {
            rate_hz: Some(10.0),
            burst: Some(1),
            min_interarrival_ns: None,
        };
        let mut m = ArrivalMonitor::default();
        for i in 0..1000 {
            assert!(m.arrive(i * 100 * MS, &c).is_empty(), "i={i}");
        }
    }

    #[test]
    fn min_interarrival_is_a_gap_bound() {
        let c = ArrivalCurve {
            rate_hz: None,
            burst: None,
            min_interarrival_ns: Some(10 * MS),
        };
        let mut m = ArrivalMonitor::default();
        assert!(m.arrive(0, &c).is_empty());
        assert!(m.arrive(10 * MS, &c).is_empty());
        assert_eq!(
            m.arrive(15 * MS, &c),
            vec![ArrivalViolation::Interarrival {
                gap_ns: 5 * MS,
                min_ns: 10 * MS
            }]
        );
    }

    #[test]
    fn dwell_has_a_floor_and_a_ceiling() {
        let d = Dwell {
            min_ns: Some(100 * MS),
            max_ns: Some(500 * MS),
        };
        assert_eq!(
            d.judge(0, 50 * MS, false),
            None,
            "still in, under min: not yet"
        );
        assert!(matches!(
            d.judge(0, 50 * MS, true),
            Some(DwellViolation::TooShort { .. })
        ));
        assert_eq!(d.judge(0, 300 * MS, true), None);
        assert!(matches!(
            d.judge(0, 600 * MS, false),
            Some(DwellViolation::TooLong { .. })
        ));
    }
}
