//! How many violations of one subject a per-sample monitor writes one by
//! one. A monitor that judges every sample (`publish-age-runtime`,
//! `path-latency-runtime`) violates on every one while its subject stays
//! late, so, as `outage-runtime` does (play_launch #119), the first
//! [`WRITTEN`] are written one by one and the rest are counted in the run's
//! total and summarised, at most once per [`SUMMARY_NS`] and at the end of
//! the run.

/// Violations of one subject written one by one.
pub const WRITTEN: usize = 10;

/// How often a subject's held-back violations are summarised.
pub const SUMMARY_NS: u64 = 60_000_000_000;

/// One subject's violations past [`WRITTEN`].
#[derive(Debug, Default)]
pub struct Cap {
    /// Violations reported.
    pub reported: usize,
    /// Violations held back since the last summary.
    pub held: usize,
    /// The largest measured value among those (ms).
    pub held_worst_ms: f64,
    /// When the last summary was written.
    pub last_summary_ns: u64,
}

impl Cap {
    /// A violation measuring `value_ms` happened: whether to write it one by
    /// one.
    pub fn report(&mut self, value_ms: f64) -> bool {
        self.reported += 1;
        if self.reported <= WRITTEN {
            return true;
        }
        self.held += 1;
        self.held_worst_ms = self.held_worst_ms.max(value_ms);
        false
    }

    /// The held-back violations to summarise now, (how many, the worst),
    /// resetting them; `None` when none are held or a summary is not due.
    pub fn due(&mut self, now_ns: u64, all_read: bool) -> Option<(usize, f64)> {
        if self.held == 0 || (!all_read && now_ns.saturating_sub(self.last_summary_ns) < SUMMARY_NS)
        {
            return None;
        }
        let out = (self.held, self.held_worst_ms);
        self.held = 0;
        self.held_worst_ms = 0.0;
        self.last_summary_ns = now_ns;
        Some(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn past_the_first_ten_a_violation_is_held_for_the_summary() {
        let mut c = Cap::default();
        for _ in 0..WRITTEN {
            assert!(c.report(5.0));
        }
        assert!(!c.report(9.0));
        assert!(!c.report(7.0));
        assert_eq!(c.due(1, false), None, "not due within a minute");
        assert_eq!(c.due(SUMMARY_NS, false), Some((2, 9.0)));
        assert_eq!(c.due(2 * SUMMARY_NS, true), None, "nothing held");
        assert!(!c.report(3.0));
        assert_eq!(c.due(SUMMARY_NS + 1, true), Some((1, 3.0)), "the end");
    }
}
