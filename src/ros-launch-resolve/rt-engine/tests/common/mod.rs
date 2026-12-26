//! The small domain of systems the bounded checks enumerate (#0127), shared
//! by `bounded.rs` and `lean_certificates.rs`.

#![allow(dead_code)]

pub mod systems;

use ros_launch_rt_engine::{
    Arrival, Blocking, Callback, Core, Dispatch, Fact, Ns, Release, Thread,
};

/// The domain counts in milliseconds, as a realizer does in nanoseconds.
pub const MS: Ns = 1_000_000;

pub fn thread(name: &str, priority: i32, cost: Ns, period: Ns, jitter: Ns) -> Thread {
    let (cost, period, jitter) = (cost * MS, period * MS, jitter * MS);
    Thread {
        name: name.into(),
        priority,
        dispatch: Dispatch::AnyOrder,
        callbacks: vec![Callback {
            name: format!("{name}/c"),
            cost: Fact::Known(cost),
            best: None,
            releases: vec![Release::Every(Fact::Known(Arrival { period, jitter }))],
            rank: 0,
        }],
        missing: vec![],
    }
}

/// Every system of two single-callback threads over a small domain, with or
/// without a blocking section, alone or with a third thread below (or beside)
/// them.
pub fn domain() -> Vec<Core> {
    let mut one = Vec::new();
    for cost in [1, 2, 3] {
        for period in [4, 6, 9] {
            for jitter in [0, 2] {
                one.push((cost, period, jitter));
            }
        }
    }
    let mut out = Vec::new();
    for &(c0, p0, j0) in &one {
        for &(c1, p1, j1) in &one {
            for section in [None, Some(1)] {
                for third in [None, Some((0, 1, 4)), Some((1, 2, 9))] {
                    let mut threads =
                        vec![thread("t0", 2, c0, p0, j0), thread("t1", 1, c1, p1, j1)];
                    if let Some((prio, c, p)) = third {
                        threads.push(thread("t2", prio, c, p, 0));
                    }
                    out.push(Core {
                        threads,
                        loads: vec![],
                        blocking: section
                            .map(|x| Blocking {
                                name: "section".into(),
                                longest: Fact::Known(x * MS),
                            })
                            .into_iter()
                            .collect(),
                    });
                }
            }
        }
    }
    out
}
