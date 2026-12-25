//! Every bounded verdict on the bounded-check domain, as a case for rlm's
//! Lean checker (#34): `answer_sound` then ties the engine's numbers to the
//! proof.
//!
//! The cases are written as JSON Lines, rlm's `rta-check` format (version 1),
//! to `$RTA_CHECK_CASES` when set. With `$RTA_CHECK` naming the executable
//! (`lake exe rta-check`, built in rlm's `proofs/`), each case is checked and
//! every claim must be answered `bounded`. Without it the test says it was
//! not checked: `just test-lean-rta` runs it with the executable.

mod common;

use common::domain;
use ros_launch_rt_engine::{
    analyse,
    certificate::{Premises, Producer, case},
};
use std::io::Write;

/// rlm's checker's answers, one per claim, in order.
fn ask(exe: &str, input: String) -> Vec<serde_json::Value> {
    let mut child = std::process::Command::new(exe)
        .stdin(std::process::Stdio::piped())
        .stdout(std::process::Stdio::piped())
        .spawn()
        .unwrap_or_else(|e| panic!("{exe}: {e}"));
    // Written from a thread: the checker answers as it reads, and a pipe
    // left unread would stop both sides.
    let mut stdin = child.stdin.take().unwrap();
    let writer = std::thread::spawn(move || stdin.write_all(input.as_bytes()));
    let out = child.wait_with_output().unwrap();
    writer.join().unwrap().unwrap();
    let text = String::from_utf8_lossy(&out.stdout);
    assert!(
        out.status.success(),
        "{exe} failed to decode a case: {text}"
    );
    text.lines()
        .map(|l| serde_json::from_str(l).unwrap_or_else(|e| panic!("{l}: {e}")))
        .collect()
}

#[test]
fn every_bounded_verdict_is_a_case_the_lean_checker_accepts() {
    let mut lines = Vec::new();
    let (mut claims, mut other) = (0, 0);
    for (n, core) in domain().iter().enumerate() {
        let verdicts = analyse(std::slice::from_ref(core)).verdicts.remove(0);
        let producer = Producer {
            name: "ros-launch-rt-engine".into(),
            version: env!("CARGO_PKG_VERSION").into(),
        };
        // The domain is synthetic: nothing throttles it, and its callbacks
        // wait for nothing but their next release.
        let premises = Premises {
            budgeted: false,
            suspends: false,
        };
        match case(
            core,
            &verdicts,
            &format!("bounded-{n:04}"),
            producer,
            premises,
        ) {
            Ok(c) => {
                claims += c.claims.len();
                lines.push(serde_json::to_string(&c).unwrap());
            }
            Err(e) => {
                other += 1;
                eprintln!("bounded-{n:04}: {e:?}");
            }
        }
    }
    eprintln!("{} cases, {claims} claims", lines.len());
    assert_eq!(other, 0, "every other system of the domain fits the model");
    assert!(claims > 0);
    let input = lines.join("\n") + "\n";
    if let Ok(path) = std::env::var("RTA_CHECK_CASES") {
        std::fs::write(&path, &input).unwrap();
    }
    let Ok(exe) = std::env::var("RTA_CHECK") else {
        eprintln!(
            "SKIP: lean-rta: $RTA_CHECK names no rta-check executable, so the {claims} \
             claims were written and not checked"
        );
        return;
    };
    let answers = ask(&exe, input);
    let rejected: Vec<&serde_json::Value> = answers
        .iter()
        .filter(|a| a["answer"] != "bounded")
        .collect();
    eprintln!(
        "lean-rta: {} of {} claims bounded",
        answers.len() - rejected.len(),
        answers.len()
    );
    assert_eq!(answers.len(), claims, "one answer per claim");
    assert!(
        rejected.is_empty(),
        "claims the proof does not back: {rejected:#?}"
    );
}

/// #161: a load of several windows, stated by the one window that gives the
/// same bound, is a case rlm's Lean checker accepts.
#[test]
fn a_load_of_several_windows_is_a_case_the_lean_checker_accepts() {
    use ros_launch_rt_engine::{Arrival, Callback, Core, Dispatch, Fact, Load, Release, Thread};
    let pair = |cost: u64, period: u64| {
        (
            cost,
            Arrival {
                period,
                jitter: period - cost,
            },
        )
    };
    let core = Core {
        threads: vec![Thread {
            name: "long".into(),
            priority: 1,
            dispatch: Dispatch::AnyOrder,
            callbacks: vec![Callback {
                name: "long.cb".into(),
                cost: Fact::Known(30_000),
                best: None,
                releases: vec![Release::Every(Fact::Known(Arrival {
                    period: 200_000,
                    jitter: 0,
                }))],
                rank: 0,
            }],
            missing: Vec::new(),
        }],
        loads: vec![Load {
            name: "middleware".into(),
            above: None,
            work: Fact::Known(pair(1_666, 10_000)),
            also: vec![pair(3_882, 100_000)],
        }],
        ..Default::default()
    };
    let verdicts = analyse(std::slice::from_ref(&core)).verdicts.remove(0);
    let producer = Producer {
        name: "ros-launch-rt-engine".into(),
        version: env!("CARGO_PKG_VERSION").into(),
    };
    let premises = Premises {
        budgeted: false,
        suspends: false,
    };
    let c = case(&core, &verdicts, "windows", producer, premises).expect("one window fits");
    let Ok(exe) = std::env::var("RTA_CHECK") else {
        eprintln!("SKIP: lean-rta: $RTA_CHECK names no rta-check executable (several windows)");
        return;
    };
    let mut child = std::process::Command::new(&exe)
        .stdin(std::process::Stdio::piped())
        .stdout(std::process::Stdio::piped())
        .spawn()
        .unwrap();
    child
        .stdin
        .take()
        .unwrap()
        .write_all((serde_json::to_string(&c).unwrap() + "\n").as_bytes())
        .unwrap();
    let out = child.wait_with_output().unwrap();
    let text = String::from_utf8_lossy(&out.stdout);
    assert!(out.status.success(), "{text}");
    assert_eq!(text.lines().count(), c.claims.len(), "{text}");
    assert!(text.lines().all(|l| l.contains("\"bounded\"")), "{text}");
    eprintln!(
        "lean-rta: several windows: {} claim(s) bounded",
        c.claims.len()
    );
}

/// Threads that run their callbacks by rank, alone or beside another thread:
/// every bounded verdict is a claim the checker accepts (realization map R8).
///
/// Two controls: each claim one nanosecond lower, of which the checker must
/// refuse some; and each case without the callback that may already be
/// running in a claim's `blocking`, all of which it must refuse.
#[test]
fn ranked_callbacks_are_cases_the_lean_checker_accepts() {
    use ros_launch_rt_engine::{Dispatch, Fact};
    let mut cores = Vec::new();
    let one: Vec<(u64, u64, u64)> = [1, 2, 3]
        .iter()
        .flat_map(|&c| [(c, 8, 0), (c, 12, 2), (c, 20, 1)])
        .collect();
    for &a in &one {
        for &b in &one {
            for ranks in [[2, 1, 0], [1, 1, 0], [2, 1, 1], [0, 0, 0]] {
                for third in [None, Some((2, 30, 0))] {
                    for beside in [None, Some(9), Some(1)] {
                        let mut box_ = common::thread("box", 5, 1, 1, 0);
                        box_.dispatch = Dispatch::Ranked;
                        box_.callbacks = [Some(a), Some(b), third]
                            .into_iter()
                            .flatten()
                            .zip(ranks)
                            .enumerate()
                            .map(|(n, ((c, p, j), rank))| {
                                let mut cb = common::thread("box", 5, c, p, j).callbacks.remove(0);
                                cb.name = format!("box/{n}");
                                cb.rank = rank;
                                cb
                            })
                            .collect();
                        let mut core = ros_launch_rt_engine::Core {
                            threads: vec![box_],
                            ..Default::default()
                        };
                        if let Some(priority) = beside {
                            core.threads
                                .push(common::thread("other", priority, 1, 10, 0));
                        }
                        cores.push(core);
                    }
                }
            }
        }
    }
    let (mut right, mut lower, mut unblocked) = (vec![], vec![], vec![]);
    for (n, core) in cores.iter().enumerate() {
        let verdicts = analyse(std::slice::from_ref(core)).verdicts.remove(0);
        let c = case(
            core,
            &verdicts,
            &format!("ranked-{n:04}"),
            Producer {
                name: "ros-launch-rt-engine".into(),
                version: env!("CARGO_PKG_VERSION").into(),
            },
            Premises {
                budgeted: false,
                suspends: false,
            },
        )
        .unwrap_or_else(|e| panic!("{core:?}: {e:?}"));
        let mut less = c.clone();
        less.claims.iter_mut().for_each(|c| c.r -= 1);
        let mut bare = c.clone();
        bare.claims.retain(|c| c.found.blocking > 0);
        bare.claims.iter_mut().for_each(|c| c.found.blocking = 0);
        for (case, to) in [(c, &mut right), (less, &mut lower), (bare, &mut unblocked)] {
            if !case.claims.is_empty() {
                to.push(case);
            }
        }
        assert!(
            core.threads[0]
                .callbacks
                .iter()
                .all(|c| matches!(c.cost, Fact::Known(_)))
        );
    }
    let claims = |cases: &[ros_launch_rt_engine::certificate::Case]| -> usize {
        cases.iter().map(|c| c.claims.len()).sum()
    };
    let total = claims(&right);
    assert!(total > 1000 && claims(&unblocked) > 100, "{total}");
    let Ok(exe) = std::env::var("RTA_CHECK") else {
        eprintln!("SKIP: lean-rta: $RTA_CHECK names no rta-check executable; {total} not checked");
        return;
    };
    let bounded = |cases: &[ros_launch_rt_engine::certificate::Case]| {
        let lines: Vec<String> = cases
            .iter()
            .map(|c| serde_json::to_string(c).unwrap())
            .collect();
        let answers = ask(&exe, lines.join("\n") + "\n");
        assert_eq!(answers.len(), claims(cases));
        answers.iter().filter(|a| a["answer"] == "bounded").count()
    };
    let (all, less, bare) = (bounded(&right), bounded(&lower), bounded(&unblocked));
    eprintln!(
        "lean-rta: ranked: {all} of {total} claims bounded; one nanosecond lower {less}; \
         without the callback that is running {bare} of {}",
        claims(&unblocked)
    );
    assert_eq!(all, total);
    assert!(less < total);
    assert_eq!(bare, 0);
}

/// #234: callbacks that messages release, stated by a period and a jitter.
/// rlm's Lean checker accepts each claim the writer keeps and refuses each it
/// drops, so none is dropped that could be stated.
#[test]
fn claims_beside_messages_are_kept_exactly_where_the_lean_checker_accepts_them() {
    use ros_launch_rt_engine::{Arrival, Callback, Core, Dispatch, Fact, Release, Thread};
    let mut x: u64 = 88_172_645_463_325_252;
    let mut below = |n: u64| {
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        x % n
    };
    let (mut lines, mut kept) = (Vec::new(), Vec::new());
    let mut dropped = 0;
    for n in 0..3_000 {
        let thread = |name: &str, priority: u64, cost: u64, release: Release| Thread {
            name: name.into(),
            priority: priority as i32,
            dispatch: Dispatch::AnyOrder,
            callbacks: vec![Callback {
                name: name.into(),
                cost: Fact::Known(cost),
                best: None,
                releases: vec![release],
                rank: 0,
            }],
            missing: Vec::new(),
        };
        let every = |period, jitter| Release::Every(Fact::Known(Arrival { period, jitter }));
        let after = |by: &str, transit| Release::After {
            callback: by.into(),
            transit: Fact::Known(transit),
        };
        let (p, q) = (20 + below(80), 10 + below(100));
        let threads = [
            thread("a", below(5), 1 + below(p / 4), every(p, below(p))),
            thread("b", below(5), 1 + below(p / 3), after("a", below(6))),
            thread("c", below(5), 1 + below(p / 3), after("b", below(6))),
            thread("d", below(5), 1 + below(q / 3), every(q, below(q))),
        ];
        let mut cores = vec![Core::default(), Core::default()];
        for t in threads {
            cores[usize::from(below(4) == 0)].threads.push(t);
        }
        let found = analyse(&cores);
        for (k, core) in cores.iter().enumerate() {
            let producer = Producer {
                name: "ros-launch-rt-engine".into(),
                version: env!("CARGO_PKG_VERSION").into(),
            };
            let premises = Premises {
                budgeted: false,
                suspends: false,
            };
            let id = format!("message-{n}-{k}");
            // Refused where a sender is overloaded: its message has no jitter.
            let Ok(all) = case(
                &found.stated(core),
                &found.verdicts[k],
                &id,
                producer,
                premises,
            ) else {
                continue;
            };
            let out = all.clone().drop_unstated();
            dropped += out.len();
            kept.extend(all.claims.iter().map(|c| !out.contains(&c.task)));
            lines.push(serde_json::to_string(&all).unwrap());
        }
    }
    eprintln!("{} claims beside messages, {dropped} dropped", kept.len());
    assert!(dropped > 1_000 && kept.len() > 5_000, "neither is rare");
    let Ok(exe) = std::env::var("RTA_CHECK") else {
        eprintln!("SKIP: lean-rta: $RTA_CHECK names no rta-check executable (messages)");
        return;
    };
    let answers = ask(&exe, lines.join("\n") + "\n");
    assert_eq!(answers.len(), kept.len(), "one answer per claim");
    for (a, kept) in answers.iter().zip(&kept) {
        assert_eq!(a["answer"] == "bounded", *kept, "{a}");
    }
    eprintln!("lean-rta: {} claims beside messages agree", kept.len());
}
