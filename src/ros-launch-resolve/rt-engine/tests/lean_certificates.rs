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
    let mut child = std::process::Command::new(&exe)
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
    let answers: Vec<serde_json::Value> = text
        .lines()
        .map(|l| serde_json::from_str(l).unwrap_or_else(|e| panic!("{l}: {e}")))
        .collect();
    let rejected: Vec<&serde_json::Value> = answers
        .iter()
        .filter(|a| a["answer"] != "bounded")
        .collect();
    eprintln!(
        "lean-rta: {} of {} claims bounded",
        answers.len() - rejected.len(),
        answers.len()
    );
    assert!(
        out.status.success(),
        "{exe} failed to decode a case: {text}"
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
