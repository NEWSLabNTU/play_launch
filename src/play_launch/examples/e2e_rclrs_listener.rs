//! An rclrs subscriber that reads play_launch's E2E verdict in its
//! callback, through `play_launch_e2e_sys`: the test fixture for the
//! receiving side under rclrs (`tests/tests/e2e_receiver.rs`), and the
//! smallest example of the crate's use: rclrs runs a callback after its
//! take, so the verdict is asked for by the sample's message info.
//!
//! `e2e_rclrs_listener <topic> <seconds>` subscribes to `<topic>` as
//! `diagnostic_msgs/msg/DiagnosticArray` and prints one line per sample:
//! `verdict <kind> fault=<fault> counter=<n> lost=<n> late=<bool>`.

use std::{
    io::Write,
    time::{Duration, Instant},
};

use rclrs::CreateBasicExecutor;

fn main() {
    let mut args = std::env::args().skip(1);
    let topic = args.next().unwrap_or_else(|| "/diag".into());
    let seconds: u64 = args.next().and_then(|s| s.parse().ok()).unwrap_or(10);
    let context = rclrs::Context::new(
        vec!["e2e_rclrs_listener".to_string()],
        rclrs::InitOptions::default(),
    )
    .expect("ROS context");
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("e2e_rclrs_listener").expect("node");
    let _sub = node
        .create_subscription(
            topic.as_str(),
            move |_msg: diagnostic_msgs::msg::DiagnosticArray, info: rclrs::MessageInfo| {
                let stamp = info
                    .source_timestamp
                    .map(play_launch_e2e_sys::system_time_ns)
                    .unwrap_or(0);
                let verdict = play_launch_e2e_sys::verdict_of(
                    &info.publisher_gid.data,
                    stamp,
                    info.publication_sequence_number,
                );
                let line = match verdict {
                    None => "verdict none".to_string(),
                    Some(v) => {
                        let (kind, fault) = match v.kind() {
                            play_launch_e2e_sys::Kind::Valid => ("valid", "none".to_string()),
                            play_launch_e2e_sys::Kind::Refused(f) => ("refused", format!("{f:?}")),
                            play_launch_e2e_sys::Kind::NoFrame => ("no_frame", "none".to_string()),
                            play_launch_e2e_sys::Kind::Unknown(_) => {
                                ("unknown", "none".to_string())
                            }
                        };
                        format!(
                            "verdict {kind} fault={fault} counter={} lost={} late={}",
                            v.counter(),
                            v.lost(),
                            v.late()
                        )
                    }
                };
                let mut out = std::io::stdout().lock();
                let _ = writeln!(out, "{line}");
                let _ = out.flush();
            },
        )
        .expect("subscription");
    let until = Instant::now() + Duration::from_secs(seconds);
    while Instant::now() < until {
        executor.spin(rclrs::SpinOptions::new().timeout(Duration::from_millis(100)));
    }
}
