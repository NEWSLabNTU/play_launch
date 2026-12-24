//! How often each contracted endpoint is created, judged at run time (rlm
//! v0.3.48, register K36; `docs/design/contract-semantics.md` 4.3).
//!
//! A node's code creates an endpoint, one (kind, type, name), `count` times
//! (absent: once). `created: init`, the default, means exactly `count` exist
//! at the node's first spin; `created: deferred`, at most `count` in all. An
//! over-count is refused in both cases, and for `init` an under-count at the
//! first spin and a creation after it.
//!
//! A node's first spin is the interceptor's `FirstSpin`: a wait set held one
//! of the node's own handles for the first time (`play_launch_interception`'s
//! `spin`). Another thread's wait does not count, so a tf listener spinning
//! its own node while the main node is still being built is no first spin of
//! the main node. A node that never spins this way (no subscription, client
//! or service of its own) leaves its `init` counts unverified, never passed.
//!
//! Publishers and subscriptions are counted from `EndpointOwner` and their
//! init events, servers and clients from `ServiceServerInit` and
//! `ServiceClientInit`, which carry their node (#69). The type is not part
//! of the key, since a different type on one name is `consistency-runtime`'s
//! finding.

use std::collections::{HashMap, HashSet};

use super::{
    fnv1a,
    view::{ContractView, Creation},
};

/// An endpoint's kind: a topic's or a service's, which side.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Kind {
    Pub,
    Sub,
    Srv,
    Cli,
}

impl Kind {
    fn noun(self) -> (&'static str, &'static str) {
        match self {
            Kind::Pub => ("publisher", "publishers"),
            Kind::Sub => ("subscription", "subscriptions"),
            Kind::Srv => ("service server", "service servers"),
            Kind::Cli => ("service client", "service clients"),
        }
    }
}

/// What a creation or a first spin breached.
#[derive(Debug, Clone, PartialEq)]
pub enum Finding {
    /// `endpoint-count-runtime` (error).
    Violation { ep_ref: String, message: String },
    /// Logged once per node, never a violation.
    Unverified { node: String, message: String },
}

#[derive(Debug, Clone)]
struct Declared {
    kind: Kind,
    topic_hash: u64,
    topic: String,
    ep_ref: String,
    creation: Creation,
}

#[derive(Debug, Default)]
pub struct Creations {
    /// Node hash -> its FQN and the endpoints its contract declares.
    nodes: HashMap<u64, (String, Vec<Declared>)>,
    /// (node hash, kind, topic or service hash) -> instances created so far.
    created: HashMap<(u64, Kind, u64), u32>,
    /// Nodes that have spun.
    spun: HashSet<u64>,
    /// Nodes in a Python (rclpy) process, from their `FirstSpin`.
    python: HashSet<u64>,
}

/// Added to an `init` finding on an rclpy node: its TransformListener with
/// `spin_thread=True` spins the node itself (C++ tf2_ros spins a node of its
/// own), so endpoints created after it come after the first spin.
const RCLPY_HINT: &str = " If this node creates a TransformListener(spin_thread=True), that \
     spins it; create these endpoints before the listener, or state `created: deferred`.";

impl Creations {
    pub fn new(view: &ContractView) -> Self {
        let mut nodes: HashMap<u64, (String, Vec<Declared>)> = HashMap::new();
        let topics = view.topics.iter().flat_map(|(n, t)| {
            [
                (n, Kind::Pub, &t.publishers),
                (n, Kind::Sub, &t.subscribers),
            ]
        });
        let services = view
            .service_servers
            .iter()
            .map(|(n, r)| (n, Kind::Srv, r))
            .chain(view.service_clients.iter().map(|(n, r)| (n, Kind::Cli, r)));
        for (topic, kind, refs) in topics.chain(services) {
            let topic_hash = fnv1a(topic.as_bytes());
            {
                for ep_ref in refs {
                    let Some(pos) = ep_ref.rfind('/') else {
                        continue;
                    };
                    let node = &ep_ref[..pos];
                    if node.is_empty() {
                        continue;
                    }
                    let entry = nodes
                        .entry(fnv1a(node.as_bytes()))
                        .or_insert_with(|| (node.to_string(), Vec::new()));
                    entry.1.push(Declared {
                        kind,
                        topic_hash,
                        topic: topic.clone(),
                        ep_ref: ep_ref.clone(),
                        creation: view.creation.get(ep_ref).copied().unwrap_or_default(),
                    });
                }
            }
        }
        Creations {
            nodes,
            ..Default::default()
        }
    }

    /// The endpoint a creation by `node` of (`kind`, `topic_hash`) is
    /// counted against: the node's one declaration of it. With more than
    /// one (two endpoint names on one topic), the counts are pooled and the
    /// sum is held to the sum of their `count`s.
    fn declared(&self, node: u64, kind: Kind, topic_hash: u64) -> Vec<&Declared> {
        self.nodes
            .get(&node)
            .map(|(_, d)| {
                d.iter()
                    .filter(|d| d.kind == kind && d.topic_hash == topic_hash)
                    .collect()
            })
            .unwrap_or_default()
    }

    /// `node` created an endpoint of `kind` on `topic_hash` (a topic's or a
    /// service's).
    #[cfg(test)]
    pub fn created(&mut self, node: u64, kind: Kind, topic_hash: u64, ts: u64) -> Option<Finding> {
        self.instance(node, kind, topic_hash, ts).1
    }

    /// As [`Self::created`], and the instance's index (0, 1, ...) where its
    /// endpoint states a `count` above 1, so a per-instance finding can name
    /// it.
    pub fn instance(
        &mut self,
        node: u64,
        kind: Kind,
        topic_hash: u64,
        ts: u64,
    ) -> (Option<u32>, Option<Finding>) {
        let declared = self.declared(node, kind, topic_hash);
        let Some(first) = declared.first().map(|d| (*d).clone()) else {
            return (None, None);
        };
        let count: u32 = declared.iter().map(|d| d.creation.count).sum();
        let init = declared.iter().all(|d| !d.creation.deferred);
        let n = self.created.entry((node, kind, topic_hash)).or_insert(0);
        *n += 1;
        let n = *n;
        let index = (count > 1).then_some(n - 1);
        (index, self.judge(first, count, init, n, node, kind, ts))
    }

    #[allow(clippy::too_many_arguments)]
    fn judge(
        &self,
        first: Declared,
        count: u32,
        init: bool,
        n: u32,
        node: u64,
        kind: Kind,
        ts: u64,
    ) -> Option<Finding> {
        let kind = kind.noun().0;
        if n > count {
            return Some(Finding::Violation {
                message: format!(
                    "'{}' created its {kind} on '{}' {n} times, more than the contract's \
                     `count: {count}` (register K36); state the count the code creates, at {:.3}s",
                    first.ep_ref,
                    first.topic,
                    ts as f64 / 1e9
                ),
                ep_ref: first.ep_ref,
            });
        }
        if init && self.spun.contains(&node) {
            return Some(Finding::Violation {
                message: format!(
                    "'{}' created a {kind} on '{}' after its node's first spin, and the \
                     contract says `created: init` (register K36); write `created: deferred` \
                     if the code creates it later.{}",
                    first.ep_ref,
                    first.topic,
                    self.hint(node)
                ),
                ep_ref: first.ep_ref,
            });
        }
        None
    }

    fn hint(&self, node: u64) -> &'static str {
        if self.python.contains(&node) {
            RCLPY_HINT
        } else {
            ""
        }
    }

    /// `node` spun for the first time (`python`: in an rclpy process): each
    /// `init` endpoint it declares must exist `count` times by now.
    pub fn first_spin(&mut self, node: u64, python: bool) -> Vec<Finding> {
        if !self.spun.insert(node) {
            return Vec::new();
        }
        if python {
            self.python.insert(node);
        }
        let hint = self.hint(node);
        let Some((_, declared)) = self.nodes.get(&node) else {
            return Vec::new();
        };
        let mut pooled: HashMap<(Kind, u64), (u32, bool, &Declared)> = HashMap::new();
        for d in declared {
            let e = pooled.entry((d.kind, d.topic_hash)).or_insert((0, true, d));
            e.0 += d.creation.count;
            e.1 &= !d.creation.deferred;
        }
        let mut out = Vec::new();
        for ((kind, topic_hash), (count, init, d)) in pooled {
            if !init {
                continue;
            }
            let have = self
                .created
                .get(&(node, kind, topic_hash))
                .copied()
                .unwrap_or(0);
            if have < count {
                out.push(Finding::Violation {
                    ep_ref: d.ep_ref.clone(),
                    message: format!(
                        "'{}' had created {have} of `count: {count}` {} on '{}' when its node \
                         first spun, and the contract says `created: init` (register K36); \
                         write `created: deferred` if the code creates them later.{hint}",
                        d.ep_ref,
                        kind.noun().1,
                        d.topic
                    ),
                });
            }
        }
        out.sort_by(|a, b| format!("{a:?}").cmp(&format!("{b:?}")));
        out
    }

    /// The nodes with `init` endpoints that never spun: unverified.
    pub fn unspun(&self) -> Vec<Finding> {
        let mut out: Vec<Finding> = self
            .nodes
            .iter()
            .filter(|(h, (_, d))| {
                !self.spun.contains(h) && d.iter().any(|d| !d.creation.deferred)
                    // A node that created nothing never ran here at all.
                    && self.created.keys().any(|(n, _, _)| n == *h)
            })
            .map(|(_, (fqn, _))| Finding::Unverified {
                node: fqn.clone(),
                message: format!(
                    "[runtime] node '{fqn}' was never seen to spin with a subscription, \
                     client or service of its own, so its endpoints' counts at the first spin \
                     are unverified (endpoint-count-unverified, register K36)"
                ),
            })
            .collect();
        out.sort_by(|a, b| format!("{a:?}").cmp(&format!("{b:?}")));
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::runtime_enforcement::view::TopicView;

    fn view(subs: &[(&str, u32, bool)]) -> ContractView {
        let mut v = ContractView::default();
        let mut t = TopicView::default();
        for (ep, count, deferred) in subs {
            let r = format!("/n/{ep}");
            t.subscribers.push(r.clone());
            v.creation.insert(
                r,
                Creation {
                    count: *count,
                    deferred: *deferred,
                },
            );
        }
        v.topics.insert("/t".into(), t);
        v
    }

    fn violations(f: &[Finding]) -> usize {
        f.iter()
            .filter(|f| matches!(f, Finding::Violation { .. }))
            .count()
    }

    const N: u64 = 0;
    fn node() -> u64 {
        fnv1a(b"/n")
    }
    fn topic() -> u64 {
        fnv1a(b"/t")
    }

    #[test]
    fn exactly_count_before_the_first_spin_passes() {
        let mut c = Creations::new(&view(&[("in", 2, false)]));
        assert_eq!(c.created(node(), Kind::Sub, topic(), N), None);
        assert_eq!(c.created(node(), Kind::Sub, topic(), N), None);
        assert!(c.first_spin(node(), false).is_empty());
        assert!(c.unspun().is_empty());
    }

    #[test]
    fn an_over_count_is_refused_in_either_mode() {
        for deferred in [false, true] {
            let mut c = Creations::new(&view(&[("in", 1, deferred)]));
            assert_eq!(c.created(node(), Kind::Sub, topic(), N), None);
            let f = c
                .created(node(), Kind::Sub, topic(), N)
                .expect("over-count");
            assert!(format!("{f:?}").contains("2 times"), "{f:?}");
        }
    }

    #[test]
    fn an_init_under_count_at_the_first_spin_is_refused() {
        let mut c = Creations::new(&view(&[("in", 3, false)]));
        c.created(node(), Kind::Sub, topic(), N);
        let f = c.first_spin(node(), false);
        assert_eq!(violations(&f), 1);
        assert!(
            format!("{f:?}").contains("created 1 of `count: 3`"),
            "{f:?}"
        );
        // and a creation after the spin is refused as late
        let late = c.created(node(), Kind::Sub, topic(), N).expect("late");
        assert!(
            format!("{late:?}").contains("after its node's first spin"),
            "{late:?}"
        );
    }

    #[test]
    fn deferred_may_come_after_the_first_spin_up_to_count() {
        let mut c = Creations::new(&view(&[("in", 3, true)]));
        assert!(c.first_spin(node(), false).is_empty());
        for _ in 0..3 {
            assert_eq!(c.created(node(), Kind::Sub, topic(), N), None);
        }
        assert!(c.created(node(), Kind::Sub, topic(), N).is_some());
    }

    /// Another node's spin (a tf listener's own node) is not this node's.
    #[test]
    fn another_nodes_first_spin_judges_nothing_here() {
        let mut c = Creations::new(&view(&[("in", 3, false)]));
        assert!(
            c.first_spin(fnv1a(b"/transform_listener_impl_1"), false)
                .is_empty()
        );
        for _ in 0..3 {
            assert_eq!(c.created(node(), Kind::Sub, topic(), N), None);
        }
        assert!(c.first_spin(node(), false).is_empty());
    }

    /// On an rclpy node the finding names the TransformListener trap, which
    /// a C++ node never meets.
    #[test]
    fn an_rclpy_node_is_told_about_the_transform_listener() {
        let mut c = Creations::new(&view(&[("in", 2, false)]));
        c.created(node(), Kind::Sub, topic(), N);
        let f = c.first_spin(node(), true);
        assert!(
            format!("{f:?}").contains("TransformListener(spin_thread=True)"),
            "{f:?}"
        );
        let late = c.created(node(), Kind::Sub, topic(), N).unwrap();
        assert!(
            format!("{late:?}").contains("TransformListener"),
            "{late:?}"
        );
        let mut cpp = Creations::new(&view(&[("in", 2, false)]));
        cpp.created(node(), Kind::Sub, topic(), N);
        assert!(!format!("{:?}", cpp.first_spin(node(), false)).contains("TransformListener"));
    }

    /// Servers and clients are counted by the service they serve or call
    /// (#69), apart from a topic of the same name.
    #[test]
    fn service_servers_and_clients_are_counted_too() {
        let mut v = ContractView::default();
        v.service_clients
            .insert("/t".into(), vec!["/n/call".into()]);
        v.service_servers
            .insert("/t".into(), vec!["/n/serve".into()]);
        v.creation.insert(
            "/n/call".into(),
            Creation {
                count: 2,
                deferred: false,
            },
        );
        let mut c = Creations::new(&v);
        assert_eq!(c.created(node(), Kind::Cli, topic(), N), None);
        assert_eq!(c.created(node(), Kind::Cli, topic(), N), None);
        let f = c
            .created(node(), Kind::Cli, topic(), N)
            .expect("over-count");
        assert!(format!("{f:?}").contains("service client"), "{f:?}");
        // the server is once, before the first spin
        let f = c.first_spin(node(), false);
        assert!(
            format!("{f:?}").contains("created 0 of `count: 1` service servers"),
            "{f:?}"
        );
        // a subscription on a topic of that name is not the client
        assert_eq!(c.created(node(), Kind::Sub, topic(), N), None);
    }

    #[test]
    fn a_node_that_created_and_never_spun_is_unverified_not_passed() {
        let mut c = Creations::new(&view(&[("in", 1, false)]));
        c.created(node(), Kind::Sub, topic(), N);
        let f = c.unspun();
        assert!(
            matches!(f.as_slice(), [Finding::Unverified { .. }]),
            "{f:?}"
        );
    }

    #[test]
    fn an_endpoint_without_count_is_once_before_the_first_spin() {
        let mut v = view(&[]);
        v.topics
            .get_mut("/t")
            .unwrap()
            .publishers
            .push("/n/out".into());
        let mut c = Creations::new(&v);
        assert_eq!(c.created(node(), Kind::Pub, topic(), N), None);
        assert!(
            c.created(node(), Kind::Pub, topic(), N).is_some(),
            "absent count is 1"
        );
        // an undeclared endpoint is counted against nothing
        assert_eq!(c.created(node(), Kind::Pub, fnv1a(b"/other"), N), None);
        assert_eq!(c.created(fnv1a(b"/stranger"), Kind::Pub, topic(), N), None);
    }
}
