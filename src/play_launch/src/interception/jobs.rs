//! What the callbacks of real-time nodes used, from the interceptor's
//! `JobEnd` events: premises N1 (a stated execution time holds) and N2 (no
//! callback blocks) of `docs/design/linux-guarantee-chain.md`.

use super::InterceptionEvent;
use serde::Serialize;
use std::{
    collections::{BTreeMap, HashMap, HashSet, VecDeque},
    path::Path,
    sync::{Mutex, OnceLock},
};

/// Turns the events on in a child (`play_launch_interception::jobs`).
pub const ENV: &str = "PLAY_LAUNCH_INTERCEPTION_JOBS";
pub const FILE_NAME: &str = "callbacks.json";

/// The run's real-time nodes, each with its stated `budget` in ns.
static EXPECTED: OnceLock<HashMap<String, Option<u64>>> = OnceLock::new();
/// The topics that release a callback of one of them (#393).
static RELEASING: OnceLock<HashSet<String>> = OnceLock::new();
/// The last second's totals, for the Health page.
static ROWS: Mutex<Vec<CallbackUse>> = Mutex::new(Vec::new());

pub fn expect(nodes: HashMap<String, Option<u64>>, releasing: HashSet<String>) {
    let _ = EXPECTED.set(nodes);
    let _ = RELEASING.set(releasing);
}

/// The real-time nodes whose callbacks are reported; `None` when none are
/// (interception off, or no real-time node).
pub fn expected_nodes() -> Option<Vec<String>> {
    let mut nodes: Vec<String> = EXPECTED.get()?.keys().cloned().collect();
    nodes.sort();
    Some(nodes)
}

pub fn latest() -> Vec<CallbackUse> {
    ROWS.lock().unwrap().clone()
}

/// How many messages of one thread are kept for its next callback end, and so
/// the most that are counted in a run.
const SENT_KEPT: usize = 256;

/// The row of an executor's wake-ups that ran no callback (#280).
pub const NOTHING: &str = "no callback (the executor woke up and waited again)";

/// What started a callback (`play_launch_interception::jobs::Trigger`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum Trigger {
    Message,
    Timer,
    Request,
    Response,
}

impl Trigger {
    fn from_byte(b: u8) -> Option<Self> {
        Some(match b {
            1 => Self::Message,
            2 => Self::Timer,
            3 => Self::Request,
            4 => Self::Response,
            _ => return None,
        })
    }
}

/// One callback over the run.
#[derive(Debug, Clone, Default, PartialEq, Serialize)]
pub struct CallbackUse {
    pub node: String,
    /// `message on /topic`, `timer`, `request on /service`, or
    /// [`NOTHING`]: the executor's wake-ups that ran no callback (#280). Those
    /// are in no callback's cost, and `cost_max_us` is what one took.
    pub callback: String,
    pub runs: u64,
    pub cpu_mean_us: f64,
    pub cpu_max_us: f64,
    /// The longest run, wall time to the thread's next callback boundary;
    /// `None` when the node's executor has several threads: a thread whose
    /// callback returned waits there on the executor's lock until its next
    /// `rcl_wait`, so the figure is not the callback's (play_launch #202).
    pub elapsed_max_us: Option<f64>,
    /// The most CPU time of a run and the executor's work before it, from the
    /// start of its wait: what `budget_us` is to hold (#280).
    pub cost_max_us: f64,
    pub budget_us: Option<f64>,
    /// Runs whose cost was more than `budget_us`: CPU time, so a wait on the
    /// executor's lock is no part of it.
    pub over_budget: u64,
    /// Runs in which the thread gave up the CPU by itself; `None` when the
    /// node's executor has several threads, where that cannot be told.
    pub blocked: Option<u64>,
    /// Topics that release a real-time callback and got more than one message in
    /// a run: the response-time analysis takes one (#393). Not seen: messages
    /// that another thread published, and rclcpp's intra-process ones.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub sent_several: Vec<SentSeveral>,
    /// Runs for a message whose place in its sender's order is known, and
    /// those of them that came after a later message's (`order.rs`).
    #[serde(skip_serializing_if = "is_zero")]
    pub order_judged: u64,
    #[serde(skip_serializing_if = "is_zero")]
    pub out_of_order: u64,
    /// Runs for a stamped message whose place was not known: its stamp was
    /// published twice or by nobody play_launch sees, or the run ended first.
    #[serde(skip_serializing_if = "is_zero")]
    pub order_unjudged: u64,
    /// Of those, from a sender that may be one play_launch no longer remembers.
    #[serde(skip_serializing_if = "is_zero")]
    pub order_forgotten: u64,
    /// Events of the run were lost, so its takes and publishes are not all known.
    #[serde(skip_serializing_if = "std::ops::Not::not")]
    pub order_lost: bool,
    /// The longest of those: elapsed and CPU time; `None` with `blocked`.
    pub blocked_longest_us: Option<f64>,
    pub blocked_longest_cpu_us: Option<f64>,
}

fn is_zero(n: &u64) -> bool {
    *n == 0
}

/// A topic a callback published more than one message on in a run.
#[derive(Debug, Clone, Default, PartialEq, Serialize)]
pub struct SentSeveral {
    pub topic: String,
    /// Runs in which it did.
    pub runs: u64,
    /// The most messages in one run.
    pub most: u32,
}

#[derive(Debug, Default)]
struct Totals {
    runs: u64,
    cpu_ns: u64,
    cpu_max: u64,
    cost_max: u64,
    elapsed_max: u64,
    over_budget: u64,
    blocked: u64,
    blocked_longest: (u64, u64),
    /// By topic hash: runs that sent several messages, and the most in one.
    several: BTreeMap<u64, (u64, u32)>,
}

#[derive(Debug, Default)]
pub(super) struct JobBook {
    by_callback: HashMap<(usize, u64, u8), Totals>,
    /// Wake-ups of each ring's process that ran no callback.
    empty: HashMap<usize, Totals>,
    /// Rings whose process has an executor with several threads.
    shared: HashSet<usize>,
    /// The last messages of each thread since a callback of it ended: topic
    /// hash and time.
    sent: HashMap<(usize, u32), VecDeque<(u64, u64)>>,
}

/// What an rcl id in an event stands for.
#[derive(Debug, Clone, Default)]
pub(super) struct Entity {
    /// The process's model key.
    pub member: String,
    /// The node that created it.
    pub node: Option<String>,
    /// Its topic or service.
    pub name: Option<String>,
    /// Of a subscription: whether it took messages in the order sent.
    pub order: super::order::Order,
}

/// The real-time node a callback belongs to. A process with one node is known
/// by its model key, whatever the node calls itself; in a container the node
/// that created the entity decides, and a timer's is not known.
fn node_of(
    expected: &HashMap<String, Option<u64>>,
    member: &str,
    owner: Option<&String>,
) -> Option<(String, Option<u64>)> {
    if let Some(o) = owner
        && let Some(b) = expected.get(o)
    {
        return Some((o.clone(), *b));
    }
    expected.get(member).map(|b| (member.to_string(), *b))
}

/// The name of a topic that releases a real-time callback.
fn releasing(topics: &HashMap<u64, String>, hash: u64) -> Option<String> {
    let name = topics.get(&hash)?;
    RELEASING.get()?.contains(name).then(|| name.clone())
}

impl JobBook {
    /// `node` created the entity that started the callback, when known.
    pub(super) fn observe(
        &mut self,
        ring: usize,
        member: &str,
        node: Option<&String>,
        e: &InterceptionEvent,
    ) {
        let budget = EXPECTED
            .get()
            .and_then(|x| node_of(x, member, node))
            .and_then(|n| n.1);
        self.add(ring, e, budget);
    }

    /// A thread of `ring` published a message.
    pub(super) fn published(&mut self, ring: usize, e: &InterceptionEvent) {
        let sent = self.sent.entry((ring, e.tid)).or_default();
        // A thread that runs no callback never clears them.
        if sent.len() == SENT_KEPT {
            sent.pop_front();
        }
        sent.push_back((e.topic_hash, e.monotonic_ns));
    }

    /// An executor of `ring` woke up and waits again, with no callback (#280).
    pub(super) fn woken_for_nothing(&mut self, ring: usize, e: &InterceptionEvent) {
        let t = self.empty.entry(ring).or_default();
        t.runs += 1;
        t.cpu_ns += e.cpu_ns;
        t.cpu_max = t.cpu_max.max(e.cpu_ns);
    }

    fn add(&mut self, ring: usize, e: &InterceptionEvent, budget: Option<u64>) {
        let elapsed = e.topic_hash;
        let start = e.monotonic_ns.saturating_sub(elapsed);
        let mut each: BTreeMap<u64, u32> = BTreeMap::new();
        for (topic, at) in self.sent.entry((ring, e.tid)).or_default().drain(..) {
            if at >= start {
                *each.entry(topic).or_default() += 1;
            }
        }
        let t = self
            .by_callback
            .entry((ring, e.handle, e._pad[0]))
            .or_default();
        t.runs += 1;
        t.cpu_ns += e.cpu_ns;
        t.cpu_max = t.cpu_max.max(e.cpu_ns);
        t.elapsed_max = t.elapsed_max.max(elapsed);
        let cost = e.cpu_ns + u64::from(e.stamp_nanosec);
        t.cost_max = t.cost_max.max(cost);
        t.over_budget += u64::from(budget.is_some_and(|b| cost > b));
        for (topic, n) in each.into_iter().filter(|(_, n)| *n > 1) {
            let (runs, most) = t.several.entry(topic).or_default();
            *runs += 1;
            *most = n.max(*most);
        }
        if e.stamp_sec > 0 {
            t.blocked += 1;
            t.blocked_longest = t.blocked_longest.max((elapsed, e.cpu_ns));
        }
        if e._pad[1] != 0 {
            self.shared.insert(ring);
        }
    }

    fn rows(
        &self,
        expected: &HashMap<String, Option<u64>>,
        entity: &dyn Fn(usize, u64) -> Entity,
        releasing: &dyn Fn(u64) -> Option<String>,
    ) -> Vec<CallbackUse> {
        let us = |ns: u64| ns as f64 / 1e3;
        let mut out: Vec<CallbackUse> = self
            .by_callback
            .iter()
            .filter_map(|(&(ring, id, trigger), t)| {
                let e = entity(ring, id);
                let (node, budget) = node_of(expected, &e.member, e.node.as_ref())?;
                let name = e.name.as_deref().unwrap_or("(unknown)");
                let callback = match Trigger::from_byte(trigger)? {
                    Trigger::Message => format!("message on {name}"),
                    Trigger::Timer => "timer".into(),
                    Trigger::Request => format!("request on {name}"),
                    Trigger::Response => format!("response from {name}"),
                };
                // Wall time in a process with several executor threads holds
                // the wait on the executor's lock (play_launch #202).
                let own = !self.shared.contains(&ring);
                Some(CallbackUse {
                    node,
                    callback,
                    runs: t.runs,
                    cpu_mean_us: us(t.cpu_ns) / t.runs as f64,
                    cpu_max_us: us(t.cpu_max),
                    elapsed_max_us: own.then(|| us(t.elapsed_max)),
                    cost_max_us: us(t.cost_max),
                    budget_us: budget.map(us),
                    over_budget: t.over_budget,
                    sent_several: t
                        .several
                        .iter()
                        .filter_map(|(&topic, &(runs, most))| {
                            let topic = releasing(topic)?;
                            Some(SentSeveral { topic, runs, most })
                        })
                        .collect(),
                    order_judged: e.order.judged,
                    out_of_order: e.order.out,
                    order_unjudged: e.order.unjudged,
                    order_forgotten: e.order.forgotten,
                    order_lost: e.order.lost,
                    blocked: own.then_some(t.blocked),
                    blocked_longest_us: own.then(|| us(t.blocked_longest.0)),
                    blocked_longest_cpu_us: own.then(|| us(t.blocked_longest.1)),
                })
            })
            .collect();
        // By process: in a container no node of it is to blame.
        out.extend(self.empty.iter().filter_map(|(&ring, t)| {
            let member = entity(ring, 0).member;
            let own = expected.contains_key(&member);
            let holds = || {
                self.by_callback.keys().any(|&(r, id, _)| {
                    let e = entity(r, id);
                    r == ring && node_of(expected, &e.member, e.node.as_ref()).is_some()
                })
            };
            (own || holds()).then(|| CallbackUse {
                node: member,
                callback: NOTHING.into(),
                runs: t.runs,
                cpu_mean_us: us(t.cpu_ns) / t.runs as f64,
                cpu_max_us: us(t.cpu_max),
                cost_max_us: us(t.cpu_max),
                ..Default::default()
            })
        }));
        out.sort_by(|a, b| {
            (&a.node, &a.callback)
                .cmp(&(&b.node, &b.callback))
                .then(b.runs.cmp(&a.runs))
        });
        out
    }

    /// Once a second, for the Health page. `topics`: names by hash.
    pub(super) fn publish(
        &self,
        entity: &dyn Fn(usize, u64) -> Entity,
        topics: &HashMap<u64, String>,
    ) {
        if let Some(expected) = EXPECTED.get()
            && !self.by_callback.is_empty()
        {
            *ROWS.lock().unwrap() = self.rows(expected, entity, &|t| releasing(topics, t));
        }
    }

    pub(super) fn write(
        &self,
        dir: &Path,
        entity: &dyn Fn(usize, u64) -> Entity,
        topics: &HashMap<u64, String>,
    ) -> eyre::Result<()> {
        if let Some(expected) = EXPECTED.get()
            && !self.by_callback.is_empty()
        {
            let rows = self.rows(expected, entity, &|t| releasing(topics, t));
            std::fs::write(dir.join(FILE_NAME), serde_json::to_vec_pretty(&rows)?)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::interception::EventKind;

    fn job(
        id: u64,
        trigger: u8,
        cpu: u64,
        elapsed: u64,
        gave_up: i32,
        shared: u8,
    ) -> InterceptionEvent {
        InterceptionEvent {
            kind: EventKind::JobEnd,
            _pad: [trigger, shared, 0],
            topic_hash: elapsed,
            stamp_sec: gave_up,
            stamp_nanosec: 0,
            handle: id,
            monotonic_ns: 1,
            cpu_ns: cpu,
            tid: 1,
            payload_bytes: 0,
        }
    }

    /// #393: messages count for the run they were published in, by thread and
    /// by topic, and only on topics that release a real-time callback.
    #[test]
    fn several_messages_in_one_run_are_counted() {
        let expected = HashMap::from([("/n".to_string(), None)]);
        let entity = |_: usize, _: u64| Entity {
            member: "/n".into(),
            ..Default::default()
        };
        let topics = |h: u64| (h != 99).then(|| format!("/t{h}"));
        let sent = |tid, topic_hash, at| InterceptionEvent {
            kind: EventKind::Publish,
            topic_hash,
            tid,
            monotonic_ns: at,
            ..job(0, 0, 0, 0, 0, 0)
        };
        let ends = |at, elapsed| InterceptionEvent {
            monotonic_ns: at,
            ..job(7, 2, 1, elapsed, 0, 0)
        };
        let mut b = JobBook::default();
        // Before the thread's first callback, as a node starts.
        b.published(0, &sent(1, 5, 10));
        b.published(0, &sent(1, 5, 20));
        b.add(0, &ends(100, 50), None);
        // Between callbacks, then one message on each of two topics.
        b.published(0, &sent(1, 5, 110));
        b.published(0, &sent(1, 5, 160));
        b.published(0, &sent(1, 6, 170));
        b.add(0, &ends(200, 50), None);
        assert_eq!(b.rows(&expected, &entity, &topics)[0].sent_several, []);
        // Another thread's message is not this callback's.
        b.published(0, &sent(1, 5, 260));
        b.published(0, &sent(2, 5, 265));
        b.add(0, &ends(300, 50), None);
        assert_eq!(b.rows(&expected, &entity, &topics)[0].sent_several, []);
        // Three, then two, and a topic nothing real-time reads.
        for at in [360, 370, 380] {
            b.published(0, &sent(1, 5, at));
            b.published(0, &sent(1, 99, at));
        }
        b.add(0, &ends(400, 50), None);
        b.published(0, &sent(1, 5, 460));
        b.published(0, &sent(1, 5, 470));
        b.add(0, &ends(500, 50), None);
        let rows = b.rows(&expected, &entity, &topics);
        assert_eq!(rows[0].runs, 5);
        assert_eq!(
            rows[0].sent_several,
            [SentSeveral {
                topic: "/t5".into(),
                runs: 2,
                most: 3
            }]
        );
    }

    #[test]
    fn only_a_real_time_nodes_callbacks_are_listed_under_its_name() {
        let expected = HashMap::from([("/c/a".to_string(), Some(5_000)), ("/n".into(), None)]);
        let entity = |ring: usize, id: u64| Entity {
            member: ["/c", "/n"][ring].into(),
            node: match id {
                7 => Some("/c/a".into()),
                8 => Some("/c/b".into()),
                _ => None,
            },
            name: Some("/scan".into()),
            order: Default::default(),
        };
        let mut b = JobBook::default();
        b.add(0, &job(7, 1, 4_000, 4_000, 0, 0), Some(5_000));
        b.add(0, &job(7, 1, 6_000, 90_000, 2, 0), Some(5_000));
        // Not real-time, and a timer whose node is unknown.
        b.add(0, &job(8, 1, 1, 1, 0, 0), None);
        b.add(0, &job(9, 2, 1, 1, 0, 0), None);
        // A plain node: its timer is its own; several threads.
        b.add(1, &job(9, 2, 1_000, 2_000, 1, 1), None);
        // #280: a wake-up with no callback is listed under its process, and
        // is no run of any callback.
        for cpu in [3_000, 9_000] {
            b.woken_for_nothing(0, &job(0, 0, cpu, 0, 0, 0));
        }
        let mut rows = b.rows(&expected, &entity, &|_| None);
        assert_eq!(rows.len(), 3, "{rows:?}");
        let empty = rows.remove(0);
        assert_eq!((&empty.node[..], &empty.callback[..]), ("/c", NOTHING));
        assert_eq!((empty.runs, empty.cost_max_us), (2, 9.0));
        assert_eq!(
            (&rows[0].node[..], &rows[0].callback[..]),
            ("/c/a", "message on /scan")
        );
        assert_eq!(
            (rows[0].runs, rows[0].over_budget, rows[0].blocked),
            (2, 1, Some(1))
        );
        assert_eq!(
            (rows[0].cpu_max_us, rows[0].blocked_longest_us),
            (6.0, Some(90.0))
        );
        assert_eq!(rows[0].elapsed_max_us, Some(90.0));
        // Several threads: no wall-time figure, which holds the wait on the
        // executor's lock; the CPU time stays.
        assert_eq!(
            (
                &rows[1].callback[..],
                rows[1].blocked,
                rows[1].elapsed_max_us,
                rows[1].blocked_longest_us,
                rows[1].cpu_max_us
            ),
            ("timer", None, None, None, 1.0)
        );
    }
}
