//! RCL interception consumer — reads events from SPSC ring buffers shared with
//! child processes via LD_PRELOAD'd `libplay_launch_interception.so`.
//!
//! This module handles the play_launch (parent) side:
//! - Creating shared memory ring buffers + eventfds per child process
//! - Injecting `LD_PRELOAD` and fd env vars into spawned commands
//! - Polling ring buffers for `InterceptionEvent`s
//! - Aggregating frontier state and message statistics
//! - Writing summary files on shutdown

pub(crate) mod calls;
pub(crate) mod chains;
pub(crate) mod discovery;
pub(crate) mod endpoint_stats;
pub mod fields;
pub(crate) mod intra;
pub mod jobs;
mod latency;
pub(crate) mod live;
pub mod locks;
pub mod monitor;
mod order;
pub mod run_phase;
pub mod sample;
mod tf;
pub use calls::{CallSnapshot, ClientRow, ServerRow};
pub use chains::{
    CHAINS_FORMAT, Chain, ChainPath, ChainSnapshot, Hop, SampledEdge, TopicAge, TriggeredEdge,
};
pub(crate) use endpoint_stats::Direction;
pub use endpoint_stats::{LifecycleMark, StartupMark};
pub use live::{ClockStatus, EntitySnapshot};
pub use tf::{TfEdgeView, TfSnapshot};
pub mod measure;
pub mod trace;

use crate::cli::config::InterceptionSettings;
use eyre::Context;
use serde::Serialize;
use std::{
    collections::HashMap,
    os::fd::RawFd,
    path::{Path, PathBuf},
};
use tracing::{debug, info, trace, warn};

// ---------------------------------------------------------------------------
// InterceptionEvent — must match the #[repr(C)] layout in the .so
// ---------------------------------------------------------------------------

/// Event kind discriminator (matches play_launch_interception::event::EventKind).
/// Variants are set via `#[repr(u8)]` from shared memory, not constructed by Rust code.
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(dead_code)]
pub enum EventKind {
    PublisherInit = 0,
    SubscriptionInit = 1,
    Publish = 2,
    Take = 3,
    /// Phase 36.2: rmw_create_publisher event with parsed QoS profile.
    /// Field overload: `_pad[0]` = reliability, `_pad[1]` = durability,
    /// `_pad[2]` = history, `stamp_sec` = liveliness, `stamp_nanosec`
    /// = depth, `handle` = rmw_publisher_t*, `topic_hash` = topic FQN
    /// hash.
    QosDeclaredPub = 4,
    /// Phase 36.2: rmw_create_subscription event with parsed QoS profile.
    /// Same field overload as `QosDeclaredPub`.
    QosDeclaredSub = 5,
    /// Phase 36 DDS events: publisher's offered QoS was incompatible.
    OfferedQosIncompatible = 6,
    /// Phase 36 DDS events: subscription's requested QoS was incompatible.
    RequestedQosIncompatible = 7,
    /// Phase 36 DDS events: publisher missed offered deadline.
    OfferedDeadlineMissed = 8,
    /// Phase 36 DDS events: subscription missed requested deadline.
    RequestedDeadlineMissed = 9,
    /// Phase 36 DDS events: publisher's liveliness lost.
    LivelinessLost = 10,
    /// Phase 36 DDS events: subscription saw liveliness change.
    LivelinessChanged = 11,
    /// Phase 36 DDS events: subscription lost message(s).
    MessageLost = 12,
    /// Phase 36 polish: chunk of a topic FQN string. `_pad[0]` =
    /// chunk_idx, `_pad[1]` = total_chunks, `_pad[2]` = byte_count,
    /// `topic_hash` = FQN hash, four numeric fields reinterpreted as
    /// 24 raw payload bytes (see `event::topic_name_chunk`).
    TopicNameDeclared = 13,
    /// Phase 36 polish: chunk of a runtime msg-type identity string
    /// (`"pkg/msg/Name"`), keyed by `topic_hash`. Same chunk encoding
    /// as `TopicNameDeclared`.
    TypeNameDeclared = 14,
    /// Phase 42.0: periodic, best-effort report of this process's
    /// cumulative SPSC ring-overflow drop count (i.e. how many times a
    /// producer's `push()` returned `Err(Full)` since process start).
    /// Field overload: `monotonic_ns` = cumulative dropped-event count
    /// (NOT a timestamp), `topic_hash` = 0 (sentinel, not a real
    /// topic). Emitted opportunistically by the `.so` whenever a push
    /// succeeds and the drop count has changed since the last report —
    /// so it can itself be dropped under sustained overflow and is not
    /// guaranteed delivery. See `docs/roadmap/phase-29-rcl_interception.md`
    /// ("Drop counters") for the full design + caveats.
    RingOverflowReport = 15,
    /// Frontier-side publish notification, emitted by `FrontierPlugin`
    /// only when its per-topic stamp frontier advances. Distinct from
    /// `Publish` (`StatsPlugin`'s unconditional per-message event) so
    /// this consumer doesn't count both plugins' events toward
    /// `stats.pub_count` — see
    /// `play_launch_interception::event::EventKind::FrontierPublish`
    /// for the full rationale (fixes the stamped-topic 2x rate bug).
    FrontierPublish = 16,
    /// `play_launch_interception::event::EventKind::EndpointOwner`:
    /// `handle` = rcl endpoint handle, `topic_hash` = hash of the FQN of the
    /// node that created it. Precedes that endpoint's init event.
    EndpointOwner = 17,
    /// A chunk of a node FQN, keyed by its hash. `TopicNameDeclared`'s
    /// encoding, kept out of the topic-name catalog.
    NodeNameDeclared = 18,
    /// `play_launch_interception::event::EventKind::EndpointQos`: the QoS an
    /// endpoint actually got, keyed like the stats (see `live::Qos`).
    EndpointQos = 19,
    /// `play_launch_interception::event::EventKind::TfEdge`: one TF edge as
    /// one publisher sends it, at most once a second (see `tf.rs`).
    TfEdge = 20,
    /// A chunk of "parent\nchild" for `TfEdge`'s pair hash.
    TfFramesDeclared = 21,
    /// A lifecycle node's `TransitionEvent`: `_pad[0]` start state,
    /// `_pad[1]` goal state (2 inactive, 3 active).
    LifecycleTransition = 22,
    /// Phase 95 (`play_launch_interception::event::EventKind`): a service
    /// client was created. `handle` = client id, `topic_hash` = service
    /// hash, `cpu_ns` = node hash.
    ServiceClientInit = 23,
    /// A service server was created; as `ServiceClientInit`.
    ServiceServerInit = 24,
    /// A request was sent: `cpu_ns` = sequence number.
    ServiceRequestSent = 25,
    /// A request was taken: `cpu_ns` = sequence number, `stamp_*` = source
    /// timestamp (0/0 = none), `tid` << 32 | `payload_bytes` = writer GUID
    /// hash.
    ServiceRequestTaken = 26,
    /// A response was sent; as `ServiceRequestTaken` without a stamp.
    ServiceResponseSent = 27,
    /// A response was taken; as `ServiceRequestTaken`.
    ServiceResponseTaken = 28,
    /// Phase 102 M0: one declared field of a published message
    /// (`fields`). `handle` = publisher id, `_pad[0]` = the field's index,
    /// `_pad[1]` = its encoding, `cpu_ns` = the value's bits.
    FieldValue = 29,
    /// One callback ended (`jobs`): `handle` = what started it, `_pad[0]` =
    /// `jobs::Trigger`, `_pad[1]` = 1 with a multi-threaded executor,
    /// `topic_hash` = elapsed ns, `cpu_ns` = CPU ns, `stamp_sec` = times its
    /// thread left the CPU by itself, `stamp_nanosec` = times preempted,
    /// `_pad[2]` = 1 when `payload_bytes` is a timer tick's lateness in us.
    JobEnd = 30,
    /// A node's first spin (rlm register K36): a wait set held one of the
    /// node's own handles for the first time. `topic_hash` = the node's
    /// hash, as `EndpointOwner` carries it; `_pad[0]` = 1 in a Python
    /// (rclpy) process.
    FirstSpin = 31,
    /// How long a lock was held (play_launch #124, `locks.rs`): one per lock
    /// a second. `handle` = the lock, `topic_hash` = its longest hold
    /// since the last in wall ns, `cpu_ns` = in CPU ns, `tid` = the longest's
    /// call site, `payload_bytes` = the ms since the last, `stamp_sec` = holds since the last,
    /// `stamp_nanosec` = of them off the CPU, `_pad` = library, kind, and 1
    /// for a count of holds no slot was left for.
    LockHolds = 32,
    /// A chunk of a lock call site's name, keyed by the site's number in its
    /// process.
    LockSite = 33,
    /// An executor woke up and waits again with no callback in between
    /// (`jobs`, #280): `cpu_ns` = the CPU time that took.
    EmptyWake = 34,
    /// An intra-process subscription bound through rclcpp's tracepoints
    /// (#364): `handle` = its rcl subscription, `topic_hash` = its topic,
    /// `stamp_nanosec` = 1 when its guard condition was seen too.
    IntraBind = 35,
    /// A message provided to that subscription's intra-process buffer.
    IntraEnqueue = 36,
    /// That subscription's callback started on an intra-process message.
    IntraTake = 37,
    /// The `IntraEnqueue` at `(stamp_sec << 32) | stamp_nanosec` was the
    /// buffer's own re-trigger, not a message.
    IntraWithdraw = 38,
}

/// Interception event (56 bytes, matches play_launch_interception::event::InterceptionEvent).
///
/// This is a private ABI: the `.so` and this binary ship together, so the
/// struct can grow when there is something worth carrying. It grew from 40
/// bytes in Phase 58 W2 to add `cpu_ns` + `tid`.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct InterceptionEvent {
    pub kind: EventKind,
    pub _pad: [u8; 3],
    pub topic_hash: u64,
    pub stamp_sec: i32,
    pub stamp_nanosec: u32,
    pub handle: u64,
    pub monotonic_ns: u64,
    /// `CLOCK_THREAD_CPUTIME_ID` at the hook, nanoseconds. Nonzero only for
    /// `Publish`/`Take`. Differenced across a path it gives execution cost —
    /// what `budget_us` means — where a `monotonic_ns` difference would give
    /// response time and include preemption (Phase 58 W2).
    pub cpu_ns: u64,
    /// Producing thread (`gettid`), 0 when no CPU reading was taken.
    /// `cpu_ns` is per-thread, so a delta is only meaningful within one tid.
    pub tid: u32,
    /// Serialized size of this message in bytes, on `Publish` / `Take` only.
    /// 0 means not measured: the serialized paths report every message's
    /// size, a typed message is serialized only when its endpoint is due a
    /// size sample (once a second by default), so most typed events carry 0.
    pub payload_bytes: u32,
}

const _: () = assert!(size_of::<InterceptionEvent>() == 56);

// ---------------------------------------------------------------------------
// Per-child consumer
// ---------------------------------------------------------------------------

/// Holds the consumer side of a shared memory ring buffer for one child process.
pub struct ChildConsumer {
    /// Which node's ring this is.
    ///
    /// Events carry no PID — each child gets its own ring, so the owner is
    /// only knowable here, at setup. Without it a trace cannot say WHICH node
    /// published, which is most of what makes a timeline readable.
    pub node_name: String,
    pub consumer: spsc_shm::Consumer<InterceptionEvent>,
    /// eventfd for async wakeup (not yet used — using timer-based polling).
    #[allow(dead_code)]
    pub event_fd: RawFd,
    /// shm fd (kept open for the child to inherit).
    pub shm_fd: RawFd,
}

// ---------------------------------------------------------------------------
// .so resolution
// ---------------------------------------------------------------------------

/// What to say when [`find_interception_so`] finds nothing.
pub fn so_not_found() -> String {
    format!(
        "libplay_launch_interception.so was not found ({})",
        crate::util::preload_library::not_found(
            "PLAY_LAUNCH_INTERCEPTION_SO",
            "just build-interception"
        )
    )
}

/// Try to find `libplay_launch_interception.so`; `PLAY_LAUNCH_INTERCEPTION_SO`
/// names it. Search order: [`crate::util::preload_library::find`].
pub fn find_interception_so() -> Option<PathBuf> {
    crate::util::preload_library::find(
        "PLAY_LAUNCH_INTERCEPTION_SO",
        "libplay_launch_interception.so",
        "play_launch_interception",
    )
}

// ---------------------------------------------------------------------------
// Setup: create ring buffer fds and inject env vars
// ---------------------------------------------------------------------------

/// Create a shared memory ring buffer + eventfd for a child process and inject
/// the necessary env vars into the command's environment.
///
/// Returns a `ChildConsumer` that the `InterceptionListener` will poll.
pub fn setup_child_interception(
    node_name: &str,
    env: &mut HashMap<String, String>,
    so_path: &Path,
    config: &InterceptionSettings,
    allowlist_path: Option<&Path>,
    identity_path: Option<&Path>,
) -> eyre::Result<ChildConsumer> {
    let (shm_fd, event_fd) =
        spsc_shm::create::<InterceptionEvent>(config.ring_capacity).wrap_err("spsc_shm::create")?;

    // Clear FD_CLOEXEC so fds survive exec
    unsafe {
        libc::fcntl(shm_fd, libc::F_SETFD, 0);
        libc::fcntl(event_fd, libc::F_SETFD, 0);
    }

    // Create consumer (parent side) — mmap the shared memory
    let consumer = unsafe { spsc_shm::Consumer::<InterceptionEvent>::from_raw_fd(shm_fd) }
        .wrap_err("Consumer::from_raw_fd")?;

    // Inject env vars
    env.insert("LD_PRELOAD".to_string(), so_path.display().to_string());
    env.insert(
        "PLAY_LAUNCH_INTERCEPTION_SHM_FD".to_string(),
        shm_fd.to_string(),
    );
    env.insert(
        "PLAY_LAUNCH_INTERCEPTION_EVENT_FD".to_string(),
        event_fd.to_string(),
    );

    // Issue #0017 — let the child report the node name it actually registers.
    // The model key is passed alongside because that is the half play_launch
    // owns: joining by PID alone breaks for a container process hosting
    // several nodes.
    if let Some(path) = identity_path {
        env.insert(
            "PLAY_LAUNCH_INTERCEPTION_IDENTITY_FILE".to_string(),
            path.display().to_string(),
        );
        env.insert(
            "PLAY_LAUNCH_INTERCEPTION_MEMBER".to_string(),
            node_name.to_string(),
        );
        // The endpoint sink is a sibling of the identity sink, in the same
        // run's `interception/` directory, and shares its member name. It is
        // derived from that path rather than threaded separately because the
        // two answer halves of the same question -- what this process is, and
        // what it wired -- and `identity_path` being `Some` is already the
        // proof that the directory exists.
        env.insert(
            "PLAY_LAUNCH_INTERCEPTION_ENDPOINT_FILE".to_string(),
            path.with_file_name("endpoints.tsv").display().to_string(),
        );
    }

    // Phase 102 M0: the declared fields this run reads, numbered by their
    // position in this one list.
    if !config.declared_fields.is_empty() {
        env.insert(
            fields::ENV.to_string(),
            fields::env_value(&config.declared_fields),
        );
    }

    // Phase 36.7: when blocking is enabled, inject the allowlist path
    // and the block flag. Children's `rcl_publisher_init` /
    // `rcl_subscription_init` hooks refuse topics not in the file.
    if let Some(path) = allowlist_path {
        env.insert(
            "PLAY_LAUNCH_INTERCEPTION_GRAPH_FILE".to_string(),
            path.display().to_string(),
        );
        env.insert(
            "PLAY_LAUNCH_INTERCEPTION_BLOCK_GRAPH".to_string(),
            "1".to_string(),
        );
    }

    Ok(ChildConsumer {
        node_name: node_name.to_string(),
        consumer,
        event_fd,
        shm_fd,
    })
}

// ---------------------------------------------------------------------------
// Aggregation state
// ---------------------------------------------------------------------------

#[derive(Debug, Default, Serialize)]
struct FrontierState {
    pub stamp_sec: i32,
    pub stamp_nanosec: u32,
    pub event_count: u64,
}

#[derive(Debug, Default, Serialize)]
struct TopicStats {
    pub pub_count: u64,
    pub take_count: u64,
    pub first_monotonic_ns: u64,
    pub last_monotonic_ns: u64,
}

// ---------------------------------------------------------------------------
// Topic name / type reassembly (Phase 42.0)
// ---------------------------------------------------------------------------

/// In-flight reassembly state for a multi-chunk string announcement
/// (`TopicNameDeclared` / `TypeNameDeclared`). The `.so` splits long
/// strings into 24-byte chunks (see `EventKind::TopicNameDeclared`);
/// this buffers them per `topic_hash` until all chunks arrive.
///
/// Shared between this module (frontier/stats name catalog) and
/// `runtime_enforcement::RuleEngine` (graph-deviation messages +
/// `discovered_topic_types.tsv`) since both decode the same wire
/// chunk format independently.
#[derive(Debug)]
pub(crate) struct TopicNameAssembly {
    pub(crate) total: u8,
    parts: Vec<Option<Vec<u8>>>,
}

impl TopicNameAssembly {
    pub(crate) fn new(total: u8) -> Self {
        Self {
            total,
            parts: vec![None; total as usize],
        }
    }

    pub(crate) fn add(&mut self, idx: u8, bytes: &[u8]) {
        if (idx as usize) < self.parts.len() && self.parts[idx as usize].is_none() {
            self.parts[idx as usize] = Some(bytes.to_vec());
        }
    }

    pub(crate) fn assembled(&self) -> Option<String> {
        if self.parts.iter().any(|p| p.is_none()) {
            return None;
        }
        let mut out = Vec::with_capacity(self.total as usize * 24);
        for bytes in self.parts.iter().flatten() {
            out.extend_from_slice(bytes);
        }
        String::from_utf8(out).ok()
    }
}

/// Mirror of `play_launch_interception::event::InterceptionEvent::decode_topic_name_chunk`
/// — the .so and play_launch are separate crates so the binary-level
/// layout is shared but the helper isn't reachable. Both sides use
/// host-native byte order so a direct copy of the numeric fields is
/// safe.
#[inline]
pub(crate) fn decode_topic_name_chunk(event: &InterceptionEvent) -> (u8, u8, usize, [u8; 24]) {
    let mut buf = [0u8; 24];
    buf[0..4].copy_from_slice(&event.stamp_sec.to_ne_bytes());
    buf[4..8].copy_from_slice(&event.stamp_nanosec.to_ne_bytes());
    buf[8..16].copy_from_slice(&event.handle.to_ne_bytes());
    buf[16..24].copy_from_slice(&event.monotonic_ns.to_ne_bytes());
    (event._pad[0], event._pad[1], event._pad[2] as usize, buf)
}

/// Accumulates `topic_hash -> name` (and `topic_hash -> msg type`) maps
/// from `TopicNameDeclared` / `TypeNameDeclared` chunk events, for
/// inclusion in `frontier_summary.json` / `stats_summary.json`.
///
/// Kept separate from `RuleEngine::discovered_names` /
/// `discovered_types` (`runtime_enforcement/mod.rs`) — that map only
/// exists when a `RuleEngine` is instantiated (contracts/manifest
/// audit, Phase 36/40), whereas this one is always populated whenever
/// interception is enabled, regardless of whether contracts are in
/// use. This is precisely the gap identified in
/// `.superpowers/sdd/p42-infra-readiness.md` capability 4: previously
/// the only way to resolve a topic hash to a name was the RuleEngine's
/// incidental `discovered_topic_types.tsv` side effect.
#[derive(Debug, Default)]
struct NameCatalog {
    names: HashMap<u64, String>,
    types: HashMap<u64, String>,
    name_chunks: HashMap<u64, TopicNameAssembly>,
    type_chunks: HashMap<u64, TopicNameAssembly>,
}

impl NameCatalog {
    /// Topic name for a hash, once its chunked declaration has assembled.
    ///
    /// Returns `None` early in a run: names arrive as multi-event chunks, so
    /// the first publishes on a topic are seen before its name is. The trace
    /// falls back to `topic#<hash>` for those rather than dropping them.
    fn name_of(&self, hash: u64) -> Option<&str> {
        self.names.get(&hash).map(String::as_str)
    }

    fn observe(&mut self, event: &InterceptionEvent) {
        match event.kind {
            EventKind::TopicNameDeclared => {
                let (idx, total, n, buf) = decode_topic_name_chunk(event);
                let entry = self
                    .name_chunks
                    .entry(event.topic_hash)
                    .or_insert_with(|| TopicNameAssembly::new(total.max(1)));
                entry.add(idx, &buf[..n]);
                if let Some(name) = entry.assembled() {
                    self.names.entry(event.topic_hash).or_insert(name);
                    self.name_chunks.remove(&event.topic_hash);
                }
            }
            EventKind::TypeNameDeclared => {
                let (idx, total, n, buf) = decode_topic_name_chunk(event);
                let entry = self
                    .type_chunks
                    .entry(event.topic_hash)
                    .or_insert_with(|| TopicNameAssembly::new(total.max(1)));
                entry.add(idx, &buf[..n]);
                if let Some(ty) = entry.assembled() {
                    self.types.entry(event.topic_hash).or_insert(ty);
                    self.type_chunks.remove(&event.topic_hash);
                }
            }
            _ => {}
        }
    }
}

// ---------------------------------------------------------------------------
// events.jsonl — the per-message record `play_launch measure` reads
// ---------------------------------------------------------------------------

/// Whether `events.jsonl` is being written, switchable while the run goes.
///
/// Shared by the interception task, which opens and closes the file on its
/// 10 ms poll, and the web server, which flips it (`POST
/// /api/interception/events`). Off by default (`interception.events`): a line
/// per message is the most expensive thing interception does.
#[derive(Debug)]
pub struct EventsSwitch {
    wanted: std::sync::atomic::AtomicBool,
    /// Messages to record exist only with interception and `stats` on. When
    /// they do not, the switch reports that rather than accepting a request
    /// that could never produce a line.
    available: bool,
    /// Lines written so far this run, updated by the task.
    records: std::sync::atomic::AtomicU64,
}

impl EventsSwitch {
    pub fn new(initially_on: bool, available: bool) -> Self {
        Self {
            wanted: std::sync::atomic::AtomicBool::new(initially_on && available),
            available,
            records: std::sync::atomic::AtomicU64::new(0),
        }
    }

    pub fn available(&self) -> bool {
        self.available
    }

    pub fn is_on(&self) -> bool {
        self.wanted.load(std::sync::atomic::Ordering::Relaxed)
    }

    /// Ask for recording on or off. Returns `false`, changing nothing, when
    /// this run has no events to record.
    pub fn set(&self, on: bool) -> bool {
        if !self.available {
            return false;
        }
        self.wanted.store(on, std::sync::atomic::Ordering::Relaxed);
        true
    }

    pub fn records(&self) -> u64 {
        self.records.load(std::sync::atomic::Ordering::Relaxed)
    }
}

/// Streams every publish and take to `interception/events.jsonl`.
///
/// Written streaming rather than buffered-then-dumped: this is per-message
/// data, so a long run would otherwise hold the whole trace in memory, and a
/// run killed mid-flight would leave nothing at all. A truncated final line is
/// expected and the reader tolerates it.
///
/// Topic names arrive as multi-event chunks, so a topic's first messages are
/// recorded before its name is known. Name records are therefore emitted as
/// soon as each name assembles, and the reader builds its map from the whole
/// file before resolving anything.
struct EventLog {
    writer: std::io::BufWriter<std::fs::File>,
    /// Hashes whose name record has already been written.
    named: std::collections::HashSet<u64>,
    /// Hashes seen on a publish/take, so `finish` can flush names that
    /// assembled after the last message on that topic.
    seen: std::collections::HashSet<u64>,
    records: u64,
}

impl EventLog {
    /// Open `events.jsonl` for appending: recording switched off and on again
    /// continues the same file. Topic names are re-emitted as each topic's
    /// first message in the new segment arrives, so every segment is readable
    /// on its own.
    fn open(log_dir: &Path) -> eyre::Result<Self> {
        let dir = log_dir.join("interception");
        std::fs::create_dir_all(&dir)?;
        let file = std::fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(dir.join("events.jsonl"))
            .wrap_err("opening interception/events.jsonl")?;
        Ok(Self {
            writer: std::io::BufWriter::new(file),
            named: Default::default(),
            seen: Default::default(),
            records: 0,
        })
    }

    fn write_record(&mut self, record: &measure::Record) {
        use std::io::Write as _;
        // A failed write must not take down a run that is otherwise fine —
        // the cost of losing the measurement is a missing artifact, not a
        // failed launch. Reported once at `finish`.
        if let Ok(line) = serde_json::to_string(record)
            && writeln!(self.writer, "{line}").is_ok()
        {
            self.records += 1;
        }
    }

    fn observe(&mut self, node: &str, event: &InterceptionEvent, catalog: &NameCatalog) {
        let dir = match event.kind {
            EventKind::Publish => measure::Dir::Publish,
            EventKind::Take => measure::Dir::Take,
            // play_launch #105: a timer callback, so `measure` can cost a
            // timer-triggered path; #280: a message's, whose cost does not end
            // at its publish.
            EventKind::JobEnd
                if [measure::TIMER_TRIGGER, measure::MESSAGE_TRIGGER].contains(&event._pad[0]) =>
            {
                self.write_record(&measure::Record::Job(measure::JobRecord {
                    n: node.to_string(),
                    id: event.handle,
                    k: event._pad[0],
                    t: event.monotonic_ns,
                    e: event.topic_hash,
                    c: event.cpu_ns,
                    tid: event.tid,
                    l: (event._pad[2] == 1).then_some(event.payload_bytes),
                    w: Some(event.stamp_nanosec),
                }));
                return;
            }
            _ => return,
        };
        self.seen.insert(event.topic_hash);
        self.emit_name(event.topic_hash, catalog);
        self.write_record(&measure::Record::Event(measure::RunEvent {
            n: node.to_string(),
            d: dir,
            h: event.topic_hash,
            s: event.stamp_sec,
            ns: event.stamp_nanosec,
            t: event.monotonic_ns,
            c: event.cpu_ns,
            tid: event.tid,
        }));
    }

    fn emit_name(&mut self, hash: u64, catalog: &NameCatalog) {
        if self.named.contains(&hash) {
            return;
        }
        if let Some(name) = catalog.name_of(hash) {
            let record = measure::Record::TopicName {
                h: hash,
                n: name.to_string(),
            };
            self.named.insert(hash);
            self.write_record(&record);
        }
    }

    fn finish(mut self, catalog: &NameCatalog, log_dir: &Path, records_before: u64) {
        use std::io::Write as _;
        // Names that assembled after the last message on their topic would
        // otherwise never be written, leaving those events unattributable.
        for hash in self.seen.iter().copied().collect::<Vec<_>>() {
            self.emit_name(hash, catalog);
        }
        if let Err(e) = self.writer.flush() {
            warn!("Interception: events.jsonl flush failed: {e}");
            return;
        }
        info!(
            "Interception: {} message records written to {}",
            records_before + self.records,
            log_dir.join("interception/events.jsonl").display()
        );
    }
}

// ---------------------------------------------------------------------------
// Interception task
// ---------------------------------------------------------------------------

/// What the interception task shares with the web server while the run goes.
pub struct LiveHandles {
    /// Whether `events.jsonl` is being written.
    pub events_switch: std::sync::Arc<EventsSwitch>,
    /// Where the Entities page's 1 Hz snapshot goes; `None` when nothing
    /// reads it.
    pub entities: Option<tokio::sync::watch::Sender<std::sync::Arc<EntitySnapshot>>>,
    /// The run's phases, watched only while lock holds are measured.
    pub phases: Option<std::sync::Arc<run_phase::Phases>>,
}

/// A started monitor thread and what it sends.
pub struct Monitored {
    thread: std::thread::JoinHandle<monitor::Finished>,
    pub shared: std::sync::Arc<monitor::Shared>,
    events: std::sync::mpsc::Receiver<monitor::Forwarded>,
    /// The rule engine's verdicts and log lines, and what writes them.
    notes: Option<(
        std::sync::mpsc::Receiver<crate::runtime_enforcement::sink::Note>,
        crate::runtime_enforcement::sink::Writer,
    )>,
    /// The children's names, in the order of their rings.
    members: Vec<String>,
}

/// Start the thread that reads the children's rings (`monitor.rs`). With a
/// `rule_engine`, it judges every event (phase 36.3), and flags
/// `strict_violated` so the caller can end a strict run.
pub fn start_monitor(
    consumers: Vec<ChildConsumer>,
    mut rule_engine: Option<crate::runtime_enforcement::RuleEngine>,
    lifecycle_rx: Option<
        tokio::sync::mpsc::UnboundedReceiver<(String, crate::runtime_enforcement::LifecycleState)>,
    >,
    delay_bound: std::time::Duration,
) -> std::io::Result<Monitored> {
    let members = consumers.iter().map(|c| c.node_name.clone()).collect();
    let notes = rule_engine.as_mut().and_then(|re| re.divert());
    let shared = monitor::Shared::new(rule_engine.is_some(), delay_bound);
    let (monitor, events) =
        monitor::Monitor::new(consumers, rule_engine, lifecycle_rx, shared.clone());
    Ok(Monitored {
        thread: monitor.spawn()?,
        shared,
        events,
        notes,
        members,
    })
}

/// How often `monitor.json` is renewed, so a run that is killed has one.
const MONITOR_REPORT_NS: u64 = 5_000_000_000;

/// Run the interception task: count, record and write what the monitor thread
/// read, every 10 ms, and the summary files on shutdown.
pub async fn run_interception_task(
    monitored: Monitored,
    log_dir: PathBuf,
    config: InterceptionSettings,
    mut shutdown_signal: tokio::sync::watch::Receiver<bool>,
    live: LiveHandles,
) -> eyre::Result<()> {
    let LiveHandles {
        events_switch,
        entities,
        phases,
    } = live;
    let Monitored {
        thread,
        shared,
        events,
        mut notes,
        members,
    } = monitored;
    let interception_dir = log_dir.join("interception");
    debug!(
        "Interception task started ({} consumers, frontier={}, stats={})",
        members.len(),
        config.frontier,
        config.stats,
    );

    let mut frontiers: HashMap<u64, FrontierState> = HashMap::new();
    let mut stats: HashMap<u64, TopicStats> = HashMap::new();
    let mut names = NameCatalog::default();
    let mut endpoints = endpoint_stats::EndpointTracker::default();
    endpoints.locks.watch(phases.clone());
    let mut next_jobs_ns: u64 = 0;
    let mut next_report_ns: u64 = 0;
    // Phase 42.0: per-child (per-process) latest reported cumulative
    // drop count, keyed by index into `members`. `RingOverflowReport`
    // carries a cumulative-since-process-start count, so later reports
    // simply overwrite earlier ones for the same child; the final
    // events-dropped estimate is the sum across all children. This is
    // a lower bound (best-effort reports can themselves be dropped),
    // never an overestimate.
    let mut drop_counts: HashMap<usize, u64> = HashMap::new();
    let mut total_events: u64 = 0;
    let mut tracer = config.trace.then(trace::TraceRecorder::new);
    // Phase 58 W2. Publish/Take events come from StatsPlugin, so without
    // `stats` there is nothing to record; `events_switch` was built knowing
    // that. Opened and closed on the poll below as the switch moves.
    let mut next_snapshot_ns: u64 = 0;
    let mut event_log: Option<EventLog> = None;
    let mut records_before: u64 = 0;
    let mut events_failed = false;

    let poll_interval = tokio::time::Duration::from_millis(10);

    macro_rules! count {
        ($child_idx:expr, $event:expr, $tag:expr) => {{
            let (child_idx, event) = ($child_idx, &$event);
            let node = &members[child_idx];
            total_events += 1;
            // trace, not debug: one line per message, and the run log
            // records debug -- at debug this wrote ~8 GB a minute.
            trace!(
                "Interception event: kind={:?} topic_hash={:#x} stamp={}.{} handle={:#x} mono={}",
                event.kind,
                event.topic_hash,
                event.stamp_sec,
                event.stamp_nanosec,
                event.handle,
                event.monotonic_ns
            );
            process_event(event, &config, &mut frontiers, &mut stats);
            names.observe(event);
            endpoints.observe(child_idx, node, event);
            endpoints.order.observe(child_idx, event, $tag);
            if let Some(t) = tracer.as_mut() {
                t.observe(node, event, names.name_of(event.topic_hash));
            }
            if let Some(log) = event_log.as_mut() {
                log.observe(node, event, &names);
            }
            if event.kind == EventKind::RingOverflowReport {
                drop_counts.insert(child_idx, event.monotonic_ns);
            }
        }};
    }

    loop {
        tokio::select! {
            _ = tokio::time::sleep(poll_interval) => {
                sync_event_log(
                    &events_switch,
                    &mut event_log,
                    &mut records_before,
                    &mut events_failed,
                    &names,
                    &log_dir,
                );
                let drain_cost = crate::util::self_cost::section(
                    crate::util::self_cost::Subsystem::Interception,
                );
                write_notes(&mut notes);
                for read in events.try_iter().take(monitor::QUEUE) {
                    match read {
                        monitor::Forwarded::Event(child_idx, event, tag) => {
                            count!(child_idx as usize, event, tag);
                        }
                        monitor::Forwarded::Swept { began_ns, uncounted } => {
                            endpoints.order.swept(began_ns, uncounted);
                        }
                    }
                }
                endpoints.settle(crate::runtime_enforcement::monotonic_now_ns());
                endpoints
                    .locks
                    .settle(crate::runtime_enforcement::monotonic_now_ns());
                endpoints.calls.expire(crate::runtime_enforcement::monotonic_now_ns());
                if crate::runtime_enforcement::monotonic_now_ns() >= next_jobs_ns {
                    next_jobs_ns = crate::runtime_enforcement::monotonic_now_ns() + 1_000_000_000;
                    endpoints.publish_jobs(&members, &names.names);
                }
                drop(drain_cost);
                // The Entities page: one snapshot a second, built only while
                // the web server holds a receiver.
                if let Some(tx) = entities.as_ref() {
                    let now = crate::runtime_enforcement::monotonic_now_ns();
                    if now >= next_snapshot_ns && tx.receiver_count() > 0 {
                        let _cost = crate::util::self_cost::section(
                            crate::util::self_cost::Subsystem::Entities,
                        );
                        next_snapshot_ns = now + 1_000_000_000;
                        // Once a second, not per poll: until something
                        // publishes `/clock`, this scans every topic name.
                        if endpoints.clock_topic.is_none() {
                            endpoints.clock_topic = names
                                .names
                                .iter()
                                .find(|(_, n)| n.as_str() == "/clock")
                                .map(|(h, _)| *h);
                        }
                        let snap = endpoints.live_snapshot(
                            now,
                            &names.names,
                            &names.types,
                            drop_counts.values().sum(),
                        );
                        let _ = tx.send(std::sync::Arc::new(snap));
                    }
                }
                let now = crate::runtime_enforcement::monotonic_now_ns();
                if now >= next_report_ns {
                    next_report_ns = now + MONITOR_REPORT_NS;
                    let _ = shared.write(&interception_dir);
                }
            }
            _ = shutdown_signal.changed() => {
                if *shutdown_signal.borrow() {
                    if let Some(p) = &phases {
                        p.shutdown_began(crate::runtime_enforcement::monotonic_now_ns());
                    }
                    break;
                }
            }
        }
    }

    // The monitor reads what the rings still hold, then closes the queue.
    shared.stop();
    loop {
        match events.try_recv() {
            Ok(monitor::Forwarded::Event(child_idx, event, tag)) => {
                count!(child_idx as usize, event, tag)
            }
            Ok(monitor::Forwarded::Swept {
                began_ns,
                uncounted,
            }) => {
                endpoints.order.swept(began_ns, uncounted);
            }
            Err(std::sync::mpsc::TryRecvError::Empty) => {
                tokio::time::sleep(tokio::time::Duration::from_millis(1)).await;
            }
            Err(std::sync::mpsc::TryRecvError::Disconnected) => break,
        }
    }
    let (consumers, mut rule_engine) = match thread.join() {
        Ok(done) => (done.consumers, done.engine),
        Err(_) => {
            warn!(
                "Interception: the monitor thread failed; the contract was not judged to the end"
            );
            (Vec::new(), None)
        }
    };
    if let Err(e) = shared.write(&interception_dir) {
        warn!("Interception: {} not written: {e}", monitor::FILE_NAME);
    }
    // play_launch #142: whether a verdict's timing can be taken for granted.
    if let Some(d) = shared.detection() {
        if let Some(line) = d.summary() {
            warn!("Interception: {line}");
        }
        if let Ok(v) = serde_json::to_value(&d) {
            crate::util::run_log::record_detection(v);
        }
    }
    let uncounted = shared.uncounted();
    if uncounted > 0 {
        warn!(
            "Interception: {uncounted} of {} events were judged but are missing from the \
             statistics: play_launch got too little CPU time to count them",
            total_events + uncounted
        );
    }
    endpoints.settle(crate::runtime_enforcement::monotonic_now_ns());

    if let Some(re) = rule_engine.as_mut() {
        // Feedback loops are judged on the run's loop samples, once they
        // are all in (rlm docs/design/feedback-loops.md).
        if !endpoints.chains.is_empty() {
            let now = crate::runtime_enforcement::monotonic_now_ns();
            re.judge_loops(&endpoints.chains_snapshot(now, &names.names).loops, now);
        }
        // A node never seen to spin leaves its creation counts unverified
        // (register K36).
        re.judge_unspun(crate::runtime_enforcement::monotonic_now_ns());
        re.flush();
    }
    write_notes(&mut notes);

    // Close fds
    for child in &consumers {
        unsafe {
            libc::close(child.shm_fd);
            libc::close(child.event_fd);
        }
    }

    if let Some(log) = event_log.take() {
        log.finish(&names, &log_dir, records_before);
    }

    if let Err(e) = endpoints.write_jobs(&log_dir.join("interception"), &members, &names.names) {
        warn!("Interception: {} not written: {e:#}", jobs::FILE_NAME);
    }
    endpoints.locks.settle_all();
    let member_of = |ring: usize| members.get(ring).cloned().unwrap_or_default();
    match endpoints
        .locks
        .write(&log_dir.join("interception"), &member_of)
    {
        Ok(()) => {
            if let Some((steady, us, lib)) = endpoints.locks.largest() {
                let steady = match steady {
                    Some(us) => format!("{us:.1} us in steady state"),
                    None => "none seen in steady state".into(),
                };
                info!(
                    "Interception: the longest lock hold seen was {steady}, {us:.1} us over the \
                     whole run ({lib}); per lock and phase in interception/{}, the largest \
                     seen, not a bound",
                    locks::FILE_NAME
                );
            }
            let suspects = endpoints.locks.steady_suspects();
            if suspects > 0 {
                warn!(
                    "Interception: {suspects} lock(s) in interception/{} were held in steady \
                     state by code that records a node or an endpoint appearing or leaving: a \
                     graph change was counted as steady, so the steady figures of this run may \
                     be too high for a system without one",
                    locks::FILE_NAME
                );
            }
        }
        Err(e) => warn!("Interception: {} not written: {e:#}", locks::FILE_NAME),
    }

    // Declared fields (phase 102 M0): one row per field the model asked for.
    if !config.declared_fields.is_empty() {
        let rows = endpoints.fields.rows(&config.declared_fields);
        if let Err(e) = std::fs::create_dir_all(&interception_dir)
            .map_err(eyre::Report::from)
            .and_then(|()| fields::write(&interception_dir, &rows))
        {
            warn!("Interception: fields.json not written: {e:#}");
        }
    }

    // Per-endpoint stats. Needs `stats`: the counts come from StatsPlugin's
    // Publish/Take events. The run's end is read on the children's clock.
    if config.stats && !endpoints.is_empty() {
        let rows = endpoints.rows(
            crate::runtime_enforcement::monotonic_now_ns(),
            &names.names,
            &names.types,
        );
        if let Err(e) = std::fs::create_dir_all(&interception_dir)
            .map_err(eyre::Report::from)
            .and_then(|()| endpoint_stats::write(&interception_dir, &rows))
        {
            warn!("Interception: endpoint_stats.json not written: {e:#}");
        }
        // Discovery bounds (#264), for `check --against`.
        let found = discovery::bounds(&endpoints, &names.names);
        if !found.is_empty()
            && let Err(e) = discovery::write(&interception_dir, &found)
        {
            warn!("Interception: {} not written: {e:#}", discovery::FILE_NAME);
        }
        // Service calls (phase 95), when the run made or served any.
        if !endpoints.calls.is_empty() {
            let snap = endpoints.calls.snapshot(
                crate::runtime_enforcement::monotonic_now_ns(),
                &names.names,
                &endpoints.node_names,
            );
            if let Err(e) = calls::write(&interception_dir, &snap) {
                warn!("Interception: calls.json not written: {e:#}");
            }
        }
        // Triggered edges and chains (`chains.rs`), when any stamp crossed a node.
        if !endpoints.chains.is_empty() {
            let snap = endpoints
                .chains_snapshot(crate::runtime_enforcement::monotonic_now_ns(), &names.names);
            if let Err(e) = serde_json::to_vec_pretty(&snap)
                .map_err(eyre::Report::from)
                .and_then(|b| Ok(std::fs::write(interception_dir.join("chains.json"), b)?))
            {
                warn!("Interception: chains.json not written: {e:#}");
            }
        }
    }

    // Write summaries
    if total_events > 0 {
        let total_dropped: u64 = drop_counts.values().sum::<u64>() + uncounted;
        write_summaries(
            &log_dir,
            &frontiers,
            &stats,
            total_events,
            &names,
            total_dropped,
            tracer.as_ref(),
        )?;
    } else {
        debug!("Interception task: no events received");
    }

    debug!(
        "Interception task shutdown (processed {} events)",
        total_events
    );
    Ok(())
}

fn write_notes(
    notes: &mut Option<(
        std::sync::mpsc::Receiver<crate::runtime_enforcement::sink::Note>,
        crate::runtime_enforcement::sink::Writer,
    )>,
) {
    if let Some((from, writer)) = notes {
        for note in from.try_iter() {
            writer.write(note);
        }
    }
}

fn process_event(
    event: &InterceptionEvent,
    config: &InterceptionSettings,
    frontiers: &mut HashMap<u64, FrontierState>,
    stats: &mut HashMap<u64, TopicStats>,
) {
    match event.kind {
        EventKind::FrontierPublish => {
            // Emitted only by FrontierPlugin, only when its frontier
            // advances. Feeds frontier state exclusively — never
            // `stats.pub_count` — so it can't double-count alongside
            // StatsPlugin's unconditional `Publish` event below (the
            // stamped-topic 2x rate bug fixed in Phase 42.x).
            if config.frontier {
                let frontier = frontiers.entry(event.topic_hash).or_default();
                // Max-update (same logic as in the .so)
                let new = pack(event.stamp_sec, event.stamp_nanosec);
                let old = pack(frontier.stamp_sec, frontier.stamp_nanosec);
                if new > old {
                    frontier.stamp_sec = event.stamp_sec;
                    frontier.stamp_nanosec = event.stamp_nanosec;
                }
                frontier.event_count += 1;
            }
        }
        EventKind::Publish => {
            // Emitted unconditionally by StatsPlugin, once per message
            // (stamped or not). Feeds pub_count/rate stats exclusively —
            // frontier state comes only from `FrontierPublish` above.
            if config.stats {
                let ts = stats.entry(event.topic_hash).or_default();
                ts.pub_count += 1;
                if ts.first_monotonic_ns == 0 {
                    ts.first_monotonic_ns = event.monotonic_ns;
                }
                ts.last_monotonic_ns = event.monotonic_ns;
            }
        }
        EventKind::Take => {
            if config.stats {
                let ts = stats.entry(event.topic_hash).or_default();
                ts.take_count += 1;
                if ts.first_monotonic_ns == 0 {
                    ts.first_monotonic_ns = event.monotonic_ns;
                }
                ts.last_monotonic_ns = event.monotonic_ns;
            }
        }
        EventKind::PublisherInit | EventKind::SubscriptionInit => {
            // Init events don't affect frontier/stats aggregation
        }
        EventKind::QosDeclaredPub | EventKind::QosDeclaredSub => {
            // Phase 36.2: forwarded to the RuleEngine (Phase 36.3) by
            // the dispatcher in commands/replay.rs. Not aggregated
            // into frontier or stats summaries.
        }
        EventKind::OfferedQosIncompatible
        | EventKind::RequestedQosIncompatible
        | EventKind::OfferedDeadlineMissed
        | EventKind::RequestedDeadlineMissed
        | EventKind::LivelinessLost
        | EventKind::LivelinessChanged
        | EventKind::MessageLost => {
            // Phase 36: forwarded to the RuleEngine. Not aggregated
            // into frontier or stats summaries.
        }
        EventKind::TopicNameDeclared | EventKind::TypeNameDeclared => {
            // Phase 42.0: handled by `NameCatalog::observe` (called
            // alongside this function in `run_interception_task`) and
            // also forwarded to the RuleEngine. Not aggregated into
            // frontier or stats *state*, but folded into the summary
            // JSON at write time via the name/type catalog.
        }
        EventKind::EndpointOwner
        | EventKind::NodeNameDeclared
        | EventKind::EndpointQos
        | EventKind::TfEdge
        | EventKind::TfFramesDeclared
        | EventKind::LifecycleTransition
        | EventKind::FieldValue => {
            // Per-endpoint attribution and QoS, handled by `EndpointTracker`.
        }
        EventKind::ServiceClientInit
        | EventKind::ServiceServerInit
        | EventKind::ServiceRequestSent
        | EventKind::ServiceRequestTaken
        | EventKind::ServiceResponseSent
        | EventKind::ServiceResponseTaken => {
            // Phase 95: paired by `EndpointTracker`'s `CallBook`.
        }
        EventKind::JobEnd | EventKind::EmptyWake => {
            // Totalled by `jobs::JobBook`.
        }
        EventKind::IntraBind => {
            debug!(
                "interception: intra-process subscription bound on topic {:#x} (handle {:#x}, \
                 guard condition {})",
                event.topic_hash,
                event.handle,
                if event.stamp_nanosec == 1 {
                    "seen"
                } else {
                    "not seen"
                }
            );
        }
        EventKind::IntraEnqueue | EventKind::IntraTake | EventKind::IntraWithdraw => {
            // Paired by `EndpointTracker` (`intra.rs`, #364).
        }
        EventKind::LockHolds | EventKind::LockSite => {
            // Totalled by `locks::LockBook`.
        }
        EventKind::FirstSpin => {
            // Judged by the contract monitor (`runtime_enforcement::creation`).
        }
        EventKind::RingOverflowReport => {
            // Phase 42.0: handled directly in `run_interception_task`'s
            // drain loops (keyed by child index) so we can distinguish
            // which child's ring is reporting. Not aggregated here.
        }
    }
}

/// Open or close `events.jsonl` to match the switch. A failure to open is
/// warned about once and not retried until the switch is turned off and on.
fn sync_event_log(
    switch: &EventsSwitch,
    log: &mut Option<EventLog>,
    records_before: &mut u64,
    failed: &mut bool,
    names: &NameCatalog,
    log_dir: &Path,
) {
    let wanted = switch.is_on();
    match (wanted, log.is_some()) {
        (true, false) if !*failed => match EventLog::open(log_dir) {
            Ok(opened) => {
                info!(
                    "Interception: recording every message to {}",
                    log_dir.join("interception/events.jsonl").display()
                );
                *log = Some(opened);
            }
            Err(e) => {
                warn!(
                    "Interception: events.jsonl unavailable ({e:#}); `play_launch measure` will have nothing to read"
                );
                *failed = true;
            }
        },
        (false, true) => {
            if let Some(closed) = log.take() {
                let written = closed.records;
                closed.finish(names, log_dir, *records_before);
                *records_before += written;
            }
        }
        (false, false) => *failed = false,
        _ => {}
    }
    let current = log.as_ref().map_or(0, |l| l.records);
    switch.records.store(
        *records_before + current,
        std::sync::atomic::Ordering::Relaxed,
    );
}

#[inline]
fn pack(sec: i32, nanosec: u32) -> u64 {
    ((sec as u32 as u64) << 32) | (nanosec as u64)
}

fn write_summaries(
    log_dir: &Path,
    frontiers: &HashMap<u64, FrontierState>,
    stats: &HashMap<u64, TopicStats>,
    total_events: u64,
    catalog: &NameCatalog,
    total_dropped: u64,
    tracer: Option<&trace::TraceRecorder>,
) -> eyre::Result<()> {
    let interception_dir = log_dir.join("interception");
    std::fs::create_dir_all(&interception_dir)?;

    // Frontier summary
    if !frontiers.is_empty() {
        #[derive(Serialize)]
        struct FrontierOutput {
            stamp_sec: i32,
            stamp_nanosec: u32,
            event_count: u64,
            // Phase 42.0: additive fields — populated from
            // `TopicNameDeclared`/`TypeNameDeclared` events observed
            // in this run. Omitted (not `null`) when the hash was
            // never announced, so old consumers keyed only on
            // `stamp_sec`/`stamp_nanosec`/`event_count` see no schema
            // change.
            #[serde(skip_serializing_if = "Option::is_none")]
            name: Option<String>,
            #[serde(skip_serializing_if = "Option::is_none")]
            msg_type: Option<String>,
        }

        let frontier_output: HashMap<u64, FrontierOutput> = frontiers
            .iter()
            .map(|(&hash, f)| {
                (
                    hash,
                    FrontierOutput {
                        stamp_sec: f.stamp_sec,
                        stamp_nanosec: f.stamp_nanosec,
                        event_count: f.event_count,
                        name: catalog.names.get(&hash).cloned(),
                        msg_type: catalog.types.get(&hash).cloned(),
                    },
                )
            })
            .collect();

        let mut value = serde_json::to_value(&frontier_output)?;
        insert_meta(&mut value, total_dropped);

        let path = interception_dir.join("frontier_summary.json");
        let json = serde_json::to_string_pretty(&value)?;
        std::fs::write(&path, json)?;
        info!(
            "Interception: {} topic frontiers written to {}",
            frontiers.len(),
            path.display()
        );
    }

    // Stats summary
    if !stats.is_empty() {
        #[derive(Serialize)]
        struct StatsOutput {
            pub_count: u64,
            take_count: u64,
            duration_ms: f64,
            avg_pub_rate_hz: f64,
            // Phase 42.0: additive, see `FrontierOutput` above.
            #[serde(skip_serializing_if = "Option::is_none")]
            name: Option<String>,
            #[serde(skip_serializing_if = "Option::is_none")]
            msg_type: Option<String>,
        }

        let stats_output: HashMap<u64, StatsOutput> = stats
            .iter()
            .map(|(&hash, ts)| {
                let duration_ns = ts.last_monotonic_ns.saturating_sub(ts.first_monotonic_ns);
                let duration_ms = duration_ns as f64 / 1_000_000.0;
                let duration_secs = duration_ms / 1000.0;
                let avg_pub_rate_hz = if duration_secs > 0.0 {
                    ts.pub_count as f64 / duration_secs
                } else {
                    0.0
                };
                (
                    hash,
                    StatsOutput {
                        pub_count: ts.pub_count,
                        take_count: ts.take_count,
                        duration_ms,
                        avg_pub_rate_hz,
                        name: catalog.names.get(&hash).cloned(),
                        msg_type: catalog.types.get(&hash).cloned(),
                    },
                )
            })
            .collect();

        let mut value = serde_json::to_value(&stats_output)?;
        insert_meta(&mut value, total_dropped);

        let path = interception_dir.join("stats_summary.json");
        let json = serde_json::to_string_pretty(&value)?;
        std::fs::write(&path, json)?;
        info!(
            "Interception: {} topic stats written to {}",
            stats_output.len(),
            path.display()
        );
    }

    if let Some(t) = tracer {
        let path = interception_dir.join("trace.json");
        if t.is_empty() {
            // Say so rather than leaving an empty file to be puzzled over:
            // the usual cause is that no traffic flowed while tracing was on.
            warn!(
                "Interception: trace enabled but no publish/take events were seen; \
                 not writing {}",
                path.display()
            );
        } else {
            t.write(&path)?;
            let unstamped = t.unstamped();
            info!(
                "Interception: Chrome trace written to {} (load in chrome://tracing)",
                path.display()
            );
            if unstamped > 0 {
                // Without a header stamp there is nothing to correlate a take
                // with its publish, so the timeline shows events but draws no
                // chain arrows. Better to explain that than let it look broken.
                warn!(
                    "Interception: {unstamped} event(s) had no header stamp and are \
                     shown without flow arrows — messages need a std_msgs/Header \
                     for end-to-end linking"
                );
            }
        }
    }

    if total_dropped > 0 {
        info!(
            "Interception: {} event(s) known-dropped to ring overflow (best-effort estimate, \
             lower bound — see `_events_dropped_total_best_effort` in the summaries)",
            total_dropped
        );
    }

    info!("Interception: {} total events processed", total_events);

    Ok(())
}

/// Inserts a top-level `_events_dropped_total_best_effort` key into a
/// `HashMap<u64, _>`-shaped JSON object. The key is a non-numeric
/// string, so it can never collide with a topic-hash key (those always
/// serialize as decimal-digit strings) — existing consumers that
/// iterate "every key is a topic hash" need a one-line allowlist/skip
/// for this one metadata key, but nothing about the *shape* changes.
///
/// Value is a lower-bound estimate: it only counts drops that a
/// producer *also* managed to report back through the (possibly full)
/// ring before the process exited. See "Drop counters" in
/// `docs/roadmap/phase-29-rcl_interception.md` for the full design.
fn insert_meta(value: &mut serde_json::Value, total_dropped: u64) {
    if let serde_json::Value::Object(map) = value {
        map.insert(
            "_events_dropped_total_best_effort".to_string(),
            serde_json::Value::from(total_dropped),
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_events_switch_refuses_a_run_with_nothing_to_record() {
        let off_run = EventsSwitch::new(true, false);
        assert!(!off_run.is_on(), "an unavailable switch never starts on");
        assert!(!off_run.set(true));
        assert!(!off_run.is_on());

        let run = EventsSwitch::new(false, true);
        assert!(!run.is_on(), "off unless asked for");
        assert!(run.set(true));
        assert!(run.is_on());
        assert!(run.set(false));
        assert!(!run.is_on());
    }
    use crate::cli::config::InterceptionSettings;

    /// Build a synthetic event the same way FrontierPlugin's shared-memory
    /// transport does for an advancing stamp: `FrontierPublish`, not `Publish`.
    fn frontier_publish_event(
        topic_hash: u64,
        sec: i32,
        nanosec: u32,
        mono: u64,
    ) -> InterceptionEvent {
        InterceptionEvent {
            kind: EventKind::FrontierPublish,
            _pad: [0; 3],
            topic_hash,
            stamp_sec: sec,
            stamp_nanosec: nanosec,
            handle: 0x100,
            monotonic_ns: mono,
            cpu_ns: 0,
            tid: 0,
            payload_bytes: 0,
        }
    }

    /// Build a synthetic event the same way StatsPlugin does for every
    /// message (stamped or not): plain `Publish`.
    fn stats_publish_event(
        topic_hash: u64,
        sec: i32,
        nanosec: u32,
        mono: u64,
    ) -> InterceptionEvent {
        InterceptionEvent {
            kind: EventKind::Publish,
            _pad: [0; 3],
            topic_hash,
            stamp_sec: sec,
            stamp_nanosec: nanosec,
            handle: 0x100,
            monotonic_ns: mono,
            cpu_ns: 0,
            tid: 0,
            payload_bytes: 0,
        }
    }

    fn stats_take_event(topic_hash: u64, sec: i32, nanosec: u32, mono: u64) -> InterceptionEvent {
        InterceptionEvent {
            kind: EventKind::Take,
            _pad: [0; 3],
            topic_hash,
            stamp_sec: sec,
            stamp_nanosec: nanosec,
            handle: 0x200,
            monotonic_ns: mono,
            cpu_ns: 0,
            tid: 0,
            payload_bytes: 0,
        }
    }

    /// Regression test for the stamped-topic 2x rate bug: a single
    /// stamped message previously produced *two* ring events counted as
    /// two publishes — one plain `Publish` from `StatsPlugin` (emitted
    /// unconditionally per message) and one from `FrontierPlugin` (which,
    /// before this fix, also emitted `Publish` whenever its frontier
    /// advanced — which is true for essentially every real message).
    /// `process_event` counted every `Publish` it saw, doubling
    /// `stats.pub_count`. With `FrontierPlugin` now emitting the distinct
    /// `FrontierPublish` kind, one stamped message → one `FrontierPublish`
    /// (frontier-only) + one `Publish` (stats-only) → `pub_count == 1`.
    #[test]
    fn stamped_message_through_both_plugins_counts_once() {
        let config = InterceptionSettings::default();
        let mut frontiers: HashMap<u64, FrontierState> = HashMap::new();
        let mut stats: HashMap<u64, TopicStats> = HashMap::new();

        let topic_hash = 0xABCD_EF01;

        // Simulate one real publish call dispatched to both plugins, as
        // `plugin_dispatch::dispatch_publish` does: FrontierPlugin's
        // event first (order shouldn't matter), then StatsPlugin's.
        let frontier_ev = frontier_publish_event(topic_hash, 10, 500, 1_000);
        let stats_ev = stats_publish_event(topic_hash, 10, 500, 1_000);

        process_event(&frontier_ev, &config, &mut frontiers, &mut stats);
        process_event(&stats_ev, &config, &mut frontiers, &mut stats);

        let ts = stats.get(&topic_hash).expect("stats entry present");
        assert_eq!(
            ts.pub_count, 1,
            "one message must count as exactly one publish"
        );

        let frontier = frontiers.get(&topic_hash).expect("frontier entry present");
        assert_eq!(
            frontier.event_count, 1,
            "frontier advance must be counted exactly once"
        );
        assert_eq!(frontier.stamp_sec, 10);
        assert_eq!(frontier.stamp_nanosec, 500);
    }

    /// Same double-count regression, but for takes: `FrontierPlugin`'s
    /// shared-memory transport no longer emits anything for `on_take`
    /// (see `plugins/frontier.rs`), so only `StatsPlugin`'s `Take` event
    /// reaches the consumer for a given message.
    #[test]
    fn stamped_take_through_both_plugins_counts_once() {
        let config = InterceptionSettings::default();
        let mut frontiers: HashMap<u64, FrontierState> = HashMap::new();
        let mut stats: HashMap<u64, TopicStats> = HashMap::new();

        let topic_hash = 0x1234_5678;

        // FrontierPlugin emits nothing for take (shm mode) — only
        // StatsPlugin's Take event is observed by the consumer.
        let stats_ev = stats_take_event(topic_hash, 5, 100, 2_000);
        process_event(&stats_ev, &config, &mut frontiers, &mut stats);

        let ts = stats.get(&topic_hash).expect("stats entry present");
        assert_eq!(
            ts.take_count, 1,
            "one message must count as exactly one take"
        );
    }

    /// Multiple stamped messages in sequence should each count once,
    /// exercising the full advance-then-plateau frontier pattern.
    #[test]
    fn multiple_stamped_publishes_count_linearly() {
        let config = InterceptionSettings::default();
        let mut frontiers: HashMap<u64, FrontierState> = HashMap::new();
        let mut stats: HashMap<u64, TopicStats> = HashMap::new();
        let topic_hash = 0x9999;

        for i in 0..5u32 {
            let frontier_ev = frontier_publish_event(topic_hash, 0, i, 1_000 + i as u64);
            let stats_ev = stats_publish_event(topic_hash, 0, i, 1_000 + i as u64);
            process_event(&frontier_ev, &config, &mut frontiers, &mut stats);
            process_event(&stats_ev, &config, &mut frontiers, &mut stats);
        }

        assert_eq!(stats.get(&topic_hash).unwrap().pub_count, 5);
        assert_eq!(frontiers.get(&topic_hash).unwrap().event_count, 5);
    }

    /// `config.frontier = false` must fully disable frontier aggregation
    /// (including for `FrontierPublish`), while stats still accumulate.
    #[test]
    fn frontier_disabled_skips_frontier_publish() {
        let config = InterceptionSettings {
            frontier: false,
            ..InterceptionSettings::default()
        };
        let mut frontiers: HashMap<u64, FrontierState> = HashMap::new();
        let mut stats: HashMap<u64, TopicStats> = HashMap::new();
        let topic_hash = 0x4242;

        let frontier_ev = frontier_publish_event(topic_hash, 1, 0, 1);
        let stats_ev = stats_publish_event(topic_hash, 1, 0, 1);
        process_event(&frontier_ev, &config, &mut frontiers, &mut stats);
        process_event(&stats_ev, &config, &mut frontiers, &mut stats);

        assert!(frontiers.is_empty(), "frontier tracking disabled by config");
        assert_eq!(stats.get(&topic_hash).unwrap().pub_count, 1);
    }
}
