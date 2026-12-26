//! Server-Sent Events (SSE) handlers for log streaming and state updates.

use super::WebState;
use axum::{
    extract::{Path, State},
    http::StatusCode,
    response::{
        IntoResponse, Response,
        sse::{Event, Sse},
    },
};
use futures::stream::Stream;
use std::{
    convert::Infallible,
    io::{BufRead, BufReader, Seek, SeekFrom},
    path::PathBuf,
    sync::Arc,
    time::Duration,
};
use tokio::sync::mpsc;
use tokio_stream::wrappers::ReceiverStream;
use tracing::{debug, error, warn};

/// Number of lines to send on initial connection
const INITIAL_LINES: usize = 100;

/// Poll interval for file changes (milliseconds)
const POLL_INTERVAL_MS: u64 = 500;

/// SSE keepalive/heartbeat interval
const SSE_KEEPALIVE_INTERVAL: Duration = Duration::from_secs(3);

/// Maximum bytes to scan from the tail of a file for initial lines.
const MAX_TAIL_SCAN_BYTES: u64 = 2 * 1024 * 1024;

/// Maximum line length before truncation (8 KB).
const MAX_LINE_LEN: usize = 8 * 1024;

/// Maximum concurrent SSE subscribers per broadcast channel.
const MAX_SSE_SUBSCRIBERS: usize = 50;

/// Stream stdout logs for a node
pub async fn stream_stdout(
    State(state): State<Arc<WebState>>,
    Path(name): Path<String>,
) -> Response {
    stream_log_file(state, &name, "out").await
}

/// Stream stderr logs for a node
pub async fn stream_stderr(
    State(state): State<Arc<WebState>>,
    Path(name): Path<String>,
) -> Response {
    stream_log_file(state, &name, "err").await
}

/// Stream a log file as SSE
async fn stream_log_file(state: Arc<WebState>, node_name: &str, file_name: &str) -> Response {
    // Get the log file path from the member handle
    let log_path = {
        let member_handle = &state.member_handle;
        match member_handle.get_member_state(node_name).await {
            Some(member) => {
                let base_path = member.output_dir;
                if file_name == "out" {
                    base_path.join("out")
                } else {
                    base_path.join("err")
                }
            }
            None => {
                return (
                    StatusCode::NOT_FOUND,
                    format!("Node '{}' not found", node_name),
                )
                    .into_response();
            }
        }
    };

    // Create the SSE stream
    let stream = create_file_stream(log_path);

    Sse::new(stream)
        .keep_alive(
            axum::response::sse::KeepAlive::new()
                .interval(SSE_KEEPALIVE_INTERVAL)
                .text("keep-alive"),
        )
        .into_response()
}

/// Create a stream that tails a file
fn create_file_stream(
    path: PathBuf,
) -> impl Stream<Item = Result<Event, Infallible>> + Send + 'static {
    let (tx, rx) = mpsc::channel::<Result<Event, Infallible>>(100);

    // Spawn a task to read the file and send events
    tokio::spawn(async move {
        if let Err(e) = stream_file_to_channel(&path, tx.clone()).await {
            error!("Error streaming file {:?}: {}", path, e);
            let _ = tx
                .send(Ok(Event::default().data(format!("Error: {}", e))))
                .await;
        }
    });

    ReceiverStream::new(rx)
}

/// Stream file contents to a channel
async fn stream_file_to_channel(
    path: &PathBuf,
    tx: mpsc::Sender<Result<Event, Infallible>>,
) -> eyre::Result<()> {
    // Send immediate connection confirmation to prevent "Connecting..." delay
    let _ = tx.send(Ok(Event::default().comment("connected"))).await;

    // Wait for file to exist
    let mut attempts = 0;
    while !path.exists() && attempts < 10 {
        tokio::time::sleep(Duration::from_millis(500)).await;
        attempts += 1;
    }

    if !path.exists() {
        let _ = tx
            .send(Ok(Event::default().data("Log file not yet created")))
            .await;

        // Keep waiting for file to appear
        loop {
            tokio::time::sleep(Duration::from_secs(1)).await;
            if path.exists() {
                break;
            }
            if tx.is_closed() {
                return Ok(());
            }
        }
    }

    // Open the file
    let file = std::fs::File::open(path)?;
    let mut reader = BufReader::new(file);

    // Send initial lines (last N lines)
    let initial_lines = read_last_n_lines(path, INITIAL_LINES)?;
    for line in initial_lines {
        if tx.is_closed() {
            return Ok(());
        }
        let _ = tx.send(Ok(Event::default().data(line))).await;
    }

    tail_lines_to_channel(&mut reader, path, &tx, "log").await
}

/// Tail an already-opened file, forwarding each new line as an SSE event.
///
/// Shared by the log and metrics streams, which had byte-identical copies of
/// this loop. That duplication was a hazard, not just noise: a fix applied to
/// one and not the other looks complete and is not.
///
/// TRUNCATION. Both copies seeked to the end and then only ever read forward,
/// so if the file shrank underneath them the reader sat past EOF and the
/// stream went silent for good — no error, no reconnect, just a UI that
/// stopped updating. That is what froze the Metrics tab when a respawn
/// re-created `metrics.csv`. The writer no longer truncates, but a reader
/// that cannot survive it is one `File::create` away from the same silence,
/// so detect it here too: on EOF, compare the file's length against our
/// offset, and if the file is now shorter, start again from the top.
///
/// Re-reading from the top re-sends the CSV header, which is correct rather
/// than merely tolerable — the client rebuilds its column map from it, so a
/// file replaced with a different schema is handled.
async fn tail_lines_to_channel(
    reader: &mut BufReader<std::fs::File>,
    path: &std::path::Path,
    tx: &mpsc::Sender<Result<Event, Infallible>>,
    what: &str,
) -> eyre::Result<()> {
    let mut pos = reader.seek(SeekFrom::End(0))?;
    let mut line_buf = String::new();

    loop {
        if tx.is_closed() {
            debug!("SSE channel closed, stopping {what} stream");
            return Ok(());
        }

        line_buf.clear();
        match reader.read_line(&mut line_buf) {
            Ok(0) => {
                // EOF. Before sleeping, check whether the file shrank — the
                // only signal available that someone truncated it, since a
                // truncating rewrite keeps the same inode.
                //
                // REPLACEMENT. A respawn no longer truncates `out`/`err`: it
                // renames the dead process's file to `err.N` and the new
                // process writes a fresh `err` (`execution::context::
                // rotate_previous_incarnation`). Our descriptor still follows
                // the renamed inode, so the stream would show the dead
                // process forever. If the path now names a different inode,
                // reopen it and stream the new file from its start.
                if let Some(fresh) = reopen_if_replaced(reader, path) {
                    debug!(
                        "{what} file {} was replaced; following the new one",
                        path.display()
                    );
                    *reader = BufReader::new(fresh);
                    pos = 0;
                    continue;
                }
                if let Ok(meta) = std::fs::metadata(path)
                    && meta.len() < pos
                {
                    warn!(
                        "{what} file {} shrank ({} -> {} bytes); re-reading from the start",
                        path.display(),
                        pos,
                        meta.len()
                    );
                    pos = reader.seek(SeekFrom::Start(0))?;
                    continue;
                }
                tokio::time::sleep(Duration::from_millis(POLL_INTERVAL_MS)).await;
            }
            Ok(n) => {
                pos += n as u64;
                let line = line_buf.trim_end();
                if !line.is_empty() {
                    let _ = tx
                        .send(Ok(Event::default().data(truncate_line(line))))
                        .await;
                }
                // Shrink buffer if an oversized line inflated it
                if line_buf.capacity() > MAX_LINE_LEN * 2 {
                    line_buf = String::new();
                }
            }
            Err(e) => {
                warn!("Error reading {what} file: {e}");
                tokio::time::sleep(Duration::from_millis(POLL_INTERVAL_MS)).await;
            }
        }
    }
}

/// The file `path` names now, when that is no longer the file `reader` has
/// open (same device and inode). `None` when it is the same file, or when the
/// path does not exist right now (a rename and the new file's creation are two
/// steps; the next poll sees the new file).
fn reopen_if_replaced(
    reader: &BufReader<std::fs::File>,
    path: &std::path::Path,
) -> Option<std::fs::File> {
    use std::os::unix::fs::MetadataExt;
    let open = reader.get_ref().metadata().ok()?;
    let named = std::fs::metadata(path).ok()?;
    if (open.dev(), open.ino()) == (named.dev(), named.ino()) {
        return None;
    }
    std::fs::File::open(path).ok()
}

/// Truncate a line to `MAX_LINE_LEN`, appending a size marker if truncated.
fn truncate_line(line: &str) -> String {
    if line.len() <= MAX_LINE_LEN {
        line.to_string()
    } else {
        let total = line.len();
        // Truncate at a char boundary
        let truncated = &line[..line.floor_char_boundary(MAX_LINE_LEN)];
        format!("{}... (truncated, {} bytes total)", truncated, total)
    }
}

/// Read the last N lines from the tail of a file.
///
/// Scans at most `MAX_TAIL_SCAN_BYTES` from the end. Lines exceeding
/// `MAX_LINE_LEN` are truncated with a byte-count marker.
fn read_last_n_lines(path: &PathBuf, n: usize) -> eyre::Result<Vec<String>> {
    let file = std::fs::File::open(path)?;
    let file_len = file.metadata()?.len();

    let start = file_len.saturating_sub(MAX_TAIL_SCAN_BYTES);
    let mut reader = BufReader::new(file);
    reader.seek(SeekFrom::Start(start))?;

    // If we seeked into the middle, skip the first partial line
    if start > 0 {
        let mut discard = String::new();
        reader.read_line(&mut discard)?;
    }

    let mut lines = Vec::new();
    let mut buf = String::new();
    loop {
        buf.clear();
        if reader.read_line(&mut buf)? == 0 {
            break;
        }
        let line = buf.trim_end();
        if !line.is_empty() {
            lines.push(truncate_line(line));
        }
    }

    let start = lines.len().saturating_sub(n);
    Ok(lines[start..].to_vec())
}

/// How often the stream re-reads the header's figures and sends those that
/// changed.
const HEADER_TICK: Duration = Duration::from_secs(1);

/// The header's figures, each sent as a named event when it changes (and
/// once on connect). Each is kept as the JSON last sent, so "changed" is
/// "serializes differently".
#[derive(Default)]
struct HeaderFigures {
    summary: Option<String>,
    issue_counts: Option<String>,
    diagnostic_counts: Option<String>,
    recording: Option<String>,
}

impl HeaderFigures {
    /// The named events whose value differs from the last one sent.
    async fn changed(&mut self, state: &WebState) -> Vec<Event> {
        let summary = state.member_handle.get_health_summary().await;
        // `null` when this run has no issue tracker: the badge hides.
        let issue_counts = state.health.as_ref().map(|rx| rx.borrow().counts.clone());
        let diagnostic_counts = state.diagnostic_registry.get_counts();
        let recording = super::handlers::event_recording_state(state);

        let mut out = Vec::new();
        let mut emit =
            |name: &'static str, last: &mut Option<String>, json: serde_json::Result<String>| {
                match json {
                    Ok(json) if last.as_deref() != Some(json.as_str()) => {
                        out.push(Event::default().event(name).data(&json));
                        *last = Some(json);
                    }
                    Ok(_) => {}
                    Err(e) => error!("Failed to serialize the header's {name}: {e}"),
                }
            };
        emit(
            "summary",
            &mut self.summary,
            serde_json::to_string(&summary),
        );
        emit(
            "issue_counts",
            &mut self.issue_counts,
            serde_json::to_string(&issue_counts),
        );
        emit(
            "diagnostic_counts",
            &mut self.diagnostic_counts,
            serde_json::to_string(&diagnostic_counts),
        );
        emit(
            "recording",
            &mut self.recording,
            serde_json::to_string(&recording),
        );

        out
    }
}

/// Each member's stderr activity, `[{id, stderr_last_modified, stderr_size,
/// stderr_preview}]` for the members whose stderr changed (all on connect),
/// re-read every [`HEADER_TICK`]. Only the Nodes and Launch pages show it
/// (the activity icon, its stderr preview, the "Last Activity" sort), and
/// they open this stream while they are shown (#272). It was a named event
/// on the global stream, which sent every logging member's preview to every
/// page: 29 kB/s with 60 nodes that log once a second. Before that, a 3 s
/// poll of `/api/nodes` under the activity sort.
pub async fn stream_activity(State(state): State<Arc<WebState>>) -> Response {
    let stream = async_stream::stream! {
        let mut last: std::collections::HashMap<String, (Option<u64>, u64)> =
            std::collections::HashMap::new();
        let mut tick = tokio::time::interval(HEADER_TICK);
        tick.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Delay);
        loop {
            tick.tick().await;
            let rows = state.member_handle.stderr_activity(&mut last).await;
            if rows.is_empty() {
                continue;
            }
            let rows: Vec<_> = rows
                .into_iter()
                .map(|(id, modified, size, preview)| {
                    serde_json::json!({
                        "id": id,
                        "stderr_last_modified": modified,
                        "stderr_size": size,
                        "stderr_preview": preview,
                    })
                })
                .collect();
            match serde_json::to_string(&rows) {
                Ok(json) => yield Ok::<_, Infallible>(Event::default().data(json)),
                Err(e) => error!("Failed to serialize stderr activity: {e}"),
            }
        }
    };
    Sse::new(stream)
        .keep_alive(axum::response::sse::KeepAlive::new().interval(SSE_KEEPALIVE_INTERVAL))
        .into_response()
}

/// The web UI's one global stream (phase 105 W3).
///
/// Unnamed events are `StateEvent`s, as before. Named events carry what the
/// header shows on every page, so nothing there polls and no figure waits
/// for a page to be opened:
///
/// - `summary`: the member counts (`HealthSummary`). It used to be fetched
///   only on connect and after a card action, so "N/M nodes" froze through
///   startup and crashes.
/// - `issue_counts`: open Health issues by severity, or `null` when the run
///   has no issue tracker. Was a 5 s poll of the whole health snapshot.
/// - `diagnostic_counts`: was only known while the Diagnostics page was
///   open.
/// - `recording`: the events.jsonl switch. Was a 5 s poll.
/// - Not `activity`, which is on [`stream_activity`] since #272: only the
///   Nodes and Launch pages show it.
/// - `metrics`: the system metrics, which used to need a second
///   EventSource (`/api/metrics/system`, kept for other clients).
///
/// The figures are re-read every [`HEADER_TICK`] and sent when they change,
/// and all of them once on connect, so a reconnect needs no other fetch for
/// the header.
pub async fn stream_state_updates(State(state): State<Arc<WebState>>) -> Response {
    if state.state_broadcaster.subscriber_count() >= MAX_SSE_SUBSCRIBERS {
        warn!(
            "SSE state subscriber limit reached ({})",
            MAX_SSE_SUBSCRIBERS
        );
        return (StatusCode::SERVICE_UNAVAILABLE, "Too many SSE connections").into_response();
    }

    debug!("New SSE client connected for state updates");

    let mut rx = state.state_broadcaster.subscribe();
    let mut metrics_rx = state.metrics_broadcaster.as_ref().map(|b| b.subscribe());

    // Heartbeats are `data: keep-alive` (not SSE comments) because
    // JavaScript's EventSource.onmessage only fires for data events.
    let stream = async_stream::stream! {
        let mut heartbeat = tokio::time::interval(SSE_KEEPALIVE_INTERVAL);
        // First tick fires immediately — skip it since the client just connected.
        heartbeat.tick().await;
        // First tick fires immediately: the figures go out on connect.
        let mut header_tick = tokio::time::interval(HEADER_TICK);
        header_tick.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Delay);
        let mut figures = HeaderFigures::default();

        loop {
            tokio::select! {
                result = rx.recv() => {
                    match result {
                        Ok(event) => {
                            match serde_json::to_string(&event) {
                                Ok(json) => {
                                    yield Ok::<_, Infallible>(Event::default().data(json));
                                }
                                Err(e) => {
                                    error!("Failed to serialize StateEvent: {}", e);
                                }
                            }
                        }
                        Err(tokio::sync::broadcast::error::RecvError::Lagged(n)) => {
                            warn!("SSE state client lagged by {} events, sending refresh", n);
                            yield Ok::<_, Infallible>(
                                Event::default()
                                    .event("refresh")
                                    .data(format!("{{\"lagged\":{n}}}"))
                            );
                        }
                        Err(tokio::sync::broadcast::error::RecvError::Closed) => break,
                    }
                }
                snap = async {
                    match metrics_rx.as_mut() {
                        Some(r) => r.recv().await,
                        None => std::future::pending().await,
                    }
                } => {
                    match snap {
                        Ok(snap) => match serde_json::to_string(&snap) {
                            Ok(json) => {
                                yield Ok::<_, Infallible>(Event::default().event("metrics").data(json));
                            }
                            Err(e) => error!("Failed to serialize SystemStatsSnapshot: {}", e),
                        },
                        // Snapshots: the next one is the latest anyway.
                        Err(tokio::sync::broadcast::error::RecvError::Lagged(_)) => {}
                        Err(tokio::sync::broadcast::error::RecvError::Closed) => metrics_rx = None,
                    }
                }
                _ = header_tick.tick() => {
                    for event in figures.changed(&state).await {
                        yield Ok::<_, Infallible>(event);
                    }
                }
                _ = heartbeat.tick() => {
                    yield Ok::<_, Infallible>(Event::default().data("keep-alive"));
                }
            }
        }
        debug!("SSE state updates stream ended");
    };

    Sse::new(stream).into_response()
}

/// Stream system-wide metrics (CPU, memory, network, disk) via SSE.
///
/// Subscribes to the `SystemMetricsBroadcaster` and forwards each snapshot
/// as a JSON SSE event. Returns 503 if monitoring is disabled.
pub async fn stream_system_metrics(State(state): State<Arc<WebState>>) -> Response {
    let broadcaster = match &state.metrics_broadcaster {
        Some(b) => b.clone(),
        None => {
            return (StatusCode::SERVICE_UNAVAILABLE, "Monitoring is disabled").into_response();
        }
    };

    if broadcaster.subscriber_count() >= MAX_SSE_SUBSCRIBERS {
        warn!(
            "SSE metrics subscriber limit reached ({})",
            MAX_SSE_SUBSCRIBERS
        );
        return (StatusCode::SERVICE_UNAVAILABLE, "Too many SSE connections").into_response();
    }

    debug!("New SSE client connected for system metrics");
    let mut rx = broadcaster.subscribe();

    let stream = async_stream::stream! {
        let mut heartbeat = tokio::time::interval(SSE_KEEPALIVE_INTERVAL);
        heartbeat.tick().await;

        loop {
            tokio::select! {
                result = rx.recv() => {
                    match result {
                        Ok(snap) => {
                            match serde_json::to_string(&snap) {
                                Ok(json) => {
                                    yield Ok::<_, Infallible>(Event::default().data(json));
                                }
                                Err(e) => {
                                    error!("Failed to serialize SystemStatsSnapshot: {}", e);
                                }
                            }
                        }
                        Err(tokio::sync::broadcast::error::RecvError::Lagged(n)) => {
                            warn!("SSE metrics client lagged by {} events", n);
                            // Metrics are stateless snapshots — just continue,
                            // the next recv() delivers the latest snapshot.
                        }
                        Err(tokio::sync::broadcast::error::RecvError::Closed) => break,
                    }
                }
                _ = heartbeat.tick() => {
                    yield Ok::<_, Infallible>(Event::default().data("keep-alive"));
                }
            }
        }
        debug!("SSE system metrics stream ended");
    };

    Sse::new(stream).into_response()
}

/// Stream the Health snapshot: the whole of it on connect, then a `patch`
/// event per update with what changed (`delta`, #272).
pub async fn stream_health(State(state): State<Arc<WebState>>) -> Response {
    let Some(rx) = &state.health else {
        return super::handlers::health_unavailable();
    };
    let mut rx = rx.clone();
    // #272: the full snapshot on connect, then only what changed
    // (`delta`): most of a snapshot is the same from one second to the next.
    let stream = async_stream::stream! {
        let mut last: Option<serde_json::Value> = None;
        loop {
            let next = {
                let _cost = crate::util::self_cost::section(crate::util::self_cost::Subsystem::Web);
                let snap = rx.borrow_and_update().clone();
                serde_json::to_value(&*snap).and_then(|v| super::delta::next(&mut last, v))
            };
            match next {
                Ok(Some(super::delta::Next::Full(json))) => {
                    yield Ok::<_, Infallible>(Event::default().data(json));
                }
                Ok(Some(super::delta::Next::Patch(json))) => {
                    yield Ok::<_, Infallible>(Event::default().event("patch").data(json));
                }
                Ok(None) => {}
                Err(e) => error!("Failed to serialize HealthSnapshot: {}", e),
            }
            if rx.changed().await.is_err() {
                break;
            }
        }
        debug!("SSE health stream ended");
    };
    Sse::new(stream)
        .keep_alive(axum::response::sse::KeepAlive::new().interval(SSE_KEEPALIVE_INTERVAL))
        .into_response()
}

/// Stream the Entities snapshot: one event per second while connected, the
/// busiest rows plus every flagged one unless `?all=1`.
pub async fn stream_entities(
    State(state): State<Arc<WebState>>,
    axum::extract::Query(q): axum::extract::Query<super::handlers::EntitiesQuery>,
) -> Response {
    let Some(rx) = &state.entities else {
        return super::handlers::entities_unavailable();
    };
    let mut rx = rx.clone();
    let all = q.all();
    // #272: the snapshot on connect, then only what changed (`delta`). The
    // rows go out in `id` order, so an index names the same endpoint from
    // one event to the next; the page sorts and groups them itself, and the
    // snapshot's own order (busiest first) moved every second.
    let stream = async_stream::stream! {
        let mut last: Option<serde_json::Value> = None;
        loop {
            let next = {
                let _cost = crate::util::self_cost::section(crate::util::self_cost::Subsystem::Web);
                let snap = rx.borrow_and_update().clone();
                let value = if all {
                    serde_json::to_value(&*snap)
                } else {
                    serde_json::to_value(snap.trimmed(super::handlers::ENTITIES_TOP_ROWS))
                };
                value.and_then(|mut v| {
                    if let Some(rows) = v.get_mut("rows").and_then(|r| r.as_array_mut()) {
                        rows.sort_by(|a, b| a["id"].as_str().cmp(&b["id"].as_str()));
                    }
                    super::delta::next(&mut last, v)
                })
            };
            match next {
                Ok(Some(super::delta::Next::Full(json))) => {
                    yield Ok::<_, Infallible>(Event::default().data(json));
                }
                Ok(Some(super::delta::Next::Patch(json))) => {
                    yield Ok::<_, Infallible>(Event::default().event("patch").data(json));
                }
                Ok(None) => {}
                Err(e) => error!("Failed to serialize EntitySnapshot: {}", e),
            }
            if rx.changed().await.is_err() {
                break;
            }
        }
        debug!("SSE entities stream ended");
    };
    Sse::new(stream)
        .keep_alive(axum::response::sse::KeepAlive::new().interval(SSE_KEEPALIVE_INTERVAL))
        .into_response()
}

/// How often the diagnostics stream re-sends a snapshot in the absence of any
/// level change. See [`stream_diagnostics`].
const DIAGNOSTICS_TICK: Duration = Duration::from_secs(1);

/// Stream the full diagnostics table via SSE.
///
/// Push rather than poll: the view used to `setInterval(fetch, 5000)`, so an
/// ERROR could sit five seconds behind the system that raised it.
///
/// Each event is the whole table plus its counts, not a delta. The table is
/// tens of entries and the client re-renders all of it anyway, so a delta
/// protocol would buy nothing and add a resync path to get wrong.
///
/// Two things wake the stream, and both are needed:
///
/// - the registry's change notification, which fires the instant a diagnostic
///   changes level. This is the latency that matters.
/// - a 1 Hz tick, because staleness is evaluated when the table is read
///   (sent only when the table read differs from the one last sent). A
///   publisher going silent produces no notification by construction — silence
///   is the signal — so without the tick a stale diagnostic would keep reading
///   OK until something unrelated changed.
pub async fn stream_diagnostics(State(state): State<Arc<WebState>>) -> Response {
    debug!("New SSE client connected for diagnostics");

    let registry = state.diagnostic_registry.clone();
    let mut changes = registry.subscribe();

    let stream = async_stream::stream! {
        let mut tick = tokio::time::interval(DIAGNOSTICS_TICK);
        // The table as last sent: a tick that finds it unchanged sends
        // nothing (phase 105 W4), and one that finds it changed sends only
        // what changed, as a `patch` (`delta`, #272). It used to re-send the
        // whole table every second whether or not anything had moved, then
        // the whole table on every change; the keep-alive covers a quiet
        // stream. Rows are in key order, so an index names the same
        // diagnostic from one event to the next (the registry's own order
        // moves when one is added).
        let mut last: Option<serde_json::Value> = None;

        loop {
            let next = {
                let _cost = crate::util::self_cost::section(crate::util::self_cost::Subsystem::Web);
                let mut rows = registry.list_all();
                rows.sort_by(|a, b| (&a.hardware_id, &a.name).cmp(&(&b.hardware_id, &b.name)));
                let payload = serde_json::json!({
                    "diagnostics": rows,
                    "counts": registry.get_counts(),
                });
                super::delta::next(&mut last, payload)
            };
            match next {
                Ok(Some(super::delta::Next::Full(json))) => {
                    yield Ok::<_, Infallible>(Event::default().data(json));
                }
                Ok(Some(super::delta::Next::Patch(json))) => {
                    yield Ok::<_, Infallible>(Event::default().event("patch").data(json));
                }
                Ok(None) => {}
                Err(e) => error!("Failed to serialize diagnostics snapshot: {}", e),
            }

            tokio::select! {
                // Lagged means several changes landed while we were busy. The
                // next snapshot already reflects all of them, so it is not an
                // error condition — only Closed ends the stream.
                result = changes.recv() => {
                    if matches!(result, Err(tokio::sync::broadcast::error::RecvError::Closed)) {
                        break;
                    }
                }
                _ = tick.tick() => {}
            }
        }
        debug!("SSE diagnostics stream ended");
    };

    Sse::new(stream)
        .keep_alive(
            axum::response::sse::KeepAlive::new()
                .interval(SSE_KEEPALIVE_INTERVAL)
                .text("keep-alive"),
        )
        .into_response()
}

/// Number of initial CSV lines to send for node metrics (2min of history at 2s interval)
const INITIAL_METRICS_LINES: usize = 60;

/// Stream per-node metrics CSV via SSE.
///
/// Tails the node's `metrics.csv` file, sending the last 60 lines on connect
/// then streaming new lines as they appear. Returns 404 if the node is unknown.
pub async fn stream_node_metrics(
    State(state): State<Arc<WebState>>,
    Path(name): Path<String>,
) -> Response {
    let metrics_path = {
        match state.member_handle.get_member_state(&name).await {
            Some(member) => member.output_dir.join("metrics.csv"),
            None => {
                return (StatusCode::NOT_FOUND, format!("Node '{}' not found", name))
                    .into_response();
            }
        }
    };

    let stream = create_file_stream_with_initial(metrics_path, INITIAL_METRICS_LINES);

    Sse::new(stream)
        .keep_alive(
            axum::response::sse::KeepAlive::new()
                .interval(SSE_KEEPALIVE_INTERVAL)
                .text("keep-alive"),
        )
        .into_response()
}

/// Create a file-tailing stream with a configurable number of initial lines.
fn create_file_stream_with_initial(
    path: PathBuf,
    initial_lines: usize,
) -> impl Stream<Item = Result<Event, Infallible>> + Send + 'static {
    let (tx, rx) = mpsc::channel::<Result<Event, Infallible>>(100);

    tokio::spawn(async move {
        if let Err(e) = stream_file_to_channel_with_initial(&path, tx.clone(), initial_lines).await
        {
            error!("Error streaming file {:?}: {}", path, e);
            let _ = tx
                .send(Ok(Event::default().data(format!("Error: {}", e))))
                .await;
        }
    });

    ReceiverStream::new(rx)
}

/// Stream file contents to a channel with a configurable initial line count.
async fn stream_file_to_channel_with_initial(
    path: &PathBuf,
    tx: mpsc::Sender<Result<Event, Infallible>>,
    initial_lines: usize,
) -> eyre::Result<()> {
    let _ = tx.send(Ok(Event::default().comment("connected"))).await;

    // Wait for file to exist
    let mut attempts = 0;
    while !path.exists() && attempts < 10 {
        tokio::time::sleep(Duration::from_millis(500)).await;
        attempts += 1;
    }

    if !path.exists() {
        let _ = tx
            .send(Ok(Event::default().data("Metrics file not yet created")))
            .await;

        loop {
            tokio::time::sleep(Duration::from_secs(1)).await;
            if path.exists() {
                break;
            }
            if tx.is_closed() {
                return Ok(());
            }
        }
    }

    let file = std::fs::File::open(path)?;
    let mut reader = BufReader::new(file);

    // Send initial lines (last N lines)
    let last_lines = read_last_n_lines(path, initial_lines)?;
    for line in last_lines {
        if tx.is_closed() {
            return Ok(());
        }
        let _ = tx.send(Ok(Event::default().data(line))).await;
    }

    tail_lines_to_channel(&mut reader, path, &tx, "metrics").await
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Write;

    /// A tail must survive the file being truncated underneath it.
    ///
    /// Both tail loops seeked to the end and only read forward, so a shrinking
    /// file left the reader past EOF and the stream silent forever — the
    /// mechanism that froze the web UI's Metrics tab when a respawn re-created
    /// `metrics.csv`. Without the shrink check in `tail_lines_to_channel` this
    /// test times out with zero post-truncation lines.
    #[tokio::test]
    async fn a_truncated_file_is_re_read_from_the_start() {
        let tmp = tempfile::TempDir::new().unwrap();
        let path = tmp.path().join("metrics.csv");
        std::fs::write(&path, "header\nold-1\nold-2\n").unwrap();

        let (tx, mut rx) = mpsc::channel::<Result<Event, Infallible>>(100);
        let file = std::fs::File::open(&path).unwrap();
        let mut reader = BufReader::new(file);
        let p = path.clone();
        tokio::spawn(async move {
            let _ = tail_lines_to_channel(&mut reader, &p, &tx, "test").await;
        });

        // Appends arrive normally.
        tokio::time::sleep(Duration::from_millis(50)).await;
        {
            let mut f = std::fs::OpenOptions::new()
                .append(true)
                .open(&path)
                .unwrap();
            writeln!(f, "old-3").unwrap();
        }
        let before = collect_for(&mut rx, Duration::from_millis(1200)).await;
        assert!(
            before.iter().any(|l| l.contains("old-3")),
            "append before truncation should stream: {before:?}"
        );

        // Truncate and write fresh, SHORTER content — a respawn rewriting the file.
        std::fs::write(&path, "header\nnew-1\n").unwrap();

        let after = collect_for(&mut rx, Duration::from_millis(3000)).await;
        assert!(
            after.iter().any(|l| l.contains("new-1")),
            "post-truncation content must reach the client, got: {after:?}"
        );
    }

    /// A tail must follow the path, not the inode, when a respawn replaces
    /// the file: the dead process's `err` is renamed to `err.1` and the new
    /// process writes a new `err`. Without `reopen_if_replaced` the stream
    /// keeps reading the renamed file and never shows the new process.
    #[tokio::test]
    async fn a_file_replaced_by_a_respawn_is_followed() {
        let tmp = tempfile::TempDir::new().unwrap();
        let path = tmp.path().join("err");
        std::fs::write(&path, "first-1\n").unwrap();

        let (tx, mut rx) = mpsc::channel::<Result<Event, Infallible>>(100);
        let file = std::fs::File::open(&path).unwrap();
        let mut reader = BufReader::new(file);
        let p = path.clone();
        tokio::spawn(async move {
            let _ = tail_lines_to_channel(&mut reader, &p, &tx, "test").await;
        });
        tokio::time::sleep(Duration::from_millis(50)).await;

        std::fs::rename(&path, tmp.path().join("err.1")).unwrap();
        // LONGER than the old file, so the shrink check cannot be what saves it.
        std::fs::write(&path, "second-life-line-1\nsecond-life-line-2\n").unwrap();

        let after = collect_for(&mut rx, Duration::from_millis(3000)).await;
        assert!(
            after.iter().any(|l| l.contains("second-life-line-1")),
            "the new file's content must reach the client from its start, got: {after:?}"
        );
    }

    /// Drain whatever arrives within `window`, returning the event payloads.
    async fn collect_for(
        rx: &mut mpsc::Receiver<Result<Event, Infallible>>,
        window: Duration,
    ) -> Vec<String> {
        let deadline = tokio::time::Instant::now() + window;
        let mut out = Vec::new();
        while let Ok(Some(Ok(ev))) = tokio::time::timeout_at(deadline, rx.recv()).await {
            out.push(format!("{ev:?}"));
        }
        out
    }
}
