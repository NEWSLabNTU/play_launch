//! HTTP handlers for the web API (event-driven architecture).

use super::WebState;
use crate::{
    diagnostics::{DiagnosticCounts, DiagnosticStatus},
    member_actor::model::HealthSummary,
};
use axum::{
    Json,
    extract::{Path, State},
    http::StatusCode,
    response::{IntoResponse, Response},
};
use serde_json::json;
use std::{collections::HashMap, sync::Arc};

/// RAII guard for tracking operations in progress
struct OperationGuard {
    node_name: String,
    state: Arc<WebState>,
}

impl OperationGuard {
    /// Try to acquire operation lock for a node
    fn try_acquire(node_name: String, state: Arc<WebState>) -> Result<Self, String> {
        {
            let mut ops = state.operations_in_progress.lock().unwrap();
            if ops.contains(&node_name) {
                return Err(format!(
                    "Operation already in progress for node '{}'",
                    node_name
                ));
            }
            ops.insert(node_name.clone());
        }
        Ok(Self { node_name, state })
    }
}

impl Drop for OperationGuard {
    fn drop(&mut self) {
        let mut ops = self.state.operations_in_progress.lock().unwrap();
        ops.remove(&self.node_name);
    }
}

/// Container ROS-name → (canonical id, display name) lookup, shared by
/// `list_nodes` and `get_node` (phase-53.1 — the two used to duplicate the
/// namespace-join + normalization logic).
fn build_container_lookup(
    members: &[crate::member_actor::MemberSummary],
) -> HashMap<String, (String, String)> {
    let mut lookup = HashMap::new();
    for member in members {
        if member.is_container {
            let ros_name = if let Some(ns) = &member.namespace {
                let node_name = member.node_name.as_ref().unwrap_or(&member.name);
                if ns == "/" {
                    format!("/{}", node_name)
                } else if ns.ends_with('/') {
                    format!("{}{}", ns, node_name)
                } else {
                    format!("{}/{}", ns, node_name)
                }
            } else {
                format!("/{}", member.name)
            };
            lookup.insert(ros_name, (member.id.clone(), member.name.clone()));
        }
    }
    lookup
}

/// Resolve a composable's `target_container` (which may lack the leading
/// slash) against the container lookup.
fn resolve_container<'a>(
    lookup: &'a HashMap<String, (String, String)>,
    target: &str,
) -> Option<&'a (String, String)> {
    let normalized = if target.starts_with('/') {
        target.to_string()
    } else {
        format!("/{}", target)
    };
    lookup.get(&normalized).or_else(|| lookup.get(target))
}

/// Level transitions per diagnostic (phase 62 W3).
///
/// Transitions, not samples: a 10 Hz publisher holding one level produces one
/// entry, and replaying a 572k-row corpus retains 189 transitions in total.
/// `dropped` per entry is non-zero only when a diagnostic flapped past the
/// buffer bound, and the UI must show that rather than implying the visible
/// span is the whole run.
pub async fn diagnostics_history(
    State(state): State<Arc<WebState>>,
) -> Json<std::collections::HashMap<String, crate::diagnostics::LevelHistory>> {
    Json(state.diagnostic_registry.all_history())
}

/// Diagnostics that could not be attributed to any spawned member.
///
/// Phase 62 W2. Never empty on a real stack — a hardware bridge publishes
/// sub-checks (`vehicle_interface/can_tx`) that name no node, and issue 0017's
/// un-named nodes land here too whenever interception is off and the identity
/// map is unavailable.
pub async fn list_unmatched_diagnostics(
    State(state): State<Arc<WebState>>,
) -> Json<Vec<crate::diagnostics::DiagnosticStatus>> {
    let nodes = state.member_handle.list_members().await;
    let attributor = crate::diagnostics::attribution::Attributor::new(nodes.iter().map(|n| &n.id));
    let (_badges, unmatched) = state.diagnostic_registry.badges(&attributor);
    Json(unmatched)
}

/// List all nodes - returns JSON
pub async fn list_nodes(
    State(state): State<Arc<WebState>>,
) -> Json<Vec<super::web_types::NodeSummary>> {
    let coordinator = &state.member_handle;
    let nodes = coordinator.list_members().await;
    let _cost = crate::util::self_cost::section(crate::util::self_cost::Subsystem::Web);

    let container_lookup = build_container_lookup(&nodes);

    // Phase 62 W2 — diagnostics badges. Built once per request from the
    // registry's aged view, so every card in a response agrees with every
    // other and with the diagnostics table.
    let attributor = crate::diagnostics::attribution::Attributor::new(nodes.iter().map(|n| &n.id));
    let (badges, _unmatched) = state.diagnostic_registry.badges(&attributor);

    let node_summaries: Vec<_> = nodes
        .iter()
        .map(|member| {
            let mut summary = super::web_types::NodeSummary::from_member_summary(member);
            summary.diagnostic_level = badges.get(&member.id).map(|l| l.as_str().to_string());
            // Populate container_name for composable nodes
            if summary.node_type == super::web_types::NodeType::ComposableNode
                && let Some(ref target) = summary.target_container
                && let Some((id, name)) = resolve_container(&container_lookup, target)
            {
                summary.container_id = Some(id.clone());
                summary.container_name = Some(name.clone());
            }
            summary
        })
        .collect();

    Json(node_summaries)
}

/// Get node details - returns JSON
pub async fn get_node(State(state): State<Arc<WebState>>, Path(name): Path<String>) -> Response {
    let coordinator = &state.member_handle;

    if let Some(member) = coordinator.get_member_state(&name).await {
        let node = super::web_types::NodeSummary::from_member_summary(&member);

        // Convert node_type to string for JSON
        let node_type_str = match node.node_type {
            super::web_types::NodeType::Node => "Node",
            super::web_types::NodeType::Container => "Container",
            super::web_types::NodeType::ComposableNode => "ComposableNode",
        };

        // For composable nodes, resolve the parent container via the same
        // shared helper list_nodes uses (phase-53.1)
        let container_member_name = if node.node_type == super::web_types::NodeType::ComposableNode
        {
            if let Some(ref target) = node.target_container {
                let all_members = coordinator.list_members().await;
                let lookup = build_container_lookup(&all_members);
                resolve_container(&lookup, target).cloned()
            } else {
                None
            }
        } else {
            None
        };

        Json(json!({
            "id": node.id,
            "name": node.name,
            "package": node.package,
            "executable": node.executable,
            "namespace": node.namespace,
            "target_container": node.target_container,
            "container_id": container_member_name.as_ref().map(|(id, _)| id.clone()),
            "container_name": container_member_name.as_ref().map(|(_, name)| name.clone()),
            "status": node.status,
            "pid": node.pid,
            "is_container": node.is_container,
            "node_type": node_type_str,
            "respawn_enabled": node.respawn_enabled,
            "respawn_delay": node.respawn_delay,
            "boundary": node.boundary,
        }))
        .into_response()
    } else {
        (StatusCode::NOT_FOUND, "Node not found").into_response()
    }
}

/// Start a node
pub async fn start_node(State(state): State<Arc<WebState>>, Path(name): Path<String>) -> Response {
    let _guard = match OperationGuard::try_acquire(name.clone(), state.clone()) {
        Ok(guard) => guard,
        Err(e) => return (StatusCode::CONFLICT, e).into_response(),
    };

    let coordinator = &state.member_handle;
    match coordinator.start_member(&name).await {
        Ok(()) => {
            tracing::info!("[Web UI] Sent Start control to '{}'", name);
            (
                StatusCode::ACCEPTED,
                format!("Start request for '{}' sent", name),
            )
                .into_response()
        }
        Err(e) => {
            tracing::warn!("[Web UI] Failed to start '{}': {}", name, e);
            (
                StatusCode::INTERNAL_SERVER_ERROR,
                format!("Failed to start: {}", e),
            )
                .into_response()
        }
    }
}

/// Stop a node
pub async fn stop_node(State(state): State<Arc<WebState>>, Path(name): Path<String>) -> Response {
    let _guard = match OperationGuard::try_acquire(name.clone(), state.clone()) {
        Ok(guard) => guard,
        Err(e) => return (StatusCode::CONFLICT, e).into_response(),
    };

    let coordinator = &state.member_handle;
    match coordinator.stop_member(&name).await {
        Ok(()) => {
            tracing::info!("[Web UI] Sent Stop control to '{}'", name);
            (
                StatusCode::ACCEPTED,
                format!("Stop request for '{}' sent", name),
            )
                .into_response()
        }
        Err(e) => {
            tracing::warn!("[Web UI] Failed to stop '{}': {}", name, e);
            (
                StatusCode::INTERNAL_SERVER_ERROR,
                format!("Failed to stop: {}", e),
            )
                .into_response()
        }
    }
}

/// Restart a node
pub async fn restart_node(
    State(state): State<Arc<WebState>>,
    Path(name): Path<String>,
) -> Response {
    let _guard = match OperationGuard::try_acquire(name.clone(), state.clone()) {
        Ok(guard) => guard,
        Err(e) => return (StatusCode::CONFLICT, e).into_response(),
    };

    let coordinator = &state.member_handle;
    match coordinator.restart_member(&name).await {
        Ok(()) => {
            tracing::info!("[Web UI] Sent Restart control to '{}'", name);
            (
                StatusCode::ACCEPTED,
                format!("Restart request for '{}' sent", name),
            )
                .into_response()
        }
        Err(e) => {
            tracing::warn!("[Web UI] Failed to restart '{}': {}", name, e);
            (
                StatusCode::INTERNAL_SERVER_ERROR,
                format!("Failed to restart: {}", e),
            )
                .into_response()
        }
    }
}

/// Load a composable node (retry loading)
pub async fn load_node(State(state): State<Arc<WebState>>, Path(name): Path<String>) -> Response {
    let _guard = match OperationGuard::try_acquire(name.clone(), state.clone()) {
        Ok(guard) => guard,
        Err(e) => return (StatusCode::CONFLICT, e).into_response(),
    };

    let coordinator = &state.member_handle;
    match coordinator.load_member(&name).await {
        Ok(()) => {
            tracing::info!("[Web UI] Sent Load control to '{}'", name);

            // Get the updated node state and return as JSON
            let nodes = coordinator.list_members().await;
            if let Some(node) = nodes.iter().find(|n| n.id == name) {
                let node_summary = super::web_types::NodeSummary::from_member_summary(node);
                Json(node_summary).into_response()
            } else {
                (
                    StatusCode::ACCEPTED,
                    format!("Load request for '{}' sent", name),
                )
                    .into_response()
            }
        }
        Err(e) => {
            tracing::warn!("[Web UI] Failed to load '{}': {}", name, e);
            (
                StatusCode::INTERNAL_SERVER_ERROR,
                format!("Failed to load: {}", e),
            )
                .into_response()
        }
    }
}

/// Unload a composable node
pub async fn unload_node(State(state): State<Arc<WebState>>, Path(name): Path<String>) -> Response {
    let _guard = match OperationGuard::try_acquire(name.clone(), state.clone()) {
        Ok(guard) => guard,
        Err(e) => return (StatusCode::CONFLICT, e).into_response(),
    };

    let coordinator = &state.member_handle;
    match coordinator.unload_member(&name).await {
        Ok(()) => {
            tracing::info!("[Web UI] Sent Unload control to '{}'", name);

            // Get the updated node state and return as JSON
            let nodes = coordinator.list_members().await;
            if let Some(node) = nodes.iter().find(|n| n.id == name) {
                let node_summary = super::web_types::NodeSummary::from_member_summary(node);
                Json(node_summary).into_response()
            } else {
                (
                    StatusCode::ACCEPTED,
                    format!("Unload request for '{}' sent", name),
                )
                    .into_response()
            }
        }
        Err(e) => {
            tracing::warn!("[Web UI] Failed to unload '{}': {}", name, e);
            (
                StatusCode::INTERNAL_SERVER_ERROR,
                format!("Failed to unload: {}", e),
            )
                .into_response()
        }
    }
}

/// Load all unloaded/failed composable nodes in a container
pub async fn load_all_nodes(
    State(state): State<Arc<WebState>>,
    Path(name): Path<String>,
) -> Response {
    let _guard = match OperationGuard::try_acquire(name.clone(), state.clone()) {
        Ok(guard) => guard,
        Err(e) => return (StatusCode::CONFLICT, e).into_response(),
    };

    let coordinator = &state.member_handle;
    match coordinator.load_all_container_children(&name).await {
        Ok(count) => {
            tracing::info!(
                "[Web UI] Sent Load control to {} composable nodes in '{}'",
                count,
                name
            );
            (
                StatusCode::ACCEPTED,
                format!("Load request sent to {} nodes in '{}'", count, name),
            )
                .into_response()
        }
        Err(e) => {
            tracing::warn!("[Web UI] Failed to load nodes in '{}': {}", name, e);
            (
                StatusCode::INTERNAL_SERVER_ERROR,
                format!("Failed to load nodes: {}", e),
            )
                .into_response()
        }
    }
}

/// Unload all loaded composable nodes in a container
pub async fn unload_all_nodes(
    State(state): State<Arc<WebState>>,
    Path(name): Path<String>,
) -> Response {
    let _guard = match OperationGuard::try_acquire(name.clone(), state.clone()) {
        Ok(guard) => guard,
        Err(e) => return (StatusCode::CONFLICT, e).into_response(),
    };

    let coordinator = &state.member_handle;
    match coordinator.unload_all_container_children(&name).await {
        Ok(count) => {
            tracing::info!(
                "[Web UI] Sent Unload control to {} composable nodes in '{}'",
                count,
                name
            );
            (
                StatusCode::ACCEPTED,
                format!("Unload request sent to {} nodes in '{}'", count, name),
            )
                .into_response()
        }
        Err(e) => {
            tracing::warn!("[Web UI] Failed to unload nodes in '{}': {}", name, e);
            (
                StatusCode::INTERNAL_SERVER_ERROR,
                format!("Failed to unload nodes: {}", e),
            )
                .into_response()
        }
    }
}

/// Toggle respawn for a node
pub async fn toggle_respawn(
    State(state): State<Arc<WebState>>,
    Path((name, enabled)): Path<(String, super::web_types::BoolParam)>,
) -> Response {
    let enabled = enabled.as_bool();
    let coordinator = &state.member_handle;
    match coordinator.toggle_respawn(&name, enabled).await {
        Ok(()) => {
            tracing::info!(
                "[Web UI] Sent ToggleRespawn({}) control to '{}'",
                enabled,
                name
            );
            (
                StatusCode::ACCEPTED,
                format!("Respawn toggle request for '{}' sent", name),
            )
                .into_response()
        }
        Err(e) => {
            tracing::warn!("[Web UI] Failed to toggle respawn for '{}': {}", name, e);
            (
                StatusCode::INTERNAL_SERVER_ERROR,
                format!("Failed to toggle respawn: {}", e),
            )
                .into_response()
        }
    }
}

/// Toggle auto-load for a composable node
pub async fn toggle_auto_load(
    State(state): State<Arc<WebState>>,
    Path((name, enabled)): Path<(String, super::web_types::BoolParam)>,
) -> Response {
    let enabled = enabled.as_bool();
    let coordinator = &state.member_handle;
    match coordinator.toggle_auto_load(&name, enabled).await {
        Ok(()) => {
            tracing::info!("[Web UI] Toggled auto-load to {} for '{}'", enabled, name);
            (
                StatusCode::ACCEPTED,
                format!("Auto-load toggle request for '{}' sent", name),
            )
                .into_response()
        }
        Err(e) => {
            tracing::warn!("[Web UI] Failed to toggle auto-load for '{}': {}", name, e);
            (
                StatusCode::INTERNAL_SERVER_ERROR,
                format!("Failed to toggle auto-load: {}", e),
            )
                .into_response()
        }
    }
}

/// Health summary - returns JSON
pub async fn health_summary(State(state): State<Arc<WebState>>) -> Json<HealthSummary> {
    let coordinator = &state.member_handle;
    let summary = coordinator.get_health_summary().await;
    Json(summary)
}

// ===== Bulk Operations =====

/// Start all nodes and containers
pub async fn start_all(State(state): State<Arc<WebState>>) -> Response {
    let coordinator = &state.member_handle;
    match coordinator.start_all().await {
        Ok(count) => {
            tracing::info!("[Web UI] Sent Start control to {} nodes/containers", count);
            (
                StatusCode::OK,
                format!("Started {} nodes/containers", count),
            )
                .into_response()
        }
        Err(e) => {
            tracing::error!("[Web UI] Failed to start all: {:#}", e);
            (StatusCode::INTERNAL_SERVER_ERROR, format!("Error: {:#}", e)).into_response()
        }
    }
}

/// Stop all nodes and containers
pub async fn stop_all(State(state): State<Arc<WebState>>) -> Response {
    let coordinator = &state.member_handle;
    match coordinator.stop_all().await {
        Ok(count) => {
            tracing::info!("[Web UI] Sent Stop control to {} nodes/containers", count);
            (
                StatusCode::OK,
                format!("Stopped {} nodes/containers", count),
            )
                .into_response()
        }
        Err(e) => {
            tracing::error!("[Web UI] Failed to stop all: {:#}", e);
            (StatusCode::INTERNAL_SERVER_ERROR, format!("Error: {:#}", e)).into_response()
        }
    }
}

/// Restart all nodes and containers
pub async fn restart_all(State(state): State<Arc<WebState>>) -> Response {
    let coordinator = &state.member_handle;
    match coordinator.restart_all().await {
        Ok(count) => {
            tracing::info!(
                "[Web UI] Sent Restart control to {} nodes/containers",
                count
            );
            (
                StatusCode::OK,
                format!("Restarted {} nodes/containers", count),
            )
                .into_response()
        }
        Err(e) => {
            tracing::error!("[Web UI] Failed to restart all: {:#}", e);
            (StatusCode::INTERNAL_SERVER_ERROR, format!("Error: {:#}", e)).into_response()
        }
    }
}

// ===== Diagnostics API =====

// ===== Parameter API (Phase 24) =====

/// Get all parameters for a node
pub async fn get_node_parameters(
    State(state): State<Arc<WebState>>,
    Path(name): Path<String>,
) -> Response {
    let coordinator = &state.member_handle;
    match coordinator
        .get_parameters(&name, unnamed_fqn(&state, &name).await)
        .await
    {
        Ok(params) => Json(params).into_response(),
        Err(e) => {
            let msg = e.to_string();
            if msg.contains("not running") || msg.contains("FQN unknown") {
                (
                    StatusCode::SERVICE_UNAVAILABLE,
                    Json(json!({ "error": msg })),
                )
                    .into_response()
            } else {
                (
                    StatusCode::INTERNAL_SERVER_ERROR,
                    Json(json!({ "error": msg })),
                )
                    .into_response()
            }
        }
    }
}

/// Set a single parameter on a node
pub async fn set_node_parameter(
    State(state): State<Arc<WebState>>,
    Path(name): Path<String>,
    Json(body): Json<super::web_types::SetParamRequest>,
) -> Response {
    let coordinator = &state.member_handle;
    match coordinator
        .set_parameter(
            &name,
            unnamed_fqn(&state, &name).await,
            &body.name,
            body.value,
        )
        .await
    {
        Ok(result) => Json(result).into_response(),
        Err(e) => {
            let msg = e.to_string();
            if msg.contains("not running") || msg.contains("FQN unknown") {
                (
                    StatusCode::SERVICE_UNAVAILABLE,
                    Json(json!({ "error": msg })),
                )
                    .into_response()
            } else {
                (
                    StatusCode::INTERNAL_SERVER_ERROR,
                    Json(json!({ "error": msg })),
                )
                    .into_response()
            }
        }
    }
}

// ===== Diagnostics API =====

/// List all current diagnostics (latest status for each hardware_id/name)
pub async fn list_diagnostics(
    State(state): State<Arc<WebState>>,
) -> Result<Json<Vec<DiagnosticStatus>>, StatusCode> {
    let diagnostics = state.diagnostic_registry.list_all();
    Ok(Json(diagnostics))
}

/// Get diagnostic counts by level (OK/WARNING/ERROR/STALE)
pub async fn get_diagnostic_counts(
    State(state): State<Arc<WebState>>,
) -> Result<Json<DiagnosticCounts>, StatusCode> {
    let counts = state.diagnostic_registry.get_counts();
    Ok(Json(counts))
}

// ===== Health =====

pub fn health_unavailable() -> Response {
    (
        StatusCode::CONFLICT,
        Json(json!({ "error": "this run has no health task" })),
    )
        .into_response()
}

/// Open and recently closed issues, and play_launch's own cost.
pub async fn get_health(State(state): State<Arc<WebState>>) -> Response {
    let Some(rx) = &state.health else {
        return health_unavailable();
    };
    let snap = rx.borrow().clone();
    Json(&*snap).into_response()
}

/// The DDS report as plain text, to copy (phase 89 D4).
pub async fn get_dds_report(State(state): State<Arc<WebState>>) -> Response {
    let Some(rx) = &state.health else {
        return health_unavailable();
    };
    let text = rx.borrow().dds_report.clone();
    (
        [(
            axum::http::header::CONTENT_TYPE,
            "text/plain; charset=utf-8",
        )],
        text,
    )
        .into_response()
}

/// The startup timeline: per member, spawn, first endpoint, first publish,
/// load and readiness, in ms since the run started.
pub async fn get_startup(State(state): State<Arc<WebState>>) -> Response {
    let Some(rx) = &state.startup else {
        return health_unavailable();
    };
    let snap = rx.borrow().clone();
    Json(&*snap).into_response()
}

/// Triggered edges and the chains they form (`interception/chains.rs`), as of
/// the last Entities snapshot. Empty until a node republishes a stamp it took.
pub async fn get_chains(State(state): State<Arc<WebState>>) -> Response {
    let Some(rx) = &state.entities else {
        return entities_unavailable();
    };
    let snap = rx.borrow().chains.clone().unwrap_or_default();
    Json(snap).into_response()
}

#[derive(serde::Deserialize)]
pub struct ChainPathsQuery {
    from: String,
    to: String,
}

/// Paths from a source topic to a sink over observed edges, the sink's data
/// age, and the budget a contract's scope path puts on that pair, if any.
pub async fn get_chain_paths(
    State(state): State<Arc<WebState>>,
    axum::extract::Query(q): axum::extract::Query<ChainPathsQuery>,
) -> Response {
    let Some(rx) = &state.entities else {
        return entities_unavailable();
    };
    let snap = rx.borrow().chains.clone().unwrap_or_default();
    let (paths, truncated) = snap.paths(&q.from, &q.to);
    let sink_age = snap.ages.iter().find(|a| a.topic == q.to);
    let budget = state
        .scope_paths
        .iter()
        .find(|p| {
            p.max_latency_ms.is_some()
                && p.input_topics.contains(&q.from)
                && p.output_topics.contains(&q.to)
        })
        .map(|p| json!({ "name": p.name, "max_latency_ms": p.max_latency_ms }));
    Json(json!({
        "version": crate::interception::CHAINS_FORMAT,
        "from": q.from,
        "to": q.to,
        "paths": paths,
        "truncated": truncated,
        "sink_age": sink_age,
        "budget": budget,
    }))
    .into_response()
}

// ===== Entities (live endpoints) =====

/// Rows sent when the client did not ask for `?all=1`: the busiest, plus
/// every flagged row further down.
pub const ENTITIES_TOP_ROWS: usize = 200;

#[derive(serde::Deserialize, Default)]
pub struct EntitiesQuery {
    #[serde(default)]
    all: Option<u8>,
}

impl EntitiesQuery {
    pub fn all(&self) -> bool {
        self.all.is_some_and(|v| v != 0)
    }
}

pub fn entities_unavailable() -> Response {
    (
        StatusCode::CONFLICT,
        Json(json!({
            "error": "no live traffic: interception (with stats) is off for this run; \
                      start it with --interception on",
        })),
    )
        .into_response()
}

/// The current live snapshot of every publisher and subscription.
pub async fn get_entities(
    State(state): State<Arc<WebState>>,
    axum::extract::Query(q): axum::extract::Query<EntitiesQuery>,
) -> Response {
    let Some(rx) = &state.entities else {
        return entities_unavailable();
    };
    let snap = rx.borrow().clone();
    if q.all() {
        Json(&*snap).into_response()
    } else {
        Json(snap.trimmed(ENTITIES_TOP_ROWS)).into_response()
    }
}

// ===== events.jsonl recording =====

pub(super) fn event_recording_state(state: &WebState) -> serde_json::Value {
    match &state.events_switch {
        Some(sw) => json!({
            "available": sw.available(),
            "recording": sw.is_on(),
            "records": sw.records(),
        }),
        None => json!({ "available": false, "recording": false, "records": 0 }),
    }
}

/// Whether `interception/events.jsonl` is being written, and how many lines
/// it has. `available: false` means this run has no messages to record
/// (interception or `stats` is off).
pub async fn get_event_recording(State(state): State<Arc<WebState>>) -> Response {
    Json(event_recording_state(&state)).into_response()
}

#[derive(serde::Deserialize)]
pub struct EventRecordingRequest {
    enabled: bool,
}

/// Start or stop writing `interception/events.jsonl`. The change takes effect
/// on the interception task's next poll (10 ms); stopping flushes the file,
/// and starting again appends to it.
pub async fn set_event_recording(
    State(state): State<Arc<WebState>>,
    Json(req): Json<EventRecordingRequest>,
) -> Response {
    let accepted = state
        .events_switch
        .as_ref()
        .is_some_and(|sw| sw.set(req.enabled));
    if !accepted {
        return (
            StatusCode::CONFLICT,
            Json(json!({
                "error": "this run has no messages to record: interception or \
                          interception.stats is off (restart with --interception on)",
            })),
        )
            .into_response();
    }
    Json(event_recording_state(&state)).into_response()
}

// ===== Graph API (Phase 25) =====

/// The members as the graph matches them (phase 108).
async fn graph_members(state: &WebState) -> Vec<crate::ros::graph_builder::MemberRef> {
    use crate::{
        member_actor::MemberType,
        ros::graph_builder::{MemberRef, NodeRole},
    };
    let members = state.member_handle.list_members().await;
    let lookup = build_container_lookup(&members);
    let mut out = Vec::with_capacity(members.len());
    for m in &members {
        let role = match m.member_type {
            MemberType::Node => NodeRole::Process,
            MemberType::Container => NodeRole::Container,
            MemberType::ComposableNode => NodeRole::Composable,
        };
        let container_fqn = m.target_container.as_deref().and_then(|target| {
            let (id, _) = resolve_container(&lookup, target)?;
            lookup
                .iter()
                .find(|(_, (cid, _))| cid == id)
                .map(|(fqn, _)| fqn.clone())
        });
        // An unnamed node's FQN-map entry is its launch key, not a ROS name
        // (#0017), so it is matched by the interceptor or its namespace.
        let unnamed = role == NodeRole::Process && !m.ros_name_known;
        let fqn = if unnamed {
            None
        } else {
            state.member_handle.known_fqn(&m.id).await
        };
        out.push(MemberRef {
            id: m.id.clone(),
            role,
            fqn,
            model_fqn: model_fqn_of(&m.id),
            namespace: m.namespace.clone().unwrap_or_else(|| "/".into()),
            unnamed,
            container_fqn,
        });
    }
    out
}

/// The model FQN in a member id (`node:/gc/talker-1#2` -> `/gc/talker-1`),
/// which is the key the interceptor reports a process by.
fn model_fqn_of(id: &str) -> String {
    let path = id.split_once(':').map_or(id, |(_, p)| p);
    path.split('#').next().unwrap_or(path).to_string()
}

fn traffic_rows(state: &WebState) -> Option<Vec<crate::ros::graph_builder::TrafficRow>> {
    let rx = state.entities.as_ref()?;
    let snap = rx.borrow().clone();
    Some(crate::ros::graph_builder::TrafficRow::from_entities(&snap))
}

/// One graph read, assembled (phase 108). Off the async workers: the rcl
/// queries are synchronous and O(topics + nodes).
pub(super) async fn graph_snapshot(
    state: &WebState,
) -> eyre::Result<crate::ros::graph_builder::GraphSnapshot> {
    let ros_node = state
        .member_handle
        .ros_node()
        .ok_or_else(|| eyre::eyre!("ROS node not available"))?;
    let members = graph_members(state).await;
    let traffic = traffic_rows(state);
    let own_prefix = format!("/play_launch_{}", std::process::id());
    tokio::task::spawn_blocking(move || {
        let raw = crate::ros::graph_builder::read_graph(&ros_node)?;
        Ok(crate::ros::graph_builder::assemble(
            raw,
            &members,
            traffic.as_deref(),
            &own_prefix,
        ))
    })
    .await?
}

/// The whole graph: nodes with their endpoints, topics with traffic,
/// services and actions.
pub async fn get_graph(State(state): State<Arc<WebState>>) -> Response {
    match graph_snapshot(&state).await {
        Ok(snapshot) => Json(snapshot).into_response(),
        Err(e) => (
            StatusCode::INTERNAL_SERVER_ERROR,
            Json(json!({ "error": e.to_string() })),
        )
            .into_response(),
    }
}

/// One member's slice of the graph: the node(s) it is, and the topics,
/// services and actions they name. The same snapshot the graph view reads.
pub async fn get_node_topics(
    State(state): State<Arc<WebState>>,
    Path(name): Path<String>,
) -> Response {
    match graph_snapshot(&state).await {
        Ok(snapshot) => match snapshot.node_slice(&name) {
            Some(slice) => Json(slice).into_response(),
            None => (
                StatusCode::SERVICE_UNAVAILABLE,
                Json(json!({
                    "error": format!("Node '{name}' is not on the ROS graph, or its ROS name is unknown")
                })),
            )
                .into_response(),
        },
        Err(e) => (
            StatusCode::INTERNAL_SERVER_ERROR,
            Json(json!({ "error": e.to_string() })),
        )
            .into_response(),
    }
}

/// An unnamed member's ROS name, for the parameter calls: its FQN-map entry
/// is its launch key (#0017), so the name comes from the interceptor, else
/// from the graph's namespace match.
async fn unnamed_fqn(state: &WebState, member_id: &str) -> Option<String> {
    let member = state.member_handle.get_member_state(member_id).await?;
    if member.member_type != crate::member_actor::MemberType::Node || member.ros_name_known {
        return None;
    }
    if let Some(rows) = traffic_rows(state)
        && let Some(fqn) =
            crate::ros::graph_builder::interception_fqn(&rows, &model_fqn_of(member_id))
    {
        return Some(fqn);
    }
    let snapshot = graph_snapshot(state).await.ok()?;
    snapshot
        .nodes
        .into_iter()
        .find(|n| n.member_id.as_deref() == Some(member_id))
        .map(|n| n.fqn)
}

/// Get the launch tree (scope table + node→scope mapping).
/// Static data — scopes don't change during replay.
pub async fn get_launch_tree(State(state): State<Arc<WebState>>) -> Json<serde_json::Value> {
    let tree = state.launch_tree.read().unwrap_or_else(|e| e.into_inner());
    Json(json!({
        "scopes": tree.0,
        "node_scopes": tree.1,
    }))
}
