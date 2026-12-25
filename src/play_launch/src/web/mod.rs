//! Web server module for the play_launch web UI.
//!
//! Provides a web interface for monitoring and controlling ROS nodes.

use crate::{diagnostics::DiagnosticRegistry, member_actor::MemberHandle};
use axum::{
    Router,
    http::{StatusCode, header},
    response::{IntoResponse, Response},
    routing::{get, post},
};
use ros_launch_resolve::ros::launch_dump::ScopeEntry;
use rust_embed::Embed;
use std::{
    collections::HashSet,
    net::SocketAddr,
    path::PathBuf,
    sync::{Arc, Mutex},
};
use tower_http::cors::{Any, CorsLayer};
use tracing::{info, warn};

mod broadcaster;
mod delta;
mod handlers;
mod metrics_broadcaster;
mod origin_guard;
pub mod selection;
mod sse;
mod sse_gzip;
pub mod web_types;

pub use broadcaster::StateEventBroadcaster;
pub use metrics_broadcaster::{SystemMetricsBroadcaster, SystemStatsSnapshot};

/// Embedded static assets for the web UI
#[derive(Embed)]
#[folder = "src/web/assets/"]
struct Assets;

/// Shared state for the web server
pub struct WebState {
    /// Handle for actor control and state queries (Arc for sharing)
    pub member_handle: Arc<MemberHandle>,
    /// Base log directory (used for log file access)
    #[allow(dead_code)]
    pub log_dir: PathBuf,
    /// Track nodes currently being operated on (to prevent racing conditions)
    pub operations_in_progress: Mutex<HashSet<String>>,
    /// Broadcaster for state events to SSE clients
    pub state_broadcaster: Arc<StateEventBroadcaster>,
    /// Diagnostic registry for storing diagnostic data
    pub diagnostic_registry: Arc<DiagnosticRegistry>,
    /// Broadcaster for system metrics to SSE clients (None when monitoring disabled)
    pub metrics_broadcaster: Option<Arc<SystemMetricsBroadcaster>>,
    /// The Launch tree: the scope table (from the SystemModel or the
    /// in-memory dump) and member id -> scope. A Reload replaces it.
    pub launch_tree: std::sync::RwLock<selection::LaunchTree>,
    /// The `events.jsonl` switch (`/api/interception/events`). `None` when
    /// the caller did not hand one over.
    pub events_switch: Option<Arc<crate::interception::EventsSwitch>>,
    /// The Entities page's 1 Hz snapshot. `None` when this run does not
    /// intercept with `stats`, so there is nothing to show.
    pub entities: Option<tokio::sync::watch::Receiver<Arc<crate::interception::EntitySnapshot>>>,
    /// The Health page's snapshot. `None` when the caller runs no health task.
    pub health: Option<tokio::sync::watch::Receiver<Arc<crate::health::HealthSnapshot>>>,
    /// The startup timeline (`GET /api/startup`). `None` without a health task.
    pub startup: Option<tokio::sync::watch::Receiver<Arc<crate::health::startup::StartupTimeline>>>,
    /// Scope paths the contract declares, for the chain view's budget line.
    pub scope_paths: Vec<crate::runtime_enforcement::view::ScopePathView>,
    /// Phase 106: the Launch tree's switches. `None` for a run with no tree.
    pub selection: Option<Arc<selection::SelectionState>>,
}

impl WebState {
    /// Create a new WebState
    pub fn new(
        member_handle: Arc<MemberHandle>,
        log_dir: PathBuf,
        state_broadcaster: Arc<StateEventBroadcaster>,
        diagnostic_registry: Arc<DiagnosticRegistry>,
        metrics_broadcaster: Option<Arc<SystemMetricsBroadcaster>>,
        scopes: Vec<ScopeEntry>,
        node_scope_map: std::collections::HashMap<String, usize>,
    ) -> Self {
        Self {
            member_handle,
            log_dir,
            operations_in_progress: Mutex::new(HashSet::new()),
            state_broadcaster,
            diagnostic_registry,
            metrics_broadcaster,
            launch_tree: std::sync::RwLock::new((scopes, node_scope_map)),
            events_switch: None,
            entities: None,
            health: None,
            startup: None,
            scope_paths: Vec::new(),
            selection: None,
        }
    }

    /// Hand over the Launch tree's switches (phase 106).
    pub fn with_selection(mut self, selection: Arc<selection::SelectionState>) -> Self {
        self.selection = Some(selection);
        self
    }

    /// Hand over the contract's scope paths (their budgets).
    pub fn with_scope_paths(
        mut self,
        scope_paths: Vec<crate::runtime_enforcement::view::ScopePathView>,
    ) -> Self {
        self.scope_paths = scope_paths;
        self
    }

    /// Hand over the receiving end of the Health snapshot.
    pub fn with_health(
        mut self,
        rx: Option<tokio::sync::watch::Receiver<Arc<crate::health::HealthSnapshot>>>,
    ) -> Self {
        self.health = rx;
        self
    }

    /// Hand over the receiving end of the startup timeline.
    pub fn with_startup(
        mut self,
        rx: Option<tokio::sync::watch::Receiver<Arc<crate::health::startup::StartupTimeline>>>,
    ) -> Self {
        self.startup = rx;
        self
    }

    /// Hand over the receiving end of the Entities snapshot.
    pub fn with_entities(
        mut self,
        rx: Option<tokio::sync::watch::Receiver<Arc<crate::interception::EntitySnapshot>>>,
    ) -> Self {
        self.entities = rx;
        self
    }

    /// Hand over the run's `events.jsonl` switch.
    pub fn with_events_switch(mut self, switch: Arc<crate::interception::EventsSwitch>) -> Self {
        self.events_switch = Some(switch);
        self
    }
}

/// Serve embedded static files
/// One hash over every embedded asset: what the page compares when it
/// reconnects, to tell a play_launch with other assets from the one that
/// served it (`x-play-launch-assets`, `sse.js::checkAssets`).
fn assets_version() -> &'static str {
    static VERSION: std::sync::OnceLock<String> = std::sync::OnceLock::new();
    VERSION.get_or_init(|| {
        use std::hash::{Hash, Hasher};
        let mut names: Vec<_> = Assets::iter().collect();
        names.sort();
        let mut h = std::collections::hash_map::DefaultHasher::new();
        for name in names {
            name.hash(&mut h);
            if let Some(f) = Assets::get(&name) {
                f.metadata.sha256_hash().hash(&mut h);
            }
        }
        format!("{:016x}", h.finish())
    })
}

/// An embedded file. `Cache-Control: no-cache` with an `ETag` of its own
/// hash: a browser keeps a copy but asks before using it, so a reload after
/// a rebuild never mixes old and new modules (which is what an open tab on
/// an old build looks like after play_launch restarts), and an unchanged
/// file costs a 304.
async fn serve_static(path: &str, headers: &axum::http::HeaderMap) -> Response {
    let path = if path.is_empty() || path == "/" {
        "index.html"
    } else {
        path.trim_start_matches('/')
    };

    match Assets::get(path) {
        Some(content) => {
            let etag = format!(
                "\"{}\"",
                content
                    .metadata
                    .sha256_hash()
                    .iter()
                    .take(12)
                    .map(|b| format!("{b:02x}"))
                    .collect::<String>()
            );
            let common = [
                (header::CACHE_CONTROL, "no-cache".to_string()),
                (header::ETAG, etag.clone()),
                (
                    header::HeaderName::from_static("x-play-launch-assets"),
                    assets_version().to_string(),
                ),
            ];
            if headers
                .get(header::IF_NONE_MATCH)
                .and_then(|v| v.to_str().ok())
                .is_some_and(|v| v.split(',').any(|t| t.trim() == etag))
            {
                return (StatusCode::NOT_MODIFIED, common).into_response();
            }
            let mime = mime_guess::from_path(path).first_or_octet_stream();
            (
                StatusCode::OK,
                common,
                [(header::CONTENT_TYPE, mime.as_ref().to_string())],
                content.data.into_owned(),
            )
                .into_response()
        }
        None => (StatusCode::NOT_FOUND, "Not Found").into_response(),
    }
}

/// Handler for the root path - serves index.html
async fn index_handler(headers: axum::http::HeaderMap) -> Response {
    serve_static("index.html", &headers).await
}

/// Handler for static assets
async fn static_handler(
    axum::extract::Path(path): axum::extract::Path<String>,
    headers: axum::http::HeaderMap,
) -> Response {
    serve_static(&path, &headers).await
}

/// Create the web server router
pub fn create_router(
    state: Arc<WebState>,
    bind_addr: &str,
    port: u16,
    token: Option<String>,
) -> Router {
    // Who may change anything: our own page only (phase 105 W1). CORS below
    // decides only who may READ an answer, which does not stop a cross-site
    // POST from acting.
    let bind_ip: std::net::IpAddr = bind_addr
        .parse()
        .unwrap_or(std::net::IpAddr::V4(std::net::Ipv4Addr::LOCALHOST));
    let policy = Arc::new(origin_guard::OriginPolicy::new(bind_ip, port).with_token(token));

    // CORS policy based on bind address:
    // - unspecified (0.0.0.0, ::): intentionally network-exposed → allow any
    //   origin (user explicitly opts in via --web-addr 0.0.0.0:PORT)
    // - 127.0.0.1: localhost only → restrict to localhost origins
    // - specific IP: restrict to that IP + localhost
    let cors = if policy.exposed() {
        CorsLayer::new()
            .allow_origin(Any)
            .allow_methods(Any)
            .allow_headers(Any)
    } else {
        let mut origins = vec![
            format!("http://{}:{}", bind_addr, port)
                .parse::<axum::http::HeaderValue>()
                .expect("valid origin"),
        ];
        if bind_addr != "127.0.0.1" {
            origins.push(
                format!("http://127.0.0.1:{}", port)
                    .parse()
                    .expect("valid origin"),
            );
        }
        origins.push(
            format!("http://localhost:{}", port)
                .parse()
                .expect("valid origin"),
        );
        CorsLayer::new()
            .allow_origin(origins)
            .allow_methods(Any)
            .allow_headers(Any)
    };

    Router::new()
        // Static files
        .route("/", get(index_handler))
        .route("/assets/*path", get(static_handler))
        // API endpoints
        .route("/api/nodes", get(handlers::list_nodes))
        .route("/api/nodes/:name", get(handlers::get_node))
        .route("/api/nodes/:name/start", post(handlers::start_node))
        .route("/api/nodes/:name/stop", post(handlers::stop_node))
        .route("/api/nodes/:name/restart", post(handlers::restart_node))
        .route("/api/nodes/:name/load", post(handlers::load_node))
        .route("/api/nodes/:name/unload", post(handlers::unload_node))
        .route("/api/nodes/:name/load-all", post(handlers::load_all_nodes))
        .route(
            "/api/nodes/:name/unload-all",
            post(handlers::unload_all_nodes),
        )
        .route(
            "/api/nodes/:name/respawn/:enabled",
            post(handlers::toggle_respawn),
        )
        .route(
            "/api/nodes/:name/auto-load/:enabled",
            post(handlers::toggle_auto_load),
        )
        .route(
            "/api/nodes/:name/parameters",
            get(handlers::get_node_parameters).post(handlers::set_node_parameter),
        )
        .route("/api/nodes/:name/topics", get(handlers::get_node_topics))
        .route("/api/graph", get(handlers::get_graph))
        .route("/api/launch-tree", get(handlers::get_launch_tree))
        .route(
            "/api/nodes/:name/restart-with",
            post(selection::restart_with),
        )
        .route("/api/selection", get(selection::get_selection))
        .route("/api/selection/check", post(selection::check))
        .route("/api/selection/apply", post(selection::apply))
        .route("/api/selection/reload", post(selection::reload))
        .route("/api/selection/export", post(selection::export))
        .route("/api/selection/export/:file", get(selection::export_zip))
        .route("/api/health/issues", get(handlers::get_health))
        .route("/api/health/dds_report", get(handlers::get_dds_report))
        .route("/api/startup", get(handlers::get_startup))
        .route("/api/chains", get(handlers::get_chains))
        .route("/api/chains/paths", get(handlers::get_chain_paths))
        .route("/api/health/issues/stream", get(sse::stream_health))
        .route("/api/entities", get(handlers::get_entities))
        .route("/api/entities/stream", get(sse::stream_entities))
        .route(
            "/api/interception/events",
            get(handlers::get_event_recording).post(handlers::set_event_recording),
        )
        .route("/api/health", get(handlers::health_summary))
        // Bulk operations
        .route("/api/nodes/start-all", post(handlers::start_all))
        .route("/api/nodes/stop-all", post(handlers::stop_all))
        .route("/api/nodes/restart-all", post(handlers::restart_all))
        // Diagnostics endpoints
        .route("/api/diagnostics/list", get(handlers::list_diagnostics))
        // Phase 62 W2 — the diagnostics that matched no spawned member. The
        // acceptance criteria require this be visible rather than silently
        // dropped: on the measured corpus it holds five hardware-bridge
        // sub-checks, and a UI that showed only the attributed ones would
        // imply those had gone away.
        .route(
            "/api/diagnostics/unmatched",
            get(handlers::list_unmatched_diagnostics),
        )
        .route(
            "/api/diagnostics/counts",
            get(handlers::get_diagnostic_counts),
        )
        // SSE endpoint for the diagnostics table. `list` and `counts` remain
        // for one-shot callers (scripts, curl); the web UI uses this.
        // Phase 62 W3 — per-diagnostic level transitions for the strip.
        .route(
            "/api/diagnostics/history",
            get(handlers::diagnostics_history),
        )
        .route("/api/diagnostics/stream", get(sse::stream_diagnostics))
        // SSE endpoints for log streaming
        .route("/api/nodes/:name/logs/stdout", get(sse::stream_stdout))
        .route("/api/nodes/:name/logs/stderr", get(sse::stream_stderr))
        // SSE endpoint for state updates
        .route("/api/state/updates", get(sse::stream_state_updates))
        // The members' stderr activity, for the pages that show it (#272)
        .route("/api/activity/stream", get(sse::stream_activity))
        // SSE endpoints for metrics streaming
        .route("/api/metrics/system", get(sse::stream_system_metrics))
        .route("/api/metrics/node/:name", get(sse::stream_node_metrics))
        .layer(cors)
        .layer(axum::middleware::from_fn(move |req, next| {
            origin_guard::guard(policy.clone(), req, next)
        }))
        // The SSE streams, which `CompressionLayer` leaves alone, gzipped
        // with a flush after every event (#272).
        .layer(axum::middleware::from_fn(sse_gzip::gzip_sse))
        .layer(tower_http::compression::CompressionLayer::new().gzip(true))
        .with_state(state)
}

/// Run the web server with graceful shutdown support
pub async fn run_server(
    state: Arc<WebState>,
    bind_addr: &str,
    port: u16,
    token: Option<String>,
    shutdown: tokio::sync::watch::Receiver<bool>,
) -> eyre::Result<()> {
    let has_token = token.as_deref().is_some_and(|t| !t.is_empty());
    let app = create_router(state, bind_addr, port, token);

    // Parse bind address
    let ip: std::net::IpAddr = bind_addr
        .parse()
        .map_err(|e| eyre::eyre!("Invalid bind address '{}': {}", bind_addr, e))?;
    let addr = SocketAddr::new(ip, port);

    if ip.is_unspecified() && !has_token {
        warn!(
            "Web UI is exposed to network ({bind_addr}) with no token: any host that can \
             reach it can stop and start nodes. Set --web-token or $PLAY_LAUNCH_WEB_TOKEN."
        );
    } else if ip.is_unspecified() {
        info!("Web UI is exposed to network ({bind_addr}); every request needs the token");
    }

    let listener = tokio::net::TcpListener::bind(addr).await?;

    // Wait for shutdown signal
    axum::serve(listener, app)
        .with_graceful_shutdown(async move {
            let mut shutdown = shutdown;
            loop {
                if *shutdown.borrow() {
                    break;
                }
                if shutdown.changed().await.is_err() {
                    break;
                }
            }
            info!("Web server shutting down...");
        })
        .await
        .map_err(|e| eyre::eyre!("Web server error: {}", e))?;

    Ok(())
}
