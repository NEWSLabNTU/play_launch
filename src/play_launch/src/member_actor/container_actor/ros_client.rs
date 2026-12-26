//! ROS-side interface of a container (phase-51.4): the Load/List/Unload
//! service clients, the ComponentEvent subscription, ALL container service
//! name construction, and the service-call implementations.
//!
//! Grep gate: `format!("…/_container/…")` exists only here.

use super::timing::{
    LIST_VERIFY_TIMEOUT, LoadTimings, SERVICE_NOT_READY_LOG_INTERVAL, SERVICE_POLL_INTERVAL,
};
use crate::member_actor::container_control::{LoadError, LoadNodeResponse, LoadParams};
use eyre::{Context as _, Result};
use rclrs::IntoPrimitiveOptions;
use std::sync::Arc;
use tracing::{debug, info, warn};

/// Capacity of the ComponentEvent bridge channel (phase-52.5, issue 0005).
/// The producer is the DDS callback thread; the old unbounded channel had
/// no backpressure. On overflow the NEWEST event is dropped (try_send) and
/// counted — the stuck-Loading promoter and ListNodes verification recover
/// from individual lost events, so dropping beats unbounded growth.
const COMPONENT_EVENT_BRIDGE_CAPACITY: usize = 1024;

/// The per-kind suffix of a container's `_container` interfaces.
#[derive(Debug, Clone, Copy)]
pub(super) enum ServiceKind {
    LoadNode,
    ListNodes,
    UnloadNode,
    ComponentEvents,
}

impl ServiceKind {
    pub(super) fn suffix(self) -> &'static str {
        match self {
            ServiceKind::LoadNode => "/_container/load_node",
            ServiceKind::ListNodes => "/_container/list_nodes",
            ServiceKind::UnloadNode => "/_container/unload_node",
            ServiceKind::ComponentEvents => "/_container/component_events",
        }
    }
}

/// The ONE place a container service/topic name is built from a container's
/// fully-qualified node name.
pub(super) fn container_service(container_fqn: &str, kind: ServiceKind) -> String {
    format!("{}{}", container_fqn, kind.suffix())
}

/// Outcome of a post-timeout ListNodes verification.
pub(super) enum VerifyOutcome {
    /// Component is present; carries its unique_id.
    Present(u64),
    /// Container answered and the component is definitively absent.
    Absent,
    /// Container did not answer (busy executor / blocked ctor) — unknown.
    Unavailable,
}

/// ROS clients + event subscription for one container. Created when the
/// container process starts, cleared on exit/restart so a respawn gets
/// fresh clients.
#[derive(Default)]
pub(super) struct ContainerClients {
    /// ROS service client for LoadNode
    pub(super) load_client: Option<rclrs::Client<composition_interfaces::srv::LoadNode>>,
    /// ListNodes client — verifies whether a timed-out LoadNode actually
    /// landed before retrying (LoadNode is not idempotent).
    pub(super) list_client: Option<rclrs::Client<composition_interfaces::srv::ListNodes>>,
    /// ROS service client for UnloadNode
    pub(super) unload_client: Option<rclrs::Client<composition_interfaces::srv::UnloadNode>>,
    /// ROS subscription for ComponentEvent messages (Phase 19.4a)
    pub(super) component_event_sub:
        Option<rclrs::Subscription<play_launch_msgs::msg::ComponentEvent>>,
    /// Receiver for ComponentEvent messages bridged from ROS callback
    /// (bounded — see [`COMPONENT_EVENT_BRIDGE_CAPACITY`])
    pub(super) component_event_rx:
        Option<tokio::sync::mpsc::Receiver<play_launch_msgs::msg::ComponentEvent>>,
}

impl ContainerClients {
    /// Whether the ComponentEvent subscription is live (play_launch
    /// containers) — the authoritative load-result path.
    pub(super) fn has_event_sub(&self) -> bool {
        self.component_event_sub.is_some()
    }

    /// Release all clients and the event subscription so they're recreated
    /// on restart.
    pub(super) fn clear(&mut self) {
        // Through `util::teardown`: destroying one publishes to every peer,
        // which blocks on a dead one. A spawned load holding a clone keeps
        // nothing alive past a leak, since the leaked copy never drops.
        crate::util::teardown::release((
            self.load_client.take(),
            self.list_client.take(),
            self.unload_client.take(),
            self.component_event_sub.take(),
        ));
        self.component_event_rx = None;
    }
}

impl Drop for ContainerClients {
    /// The actor's end, on any path: the same release as [`Self::clear`].
    fn drop(&mut self) {
        self.clear();
    }
}

impl ContainerClients {
    /// Create the service clients (+ ComponentEvent subscription for
    /// play_launch containers) against a freshly started container.
    /// Failures are logged, not fatal — loads/unloads will surface errors.
    pub(super) fn create(
        &mut self,
        actor_name: &str,
        ros_node: &Arc<rclrs::Node>,
        container_fqn: &str,
        use_component_events: bool,
    ) {
        let load_name = container_service(container_fqn, ServiceKind::LoadNode);
        debug!(
            "{}: Creating LoadNode service client for {}",
            actor_name, load_name
        );
        match ros_node.create_client::<composition_interfaces::srv::LoadNode>(&load_name) {
            Ok(client) => {
                self.load_client = Some(client);
                debug!(
                    "{}: LoadNode service client created successfully",
                    actor_name
                );
            }
            Err(e) => {
                warn!(
                    "{}: Failed to create LoadNode service client: {:#}",
                    actor_name, e
                );
                // Don't fail the container - composable nodes will get errors when trying to load
            }
        }

        // ListNodes client (for post-timeout load verification)
        let list_name = container_service(container_fqn, ServiceKind::ListNodes);
        match ros_node.create_client::<composition_interfaces::srv::ListNodes>(&list_name) {
            Ok(client) => {
                self.list_client = Some(client);
            }
            Err(e) => {
                warn!(
                    "{}: Failed to create ListNodes service client: {:#}",
                    actor_name, e
                );
            }
        }

        let unload_name = container_service(container_fqn, ServiceKind::UnloadNode);
        debug!(
            "{}: Creating UnloadNode service client for {}",
            actor_name, unload_name
        );
        match ros_node.create_client::<composition_interfaces::srv::UnloadNode>(&unload_name) {
            Ok(client) => {
                self.unload_client = Some(client);
                debug!(
                    "{}: UnloadNode service client created successfully",
                    actor_name
                );
            }
            Err(e) => {
                warn!(
                    "{}: Failed to create UnloadNode service client: {:#}",
                    actor_name, e
                );
                // Don't fail the container - composable nodes will get errors when trying to unload
            }
        }

        // Phase 19.4a: ComponentEvent subscription — only when using
        // play_launch_container (not stock containers).
        if use_component_events {
            let event_topic = container_service(container_fqn, ServiceKind::ComponentEvents);
            debug!(
                "{}: Creating ComponentEvent subscription on {}",
                actor_name, event_topic
            );

            let (event_tx, event_rx) = tokio::sync::mpsc::channel(COMPONENT_EVENT_BRIDGE_CAPACITY);
            let dropped = Arc::new(std::sync::atomic::AtomicU64::new(0));
            let actor_name_owned = actor_name.to_string();
            match ros_node.create_subscription(
                event_topic
                    .as_str()
                    .reliable()
                    .transient_local()
                    .keep_last(100),
                move |msg: play_launch_msgs::msg::ComponentEvent| {
                    if event_tx.try_send(msg).is_err() {
                        // Bridge full (or actor gone): drop + count. Power-of-two
                        // logging keeps the DDS callback thread cheap.
                        let n = dropped.fetch_add(1, std::sync::atomic::Ordering::Relaxed) + 1;
                        if n.is_power_of_two() {
                            tracing::warn!(
                                "{}: {} ComponentEvent(s) dropped (bridge full/closed)",
                                actor_name_owned,
                                n
                            );
                        }
                    }
                },
            ) {
                Ok(sub) => {
                    self.component_event_sub = Some(sub);
                    self.component_event_rx = Some(event_rx);
                    debug!(
                        "{}: ComponentEvent subscription created successfully",
                        actor_name
                    );
                }
                Err(e) => {
                    warn!(
                        "{}: Failed to create ComponentEvent subscription: {:#}",
                        actor_name, e
                    );
                }
            }
        } else {
            debug!(
                "{}: Skipping ComponentEvent subscription (stock container)",
                actor_name
            );
        }
    }
}

/// Call the LoadNode ROS service for a composable node.
///
/// Standalone so it can be spawned as an independent async task.
// Eight: the container's liveness joined the seven it had (#310); each is
// a separate fact the spawned task needs, and a struct for one caller would
// only rename them.
#[allow(clippy::too_many_arguments)]
pub(super) async fn call_load_node_service(
    container_name: String,
    load_client: Option<rclrs::Client<composition_interfaces::srv::LoadNode>>,
    list_client: Option<rclrs::Client<composition_interfaces::srv::ListNodes>>,
    has_event_sub: bool,
    alive: Option<tokio::sync::watch::Receiver<bool>>,
    timings: LoadTimings,
    params: LoadParams,
    start_time: std::time::Instant,
) -> Result<LoadNodeResponse, LoadError> {
    // Check if client exists
    let client = load_client.ok_or_else(|| LoadError::ServiceMissing {
        container: container_name.clone(),
    })?;

    // Create per-node output directory for isolated container logging
    let output_dir = params.output_dir.clone();
    crate::execution::context::prepare_composable_output_dir(
        &container_name,
        &params.composable_name,
        &output_dir,
    );

    // Build LoadNode request
    let mut extra_arguments = crate::ros::parameter_conversion::convert_parameters_to_ros(
        &params.extra_args,
    )
    .map_err(|e| LoadError::BadRequest {
        message: format!("{e:#}"),
    })?;

    // Inject log_dir so the isolated container can redirect stdout/stderr
    if !output_dir.as_os_str().is_empty() {
        extra_arguments.push(rcl_interfaces::msg::Parameter {
            name: "log_dir".to_string(),
            value: rcl_interfaces::msg::ParameterValue {
                type_: rcl_interfaces::msg::ParameterType::PARAMETER_STRING,
                string_value: output_dir.to_string_lossy().to_string(),
                bool_value: false,
                integer_value: 0,
                double_value: 0.0,
                byte_array_value: Vec::new(),
                bool_array_value: Vec::new(),
                integer_array_value: Vec::new(),
                double_array_value: Vec::new(),
                string_array_value: Vec::new(),
            },
        });
    }

    let ros_request = composition_interfaces::srv::LoadNode_Request {
        package_name: params.package.clone(),
        plugin_name: params.plugin.clone(),
        node_name: params.node_name.clone(),
        node_namespace: params.node_namespace.clone(),
        log_level: 0, // Default log level
        remap_rules: params.remap_rules,
        parameters: crate::ros::parameter_conversion::convert_parameters_to_ros(&params.parameters)
            .map_err(|e| LoadError::BadRequest {
                message: format!("{e:#}"),
            })?,
        extra_arguments,
    };

    // Wait for LoadNode service to be available
    // Container may have just started and service not yet registered
    debug!(
        "{}: Waiting for LoadNode service to be available for {}",
        container_name, params.composable_name
    );

    let service_wait_start = std::time::Instant::now();
    wait_for_load_service(
        &container_name,
        &params.composable_name,
        || client.service_is_ready().map_err(|e| format!("{e:?}")),
        alive,
        timings.service_call_timeout,
        timings.total_budget.saturating_sub(start_time.elapsed()),
    )
    .await?;

    debug!(
        "{}: LoadNode service available after {}ms, calling service for {}/{} (node_name: {}, namespace: {})",
        container_name,
        service_wait_start.elapsed().as_millis(),
        params.package,
        params.plugin,
        params.node_name,
        params.node_namespace
    );

    // CRITICAL FIX: Add warmup delay after service becomes ready
    // Race condition: service_is_ready() returns true when service is registered in ROS graph,
    // but container executor may not be spinning/processing requests yet.
    // Without this delay, the service call can hang forever.
    // This is especially common after container restart when service registration happens
    // faster than executor startup.
    debug!(
        "{}: Waiting {}ms for container executor to start processing requests",
        container_name,
        timings.warmup.as_millis()
    );
    tokio::time::sleep(timings.warmup).await;

    // Attempt loop with post-timeout verification. A single-threaded
    // container executes composable ctors SERIALLY, so a later load's
    // response can legitimately exceed the flat timeout while the load
    // still succeeds server-side. LoadNode is NOT idempotent, so before
    // any retry we verify via ListNodes whether the component landed.
    let expected_full_name = if params.node_namespace == "/" {
        format!("/{}", params.node_name)
    } else {
        format!(
            "{}/{}",
            params.node_namespace.trim_end_matches('/'),
            params.node_name
        )
    };

    let mut attempt = 0usize;
    loop {
        attempt += 1;
        debug!(
            "{}: Initiating LoadNode service call for {} (attempt {}/{})",
            container_name, params.composable_name, attempt, timings.max_attempts
        );

        let response_future: rclrs::Promise<composition_interfaces::srv::LoadNode_Response> =
            client
                .call(&ros_request)
                .map_err(|e| LoadError::CallFailed {
                    message: format!("failed to initiate LoadNode service call: {e:?}"),
                })?;

        let this_timeout = if attempt == 1 {
            timings.service_call_timeout
        } else {
            timings.retry_timeout
        };
        match tokio::time::timeout(this_timeout, response_future).await {
            Ok(Ok(response)) => {
                let service_call_ms = start_time.elapsed().as_millis() as u64;
                let queue_wait_ms =
                    start_time.duration_since(params.request_time).as_millis() as u64;
                let total_duration_ms = params.request_time.elapsed().as_millis() as u64;

                if response.success {
                    debug!(
                        "{}: LoadNode SUCCESS for {}: unique_id={}, queue={}ms, service={}ms, total={}ms",
                        container_name,
                        params.composable_name,
                        response.unique_id,
                        queue_wait_ms,
                        service_call_ms,
                        total_duration_ms
                    );
                } else {
                    warn!(
                        "{}: LoadNode FAILED for {}: error='{}', queue={}ms, service={}ms, total={}ms",
                        container_name,
                        params.composable_name,
                        response.error_message,
                        queue_wait_ms,
                        service_call_ms,
                        total_duration_ms
                    );
                }

                return Ok(LoadNodeResponse {
                    success: response.success,
                    error_message: response.error_message.clone(),
                    full_node_name: response.full_node_name.clone(),
                    unique_id: response.unique_id,
                    timing: crate::member_actor::container_control::LoadTimingMetrics {
                        queue_wait_ms,
                        service_call_ms,
                        total_duration_ms,
                    },
                });
            }
            Ok(Err(e)) => {
                warn!(
                    "{}: LoadNode service call ERROR for {}: {:?}",
                    container_name, params.composable_name, e
                );
                return Err(LoadError::CallFailed {
                    message: format!("{e:?}"),
                });
            }
            Err(_) => {
                warn!(
                    "{}: LoadNode service call timed out after {}s for {} (attempt {}/{})",
                    container_name,
                    this_timeout.as_secs(),
                    params.composable_name,
                    attempt,
                    timings.max_attempts
                );

                // play_launch containers (event sub present) are AUTHORITATIVE
                // via ComponentEvent: the isolated manager pre-assigns the id
                // and responds fast, and its ListNodes deliberately HIDES
                // mid-construction nodes — an Absent verdict here would lie
                // and a resend would double-load. Hand the outcome to the
                // event path instead (name-fallback matching + the stuck-
                // Loading promoter cover event loss).
                if has_event_sub {
                    warn!(
                        "{}: LoadNode response lost for {} — deferring to ComponentEvent",
                        container_name, params.composable_name
                    );
                    let service_call_ms = start_time.elapsed().as_millis() as u64;
                    let queue_wait_ms =
                        start_time.duration_since(params.request_time).as_millis() as u64;
                    return Ok(LoadNodeResponse {
                        success: true,
                        error_message: "LoadNode response lost; awaiting ComponentEvent"
                            .to_string(),
                        full_node_name: expected_full_name,
                        unique_id: 0,
                        timing: crate::member_actor::container_control::LoadTimingMetrics {
                            queue_wait_ms,
                            service_call_ms,
                            total_duration_ms: params.request_time.elapsed().as_millis() as u64,
                        },
                    });
                }

                // Poll verification until DEFINITIVE. A busy blocking-mode
                // container (multi-minute composable ctor, e.g. a TensorRT
                // engine load) can't answer ListNodes either — resending
                // LoadNode there would DOUBLE-LOAD once the ctor returns,
                // so on Unavailable we wait and poll, never resend.
                let verdict = loop {
                    match verify_component_loaded(
                        &container_name,
                        &list_client,
                        &expected_full_name,
                    )
                    .await
                    {
                        VerifyOutcome::Present(unique_id) => break Some(unique_id),
                        VerifyOutcome::Absent => break None,
                        VerifyOutcome::Unavailable => {
                            if start_time.elapsed() > timings.total_budget {
                                return Err(LoadError::Unresponsive {
                                    budget_secs: timings.total_budget.as_secs(),
                                    composable: params.composable_name.clone(),
                                });
                            }
                            debug!(
                                "{}: container busy; re-polling ListNodes for {} ({}s elapsed)",
                                container_name,
                                params.composable_name,
                                start_time.elapsed().as_secs()
                            );
                            tokio::time::sleep(timings.verify_poll_interval).await;
                        }
                    }
                };

                if let Some(unique_id) = verdict {
                    warn!(
                        "{}: {} confirmed loaded via ListNodes after timeout (unique_id={})",
                        container_name, params.composable_name, unique_id
                    );
                    let service_call_ms = start_time.elapsed().as_millis() as u64;
                    let queue_wait_ms =
                        start_time.duration_since(params.request_time).as_millis() as u64;
                    return Ok(LoadNodeResponse {
                        success: true,
                        error_message: String::new(),
                        full_node_name: expected_full_name,
                        unique_id,
                        timing: crate::member_actor::container_control::LoadTimingMetrics {
                            queue_wait_ms,
                            service_call_ms,
                            total_duration_ms: params.request_time.elapsed().as_millis() as u64,
                        },
                    });
                }

                if attempt >= timings.max_attempts {
                    return Err(LoadError::TimedOut {
                        attempts: timings.max_attempts,
                    });
                }
                // Definitive absence — safe to resend.
            }
        }
    }
}

/// Post-timeout verification: tri-state — Present(unique_id) when the
/// container reports `expected_full_name`, Absent when it answered
/// without it, Unavailable when it could not answer (busy/blocked).
pub(super) async fn verify_component_loaded(
    container_name: &str,
    list_client: &Option<rclrs::Client<composition_interfaces::srv::ListNodes>>,
    expected_full_name: &str,
) -> VerifyOutcome {
    let Some(client) = list_client.as_ref() else {
        return VerifyOutcome::Unavailable;
    };
    let request = composition_interfaces::srv::ListNodes_Request::default();
    let Ok(future) = client.call(&request) else {
        return VerifyOutcome::Unavailable;
    };
    let future: rclrs::Promise<composition_interfaces::srv::ListNodes_Response> = future;
    match tokio::time::timeout(LIST_VERIFY_TIMEOUT, future).await {
        Ok(Ok(response)) => match response
            .full_node_names
            .iter()
            .position(|n| n == expected_full_name)
            .and_then(|i| response.unique_ids.get(i).copied())
        {
            Some(id) => VerifyOutcome::Present(id),
            None => VerifyOutcome::Absent,
        },
        _ => {
            debug!(
                "{}: ListNodes verification unavailable for {}",
                container_name, expected_full_name
            );
            VerifyOutcome::Unavailable
        }
    }
}

/// Call UnloadNode ROS service.
pub(super) async fn call_unload_node_service(
    container_name: String,
    unload_client: Option<rclrs::Client<composition_interfaces::srv::UnloadNode>>,
    unique_id: u64,
    service_call_timeout: tokio::time::Duration,
) -> Result<crate::member_actor::container_control::UnloadNodeResponse> {
    // Check if client exists
    let client = unload_client.ok_or_else(|| {
        eyre::eyre!(
            "No UnloadNode service client available for container {}",
            container_name
        )
    })?;

    // Build UnloadNode request
    let ros_request = composition_interfaces::srv::UnloadNode_Request { unique_id };

    debug!(
        "{}: Calling UnloadNode service (unique_id: {})",
        container_name, unique_id
    );

    // Call the service with timeout (DDS SHM port exhaustion can cause hangs)
    let response_future: rclrs::Promise<composition_interfaces::srv::UnloadNode_Response> = client
        .call(&ros_request)
        .context("Failed to initiate UnloadNode service call")?;

    let service_timeout = service_call_timeout;
    match tokio::time::timeout(service_timeout, response_future).await {
        Ok(Ok(response)) => {
            debug!(
                "{}: UnloadNode response: success={}, error_message={}",
                container_name, response.success, response.error_message
            );

            Ok(crate::member_actor::container_control::UnloadNodeResponse {
                success: response.success,
                error_message: response.error_message.clone(),
            })
        }
        Ok(Err(e)) => {
            warn!("{}: UnloadNode service call error: {:?}", container_name, e);
            Err(eyre::eyre!("Service call failed: {:?}", e))
        }
        Err(_) => {
            warn!(
                "{}: UnloadNode service call timed out after {}s (unique_id: {})",
                container_name,
                service_timeout.as_secs(),
                unique_id
            );
            Err(eyre::eyre!("UnloadNode service call timed out"))
        }
    }
}

/// How often a load waiting on a live container's undiscovered LoadNode
/// service says so (#310).
const SERVICE_ALIVE_REPORT_INTERVAL: std::time::Duration = std::time::Duration::from_secs(30);

/// Wait for a container's LoadNode service to be discovered.
///
/// A stock container, or ours without a negotiated control channel
/// (`alive` is `None`), gets `service_timeout` and then `ServiceNotReady`,
/// as before. Our container with a negotiated channel is waited for on
/// LIVENESS, not time (#310): discovery is slow under load (a full test
/// suite saw a live container's service go undiscovered for 30 s), and the
/// container is provably there. The wait goes on, reported every 30 s, while
/// the channel is up, fails at once with `ContainerGone` when it closes, and
/// gives up at `budget` (what is left of the load's total budget) with
/// `ServiceNotDiscovered`.
pub(super) async fn wait_for_load_service(
    container_name: &str,
    composable_name: &str,
    mut is_ready: impl FnMut() -> Result<bool, String>,
    mut alive: Option<tokio::sync::watch::Receiver<bool>>,
    service_timeout: std::time::Duration,
    budget: std::time::Duration,
) -> Result<(), LoadError> {
    debug!(
        "{}: Waiting for LoadNode service to be available for {}",
        container_name, composable_name
    );
    let start = std::time::Instant::now();
    let mut last_log_time = start;
    let mut last_alive_report = start;
    loop {
        if let Some(rx) = alive.as_ref()
            && !*rx.borrow()
        {
            return Err(LoadError::ContainerGone {
                secs: start.elapsed().as_secs(),
            });
        }
        match is_ready() {
            Ok(true) => return Ok(()),
            Ok(false) => {
                if last_log_time.elapsed() > SERVICE_NOT_READY_LOG_INTERVAL {
                    debug!(
                        "{}: Still waiting for LoadNode service for {} ({}s elapsed)",
                        container_name,
                        composable_name,
                        start.elapsed().as_secs()
                    );
                    last_log_time = std::time::Instant::now();
                }
            }
            Err(e) => {
                warn!(
                    "{}: Error checking service readiness for {}: {}",
                    container_name, composable_name, e
                );
            }
        }
        let waited = start.elapsed();
        if waited > service_timeout {
            match alive.as_ref() {
                None => {
                    return Err(LoadError::ServiceNotReady {
                        secs: service_timeout.as_secs(),
                    });
                }
                Some(_) if waited > budget.max(service_timeout) => {
                    return Err(LoadError::ServiceNotDiscovered {
                        secs: waited.as_secs(),
                    });
                }
                Some(_) => {
                    if last_alive_report.elapsed() >= SERVICE_ALIVE_REPORT_INTERVAL
                        || last_alive_report == start
                    {
                        info!(
                            "{}: LoadNode service not discovered after {}s; container alive \
                             (control channel up), still waiting to load '{}'",
                            container_name,
                            waited.as_secs(),
                            composable_name
                        );
                        last_alive_report = std::time::Instant::now();
                    }
                }
            }
        }
        // Sleep briefly before checking again, or wake when the container
        // goes away.
        match alive.as_mut() {
            Some(rx) => {
                let _ = tokio::time::timeout(SERVICE_POLL_INTERVAL, rx.changed()).await;
            }
            None => tokio::time::sleep(SERVICE_POLL_INTERVAL).await,
        }
    }
}

#[cfg(test)]
mod wait_tests {
    use super::*;
    use std::time::{Duration, Instant};

    const TIMEOUT: Duration = Duration::from_millis(50);
    const BUDGET: Duration = Duration::from_millis(400);

    /// A service that becomes ready `after` from now.
    fn ready_after(after: Duration) -> impl FnMut() -> Result<bool, String> {
        let at = Instant::now() + after;
        move || Ok(Instant::now() >= at)
    }

    /// #310: our container's service discovered after the 30 s-style
    /// timeout, while its control channel is up: the load goes on. The
    /// same late service with no channel (the old path, kept for stock
    /// containers) fails at the timeout, the negative control.
    #[tokio::test]
    async fn a_live_containers_late_service_is_waited_for() {
        let (_tx, rx) = tokio::sync::watch::channel(true);
        let got = wait_for_load_service(
            "c",
            "n",
            ready_after(Duration::from_millis(150)),
            Some(rx),
            TIMEOUT,
            BUDGET,
        )
        .await;
        assert!(got.is_ok(), "{got:?}");
        let old = wait_for_load_service(
            "c",
            "n",
            ready_after(Duration::from_millis(150)),
            None,
            TIMEOUT,
            BUDGET,
        )
        .await;
        assert!(
            matches!(old, Err(LoadError::ServiceNotReady { .. })),
            "{old:?}"
        );
    }

    /// #310: the container exits while the load waits: it fails at once,
    /// naming the cause, not at the budget. The old path would have
    /// waited out its timeout and called it service-not-ready.
    #[tokio::test]
    async fn a_container_that_exits_fails_the_wait_at_once() {
        let (tx, rx) = tokio::sync::watch::channel(true);
        tokio::spawn(async move {
            tokio::time::sleep(Duration::from_millis(100)).await;
            let _ = tx.send(false);
        });
        let t = Instant::now();
        let got = wait_for_load_service(
            "c",
            "n",
            || Ok(false),
            Some(rx),
            TIMEOUT,
            Duration::from_secs(30),
        )
        .await;
        assert!(
            matches!(got, Err(LoadError::ContainerGone { .. })),
            "{got:?}"
        );
        assert!(
            t.elapsed() < Duration::from_millis(400),
            "noticed after {:?}",
            t.elapsed()
        );
    }

    /// A live container whose service is never discovered fails at the
    /// budget, naming both facts.
    #[tokio::test]
    async fn a_live_container_never_discovered_fails_at_the_budget() {
        let (_tx, rx) = tokio::sync::watch::channel(true);
        let t = Instant::now();
        let got = wait_for_load_service("c", "n", || Ok(false), Some(rx), TIMEOUT, BUDGET).await;
        assert!(
            matches!(got, Err(LoadError::ServiceNotDiscovered { .. })),
            "{got:?}"
        );
        assert!(t.elapsed() >= BUDGET, "gave up after {:?}", t.elapsed());
        let text = got.unwrap_err().to_string();
        assert!(
            text.contains("not discovered") && text.contains("alive"),
            "{text}"
        );
    }
}
