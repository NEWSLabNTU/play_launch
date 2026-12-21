//! The container actor: process lifecycle + the run loop (phase-51.4).
//!
//! The former god struct is now a composition: this actor owns the child
//! process and container state machine; [`super::supervisor`] owns the
//! composables; [`super::ros_client`] owns the ROS clients and every
//! container service name.

use super::{
    control_channel::ControlChannel,
    ros_client::ContainerClients,
    supervisor::{ComposableNodeMetadata, ComposableSupervisor},
    timing::{LOADING_CHECK_INTERVAL, LoadTimings},
};
use crate::{
    execution::context::NodeContext,
    member_actor::{
        actor_traits::MemberActor,
        container_control::ContainerControlEvent,
        events::{ControlEvent, StateEvent, emit},
        model::{ActorConfig, BlockReason, ComposableState, ContainerState, NodeState},
    },
};
use eyre::Result;
use std::{
    collections::HashMap,
    path::PathBuf,
    sync::{Arc, Mutex},
};
use tokio::sync::{mpsc, watch};
use tracing::{debug, error, info, warn};

/// Bundled configuration for constructing a [`ContainerActor`].
///
/// Groups the non-channel parameters that configure a container actor,
/// reducing argument count on [`ContainerActor::new`].
pub struct ContainerActorParams {
    pub context: NodeContext,
    pub config: ActorConfig,
    pub process_registry: Option<Arc<Mutex<HashMap<u32, PathBuf>>>>,
    pub ros_node: Option<Arc<rclrs::Node>>,
    pub use_component_events: bool,
    /// Tunable LoadNode-path timings (phase-52.2)
    pub timings: LoadTimings,
}

/// Container actor that supervises composable nodes
pub struct ContainerActor {
    /// Unique name for this actor (canonical member id)
    pub(super) name: String,
    /// Node execution context
    pub(super) context: NodeContext,
    /// When the current container process was spawned, for exit uptime.
    pub(super) spawned_at: Option<std::time::Instant>,
    /// The cgroup's `oom_kill` counter at spawn, to tell an OOM kill at exit.
    pub(super) oom_baseline: Option<u64>,
    /// Actor configuration
    pub(super) config: ActorConfig,
    /// Current state
    pub(super) state: NodeState,
    /// Channel to receive control events
    pub(super) control_rx: mpsc::Receiver<ControlEvent>,
    /// Channel to send state events
    pub(super) state_tx: mpsc::Sender<StateEvent>,
    /// Shutdown signal receiver
    pub(super) shutdown_rx: watch::Receiver<bool>,
    /// Process registry for I/O monitoring
    pub(super) process_registry: Option<Arc<Mutex<HashMap<u32, PathBuf>>>>,
    /// Container state broadcast to composable nodes (Phase 10)
    pub(super) container_state_tx: watch::Sender<ContainerState>,
    /// Channel to receive LoadNode requests from composable nodes
    pub(super) load_control_rx: mpsc::Receiver<ContainerControlEvent>,
    /// ROS node for service calls (shared across all containers)
    pub(super) ros_node: Option<Arc<rclrs::Node>>,
    /// ROS clients + ComponentEvent subscription (created on start)
    pub(super) clients: ContainerClients,
    /// Composable-node supervision (map, queue, completions)
    pub(super) supervisor: ComposableSupervisor,
    /// Whether to subscribe to ComponentEvent topic (only when using play_launch_container)
    pub(super) use_component_events: bool,
    /// Phase 64: the private control channel to our own container binary.
    /// `None` for a stock container, for a container that did not answer the
    /// hello (older wheel), and whenever `composable_node_loading.
    /// control_socket` is off.
    pub(super) control: Option<ControlChannel>,
}

impl ContainerActor {
    /// Create a new container actor
    pub fn new(
        name: String,
        params: ContainerActorParams,
        control_rx: mpsc::Receiver<ControlEvent>,
        state_tx: mpsc::Sender<StateEvent>,
        shutdown_rx: watch::Receiver<bool>,
        load_control_rx: mpsc::Receiver<ContainerControlEvent>,
    ) -> Self {
        let (container_state_tx, _container_state_rx) = watch::channel(ContainerState::Pending);
        let supervisor = ComposableSupervisor::new(
            name.clone(),
            state_tx.clone(),
            params.timings,
            params.config.startup.clone(),
        );

        Self {
            name,
            context: params.context,
            spawned_at: None,
            oom_baseline: None,
            state: if params.config.start_stopped {
                NodeState::Stopped { exit_code: None }
            } else {
                NodeState::Pending
            },
            config: params.config,
            control_rx,
            state_tx,
            shutdown_rx,
            process_registry: params.process_registry,
            container_state_tx,
            load_control_rx,
            ros_node: params.ros_node,
            clients: ContainerClients::default(),
            supervisor,
            use_component_events: params.use_component_events,
            control: None,
        }
    }

    /// Phase 106 Reload: spawn from the new resolution from now on; the
    /// container keeps its own log directory and cgroup.
    pub(super) fn take_context(&mut self, replacement: &crate::member_actor::events::Replacement) {
        if let Some(mut context) = replacement.take() {
            context.output_dir = self.context.output_dir.clone();
            context.cgroup = self.context.cgroup.take();
            self.context = context;
            tracing::info!("{}: took the reloaded launch's resolution", self.name);
        }
    }

    /// Phase 106 Reload: supervise a composable the launch files gained.
    /// It is not loaded; it waits as Unloaded while the container runs, else
    /// Blocked until the container comes up.
    pub(super) async fn take_added_composable(
        &mut self,
        name: String,
        metadata: ComposableNodeMetadata,
        running: bool,
    ) {
        if self.supervisor.composable_nodes.contains_key(&name) {
            warn!("{}: '{}' is supervised already", self.name, name);
            return;
        }
        self.supervisor.add_composable_node(name.clone(), metadata);
        let event = if running {
            if let Some(entry) = self.supervisor.composable_nodes.get_mut(&name) {
                entry.state = ComposableState::Unloaded;
            }
            StateEvent::Unloaded { name: name.clone() }
        } else {
            StateEvent::Blocked {
                name: name.clone(),
                reason: BlockReason::ContainerNotStarted,
            }
        };
        emit(&self.state_tx, event).await;
        if let Err(e) = self.update_metadata_with_composables() {
            warn!("{}: could not update metadata.json: {e:#}", self.name);
        }
        info!("{}: supervises '{}' (added by a Reload)", self.name, name);
    }

    /// Get a receiver for container state (for composable nodes)
    pub fn container_state_rx(&self) -> watch::Receiver<ContainerState> {
        self.container_state_tx.subscribe()
    }

    /// Add a composable node to be managed by this container (Phase 12)
    pub fn add_composable_node(&mut self, name: String, metadata: ComposableNodeMetadata) {
        self.supervisor.add_composable_node(name, metadata);
    }

    /// Register a process PID in the shared process registry for I/O monitoring.
    pub(super) fn register_process(&self, pid: u32) {
        if let Some(ref registry) = self.process_registry
            && let Ok(mut reg) = registry.lock()
        {
            reg.insert(pid, self.config.output_dir.clone());
        }
    }

    /// Unregister a process PID from the shared process registry.
    pub(super) fn unregister_process(&self, pid: u32) {
        if let Some(ref registry) = self.process_registry
            && let Ok(mut reg) = registry.lock()
        {
            reg.remove(&pid);
        }
    }

    /// Handle the Pending state
    async fn handle_pending(&mut self) -> Result<bool> {
        debug!("{}: Spawning container process", self.name);

        // Drain any pending loads (container not running)
        self.supervisor.drain_queue("Container not running");

        // Phase 12: Transition composable nodes to Blocked while container is starting
        self.supervisor
            .transition_all_composables_to_blocked(BlockReason::ContainerNotStarted)
            .await;

        // Broadcast pending state to composable nodes
        let _ = self.container_state_tx.send(ContainerState::Pending);

        // The launch `<timer>` delay, if one enclosed this container. A
        // container's composables ride along: they cannot load before the
        // process that hosts them exists, and they are already Blocked above.
        // Before `spawn_process`, which is where startup admission happens —
        // see `execution::start_delay`.
        if crate::execution::start_delay::wait_for_start_delay(
            &self.name,
            self.config.start_after,
            &mut self.shutdown_rx,
        )
        .await
            == crate::execution::start_delay::StartDelay::ShutDown
        {
            info!("{}: Shutdown during start delay", self.name);
            self.state = NodeState::Stopped { exit_code: None };
            let _ = self.container_state_tx.send(ContainerState::Stopped);
            emit(
                &self.state_tx,
                StateEvent::Terminated {
                    name: self.name.clone(),
                },
            )
            .await;
            return Ok(false); // Stop actor
        }

        match self.spawn_process().await {
            Ok(child) => {
                let pid = child
                    .id()
                    .ok_or_else(|| eyre::eyre!("Failed to get PID from spawned process"))?;

                debug!("{}: Container process started with PID {}", self.name, pid);
                self.spawned_at = Some(std::time::Instant::now());
                self.oom_baseline = self.context.cgroup.as_ref().and_then(|c| c.oom_kills());

                // Register process for I/O monitoring
                self.register_process(pid);

                // Broadcast running state to composable nodes
                let _ = self
                    .container_state_tx
                    .send(ContainerState::Running { pid });

                // Send state event
                emit(
                    &self.state_tx,
                    StateEvent::Started {
                        name: self.name.clone(),
                        pid,
                    },
                )
                .await;

                // Create ROS clients now that the container is running
                if self.clients.load_client.is_none() {
                    if let Some(ros_node) = self.ros_node.clone() {
                        let fqn = self.full_node_name();
                        self.clients
                            .create(&self.name, &ros_node, &fqn, self.use_component_events);
                    } else {
                        warn!(
                            "{}: No ROS node available for LoadNode service calls",
                            self.name
                        );
                    }
                }

                // Phase 12: Transition blocked composable nodes to Unloaded state now that container is running
                let blocked_count = self
                    .supervisor
                    .composable_nodes
                    .values()
                    .filter(|e| matches!(e.state, ComposableState::Blocked { .. }))
                    .count();

                if blocked_count > 0 {
                    debug!(
                        "{}: Transitioning {} blocked composable nodes to Unloaded state (container now running)",
                        self.name, blocked_count
                    );
                }

                // Collect names of nodes transitioning from Blocked to Unloaded
                let unloaded_nodes: Vec<String> = self
                    .supervisor
                    .composable_nodes
                    .iter_mut()
                    .filter_map(|(name, entry)| {
                        if matches!(entry.state, ComposableState::Blocked { .. }) {
                            entry.state = ComposableState::Unloaded;
                            debug!(
                                "{}: Transitioned '{}' from Blocked to Unloaded",
                                self.name, name
                            );
                            Some(name.clone())
                        } else {
                            None
                        }
                    })
                    .collect();

                // Emit StateEvent::Unloaded for each node
                for node_name in &unloaded_nodes {
                    emit(
                        &self.state_tx,
                        StateEvent::Unloaded {
                            name: node_name.clone(),
                        },
                    )
                    .await;
                }

                // Phase 64: settle the private control channel BEFORE any
                // load is issued — the answer decides which transport the
                // loads below use. The container sends its hello before
                // `rclcpp::init`, so this normally costs microseconds; the
                // budget only bites for a container binary that does not
                // speak the protocol, and the fallback is the LoadNode
                // service that was always there.
                self.negotiate_control_channel().await;

                // Phase 12: Auto-load composable nodes marked with auto_load=true
                self.supervisor
                    .handle_load_all_composables(&self.clients, self.control.as_mut())
                    .await;

                self.state = NodeState::Running { child, pid };
                Ok(true) // Continue running
            }
            Err(e) => {
                error!("{}: Failed to spawn container: {:#}", self.name, e);

                // Phase 12: Transition composable nodes to Blocked
                self.supervisor
                    .transition_all_composables_to_blocked(BlockReason::ContainerFailed)
                    .await;

                // Broadcast failed state to composable nodes
                let _ = self.container_state_tx.send(ContainerState::Failed);

                emit(
                    &self.state_tx,
                    StateEvent::Failed {
                        name: self.name.clone(),
                        error: e.to_string(),
                    },
                )
                .await;

                self.state = NodeState::Failed {
                    error: e.to_string(),
                };
                Ok(false) // Stop actor
            }
        }
    }

    /// Handle the Running state.
    ///
    /// Runs a `tokio::select!` loop that multiplexes child exit, control events,
    /// load/unload requests, ComponentEvents, loading timeouts, and shutdown.
    async fn handle_running(&mut self, mut child: tokio::process::Child, pid: u32) -> Result<bool> {
        debug!("{}: Container running with PID {}", self.name, pid);

        // Phase 38: apply resolved Linux scheduling to the container process
        // itself. Composable nodes loaded into it are scheduled separately,
        // per-process, on LOADED (phase 38.9, see component_events.rs).
        // Runs on every entry to Running, so respawns re-apply automatically.
        if self.config.sched_mode != crate::execution::sched_apply::SchedApplyMode::Off
            && let Some(task) = &self.config.sched
            && let Err(e) = crate::execution::rt_helper_client::apply_sched(
                self.config.sched_helper.as_ref(),
                &self.name,
                pid,
                task,
            )
            .await
        {
            if self.config.sched_mode == crate::execution::sched_apply::SchedApplyMode::Strict {
                return Err(eyre::eyre!(
                    "sched apply failed for container {}: {e}",
                    self.name
                ));
            }
            warn!("{}: sched apply failed (pid {}): {}", self.name, pid, e);
        }

        let mut loading_timeout_interval = tokio::time::interval(LOADING_CHECK_INTERVAL);
        loading_timeout_interval.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Delay);
        // Skip the first immediate tick
        loading_timeout_interval.tick().await;

        loop {
            // Re-armed from the CURRENT composable map on every pass: a load
            // that completed, failed or was cancelled since the last one
            // changes which deadline is next, and taking it here rather than
            // inside the `select!` also keeps the arm from borrowing
            // `self.supervisor` while another arm holds its receiver.
            let start_delay_wakeup = self.supervisor.next_start_delay_wakeup();
            let crash_reload_wakeup = self.supervisor.next_crash_reload_wakeup();

            tokio::select! {
                status = child.wait() => {
                    use std::os::unix::process::ExitStatusExt;
                    let status = status.ok();
                    let exit_code = status.and_then(|s| s.code());
                    let signal = status.and_then(|s| s.signal());
                    return self.handle_child_exit(exit_code, signal, pid).await;
                }

                Some(event) = self.control_rx.recv() => {
                    match event {
                        ControlEvent::Stop => {
                            return self.handle_stop_command(&mut child, pid).await;
                        }
                        ControlEvent::Restart => {
                            return self.handle_restart_command(&mut child, pid).await;
                        }
                        ControlEvent::LoadComposable { name } => {
                            // A manual load (web UI / API) is an operator's
                            // fresh start for the crash-loop bound.
                            self.supervisor.reset_crash_window(&name);
                            self.supervisor
                                .handle_load_composable(&name, &self.clients, self.control.as_mut())
                                .await;
                        }
                        ControlEvent::UnloadComposable { name } => {
                            self.supervisor.handle_unload_composable(&name, &self.clients).await;
                        }
                        ControlEvent::LoadAllComposables => {
                            self.supervisor
                                .handle_load_all_composables(&self.clients, self.control.as_mut())
                                .await;
                        }
                        ControlEvent::UnloadAllComposables => {
                            self.supervisor.handle_unload_all_composables(&self.clients).await;
                        }
                        ControlEvent::ToggleComposableAutoLoad { name, enabled } => {
                            self.supervisor.handle_toggle_composable_auto_load(&name, enabled).await;
                        }
                        ControlEvent::ReplaceContext(replacement) => {
                            self.take_context(&replacement);
                        }
                        ControlEvent::ReplaceComposable { name, metadata } => {
                            self.supervisor.replace_composable_metadata(&name, *metadata);
                        }
                        ControlEvent::AddComposable { name, metadata } => {
                            self.take_added_composable(name, *metadata, true).await;
                        }
                        _ => {
                            warn!("{}: Unhandled control event: {:?}", self.name, event);
                        }
                    }
                }

                Some(event) = self.load_control_rx.recv() => {
                    self.supervisor
                        .handle_load_control_event(event, &self.clients, self.control.as_mut())
                        .await;
                }

                Some(completion) = self.supervisor.load_completion_rx.recv() => {
                    let has_event_sub = self.clients.has_event_sub();
                    self.supervisor.handle_load_completion(completion, has_event_sub).await;
                    // LoadNode calls go one at a time (#0101); start the next.
                    self.supervisor.dispatch_pending_loads(&self.clients);
                }

                result = async {
                    match &mut self.supervisor.current_unload {
                        Some(unload) => (&mut unload.task).await,
                        None => std::future::pending().await,
                    }
                }, if self.supervisor.current_unload.is_some() => {
                    let unload = self.supervisor.current_unload.take().unwrap();
                    self.supervisor.handle_unload_completion(result, unload.composable_name).await;
                }

                Some(event) = async {
                    match &mut self.clients.component_event_rx {
                        Some(rx) => rx.recv().await,
                        None => std::future::pending().await,
                    }
                } => {
                    self.supervisor.handle_component_event(event, &self.config).await;
                }

                // Phase 64: the private channel to our own container. Ordered
                // and lossless, so what arrives here is authoritative — the
                // ComponentEvent branch above stays for stock containers and
                // as a harmless duplicate while both are live.
                Some(msg) = async {
                    match &mut self.control {
                        Some(channel) if !channel.is_closed() => channel.recv().await,
                        _ => std::future::pending().await,
                    }
                } => {
                    if let Some(channel) = self.control.as_mut() {
                        self.supervisor
                            .handle_container_msg(msg, &self.config, channel)
                            .await;
                    }
                }

                // A launch `<timer>` around a `<composable_node>`. The
                // container is up; these loads are not due yet. Sleeping to
                // the earliest deadline — rather than checking on the 5 s
                // liveness tick below — keeps the delay the launch file's
                // number instead of rounding it up to this actor's period.
                //
                // `handle_load_all_composables` is the same pass that ran when
                // the container reached Running: it re-selects whatever is now
                // due and leaves the rest, so one arm covers any number of
                // deadlines without holding state between them.
                _ = async {
                    match start_delay_wakeup {
                        Some(at) => tokio::time::sleep_until(at).await,
                        // Nothing is waiting: never wake on this arm. `select!`
                        // still polls it, so it must be a future that is simply
                        // never ready rather than one that is ready at once.
                        None => std::future::pending().await,
                    }
                } => {
                    self.supervisor
                        .handle_load_all_composables(&self.clients, self.control.as_mut())
                        .await;
                }

                // A crashed composable whose respawn delay has elapsed
                // (`composable_respawn`). Same shape as the `<timer>` arm:
                // sleep to the earliest deadline rather than rounding the
                // launch file's `respawn_delay` up to the 5 s tick.
                _ = async {
                    match crash_reload_wakeup {
                        Some(at) => tokio::time::sleep_until(at).await,
                        None => std::future::pending().await,
                    }
                } => {
                    self.supervisor
                        .reload_due_crashes(&self.clients, self.control.as_mut())
                        .await;
                }

                _ = loading_timeout_interval.tick() => {
                    // Phase 64: both sweeps below exist to reconstruct, through
                    // ListNodes, facts a congested rmw layer lost. On the
                    // control-socket path nothing is lost — the container
                    // reports acceptance, progress and outcome on an ordered
                    // stream — so running them would only add DDS traffic and
                    // re-introduce the false alarms this phase removes.
                    let socket_loads = self
                        .control
                        .as_ref()
                        .is_some_and(|channel| channel.loads_over_socket());
                    if socket_loads {
                        // Phase 64 W2: the socket path has its own
                        // reconciliation — it ASKS the container rather than
                        // inferring from ListNodes, which cannot see a
                        // mid-construction node at all.
                        if let Some(channel) = self.control.as_mut() {
                            self.supervisor.reconcile_socket_loads(channel).await;
                        }
                    } else {
                        self.supervisor.report_construction_progress();
                        self.supervisor.check_loading_timeouts(&self.clients).await;
                        self.supervisor.rescue_lost_loads(&self.clients).await;
                    }
                }

                _ = self.shutdown_rx.changed() => {
                    if *self.shutdown_rx.borrow() {
                        return self.handle_running_shutdown(&mut child, pid).await;
                    }
                }
            }
        }
    }
}

impl MemberActor for ContainerActor {
    async fn run(mut self) -> Result<()> {
        debug!("{}: Container actor started", self.name);

        loop {
            let should_continue = match self.state {
                NodeState::Pending => self.handle_pending().await?,
                NodeState::Running { .. } => {
                    // Extract child and pid by replacing state temporarily with Pending
                    // This avoids spawning a dummy "true" process
                    let (child, pid) = match std::mem::replace(&mut self.state, NodeState::Pending)
                    {
                        NodeState::Running { child, pid } => (child, pid),
                        _ => unreachable!("State was Running before replace"),
                    };
                    self.handle_running(child, pid).await?
                }
                NodeState::Respawning { attempt, .. } => self.handle_respawning(attempt).await?,
                NodeState::Stopped { .. } | NodeState::Failed { .. } => {
                    // Keep actor alive to receive Start/Restart commands from Web UI
                    self.handle_stopped().await?
                }
            };

            if !should_continue {
                break;
            }
        }

        debug!("{}: Container actor finished", self.name);
        Ok(())
    }
}
