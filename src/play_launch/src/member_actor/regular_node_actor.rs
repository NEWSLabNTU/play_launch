//! Regular node actor implementation
//!
//! This module implements actors for regular ROS nodes and containers.
//! Each actor is a self-contained task that manages its own lifecycle.
//!
//! Phase 5: Provides trait-based actor (RegularNodeActor).

use super::{
    actor_traits::MemberActor,
    events::{ControlEvent, StateEvent},
    model::{ActorConfig, NodeState},
};
use crate::{execution::context::NodeContext, util::logging::is_verbose};
use eyre::{Context as _, Result};
use std::{fs::File, io::Write, path::Path, process::ExitStatus, time::Duration};
use tokio::sync::{mpsc, watch};
use tracing::{debug, error, info, warn};

/// Graceful shutdown timeout before escalating to SIGKILL.
const GRACEFUL_SHUTDOWN_TIMEOUT: Duration = Duration::from_secs(5);

/// Send SIGTERM, wait up to 5s for graceful exit, then SIGKILL + wait.
#[cfg(unix)]
async fn graceful_kill(child: &mut tokio::process::Child, pid: u32, name: &str) {
    use nix::{sys::signal, unistd::Pid};

    // 1. SIGTERM — give the process a chance to clean up
    debug!("[{name}] Sending SIGTERM to pid {pid}");
    if let Err(e) = signal::kill(Pid::from_raw(pid as i32), signal::Signal::SIGTERM) {
        warn!("[{name}] Failed to send SIGTERM: {e}, falling back to SIGKILL");
        child.kill().await.ok();
        child.wait().await.ok();
        return;
    }

    // 2. Wait with timeout
    match tokio::time::timeout(GRACEFUL_SHUTDOWN_TIMEOUT, child.wait()).await {
        Ok(Ok(status)) => {
            debug!("[{name}] Process exited gracefully: {status}");
        }
        Ok(Err(e)) => {
            warn!("[{name}] Wait failed after SIGTERM: {e}");
        }
        Err(_) => {
            // 3. Timed out — escalate to SIGKILL
            warn!(
                "[{name}] Process did not exit within {}s, sending SIGKILL",
                GRACEFUL_SHUTDOWN_TIMEOUT.as_secs()
            );
            child.kill().await.ok();
            child.wait().await.ok();
        }
    }
}

#[cfg(not(unix))]
async fn graceful_kill(child: &mut tokio::process::Child, _pid: u32, name: &str) {
    debug!("[{name}] Killing process (non-Unix)");
    child.kill().await.ok();
    child.wait().await.ok();
}

/// Actor for regular ROS nodes and containers
///
/// This actor manages the full lifecycle of a regular node:
/// - Spawning the process
/// - Monitoring for exit
/// - Respawning if configured
/// - Handling control commands (stop, restart, etc.)
pub struct RegularNodeActor {
    /// Member name (for logging and identification)
    name: String,
    /// Node context with all execution data
    context: NodeContext,
    /// Actor configuration (respawn settings, etc.)
    config: ActorConfig,
    /// Current state machine state
    state: NodeState,
    /// Channel to receive control events
    control_rx: mpsc::Receiver<ControlEvent>,
    /// Channel to send state events
    state_tx: mpsc::Sender<StateEvent>,
    /// Shutdown signal receiver
    shutdown_rx: watch::Receiver<bool>,
    /// Process registry for monitoring (optional)
    process_registry: Option<
        std::sync::Arc<std::sync::Mutex<std::collections::HashMap<u32, std::path::PathBuf>>>,
    >,
    /// Consecutive crash count since the last healthy run. This is the value
    /// the Respawning state carries as `attempt`: both call sites used to pass
    /// a literal 0, so `max_respawn_attempts` could never trip and every log
    /// line read "attempt 1" however long a node had been crash-looping.
    respawn_count: u32,
    /// When the current child was spawned, for the healthy-uptime reset.
    spawned_at: Option<std::time::Instant>,
    /// The cgroup's `oom_kill` counter at spawn, to tell an OOM kill at exit.
    oom_baseline: Option<u64>,
}

impl RegularNodeActor {
    /// Create a new regular node actor
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        name: String,
        context: NodeContext,
        config: ActorConfig,
        control_rx: mpsc::Receiver<ControlEvent>,
        state_tx: mpsc::Sender<StateEvent>,
        shutdown_rx: watch::Receiver<bool>,
        process_registry: Option<
            std::sync::Arc<std::sync::Mutex<std::collections::HashMap<u32, std::path::PathBuf>>>,
        >,
    ) -> Self {
        Self {
            name,
            context,
            state: if config.start_stopped {
                NodeState::Stopped { exit_code: None }
            } else {
                NodeState::Pending
            },
            config,
            control_rx,
            state_tx,
            shutdown_rx,
            process_registry,
            respawn_count: 0,
            spawned_at: None,
            oom_baseline: None,
        }
    }

    /// Handle the Pending state - spawn the process
    async fn handle_pending(&mut self) -> Result<()> {
        // Check for shutdown before spawning
        if *self.shutdown_rx.borrow() {
            debug!("[{}] Shutdown signal detected in Pending state", self.name);
            self.transition_to_stopped(None).await?;
            return Ok(());
        }

        // Prepare execution context
        let exec = self
            .context
            .to_exec_context(self.config.pgid)
            .with_context(|| format!("Failed to prepare execution context for {}", self.name))?;

        let log_name = exec.log_name.clone();
        let output_dir = exec.output_dir.clone();
        let mut command = exec.command;
        let drains = exec.drains;

        // The launch `<timer>` delay, if this node had one. BEFORE admission,
        // so a member waiting out six seconds does not sit on a concurrency
        // permit while it does nothing — see `execution::start_delay` for why
        // this composes with the governor rather than becoming a gate in it.
        if crate::execution::start_delay::wait_for_start_delay(
            &log_name,
            self.config.start_after,
            &mut self.shutdown_rx,
        )
        .await
            == crate::execution::start_delay::StartDelay::ShutDown
        {
            debug!("[{}] Shutdown while awaiting start delay", self.name);
            self.transition_to_stopped(None).await?;
            return Ok(());
        }

        // Phase 61: wait for a startup slot. Without this every actor reaches
        // this line at once — measured on a 12-core Orin, a 144-process launch
        // put 442 tasks in the runnable queue and load1 at 203, so every node
        // initialised forty times slower than it needed to and the rest of the
        // machine was starved with it.
        //
        // Acquired AFTER to_exec_context (which only touches files) and
        // immediately BEFORE spawn, so a held slot always corresponds to a
        // real process rather than to bookkeeping.
        let permit = self
            .config
            .startup
            .admit(&log_name, self.config.startup_stage)
            .await;

        // Re-check shutdown: admission can block, and a run cancelled while
        // this actor was queued must not start a process on its way out.
        if *self.shutdown_rx.borrow() {
            debug!("[{}] Shutdown while awaiting startup slot", self.name);
            drop(permit);
            self.transition_to_stopped(None).await?;
            return Ok(());
        }

        // Spawn the process
        let spawned = command.spawn();
        // The child has its own copies of the pipes' write ends (#0112):
        // close ours, so a drain sees its stream end when the process does.
        drop(command);
        let child = match spawned {
            Ok(child) => child,
            Err(err) => {
                // The child's pre-exec report travels through the drain.
                crate::execution::screen::settle(drains);
                // `permit` is a local, so both early returns below drop it and
                // hand the slot straight to the next queued node — a failed
                // spawn must not cost the launch a settle window.
                //
                // `err` is only the child's errno. If the child got as far as
                // its own pre-exec steps, it named the one that failed in the
                // `err` file (issue #0024); say it here too, so the actor log
                // and the bundle tell the same story.
                let detail = crate::execution::node_cmdline::spawn_failure_detail(&output_dir)
                    .map(|d| format!(" — {d}"))
                    .unwrap_or_default();
                error!("[{}] Unable to start: {}{}", log_name, err, detail);
                error!("Check {}", output_dir.display());

                if !self.config.respawn_enabled {
                    self.transition_to_failed(format!("Spawn failed: {}{}", err, detail))
                        .await?;
                    return Err(eyre::eyre!("{err}{detail}"));
                }

                // Transition to Respawning on spawn failure
                warn!(
                    "[{}] Will respawn in {:.1}s",
                    log_name, self.config.respawn_delay
                );
                self.respawn_count = self.respawn_count.saturating_add(1);
                self.transition_to_respawning(None, self.respawn_count)
                    .await?;
                return Ok(());
            }
        };

        let pid = child.id().expect("Child process should have PID");
        self.spawned_at = Some(std::time::Instant::now());
        self.oom_baseline = self.context.cgroup.as_ref().and_then(|c| c.oom_kills());

        // Hold the startup slot until this child has finished initialising,
        // not until spawn() returned — spawn() returns in microseconds, so
        // releasing here would admit every remaining node at once and the
        // governor would gate nothing at all.
        permit.hold_until_settled(pid, log_name.clone());

        // Register PID for monitoring
        if let Some(ref registry) = self.process_registry {
            if let Ok(mut reg) = registry.lock() {
                reg.insert(pid, output_dir.clone());
                debug!("[{}] Registered PID {} for monitoring", self.name, pid);
            }

            // Initialize metrics CSV
            if let Err(e) = crate::monitoring::resource_monitor::initialize_metrics_csv(&output_dir)
            {
                warn!("[{}] Failed to initialize metrics CSV: {}", self.name, e);
            }
        }

        // Write PID file
        if let Err(e) = write_pid_file(&output_dir, pid) {
            warn!("[{}] Failed to write PID file: {}", self.name, e);
        }

        // Phase 38: apply resolved Linux scheduling (policy/priority/affinity) to
        // the freshly spawned PID. Strictly post-spawn — never touches exec/spawn.
        if self.config.sched_mode != crate::execution::sched_apply::SchedApplyMode::Off
            && let Some(task) = &self.config.sched
        {
            match crate::execution::rt_helper_client::apply_sched(
                self.config.sched_helper.as_ref(),
                &self.name,
                pid,
                task,
            )
            .await
            {
                Ok(()) => debug!(
                    "[{}] applied task '{}' (pid {})",
                    self.name, task.task_name, pid
                ),
                Err(e) => {
                    if self.config.sched_mode
                        == crate::execution::sched_apply::SchedApplyMode::Strict
                    {
                        self.transition_to_failed(format!("sched apply failed: {e}"))
                            .await?;
                        return Err(eyre::eyre!("sched apply failed for {}: {e}", self.name));
                    }
                    warn!("[{}] sched apply failed (pid {}): {}", self.name, pid, e);
                }
            }
        }

        // Transition to Running state
        self.state = NodeState::Running { child, pid };

        // Send Started event
        super::events::emit(
            &self.state_tx,
            StateEvent::Started {
                name: self.name.clone(),
                pid,
            },
        )
        .await;

        if is_verbose() {
            info!("[{}] Started with PID {}", self.name, pid);
        }

        Ok(())
    }

    /// Handle the Running state - wait for exit or control events
    ///
    /// Returns false if the actor should terminate
    async fn handle_running(&mut self) -> Result<bool> {
        let (mut child, pid) = match std::mem::replace(&mut self.state, NodeState::Pending) {
            NodeState::Running { child, pid } => (child, pid),
            _ => unreachable!("handle_running called in non-Running state"),
        };

        tokio::select! {
            // Process exited
            result = child.wait() => {
                // Unregister PID
                if let Some(ref registry) = self.process_registry
                    && let Ok(mut reg) = registry.lock() {
                        reg.remove(&pid);
                        debug!("[{}] Unregistered PID {}", self.name, pid);
                    }

                // A run that stayed up this long counts as healthy, and
                // resets the crash streak: a node that crashes once an hour
                // must not creep toward max_respawn_attempts forever.
                const HEALTHY_UPTIME_SECS: u64 = 30;
                let uptime = self.spawned_at.map(|t| t.elapsed());
                let was_healthy =
                    uptime.is_some_and(|d| d.as_secs() >= HEALTHY_UPTIME_SECS);
                let clean_exit = matches!(&result, Ok(status) if status.success());
                if was_healthy || clean_exit {
                    self.respawn_count = 0;
                } else {
                    self.respawn_count = self.respawn_count.saturating_add(1);
                }

                let (exit_code, signal) = match result {
                    Ok(status) => {
                        self.save_status(&status)?;
                        use std::os::unix::process::ExitStatusExt;
                        (status.code(), status.signal())
                    }
                    Err(err) => {
                        error!("[{}] Failed to wait for process: {}", self.name, err);
                        (None, None)
                    }
                };
                let (at_ms, uptime_ms, oom_killed) = super::events::exit_facts(
                    self.spawned_at,
                    self.oom_baseline,
                    self.context.cgroup.as_ref(),
                );

                // Send Exited event
                super::events::emit(&self.state_tx, StateEvent::Exited {
                    name: self.name.clone(),
                    exit_code,
                    signal,
                    at_ms,
                    uptime_ms,
                    oom_killed,
                }).await;

                // Decide next state. An exit that ends the launch is not
                // respawned from: the shutdown it starts is coming (#0090).
                let ends_launch = crate::member_actor::exit_policy::ExitPolicy::of(
                    &self.context.record,
                )
                .is_some_and(|p| p.ends_launch(exit_code, signal));
                if self.config.respawn_enabled && !ends_launch {
                    self.transition_to_respawning(exit_code, self.respawn_count)
                        .await?;
                    Ok(true) // Continue running
                } else {
                    self.transition_to_stopped(exit_code).await?;
                    Ok(true) // Keep actor alive to allow Start/Restart from Web UI
                }
            }

            // Control event received
            Some(event) = self.control_rx.recv() => {
                // Put child back in state for control handler
                self.state = NodeState::Running { child, pid };
                self.handle_control_event(event).await
            }

            // Shutdown signal
            _ = self.shutdown_rx.changed() => {
                if *self.shutdown_rx.borrow() {
                    debug!("[{}] Shutdown signal received in Running state", self.name);

                    // The shutdown protocol sends the whole process group
                    // SIGINT, staggered, after play_launch leaves the ROS
                    // graph. From that SIGINT the child has the action's
                    // `sigterm_timeout` before a SIGTERM and `sigkill_timeout`
                    // more before a SIGKILL, as under `ros2 launch` (#0084).
                    // Issue #0033: the child is always stopped directly if it
                    // outlasts them, never waited on forever.
                    #[cfg(unix)]
                    {
                        let schedule = crate::process::StopSchedule::new(
                            self.context.record.sigterm_timeout,
                            self.context.record.sigkill_timeout,
                        );
                        crate::process::stop_at_shutdown(&mut child, pid, &self.name, schedule)
                            .await;
                    }
                    #[cfg(not(unix))]
                    {
                        // On non-Unix, we need to kill the child explicitly
                        child.kill().await.ok();
                        if let Ok(status) = child.wait().await {
                            debug!("[{}] Process exited with status: {:?}", self.name, status);
                        }
                    }

                    // Unregister PID
                    if let Some(ref registry) = self.process_registry
                        && let Ok(mut reg) = registry.lock() {
                            reg.remove(&pid);
                        }

                    self.transition_to_stopped(None).await?;
                    Ok(false) // Terminate
                } else {
                    // Put child back and continue
                    self.state = NodeState::Running { child, pid };
                    Ok(true)
                }
            }
        }
    }

    /// Handle the Respawning state - wait for delay then respawn
    ///
    /// Returns false if the actor should terminate
    async fn handle_respawning(&mut self) -> Result<bool> {
        let (exit_code, attempt) = match &self.state {
            NodeState::Respawning { exit_code, attempt } => (*exit_code, *attempt),
            _ => unreachable!("handle_respawning called in non-Respawning state"),
        };

        // Check if we've exceeded max attempts
        if let Some(max_attempts) = self.config.max_respawn_attempts
            && attempt >= max_attempts
        {
            error!(
                "[{}] Max respawn attempts ({}) reached",
                self.name, max_attempts
            );
            self.transition_to_failed(format!("Max respawn attempts ({}) reached", max_attempts))
                .await?;
            return Ok(false);
        }

        let delay = Duration::from_secs_f64(self.config.respawn_delay);

        // Send Respawning event
        super::events::emit(
            &self.state_tx,
            StateEvent::Respawning {
                name: self.name.clone(),
                // `attempt` is the crash streak, already incremented at the
                // exit site; adding 1 here would double-count.
                attempt,
                delay: self.config.respawn_delay,
            },
        )
        .await;

        if is_verbose() {
            info!(
                "[{}] Respawning in {:.1}s (attempt {})",
                self.name, self.config.respawn_delay, attempt
            );
        }

        // Wait for delay or shutdown/control event
        tokio::select! {
            _ = tokio::time::sleep(delay) => {
                // Delay finished, transition back to Pending to spawn again
                self.state = NodeState::Pending;
                Ok(true) // Continue to spawn
            }

            Some(event) = self.control_rx.recv() => {
                self.handle_control_event(event).await
            }

            _ = self.shutdown_rx.changed() => {
                if *self.shutdown_rx.borrow() {
                    debug!("[{}] Shutdown signal received during respawn delay", self.name);
                    self.transition_to_stopped(exit_code).await?;
                    Ok(false) // Terminate
                } else {
                    Ok(true) // Continue
                }
            }
        }
    }

    /// Handle stopped/failed state - wait for control events
    ///
    /// Returns false if the actor should terminate (shutdown), true to continue
    async fn handle_stopped(&mut self) -> Result<bool> {
        // Wait for control event or shutdown signal
        tokio::select! {
            Some(event) = self.control_rx.recv() => {
                self.handle_control_event(event).await
            }

            _ = self.shutdown_rx.changed() => {
                if *self.shutdown_rx.borrow() {
                    debug!("[{}] Shutdown signal received in Stopped/Failed state", self.name);
                    Ok(false) // Terminate
                } else {
                    Ok(true) // Continue
                }
            }
        }
    }

    /// Handle control events
    ///
    /// Returns false if the actor should terminate
    async fn handle_control_event(&mut self, event: ControlEvent) -> Result<bool> {
        match event {
            ControlEvent::Start => {
                debug!("[{}] Start requested", self.name);

                // If not running, transition to Pending to spawn
                match &self.state {
                    NodeState::Stopped { .. } | NodeState::Failed { .. } => {
                        self.state = NodeState::Pending;
                        debug!("[{}] Transitioning to Pending for spawn", self.name);
                        Ok(true) // Continue to spawn
                    }
                    NodeState::Running { .. } => {
                        debug!("[{}] Already running, ignoring start request", self.name);
                        Ok(true) // Already running, ignore
                    }
                    _ => {
                        debug!(
                            "[{}] In transition state, ignoring start request",
                            self.name
                        );
                        Ok(true) // In transition, ignore
                    }
                }
            }

            ControlEvent::Stop => {
                debug!("[{}] Stop requested", self.name);

                // Gracefully stop process if running
                if let NodeState::Running { mut child, pid } =
                    std::mem::replace(&mut self.state, NodeState::Pending)
                {
                    graceful_kill(&mut child, pid, &self.name).await;

                    // Unregister PID
                    if let Some(ref registry) = self.process_registry
                        && let Ok(mut reg) = registry.lock()
                    {
                        reg.remove(&pid);
                    }
                }

                self.transition_to_stopped(None).await?;
                Ok(true) // Keep actor alive to receive Start commands
            }

            ControlEvent::Restart => {
                debug!("[{}] Restart requested", self.name);

                // Gracefully stop process if running
                if let NodeState::Running { mut child, pid } =
                    std::mem::replace(&mut self.state, NodeState::Pending)
                {
                    graceful_kill(&mut child, pid, &self.name).await;

                    // Unregister PID
                    if let Some(ref registry) = self.process_registry
                        && let Ok(mut reg) = registry.lock()
                    {
                        reg.remove(&pid);
                    }
                }

                // Transition to Pending to spawn again
                self.state = NodeState::Pending;
                Ok(true) // Continue to spawn
            }

            ControlEvent::ReplaceContext(replacement) => {
                // Phase 106 Reload: the next spawn uses the new resolution;
                // the member keeps its own log directory and cgroup.
                if let Some(mut context) = replacement.take() {
                    context.output_dir = self.context.output_dir.clone();
                    context.cgroup = self.context.cgroup.take();
                    self.context = context;
                    info!("[{}] took the reloaded launch's resolution", self.name);
                }
                Ok(true)
            }

            ControlEvent::ToggleRespawn(enabled) => {
                info!("[{}] Toggling respawn: {}", self.name, enabled);
                self.config.respawn_enabled = enabled;
                Ok(true) // Continue
            }

            ControlEvent::ReplaceComposable { .. } | ControlEvent::AddComposable { .. } => {
                warn!(
                    "[{}] ReplaceComposable not supported for regular nodes",
                    self.name
                );
                Ok(true)
            }
            ControlEvent::LoadComposable { .. } => {
                warn!(
                    "[{}] LoadComposable not supported for regular nodes",
                    self.name
                );
                Ok(true) // Ignore
            }
            ControlEvent::UnloadComposable { .. } => {
                warn!(
                    "[{}] UnloadComposable not supported for regular nodes",
                    self.name
                );
                Ok(true) // Ignore
            }
            ControlEvent::LoadAllComposables => {
                warn!(
                    "[{}] LoadAllComposables not supported for regular nodes",
                    self.name
                );
                Ok(true) // Ignore
            }
            ControlEvent::UnloadAllComposables => {
                warn!(
                    "[{}] UnloadAllComposables not supported for regular nodes",
                    self.name
                );
                Ok(true) // Ignore
            }
            ControlEvent::ToggleComposableAutoLoad { .. } => {
                warn!(
                    "[{}] ToggleComposableAutoLoad not supported for regular nodes",
                    self.name
                );
                Ok(true) // Ignore
            }
            ControlEvent::Load => {
                warn!("[{}] Load not supported for regular nodes", self.name);
                Ok(true) // Ignore
            }
            ControlEvent::Unload => {
                warn!("[{}] Unload not supported for regular nodes", self.name);
                Ok(true) // Ignore
            }
            ControlEvent::ToggleAutoLoad(_) => {
                warn!(
                    "[{}] ToggleAutoLoad not supported for regular nodes",
                    self.name
                );
                Ok(true) // Ignore
            }
        }
    }

    /// Transition to Respawning state
    async fn transition_to_respawning(
        &mut self,
        exit_code: Option<i32>,
        attempt: u32,
    ) -> Result<()> {
        self.state = NodeState::Respawning { exit_code, attempt };
        Ok(())
    }

    /// Transition to Stopped state
    async fn transition_to_stopped(&mut self, exit_code: Option<i32>) -> Result<()> {
        self.state = NodeState::Stopped { exit_code };

        // Send Terminated event
        super::events::emit(
            &self.state_tx,
            StateEvent::Terminated {
                name: self.name.clone(),
            },
        )
        .await;

        if is_verbose() {
            info!("[{}] Stopped", self.name);
        }

        Ok(())
    }

    /// Transition to Failed state
    async fn transition_to_failed(&mut self, error: String) -> Result<()> {
        self.state = NodeState::Failed {
            error: error.clone(),
        };

        // Send Failed event
        super::events::emit(
            &self.state_tx,
            StateEvent::Failed {
                name: self.name.clone(),
                error: error.clone(),
            },
        )
        .await;

        error!("[{}] Failed", self.name);

        Ok(())
    }

    /// Save process exit status to file
    fn save_status(&self, status: &ExitStatus) -> Result<()> {
        let status_path = self.config.output_dir.join("status");
        let mut status_file = File::create(status_path)?;

        if let Some(code) = status.code() {
            writeln!(status_file, "{}", code)?;
        } else {
            writeln!(status_file, "[none]")?;
        }

        // Log status.
        //
        // A crash-looping respawn node used to print the same two ERROR lines
        // every few seconds, indefinitely (a missing GNSS receiver produced
        // ~26 identical pairs in two minutes). The first crash and every 10th
        // keep the full report; the ones in between compress to a single WARN
        // carrying the streak count. Non-respawn nodes are unchanged: their
        // one exit report is the only notice anyone gets.
        if status.success() {
            if is_verbose() {
                info!("[{}] Exited successfully", self.name);
            }
        } else {
            let code_text = match status.code() {
                Some(code) => format!("with code {}", code),
                None => "without code".to_string(),
            };
            let repeat_crash = self.config.respawn_enabled && self.respawn_count > 1;
            if repeat_crash && self.respawn_count % 10 != 1 {
                warn!(
                    "[{}] Exited {} (crash {} since last healthy run)",
                    self.name, code_text, self.respawn_count
                );
            } else if repeat_crash {
                error!(
                    "[{}] Exited {} (crash {} since last healthy run)",
                    self.name, code_text, self.respawn_count
                );
                error!("Check {}", self.config.output_dir.display());
            } else {
                error!("[{}] Exited {}", self.name, code_text);
                error!("Check {}", self.config.output_dir.display());
            }
        }

        Ok(())
    }
}

impl MemberActor for RegularNodeActor {
    async fn run(mut self) -> Result<()> {
        loop {
            match &self.state {
                NodeState::Pending => {
                    self.handle_pending().await?;
                }
                NodeState::Running { .. } => {
                    if !self.handle_running().await? {
                        break; // Terminate
                    }
                }
                NodeState::Respawning { .. } => {
                    if !self.handle_respawning().await? {
                        break; // Terminate
                    }
                }
                NodeState::Stopped { .. } | NodeState::Failed { .. } => {
                    // Keep actor alive to receive Start/Restart commands from Web UI
                    if !self.handle_stopped().await? {
                        break; // Terminate on shutdown
                    }
                }
            }
        }

        Ok(())
    }
}

/// Write PID to file
fn write_pid_file(output_dir: &Path, pid: u32) -> Result<()> {
    let pid_path = output_dir.join("pid");
    let mut pid_file = File::create(pid_path)?;
    writeln!(pid_file, "{}", pid)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    #[test]
    fn test_actor_creation() {
        // This is a placeholder test - full integration tests will be added
        // in the integration test suite
    }
}
