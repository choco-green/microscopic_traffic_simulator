use microscopic_traffic_simulator::{
    export_aggregate_csv, export_analytics_csv_bundle, export_vehicles_csv, load_network_with_import_config, save_network_to_file, AnalyticsExportResult,
    Direction, ImportConfig, NetworkSource,
    NodeRole, SimulationConfig, SimulationSession,
    SimulationSessionSnapshot,
};
use std::path::{Path, PathBuf};
use std::sync::{
    mpsc::{self, Receiver, Sender}, Arc,
    RwLock,
};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

const WORKER_IDLE_SLEEP: Duration = Duration::from_millis(1);
pub const TARGET_FRAME_DURATION: Duration = Duration::from_nanos(16_666_667);
const RENDER_PUBLISH_INTERVAL: Duration = TARGET_FRAME_DURATION;

pub type EngineSnapshot = SimulationSessionSnapshot;

pub struct AnalyticsStatus {
    pub recording: bool,
    pub aggregate_record_count: usize,
    pub vehicle_sample_count: usize,
    pub lane_change_record_count: usize,
}

#[derive(Clone)]
pub struct EngineVehicleSample {
    pub sim_time_s: f32,
    pub vehicle_id: String,
    pub connection_id: String,
    pub direction: Direction,
    pub lane: u8,
    pub displacement_m: f32,
}

pub struct EngineVehicleSampleReadout {
    pub sim_time_s: f32,
    pub record_vehicle_samples_enabled: bool,
    pub total_vehicle_samples: usize,
    pub len_shrank: bool,
    pub new_processed_index: usize,
    pub samples: Vec<EngineVehicleSample>,
}

pub struct EngineRuntime {
    commands: Sender<EngineCommand>,
    published: Arc<RwLock<PublishedState>>,
    worker: Option<JoinHandle<()>>,
}

impl EngineRuntime {
    pub fn new() -> Self {
        Self::with_session(SimulationSession::new())
    }

    pub fn with_session(session: SimulationSession) -> Self {
        let published = Arc::new(RwLock::new(PublishedState::from_session(&session)));
        let (commands, receiver) = mpsc::channel();
        let worker = Some(spawn_worker(session, Arc::clone(&published), receiver));

        Self {
            commands,
            published,
            worker,
        }
    }

    pub fn snapshot(&self) -> EngineSnapshot {
        self.published.read().unwrap().snapshot.clone()
    }

    pub fn vehicle_sample_readout(&self, start_index: usize) -> EngineVehicleSampleReadout {
        let published = self.published.read().unwrap();
        let total_vehicle_samples = published.vehicle_samples.len();
        let len_shrank = total_vehicle_samples < start_index;
        let start = if len_shrank {
            0
        } else {
            start_index.min(total_vehicle_samples)
        };

        EngineVehicleSampleReadout {
            sim_time_s: published.snapshot.sim_time,
            record_vehicle_samples_enabled: published.record_vehicle_samples_enabled,
            total_vehicle_samples,
            len_shrank,
            new_processed_index: total_vehicle_samples,
            samples: published.vehicle_samples[start..].to_vec(),
        }
    }

    pub fn set_simulation_config(&self, simulation_config: SimulationConfig) {
        self.send(EngineCommand::SetSimulationConfig(simulation_config));
    }

    pub fn set_playback(&self, sim_dt: f32, sim_speed: f32) {
        self.send(EngineCommand::SetPlayback { sim_dt, sim_speed });
    }

    pub fn step_once(&self) {
        self.send(EngineCommand::StepOnce);
    }

    pub fn toggle_running(&self) {
        self.send(EngineCommand::ToggleRunning);
    }

    pub fn replace_network_from_source(
        &self,
        import_config: &ImportConfig,
        source: &NetworkSource,
    ) -> Result<(), String> {
        self.request(|response| EngineCommand::ReplaceNetworkFromSource {
            import_config: import_config.clone(),
            source: source.clone(),
            response,
        })
            .unwrap_or_else(|| Err(String::from("simulation worker stopped")))
    }

    pub fn update_node_role(&self, node_idx: usize, role: NodeRole) {
        self.send(EngineCommand::UpdateNodeRole { node_idx, role });
    }

    pub fn set_ramp_meters_enabled(&self, enabled: bool) {
        self.send(EngineCommand::SetRampMetersEnabled(enabled));
    }

    pub fn set_spawners_dynamic(&self, dynamic: bool) {
        self.send(EngineCommand::SetSpawnersDynamic(dynamic));
    }

    pub fn toggle_analytics_recording(&self) -> AnalyticsStatus {
        self.request(EngineCommand::ToggleAnalyticsRecording)
            .unwrap_or(AnalyticsStatus {
                recording: false,
                aggregate_record_count: 0,
                vehicle_sample_count: 0,
                lane_change_record_count: 0,
            })
    }

    pub fn clear_analytics(&self) {
        self.send(EngineCommand::ClearAnalytics);
    }

    pub fn save_network(&self, path: &Path) -> Result<(), String> {
        self.request(|response| EngineCommand::SaveNetwork {
            path: path.to_path_buf(),
            response,
        })
            .unwrap_or_else(|| Err(String::from("simulation worker stopped")))
    }

    pub fn export_vehicles(&self, path: &Path) -> Result<usize, String> {
        self.request(|response| EngineCommand::ExportVehicles {
            path: path.to_path_buf(),
            response,
        })
            .unwrap_or_else(|| Err(String::from("simulation worker stopped")))
    }

    pub fn export_analytics_bundle(&self, path: &Path) -> Result<AnalyticsExportResult, String> {
        self.request(|response| EngineCommand::ExportAnalyticsBundle {
            path: path.to_path_buf(),
            response,
        })
            .unwrap_or_else(|| Err(String::from("simulation worker stopped")))
    }

    pub fn export_aggregate_records(&self, path: &Path) -> Result<usize, String> {
        self.request(|response| EngineCommand::ExportAggregateRecords {
            path: path.to_path_buf(),
            response,
        })
            .unwrap_or_else(|| Err(String::from("simulation worker stopped")))
    }

    fn send(&self, command: EngineCommand) {
        let _ = self.commands.send(command);
    }

    fn request<T>(&self, build: impl FnOnce(Sender<T>) -> EngineCommand) -> Option<T> {
        let (response, receiver) = mpsc::channel();
        self.commands.send(build(response)).ok()?;
        receiver.recv().ok()
    }
}

impl Drop for EngineRuntime {
    fn drop(&mut self) {
        let _ = self.commands.send(EngineCommand::Shutdown);
        if let Some(worker) = self.worker.take() {
            let _ = worker.join();
        }
    }
}

enum EngineCommand {
    SetSimulationConfig(SimulationConfig),
    SetPlayback {
        sim_dt: f32,
        sim_speed: f32,
    },
    StepOnce,
    ToggleRunning,
    ReplaceNetworkFromSource {
        import_config: ImportConfig,
        source: NetworkSource,
        response: Sender<Result<(), String>>,
    },
    UpdateNodeRole {
        node_idx: usize,
        role: NodeRole,
    },
    SetRampMetersEnabled(bool),
    SetSpawnersDynamic(bool),
    ToggleAnalyticsRecording(Sender<AnalyticsStatus>),
    ClearAnalytics,
    SaveNetwork {
        path: PathBuf,
        response: Sender<Result<(), String>>,
    },
    ExportVehicles {
        path: PathBuf,
        response: Sender<Result<usize, String>>,
    },
    ExportAnalyticsBundle {
        path: PathBuf,
        response: Sender<Result<AnalyticsExportResult, String>>,
    },
    ExportAggregateRecords {
        path: PathBuf,
        response: Sender<Result<usize, String>>,
    },
    Shutdown,
}

#[derive(Clone)]
struct PublishedState {
    snapshot: EngineSnapshot,
    record_vehicle_samples_enabled: bool,
    vehicle_samples: Vec<EngineVehicleSample>,
}

impl PublishedState {
    fn from_session(session: &SimulationSession) -> Self {
        Self {
            snapshot: session.snapshot(),
            record_vehicle_samples_enabled: session
                .simulation_config()
                .analytics
                .record_vehicle_samples,
            vehicle_samples: session
                .analytics()
                .vehicle_samples
                .iter()
                .map(|record| EngineVehicleSample {
                    sim_time_s: record.sim_time_s,
                    vehicle_id: record.vehicle_id.clone(),
                    connection_id: record.connection_id.clone(),
                    direction: record.direction,
                    lane: record.lane,
                    displacement_m: record.displacement_m,
                })
                .collect(),
        }
    }
}

fn spawn_worker(
    session: SimulationSession,
    published: Arc<RwLock<PublishedState>>,
    commands: Receiver<EngineCommand>,
) -> JoinHandle<()> {
    thread::spawn(move || run_worker(session, published, commands))
}

fn run_worker(
    mut session: SimulationSession,
    published: Arc<RwLock<PublishedState>>,
    commands: Receiver<EngineCommand>,
) {
    let mut scheduler = StepScheduler::new(Instant::now());
    let mut last_publish = Instant::now();

    loop {
        while let Ok(command) = commands.try_recv() {
            if apply_command(command, &mut session, &published, &mut scheduler) {
                return;
            }
            last_publish = Instant::now();
        }

        let now = Instant::now();
        if should_step(&session, &scheduler, now) {
            session.step();
            scheduler.mark_step_finished(Instant::now(), &session);
            publish_session_if_due(&session, &published, &mut last_publish);
            continue;
        }

        match commands.recv_timeout(scheduler.wait_duration(Instant::now(), &session)) {
            Ok(command) => {
                if apply_command(command, &mut session, &published, &mut scheduler) {
                    return;
                }
                last_publish = Instant::now();
            }
            Err(mpsc::RecvTimeoutError::Timeout) => {}
            Err(mpsc::RecvTimeoutError::Disconnected) => return,
        }
    }
}

fn apply_command(
    command: EngineCommand,
    session: &mut SimulationSession,
    published: &Arc<RwLock<PublishedState>>,
    scheduler: &mut StepScheduler,
) -> bool {
    match command {
        EngineCommand::SetSimulationConfig(simulation_config) => {
            session.set_simulation_config(simulation_config);
            publish_session(session, published);
        }
        EngineCommand::SetPlayback { sim_dt, sim_speed } => {
            session.set_sim_dt(sim_dt);
            session.set_sim_speed(sim_speed);
            scheduler.reset(Instant::now());
            publish_session(session, published);
        }
        EngineCommand::StepOnce => {
            session.set_running(false);
            session.step();
            scheduler.reset(Instant::now());
            publish_session(session, published);
        }
        EngineCommand::ToggleRunning => {
            session.toggle_running();
            scheduler.reset(Instant::now());
            publish_session(session, published);
        }
        EngineCommand::ReplaceNetworkFromSource {
            import_config,
            source,
            response,
        } => {
            let result = load_network_with_import_config(
                &source,
                session.simulation_config(),
                &import_config,
            )
                .map(|network| {
                    session.replace_network(network);
                });
            if result.is_ok() {
                scheduler.reset(Instant::now());
                publish_session(session, published);
            }
            let _ = response.send(result);
        }
        EngineCommand::UpdateNodeRole { node_idx, role } => {
            session.update_node_role(node_idx, role);
            publish_session(session, published);
        }
        EngineCommand::SetRampMetersEnabled(enabled) => {
            session.set_ramp_meters_enabled(enabled);
            publish_session(session, published);
        }
        EngineCommand::SetSpawnersDynamic(dynamic) => {
            session.set_spawners_dynamic(dynamic);
            publish_session(session, published);
        }
        EngineCommand::ToggleAnalyticsRecording(response) => {
            session.toggle_analytics_recording();
            publish_session(session, published);
            let _ = response.send(analytics_status(session));
        }
        EngineCommand::ClearAnalytics => {
            session.clear_analytics();
            publish_session(session, published);
        }
        EngineCommand::SaveNetwork { path, response } => {
            let _ = response.send(save_network_to_file(session.network(), &path));
        }
        EngineCommand::ExportVehicles { path, response } => {
            let result = export_vehicles_csv(session.network(), &path)
                .map(|()| session.network().vehicles().len());
            let _ = response.send(result);
        }
        EngineCommand::ExportAnalyticsBundle { path, response } => {
            let result = export_analytics_csv_bundle(
                session.analytics(),
                session.simulation_config(),
                &path,
            );
            let _ = response.send(result);
        }
        EngineCommand::ExportAggregateRecords { path, response } => {
            let result = export_aggregate_csv(&session.analytics().aggregate_records, &path)
                .map(|()| session.analytics().aggregate_records.len());
            let _ = response.send(result);
        }
        EngineCommand::Shutdown => return true,
    }

    false
}

fn analytics_status(session: &SimulationSession) -> AnalyticsStatus {
    AnalyticsStatus {
        recording: session.analytics().recording,
        aggregate_record_count: session.analytics().aggregate_records.len(),
        vehicle_sample_count: session.analytics().vehicle_samples.len(),
        lane_change_record_count: session.analytics().lane_change_records.len(),
    }
}

fn publish_session(session: &SimulationSession, published: &Arc<RwLock<PublishedState>>) {
    *published.write().unwrap() = PublishedState::from_session(session);
}

fn publish_session_if_due(
    session: &SimulationSession,
    published: &Arc<RwLock<PublishedState>>,
    last_publish: &mut Instant,
) {
    if last_publish.elapsed() < RENDER_PUBLISH_INTERVAL {
        return;
    }

    publish_session(session, published);
    *last_publish = Instant::now();
}

fn should_step(session: &SimulationSession, scheduler: &StepScheduler, now: Instant) -> bool {
    session.playback().running && scheduler.is_due(now)
}

#[derive(Clone, Copy)]
struct StepScheduler {
    next_step_at: Instant,
}

impl StepScheduler {
    fn new(now: Instant) -> Self {
        Self { next_step_at: now }
    }

    fn reset(&mut self, now: Instant) {
        self.next_step_at = now;
    }

    fn is_due(&self, now: Instant) -> bool {
        now >= self.next_step_at
    }

    fn mark_step_finished(&mut self, now: Instant, session: &SimulationSession) {
        // Schedule from the actual finish time so a slow simulation step does
        // not build up a burst of catch-up steps on the GUI worker.
        self.next_step_at = now + target_step_interval(session);
    }

    fn wait_duration(&self, now: Instant, session: &SimulationSession) -> Duration {
        if !session.playback().running {
            return WORKER_IDLE_SLEEP;
        }

        self.next_step_at
            .saturating_duration_since(now)
            .min(WORKER_IDLE_SLEEP)
    }
}

fn target_step_interval(session: &SimulationSession) -> Duration {
    let sim_dt = session.playback().sim_dt.max(f32::EPSILON);
    let sim_speed = session.playback().sim_speed.max(f32::EPSILON);
    Duration::from_secs_f32(sim_dt / sim_speed)
}

#[cfg(test)]
mod tests {
    use super::{
        analytics_status, apply_command, publish_session, publish_session_if_due, should_step,
        target_step_interval, EngineCommand, EngineRuntime, PublishedState, StepScheduler,
        RENDER_PUBLISH_INTERVAL,
    };
    use microscopic_traffic_simulator::{ImportConfig, NetworkSource, NodeRole, SimulationConfig, SimulationSession};
    use std::sync::{mpsc, Arc, RwLock};
    use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

    #[test]
    fn target_interval_uses_dt_over_speed() {
        let mut session = SimulationSession::new();
        session.set_sim_dt(0.2);
        session.set_sim_speed(4.0);

        let interval = target_step_interval(&session);

        assert!(interval.abs_diff(Duration::from_millis(50)) < Duration::from_micros(10));
    }

    #[test]
    fn scheduler_drops_backlog_after_slow_step() {
        let mut session = SimulationSession::new();
        session.set_sim_dt(0.01);
        session.set_sim_speed(10.0);
        let start = Instant::now();
        let mut scheduler = StepScheduler::new(start);
        let slow_finish = start + Duration::from_millis(100);

        scheduler.mark_step_finished(slow_finish, &session);

        assert_eq!(
            scheduler.next_step_at,
            slow_finish + target_step_interval(&session)
        );
    }

    fn temp_path(name: &str, ext: &str) -> std::path::PathBuf {
        let unique = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        std::env::temp_dir().join(format!("co3201_gui_runtime_{name}_{unique}.{ext}"))
    }

    #[test]
    fn apply_command_covers_worker_command_variants() {
        let mut config = SimulationConfig::default();
        config.analytics.sample_every_steps = 1;
        let mut session = SimulationSession::with_network_and_config(
            microscopic_traffic_simulator::find_scenario("metering_benchmark")
                .unwrap()
                .build(&config),
            config.clone(),
        );
        let published = Arc::new(RwLock::new(PublishedState::from_session(&session)));
        let mut scheduler = StepScheduler::new(Instant::now());

        assert!(!apply_command(
            EngineCommand::SetSimulationConfig(config.clone()),
            &mut session,
            &published,
            &mut scheduler,
        ));
        assert!(!apply_command(
            EngineCommand::SetPlayback {
                sim_dt: 0.2,
                sim_speed: 3.0,
            },
            &mut session,
            &published,
            &mut scheduler,
        ));
        assert!(!apply_command(
            EngineCommand::StepOnce,
            &mut session,
            &published,
            &mut scheduler,
        ));
        assert!(!apply_command(
            EngineCommand::ToggleRunning,
            &mut session,
            &published,
            &mut scheduler,
        ));
        assert!(should_step(
            &session,
            &scheduler,
            Instant::now() + Duration::from_secs(1)
        ));
        assert!(!apply_command(
            EngineCommand::UpdateNodeRole {
                node_idx: 0,
                role: NodeRole::Despawner,
            },
            &mut session,
            &published,
            &mut scheduler,
        ));
        assert!(!apply_command(
            EngineCommand::SetRampMetersEnabled(false),
            &mut session,
            &published,
            &mut scheduler,
        ));
        assert!(!apply_command(
            EngineCommand::SetSpawnersDynamic(true),
            &mut session,
            &published,
            &mut scheduler,
        ));

        let (tx, rx) = mpsc::channel();
        assert!(!apply_command(
            EngineCommand::ToggleAnalyticsRecording(tx),
            &mut session,
            &published,
            &mut scheduler,
        ));
        assert!(rx.recv().unwrap().recording);
        assert!(analytics_status(&session).recording);

        let (tx, rx) = mpsc::channel();
        assert!(!apply_command(
            EngineCommand::ReplaceNetworkFromSource {
                import_config: ImportConfig::default(),
                source: NetworkSource::scenario("empty"),
                response: tx,
            },
            &mut session,
            &published,
            &mut scheduler,
        ));
        assert!(rx.recv().unwrap().is_ok());

        assert!(!apply_command(
            EngineCommand::ClearAnalytics,
            &mut session,
            &published,
            &mut scheduler,
        ));

        let save_path = temp_path("save", "json");
        let vehicles_path = temp_path("vehicles", "csv");
        let stats_path = temp_path("stats", "csv");
        let bundle_path = temp_path("analytics", "csv");

        let (tx, rx) = mpsc::channel();
        assert!(!apply_command(
            EngineCommand::SaveNetwork {
                path: save_path.clone(),
                response: tx,
            },
            &mut session,
            &published,
            &mut scheduler,
        ));
        assert!(rx.recv().unwrap().is_ok());

        let (tx, rx) = mpsc::channel();
        assert!(!apply_command(
            EngineCommand::ExportVehicles {
                path: vehicles_path.clone(),
                response: tx,
            },
            &mut session,
            &published,
            &mut scheduler,
        ));
        assert_eq!(
            rx.recv().unwrap().unwrap(),
            session.network().vehicles().len()
        );

        let (tx, rx) = mpsc::channel();
        assert!(!apply_command(
            EngineCommand::ExportAnalyticsBundle {
                path: bundle_path,
                response: tx,
            },
            &mut session,
            &published,
            &mut scheduler,
        ));
        assert!(rx.recv().unwrap().is_err());

        let (tx, rx) = mpsc::channel();
        assert!(!apply_command(
            EngineCommand::ExportAggregateRecords {
                path: stats_path.clone(),
                response: tx,
            },
            &mut session,
            &published,
            &mut scheduler,
        ));
        assert_eq!(rx.recv().unwrap().unwrap(), 0);

        publish_session(&session, &published);
        let mut old_publish = Instant::now() - RENDER_PUBLISH_INTERVAL - Duration::from_millis(1);
        publish_session_if_due(&session, &published, &mut old_publish);

        assert!(apply_command(
            EngineCommand::Shutdown,
            &mut session,
            &published,
            &mut scheduler,
        ));

        let _ = std::fs::remove_file(save_path);
        let _ = std::fs::remove_file(vehicles_path);
        let _ = std::fs::remove_file(stats_path);
    }

    #[test]
    fn engine_runtime_public_api_round_trips_through_worker() {
        let mut config = SimulationConfig::default();
        config.analytics.sample_every_steps = 1;
        let session = SimulationSession::with_network_and_config(
            microscopic_traffic_simulator::find_scenario("metering_benchmark")
                .unwrap()
                .build(&config),
            config,
        );
        let engine = EngineRuntime::with_session(session);
        let save_path = temp_path("api_save", "json");
        let vehicles_path = temp_path("api_vehicles", "csv");
        let stats_path = temp_path("api_stats", "csv");
        let bundle_path = temp_path("api_bundle", "csv");

        assert_eq!(engine.snapshot().sim_step, 0);
        engine.set_playback(0.2, 2.0);
        engine.set_simulation_config(SimulationConfig::default());
        engine.set_ramp_meters_enabled(true);
        engine.set_spawners_dynamic(false);
        engine.update_node_role(0, NodeRole::Despawner);
        engine.step_once();
        engine.toggle_running();
        engine.toggle_running();

        let recording = engine.toggle_analytics_recording();
        assert!(recording.recording);
        engine.step_once();
        let stopped = engine.toggle_analytics_recording();
        assert!(!stopped.recording);

        let readout = engine.vehicle_sample_readout(usize::MAX);
        assert!(readout.len_shrank || readout.new_processed_index <= readout.total_vehicle_samples);

        assert!(
            engine
                .replace_network_from_source(
                    &ImportConfig::default(),
                    &NetworkSource::scenario("empty")
                )
                .is_ok()
        );
        assert!(engine.save_network(&save_path).is_ok());
        assert_eq!(engine.export_vehicles(&vehicles_path).unwrap(), 0);
        assert!(engine.export_aggregate_records(&stats_path).is_ok());
        assert!(engine.export_analytics_bundle(&bundle_path).is_err());
        engine.clear_analytics();

        let _ = std::fs::remove_file(save_path);
        let _ = std::fs::remove_file(vehicles_path);
        let _ = std::fs::remove_file(stats_path);
    }
}
