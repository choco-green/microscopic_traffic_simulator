mod snapshot;
mod state;

use crate::analytics::{AnalyticsRecorder, AnalyticsStepInput};
use crate::config::SimulationConfig;
use crate::scenarios;
use crate::simulation::Network;
use crate::simulation::NodeRole;
use crate::simulation::SimulationStep;
use crate::simulation::{LaneChangeEvent, SimulationEvent};
use crate::simulation::{SpawnerState, tick_spawners};
pub use snapshot::SimulationSessionSnapshot;
use state::{PlaybackState, SimulationProgress};

pub struct SimulationSession {
    network: Network,
    simulation_config: SimulationConfig,
    playback: PlaybackState,
    progress: SimulationProgress,
    pub(crate) spawners: SpawnerState,
    analytics: AnalyticsRecorder,
}

pub struct SessionStepReport {
    pub lane_change_events: Vec<LaneChangeEvent>,
    pub events: Vec<SimulationEvent>,
    pub spawned_vehicles: u32,
    pub exited_vehicles: u32,
    pub exited_emissions_g: f32,
}

impl Default for SimulationSession {
    fn default() -> Self {
        Self::new()
    }
}

impl SimulationSession {
    pub fn new() -> Self {
        Self::with_network_and_config(scenarios::empty(), SimulationConfig::default())
    }

    pub fn with_network_and_config(network: Network, simulation_config: SimulationConfig) -> Self {
        debug_assert!(network.validate().is_ok());
        debug_assert!(simulation_config.validate().is_ok());
        Self {
            network,
            simulation_config,
            playback: PlaybackState::default(),
            progress: SimulationProgress::default(),
            spawners: SpawnerState::default(),
            analytics: AnalyticsRecorder::default(),
        }
    }

    pub fn snapshot(&self) -> SimulationSessionSnapshot {
        SimulationSessionSnapshot::from_session(self)
    }

    pub fn network(&self) -> &Network {
        &self.network
    }

    pub fn simulation_config(&self) -> &SimulationConfig {
        &self.simulation_config
    }

    pub fn playback(&self) -> &PlaybackState {
        &self.playback
    }

    pub fn progress(&self) -> &SimulationProgress {
        &self.progress
    }

    pub fn analytics(&self) -> &AnalyticsRecorder {
        &self.analytics
    }

    pub fn set_simulation_config(&mut self, simulation_config: SimulationConfig) {
        debug_assert!(simulation_config.validate().is_ok());
        self.simulation_config = simulation_config;
    }

    pub fn set_sim_dt(&mut self, sim_dt: f32) {
        self.playback.sim_dt = sim_dt.max(f32::EPSILON);
    }

    pub fn set_sim_speed(&mut self, sim_speed: f32) {
        self.playback.sim_speed = sim_speed.max(0.0);
    }

    pub fn set_running(&mut self, running: bool) {
        self.playback.running = running;
    }

    pub fn toggle_running(&mut self) -> bool {
        self.playback.running = !self.playback.running;
        self.playback.running
    }

    pub fn replace_network(&mut self, network: Network) {
        debug_assert!(network.validate().is_ok());
        self.network = network;
        self.set_running(false);
        self.progress = SimulationProgress::default();
        self.spawners.reset();
        self.analytics = AnalyticsRecorder::default();
    }

    pub fn update_node_role(&mut self, node_idx: usize, role: NodeRole) -> bool {
        self.network.set_node_role(node_idx, role)
    }

    pub fn set_ramp_meters_enabled(&mut self, enabled: bool) {
        self.network.set_ramp_meters_enabled(enabled);
    }

    pub fn set_spawners_dynamic(&mut self, dynamic: bool) {
        self.network.set_spawners_dynamic(dynamic);
    }

    pub fn start_analytics_recording(&mut self) {
        self.analytics.start_recording(self.progress.sim_step);
    }

    pub fn stop_analytics_recording(&mut self) {
        self.analytics.stop_recording();
    }

    pub fn toggle_analytics_recording(&mut self) -> bool {
        if self.analytics.recording {
            self.stop_analytics_recording();
        } else {
            self.start_analytics_recording();
        }
        self.analytics.recording
    }

    pub fn clear_analytics(&mut self) {
        self.analytics.clear();
    }

    pub fn step(&mut self) -> SessionStepReport {
        let dt = self.playback.sim_dt.max(f32::EPSILON);
        let report = SimulationStep::new(&mut self.network, &self.simulation_config, dt).advance();
        let next_step = self.progress.sim_step.wrapping_add(1);
        let spawned_vehicles = tick_spawners(
            &mut self.network,
            &self.simulation_config,
            &mut self.spawners,
            dt,
            next_step,
        );

        self.progress.sim_time_s += dt;
        self.progress.sim_step = next_step;

        let events = simulation_events(
            &report.lane_change_events,
            &report.ramp_meter_releases,
            spawned_vehicles,
            report.exited_vehicles,
            report.exited_emissions_g,
        );

        self.analytics.record_step(AnalyticsStepInput {
            network: &self.network,
            config: &self.simulation_config,
            sim_time_s: self.progress.sim_time_s,
            step: self.progress.sim_step,
            events: &events,
        });

        SessionStepReport {
            lane_change_events: report.lane_change_events,
            events,
            spawned_vehicles,
            exited_vehicles: report.exited_vehicles,
            exited_emissions_g: report.exited_emissions_g,
        }
    }
}

fn simulation_events(
    lane_change_events: &[LaneChangeEvent],
    ramp_meter_releases: &[(usize, crate::simulation::Direction)],
    spawned_vehicles: u32,
    exited_vehicles: u32,
    exited_emissions_g: f32,
) -> Vec<SimulationEvent> {
    let mut events = Vec::with_capacity(
        lane_change_events.len()
            + ramp_meter_releases.len()
            + usize::from(spawned_vehicles > 0)
            + usize::from(exited_vehicles > 0),
    );
    events.extend(
        lane_change_events
            .iter()
            .cloned()
            .map(SimulationEvent::LaneChangeExecuted),
    );
    events.extend(
        ramp_meter_releases
            .iter()
            .copied()
            .map(|(node, direction)| SimulationEvent::RampMeterReleased { node, direction }),
    );
    if spawned_vehicles > 0 {
        events.push(SimulationEvent::VehicleSpawned {
            count: spawned_vehicles,
        });
    }
    if exited_vehicles > 0 {
        events.push(SimulationEvent::VehicleExited {
            count: exited_vehicles,
            emissions_g: exited_emissions_g,
        });
    }
    events
}

#[cfg(test)]
mod tests {
    use super::SimulationSession;
    use crate::config::SimulationConfig;
    use crate::scenarios;

    #[test]
    fn step_advances_progress_and_time() {
        let mut session = SimulationSession::new();

        let report = session.step();

        assert_eq!(session.progress().sim_step, 1);
        assert_eq!(session.progress().sim_time_s, session.playback().sim_dt);
        assert_eq!(report.spawned_vehicles, 0);
    }

    #[test]
    fn selected_scenarios_exercise_simulation_pipeline() {
        let mut config = SimulationConfig::default();
        config.analytics.sample_every_steps = 1;
        config.max_active_vehicles = 200;

        for name in [
            "multilane_overtaking",
            "debug_simple_merge",
            "three_to_two_merge",
            "metering_benchmark",
        ] {
            let network = scenarios::named(name, &config).expect("scenario should exist");
            let mut session = SimulationSession::with_network_and_config(network, config.clone());
            session.set_sim_dt(0.25);
            session.start_analytics_recording();

            let mut spawned = 0;
            let mut exited = 0;
            let mut lane_changes = 0;
            let mut ramp_releases = 0;
            for _ in 0..80 {
                let report = session.step();
                spawned += report.spawned_vehicles;
                exited += report.exited_vehicles;
                lane_changes += report.lane_change_events.len();
                ramp_releases += report
                    .events
                    .iter()
                    .filter(|event| {
                        matches!(
                            event,
                            crate::simulation::SimulationEvent::RampMeterReleased { .. }
                        )
                    })
                    .count();
            }

            assert_eq!(session.progress().sim_step, 80, "{name}");
            assert_eq!(session.analytics().aggregate_records.len(), 80, "{name}");
            assert!(session.network().validate().is_ok(), "{name}");
            assert!(
                session
                    .network()
                    .vehicles()
                    .iter()
                    .all(|vehicle| vehicle.velocity >= 0.0 && vehicle.displacement >= 0.0),
                "{name}"
            );
            assert!(
                spawned > 0 || exited > 0 || lane_changes > 0 || ramp_releases > 0,
                "{name} should exercise at least one event path"
            );
        }
    }

    #[test]
    fn session_controls_reset_state_and_recording() {
        let mut config = SimulationConfig::default();
        config.analytics.sample_every_steps = 1;
        let mut session = SimulationSession::with_network_and_config(
            scenarios::named("free_flow", &config).unwrap(),
            config.clone(),
        );

        assert!(!session.playback().running);
        assert!(session.toggle_running());
        session.set_sim_dt(-1.0);
        session.set_sim_speed(-2.0);
        assert!(session.playback().sim_dt > 0.0);
        assert_eq!(session.playback().sim_speed, 0.0);

        session.start_analytics_recording();
        session.step();
        assert!(!session.analytics().aggregate_records.is_empty());
        let snapshot = session.snapshot();
        assert_eq!(snapshot.sim_step, session.progress().sim_step);
        assert_eq!(
            snapshot.aggregate_record_count,
            session.analytics().aggregate_records.len()
        );
        assert!(snapshot.analytics_recording);
        assert!(!session.toggle_analytics_recording());
        assert!(!session.analytics().recording);

        session.clear_analytics();
        assert!(session.analytics().aggregate_records.is_empty());

        session.replace_network(scenarios::empty());
        assert_eq!(session.progress().sim_step, 0);
        assert!(!session.playback().running);
        assert!(session.network().vehicles().is_empty());
    }
}
