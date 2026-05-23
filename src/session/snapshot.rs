use super::SimulationSession;
use crate::config::SimulationConfig;
use crate::simulation::Network;

#[derive(Clone)]
pub struct SimulationSessionSnapshot {
    pub network: Network,
    pub simulation_config: SimulationConfig,
    pub running: bool,
    pub sim_dt: f32,
    pub sim_speed: f32,
    pub sim_time: f32,
    pub sim_step: u64,
    pub analytics_recording: bool,
    pub aggregate_record_count: usize,
    pub vehicle_sample_count: usize,
    pub lane_change_record_count: usize,
}

impl SimulationSessionSnapshot {
    pub(super) fn from_session(session: &SimulationSession) -> Self {
        Self {
            network: session.network.clone(),
            simulation_config: session.simulation_config.clone(),
            running: session.playback.running,
            sim_dt: session.playback.sim_dt,
            sim_speed: session.playback.sim_speed,
            sim_time: session.progress.sim_time_s,
            sim_step: session.progress.sim_step,
            analytics_recording: session.analytics.recording,
            aggregate_record_count: session.analytics.aggregate_records.len(),
            vehicle_sample_count: session.analytics.vehicle_samples.len(),
            lane_change_record_count: session.analytics.lane_change_records.len(),
        }
    }
}
