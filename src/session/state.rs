#[derive(Debug, Clone)]
pub struct PlaybackState {
    pub running: bool,
    pub sim_dt: f32,
    pub sim_speed: f32,
}

impl Default for PlaybackState {
    fn default() -> Self {
        Self {
            running: false,
            sim_dt: 0.01,
            sim_speed: 1.0,
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct SimulationProgress {
    pub sim_time_s: f32,
    pub sim_step: u64,
}
