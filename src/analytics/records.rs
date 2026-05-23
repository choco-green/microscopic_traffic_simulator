use crate::simulation::Direction;

/// Stores one aggregate analytics sample.
#[derive(Clone)]
pub struct AggregateRecord {
    pub step: u64,
    pub sim_time_s: f32,
    pub vehicle_count: usize,
    pub mean_speed_ms: f32,
    pub total_emissions_g: f32,
    pub total_co2_kg: f32,
    pub spawned_total: u64,
    pub exited_total: u64,
}

/// Stores one sampled vehicle state.
#[derive(Clone)]
pub struct VehicleSampleRecord {
    pub step: u64,
    pub sim_time_s: f32,
    pub vehicle_id: String,
    pub connection_id: String,
    pub direction: Direction,
    pub lane: u8,
    pub displacement_m: f32,
    pub velocity_ms: f32,
    pub acceleration_ms2: f32,
    pub max_speed_ms: f32,
    pub fuel_type: String,
    pub distance_m: f32,
    pub emissions_g: f32,
    pub leader_gap_m: f32,
    pub follower_gap_m: f32,
    pub desired_gap_m: f32,
    pub lookahead_m: f32,
    pub route_index: usize,
    pub route_len: usize,
}

/// Stores one lane-change event.
#[derive(Clone)]
pub struct LaneChangeRecord {
    pub step: u64,
    pub sim_time_s: f32,
    pub vehicle_id: String,
    pub connection_id: String,
    pub direction: Direction,
    pub from_lane: u8,
    pub to_lane: u8,
    pub displacement_m: f32,
    pub velocity_ms: f32,
    pub acceleration_ms2: f32,
    pub decision: &'static str,
    pub incentive: f32,
    pub threshold: f32,
    pub current_leader_gap_m: f32,
    pub target_leader_gap_m: f32,
    pub target_follower_gap_m: f32,
    pub must_merge: bool,
    pub should_yield: bool,
    pub merge_urgency: f32,
    pub yield_urgency: f32,
    pub current_lane_accel_ms2: f32,
    pub target_lane_accel_ms2: f32,
    pub old_follower_before_ms2: f32,
    pub old_follower_after_ms2: f32,
    pub new_follower_before_ms2: f32,
    pub new_follower_after_ms2: f32,
}
