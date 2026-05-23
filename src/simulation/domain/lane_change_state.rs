use super::LaneIndex;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum LaneChangeReason {
    LaneDrop,
    Route,
    Discretionary,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum CooperationLevel {
    None,
    Courtesy,
    UrgentCourtesy,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum LaneChangeOutcome {
    Executed,
    WaitingCourtesy,
    Queuing,
    Blocked,
}

#[derive(Debug, Clone)]
pub struct VehicleRef {
    pub id: String,
    pub index: u32,
}

impl VehicleRef {
    pub fn new(index: usize, id: impl Into<String>) -> Self {
        Self {
            id: id.into(),
            index: index as u32,
        }
    }
}

#[derive(Debug, Clone)]
pub struct YieldRequest {
    pub follower: VehicleRef,
    pub cooperation: CooperationLevel,
    pub braking_ms2: f32,
    pub remaining_s: f32,
}

#[derive(Debug, Clone)]
pub struct LaneChangeReservation {
    pub target_lane: LaneIndex,
    pub reason: LaneChangeReason,
    pub cooperation: CooperationLevel,
    pub urgency: f32,
    pub leader: Option<VehicleRef>,
    pub follower: Option<VehicleRef>,
    pub subject_accel_cap: f32,
    pub queue_accel_cap: Option<f32>,
    pub yield_request: Option<YieldRequest>,
}

#[derive(Debug, Clone, Default)]
pub struct LaneChangeState {
    pub reservation: Option<LaneChangeReservation>,
    pub cooldown_s: f32,
    pub settle_s: f32,
}
