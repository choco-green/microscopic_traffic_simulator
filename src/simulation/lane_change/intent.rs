use super::context::{RequiredLaneWindow, step_towards_required_lane};
use crate::config::SimulationConfig;
use crate::simulation::domain::{CooperationLevel, LaneChangeReason, LaneIndex, Vehicle};

#[derive(Clone, Copy)]
pub(super) struct LaneChangeIntent {
    pub(super) reason: LaneChangeReason,
    pub(super) target_lane: LaneIndex,
    pub(super) mandatory: bool,
    pub(super) urgency: f32,
    pub(super) cooperation: CooperationLevel,
}

pub(super) fn mandatory_intent(
    config: &SimulationConfig,
    vehicle: &Vehicle,
    window: RequiredLaneWindow,
) -> Option<LaneChangeIntent> {
    let target_lane = step_towards_required_lane(vehicle.lane, window.required_lane)?;
    Some(LaneChangeIntent {
        reason: window.reason,
        target_lane,
        mandatory: true,
        urgency: window.urgency,
        cooperation: cooperation_level(config, window.time_to_boundary_s),
    })
}

pub(super) fn discretionary_intent(target_lane: LaneIndex, score: f32) -> LaneChangeIntent {
    LaneChangeIntent {
        reason: LaneChangeReason::Discretionary,
        target_lane,
        mandatory: false,
        urgency: score.max(0.0),
        cooperation: CooperationLevel::None,
    }
}

pub(super) fn cooperation_level(
    config: &SimulationConfig,
    time_to_boundary_s: f32,
) -> CooperationLevel {
    if time_to_boundary_s <= config.lane_change.urgent_courtesy_ttc_s {
        CooperationLevel::UrgentCourtesy
    } else if time_to_boundary_s <= config.lane_change.courtesy_start_ttc_s {
        CooperationLevel::Courtesy
    } else {
        CooperationLevel::None
    }
}
