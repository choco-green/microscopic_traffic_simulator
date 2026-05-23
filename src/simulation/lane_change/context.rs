use crate::config::SimulationConfig;
use crate::simulation::domain::{LaneChangeReason, LaneIndex, Vehicle};
use crate::simulation::network::Network;

#[derive(Clone, Copy)]
pub(super) struct RequiredLaneWindow {
    pub(super) reason: LaneChangeReason,
    pub(super) distance_m: f32,
    pub(super) required_lane: LaneIndex,
    pub(super) time_to_boundary_s: f32,
    pub(super) urgency: f32,
}

pub(super) fn required_lane_window(
    network: &Network,
    config: &SimulationConfig,
    vehicle: &Vehicle,
) -> Option<RequiredLaneWindow> {
    let lane_drop = lane_drop_window(network, config, vehicle);
    let route = route_transition_window(network, config, vehicle);

    match (lane_drop, route) {
        (Some(a), Some(b)) => Some(if a.distance_m <= b.distance_m { a } else { b }),
        (Some(window), None) | (None, Some(window)) => Some(window),
        (None, None) => None,
    }
}

pub(super) fn step_towards_required_lane(
    current_lane: LaneIndex,
    required_lane: LaneIndex,
) -> Option<LaneIndex> {
    if current_lane < required_lane {
        Some(current_lane + 1)
    } else if current_lane > required_lane {
        Some(current_lane.saturating_sub(1))
    } else {
        None
    }
}

fn lane_drop_window(
    network: &Network,
    config: &SimulationConfig,
    vehicle: &Vehicle,
) -> Option<RequiredLaneWindow> {
    let preview_distance = config.lane_change.preview_distance_m.max(0.0);
    let drop = network.lane_drop_info_for_vehicle(vehicle, preview_distance)?;
    if vehicle.lane < drop.next_lanes || drop.next_lanes == 0 {
        return None;
    }

    let required_lane = drop.next_lanes.saturating_sub(1);
    Some(build_window(
        config,
        LaneChangeReason::LaneDrop,
        required_lane,
        drop.distance_m,
        vehicle.velocity,
    ))
}

fn route_transition_window(
    network: &Network,
    config: &SimulationConfig,
    vehicle: &Vehicle,
) -> Option<RequiredLaneWindow> {
    let preview_distance = config.lane_change.preview_distance_m.max(0.0);
    let distance_m = distance_to_next_ramp_transition(network, vehicle, preview_distance)?;
    let conn = &network.road.connections[vehicle.connection];
    let mut required_lane = conn.lanes(vehicle.direction).saturating_sub(1);
    if let Some(drop) = network.lane_drop_info_for_vehicle(vehicle, preview_distance)
        && required_lane >= drop.next_lanes
    {
        required_lane = drop.next_lanes.saturating_sub(1);
    }
    Some(build_window(
        config,
        LaneChangeReason::Route,
        required_lane,
        distance_m,
        vehicle.velocity,
    ))
}

fn build_window(
    config: &SimulationConfig,
    reason: LaneChangeReason,
    required_lane: LaneIndex,
    distance_m: f32,
    speed: f32,
) -> RequiredLaneWindow {
    let time_to_boundary_s = if speed > 0.1 {
        distance_m / speed
    } else {
        f32::INFINITY
    };
    let urgency = if time_to_boundary_s.is_finite() {
        (1.0 - time_to_boundary_s / config.lane_change.courtesy_start_ttc_s.max(1.0))
            .clamp(0.0, 1.0)
    } else {
        0.0
    };

    RequiredLaneWindow {
        reason,
        distance_m,
        required_lane,
        time_to_boundary_s,
        urgency,
    }
}

fn distance_to_next_ramp_transition(
    network: &Network,
    vehicle: &Vehicle,
    preview_distance_m: f32,
) -> Option<f32> {
    if vehicle.route.is_empty()
        || vehicle.route_index >= vehicle.route.len()
        || vehicle.route[vehicle.route_index].connection != vehicle.connection
        || vehicle.route[vehicle.route_index].direction != vehicle.direction
    {
        return None;
    }

    let mut distance_m =
        (network.road.connections[vehicle.connection].length - vehicle.displacement).max(0.0);
    if distance_m > preview_distance_m {
        return None;
    }

    let mut idx = vehicle.route_index;
    while idx + 1 < vehicle.route.len() && distance_m <= preview_distance_m {
        let curr_conn = vehicle.route[idx].connection;
        let next_conn = vehicle.route[idx + 1].connection;
        let ramp_transition = network.road.connections[curr_conn].is_ramp
            ^ network.road.connections[next_conn].is_ramp;
        if ramp_transition {
            return Some(distance_m);
        }

        distance_m += network.road.connections[next_conn].length;
        idx += 1;
    }

    None
}
