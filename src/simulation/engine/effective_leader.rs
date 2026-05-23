use super::lane_neighbors::{LeaderInfo, MIN_CONN_LEN, lane_front_vehicle, lane_slice};
use crate::config::SimulationConfig;
use crate::simulation::domain::{LaneKey, RouteStep, Vehicle};
use crate::simulation::network::Network;

pub fn find_effective_leader(
    network: &Network,
    config: &SimulationConfig,
    vehicle: &Vehicle,
    same_lane: Option<LeaderInfo>,
) -> Option<(f32, f32)> {
    let lookahead = config.effective_lookahead(vehicle.velocity, vehicle.idm.b);

    let end_of_lane = find_end_of_lane_leader(network, lookahead, vehicle);
    let merging = find_merging_leader(network, lookahead, vehicle);
    let downstream = find_downstream_leader(network, lookahead, vehicle);

    closer_leader([same_lane, end_of_lane, merging, downstream])
        .map(|leader| (leader.gap, vehicle.velocity - leader.speed))
}

fn closer_leader(leaders: impl IntoIterator<Item = Option<LeaderInfo>>) -> Option<LeaderInfo> {
    leaders
        .into_iter()
        .fold(None, |best, candidate| match (best, candidate) {
            (Some(left), Some(right)) => Some(if left.gap <= right.gap { left } else { right }),
            (Some(leader), None) | (None, Some(leader)) => Some(leader),
            (None, None) => None,
        })
}

fn find_end_of_lane_leader(network: &Network, lookahead: f32, ego: &Vehicle) -> Option<LeaderInfo> {
    let next_lane_count = network.lane_drop_after(ego.connection, ego.direction)?;
    if next_lane_count == 0 || ego.lane < next_lane_count {
        return None;
    }

    let current_length = network.road.connections[ego.connection]
        .length
        .max(MIN_CONN_LEN);
    let distance_to_end = current_length - ego.displacement;
    if distance_to_end > lookahead {
        return None;
    }

    Some(LeaderInfo {
        gap: distance_to_end.max(0.1),
        speed: 0.0,
    })
}

fn find_merging_leader(network: &Network, lookahead: f32, ego: &Vehicle) -> Option<LeaderInfo> {
    let distance_to_merge = network.road.connections[ego.connection].length - ego.displacement;
    if distance_to_merge > lookahead {
        return None;
    }

    let ego_is_ramp = network.road.connections[ego.connection].is_ramp;
    let ego_outermost_lane = network.road.connections[ego.connection]
        .lanes(ego.direction)
        .saturating_sub(1);
    if ego_is_ramp && ego.lane != ego_outermost_lane {
        return None;
    }

    let mut best = None;
    for &(connection, direction) in network.merging_peers(ego.connection, ego.direction) {
        let peer_is_ramp = network.road.connections[connection].is_ramp;
        let ramp_transition = ego_is_ramp ^ peer_is_ramp;
        if ramp_transition && !ego_is_ramp && ego.lane != ego_outermost_lane {
            // Mainline lanes other than the leftmost should not treat ramp traffic as merging.
            continue;
        }

        let partner_length = network.road.connections[connection].length;
        let partner_slice = if ramp_transition {
            let partner_outermost_lane = network.road.connections[connection]
                .lanes(direction)
                .saturating_sub(1);
            lane_slice(
                network,
                LaneKey::new(connection, direction, partner_outermost_lane),
            )
        } else {
            network.sorted_vehicles_in_conn_dir(connection, direction)
        };
        for &vehicle_index in partner_slice {
            let vehicle = &network.traffic.vehicles[vehicle_index];
            let partner_distance = partner_length - vehicle.displacement;
            if partner_distance >= lookahead {
                continue;
            }

            let gap = distance_to_merge - partner_distance - (vehicle.length + ego.length) / 2.0;
            if gap <= -vehicle.length {
                continue;
            }

            let candidate = LeaderInfo {
                gap: gap.max(0.1),
                speed: vehicle.velocity,
            };
            if best
                .as_ref()
                .map(|current: &LeaderInfo| candidate.gap < current.gap)
                .unwrap_or(true)
            {
                best = Some(candidate);
            }
        }
    }

    best
}

fn find_downstream_leader(network: &Network, lookahead: f32, ego: &Vehicle) -> Option<LeaderInfo> {
    let current_length = network.road.connections[ego.connection]
        .length
        .max(MIN_CONN_LEN);
    let distance_to_end = current_length - ego.displacement;
    if distance_to_end > lookahead {
        return None;
    }

    let mut accumulated_distance = distance_to_end;
    let mut key = LaneKey::new(ego.connection, ego.direction, ego.lane);
    let mut route_idx = ego.route_index;
    let use_route = !ego.route.is_empty()
        && route_idx < ego.route.len()
        && ego.route[route_idx].connection == ego.connection
        && ego.route[route_idx].direction == ego.direction;

    loop {
        let connection = key.connection;
        let direction = key.direction;
        let lane = key.lane;
        let next = if use_route {
            let next_route_index = route_idx + 1;
            match ego.route.get(next_route_index).copied() {
                Some(step) => {
                    route_idx = next_route_index;
                    step
                }
                None => return None,
            }
        } else {
            let (connection, direction) = network.next_connection_after(connection, direction)?;
            RouteStep::new(connection, direction)
        };
        let next_connection = next.connection;
        let next_direction = next.direction;
        let next_lanes = network.road.connections[next_connection].lanes(next_direction);
        if next_lanes == 0 {
            return Some(LeaderInfo {
                gap: accumulated_distance.max(0.1),
                speed: 0.0,
            });
        }

        let next_lane = if use_route {
            let current_is_ramp = network.road.connections[connection].is_ramp;
            let next_is_ramp = network.road.connections[next_connection].is_ramp;
            let ramp_transition = current_is_ramp ^ next_is_ramp;

            if ramp_transition {
                let current_lanes = network.road.connections[connection].lanes(direction);
                let current_outermost_lane = current_lanes.saturating_sub(1);
                if lane != current_outermost_lane {
                    return Some(LeaderInfo {
                        gap: accumulated_distance.max(0.1),
                        speed: 0.0,
                    });
                }
                next_lanes.saturating_sub(1)
            } else if lane >= next_lanes {
                return Some(LeaderInfo {
                    gap: accumulated_distance.max(0.1),
                    speed: 0.0,
                });
            } else {
                lane
            }
        } else {
            lane.min(next_lanes - 1)
        };

        let next_key = LaneKey::new(next_connection, next_direction, next_lane);

        if let Some(leader) = lane_front_vehicle(network, next_key) {
            let gap = (accumulated_distance + leader.displacement
                - (leader.length + ego.length) / 2.0)
                .max(0.1);
            return Some(LeaderInfo {
                gap,
                speed: leader.velocity,
            });
        }

        accumulated_distance += network.road.connections[next_connection]
            .length
            .max(MIN_CONN_LEN);
        if accumulated_distance > lookahead {
            return None;
        }

        key = next_key;
    }
}
