use crate::simulation::domain::{
    ConnectionIndex, Direction, NodeIndex, NodeRole, RouteStep, VehicleIndex,
};
use crate::simulation::network::Network;

const MIN_LENGTH: f32 = 1e-6;

#[derive(Debug, Clone, Default)]
pub struct TransferStats {
    pub exited_vehicles: u32,
    pub exited_emissions_g: f32,
    pub ramp_meter_releases: Vec<(NodeIndex, Direction)>,
}

/// Transfers vehicles across connection boundaries or removes them at exits.
///
/// Time: O(V + T). Space: O(K), where K is the number of occupied lanes.
pub fn transfer_vehicles_between_connections(network: &mut Network) -> TransferStats {
    reset_transfer_entry_front_cache(network);
    let stride = network.max_lanes();
    for v in &network.traffic.vehicles {
        let slot = lane_slot(v.connection, v.direction, v.lane, stride);
        update_transfer_entry_front(
            &mut network.traffic.workspace.transfer_front_disp,
            &mut network.traffic.workspace.transfer_front_len,
            &mut network.traffic.workspace.transfer_front_used,
            slot,
            v.displacement,
            v.length,
        );
    }

    let mut stats = TransferStats::default();

    let mut index = 0;
    while index < network.traffic.vehicles.len() {
        match try_advance_vehicle(network, index, stride, &mut stats) {
            VehicleAdvanceResult::Stayed => index += 1,
            VehicleAdvanceResult::Advanced => {}
            VehicleAdvanceResult::Exited { emissions_g } => {
                stats.exited_vehicles += 1;
                stats.exited_emissions_g += emissions_g.max(0.0);
            }
        }
    }

    stats
}

enum VehicleAdvanceResult {
    Stayed,
    Advanced,
    Exited { emissions_g: f32 },
}

/// Returns true when the entry lane is too crowded for a transfer.
fn is_entry_blocked(
    front_disp: &[f32],
    front_len: &[f32],
    slot: usize,
    min_gap: f32,
    ego_len: f32,
    ego_disp: f32,
) -> bool {
    let disp = *front_disp.get(slot).unwrap_or(&f32::INFINITY);
    if !disp.is_finite() {
        return false;
    }
    let len = *front_len.get(slot).unwrap_or(&0.0);
    let gap = (disp - ego_disp - (len + ego_len) / 2.0).max(0.0);
    gap < min_gap
}

/// Advances one vehicle across a connection boundary when needed.
fn try_advance_vehicle(
    network: &mut Network,
    index: VehicleIndex,
    stride: usize,
    stats: &mut TransferStats,
) -> VehicleAdvanceResult {
    let (current_conn, dir, displacement) = {
        let v = &network.traffic.vehicles[index];
        (v.connection, v.direction, v.displacement)
    };
    let current_connection_length = network.road.connections[current_conn]
        .length
        .max(MIN_LENGTH);

    if displacement < current_connection_length {
        return VehicleAdvanceResult::Stayed;
    }

    // Remove vehicles at despawner nodes before looking for a next hop.
    let exit_node = network.road.connections[current_conn].exit_node(dir);
    if matches!(
        network.road.nodes[exit_node].role,
        NodeRole::Despawner | NodeRole::SpawnDespawner(_)
    ) {
        let removed = network.traffic.vehicles.swap_remove(index);
        return VehicleAdvanceResult::Exited {
            emissions_g: removed.emissions_g,
        };
    }

    let release = network.try_release_ramp_meter(exit_node, dir);
    if release.released {
        stats.ramp_meter_releases.push((exit_node, dir));
    }
    if !release.allowed {
        network.traffic.vehicles[index].displacement = current_connection_length;
        return VehicleAdvanceResult::Stayed;
    }

    let Some(next_hop) = resolve_next_hop(network, index) else {
        let removed = network.traffic.vehicles.swap_remove(index);
        return VehicleAdvanceResult::Exited {
            emissions_g: removed.emissions_g,
        };
    };
    let next_conn = next_hop.connection;
    let next_dir = next_hop.direction;

    let next_lanes = network.road.connections[next_conn].lanes(next_dir);
    if next_lanes == 0 {
        let removed = network.traffic.vehicles.swap_remove(index);
        return VehicleAdvanceResult::Exited {
            emissions_g: removed.emissions_g,
        };
    }

    let current_lane = network.traffic.vehicles[index].lane;

    let current_is_ramp = network.road.connections[current_conn].is_ramp;
    let next_is_ramp = network.road.connections[next_conn].is_ramp;

    // Ramps may only connect to the main road via the leftmost lane.
    // Enforce the same constraint for off-ramps leaving the main road.
    let ramp_transition = current_is_ramp ^ next_is_ramp;

    let target_lane = if ramp_transition {
        let current_lanes = network.road.connections[current_conn].lanes(dir);
        let current_outermost_lane = current_lanes.saturating_sub(1);
        if current_lane != current_outermost_lane {
            network.traffic.vehicles[index].displacement = current_connection_length;
            return VehicleAdvanceResult::Stayed;
        }
        next_lanes.saturating_sub(1)
    } else {
        current_lane
    };

    if target_lane >= next_lanes {
        network.traffic.vehicles[index].displacement = current_connection_length;
        return VehicleAdvanceResult::Stayed;
    }
    let min_gap = network.traffic.vehicles[index].idm.s0;
    let ego_len = network.traffic.vehicles[index].length;
    let new_disp = network.traffic.vehicles[index].displacement - current_connection_length;

    let slot = lane_slot(next_conn, next_dir, target_lane, stride);

    if is_entry_blocked(
        &network.traffic.workspace.transfer_front_disp,
        &network.traffic.workspace.transfer_front_len,
        slot,
        min_gap,
        ego_len,
        new_disp,
    ) {
        // Clamp to the boundary and let IDM handle the queue.
        network.traffic.vehicles[index].displacement = current_connection_length;
        return VehicleAdvanceResult::Stayed;
    }

    {
        let vehicle = &mut network.traffic.vehicles[index];
        vehicle.displacement = new_disp;
        vehicle.connection = next_conn;
        vehicle.direction = next_dir;
        // Reset cooldown only when the lane changes at the node.
        if target_lane != vehicle.lane {
            vehicle.lane_change.cooldown_s = vehicle.lane_change_params.cooldown;
        }
        vehicle.lane = target_lane;
        vehicle.lane_change.reservation = None;

        if !vehicle.route.is_empty() {
            vehicle.route_index += 1;
        }
    }

    // Update the front vehicle cache for the new lane.
    update_transfer_entry_front(
        &mut network.traffic.workspace.transfer_front_disp,
        &mut network.traffic.workspace.transfer_front_len,
        &mut network.traffic.workspace.transfer_front_used,
        slot,
        new_disp,
        ego_len,
    );

    VehicleAdvanceResult::Advanced
}

fn reset_transfer_entry_front_cache(network: &mut Network) {
    let stride = network.max_lanes();
    let slot_count = network
        .road
        .connections
        .len()
        .saturating_mul(2)
        .saturating_mul(stride);
    let workspace = &mut network.traffic.workspace;

    if workspace.transfer_front_disp.len() != slot_count {
        workspace
            .transfer_front_disp
            .resize(slot_count, f32::INFINITY);
        workspace.transfer_front_len.resize(slot_count, 0.0);
        workspace.transfer_front_used.clear();
        return;
    }

    for &slot in &workspace.transfer_front_used {
        if let Some(x) = workspace.transfer_front_disp.get_mut(slot) {
            *x = f32::INFINITY;
        }
        if let Some(x) = workspace.transfer_front_len.get_mut(slot) {
            *x = 0.0;
        }
    }
    workspace.transfer_front_used.clear();
}

fn update_transfer_entry_front(
    front_disp: &mut [f32],
    front_len: &mut [f32],
    used: &mut Vec<usize>,
    slot: usize,
    disp: f32,
    len: f32,
) {
    let Some(front_disp) = front_disp.get_mut(slot) else {
        return;
    };

    if !front_disp.is_finite() {
        used.push(slot);
        *front_disp = disp;
        if let Some(front_len) = front_len.get_mut(slot) {
            *front_len = len;
        }
        return;
    }

    if disp < *front_disp {
        *front_disp = disp;
        if let Some(front_len) = front_len.get_mut(slot) {
            *front_len = len;
        }
    }
}

#[inline]
fn lane_slot(conn: ConnectionIndex, dir: Direction, lane: u8, stride: usize) -> usize {
    (conn * 2 + dir.as_bit()) * stride + lane as usize
}

fn resolve_next_hop(network: &Network, vehicle_index: VehicleIndex) -> Option<RouteStep> {
    let vehicle = &network.traffic.vehicles[vehicle_index];
    if !vehicle.route.is_empty() {
        let next_route_index = vehicle.route_index + 1;
        return (next_route_index < vehicle.route.len()).then_some(vehicle.route[next_route_index]);
    }

    let (connection, direction) =
        network.next_connection_after(vehicle.connection, vehicle.direction)?;
    Some(RouteStep::new(connection, direction))
}
