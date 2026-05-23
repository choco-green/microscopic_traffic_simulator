//! Cached topology and per-tick spatial indexing for the simulation.

mod lane_index;
mod ramp_meter;
mod spawner_nodes;
mod topology;
mod vehicle_spacing;

use crate::simulation::domain::{
    Connection, ConnectionIndex, Direction, LaneIndex, LaneKey, Node, NodeIndex, NodeRole,
    Priority, RampMeterConfig, Vehicle,
};
use std::ops::Range;
type ConnDir = (ConnectionIndex, Direction);
type OutgoingEdge = (ConnectionIndex, Direction, Priority);

#[derive(Debug, Default)]
pub(crate) struct LaneViewIndex {
    pub conn_dir_vehicles: Vec<Vec<usize>>,
    pub occupied_conn_dirs: Vec<usize>,
    pub lane_ranges: Vec<Range<usize>>,
    pub front_vehicle_by_lane: Vec<u32>,
    pub back_vehicle_by_lane: Vec<u32>,
    pub linear_next_lane: Vec<Option<LaneKey>>,
    pub conn_dir_marks: Vec<u32>,
    pub dirty_conn_dir_marks: Vec<u32>,
    pub build_generation: u32,
    pub dirty_generation: u32,
    pub valid: bool,
}

#[derive(Debug, Default)]
pub(crate) struct StepWorkspace {
    pub lane_index: LaneViewIndex,
    pub accel_follower_caps: Vec<f32>,
    pub accel_values: Vec<f32>,
    pub lane_change_dirty_conn_dirs: Vec<usize>,
    pub lane_change_dirty_marks: Vec<u32>,
    pub transfer_front_disp: Vec<f32>,
    pub transfer_front_len: Vec<f32>,
    pub transfer_front_used: Vec<usize>,
    pub spawn_lane_candidates: Vec<u8>,
    pub spawner_node_indices: Vec<usize>,
    pub spawner_node_cache_built: bool,
}

#[derive(Debug, Default, Clone)]
pub(crate) struct TopologyCache {
    pub merging_peers: Vec<Vec<ConnDir>>,
    pub upstream_connections: Vec<Vec<ConnDir>>,
    pub next_conn_by_node: Vec<Option<ConnDir>>,
    pub outgoing: Vec<Vec<OutgoingEdge>>,
    pub exit_set: Vec<bool>,
    pub has_exits: bool,
    pub max_lanes: usize,
}

#[derive(Debug, Clone)]
struct RampMeterRuntime {
    rate_veh_min: f32,
    release_timer_s: f32,
    update_elapsed_s: f32,
    detector_conn: Option<ConnDir>,
    last_occupancy: f32,
}

impl RampMeterRuntime {
    fn new(cfg: &RampMeterConfig) -> Self {
        let (min_rate, max_rate) = ordered_rates(cfg.min_rate_veh_min, cfg.max_rate_veh_min);
        let rate_veh_min = if max_rate > 0.0 { max_rate } else { min_rate };
        Self {
            rate_veh_min: rate_veh_min.max(0.0),
            release_timer_s: 0.0,
            update_elapsed_s: 0.0,
            detector_conn: None,
            last_occupancy: 0.0,
        }
    }
}

fn ordered_rates(min_rate: f32, max_rate: f32) -> (f32, f32) {
    let min_rate = min_rate.max(0.0);
    let max_rate = max_rate.max(0.0);
    if min_rate <= max_rate {
        (min_rate, max_rate)
    } else {
        (max_rate, min_rate)
    }
}

#[derive(Debug, Default, Clone)]
pub(crate) struct RampMeterRuntimeCache {
    runtimes: Vec<Option<RampMeterRuntime>>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct LaneDropInfo {
    pub distance_m: f32,
    pub next_lanes: LaneIndex,
}

#[derive(Debug, Default, Clone)]
pub(crate) struct RoadTopology {
    pub nodes: Vec<Node>,
    pub connections: Vec<Connection>,
    pub cache: TopologyCache,
}

impl RoadTopology {
    fn new(nodes: Vec<Node>, connections: Vec<Connection>) -> Self {
        Self {
            nodes,
            connections,
            cache: TopologyCache::default(),
        }
    }
}

#[derive(Debug, Default)]
pub(crate) struct TrafficState {
    pub vehicles: Vec<Vehicle>,
    pub ramp_meters: RampMeterRuntimeCache,
    pub(crate) workspace: StepWorkspace,
}

impl TrafficState {
    fn new(node_count: usize, vehicles: Vec<Vehicle>) -> Self {
        Self {
            vehicles,
            ramp_meters: RampMeterRuntimeCache {
                runtimes: vec![None; node_count],
            },
            workspace: StepWorkspace::default(),
        }
    }
}

#[derive(Debug, Default)]
pub struct Network {
    pub(crate) road: RoadTopology,
    pub(crate) traffic: TrafficState,
}

impl Clone for Network {
    fn clone(&self) -> Self {
        Self {
            road: self.road.clone(),
            traffic: TrafficState {
                vehicles: self.traffic.vehicles.clone(),
                ramp_meters: self.traffic.ramp_meters.clone(),
                workspace: StepWorkspace::default(),
            },
        }
    }
}

impl Network {
    /// Creates a network and builds its caches.
    pub fn new(nodes: Vec<Node>, connections: Vec<Connection>, vehicles: Vec<Vehicle>) -> Self {
        let node_count = nodes.len();
        let mut network = Self {
            road: RoadTopology::new(nodes, connections),
            traffic: TrafficState::new(node_count, vehicles),
        };
        network.assign_endpoint_roles();
        network.build_topology_cache();
        debug_assert!(network.validate().is_ok());
        network
    }

    pub fn nodes(&self) -> &[Node] {
        &self.road.nodes
    }

    pub fn connections(&self) -> &[Connection] {
        &self.road.connections
    }

    pub fn vehicles(&self) -> &[Vehicle] {
        &self.traffic.vehicles
    }

    pub(crate) fn validate(&self) -> Result<(), String> {
        validate_network(self)
    }

    pub(crate) fn set_node_role(&mut self, node_idx: NodeIndex, role: NodeRole) -> bool {
        let Some(node) = self.road.nodes.get_mut(node_idx) else {
            return false;
        };
        node.role = role;
        self.invalidate_spawner_node_cache();
        true
    }

    /// Returns true when the network has at least one exit node.
    pub(crate) fn has_exits(&self) -> bool {
        self.road.cache.has_exits
    }

    /// Returns true when the node is treated as an exit.
    pub(crate) fn is_exit_node(&self, node: NodeIndex) -> bool {
        self.road.cache.exit_set.get(node).copied().unwrap_or(false)
    }

    /// Returns cached outgoing edges for one node.
    pub(crate) fn outgoing_connections(&self, node: NodeIndex) -> &[OutgoingEdge] {
        self.road
            .cache
            .outgoing
            .get(node)
            .map(Vec::as_slice)
            .unwrap_or(&[])
    }

    /// Returns the highest-priority outgoing connection for one node.
    pub(crate) fn next_connection(&self, node: NodeIndex) -> Option<ConnDir> {
        self.road
            .cache
            .next_conn_by_node
            .get(node)
            .copied()
            .flatten()
    }

    /// Returns the next connection after leaving a connection in one direction.
    pub(crate) fn next_connection_after(
        &self,
        connection: ConnectionIndex,
        direction: Direction,
    ) -> Option<ConnDir> {
        let exit_node = self.road.connections[connection].exit_node(direction);
        self.next_connection(exit_node)
    }

    /// Returns the next lane count when the road narrows.
    pub(crate) fn lane_drop_after(
        &self,
        connection: ConnectionIndex,
        direction: Direction,
    ) -> Option<LaneIndex> {
        let current_lanes = self.road.connections[connection].lanes(direction);
        let (next_conn, next_dir) = self.next_connection_after(connection, direction)?;
        let next_lane_count = self.road.connections[next_conn].lanes(next_dir);
        if next_lane_count == 0 || next_lane_count >= current_lanes {
            return None;
        }

        // Ignore lane-count reductions that happen because we enter or leave a ramp.
        let ramp_transition =
            self.road.connections[connection].is_ramp ^ self.road.connections[next_conn].is_ramp;
        (!ramp_transition).then_some(next_lane_count)
    }

    pub(crate) fn lane_drop_info_for_vehicle(
        &self,
        vehicle: &Vehicle,
        warning_distance_m: f32,
    ) -> Option<LaneDropInfo> {
        let mut distance_m =
            (self.road.connections[vehicle.connection].length - vehicle.displacement).max(0.0);
        if distance_m > warning_distance_m {
            return None;
        }

        let mut current_lanes = self.road.connections[vehicle.connection].lanes(vehicle.direction);
        if current_lanes == 0 {
            return None;
        }

        if !vehicle.route.is_empty()
            && vehicle.route_index < vehicle.route.len()
            && vehicle.route[vehicle.route_index].connection == vehicle.connection
            && vehicle.route[vehicle.route_index].direction == vehicle.direction
        {
            let mut idx = vehicle.route_index;
            while idx + 1 < vehicle.route.len() && distance_m <= warning_distance_m {
                let curr_conn = vehicle.route[idx].connection;
                let next = vehicle.route[idx + 1];
                let next_conn = next.connection;
                let next_dir = next.direction;
                let next_lanes = self.road.connections[next_conn].lanes(next_dir);
                let ramp_transition = self.road.connections[curr_conn].is_ramp
                    ^ self.road.connections[next_conn].is_ramp;
                if !ramp_transition && next_lanes > 0 && next_lanes < current_lanes {
                    return Some(LaneDropInfo {
                        distance_m,
                        next_lanes,
                    });
                }

                current_lanes = next_lanes;
                distance_m += self.road.connections[next_conn].length;
                idx += 1;
            }
            return None;
        }

        let mut visited = vec![false; self.road.connections.len() * 2];
        let mut conn = vehicle.connection;
        let mut dir = vehicle.direction;
        visited[self.conn_dir_index(conn, dir)] = true;

        while distance_m <= warning_distance_m {
            let (next_conn, next_dir) = self.next_connection_after(conn, dir)?;
            let next_lanes = self.road.connections[next_conn].lanes(next_dir);
            let ramp_transition =
                self.road.connections[conn].is_ramp ^ self.road.connections[next_conn].is_ramp;
            if !ramp_transition && next_lanes > 0 && next_lanes < current_lanes {
                return Some(LaneDropInfo {
                    distance_m,
                    next_lanes,
                });
            }

            current_lanes = next_lanes;
            conn = next_conn;
            dir = next_dir;
            distance_m += self.road.connections[next_conn].length;

            let slot = self.conn_dir_index(conn, dir);
            if visited[slot] {
                return None;
            }
            visited[slot] = true;
        }

        None
    }

    /// Returns cached merge peers for one connection and direction.
    pub(crate) fn merging_peers(
        &self,
        connection: ConnectionIndex,
        direction: Direction,
    ) -> &[ConnDir] {
        &self.road.cache.merging_peers[self.conn_dir_index(connection, direction)]
    }

    /// Returns cached upstream connections for one connection and direction.
    pub(crate) fn upstream_connections(
        &self,
        connection: ConnectionIndex,
        direction: Direction,
    ) -> &[ConnDir] {
        &self.road.cache.upstream_connections[self.conn_dir_index(connection, direction)]
    }

    /// Returns the sorted vehicles for one connection and direction.
    pub(crate) fn sorted_vehicles_in_conn_dir(
        &self,
        connection: ConnectionIndex,
        direction: Direction,
    ) -> &[usize] {
        self.traffic
            .workspace
            .lane_index
            .conn_dir_vehicles
            .get(self.conn_dir_index(connection, direction))
            .map(Vec::as_slice)
            .unwrap_or(&[])
    }

    /// Returns the flat cache index for one connection and direction.
    pub(crate) fn conn_dir_index(
        &self,
        connection: ConnectionIndex,
        direction: Direction,
    ) -> usize {
        connection * 2 + direction.as_bit()
    }

    #[inline]
    pub(crate) fn lane_slot_index(&self, key: LaneKey) -> usize {
        self.conn_dir_index(key.connection, key.direction) * self.max_lanes() + key.lane as usize
    }

    pub(crate) fn vehicles_in_lane(&self, key: LaneKey) -> &[usize] {
        let conn_dir = self.sorted_vehicles_in_conn_dir(key.connection, key.direction);
        let lane_slot = self.lane_slot_index(key);
        let range = self
            .traffic
            .workspace
            .lane_index
            .lane_ranges
            .get(lane_slot)
            .cloned()
            .unwrap_or(0..0);
        if range.start > range.end || range.end > conn_dir.len() {
            &[]
        } else {
            &conn_dir[range]
        }
    }

    pub fn max_lanes(&self) -> usize {
        self.road.cache.max_lanes.max(1)
    }

    pub(crate) fn invalidate_vehicle_index(&mut self) {
        self.traffic.workspace.lane_index.valid = false;
    }
}

fn validate_network(network: &Network) -> Result<(), String> {
    let node_count = network.road.nodes.len();
    for (idx, connection) in network.road.connections.iter().enumerate() {
        if connection.from_node >= node_count || connection.to_node >= node_count {
            return Err(format!("connection {idx} has an invalid endpoint"));
        }
        if connection.speed_limit <= 0.0 || !connection.speed_limit.is_finite() {
            return Err(format!("connection {idx} has an invalid speed limit"));
        }
        if connection.length < 0.0 || !connection.length.is_finite() {
            return Err(format!("connection {idx} has an invalid length"));
        }
        if connection.lanes_fwd == 0 && connection.lanes_back == 0 {
            return Err(format!("connection {idx} has no drivable lanes"));
        }
    }

    for (idx, vehicle) in network.traffic.vehicles.iter().enumerate() {
        let Some(connection) = network.road.connections.get(vehicle.connection) else {
            return Err(format!("vehicle {idx} references an unknown connection"));
        };
        let lanes = connection.lanes(vehicle.direction);
        if vehicle.lane >= lanes {
            return Err(format!("vehicle {idx} references an invalid lane"));
        }
        if vehicle.displacement < 0.0 || !vehicle.displacement.is_finite() {
            return Err(format!("vehicle {idx} has an invalid displacement"));
        }
        if vehicle.velocity < 0.0 || !vehicle.velocity.is_finite() {
            return Err(format!("vehicle {idx} has an invalid velocity"));
        }
        for step in vehicle.route.iter() {
            let Some(route_connection) = network.road.connections.get(step.connection) else {
                return Err(format!(
                    "vehicle {idx} route references an unknown connection"
                ));
            };
            if route_connection.lanes(step.direction) == 0 {
                return Err(format!("vehicle {idx} route uses a closed direction"));
            }
        }
    }

    Ok(())
}

#[cfg(test)]
mod tests {
    use super::Network;
    use crate::simulation::{
        Connection, ConnectionEndpoints, ConnectionProperties, ConnectionSpec, Direction, Node,
        Vehicle, VehicleSpec,
    };
    use crate::simulation::{IDMParams, LaneChangeDriverParams};

    fn nodes() -> Vec<Node> {
        vec![Node::new("a", 0.0, 0.0), Node::new("b", 100.0, 0.0)]
    }

    #[test]
    fn validation_accepts_consistent_network() {
        let nodes = nodes();
        let network = Network::new(
            nodes.clone(),
            vec![Connection::new(ConnectionSpec::new(
                "ab",
                ConnectionEndpoints::new(0, 1, nodes[0].position, nodes[1].position),
                ConnectionProperties::new(30.0, 10, 1, 0),
            ))],
            vec![Vehicle::new(VehicleSpec {
                id: String::from("ego"),
                connection: 0,
                direction: Direction::Forward,
                lane: 0,
                displacement: 10.0,
                velocity: 15.0,
                max_speed_limit: 30.0,
                length: 4.5,
                idm: IDMParams::default(),
                lane_change_params: LaneChangeDriverParams::default(),
            })],
        );

        assert!(network.validate().is_ok());
    }

    #[test]
    fn validation_rejects_vehicle_lane_outside_connection() {
        let nodes = nodes();
        let mut network = Network::new(
            nodes.clone(),
            vec![Connection::new(ConnectionSpec::new(
                "ab",
                ConnectionEndpoints::new(0, 1, nodes[0].position, nodes[1].position),
                ConnectionProperties::new(30.0, 10, 1, 0),
            ))],
            vec![Vehicle::new(VehicleSpec {
                id: String::from("ego"),
                connection: 0,
                direction: Direction::Forward,
                lane: 0,
                displacement: 10.0,
                velocity: 15.0,
                max_speed_limit: 30.0,
                length: 4.5,
                idm: IDMParams::default(),
                lane_change_params: LaneChangeDriverParams::default(),
            })],
        );
        network.traffic.vehicles[0].lane = 2;

        assert!(network.validate().is_err());
    }
}
