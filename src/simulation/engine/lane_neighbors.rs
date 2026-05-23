//! Spatial queries for the simulation pipeline.

use crate::config::SimulationConfig;
use crate::simulation::domain::{LaneKey, NO_VEHICLE, Vehicle, VehicleIndex};
use crate::simulation::network::Network;

pub(super) const MIN_CONN_LEN: f32 = 1e-6;

enum VisitMark {
    New,
    Seen,
    Full,
}

struct VisitSet<const N: usize> {
    len: usize,
    slots: [usize; N],
}

impl<const N: usize> VisitSet<N> {
    fn new() -> Self {
        Self {
            len: 0,
            slots: [0; N],
        }
    }

    fn mark(&mut self, slot: usize) -> VisitMark {
        for &seen in &self.slots[..self.len] {
            if seen == slot {
                return VisitMark::Seen;
            }
        }
        if self.len >= N {
            return VisitMark::Full;
        }
        self.slots[self.len] = slot;
        self.len += 1;
        VisitMark::New
    }
}

pub struct LeaderInfo {
    pub gap: f32,
    pub speed: f32,
}

pub struct FollowerInfo {
    pub index: VehicleIndex,
    pub gap: f32,
}

#[derive(Clone, Copy)]
pub struct LaneNeighborQuery {
    key: LaneKey,
    ego_index: VehicleIndex,
    ego_displacement: f32,
    ego_length: f32,
}

impl LaneNeighborQuery {
    pub fn with_key(ego_index: VehicleIndex, vehicle: &Vehicle, key: LaneKey) -> Self {
        Self {
            key,
            ego_index,
            ego_displacement: vehicle.displacement,
            ego_length: vehicle.length,
        }
    }

    #[inline]
    pub fn key(self) -> LaneKey {
        self.key
    }

    #[inline]
    pub fn ego_index(self) -> VehicleIndex {
        self.ego_index
    }

    #[inline]
    pub fn ego_displacement(self) -> f32 {
        self.ego_displacement
    }
}

pub fn precomputed_leader(vehicle: &Vehicle, vehicles: &[Vehicle]) -> Option<LeaderInfo> {
    let leader_index = (vehicle.leader_idx != NO_VEHICLE).then_some(vehicle.leader_idx as usize)?;
    let leader = vehicles.get(leader_index)?;
    Some(LeaderInfo {
        gap: vehicle.gap_ahead,
        speed: leader.velocity,
    })
}

pub fn lane_leader(
    network: &Network,
    config: &SimulationConfig,
    query: LaneNeighborQuery,
) -> Option<LeaderInfo> {
    same_connection_lane_leader(network, query)
        .map(|leader_index| leader_info_from_vehicle(network, leader_index, query))
        .or_else(|| {
            find_downstream_lane_leader(
                network,
                config.max_cross_connection_search_distance(),
                query,
            )
        })
}

pub fn lane_follower(
    network: &Network,
    config: &SimulationConfig,
    query: LaneNeighborQuery,
) -> Option<FollowerInfo> {
    same_connection_lane_follower(network, query)
        .map(|follower_index| follower_info(network, follower_index, query))
        .or_else(|| {
            find_upstream_lane_follower(
                network,
                config.max_cross_connection_search_distance(),
                query,
            )
        })
}

pub(super) fn lane_front_vehicle(network: &Network, key: LaneKey) -> Option<&Vehicle> {
    lane_slice(network, key)
        .first()
        .map(|&vehicle_index| &network.traffic.vehicles[vehicle_index])
}

pub(super) fn lane_slice(network: &Network, key: LaneKey) -> &[usize] {
    network.vehicles_in_lane(key)
}

fn leader_info_from_vehicle(
    network: &Network,
    leader_index: VehicleIndex,
    query: LaneNeighborQuery,
) -> LeaderInfo {
    let leader = &network.traffic.vehicles[leader_index];
    let gap =
        (leader.displacement - query.ego_displacement - (leader.length + query.ego_length) / 2.0)
            .max(0.1);
    LeaderInfo {
        gap,
        speed: leader.velocity,
    }
}

fn follower_info(
    network: &Network,
    follower_index: VehicleIndex,
    query: LaneNeighborQuery,
) -> FollowerInfo {
    let follower = &network.traffic.vehicles[follower_index];
    let gap = (query.ego_displacement
        - follower.displacement
        - (query.ego_length + follower.length) / 2.0)
        .max(0.1);
    FollowerInfo {
        index: follower_index,
        gap,
    }
}

fn same_connection_lane_leader(
    network: &Network,
    query: LaneNeighborQuery,
) -> Option<VehicleIndex> {
    let slice = lane_slice(network, query.key);
    let position = slice.partition_point(|&vehicle_index| {
        network.traffic.vehicles[vehicle_index].displacement <= query.ego_displacement
    });

    slice[position..]
        .iter()
        .find(|&&vehicle_index| vehicle_index != query.ego_index)
        .copied()
}

fn same_connection_lane_follower(
    network: &Network,
    query: LaneNeighborQuery,
) -> Option<VehicleIndex> {
    let slice = lane_slice(network, query.key);
    let position = slice.partition_point(|&vehicle_index| {
        network.traffic.vehicles[vehicle_index].displacement < query.ego_displacement
    });

    slice[..position]
        .iter()
        .rev()
        .find(|&&vehicle_index| vehicle_index != query.ego_index)
        .copied()
}

fn find_downstream_lane_leader(
    network: &Network,
    max_distance: f32,
    query: LaneNeighborQuery,
) -> Option<LeaderInfo> {
    const MAX_HOPS: usize = 128;
    let mut visited: VisitSet<MAX_HOPS> = VisitSet::new();

    let mut accumulated_distance = network.road.connections[query.key.connection]
        .length
        .max(MIN_CONN_LEN)
        - query.ego_displacement;
    if accumulated_distance > max_distance {
        return None;
    }
    let mut key = query.key;

    for _ in 0..MAX_HOPS {
        let connection = key.connection;
        let direction = key.direction;
        let lane = key.lane;
        let (next_connection, next_direction) =
            network.next_connection_after(connection, direction)?;
        let next_lanes = network.road.connections[next_connection].lanes(next_direction);
        if next_lanes == 0 {
            return None;
        }

        let next_key = LaneKey::new(next_connection, next_direction, lane.min(next_lanes - 1));
        let visit_index = lane_visit_index(network, next_key);
        match visited.mark(visit_index) {
            VisitMark::New => {}
            VisitMark::Seen | VisitMark::Full => return None,
        }

        if let Some(&leader_index) = lane_slice(network, next_key)
            .iter()
            .find(|&&vehicle_index| vehicle_index != query.ego_index)
        {
            let leader = &network.traffic.vehicles[leader_index];
            let gap = (accumulated_distance + leader.displacement
                - (leader.length + query.ego_length) / 2.0)
                .max(0.1);
            return Some(LeaderInfo {
                gap,
                speed: leader.velocity,
            });
        }

        accumulated_distance += network.road.connections[next_connection]
            .length
            .max(MIN_CONN_LEN);
        if accumulated_distance > max_distance {
            return None;
        }
        key = next_key;
    }

    None
}

fn find_upstream_lane_follower(
    network: &Network,
    max_distance: f32,
    query: LaneNeighborQuery,
) -> Option<FollowerInfo> {
    let mut visited: VisitSet<512> = VisitSet::new();
    let mut best = None;
    let mut stack: Vec<(LaneKey, f32)> = network
        .upstream_connections(query.key.connection, query.key.direction)
        .iter()
        .filter_map(|&(connection, direction)| {
            let lanes = network.road.connections[connection].lanes(direction);
            (lanes > 0).then_some((
                LaneKey::new(connection, direction, query.key.lane.min(lanes - 1)),
                query.ego_displacement
                    + network.road.connections[connection]
                        .length
                        .max(MIN_CONN_LEN),
            ))
        })
        .collect();

    while let Some((key, distance_offset)) = stack.pop() {
        let visit_index = lane_visit_index(network, key);
        match visited.mark(visit_index) {
            VisitMark::New => {}
            VisitMark::Seen => continue,
            VisitMark::Full => break,
        }

        let candidate =
            lane_tail_vehicle(network, key, query.ego_index).and_then(|follower_index| {
                let follower = &network.traffic.vehicles[follower_index];
                let gap = (distance_offset
                    - follower.displacement
                    - (query.ego_length + follower.length) / 2.0)
                    .max(0.1);
                (gap <= max_distance).then_some(FollowerInfo {
                    index: follower_index,
                    gap,
                })
            });
        let should_expand = candidate.is_none();
        best = closer_follower(best, candidate);

        if should_expand {
            stack.extend(
                network
                    .upstream_connections(key.connection, key.direction)
                    .iter()
                    .filter_map(|&(upstream_connection, upstream_direction)| {
                        let upstream_lanes =
                            network.road.connections[upstream_connection].lanes(upstream_direction);
                        (upstream_lanes > 0).then_some((
                            LaneKey::new(
                                upstream_connection,
                                upstream_direction,
                                key.lane.min(upstream_lanes - 1),
                            ),
                            distance_offset
                                + network.road.connections[upstream_connection]
                                    .length
                                    .max(MIN_CONN_LEN),
                        ))
                    })
                    .filter(|&(_, next_offset)| next_offset <= max_distance),
            );
        }
    }

    best
}

fn lane_tail_vehicle(
    network: &Network,
    key: LaneKey,
    ego_index: VehicleIndex,
) -> Option<VehicleIndex> {
    lane_slice(network, key)
        .iter()
        .rev()
        .find(|&&vehicle_index| vehicle_index != ego_index)
        .copied()
}

fn lane_visit_index(network: &Network, key: LaneKey) -> usize {
    network.lane_slot_index(key)
}

fn closer_follower(
    left: Option<FollowerInfo>,
    right: Option<FollowerInfo>,
) -> Option<FollowerInfo> {
    match (left, right) {
        (Some(left), Some(right)) => Some(if left.gap <= right.gap { left } else { right }),
        (Some(follower), None) | (None, Some(follower)) => Some(follower),
        (None, None) => None,
    }
}
