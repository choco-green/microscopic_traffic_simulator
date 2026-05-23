use super::Network;
use crate::config::SimulationConfig;
use crate::simulation::domain::{LARGE_GAP, LaneKey, NO_VEHICLE, Vehicle};
use crate::simulation::parallel::{install_if_parallel, parallel_policy};
use rayon::prelude::*;

const MIN_CONN_LEN: f32 = 1e-6;

impl Network {
    pub(crate) fn publish_vehicle_spacing(&mut self, config: &SimulationConfig) {
        self.ensure_lane_views();
        self.reset_all_spacing_fields();

        if !self.link_same_lane_pairs() {
            self.rebuild_lane_views();
            self.reset_all_spacing_fields();
            let _ = self.link_same_lane_pairs();
        }

        self.link_downstream_lane_pairs(config.max_cross_connection_search_distance());
    }

    fn reset_all_spacing_fields(&mut self) {
        let use_parallel = parallel_policy().use_parallel(self.traffic.vehicles.len());
        if use_parallel {
            install_if_parallel(true, || {
                self.traffic
                    .vehicles
                    .par_iter_mut()
                    .with_min_len(parallel_policy().chunk_size)
                    .for_each(Self::reset_vehicle_spacing);
            });
        } else {
            for vehicle in &mut self.traffic.vehicles {
                Self::reset_vehicle_spacing(vehicle);
            }
        }
    }

    fn link_same_lane_pairs(&mut self) -> bool {
        let occupied = self.traffic.workspace.lane_index.occupied_conn_dirs.clone();
        for slot in occupied {
            if !self.link_same_lane_pairs_in_conn_dir(slot) {
                return false;
            }
        }
        true
    }

    fn link_same_lane_pairs_in_conn_dir(&mut self, conn_dir_slot: usize) -> bool {
        let max_lanes = self.max_lanes();
        let conn_dir = self.traffic.workspace.lane_index.conn_dir_vehicles[conn_dir_slot].clone();
        let base = conn_dir_slot * max_lanes;

        for lane in 0..max_lanes {
            let range = self.traffic.workspace.lane_index.lane_ranges[base + lane].clone();
            if range.len() < 2 {
                continue;
            }
            for window in conn_dir[range].windows(2) {
                let follower_index = window[0];
                let leader_index = window[1];
                let follower = &self.traffic.vehicles[follower_index];
                let leader = &self.traffic.vehicles[leader_index];
                if leader.displacement < follower.displacement {
                    return false;
                }
                self.link_same_lane_pair(follower_index, leader_index);
            }
        }

        true
    }
    fn link_same_lane_pair(&mut self, follower_index: usize, leader_index: usize) {
        let (follower_disp, follower_len) = {
            let follower = &self.traffic.vehicles[follower_index];
            (follower.displacement, follower.length)
        };
        let (leader_disp, leader_len) = {
            let leader = &self.traffic.vehicles[leader_index];
            (leader.displacement, leader.length)
        };

        let gap = (leader_disp - follower_disp - (follower_len + leader_len) / 2.0).max(0.1);
        self.traffic.vehicles[follower_index].gap_ahead = gap;
        self.traffic.vehicles[leader_index].gap_behind = gap;
        self.traffic.vehicles[follower_index].leader_idx = leader_index as u32;
        self.traffic.vehicles[leader_index].follower_idx = follower_index as u32;
    }

    fn link_downstream_lane_pairs(&mut self, max_distance: f32) {
        let mut visited: Vec<usize> = Vec::with_capacity(64);
        for follower_index in 0..self.traffic.vehicles.len() {
            if self.traffic.vehicles[follower_index].leader_idx != NO_VEHICLE {
                continue;
            }

            let Some((leader_index, gap)) =
                self.find_downstream_lane_leader_pair(follower_index, max_distance, &mut visited)
            else {
                continue;
            };

            if self.traffic.vehicles[leader_index].follower_idx != NO_VEHICLE {
                continue;
            }

            self.traffic.vehicles[follower_index].gap_ahead = gap;
            self.traffic.vehicles[follower_index].leader_idx = leader_index as u32;
            self.traffic.vehicles[leader_index].gap_behind = gap;
            self.traffic.vehicles[leader_index].follower_idx = follower_index as u32;
        }
    }

    fn find_downstream_lane_leader_pair(
        &self,
        follower_index: usize,
        max_distance: f32,
        visited: &mut Vec<usize>,
    ) -> Option<(usize, f32)> {
        const MAX_HOPS: usize = 64;

        visited.clear();

        let follower = &self.traffic.vehicles[follower_index];
        let mut accumulated_distance = self.road.connections[follower.connection]
            .length
            .max(MIN_CONN_LEN)
            - follower.displacement;
        if accumulated_distance > max_distance {
            return None;
        }
        let mut key = LaneKey::new(follower.connection, follower.direction, follower.lane);

        for _ in 0..MAX_HOPS {
            let next_key = self.next_linear_lane_step(key, visited)?;

            if let Some(leader_index) = self.front_vehicle_in_lane(next_key) {
                let leader = &self.traffic.vehicles[leader_index];
                let gap = (accumulated_distance + leader.displacement
                    - (leader.length + follower.length) / 2.0)
                    .max(0.1);
                return Some((leader_index, gap));
            }

            accumulated_distance += self.road.connections[next_key.connection]
                .length
                .max(MIN_CONN_LEN);
            if accumulated_distance > max_distance {
                return None;
            }
            key = next_key;
        }

        None
    }

    fn next_linear_lane_step(&self, key: LaneKey, visited: &mut Vec<usize>) -> Option<LaneKey> {
        let next_key = *self
            .traffic
            .workspace
            .lane_index
            .linear_next_lane
            .get(self.lane_slot_index(key))?
            .as_ref()?;
        let visit_index = self.lane_slot_index(next_key);
        if visited.contains(&visit_index) {
            return None;
        }
        visited.push(visit_index);
        Some(next_key)
    }

    fn front_vehicle_in_lane(&self, key: LaneKey) -> Option<usize> {
        let lane_slot = self.lane_slot_index(key);
        let vehicle = *self
            .traffic
            .workspace
            .lane_index
            .front_vehicle_by_lane
            .get(lane_slot)
            .unwrap_or(&NO_VEHICLE);
        (vehicle != NO_VEHICLE).then_some(vehicle as usize)
    }

    fn reset_vehicle_spacing(vehicle: &mut Vehicle) {
        vehicle.gap_ahead = LARGE_GAP;
        vehicle.gap_behind = LARGE_GAP;
        vehicle.leader_idx = NO_VEHICLE;
        vehicle.follower_idx = NO_VEHICLE;
    }
}
