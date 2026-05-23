use super::Network;
use crate::config::SimulationConfig;
use crate::simulation::domain::{Direction, LaneKey, NO_VEHICLE};
use crate::simulation::parallel::{install_if_parallel, parallel_policy};
use rayon::prelude::*;

impl Network {
    /// Rebuilds the full spatial index for the current vehicle state.
    ///
    /// Time: O(V log V). Space: O(V).
    pub fn compute_spatial_index(&mut self, config: &SimulationConfig) {
        self.rebuild_lane_views();
        self.publish_vehicle_spacing(config);
    }

    pub(crate) fn ensure_lane_views(&mut self) {
        if self.traffic.workspace.lane_index.valid {
            return;
        }
        self.rebuild_lane_views();
    }

    pub(crate) fn rebuild_lane_views(&mut self) {
        let vehicle_count = self.traffic.vehicles.len();
        let conn_dir_count = self.road.connections.len().saturating_mul(2);
        let lane_slot_count = conn_dir_count.saturating_mul(self.max_lanes());
        let build_generation = {
            let lane_index = &mut self.traffic.workspace.lane_index;

            lane_index
                .conn_dir_vehicles
                .resize_with(conn_dir_count, Vec::new);
            lane_index.conn_dir_marks.resize(conn_dir_count, 0);
            lane_index.dirty_conn_dir_marks.resize(conn_dir_count, 0);
            lane_index.lane_ranges.resize(lane_slot_count, 0..0);
            lane_index.lane_ranges.fill(0..0);
            lane_index
                .front_vehicle_by_lane
                .resize(lane_slot_count, NO_VEHICLE);
            lane_index.front_vehicle_by_lane.fill(NO_VEHICLE);
            lane_index
                .back_vehicle_by_lane
                .resize(lane_slot_count, NO_VEHICLE);
            lane_index.back_vehicle_by_lane.fill(NO_VEHICLE);

            for slot in lane_index.occupied_conn_dirs.drain(..) {
                if let Some(vec) = lane_index.conn_dir_vehicles.get_mut(slot) {
                    vec.clear();
                }
            }

            let build_generation = lane_index.build_generation.wrapping_add(1).max(1);
            lane_index.build_generation = build_generation;
            build_generation
        };

        for index in 0..vehicle_count {
            let vehicle = &self.traffic.vehicles[index];
            let slot = vehicle.connection * 2 + vehicle.direction.as_bit();
            if self.traffic.workspace.lane_index.conn_dir_marks[slot] != build_generation {
                self.traffic.workspace.lane_index.conn_dir_marks[slot] = build_generation;
                self.traffic.workspace.lane_index.conn_dir_vehicles[slot].clear();
                self.traffic
                    .workspace
                    .lane_index
                    .occupied_conn_dirs
                    .push(slot);
            }
            self.traffic.workspace.lane_index.conn_dir_vehicles[slot].push(index);
        }

        let use_parallel = parallel_policy().use_parallel_lane_index(
            vehicle_count,
            self.traffic.workspace.lane_index.occupied_conn_dirs.len(),
        );
        let marks = self.traffic.workspace.lane_index.conn_dir_marks.clone();
        let vehicles = &self.traffic.vehicles;
        let generation = build_generation;

        {
            let lane_index = &mut self.traffic.workspace.lane_index;
            install_if_parallel(use_parallel, || {
                lane_index
                    .conn_dir_vehicles
                    .par_iter_mut()
                    .enumerate()
                    .for_each(|(slot, conn_dir)| {
                        if marks.get(slot).copied().unwrap_or(0) != generation || conn_dir.len() < 2
                        {
                            return;
                        }

                        conn_dir.sort_unstable_by(|&left, &right| {
                            let left_vehicle = &vehicles[left];
                            let right_vehicle = &vehicles[right];
                            left_vehicle
                                .lane
                                .cmp(&right_vehicle.lane)
                                .then(
                                    left_vehicle
                                        .displacement
                                        .total_cmp(&right_vehicle.displacement),
                                )
                                .then(left.cmp(&right))
                        });
                    });
            });
        }

        self.rebuild_linear_next_lane_cache();
        self.rebuild_lane_metadata();
        self.traffic.workspace.lane_index.valid = true;
    }

    pub(crate) fn insert_vehicle_into_lane_views(&mut self, vehicle_index: usize) {
        let Some(vehicle) = self.traffic.vehicles.get(vehicle_index) else {
            self.invalidate_vehicle_index();
            return;
        };
        let vehicle_connection = vehicle.connection;
        let vehicle_direction = vehicle.direction;
        let vehicle_lane = vehicle.lane;
        let vehicle_displacement = vehicle.displacement;

        let conn_dir_count = self.road.connections.len().saturating_mul(2);
        let lane_slot_count = conn_dir_count.saturating_mul(self.max_lanes());
        self.traffic
            .workspace
            .lane_index
            .conn_dir_vehicles
            .resize_with(conn_dir_count, Vec::new);
        self.traffic
            .workspace
            .lane_index
            .conn_dir_marks
            .resize(conn_dir_count, 0);
        self.traffic
            .workspace
            .lane_index
            .dirty_conn_dir_marks
            .resize(conn_dir_count, 0);
        self.traffic
            .workspace
            .lane_index
            .lane_ranges
            .resize(lane_slot_count, 0..0);
        self.traffic
            .workspace
            .lane_index
            .front_vehicle_by_lane
            .resize(lane_slot_count, NO_VEHICLE);
        self.traffic
            .workspace
            .lane_index
            .back_vehicle_by_lane
            .resize(lane_slot_count, NO_VEHICLE);
        self.rebuild_linear_next_lane_cache();

        let slot = vehicle_connection * 2 + vehicle_direction.as_bit();
        let conn_dir = &mut self.traffic.workspace.lane_index.conn_dir_vehicles[slot];
        let insert_at = conn_dir.partition_point(|&other_index| {
            let other = &self.traffic.vehicles[other_index];
            other.lane < vehicle_lane
                || (other.lane == vehicle_lane
                    && (other.displacement < vehicle_displacement
                        || (other.displacement == vehicle_displacement
                            && other_index < vehicle_index)))
        });
        conn_dir.insert(insert_at, vehicle_index);
        if !self
            .traffic
            .workspace
            .lane_index
            .occupied_conn_dirs
            .contains(&slot)
        {
            self.traffic
                .workspace
                .lane_index
                .occupied_conn_dirs
                .push(slot);
        }
        self.rebuild_lane_metadata_for_conn_dir(slot);
        self.traffic.workspace.lane_index.valid = true;
    }

    pub(crate) fn refresh_conn_dirs_after_lane_changes(
        &mut self,
        dirty_conn_dirs: &[usize],
        moved_vehicles: usize,
    ) {
        if dirty_conn_dirs.is_empty() {
            return;
        }

        let vehicle_count = self.traffic.vehicles.len();
        if parallel_policy().should_full_rebuild(moved_vehicles, vehicle_count) {
            self.rebuild_lane_views();
            return;
        }

        self.ensure_lane_views();
        self.sort_dirty_conn_dirs(dirty_conn_dirs);
    }

    fn sort_dirty_conn_dirs(&mut self, dirty_conn_dirs: &[usize]) {
        self.mark_dirty_conn_dirs(dirty_conn_dirs);
        let lane_index = &mut self.traffic.workspace.lane_index;
        let generation = lane_index.dirty_generation;
        let dirty_marks = lane_index.dirty_conn_dir_marks.clone();
        let vehicles = &self.traffic.vehicles;
        let use_parallel = parallel_policy()
            .use_parallel_lane_index(self.traffic.vehicles.len(), dirty_conn_dirs.len());

        install_if_parallel(use_parallel, || {
            lane_index
                .conn_dir_vehicles
                .par_iter_mut()
                .enumerate()
                .for_each(|(slot, conn_dir)| {
                    if dirty_marks.get(slot).copied().unwrap_or(0) != generation
                        || conn_dir.len() < 2
                    {
                        return;
                    }

                    conn_dir.sort_unstable_by(|&left, &right| {
                        let left_vehicle = &vehicles[left];
                        let right_vehicle = &vehicles[right];
                        left_vehicle
                            .lane
                            .cmp(&right_vehicle.lane)
                            .then(
                                left_vehicle
                                    .displacement
                                    .total_cmp(&right_vehicle.displacement),
                            )
                            .then(left.cmp(&right))
                    });
                });
        });

        for &slot in dirty_conn_dirs {
            self.rebuild_lane_metadata_for_conn_dir(slot);
        }
    }

    fn rebuild_linear_next_lane_cache(&mut self) {
        let lane_slot_count = self.road.connections.len().saturating_mul(2) * self.max_lanes();
        if self.traffic.workspace.lane_index.linear_next_lane.len() == lane_slot_count {
            return;
        }

        self.traffic
            .workspace
            .lane_index
            .linear_next_lane
            .resize(lane_slot_count, None);

        for connection in 0..self.road.connections.len() {
            for direction in [Direction::Forward, Direction::Backward] {
                let lanes = self.road.connections[connection].lanes(direction) as usize;
                for lane in 0..self.max_lanes() {
                    let key = LaneKey::new(connection, direction, lane as u8);
                    let lane_slot = self.lane_slot_index(key);
                    self.traffic.workspace.lane_index.linear_next_lane[lane_slot] = if lane < lanes
                    {
                        self.topology_linear_next_lane(key)
                    } else {
                        None
                    };
                }
            }
        }
    }

    fn topology_linear_next_lane(&self, key: LaneKey) -> Option<LaneKey> {
        let exit_node = self.road.connections[key.connection].exit_node(key.direction);
        if self.outgoing_connections(exit_node).len() != 1 {
            return None;
        }

        let (next_connection, next_direction) =
            self.next_connection_after(key.connection, key.direction)?;
        let next_lanes = self.road.connections[next_connection].lanes(next_direction);
        if next_lanes == 0
            || self
                .upstream_connections(next_connection, next_direction)
                .len()
                != 1
            || key.lane >= next_lanes
        {
            return None;
        }

        Some(LaneKey::new(next_connection, next_direction, key.lane))
    }

    fn mark_dirty_conn_dirs(&mut self, dirty_conn_dirs: &[usize]) {
        let lane_index = &mut self.traffic.workspace.lane_index;
        lane_index
            .dirty_conn_dir_marks
            .resize(self.road.connections.len().saturating_mul(2), 0);
        lane_index.dirty_generation = lane_index.dirty_generation.wrapping_add(1).max(1);
        let generation = lane_index.dirty_generation;
        for &slot in dirty_conn_dirs {
            if let Some(mark) = lane_index.dirty_conn_dir_marks.get_mut(slot) {
                *mark = generation;
            }
        }
    }

    fn rebuild_lane_metadata(&mut self) {
        let occupied = self.traffic.workspace.lane_index.occupied_conn_dirs.clone();
        for slot in occupied {
            self.rebuild_lane_metadata_for_conn_dir(slot);
        }
    }

    fn rebuild_lane_metadata_for_conn_dir(&mut self, conn_dir_slot: usize) {
        let max_lanes = self.max_lanes();
        let base = conn_dir_slot.saturating_mul(max_lanes);
        for lane in 0..max_lanes {
            self.traffic.workspace.lane_index.lane_ranges[base + lane] = 0..0;
            self.traffic.workspace.lane_index.front_vehicle_by_lane[base + lane] = NO_VEHICLE;
            self.traffic.workspace.lane_index.back_vehicle_by_lane[base + lane] = NO_VEHICLE;
        }

        let Some(conn_dir) = self
            .traffic
            .workspace
            .lane_index
            .conn_dir_vehicles
            .get(conn_dir_slot)
        else {
            return;
        };
        if conn_dir.is_empty() {
            return;
        }

        let mut start = 0usize;
        while start < conn_dir.len() {
            let lane = self.traffic.vehicles[conn_dir[start]].lane as usize;
            let mut end = start + 1;
            while end < conn_dir.len() && self.traffic.vehicles[conn_dir[end]].lane as usize == lane
            {
                end += 1;
            }

            if lane < max_lanes {
                self.traffic.workspace.lane_index.lane_ranges[base + lane] = start..end;
                self.traffic.workspace.lane_index.front_vehicle_by_lane[base + lane] =
                    conn_dir[start] as u32;
                self.traffic.workspace.lane_index.back_vehicle_by_lane[base + lane] =
                    conn_dir[end - 1] as u32;
            }
            start = end;
        }
    }
}
