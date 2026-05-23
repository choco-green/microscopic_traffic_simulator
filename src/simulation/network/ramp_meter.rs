use super::{ConnDir, Network, RampMeterRuntime, ordered_rates};
use crate::simulation::domain::{ConnectionIndex, Direction, NodeIndex, NodeRole, RampMeterConfig};

#[derive(Debug, Clone, Copy)]
pub(crate) struct RampMeterReleaseDecision {
    pub(crate) allowed: bool,
    pub(crate) released: bool,
}

impl RampMeterReleaseDecision {
    const fn allowed_without_release() -> Self {
        Self {
            allowed: true,
            released: false,
        }
    }

    const fn held() -> Self {
        Self {
            allowed: false,
            released: false,
        }
    }

    const fn released() -> Self {
        Self {
            allowed: true,
            released: true,
        }
    }
}

impl Network {
    pub(crate) fn tick_ramp_meters(&mut self, dt: f32) {
        if self.traffic.ramp_meters.runtimes.len() != self.road.nodes.len() {
            self.traffic
                .ramp_meters
                .runtimes
                .resize(self.road.nodes.len(), None);
        }

        let dt = dt.max(0.0);

        for node_idx in 0..self.road.nodes.len() {
            let NodeRole::RampMeter(cfg) = &self.road.nodes[node_idx].role else {
                self.traffic.ramp_meters.runtimes[node_idx] = None;
                continue;
            };

            if !cfg.enabled {
                continue;
            }

            if self.traffic.ramp_meters.runtimes[node_idx].is_none() {
                self.traffic.ramp_meters.runtimes[node_idx] = Some(RampMeterRuntime::new(cfg));
            }

            {
                let runtime = self.traffic.ramp_meters.runtimes[node_idx]
                    .as_mut()
                    .unwrap();
                runtime.release_timer_s = (runtime.release_timer_s - dt).max(0.0);
                runtime.update_elapsed_s += dt;
            }

            let update_period = cfg.update_period_s.max(0.1);
            loop {
                let needs_update = self.traffic.ramp_meters.runtimes[node_idx]
                    .as_ref()
                    .is_some_and(|runtime| runtime.update_elapsed_s >= update_period);
                if !needs_update {
                    break;
                }

                {
                    let runtime = self.traffic.ramp_meters.runtimes[node_idx]
                        .as_mut()
                        .unwrap();
                    runtime.update_elapsed_s -= update_period;
                }

                let detector = self.infer_ramp_meter_detector(node_idx, cfg);
                let occ_opt = detector.map(|(conn, dir)| {
                    self.estimate_conn_dir_occupancy(conn, dir, cfg.detector_length_m)
                });

                let current_rate = self.traffic.ramp_meters.runtimes[node_idx]
                    .as_ref()
                    .map(|runtime| runtime.rate_veh_min)
                    .unwrap_or(0.0);

                let mut next_rate = current_rate;
                if let Some(occ) = occ_opt {
                    let desired = cfg.desired_occupancy.clamp(0.0, 1.0);
                    let error = desired - occ;
                    let gain = cfg.gain.max(0.0);
                    // ALINEA-style feedback: increase the release rate when the
                    // downstream detector is under target occupancy and reduce it
                    // when occupancy is too high.
                    let raw = current_rate + gain * error;
                    let (min_rate, max_rate) =
                        ordered_rates(cfg.min_rate_veh_min, cfg.max_rate_veh_min);
                    next_rate = if max_rate > 0.0 {
                        raw.clamp(min_rate, max_rate)
                    } else {
                        raw.max(0.0)
                    };
                }

                let runtime = self.traffic.ramp_meters.runtimes[node_idx]
                    .as_mut()
                    .unwrap();
                runtime.detector_conn = detector;
                runtime.rate_veh_min = next_rate;
                if let Some(occ) = occ_opt {
                    runtime.last_occupancy = occ;
                }
            }
        }
    }

    /// Enables or disables every ramp meter in the network.
    pub fn set_ramp_meters_enabled(&mut self, enabled: bool) {
        if self.traffic.ramp_meters.runtimes.len() != self.road.nodes.len() {
            self.traffic
                .ramp_meters
                .runtimes
                .resize(self.road.nodes.len(), None);
        }

        for (node_idx, node) in self.road.nodes.iter_mut().enumerate() {
            let NodeRole::RampMeter(cfg) = &mut node.role else {
                continue;
            };

            cfg.enabled = enabled;

            if enabled && cfg.min_rate_veh_min == 0.0 && cfg.max_rate_veh_min == 0.0 {
                // Saved networks and disabled defaults can carry all-zero meter
                // rates. Restoring defaults on enable prevents the UI toggle
                // from creating a meter that never releases a vehicle.
                *cfg = RampMeterConfig {
                    enabled: true,
                    ..RampMeterConfig::default()
                };
            }

            if !enabled {
                self.traffic.ramp_meters.runtimes[node_idx] = None;
            }
        }
    }

    /// Checks if a vehicle may pass through a ramp meter at `node_idx`.
    ///
    /// Returns whether a vehicle may pass through the meter and whether a meter token was used.
    pub(crate) fn try_release_ramp_meter(
        &mut self,
        node_idx: NodeIndex,
        dir: Direction,
    ) -> RampMeterReleaseDecision {
        let Some(node) = self.road.nodes.get(node_idx) else {
            return RampMeterReleaseDecision::allowed_without_release();
        };
        let NodeRole::RampMeter(cfg) = &node.role else {
            return RampMeterReleaseDecision::allowed_without_release();
        };
        if !cfg.enabled {
            return RampMeterReleaseDecision::allowed_without_release();
        }
        if let Some(filter) = cfg.direction
            && filter != dir
        {
            return RampMeterReleaseDecision::allowed_without_release();
        }

        if self.traffic.ramp_meters.runtimes.len() != self.road.nodes.len() {
            self.traffic
                .ramp_meters
                .runtimes
                .resize(self.road.nodes.len(), None);
        }

        let runtime = self.traffic.ramp_meters.runtimes[node_idx]
            .get_or_insert_with(|| RampMeterRuntime::new(cfg));
        if runtime.release_timer_s > 0.0 {
            return RampMeterReleaseDecision::held();
        }

        let (min_rate, max_rate) = ordered_rates(cfg.min_rate_veh_min, cfg.max_rate_veh_min);
        if max_rate > 0.0 {
            runtime.rate_veh_min = runtime.rate_veh_min.clamp(min_rate, max_rate);
        } else {
            runtime.rate_veh_min = runtime.rate_veh_min.max(0.0);
        }

        // A zero configured rate means "effectively closed". Use a very long
        // interval instead of dividing by zero so the runtime state stays finite.
        let rate = runtime.rate_veh_min.max(0.001);
        runtime.release_timer_s = 60.0 / rate;
        RampMeterReleaseDecision::released()
    }

    pub(super) fn infer_ramp_meter_detector(
        &self,
        node_idx: NodeIndex,
        cfg: &RampMeterConfig,
    ) -> Option<ConnDir> {
        let outgoing = self.outgoing_connections(node_idx);
        if outgoing.is_empty() {
            return None;
        }

        let start = if let Some(filter) = cfg.direction {
            outgoing
                .iter()
                .find(|&&(_c, d, _p)| d == filter)
                .map(|&(c, d, _)| (c, d))
        } else {
            outgoing.first().map(|&(c, d, _)| (c, d))
        }?;

        const MAX_HOPS: usize = 48;
        let mut current = start;
        let mut visited: Vec<usize> = Vec::new();

        // Imported and hand-built networks do not store detector locations. Walk
        // downstream until a higher-priority merge is found, then measure the
        // first segment after that bottleneck. The hop and cycle guards keep
        // malformed topology from turning detector inference into an endless walk.
        for _ in 0..MAX_HOPS {
            let slot = self.conn_dir_index(current.0, current.1);
            if visited.contains(&slot) {
                break;
            }
            visited.push(slot);

            let current_priority = self.road.connections[current.0].priority;
            let merges = self.merging_peers(current.0, current.1);
            if merges.iter().any(|&(peer_conn, _)| {
                self.road
                    .connections
                    .get(peer_conn)
                    .is_some_and(|c| c.priority > current_priority)
            }) {
                let merge_node = self.road.connections[current.0].exit_node(current.1);
                return self.next_connection(merge_node);
            }

            current = self.next_connection_after(current.0, current.1)?;
        }

        None
    }

    fn estimate_conn_dir_occupancy(
        &self,
        conn: ConnectionIndex,
        dir: Direction,
        length_m: f32,
    ) -> f32 {
        let lanes = self.road.connections[conn].lanes(dir) as f32;
        if lanes <= 0.0 {
            return 0.0;
        }
        let length_m = length_m
            .max(0.01)
            .min(self.road.connections[conn].length.max(0.01));

        let slice = self.sorted_vehicles_in_conn_dir(conn, dir);
        if slice.is_empty() {
            return 0.0;
        }

        let vehicles = &self.traffic.vehicles;
        let mut total_len = 0.0_f32;
        let mut idx = 0;
        while idx < slice.len() {
            let lane = vehicles[slice[idx]].lane;
            while idx < slice.len() && vehicles[slice[idx]].lane == lane {
                let vehicle = &vehicles[slice[idx]];
                if vehicle.displacement <= length_m {
                    total_len += vehicle.length;
                    idx += 1;
                } else {
                    while idx < slice.len() && vehicles[slice[idx]].lane == lane {
                        idx += 1;
                    }
                    break;
                }
            }
        }

        (total_len / (length_m * lanes)).clamp(0.0, 1.0)
    }
}
