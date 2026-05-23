use super::Network;
use crate::simulation::domain::{NodeIndex, NodeRole};

impl Network {
    /// Returns an automatically derived spawn demand for a spawner at `node` (vehicles/min).
    ///
    /// This is primarily intended for Overpass-imported networks where many boundary nodes
    /// may become spawners. The rate scales with the number of outgoing lanes and the
    /// outgoing speed limits.
    pub(crate) fn auto_spawner_rate_veh_min(&self, node: NodeIndex) -> f32 {
        const REF_SPEED_MS: f32 = 31.2928; // ~70 mph
        const BASE_VEH_MIN_PER_LANE: f32 = 30.0; // 1800 vph / lane at reference speed.
        const MIN_SPEED_SCALE: f32 = 0.25;
        const MAX_SPEED_SCALE: f32 = 1.25;

        let mut lanes_total = 0.0_f32;
        let mut speed_weighted_sum = 0.0_f32;

        for &(conn_idx, dir, _) in self.outgoing_connections(node) {
            let conn = &self.road.connections[conn_idx];
            let lanes = conn.lanes(dir) as f32;
            if lanes <= 0.0 {
                continue;
            }
            lanes_total += lanes;
            speed_weighted_sum += lanes * conn.speed_limit.max(0.0);
        }

        if lanes_total <= 0.0 {
            return 0.0;
        }

        let avg_speed_ms = speed_weighted_sum / lanes_total;
        let speed_scale = (avg_speed_ms / REF_SPEED_MS).clamp(MIN_SPEED_SCALE, MAX_SPEED_SCALE);

        (lanes_total * BASE_VEH_MIN_PER_LANE * speed_scale).max(0.0)
    }

    /// Invalidates the cached list of spawner-capable nodes.
    ///
    /// Call this after mutating `NodeRole` values at runtime (e.g. in the GUI).
    pub fn invalidate_spawner_node_cache(&mut self) {
        self.traffic.workspace.spawner_node_indices.clear();
        self.traffic.workspace.spawner_node_cache_built = false;
    }

    /// Enables or disables dynamic spawn-rate mode for every spawner in the network.
    pub fn set_spawners_dynamic(&mut self, dynamic: bool) {
        for node in &mut self.road.nodes {
            match &mut node.role {
                NodeRole::Spawner(cfg) | NodeRole::SpawnDespawner(cfg) => {
                    cfg.dynamic = dynamic;
                }
                _ => {}
            }
        }
    }

    /// Scales every configured spawner demand by `factor`.
    pub fn scale_spawner_rates(&mut self, factor: f32) {
        let factor = factor.max(0.0);
        for node in &mut self.road.nodes {
            match &mut node.role {
                NodeRole::Spawner(cfg) | NodeRole::SpawnDespawner(cfg) => {
                    cfg.spawn_rate *= factor;
                }
                _ => {}
            }
        }
    }
}
