use crate::render_config::RenderConfig;
use crate::rendering::{vehicle_world_position, RenderNetworkCache};
use eframe::egui;
use microscopic_traffic_simulator::Network;

/// Returns the nearest node inside the hit radius.
pub fn find_node(
    network: &Network,
    render_config: &RenderConfig,
    world_pos: egui::Pos2,
) -> Option<usize> {
    let mut best_idx = None;
    let mut best_dist_sq = f32::MAX;
    let hit_radius = render_config.node_radius;

    for (idx, node) in network.nodes().iter().enumerate() {
        let dx = world_pos.x - node.position.x;
        let dy = world_pos.y - node.position.y;
        let dist_sq = dx * dx + dy * dy;
        if dist_sq < hit_radius * hit_radius && dist_sq < best_dist_sq {
            best_dist_sq = dist_sq;
            best_idx = Some(idx);
        }
    }

    best_idx
}

/// Returns the nearest vehicle inside the hit radius.
pub fn find_vehicle(
    cache: &RenderNetworkCache,
    network: &Network,
    render_config: &RenderConfig,
    world_pos: egui::Pos2,
) -> Option<usize> {
    let mut best_idx = None;
    let mut best_dist_sq = f32::MAX;

    for (idx, v) in network.vehicles().iter().enumerate() {
        let (center, _) = vehicle_world_position(cache, network, v, render_config.lane_width);

        let dx = world_pos.x - center.x;
        let dy = world_pos.y - center.y;
        let dist_sq = dx * dx + dy * dy;

        let hit_radius = (v.length / 2.0).max(render_config.lane_width);
        if dist_sq < hit_radius * hit_radius && dist_sq < best_dist_sq {
            best_dist_sq = dist_sq;
            best_idx = Some(idx);
        }
    }

    best_idx
}

#[cfg(test)]
mod tests {
    use super::{find_node, find_vehicle};
    use crate::render_config::RenderConfig;
    use crate::rendering::RenderNetworkCache;
    use microscopic_traffic_simulator::{
        Connection, Direction, IDMParams, LaneChangeDriverParams, Network, Node, Vehicle,
        VehicleSpec,
    };

    fn network() -> Network {
        let nodes = vec![Node::new("a", 0.0, 0.0), Node::new("b", 100.0, 0.0)];
        let vehicle = Vehicle::new(VehicleSpec {
            id: String::from("v"),
            connection: 0,
            direction: Direction::Forward,
            lane: 0,
            displacement: 50.0,
            velocity: 10.0,
            max_speed_limit: 30.0,
            length: 4.5,
            idm: IDMParams::default(),
            lane_change_params: LaneChangeDriverParams::default(),
        });
        Network::new(
            nodes.clone(),
            vec![Connection::main(
                0,
                1,
                nodes[0].position,
                nodes[1].position,
                1,
            )],
            vec![vehicle],
        )
    }

    #[test]
    fn finds_nearest_node_and_vehicle_inside_hit_radius() {
        let network = network();
        let render = RenderConfig::default();
        let mut cache = RenderNetworkCache::default();
        cache.ensure_for(&network);

        assert_eq!(
            find_node(&network, &render, eframe::egui::pos2(1.0, 1.0)),
            Some(0)
        );
        assert_eq!(
            find_node(&network, &render, eframe::egui::pos2(500.0, 500.0)),
            None
        );
        assert_eq!(
            find_vehicle(
                &cache,
                &network,
                &render,
                eframe::egui::pos2(50.0, -render.lane_width * 0.5)
            ),
            Some(0)
        );
        assert_eq!(
            find_vehicle(&cache, &network, &render, eframe::egui::pos2(500.0, 500.0)),
            None
        );
    }
}
