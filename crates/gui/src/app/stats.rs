use microscopic_traffic_simulator::Network;

#[derive(Default, Clone)]
pub(super) struct StatsDisplay {
    pub vehicles: usize,
    pub connections: usize,
    pub nodes: usize,
    pub total_co2_kg: f32,
}

impl StatsDisplay {
    pub(super) fn from_network(network: &Network) -> Self {
        Self {
            vehicles: network.vehicles().len(),
            connections: network.connections().len(),
            nodes: network.nodes().len(),
            total_co2_kg: network
                .vehicles()
                .iter()
                .map(|vehicle| vehicle.emissions_g)
                .sum::<f32>()
                / 1000.0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::StatsDisplay;
    use microscopic_traffic_simulator::{
        Connection, Direction, IDMParams, LaneChangeDriverParams, Network, Node, Vehicle,
        VehicleSpec,
    };

    #[test]
    fn stats_display_summarizes_network_shape_and_emissions() {
        let nodes = vec![Node::new("a", 0.0, 0.0), Node::new("b", 100.0, 0.0)];
        let mut vehicle = Vehicle::new(VehicleSpec {
            id: String::from("v"),
            connection: 0,
            direction: Direction::Forward,
            lane: 0,
            displacement: 10.0,
            velocity: 5.0,
            max_speed_limit: 30.0,
            length: 4.5,
            idm: IDMParams::default(),
            lane_change_params: LaneChangeDriverParams::default(),
        });
        vehicle.emissions_g = 1234.0;
        let network = Network::new(
            nodes.clone(),
            vec![Connection::main(
                0,
                1,
                nodes[0].position,
                nodes[1].position,
                1,
            )],
            vec![vehicle],
        );

        let stats = StatsDisplay::from_network(&network);

        assert_eq!(stats.vehicles, 1);
        assert_eq!(stats.connections, 1);
        assert_eq!(stats.nodes, 2);
        assert!((stats.total_co2_kg - 1.234).abs() < 1e-6);
    }
}
