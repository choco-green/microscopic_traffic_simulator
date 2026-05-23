use microscopic_traffic_simulator::{Direction, Network};

type HostConnection = (usize, Direction);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct NetworkShape {
    node_count: usize,
    connection_count: usize,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct HostCandidate {
    priority: u8,
    lanes: u8,
    connection_index: usize,
    direction: Direction,
}

impl HostCandidate {
    #[inline]
    fn is_better_than(self, current: Self) -> bool {
        self.priority > current.priority
            || (self.priority == current.priority && self.lanes > current.lanes)
    }

    #[inline]
    fn host(self) -> HostConnection {
        (self.connection_index, self.direction)
    }
}

#[derive(Debug, Clone, Default)]
pub struct RenderNetworkCache {
    shape: Option<NetworkShape>,
    best_entry_hosts: Vec<Option<HostConnection>>,
    best_exit_hosts: Vec<Option<HostConnection>>,
}

impl RenderNetworkCache {
    pub fn invalidate(&mut self) {
        self.shape = None;
        self.best_entry_hosts.clear();
        self.best_exit_hosts.clear();
    }

    pub fn ensure_for(&mut self, network: &Network) {
        let shape = NetworkShape {
            node_count: network.nodes().len(),
            connection_count: network.connections().len(),
        };

        if self.shape == Some(shape) {
            return;
        }

        self.rebuild(network, shape);
    }

    pub fn best_host_mainline_connection(
        &self,
        node: usize,
        prefer_outgoing: bool,
    ) -> Option<HostConnection> {
        let primary = if prefer_outgoing {
            &self.best_entry_hosts
        } else {
            &self.best_exit_hosts
        };
        let fallback = if prefer_outgoing {
            &self.best_exit_hosts
        } else {
            &self.best_entry_hosts
        };

        primary
            .get(node)
            .copied()
            .flatten()
            .or_else(|| fallback.get(node).copied().flatten())
    }

    fn rebuild(&mut self, network: &Network, shape: NetworkShape) {
        let mut best_entry = vec![None; shape.node_count];
        let mut best_exit = vec![None; shape.node_count];

        for (connection_index, connection) in network.connections().iter().enumerate() {
            if connection.is_ramp {
                continue;
            }

            for direction in [Direction::Forward, Direction::Backward] {
                let lanes = connection.lanes(direction);
                if lanes == 0 {
                    continue;
                }

                let candidate = HostCandidate {
                    priority: connection.priority,
                    lanes,
                    connection_index,
                    direction,
                };

                update_best(&mut best_entry[connection.entry_node(direction)], candidate);
                update_best(&mut best_exit[connection.exit_node(direction)], candidate);
            }
        }

        self.shape = Some(shape);
        self.best_entry_hosts = best_entry
            .into_iter()
            .map(|item| item.map(HostCandidate::host))
            .collect();
        self.best_exit_hosts = best_exit
            .into_iter()
            .map(|item| item.map(HostCandidate::host))
            .collect();
    }
}

#[inline]
fn update_best(slot: &mut Option<HostCandidate>, candidate: HostCandidate) {
    match slot {
        Some(current) if !candidate.is_better_than(*current) => {}
        _ => *slot = Some(candidate),
    }
}

#[cfg(test)]
mod tests {
    use super::RenderNetworkCache;
    use microscopic_traffic_simulator::{Connection, Direction, Network, Node};

    #[test]
    fn prefers_highest_priority_then_lane_count_for_hosts() {
        let nodes = vec![
            Node::new("n0", 0.0, 0.0),
            Node::new("n1", 100.0, 0.0),
            Node::new("n2", 100.0, 40.0),
            Node::new("n3", 200.0, 0.0),
        ];

        let mut preferred = Connection::main(1, 3, nodes[1].position, nodes[3].position, 3);
        preferred.priority = 120;

        let mut secondary = Connection::main(2, 1, nodes[2].position, nodes[1].position, 4);
        secondary.priority = 100;

        let network = Network::new(nodes, vec![secondary, preferred], Vec::new());
        let mut cache = RenderNetworkCache::default();
        cache.ensure_for(&network);

        assert_eq!(
            cache.best_host_mainline_connection(1, true),
            Some((1, Direction::Forward))
        );
    }

    #[test]
    fn falls_back_to_any_available_mainline_side() {
        let nodes = vec![Node::new("n0", 0.0, 0.0), Node::new("n1", 100.0, 0.0)];
        let network = Network::new(
            nodes.clone(),
            vec![Connection::main(
                0,
                1,
                nodes[0].position,
                nodes[1].position,
                2,
            )],
            Vec::new(),
        );
        let mut cache = RenderNetworkCache::default();
        cache.ensure_for(&network);

        assert_eq!(
            cache.best_host_mainline_connection(1, true),
            Some((0, Direction::Forward))
        );
        assert_eq!(
            cache.best_host_mainline_connection(0, false),
            Some((0, Direction::Forward))
        );
    }
}
