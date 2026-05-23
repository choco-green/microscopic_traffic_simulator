use super::{ConnDir, Network, OutgoingEdge};
use crate::simulation::domain::{Direction, NodeRole};

impl Network {
    pub(super) fn build_topology_cache(&mut self) {
        let node_count = self.road.nodes.len();
        let connection_count = self.road.connections.len();
        let by_exit = self.build_exit_groups(node_count);

        self.road.cache.merging_peers = vec![Vec::new(); connection_count * 2];
        self.road.cache.upstream_connections = vec![Vec::new(); connection_count * 2];

        for (connection_index, connection) in self.road.connections.iter().enumerate() {
            for direction in [Direction::Forward, Direction::Backward] {
                if connection.lanes(direction) == 0 {
                    continue;
                }

                let slot = self.conn_dir_index(connection_index, direction);
                let exit_node = connection.exit_node(direction);
                let entry_node = connection.entry_node(direction);

                self.road.cache.merging_peers[slot] = by_exit[exit_node]
                    .iter()
                    .filter(|&&(other_connection, other_direction)| {
                        other_connection != connection_index || other_direction != direction
                    })
                    .copied()
                    .collect();
                self.road.cache.upstream_connections[slot] = by_exit[entry_node].clone();
            }
        }

        let (outgoing, exit_set, has_exits) = self.build_outgoing_cache(node_count);
        self.road.cache.next_conn_by_node = outgoing
            .iter()
            .map(|edges| {
                edges
                    .first()
                    .map(|&(connection, direction, _)| (connection, direction))
            })
            .collect();
        self.road.cache.outgoing = outgoing;
        self.road.cache.exit_set = exit_set;
        self.road.cache.has_exits = has_exits;
        self.road.cache.max_lanes = self.compute_max_lanes();
    }

    pub(super) fn assign_endpoint_roles(&mut self) {
        let node_count = self.road.nodes.len();
        let mut degree = vec![0usize; node_count];
        let mut has_outgoing = vec![false; node_count];
        let mut has_incoming = vec![false; node_count];

        for connection in &self.road.connections {
            degree[connection.from_node] += 1;
            degree[connection.to_node] += 1;

            if connection.lanes_fwd > 0 {
                has_outgoing[connection.from_node] = true;
                has_incoming[connection.to_node] = true;
            }
            if connection.lanes_back > 0 {
                has_outgoing[connection.to_node] = true;
                has_incoming[connection.from_node] = true;
            }
        }

        for (node_index, node) in self.road.nodes.iter_mut().enumerate() {
            if !matches!(node.role, NodeRole::Default) || degree[node_index] != 1 {
                continue;
            }

            node.role = match (has_outgoing[node_index], has_incoming[node_index]) {
                (true, false) => NodeRole::Spawner(Default::default()),
                (false, true) => NodeRole::Despawner,
                (true, true) => NodeRole::SpawnDespawner(Default::default()),
                (false, false) => NodeRole::Default,
            };
        }
    }

    fn build_exit_groups(&self, node_count: usize) -> Vec<Vec<ConnDir>> {
        let mut by_exit: Vec<Vec<ConnDir>> = vec![Vec::new(); node_count];
        for (connection_index, connection) in self.road.connections.iter().enumerate() {
            for direction in [Direction::Forward, Direction::Backward] {
                if connection.lanes(direction) == 0 {
                    continue;
                }
                by_exit[connection.exit_node(direction)].push((connection_index, direction));
            }
        }
        by_exit
    }

    fn build_outgoing_cache(&self, node_count: usize) -> (Vec<Vec<OutgoingEdge>>, Vec<bool>, bool) {
        let mut outgoing = vec![Vec::new(); node_count];
        let mut degree = vec![0usize; node_count];

        for (connection_index, connection) in self.road.connections.iter().enumerate() {
            degree[connection.from_node] += 1;
            degree[connection.to_node] += 1;

            if connection.lanes_fwd > 0 {
                outgoing[connection.from_node].push((
                    connection_index,
                    Direction::Forward,
                    connection.priority,
                ));
            }
            if connection.lanes_back > 0 {
                outgoing[connection.to_node].push((
                    connection_index,
                    Direction::Backward,
                    connection.priority,
                ));
            }
        }

        for edges in &mut outgoing {
            edges.sort_unstable_by(|left, right| right.2.cmp(&left.2));
        }

        let mut exit_set = vec![false; node_count];
        let mut has_exits = false;
        for node in 0..node_count {
            if outgoing[node].is_empty() || degree[node] == 1 {
                exit_set[node] = true;
                has_exits = true;
            }
        }

        (outgoing, exit_set, has_exits)
    }

    fn compute_max_lanes(&self) -> usize {
        self.road
            .connections
            .iter()
            .map(|connection| connection.lanes_fwd.max(connection.lanes_back) as usize)
            .max()
            .unwrap_or(0)
            .max(1)
    }
}
