use crate::simulation::domain::{Direction, NodeIndex, RouteRef, RouteStep};
use crate::simulation::network::Network;
use rand::SeedableRng;
use rand::prelude::RngExt;
use rand::rngs::StdRng;
use std::collections::VecDeque;
use std::sync::Arc;

const UNVISITED: u32 = u32::MAX;
const ROOT: u32 = u32::MAX - 1;

/// Cached BFS tree for sampling routes from one start node.
#[derive(Debug, Clone)]
pub(crate) struct RouteChoices {
    /// Compact edge tree.
    edges: Vec<(u32, u32, u8)>,
    /// Parent-edge lookup indexed by node.
    parent_edge: Vec<u32>,
    /// Reachable exit nodes.
    reachable_exits: Vec<NodeIndex>,
    /// Materialized routes aligned with `reachable_exits`.
    routes: Vec<RouteRef>,
}

/// Runs BFS from one node to all reachable exits.
///
/// Time: O(N + E). Space: O(N + E).
fn bfs_from(
    network: &Network,
    start: NodeIndex,
    queue: &mut VecDeque<NodeIndex>,
    parent_edge: &mut [u32],
) -> RouteChoices {
    parent_edge.iter_mut().for_each(|x| *x = UNVISITED);
    queue.clear();

    let mut edges: Vec<(u32, u32, u8)> = Vec::new();
    let mut reachable_exits: Vec<NodeIndex> = Vec::new();

    parent_edge[start] = ROOT;
    queue.push_back(start);

    while let Some(current) = queue.pop_front() {
        if current != start && network.is_exit_node(current) {
            reachable_exits.push(current);
        }
        for &(conn_idx, dir, _) in network.outgoing_connections(current) {
            let next = network.road.connections[conn_idx].exit_node(dir);
            if parent_edge[next] == UNVISITED {
                let ei = edges.len() as u32;
                edges.push((current as u32, conn_idx as u32, dir as u8));
                parent_edge[next] = ei;
                queue.push_back(next);
            }
        }
    }

    RouteChoices {
        edges,
        parent_edge: parent_edge.to_vec(),
        reachable_exits,
        routes: Vec::new(),
    }
}

/// Rebuilds one route from the BFS tree.
fn extract_route(
    parent_edge: &[u32],
    edges: &[(u32, u32, u8)],
    exit: NodeIndex,
    buf: &mut Vec<RouteStep>,
) {
    buf.clear();
    let mut node = exit;
    loop {
        let ei = parent_edge[node];
        if ei == ROOT || ei == u32::MAX {
            break;
        }
        let (prev, conn, dir_byte) = edges[ei as usize];
        let dir = if dir_byte == 0 {
            Direction::Forward
        } else {
            Direction::Backward
        };
        buf.push(RouteStep::new(conn as usize, dir));
        node = prev as usize;
    }
    buf.reverse();
}

/// Builds reusable exit choices from one start node.
///
/// Time: O(N + E). Space: O(N + E).
pub(crate) fn build_route_choices(network: &Network, node_idx: NodeIndex) -> Option<RouteChoices> {
    if !network.has_exits() {
        return None;
    }
    let mut queue = VecDeque::with_capacity(network.road.nodes.len());
    let mut parent_buf = vec![UNVISITED; network.road.nodes.len()];

    let mut choices = bfs_from(network, node_idx, &mut queue, &mut parent_buf);
    let mut route_buf = Vec::new();
    choices.routes.reserve(choices.reachable_exits.len());
    for &exit in &choices.reachable_exits {
        extract_route(&choices.parent_edge, &choices.edges, exit, &mut route_buf);
        choices.routes.push(Arc::new(route_buf.clone()));
    }
    (!choices.reachable_exits.is_empty()).then_some(choices)
}

/// Samples one concrete route from cached exit choices.
pub(crate) fn sample_route_choice(choices: &RouteChoices, seed: u64) -> Option<RouteRef> {
    if choices.routes.is_empty() {
        return None;
    }

    let mut rng = StdRng::seed_from_u64(seed);
    let route = choices.routes[rng.random_range(0..choices.routes.len())].clone();
    if route.is_empty() { None } else { Some(route) }
}
