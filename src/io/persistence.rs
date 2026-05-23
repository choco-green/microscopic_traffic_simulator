use crate::simulation::Network;
use crate::simulation::{
    Connection, ConnectionEndpoints, ConnectionIndex, ConnectionProperties, ConnectionSpec,
    Direction, LaneIndex, Node, NodeIndex, Point2, Priority, RouteStep, Vehicle,
};
use crate::simulation::{IDMParams, LaneChangeDriverParams};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::fs;
use std::path::Path;
use std::sync::Arc;

#[derive(Serialize, Deserialize)]
pub struct SavedNetwork {
    pub nodes: Vec<SavedNode>,
    pub connections: Vec<SavedConnection>,
    pub vehicles: Vec<SavedVehicle>,
}

#[derive(Serialize, Deserialize)]
pub struct SavedNode {
    pub id: String,
    pub x: f32,
    pub y: f32,
}

#[derive(Serialize, Deserialize)]
pub struct SavedConnection {
    pub id: String,
    pub from_node_id: String,
    pub to_node_id: String,
    pub speed_limit: f32,
    pub priority: Priority,
    pub lanes_fwd: LaneIndex,
    #[serde(default)]
    pub lanes_back: LaneIndex,
    #[serde(default)]
    pub is_ramp: bool,
}

#[derive(Serialize, Deserialize)]
pub struct SavedRouteEntry {
    pub connection_id: String,
    pub direction: Direction,
}

#[derive(Serialize, Deserialize)]
pub struct SavedVehicle {
    pub id: String,
    pub connection_id: String,
    pub direction: Direction,
    pub lane: LaneIndex,
    pub displacement: f32,
    pub velocity: f32,
    pub acceleration: f32,
    pub length: f32,
    pub max_speed_limit: f32,
    pub idm: IDMParams,
    #[serde(alias = "mobil")]
    pub lane_change_params: LaneChangeDriverParams,
    pub route: Vec<SavedRouteEntry>,
    pub route_index: usize,
}

impl From<&Network> for SavedNetwork {
    fn from(net: &Network) -> Self {
        let conn_id = |i: ConnectionIndex| net.road.connections[i].id.clone();
        Self {
            nodes: net
                .nodes()
                .iter()
                .map(|n| SavedNode {
                    id: n.id.clone(),
                    x: n.position.x,
                    y: n.position.y,
                })
                .collect(),
            connections: net
                .connections()
                .iter()
                .map(|c| SavedConnection {
                    id: c.id.clone(),
                    from_node_id: net.road.nodes[c.from_node].id.clone(),
                    to_node_id: net.road.nodes[c.to_node].id.clone(),
                    speed_limit: c.speed_limit,
                    priority: c.priority,
                    lanes_fwd: c.lanes_fwd,
                    lanes_back: c.lanes_back,
                    is_ramp: c.is_ramp,
                })
                .collect(),
            vehicles: net
                .vehicles()
                .iter()
                .map(|v| SavedVehicle {
                    id: v.id.clone(),
                    connection_id: conn_id(v.connection),
                    direction: v.direction,
                    lane: v.lane,
                    displacement: v.displacement,
                    velocity: v.velocity,
                    acceleration: v.acceleration,
                    length: v.length,
                    max_speed_limit: v.max_speed_limit,
                    idm: v.idm,
                    lane_change_params: v.lane_change_params,
                    route: v
                        .route
                        .iter()
                        .map(|step| SavedRouteEntry {
                            connection_id: conn_id(step.connection),
                            direction: step.direction,
                        })
                        .collect(),
                    route_index: v.route_index,
                })
                .collect(),
        }
    }
}

impl TryFrom<SavedNetwork> for Network {
    type Error = String;

    fn try_from(saved: SavedNetwork) -> Result<Self, String> {
        let nodes: Vec<Node> = saved
            .nodes
            .iter()
            .map(|n| Node {
                id: n.id.clone(),
                position: Point2::new(n.x, n.y),
                role: Default::default(),
            })
            .collect();

        // Resolve by stable ids rather than serialized vector positions so
        // saved files are robust to hand-edited ordering.
        let node_map: HashMap<&str, NodeIndex> = nodes
            .iter()
            .enumerate()
            .map(|(i, n)| (n.id.as_str(), i))
            .collect();

        let resolve_node = |id: &str| -> Result<NodeIndex, String> {
            node_map
                .get(id)
                .copied()
                .ok_or_else(|| format!("Unknown node: {id}"))
        };

        let connections: Vec<Connection> = saved
            .connections
            .iter()
            .map(|c| {
                let from = resolve_node(&c.from_node_id)?;
                let to = resolve_node(&c.to_node_id)?;
                let mut connection = Connection::new(ConnectionSpec::new(
                    c.id.clone(),
                    ConnectionEndpoints::new(from, to, nodes[from].position, nodes[to].position),
                    ConnectionProperties::new(c.speed_limit, c.priority, c.lanes_fwd, c.lanes_back),
                ));
                connection.is_ramp = c.is_ramp || c.id.starts_with("ramp_");
                Ok(connection)
            })
            .collect::<Result<_, String>>()?;

        let conn_map: HashMap<&str, ConnectionIndex> = connections
            .iter()
            .enumerate()
            .map(|(i, c)| (c.id.as_str(), i))
            .collect();

        // Routes also use connection ids for the same reason as node endpoints.
        let resolve_conn = |id: &str| -> Result<ConnectionIndex, String> {
            conn_map
                .get(id)
                .copied()
                .ok_or_else(|| format!("Unknown connection: {id}"))
        };

        let vehicles: Vec<Vehicle> = saved
            .vehicles
            .iter()
            .map(|v| {
                let connection = resolve_conn(&v.connection_id)?;
                let route = Arc::new(
                    v.route
                        .iter()
                        .map(|re| {
                            Ok(RouteStep::new(
                                resolve_conn(&re.connection_id)?,
                                re.direction,
                            ))
                        })
                        .collect::<Result<Vec<_>, String>>()?,
                );
                Ok(Vehicle {
                    id: v.id.clone(),
                    connection,
                    direction: v.direction,
                    lane: v.lane,
                    displacement: v.displacement,
                    velocity: v.velocity,
                    acceleration: v.acceleration,
                    length: v.length,
                    max_speed_limit: v.max_speed_limit,
                    idm: v.idm,
                    lane_change_params: v.lane_change_params,
                    route,
                    route_index: v.route_index,
                    ..Default::default()
                })
            })
            .collect::<Result<_, String>>()?;

        Ok(Network::new(nodes, connections, vehicles))
    }
}

/// Saves a network snapshot to JSON.
pub fn save_network_to_file(network: &Network, path: &Path) -> Result<(), String> {
    let saved: SavedNetwork = network.into();
    let json = serde_json::to_string_pretty(&saved).map_err(|e| e.to_string())?;
    fs::write(path, json).map_err(|e| e.to_string())
}

/// Loads a network snapshot from JSON.
pub fn load_network_from_file(path: &Path) -> Result<Network, String> {
    let json = fs::read_to_string(path).map_err(|e| e.to_string())?;
    let saved: SavedNetwork = serde_json::from_str(&json).map_err(|e| e.to_string())?;
    let network: Network = saved.try_into()?;
    network.validate()?;
    Ok(network)
}

#[cfg(test)]
mod tests {
    use super::{load_network_from_file, save_network_to_file};
    use crate::simulation::{
        Connection, ConnectionEndpoints, ConnectionProperties, ConnectionSpec, Direction, Node,
        Vehicle, VehicleSpec,
    };
    use crate::simulation::{IDMParams, LaneChangeDriverParams};
    use std::fs;
    use std::time::{SystemTime, UNIX_EPOCH};

    #[test]
    fn save_load_roundtrip_preserves_basic_network_shape() {
        let nodes = vec![Node::new("a", 0.0, 0.0), Node::new("b", 100.0, 0.0)];
        let network = crate::simulation::Network::new(
            nodes.clone(),
            vec![Connection::new(ConnectionSpec::new(
                "ab",
                ConnectionEndpoints::new(0, 1, nodes[0].position, nodes[1].position),
                ConnectionProperties::new(30.0, 10, 1, 0),
            ))],
            vec![Vehicle::new(VehicleSpec {
                id: String::from("ego"),
                connection: 0,
                direction: Direction::Forward,
                lane: 0,
                displacement: 10.0,
                velocity: 15.0,
                max_speed_limit: 30.0,
                length: 4.5,
                idm: IDMParams::default(),
                lane_change_params: LaneChangeDriverParams::default(),
            })],
        );
        let unique = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let path = std::env::temp_dir().join(format!("co3201_roundtrip_{unique}.json"));

        save_network_to_file(&network, &path).unwrap();
        let loaded = load_network_from_file(&path).unwrap();

        assert_eq!(loaded.nodes().len(), 2);
        assert_eq!(loaded.connections().len(), 1);
        assert_eq!(loaded.vehicles().len(), 1);

        let _ = fs::remove_file(path);
    }
}
