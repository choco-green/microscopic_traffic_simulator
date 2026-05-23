use crate::network_source::ImportConfig;
use crate::simulation::Network;
use crate::simulation::{
    Connection, ConnectionEndpoints, ConnectionProperties, ConnectionSpec, LaneIndex, Node,
    NodeRole, Point2,
};
use serde::Deserialize;
use std::collections::HashMap;
use std::fs;
use std::path::Path;

/// Loads an Overpass JSON export into a network.
pub fn import_overpass_json_to_network(
    path: &Path,
    config: &ImportConfig,
) -> Result<Network, String> {
    let json = fs::read_to_string(path).map_err(|e| e.to_string())?;
    let parsed: OverpassResponse = serde_json::from_str(&json).map_err(|e| e.to_string())?;

    let (osm_nodes, ways) = parse_osm_elements(parsed.elements);

    if ways.is_empty() {
        return Ok(Network::default());
    }

    let proj = LocalProj::from_nodes(&osm_nodes);
    let projected: HashMap<i64, Point2> = osm_nodes
        .iter()
        .map(|(&id, &(lat, lon))| (id, proj.project(config, lat, lon)))
        .collect();

    let (nodes, connections) = build_connections_from_ways(&ways, &projected);
    let mut network = Network::new(nodes, connections, Vec::new());

    let auto_rates: Vec<f32> = (0..network.road.nodes.len())
        .map(|node_idx| network.auto_spawner_rate_veh_min(node_idx))
        .collect();
    for (node_idx, node) in network.road.nodes.iter_mut().enumerate() {
        if let NodeRole::Spawner(cfg) | NodeRole::SpawnDespawner(cfg) = &mut node.role {
            cfg.dynamic = true;
            cfg.spawn_rate = cfg.spawn_rate.max(auto_rates[node_idx]);
        }
    }

    Ok(network)
}

#[derive(Debug, Deserialize)]
struct OverpassResponse {
    elements: Vec<Element>,
}

/// Stores one Overpass response element.
#[derive(Debug, Deserialize)]
#[serde(tag = "type")]
enum Element {
    #[serde(rename = "node")]
    Node { id: i64, lat: f64, lon: f64 },

    #[serde(rename = "way")]
    Way {
        id: i64,
        nodes: Vec<i64>,
        /// KV metadata: `highway`, `lanes`, `maxspeed`
        #[serde(default)]
        tags: HashMap<String, String>,
    },
}

/// Projects latitude and longitude into local metres.
#[derive(Debug, Clone, Copy)]
struct LocalProj {
    lat0: f64,
    lon0: f64,
}

impl LocalProj {
    /// Builds a projection centered on the input nodes.
    fn from_nodes(nodes: &HashMap<i64, (f64, f64)>) -> Self {
        let n = nodes.len().max(1) as f64;
        let (lat_sum, lon_sum) = nodes
            .values()
            .fold((0.0, 0.0), |(la, lo), &(lat, lon)| (la + lat, lo + lon));
        Self {
            lat0: lat_sum / n,
            lon0: lon_sum / n,
        }
    }

    /// Projects latitude and longitude into local metres.
    fn project(&self, config: &ImportConfig, lat: f64, lon: f64) -> Point2 {
        // Equirectangular projection is accurate enough for city-scale Overpass
        // extracts and avoids bringing in GIS dependencies just to render and
        // simulate local road geometry. Larger regional maps should use a proper
        // projected coordinate system before import.
        const M_PER_DEG: f64 = 111_320.0_f64;
        let cos_lat0 = self.lat0.to_radians().cos();
        Point2::new(
            ((lon - self.lon0) * M_PER_DEG * cos_lat0 * config.scale) as f32,
            -((lat - self.lat0) * M_PER_DEG * config.scale) as f32,
        )
    }
}

type WayRecord = (i64, Vec<i64>, HashMap<String, String>);

/// Splits Overpass elements into nodes and supported highway ways.
fn parse_osm_elements(elements: Vec<Element>) -> (HashMap<i64, (f64, f64)>, Vec<WayRecord>) {
    let mut osm_nodes: HashMap<i64, (f64, f64)> = HashMap::new();
    let mut ways: Vec<WayRecord> = Vec::new();

    for el in elements {
        match el {
            Element::Node { id, lat, lon } => {
                osm_nodes.insert(id, (lat, lon));
            }
            Element::Way { id, nodes, tags }
                if tags.get("highway").is_some_and(|h| is_allowed_highway(h)) =>
            {
                ways.push((id, nodes, tags));
            }
            _ => {}
        }
    }

    (osm_nodes, ways)
}

/// Builds network nodes and connections from projected OSM ways.
fn build_connections_from_ways(
    ways: &[WayRecord],
    projected: &HashMap<i64, Point2>,
) -> (Vec<Node>, Vec<Connection>) {
    let mut network_nodes: Vec<Node> = Vec::new();
    let mut connections: Vec<Connection> = Vec::new();
    let mut node_index_map: HashMap<i64, usize> = HashMap::new();

    for (way_id, node_ids, tags) in ways {
        let resolved: Vec<(i64, Point2)> = node_ids
            .iter()
            .filter_map(|&nid| projected.get(&nid).map(|&p| (nid, p)))
            .collect();

        if resolved.len() < 2 {
            continue;
        }

        let highway = tags.get("highway").map_or("unclassified", String::as_str);
        let is_ramp = highway.ends_with("_link");
        let oneway = parse_oneway(tags);
        let (lanes_fwd, lanes_back) = parse_lanes(tags, oneway);
        let speed_mps = parse_speed_mps(tags, highway);
        let priority = highway_props(highway).1;

        for pair in resolved.windows(2) {
            let (from_nid, from_pos) = pair[0];
            let (to_nid, to_pos) = pair[1];

            // Reuse nodes so intersections stay connected.
            let from_idx = *node_index_map.entry(from_nid).or_insert_with(|| {
                let idx = network_nodes.len();
                network_nodes.push(Node {
                    id: format!("n{from_nid}"),
                    position: from_pos,
                    role: Default::default(),
                });
                idx
            });
            let to_idx = *node_index_map.entry(to_nid).or_insert_with(|| {
                let idx = network_nodes.len();
                network_nodes.push(Node {
                    id: format!("n{to_nid}"),
                    position: to_pos,
                    role: Default::default(),
                });
                idx
            });

            let mut connection = Connection::new(ConnectionSpec::new(
                format!("way{way_id}_{from_nid}_{to_nid}"),
                ConnectionEndpoints::new(from_idx, to_idx, from_pos, to_pos),
                ConnectionProperties::new(
                    speed_mps,
                    priority,
                    lanes_fwd,
                    if oneway { 0 } else { lanes_back },
                ),
            ));
            connection.is_ramp = is_ramp;
            connections.push(connection);
        }
    }

    (network_nodes, connections)
}

/// Returns true for highway types the simulator keeps.
fn is_allowed_highway(highway: &str) -> bool {
    matches!(
        highway,
        "motorway"
            | "trunk"
            | "primary"
            | "secondary"
            | "tertiary"
            | "residential"
            | "service"
            | "unclassified"
            | "motorway_link"
            | "trunk_link"
            | "primary_link"
            | "secondary_link"
            | "tertiary_link"
    )
}

/// Parses forward and backward lane counts from OSM tags.
///
/// OSM lane tags are documented at https://wiki.openstreetmap.org/wiki/Key:lanes.
fn parse_lanes(tags: &HashMap<String, String>, oneway: bool) -> (LaneIndex, LaneIndex) {
    let total = tags.get("lanes").and_then(|s| s.parse::<u8>().ok());
    let fwd = tags.get("lanes:forward").and_then(|s| s.parse::<u8>().ok());
    let back = tags
        .get("lanes:backward")
        .and_then(|s| s.parse::<u8>().ok());

    match (fwd, back, total, oneway) {
        // Directional tags remove the ambiguity of whether `lanes` is total or
        // per-direction, so prefer them whenever both are available.
        (Some(f), Some(b), _, _) => (f.max(1), b),
        // A one-way road uses all declared lanes in the way direction.
        (_, _, _, true) => (fwd.or(total).unwrap_or(1).max(1), 0),
        // If only one directional count is present, treat `lanes` as the total
        // and infer the missing side. Saturation keeps bad OSM data non-negative.
        (Some(f), None, Some(t), false) => (f.max(1), t.saturating_sub(f)),
        (None, Some(b), Some(t), false) => (t.saturating_sub(b).max(1), b),
        // With only a total count on a two-way road, split the odd lane toward
        // the OSM way direction rather than inventing a fractional lane.
        (None, None, Some(t), false) if t > 0 => {
            let b = t / 2;
            (t - b, b.max(1))
        }
        _ => (1, 1),
    }
}

/// Parses the subset of OSM one-way tags currently supported by the importer.
///
/// OSM oneway tags are documented at https://wiki.openstreetmap.org/wiki/Key:oneway.
fn parse_oneway(tags: &HashMap<String, String>) -> bool {
    // TODO: Support `oneway=-1` by reversing generated connection direction
    // instead of treating that valid OSM form as a two-way road.
    matches!(
        tags.get("oneway").map(|s| s.as_str()),
        Some("yes" | "true" | "1")
    )
}

/// Returns the speed limit in m/s.
fn parse_speed_mps(tags: &HashMap<String, String>, highway: &str) -> f32 {
    tags.get("maxspeed")
        .and_then(|ms| parse_maxspeed_to_mps(ms))
        .unwrap_or_else(|| highway_props(highway).0 * 0.44704)
}

fn highway_props(h: &str) -> (f32, u8) {
    match h {
        "motorway" => (70.0, 100),
        "trunk" => (70.0, 90),
        "primary" => (60.0, 70),
        "secondary" => (60.0, 70),
        "tertiary" => (30.0, 60),
        "motorway_link" | "trunk_link" => (60.0, 90),
        "primary_link" => (40.0, 90),
        "secondary_link" => (60.0, 70),
        "tertiary_link" => (30.0, 60),
        _ => (30.0, 50),
    }
}

/// Parses a `maxspeed` tag into m/s.
///
/// OSM maxspeed tags are documented at https://wiki.openstreetmap.org/wiki/Key:maxspeed.
fn parse_maxspeed_to_mps(s: &str) -> Option<f32> {
    let t = s.trim().to_lowercase();
    if matches!(t.as_str(), "walk" | "signals" | "variable") {
        return None;
    }
    // The full OSM maxspeed vocabulary includes country-specific and conditional
    // values. This importer accepts the common numeric forms and falls back to
    // highway defaults for values that need legal context to interpret.
    let num: String = t
        .chars()
        .skip_while(|c| !c.is_ascii_digit())
        .take_while(|c| c.is_ascii_digit())
        .collect();
    let v: f32 = num.parse().ok()?;
    if t.contains("mph") {
        return Some(v * 0.44704);
    }
    Some(v / 3.6)
}

#[cfg(test)]
mod tests {
    use super::{
        Element, LocalProj, import_overpass_json_to_network, is_allowed_highway, parse_lanes,
        parse_maxspeed_to_mps, parse_oneway, parse_osm_elements, parse_speed_mps,
    };
    use crate::network_source::ImportConfig;
    use crate::simulation::NodeRole;
    use std::collections::HashMap;
    use std::fs;
    use std::time::{SystemTime, UNIX_EPOCH};

    fn tags(pairs: &[(&str, &str)]) -> HashMap<String, String> {
        pairs
            .iter()
            .map(|(key, value)| ((*key).to_string(), (*value).to_string()))
            .collect()
    }

    fn temp_json_path(name: &str) -> std::path::PathBuf {
        let unique = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        std::env::temp_dir().join(format!("co3201_import_{name}_{unique}.json"))
    }

    #[test]
    fn parses_osm_elements_filtering_unsupported_highways() {
        let elements = vec![
            Element::Node {
                id: 1,
                lat: 52.0,
                lon: -1.0,
            },
            Element::Way {
                id: 10,
                nodes: vec![1, 2],
                tags: tags(&[("highway", "primary")]),
            },
            Element::Way {
                id: 11,
                nodes: vec![2, 3],
                tags: tags(&[("highway", "footway")]),
            },
        ];

        let (nodes, ways) = parse_osm_elements(elements);

        assert_eq!(nodes.get(&1), Some(&(52.0, -1.0)));
        assert_eq!(ways.len(), 1);
        assert_eq!(ways[0].0, 10);
        assert!(is_allowed_highway("motorway_link"));
        assert!(!is_allowed_highway("cycleway"));
    }

    #[test]
    fn lane_oneway_and_speed_parsers_cover_osm_variants() {
        assert_eq!(parse_lanes(&tags(&[("lanes", "4")]), false), (2, 2));
        assert_eq!(
            parse_lanes(&tags(&[("lanes:forward", "2"), ("lanes", "3")]), false),
            (2, 1)
        );
        assert_eq!(
            parse_lanes(&tags(&[("lanes:backward", "2"), ("lanes", "3")]), false),
            (1, 2)
        );
        assert_eq!(
            parse_lanes(
                &tags(&[("lanes:forward", "2"), ("lanes:backward", "1")]),
                false
            ),
            (2, 1)
        );
        assert_eq!(parse_lanes(&tags(&[("lanes", "0")]), false), (1, 1));
        assert_eq!(parse_lanes(&tags(&[("lanes", "3")]), true), (3, 0));

        assert!(parse_oneway(&tags(&[("oneway", "yes")])));
        assert!(parse_oneway(&tags(&[("oneway", "1")])));
        assert!(!parse_oneway(&tags(&[("oneway", "no")])));

        assert!((parse_maxspeed_to_mps("50 mph").unwrap() - 22.352).abs() < 0.01);
        assert!((parse_maxspeed_to_mps("80").unwrap() - 22.222).abs() < 0.01);
        assert_eq!(parse_maxspeed_to_mps("signals"), None);
        assert!(parse_speed_mps(&tags(&[("maxspeed", "30 mph")]), "primary") > 13.0);
        assert!(parse_speed_mps(&HashMap::new(), "motorway") > 31.0);
    }

    #[test]
    fn local_projection_centres_nodes_and_scales_coordinates() {
        let nodes = HashMap::from([(1, (52.0, -1.0)), (2, (52.001, -0.999))]);
        let proj = LocalProj::from_nodes(&nodes);
        let point = proj.project(&ImportConfig { scale: 1.0 }, 52.001, -0.999);

        assert!(point.x > 0.0);
        assert!(point.y < 0.0);
    }

    #[test]
    fn imports_realistic_overpass_json_into_valid_network() {
        let path = temp_json_path("network");
        let json = r#"{
            "elements": [
                {"type":"node","id":1,"lat":52.0000,"lon":-1.0000},
                {"type":"node","id":2,"lat":52.0000,"lon":-0.9990},
                {"type":"node","id":3,"lat":52.0005,"lon":-0.9980},
                {"type":"way","id":100,"nodes":[1,2,3],"tags":{"highway":"primary","lanes":"3","maxspeed":"50 mph"}},
                {"type":"way","id":101,"nodes":[3,2],"tags":{"highway":"motorway_link","oneway":"yes","lanes":"1"}}
            ]
        }"#;
        fs::write(&path, json).unwrap();

        let network = import_overpass_json_to_network(&path, &ImportConfig { scale: 1.0 }).unwrap();

        assert_eq!(network.connections().len(), 3);
        assert!(
            network
                .connections()
                .iter()
                .any(|connection| connection.is_ramp)
        );
        assert!(network.nodes().iter().any(|node| matches!(
            node.role,
            NodeRole::Spawner(_) | NodeRole::SpawnDespawner(_)
        )));
        assert!(network.validate().is_ok());

        let _ = fs::remove_file(path);
    }

    #[test]
    fn import_returns_empty_network_when_no_allowed_ways_exist() {
        let path = temp_json_path("empty");
        fs::write(
            &path,
            r#"{"elements":[{"type":"node","id":1,"lat":52.0,"lon":-1.0},{"type":"way","id":1,"nodes":[1],"tags":{"highway":"footway"}}]}"#,
        )
        .unwrap();

        let network = import_overpass_json_to_network(&path, &ImportConfig::default()).unwrap();

        assert!(network.nodes().is_empty());
        assert!(network.connections().is_empty());

        let _ = fs::remove_file(path);
    }
}
