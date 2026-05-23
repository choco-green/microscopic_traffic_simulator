use super::{DebugOptions, RenderNetworkCache};
use crate::render_config::RenderConfig;
use eframe::egui::{Color32, Painter, Pos2, Rect, Stroke, Vec2};
use microscopic_traffic_simulator::{Connection, Direction, Network, NodeRole, Point2, SimulationConfig, Vehicle};

const ROAD_COLOR: Color32 = Color32::from_gray(40);
const VEHICLE_COLOR: Color32 = Color32::from_rgb(80, 200, 255);
const NODE_COLOR: Color32 = Color32::from_rgb(220, 30, 30);
const LANE_MARKING_COLOR: Color32 = Color32::from_gray(180);
const CENTER_LINE_COLOR: Color32 = Color32::from_rgb(255, 200, 50);
const SELECTED_VEHICLE_COLOR: Color32 = Color32::from_rgb(255, 160, 30);
const ACCEL_NEUTRAL_COLOR: Color32 = Color32::from_rgb(255, 255, 255);
const ACCEL_HIGH_COLOR: Color32 = Color32::from_rgb(30, 255, 110);
const BRAKE_HIGH_COLOR: Color32 = Color32::from_rgb(255, 40, 40);
const CONNECTION_SIMPLIFY_LANE_WIDTH_PX: f32 = 2.0;
const CENTER_LINE_MIN_LANE_WIDTH_PX: f32 = 3.0;
const LANE_MARKING_MIN_LANE_WIDTH_PX: f32 = 6.0;
const NODE_VISIBILITY_MIN_RADIUS_PX: f32 = 3.0;

#[inline]
fn to_pos2(p: Point2) -> Pos2 {
    Pos2::new(p.x, p.y)
}

pub struct DrawView<'a> {
    simulation_config: &'a SimulationConfig,
    render_config: &'a RenderConfig,
    painter: &'a Painter,
    scale: f32,
    pan: Vec2,
    clip: Rect,
}

impl<'a> DrawView<'a> {
    pub fn new(
        simulation_config: &'a SimulationConfig,
        render_config: &'a RenderConfig,
        painter: &'a Painter,
        scale: f32,
        pan: Vec2,
    ) -> Self {
        Self {
            simulation_config,
            render_config,
            painter,
            scale,
            pan,
            clip: painter.clip_rect(),
        }
    }

    fn transform(&self, point: Pos2) -> Pos2 {
        point * self.scale * self.render_config.base_scale + self.pan
    }

    fn scale_length(&self, length: f32) -> f32 {
        length * self.scale * self.render_config.base_scale
    }
}

#[derive(Debug, Clone, Copy)]
enum Endpoint {
    From,
    To,
}

#[inline]
fn endpoint_node(conn: &Connection, endpoint: Endpoint) -> usize {
    match endpoint {
        Endpoint::From => conn.from_node,
        Endpoint::To => conn.to_node,
    }
}

fn lane_center_at_node(
    network: &Network,
    connection_index: usize,
    direction: Direction,
    lane: u8,
    node: usize,
    lane_width: f32,
) -> Pos2 {
    let conn = &network.connections()[connection_index];
    let fp = to_pos2(network.nodes()[conn.from_node].position);
    let tp = to_pos2(network.nodes()[conn.to_node].position);
    let perp = perpendicular(fp, tp);
    let offset = direction.side_sign() * perp * (lane as f32 + 0.5) * lane_width;

    if node == conn.from_node {
        fp + offset
    } else {
        tp + offset
    }
}

fn ramp_endpoint_delta(
    cache: &RenderNetworkCache,
    network: &Network,
    ramp_index: usize,
    direction: Direction,
    endpoint: Endpoint,
    lane_width: f32,
) -> Vec2 {
    let ramp = &network.connections()[ramp_index];
    if !ramp.is_ramp {
        return Vec2::ZERO;
    }

    let ramp_lanes = ramp.lanes(direction);
    if ramp_lanes == 0 {
        return Vec2::ZERO;
    }

    let node = endpoint_node(ramp, endpoint);
    let prefer_outgoing = ramp.exit_node(direction) == node;
    let Some((host_conn, host_dir)) = cache.best_host_mainline_connection(node, prefer_outgoing)
    else {
        return Vec2::ZERO;
    };

    let host_lanes = network.connections()[host_conn].lanes(host_dir);
    if host_lanes == 0 {
        return Vec2::ZERO;
    }
    let host_outer_lane = host_lanes.saturating_sub(1);
    let host_point = lane_center_at_node(
        network,
        host_conn,
        host_dir,
        host_outer_lane,
        node,
        lane_width,
    );

    let ramp_outer_lane = ramp_lanes.saturating_sub(1);
    let ramp_point = lane_center_at_node(
        network,
        ramp_index,
        direction,
        ramp_outer_lane,
        node,
        lane_width,
    );
    host_point - ramp_point
}

fn lane_centerline_endpoints(
    cache: &RenderNetworkCache,
    network: &Network,
    connection_index: usize,
    direction: Direction,
    lane: u8,
    lane_width: f32,
) -> Option<(Pos2, Pos2)> {
    let conn = &network.connections()[connection_index];
    let lane_count = conn.lanes(direction);
    if lane_count == 0 {
        return None;
    }

    let lane = lane.min(lane_count.saturating_sub(1));

    let from = lane_center_at_node(
        network,
        connection_index,
        direction,
        lane,
        conn.from_node,
        lane_width,
    ) + ramp_endpoint_delta(
        cache,
        network,
        connection_index,
        direction,
        Endpoint::From,
        lane_width,
    );
    let to = lane_center_at_node(
        network,
        connection_index,
        direction,
        lane,
        conn.to_node,
        lane_width,
    ) + ramp_endpoint_delta(
        cache,
        network,
        connection_index,
        direction,
        Endpoint::To,
        lane_width,
    );

    Some((from, to))
}

/// Returns a vehicle's world-space center and forward direction.
pub fn vehicle_world_position(
    cache: &RenderNetworkCache,
    network: &Network,
    v: &Vehicle,
    lane_width: f32,
) -> (Pos2, Vec2) {
    let conn = &network.connections()[v.connection];
    let t = (v.displacement / conn.length.max(1e-6)).clamp(0.0, 1.0);

    let Some((from, to)) = lane_centerline_endpoints(
        cache,
        network,
        v.connection,
        v.direction,
        v.lane,
        lane_width,
    ) else {
        let p = to_pos2(network.nodes()[conn.from_node].position);
        return (p, Vec2::new(1.0, 0.0));
    };

    let (entry, exit) = match v.direction {
        Direction::Forward => (from, to),
        Direction::Backward => (to, from),
    };

    let center = entry + (exit - entry) * t;
    let draw_dir = direction(entry, exit);
    (center, draw_dir)
}

pub fn draw_network(
    cache: &RenderNetworkCache,
    network: &Network,
    debug: &DebugOptions,
    view: DrawView<'_>,
    selected_vehicle: Option<usize>,
    selected_node: Option<usize>,
) {
    draw_connections(cache, network, &view);
    draw_nodes(network, &view, selected_node);
    draw_vehicles(cache, network, debug, &view, selected_vehicle);
}

#[inline]
fn direction(from: Pos2, to: Pos2) -> Vec2 {
    (to - from).normalized()
}

#[inline]
fn perpendicular(from: Pos2, to: Pos2) -> Vec2 {
    let dir = direction(from, to);
    Vec2::new(-dir.y, dir.x)
}

/// Returns true when a screen-space box is outside the clip rect.
#[inline]
fn outside_clip(min_x: f32, max_x: f32, min_y: f32, max_y: f32, clip: &Rect) -> bool {
    max_x < clip.min.x || min_x > clip.max.x || max_y < clip.min.y || min_y > clip.max.y
}

fn draw_rotated_rect(
    painter: &Painter,
    center: Pos2,
    half_length: f32,
    half_width: f32,
    dir: Vec2,
    color: Color32,
) {
    let perp = Vec2::new(-dir.y, dir.x);
    let corners = [
        center + dir * half_length + perp * half_width,
        center + dir * half_length - perp * half_width,
        center - dir * half_length - perp * half_width,
        center - dir * half_length + perp * half_width,
    ];
    painter.add(eframe::egui::Shape::convex_polygon(
        corners.to_vec(),
        color,
        Stroke::NONE,
    ));
}

#[inline]
fn lerp_channel(start: u8, end: u8, t: f32) -> u8 {
    let start = start as f32;
    let end = end as f32;
    (start + (end - start) * t.clamp(0.0, 1.0)).round() as u8
}

#[inline]
fn lerp_color(start: Color32, end: Color32, t: f32) -> Color32 {
    Color32::from_rgb(
        lerp_channel(start.r(), end.r(), t),
        lerp_channel(start.g(), end.g(), t),
        lerp_channel(start.b(), end.b(), t),
    )
}

fn vehicle_draw_color(
    simulation_config: &SimulationConfig,
    debug: &DebugOptions,
    vehicle: &Vehicle,
) -> Color32 {
    if !debug.color_vehicles_by_acceleration {
        return VEHICLE_COLOR;
    }

    if vehicle.acceleration >= 0.0 {
        let accel_scale = vehicle.idm.a.max(0.1);
        let intensity = (vehicle.acceleration / accel_scale).clamp(0.0, 1.0);
        lerp_color(ACCEL_NEUTRAL_COLOR, ACCEL_HIGH_COLOR, intensity)
    } else {
        let brake_scale = simulation_config
            .driving_behavior
            .emergency_decel
            .max(vehicle.idm.b)
            .max(0.1);
        let intensity = (-vehicle.acceleration / brake_scale).clamp(0.0, 1.0);
        lerp_color(ACCEL_NEUTRAL_COLOR, BRAKE_HIGH_COLOR, intensity)
    }
}

fn draw_connections(cache: &RenderNetworkCache, network: &Network, view: &DrawView<'_>) {
    let screen_lane_width = view.scale_length(view.render_config.lane_width);
    let simplify_connections = screen_lane_width < CONNECTION_SIMPLIFY_LANE_WIDTH_PX;
    let draw_center_line = screen_lane_width >= CENTER_LINE_MIN_LANE_WIDTH_PX;
    let draw_lane_markings = screen_lane_width >= LANE_MARKING_MIN_LANE_WIDTH_PX;

    for (connection_index, connection) in network.connections().iter().enumerate() {
        let fp = to_pos2(network.nodes()[connection.from_node].position);
        let tp = to_pos2(network.nodes()[connection.to_node].position);

        let screen_fp = view.transform(fp);
        let screen_tp = view.transform(tp);
        let max_lanes = if connection.is_ramp {
            network.max_lanes() as f32
        } else {
            connection.lanes_fwd.max(connection.lanes_back) as f32
        };
        let margin = view.scale_length(view.render_config.lane_width * max_lanes);

        if outside_clip(
            screen_fp.x.min(screen_tp.x) - margin,
            screen_fp.x.max(screen_tp.x) + margin,
            screen_fp.y.min(screen_tp.y) - margin,
            screen_fp.y.max(screen_tp.y) + margin,
            &view.clip,
        ) {
            continue;
        }

        let perp = perpendicular(fp, tp);

        if simplify_connections {
            let total_lanes = connection.lanes_fwd + connection.lanes_back;
            if total_lanes == 0 {
                continue;
            }
            let start = view.transform(fp);
            let end = view.transform(tp);
            let width = total_lanes as f32 * view.render_config.lane_width;
            view.painter.line_segment(
                [start, end],
                Stroke::new(view.scale_length(width).max(1.0), ROAD_COLOR),
            );
            continue;
        }

        let sides = [
            (connection.lanes_fwd, Direction::Forward),
            (connection.lanes_back, Direction::Backward),
        ];
        let mut endpoint_deltas = [(Vec2::ZERO, Vec2::ZERO); 2];

        for (side_index, &(_, direction)) in sides.iter().enumerate() {
            endpoint_deltas[side_index] = (
                ramp_endpoint_delta(
                    cache,
                    network,
                    connection_index,
                    direction,
                    Endpoint::From,
                    view.render_config.lane_width,
                ),
                ramp_endpoint_delta(
                    cache,
                    network,
                    connection_index,
                    direction,
                    Endpoint::To,
                    view.render_config.lane_width,
                ),
            );
        }

        for (side_index, &(lane_count, direction)) in sides.iter().enumerate() {
            if lane_count == 0 {
                continue;
            }
            let width = lane_count as f32 * view.render_config.lane_width;
            let offset = direction.side_sign() * perp * width / 2.0;
            let (delta_from, delta_to) = endpoint_deltas[side_index];
            let start = view.transform(fp + offset + delta_from);
            let end = view.transform(tp + offset + delta_to);
            view.painter.line_segment(
                [start, end],
                Stroke::new(view.scale_length(width), ROAD_COLOR),
            );
        }

        if draw_center_line && connection.lanes_fwd > 0 && connection.lanes_back > 0 {
            let start = view.transform(fp);
            let end = view.transform(tp);
            view.painter.line_segment(
                [start, end],
                Stroke::new(view.scale_length(0.15).max(1.0), CENTER_LINE_COLOR),
            );
        }

        if !draw_lane_markings {
            continue;
        }

        for (side_index, &(lane_count, direction)) in sides.iter().enumerate() {
            if lane_count < 2 {
                continue;
            }
            let (delta_from, delta_to) = endpoint_deltas[side_index];
            for lane_index in 1..lane_count {
                let offset = direction.side_sign()
                    * perp
                    * lane_index as f32
                    * view.render_config.lane_width;
                let start = view.transform(fp + offset + delta_from);
                let end = view.transform(tp + offset + delta_to);
                view.painter
                    .line_segment([start, end], Stroke::new(1.0, LANE_MARKING_COLOR));
            }
        }
    }
}

const SPAWNER_NODE_COLOR: Color32 = Color32::from_rgb(50, 200, 80);
const DESPAWNER_NODE_COLOR: Color32 = Color32::from_rgb(220, 120, 30);
const SPAWN_DESPAWNER_NODE_COLOR: Color32 = Color32::from_rgb(130, 80, 200);
const RAMP_METER_NODE_COLOR: Color32 = Color32::from_rgb(40, 190, 230);
const SELECTED_NODE_RING_COLOR: Color32 = Color32::from_rgb(255, 230, 50);

fn draw_nodes(network: &Network, view: &DrawView<'_>, selected_node: Option<usize>) {
    let base_radius = view.scale_length(view.render_config.node_radius);
    if base_radius < NODE_VISIBILITY_MIN_RADIUS_PX {
        if let Some(idx) = selected_node
            && let Some(node) = network.nodes().get(idx)
        {
            let screen_pos = view.transform(to_pos2(node.position));
            let radius = 2.0;
            let color = match &node.role {
                NodeRole::Spawner(_) => SPAWNER_NODE_COLOR,
                NodeRole::Despawner => DESPAWNER_NODE_COLOR,
                NodeRole::SpawnDespawner(_) => SPAWN_DESPAWNER_NODE_COLOR,
                NodeRole::RampMeter(_) => RAMP_METER_NODE_COLOR,
                NodeRole::Default => NODE_COLOR,
            };
            view.painter.circle_filled(screen_pos, radius, color);
            view.painter.circle_stroke(
                screen_pos,
                radius,
                Stroke::new(2.0, SELECTED_NODE_RING_COLOR),
            );
        }
        return;
    }

    let radius = base_radius.max(2.0);
    let check_r = radius + 2.0;

    for (idx, node) in network.nodes().iter().enumerate() {
        let screen_pos = view.transform(to_pos2(node.position));
        if outside_clip(
            screen_pos.x - check_r,
            screen_pos.x + check_r,
            screen_pos.y - check_r,
            screen_pos.y + check_r,
            &view.clip,
        ) {
            continue;
        }

        let color = match &node.role {
            NodeRole::Spawner(_) => SPAWNER_NODE_COLOR,
            NodeRole::Despawner => DESPAWNER_NODE_COLOR,
            NodeRole::SpawnDespawner(_) => SPAWN_DESPAWNER_NODE_COLOR,
            NodeRole::RampMeter(_) => RAMP_METER_NODE_COLOR,
            NodeRole::Default => NODE_COLOR,
        };
        view.painter.circle_filled(screen_pos, radius, color);

        if selected_node == Some(idx) {
            view.painter.circle_stroke(
                screen_pos,
                radius,
                Stroke::new(2.0, SELECTED_NODE_RING_COLOR),
            );
        }
    }
}

fn draw_vehicles(
    cache: &RenderNetworkCache,
    network: &Network,
    debug: &DebugOptions,
    view: &DrawView<'_>,
    selected_vehicle: Option<usize>,
) {
    for (idx, v) in network.vehicles().iter().enumerate() {
        let (world, draw_dir) =
            vehicle_world_position(cache, network, v, view.render_config.lane_width);
        let screen = view.transform(world);

        let half_len = view.scale_length(v.length / 2.0).max(2.0);
        let half_wid = view
            .scale_length(view.render_config.vehicle_width / 2.0)
            .max(1.0);
        let extent = half_len + half_wid;
        if outside_clip(
            screen.x - extent,
            screen.x + extent,
            screen.y - extent,
            screen.y + extent,
            &view.clip,
        ) {
            continue;
        }

        let color = if selected_vehicle == Some(idx) {
            SELECTED_VEHICLE_COLOR
        } else {
            vehicle_draw_color(view.simulation_config, debug, v)
        };
        draw_rotated_rect(view.painter, screen, half_len, half_wid, draw_dir, color);

        if debug.draw_lookahead {
            let lookahead = view
                .simulation_config
                .effective_lookahead(v.velocity, v.idm.b);
            let front_world = world + draw_dir * (v.length / 2.0);
            let end_world = world + draw_dir * (v.length / 2.0 + lookahead);
            let front_screen = view.transform(front_world);
            let end_screen = view.transform(end_world);
            view.painter.line_segment(
                [front_screen, end_screen],
                Stroke::new(1.5, Color32::from_rgba_premultiplied(0, 220, 120, 120)),
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{
        lane_centerline_endpoints, vehicle_draw_color, ACCEL_HIGH_COLOR, ACCEL_NEUTRAL_COLOR,
        BRAKE_HIGH_COLOR, VEHICLE_COLOR,
    };
    use crate::render_config::RenderConfig;
    use crate::rendering::{DebugOptions, RenderNetworkCache};
    use microscopic_traffic_simulator::{
        Connection, Direction, IDMParams, LaneChangeDriverParams, Network, Node, SimulationConfig,
        Vehicle, VehicleSpec,
    };

    fn vehicle(acceleration: f32) -> Vehicle {
        let mut vehicle = Vehicle::new(VehicleSpec {
            id: String::from("v"),
            connection: 0,
            direction: Direction::Forward,
            lane: 0,
            displacement: 0.0,
            velocity: 10.0,
            max_speed_limit: 20.0,
            length: 4.5,
            idm: IDMParams::default(),
            lane_change_params: LaneChangeDriverParams::default(),
        });
        vehicle.acceleration = acceleration;
        vehicle
    }

    #[test]
    fn acceleration_coloring_can_be_disabled() {
        let config = SimulationConfig::default();
        let debug = DebugOptions::default();

        assert_eq!(
            vehicle_draw_color(&config, &debug, &vehicle(1.0)),
            VEHICLE_COLOR
        );
    }

    #[test]
    fn acceleration_coloring_maps_zero_to_white() {
        let config = SimulationConfig::default();
        let debug = DebugOptions {
            draw_lookahead: false,
            color_vehicles_by_acceleration: true,
        };

        assert_eq!(
            vehicle_draw_color(&config, &debug, &vehicle(0.0)),
            ACCEL_NEUTRAL_COLOR
        );
    }

    #[test]
    fn acceleration_coloring_reaches_vibrant_endpoints() {
        let config = SimulationConfig::default();
        let debug = DebugOptions {
            draw_lookahead: false,
            color_vehicles_by_acceleration: true,
        };
        let mut accelerating = vehicle(0.0);
        accelerating.acceleration = accelerating.idm.a;
        let braking = vehicle(-config.driving_behavior.emergency_decel);

        assert_eq!(
            vehicle_draw_color(&config, &debug, &accelerating),
            ACCEL_HIGH_COLOR
        );
        assert_eq!(
            vehicle_draw_color(&config, &debug, &braking),
            BRAKE_HIGH_COLOR
        );
    }

    fn assert_pos_close(a: eframe::egui::Pos2, b: eframe::egui::Pos2, eps: f32) {
        let d = a - b;
        assert!(
            d.length() <= eps,
            "expected points to be within {eps}, got distance {} (a={a:?}, b={b:?})",
            d.length()
        );
    }

    #[test]
    fn ramps_attach_to_mainline_outermost_lane_centers() {
        let lane_width = RenderConfig::default().lane_width;

        let nodes = vec![
            Node::new("m0", 0.0, 0.0),
            Node::new("m1", 100.0, 0.0),
            Node::new("m2", 200.0, 0.0),
            Node::new("r0", 70.0, -50.0),
            Node::new("o0", 130.0, -50.0),
        ];

        let connections = vec![
            Connection::main(0, 1, nodes[0].position, nodes[1].position, 2),
            Connection::main(1, 2, nodes[1].position, nodes[2].position, 2),
            Connection::ramp(3, 1, nodes[3].position, nodes[1].position, 1),
            Connection::ramp(1, 4, nodes[1].position, nodes[4].position, 1),
        ];

        let network = Network::new(nodes, connections, Vec::new());
        let mut cache = RenderNetworkCache::default();
        cache.ensure_for(&network);

        let (main_from, _) =
            lane_centerline_endpoints(&cache, &network, 1, Direction::Forward, 1, lane_width)
                .unwrap();
        let (_, ramp_to) =
            lane_centerline_endpoints(&cache, &network, 2, Direction::Forward, 0, lane_width)
                .unwrap();
        assert_pos_close(main_from, ramp_to, 1e-3);

        let (_, main_to) =
            lane_centerline_endpoints(&cache, &network, 0, Direction::Forward, 1, lane_width)
                .unwrap();
        let (ramp_from, _) =
            lane_centerline_endpoints(&cache, &network, 3, Direction::Forward, 0, lane_width)
                .unwrap();
        assert_pos_close(main_to, ramp_from, 1e-3);
    }
}
