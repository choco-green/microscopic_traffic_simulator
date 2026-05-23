use crate::rendering::DebugOptions;
use eframe::egui;
use microscopic_traffic_simulator::{FuelType, Network, Vehicle, LARGE_GAP, NO_VEHICLE};

fn cached_vehicle(network: &Network, vehicle_index: u32) -> Option<&Vehicle> {
    (vehicle_index != NO_VEHICLE)
        .then_some(vehicle_index as usize)
        .and_then(|index| network.vehicles().get(index))
}

/// Draws the vehicle debug panel.
pub fn draw(
    ui: &mut egui::Ui,
    network: &Network,
    debug_opts: &mut DebugOptions,
    selected_vehicle: &mut Option<usize>,
) {
    egui::Panel::left("debug_panel")
        .resizable(true)
        .default_size(300.0)
        .show_inside(ui, |ui| {
            egui::ScrollArea::vertical()
                .auto_shrink([false; 2])
                .show(ui, |ui| {
                    ui.heading("Debug");
                    ui.separator();
                    ui.checkbox(&mut debug_opts.draw_lookahead, "Draw lookahead distance");
                    ui.label("Shows each vehicle's effective lookahead as a green line.");
                    ui.checkbox(
                        &mut debug_opts.color_vehicles_by_acceleration,
                        "Color vehicles by acceleration",
                    );
                    ui.label(
                        "Uses a red-white-green ramp: stronger braking is more vibrant red, stronger acceleration is more vibrant green.",
                    );

                    ui.separator();
                    ui.label("Click a vehicle to inspect it.");

                    let Some(idx) = *selected_vehicle else {
                        return;
                    };
                    let Some(v) = network.vehicles().get(idx) else {
                        *selected_vehicle = None;
                        return;
                    };

                    ui.separator();
                    ui.heading("Selected Vehicle");
                    ui.label(format!("ID: {}", v.id));
                    ui.separator();

                    let conn = &network.connections()[v.connection];
                    let num_lanes = conn.lanes(v.direction);
                    let speed_limit = conn.speed_limit;
                    let dist_to_end = (conn.length - v.displacement).max(0.0);

                    ui.label("Position");
                    ui.label(format!("  Connection: {} ({})", v.connection, conn.id));
                    ui.label(format!("  Direction: {:?}", v.direction));
                    ui.label(format!(
                        "  Lane: {} / {} (0=right)",
                        v.lane,
                        num_lanes.saturating_sub(1)
                    ));
                    ui.label(format!(
                        "  Displacement: {:.2} m  ({:.1} m to end)",
                        v.displacement, dist_to_end
                    ));
                    ui.separator();

                    ui.label("Road");
                    ui.label(format!(
                        "  Speed limit: {:.1} m/s  ({:.1} km/h)",
                        speed_limit,
                        speed_limit * 3.6
                    ));
                    ui.label(format!("  Road length: {:.1} m", conn.length));
                    ui.label(format!("  Lanes (this dir): {}", num_lanes));
                    ui.separator();

                    ui.label("Dynamics");
                    let pct_limit =
                        if speed_limit > 0.0 { v.velocity / speed_limit * 100.0 } else { 0.0 };
                    ui.label(format!(
                        "  Velocity: {:.2} m/s  ({:.1} km/h, {:.0}% of limit)",
                        v.velocity,
                        v.velocity * 3.6,
                        pct_limit,
                    ));
                    ui.label(format!("  Acceleration: {:.3} m/s²", v.acceleration));
                    ui.label(format!("  Length: {:.2} m", v.length));
                    ui.label(format!(
                        "  Max Speed: {:.2} m/s  ({:.1} km/h)",
                        v.max_speed_limit,
                        v.max_speed_limit * 3.6
                    ));
                    ui.label(format!("  LC Cooldown: {:.2} s", v.lane_change.cooldown_s));
                    ui.label(format!("  LC Settle: {:.2} s", v.lane_change.settle_s));
                    ui.separator();

                    ui.label("Neighbors");
                    if let Some(ldr) = cached_vehicle(network, v.leader_idx) {
                        ui.label(format!(
                            "  Leader [{}]: gap {:.2} m, {:.1} km/h",
                            ldr.id,
                            v.gap_ahead,
                            ldr.velocity * 3.6
                        ));
                    } else {
                        let gap_str = if v.gap_ahead >= LARGE_GAP {
                            "free".into()
                        } else {
                            format!("{:.2} m", v.gap_ahead)
                        };
                        ui.label(format!("  Leader: none  (gap {})", gap_str));
                    }
                    if let Some(fol) = cached_vehicle(network, v.follower_idx) {
                        ui.label(format!(
                            "  Follower [{}]: gap {:.2} m, {:.1} km/h",
                            fol.id,
                            v.gap_behind,
                            fol.velocity * 3.6
                        ));
                    } else {
                        let gap_str = if v.gap_behind >= LARGE_GAP {
                            "free".into()
                        } else {
                            format!("{:.2} m", v.gap_behind)
                        };
                        ui.label(format!("  Follower: none  (gap {})", gap_str));
                    }
                    ui.separator();

                    ui.label("IDM Parameters");
                    ui.label(format!("  T (headway): {:.3} s", v.idm.t));
                    ui.label(format!("  a (max accel): {:.3} m/s²", v.idm.a));
                    ui.label(format!("  b (comfort decel): {:.3} m/s²", v.idm.b));
                    ui.label(format!("  δ (exponent): {:.1}", v.idm.delta));
                    ui.label(format!("  s₀ (min gap): {:.3} m", v.idm.s0));
                    ui.separator();

                    ui.label("IDM Live State");
                    let v0 = speed_limit.min(v.max_speed_limit);
                    let free_flow_accel = if v0 > 0.0 {
                        v.idm.a * (1.0 - (v.velocity / v0).powf(v.idm.delta))
                    } else {
                        0.0
                    };
                    let headway_dist = v.velocity * v.idm.t;
                    // s* = s0 + v*T + v*dv / (2*sqrt(a*b))
                    // Use gap_ahead and leader velocity to estimate dv.
                    let dv = cached_vehicle(network, v.leader_idx)
                        .map(|leader| v.velocity - leader.velocity)
                        .unwrap_or(0.0);
                    let s_star = v.idm.desired_gap(v.velocity, dv);
                    ui.label(format!(
                        "  v₀ (effective): {:.2} m/s  ({:.1} km/h)",
                        v0,
                        v0 * 3.6
                    ));
                    ui.label(format!("  Free-flow accel: {:.3} m/s²", free_flow_accel));
                    ui.label(format!("  Headway dist (vT): {:.2} m", headway_dist));
                    ui.label(format!("  s* (desired gap): {:.2} m", s_star));
                    ui.separator();

                    ui.label("Lane Change Parameters");
                    ui.label(format!(
                        "  Politeness: {:.3}",
                        v.lane_change_params.politeness
                    ));
                    ui.label(format!(
                        "  Benefit Threshold: {:.3} m/s²",
                        v.lane_change_params.benefit_threshold
                    ));
                    ui.label(format!(
                        "  Safe Decel: {:.3} m/s²",
                        v.lane_change_params.safe_decel
                    ));
                    ui.label(format!(
                        "  Cooldown: {:.2} s",
                        v.lane_change_params.cooldown
                    ));
                    ui.label(format!(
                        "  Keep-Left Bias: {:.3}",
                        v.lane_change_params.keep_left_bias
                    ));
                    ui.separator();

                    ui.label(format!("Route: {}/{} hops", v.route_index, v.route.len()));
                    if !v.route.is_empty() {
                        for (hop_i, step) in v.route.iter().enumerate() {
                            let marker = if hop_i == v.route_index { " <--" } else { "" };
                            let conn_id = &network.connections()[step.connection].id;
                            ui.label(format!(
                                "  [{}] conn {} ({}) {:?}{}",
                                hop_i, step.connection, conn_id, step.direction, marker
                            ));
                        }
                    }
                    ui.separator();

                    ui.label("Emissions");
                    ui.label(format!("  Fuel type: {}", v.fuel_type.label()));
                    let est_mass_kg = FuelType::estimate_mass_kg(v.length);
                    ui.label(format!("  Est. mass: {:.0} kg", est_mass_kg));
                    ui.label(format!(
                        "  Base factor: {:.4} g/m  ({:.1} g/km)",
                        v.emission_base,
                        v.emission_base * 1000.0
                    ));
                    ui.label(format!(
                        "  Distance: {:.1} m  ({:.2} km)",
                        v.distance_m,
                        v.distance_m / 1000.0
                    ));
                    let emissions_kg = v.emissions_g / 1000.0;
                    if v.distance_m > 1.0 {
                        let avg_g_per_km = v.emissions_g / (v.distance_m / 1000.0);
                        ui.label(format!(
                            "  CO₂: {:.1} g  ({:.3} kg)",
                            v.emissions_g, emissions_kg
                        ));
                        ui.label(format!("  Avg rate: {:.1} g/km", avg_g_per_km));
                    } else {
                        ui.label(format!("  CO₂: {:.1} g", v.emissions_g));
                    }
                });
        });
}

#[cfg(test)]
mod tests {
    use super::draw;
    use crate::rendering::DebugOptions;
    use eframe::egui;
    use microscopic_traffic_simulator::{
        Connection, Direction, IDMParams, LaneChangeDriverParams, Network, Node, Vehicle,
        VehicleSpec, LARGE_GAP, NO_VEHICLE,
    };

    fn network() -> Network {
        let nodes = vec![Node::new("a", 0.0, 0.0), Node::new("b", 100.0, 0.0)];
        let mut leader = Vehicle::new(VehicleSpec {
            id: String::from("leader"),
            connection: 0,
            direction: Direction::Forward,
            lane: 0,
            displacement: 70.0,
            velocity: 8.0,
            max_speed_limit: 30.0,
            length: 4.5,
            idm: IDMParams::default(),
            lane_change_params: LaneChangeDriverParams::default(),
        });
        leader.follower_idx = 1;
        leader.gap_behind = 20.0;

        let mut ego = Vehicle::new(VehicleSpec {
            id: String::from("ego"),
            connection: 0,
            direction: Direction::Forward,
            lane: 0,
            displacement: 40.0,
            velocity: 12.0,
            max_speed_limit: 25.0,
            length: 4.5,
            idm: IDMParams::default(),
            lane_change_params: LaneChangeDriverParams::default(),
        });
        ego.leader_idx = 0;
        ego.follower_idx = NO_VEHICLE;
        ego.gap_ahead = 25.0;
        ego.gap_behind = LARGE_GAP;
        ego.acceleration = -0.5;
        ego.distance_m = 1500.0;
        ego.emissions_g = 180.0;

        Network::new(
            nodes.clone(),
            vec![Connection::main(
                0,
                1,
                nodes[0].position,
                nodes[1].position,
                2,
            )],
            vec![leader, ego],
        )
    }

    fn run_debug_panel(network: &Network, selected: &mut Option<usize>) {
        let ctx = egui::Context::default();
        let mut debug = DebugOptions {
            draw_lookahead: true,
            color_vehicles_by_acceleration: true,
        };
        let _ = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(1000.0, 900.0),
                )),
                time: Some(1.0),
                ..Default::default()
            },
            |ui| {
                draw(ui, network, &mut debug, selected);
            },
        );
    }

    #[test]
    fn draws_empty_invalid_and_selected_vehicle_states() {
        let network = network();

        let mut none = None;
        run_debug_panel(&network, &mut none);
        assert_eq!(none, None);

        let mut invalid = Some(99);
        run_debug_panel(&network, &mut invalid);
        assert_eq!(invalid, None);

        let mut selected = Some(1);
        run_debug_panel(&network, &mut selected);
        assert_eq!(selected, Some(1));
    }
}
