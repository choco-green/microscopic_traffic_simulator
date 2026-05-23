use crate::render_config::RenderConfig;
use eframe::egui;
use microscopic_traffic_simulator::{ImportConfig, SimulationConfig};
use rand::prelude::RngExt;

/// Draws the simulation settings panel.
pub fn draw(
    ui: &mut egui::Ui,
    simulation_config: &mut SimulationConfig,
    render_config: &mut RenderConfig,
    import_config: &mut ImportConfig,
) {
    egui::Panel::right("config_panel")
        .resizable(true)
        .default_size(400.0)
        .show_inside(ui, |ui| {
            egui::ScrollArea::vertical()
                .auto_shrink([false; 2])
                .show(ui, |ui| {
                    ui.heading("Simulation Constants");
                    ui.separator();

                    egui::CollapsingHeader::new("Import (Overpass)")
                        .default_open(true)
                        .show(ui, |ui| {
                            section_import(ui, import_config);
                        });
                    egui::CollapsingHeader::new("Spatial & Lookahead")
                        .default_open(true)
                        .show(ui, |ui| {
                            section_spatial(ui, simulation_config);
                        });
                    egui::CollapsingHeader::new("Driving & Lane Drops")
                        .default_open(true)
                        .show(ui, |ui| {
                            section_driving_and_lane_drops(ui, simulation_config);
                        });
                    egui::CollapsingHeader::new("Lane Change (HIDAS)")
                        .default_open(true)
                        .show(ui, |ui| {
                            section_lane_change_hidas(ui, simulation_config);
                        });
                    egui::CollapsingHeader::new("Analytics")
                        .default_open(true)
                        .show(ui, |ui| {
                            section_analytics(ui, simulation_config);
                        });
                    egui::CollapsingHeader::new("Spawn: Seed")
                        .default_open(true)
                        .show(ui, |ui| {
                            section_seed(ui, simulation_config);
                        });
                    egui::CollapsingHeader::new("Rendering")
                        .default_open(true)
                        .show(ui, |ui| {
                            section_rendering(ui, render_config);
                        });

                    ui.separator();
                    if ui.button("Reset to Defaults").clicked() {
                        *simulation_config = SimulationConfig::default();
                        *render_config = RenderConfig::default();
                        *import_config = ImportConfig::default();
                    }
                });
        });
}

fn section_import(ui: &mut egui::Ui, config: &mut ImportConfig) {
    ui.add(
        egui::DragValue::new(&mut config.scale)
            .speed(0.1)
            .prefix("Scale: "),
    );
    ui.label("Multiplier applied to geographic coordinates during import.");
}

fn section_spatial(ui: &mut egui::Ui, config: &mut SimulationConfig) {
    ui.checkbox(&mut config.dynamic_lookahead, "Dynamic Lookahead");
    ui.label("When enabled, the lookahead distance grows with the vehicle's stopping distance.");

    if config.dynamic_lookahead {
        ui.add(
            egui::DragValue::new(&mut config.lookahead_margin)
                .speed(0.05)
                .range(1.0..=5.0)
                .prefix("Margin (×): "),
        );
        ui.label("Safety multiplier applied to the stopping distance.");

        ui.add(
            egui::DragValue::new(&mut config.lookahead)
                .speed(1.0)
                .suffix(" m")
                .prefix("Min Lookahead: "),
        );
        ui.label("Floor value — lookahead never drops below this distance.");
    } else {
        ui.add(
            egui::DragValue::new(&mut config.lookahead)
                .speed(1.0)
                .suffix(" m")
                .prefix("Lookahead: "),
        );
        ui.label("Fixed distance vehicles look ahead for leaders (metres).");
    }

    ui.separator();

    ui.add(
        egui::DragValue::new(&mut config.cross_connection_search_distance)
            .speed(5.0)
            .range(0.0..=5000.0)
            .suffix(" m")
            .prefix("Cross-Conn Search: "),
    );
    ui.label("Maximum distance leader/follower identity can traverse across connected segments. Separate from the IDM/effective lookahead above.");
}

fn section_seed(ui: &mut egui::Ui, config: &mut SimulationConfig) {
    ui.horizontal(|ui| {
        ui.add(
            egui::DragValue::new(&mut config.spawn_seed)
                .speed(1)
                .prefix("Seed: "),
        );
        if ui.button("Randomise").clicked() {
            config.spawn_seed = rand::rng().random::<u64>();
        }
    });
    ui.label("Seed used for IDM/lane-change parameter generation on next spawn.");

    ui.separator();

    ui.horizontal(|ui| {
        ui.label("Max active vehicles:");
        ui.add(egui::DragValue::new(&mut config.max_active_vehicles).speed(1));
        if config.max_active_vehicles == 0 {
            ui.label("(∞)");
        }
    });
    ui.label("Global cap to avoid runaway density. Set to 0 for unlimited.");
}

fn section_driving_and_lane_drops(ui: &mut egui::Ui, config: &mut SimulationConfig) {
    ui.add(
        egui::DragValue::new(&mut config.driving_behavior.emergency_decel)
            .speed(0.1)
            .range(1.0..=20.0)
            .suffix(" m/s²")
            .prefix("Emergency Decel: "),
    );
    ui.label("Maximum braking allowed when the live gap falls below the desired gap.");

    ui.separator();

    ui.add(
        egui::DragValue::new(&mut config.lane_change.preview_distance_m)
            .speed(10.0)
            .range(0.0..=10_000.0)
            .suffix(" m")
            .prefix("Preview Distance: "),
    );
    ui.label("How far before a mandatory transition vehicles start planning lane changes.");
}

fn section_lane_change_hidas(ui: &mut egui::Ui, config: &mut SimulationConfig) {
    let lc = &mut config.lane_change;

    ui.add(
        egui::DragValue::new(&mut lc.gap_visibility_m)
            .speed(1.0)
            .range(0.0..=1000.0)
            .suffix(" m")
            .prefix("Gap Visibility: "),
    );
    ui.label("Maximum distance used when scanning candidate gaps in the target lane.");

    ui.add(
        egui::DragValue::new(&mut lc.courtesy_start_ttc_s)
            .speed(0.5)
            .range(0.0..=120.0)
            .suffix(" s")
            .prefix("Courtesy TTC: "),
    );
    ui.label("Below this time-to-boundary, mandatory lane changes start asking others to yield.");

    ui.add(
        egui::DragValue::new(&mut lc.urgent_courtesy_ttc_s)
            .speed(0.5)
            .range(0.0..=120.0)
            .suffix(" s")
            .prefix("Urgent Courtesy TTC: "),
    );
    ui.label("Closer than this, the planner escalates to urgent courtesy but still respects hard safety.");

    ui.add(
        egui::DragValue::new(&mut lc.queue_buffer_m)
            .speed(0.5)
            .range(0.0..=100.0)
            .suffix(" m")
            .prefix("Queue Buffer: "),
    );
    ui.label("Distance reserved before the lane boundary when a vehicle must queue instead of cutting in.");

    ui.add(
        egui::DragValue::new(&mut lc.base_dv_ms)
            .speed(0.1)
            .range(0.0..=20.0)
            .suffix(" m/s")
            .prefix("Base Δv: "),
    );
    ui.label("Baseline speed-change request used when selecting a follower action.");

    ui.add(
        egui::DragValue::new(&mut lc.min_gap_m)
            .speed(0.1)
            .range(0.0..=50.0)
            .suffix(" m")
            .prefix("Min Gap: "),
    );
    ui.label("Minimum leader/follower gap required to treat a slot as feasible.");

    ui.horizontal(|ui| {
        ui.add(
            egui::DragValue::new(&mut lc.follower_gap_speed_coeff)
                .speed(0.05)
                .range(0.0..=5.0)
                .prefix("Follower c: "),
        );
        ui.add(
            egui::DragValue::new(&mut lc.leader_gap_speed_coeff)
                .speed(0.05)
                .range(0.0..=5.0)
                .prefix("Leader c: "),
        );
    });
    ui.label("Speed-difference scaling for minimum follower/leader gaps.");

    ui.add(
        egui::DragValue::new(&mut lc.settle_duration_s)
            .speed(0.5)
            .range(0.0..=120.0)
            .suffix(" s")
            .prefix("Settle Time: "),
    );
    ui.label("How long lane-change decisions are damped after a merge or lane change.");
}

fn section_analytics(ui: &mut egui::Ui, config: &mut SimulationConfig) {
    ui.add(
        egui::DragValue::new(&mut config.analytics.sample_every_steps)
            .speed(1)
            .range(1..=10_000)
            .prefix("Every "),
    );
    ui.label("Aggregate and vehicle snapshots are sampled every X simulation steps.");

    ui.checkbox(
        &mut config.analytics.record_aggregate_samples,
        "Record aggregate samples",
    );
    ui.checkbox(
        &mut config.analytics.record_vehicle_samples,
        "Record vehicle snapshots",
    );
    ui.checkbox(
        &mut config.analytics.record_lane_changes,
        "Record lane-change events",
    );
    ui.label("Lane changes are event-based and are recorded whenever they happen.");

    ui.separator();
    ui.collapsing("Vehicle Export Fields", |ui| {
        let fields = &mut config.analytics.vehicle_fields;
        ui.checkbox(&mut fields.step, "Step");
        ui.checkbox(&mut fields.sim_time, "Time");
        ui.checkbox(&mut fields.vehicle_id, "Vehicle ID");
        ui.checkbox(&mut fields.connection_id, "Connection ID");
        ui.checkbox(&mut fields.direction, "Direction");
        ui.checkbox(&mut fields.lane, "Lane");
        ui.checkbox(&mut fields.displacement, "Displacement");
        ui.checkbox(&mut fields.velocity, "Velocity");
        ui.checkbox(&mut fields.acceleration, "Acceleration");
        ui.checkbox(&mut fields.max_speed, "Max Speed");
        ui.checkbox(&mut fields.fuel_type, "Fuel Type");
        ui.checkbox(&mut fields.distance, "Distance");
        ui.checkbox(&mut fields.emissions, "Emissions");
        ui.checkbox(&mut fields.leader_gap, "Leader Gap");
        ui.checkbox(&mut fields.follower_gap, "Follower Gap");
        ui.checkbox(&mut fields.desired_gap, "Desired Gap");
        ui.checkbox(&mut fields.lookahead, "Lookahead");
        ui.checkbox(&mut fields.route_progress, "Route Progress");
    });

    ui.collapsing("Lane-Change Export Fields", |ui| {
        let fields = &mut config.analytics.lane_change_fields;
        ui.checkbox(&mut fields.step, "Step");
        ui.checkbox(&mut fields.sim_time, "Time");
        ui.checkbox(&mut fields.vehicle_id, "Vehicle ID");
        ui.checkbox(&mut fields.connection_id, "Connection ID");
        ui.checkbox(&mut fields.direction, "Direction");
        ui.checkbox(&mut fields.from_lane, "From Lane");
        ui.checkbox(&mut fields.to_lane, "To Lane");
        ui.checkbox(&mut fields.displacement, "Displacement");
        ui.checkbox(&mut fields.velocity, "Velocity");
        ui.checkbox(&mut fields.acceleration, "Acceleration");
        ui.checkbox(&mut fields.decision, "Decision Type");
        ui.checkbox(&mut fields.incentive, "Incentive");
        ui.checkbox(&mut fields.threshold, "Threshold");
        ui.checkbox(&mut fields.leader_gaps, "Leader and Follower Gaps");
        ui.checkbox(&mut fields.merge_flags, "Merge Flags");
        ui.checkbox(&mut fields.urgencies, "Merge Urgencies");
        ui.checkbox(&mut fields.lane_accelerations, "Lane Accelerations");
        ui.checkbox(&mut fields.follower_accelerations, "Follower Accelerations");
    });
}

fn section_rendering(ui: &mut egui::Ui, config: &mut RenderConfig) {
    ui.add(
        egui::DragValue::new(&mut config.lane_width)
            .speed(0.1)
            .prefix("Lane Width: "),
    );
    ui.label("Drawn width of each lane (metres in world space).");

    ui.add(
        egui::DragValue::new(&mut config.vehicle_width)
            .speed(0.1)
            .prefix("Vehicle Width: "),
    );
    ui.label("Drawn width of each vehicle rectangle.");

    ui.add(
        egui::DragValue::new(&mut config.base_scale)
            .speed(0.1)
            .prefix("Base Scale: "),
    );
    ui.label("Global multiplier on all rendered sizes.");

    ui.add(
        egui::DragValue::new(&mut config.node_radius)
            .speed(0.1)
            .prefix("Node Radius: "),
    );
    ui.label("Radius of the red circles drawn at each node.");
}

#[cfg(test)]
mod tests {
    use super::draw;
    use crate::render_config::RenderConfig;
    use eframe::egui;
    use microscopic_traffic_simulator::{ImportConfig, SimulationConfig};

    fn run_panel(
        mut simulation: SimulationConfig,
        mut render: RenderConfig,
        mut import: ImportConfig,
    ) {
        let ctx = egui::Context::default();
        let _ = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(1200.0, 900.0),
                )),
                time: Some(1.0),
                ..Default::default()
            },
            |ui| {
                draw(ui, &mut simulation, &mut render, &mut import);
            },
        );
    }

    #[test]
    fn draws_all_config_sections_for_dynamic_and_fixed_lookahead() {
        run_panel(
            SimulationConfig::default(),
            RenderConfig::default(),
            ImportConfig::default(),
        );

        let fixed = SimulationConfig {
            dynamic_lookahead: false,
            max_active_vehicles: 0,
            ..Default::default()
        };
        run_panel(fixed, RenderConfig::default(), ImportConfig { scale: 1.5 });
    }
}
