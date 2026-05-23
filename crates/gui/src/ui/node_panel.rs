use eframe::egui;
use microscopic_traffic_simulator::{Direction, NodeRole, RampMeterConfig, SpawnerConfig};

pub struct NodePanelInput<'a> {
    pub ctx: &'a egui::Context,
    pub node_id: &'a str,
    pub node_pos: egui::Pos2,
    pub role: &'a mut NodeRole,
    pub render_base_scale: f32,
    pub cam_scale: f32,
    pub cam_pan: egui::Vec2,
    pub selected_node: &'a mut Option<usize>,
    pub node_panel_rect: &'a mut Option<egui::Rect>,
}

pub fn draw(input: NodePanelInput<'_>) {
    let NodePanelInput {
        ctx,
        node_id,
        node_pos,
        role,
        render_base_scale,
        cam_scale,
        cam_pan,
        selected_node,
        node_panel_rect,
    } = input;
    let node_screen = node_pos * (cam_scale * render_base_scale) + cam_pan;

    if let Some(rect) = *node_panel_rect {
        let tether_end = closest_point_on_rect(rect, node_screen);
        let line_painter = ctx.layer_painter(egui::LayerId::new(
            egui::Order::Foreground,
            egui::Id::new("node_tether_line"),
        ));
        draw_dashed_line(&line_painter, node_screen, tether_end, 6.0, 4.0);
    }

    let default_anchor = egui::Pos2::new(
        (node_screen.x - 150.0).max(10.0),
        (node_screen.y - 380.0).max(10.0),
    );

    let mut open = true;
    let window_resp = egui::Window::new(format!("Node: {node_id}"))
        .id(egui::Id::new("node_panel"))
        .default_pos(default_anchor)
        .default_width(300.0)
        .collapsible(false)
        .resizable(true)
        .open(&mut open)
        .show(ctx, |ui| {
            egui::ScrollArea::vertical().show(ui, |ui| {
                let is_default = matches!(role, NodeRole::Default);
                let is_spawner = matches!(role, NodeRole::Spawner(_));
                let is_despawner = matches!(role, NodeRole::Despawner);
                let is_spawn_despawner = matches!(role, NodeRole::SpawnDespawner(_));
                let is_ramp_meter = matches!(role, NodeRole::RampMeter(_));

                ui.horizontal(|ui| {
                    if ui.selectable_label(is_default, "Default").clicked() {
                        *role = NodeRole::Default;
                    }
                    if ui.selectable_label(is_spawner, "Spawner").clicked() && !is_spawner {
                        *role = NodeRole::Spawner(SpawnerConfig::default());
                    }
                    if ui.selectable_label(is_despawner, "Despawner").clicked() && !is_despawner {
                        *role = NodeRole::Despawner;
                    }
                    if ui
                        .selectable_label(is_spawn_despawner, "Spawn+Despawn")
                        .clicked()
                        && !is_spawn_despawner
                    {
                        *role = NodeRole::SpawnDespawner(SpawnerConfig::default());
                    }
                    if ui.selectable_label(is_ramp_meter, "Ramp Meter").clicked() && !is_ramp_meter
                    {
                        *role = NodeRole::RampMeter(RampMeterConfig::default());
                    }
                });

                if let NodeRole::Spawner(cfg) | NodeRole::SpawnDespawner(cfg) = role {
                    ui.separator();
                    ui.checkbox(&mut cfg.enabled, "Enabled");
                    ui.checkbox(&mut cfg.dynamic, "Dynamic rate");
                    if cfg.dynamic {
                        ui.label("Auto target uses outgoing lanes and speed limit.");
                    }
                    ui.add(
                        egui::Slider::new(&mut cfg.spawn_rate, 0.1..=240.0)
                            .text(if cfg.dynamic {
                                "Max veh/min"
                            } else {
                                "veh/min"
                            })
                            .logarithmic(true),
                    );
                }

                if let NodeRole::RampMeter(cfg) = role {
                    ui.separator();
                    ui.checkbox(&mut cfg.enabled, "Enabled");

                    ui.add(
                        egui::Slider::new(&mut cfg.desired_occupancy, 0.0..=1.0)
                            .text("Target occupancy")
                            .custom_formatter(|v, _| format!("{:.0}%", v * 100.0))
                            .custom_parser(|s| {
                                s.trim_end_matches('%')
                                    .parse::<f64>()
                                    .ok()
                                    .map(|v| v / 100.0)
                            }),
                    );
                    ui.label(
                        "ALINEA setpoint for downstream occupancy (space-based approximation).",
                    );

                    ui.horizontal(|ui| {
                        ui.label("Direction:");
                        egui::ComboBox::from_id_salt("ramp_meter_direction")
                            .selected_text(match cfg.direction {
                                None => "Both",
                                Some(dir) => dir.long_label(),
                            })
                            .show_ui(ui, |ui| {
                                ui.selectable_value(&mut cfg.direction, None, "Both");
                                ui.selectable_value(
                                    &mut cfg.direction,
                                    Some(Direction::Forward),
                                    Direction::Forward.long_label(),
                                );
                                ui.selectable_value(
                                    &mut cfg.direction,
                                    Some(Direction::Backward),
                                    Direction::Backward.long_label(),
                                );
                            });
                    });

                    ui.add(
                        egui::DragValue::new(&mut cfg.gain)
                            .speed(0.5)
                            .range(0.0..=500.0)
                            .suffix(" (veh/min)/occ")
                            .prefix("Gain: "),
                    );
                    ui.label("Higher gain reacts faster but may oscillate.");

                    ui.horizontal(|ui| {
                        ui.add(
                            egui::DragValue::new(&mut cfg.min_rate_veh_min)
                                .speed(0.5)
                                .range(0.0..=f32::MAX)
                                .suffix(" veh/min")
                                .prefix("Min rate: "),
                        );
                        ui.add(
                            egui::DragValue::new(&mut cfg.max_rate_veh_min)
                                .speed(0.5)
                                .range(0.0..=f32::MAX)
                                .suffix(" veh/min")
                                .prefix("Max rate: "),
                        );
                    });
                    if cfg.min_rate_veh_min > cfg.max_rate_veh_min {
                        cfg.min_rate_veh_min = cfg.max_rate_veh_min;
                    }

                    ui.add(
                        egui::DragValue::new(&mut cfg.update_period_s)
                            .speed(0.5)
                            .range(0.1..=600.0)
                            .suffix(" s")
                            .prefix("Update: "),
                    );
                    ui.label("Controller update period (real-world meters update every ~20–60s).");

                    ui.add(
                        egui::DragValue::new(&mut cfg.detector_length_m)
                            .speed(5.0)
                            .range(1.0..=5000.0)
                            .suffix(" m")
                            .prefix("Detector: "),
                    );
                    ui.label("Length of downstream segment used to estimate occupancy.");
                }

                if matches!(role, NodeRole::Despawner | NodeRole::SpawnDespawner(_)) {
                    ui.separator();
                    ui.label(
                        "Vehicles arriving at this node will be\nremoved from the simulation.",
                    );
                }
            });
        });

    *node_panel_rect = window_resp.as_ref().map(|r| r.response.rect);

    if !open {
        *selected_node = None;
        *node_panel_rect = None;
    }
}

fn closest_point_on_rect(rect: egui::Rect, point: egui::Pos2) -> egui::Pos2 {
    if rect.contains(point) {
        let d_left = point.x - rect.min.x;
        let d_right = rect.max.x - point.x;
        let d_top = point.y - rect.min.y;
        let d_bottom = rect.max.y - point.y;
        let min_d = d_left.min(d_right).min(d_top).min(d_bottom);
        if min_d == d_left {
            return egui::Pos2::new(rect.min.x, point.y);
        }
        if min_d == d_right {
            return egui::Pos2::new(rect.max.x, point.y);
        }
        if min_d == d_top {
            return egui::Pos2::new(point.x, rect.min.y);
        }
        egui::Pos2::new(point.x, rect.max.y)
    } else {
        egui::Pos2::new(
            point.x.clamp(rect.min.x, rect.max.x),
            point.y.clamp(rect.min.y, rect.max.y),
        )
    }
}

fn draw_dashed_line(
    painter: &egui::Painter,
    start: egui::Pos2,
    end: egui::Pos2,
    dash: f32,
    gap: f32,
) {
    let dx = end.x - start.x;
    let dy = end.y - start.y;
    let len = (dx * dx + dy * dy).sqrt();
    if len < 1.0 {
        return;
    }
    let period = dash + gap;
    let n = (len / period) as usize;
    let stroke = egui::Stroke::new(1.5, egui::Color32::from_gray(160));
    for i in 0..=n {
        let t0 = (i as f32 * period) / len;
        let t1 = ((i as f32 * period + dash).min(len)) / len;
        if t0 > 1.0 {
            break;
        }
        let p0 = egui::Pos2::new(start.x + dx * t0, start.y + dy * t0);
        let p1 = egui::Pos2::new(start.x + dx * t1, start.y + dy * t1);
        painter.line_segment([p0, p1], stroke);
    }
}

#[cfg(test)]
mod tests {
    use super::{closest_point_on_rect, draw, draw_dashed_line, NodePanelInput};
    use eframe::egui;
    use microscopic_traffic_simulator::{Direction, NodeRole, RampMeterConfig, SpawnerConfig};

    fn run_node_panel(role: &mut NodeRole) {
        let ctx = egui::Context::default();
        let mut selected_node = Some(0);
        let mut rect = Some(egui::Rect::from_min_max(
            egui::pos2(300.0, 200.0),
            egui::pos2(500.0, 420.0),
        ));
        let _ = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(1000.0, 800.0),
                )),
                time: Some(1.0),
                ..Default::default()
            },
            |ui| {
                draw(NodePanelInput {
                    ctx: ui.ctx(),
                    node_id: "n0",
                    node_pos: egui::pos2(100.0, 200.0),
                    role,
                    render_base_scale: 1.0,
                    cam_scale: 1.0,
                    cam_pan: egui::Vec2::ZERO,
                    selected_node: &mut selected_node,
                    node_panel_rect: &mut rect,
                });
            },
        );
    }

    #[test]
    fn draws_panel_for_each_node_role() {
        let mut roles = [
            NodeRole::Default,
            NodeRole::Spawner(SpawnerConfig::default()),
            NodeRole::Despawner,
            NodeRole::SpawnDespawner(SpawnerConfig {
                dynamic: true,
                ..Default::default()
            }),
            NodeRole::RampMeter(RampMeterConfig {
                direction: Some(Direction::Backward),
                min_rate_veh_min: 20.0,
                max_rate_veh_min: 10.0,
                ..Default::default()
            }),
        ];

        for role in &mut roles {
            run_node_panel(role);
        }
    }

    #[test]
    fn geometry_helpers_clamp_and_draw_dashes() {
        let rect = egui::Rect::from_min_max(egui::pos2(10.0, 20.0), egui::pos2(30.0, 50.0));

        assert_eq!(
            closest_point_on_rect(rect, egui::pos2(0.0, 100.0)),
            egui::pos2(10.0, 50.0)
        );
        assert_eq!(
            closest_point_on_rect(rect, egui::pos2(11.0, 30.0)),
            egui::pos2(10.0, 30.0)
        );
        assert_eq!(
            closest_point_on_rect(rect, egui::pos2(29.0, 30.0)),
            egui::pos2(30.0, 30.0)
        );
        assert_eq!(
            closest_point_on_rect(rect, egui::pos2(20.0, 21.0)),
            egui::pos2(20.0, 20.0)
        );
        assert_eq!(
            closest_point_on_rect(rect, egui::pos2(20.0, 49.0)),
            egui::pos2(20.0, 50.0)
        );

        let ctx = egui::Context::default();
        let _ = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(300.0, 300.0),
                )),
                time: Some(1.0),
                ..Default::default()
            },
            |ui| {
                let painter = ui.painter().clone();
                draw_dashed_line(
                    &painter,
                    egui::pos2(0.0, 0.0),
                    egui::pos2(0.5, 0.5),
                    4.0,
                    2.0,
                );
                draw_dashed_line(
                    &painter,
                    egui::pos2(0.0, 0.0),
                    egui::pos2(100.0, 0.0),
                    4.0,
                    2.0,
                );
            },
        );
    }
}
