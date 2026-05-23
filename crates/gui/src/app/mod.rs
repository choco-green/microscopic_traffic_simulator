mod actions;
mod state;
mod stats;

use self::{state::AppUiState, stats::StatsDisplay};
use crate::rendering::{draw_network, handle_pan, handle_zoom, DrawView};
use crate::runtime::{EngineRuntime, TARGET_FRAME_DURATION};
use crate::ui;
use eframe::egui;
use microscopic_traffic_simulator::NodeRole;

pub(crate) struct TrafficApp {
    engine: EngineRuntime,
    ui: AppUiState,
}

impl TrafficApp {
    pub(crate) fn new(_cc: &eframe::CreationContext<'_>) -> Self {
        Self {
            engine: EngineRuntime::new(),
            ui: AppUiState::default(),
        }
    }
}

impl TrafficApp {
    fn draw_ui(&mut self, ui: &mut egui::Ui) {
        let mut snapshot = self.engine.snapshot();

        let mut edited_simulation_config = snapshot.simulation_config.clone();
        let mut edited_render_config = self.ui.render_config.clone();
        let mut edited_import_config = self.ui.import_config.clone();
        ui::config_panel::draw(
            ui,
            &mut edited_simulation_config,
            &mut edited_render_config,
            &mut edited_import_config,
        );
        if edited_simulation_config != snapshot.simulation_config {
            self.engine.set_simulation_config(edited_simulation_config);
            snapshot = self.engine.snapshot();
        }
        self.ui.render_config = edited_render_config;
        self.ui.import_config = edited_import_config;

        ui::debug_panel::draw(
            ui,
            &snapshot.network,
            &mut self.ui.debug_opts,
            &mut self.ui.selected_vehicle,
        );

        egui::CentralPanel::default().show_inside(ui, |ui| {
            let (ramp_meter_present, ramp_meter_enabled) = {
                let mut present = false;
                let mut all_enabled = true;
                for node in snapshot.network.nodes() {
                    if let NodeRole::RampMeter(cfg) = &node.role {
                        present = true;
                        all_enabled &= cfg.enabled;
                    }
                }
                (present, present && all_enabled)
            };

            let (spawner_present, spawners_dynamic) = {
                let mut present = false;
                let mut all_dynamic = true;
                for node in snapshot.network.nodes() {
                    if let NodeRole::Spawner(cfg) | NodeRole::SpawnDespawner(cfg) = &node.role {
                        present = true;
                        all_dynamic &= cfg.dynamic;
                    }
                }
                (present, present && all_dynamic)
            };

            let toolbar_output = ui::toolbar::draw(
                ui,
                &ui::toolbar::ToolbarState {
                    running: snapshot.running,
                    sim_dt: snapshot.sim_dt,
                    sim_speed: snapshot.sim_speed,
                    sim_time: snapshot.sim_time,
                    sim_step: snapshot.sim_step,
                    ramp_meter_present,
                    ramp_meter_enabled,
                    spawner_present,
                    spawners_dynamic,
                    analytics_recording: snapshot.analytics_recording,
                    aggregate_record_count: snapshot.aggregate_record_count,
                    vehicle_sample_count: snapshot.vehicle_sample_count,
                    lane_change_record_count: snapshot.lane_change_record_count,
                },
            );

            if toolbar_output.sim_dt != snapshot.sim_dt
                || toolbar_output.sim_speed != snapshot.sim_speed
            {
                self.engine
                    .set_playback(toolbar_output.sim_dt, toolbar_output.sim_speed);
            }
            self.handle_toolbar_actions(toolbar_output.actions, ui.ctx());
            snapshot = self.engine.snapshot();
            self.ui.render_cache.ensure_for(&snapshot.network);

            let stats_display = StatsDisplay::from_network(&snapshot.network);
            ui.horizontal(|ui| {
                ui.label(format!(
                    "Vehicles: {}  Connections: {}  Nodes: {}  |  Total CO₂: {:.2} kg",
                    stats_display.vehicles,
                    stats_display.connections,
                    stats_display.nodes,
                    stats_display.total_co2_kg,
                ));
                if let Some((msg, expiry)) = &self.ui.status_message {
                    if ui.ctx().input(|i| i.time) < *expiry {
                        ui.separator();
                        ui.label(msg);
                    } else {
                        self.ui.status_message = None;
                    }
                }
            });

            let resp = ui.allocate_response(ui.available_size(), egui::Sense::click_and_drag());
            let painter = ui.painter_at(resp.rect);
            handle_zoom(
                ui.ctx(),
                &resp,
                &mut self.ui.cam_scale,
                &mut self.ui.cam_pan,
            );
            handle_pan(&resp, &mut self.ui.cam_pan);

            if resp.clicked()
                && let Some(screen_pos) = resp.interact_pointer_pos()
            {
                let world_pos = (screen_pos - self.ui.cam_pan)
                    / (self.ui.cam_scale * self.ui.render_config.base_scale);
                if let Some(node_idx) =
                    ui::hit_test::find_node(&snapshot.network, &self.ui.render_config, world_pos)
                {
                    self.ui.selected_node = Some(node_idx);
                    self.ui.selected_vehicle = None;
                } else {
                    self.ui.selected_node = None;
                    self.ui.selected_vehicle = ui::hit_test::find_vehicle(
                        &self.ui.render_cache,
                        &snapshot.network,
                        &self.ui.render_config,
                        world_pos,
                    );
                }
            }

            draw_network(
                &self.ui.render_cache,
                &snapshot.network,
                &self.ui.debug_opts,
                DrawView::new(
                    &snapshot.simulation_config,
                    &self.ui.render_config,
                    &painter,
                    self.ui.cam_scale,
                    self.ui.cam_pan,
                ),
                self.ui.selected_vehicle,
                self.ui.selected_node,
            );
        });

        if let Some(node_idx) = self.ui.selected_node {
            if let Some(node) = snapshot.network.nodes().get(node_idx) {
                let mut role = node.role.clone();
                let original_role = role.clone();

                ui::node_panel::draw(ui::node_panel::NodePanelInput {
                    ctx: ui.ctx(),
                    node_id: &node.id,
                    node_pos: egui::Pos2::new(node.position.x, node.position.y),
                    role: &mut role,
                    render_base_scale: self.ui.render_config.base_scale,
                    cam_scale: self.ui.cam_scale,
                    cam_pan: self.ui.cam_pan,
                    selected_node: &mut self.ui.selected_node,
                    node_panel_rect: &mut self.ui.node_panel_rect,
                });

                if role != original_role {
                    self.engine.update_node_role(node_idx, role);
                }
            } else {
                self.ui.selected_node = None;
                self.ui.node_panel_rect = None;
            }
        } else {
            self.ui.node_panel_rect = None;
        }

        ui.ctx().request_repaint_after(TARGET_FRAME_DURATION);

        ui::shockwave_plot::draw(
            ui.ctx(),
            &mut self.ui.shockwave_plot,
            &self.engine,
            &snapshot.network,
        );
    }
}

impl eframe::App for TrafficApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        self.draw_ui(ui);
    }
}

#[cfg(test)]
mod tests {
    use super::TrafficApp;
    use crate::{app::state::AppUiState, runtime::EngineRuntime};
    use eframe::egui;

    #[test]
    fn draws_app_ui_pass_and_reconciles_invalid_selection() {
        let mut app = TrafficApp {
            engine: EngineRuntime::new(),
            ui: AppUiState::default(),
        };
        app.ui.selected_node = Some(usize::MAX);

        let ctx = egui::Context::default();
        let _ = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(1600.0, 1000.0),
                )),
                time: Some(1.0),
                ..Default::default()
            },
            |ui| app.draw_ui(ui),
        );

        assert_eq!(app.ui.selected_node, None);
        assert_eq!(app.ui.node_panel_rect, None);
    }
}
