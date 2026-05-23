use eframe::egui;
use microscopic_traffic_simulator::{scenario_catalog, ScenarioCategory};
use std::path::PathBuf;

pub struct ToolbarState {
    pub running: bool,
    pub sim_dt: f32,
    pub sim_speed: f32,
    pub sim_time: f32,
    pub sim_step: u64,
    pub ramp_meter_present: bool,
    pub ramp_meter_enabled: bool,
    pub spawner_present: bool,
    pub spawners_dynamic: bool,
    pub analytics_recording: bool,
    pub aggregate_record_count: usize,
    pub vehicle_sample_count: usize,
    pub lane_change_record_count: usize,
}

pub struct ToolbarOutput {
    pub sim_dt: f32,
    pub sim_speed: f32,
    pub actions: Vec<ToolbarAction>,
}

pub enum ToolbarAction {
    Step,
    ToggleRun,
    ToggleShockwavePlot,
    SetRampMeters(bool),
    SetSpawnersDynamic(bool),
    Save(PathBuf),
    Load(PathBuf),
    Import(PathBuf),
    ExportVehicles(PathBuf),
    ToggleRecord,
    ExportAnalytics(PathBuf),
    ExportStats(PathBuf),
    ClearStats,
    LoadScenario(&'static str),
}

pub fn draw(ui: &mut egui::Ui, state: &ToolbarState) -> ToolbarOutput {
    let mut sim_dt = state.sim_dt;
    let mut sim_speed = state.sim_speed;
    let mut actions = Vec::new();
    let has_analytics = state.aggregate_record_count > 0
        || state.vehicle_sample_count > 0
        || state.lane_change_record_count > 0;

    ui.vertical(|ui| {
        ui.horizontal(|ui| {
            ui.strong("Simulation");

            if ui.button("Step").clicked() {
                actions.push(ToolbarAction::Step);
            }

            let label = if state.running { "Stop" } else { "Run" };
            if ui.button(label).clicked() {
                actions.push(ToolbarAction::ToggleRun);
            }

            ui.add(egui::Slider::new(&mut sim_dt, 0.01..=1.0).text("dt (s)"));
            ui.add(egui::Slider::new(&mut sim_speed, 0.1..=100.0).text("speed (×)"));
        });

        if state.ramp_meter_present || state.spawner_present {
            ui.horizontal(|ui| {
                ui.strong("Options");

                if state.ramp_meter_present {
                    let mut enabled = state.ramp_meter_enabled;
                    if ui.checkbox(&mut enabled, "Ramp metering").changed() {
                        actions.push(ToolbarAction::SetRampMeters(enabled));
                    }
                }

                if state.spawner_present {
                    let mut dynamic = state.spawners_dynamic;
                    if ui.checkbox(&mut dynamic, "Dynamic spawners").changed() {
                        actions.push(ToolbarAction::SetSpawnersDynamic(dynamic));
                    }
                }
            });
        }

        ui.horizontal_wrapped(|ui| {
            ui.strong("Files");

            if ui.button("Save").clicked()
                && let Some(path) = json_dialog(true, Some("scenario.json"))
            {
                actions.push(ToolbarAction::Save(path));
            }
            if ui.button("Load").clicked()
                && let Some(path) = json_dialog(false, None)
            {
                actions.push(ToolbarAction::Load(path));
            }
            if ui.button("Import from File").clicked()
                && let Some(path) = json_dialog(false, None)
            {
                actions.push(ToolbarAction::Import(path));
            }

            ui.separator();

            ui.strong("Export");

            if ui.button("Export Vehicles").clicked()
                && let Some(path) = csv_dialog(true, Some("vehicles.csv"))
            {
                actions.push(ToolbarAction::ExportVehicles(path));
            }

            let record_label = if state.analytics_recording {
                "Stop Recording"
            } else {
                "Record"
            };
            if ui.button(record_label).clicked() {
                actions.push(ToolbarAction::ToggleRecord);
            }

            if has_analytics
                && ui.button("Export Analytics").clicked()
                && let Some(path) = analytics_dialog()
            {
                actions.push(ToolbarAction::ExportAnalytics(path));
            }

            if state.aggregate_record_count > 0
                && ui.button("Export Stats").clicked()
                && let Some(path) = csv_dialog(true, Some("stats.csv"))
            {
                actions.push(ToolbarAction::ExportStats(path));
            }

            if has_analytics && ui.button("Clear Analytics").clicked() {
                actions.push(ToolbarAction::ClearStats);
            }

            if ui.button("Shockwave Plot").clicked() {
                actions.push(ToolbarAction::ToggleShockwavePlot);
            }
        });

        draw_scenario_group(
            ui,
            "Scenarios",
            ScenarioCategory::Dissertation,
            &mut actions,
        );
        draw_scenario_group(ui, "Debug", ScenarioCategory::Debug, &mut actions);

        ui.horizontal_wrapped(|ui| {
            ui.strong("Status");
            ui.label(format!("t = {:.1}s", state.sim_time));
            ui.label(format!("step = {}", state.sim_step));
            if has_analytics {
                ui.label(format!(
                    "agg {} | veh {} | lc {}",
                    state.aggregate_record_count,
                    state.vehicle_sample_count,
                    state.lane_change_record_count
                ));
            }
        });
        ui.separator();
    });

    ToolbarOutput {
        sim_dt,
        sim_speed,
        actions,
    }
}

fn draw_scenario_group(
    ui: &mut egui::Ui,
    title: &str,
    category: ScenarioCategory,
    actions: &mut Vec<ToolbarAction>,
) {
    ui.horizontal_wrapped(|ui| {
        ui.strong(title);
        for scenario in scenario_catalog()
            .iter()
            .filter(|scenario| scenario.category == category)
        {
            if ui.button(scenario.label).clicked() {
                actions.push(ToolbarAction::LoadScenario(scenario.id));
            }
        }
    });
}

fn analytics_dialog() -> Option<PathBuf> {
    rfd::FileDialog::new()
        .add_filter("CSV", &["csv"])
        .set_file_name("analytics.csv")
        .save_file()
}

fn csv_dialog(save_mode: bool, default_name: Option<&str>) -> Option<PathBuf> {
    let mut dialog = rfd::FileDialog::new().add_filter("CSV", &["csv"]);
    if let Some(name) = default_name {
        dialog = dialog.set_file_name(name);
    }
    if save_mode {
        dialog.save_file()
    } else {
        dialog.pick_file()
    }
}

fn json_dialog(save_mode: bool, default_name: Option<&str>) -> Option<PathBuf> {
    let mut dialog = rfd::FileDialog::new().add_filter("JSON", &["json"]);
    if let Some(name) = default_name {
        dialog = dialog.set_file_name(name);
    }
    if save_mode {
        dialog.save_file()
    } else {
        dialog.pick_file()
    }
}

#[cfg(test)]
mod tests {
    use super::{draw, draw_scenario_group, ToolbarAction, ToolbarState};
    use eframe::egui;
    use microscopic_traffic_simulator::ScenarioCategory;

    fn run_toolbar(state: ToolbarState) {
        let ctx = egui::Context::default();
        let _ = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(1400.0, 900.0),
                )),
                time: Some(1.0),
                ..Default::default()
            },
            |ui| {
                let output = draw(ui, &state);
                assert_eq!(output.sim_dt, state.sim_dt);
                assert_eq!(output.sim_speed, state.sim_speed);
            },
        );
    }

    #[test]
    fn draws_toolbar_for_running_recording_and_available_options() {
        run_toolbar(ToolbarState {
            running: true,
            sim_dt: 0.25,
            sim_speed: 4.0,
            sim_time: 12.5,
            sim_step: 50,
            ramp_meter_present: true,
            ramp_meter_enabled: true,
            spawner_present: true,
            spawners_dynamic: true,
            analytics_recording: true,
            aggregate_record_count: 3,
            vehicle_sample_count: 4,
            lane_change_record_count: 5,
        });

        run_toolbar(ToolbarState {
            running: false,
            sim_dt: 0.1,
            sim_speed: 1.0,
            sim_time: 0.0,
            sim_step: 0,
            ramp_meter_present: false,
            ramp_meter_enabled: false,
            spawner_present: false,
            spawners_dynamic: false,
            analytics_recording: false,
            aggregate_record_count: 0,
            vehicle_sample_count: 0,
            lane_change_record_count: 0,
        });
    }

    #[test]
    fn scenario_groups_emit_buttons_for_each_category() {
        let ctx = egui::Context::default();
        let _ = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(900.0, 500.0),
                )),
                time: Some(1.0),
                ..Default::default()
            },
            |ui| {
                let mut actions = Vec::<ToolbarAction>::new();
                draw_scenario_group(
                    ui,
                    "Scenarios",
                    ScenarioCategory::Dissertation,
                    &mut actions,
                );
                draw_scenario_group(ui, "Debug", ScenarioCategory::Debug, &mut actions);
                assert!(actions.is_empty());
            },
        );
    }
}
