use super::TrafficApp;
use crate::ui::toolbar::ToolbarAction;
use eframe::egui;
use microscopic_traffic_simulator::{find_scenario, NetworkSource};

impl TrafficApp {
    pub(super) fn handle_toolbar_actions(
        &mut self,
        actions: Vec<ToolbarAction>,
        ctx: &egui::Context,
    ) {
        for action in actions {
            match action {
                ToolbarAction::Step => {
                    self.engine.step_once();
                }
                ToolbarAction::ToggleRun => {
                    self.engine.toggle_running();
                }
                ToolbarAction::ToggleShockwavePlot => {
                    self.ui.shockwave_plot.open = !self.ui.shockwave_plot.open;
                }
                ToolbarAction::SetRampMeters(enabled) => {
                    self.engine.set_ramp_meters_enabled(enabled);
                    self.ui.set_status(
                        if enabled {
                            "Ramp metering enabled"
                        } else {
                            "Ramp metering disabled"
                        },
                        ctx,
                    );
                }
                ToolbarAction::SetSpawnersDynamic(dynamic) => {
                    self.engine.set_spawners_dynamic(dynamic);
                    self.ui.set_status(
                        if dynamic {
                            "Dynamic spawners enabled"
                        } else {
                            "Dynamic spawners disabled"
                        },
                        ctx,
                    );
                }
                ToolbarAction::Save(path) => match self.engine.save_network(&path) {
                    Ok(()) => self.ui.set_status("Saved successfully", ctx),
                    Err(err) => self.ui.set_status(format!("Save failed: {err}"), ctx),
                },
                ToolbarAction::Load(path) => self.replace_network_from_source(
                    ctx,
                    NetworkSource::load(&path),
                    "Loaded successfully",
                ),
                ToolbarAction::Import(path) => self.replace_network_from_source(
                    ctx,
                    NetworkSource::import(&path),
                    "Imported successfully",
                ),
                ToolbarAction::ExportVehicles(path) => match self.engine.export_vehicles(&path) {
                    Ok(vehicle_count) => self
                        .ui
                        .set_status(format!("Exported {vehicle_count} vehicles"), ctx),
                    Err(err) => self.ui.set_status(format!("Export failed: {err}"), ctx),
                },
                ToolbarAction::ToggleRecord => {
                    let status = self.engine.toggle_analytics_recording();
                    self.ui.set_status(
                        if status.recording {
                            String::from("Recording started")
                        } else {
                            format!(
                                "Recording stopped (agg {}, veh {}, lc {})",
                                status.aggregate_record_count,
                                status.vehicle_sample_count,
                                status.lane_change_record_count
                            )
                        },
                        ctx,
                    );
                }
                ToolbarAction::ExportAnalytics(path) => {
                    match self.engine.export_analytics_bundle(&path) {
                        Ok(result) => self.ui.set_status(
                            format!(
                                "Exported {} analytics files (agg {}, veh {}, lc {})",
                                result.files_written,
                                result.aggregate_rows,
                                result.vehicle_rows,
                                result.lane_change_rows
                            ),
                            ctx,
                        ),
                        Err(err) => self.ui.set_status(format!("Export failed: {err}"), ctx),
                    }
                }
                ToolbarAction::ExportStats(path) => {
                    match self.engine.export_aggregate_records(&path) {
                        Ok(row_count) => self
                            .ui
                            .set_status(format!("Exported {row_count} rows"), ctx),
                        Err(err) => self.ui.set_status(format!("Export failed: {err}"), ctx),
                    }
                }
                ToolbarAction::ClearStats => {
                    self.engine.clear_analytics();
                    self.ui.set_status("Analytics cleared", ctx);
                }
                ToolbarAction::LoadScenario(id) => {
                    let label = find_scenario(id)
                        .map(|scenario| scenario.label)
                        .unwrap_or(id);
                    self.replace_network_from_source(
                        ctx,
                        NetworkSource::scenario(id),
                        format!("Loaded {label} scenario"),
                    );
                }
            }
        }
    }

    fn replace_network_from_source(
        &mut self,
        ctx: &egui::Context,
        source: NetworkSource,
        success_status: impl Into<String>,
    ) {
        match self
            .engine
            .replace_network_from_source(&self.ui.import_config, &source)
        {
            Ok(()) => {
                self.ui.render_cache.invalidate();
                self.ui.clear_selection();
                self.ui.set_status(success_status.into(), ctx);
            }
            Err(err) => self.ui.set_status(format!("Load failed: {err}"), ctx),
        }
    }
}
