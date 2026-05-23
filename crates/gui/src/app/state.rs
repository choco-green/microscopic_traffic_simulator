use crate::render_config::RenderConfig;
use crate::rendering::{DebugOptions, RenderNetworkCache};
use crate::ui;
use eframe::egui;
use microscopic_traffic_simulator::ImportConfig;

pub(super) struct AppUiState {
    pub(super) debug_opts: DebugOptions,
    pub(super) render_config: RenderConfig,
    pub(super) import_config: ImportConfig,
    pub(super) render_cache: RenderNetworkCache,
    pub(super) cam_scale: f32,
    pub(super) cam_pan: egui::Vec2,
    pub(super) status_message: Option<(String, f64)>,
    pub(super) selected_vehicle: Option<usize>,
    pub(super) selected_node: Option<usize>,
    pub(super) node_panel_rect: Option<egui::Rect>,
    pub(super) shockwave_plot: ui::shockwave_plot::ShockwavePlotState,
}

impl Default for AppUiState {
    fn default() -> Self {
        Self {
            debug_opts: DebugOptions::default(),
            render_config: RenderConfig::default(),
            import_config: ImportConfig::default(),
            render_cache: RenderNetworkCache::default(),
            cam_scale: 1.0,
            cam_pan: egui::Vec2::ZERO,
            status_message: None,
            selected_vehicle: None,
            selected_node: None,
            node_panel_rect: None,
            shockwave_plot: ui::shockwave_plot::ShockwavePlotState::default(),
        }
    }
}

impl AppUiState {
    pub(super) fn set_status(&mut self, msg: impl Into<String>, ctx: &egui::Context) {
        self.status_message = Some((msg.into(), ctx.input(|i| i.time) + 10.0));
    }

    pub(super) fn clear_selection(&mut self) {
        self.selected_vehicle = None;
        self.selected_node = None;
        self.node_panel_rect = None;
    }
}

#[cfg(test)]
mod tests {
    use super::AppUiState;
    use eframe::egui;

    #[test]
    fn status_messages_expire_after_ten_seconds_and_selection_clears() {
        let ctx = egui::Context::default();
        let mut state = AppUiState {
            selected_node: Some(1),
            selected_vehicle: Some(2),
            node_panel_rect: Some(egui::Rect::EVERYTHING),
            ..Default::default()
        };

        let _ = ctx.run_ui(
            egui::RawInput {
                time: Some(5.0),
                ..Default::default()
            },
            |ui| state.set_status("Saved", ui.ctx()),
        );
        assert_eq!(state.status_message.as_ref().unwrap().0, "Saved");
        assert_eq!(state.status_message.as_ref().unwrap().1, 15.0);

        state.clear_selection();
        assert_eq!(state.selected_node, None);
        assert_eq!(state.selected_vehicle, None);
        assert_eq!(state.node_panel_rect, None);
    }
}
