use crate::runtime::EngineRuntime;
use eframe::egui;
use microscopic_traffic_simulator::{Connection, Direction, Network};
use std::collections::HashMap;
use std::time::Duration;

const MAX_TRAJECTORY_TIME_GAP_S: f32 = 2.0;

pub struct ShockwavePlotState {
    pub open: bool,

    selected_connection_id: Option<String>,
    direction_filter: DirectionFilter,
    lane_filter: Option<u8>,
    history_window_s: f32,
    refresh_period_s: f32,

    last_refresh_ui_time_s: f64,
    last_sim_time_s: f32,

    last_processed_sample_index: usize,
    last_total_vehicle_sample_count: usize,
    last_record_vehicle_samples_enabled: bool,

    segments: Vec<TrajectorySegment>,
    last_points: HashMap<String, LastPoint>,
}

impl Default for ShockwavePlotState {
    fn default() -> Self {
        Self {
            open: false,
            selected_connection_id: None,
            direction_filter: DirectionFilter::Forward,
            lane_filter: None,
            history_window_s: 120.0,
            refresh_period_s: 0.5,
            last_refresh_ui_time_s: 0.0,
            last_sim_time_s: 0.0,
            last_processed_sample_index: 0,
            last_total_vehicle_sample_count: 0,
            last_record_vehicle_samples_enabled: true,
            segments: Vec::new(),
            last_points: HashMap::new(),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
enum DirectionFilter {
    #[default]
    Forward,
    Backward,
}

struct TrajectorySegment {
    t0: f32,
    s0: f32,
    t1: f32,
    s1: f32,
}

#[derive(Clone, Copy)]
struct LastPoint {
    time_s: f32,
    displacement_m: f32,
}

#[derive(Clone)]
struct FilteredSample {
    sim_time_s: f32,
    vehicle_id: String,
    displacement_m: f32,
}

pub fn draw(
    ctx: &egui::Context,
    state: &mut ShockwavePlotState,
    engine: &EngineRuntime,
    network: &Network,
) {
    if !state.open {
        return;
    }

    let mut window_open = state.open;
    egui::Window::new("Time–Space (Shockwave) Plot")
        .open(&mut window_open)
        .resizable(true)
        .show(ctx, |ui| {
            if state.history_window_s <= 0.0 || !state.history_window_s.is_finite() {
                state.history_window_s = 120.0;
            }
            if state.refresh_period_s <= 0.0 || !state.refresh_period_s.is_finite() {
                state.refresh_period_s = 0.5;
            }

            ensure_defaults(state, network);

            let Some(connection) =
                selected_connection(network, state.selected_connection_id.as_deref())
            else {
                ui.label("No connections available.");
                return;
            };

            let old_key = CacheKey::from_state(state);

            ui.horizontal(|ui| {
                ui.label("Connection:");
                egui::ComboBox::from_id_salt("shockwave_connection")
                    .selected_text(connection.id.as_str())
                    .show_ui(ui, |ui| {
                        for conn in network.connections() {
                            ui.selectable_value(
                                &mut state.selected_connection_id,
                                Some(conn.id.clone()),
                                conn.id.as_str(),
                            );
                        }
                    });

                ui.separator();

                ui.label("Direction:");
                egui::ComboBox::from_id_salt("shockwave_direction")
                    .selected_text(match state.direction_filter {
                        DirectionFilter::Forward => "Forward",
                        DirectionFilter::Backward => "Backward",
                    })
                    .show_ui(ui, |ui| {
                        ui.selectable_value(
                            &mut state.direction_filter,
                            DirectionFilter::Forward,
                            "Forward",
                        );
                        ui.selectable_value(
                            &mut state.direction_filter,
                            DirectionFilter::Backward,
                            "Backward",
                        );
                    });

                ui.separator();

                ui.label("Lane:");
                let lane_count = lane_count_for_filter(connection, state.direction_filter);
                let selected_lane_text = match state.lane_filter {
                    None => "All".to_string(),
                    Some(lane) => format!("{lane}"),
                };

                egui::ComboBox::from_id_salt("shockwave_lane")
                    .selected_text(selected_lane_text)
                    .show_ui(ui, |ui| {
                        ui.selectable_value(&mut state.lane_filter, None, "All");
                        for lane in 0..lane_count {
                            ui.selectable_value(
                                &mut state.lane_filter,
                                Some(lane),
                                format!("{lane}"),
                            );
                        }
                    });

                if let Some(lane) = state.lane_filter
                    && lane >= lane_count
                {
                    state.lane_filter = None;
                }
            });

            ui.horizontal(|ui| {
                ui.add(
                    egui::DragValue::new(&mut state.history_window_s)
                        .speed(5.0)
                        .range(1.0..=10_000.0)
                        .suffix(" s")
                        .prefix("History: "),
                );
            });

            ui.horizontal(|ui| {
                ui.add(
                    egui::DragValue::new(&mut state.refresh_period_s)
                        .speed(0.05)
                        .range(0.05..=10.0)
                        .suffix(" s")
                        .prefix("Auto refresh every: "),
                );
            });

            let new_key = CacheKey::from_state(state);
            reset_if_cache_key_changed(state, &old_key, &new_key);

            let Some(connection) =
                selected_connection(network, state.selected_connection_id.as_deref())
            else {
                ui.label("No connections available.");
                return;
            };

            let should_refresh = should_auto_refresh(ctx, state);
            ctx.request_repaint_after(Duration::from_secs_f32(state.refresh_period_s));

            if should_refresh {
                state.last_refresh_ui_time_s = ctx.input(|i| i.time);

                let readout = read_engine_readout(engine, state, connection.id.as_str());
                if readout.len_shrank {
                    state.reset_caches();
                }

                state.last_processed_sample_index = readout.new_processed_index;
                state.last_total_vehicle_sample_count = readout.total_vehicle_samples;
                state.last_record_vehicle_samples_enabled = readout.record_vehicle_samples_enabled;
                state.last_sim_time_s = readout.sim_time_s;

                ingest_samples(state, &readout.samples);

                prune_history(state, readout.sim_time_s.max(0.0), state.history_window_s);
            }

            if !state.last_record_vehicle_samples_enabled
                || state.last_total_vehicle_sample_count == 0
            {
                ui.separator();
                ui.label("Enable vehicle snapshot recording and press Record.");
            }

            ui.separator();
            let plot_size = ui.available_size();
            if plot_size.x < 8.0 || plot_size.y < 8.0 {
                return;
            }
            let (rect, _resp) = ui.allocate_exact_size(plot_size, egui::Sense::hover());
            draw_plot(ui, state, rect, connection);
        });

    state.open = window_open;
}

#[derive(Clone, PartialEq)]
struct CacheKey {
    connection_id: Option<String>,
    direction_filter: DirectionFilter,
    lane_filter: Option<u8>,
}

impl CacheKey {
    fn from_state(state: &ShockwavePlotState) -> Self {
        Self {
            connection_id: state.selected_connection_id.clone(),
            direction_filter: state.direction_filter,
            lane_filter: state.lane_filter,
        }
    }
}

struct EngineReadout {
    sim_time_s: f32,
    record_vehicle_samples_enabled: bool,
    total_vehicle_samples: usize,
    len_shrank: bool,
    new_processed_index: usize,
    samples: Vec<FilteredSample>,
}

fn reset_if_cache_key_changed(
    state: &mut ShockwavePlotState,
    old_key: &CacheKey,
    new_key: &CacheKey,
) {
    if old_key != new_key {
        state.reset_caches();
    }
}

fn ensure_defaults(state: &mut ShockwavePlotState, network: &Network) {
    if state
        .selected_connection_id
        .as_deref()
        .is_some_and(|id| network.connections().iter().any(|conn| conn.id == id))
    {
        return;
    }
    state.selected_connection_id = network.connections().first().map(|c| c.id.clone());
    state.reset_caches();
}

fn selected_connection<'a>(
    network: &'a Network,
    selected_id: Option<&str>,
) -> Option<&'a Connection> {
    match selected_id {
        Some(id) => network.connections().iter().find(|c| c.id == id),
        None => network.connections().first(),
    }
}

fn lane_count_for_filter(connection: &Connection, filter: DirectionFilter) -> u8 {
    match filter {
        DirectionFilter::Forward => connection.lanes(Direction::Forward),
        DirectionFilter::Backward => connection.lanes(Direction::Backward),
    }
}

fn should_auto_refresh(ctx: &egui::Context, state: &ShockwavePlotState) -> bool {
    let now = ctx.input(|i| i.time);
    now - state.last_refresh_ui_time_s >= state.refresh_period_s as f64
}

fn read_engine_readout(
    engine: &EngineRuntime,
    plot: &ShockwavePlotState,
    selected_connection_id: &str,
) -> EngineReadout {
    let direction_filter = plot.direction_filter;
    let lane_filter = plot.lane_filter;
    let readout = engine.vehicle_sample_readout(plot.last_processed_sample_index);

    let mut samples = Vec::new();
    for record in &readout.samples {
        if record.connection_id != selected_connection_id {
            continue;
        }
        if !direction_matches(direction_filter, record.direction) {
            continue;
        }
        if let Some(lane) = lane_filter
            && record.lane != lane
        {
            continue;
        }

        samples.push(FilteredSample {
            sim_time_s: record.sim_time_s,
            vehicle_id: record.vehicle_id.clone(),
            displacement_m: record.displacement_m,
        });
    }

    EngineReadout {
        sim_time_s: readout.sim_time_s,
        record_vehicle_samples_enabled: readout.record_vehicle_samples_enabled,
        total_vehicle_samples: readout.total_vehicle_samples,
        len_shrank: readout.len_shrank,
        new_processed_index: readout.new_processed_index,
        samples,
    }
}

fn direction_matches(filter: DirectionFilter, direction: Direction) -> bool {
    match filter {
        DirectionFilter::Forward => direction == Direction::Forward,
        DirectionFilter::Backward => direction == Direction::Backward,
    }
}

fn ingest_samples(state: &mut ShockwavePlotState, samples: &[FilteredSample]) {
    for sample in samples {
        update_trajectories(state, sample);
    }
}

fn update_trajectories(state: &mut ShockwavePlotState, sample: &FilteredSample) {
    if !sample.sim_time_s.is_finite() || !sample.displacement_m.is_finite() {
        return;
    }
    let now = LastPoint {
        time_s: sample.sim_time_s,
        displacement_m: sample.displacement_m,
    };

    if let Some(prev) = state.last_points.get(sample.vehicle_id.as_str()).copied()
        && should_stitch(prev.time_s, now.time_s)
    {
        state.segments.push(TrajectorySegment {
            t0: prev.time_s,
            s0: prev.displacement_m,
            t1: now.time_s,
            s1: now.displacement_m,
        });
    }

    state.last_points.insert(sample.vehicle_id.clone(), now);
}

fn should_stitch(prev_t: f32, next_t: f32) -> bool {
    next_t.is_finite()
        && prev_t.is_finite()
        && next_t > prev_t
        && (next_t - prev_t) <= MAX_TRAJECTORY_TIME_GAP_S
}

fn prune_history(state: &mut ShockwavePlotState, sim_time_s: f32, history_window_s: f32) -> bool {
    let cutoff = (sim_time_s - history_window_s.max(0.0)).max(0.0);
    let mut removed = false;

    let before_seg = state.segments.len();
    state.segments.retain(|seg| seg.t1 >= cutoff);
    removed |= state.segments.len() != before_seg;

    let before_last = state.last_points.len();
    state.last_points.retain(|_, p| p.time_s >= cutoff);
    removed |= state.last_points.len() != before_last;

    removed
}

fn draw_plot(ui: &egui::Ui, state: &ShockwavePlotState, rect: egui::Rect, connection: &Connection) {
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, 0.0, egui::Color32::WHITE);

    let t_max = if state.last_sim_time_s.is_finite() {
        state.last_sim_time_s.max(0.0)
    } else {
        state.segments.last().map(|seg| seg.t1).unwrap_or(0.0)
    };
    let t_min = (t_max - state.history_window_s.max(0.0)).max(0.0);
    let t_span = (t_max - t_min).max(1e-3);

    if !state.segments.is_empty() {
        let length = connection.length.max(1e-3);
        let stroke = egui::Stroke::new(1.0, egui::Color32::from_black_alpha(40));
        for seg in &state.segments {
            if !seg.t0.is_finite()
                || !seg.t1.is_finite()
                || !seg.s0.is_finite()
                || !seg.s1.is_finite()
                || seg.t1 <= seg.t0
            {
                continue;
            }

            if seg.t1 <= t_min || seg.t0 >= t_max {
                continue;
            }

            let mut t0 = seg.t0;
            let mut s0 = seg.s0;
            let mut t1 = seg.t1;
            let mut s1 = seg.s1;

            if t0 < t_min {
                let denom = (t1 - t0).abs();
                if denom > 1e-6 {
                    let alpha = ((t_min - t0) / (t1 - t0)).clamp(0.0, 1.0);
                    s0 = s0 + alpha * (s1 - s0);
                }
                t0 = t_min;
            }

            if t1 > t_max {
                let denom = (t1 - t0).abs();
                if denom > 1e-6 {
                    let alpha = ((t_max - t0) / (t1 - t0)).clamp(0.0, 1.0);
                    s1 = s0 + alpha * (s1 - s0);
                }
                t1 = t_max;
            }

            if t1.partial_cmp(&t0) != Some(std::cmp::Ordering::Greater) {
                continue;
            }

            let x0 = rect.left() + ((t0 - t_min) / t_span).clamp(0.0, 1.0) * rect.width();
            let x1 = rect.left() + ((t1 - t_min) / t_span).clamp(0.0, 1.0) * rect.width();
            let y0 = rect.bottom() - (s0 / length).clamp(0.0, 1.0) * rect.height();
            let y1 = rect.bottom() - (s1 / length).clamp(0.0, 1.0) * rect.height();

            if !x0.is_finite() || !x1.is_finite() || !y0.is_finite() || !y1.is_finite() {
                continue;
            }

            painter.line_segment([egui::Pos2::new(x0, y0), egui::Pos2::new(x1, y1)], stroke);
        }
    }

    painter.rect_stroke(
        rect,
        0.0,
        egui::Stroke::new(1.0, egui::Color32::BLACK),
        egui::StrokeKind::Inside,
    );

    if !state.segments.is_empty() {
        let label = format!("{} | t={:.1}–{:.1}s", connection.id, t_min, t_max);
        painter.text(
            rect.left_top() + egui::Vec2::new(6.0, 6.0),
            egui::Align2::LEFT_TOP,
            label,
            egui::FontId::proportional(12.0),
            egui::Color32::BLACK,
        );
    } else {
        painter.text(
            rect.center(),
            egui::Align2::CENTER_CENTER,
            "No data (press Record)",
            egui::FontId::proportional(14.0),
            egui::Color32::BLACK,
        );
    }
}

impl ShockwavePlotState {
    fn reset_caches(&mut self) {
        self.last_processed_sample_index = 0;
        self.segments.clear();
        self.last_points.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::{
        ingest_samples, reset_if_cache_key_changed, should_stitch, CacheKey, FilteredSample,
        ShockwavePlotState,
    };

    #[test]
    fn ingests_trajectory_segments_for_consecutive_samples() {
        let mut state = ShockwavePlotState::default();

        let samples = vec![
            FilteredSample {
                sim_time_s: 1.0,
                vehicle_id: String::from("v1"),
                displacement_m: 5.0,
            },
            FilteredSample {
                sim_time_s: 2.0,
                vehicle_id: String::from("v1"),
                displacement_m: 8.0,
            },
        ];

        ingest_samples(&mut state, &samples);

        assert_eq!(state.segments.len(), 1);
        assert!((state.segments[0].t0 - 1.0).abs() < 1e-6);
        assert!((state.segments[0].t1 - 2.0).abs() < 1e-6);
        assert!((state.segments[0].s0 - 5.0).abs() < 1e-6);
        assert!((state.segments[0].s1 - 8.0).abs() < 1e-6);
    }

    #[test]
    fn trajectory_stitching_respects_time_gap() {
        assert!(should_stitch(0.0, 1.0));
        assert!(!should_stitch(0.0, 3.1));
        assert!(!should_stitch(2.0, 2.0));
        assert!(!should_stitch(2.0, -1.0));
    }

    #[test]
    fn cache_key_change_resets_caches_and_index() {
        let mut state = ShockwavePlotState {
            last_processed_sample_index: 123,
            ..Default::default()
        };
        state.segments.push(super::TrajectorySegment {
            t0: 0.0,
            s0: 0.0,
            t1: 1.0,
            s1: 1.0,
        });
        state.last_points.insert(
            String::from("v"),
            super::LastPoint {
                time_s: 1.0,
                displacement_m: 1.0,
            },
        );

        let old_key = CacheKey::from_state(&state);
        state.lane_filter = Some(1);
        let new_key = CacheKey::from_state(&state);
        reset_if_cache_key_changed(&mut state, &old_key, &new_key);

        assert_eq!(state.last_processed_sample_index, 0);
        assert!(state.segments.is_empty());
        assert!(state.last_points.is_empty());
    }
}
