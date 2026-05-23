/// Toggles optional debug overlays.
#[derive(Debug, Clone, Default)]
pub struct DebugOptions {
    /// Draws each vehicle's effective lookahead line.
    pub draw_lookahead: bool,
    /// Colors vehicles by their current acceleration and braking.
    pub color_vehicles_by_acceleration: bool,
}
