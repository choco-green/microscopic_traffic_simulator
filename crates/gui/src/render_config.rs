/// Settings that affect rendering and hit-testing.
#[derive(Debug, Clone, PartialEq)]
pub struct RenderConfig {
    /// Drawn width of a lane in metres.
    pub lane_width: f32,
    /// Drawn width of a vehicle in metres.
    pub vehicle_width: f32,
    /// Global multiplier on rendered sizes.
    pub base_scale: f32,
    /// Radius used to render nodes.
    pub node_radius: f32,
}

impl Default for RenderConfig {
    fn default() -> Self {
        Self {
            lane_width: 3.65,
            vehicle_width: 1.9,
            base_scale: 2.5,
            node_radius: 3.0,
        }
    }
}
