use super::{Direction, Point2};

/// Spawn settings stored on a node.
#[derive(Debug, Clone, PartialEq)]
pub struct SpawnerConfig {
    /// Whether this spawner is currently active.
    pub enabled: bool,
    /// When true, the configured spawn rate is derived from the network (e.g. Overpass imports).
    pub dynamic: bool,
    /// Target spawn rate in vehicles per minute.
    ///
    /// When `dynamic=true`, this acts as a cap on the auto-computed rate.
    pub spawn_rate: f32,
}

impl Default for SpawnerConfig {
    fn default() -> Self {
        Self {
            enabled: true,
            dynamic: false,
            spawn_rate: 10.0,
        }
    }
}

/// Ramp metering settings stored on a node.
///
/// Modelled as an ALINEA-style feedback controller that adjusts the release rate
/// based on downstream occupancy.
#[derive(Debug, Clone, PartialEq)]
pub struct RampMeterConfig {
    /// Whether this ramp meter is currently active.
    pub enabled: bool,
    /// Downstream detector occupancy setpoint (0.0–1.0).
    pub desired_occupancy: f32,
    /// Controller gain in `(veh/min) / occupancy`.
    pub gain: f32,
    /// Minimum release rate in vehicles per minute.
    pub min_rate_veh_min: f32,
    /// Maximum release rate in vehicles per minute.
    pub max_rate_veh_min: f32,
    /// Control update period in seconds.
    pub update_period_s: f32,
    /// Detector segment length in metres (starting at the merge downstream connection).
    pub detector_length_m: f32,
    /// Optional direction filter: `None` meters both, otherwise only the chosen direction.
    pub direction: Option<Direction>,
}

impl Default for RampMeterConfig {
    fn default() -> Self {
        Self {
            enabled: true,
            desired_occupancy: 0.25,
            gain: 30.0,
            min_rate_veh_min: 2.0,
            max_rate_veh_min: 20.0,
            update_period_s: 20.0,
            detector_length_m: 200.0,
            direction: None,
        }
    }
}

/// The behavior attached to a node.
#[derive(Debug, Clone, PartialEq, Default)]
pub enum NodeRole {
    /// A normal junction.
    #[default]
    Default,
    /// A node that spawns vehicles.
    Spawner(SpawnerConfig),
    /// A node that removes vehicles.
    Despawner,
    /// A node that both spawns and removes vehicles.
    SpawnDespawner(SpawnerConfig),
    /// A node that meters ramp flow (traffic signals).
    RampMeter(RampMeterConfig),
}

/// A point where connections meet.
#[derive(Debug, Clone)]
pub struct Node {
    /// Unique identifier for this node
    pub id: String,
    /// 2D position in simulation space (used for rendering and geometry)
    pub position: Point2,
    /// Functional role of this node in the simulation
    pub role: NodeRole,
}

impl Node {
    /// Creates a node with the default role.
    pub fn new(id: impl Into<String>, x: f32, y: f32) -> Self {
        Self {
            id: id.into(),
            position: Point2::new(x, y),
            role: NodeRole::Default,
        }
    }
}
