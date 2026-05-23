use super::lane_change::LaneChangeEvent;
use crate::simulation::domain::{Direction, NodeIndex};

#[derive(Clone)]
pub enum SimulationEvent {
    VehicleSpawned {
        count: u32,
    },
    VehicleExited {
        count: u32,
        emissions_g: f32,
    },
    LaneChangeExecuted(LaneChangeEvent),
    RampMeterReleased {
        node: NodeIndex,
        direction: Direction,
    },
}
