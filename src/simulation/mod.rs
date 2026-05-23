//! Core traffic simulation code.

mod domain;
mod driver;
mod engine;
mod events;
mod lane_change;
mod network;
mod parallel;
mod routing;
mod spawning;

pub use domain::{
    Connection, Direction, FuelType, LARGE_GAP, NO_VEHICLE, Node, NodeRole, Point2,
    RampMeterConfig, SpawnerConfig, Vehicle, VehicleSpec,
};
pub use driver::{IDMParams, LaneChangeDriverParams};
pub use network::Network;

pub(crate) use domain::{
    ConnectionEndpoints, ConnectionIndex, ConnectionProperties, ConnectionSpec, LaneIndex,
    NodeIndex, Priority, RouteStep,
};
pub(crate) use driver::{IDMRanges, LaneChangeDriverRanges, random_idm_lane_change};
pub(crate) use engine::SimulationStep;
pub(crate) use events::SimulationEvent;
pub(crate) use lane_change::LaneChangeEvent;
pub(crate) use routing::sample_lognormal;
pub(crate) use spawning::{SpawnerState, tick_spawners};
