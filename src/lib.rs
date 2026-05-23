//! Shared core used by the CLI and GUI applications.
//! Product-specific runtime and presentation workflows live in those crates.

mod analytics;
mod config;
mod io;
mod network_source;
mod scenarios;
mod session;
mod simulation;

pub use config::SimulationConfig;
pub use io::{
    AnalyticsExportResult, export_aggregate_csv, export_analytics_csv_bundle, export_vehicles_csv,
    save_network_to_file,
};
pub use network_source::{ImportConfig, NetworkSource, load_network_with_import_config};
pub use scenarios::{
    SCENARIO_NAMES, ScenarioCategory, ScenarioDefinition, catalog as scenario_catalog,
    find as find_scenario,
};
pub use session::{SimulationSession, SimulationSessionSnapshot};
pub use simulation::{
    Connection, Direction, FuelType, IDMParams, LARGE_GAP, LaneChangeDriverParams, NO_VEHICLE,
    Network, Node, NodeRole, Point2, RampMeterConfig, SpawnerConfig, Vehicle, VehicleSpec,
};
