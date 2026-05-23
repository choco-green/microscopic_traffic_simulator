mod builders;
mod catalog;

pub(crate) use builders::empty;
pub(crate) use catalog::named;
pub use catalog::{SCENARIO_NAMES, ScenarioCategory, ScenarioDefinition, catalog, find};
