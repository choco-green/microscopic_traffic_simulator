use crate::config::SimulationConfig;
use crate::io::{import_overpass_json_to_network, load_network_from_file};
use crate::scenarios;
use crate::simulation::Network;
use std::path::{Path, PathBuf};

/// Settings that affect map/network import.
#[derive(Debug, Clone, PartialEq)]
pub struct ImportConfig {
    /// Multiplier applied to imported map coordinates.
    pub scale: f64,
}

impl Default for ImportConfig {
    fn default() -> Self {
        Self { scale: 2.0 }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum NetworkSource {
    Scenario(String),
    SavedFile(PathBuf),
    OverpassFile(PathBuf),
}

impl NetworkSource {
    pub fn scenario(id: impl Into<String>) -> Self {
        Self::Scenario(id.into())
    }

    pub fn load(path: impl AsRef<Path>) -> Self {
        Self::SavedFile(path.as_ref().to_path_buf())
    }

    pub fn import(path: impl AsRef<Path>) -> Self {
        Self::OverpassFile(path.as_ref().to_path_buf())
    }
}

pub fn load_network_with_import_config(
    source: &NetworkSource,
    simulation: &SimulationConfig,
    import: &ImportConfig,
) -> Result<Network, String> {
    simulation.validate()?;
    let network = match source {
        NetworkSource::Scenario(name) => scenarios::named(name, simulation).ok_or_else(|| {
            format!(
                "Unknown scenario `{name}`. Available: {}",
                scenarios::SCENARIO_NAMES.join(", ")
            )
        }),
        NetworkSource::SavedFile(path) => load_network_from_file(path),
        NetworkSource::OverpassFile(path) => import_overpass_json_to_network(path, import),
    }?;
    network.validate()?;
    Ok(network)
}

#[cfg(test)]
mod tests {
    use super::{ImportConfig, NetworkSource, load_network_with_import_config};
    use crate::SimulationConfig;

    #[test]
    fn source_constructors_preserve_input_paths_and_names() {
        assert_eq!(
            NetworkSource::scenario("free_flow"),
            NetworkSource::Scenario(String::from("free_flow"))
        );
        assert_eq!(
            NetworkSource::load("saved.json"),
            NetworkSource::SavedFile(std::path::PathBuf::from("saved.json"))
        );
        assert_eq!(
            NetworkSource::import("map.json"),
            NetworkSource::OverpassFile(std::path::PathBuf::from("map.json"))
        );
    }

    #[test]
    fn loading_rejects_invalid_config_and_unknown_sources() {
        let mut invalid_config = SimulationConfig::default();
        invalid_config.analytics.sample_every_steps = 0;
        assert!(
            load_network_with_import_config(
                &NetworkSource::scenario("empty"),
                &invalid_config,
                &ImportConfig::default()
            )
            .unwrap_err()
            .contains("sample_every_steps")
        );

        let config = SimulationConfig::default();
        assert!(
            load_network_with_import_config(
                &NetworkSource::scenario("does-not-exist"),
                &config,
                &ImportConfig::default()
            )
            .unwrap_err()
            .contains("Unknown scenario")
        );
    }
}
