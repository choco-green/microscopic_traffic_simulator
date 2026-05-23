use super::builders;
use crate::config::SimulationConfig;
use crate::simulation::Network;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ScenarioCategory {
    Dissertation,
    Debug,
}

pub struct ScenarioDefinition {
    pub id: &'static str,
    pub label: &'static str,
    pub category: ScenarioCategory,
    pub aliases: &'static [&'static str],
    build: fn(&SimulationConfig) -> Network,
}

impl ScenarioDefinition {
    pub fn build(&self, config: &SimulationConfig) -> Network {
        (self.build)(config)
    }

    fn matches(&self, name: &str) -> bool {
        self.id == name || self.aliases.contains(&name)
    }
}

fn free_flow_70mph_scenario(_config: &SimulationConfig) -> Network {
    builders::free_flow_70mph()
}

fn free_flow_60mph_scenario(_config: &SimulationConfig) -> Network {
    builders::free_flow_60mph()
}

fn empty_scenario(_config: &SimulationConfig) -> Network {
    builders::empty()
}

fn three_to_two_merge_scenario(_config: &SimulationConfig) -> Network {
    builders::three_to_two_merge()
}

fn metering_benchmark_scenario(_config: &SimulationConfig) -> Network {
    builders::metering_benchmark(true)
}

fn metering_benchmark_unmetered_scenario(_config: &SimulationConfig) -> Network {
    builders::metering_benchmark(false)
}

pub const SCENARIO_CATALOG: &[ScenarioDefinition] = &[
    ScenarioDefinition {
        id: "free_flow",
        label: "Free Flow",
        category: ScenarioCategory::Dissertation,
        aliases: &["free-flow"],
        build: builders::free_flow,
    },
    ScenarioDefinition {
        id: "free_flow_70mph",
        label: "Free Flow 70 mph",
        category: ScenarioCategory::Dissertation,
        aliases: &["free-flow-70mph"],
        build: free_flow_70mph_scenario,
    },
    ScenarioDefinition {
        id: "free_flow_60mph",
        label: "Free Flow 60 mph",
        category: ScenarioCategory::Dissertation,
        aliases: &["free-flow-60mph"],
        build: free_flow_60mph_scenario,
    },
    ScenarioDefinition {
        id: "light_merge",
        label: "Light Merge",
        category: ScenarioCategory::Dissertation,
        aliases: &["light-merge"],
        build: builders::light_merge,
    },
    ScenarioDefinition {
        id: "demand_surge",
        label: "Demand Surge",
        category: ScenarioCategory::Dissertation,
        aliases: &["demand-surge"],
        build: builders::demand_surge,
    },
    ScenarioDefinition {
        id: "on_ramp_full",
        label: "On-Ramp Full",
        category: ScenarioCategory::Dissertation,
        aliases: &["on-ramp-full", "onramp_full"],
        build: builders::on_ramp_full,
    },
    ScenarioDefinition {
        id: "empty",
        label: "Empty",
        category: ScenarioCategory::Debug,
        aliases: &[],
        build: empty_scenario,
    },
    ScenarioDefinition {
        id: "metering_benchmark",
        label: "Metering Benchmark",
        category: ScenarioCategory::Debug,
        aliases: &[],
        build: metering_benchmark_scenario,
    },
    ScenarioDefinition {
        id: "metering_benchmark_unmetered",
        label: "Metering (Unmetered)",
        category: ScenarioCategory::Debug,
        aliases: &[],
        build: metering_benchmark_unmetered_scenario,
    },
    ScenarioDefinition {
        id: "multilane_overtaking",
        label: "Overtaking",
        category: ScenarioCategory::Debug,
        aliases: &["overtaking"],
        build: builders::multilane_overtaking,
    },
    ScenarioDefinition {
        id: "three_to_two_merge",
        label: "3 into 2 Merge",
        category: ScenarioCategory::Debug,
        aliases: &["3_into_2_merge"],
        build: three_to_two_merge_scenario,
    },
    ScenarioDefinition {
        id: "debug_simple_merge",
        label: "Simple Merge",
        category: ScenarioCategory::Debug,
        aliases: &["simple_merge"],
        build: builders::debug_simple_merge,
    },
];

pub const SCENARIO_NAMES: &[&str] = &[
    "free_flow",
    "free_flow_70mph",
    "free_flow_60mph",
    "light_merge",
    "demand_surge",
    "on_ramp_full",
    "empty",
    "metering_benchmark",
    "metering_benchmark_unmetered",
    "multilane_overtaking",
    "three_to_two_merge",
    "debug_simple_merge",
];

pub fn catalog() -> &'static [ScenarioDefinition] {
    SCENARIO_CATALOG
}

pub fn find(name: &str) -> Option<&'static ScenarioDefinition> {
    catalog().iter().find(|scenario| scenario.matches(name))
}

pub fn named(name: &str, config: &SimulationConfig) -> Option<Network> {
    find(name).map(|scenario| scenario.build(config))
}

#[cfg(test)]
mod tests {
    use super::catalog;
    use crate::config::SimulationConfig;

    #[test]
    fn catalog_scenarios_build_valid_networks() {
        let config = SimulationConfig::default();
        for scenario in catalog() {
            let network = scenario.build(&config);
            assert!(
                network.validate().is_ok(),
                "scenario `{}` produced an invalid network",
                scenario.id
            );
        }
    }
}
