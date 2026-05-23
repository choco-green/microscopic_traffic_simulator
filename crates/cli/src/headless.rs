use microscopic_traffic_simulator::{
    ImportConfig, NetworkSource, SCENARIO_NAMES, SimulationConfig, SimulationSession,
    export_analytics_csv_bundle, export_vehicles_csv, load_network_with_import_config,
    save_network_to_file,
};
use std::path::PathBuf;

#[derive(Debug, Clone, PartialEq)]
struct HeadlessRunRequest {
    source: NetworkSource,
    run: HeadlessRunConfig,
    outputs: HeadlessOutputConfig,
    overrides: HeadlessOverrides,
}

#[derive(Debug, Clone, PartialEq)]
struct HeadlessRunConfig {
    steps: u64,
    dt: f32,
}

#[derive(Debug, Clone, PartialEq)]
struct HeadlessOutputConfig {
    analytics_prefix: PathBuf,
    export_vehicles: Option<PathBuf>,
    save_final_network: Option<PathBuf>,
}

#[derive(Debug, Clone, Default, PartialEq)]
struct HeadlessOverrides {
    seed: Option<u64>,
    ramp_meter_enabled: Option<bool>,
    demand_multiplier: Option<f32>,
    sample_every_steps: Option<u32>,
}

#[derive(Debug, Clone, PartialEq)]
struct HeadlessRunSummary {
    steps: u64,
    sim_time_s: f32,
    active_vehicles: usize,
    analytics_files: usize,
    aggregate_rows: usize,
    vehicle_rows: usize,
    lane_change_rows: usize,
    spawned_total: u64,
    exited_total: u64,
    total_co2_kg: f32,
}

fn run(request: &HeadlessRunRequest) -> Result<HeadlessRunSummary, String> {
    if request.run.dt <= 0.0 {
        return Err(String::from("`dt` must be greater than 0"));
    }
    if let Some(interval) = request.overrides.sample_every_steps
        && interval == 0
    {
        return Err(String::from("`sample_every_steps` must be at least 1"));
    }
    if let Some(multiplier) = request.overrides.demand_multiplier
        && (!multiplier.is_finite() || multiplier < 0.0)
    {
        return Err(String::from(
            "`demand_multiplier` must be a finite non-negative number",
        ));
    }

    let mut config = SimulationConfig::default();
    if let Some(interval) = request.overrides.sample_every_steps {
        config.analytics.sample_every_steps = interval;
    }
    if let Some(seed) = request.overrides.seed {
        config.spawn_seed = seed;
    }

    let mut network =
        load_network_with_import_config(&request.source, &config, &ImportConfig::default())?;
    if let Some(multiplier) = request.overrides.demand_multiplier {
        network.scale_spawner_rates(multiplier);
    }
    let mut session = SimulationSession::with_network_and_config(network, config);
    session.set_sim_dt(request.run.dt);

    if let Some(enabled) = request.overrides.ramp_meter_enabled {
        session.set_ramp_meters_enabled(enabled);
    }

    session.start_analytics_recording();
    for _ in 0..request.run.steps {
        let _ = session.step();
    }

    let export = export_analytics_csv_bundle(
        session.analytics(),
        session.simulation_config(),
        &request.outputs.analytics_prefix,
    )?;

    if let Some(path) = &request.outputs.export_vehicles {
        export_vehicles_csv(session.network(), path)?;
    }
    if let Some(path) = &request.outputs.save_final_network {
        save_network_to_file(session.network(), path)?;
    }

    Ok(HeadlessRunSummary {
        steps: session.progress().sim_step,
        sim_time_s: session.progress().sim_time_s,
        active_vehicles: session.network().vehicles().len(),
        analytics_files: export.files_written,
        aggregate_rows: export.aggregate_rows,
        vehicle_rows: export.vehicle_rows,
        lane_change_rows: export.lane_change_rows,
        spawned_total: session.analytics().spawned_total,
        exited_total: session.analytics().exited_total,
        total_co2_kg: session.analytics().total_emissions_g(session.network()) / 1000.0,
    })
}

pub fn run_from_cli(args: &[String]) -> Result<(), String> {
    let command = HeadlessCli::parse(args)?;
    if command.show_help {
        print_usage();
        return Ok(());
    }

    let summary = run(&command.request)?;
    print_summary(&summary);
    Ok(())
}

#[derive(Debug, PartialEq)]
struct HeadlessCli {
    request: HeadlessRunRequest,
    show_help: bool,
}

impl HeadlessCli {
    fn parse(args: &[String]) -> Result<Self, String> {
        let mut scenario: Option<String> = None;
        let mut load_path: Option<PathBuf> = None;
        let mut import_path: Option<PathBuf> = None;
        let mut steps = 1_000;
        let mut dt = 0.01;
        let mut output_prefix = PathBuf::from("headless_run");
        let mut overrides = HeadlessOverrides::default();
        let mut export_vehicles = None;
        let mut save_final_network = None;
        let mut show_help = false;

        let mut index = 0;
        while index < args.len() {
            match args[index].as_str() {
                "--help" | "-h" => {
                    show_help = true;
                    index += 1;
                }
                "--scenario" => {
                    scenario = Some(read_value(args, &mut index, "--scenario")?);
                }
                "--load" => {
                    load_path = Some(PathBuf::from(read_value(args, &mut index, "--load")?));
                }
                "--import" => {
                    import_path = Some(PathBuf::from(read_value(args, &mut index, "--import")?));
                }
                "--steps" => {
                    steps = read_value(args, &mut index, "--steps")?
                        .parse()
                        .map_err(|_| String::from("`--steps` must be an integer"))?;
                }
                "--dt" => {
                    dt = read_value(args, &mut index, "--dt")?
                        .parse()
                        .map_err(|_| String::from("`--dt` must be a number"))?;
                }
                "--output-prefix" => {
                    output_prefix = PathBuf::from(read_value(args, &mut index, "--output-prefix")?);
                }
                "--seed" => {
                    overrides.seed = Some(
                        read_value(args, &mut index, "--seed")?
                            .parse()
                            .map_err(|_| String::from("`--seed` must be an integer"))?,
                    );
                }
                "--ramp-meter" => {
                    let value = read_value(args, &mut index, "--ramp-meter")?;
                    overrides.ramp_meter_enabled = Some(parse_bool_flag(&value)?);
                }
                "--demand-multiplier" => {
                    let value: f32 = read_value(args, &mut index, "--demand-multiplier")?
                        .parse()
                        .map_err(|_| String::from("`--demand-multiplier` must be a number"))?;
                    if !value.is_finite() || value < 0.0 {
                        return Err(String::from(
                            "`--demand-multiplier` must be a finite non-negative number",
                        ));
                    }
                    overrides.demand_multiplier = Some(value);
                }
                "--export-vehicles" => {
                    export_vehicles = Some(PathBuf::from(read_value(
                        args,
                        &mut index,
                        "--export-vehicles",
                    )?));
                }
                "--save-final-network" => {
                    save_final_network = Some(PathBuf::from(read_value(
                        args,
                        &mut index,
                        "--save-final-network",
                    )?));
                }
                "--sample-every-steps" => {
                    overrides.sample_every_steps = Some(
                        read_value(args, &mut index, "--sample-every-steps")?
                            .parse()
                            .map_err(|_| {
                                String::from("`--sample-every-steps` must be an integer")
                            })?,
                    );
                }
                other => return Err(format!("Unknown headless option: {other}")),
            }
        }

        let input_count =
            scenario.is_some() as u8 + load_path.is_some() as u8 + import_path.is_some() as u8;
        if input_count != 1 && !show_help {
            return Err(String::from(
                "Headless mode requires exactly one of `--scenario`, `--load`, or `--import`",
            ));
        }
        if dt <= 0.0 {
            return Err(String::from("`--dt` must be greater than 0"));
        }
        if let Some(interval) = overrides.sample_every_steps
            && interval == 0
        {
            return Err(String::from("`--sample-every-steps` must be at least 1"));
        }

        let source = scenario
            .map(NetworkSource::scenario)
            .or_else(|| load_path.map(NetworkSource::load))
            .or_else(|| import_path.map(NetworkSource::import))
            .unwrap_or_else(|| NetworkSource::scenario("empty"));

        Ok(Self {
            request: HeadlessRunRequest {
                source,
                run: HeadlessRunConfig { steps, dt },
                outputs: HeadlessOutputConfig {
                    analytics_prefix: output_prefix,
                    export_vehicles,
                    save_final_network,
                },
                overrides,
            },
            show_help,
        })
    }
}

fn read_value(args: &[String], index: &mut usize, flag: &str) -> Result<String, String> {
    *index += 1;
    let value = args
        .get(*index)
        .cloned()
        .ok_or_else(|| format!("Expected a value after `{flag}`"))?;
    *index += 1;
    Ok(value)
}

fn parse_bool_flag(value: &str) -> Result<bool, String> {
    match value.trim().to_lowercase().as_str() {
        "on" | "true" | "1" | "yes" => Ok(true),
        "off" | "false" | "0" | "no" => Ok(false),
        _ => Err(format!(
            "Expected `on|off` (or `true|false`) for `--ramp-meter`, got `{value}`"
        )),
    }
}

fn print_summary(summary: &HeadlessRunSummary) {
    println!(
        "Headless run finished: steps={}, sim_time={:.2}s, vehicles={}, analytics_files={}, aggregate_rows={}, vehicle_rows={}, lane_change_rows={}, spawned_total={}, exited_total={}, total_co2_kg={:.3}",
        summary.steps,
        summary.sim_time_s,
        summary.active_vehicles,
        summary.analytics_files,
        summary.aggregate_rows,
        summary.vehicle_rows,
        summary.lane_change_rows,
        summary.spawned_total,
        summary.exited_total,
        summary.total_co2_kg,
    );
}

fn print_usage() {
    println!(
        "Usage:
  cargo run -p microscopic_traffic_simulator-cli -- --scenario <name> --steps <n> --output-prefix <path>
  cargo run -p microscopic_traffic_simulator-cli -- --load <scenario.json> --steps <n> --output-prefix <path>
  cargo run -p microscopic_traffic_simulator-cli -- --import <overpass.json> --steps <n> --output-prefix <path>

Options:
  --scenario <name>            Built-in scenario to run
  --load <path>                Load a saved network JSON
  --import <path>              Import an Overpass JSON file
  --steps <n>                  Number of simulation steps (default: 1000)
  --dt <seconds>               Simulation step size (default: 0.01)
  --output-prefix <path>       Prefix used for analytics CSV files
  --seed <n>                   Seed for deterministic spawning (default: config value)
  --ramp-meter <on|off>        Override ramp meter enabled state (default: keep scenario setting)
  --demand-multiplier <n>      Scale all scenario spawner rates, e.g. 0.5 or 1.5
  --sample-every-steps <n>     Analytics snapshot interval
  --export-vehicles <path>     Optional final vehicle CSV export
  --save-final-network <path>  Optional final network JSON export

Scenarios:
  {}",
        SCENARIO_NAMES.join(", ")
    );
}

#[cfg(test)]
mod tests {
    use super::{HeadlessCli, HeadlessRunRequest, HeadlessRunSummary, run, run_from_cli};
    use microscopic_traffic_simulator::NetworkSource;
    use std::path::PathBuf;
    use std::time::{SystemTime, UNIX_EPOCH};

    #[test]
    fn parses_headless_cli_options() {
        let args = vec![
            String::from("--scenario"),
            String::from("light_merge"),
            String::from("--steps"),
            String::from("500"),
            String::from("--dt"),
            String::from("0.05"),
            String::from("--output-prefix"),
            String::from("out/run"),
            String::from("--seed"),
            String::from("123"),
            String::from("--demand-multiplier"),
            String::from("1.5"),
            String::from("--sample-every-steps"),
            String::from("5"),
        ];

        let command = HeadlessCli::parse(&args).unwrap();

        assert_eq!(
            command.request.source,
            NetworkSource::scenario("light_merge")
        );
        assert_eq!(command.request.run.steps, 500);
        assert_eq!(command.request.run.dt, 0.05);
        assert_eq!(
            command.request.outputs.analytics_prefix,
            PathBuf::from("out/run")
        );
        assert_eq!(command.request.overrides.seed, Some(123));
        assert_eq!(command.request.overrides.demand_multiplier, Some(1.5));
        assert_eq!(command.request.overrides.sample_every_steps, Some(5));
    }

    #[test]
    fn parses_load_input_and_outputs() {
        let args = vec![
            String::from("--load"),
            String::from("saved.json"),
            String::from("--export-vehicles"),
            String::from("vehicles.csv"),
            String::from("--save-final-network"),
            String::from("final.json"),
        ];

        let command = HeadlessCli::parse(&args).unwrap();

        assert_eq!(command.request.source, NetworkSource::load("saved.json"));
        assert_eq!(
            command.request.outputs.export_vehicles,
            Some(PathBuf::from("vehicles.csv"))
        );
        assert_eq!(
            command.request.outputs.save_final_network,
            Some(PathBuf::from("final.json"))
        );
    }

    #[test]
    fn parses_import_and_ramp_meter_override() {
        let args = vec![
            String::from("--import"),
            String::from("map.json"),
            String::from("--ramp-meter"),
            String::from("off"),
        ];

        let command = HeadlessCli::parse(&args).unwrap();

        assert_eq!(command.request.source, NetworkSource::import("map.json"));
        assert_eq!(command.request.overrides.ramp_meter_enabled, Some(false));
    }

    #[test]
    fn parser_reports_invalid_cli_combinations_and_values() {
        let missing_value = vec![String::from("--scenario")];
        assert!(
            HeadlessCli::parse(&missing_value)
                .unwrap_err()
                .contains("--scenario")
        );

        let unknown = vec![String::from("--bogus")];
        assert!(
            HeadlessCli::parse(&unknown)
                .unwrap_err()
                .contains("Unknown")
        );

        let no_input = vec![String::from("--steps"), String::from("1")];
        assert!(
            HeadlessCli::parse(&no_input)
                .unwrap_err()
                .contains("exactly one")
        );

        let two_inputs = vec![
            String::from("--scenario"),
            String::from("empty"),
            String::from("--load"),
            String::from("saved.json"),
        ];
        assert!(
            HeadlessCli::parse(&two_inputs)
                .unwrap_err()
                .contains("exactly one")
        );

        let bad_dt = vec![
            String::from("--scenario"),
            String::from("empty"),
            String::from("--dt"),
            String::from("0"),
        ];
        assert!(HeadlessCli::parse(&bad_dt).unwrap_err().contains("dt"));

        let bad_bool = vec![
            String::from("--scenario"),
            String::from("empty"),
            String::from("--ramp-meter"),
            String::from("maybe"),
        ];
        assert!(
            HeadlessCli::parse(&bad_bool)
                .unwrap_err()
                .contains("on|off")
        );

        let bad_sample = vec![
            String::from("--scenario"),
            String::from("empty"),
            String::from("--sample-every-steps"),
            String::from("0"),
        ];
        assert!(
            HeadlessCli::parse(&bad_sample)
                .unwrap_err()
                .contains("sample-every-steps")
        );

        let help = vec![String::from("--help")];
        let command = HeadlessCli::parse(&help).unwrap();
        assert!(command.show_help);
        assert_eq!(command.request.source, NetworkSource::scenario("empty"));
    }

    #[test]
    fn run_rejects_invalid_runtime_values() {
        let mut request = HeadlessRunRequest {
            source: NetworkSource::scenario("empty"),
            run: super::HeadlessRunConfig { steps: 1, dt: 0.0 },
            outputs: super::HeadlessOutputConfig {
                analytics_prefix: PathBuf::from("unused"),
                export_vehicles: None,
                save_final_network: None,
            },
            overrides: super::HeadlessOverrides::default(),
        };

        assert!(run(&request).unwrap_err().contains("dt"));

        request.run.dt = 0.1;
        request.overrides.sample_every_steps = Some(0);
        assert!(run(&request).unwrap_err().contains("sample_every_steps"));

        request.overrides.sample_every_steps = None;
        request.overrides.demand_multiplier = Some(f32::NAN);
        assert!(run(&request).unwrap_err().contains("demand_multiplier"));
    }

    #[test]
    fn run_executes_headless_scenario_and_writes_optional_outputs() {
        let unique = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let dir = std::env::temp_dir();
        let prefix = dir.join(format!("co3201_headless_{unique}"));
        let vehicles = dir.join(format!("co3201_headless_{unique}_vehicles.csv"));
        let final_network = dir.join(format!("co3201_headless_{unique}_final.json"));

        let request = HeadlessRunRequest {
            source: NetworkSource::scenario("metering_benchmark"),
            run: super::HeadlessRunConfig { steps: 12, dt: 0.5 },
            outputs: super::HeadlessOutputConfig {
                analytics_prefix: prefix.clone(),
                export_vehicles: Some(vehicles.clone()),
                save_final_network: Some(final_network.clone()),
            },
            overrides: super::HeadlessOverrides {
                seed: Some(42),
                ramp_meter_enabled: Some(true),
                demand_multiplier: Some(1.0),
                sample_every_steps: Some(1),
            },
        };

        let summary: HeadlessRunSummary = run(&request).unwrap();

        assert_eq!(summary.steps, 12);
        assert_eq!(summary.aggregate_rows, 12);
        assert!(summary.analytics_files > 0);
        assert!(vehicles.exists());
        assert!(final_network.exists());

        let _ = std::fs::remove_file(prefix.with_file_name(format!(
            "{}_aggregate.csv",
            prefix.file_stem().unwrap().to_string_lossy()
        )));
        let _ = std::fs::remove_file(prefix.with_file_name(format!(
            "{}_vehicle_samples.csv",
            prefix.file_stem().unwrap().to_string_lossy()
        )));
        let _ = std::fs::remove_file(prefix.with_file_name(format!(
            "{}_lane_changes.csv",
            prefix.file_stem().unwrap().to_string_lossy()
        )));
        let _ = std::fs::remove_file(vehicles);
        let _ = std::fs::remove_file(final_network);
    }

    #[test]
    fn run_from_cli_accepts_help_without_required_input() {
        let args = vec![String::from("--help")];
        run_from_cli(&args).unwrap();
    }
}
