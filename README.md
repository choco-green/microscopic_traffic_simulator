# Microscopic Traffic Simulator

A Rust traffic microsimulation workspace for experimenting with motorway flow,
lane changes, ramp metering, traffic demand, emissions, and repeatable analytics
exports.

The project contains a shared simulation engine, an `egui` desktop visualiser,
and a headless command-line runner for batch scenario studies. It can run
built-in scenarios, import OpenStreetMap Overpass JSON extracts, save and load
network snapshots, and export CSV datasets for post-run analysis.

## Features

- Microscopic vehicle simulation with per-vehicle position, velocity,
  acceleration, route progress, fuel type, distance, and emissions state.
- IDM-style car-following with configurable driver and vehicle parameters.
- Multi-lane roads, lane-change planning, merge handling, neighbour lookup, and
  cross-connection leader/follower search.
- Built-in motorway and merge scenarios for free-flow, demand surge, ramp
  metering, lane drops, and debugging workflows.
- Optional ramp-meter control and dynamic spawner behaviour.
- Desktop GUI for stepping, running, inspecting vehicles, importing maps,
  toggling diagnostics, and exporting analytics.
- Headless CLI for deterministic, repeatable simulation runs.
- CSV exports for aggregate metrics, vehicle samples, lane-change events, and
  final vehicle state.

## Screenshots

![GUI overview](docs/images/gui-overview.png)

| Ramp metering | Vehicle inspector |
| --- | --- |
| ![Ramp metering scenario](docs/images/ramp-metering.png) | ![Selected vehicle inspector](docs/images/vehicle-inspector.png) |

| Shockwave plot | Analytics output |
| --- | --- |
| ![Shockwave plot](docs/images/shockwave-plot.png) | ![Analytics output](docs/images/analytics-output.png) |

| Imported map |
| --- |
| ![Imported Overpass map](docs/images/imported-map.png) |

## Repository Layout

| Path | Purpose |
| --- | --- |
| `src/` | Shared simulation library used by the GUI and CLI crates. |
| `src/simulation/` | Vehicle dynamics, lane changing, routing, spawning, network topology, and ramp metering. |
| `src/analytics/` | Aggregate, vehicle-sample, and lane-change analytics records. |
| `src/io/` | Network persistence, Overpass import, and CSV export. |
| `src/scenarios/` | Built-in scenario catalog and scenario builders. |
| `src/session/` | Runtime session state and snapshots shared by app front ends. |
| `crates/gui/` | Desktop visualiser built with `eframe`, `egui`, and `wgpu`. |
| `crates/cli/` | Headless runner for scripted simulation and analytics export. |
| `data/maps/` | Example Overpass JSON map extracts. |
| `scripts/` | Batch comparison helpers. |

## Requirements

- Rust stable with Rust 2024 edition support. This workspace currently builds
  with `rustc 1.94.1`.
- A working GPU/graphics stack for the desktop GUI.
- Optional: Overpass JSON exports if you want to import real road networks.

Install or update Rust with:

```sh
rustup default stable
```

## Quick Start

Build the whole workspace:

```sh
cargo build --workspace
```

Run the desktop visualiser:

```sh
cargo run -p microscopic_traffic_simulator-gui
```

Show CLI help:

```sh
cargo run -p microscopic_traffic_simulator-cli -- --help
```

## Desktop GUI

The GUI is intended for interactive exploration and debugging. It supports:

- stepping or running the simulation;
- changing simulation `dt` and playback speed;
- loading built-in scenarios;
- importing Overpass JSON files;
- saving and loading simulator network snapshots;
- toggling ramp metering and dynamic spawners;
- recording and exporting analytics;
- exporting the current vehicle state;
- viewing the shockwave plot;
- selecting a vehicle and inspecting live dynamics, route, gaps, IDM parameters,
  lane-change parameters, and emissions.

## Headless CLI

Headless runs require exactly one input source:

- `--scenario <name>` for a built-in scenario;
- `--load <path>` for a saved simulator network JSON file;
- `--import <path>` for an Overpass JSON extract.

Example deterministic run:

```sh
mkdir -p runs

cargo run -p microscopic_traffic_simulator-cli -- \
  --scenario on_ramp_full \
  --steps 1000 \
  --dt 0.1 \
  --output-prefix runs/on_ramp_full \
  --sample-every-steps 10 \
  --seed 42 \
  --ramp-meter on \
  --demand-multiplier 1.0
```

That command writes analytics files using the supplied prefix:

- `runs/on_ramp_full_aggregate.csv`
- `runs/on_ramp_full_vehicle_samples.csv`
- `runs/on_ramp_full_lane_changes.csv`

Optional exports:

```sh
cargo run -p microscopic_traffic_simulator-cli -- \
  --scenario light_merge \
  --steps 500 \
  --output-prefix runs/light_merge \
  --export-vehicles runs/light_merge_vehicles.csv \
  --save-final-network runs/light_merge_final.json
```

## Built-In Scenarios

| Scenario | Purpose |
| --- | --- |
| `free_flow` | Baseline motorway traffic flow. |
| `free_flow_70mph` | Free-flow motorway with a 70 mph speed limit. |
| `free_flow_60mph` | Free-flow motorway with a 60 mph speed limit. |
| `light_merge` | Low-complexity merge interaction. |
| `demand_surge` | Higher demand case for congestion and throughput comparison. |
| `on_ramp_full` | Mainline plus on-ramp scenario for ramp-metering experiments. |
| `metering_benchmark` | Debug benchmark with ramp metering enabled. |
| `metering_benchmark_unmetered` | Matching benchmark without ramp metering. |
| `multilane_overtaking` | Multi-lane passing and lane-choice behaviour. |
| `three_to_two_merge` | Lane-drop and forced-merge behaviour. |
| `debug_simple_merge` | Small merge network for debugging. |
| `empty` | Empty network for startup and import workflows. |

Aliases such as `free-flow`, `light-merge`, and `on-ramp-full` are also
accepted where defined in the scenario catalog.

## Batch Evaluation

Run the included comparison script to generate low-demand and high-demand
metered/unmetered runs for the main dissertation-style scenarios:

```sh
./scripts/compare_scenarios.sh
```

By default it writes:

- `out/evaluation/summary.csv`
- `out/evaluation/comparisons.csv`
- `out/evaluation/runs/*_aggregate.csv`
- `out/evaluation/runs/*_vehicle_samples.csv`
- `out/evaluation/runs/*_lane_changes.csv`

You can override run parameters with environment variables:

```sh
STEPS=12000 DT=0.05 SAMPLE_EVERY=20 SEED=123 OUT_DIR=out/custom \
  ./scripts/compare_scenarios.sh
```

Other supported variables include `LOW_DEMAND_FACTOR`, `HIGH_DEMAND_FACTOR`,
`LOW_SPEED_MS`, and `STOP_SPEED_MS`.

## Map Import

The importer accepts Overpass JSON and keeps supported motor-traffic highway
classes such as `motorway`, `trunk`, `primary`, `secondary`, `tertiary`,
`residential`, `service`, `unclassified`, and their `_link` variants.

Supported tags include:

- `highway`
- `lanes`
- `lanes:forward`
- `lanes:backward`
- `oneway`
- `maxspeed`

Example:

```sh
cargo run -p microscopic_traffic_simulator-cli -- \
  --import data/maps/university.json \
  --steps 1000 \
  --dt 0.1 \
  --output-prefix runs/university
```

The importer uses a local equirectangular projection, which is suitable for
city-scale extracts. Larger regional datasets should be projected or simplified
before import.

## Analytics Outputs

The analytics bundle can include:

- aggregate simulation rows with time, active vehicles, mean speed, emissions,
  spawned total, and exited total;
- per-vehicle samples with lane, displacement, speed, acceleration, fuel type,
  distance, emissions, gaps, lookahead, and route progress;
- lane-change records with source/target lanes, decision fields, incentives,
  thresholds, urgency, merge flags, and gap context.

Important CLI controls:

- `--seed <n>` makes spawned vehicle parameters deterministic.
- `--sample-every-steps <n>` controls analytics sampling frequency.
- `--ramp-meter <on|off>` overrides ramp-meter state for a run.
- `--demand-multiplier <n>` scales all scenario spawner rates.
- `--dt <seconds>` sets the fixed simulation step duration.

## Development

Run the standard checks before opening a pull request:

```sh
cargo fmt --all -- --check
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
```

The root crate is the shared library. The GUI and CLI crates are thin
application layers over `SimulationSession`, which owns the active network,
configuration, simulation progress, and analytics recorder.

## Publishing Checklist

Before making the repository public:

- review the screenshots under `docs/images/` after any major UI changes;
- add a `LICENSE` file and update the license section below;
- confirm the batch script still runs on a clean checkout;
- decide whether generated outputs under `out/` should be committed or ignored;
- consider adding GitHub Actions for `cargo fmt`, `cargo clippy`, and
  `cargo test`.

## License

No license file is currently included. Add one before publishing if you want
others to use, distribute, or contribute to the project.
