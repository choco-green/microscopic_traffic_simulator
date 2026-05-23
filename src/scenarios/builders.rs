use crate::config::{SimulationConfig, VehicleLengthConfig};
use crate::simulation::Network;
use crate::simulation::sample_lognormal;
use crate::simulation::{
    Connection, ConnectionEndpoints, ConnectionProperties, ConnectionSpec, Direction, Node,
    NodeRole, RampMeterConfig, SpawnerConfig, Vehicle, VehicleSpec,
};
use crate::simulation::{IDMRanges, LaneChangeDriverRanges, random_idm_lane_change};
use rand::SeedableRng;
use rand::prelude::RngExt;
use std::default::Default;

#[allow(clippy::too_many_arguments)]
fn seeded_vehicle(
    id: &str,
    conn: usize,
    lane: u8,
    disp: f32,
    vel: f32,
    max_speed: f32,
    seed: u64,
    length_cfg: &VehicleLengthConfig,
) -> Vehicle {
    let (idm, lane_change_params) = random_idm_lane_change(
        seed,
        &IDMRanges::default(),
        &LaneChangeDriverRanges::default(),
    );
    let mut rng = rand::rngs::StdRng::seed_from_u64(seed);
    let length = sample_lognormal(&mut rng, length_cfg);
    let mut v = Vehicle::new(VehicleSpec {
        id: id.to_string(),
        connection: conn,
        direction: Direction::Forward,
        lane,
        displacement: disp,
        velocity: vel,
        max_speed_limit: max_speed,
        length,
        idm,
        lane_change_params,
    });
    v.aggressivity = rng.random::<f32>();
    v
}

/// Creates a seeded car for a scenario.
#[allow(clippy::too_many_arguments)]
fn seeded_car(
    id: &str,
    conn: usize,
    lane: u8,
    disp: f32,
    vel: f32,
    max_speed: f32,
    seed: u64,
    config: &SimulationConfig,
) -> Vehicle {
    seeded_vehicle(
        id,
        conn,
        lane,
        disp,
        vel,
        max_speed,
        seed,
        &config.vehicle_spawn.car,
    )
}

/// Creates a seeded truck for a scenario.
#[allow(clippy::too_many_arguments)]
fn seeded_truck(
    id: &str,
    conn: usize,
    lane: u8,
    disp: f32,
    vel: f32,
    max_speed: f32,
    seed: u64,
    config: &SimulationConfig,
) -> Vehicle {
    seeded_vehicle(
        id,
        conn,
        lane,
        disp,
        vel,
        max_speed,
        seed,
        &config.vehicle_spawn.truck,
    )
}

pub fn empty() -> Network {
    Network::default()
}

fn configured_spawner(rate_veh_min: f32) -> SpawnerConfig {
    SpawnerConfig {
        enabled: true,
        dynamic: false,
        spawn_rate: rate_veh_min.max(0.0),
    }
}

fn configured_ramp_meter(enabled: bool) -> RampMeterConfig {
    RampMeterConfig {
        enabled,
        desired_occupancy: 0.20,
        gain: 120.0,
        min_rate_veh_min: 2.0,
        max_rate_veh_min: 8.0,
        update_period_s: 10.0,
        detector_length_m: 200.0,
        direction: Some(Direction::Forward),
    }
}

/// Builds a motorway corridor with an on-ramp, an off-ramp, and a ramp meter stop line.
///
/// Mainline: m0 -> m1 -> m2 -> m3 -> m4
/// On-ramp:  r0 -> rm -> m2  (node `rm` is the ramp meter)
/// Off-ramp: m3 -> o0
fn motorway_corridor(
    config: &SimulationConfig,
    main_rate_veh_min: f32,
    ramp_rate_veh_min: f32,
    ramp_meter_enabled: bool,
) -> Network {
    let mut nodes = vec![
        Node::new("m0", 50.0, 300.0),   // main entry
        Node::new("m1", 450.0, 300.0),  // main approach
        Node::new("m2", 850.0, 300.0),  // merge point
        Node::new("m3", 1250.0, 300.0), // diverge point
        Node::new("m4", 1650.0, 300.0), // main exit
        Node::new("r0", 550.0, 80.0),   // ramp entry (top)
        Node::new("rm", 720.0, 200.0),  // ramp meter stop line
        Node::new("o0", 1500.0, 80.0),  // off-ramp exit (top)
    ];

    nodes[4].role = NodeRole::Despawner;
    nodes[7].role = NodeRole::Despawner;

    nodes[0].role = NodeRole::Spawner(configured_spawner(main_rate_veh_min));
    nodes[5].role = NodeRole::Spawner(configured_spawner(ramp_rate_veh_min));
    nodes[6].role = NodeRole::RampMeter(configured_ramp_meter(ramp_meter_enabled));

    let connections = vec![
        Connection::main(0, 1, nodes[0].position, nodes[1].position, 2),
        Connection::main(1, 2, nodes[1].position, nodes[2].position, 2),
        Connection::main(2, 3, nodes[2].position, nodes[3].position, 2),
        Connection::main(3, 4, nodes[3].position, nodes[4].position, 2),
        // On-ramp (meter node sits on the ramp so only ramp flow is metered).
        Connection::ramp(5, 6, nodes[5].position, nodes[6].position, 1),
        Connection::ramp(6, 2, nodes[6].position, nodes[2].position, 1),
        // Off-ramp: leftmost-lane exit only.
        Connection::ramp(3, 7, nodes[3].position, nodes[7].position, 1),
    ];

    let mut net = Network::new(nodes, connections, Vec::new());

    // Seed a small number of vehicles so the scenario shows immediate activity.
    // Connection indices match the `connections` vector above.
    net.traffic.vehicles = vec![
        seeded_car("H1", 1, 0, 120.0, 28.0, 35.0, 0, config),
        seeded_car("H2", 1, 1, 60.0, 27.0, 35.0, 1, config),
        seeded_car("R1", 4, 0, 40.0, 22.0, 35.0, 2, config),
    ];

    net
}

/// Dissertation scenario: Free Flow (low demand; no sustained queues).
pub fn free_flow(config: &SimulationConfig) -> Network {
    motorway_corridor(config, 10.0, 2.0, false)
}

/// Straight, no-ramps corridor at ~70 mph.
///
/// A single 10 km, 3-lane segment with one entry spawner and one exit despawner.
pub fn free_flow_70mph() -> Network {
    straight_free_flow(31.2928) // ~70 mph
}

/// Straight, no-ramps corridor at ~60 mph.
///
/// A single 10 km, 3-lane segment with one entry spawner and one exit despawner.
pub fn free_flow_60mph() -> Network {
    straight_free_flow(26.8224) // ~60 mph
}

/// Dissertation scenario: Light Merge (moderate on-ramp demand; merges without sustained queues).
pub fn light_merge(config: &SimulationConfig) -> Network {
    motorway_corridor(config, 18.0, 6.0, false)
}

/// Dissertation scenario: Demand Surge (high demand; reduced speeds and intermittent queues).
pub fn demand_surge(config: &SimulationConfig) -> Network {
    motorway_corridor(config, 55.0, 22.0, false)
}

/// Dissertation scenario: On-Ramp Full (very high ramp demand; ramp queues and slowdowns in the merge lane).
pub fn on_ramp_full(config: &SimulationConfig) -> Network {
    motorway_corridor(config, 45.0, 90.0, false)
}

fn straight_free_flow(speed_limit_ms: f32) -> Network {
    let mut nodes = vec![
        Node::new("s0", 0.0, 300.0),
        Node::new("s1", 10_000.0, 300.0),
    ];

    let mut spawner = configured_spawner(120.0);
    spawner.dynamic = true;
    nodes[0].role = NodeRole::Spawner(spawner);
    nodes[1].role = NodeRole::Despawner;

    let connections = vec![Connection::new(ConnectionSpec::new(
        "main_straight",
        ConnectionEndpoints::new(0, 1, nodes[0].position, nodes[1].position),
        ConnectionProperties::new(speed_limit_ms.max(0.0), 100, 3, 0),
    ))];

    Network::new(nodes, connections, Vec::new())
}

/// Debug scenario: a minimal merge network used to sanity-check merge behaviour.
// 0 -> 1 -> 2 -> 3
//      4 --^
// The main road has priority and the ramp merges at node 2.
pub fn debug_simple_merge(config: &SimulationConfig) -> Network {
    let nodes = vec![
        Node::new("0", 100.0, 300.0),
        Node::new("1", 300.0, 300.0),
        Node::new("2", 500.0, 300.0), // Merge point
        Node::new("3", 750.0, 300.0),
        Node::new("4", 350.0, 150.0), // Ramp start
    ];

    let connections = vec![
        Connection::main(0, 1, nodes[0].position, nodes[1].position, 1),
        Connection::main(1, 2, nodes[1].position, nodes[2].position, 1),
        Connection::main(2, 3, nodes[2].position, nodes[3].position, 1),
        Connection::ramp(4, 2, nodes[4].position, nodes[2].position, 1),
    ];

    let vehicles = vec![
        seeded_car("H1", 2, 0, 50.0, 28.0, 35.0, 0, config), // Lead vehicle on highway, already past merge
        seeded_car("H2", 1, 0, 80.0, 27.0, 35.0, 1, config), // Highway vehicle approaching merge
        seeded_car("H3", 1, 0, 20.0, 26.0, 35.0, 2, config), // Another highway vehicle further back
        seeded_car("R1", 3, 0, 60.0, 22.0, 35.0, 3, config), // Vehicle on ramp trying to merge
        seeded_car("R2", 3, 0, 10.0, 20.0, 35.0, 4, config), // Second ramp vehicle
    ];

    Network::new(nodes, connections, vehicles)
}

/// Builds a simple highway metered merge scenario.
// 0 -> 1 -> 2 -> 3
//   4 -> 5 -^
pub(super) fn metering_benchmark(meter_enabled: bool) -> Network {
    let mut nodes = vec![
        Node::new("0", 100.0, 300.0),
        Node::new("1", 300.0, 300.0),
        Node::new("2", 500.0, 300.0), // Merge point
        Node::new("3", 750.0, 300.0), // Exit
        Node::new("4", 350.0, 150.0), // Ramp start (spawner)
        Node::new("5", 430.0, 220.0), // Ramp meter
    ];

    nodes[3].role = NodeRole::Despawner;

    nodes[0].role = NodeRole::Spawner(SpawnerConfig {
        spawn_rate: 30.0, // 1800 vph
        ..SpawnerConfig::default()
    });

    nodes[4].role = NodeRole::Spawner(SpawnerConfig {
        spawn_rate: 15.0, // 900 vph
        ..SpawnerConfig::default()
    });

    nodes[5].role = NodeRole::RampMeter(RampMeterConfig {
        enabled: meter_enabled,
        desired_occupancy: 0.25,
        gain: 30.0,
        min_rate_veh_min: 6.0,
        max_rate_veh_min: 6.0,
        update_period_s: 20.0,
        detector_length_m: 200.0,
        direction: Some(Direction::Forward),
    });

    let connections = vec![
        Connection::main(0, 1, nodes[0].position, nodes[1].position, 1),
        Connection::main(1, 2, nodes[1].position, nodes[2].position, 1),
        Connection::main(2, 3, nodes[2].position, nodes[3].position, 1),
        Connection::ramp(4, 5, nodes[4].position, nodes[5].position, 1),
        Connection::ramp(5, 2, nodes[5].position, nodes[2].position, 1),
    ];

    Network::new(nodes, connections, Vec::new())
}

/// Builds a three-lane road that narrows to two lanes.
// 0 -> 1 -> 2
pub fn three_to_two_merge() -> Network {
    let nodes = vec![
        Node::new("0", 50.0, 300.0),
        Node::new("1", 600.0, 300.0), // merge point
        Node::new("2", 950.0, 300.0),
    ];

    let connections = vec![
        Connection::main(0, 1, nodes[0].position, nodes[1].position, 3), // 3-lane approach
        Connection::main(1, 2, nodes[1].position, nodes[2].position, 2), // 2-lane exit
    ];

    Network::new(nodes, connections, vec![])
}

/// Builds a multi-lane overtaking scenario.
// 0 -> 1 -> 2 -> 3
pub fn multilane_overtaking(config: &SimulationConfig) -> Network {
    let nodes = vec![
        Node::new("0", 50.0, 300.0),
        Node::new("1", 350.0, 300.0),
        Node::new("2", 650.0, 300.0),
        Node::new("3", 950.0, 300.0),
    ];

    let connections = vec![
        Connection::main(0, 1, nodes[0].position, nodes[1].position, 3),
        Connection::main(1, 2, nodes[1].position, nodes[2].position, 3),
        Connection::main(2, 3, nodes[2].position, nodes[3].position, 3),
    ];

    let vehicles = vec![
        seeded_truck("Truck", 0, 2, 150.0, 15.0, 17.8816, 0, config), // Slow truck in left lane (lane 2)
        seeded_car("FastCar1", 0, 2, 80.0, 30.0, 35.0, 1, config), // Fast car approaching truck - will overtake
        seeded_car("FastCar2", 0, 2, 30.0, 32.0, 35.0, 2, config), // Another fast car behind
        seeded_car("MidLane1", 0, 1, 120.0, 28.0, 35.0, 3, config), // Car in middle lane
        seeded_car("FastLane1", 0, 0, 100.0, 31.0, 35.0, 4, config), // Car in fast lane
        // More traffic on second segment
        seeded_car("Seg2_L0", 1, 0, 50.0, 25.0, 35.0, 5, config),
        seeded_car("Seg2_L1", 1, 1, 80.0, 29.0, 35.0, 6, config),
        seeded_car("Seg2_L2", 1, 2, 30.0, 30.0, 35.0, 7, config),
    ];

    Network::new(nodes, connections, vehicles)
}
