use crate::config::{SimulationConfig, VehicleLengthConfig};
use crate::simulation::domain::{
    ConnectionIndex, Direction, FuelType, LaneIndex, LaneKey, NodeIndex, RouteRef, RouteStep,
    Vehicle, VehicleSpec,
};
use crate::simulation::driver::{IDMParams, random_idm_lane_change};
use crate::simulation::network::Network;
use rand::Rng;
use rand::SeedableRng;
use rand::prelude::RngExt;
use rand::rngs::StdRng;
use rand::seq::SliceRandom;
use std::f32::consts::PI;

/// Samples one log-normal value.
pub(crate) fn sample_lognormal(rng: &mut impl Rng, cfg: &VehicleLengthConfig) -> f32 {
    let cv2 = (cfg.std_dev / cfg.mean).powi(2);
    let sigma = cv2.ln_1p().sqrt();
    let mu = cfg.mean.ln() - 0.5 * sigma * sigma;

    let u1: f32 = rng.random::<f32>().max(1e-10);
    let u2: f32 = rng.random::<f32>();
    let normal = (-2.0 * u1.ln()).sqrt() * (2.0 * PI * u2).cos();

    (mu + sigma * normal).exp()
}

/// Named inputs for spawning one vehicle.
#[derive(Debug, Clone)]
pub(crate) struct SpawnVehicleRequest {
    pub node_idx: NodeIndex,
    pub route: RouteRef,
    pub seed: u64,
    pub entry_speed_ratio: f32,
}

/// Places one vehicle on the network.
pub(crate) fn spawn_vehicle(
    network: &mut Network,
    config: &SimulationConfig,
    request: SpawnVehicleRequest,
) -> bool {
    let first_step = request.route[0];
    let conn_idx = first_step.connection;
    let dir = first_step.direction;
    let conn = &network.road.connections[conn_idx];
    let num_lanes = conn.lanes(dir);
    if num_lanes == 0 {
        return false;
    }
    let speed_limit = conn.speed_limit;

    let mut rng = StdRng::seed_from_u64(request.seed);

    let (idm, lane_change_params) = random_idm_lane_change(
        request.seed ^ config.spawn_seed ^ 0x9E3779B97F4A7C15,
        &config.vehicle_spawn.idm_ranges,
        &config.vehicle_spawn.lane_change_ranges,
    );

    let is_truck = rng.random::<f32>() < config.vehicle_spawn.truck_fraction;
    let length_cfg = if is_truck {
        &config.vehicle_spawn.truck
    } else {
        &config.vehicle_spawn.car
    };
    let length = sample_lognormal(&mut rng, length_cfg);

    let min_gap = idm.s0.max(0.1);
    let preferred_lane = preferred_spawn_lane(network, request.route.as_slice());
    let mut lane_candidates = std::mem::take(&mut network.traffic.workspace.spawn_lane_candidates);
    lane_candidates.clear();
    lane_candidates.extend(0..num_lanes);
    lane_candidates.shuffle(&mut rng);
    if let Some(preferred_lane) = preferred_lane
        && let Some(pos) = lane_candidates
            .iter()
            .position(|&lane| lane == preferred_lane)
    {
        lane_candidates.swap(0, pos);
    }
    let selected_lane = lane_candidates.iter().copied().find_map(|lane| {
        let info = entry_lane_info(network, conn_idx, dir, lane, length);
        (info.gap_m >= min_gap).then_some((lane, info.gap_m, info.leader_speed_ms))
    });
    network.traffic.workspace.spawn_lane_candidates = lane_candidates;
    let Some((lane, entry_gap_m, leader_speed_ms)) = selected_lane else {
        return false;
    };

    let (frac_lo, frac_hi) = if is_truck {
        config.vehicle_spawn.truck_max_speed_frac
    } else {
        config.vehicle_spawn.car_max_speed_frac
    };
    let max_speed = speed_limit * rng.random_range(frac_lo..frac_hi);

    let desired_velocity = speed_limit * request.entry_speed_ratio.clamp(0.0, 1.0);
    let velocity =
        safe_entry_velocity(desired_velocity, entry_gap_m, leader_speed_ms, &idm).min(max_speed);

    let fuel_type = sample_fuel_type(&config.vehicle_spawn, &mut rng);

    let id = format!("sn_{}_{}", request.node_idx, request.seed);
    let mut v = Vehicle::new(VehicleSpec {
        id,
        connection: conn_idx,
        direction: dir,
        lane,
        displacement: 0.0,
        velocity,
        max_speed_limit: max_speed,
        length,
        idm,
        lane_change_params,
    });
    v.aggressivity = rng.random::<f32>();
    v.route = request.route;
    v.route_index = 0;
    v.fuel_type = fuel_type;
    v.emission_base = fuel_type.emission_base_factor(length);
    network.traffic.vehicles.push(v);
    let inserted_index = network.traffic.vehicles.len() - 1;
    if network.traffic.workspace.lane_index.valid {
        network.insert_vehicle_into_lane_views(inserted_index);
    }
    true
}

fn preferred_spawn_lane(network: &Network, route: &[RouteStep]) -> Option<LaneIndex> {
    if route.len() < 2 {
        return None;
    }

    let has_ramp_transition = route.windows(2).any(|w| {
        let a_conn = w[0].connection;
        let b_conn = w[1].connection;
        network.road.connections[a_conn].is_ramp ^ network.road.connections[b_conn].is_ramp
    });
    if !has_ramp_transition {
        return None;
    }

    let first_step = route[0];
    let conn_idx = first_step.connection;
    let dir = first_step.direction;
    let lanes = network.road.connections[conn_idx].lanes(dir);
    (lanes > 0).then_some(lanes.saturating_sub(1))
}

#[derive(Debug, Clone, Copy)]
struct EntryLaneInfo {
    gap_m: f32,
    leader_speed_ms: f32,
}

fn entry_lane_info(
    network: &Network,
    conn_idx: ConnectionIndex,
    dir: Direction,
    lane: u8,
    new_length: f32,
) -> EntryLaneInfo {
    let slice = network.vehicles_in_lane(LaneKey::new(conn_idx, dir, lane));
    if slice.is_empty() {
        return EntryLaneInfo {
            gap_m: f32::INFINITY,
            leader_speed_ms: f32::INFINITY,
        };
    }

    let leader = &network.traffic.vehicles[slice[0]];
    let gap_m = leader.displacement - (leader.length + new_length) / 2.0;
    EntryLaneInfo {
        gap_m,
        leader_speed_ms: leader.velocity.max(0.0),
    }
}

fn safe_entry_velocity(
    desired_velocity_ms: f32,
    gap_m: f32,
    leader_speed_ms: f32,
    idm: &IDMParams,
) -> f32 {
    let gap_m = gap_m.max(0.1);
    if !gap_m.is_finite() || desired_velocity_ms <= 0.0 || !leader_speed_ms.is_finite() {
        return desired_velocity_ms.max(0.0);
    }

    // Keep reducing the entry speed until the IDM desired gap fits within the available entry gap.
    let mut v = desired_velocity_ms.max(0.0);
    for _ in 0..32 {
        let dv = (v - leader_speed_ms.max(0.0)).max(0.0);
        if idm.desired_gap(v, dv) <= gap_m {
            break;
        }
        v *= 0.85;
        if v < 0.1 {
            v = 0.0;
            break;
        }
    }
    let dv = (v - leader_speed_ms.max(0.0)).max(0.0);
    if idm.desired_gap(v, dv) > gap_m {
        0.0
    } else {
        v
    }
}

fn sample_fuel_type(spawn_cfg: &crate::config::VehicleSpawnConfig, rng: &mut impl Rng) -> FuelType {
    let total_weight = spawn_cfg.petrol_weight
        + spawn_cfg.diesel_weight
        + spawn_cfg.hybrid_weight
        + spawn_cfg.electric_weight;
    if total_weight <= 0.0 {
        return FuelType::Petrol;
    }

    let roll = rng.random::<f32>() * total_weight;
    if roll < spawn_cfg.petrol_weight {
        FuelType::Petrol
    } else if roll < spawn_cfg.petrol_weight + spawn_cfg.diesel_weight {
        FuelType::Diesel
    } else if roll < spawn_cfg.petrol_weight + spawn_cfg.diesel_weight + spawn_cfg.hybrid_weight {
        FuelType::Hybrid
    } else {
        FuelType::Electric
    }
}
