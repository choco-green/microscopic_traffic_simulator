use crate::config::SimulationConfig;
use crate::simulation::domain::NodeRole;
use crate::simulation::network::Network;
use crate::simulation::parallel::{install_if_parallel, parallel_policy};
use crate::simulation::routing::{
    RouteChoices, SpawnVehicleRequest, build_route_choices, sample_route_choice, spawn_vehicle,
};
use rayon::prelude::*;

const MAX_BACKLOG_S: f32 = 30.0;
const MAX_ATTEMPTS_PER_NODE_PER_TICK: u32 = 8;
const CONTROL_PERIOD_S: f32 = 5.0;
const ADDITIVE_INCREASE_VEH_MIN_PER_S: f32 = 6.0;
const MULTIPLICATIVE_DECREASE_MILD: f32 = 0.85;
const MULTIPLICATIVE_DECREASE_STRONG: f32 = 0.70;

const MIN_SPEED_MULT: f32 = 0.70;
const SPEED_DECREASE: f32 = 0.93;
const SPEED_INCREASE: f32 = 0.02;

const HARD_BRAKE_FRAC: f32 = 0.90;

#[derive(Debug, Clone, Default)]
pub(crate) struct SpawnerState {
    node_spawn_credit: Vec<f32>,
    controls: Vec<SpawnerControl>,
}

impl SpawnerState {
    pub(crate) fn reset(&mut self) {
        self.node_spawn_credit.clear();
        self.controls.clear();
    }

    fn prepare_for_network(&mut self, node_count: usize) {
        self.node_spawn_credit.resize(node_count, 0.0);
        self.controls
            .resize_with(node_count, SpawnerControl::default);
    }

    fn credits(&self) -> &[f32] {
        &self.node_spawn_credit
    }

    fn credits_mut(&mut self) -> &mut Vec<f32> {
        &mut self.node_spawn_credit
    }

    fn controls_mut(&mut self) -> &mut Vec<SpawnerControl> {
        &mut self.controls
    }

    fn control(&self, node_idx: usize) -> Option<&SpawnerControl> {
        self.controls.get(node_idx)
    }
}

/// Runtime adaptive tuning for one spawner node.
///
/// This implements a simple AIMD-style controller:
/// - Increase effective spawn rate when stable.
/// - Decrease when spawns are blocked or newly spawned vehicles "instantly break".
#[derive(Debug, Clone)]
struct SpawnerControl {
    effective_rate_veh_min: f32,
    speed_mult: f32,
    configured_rate_veh_min: f32,
    elapsed_s: f32,
    attempted: u32,
    spawned: u32,
    observed: u32,
    bad_observed: u32,
    watch_refs: Vec<(u32, String)>,
    cached_route_choices: Option<RouteChoices>,
}

impl Default for SpawnerControl {
    fn default() -> Self {
        Self {
            effective_rate_veh_min: f32::NAN,
            speed_mult: 1.0,
            configured_rate_veh_min: 0.0,
            elapsed_s: 0.0,
            attempted: 0,
            spawned: 0,
            observed: 0,
            bad_observed: 0,
            watch_refs: Vec::new(),
            cached_route_choices: None,
        }
    }
}

impl SpawnerControl {
    fn sync_with_config(&mut self, configured_rate_veh_min: f32) {
        self.configured_rate_veh_min = configured_rate_veh_min.max(0.0);
        if !self.effective_rate_veh_min.is_finite() {
            self.effective_rate_veh_min = self.configured_rate_veh_min;
        }
        self.effective_rate_veh_min = self
            .effective_rate_veh_min
            .clamp(0.0, self.configured_rate_veh_min);
        self.speed_mult = self.speed_mult.clamp(MIN_SPEED_MULT, 1.0);
    }

    fn record_attempt(&mut self, spawned: bool) {
        self.attempted = self.attempted.saturating_add(1);
        if spawned {
            self.spawned = self.spawned.saturating_add(1);
        }
    }

    fn record_observations(&mut self, observed: u32, bad: u32) {
        self.observed = self.observed.saturating_add(observed);
        self.bad_observed = self.bad_observed.saturating_add(bad.min(observed));
    }

    fn maybe_update(&mut self) {
        if self.configured_rate_veh_min <= 0.0 || self.elapsed_s < CONTROL_PERIOD_S {
            return;
        }

        let success_ratio = if self.attempted > 0 {
            (self.spawned as f32) / (self.attempted as f32)
        } else {
            1.0
        };
        let bad_ratio = if self.observed > 0 {
            (self.bad_observed as f32) / (self.observed as f32)
        } else {
            0.0
        };

        let mut new_rate = self.effective_rate_veh_min;
        if bad_ratio > 0.0 || success_ratio < 0.70 {
            new_rate *= MULTIPLICATIVE_DECREASE_STRONG;
            self.speed_mult = (self.speed_mult * SPEED_DECREASE).max(MIN_SPEED_MULT);
        } else if success_ratio < 0.95 {
            new_rate *= MULTIPLICATIVE_DECREASE_MILD;
            self.speed_mult = (self.speed_mult * SPEED_DECREASE).max(MIN_SPEED_MULT);
        } else {
            new_rate += ADDITIVE_INCREASE_VEH_MIN_PER_S * CONTROL_PERIOD_S;
            self.speed_mult = (self.speed_mult + SPEED_INCREASE).min(1.0);
        }

        self.effective_rate_veh_min = new_rate.clamp(0.0, self.configured_rate_veh_min);

        self.elapsed_s = (self.elapsed_s - CONTROL_PERIOD_S).max(0.0);
        self.attempted = 0;
        self.spawned = 0;
        self.observed = 0;
        self.bad_observed = 0;
    }
}

/// Advances spawner processes and injects vehicles using the default adaptive controller.
pub(crate) fn tick_spawners(
    network: &mut Network,
    config: &SimulationConfig,
    state: &mut SpawnerState,
    dt: f32,
    sim_step: u64,
) -> u32 {
    state.prepare_for_network(network.road.nodes.len());
    tick_spawners_adaptive(network, config, state, dt, sim_step)
}

fn tick_spawners_adaptive(
    network: &mut Network,
    config: &SimulationConfig,
    state: &mut SpawnerState,
    dt: f32,
    sim_step: u64,
) -> u32 {
    ensure_spawner_node_cache(network);
    let spawner_nodes = network.traffic.workspace.spawner_node_indices.clone();
    observe_recent_spawns(network, config, state.controls_mut(), &spawner_nodes);
    ensure_spawner_route_choice_cache(network, state.controls_mut(), &spawner_nodes);

    let max_active_vehicles = config.max_active_vehicles;
    let current_vehicle_count = network.traffic.vehicles.len();
    let mut jobs: Vec<(usize, f32, u32)> = Vec::new();

    for &i in &spawner_nodes {
        let Some(cfg) = (match &network.road.nodes[i].role {
            NodeRole::Spawner(c) | NodeRole::SpawnDespawner(c) => Some(c),
            _ => None,
        }) else {
            continue;
        };
        if !cfg.enabled {
            state.credits_mut()[i] = 0.0;
            continue;
        }

        let configured_rate = if cfg.dynamic {
            let cap = cfg.spawn_rate.max(0.0);
            network.auto_spawner_rate_veh_min(i).min(cap)
        } else {
            cfg.spawn_rate.max(0.0)
        };
        let (effective_rate, speed_mult) = {
            let ctrl = &mut state.controls_mut()[i];
            ctrl.sync_with_config(configured_rate);
            ctrl.elapsed_s = (ctrl.elapsed_s + dt.max(0.0)).max(0.0);
            (ctrl.effective_rate_veh_min, ctrl.speed_mult)
        };
        if effective_rate <= 0.0 {
            continue;
        }

        let max_credit = (effective_rate / 60.0) * MAX_BACKLOG_S;
        state.credits_mut()[i] =
            (state.credits()[i] + (dt * effective_rate / 60.0)).clamp(0.0, max_credit);

        if max_active_vehicles > 0 && current_vehicle_count >= max_active_vehicles as usize {
            continue;
        }

        let count = (state.credits()[i].floor() as u32).min(MAX_ATTEMPTS_PER_NODE_PER_TICK);
        if count == 0 {
            continue;
        }

        let entry_speed_ratio =
            (config.vehicle_spawn.entry_speed_ratio * speed_mult).clamp(0.0, 1.0);
        jobs.push((i, entry_speed_ratio, count));
    }

    let base_seed = config.spawn_seed ^ sim_step;
    let mut planned: Vec<(u64, usize, f32)> = Vec::new();
    for (node_idx, entry_speed_ratio, count) in jobs {
        if state
            .control(node_idx)
            .and_then(|ctrl| ctrl.cached_route_choices.as_ref())
            .is_none()
        {
            continue;
        }

        for local_idx in 0..count {
            let seed = mix64(base_seed ^ ((node_idx as u64) << 32) ^ local_idx as u64);
            planned.push((seed, node_idx, entry_speed_ratio));
        }
    }

    planned.sort_unstable_by_key(|(seed, _, _)| *seed);

    let mut spawned = 0_u32;
    for (seed, node_idx, entry_speed_ratio) in planned {
        if max_active_vehicles > 0 && network.traffic.vehicles.len() >= max_active_vehicles as usize
        {
            continue;
        }
        let Some(route) = state
            .control(node_idx)
            .and_then(|ctrl| ctrl.cached_route_choices.as_ref())
            .and_then(|choices| sample_route_choice(choices, seed))
        else {
            continue;
        };
        let did_spawn = spawn_vehicle(
            network,
            config,
            SpawnVehicleRequest {
                node_idx,
                route,
                seed,
                entry_speed_ratio,
            },
        );
        state.controls_mut()[node_idx].record_attempt(did_spawn);
        if did_spawn {
            spawned += 1;
            state.credits_mut()[node_idx] = (state.credits()[node_idx] - 1.0).max(0.0);
            let idx = network.traffic.vehicles.len().saturating_sub(1);
            if let Some(vehicle) = network.traffic.vehicles.get(idx) {
                state.controls_mut()[node_idx]
                    .watch_refs
                    .push((idx as u32, vehicle.id.clone()));
            }
        }
    }

    for ctrl in state.controls_mut().iter_mut() {
        ctrl.maybe_update();
    }

    spawned
}

fn ensure_spawner_node_cache(network: &mut Network) {
    let workspace = &mut network.traffic.workspace;
    if workspace.spawner_node_cache_built {
        return;
    }

    workspace.spawner_node_indices.clear();
    for (idx, node) in network.road.nodes.iter().enumerate() {
        if matches!(
            node.role,
            NodeRole::Spawner(_) | NodeRole::SpawnDespawner(_)
        ) {
            workspace.spawner_node_indices.push(idx);
        }
    }
    workspace.spawner_node_cache_built = true;
}

fn ensure_spawner_route_choice_cache(
    network: &Network,
    controls: &mut [SpawnerControl],
    spawner_nodes: &[usize],
) {
    let mut missing_nodes = Vec::new();
    for &node_idx in spawner_nodes {
        if controls[node_idx].cached_route_choices.is_none() {
            missing_nodes.push(node_idx);
        }
    }
    if missing_nodes.is_empty() {
        return;
    }

    let use_parallel = parallel_policy().use_parallel_route_cache(missing_nodes.len());
    let built = install_if_parallel(use_parallel, || {
        if use_parallel {
            missing_nodes
                .par_iter()
                .map(|&node_idx| (node_idx, build_route_choices(network, node_idx)))
                .collect::<Vec<_>>()
        } else {
            missing_nodes
                .iter()
                .map(|&node_idx| (node_idx, build_route_choices(network, node_idx)))
                .collect::<Vec<_>>()
        }
    });

    for (node_idx, choices) in built {
        controls[node_idx].cached_route_choices = choices;
    }
}

fn observe_recent_spawns(
    network: &Network,
    config: &SimulationConfig,
    controls: &mut [SpawnerControl],
    spawner_nodes: &[usize],
) {
    let brake_threshold = -HARD_BRAKE_FRAC * config.driving_behavior.emergency_decel.max(0.1);
    for &node_idx in spawner_nodes {
        let ctrl = &mut controls[node_idx];
        if ctrl.watch_refs.is_empty() {
            continue;
        }

        let mut observed = 0_u32;
        let mut bad = 0_u32;

        for (idx, id) in ctrl.watch_refs.drain(..) {
            let idx = idx as usize;
            let Some(vehicle) = network.traffic.vehicles.get(idx) else {
                continue;
            };
            if vehicle.id != id {
                continue;
            }

            observed = observed.saturating_add(1);
            if vehicle.acceleration <= brake_threshold {
                bad = bad.saturating_add(1);
            }
        }

        ctrl.record_observations(observed, bad);
    }
}

#[inline]
fn mix64(mut x: u64) -> u64 {
    // SplitMix64 finalizer constants give stable, deterministic per-spawn seed
    // diffusion without constructing another RNG. Original source:
    // http://xorshift.di.unimi.it/splitmix64.c
    x = x.wrapping_add(0x9E3779B97F4A7C15);
    let mut z = x;
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58476D1CE4E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D049BB133111EB);
    z ^ (z >> 31)
}
