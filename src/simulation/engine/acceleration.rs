use super::effective_leader::find_effective_leader;
use super::lane_neighbors::precomputed_leader;
use crate::config::SimulationConfig;
use crate::simulation::domain::{LARGE_GAP, Vehicle};
use crate::simulation::network::Network;
use crate::simulation::parallel::{install_if_parallel, parallel_policy};
use rayon::prelude::*;

/// Computes and applies IDM accelerations to all vehicles in-place.
pub fn compute_and_apply_accelerations(network: &mut Network, config: &SimulationConfig) {
    let vehicle_count = network.traffic.vehicles.len();

    let mut follower_caps = std::mem::take(&mut network.traffic.workspace.accel_follower_caps);
    let mut accel_values = std::mem::take(&mut network.traffic.workspace.accel_values);

    follower_caps.resize(vehicle_count, f32::INFINITY);
    follower_caps.fill(f32::INFINITY);

    // Lane-change reservations are produced before acceleration is solved. Apply
    // courtesy braking here so the subject and requested follower respond in the
    // same tick; the ID check keeps stale indexes from affecting a recycled slot.
    for subject in &network.traffic.vehicles {
        let Some(reservation) = &subject.lane_change.reservation else {
            continue;
        };
        let Some(request) = &reservation.yield_request else {
            continue;
        };
        if request.remaining_s <= 0.0 {
            continue;
        }
        let idx = request.follower.index as usize;
        if idx < network.traffic.vehicles.len()
            && network.traffic.vehicles[idx].id == request.follower.id
        {
            follower_caps[idx] = follower_caps[idx].min(-request.braking_ms2.abs());
        }
    }

    accel_values.resize(vehicle_count, 0.0);

    let use_parallel = parallel_policy().use_parallel(vehicle_count);
    {
        let net: &Network = &*network;
        let vehicles = &net.traffic.vehicles;
        let caps = &follower_caps;
        if use_parallel {
            install_if_parallel(true, || {
                accel_values
                    .par_iter_mut()
                    .with_min_len(parallel_policy().chunk_size)
                    .enumerate()
                    .for_each(|(i, out)| {
                        *out = compute_vehicle_acceleration(net, config, vehicles, caps, i);
                    });
            });
        } else {
            for (i, out) in accel_values.iter_mut().enumerate() {
                *out = compute_vehicle_acceleration(net, config, vehicles, caps, i);
            }
        }
    }

    network.traffic.workspace.accel_follower_caps = follower_caps;
    network.traffic.workspace.accel_values = accel_values;

    let accels = &network.traffic.workspace.accel_values;
    network
        .traffic
        .vehicles
        .iter_mut()
        .zip(accels.iter().copied())
        .for_each(|(v, a)| v.acceleration = a);
}

fn compute_vehicle_acceleration(
    net: &Network,
    config: &SimulationConfig,
    vehicles: &[Vehicle],
    caps: &[f32],
    index: usize,
) -> f32 {
    let v = &vehicles[index];
    let conn = &net.road.connections[v.connection];
    let v0 = conn.speed_limit.min(v.max_speed_limit);
    let idm = v.idm;
    let same_lane = precomputed_leader(v, vehicles);

    let (gap, dv) = find_effective_leader(net, config, v, same_lane).unwrap_or((LARGE_GAP, 0.0));

    let a_raw = idm.acceleration(v.velocity, gap, dv, v0);
    let lower = if v.lane_change.settle_s > 0.0 {
        // During post-merge settling the vehicle may already be inside the IDM
        // desired gap. Use the physical minimum gap here so the settle period
        // smooths the merge instead of triggering unnecessary emergency braking.
        if gap < idm.s0 {
            -config.driving_behavior.emergency_decel
        } else {
            -idm.b
        }
    } else {
        let s_star = idm.desired_gap(v.velocity, dv);
        if gap < s_star {
            -config.driving_behavior.emergency_decel
        } else {
            -idm.b
        }
    };
    let mut a = a_raw.clamp(lower, idm.a);

    if let Some(reservation) = &v.lane_change.reservation {
        a = a.min(reservation.subject_accel_cap);
        if let Some(queue_accel_cap) = reservation.queue_accel_cap {
            a = a.min(queue_accel_cap);
        }
    }
    a.min(caps[index])
}
