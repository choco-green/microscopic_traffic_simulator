use crate::simulation::domain::Vehicle;
use crate::simulation::network::Network;
use crate::simulation::parallel::{install_if_parallel, parallel_policy};
use rayon::prelude::*;

/// Updates velocity, position, emissions, and cooldown.
///
/// Time: O(V). Space: O(1) extra.
pub fn integrate_positions(network: &mut Network, dt: f32) {
    let use_parallel = parallel_policy().use_parallel(network.traffic.vehicles.len());
    if use_parallel {
        install_if_parallel(true, || {
            network
                .traffic
                .vehicles
                .par_iter_mut()
                .with_min_len(parallel_policy().chunk_size)
                .for_each(|v| integrate_vehicle(v, dt));
        });
    } else {
        for vehicle in &mut network.traffic.vehicles {
            integrate_vehicle(vehicle, dt);
        }
    }
}

fn integrate_vehicle(v: &mut Vehicle, dt: f32) {
    v.velocity = (v.velocity + v.acceleration * dt).max(0.0);
    let dist = v.velocity * dt;
    v.displacement += dist;
    v.distance_m += dist;
    if dist > 0.0 && v.emission_base > 0.0 {
        // This is a lightweight relative emissions approximation, not an
        // inventory-grade model. Keep the speed and acceleration corrections
        // local so future calibration can replace them in one place.
        let v_kmh = v.velocity * 3.6;
        let speed_correction = 1.0 + 0.5 * ((v_kmh - 60.0) / 60.0).powi(2);
        let accel_correction = 1.0 + 0.05 * v.acceleration.max(0.0);
        v.emissions_g += v.emission_base * speed_correction * accel_correction * dist;
    }
    v.lane_change.cooldown_s = (v.lane_change.cooldown_s - dt).max(0.0);
    v.lane_change.settle_s = (v.lane_change.settle_s - dt).max(0.0);
    if let Some(reservation) = v.lane_change.reservation.as_mut()
        && let Some(request) = reservation.yield_request.as_mut()
    {
        request.remaining_s = (request.remaining_s - dt).max(0.0);
        if request.remaining_s <= 0.0 {
            reservation.yield_request = None;
        }
    }
}
