use crate::config::SimulationConfig;
use crate::simulation::domain::{CooperationLevel, VehicleIndex, VehicleRef, YieldRequest};
use crate::simulation::network::Network;

#[derive(Clone, Copy)]
pub(super) struct GapBounds {
    pub(super) leader: Option<VehicleIndex>,
    pub(super) follower: Option<VehicleIndex>,
}

pub(super) struct SubjectAccelCapInput<'a> {
    pub(super) network: &'a Network,
    pub(super) config: &'a SimulationConfig,
    pub(super) subject_index: VehicleIndex,
    pub(super) bounds: GapBounds,
    pub(super) gl_min: f32,
    pub(super) gf_min: f32,
    pub(super) dt: f32,
    pub(super) subject_len: f32,
}

pub(super) struct YieldRequestInput<'a> {
    pub(super) network: &'a Network,
    pub(super) config: &'a SimulationConfig,
    pub(super) cooperation: CooperationLevel,
    pub(super) follower_index: VehicleIndex,
    pub(super) subject_velocity: f32,
    pub(super) follower_velocity: f32,
    pub(super) follower_gap: f32,
    pub(super) min_follower_gap: f32,
    pub(super) time_to_boundary_s: f32,
    pub(super) subject_aggressivity: f32,
}

pub(super) fn min_gaps(config: &SimulationConfig, vs: f32, vl: f32, vf: f32) -> (f32, f32) {
    let lc = &config.lane_change;
    let gl_min = lc.min_gap_m
        + if vs > vl {
            lc.leader_gap_speed_coeff * (vs - vl)
        } else {
            0.0
        };
    let gf_min = lc.min_gap_m
        + if vf > vs {
            lc.follower_gap_speed_coeff * (vf - vs)
        } else {
            0.0
        };
    (gl_min.max(0.0), gf_min.max(0.0))
}

pub(super) fn subject_accel_cap(input: SubjectAccelCapInput<'_>) -> (f32, f32) {
    let SubjectAccelCapInput {
        network,
        config,
        subject_index,
        bounds,
        gl_min,
        gf_min,
        dt,
        subject_len,
    } = input;
    let subject = &network.traffic.vehicles[subject_index];
    let s_pos = subject.displacement;

    let subject_center_low = bounds
        .follower
        .map(|idx| {
            let follower = &network.traffic.vehicles[idx];
            follower.displacement + follower.length / 2.0 + gf_min + subject_len / 2.0
        })
        .unwrap_or(f32::NEG_INFINITY);
    let subject_center_high = bounds
        .leader
        .map(|idx| {
            let leader = &network.traffic.vehicles[idx];
            leader.displacement - leader.length / 2.0 - gl_min - subject_len / 2.0
        })
        .unwrap_or(f32::INFINITY);

    let (dx, vmp, amp) = if s_pos > subject_center_high {
        let leader_idx = bounds.leader.unwrap();
        let leader = &network.traffic.vehicles[leader_idx];
        (
            subject_center_high - s_pos,
            leader.velocity,
            leader.acceleration,
        )
    } else if s_pos < subject_center_low {
        let follower_idx = bounds.follower.unwrap();
        let follower = &network.traffic.vehicles[follower_idx];
        (
            subject_center_low - s_pos,
            follower.velocity,
            follower.acceleration,
        )
    } else {
        (0.0, subject.velocity, subject.acceleration)
    };

    let dt2 = (dt * dt).max(1e-6);
    let raw = 2.0 * (dx + vmp * dt + 0.5 * amp * dt2 - subject.velocity * dt) / dt2;
    let lower = -config.driving_behavior.emergency_decel;
    let upper = subject.idm.a;
    (raw.clamp(lower, upper), dx)
}

pub(super) fn select_yield_request(input: YieldRequestInput<'_>) -> Option<YieldRequest> {
    let YieldRequestInput {
        network,
        config,
        cooperation,
        follower_index,
        subject_velocity: vs,
        follower_velocity: vf,
        follower_gap: g0f,
        min_follower_gap: gf_min_subject,
        time_to_boundary_s,
        subject_aggressivity,
    } = input;
    if cooperation == CooperationLevel::None {
        return None;
    }

    let follower = &network.traffic.vehicles[follower_index];
    let lc = &config.lane_change;
    let urgency = (1.0 - time_to_boundary_s / lc.courtesy_start_ttc_s.max(1.0)).clamp(0.0, 1.0);

    let (dv, braking_ms2) = match cooperation {
        CooperationLevel::UrgentCourtesy => {
            let dv = lc.base_dv_ms * (0.7 + 0.8 * subject_aggressivity).clamp(0.2, 2.0);
            let braking = follower.idm.b
                + subject_aggressivity
                    * 0.6
                    * (config.driving_behavior.emergency_decel - follower.idm.b).max(0.0);
            (dv, braking)
        }
        CooperationLevel::Courtesy => {
            let agg = follower.aggressivity.clamp(0.0, 1.0);
            let dv = lc.base_dv_ms * (1.0 - 0.7 * agg).max(0.0) * (0.5 + 0.5 * urgency);
            let braking = follower.idm.b
                + (1.0 - agg)
                    * 0.5
                    * (config.driving_behavior.emergency_decel - follower.idm.b).max(0.0);
            (dv, braking)
        }
        CooperationLevel::None => return None,
    };

    let braking_ms2 = braking_ms2.max(0.1);
    let dt_s = (dv / braking_ms2).max(0.0);
    if dt_s <= 0.0 || time_to_boundary_s < dt_s || g0f >= gf_min_subject {
        return None;
    }

    let gf_after = g0f - (vf * dt_s - 0.5 * braking_ms2 * dt_s * dt_s) + vs * dt_s;
    let gf_min_follow = lc.min_gap_m
        + if vf > vs {
            lc.follower_gap_speed_coeff * (vf - vs)
        } else {
            0.0
        };
    if gf_after < gf_min_follow {
        return None;
    }

    Some(YieldRequest {
        follower: VehicleRef::new(follower_index, follower.id.clone()),
        cooperation,
        braking_ms2,
        remaining_s: dt_s,
    })
}

pub(super) fn queue_accel_cap(
    config: &SimulationConfig,
    distance_to_boundary_m: f32,
    speed: f32,
    subject_max_accel: f32,
) -> f32 {
    let remaining = (distance_to_boundary_m - config.lane_change.queue_buffer_m).max(0.1);
    let required = -(speed * speed) / (2.0 * remaining);
    required.clamp(-config.driving_behavior.emergency_decel, subject_max_accel)
}
