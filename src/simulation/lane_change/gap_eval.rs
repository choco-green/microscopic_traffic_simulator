use super::courtesy::{self, GapBounds};
use crate::config::SimulationConfig;
use crate::simulation::domain::{
    CooperationLevel, Direction, LARGE_GAP, LaneKey, VehicleIndex, YieldRequest,
};
use crate::simulation::engine::{
    FollowerInfo, LaneNeighborQuery, LeaderInfo, lane_follower, lane_leader,
};
use crate::simulation::network::Network;

#[derive(Clone, Copy)]
pub(super) struct LaneSlotAccels {
    pub(super) a_ego: f32,
    pub(super) a_fol_with_ego: f32,
    pub(super) a_fol_free: f32,
    pub(super) leader_gap: f32,
}

pub(super) struct CurrentLaneEval {
    pub(super) slot: LaneSlotAccels,
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum GapStatus {
    SafeNow,
    NeedsCourtesy,
    Blocked,
}

pub(super) struct GapCandidate {
    pub(super) bounds: GapBounds,
    pub(super) status: GapStatus,
    pub(super) target_accel: f32,
    pub(super) new_follower_before: f32,
    pub(super) new_follower_after: f32,
    pub(super) leader_gap: f32,
    pub(super) follower_gap: f32,
    pub(super) subject_accel_cap: f32,
    pub(super) yield_request: Option<YieldRequest>,
}

pub(super) struct TargetGapScan {
    pub(super) subject_index: VehicleIndex,
    pub(super) target_lane: u8,
    pub(super) dt: f32,
    pub(super) cooperation: CooperationLevel,
    pub(super) time_to_boundary_s: f32,
    pub(super) allow_wait: bool,
}

#[derive(Clone)]
struct CandidateEval {
    status: GapStatus,
    target_accel: f32,
    new_follower_before: f32,
    new_follower_after: f32,
    leader_gap: f32,
    follower_gap: f32,
    subject_accel_cap: f32,
    yield_request: Option<YieldRequest>,
    follower_quality: f32,
}

struct CandidateEvalInput {
    subject_index: VehicleIndex,
    bounds: GapBounds,
    dt: f32,
    cooperation: CooperationLevel,
    time_to_boundary_s: f32,
    subject_aggressivity: f32,
    subject_len: f32,
    subject_accel: f32,
    allow_wait: bool,
}

pub(super) fn current_lane_eval(
    network: &Network,
    config: &SimulationConfig,
    vi: VehicleIndex,
    v0: f32,
) -> CurrentLaneEval {
    let v = &network.traffic.vehicles[vi];
    let query = LaneNeighborQuery::with_key(vi, v, LaneKey::new(v.connection, v.direction, v.lane));
    let leader = lane_leader(network, config, query);
    let follower = lane_follower(network, config, query);

    CurrentLaneEval {
        slot: compute_lane_slot_accels(network, vi, leader, follower, v0),
    }
}

pub(super) fn immediate_candidate(
    network: &Network,
    config: &SimulationConfig,
    vi: VehicleIndex,
    target_lane: u8,
    v0: f32,
    s0: f32,
    safe_decel: f32,
) -> GapCandidate {
    let vehicle = &network.traffic.vehicles[vi];
    let key = LaneKey::new(vehicle.connection, vehicle.direction, target_lane);
    let query = LaneNeighborQuery::with_key(vi, vehicle, key);
    let leader = lane_leader(network, config, query);
    let follower = lane_follower(network, config, query);
    let slot = compute_candidate(network, vi, leader, follower, v0, s0, safe_decel);
    let bounds = GapBounds {
        leader: same_connection_lane_leader(network, query),
        follower: same_connection_lane_follower(network, query),
    };

    GapCandidate {
        bounds,
        status: if slot.safety_block.is_some() {
            GapStatus::Blocked
        } else {
            GapStatus::SafeNow
        },
        target_accel: slot.a_ego_t,
        new_follower_before: slot.a_new_fol_before,
        new_follower_after: slot.a_new_fol_after,
        leader_gap: slot.leader_gap,
        follower_gap: slot.follower_gap,
        subject_accel_cap: slot.a_ego_t,
        yield_request: None,
    }
}

pub(super) fn scan_target_gap(
    network: &Network,
    config: &SimulationConfig,
    scan: TargetGapScan,
) -> Option<GapCandidate> {
    let TargetGapScan {
        subject_index,
        target_lane,
        dt,
        cooperation,
        time_to_boundary_s,
        allow_wait,
    } = scan;
    let (connection, direction, velocity, length, acceleration, aggressivity) = {
        let v = &network.traffic.vehicles[subject_index];
        (
            v.connection,
            v.direction,
            v.velocity,
            v.length,
            v.acceleration,
            v.aggressivity.clamp(0.0, 1.0),
        )
    };

    let visibility = config.lane_change.gap_visibility_m.max(0.0);
    let initial = gap_beside_subject(network, subject_index, connection, direction, target_lane);

    let target_lane_speed = initial
        .leader
        .map(|idx| network.traffic.vehicles[idx].velocity)
        .or_else(|| {
            initial
                .follower
                .map(|idx| network.traffic.vehicles[idx].velocity)
        })
        .unwrap_or(velocity);
    let scan_downstream = target_lane_speed < velocity;

    let mut best: Option<(GapBounds, CandidateEval)> = None;
    let mut current = initial;
    for _ in 0..24 {
        if !gap_within_visibility(network, subject_index, connection, current, visibility) {
            break;
        }

        let eval = evaluate_gap_candidate(
            network,
            config,
            CandidateEvalInput {
                subject_index,
                bounds: current,
                dt,
                cooperation,
                time_to_boundary_s,
                subject_aggressivity: aggressivity,
                subject_len: length,
                subject_accel: acceleration,
                allow_wait,
            },
        );
        best = pick_better_candidate(best, (current, eval));

        current = if scan_downstream {
            next_gap_downstream(network, connection, direction, target_lane, current)
        } else {
            next_gap_upstream(network, connection, direction, target_lane, current)
        }
        .unwrap_or(current);

        if current.leader
            == best
                .as_ref()
                .map(|(bounds, _)| bounds.leader)
                .unwrap_or(None)
            && current.follower
                == best
                    .as_ref()
                    .map(|(bounds, _)| bounds.follower)
                    .unwrap_or(None)
        {
            break;
        }
    }

    best.map(|(bounds, eval)| GapCandidate {
        bounds,
        status: eval.status,
        target_accel: eval.target_accel,
        new_follower_before: eval.new_follower_before,
        new_follower_after: eval.new_follower_after,
        leader_gap: eval.leader_gap,
        follower_gap: eval.follower_gap,
        subject_accel_cap: eval.subject_accel_cap,
        yield_request: eval.yield_request,
    })
}

pub(super) fn lane_change_incentive(
    current: &CurrentLaneEval,
    candidate: &GapCandidate,
    politeness: f32,
) -> f32 {
    // MOBIL-style incentive: ego acceleration benefit plus the
    // politeness-weighted effect on the old and new followers.
    let ego_gain = candidate.target_accel - current.slot.a_ego;
    let new_follower_impact =
        politeness * (candidate.new_follower_after - candidate.new_follower_before);
    let old_follower_relief = politeness * (current.slot.a_fol_free - current.slot.a_fol_with_ego);

    ego_gain + new_follower_impact + old_follower_relief
}

struct CandidateResult {
    a_ego_t: f32,
    a_new_fol_before: f32,
    a_new_fol_after: f32,
    leader_gap: f32,
    follower_gap: f32,
    safety_block: Option<&'static str>,
}

fn compute_lane_slot_accels(
    network: &Network,
    vi: VehicleIndex,
    leader: Option<LeaderInfo>,
    follower: Option<FollowerInfo>,
    v0: f32,
) -> LaneSlotAccels {
    let v = &network.traffic.vehicles[vi];
    let idm = v.idm;

    let (leader_gap, leader_speed) = leader
        .as_ref()
        .map(|l| (l.gap, l.speed))
        .unwrap_or((LARGE_GAP, v.velocity));

    let a_ego = idm.acceleration(v.velocity, leader_gap, v.velocity - leader_speed, v0);

    let (a_fol_with_ego, a_fol_free) = match follower {
        Some(fi) => {
            let fv = &network.traffic.vehicles[fi.index];
            let f_idm = fv.idm;
            let f_v0 = network.road.connections[fv.connection]
                .speed_limit
                .min(fv.max_speed_limit);

            let with_ego = f_idm.acceleration(fv.velocity, fi.gap, fv.velocity - v.velocity, f_v0);
            let free = if leader_gap < LARGE_GAP {
                let combined = (fi.gap + v.length + leader_gap).max(0.1);
                f_idm.acceleration(fv.velocity, combined, fv.velocity - leader_speed, f_v0)
            } else {
                f_idm.acceleration(fv.velocity, LARGE_GAP, 0.0, f_v0)
            };

            (with_ego, free)
        }
        None => (0.0, 0.0),
    };

    LaneSlotAccels {
        a_ego,
        a_fol_with_ego,
        a_fol_free,
        leader_gap,
    }
}

fn compute_candidate(
    network: &Network,
    vi: VehicleIndex,
    tgt_leader: Option<LeaderInfo>,
    tgt_follower: Option<FollowerInfo>,
    v0: f32,
    s0: f32,
    safe_decel: f32,
) -> CandidateResult {
    let follower_s0 = tgt_follower
        .as_ref()
        .map_or(0.0_f32, |fi| network.traffic.vehicles[fi.index].idm.s0);
    let follower_gap = tgt_follower.as_ref().map_or(f32::MAX, |fi| fi.gap);

    let slot = compute_lane_slot_accels(network, vi, tgt_leader, tgt_follower, v0);

    if slot.leader_gap < s0 {
        return CandidateResult {
            a_ego_t: 0.0,
            a_new_fol_before: 0.0,
            a_new_fol_after: 0.0,
            leader_gap: slot.leader_gap,
            follower_gap,
            safety_block: Some("gap < s0"),
        };
    }

    if follower_gap < follower_s0 {
        return CandidateResult {
            a_ego_t: 0.0,
            a_new_fol_before: slot.a_fol_free,
            a_new_fol_after: slot.a_fol_with_ego,
            leader_gap: slot.leader_gap,
            follower_gap,
            safety_block: Some("follower gap < s0"),
        };
    }

    if slot.a_ego < -safe_decel {
        return CandidateResult {
            a_ego_t: slot.a_ego,
            a_new_fol_before: 0.0,
            a_new_fol_after: 0.0,
            leader_gap: slot.leader_gap,
            follower_gap,
            safety_block: Some("ego unsafe decel"),
        };
    }

    if slot.a_fol_with_ego < -safe_decel {
        return CandidateResult {
            a_ego_t: slot.a_ego,
            a_new_fol_before: slot.a_fol_free,
            a_new_fol_after: slot.a_fol_with_ego,
            leader_gap: slot.leader_gap,
            follower_gap,
            safety_block: Some("new follower unsafe"),
        };
    }

    CandidateResult {
        a_ego_t: slot.a_ego,
        a_new_fol_before: slot.a_fol_free,
        a_new_fol_after: slot.a_fol_with_ego,
        leader_gap: slot.leader_gap,
        follower_gap,
        safety_block: None,
    }
}

fn gap_beside_subject(
    network: &Network,
    subject_index: VehicleIndex,
    connection: usize,
    direction: Direction,
    target_lane: u8,
) -> GapBounds {
    let subject_disp = network.traffic.vehicles[subject_index].displacement;
    let lane_slice = lane_slice(network, connection, direction, target_lane);
    let pos = lane_slice
        .partition_point(|&idx| network.traffic.vehicles[idx].displacement < subject_disp);
    let follower = if pos > 0 {
        Some(lane_slice[pos - 1])
    } else {
        None
    };
    let leader = lane_slice.get(pos).copied();
    GapBounds { leader, follower }
}

fn lane_slice(network: &Network, connection: usize, direction: Direction, lane: u8) -> &[usize] {
    let slice = network.sorted_vehicles_in_conn_dir(connection, direction);
    let start = slice.partition_point(|&vi| network.traffic.vehicles[vi].lane < lane);
    let end = slice.partition_point(|&vi| network.traffic.vehicles[vi].lane <= lane);
    &slice[start..end]
}

fn gap_within_visibility(
    network: &Network,
    subject_index: VehicleIndex,
    connection: usize,
    bounds: GapBounds,
    visibility_m: f32,
) -> bool {
    let subject_disp = network.traffic.vehicles[subject_index].displacement;
    let leader_ok = bounds.leader.is_none_or(|idx| {
        let v = &network.traffic.vehicles[idx];
        v.connection != connection || v.displacement - subject_disp <= visibility_m
    });
    let follower_ok = bounds.follower.is_none_or(|idx| {
        let v = &network.traffic.vehicles[idx];
        v.connection != connection || subject_disp - v.displacement <= visibility_m
    });
    leader_ok && follower_ok
}

fn next_gap_downstream(
    network: &Network,
    connection: usize,
    direction: Direction,
    target_lane: u8,
    current: GapBounds,
) -> Option<GapBounds> {
    let follower = current.leader?;
    let lane_slice = lane_slice(network, connection, direction, target_lane);
    let pos = lane_slice.iter().position(|&idx| idx == follower)?;
    let leader = lane_slice.get(pos + 1).copied()?;
    Some(GapBounds {
        leader: Some(leader),
        follower: Some(follower),
    })
}

fn next_gap_upstream(
    network: &Network,
    connection: usize,
    direction: Direction,
    target_lane: u8,
    current: GapBounds,
) -> Option<GapBounds> {
    let leader = current.follower?;
    let lane_slice = lane_slice(network, connection, direction, target_lane);
    let pos = lane_slice.iter().position(|&idx| idx == leader)?;
    let follower = pos
        .checked_sub(1)
        .and_then(|index| lane_slice.get(index).copied())?;
    Some(GapBounds {
        leader: Some(leader),
        follower: Some(follower),
    })
}

fn pick_better_candidate(
    best: Option<(GapBounds, CandidateEval)>,
    next: (GapBounds, CandidateEval),
) -> Option<(GapBounds, CandidateEval)> {
    match best {
        None => Some(next),
        Some((best_bounds, best_eval)) => {
            let next_eval = &next.1;
            let best_rank = gap_rank(&best_eval);
            let next_rank = gap_rank(next_eval);
            if next_rank > best_rank
                || (next_rank == best_rank
                    && next_eval.follower_quality > best_eval.follower_quality)
            {
                Some(next)
            } else {
                Some((best_bounds, best_eval))
            }
        }
    }
}

fn gap_rank(eval: &CandidateEval) -> u8 {
    match eval.status {
        GapStatus::SafeNow => 2,
        GapStatus::NeedsCourtesy => 1,
        GapStatus::Blocked => 0,
    }
}

fn evaluate_gap_candidate(
    network: &Network,
    config: &SimulationConfig,
    input: CandidateEvalInput,
) -> CandidateEval {
    let CandidateEvalInput {
        subject_index,
        bounds,
        dt,
        cooperation,
        time_to_boundary_s,
        subject_aggressivity,
        subject_len,
        subject_accel,
        allow_wait,
    } = input;
    let subject = &network.traffic.vehicles[subject_index];
    let vs = subject.velocity;
    let s_pos = subject.displacement;

    let (vl, g0l) = bounds
        .leader
        .map(|idx| {
            let leader = &network.traffic.vehicles[idx];
            let gap = leader.displacement - s_pos - (leader.length + subject_len) / 2.0;
            (leader.velocity, gap)
        })
        .unwrap_or((vs, LARGE_GAP));
    let (vf, g0f, follower_s0, follower_desired, follower_accel) = bounds
        .follower
        .map(|idx| {
            let follower = &network.traffic.vehicles[idx];
            let gap = s_pos - follower.displacement - (subject_len + follower.length) / 2.0;
            let desired = follower
                .idm
                .desired_gap(follower.velocity, follower.velocity - vs);
            (
                follower.velocity,
                gap,
                follower.idm.s0,
                desired,
                follower.acceleration,
            )
        })
        .unwrap_or((vs, LARGE_GAP, 0.0, 0.0, 0.0));

    let (gl_min, gf_min) = courtesy::min_gaps(config, vs, vl, vf);

    let gap_length_ok = match (bounds.leader, bounds.follower) {
        (Some(leader_idx), Some(follower_idx)) => {
            let leader = &network.traffic.vehicles[leader_idx];
            let follower = &network.traffic.vehicles[follower_idx];
            let total_gap = leader.displacement
                - follower.displacement
                - (leader.length + follower.length) / 2.0;
            total_gap >= gl_min + gf_min + subject_len
        }
        _ => true,
    };

    let (subject_accel_cap, dx) = courtesy::subject_accel_cap(courtesy::SubjectAccelCapInput {
        network,
        config,
        subject_index,
        bounds,
        gl_min,
        gf_min,
        dt,
        subject_len,
    });

    let yield_request = if let Some(follower_index) = bounds.follower
        && g0f > 0.0
        && g0f < gf_min
    {
        courtesy::select_yield_request(courtesy::YieldRequestInput {
            network,
            config,
            cooperation,
            follower_index,
            subject_velocity: vs,
            follower_velocity: vf,
            follower_gap: g0f,
            min_follower_gap: gf_min,
            time_to_boundary_s,
            subject_aggressivity,
        })
    } else {
        None
    };

    let a_s = subject_accel.min(subject_accel_cap);
    let a_f = yield_request
        .as_ref()
        .map(|request| -request.braking_ms2.abs())
        .unwrap_or(follower_accel);

    let gl = g0l + (vl - vs) * dt - 0.5 * a_s * dt * dt;
    let gf = g0f + (vs - vf) * dt + 0.5 * (a_s - a_f) * dt * dt;

    let feasible_now = gap_length_ok
        && dx.abs() <= 0.01
        && gl >= gl_min
        && gf >= gf_min
        && gl >= 0.0
        && gf >= 0.0
        && (bounds.follower.is_none() || gf >= follower_s0);

    let follower_quality = if bounds.follower.is_some() {
        gf - follower_desired
    } else {
        f32::MAX
    };

    let status = if feasible_now {
        GapStatus::SafeNow
    } else if allow_wait {
        GapStatus::NeedsCourtesy
    } else {
        GapStatus::Blocked
    };

    CandidateEval {
        status,
        target_accel: a_s,
        new_follower_before: follower_accel,
        new_follower_after: yield_request
            .as_ref()
            .map(|request| -request.braking_ms2.abs())
            .unwrap_or(follower_accel),
        leader_gap: g0l.max(0.0),
        follower_gap: g0f.max(0.0),
        subject_accel_cap,
        yield_request,
        follower_quality,
    }
}

fn same_connection_lane_leader(
    network: &Network,
    query: LaneNeighborQuery,
) -> Option<VehicleIndex> {
    let key = query.key();
    let connection = key.connection;
    let direction = key.direction;
    let lane = key.lane;
    let slice = lane_slice(network, connection, direction, lane);
    let position = slice.partition_point(|&vehicle_index| {
        network.traffic.vehicles[vehicle_index].displacement <= query.ego_displacement()
    });

    slice[position..]
        .iter()
        .find(|&&vehicle_index| vehicle_index != query.ego_index())
        .copied()
}

fn same_connection_lane_follower(
    network: &Network,
    query: LaneNeighborQuery,
) -> Option<VehicleIndex> {
    let key = query.key();
    let connection = key.connection;
    let direction = key.direction;
    let lane = key.lane;
    let slice = lane_slice(network, connection, direction, lane);
    let position = slice.partition_point(|&vehicle_index| {
        network.traffic.vehicles[vehicle_index].displacement < query.ego_displacement()
    });

    slice[..position]
        .iter()
        .rev()
        .find(|&&vehicle_index| vehicle_index != query.ego_index())
        .copied()
}
