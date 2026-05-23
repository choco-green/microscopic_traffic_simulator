mod context;
mod courtesy;
mod gap_eval;
mod intent;
mod planner;

use crate::config::SimulationConfig;
use crate::simulation::domain::{
    CooperationLevel, Direction, LaneChangeOutcome, LaneChangeReason, LaneIndex, VehicleIndex,
    VehicleRef,
};
use crate::simulation::network::Network;
use crate::simulation::parallel::{install_if_parallel, parallel_policy};
use planner::compute_vehicle_lane_change;
use rayon::prelude::*;

#[derive(Clone)]
pub struct LaneChangeEvent {
    pub vehicle_id: String,
    pub connection_id: String,
    pub direction: Direction,
    pub from_lane: LaneIndex,
    pub to_lane: LaneIndex,
    pub displacement_m: f32,
    pub velocity_ms: f32,
    pub acceleration_ms2: f32,
    pub decision: &'static str,
    pub reason: LaneChangeReason,
    pub cooperation: CooperationLevel,
    pub outcome: LaneChangeOutcome,
    pub incentive: f32,
    pub threshold: f32,
    pub current_leader_gap_m: f32,
    pub target_leader_gap_m: f32,
    pub target_follower_gap_m: f32,
    pub must_merge: bool,
    pub should_yield: bool,
    pub merge_urgency: f32,
    pub yield_urgency: f32,
    pub current_lane_accel_ms2: f32,
    pub target_lane_accel_ms2: f32,
    pub old_follower_before_ms2: f32,
    pub old_follower_after_ms2: f32,
    pub new_follower_before_ms2: f32,
    pub new_follower_after_ms2: f32,
}

#[derive(Clone)]
pub(crate) struct LaneChangeDecision {
    pub(super) vehicle_index: VehicleIndex,
    target_lane: LaneIndex,
    settle: bool,
    settle_follower: Option<VehicleRef>,
    reason: LaneChangeReason,
    cooperation: CooperationLevel,
    urgency: f32,
    score: f32,
    pub(super) event: Option<LaneChangeEvent>,
}

impl LaneChangeDecision {
    fn is_mandatory(&self) -> bool {
        self.reason != LaneChangeReason::Discretionary
    }
}

pub(crate) fn compute_lane_changes(
    network: &mut Network,
    config: &SimulationConfig,
    dt: f32,
) -> Vec<LaneChangeDecision> {
    let vehicle_count = network.traffic.vehicles.len();
    if vehicle_count == 0 {
        return Vec::new();
    }

    let mut results = vec![(None, None); vehicle_count];
    let use_parallel = parallel_policy().use_parallel(vehicle_count);
    {
        let net: &Network = &*network;
        if use_parallel {
            install_if_parallel(true, || {
                results
                    .par_iter_mut()
                    .with_min_len(parallel_policy().chunk_size)
                    .enumerate()
                    .for_each(|(vi, slot)| {
                        *slot = compute_vehicle_lane_change(net, config, vi, dt)
                    });
            });
        } else {
            for (vi, slot) in results.iter_mut().enumerate() {
                *slot = compute_vehicle_lane_change(net, config, vi, dt);
            }
        }
    }

    let mut decisions = Vec::with_capacity(results.len());
    for (vi, (reservation, decision)) in results.into_iter().enumerate() {
        network.traffic.vehicles[vi].lane_change.reservation = reservation;
        if let Some(decision) = decision {
            decisions.push(decision);
        }
    }

    filter_conflicting_lane_changes(network, &mut decisions);
    decisions
}

pub(crate) fn apply_lane_changes(
    network: &mut Network,
    config: &SimulationConfig,
    lane_changes: &[LaneChangeDecision],
) {
    let settle_duration = config.lane_change.settle_duration_s.max(0.0);
    for decision in lane_changes {
        let vehicle = &mut network.traffic.vehicles[decision.vehicle_index];
        vehicle.lane = decision.target_lane;
        vehicle.lane_change.cooldown_s = vehicle.lane_change_params.cooldown;
        vehicle.lane_change.reservation = None;
        if decision.settle && settle_duration > 0.0 {
            vehicle.lane_change.settle_s = settle_duration;
            if let Some(ref follower_ref) = decision.settle_follower {
                let idx = follower_ref.index as usize;
                if idx < network.traffic.vehicles.len()
                    && network.traffic.vehicles[idx].id == follower_ref.id
                {
                    network.traffic.vehicles[idx].lane_change.settle_s = settle_duration;
                }
            }
        }
    }
}

fn filter_conflicting_lane_changes(network: &Network, lane_changes: &mut Vec<LaneChangeDecision>) {
    if lane_changes.len() < 2 {
        return;
    }

    let mut entries: Vec<(usize, usize, usize, u8, f32, f32)> = lane_changes
        .iter()
        .enumerate()
        .map(|(idx, decision)| {
            let v = &network.traffic.vehicles[decision.vehicle_index];
            (
                idx,
                v.connection,
                v.direction.as_bit(),
                decision.target_lane,
                v.displacement,
                v.length,
            )
        })
        .collect();

    entries.sort_unstable_by(|a, b| {
        a.1.cmp(&b.1)
            .then(a.2.cmp(&b.2))
            .then(a.3.cmp(&b.3))
            .then(a.4.total_cmp(&b.4))
    });

    let mut rejected = vec![false; lane_changes.len()];
    let mut rejected_count = 0;
    for window in entries.windows(2) {
        let (idx_a, conn_a, dir_a, lane_a, disp_a, len_a) = window[0];
        let (idx_b, conn_b, dir_b, lane_b, disp_b, len_b) = window[1];

        if conn_a != conn_b
            || dir_a != dir_b
            || lane_a != lane_b
            || rejected[idx_a]
            || rejected[idx_b]
        {
            continue;
        }

        let gap = disp_b - disp_a - (len_a + len_b) / 2.0;
        if gap >= 0.0 {
            continue;
        }

        let reject_b = compare_priority(&lane_changes[idx_a], &lane_changes[idx_b]);
        let rejected_index = if reject_b { idx_b } else { idx_a };
        if !rejected[rejected_index] {
            rejected[rejected_index] = true;
            rejected_count += 1;
        }
    }

    if rejected_count == 0 {
        return;
    }

    let original = std::mem::take(lane_changes);
    lane_changes.reserve(original.len().saturating_sub(rejected_count));
    for (idx, decision) in original.into_iter().enumerate() {
        if !rejected[idx] {
            lane_changes.push(decision);
        }
    }
}

fn compare_priority(a: &LaneChangeDecision, b: &LaneChangeDecision) -> bool {
    let pa = (
        a.is_mandatory() as u8,
        cooperation_rank(a.cooperation),
        a.urgency,
        a.score,
    );
    let pb = (
        b.is_mandatory() as u8,
        cooperation_rank(b.cooperation),
        b.urgency,
        b.score,
    );
    pb < pa
}

fn cooperation_rank(level: CooperationLevel) -> u8 {
    match level {
        CooperationLevel::UrgentCourtesy => 2,
        CooperationLevel::Courtesy => 1,
        CooperationLevel::None => 0,
    }
}
