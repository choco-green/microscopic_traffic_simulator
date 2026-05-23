use super::context::{RequiredLaneWindow, required_lane_window};
use super::courtesy;
use super::gap_eval::{self, CurrentLaneEval, GapCandidate, GapStatus};
use super::intent::{self, LaneChangeIntent};
use super::{LaneChangeDecision, LaneChangeEvent};
use crate::config::SimulationConfig;
use crate::simulation::domain::{
    CooperationLevel, LaneChangeOutcome, LaneChangeReason, LaneChangeReservation, VehicleIndex,
    VehicleRef,
};
use crate::simulation::network::Network;

pub(super) type LaneChangeEvalResult = (Option<LaneChangeReservation>, Option<LaneChangeDecision>);

struct DecisionBuildInput<'a> {
    vi: VehicleIndex,
    current: &'a CurrentLaneEval,
    candidate: &'a GapCandidate,
    intent: LaneChangeIntent,
    score: f32,
    outcome: LaneChangeOutcome,
}

pub(super) fn compute_vehicle_lane_change(
    network: &Network,
    config: &SimulationConfig,
    vi: VehicleIndex,
    dt: f32,
) -> LaneChangeEvalResult {
    let vehicle = &network.traffic.vehicles[vi];
    let connection = &network.road.connections[vehicle.connection];
    let lane_count = connection.lanes(vehicle.direction);
    if lane_count <= 1 {
        return (None, None);
    }

    if let Some(window) = required_lane_window(network, config, vehicle) {
        if vehicle.lane == window.required_lane {
            return (None, None);
        }
        if let Some(intent) = intent::mandatory_intent(config, vehicle, window) {
            return mandatory_lane_change(network, config, vi, dt, window, intent);
        }
    }

    if vehicle.lane_change.settle_s > 0.0 || vehicle.lane_change.cooldown_s > 0.0 {
        return (None, None);
    }

    discretionary_lane_change(network, config, vi, lane_count)
}

fn mandatory_lane_change(
    network: &Network,
    config: &SimulationConfig,
    vi: VehicleIndex,
    dt: f32,
    window: RequiredLaneWindow,
    intent: LaneChangeIntent,
) -> LaneChangeEvalResult {
    let vehicle = &network.traffic.vehicles[vi];
    let connection = &network.road.connections[vehicle.connection];
    let v0 = connection.speed_limit.min(vehicle.max_speed_limit);
    let current = gap_eval::current_lane_eval(network, config, vi, v0);
    let Some(candidate) = gap_eval::scan_target_gap(
        network,
        config,
        gap_eval::TargetGapScan {
            subject_index: vi,
            target_lane: intent.target_lane,
            dt,
            cooperation: intent.cooperation,
            time_to_boundary_s: window.time_to_boundary_s,
            allow_wait: true,
        },
    ) else {
        let reservation = queueing_reservation(network, config, vi, &intent, &window, None);
        return (Some(reservation), None);
    };

    match candidate.status {
        GapStatus::SafeNow => (
            None,
            Some(build_lane_change_decision(
                network,
                config,
                DecisionBuildInput {
                    vi,
                    current: &current,
                    candidate: &candidate,
                    intent,
                    score: 0.0,
                    outcome: LaneChangeOutcome::Executed,
                },
            )),
        ),
        GapStatus::NeedsCourtesy | GapStatus::Blocked => {
            let reservation = waiting_reservation(network, config, vi, &intent, &window, candidate);
            (Some(reservation), None)
        }
    }
}

fn discretionary_lane_change(
    network: &Network,
    config: &SimulationConfig,
    vi: VehicleIndex,
    lane_count: u8,
) -> LaneChangeEvalResult {
    let vehicle = &network.traffic.vehicles[vi];
    let connection = &network.road.connections[vehicle.connection];
    let v0 = connection.speed_limit.min(vehicle.max_speed_limit);
    let current = gap_eval::current_lane_eval(network, config, vi, v0);

    let mut best: Option<(LaneChangeIntent, GapCandidate, f32)> = None;
    for target_lane in [
        vehicle.lane.saturating_sub(1),
        vehicle.lane.saturating_add(1),
    ] {
        if target_lane == vehicle.lane || target_lane >= lane_count {
            continue;
        }

        let candidate = gap_eval::immediate_candidate(
            network,
            config,
            vi,
            target_lane,
            v0,
            vehicle.idm.s0,
            vehicle.lane_change_params.safe_decel,
        );
        if candidate.status != GapStatus::SafeNow {
            continue;
        }

        if target_lane < vehicle.lane && candidate.target_accel <= current.slot.a_ego {
            continue;
        }

        let keep_left_bias = if target_lane > vehicle.lane {
            vehicle.lane_change_params.keep_left_bias
        } else {
            0.0
        };
        let incentive = gap_eval::lane_change_incentive(
            &current,
            &candidate,
            vehicle.lane_change_params.politeness,
        );
        let score = incentive + keep_left_bias - 0.02;
        if score <= vehicle.lane_change_params.benefit_threshold {
            continue;
        }

        if best
            .as_ref()
            .map(|(_, _, best_score)| score > *best_score)
            .unwrap_or(true)
        {
            best = Some((
                intent::discretionary_intent(target_lane, score),
                candidate,
                score,
            ));
        }
    }

    if let Some((intent, candidate, score)) = best {
        return (
            None,
            Some(build_lane_change_decision(
                network,
                config,
                DecisionBuildInput {
                    vi,
                    current: &current,
                    candidate: &candidate,
                    intent,
                    score,
                    outcome: LaneChangeOutcome::Executed,
                },
            )),
        );
    }

    (None, None)
}

fn waiting_reservation(
    network: &Network,
    config: &SimulationConfig,
    vi: VehicleIndex,
    intent: &LaneChangeIntent,
    window: &RequiredLaneWindow,
    candidate: GapCandidate,
) -> LaneChangeReservation {
    let vehicle = &network.traffic.vehicles[vi];
    let mut yield_request = candidate.yield_request.clone();
    if let (Some(existing), Some(next)) = (
        vehicle
            .lane_change
            .reservation
            .as_ref()
            .and_then(|reservation| reservation.yield_request.as_ref()),
        yield_request.as_mut(),
    ) && existing.follower.id == next.follower.id
        && existing.cooperation == next.cooperation
    {
        // Keep the existing courtesy window when the same follower is still the
        // blocker. Resetting it every frame would make the follower repeatedly
        // restart its yield response instead of continuing one stable request.
        next.remaining_s = existing.remaining_s.max(next.remaining_s);
    }

    let queue_accel_cap =
        courtesy::queue_accel_cap(config, window.distance_m, vehicle.velocity, vehicle.idm.a);
    LaneChangeReservation {
        target_lane: intent.target_lane,
        reason: intent.reason,
        cooperation: intent.cooperation,
        urgency: intent.urgency,
        leader: candidate
            .bounds
            .leader
            .map(|idx| VehicleRef::new(idx, network.traffic.vehicles[idx].id.clone())),
        follower: candidate
            .bounds
            .follower
            .map(|idx| VehicleRef::new(idx, network.traffic.vehicles[idx].id.clone())),
        subject_accel_cap: candidate.subject_accel_cap.min(queue_accel_cap),
        queue_accel_cap: Some(queue_accel_cap),
        yield_request,
    }
}

fn queueing_reservation(
    network: &Network,
    config: &SimulationConfig,
    vi: VehicleIndex,
    intent: &LaneChangeIntent,
    window: &RequiredLaneWindow,
    follower: Option<VehicleRef>,
) -> LaneChangeReservation {
    let vehicle = &network.traffic.vehicles[vi];
    let queue_accel_cap =
        courtesy::queue_accel_cap(config, window.distance_m, vehicle.velocity, vehicle.idm.a);
    LaneChangeReservation {
        target_lane: intent.target_lane,
        reason: intent.reason,
        cooperation: intent.cooperation,
        urgency: intent.urgency,
        leader: None,
        follower,
        subject_accel_cap: queue_accel_cap,
        queue_accel_cap: Some(queue_accel_cap),
        yield_request: None,
    }
}

fn build_lane_change_decision(
    network: &Network,
    config: &SimulationConfig,
    input: DecisionBuildInput<'_>,
) -> LaneChangeDecision {
    let DecisionBuildInput {
        vi,
        current,
        candidate,
        intent,
        score,
        outcome,
    } = input;
    LaneChangeDecision {
        vehicle_index: vi,
        target_lane: intent.target_lane,
        settle: intent.mandatory || intent.cooperation != CooperationLevel::None,
        settle_follower: candidate
            .bounds
            .follower
            .map(|idx| VehicleRef::new(idx, network.traffic.vehicles[idx].id.clone())),
        reason: intent.reason,
        cooperation: intent.cooperation,
        urgency: intent.urgency,
        score,
        event: config.analytics.record_lane_changes.then(|| {
            build_lane_change_event(network, vi, current, candidate, intent, score, outcome)
        }),
    }
}

fn build_lane_change_event(
    network: &Network,
    vi: VehicleIndex,
    current: &CurrentLaneEval,
    candidate: &GapCandidate,
    intent: LaneChangeIntent,
    score: f32,
    outcome: LaneChangeOutcome,
) -> LaneChangeEvent {
    let vehicle = &network.traffic.vehicles[vi];
    let connection = &network.road.connections[vehicle.connection];
    LaneChangeEvent {
        vehicle_id: vehicle.id.clone(),
        connection_id: connection.id.clone(),
        direction: vehicle.direction,
        from_lane: vehicle.lane,
        to_lane: intent.target_lane,
        displacement_m: vehicle.displacement,
        velocity_ms: vehicle.velocity,
        acceleration_ms2: vehicle.acceleration,
        decision: decision_label(intent.reason, intent.cooperation, outcome),
        reason: intent.reason,
        cooperation: intent.cooperation,
        outcome,
        incentive: score,
        threshold: vehicle.lane_change_params.benefit_threshold,
        current_leader_gap_m: current.slot.leader_gap,
        target_leader_gap_m: candidate.leader_gap,
        target_follower_gap_m: candidate.follower_gap,
        must_merge: intent.mandatory,
        should_yield: intent.cooperation != CooperationLevel::None,
        merge_urgency: intent.urgency,
        yield_urgency: if intent.cooperation != CooperationLevel::None {
            intent.urgency
        } else {
            0.0
        },
        current_lane_accel_ms2: current.slot.a_ego,
        target_lane_accel_ms2: candidate.target_accel,
        old_follower_before_ms2: current.slot.a_fol_with_ego,
        old_follower_after_ms2: current.slot.a_fol_free,
        new_follower_before_ms2: candidate.new_follower_before,
        new_follower_after_ms2: candidate.new_follower_after,
    }
}

fn decision_label(
    reason: LaneChangeReason,
    cooperation: CooperationLevel,
    outcome: LaneChangeOutcome,
) -> &'static str {
    match (reason, cooperation, outcome) {
        (
            LaneChangeReason::LaneDrop,
            CooperationLevel::UrgentCourtesy,
            LaneChangeOutcome::Executed,
        ) => "mandatory_lane_drop_urgent",
        (LaneChangeReason::LaneDrop, CooperationLevel::Courtesy, LaneChangeOutcome::Executed) => {
            "mandatory_lane_drop_courtesy"
        }
        (LaneChangeReason::LaneDrop, _, LaneChangeOutcome::Executed) => "mandatory_lane_drop",
        (
            LaneChangeReason::Route,
            CooperationLevel::UrgentCourtesy,
            LaneChangeOutcome::Executed,
        ) => "route_required_lane_urgent",
        (LaneChangeReason::Route, CooperationLevel::Courtesy, LaneChangeOutcome::Executed) => {
            "route_required_lane_courtesy"
        }
        (LaneChangeReason::Route, _, LaneChangeOutcome::Executed) => "route_required_lane",
        (LaneChangeReason::Discretionary, _, LaneChangeOutcome::Executed) => {
            "discretionary_incentive"
        }
        (_, _, LaneChangeOutcome::WaitingCourtesy) => "waiting_courtesy",
        (_, _, LaneChangeOutcome::Queuing) => "mandatory_queue",
        (_, _, LaneChangeOutcome::Blocked) => "lane_change_blocked",
    }
}
