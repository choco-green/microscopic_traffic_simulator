mod acceleration;
mod effective_leader;
mod lane_neighbors;
mod motion;
mod transfer;

use self::acceleration::compute_and_apply_accelerations;
pub(crate) use self::lane_neighbors::{
    FollowerInfo, LaneNeighborQuery, LeaderInfo, lane_follower, lane_leader,
};
use self::motion::integrate_positions;
use self::transfer::transfer_vehicles_between_connections;
use crate::config::SimulationConfig;
use crate::simulation::domain::{Direction, NodeIndex};
use crate::simulation::lane_change::{
    LaneChangeDecision, LaneChangeEvent, apply_lane_changes, compute_lane_changes,
};
use crate::simulation::network::Network;

#[derive(Default)]
pub(crate) struct SimulationStepReport {
    pub lane_change_events: Vec<LaneChangeEvent>,
    pub exited_vehicles: u32,
    pub exited_emissions_g: f32,
    pub ramp_meter_releases: Vec<(NodeIndex, Direction)>,
}

pub(crate) struct SimulationStep<'a> {
    network: &'a mut Network,
    config: &'a SimulationConfig,
    dt: f32,
}

impl<'a> SimulationStep<'a> {
    pub(crate) fn new(network: &'a mut Network, config: &'a SimulationConfig, dt: f32) -> Self {
        Self {
            network,
            config,
            dt,
        }
    }

    pub(crate) fn advance(mut self) -> SimulationStepReport {
        self.network.ensure_lane_views();
        self.network.tick_ramp_meters(self.dt);

        if self.network.traffic.vehicles.is_empty() {
            return SimulationStepReport::default();
        }

        let lane_changes = self.plan_lane_changes();
        self.apply_lane_changes(&lane_changes);
        compute_and_apply_accelerations(self.network, self.config);
        integrate_positions(self.network, self.dt);

        let transfer = transfer_vehicles_between_connections(self.network);
        self.network.compute_spatial_index(self.config);

        SimulationStepReport {
            lane_change_events: lane_changes.events,
            exited_vehicles: transfer.exited_vehicles,
            exited_emissions_g: transfer.exited_emissions_g,
            ramp_meter_releases: transfer.ramp_meter_releases,
        }
    }

    fn plan_lane_changes(&mut self) -> LaneChangeBatch {
        let decisions = compute_lane_changes(self.network, self.config, self.dt);
        LaneChangeBatch::new(decisions, self.config.analytics.record_lane_changes)
    }

    fn apply_lane_changes(&mut self, lane_changes: &LaneChangeBatch) {
        if lane_changes.decisions.is_empty() {
            return;
        }

        let dirty_conn_dirs = take_dirty_conn_dirs(self.network, &lane_changes.decisions);
        apply_lane_changes(self.network, self.config, &lane_changes.decisions);
        self.network
            .refresh_conn_dirs_after_lane_changes(&dirty_conn_dirs, lane_changes.decisions.len());
        self.network.publish_vehicle_spacing(self.config);
    }
}

struct LaneChangeBatch {
    decisions: Vec<LaneChangeDecision>,
    events: Vec<LaneChangeEvent>,
}

impl LaneChangeBatch {
    fn new(mut decisions: Vec<LaneChangeDecision>, record_events: bool) -> Self {
        let events = if record_events {
            take_lane_change_events(&mut decisions)
        } else {
            Vec::new()
        };

        Self { decisions, events }
    }
}

fn take_lane_change_events(decisions: &mut [LaneChangeDecision]) -> Vec<LaneChangeEvent> {
    let mut events = Vec::with_capacity(decisions.len());
    for decision in decisions {
        if let Some(event) = decision.event.take() {
            events.push(event);
        }
    }
    events
}

fn take_dirty_conn_dirs(network: &mut Network, decisions: &[LaneChangeDecision]) -> Vec<usize> {
    let conn_dir_count = network.road.connections.len().saturating_mul(2);
    let dirty_marks = &mut network.traffic.workspace.lane_change_dirty_marks;
    dirty_marks.resize(conn_dir_count, 0);
    dirty_marks.fill(0);

    let dirty_conn_dirs = &mut network.traffic.workspace.lane_change_dirty_conn_dirs;
    dirty_conn_dirs.clear();

    for decision in decisions {
        let vehicle = &network.traffic.vehicles[decision.vehicle_index];
        let slot = vehicle.connection * 2 + vehicle.direction.as_bit();
        if dirty_marks[slot] == 0 {
            dirty_marks[slot] = 1;
            dirty_conn_dirs.push(slot);
        }
    }

    dirty_conn_dirs.clone()
}
