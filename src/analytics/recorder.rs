use super::records::{AggregateRecord, LaneChangeRecord, VehicleSampleRecord};
use crate::config::SimulationConfig;
use crate::simulation::Network;
use crate::simulation::SimulationEvent;

/// Records analytics data over time.
#[derive(Default)]
pub struct AnalyticsRecorder {
    pub recording: bool,
    pub aggregate_records: Vec<AggregateRecord>,
    pub vehicle_samples: Vec<VehicleSampleRecord>,
    pub lane_change_records: Vec<LaneChangeRecord>,
    pub spawned_total: u64,
    pub exited_total: u64,
    pub exited_emissions_g_total: f32,
    recording_start_step: u64,
}

pub struct AnalyticsStepInput<'a> {
    pub network: &'a Network,
    pub config: &'a SimulationConfig,
    pub sim_time_s: f32,
    pub step: u64,
    pub events: &'a [SimulationEvent],
}

impl AnalyticsRecorder {
    pub fn record_step(&mut self, input: AnalyticsStepInput<'_>) {
        if !self.recording {
            return;
        }

        for event in input.events {
            match event {
                SimulationEvent::VehicleSpawned { count } => {
                    self.spawned_total += u64::from(*count);
                }
                SimulationEvent::VehicleExited { count, emissions_g } => {
                    self.exited_total += u64::from(*count);
                    self.exited_emissions_g_total += emissions_g.max(0.0);
                }
                SimulationEvent::LaneChangeExecuted(_) => {}
                SimulationEvent::RampMeterReleased { .. } => {}
            }
        }

        if input.config.analytics.record_lane_changes {
            self.lane_change_records.extend(
                input
                    .events
                    .iter()
                    .filter_map(|event| match event {
                        SimulationEvent::LaneChangeExecuted(event) => Some(event.clone()),
                        _ => None,
                    })
                    .map(|event| LaneChangeRecord {
                        step: input.step,
                        sim_time_s: input.sim_time_s,
                        vehicle_id: event.vehicle_id,
                        connection_id: event.connection_id,
                        direction: event.direction,
                        from_lane: event.from_lane,
                        to_lane: event.to_lane,
                        displacement_m: event.displacement_m,
                        velocity_ms: event.velocity_ms,
                        acceleration_ms2: event.acceleration_ms2,
                        decision: event.decision,
                        incentive: event.incentive,
                        threshold: event.threshold,
                        current_leader_gap_m: event.current_leader_gap_m,
                        target_leader_gap_m: event.target_leader_gap_m,
                        target_follower_gap_m: event.target_follower_gap_m,
                        must_merge: event.must_merge,
                        should_yield: event.should_yield,
                        merge_urgency: event.merge_urgency,
                        yield_urgency: event.yield_urgency,
                        current_lane_accel_ms2: event.current_lane_accel_ms2,
                        target_lane_accel_ms2: event.target_lane_accel_ms2,
                        old_follower_before_ms2: event.old_follower_before_ms2,
                        old_follower_after_ms2: event.old_follower_after_ms2,
                        new_follower_before_ms2: event.new_follower_before_ms2,
                        new_follower_after_ms2: event.new_follower_after_ms2,
                    }),
            );
        }

        if !self.should_sample_step(input.config, input.step) {
            return;
        }

        if input.config.analytics.record_aggregate_samples {
            self.aggregate_records.push(build_aggregate_record(
                input.network,
                input.sim_time_s,
                input.step,
                self.spawned_total,
                self.exited_total,
                self.exited_emissions_g_total,
            ));
        }

        if input.config.analytics.record_vehicle_samples {
            self.vehicle_samples.extend(build_vehicle_samples(
                input.network,
                input.config,
                input.sim_time_s,
                input.step,
            ));
        }
    }

    pub fn start_recording(&mut self, step: u64) {
        self.recording = true;
        self.recording_start_step = step;
        self.spawned_total = 0;
        self.exited_total = 0;
        self.exited_emissions_g_total = 0.0;
    }

    pub fn stop_recording(&mut self) {
        self.recording = false;
    }

    pub fn clear(&mut self) {
        self.aggregate_records.clear();
        self.vehicle_samples.clear();
        self.lane_change_records.clear();
        self.spawned_total = 0;
        self.exited_total = 0;
        self.exited_emissions_g_total = 0.0;
        self.recording_start_step = 0;
    }

    fn should_sample_step(&self, config: &SimulationConfig, step: u64) -> bool {
        let interval = config.analytics.sample_every_steps.max(1) as u64;
        let steps_since_start = step.saturating_sub(self.recording_start_step);
        steps_since_start > 0 && steps_since_start.is_multiple_of(interval)
    }

    pub fn total_emissions_g(&self, network: &Network) -> f32 {
        let active_emissions_g = network
            .vehicles()
            .iter()
            .map(|vehicle| vehicle.emissions_g)
            .sum::<f32>();
        (active_emissions_g + self.exited_emissions_g_total).max(0.0)
    }
}

fn build_aggregate_record(
    network: &Network,
    sim_time_s: f32,
    step: u64,
    spawned_total: u64,
    exited_total: u64,
    exited_emissions_g_total: f32,
) -> AggregateRecord {
    let vehicle_count = network.traffic.vehicles.len();
    let mean_speed_ms = if vehicle_count == 0 {
        0.0
    } else {
        network
            .vehicles()
            .iter()
            .map(|vehicle| vehicle.velocity)
            .sum::<f32>()
            / vehicle_count as f32
    };
    let active_emissions_g = network
        .vehicles()
        .iter()
        .map(|vehicle| vehicle.emissions_g)
        .sum::<f32>();
    let total_emissions_g = (active_emissions_g + exited_emissions_g_total).max(0.0);

    AggregateRecord {
        step,
        sim_time_s,
        vehicle_count,
        mean_speed_ms,
        total_emissions_g,
        total_co2_kg: total_emissions_g / 1000.0,
        spawned_total,
        exited_total,
    }
}

fn build_vehicle_samples(
    network: &Network,
    config: &SimulationConfig,
    sim_time_s: f32,
    step: u64,
) -> Vec<VehicleSampleRecord> {
    network
        .vehicles()
        .iter()
        .map(|vehicle| {
            let connection = &network.road.connections[vehicle.connection];
            VehicleSampleRecord {
                step,
                sim_time_s,
                vehicle_id: vehicle.id.clone(),
                connection_id: connection.id.clone(),
                direction: vehicle.direction,
                lane: vehicle.lane,
                displacement_m: vehicle.displacement,
                velocity_ms: vehicle.velocity,
                acceleration_ms2: vehicle.acceleration,
                max_speed_ms: vehicle.max_speed_limit,
                fuel_type: vehicle.fuel_type.label().to_string(),
                distance_m: vehicle.distance_m,
                emissions_g: vehicle.emissions_g,
                leader_gap_m: vehicle.gap_ahead,
                follower_gap_m: vehicle.gap_behind,
                desired_gap_m: vehicle.idm.desired_gap(vehicle.velocity, 0.0),
                lookahead_m: config.effective_lookahead(vehicle.velocity, vehicle.idm.b),
                route_index: vehicle.route_index,
                route_len: vehicle.route.len(),
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::{AnalyticsRecorder, AnalyticsStepInput};
    use crate::config::SimulationConfig;
    use crate::simulation::Network;
    use crate::simulation::SimulationEvent;
    use crate::simulation::{
        Connection, ConnectionEndpoints, ConnectionProperties, ConnectionSpec, Direction, Node,
        Vehicle, VehicleSpec,
    };
    use crate::simulation::{IDMParams, LaneChangeDriverParams};

    fn network() -> Network {
        let nodes = vec![Node::new("a", 0.0, 0.0), Node::new("b", 100.0, 0.0)];
        let connections = vec![Connection::new(ConnectionSpec::new(
            "ab",
            ConnectionEndpoints::new(0, 1, nodes[0].position, nodes[1].position),
            ConnectionProperties::new(30.0, 10, 1, 0),
        ))];
        let vehicles = vec![Vehicle::new(VehicleSpec {
            id: String::from("ego"),
            connection: 0,
            direction: Direction::Forward,
            lane: 0,
            displacement: 10.0,
            velocity: 15.0,
            max_speed_limit: 30.0,
            length: 4.5,
            idm: IDMParams::default(),
            lane_change_params: LaneChangeDriverParams::default(),
        })];
        Network::new(nodes, connections, vehicles)
    }

    #[test]
    fn samples_only_on_configured_step_interval() {
        let mut recorder = AnalyticsRecorder::default();
        let config = SimulationConfig::default();
        let network = network();

        recorder.start_recording(0);
        recorder.record_step(AnalyticsStepInput {
            network: &network,
            config: &config,
            sim_time_s: 0.1,
            step: 1,
            events: &[],
        });
        recorder.record_step(AnalyticsStepInput {
            network: &network,
            config: &config,
            sim_time_s: 0.2,
            step: 10,
            events: &[],
        });

        assert_eq!(recorder.aggregate_records.len(), 1);
        assert_eq!(recorder.vehicle_samples.len(), 1);
    }

    #[test]
    fn event_accounting_updates_spawn_exit_totals() {
        let mut recorder = AnalyticsRecorder::default();
        let config = SimulationConfig::default();
        let network = network();
        let events = vec![
            SimulationEvent::VehicleSpawned { count: 2 },
            SimulationEvent::VehicleExited {
                count: 1,
                emissions_g: 25.0,
            },
        ];

        recorder.start_recording(0);
        recorder.record_step(AnalyticsStepInput {
            network: &network,
            config: &config,
            sim_time_s: 0.1,
            step: 10,
            events: &events,
        });

        assert_eq!(recorder.spawned_total, 2);
        assert_eq!(recorder.exited_total, 1);
        assert_eq!(recorder.exited_emissions_g_total, 25.0);
    }
}
