use crate::simulation::{IDMRanges, LaneChangeDriverRanges};

/// Length distribution settings for one vehicle class.
#[derive(Debug, Clone, PartialEq)]
pub struct VehicleLengthConfig {
    /// Mean length in metres.
    pub mean: f32,
    /// Standard deviation in metres.
    pub std_dev: f32,
}

impl VehicleLengthConfig {
    pub const fn new(mean: f32, std_dev: f32) -> Self {
        Self { mean, std_dev }
    }
}

/// Length settings used when spawning vehicles.
#[derive(Debug, Clone, PartialEq)]
pub struct VehicleSpawnConfig {
    /// Log-normal length distribution for cars.
    pub car: VehicleLengthConfig,
    /// Log-normal length distribution for trucks.
    pub truck: VehicleLengthConfig,
    /// Fraction of spawned vehicles that are trucks (0.0–1.0).
    pub truck_fraction: f32,
    /// Relative weight for petrol vehicles.
    pub petrol_weight: f32,
    /// Relative weight for diesel vehicles.
    pub diesel_weight: f32,
    /// Relative weight for hybrid vehicles.
    pub hybrid_weight: f32,
    /// Relative weight for electric vehicles.
    pub electric_weight: f32,
    /// Desired entry speed as a fraction of the connection speed limit (0.0–1.0).
    pub entry_speed_ratio: f32,
    /// IDM parameter ranges for newly spawned vehicles.
    pub idm_ranges: IDMRanges,
    /// Lane-change parameter ranges for newly spawned vehicles.
    pub lane_change_ranges: LaneChangeDriverRanges,
    /// Car desired-speed range as a fraction of the road speed limit.
    pub car_max_speed_frac: (f32, f32),
    /// Truck desired-speed range as a fraction of the road speed limit.
    pub truck_max_speed_frac: (f32, f32),
}

impl Default for VehicleSpawnConfig {
    fn default() -> Self {
        Self {
            car: VehicleLengthConfig::new(4.5, 0.6),
            truck: VehicleLengthConfig::new(12.0, 3.0),
            truck_fraction: 0.10,
            petrol_weight: 0.55,
            diesel_weight: 0.25,
            hybrid_weight: 0.15,
            electric_weight: 0.05,
            entry_speed_ratio: 0.90,
            idm_ranges: IDMRanges::default(),
            lane_change_ranges: LaneChangeDriverRanges::default(),
            car_max_speed_frac: (0.86, 1.14), // 60–80 mph on a 70 mph road
            truck_max_speed_frac: (0.82, 0.91), // 57–64 mph (near UK HGV limit of 60 mph)
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct VehicleAnalyticsFields {
    pub step: bool,
    pub sim_time: bool,
    pub vehicle_id: bool,
    pub connection_id: bool,
    pub direction: bool,
    pub lane: bool,
    pub displacement: bool,
    pub velocity: bool,
    pub acceleration: bool,
    pub max_speed: bool,
    pub fuel_type: bool,
    pub distance: bool,
    pub emissions: bool,
    pub leader_gap: bool,
    pub follower_gap: bool,
    pub desired_gap: bool,
    pub lookahead: bool,
    pub route_progress: bool,
}

impl Default for VehicleAnalyticsFields {
    fn default() -> Self {
        Self {
            step: true,
            sim_time: true,
            vehicle_id: true,
            connection_id: true,
            direction: true,
            lane: true,
            displacement: true,
            velocity: true,
            acceleration: true,
            max_speed: true,
            fuel_type: true,
            distance: true,
            emissions: true,
            leader_gap: true,
            follower_gap: true,
            desired_gap: true,
            lookahead: true,
            route_progress: true,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct LaneChangeAnalyticsFields {
    pub step: bool,
    pub sim_time: bool,
    pub vehicle_id: bool,
    pub connection_id: bool,
    pub direction: bool,
    pub from_lane: bool,
    pub to_lane: bool,
    pub displacement: bool,
    pub velocity: bool,
    pub acceleration: bool,
    pub decision: bool,
    pub incentive: bool,
    pub threshold: bool,
    pub leader_gaps: bool,
    pub merge_flags: bool,
    pub urgencies: bool,
    pub lane_accelerations: bool,
    pub follower_accelerations: bool,
}

impl Default for LaneChangeAnalyticsFields {
    fn default() -> Self {
        Self {
            step: true,
            sim_time: true,
            vehicle_id: true,
            connection_id: true,
            direction: true,
            from_lane: true,
            to_lane: true,
            displacement: true,
            velocity: true,
            acceleration: true,
            decision: true,
            incentive: true,
            threshold: true,
            leader_gaps: true,
            merge_flags: true,
            urgencies: true,
            lane_accelerations: true,
            follower_accelerations: true,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct AnalyticsConfig {
    pub sample_every_steps: u32,
    pub record_aggregate_samples: bool,
    pub record_vehicle_samples: bool,
    pub record_lane_changes: bool,
    pub vehicle_fields: VehicleAnalyticsFields,
    pub lane_change_fields: LaneChangeAnalyticsFields,
}

impl Default for AnalyticsConfig {
    fn default() -> Self {
        Self {
            sample_every_steps: 10,
            record_aggregate_samples: true,
            record_vehicle_samples: true,
            record_lane_changes: true,
            vehicle_fields: VehicleAnalyticsFields::default(),
            lane_change_fields: LaneChangeAnalyticsFields::default(),
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct DrivingBehaviorConfig {
    pub emergency_decel: f32,
}

impl Default for DrivingBehaviorConfig {
    fn default() -> Self {
        Self {
            emergency_decel: 8.0,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct LaneChangeConfig {
    pub preview_distance_m: f32,
    pub gap_visibility_m: f32,
    pub courtesy_start_ttc_s: f32,
    pub urgent_courtesy_ttc_s: f32,
    pub queue_buffer_m: f32,
    pub base_dv_ms: f32,
    pub min_gap_m: f32,
    pub follower_gap_speed_coeff: f32,
    pub leader_gap_speed_coeff: f32,
    pub settle_duration_s: f32,
}

impl Default for LaneChangeConfig {
    fn default() -> Self {
        Self {
            preview_distance_m: 1600.0,
            gap_visibility_m: 80.0,
            courtesy_start_ttc_s: 20.0,
            urgent_courtesy_ttc_s: 10.0,
            queue_buffer_m: 8.0,
            base_dv_ms: 2.7,
            min_gap_m: 2.0,
            follower_gap_speed_coeff: 0.9,
            leader_gap_speed_coeff: 0.9,
            settle_duration_s: 7.0,
        }
    }
}

/// Simulation settings used by the engine and runtime.
#[derive(Debug, Clone, PartialEq)]
pub struct SimulationConfig {
    /// Sets the fixed lookahead distance in metres.
    pub lookahead: f32,
    /// Enables speed-based lookahead.
    pub dynamic_lookahead: bool,
    /// Multiplies the dynamic lookahead margin.
    pub lookahead_margin: f32,
    /// Limits how far leader/follower identity searches may traverse across connected segments.
    pub cross_connection_search_distance: f32,
    /// Stores driving behaviour settings.
    pub driving_behavior: DrivingBehaviorConfig,
    /// Stores lane-change settings.
    pub lane_change: LaneChangeConfig,
    /// Stores analytics settings.
    pub analytics: AnalyticsConfig,
    /// Seeds spawned vehicle parameters.
    pub spawn_seed: u64,
    /// Maximum number of active vehicles allowed (0 = unlimited).
    pub max_active_vehicles: u32,
    /// Stores spawned vehicle settings.
    pub vehicle_spawn: VehicleSpawnConfig,
}

impl Default for SimulationConfig {
    fn default() -> Self {
        Self {
            lookahead: 20.0,
            dynamic_lookahead: true,
            lookahead_margin: 1.2,
            cross_connection_search_distance: 400.0,
            driving_behavior: DrivingBehaviorConfig::default(),
            lane_change: LaneChangeConfig::default(),
            analytics: AnalyticsConfig::default(),
            spawn_seed: 1,
            max_active_vehicles: 5_000,
            vehicle_spawn: VehicleSpawnConfig::default(),
        }
    }
}

impl SimulationConfig {
    pub fn validate(&self) -> Result<(), String> {
        if self.lookahead < 0.0 || !self.lookahead.is_finite() {
            return Err(String::from("lookahead must be finite and nonnegative"));
        }
        if self.lookahead_margin < 0.0 || !self.lookahead_margin.is_finite() {
            return Err(String::from(
                "lookahead_margin must be finite and nonnegative",
            ));
        }
        if self.cross_connection_search_distance < 0.0
            || !self.cross_connection_search_distance.is_finite()
        {
            return Err(String::from(
                "cross_connection_search_distance must be finite and nonnegative",
            ));
        }
        if self.analytics.sample_every_steps == 0 {
            return Err(String::from(
                "analytics.sample_every_steps must be at least 1",
            ));
        }
        if self.vehicle_spawn.truck_fraction < 0.0
            || self.vehicle_spawn.truck_fraction > 1.0
            || !self.vehicle_spawn.truck_fraction.is_finite()
        {
            return Err(String::from(
                "vehicle_spawn.truck_fraction must be in 0..=1",
            ));
        }
        if self.vehicle_spawn.entry_speed_ratio < 0.0
            || !self.vehicle_spawn.entry_speed_ratio.is_finite()
        {
            return Err(String::from(
                "vehicle_spawn.entry_speed_ratio must be finite and nonnegative",
            ));
        }
        Ok(())
    }

    /// Returns the active lookahead distance.
    #[inline]
    pub fn effective_lookahead(&self, speed: f32, b: f32) -> f32 {
        if self.dynamic_lookahead {
            let stopping = (speed * speed) / (2.0 * b.max(0.1));
            (stopping * self.lookahead_margin).max(self.lookahead)
        } else {
            self.lookahead
        }
    }

    /// Returns the traversal limit for cross-connection leader/follower identity queries.
    #[inline]
    pub fn max_cross_connection_search_distance(&self) -> f32 {
        self.cross_connection_search_distance.max(0.0)
    }
}

#[cfg(test)]
mod tests {
    use super::{AnalyticsConfig, SimulationConfig, VehicleSpawnConfig};

    #[test]
    fn validation_rejects_each_invalid_numeric_setting() {
        let config = SimulationConfig {
            lookahead: -1.0,
            ..Default::default()
        };
        assert!(config.validate().unwrap_err().contains("lookahead"));

        let config = SimulationConfig {
            lookahead_margin: f32::NAN,
            ..Default::default()
        };
        assert!(config.validate().unwrap_err().contains("lookahead_margin"));

        let config = SimulationConfig {
            cross_connection_search_distance: -0.1,
            ..Default::default()
        };
        assert!(
            config
                .validate()
                .unwrap_err()
                .contains("cross_connection_search_distance")
        );

        let config = SimulationConfig {
            analytics: AnalyticsConfig {
                sample_every_steps: 0,
                ..Default::default()
            },
            ..Default::default()
        };
        assert!(
            config
                .validate()
                .unwrap_err()
                .contains("sample_every_steps")
        );

        let config = SimulationConfig {
            vehicle_spawn: VehicleSpawnConfig {
                truck_fraction: 1.1,
                ..Default::default()
            },
            ..Default::default()
        };
        assert!(config.validate().unwrap_err().contains("truck_fraction"));

        let config = SimulationConfig {
            vehicle_spawn: VehicleSpawnConfig {
                entry_speed_ratio: f32::INFINITY,
                ..Default::default()
            },
            ..Default::default()
        };
        assert!(config.validate().unwrap_err().contains("entry_speed_ratio"));
    }

    #[test]
    fn lookahead_helpers_clamp_and_toggle_dynamic_distance() {
        let mut config = SimulationConfig {
            lookahead: 25.0,
            lookahead_margin: 2.0,
            dynamic_lookahead: false,
            ..Default::default()
        };
        assert_eq!(config.effective_lookahead(30.0, 2.0), 25.0);

        config.dynamic_lookahead = true;
        assert!(config.effective_lookahead(30.0, 2.0) > 25.0);

        config.cross_connection_search_distance = -10.0;
        assert_eq!(config.max_cross_connection_search_distance(), 0.0);
    }
}
