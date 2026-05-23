use super::LaneChangeState;
use super::{ConnectionIndex, Direction, FuelType, LaneIndex, RouteRef, RouteStep};
use crate::simulation::driver::{IDMParams, LaneChangeDriverParams};
use std::sync::Arc;

/// Gap used when no leader exists.
pub const LARGE_GAP: f32 = 1e6;

/// Index used when no vehicle exists.
pub const NO_VEHICLE: u32 = u32::MAX;

/// Named construction parameters for a vehicle.
#[derive(Debug, Clone)]
pub struct VehicleSpec {
    pub id: String,
    pub connection: ConnectionIndex,
    pub direction: Direction,
    pub lane: LaneIndex,
    pub displacement: f32,
    pub velocity: f32,
    pub max_speed_limit: f32,
    pub length: f32,
    pub idm: IDMParams,
    pub lane_change_params: LaneChangeDriverParams,
}

#[derive(Debug, Clone, PartialEq)]
pub struct VehicleIdentity {
    pub id: String,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VehiclePosition {
    pub connection: ConnectionIndex,
    pub direction: Direction,
    pub lane: LaneIndex,
    pub displacement: f32,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VehicleKinematics {
    pub velocity: f32,
    pub acceleration: f32,
    pub length: f32,
    pub max_speed_limit: f32,
}

#[derive(Debug, Clone, Copy)]
pub struct DriverProfile {
    pub idm: IDMParams,
    pub lane_change_params: LaneChangeDriverParams,
    pub aggressivity: f32,
}

#[derive(Debug, Clone, PartialEq)]
pub struct VehicleRouteState {
    pub route: RouteRef,
    pub route_index: usize,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VehicleEmissionsState {
    pub fuel_type: FuelType,
    pub distance_m: f32,
    pub emissions_g: f32,
    pub emission_base: f32,
}

/// A vehicle with physical state and driving parameters.
#[derive(Debug, Clone)]
pub struct Vehicle {
    /// Unique vehicle identifier.
    pub id: String,
    /// Current connection index.
    pub connection: ConnectionIndex,
    /// Current travel direction.
    pub direction: Direction,
    /// Current lane index.
    pub lane: LaneIndex,
    /// Distance along the current connection in metres.
    pub displacement: f32,
    /// Current speed in m/s.
    pub velocity: f32,
    /// Current acceleration in m/s².
    pub acceleration: f32,
    /// Vehicle length in metres.
    pub length: f32,
    /// Vehicle speed cap in m/s.
    pub max_speed_limit: f32,
    /// Vehicle IDM parameters.
    pub idm: IDMParams,
    /// Vehicle lane-change parameters.
    pub lane_change_params: LaneChangeDriverParams,
    /// Driver aggressivity in [0, 1].
    pub aggressivity: f32,
    /// Generic lane-change runtime state.
    pub lane_change: LaneChangeState,
    /// Gap to the same-lane leader.
    pub gap_ahead: f32,
    /// Gap to the same-lane follower.
    pub gap_behind: f32,
    /// Same-lane leader index.
    pub leader_idx: u32,
    /// Same-lane follower index.
    pub follower_idx: u32,
    /// Planned route through the network.
    pub route: RouteRef,
    /// Current route position.
    pub route_index: usize,
    /// Vehicle fuel type.
    pub fuel_type: FuelType,
    /// Distance driven since spawn in metres.
    pub distance_m: f32,
    /// CO2 emitted since spawn in grams.
    pub emissions_g: f32,
    /// Base emissions factor in g/m.
    pub emission_base: f32,
}

impl Default for Vehicle {
    fn default() -> Self {
        let route: RouteRef = Arc::new(Vec::<RouteStep>::new());
        Self {
            id: String::new(),
            connection: 0,
            direction: Direction::default(),
            lane: 0,
            displacement: 0.0,
            velocity: 0.0,
            acceleration: 0.0,
            length: 0.0,
            max_speed_limit: 0.0,
            idm: IDMParams::default(),
            lane_change_params: LaneChangeDriverParams::default(),
            aggressivity: 0.5,
            lane_change: LaneChangeState::default(),
            gap_ahead: LARGE_GAP,
            gap_behind: LARGE_GAP,
            leader_idx: NO_VEHICLE,
            follower_idx: NO_VEHICLE,
            route,
            route_index: 0,
            fuel_type: FuelType::default(),
            distance_m: 0.0,
            emissions_g: 0.0,
            emission_base: 0.0,
        }
    }
}

impl Vehicle {
    /// Creates a vehicle from sampled parameters.
    pub fn new(spec: VehicleSpec) -> Self {
        Self {
            id: spec.id,
            connection: spec.connection,
            direction: spec.direction,
            lane: spec.lane,
            displacement: spec.displacement,
            velocity: spec.velocity,
            length: spec.length,
            max_speed_limit: spec.max_speed_limit,
            idm: spec.idm,
            lane_change_params: spec.lane_change_params,
            // Default fuel_type is Petrol; callers must call FuelType::emission_base_factor
            // again if they subsequently change fuel_type (e.g. in spawn_vehicle).
            emission_base: FuelType::Petrol.emission_base_factor(spec.length),
            ..Default::default()
        }
    }

    pub fn identity(&self) -> VehicleIdentity {
        VehicleIdentity {
            id: self.id.clone(),
        }
    }

    pub fn position(&self) -> VehiclePosition {
        VehiclePosition {
            connection: self.connection,
            direction: self.direction,
            lane: self.lane,
            displacement: self.displacement,
        }
    }

    pub fn kinematics(&self) -> VehicleKinematics {
        VehicleKinematics {
            velocity: self.velocity,
            acceleration: self.acceleration,
            length: self.length,
            max_speed_limit: self.max_speed_limit,
        }
    }

    pub fn driver_profile(&self) -> DriverProfile {
        DriverProfile {
            idm: self.idm,
            lane_change_params: self.lane_change_params,
            aggressivity: self.aggressivity,
        }
    }

    pub fn route_state(&self) -> VehicleRouteState {
        VehicleRouteState {
            route: self.route.clone(),
            route_index: self.route_index,
        }
    }

    pub fn emissions_state(&self) -> VehicleEmissionsState {
        VehicleEmissionsState {
            fuel_type: self.fuel_type,
            distance_m: self.distance_m,
            emissions_g: self.emissions_g,
            emission_base: self.emission_base,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{Vehicle, VehicleSpec};
    use crate::simulation::domain::Direction;
    use crate::simulation::driver::{IDMParams, LaneChangeDriverParams};

    #[test]
    fn component_views_reflect_flat_vehicle_state() {
        let vehicle = Vehicle::new(VehicleSpec {
            id: String::from("ego"),
            connection: 2,
            direction: Direction::Backward,
            lane: 1,
            displacement: 42.0,
            velocity: 13.0,
            max_speed_limit: 30.0,
            length: 4.5,
            idm: IDMParams::default(),
            lane_change_params: LaneChangeDriverParams::default(),
        });

        assert_eq!(vehicle.identity().id, "ego");
        assert_eq!(vehicle.position().connection, 2);
        assert_eq!(vehicle.position().direction, Direction::Backward);
        assert_eq!(vehicle.position().lane, 1);
        assert_eq!(vehicle.kinematics().velocity, 13.0);
        assert_eq!(vehicle.kinematics().length, 4.5);
        assert_eq!(vehicle.route_state().route_index, 0);
        assert_eq!(vehicle.emissions_state().distance_m, 0.0);
    }
}
