mod connection;
mod fuel_type;
mod lane_change_state;
mod node;
mod point;
mod vehicle;

pub use connection::Connection;
pub(crate) use connection::{ConnectionEndpoints, ConnectionProperties, ConnectionSpec};
pub use fuel_type::FuelType;
pub(crate) use lane_change_state::{
    CooperationLevel, LaneChangeOutcome, LaneChangeReason, LaneChangeReservation, LaneChangeState,
    VehicleRef, YieldRequest,
};
pub use node::{Node, NodeRole, RampMeterConfig, SpawnerConfig};
pub use point::Point2;
use serde::{Deserialize, Serialize};
pub use vehicle::{LARGE_GAP, NO_VEHICLE, Vehicle, VehicleSpec};

/// Index into the nodes vector.
pub type NodeIndex = usize;
/// Index into the connections vector.
pub type ConnectionIndex = usize;
/// Index into the vehicles vector.
pub type VehicleIndex = usize;
/// Lane number within a connection (0 = rightmost lane).
pub type LaneIndex = u8;
/// Priority level for connections (higher = more priority at merges).
pub type Priority = u8;
/// Identifies one directed lane in the road graph.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct LaneKey {
    pub connection: ConnectionIndex,
    pub direction: Direction,
    pub lane: LaneIndex,
}

impl LaneKey {
    pub const fn new(connection: ConnectionIndex, direction: Direction, lane: LaneIndex) -> Self {
        Self {
            connection,
            direction,
            lane,
        }
    }

    #[inline]
    pub const fn route_step(self) -> RouteStep {
        RouteStep::new(self.connection, self.direction)
    }
}

impl From<(ConnectionIndex, Direction, LaneIndex)> for LaneKey {
    fn from(value: (ConnectionIndex, Direction, LaneIndex)) -> Self {
        Self::new(value.0, value.1, value.2)
    }
}

/// One directed routing hop through the road graph.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct RouteStep {
    pub connection: ConnectionIndex,
    pub direction: Direction,
}

impl RouteStep {
    pub const fn new(connection: ConnectionIndex, direction: Direction) -> Self {
        Self {
            connection,
            direction,
        }
    }

    #[inline]
    pub const fn lane(self, lane: LaneIndex) -> LaneKey {
        LaneKey::new(self.connection, self.direction, lane)
    }
}

impl From<(ConnectionIndex, Direction)> for RouteStep {
    fn from(value: (ConnectionIndex, Direction)) -> Self {
        Self::new(value.0, value.1)
    }
}

/// Shared reference to an immutable route.
pub type RouteRef = std::sync::Arc<Vec<RouteStep>>;

/// Direction of travel on a bidirectional connection.
#[derive(
    Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default, Serialize, Deserialize,
)]
pub enum Direction {
    #[default]
    Forward,
    Backward,
}

impl Direction {
    /// Returns the rendering side sign for lane offset calculation.
    #[inline]
    pub fn side_sign(self) -> f32 {
        match self {
            Direction::Forward => -1.0,
            Direction::Backward => 1.0,
        }
    }

    /// Returns 0 for forward and 1 for backward.
    #[inline]
    pub fn as_bit(self) -> usize {
        match self {
            Direction::Forward => 0,
            Direction::Backward => 1,
        }
    }

    /// Returns a short label (e.g. for CSV exports).
    #[inline]
    pub fn short_label(self) -> &'static str {
        match self {
            Direction::Forward => "fwd",
            Direction::Backward => "bwd",
        }
    }

    /// Returns a human-friendly label (e.g. for the UI).
    #[inline]
    pub fn long_label(self) -> &'static str {
        match self {
            Direction::Forward => "Forward",
            Direction::Backward => "Backward",
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{
        CooperationLevel, Direction, FuelType, LaneChangeOutcome, LaneChangeReason,
        LaneChangeReservation, LaneChangeState, LaneKey, Node, NodeRole, RampMeterConfig,
        RouteStep, SpawnerConfig, VehicleRef, YieldRequest,
    };

    #[test]
    fn lane_key_and_route_step_helpers_preserve_indices() {
        let step = RouteStep::new(12, Direction::Backward);
        let lane = step.lane(3);

        assert_eq!(step.connection, 12);
        assert_eq!(step.direction, Direction::Backward);
        assert_eq!(lane, LaneKey::new(12, Direction::Backward, 3));
        assert_eq!(lane.route_step(), step);
    }

    #[test]
    fn direction_labels_and_offsets_match_direction() {
        assert_eq!(Direction::Forward.side_sign(), -1.0);
        assert_eq!(Direction::Backward.side_sign(), 1.0);
        assert_eq!(Direction::Forward.as_bit(), 0);
        assert_eq!(Direction::Backward.as_bit(), 1);
        assert_eq!(Direction::Forward.short_label(), "fwd");
        assert_eq!(Direction::Backward.short_label(), "bwd");
        assert_eq!(Direction::Forward.long_label(), "Forward");
        assert_eq!(Direction::Backward.long_label(), "Backward");
    }

    #[test]
    fn fuel_types_report_labels_and_emission_factors() {
        assert_eq!(FuelType::Petrol.label(), "Petrol");
        assert_eq!(FuelType::Diesel.label(), "Diesel");
        assert_eq!(FuelType::Hybrid.label(), "Hybrid");
        assert_eq!(FuelType::Electric.label(), "Electric");
        assert!(FuelType::estimate_mass_kg(12.0) > FuelType::estimate_mass_kg(4.5));
        assert!(FuelType::Petrol.emission_base_factor(4.5) > 0.0);
        assert!(
            FuelType::Diesel.emission_base_factor(4.5) > FuelType::Hybrid.emission_base_factor(4.5)
        );
        assert_eq!(FuelType::Electric.emission_base_factor(4.5), 0.0);
    }

    #[test]
    fn node_roles_and_lane_change_state_defaults_are_constructible() {
        let node = Node::new("n0", 1.0, 2.0);
        assert_eq!(node.id, "n0");
        assert_eq!(node.position.x, 1.0);
        assert!(matches!(node.role, NodeRole::Default));

        let spawner = SpawnerConfig::default();
        assert!(spawner.enabled);
        assert!(!spawner.dynamic);
        assert!(spawner.spawn_rate > 0.0);

        let ramp_meter = RampMeterConfig::default();
        assert!(ramp_meter.enabled);
        assert!(ramp_meter.max_rate_veh_min >= ramp_meter.min_rate_veh_min);
        assert!(ramp_meter.direction.is_none());

        let follower = VehicleRef::new(7, "follower");
        let yield_request = YieldRequest {
            follower: follower.clone(),
            cooperation: CooperationLevel::Courtesy,
            braking_ms2: 2.0,
            remaining_s: 1.5,
        };
        let reservation = LaneChangeReservation {
            target_lane: 1,
            reason: LaneChangeReason::Route,
            cooperation: CooperationLevel::UrgentCourtesy,
            urgency: 0.8,
            leader: None,
            follower: Some(follower),
            subject_accel_cap: -1.0,
            queue_accel_cap: Some(-2.0),
            yield_request: Some(yield_request),
        };
        let state = LaneChangeState {
            reservation: Some(reservation),
            cooldown_s: 0.5,
            settle_s: 1.0,
        };

        assert_eq!(LaneChangeOutcome::Executed, LaneChangeOutcome::Executed);
        assert!(state.reservation.is_some());
        assert_eq!(state.cooldown_s, 0.5);
        assert_eq!(state.settle_s, 1.0);
    }
}
