use rand::SeedableRng;
use rand::prelude::RngExt;
use rand::rngs::StdRng;
use serde::{Deserialize, Serialize};

/// Stores Intelligent Driver Model parameters.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct IDMParams {
    /// Safe time headway in seconds.
    pub t: f32,
    /// Maximum acceleration in m/s².
    pub a: f32,
    /// Comfortable deceleration in m/s².
    pub b: f32,
    /// Acceleration exponent.
    pub delta: f32,
    /// Minimum gap in metres.
    pub s0: f32,
}

impl Default for IDMParams {
    fn default() -> Self {
        Self {
            t: 1.5,
            a: 1.0,
            b: 2.0,
            delta: 4.0,
            s0: 2.0,
        }
    }
}

impl IDMParams {
    #[inline]
    pub fn desired_gap(&self, speed: f32, closing_rate: f32) -> f32 {
        (self.s0
            + speed * self.t
            + (speed * closing_rate) / (2.0_f32 * (self.a * self.b).sqrt()).max(1e-6))
        .max(0.0)
    }

    /// Returns the IDM acceleration for the current gap and speed.
    #[inline]
    pub fn acceleration(&self, v: f32, s: f32, dv: f32, v0: f32) -> f32 {
        let first_term = (v / v0.max(1e-6)).powi(self.delta as i32);

        let s_star = self.desired_gap(v, dv) / s.max(1e-6);
        let second_term = s_star * s_star;

        self.a * (1.0 - first_term - second_term)
    }
}

/// Stores MOBIL-inspired driver-specific lane-change behaviour parameters.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct LaneChangeDriverParams {
    /// Politeness factor.
    pub politeness: f32,
    /// Incentive threshold in m/s².
    #[serde(alias = "threshold")]
    pub benefit_threshold: f32,
    /// Maximum safe follower deceleration in m/s².
    pub safe_decel: f32,
    /// Minimum time between lane changes in seconds.
    pub cooldown: f32,
    /// Soft bias toward the outermost lane when no stronger incentive exists.
    #[serde(default)]
    pub keep_left_bias: f32,
}

impl Default for LaneChangeDriverParams {
    fn default() -> Self {
        Self {
            politeness: 0.5,
            benefit_threshold: 0.2,
            safe_decel: 4.0,
            cooldown: 2.0,
            keep_left_bias: 0.05,
        }
    }
}

/// Stores sampling ranges for IDM parameters.
#[derive(Debug, Clone, PartialEq)]
pub struct IDMRanges {
    /// Safe time headway range in seconds.
    pub t: (f32, f32),
    /// Maximum acceleration range in m/s².
    pub a: (f32, f32),
    /// Comfortable deceleration range in m/s².
    pub b: (f32, f32),
    /// Fixed acceleration exponent.
    pub delta: f32,
    /// Minimum gap range in metres.
    pub s0: (f32, f32),
}

impl Default for IDMRanges {
    fn default() -> Self {
        Self {
            t: (0.8, 2.5),
            a: (0.5, 2.5),
            b: (1.0, 4.0),
            delta: 4.0,
            s0: (1.0, 4.0),
        }
    }
}

/// Stores sampling ranges for driver-specific lane-change parameters.
#[derive(Debug, Clone, PartialEq)]
pub struct LaneChangeDriverRanges {
    /// Politeness range.
    pub politeness: (f32, f32),
    /// Incentive threshold range in m/s².
    pub benefit_threshold: (f32, f32),
    /// Safe deceleration range in m/s².
    pub safe_decel: (f32, f32),
    /// Cooldown range in seconds.
    pub cooldown: (f32, f32),
    /// Keep-left bias range.
    pub keep_left_bias: (f32, f32),
}

impl Default for LaneChangeDriverRanges {
    fn default() -> Self {
        Self {
            politeness: (0.1, 0.9),
            benefit_threshold: (0.1, 0.3),
            safe_decel: (2.0, 6.0),
            cooldown: (1.5, 4.0),
            keep_left_bias: (0.0, 0.15),
        }
    }
}

/// Samples IDM and lane-change parameters from the given ranges.
pub fn random_idm_lane_change(
    seed: u64,
    idm_ranges: &IDMRanges,
    lane_change_ranges: &LaneChangeDriverRanges,
) -> (IDMParams, LaneChangeDriverParams) {
    let mut rng = StdRng::seed_from_u64(seed);
    let idm = IDMParams {
        t: rng.random_range(idm_ranges.t.0..idm_ranges.t.1),
        a: rng.random_range(idm_ranges.a.0..idm_ranges.a.1),
        b: rng.random_range(idm_ranges.b.0..idm_ranges.b.1),
        delta: idm_ranges.delta,
        s0: rng.random_range(idm_ranges.s0.0..idm_ranges.s0.1),
    };
    let lane_change = LaneChangeDriverParams {
        politeness: rng
            .random_range(lane_change_ranges.politeness.0..lane_change_ranges.politeness.1),
        benefit_threshold: rng.random_range(
            lane_change_ranges.benefit_threshold.0..lane_change_ranges.benefit_threshold.1,
        ),
        safe_decel: rng
            .random_range(lane_change_ranges.safe_decel.0..lane_change_ranges.safe_decel.1),
        cooldown: rng.random_range(lane_change_ranges.cooldown.0..lane_change_ranges.cooldown.1),
        keep_left_bias: rng
            .random_range(lane_change_ranges.keep_left_bias.0..lane_change_ranges.keep_left_bias.1),
    };
    (idm, lane_change)
}
