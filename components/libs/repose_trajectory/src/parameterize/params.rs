//! Public configuration, limit, profile, override, and status types for
//! time-parameterization.

use bincode::Decode;
use bincode::Encode;
use cu29::prelude::*;
use cu29::units::si::f64::Time;
use cu29::units::si::time::second;
use repose_kinematics::CuJointAcceleration;
use repose_kinematics::CuJointJerk;
use repose_kinematics::CuJointVelocity;
use serde::Deserialize;
use serde::Serialize;

/// Per-joint speed, acceleration, and jerk limits for time-parameterization.
///
/// Every entry uses the typed joint representation, so revolute (`rad/s`,
/// `rad/s^2`, `rad/s^3`), prismatic (`m/s`, `m/s^2`, `m/s^3`), and fixed joints
/// each carry their own unit; the entry kind must match the joint kind of the
/// parameterized waypoints. `max_jerks` is only used by
/// [`CuTrajectoryProfile::SCurve`]; `None` (the default, and an omitted RON
/// key) means "no jerk bound" and lets the S-curve degrade gracefully to
/// trapezoidal timing and shape. A single `f64::INFINITY` entry leaves that
/// joint unbounded.
///
/// ```ron
/// {
///     "max_velocities": [{"revolute": 0.8}, {"prismatic": 0.2}],
///     "max_accelerations": [{"revolute": 2.0}, {"prismatic": 1.0}],
///     "max_jerks": [{"revolute": 10.0}, {"prismatic": 5.0}], // optional
/// }
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Encode, Decode, Reflect)]
#[reflect(no_field_bounds, from_reflect = false)]
#[serde(deny_unknown_fields)]
pub struct CuJointTrajectoryLimits<const N: usize> {
    #[serde(with = "repose_kinematics::serde_arrays::velocity_array")]
    pub max_velocities: [CuJointVelocity; N],
    #[serde(with = "repose_kinematics::serde_arrays::acceleration_array")]
    pub max_accelerations: [CuJointAcceleration; N],
    /// Per-joint jerk bounds; `None` means unbounded.
    #[serde(default, with = "crate::serde_arrays::option_jerk_array")]
    pub max_jerks: Option<[CuJointJerk; N]>,
}

impl<const N: usize> Default for CuJointTrajectoryLimits<N> {
    /// Zero limits: a placeholder that [`CuJointTrajectoryLimits::validate`]
    /// rejects, since limits have no sensible default.
    fn default() -> Self {
        Self::new(
            [CuJointVelocity::default(); N],
            [CuJointAcceleration::default(); N],
        )
    }
}

impl<const N: usize> CuJointTrajectoryLimits<N> {
    /// Creates limits from per-joint typed velocities and accelerations with
    /// no jerk bound; add one with [`CuJointTrajectoryLimits::with_jerks`].
    pub const fn new(
        max_velocities: [CuJointVelocity; N],
        max_accelerations: [CuJointAcceleration; N],
    ) -> Self {
        Self {
            max_velocities,
            max_accelerations,
            max_jerks: None,
        }
    }

    /// Sets per-joint jerk bounds. Each entry must be positive (finite or
    /// `f64::INFINITY`) for revolute and prismatic joints; fixed-joint entries
    /// are ignored.
    pub const fn with_jerks(mut self, max_jerks: [CuJointJerk; N]) -> Self {
        self.max_jerks = Some(max_jerks);
        self
    }

    /// SI acceleration bound of joint `j`.
    pub(crate) fn acc(&self, j: usize) -> f64 {
        self.max_accelerations[j].si_value()
    }

    /// SI jerk bound of joint `j`; `f64::INFINITY` when unbounded.
    pub(crate) fn jerk(&self, j: usize) -> f64 {
        match self.max_jerks {
            Some(jerks) => match jerks[j] {
                CuJointJerk::Fixed => f64::INFINITY,
                jerk => jerk.si_value(),
            },
            None => f64::INFINITY,
        }
    }

    /// Checks entry kinds against each other and that every non-fixed joint
    /// has a positive finite velocity and acceleration bound and, when given,
    /// a positive (possibly infinite) jerk bound. The joint kind is taken from
    /// `max_velocities`.
    pub fn validate(&self) -> CuResult<()> {
        for j in 0..N {
            let vel = self.max_velocities[j];
            let acc = self.max_accelerations[j];
            let jerk = self.max_jerks.map(|jerks| jerks[j]);
            let kinds_agree = match vel {
                CuJointVelocity::Revolute(_) => {
                    matches!(acc, CuJointAcceleration::Revolute(_))
                        && jerk.is_none_or(|k| matches!(k, CuJointJerk::Revolute(_)))
                }
                CuJointVelocity::Prismatic(_) => {
                    matches!(acc, CuJointAcceleration::Prismatic(_))
                        && jerk.is_none_or(|k| matches!(k, CuJointJerk::Prismatic(_)))
                }
                CuJointVelocity::Fixed => true,
            };
            if !kinds_agree {
                return Err(CuError::from(
                    "Trajectory limit kinds disagree across velocity, acceleration and jerk",
                ));
            }
            if matches!(vel, CuJointVelocity::Fixed) {
                continue;
            }
            let (v, a) = (vel.si_value(), acc.si_value());
            if !v.is_finite() || v <= 0.0 || !a.is_finite() || a <= 0.0 {
                return Err(CuError::from(
                    "Trajectory velocity and acceleration limits must be positive and finite",
                ));
            }
            let k = self.jerk(j);
            if k.is_nan() || k <= 0.0 {
                return Err(CuError::from("Trajectory jerk limits must be positive"));
            }
        }
        Ok(())
    }
}

/// Closed set of time-parameterization profile families.
///
/// Deserialized from snake-case RON (`trapezoidal`, `s_curve`,
/// `minimum_jerk`, `cubic`) with no stringly-typed dispatch.
#[derive(
    Default, Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Encode, Decode, Reflect,
)]
#[serde(rename_all = "snake_case")]
pub enum CuTrajectoryProfile {
    /// Synchronized trapezoidal (or triangular) rest-to-rest profile per
    /// segment.
    #[default]
    Trapezoidal,
    /// Jerk-limited symmetric 7-segment S-curve rest-to-rest per segment,
    /// synchronized across joints by time-scaling (velocity scales by
    /// `s <= 1`, acceleration by `s^2`, jerk by `s^3`, so the scaled profile
    /// still honors every bound). Infinite jerk entries reproduce the
    /// trapezoidal shape and timing exactly.
    SCurve,
    /// Quintic minimum-jerk polynomial per segment per joint with zero
    /// endpoint accelerations, honoring the specified waypoint velocities.
    MinimumJerk,
    /// Cubic Hermite polynomial per segment per joint honoring the specified
    /// waypoint velocities exactly.
    Cubic,
}

fn default_sample_period() -> Time {
    Time::new::<second>(0.02)
}

/// Timing parameters shared by [`super::parameterize`] and
/// [`parameterize_cartesian_path`](crate::parameterize_cartesian_path).
///
/// `limits` is required (it has no sensible default); `profile` defaults to
/// trapezoidal and `sample_period` to 0.02 s.
///
/// ```ron
/// {
///     "limits": {
///         "max_velocities": [{"revolute": 0.8}],
///         "max_accelerations": [{"revolute": 2.0}],
///     },
///     "profile": "s_curve",
///     "sample_period": 0.01,
/// }
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Reflect)]
#[reflect(no_field_bounds, from_reflect = false)]
// Field-level defaults: serde does not support container `default` on const-generic structs.
#[serde(deny_unknown_fields)]
pub struct CuTimingParams<const N: usize> {
    /// Per-joint velocity, acceleration and optional jerk limits.
    pub limits: CuJointTrajectoryLimits<N>,
    /// Profile family of every segment (joint space) or move (Cartesian path).
    #[serde(default)]
    pub profile: CuTrajectoryProfile,
    /// Period at which the timed motion is resampled into the payload.
    #[serde(default = "default_sample_period")]
    pub sample_period: Time,
}

impl<const N: usize> Default for CuTimingParams<N> {
    fn default() -> Self {
        Self {
            limits: CuJointTrajectoryLimits::default(),
            profile: CuTrajectoryProfile::default(),
            sample_period: default_sample_period(),
        }
    }
}

impl<const N: usize> CuTimingParams<N> {
    /// Checks the limits and that `sample_period` is positive and finite.
    pub fn validate(&self) -> CuResult<()> {
        self.limits.validate()?;
        let dt = self.sample_period.get::<second>();
        if !dt.is_finite() || dt <= 0.0 {
            return Err(CuError::from(
                "Trajectory sample period must be positive and finite",
            ));
        }
        Ok(())
    }
}

/// Per-call segment timing and waypoint velocities for [`super::parameterize`].
///
/// `segment_durations`, when present, must hold exactly
/// `waypoints.len() - 1` positive finite durations; the trajectory total is
/// their exact sum. `waypoint_velocities`, when present, must hold exactly
/// `waypoints.len()` entries aligned with the waypoints (endpoints
/// included); `None` means zero velocity at every waypoint. The default is
/// synchronized rest-to-rest timing.
#[derive(Default, Debug, Clone, Copy)]
pub struct CuTimingOverrides<'a, const N: usize> {
    pub segment_durations: Option<&'a [Time]>,
    pub waypoint_velocities: Option<&'a [[CuJointVelocity; N]]>,
}

/// Outcome of [`super::parameterize`] and
/// [`parameterize_cartesian_path`](crate::parameterize_cartesian_path).
///
/// The Cartesian path leaves its output empty unless `Success`.
#[derive(
    Default, Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Encode, Decode, Reflect,
)]
#[serde(rename_all = "snake_case")]
pub enum CuTimingStatus {
    /// Trajectory written to `out`, ending at the final waypoint.
    Success,
    /// No waypoints were provided; `out` is left empty.
    #[default]
    EmptyPath,
    /// A limit, a fixed segment duration, a waypoint velocity, the sample
    /// period, or the path is non-positive, non-finite, mismatched to the
    /// joint kinds, or inconsistent with the profile (non-zero waypoint
    /// velocity under a rest-to-rest profile, fixed duration below the
    /// synchronized minimum, segment velocity above a limit, wrong override
    /// slice length, path outside joint limits, or unreachable speeds).
    InvalidInput,
    /// `out` filled before the resampled trajectory completed.
    CapacityExceeded,
    /// The interpolated Cartesian path collides between knots `sample` and
    /// `sample + 1`.
    Collision { sample: usize },
    /// The interpolated Cartesian path leaves this waypoint's TCP zone.
    ZoneExceeded { waypoint: usize },
    /// The Cartesian path cannot keep moving through this waypoint's zone.
    NoContinuousMotion { waypoint: usize },
    /// Every joint reverses at this non-stop Cartesian path knot outside any
    /// zone.
    UnexpectedStop { sample: usize },
}

impl CuTimingStatus {
    /// Returns `true` when the trajectory was fully parameterized.
    pub const fn is_success(&self) -> bool {
        matches!(self, Self::Success)
    }
}
