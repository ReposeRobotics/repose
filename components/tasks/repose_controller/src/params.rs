//! Controller modes, command payload, effort parameters, and task configuration.

use crate::rate_limit::CuRateLimit;
use bincode::Decode;
use bincode::Encode;
use cu29::prelude::*;
use cu29::units::si::acceleration::meter_per_second_squared;
use cu29::units::si::f64::Acceleration;
use cu29::units::si::f64::Time;
use cu29::units::si::time::second;
use repose_kinematics::CuChainInertia;
use repose_kinematics::CuChainSpec;
use repose_kinematics::CuJointEffort;
use repose_kinematics::CuJointPosition;
use repose_kinematics::CuJointVelocity;
use repose_kinematics::standard_gravity;
use serde::Deserialize;
use serde::Serialize;

/// Command level a bridge is asked to apply.
#[derive(
    Default, Debug, Clone, Copy, PartialEq, Eq, Encode, Decode, Serialize, Deserialize, Reflect,
)]
#[serde(rename_all = "snake_case")]
pub enum CuControllerMode {
    /// Position setpoints; the bridge closes the servo loop (with velocity
    /// feedforward from the command velocities).
    #[default]
    Position,
    /// Velocity setpoints; the bridge servo drives the commanded joint
    /// velocities (positions ride along as a drift reference).
    Velocity,
    /// Effort setpoints computed by the controller: per-joint PD feedback
    /// plus, with a [`CuEffortModel`], inverse-dynamics feedforward. The
    /// bridge applies them as raw torque/force (plus its own gravity
    /// compensation, if it has one; see [`CuEffortModel`]).
    Effort,
}

/// Controller status carried by [`CuJointCommandPayload`].
#[derive(
    Default, Debug, Clone, Copy, PartialEq, Eq, Encode, Decode, Serialize, Deserialize, Reflect,
)]
#[serde(rename_all = "snake_case")]
pub enum CuControllerStatus {
    /// No setpoint has been received yet.
    #[default]
    Idle,
    /// Tracking a running setpoint within the error limit.
    Running,
    /// Holding a finished setpoint (or the measured state while idle).
    Holding,
    /// Tracking error exceeded the limit, the follower reported an error,
    /// an input carried a non-finite value, or a setpoint arrived without
    /// usable measured state.
    Fault,
}

/// Unified joint command: the only command payload a bridge has to carry.
#[derive(Debug, Clone, PartialEq, Encode, Decode, Serialize, Deserialize, Reflect)]
#[reflect(no_field_bounds, from_reflect = false)]
pub struct CuJointCommandPayload<const N: usize> {
    #[serde(with = "repose_kinematics::serde_arrays::position_array")]
    pub positions: [CuJointPosition; N],
    #[serde(with = "repose_kinematics::serde_arrays::velocity_array")]
    pub velocities: [CuJointVelocity; N],
    pub status: CuControllerStatus,
    /// Largest absolute joint error (setpoint − measured) seen this cycle.
    pub max_tracking_error: CuJointPosition,
    /// Command level the bridge is asked to apply.
    pub mode: CuControllerMode,
    /// Effort setpoints (only meaningful when `mode` is `Effort`).
    #[serde(with = "repose_kinematics::serde_arrays::effort_array")]
    pub efforts: [CuJointEffort; N],
}

impl<const N: usize> Default for CuJointCommandPayload<N> {
    fn default() -> Self {
        Self {
            positions: [CuJointPosition::default(); N],
            velocities: [CuJointVelocity::default(); N],
            status: CuControllerStatus::default(),
            max_tracking_error: CuJointPosition::default(),
            mode: CuControllerMode::default(),
            efforts: [CuJointEffort::default(); N],
        }
    }
}

/// Per-joint effort-mode PD gains.
///
/// Entry `j` applies to joint `j`. The gains are dimensionless SI multipliers
/// applied per joint kind: `kp` is N m/rad (revolute) or N/m (prismatic), `kv`
/// is N m s/rad (revolute) or N s/m (prismatic). Every entry must be finite
/// and `>= 0`.
///
/// In RON each gain is an array of `N` numbers, or one number applied to
/// every joint:
///
/// ```ron
/// "effort_gains": {"kp": [60.0, 60.0, 40.0, 8.0, 8.0, 4.0], "kv": 0.8}
/// ```
///
/// ```rust
/// use repose_controller::CuEffortGains;
///
/// let gains = CuEffortGains::<3>::uniform(20.0, 0.8);
/// assert_eq!(gains, CuEffortGains::default());
/// assert_eq!(gains.kp, [20.0; 3]);
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Reflect)]
#[reflect(no_field_bounds, from_reflect = false)]
// Field-level defaults: serde does not support container `default` on const-generic structs.
#[serde(deny_unknown_fields)]
pub struct CuEffortGains<const N: usize> {
    /// Proportional gain per joint (dimensionless SI, see type docs).
    #[serde(default = "default_kp", with = "crate::serde_arrays::gain_array")]
    pub kp: [f64; N],
    /// Derivative gain per joint (dimensionless SI, see type docs).
    #[serde(default = "default_kv", with = "crate::serde_arrays::gain_array")]
    pub kv: [f64; N],
}

const DEFAULT_KP: f64 = 20.0;
const DEFAULT_KV: f64 = 0.8;

fn default_kp<const N: usize>() -> [f64; N] {
    [DEFAULT_KP; N]
}

fn default_kv<const N: usize>() -> [f64; N] {
    [DEFAULT_KV; N]
}

impl<const N: usize> Default for CuEffortGains<N> {
    /// `kp = 20.0`, `kv = 0.8` on every joint.
    fn default() -> Self {
        Self::uniform(DEFAULT_KP, DEFAULT_KV)
    }
}

impl<const N: usize> CuEffortGains<N> {
    /// The same `kp` and `kv` on every joint (dimensionless SI, see type
    /// docs). Not validated here; [`Self::validate`] does the checking.
    pub const fn uniform(kp: f64, kv: f64) -> Self {
        Self {
            kp: [kp; N],
            kv: [kv; N],
        }
    }

    /// Checks that every gain is finite and non-negative.
    pub fn validate(&self) -> CuResult<()> {
        let ok = |v: &f64| v.is_finite() && *v >= 0.0;
        if !self.kp.iter().all(ok) || !self.kv.iter().all(ok) {
            return Err(CuError::from(
                "repose-controller: effort gains 'kp'/'kv' must be finite and >= 0 on every joint",
            ));
        }
        Ok(())
    }
}

/// Rigid-body model for effort-mode feedforward and gravity compensation.
///
/// With a model, effort mode adds the chain's inverse dynamics to the PD
/// feedback. The model is evaluated at the **measured** joint positions, so
/// the gravity term cancels the load the arm actually carries, at the
/// **desired** joint velocities, which are smooth where measured ones are
/// noisy, and at the **desired** joint accelerations of the follower setpoint,
/// so the inertial term `M(q) * qdd_des` is fed forward too. Hold and fault paths use the gravity load at the measured positions.
///
/// Set `gravity` to zero when the bridge or drive already compensates
/// gravity, so it is not applied twice; the velocity terms remain.
///
/// ```ron
/// "effort_model": {
///     "chain": "igus_rebel",           // preset name or inline chain
///     "inertia": {"links": [ /* N CuLinkInertia */ ]},
///     "gravity": [0.0, 0.0, -9.80665], // m/s², base frame; optional
/// }
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Reflect)]
#[reflect(no_field_bounds, from_reflect = false)]
#[serde(deny_unknown_fields)]
pub struct CuEffortModel<const N: usize> {
    /// Robot chain: a preset name (`"igus_rebel"`) or an inline chain.
    #[reflect(ignore)]
    pub chain: CuChainSpec<N>,
    /// Per-link mass, centre of mass, and rotational inertia of that chain.
    pub inertia: CuChainInertia<N>,
    /// Gravity acceleration in the chain's base frame. Defaults to standard
    /// Earth gravity along `-z`.
    #[serde(default = "standard_gravity")]
    pub gravity: [Acceleration; 3],
}

impl<const N: usize> CuEffortModel<N> {
    /// A model under standard Earth gravity along the base frame's `-z`.
    /// Not validated here; [`Self::validate`] does the checking.
    pub fn new(chain: impl Into<CuChainSpec<N>>, inertia: CuChainInertia<N>) -> Self {
        Self {
            chain: chain.into(),
            inertia,
            gravity: standard_gravity(),
        }
    }

    /// Replaces the gravity acceleration (base frame).
    pub fn with_gravity(mut self, gravity: [Acceleration; 3]) -> Self {
        self.gravity = gravity;
        self
    }

    /// Checks the chain, every link's inertia, and that gravity is finite.
    pub fn validate(&self) -> CuResult<()> {
        self.chain.resolve()?;
        self.inertia.validate()?;
        if self
            .gravity
            .iter()
            .any(|g| !g.get::<meter_per_second_squared>().is_finite())
        {
            return Err(CuError::from(
                "repose-controller: effort model 'gravity' must be finite",
            ));
        }
        Ok(())
    }
}

/// Parameters of [`CuControllerTask`](crate::CuControllerTask); the node `config:` block.
///
/// ```ron
/// config: {
///     "mode": "position",            // position | velocity | effort
///     "tracking_error_limit": 0.5,   // SI per joint kind (rad / m)
///     "state_timeout": 0.2,          // s; omit to disable the watchdog
///     "rate_limit": {"max_speed": 1.5, "max_acceleration": 6.0},
///     "effort_gains": {"kp": [60.0, 60.0, 40.0, 8.0, 8.0, 4.0], "kv": 0.8},
///     "max_effort": 4.0,             // SI per joint kind (N·m / N)
///     "effort_model": {"chain": "igus_rebel", "inertia": {"links": [ /* 6 links */ ]}},
/// }
/// ```
///
/// `N` is the joint count of the task; `CuControllerParams::default()`
/// infers it from the task it is passed to.
///
/// ```rust
/// use repose_controller::{CuControllerParams, CuControllerTask, CuRateLimit};
///
/// let params = CuControllerParams::<6> {
///     rate_limit: Some(CuRateLimit { max_speed: 1.5, max_acceleration: 6.0 }),
///     ..CuControllerParams::default()
/// };
/// let task = CuControllerTask::<6>::from_params(params).unwrap();
/// assert_eq!(task.params().tracking_error_limit, 0.5);
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Reflect)]
#[reflect(no_field_bounds, from_reflect = false)]
// Field-level defaults: serde does not support container `default` on const-generic structs.
#[serde(deny_unknown_fields)]
pub struct CuControllerParams<const N: usize> {
    /// Command level: `position`, `velocity`, or `effort`.
    #[serde(default)]
    pub mode: CuControllerMode,
    /// Max allowed absolute joint error (setpoint − measured) before the
    /// controller faults and holds the measured state. Dimensionless SI
    /// magnitude compared per joint in that joint's unit: radians for
    /// revolute, meters for prismatic joints. Positive and finite.
    #[serde(default = "default_tracking_error_limit")]
    pub tracking_error_limit: f64,
    /// State watchdog: a joint state whose `Tov` is older than this (or in
    /// the future, or missing a time) faults the controller. `None`
    /// disables the watchdog.
    #[serde(default)]
    pub state_timeout: Option<Time>,
    /// Command rate limit; requires `mode: position`. `None` disables it.
    #[serde(default)]
    pub rate_limit: Option<CuRateLimit>,
    /// Per-joint effort-mode PD gains. In effort mode, hold/fault paths
    /// apply a damping brake (`-kv[j] * measured velocity`); with no usable
    /// measured state the effort is zero and the bridge's gravity
    /// compensation is all that holds the arm.
    #[serde(default)]
    pub effort_gains: CuEffortGains<N>,
    /// Symmetric SI effort bound per joint (N·m revolute, N prismatic).
    /// None leaves tracking and braking efforts unlimited.
    #[serde(default)]
    pub max_effort: Option<f64>,
    /// Optional rigid-body model. With it, effort mode adds inverse-dynamics
    /// feedforward to the PD feedback and gravity compensation to the
    /// hold/fault brake. `None` keeps effort mode pure PD.
    #[serde(default)]
    #[reflect(ignore)]
    pub effort_model: Option<CuEffortModel<N>>,
}

const DEFAULT_TRACKING_ERROR_LIMIT: f64 = 0.5;

fn default_tracking_error_limit() -> f64 {
    DEFAULT_TRACKING_ERROR_LIMIT
}

impl<const N: usize> Default for CuControllerParams<N> {
    /// Position mode, 0.5 tracking-error limit, no watchdog, no rate limit,
    /// effort gains `kp = 20.0`, `kv = 0.8` on every joint, no effort model.
    fn default() -> Self {
        Self {
            mode: CuControllerMode::Position,
            tracking_error_limit: DEFAULT_TRACKING_ERROR_LIMIT,
            state_timeout: None,
            rate_limit: None,
            effort_gains: CuEffortGains::default(),
            max_effort: None,
            effort_model: None,
        }
    }
}

impl<const N: usize> CuControllerParams<N> {
    /// Checks the limit, watchdog, rate limit (position mode only), gains,
    /// and effort model.
    pub fn validate(&self) -> CuResult<()> {
        if !self.tracking_error_limit.is_finite() || self.tracking_error_limit <= 0.0 {
            return Err(CuError::from(
                "repose-controller: 'tracking_error_limit' must be positive and finite",
            ));
        }
        if let Some(timeout) = self.state_timeout {
            let s = timeout.get::<second>();
            if !s.is_finite() || s <= 0.0 {
                return Err(CuError::from(
                    "repose-controller: 'state_timeout' must be positive and finite",
                ));
            }
        }
        if let Some(rate_limit) = self.rate_limit {
            rate_limit.validate()?;
            if self.mode != CuControllerMode::Position {
                return Err(CuError::from(
                    "repose-controller: 'rate_limit' requires 'mode: position'",
                ));
            }
        }
        if self
            .max_effort
            .is_some_and(|limit| !limit.is_finite() || limit <= 0.0)
        {
            return Err(CuError::from(
                "repose-controller: 'max_effort' must be positive and finite",
            ));
        }
        self.effort_gains.validate()?;
        if let Some(model) = &self.effort_model {
            model.validate()?;
        }
        Ok(())
    }
}
