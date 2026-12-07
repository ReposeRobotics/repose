//! Configuration parameters and rotation encoding for [`CuCartesianActionTask`].

#[cfg(doc)]
use super::CuCartesianActionTask;
use bincode::Decode;
use bincode::Encode;
use cu29::prelude::*;
use cu29::units::si::angle::radian;
use cu29::units::si::f64::Angle;
use cu29::units::si::f64::Length;
use cu29::units::si::f64::Time;
use cu29::units::si::length::meter;
use cu29::units::si::time::second;
use repose_kinematics::CuChainSpec;
use repose_kinematics::CuDiffIkParams;
use repose_kinematics::CuKinematicChain;
use repose_kinematics::CuTwistFrame;
use serde::Deserialize;
use serde::Serialize;

/// Number of action elements a Cartesian action reads: `[dx, dy, dz, r0, r1, r2]`.
pub const CARTESIAN_ACTION_WIDTH: usize = 6;

/// How the three rotation elements of a Cartesian action encode the
/// rotation delta (after `rotation_scale`, in radians).
#[derive(
    Default, Debug, Clone, Copy, PartialEq, Eq, Encode, Decode, Serialize, Deserialize, Reflect,
)]
#[serde(rename_all = "snake_case")]
pub enum CuRotationEncoding {
    /// Rotation vector (axis times angle).
    #[default]
    RotationVector,
    /// Roll, pitch, yaw: rotations about the fixed `x`, `y`, `z` axes of the
    /// delta frame, in that order (`R = Rz(yaw) * Ry(pitch) * Rx(roll)`),
    /// the convention of most VLA datasets (Bridge, Open X-Embodiment).
    Rpy,
}

fn default_length_scale() -> Length {
    Length::new::<meter>(1.0)
}

fn default_angle_scale() -> Angle {
    Angle::new::<radian>(1.0)
}

/// Parameters of [`CuCartesianActionTask`]; the node `config:` block.
///
/// ```ron
/// config: {
///     "chain": "igus_rebel",
///     "period": 0.02,                 // s, required: the control cycle period
///     "offset": 0,                    // optional; first action element this task reads
///     "frame": "base",                // base | body: frame the delta is expressed in
///     "rotation": "rpy",              // rotation_vector | rpy
///     "translation_scale": 0.01,      // m per unit of action
///     "rotation_scale": 0.05,         // rad per unit of action
///     "max_translation": 0.005,       // optional; m per cycle
///     "max_rotation": 0.05,           // optional; rad per cycle
///     "diff_ik": {"base_damping": 0.02, "limit_margin": 0.15}, // optional
/// }
/// ```
///
/// The task reads action elements `[offset, offset + 6)`: a translation
/// `[dx, dy, dz]` and a rotation `[r0, r1, r2]` in `rotation` encoding.
/// `offset + 6 <= ACT` is checked by [`CuCartesianActionTask::from_params`].
/// A gripper element of the same action is read by a separate
/// [`crate::CuGripperActionTask`].
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Reflect)]
#[reflect(no_field_bounds, from_reflect = false)]
// Field-level defaults: serde does not support container `default` on const-generic structs.
#[serde(deny_unknown_fields)]
pub struct CuCartesianActionParams<const N: usize> {
    /// Required robot chain: a preset name (`"igus_rebel"`) or an inline
    /// chain, including its tool offset. Joint limits and joint velocity
    /// limits come from the chain.
    #[serde(default)]
    #[reflect(ignore)]
    pub chain: Option<CuChainSpec<N>>,
    /// Required control cycle period (`1 / rate_target_hz`). The pose delta
    /// is executed over one period: it becomes a twist of `delta / period`.
    #[serde(default)]
    pub period: Option<Time>,
    /// Index of the first action element this task reads; defaults to `0`.
    #[serde(default)]
    pub offset: usize,
    /// Frame the delta is expressed in: `base` (the robot base frame, the
    /// usual VLA convention) or `body` (the tool frame). Defaults to `base`.
    #[serde(default)]
    pub frame: CuTwistFrame,
    /// Rotation encoding; defaults to `rotation_vector`.
    #[serde(default)]
    pub rotation: CuRotationEncoding,
    /// Translation per unit of action; defaults to 1 m.
    #[serde(default = "default_length_scale")]
    pub translation_scale: Length,
    /// Rotation per unit of action; defaults to 1 rad.
    #[serde(default = "default_angle_scale")]
    pub rotation_scale: Angle,
    /// Largest tool translation per cycle. A longer translation is shortened
    /// along its direction. `None` disables the limit.
    #[serde(default)]
    pub max_translation: Option<Length>,
    /// Largest tool rotation angle per cycle. A larger rotation is reduced
    /// about the same axis. `None` disables the limit.
    #[serde(default)]
    pub max_rotation: Option<Angle>,
    /// Differential IK: damping, singularity damping, joint-limit margins,
    /// and joint velocity limiting.
    #[serde(default)]
    #[reflect(ignore)]
    pub diff_ik: CuDiffIkParams,
}

impl<const N: usize> Default for CuCartesianActionParams<N> {
    /// No chain and no period (both rejected by [`Self::validate`]), offset
    /// `0`, `base` frame, rotation vector, unit scales, no Cartesian limits,
    /// default differential IK.
    fn default() -> Self {
        Self {
            chain: None,
            period: None,
            offset: 0,
            frame: CuTwistFrame::Base,
            rotation: CuRotationEncoding::default(),
            translation_scale: default_length_scale(),
            rotation_scale: default_angle_scale(),
            max_translation: None,
            max_rotation: None,
            diff_ik: CuDiffIkParams::default(),
        }
    }
}

impl<const N: usize> CuCartesianActionParams<N> {
    /// Resolves the configured chain and validates it.
    pub fn resolve_chain(&self) -> CuResult<CuKinematicChain<N>> {
        let spec = self.chain.as_ref().ok_or_else(|| {
            CuError::from("repose-policy-rl: missing required 'chain' configuration")
        })?;
        let chain = spec.resolve()?;
        chain.validate()?;
        Ok(chain)
    }

    /// Checks the chain, period, scales, Cartesian limits, and differential
    /// IK parameters.
    pub fn validate(&self) -> CuResult<()> {
        if N == 0 {
            return Err(CuError::from(
                "repose-policy-rl: joint count N must be at least 1",
            ));
        }
        self.resolve_chain()?;
        let period = self.period.ok_or_else(|| {
            CuError::from("repose-policy-rl: missing required 'period' configuration")
        })?;
        let positive = |v: f64| v.is_finite() && v > 0.0;
        if !positive(period.get::<second>()) {
            return Err(CuError::from(
                "repose-policy-rl: 'period' must be positive and finite",
            ));
        }
        if !self.translation_scale.get::<meter>().is_finite()
            || !self.rotation_scale.get::<radian>().is_finite()
        {
            return Err(CuError::from(
                "repose-policy-rl: 'translation_scale' and 'rotation_scale' must be finite",
            ));
        }
        if let Some(max) = self.max_translation
            && !positive(max.get::<meter>())
        {
            return Err(CuError::from(
                "repose-policy-rl: 'max_translation' must be positive and finite",
            ));
        }
        if let Some(max) = self.max_rotation
            && !positive(max.get::<radian>())
        {
            return Err(CuError::from(
                "repose-policy-rl: 'max_rotation' must be positive and finite",
            ));
        }
        self.diff_ik.validate()
    }
}
