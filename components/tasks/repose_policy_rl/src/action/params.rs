//! Configuration parameters for [`CuJointActionTask`].

#[cfg(doc)]
use super::CuJointActionTask;
use bincode::Decode;
use bincode::Encode;
use cu29::prelude::*;
use cu29::units::si::f64::Time;
use cu29::units::si::time::second;
use repose_kinematics::CuChainSpec;
use repose_kinematics::CuJointPosition;
use repose_kinematics::CuKinematicChain;
use serde::Deserialize;
use serde::Serialize;

/// Serde for `scale`: one dimensionless number, or one per joint.
mod scale_array {
    use core::fmt;
    use serde::Deserializer;
    use serde::Serializer;
    use serde::de::Error as DeError;
    use serde::de::SeqAccess;
    use serde::de::Visitor;
    use serde::ser::SerializeTuple;

    pub fn serialize<S, const N: usize>(value: &[f64; N], serializer: S) -> Result<S::Ok, S::Error>
    where
        S: Serializer,
    {
        let mut tuple = serializer.serialize_tuple(N)?;
        for item in value {
            tuple.serialize_element(item)?;
        }
        tuple.end()
    }

    pub fn deserialize<'de, D, const N: usize>(deserializer: D) -> Result<[f64; N], D::Error>
    where
        D: Deserializer<'de>,
    {
        struct ScaleVisitor<const M: usize>;
        impl<'de, const M: usize> Visitor<'de> for ScaleVisitor<M> {
            type Value = [f64; M];
            fn expecting(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
                write!(
                    formatter,
                    "an array of {M} per-joint scales, or one scale for every joint"
                )
            }
            fn visit_f64<E: DeError>(self, v: f64) -> Result<Self::Value, E> {
                Ok([v; M])
            }
            fn visit_i64<E: DeError>(self, v: i64) -> Result<Self::Value, E> {
                Ok([v as f64; M])
            }
            fn visit_u64<E: DeError>(self, v: u64) -> Result<Self::Value, E> {
                Ok([v as f64; M])
            }
            fn visit_seq<A>(self, mut seq: A) -> Result<Self::Value, A::Error>
            where
                A: SeqAccess<'de>,
            {
                let mut out = [0.0; M];
                let mut i = 0;
                while i < M {
                    out[i] = seq
                        .next_element()?
                        .ok_or_else(|| DeError::invalid_length(i, &self))?;
                    i += 1;
                }
                if seq.next_element::<serde::de::IgnoredAny>()?.is_some() {
                    return Err(DeError::invalid_length(M + 1, &self));
                }
                Ok(out)
            }
        }
        deserializer.deserialize_any(ScaleVisitor::<N>)
    }
}

fn default_scale<const N: usize>() -> [f64; N] {
    [1.0; N]
}

fn default_positions<const N: usize>() -> [CuJointPosition; N] {
    [CuJointPosition::default(); N]
}

/// How a raw action becomes a joint target (dimensionless action, scaled).
#[derive(
    Default, Debug, Clone, Copy, PartialEq, Eq, Encode, Decode, Serialize, Deserialize, Reflect,
)]
#[serde(rename_all = "snake_case")]
pub enum CuJointActionKind {
    /// `target = measured_position + scale * action`: an offset from where
    /// the arm is, the usual meaning of a relative joint action in RL
    /// trainers.
    #[default]
    PositionDelta,
    /// `target = default_positions + scale * action`.
    PositionAbsolute,
}

/// Parameters of [`CuJointActionTask`]; the node `config:` block.
///
/// ```ron
/// config: {
///     "chain": "igus_rebel",
///     "offset": 0,                       // optional; first action element this task reads
///     "kind": "position_delta",          // position_delta | position_absolute
///     "scale": 0.05,                     // dimensionless, or one value per joint
///     "default_positions": [{"revolute": 0.0}], // used by position_absolute
///     "max_step": 0.03,                  // optional; largest target change per cycle
///     "period": 0.02,                    // optional; s, enables the setpoint velocity
/// }
/// ```
///
/// `scale` and `max_step` are in the SI unit of each joint (radians for
/// revolute, meters for prismatic): the action is dimensionless, the scaled
/// step carries the joint's unit via [`CuJointPosition::with_si_value`], so
/// revolute and prismatic joints in one chain are both handled.
///
/// `offset` selects which part of the policy action this task consumes:
/// joint `j` reads action element `offset + j`, so the task reads elements
/// `[offset, offset + N)` of a `CuPolicyAction<ACT>`. Several action tasks
/// can share one action message by reading disjoint slices (for example an
/// arm in elements `0..6` and a gripper in element `6`). The bound
/// `offset + N <= ACT` depends on the task's `ACT` and is checked by
/// [`CuJointActionTask::from_params`], not by [`Self::validate`].
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Reflect)]
#[reflect(no_field_bounds, from_reflect = false)]
// Field-level defaults: serde does not support container `default` on const-generic structs.
#[serde(deny_unknown_fields)]
pub struct CuJointActionParams<const N: usize> {
    /// Required robot chain: a preset name (`"igus_rebel"`) or an inline
    /// chain. Joint limits come from the chain.
    #[serde(default)]
    #[reflect(ignore)]
    pub chain: Option<CuChainSpec<N>>,
    /// Index of the first action element this task reads; defaults to `0`.
    #[serde(default)]
    pub offset: usize,
    /// Action kind; defaults to `position_delta`.
    #[serde(default)]
    pub kind: CuJointActionKind,
    /// Dimensionless scale: one value for every joint, or one per joint.
    #[serde(default = "default_scale", with = "scale_array")]
    pub scale: [f64; N],
    /// Rest positions used by `position_absolute` (typed joint coordinates).
    #[serde(
        default = "default_positions",
        with = "repose_kinematics::serde_arrays::position_array"
    )]
    pub default_positions: [CuJointPosition; N],
    /// Largest target change per cycle, in each joint's SI unit. `None`
    /// disables the step limit (the controller's own limits still apply).
    #[serde(default)]
    pub max_step: Option<f64>,
    /// Control cycle period (`1 / rate_target_hz`). When set, the setpoint
    /// velocity is the target change of the cycle divided by this period,
    /// which is what a controller in `velocity` mode executes. `None` emits
    /// zero setpoint velocity (`position` and `effort` modes only).
    #[serde(default)]
    pub period: Option<Time>,
}

impl<const N: usize> Default for CuJointActionParams<N> {
    /// No chain (rejected by [`Self::validate`]), offset `0`, `position_delta`, scale
    /// `1.0` on every joint, zero default positions, no step limit.
    fn default() -> Self {
        Self {
            chain: None,
            offset: 0,
            kind: CuJointActionKind::default(),
            scale: default_scale(),
            default_positions: [CuJointPosition::default(); N],
            max_step: None,
            period: None,
        }
    }
}

impl<const N: usize> CuJointActionParams<N> {
    /// Resolves the configured chain and validates it.
    pub fn resolve_chain(&self) -> CuResult<CuKinematicChain<N>> {
        let spec = self.chain.as_ref().ok_or_else(|| {
            CuError::from("repose-policy-rl: missing required 'chain' configuration")
        })?;
        spec.resolve()
    }

    /// Checks the chain, scale, step limit, and (for `position_absolute`)
    /// that the default positions carry each joint's unit kind and lie
    /// inside its limits.
    pub fn validate(&self) -> CuResult<()> {
        if N == 0 {
            return Err(CuError::from(
                "repose-policy-rl: joint count N must be at least 1",
            ));
        }
        let chain = self.resolve_chain()?;
        if !self.scale.iter().all(|s| s.is_finite()) {
            return Err(CuError::from(
                "repose-policy-rl: 'scale' must be finite on every joint",
            ));
        }
        if let Some(max_step) = self.max_step
            && (!max_step.is_finite() || max_step <= 0.0)
        {
            return Err(CuError::from(
                "repose-policy-rl: 'max_step' must be positive and finite",
            ));
        }
        if let Some(period) = self.period {
            let s = period.get::<second>();
            if !s.is_finite() || s <= 0.0 {
                return Err(CuError::from(
                    "repose-policy-rl: 'period' must be positive and finite",
                ));
            }
        }
        if self.kind == CuJointActionKind::PositionAbsolute {
            for (j, pos) in self.default_positions.iter().enumerate() {
                let limits = chain.joints()[j].limits;
                limits.validate(*pos)?;
                if !limits.contains(*pos) {
                    return Err(CuError::from(
                        "repose-policy-rl: 'default_positions' must lie inside the joint limits",
                    ));
                }
            }
        }
        Ok(())
    }
}
