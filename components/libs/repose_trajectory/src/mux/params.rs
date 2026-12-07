//! Public mux configuration/telemetry types and quintic bumpless blend helpers.

use crate::CuTrajectoryFollowOutput;
use bincode::Decode;
use bincode::Encode;
use cu29::prelude::*;
use cu29::units::si::f64::Time;
use cu29::units::si::time::second;
use serde::Deserialize;
use serde::Serialize;

/// Default [`CuSetpointMuxParams::blend_time`]: 0.2 s.
pub const DEFAULT_MUX_BLEND_TIME_S: f64 = 0.2;

/// Which source a [`CuSetpointMuxTask`](super::CuSetpointMuxTask) currently follows.
#[derive(
    Default, Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Encode, Decode, Reflect,
)]
#[serde(rename_all = "snake_case")]
pub enum CuSetpointSource {
    /// The classical setpoint (first input). Initial source.
    #[default]
    Classical,
    /// The policy setpoint (second input).
    Policy,
    /// Safe fallback: the position the mux emitted when the policy stopped
    /// (or a source became unusable) is held with zero velocity until the
    /// classical source starts a new trajectory.
    Hold,
}

/// Why the setpoint mux most recently changed (or kept) its active source.
#[derive(
    Default, Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Encode, Decode, Reflect,
)]
#[serde(rename_all = "snake_case")]
pub enum CuSetpointSwitchReason {
    /// Initial state before any source switch has occurred.
    #[default]
    Initial,
    /// Classical transit finished while armed and a usable `Running` policy took over.
    TransitFinishedToPolicy,
    /// A new `Running` classical trajectory preempted the policy or released `Hold`.
    ClassicalPreempted,
    /// Policy setpoint was missing (`None`).
    PolicyMissing,
    /// Policy reported `Idle`.
    PolicyIdle,
    /// Policy reported `Finished`.
    PolicyFinished,
    /// Policy reported `ErrorEmptyTrajectory` (e.g. policy `Fault` or invalid action).
    PolicyFault,
    /// Policy setpoint contained non-finite values or mismatched joint kinds.
    PolicyUnusable,
    /// Classical setpoint contained non-finite values or mismatched joint kinds.
    ClassicalUnusable,
}

/// Per-cycle arbitration telemetry from [`CuSetpointMuxTask`](super::CuSetpointMuxTask) /
/// [`CuAuditedSetpointMuxTask`](super::CuAuditedSetpointMuxTask).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Encode, Decode, Reflect)]
pub struct CuSetpointMuxReport {
    /// Active setpoint source this cycle (`Classical`, `Policy`, or `Hold`).
    pub source: CuSetpointSource,
    /// `true` on the exact cycle `source` changed (edge trigger for incident timelines).
    pub switched: bool,
    /// Reason for the most recent switch (or `Initial` before the first switch).
    pub reason: CuSetpointSwitchReason,
    /// `true` while the quintic bumpless blend is still decaying.
    pub blending: bool,
    /// Blend progress in `[0.0, 1.0]` (`1.0` when not blending). Dimensionless.
    pub blend_progress: f64,
}

impl Default for CuSetpointMuxReport {
    fn default() -> Self {
        Self {
            source: CuSetpointSource::Classical,
            switched: false,
            reason: CuSetpointSwitchReason::Initial,
            blending: false,
            blend_progress: 1.0,
        }
    }
}

/// Parameters (node `config:`) of [`CuSetpointMuxTask`](super::CuSetpointMuxTask) and
/// [`CuAuditedSetpointMuxTask`](super::CuAuditedSetpointMuxTask).
///
/// ```ron
/// config: {}                    // 0.2 s blend on every switch
/// config: {"blend_time": 0.5}   // seconds; 0.0 switches hard
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Reflect)]
#[serde(default, deny_unknown_fields)]
pub struct CuSetpointMuxParams {
    /// Duration over which the offset to a newly selected source decays to
    /// zero. `0` switches without blending.
    pub blend_time: Time,
}

impl Default for CuSetpointMuxParams {
    fn default() -> Self {
        Self {
            blend_time: Time::new::<second>(DEFAULT_MUX_BLEND_TIME_S),
        }
    }
}

impl CuSetpointMuxParams {
    /// Rejects a negative or non-finite `blend_time`.
    pub fn validate(&self) -> CuResult<()> {
        let s = self.blend_time.get::<second>();
        if !s.is_finite() || s < 0.0 {
            return Err(CuError::from(
                "repose-trajectory: 'blend_time' must be finite and not negative",
            ));
        }
        Ok(())
    }
}

/// Active blend: SI offsets (last emitted minus new source) at `start`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Blend<const N: usize> {
    pub(super) start_ns: u64,
    pub(super) position: [f64; N],
    pub(super) velocity: [f64; N],
    pub(super) acceleration: [f64; N],
}

/// Quintic correction from `(p0, v0, a0)` at `t = 0` to rest at `t = duration`:
/// returns `(position, velocity, acceleration)` at `t`.
pub(super) fn quintic_correction(
    p0: f64,
    v0: f64,
    a0: f64,
    duration: f64,
    t: f64,
) -> (f64, f64, f64) {
    if t >= duration {
        return (0.0, 0.0, 0.0);
    }
    let d = duration;
    let (d2, d3) = (d * d, d * d * d);
    let c3 = -(20.0 * p0 + 12.0 * v0 * d + 3.0 * a0 * d2) / (2.0 * d3);
    let c4 = (30.0 * p0 + 16.0 * v0 * d + 3.0 * a0 * d2) / (2.0 * d3 * d);
    let c5 = -(12.0 * p0 + 6.0 * v0 * d + a0 * d2) / (2.0 * d3 * d2);
    let (t2, t3) = (t * t, t * t * t);
    let t4 = t2 * t2;
    let p = p0 + v0 * t + 0.5 * a0 * t2 + c3 * t3 + c4 * t4 + c5 * t4 * t;
    let v = v0 + a0 * t + 3.0 * c3 * t2 + 4.0 * c4 * t3 + 5.0 * c5 * t4;
    let a = a0 + 6.0 * c3 * t + 12.0 * c4 * t2 + 20.0 * c5 * t3;
    (p, v, a)
}

/// A setpoint whose values are finite and whose joint kinds match `like`.
pub(super) fn usable<const N: usize>(
    sp: &CuTrajectoryFollowOutput<N>,
    like: Option<&CuTrajectoryFollowOutput<N>>,
) -> bool {
    let finite = sp.positions.iter().all(|q| q.si_value().is_finite())
        && sp.velocities.iter().all(|v| v.si_value().is_finite())
        && sp.accelerations.iter().all(|a| a.si_value().is_finite());
    let kinds = like.is_none_or(|like| {
        sp.positions
            .iter()
            .zip(like.positions.iter())
            .all(|(a, b)| core::mem::discriminant(a) == core::mem::discriminant(b))
    });
    finite && kinds
}
