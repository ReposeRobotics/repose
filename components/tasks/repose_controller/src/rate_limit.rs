//! Per-joint speed and acceleration rate limiting for position mode.

use crate::params::CuControllerStatus;
use crate::params::CuJointCommandPayload;
use cu29::prelude::*;
use repose_kinematics::CuJointPosition;
use repose_kinematics::CuJointStatePayload;
use repose_kinematics::CuJointVelocity;
use serde::Deserialize;
use serde::Serialize;

/// Per-joint command rate limit (position mode only).
///
/// Both limits are scalars applied to every joint in that joint's SI unit
/// (dimensionless SI magnitude): `max_speed` is rad/s for revolute and m/s
/// for prismatic joints, `max_acceleration` is rad/s² resp. m/s². Both must
/// be positive and finite.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Reflect)]
#[serde(deny_unknown_fields)]
pub struct CuRateLimit {
    /// Max joint speed (dimensionless SI magnitude, see type docs).
    pub max_speed: f64,
    /// Max joint acceleration (dimensionless SI magnitude, see type docs).
    pub max_acceleration: f64,
}

/// Prior-cycle state fed into [`CuRateLimit::apply`].
pub(crate) struct RateLimitHistory<'a, const N: usize> {
    pub(crate) time: Option<CuTime>,
    pub(crate) status: CuControllerStatus,
    pub(crate) positions: &'a [CuJointPosition; N],
    pub(crate) velocities: &'a [CuJointVelocity; N],
}

impl CuRateLimit {
    /// Checks that both limits are positive and finite.
    pub fn validate(&self) -> CuResult<()> {
        let ok = |v: f64| v.is_finite() && v > 0.0;
        if !ok(self.max_speed) || !ok(self.max_acceleration) {
            return Err(CuError::from(
                "repose-controller: rate limit 'max_speed'/'max_acceleration' must be positive and finite",
            ));
        }
        Ok(())
    }

    /// Applies speed and acceleration limits while a setpoint is followed
    /// (running or holding its end). Starts from the measured state after idle
    /// or fault so no stale command or velocity carries over.
    pub(crate) fn apply<const N: usize>(
        &self,
        now: CuTime,
        history: RateLimitHistory<'_, N>,
        measured: &CuJointStatePayload<N>,
        command: &mut CuJointCommandPayload<N>,
    ) {
        if !matches!(
            command.status,
            CuControllerStatus::Running | CuControllerStatus::Holding
        ) {
            return;
        }
        let following = matches!(
            history.status,
            CuControllerStatus::Running | CuControllerStatus::Holding
        );
        let (base_positions, base_velocities) = if following {
            (*history.positions, *history.velocities)
        } else {
            (
                measured.positions,
                measured
                    .positions
                    .map(|q| CuJointVelocity::from_coordinate(q, 0.0)),
            )
        };
        let nanos = match history.time {
            Some(previous) if following => now.as_nanos().saturating_sub(previous.as_nanos()),
            _ => 0,
        };
        if nanos == 0 {
            // No elapsed time (first cycle or a repeated tick): repeat the
            // last limited command.
            command.positions = base_positions;
            command.velocities = base_velocities;
            return;
        }
        let dt = nanos as f64 * 1e-9;
        let max_speed = self.max_speed;
        let max_acceleration = self.max_acceleration;
        let mut settled = true;
        for j in 0..N {
            let current = base_positions[j].si_value();
            let old_v = base_velocities[j].si_value();
            let target = command.positions[j].si_value();
            let desired = ((target - current) / dt).clamp(-max_speed, max_speed);
            let v = desired
                .clamp(old_v - max_acceleration * dt, old_v + max_acceleration * dt)
                .clamp(-max_speed, max_speed);
            let raw_next = current + v * dt;
            // On overflow stay where the last command was.
            let next = if raw_next.is_finite() {
                raw_next
            } else {
                current
            };
            command.positions[j] = base_positions[j].with_si_value(next);
            command.velocities[j] = CuJointVelocity::from_coordinate(command.positions[j], v);
            settled &= (command.positions[j].si_value() - target).abs() <= 1e-9 && v.abs() <= 1e-9;
        }
        // Holding is only reported once the limited command has
        // actually reached the held setpoint.
        if command.status == CuControllerStatus::Holding && !settled {
            command.status = CuControllerStatus::Running;
        }
    }
}
