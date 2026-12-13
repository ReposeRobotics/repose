//! Fixed-capacity trajectory payload, waypoint, and interpolation types.

use bincode::Decode;
use bincode::Encode;
use cu29::prelude::*;
use cu29::units::si::f64::Time;
use cu29::units::si::time::second;
use repose_kinematics::CuJointAcceleration;
use repose_kinematics::CuJointPosition;
use repose_kinematics::CuJointVelocity;
use serde::Deserialize;
use serde::Serialize;

/// Maximum number of waypoints in a [`CuTrajectoryPayload`].
pub const MAX_TRAJECTORY_POINTS: usize = 64;

/// Single timestamped joint waypoint with positions and velocities.
#[derive(Debug, Clone, PartialEq, Encode, Decode, Serialize, Deserialize, Reflect)]
#[reflect(no_field_bounds, from_reflect = false)]
pub struct CuTrajectoryPoint<const N: usize> {
    /// Elapsed time since trajectory start.
    pub time_from_start: Time,
    #[serde(with = "repose_kinematics::serde_arrays::position_array")]
    pub positions: [CuJointPosition; N],
    #[serde(with = "repose_kinematics::serde_arrays::velocity_array")]
    pub velocities: [CuJointVelocity; N],
    /// Joint accelerations (`rad/s^2` revolute, `m/s^2` prismatic).
    ///
    /// Only quintic sampling ([`CuTrajectoryPayload::sample_quintic`]) reads
    /// them; the other kinds derive acceleration from velocities. Trajectories
    /// that rest at, or have zero acceleration at, every waypoint store zero.
    #[serde(with = "repose_kinematics::serde_arrays::acceleration_array")]
    pub accelerations: [CuJointAcceleration; N],
}

impl<const N: usize> Default for CuTrajectoryPoint<N> {
    fn default() -> Self {
        Self {
            time_from_start: Time::default(),
            positions: [CuJointPosition::default(); N],
            velocities: [CuJointVelocity::default(); N],
            accelerations: [CuJointAcceleration::default(); N],
        }
    }
}

/// Reconstruction of the motion between stored trajectory points.
///
/// Stored on every [`CuTrajectoryPayload`] (set by the parameterizer that
/// produced it) and used by [`CuTrajectoryPayload::sample`].
#[derive(
    Default, Debug, Clone, Copy, PartialEq, Eq, Encode, Decode, Serialize, Deserialize, Reflect,
)]
#[serde(rename_all = "snake_case")]
pub enum CuTrajectoryInterpolation {
    /// Positions and velocities are interpolated linearly
    /// ([`CuTrajectoryPayload::sample_linear`]).
    #[default]
    Linear,
    /// Position and velocity are reconstructed using cubic Hermite interpolation
    /// ([`CuTrajectoryPayload::sample_cubic`]).
    Cubic,
    /// Position and velocity are reconstructed with the quintic Hermite motion
    /// through the stored positions, velocities and accelerations
    /// ([`CuTrajectoryPayload::sample_quintic`]).
    Quintic,
}

/// Fixed-capacity timestamped joint trajectory (`CuMsgPayload`-compliant).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Reflect)]
#[reflect(no_field_bounds, from_reflect = false)]
pub struct CuTrajectoryPayload<const N: usize, const MAX_POINTS: usize = MAX_TRAJECTORY_POINTS> {
    #[serde(with = "crate::serde_arrays::trajectory_point_array")]
    pub points: [CuTrajectoryPoint<N>; MAX_POINTS],
    /// Number of valid waypoints in `points[..len]`.
    pub len: u32,
    /// How [`CuTrajectoryPayload::sample`] reconstructs the motion between
    /// points. [`crate::parameterize`] and [`crate::parameterize_cartesian_path`] set it to
    /// the reconstruction their limits were validated on; hand-built
    /// trajectories default to [`CuTrajectoryInterpolation::Linear`].
    #[serde(default)]
    pub interpolation: CuTrajectoryInterpolation,
}

// The bincode derive currently emits invalid impl generics for const defaults.
impl<const N: usize, const MAX_POINTS: usize> Encode for CuTrajectoryPayload<N, MAX_POINTS> {
    fn encode<E: bincode::enc::Encoder>(
        &self,
        encoder: &mut E,
    ) -> Result<(), bincode::error::EncodeError> {
        Encode::encode(&self.points, encoder)?;
        Encode::encode(&self.len, encoder)?;
        Encode::encode(&self.interpolation, encoder)
    }
}
impl<C, const N: usize, const MAX_POINTS: usize> Decode<C> for CuTrajectoryPayload<N, MAX_POINTS> {
    fn decode<D: bincode::de::Decoder<Context = C>>(
        decoder: &mut D,
    ) -> Result<Self, bincode::error::DecodeError> {
        let points = Decode::decode(decoder)?;
        let len: u32 = Decode::decode(decoder)?;
        if len as usize > MAX_POINTS {
            return Err(bincode::error::DecodeError::Other(
                "trajectory exceeds capacity",
            ));
        }
        Ok(Self {
            points,
            len,
            interpolation: Decode::decode(decoder)?,
        })
    }
}
impl<'de, C, const N: usize, const MAX_POINTS: usize> bincode::BorrowDecode<'de, C>
    for CuTrajectoryPayload<N, MAX_POINTS>
{
    fn borrow_decode<D: bincode::de::BorrowDecoder<'de, Context = C>>(
        decoder: &mut D,
    ) -> Result<Self, bincode::error::DecodeError> {
        Decode::decode(decoder)
    }
}

impl<const N: usize, const MAX_POINTS: usize> Default for CuTrajectoryPayload<N, MAX_POINTS> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize, const MAX_POINTS: usize> CuTrajectoryPayload<N, MAX_POINTS> {
    /// Creates an empty trajectory with [`CuTrajectoryInterpolation::Linear`].
    pub fn new() -> Self {
        Self {
            points: core::array::from_fn(|_| CuTrajectoryPoint::default()),
            len: 0,
            interpolation: CuTrajectoryInterpolation::Linear,
        }
    }

    /// Returns `true` when the trajectory holds no waypoints.
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Returns the number of valid waypoints.
    pub const fn len(&self) -> usize {
        self.len as usize
    }

    /// Returns the last waypoint time, or zero when empty.
    pub fn duration(&self) -> Time {
        if self.is_empty() {
            Time::default()
        } else {
            self.points[self.len as usize - 1].time_from_start
        }
    }

    /// Borrows the valid waypoint prefix.
    pub fn points(&self) -> &[CuTrajectoryPoint<N>] {
        &self.points[..self.len as usize]
    }

    /// Appends a waypoint; times must be finite and strictly increasing.
    pub fn push(&mut self, point: CuTrajectoryPoint<N>) -> CuResult<()> {
        if self.len as usize >= MAX_POINTS {
            return Err(CuError::from("Trajectory is full"));
        }
        let t_s = point.time_from_start.get::<second>();
        if !t_s.is_finite() {
            return Err(CuError::from("Trajectory times must be finite"));
        }
        if !self.is_empty()
            && t_s
                <= self.points[self.len as usize - 1]
                    .time_from_start
                    .get::<second>()
        {
            return Err(CuError::from(
                "Trajectory times must be strictly increasing",
            ));
        }
        self.points[self.len as usize] = point;
        self.len += 1;
        Ok(())
    }

    /// Drops all waypoints; the interpolation is kept.
    pub fn clear(&mut self) {
        self.len = 0;
    }
}
