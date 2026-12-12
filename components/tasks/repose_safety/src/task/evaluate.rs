//! Per-cycle evaluation order of [`CuSafetyShieldTask`].

use super::CuSafetyShieldTask;
use super::HoldContext;
use super::checks::SweepOutcome;
use super::checks::fault_witness;
use crate::params::CuHoldRelease;
use crate::report::CuSafetyReport;
use crate::report::CuSafetyVerdict;
use crate::report::CuSafetyWitness;
use cu29::prelude::*;
use cu29::units::si::f64::Length;
use cu29::units::si::f64::Velocity;
use cu29::units::si::length::meter;
use cu29::units::si::time::second;
use cu29::units::si::velocity::meter_per_second;
use repose_collision::CuCollisionEnv;
use repose_collision::CuPlanningScene;
use repose_collision::CuSceneRevision;
use repose_kinematics::CuJointStatePayload;
use repose_trajectory::CuFollowStatus;
use repose_trajectory::CuTrajectoryFollowOutput;

impl<
    const N: usize,
    const M: usize,
    const MAX_OBS: usize,
    const MAX_ATTACHED: usize,
    const MAX_CONTACTS: usize,
> CuSafetyShieldTask<N, M, MAX_OBS, MAX_ATTACHED, MAX_CONTACTS>
{
    /// Evaluates one control cycle in place without heap allocation.
    ///
    /// Order: robot fault, latched hold, non-motion inputs (sanitized), joint
    /// limits, finite-difference velocity, required scene, setpoint collision /
    /// workspace / TCP speed, swept `last_safe -> setpoint` segment, swept
    /// braking horizon.
    pub fn evaluate(
        &mut self,
        setpoint: Option<&CuTrajectoryFollowOutput<N>>,
        state: Option<&CuJointStatePayload<N>>,
        scene: Option<&CuPlanningScene<MAX_OBS, MAX_ATTACHED>>,
        out_setpoint: &mut CuTrajectoryFollowOutput<N>,
        out_report: &mut CuSafetyReport,
    ) -> CuResult<()> {
        let scene_revision = scene.map_or(CuSceneRevision::INITIAL, CuPlanningScene::revision);
        let scene_missing = self.params.require_scene && scene.is_none();
        let env = scene.map_or(CuCollisionEnv::EMPTY, CuPlanningScene::collision_env);
        let verify = (!scene_missing).then_some(&env);
        let zero_speed = Velocity::new::<meter_per_second>(0.0);
        let mut hold = HoldContext {
            verify,
            state,
            min_clearance_m: f64::INFINITY,
            tcp_speed: zero_speed,
            scene_revision,
        };

        // Robot fault / emergency stop: never command motion, re-anchor on recovery.
        if let Some(witness) = state.and_then(|st| fault_witness(st.status)) {
            self.last_safe = None;
            self.write_unverified_hold(true, state, out_setpoint);
            self.engage_latch(witness);
            *out_report = CuSafetyReport {
                verdict: CuSafetyVerdict::HeldRobotFault,
                transition: self.monitor.update(true),
                near_miss: false,
                min_clearance: Length::new::<meter>(f64::INFINITY),
                tcp_speed: zero_speed,
                witness,
                scene_revision,
            };
            return Ok(());
        }

        if self.last_safe.is_none()
            && let Some(measured) = self.valid_clamped_measured(state)
        {
            self.last_safe = Some(measured);
        }

        let active = setpoint.filter(|sp| {
            !matches!(
                sp.status,
                CuFollowStatus::Idle | CuFollowStatus::ErrorEmptyTrajectory
            )
        });

        if let Some(witness) = self.latched {
            if self.params.hold_release == CuHoldRelease::OnIdle && active.is_none() {
                self.latched = None;
            } else {
                self.finish_hold(
                    CuSafetyVerdict::HeldLatched,
                    witness,
                    &hold,
                    out_setpoint,
                    out_report,
                );
                return Ok(());
            }
        }

        let Some(sp) = active else {
            let malformed = self.write_non_motion(setpoint, state, out_setpoint);
            let (verdict, witness) = if scene_missing {
                (CuSafetyVerdict::HeldMissingScene, CuSafetyWitness::None)
            } else if let Some(index) = malformed {
                (
                    CuSafetyVerdict::HeldJointLimits,
                    CuSafetyWitness::Joint { index },
                )
            } else {
                (CuSafetyVerdict::Clear, CuSafetyWitness::None)
            };
            *out_report = CuSafetyReport {
                verdict,
                transition: self.monitor.update(!verdict.is_clear()),
                near_miss: false,
                min_clearance: Length::new::<meter>(f64::INFINITY),
                tcp_speed: zero_speed,
                witness,
                scene_revision,
            };
            return Ok(());
        };

        if let Some(index) = self.check_joint_limits(sp) {
            self.finish_hold(
                CuSafetyVerdict::HeldJointLimits,
                CuSafetyWitness::Joint { index },
                &hold,
                out_setpoint,
                out_report,
            );
            return Ok(());
        }

        // Velocity estimates: commanded, measured, and finite difference from the
        // last accepted configuration (catches zero-velocity position jumps).
        let anchor = self.last_safe;
        let v_cmd = sp.velocities.map(|v| v.si_value());
        let v_meas = self.valid_measured_velocity(state);
        let v_fd = anchor.and_then(|a| self.finite_difference_velocity(&a, &sp.positions));
        if let Some(index) = v_fd.and_then(|v| self.finite_difference_violation(&v)) {
            self.finish_hold(
                CuSafetyVerdict::HeldJointLimits,
                CuSafetyWitness::Joint { index },
                &hold,
                out_setpoint,
                out_report,
            );
            return Ok(());
        }
        let mut v_eff = v_cmd;
        for candidate in [v_meas, v_fd].into_iter().flatten() {
            for (eff, c) in v_eff.iter_mut().zip(candidate) {
                if c.abs() > eff.abs() {
                    *eff = c;
                }
            }
        }

        let mut jac = [[0.0_f64; N]; 6];
        self.chain.geometric_jacobian(&sp.positions, &mut jac)?;
        // Vectors identical to the commanded one give the same TCP speed; skip them.
        let tcp_speed_mps = [v_meas, v_fd]
            .into_iter()
            .flatten()
            .filter(|v| *v != v_cmd)
            .map(|v| Self::tcp_speed(&jac, &v))
            .fold(Self::tcp_speed(&jac, &v_cmd), |acc, s| {
                if acc.is_nan() || s.is_nan() {
                    f64::NAN
                } else {
                    acc.max(s)
                }
            });
        let tcp_speed = Velocity::new::<meter_per_second>(tcp_speed_mps);
        hold.tcp_speed = tcp_speed;

        if scene_missing {
            self.finish_hold(
                CuSafetyVerdict::HeldMissingScene,
                CuSafetyWitness::None,
                &hold,
                out_setpoint,
                out_report,
            );
            return Ok(());
        }

        let Some(eval) = self.evaluate_config(&sp.positions, &env)? else {
            hold.verify = None;
            self.finish_hold(
                CuSafetyVerdict::HeldInvalidScene,
                CuSafetyWitness::None,
                &hold,
                out_setpoint,
                out_report,
            );
            return Ok(());
        };
        let (mut min_clearance_m, mut witness) = eval.tightest();
        let mut verdict = if eval.in_collision {
            witness = eval.collision_witness;
            min_clearance_m = eval.collision_dist_m;
            CuSafetyVerdict::HeldCollision
        } else if eval.fence_dist_m < 0.0 {
            witness = eval.fence_witness;
            min_clearance_m = eval.fence_dist_m;
            CuSafetyVerdict::HeldWorkspaceFence
        } else if self.params.max_tcp_speed.is_some_and(|limit| {
            !tcp_speed_mps.is_finite() || tcp_speed_mps > limit.get::<meter_per_second>()
        }) {
            CuSafetyVerdict::HeldTcpSpeed
        } else {
            CuSafetyVerdict::Clear
        };

        // Swept path from the last accepted configuration: no tunneling through
        // thin obstacles or fences on a large single-cycle step.
        if verdict.is_clear()
            && let Some(anchor) = anchor
            && anchor != sp.positions
        {
            let outcome = self.sweep(&anchor, &sp.positions, &env, false)?;
            if let Some(v) = self.apply_sweep(
                outcome,
                CuSafetyVerdict::HeldCollision,
                CuSafetyVerdict::HeldWorkspaceFence,
                CuSafetyVerdict::HeldJointLimits,
                &mut min_clearance_m,
                &mut witness,
            ) {
                verdict = v;
            }
        }

        // Swept braking horizon `q -> clamp(q + v_eff * horizon)`.
        if verdict.is_clear()
            && let Some(horizon) = self.params.braking_horizon
        {
            match self.braking_target(&sp.positions, &v_eff, horizon.get::<second>())? {
                Ok(q_brake) => {
                    let outcome = self.sweep(&sp.positions, &q_brake, &env, true)?;
                    if let Some(v) = self.apply_sweep(
                        outcome,
                        CuSafetyVerdict::HeldBrakingLookahead,
                        CuSafetyVerdict::HeldBrakingLookahead,
                        CuSafetyVerdict::HeldBrakingLookahead,
                        &mut min_clearance_m,
                        &mut witness,
                    ) {
                        verdict = v;
                    }
                }
                Err(index) => {
                    verdict = CuSafetyVerdict::HeldBrakingLookahead;
                    witness = CuSafetyWitness::Joint { index };
                }
            }
        }

        if verdict == CuSafetyVerdict::HeldInvalidScene {
            hold.verify = None;
        }
        if !verdict.is_clear() {
            hold.min_clearance_m = min_clearance_m;
            self.finish_hold(verdict, witness, &hold, out_setpoint, out_report);
            return Ok(());
        }

        self.last_safe = Some(sp.positions);
        *out_setpoint = sp.clone();
        let near_miss_threshold_m =
            self.model.safety_margin().get::<meter>() + self.params.near_miss_margin.get::<meter>();
        *out_report = CuSafetyReport {
            verdict,
            transition: self.monitor.update(false),
            near_miss: min_clearance_m < near_miss_threshold_m,
            min_clearance: Length::new::<meter>(min_clearance_m),
            tcp_speed,
            witness,
            scene_revision,
        };
        Ok(())
    }

    /// Folds a sweep outcome into the running clearance/witness, returning the
    /// held verdict if the sweep failed.
    fn apply_sweep(
        &self,
        outcome: SweepOutcome,
        on_collision: CuSafetyVerdict,
        on_fence: CuSafetyVerdict,
        on_too_long: CuSafetyVerdict,
        min_clearance_m: &mut f64,
        witness: &mut CuSafetyWitness,
    ) -> Option<CuSafetyVerdict> {
        match outcome {
            SweepOutcome::Clear {
                min_dist_m,
                witness: w,
            } => {
                if min_dist_m < *min_clearance_m {
                    *min_clearance_m = min_dist_m;
                    *witness = w;
                }
                None
            }
            SweepOutcome::Collision { dist_m, witness: w } => {
                *min_clearance_m = min_clearance_m.min(dist_m);
                *witness = w;
                Some(on_collision)
            }
            SweepOutcome::Fence { dist_m, witness: w } => {
                *min_clearance_m = min_clearance_m.min(dist_m);
                *witness = w;
                Some(on_fence)
            }
            SweepOutcome::TooLong { joint } => {
                *witness = CuSafetyWitness::Joint { index: joint };
                Some(on_too_long)
            }
            SweepOutcome::InvalidScene => Some(CuSafetyVerdict::HeldInvalidScene),
        }
    }

    /// Writes a sanitized non-motion setpoint (no setpoint, `Idle`, or
    /// `ErrorEmptyTrajectory`): zero velocity and acceleration, and positions
    /// replaced by the last safe / clamped measured / zero configuration when
    /// malformed. Returns the first malformed joint index.
    fn write_non_motion(
        &self,
        setpoint: Option<&CuTrajectoryFollowOutput<N>>,
        state: Option<&CuJointStatePayload<N>>,
        out_setpoint: &mut CuTrajectoryFollowOutput<N>,
    ) -> Option<u16> {
        let fallback = || {
            self.last_safe
                .or_else(|| self.valid_clamped_measured(state))
                .unwrap_or_else(|| self.zero_positions())
        };
        let Some(sp) = setpoint else {
            Self::write_still(fallback(), CuFollowStatus::Idle, out_setpoint);
            return None;
        };
        let malformed = self.malformed_joint(sp);
        let positions = if malformed.is_some() {
            fallback()
        } else {
            sp.positions
        };
        Self::write_still(positions, sp.status, out_setpoint);
        malformed
    }
}
