//! [`CuJointPlanner`] implementation along with sampling and steering helpers.

use crate::params::CuJointRrtStarParams;
use crate::params::RRT_STAR_MAX_NODES;
use crate::tree::CuJointRrtStar;
use crate::tree::RrtNode;
use cu_rng::CuRng;
use cu_rng::prelude::RngExt;
use cu29::cutask_anytime::Quality;
use cu29::prelude::*;
use repose_collision::CuRobotCollisionModel;
use repose_kinematics::CuJointMetric;
use repose_kinematics::CuJointPosition;
use repose_kinematics::CuKinematicChain;
use repose_motion_planning::CuJointPlanPath;
use repose_motion_planning::CuJointPlanRequest;
use repose_motion_planning::CuJointPlanner;
use repose_motion_planning::CuPathConstraintSet;
use repose_motion_planning::CuPlanStatus;
use repose_motion_planning::CuPlannerKind;
use repose_motion_planning::CuSceneValidity;
use repose_motion_planning::joint_distance;

impl<const N: usize, const M: usize> CuJointRrtStar<N, M> {
    pub(crate) fn sample_config(&mut self) -> [CuJointPosition; N] {
        let coin: f64 = self.rng.random();
        if coin < self.params.goal_bias {
            return self.goal;
        }
        let joints = self.validity.chain().joints();
        let mut q = [CuJointPosition::default(); N];
        let mut j = 0;
        while j < N {
            let lo = joints[j].limits.lower().si_value();
            let hi = joints[j].limits.upper().si_value();
            let u: f64 = self.rng.random();
            q[j] = joints[j].limits.lower().with_si_value(lo + u * (hi - lo));
            j += 1;
        }
        q
    }
}

pub(crate) fn joint_distance_sq<const N: usize>(
    a: &[CuJointPosition; N],
    b: &[CuJointPosition; N],
    metric: CuJointMetric,
) -> f64 {
    let mut sum = 0.0_f64;
    let mut j = 0;
    while j < N {
        let d = metric.normalized(b[j]) - metric.normalized(a[j]);
        sum += d * d;
        j += 1;
    }
    sum
}

pub(crate) fn steer<const N: usize>(
    from: &[CuJointPosition; N],
    to: &[CuJointPosition; N],
    max_step: f64,
    metric: CuJointMetric,
) -> [CuJointPosition; N] {
    let dist = joint_distance(from, to, metric);
    if dist <= max_step || dist <= 1e-12 {
        return *to;
    }
    let scale = max_step / dist;
    let mut out = [CuJointPosition::default(); N];
    let mut i = 0;
    while i < N {
        let a = from[i].si_value();
        let b = to[i].si_value();
        out[i] = from[i].with_si_value(a + scale * (b - a));
        i += 1;
    }
    out
}

impl<const N: usize, const M: usize> CuJointPlanner<N, M> for CuJointRrtStar<N, M> {
    const KIND: CuPlannerKind = CuPlannerKind::Sampling;

    type Params = CuJointRrtStarParams;

    fn new(
        chain: CuKinematicChain<N>,
        collision_model: CuRobotCollisionModel<N, M>,
        params: CuJointRrtStarParams,
    ) -> CuResult<Self> {
        params.validate()?;
        Ok(Self {
            validity: CuSceneValidity::new(chain, collision_model, params.collision_check_step),
            params,
            start: [CuJointPosition::default(); N],
            goal: [CuJointPosition::default(); N],
            straight_line_cost: 0.0,
            nodes: [RrtNode::default(); RRT_STAR_MAX_NODES],
            node_count: 0,
            goal_node_idx: None,
            best_cost: f64::INFINITY,
            iterations: 0,
            rng: CuRng::from_seed(0),
            status: CuPlanStatus::InvalidRequest,
        })
    }

    fn begin(&mut self, request: &CuJointPlanRequest<N>, seed: u64) -> CuResult<CuPlanStatus> {
        self.start = request.start;
        self.goal = request.goal;
        self.straight_line_cost = joint_distance(&self.start, &self.goal, self.params.metric);
        self.node_count = 0;
        self.goal_node_idx = None;
        self.best_cost = f64::INFINITY;
        self.iterations = 0;
        self.rng.reseed(seed);
        self.status = if !self.validity.capture(&request.scene, &request.exclusions) {
            CuPlanStatus::InvalidRequest
        } else if !self.validity.is_configuration_free(&self.start) {
            CuPlanStatus::InvalidStart
        } else if !self.validity.is_configuration_free(&self.goal) {
            CuPlanStatus::InvalidGoal
        } else {
            CuPlanStatus::Searching
        };
        if self.status != CuPlanStatus::Searching {
            return Ok(self.status);
        }
        self.nodes[0] = RrtNode {
            q: self.start,
            parent: u16::MAX,
            parent_dist: 0.0,
            cost: 0.0,
        };
        self.node_count = 1;
        if self.straight_line_cost <= 1e-9 {
            self.goal_node_idx = Some(0);
            self.best_cost = 0.0;
        } else if self
            .validity
            .is_segment_interior_free(&self.start, &self.goal)
        {
            // Direct line of sight: the straight line is optimal.
            self.nodes[1] = RrtNode {
                q: self.goal,
                parent: 0,
                parent_dist: self.straight_line_cost,
                cost: self.straight_line_cost,
            };
            self.node_count = 2;
            self.goal_node_idx = Some(1);
            self.best_cost = self.straight_line_cost;
        }
        self.refresh_status();
        Ok(self.status)
    }

    fn step(&mut self, budget: u32) -> CuResult<CuPlanStatus> {
        self.grow(budget);
        Ok(self.status)
    }

    fn write_best(&self, out: &mut CuJointPlanPath<N>) -> CuPlanStatus {
        out.len = 0;
        out.cost = f64::INFINITY;
        out.effort = self.iterations;
        out.status = self.status;
        out.scene_revision = self.scene_revision();
        out.exclusions = self.exclusions().clone();
        if !self.status.has_path() {
            return self.status;
        }
        match self.write_path(&mut out.waypoints) {
            Some(len) => {
                out.len = len;
                out.cost = self.path_cost(&out.waypoints, len);
            }
            None => out.status = CuPlanStatus::CapacityExceeded,
        }
        out.status
    }

    fn quality(&self) -> Quality {
        CuJointRrtStar::quality(self)
    }

    fn set_path_constraints(&mut self, constraints: &CuPathConstraintSet) -> CuResult<()> {
        self.validity.set_path_constraints(constraints)?;
        self.status = CuPlanStatus::InvalidRequest;
        self.node_count = 0;
        self.goal_node_idx = None;
        self.best_cost = f64::INFINITY;
        self.iterations = 0;
        Ok(())
    }

    fn clear_path_constraints(&mut self) {
        self.validity.clear_path_constraints();
        self.status = CuPlanStatus::InvalidRequest;
        self.node_count = 0;
        self.goal_node_idx = None;
        self.best_cost = f64::INFINITY;
        self.iterations = 0;
    }
}

repose_motion_planning::impl_planner_type_path!(
    CuJointRrtStar,
    "repose_joint_rrt_star::CuJointRrtStar"
);
