//! Fixed-capacity RRT* search tree, rewiring, and path extraction.

use crate::params::CuJointRrtStarParams;
use crate::params::RRT_STAR_MAX_NODES;
use crate::params::is_converged_quality;
use crate::planner::joint_distance_sq;
use crate::planner::steer;
use cu_rng::CuRng;
use cu29::cutask_anytime::Quality;
use cu29::cutask_anytime::quality_from_f32;
use repose_collision::CuSceneExclusions;
use repose_collision::CuSceneRevision;
use repose_kinematics::CuJointPosition;
use repose_kinematics::CuJointPositionsPayload;
use repose_motion_planning::CuPlanStatus;
use repose_motion_planning::CuSceneValidity;
use repose_motion_planning::MAX_EXCLUSIONS;
use repose_motion_planning::MAX_WAYPOINTS;
use repose_motion_planning::joint_distance;

#[derive(Clone, Copy)]
pub(crate) struct RrtNode<const N: usize> {
    pub(crate) q: [CuJointPosition; N],
    pub(crate) parent: u16,
    pub(crate) parent_dist: f64,
    pub(crate) cost: f64,
}

impl<const N: usize> Default for RrtNode<N> {
    fn default() -> Self {
        Self {
            q: [CuJointPosition::default(); N],
            parent: u16::MAX,
            parent_dist: 0.0,
            cost: 0.0,
        }
    }
}

/// Allocation-free fixed-capacity joint-space RRT* solver.
///
/// Built with [`CuJointPlanner::new`](repose_motion_planning::CuJointPlanner::new)
/// from robot models and [`CuJointRrtStarParams`] (invalid parameters fail
/// there); runs in [`CuJointRrtStarTask`](crate::CuJointRrtStarTask).
pub struct CuJointRrtStar<const N: usize, const M: usize = N> {
    pub(crate) validity: CuSceneValidity<N, M>,
    pub(crate) params: CuJointRrtStarParams,
    pub(crate) start: [CuJointPosition; N],
    pub(crate) goal: [CuJointPosition; N],
    pub(crate) straight_line_cost: f64,
    pub(crate) nodes: [RrtNode<N>; RRT_STAR_MAX_NODES],
    pub(crate) node_count: usize,
    pub(crate) goal_node_idx: Option<usize>,
    pub(crate) best_cost: f64,
    pub(crate) iterations: u32,
    pub(crate) rng: CuRng,
    pub(crate) status: CuPlanStatus,
}

impl<const N: usize, const M: usize> CuJointRrtStar<N, M> {
    /// The validated planner parameters.
    pub const fn params(&self) -> &CuJointRrtStarParams {
        &self.params
    }

    /// Updates the job status after tree changes.
    pub(crate) fn refresh_status(&mut self) {
        if self.status.is_final() && !self.status.has_path() {
            return;
        }
        let cap = (self.params.max_nodes as usize).min(RRT_STAR_MAX_NODES);
        let done = self.node_count >= cap || is_converged_quality(self.quality());
        self.status = match (self.has_solution(), done) {
            (true, true) => CuPlanStatus::Converged,
            (true, false) => CuPlanStatus::Improving,
            (false, true) => CuPlanStatus::Exhausted,
            (false, false) => CuPlanStatus::Searching,
        };
    }

    /// Runs `budget` bounded RRT* iterations in place.
    pub fn grow(&mut self, budget: u32) {
        if self.status.is_final() {
            return;
        }
        let cap = (self.params.max_nodes as usize).min(RRT_STAR_MAX_NODES);
        let step = self.params.step_size;
        let goal_threshold = self.params.goal_threshold;
        let rewire_radius = self.params.rewire_radius;

        let mut it = 0;
        while it < budget {
            if self.node_count >= cap {
                break;
            }
            self.iterations += 1;
            it += 1;

            let q_sample = self.sample_config();
            let nearest_idx = self.nearest_node(&q_sample);
            let q_new = steer(
                &self.nodes[nearest_idx].q,
                &q_sample,
                step,
                self.params.metric,
            );

            // Informed pruning: skip configurations that cannot possibly improve best_cost
            let dist_to_goal = joint_distance(&q_new, &self.goal, self.params.metric);
            let min_possible =
                joint_distance(&self.start, &q_new, self.params.metric) + dist_to_goal;
            if min_possible >= self.best_cost {
                continue;
            }

            if !self.validity.is_configuration_free(&q_new) {
                continue;
            }

            if !self
                .validity
                .is_segment_interior_free(&self.nodes[nearest_idx].q, &q_new)
            {
                continue;
            }

            // Compute nearest distance once; collect all neighbors within `rewire_radius`
            // in a single pass using squared-distance pre-filtering.
            let nearest_dist =
                joint_distance(&self.nodes[nearest_idx].q, &q_new, self.params.metric);
            let rewire_radius_sq = rewire_radius * rewire_radius;
            let mut neighbors = [(0_u16, 0.0_f64); RRT_STAR_MAX_NODES];
            let mut neighbor_count = 0usize;
            let mut idx = 0;
            while idx < self.node_count {
                if idx == nearest_idx {
                    if nearest_dist <= rewire_radius && neighbor_count < neighbors.len() {
                        neighbors[neighbor_count] = (idx as u16, nearest_dist);
                        neighbor_count += 1;
                    }
                } else {
                    let d_sq = joint_distance_sq(&self.nodes[idx].q, &q_new, self.params.metric);
                    if d_sq <= rewire_radius_sq {
                        let d = libm::sqrt(d_sq);
                        if d <= rewire_radius && neighbor_count < neighbors.len() {
                            neighbors[neighbor_count] = (idx as u16, d);
                            neighbor_count += 1;
                        }
                    }
                }
                idx += 1;
            }

            // Choose best parent inside `rewire_radius` neighborhood (exact index order).
            let mut best_parent = nearest_idx;
            let mut best_parent_dist = nearest_dist;
            let mut best_new_cost = self.nodes[nearest_idx].cost + nearest_dist;

            let mut n = 0;
            while n < neighbor_count {
                let (nbr_u16, d) = neighbors[n];
                let idx = nbr_u16 as usize;
                if idx != nearest_idx {
                    let cand_cost = self.nodes[idx].cost + d;
                    if cand_cost < best_new_cost
                        && self
                            .validity
                            .is_segment_interior_free(&self.nodes[idx].q, &q_new)
                    {
                        best_parent = idx;
                        best_parent_dist = d;
                        best_new_cost = cand_cost;
                    }
                }
                n += 1;
            }

            let new_idx = self.node_count;
            self.nodes[new_idx] = RrtNode {
                q: q_new,
                parent: best_parent as u16,
                parent_dist: best_parent_dist,
                cost: best_new_cost,
            };
            self.node_count += 1;

            // Rewire neighbors through `new_idx` if cheaper. Skipping ancestors of
            // `new_idx` keeps the parent links acyclic.
            let mut rewired = false;
            let mut n = 0;
            while n < neighbor_count {
                let (nbr_u16, d) = neighbors[n];
                let nbr = nbr_u16 as usize;
                if nbr != best_parent
                    && best_new_cost + d < self.nodes[nbr].cost
                    && !self.is_ancestor_of(nbr, new_idx)
                    && self
                        .validity
                        .is_segment_interior_free(&q_new, &self.nodes[nbr].q)
                {
                    self.nodes[nbr].parent = new_idx as u16;
                    self.nodes[nbr].parent_dist = d;
                    self.nodes[nbr].cost = best_new_cost + d;
                    rewired = true;
                }
                n += 1;
            }

            // Propagate rewired costs to descendants so tree costs stay consistent.
            if rewired {
                let mut pass = 0;
                loop {
                    let mut changed = false;
                    let mut i = 0;
                    while i < self.node_count {
                        let p = self.nodes[i].parent;
                        if p != u16::MAX {
                            let pu = p as usize;
                            let c = self.nodes[pu].cost + self.nodes[i].parent_dist;
                            if c < self.nodes[i].cost - 1e-12 {
                                self.nodes[i].cost = c;
                                changed = true;
                            }
                        }
                        i += 1;
                    }
                    pass += 1;
                    if !changed || pass >= self.node_count {
                        break;
                    }
                }
                if let Some(g) = self.goal_node_idx
                    && self.nodes[g].cost < self.best_cost
                {
                    self.best_cost = self.nodes[g].cost;
                }
            }

            // Try connecting `new_idx` to `goal` if within `goal_threshold` and capacity allows
            if dist_to_goal <= goal_threshold
                && best_new_cost + dist_to_goal < self.best_cost
                && self.validity.is_segment_interior_free(&q_new, &self.goal)
            {
                if let Some(g_idx) = self.goal_node_idx {
                    self.nodes[g_idx].parent = new_idx as u16;
                    self.nodes[g_idx].parent_dist = dist_to_goal;
                    self.nodes[g_idx].cost = best_new_cost + dist_to_goal;
                    self.best_cost = best_new_cost + dist_to_goal;
                } else if self.node_count < cap {
                    let g_idx = self.node_count;
                    self.nodes[g_idx] = RrtNode {
                        q: self.goal,
                        parent: new_idx as u16,
                        parent_dist: dist_to_goal,
                        cost: best_new_cost + dist_to_goal,
                    };
                    self.node_count += 1;
                    self.goal_node_idx = Some(g_idx);
                    self.best_cost = best_new_cost + dist_to_goal;
                }
            }
        }
        self.refresh_status();
    }

    /// Returns `true` if a collision-free path from `start` to `goal` has been found.
    pub const fn has_solution(&self) -> bool {
        self.goal_node_idx.is_some()
    }

    /// Returns `true` if the node buffer is full or the path is already straight-line optimal.
    pub fn is_exhausted(&self) -> bool {
        let cap = (self.params.max_nodes as usize).min(RRT_STAR_MAX_NODES);
        self.status.is_final() || self.node_count >= cap || is_converged_quality(self.quality())
    }

    /// Returns the best joint-space path cost found so far.
    pub fn best_cost(&self) -> f64 {
        self.best_cost
    }

    /// Returns the number of RRT* iterations executed for the current job.
    pub const fn iterations(&self) -> u32 {
        self.iterations
    }

    /// Returns the number of nodes currently in the tree.
    pub const fn tree_size(&self) -> u32 {
        self.node_count as u32
    }

    /// Returns the scene revision captured for the current job.
    pub const fn scene_revision(&self) -> CuSceneRevision {
        self.validity.scene_revision()
    }

    /// Exclusions captured for the current job.
    pub const fn exclusions(&self) -> &CuSceneExclusions<MAX_EXCLUSIONS> {
        self.validity.exclusions()
    }

    /// Computes the normalized quality in `[0.0, 1.0]` (`straight_line_cost / best_cost`).
    pub fn quality(&self) -> Quality {
        self.quality_of_cost(self.best_cost)
    }

    /// Computes the normalized quality in `[0.0, 1.0]` of an actually emitted path
    /// (`straight_line_cost / cost`).
    pub fn quality_of_cost(&self, cost: f64) -> Quality {
        if !self.has_solution() || !cost.is_finite() {
            return quality_from_f32(0.0);
        }
        if self.straight_line_cost <= 1e-9 || cost <= 1e-9 {
            return quality_from_f32(1.0);
        }
        let ratio = (self.straight_line_cost / cost).clamp(0.0, 1.0);
        quality_from_f32(ratio as f32)
    }

    /// Dimensionless joint-space L2 cost of an emitted waypoint sequence
    /// (`waypoints[..len]`) using the configured metric.
    pub fn path_cost(
        &self,
        waypoints: &[CuJointPositionsPayload<N>; MAX_WAYPOINTS],
        len: u32,
    ) -> f64 {
        let mut total = 0.0_f64;
        let mut i = 0usize;
        while i + 1 < len as usize {
            total += joint_distance(
                &waypoints[i].positions,
                &waypoints[i + 1].positions,
                self.params.metric,
            );
            i += 1;
        }
        total
    }

    /// Extracts and shortcuts the best path in place into `out_waypoints`, returning the
    /// number of waypoints written (`Some(len)`), or `None` if no solution exists or the
    /// shortcut path still exceeds `MAX_WAYPOINTS`.
    pub fn write_path(
        &self,
        out_waypoints: &mut [CuJointPositionsPayload<N>; MAX_WAYPOINTS],
    ) -> Option<u32> {
        let mut anchor = self.goal_node_idx?;

        // Greedy line-of-sight shortcutting while walking the parent chain from the goal
        // back to the start, so raw paths longer than MAX_WAYPOINTS are still shortcut
        // before any capacity rejection. `shortcut[..count]` runs from goal back to start.
        let mut shortcut = [[CuJointPosition::default(); N]; MAX_WAYPOINTS];
        let mut count = 0usize;
        shortcut[count] = self.nodes[anchor].q;
        count += 1;

        let mut steps = 0;
        loop {
            let parent = self.nodes[anchor].parent;
            if parent == u16::MAX {
                break; // `anchor` is the start node
            }
            steps += 1;
            if steps > self.node_count {
                return None; // defensive: parent chain never reached the root
            }
            // Farthest ancestor toward the start reachable from `anchor` in a straight line.
            let mut chosen = parent as usize;
            let mut curr = parent as usize;
            let mut hops = 0;
            while hops <= self.node_count {
                hops += 1;
                let up = self.nodes[curr].parent;
                if up == u16::MAX {
                    break;
                }
                if self
                    .validity
                    .is_segment_interior_free(&self.nodes[anchor].q, &self.nodes[up as usize].q)
                {
                    chosen = up as usize;
                }
                curr = up as usize;
            }
            if count >= MAX_WAYPOINTS {
                return None;
            }
            shortcut[count] = self.nodes[chosen].q;
            count += 1;
            anchor = chosen;
        }

        // Reverse goal->start into start->goal.
        let mut i = 0;
        while i < count {
            out_waypoints[i] = CuJointPositionsPayload {
                positions: shortcut[count - 1 - i],
            };
            i += 1;
        }
        Some(count as u32)
    }

    /// Returns `true` when `maybe_ancestor` lies on the parent chain of `node`.
    fn is_ancestor_of(&self, maybe_ancestor: usize, node: usize) -> bool {
        let mut curr = node;
        let mut guard = 0;
        while curr != u16::MAX as usize && guard <= self.node_count {
            if curr == maybe_ancestor {
                return true;
            }
            curr = self.nodes[curr].parent as usize;
            guard += 1;
        }
        false
    }

    pub(crate) fn nearest_node(&self, q_target: &[CuJointPosition; N]) -> usize {
        let mut best_idx = 0;
        let mut best_dist_sq = f64::INFINITY;
        let mut i = 0;
        while i < self.node_count {
            // Do not expand out of the goal node itself
            if Some(i) != self.goal_node_idx {
                let d_sq = joint_distance_sq(&self.nodes[i].q, q_target, self.params.metric);
                if d_sq < best_dist_sq {
                    best_dist_sq = d_sq;
                    best_idx = i;
                }
            }
            i += 1;
        }
        best_idx
    }
}
