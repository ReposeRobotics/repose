//! Unit tests for the joint-space RRT* planner.

use crate::CuJointRrtStar;
use crate::CuJointRrtStarParams;
use crate::CuJointRrtStarTask;
use crate::planner::joint_distance_sq;
use crate::tree::RrtNode;
use cu_rng::CuRng;
use cu_spatial_payloads::Transform3D;
use cu29::cutask_anytime::AnytimeStatus;
use cu29::cutask_anytime::CuAnytimeTask;
use cu29::prelude::*;
use cu29::units::si::angle::degree;
use cu29::units::si::angle::radian;
use cu29::units::si::f64::Angle as Angle64;
use cu29::units::si::f64::Length;
use cu29::units::si::length::meter;
use repose_collision::CuCollisionShape;
use repose_collision::CuPlanningScene;
use repose_collision::CuSceneExclusions;
use repose_collision::CuSphere;
use repose_collision::igus_rebel_collision_model;
use repose_kinematics::CuJointMetric;
use repose_kinematics::CuJointPosition;
use repose_kinematics::igus_rebel_chain;
use repose_motion_planning::CuJointPlanPath;
use repose_motion_planning::CuJointPlanRequest;
use repose_motion_planning::CuJointPlanner;
use repose_motion_planning::CuPlanStatus;
use repose_motion_planning::MAX_ATTACHED_SHAPES;
use repose_motion_planning::MAX_OBSTACLES;
use repose_motion_planning::joint_distance;
use repose_motion_planning::planner_resources;

#[test]
fn planner_initialization_requires_explicit_serial_models() {
    let resources = || planner_resources::Resources {
        rng: Owned(CuRng::from_seed(1)),
    };
    assert!(CuJointRrtStarTask::<1>::new(None, resources()).is_err());
    let cfg: ComponentConfig = ron::from_str(r#"#![enable(unwrap_newtypes)]
{"chain": {"joints": [{"joint_type": "revolute", "origin_translation": [0.0, 0.0, 0.0], "origin_rpy": [0.0, 0.0, 0.0], "axis": "pos_z", "limits": {"revolute": {"lower": -3.0, "upper": 3.0, "max_velocity": 1.0}}}]},"collision_model": {"shapes": [{"shape": {"sphere": {"center": [0.0, 0.0, 0.0], "radius": 0.1}}, "frame": 0}], "safety_margin": 0.01}}"#).unwrap();
    let mut task = CuJointRrtStarTask::<1>::new(Some(&cfg), resources()).unwrap();
    let (ctx, _) = CuContext::new_mock_clock();
    let request = CuMsg::new(Some(CuJointPlanRequest {
        scene: CuPlanningScene::new(),
        exclusions: CuSceneExclusions::new(),
        start: [Angle64::new::<radian>(0.0).into()],
        goal: [Angle64::new::<radian>(0.5).into()],
    }));
    let mut output = CuMsg::new(None);
    task.base(&ctx, &request, &mut output).unwrap();
    assert_eq!(output.payload().unwrap().len, 2);
}

fn test_task(seed: u64) -> CuJointRrtStarTask<6> {
    CuJointRrtStarTask::from_planner(
        CuJointRrtStar::new(
            igus_rebel_chain(),
            igus_rebel_collision_model(),
            CuJointRrtStarParams::default(),
        )
        .unwrap(),
        64,
        32,
        seed,
    )
    .unwrap()
}

#[test]
fn preset_models_and_nested_params_configure_the_task() {
    let resources = || planner_resources::Resources {
        rng: Owned(CuRng::from_seed(1)),
    };
    let cfg: ComponentConfig = ron::from_str(
        r#"#![enable(unwrap_newtypes)] {"chain": "igus_rebel", "collision_model": "igus_rebel",
            "params": {"step_size": 0.3, "goal_bias": 0.2}, "refine_budget": 8}"#,
    )
    .unwrap();
    let task = CuJointRrtStarTask::<6>::new(Some(&cfg), resources()).unwrap();
    assert_eq!(task.planner().params().step_size, 0.3);
    assert_eq!(task.planner().params().goal_bias, 0.2);
    // Invalid parameters fail at construction, not at the first job.
    for bad in [
        r#"{"chain": "igus_rebel", "collision_model": "igus_rebel", "params": {"goal_bias": 1.5}}"#,
        r#"{"chain": "igus_rebel", "collision_model": "igus_rebel", "params": {"step_size": 0.0}}"#,
        r#"{"chain": "igus_rebel", "collision_model": "igus_rebel", "params": {"stepsize": 0.3}}"#,
        r#"{"chain": "igus_rebel", "collision_model": "igus_rebel", "step_size": 0.3}"#,
        r#"{"chain": "igus_rebel", "collision_model": "igus_rebel", "base_budget": 0}"#,
        r#"{"chain": "igus_rebel"}"#,
    ] {
        let cfg: ComponentConfig =
            ron::from_str(&format!("#![enable(unwrap_newtypes)] {bad}")).unwrap();
        assert!(
            CuJointRrtStarTask::<6>::new(Some(&cfg), resources()).is_err(),
            "{bad}"
        );
    }
    let invalid = CuJointRrtStarParams {
        goal_bias: -0.1,
        ..Default::default()
    };
    assert!(invalid.validate().is_err());
    assert!(
        CuJointRrtStar::<6>::new(igus_rebel_chain(), igus_rebel_collision_model(), invalid)
            .is_err()
    );
}

#[test]
fn identical_seeds_reproduce_identical_paths() {
    let (ctx, _mock) = CuContext::new_mock_clock();
    let run = |seed| {
        let mut task = test_task(seed);
        let req = CuMsg::new(Some(obstructed_request()));
        let mut out = CuMsg::new(None);
        task.base(&ctx, &req, &mut out).unwrap();
        for _ in 0..4 {
            task.refine(&ctx, &mut out).unwrap();
        }
        out.payload().cloned()
    };
    assert_eq!(run(11), run(11));
}

#[test]
fn test_unobstructed_joint_plan_converges_in_base() {
    let (ctx, _mock) = CuContext::new_mock_clock();
    let mut task = test_task(42);

    let start = [Angle64::new::<radian>(0.0).into(); 6];
    let goal = [
        Angle64::new::<radian>(0.5).into(),
        Angle64::new::<radian>(0.3).into(),
        Angle64::new::<radian>(-0.3).into(),
        Angle64::new::<radian>(0.2).into(),
        Angle64::new::<radian>(-0.2).into(),
        Angle64::new::<radian>(0.4).into(),
    ];

    let req = CuMsg::new(Some(CuJointPlanRequest {
        scene: CuPlanningScene::new(),
        exclusions: CuSceneExclusions::new(),
        start,
        goal,
    }));
    let mut out = CuMsg::new(None);

    let status = task.base(&ctx, &req, &mut out).unwrap();
    assert!(matches!(status, AnytimeStatus::Converged(_)));
    let path = out.payload().unwrap();
    assert_eq!(path.len, 2);
    assert_eq!(path.waypoints[0].positions, start);
    assert_eq!(path.waypoints[1].positions, goal);
}

fn obstructed_request() -> CuJointPlanRequest<6> {
    let start = [
        Angle64::new::<radian>(-0.6).into(),
        Angle64::new::<radian>(0.7).into(),
        Angle64::new::<radian>(-0.2).into(),
        Angle64::new::<radian>(0.0).into(),
        Angle64::new::<radian>(0.0).into(),
        Angle64::new::<radian>(0.0).into(),
    ];
    let goal = [
        Angle64::new::<radian>(0.6).into(),
        Angle64::new::<radian>(0.7).into(),
        Angle64::new::<radian>(-0.2).into(),
        Angle64::new::<radian>(0.0).into(),
        Angle64::new::<radian>(0.0).into(),
        Angle64::new::<radian>(0.0).into(),
    ];

    // Midpoint q_mid = [0.0, 0.7, -0.2, 0, 0, 0]: compute its end-effector position and place
    // an obstacle sphere there so the straight-line joint path collides, forcing RRT* to route around!
    let q_mid = [
        Angle64::new::<radian>(0.0).into(),
        Angle64::new::<radian>(0.7).into(),
        Angle64::new::<radian>(-0.2).into(),
        Angle64::new::<radian>(0.0).into(),
        Angle64::new::<radian>(0.0).into(),
        Angle64::new::<radian>(0.0).into(),
    ];
    let mut mid_ee = Transform3D::<f64>::identity();
    igus_rebel_chain()
        .forward_kinematics(&q_mid, &mut mid_ee)
        .unwrap();
    let m = mid_ee.to_matrix();

    let mut scene = CuPlanningScene::<MAX_OBSTACLES, MAX_ATTACHED_SHAPES>::new();
    scene
        .add_obstacle(
            CuCollisionShape::Sphere(
                CuSphere::new(
                    [m[0][3], m[1][3], m[2][3]].map(Length::new::<meter>),
                    Length::new::<meter>(0.08),
                )
                .unwrap(),
            ),
            None,
        )
        .unwrap();

    CuJointPlanRequest {
        scene,
        exclusions: CuSceneExclusions::new(),
        start,
        goal,
    }
}

#[test]
fn test_obstructed_joint_plan_refines_around_obstacle() {
    let (ctx, _mock) = CuContext::new_mock_clock();
    let mut task = test_task(7);
    let req = CuMsg::new(Some(obstructed_request()));
    let mut out = CuMsg::new(None);

    let status = task.base(&ctx, &req, &mut out).unwrap();
    assert!(!matches!(status, AnytimeStatus::Aborted));

    let mut best_cost = f64::INFINITY;
    for _ in 0..8 {
        let st = task.refine(&ctx, &mut out).unwrap();
        assert!(!matches!(st, AnytimeStatus::Aborted));
        if let Some(p) = out.payload() {
            let c = p.cost;
            assert!(c <= best_cost + 1e-9);
            best_cost = c;
        }
    }

    let path = out
        .payload()
        .expect("RRT* should find a collision-free path around the obstacle");
    assert!(path.len >= 3);

    // Verify every segment of the published path is collision-free
    let model = igus_rebel_collision_model();
    let chain = igus_rebel_chain();
    let verify_env = req.payload().unwrap().scene.collision_env();
    for w in 0..(path.len as usize - 1) {
        assert!(
            model
                .is_segment_collision_free(
                    &chain,
                    &path.waypoints[w].positions,
                    &path.waypoints[w + 1].positions,
                    Angle64::new::<radian>(0.05),
                    &verify_env,
                )
                .unwrap()
        );
    }
}

const DETOUR_START: [f64; 6] = [-0.6, 0.7, -0.2, 0.0, 0.0, 0.0];
const DETOUR_GOAL: [f64; 6] = [0.6, 0.7, -0.2, 0.0, 0.0, 0.0];
const DETOUR_SEED: u64 = 7;

fn detour_rad(values: [f64; 6]) -> [CuJointPosition; 6] {
    values.map(|d| CuJointPosition::Revolute(Angle64::new::<radian>(d)))
}

fn detour_tool_pose(q: &[CuJointPosition; 6]) -> Transform3D<f64> {
    let mut tcp = Transform3D::<f64>::identity();
    igus_rebel_chain().forward_kinematics(q, &mut tcp).unwrap();
    tcp
}

/// Base-yaw move with a sphere on the straight-line tool path.
fn detour_request() -> CuJointPlanRequest<6> {
    let mut request = CuJointPlanRequest {
        start: detour_rad(DETOUR_START),
        goal: detour_rad(DETOUR_GOAL),
        ..Default::default()
    };
    let mid = detour_rad(core::array::from_fn(|j| {
        0.5 * (DETOUR_START[j] + DETOUR_GOAL[j])
    }));
    let tcp = detour_tool_pose(&mid);
    request
        .scene
        .add_obstacle(
            CuCollisionShape::Sphere(
                CuSphere::new(tcp.translation(), Length::new::<meter>(0.08)).unwrap(),
            ),
            None,
        )
        .unwrap();
    request
}

/// Tool Z within 18 degrees of the straight-line midpoint's tool Z.
/// Start and goal (16.1 degrees off) satisfy it; the unconstrained
/// detour around the sphere swings 20.2 degrees out.
fn upright_constraints() -> repose_motion_planning::CuPathConstraintSet {
    use repose_motion_planning::CuOrientationConstraint;
    use repose_motion_planning::CuPathConstraint;
    use repose_motion_planning::CuPathConstraintSet;
    use repose_motion_planning::CuToolAxis;
    let mid = detour_rad(core::array::from_fn(|j| {
        0.5 * (DETOUR_START[j] + DETOUR_GOAL[j])
    }));
    let rotation = detour_tool_pose(&mid).rotation();
    let mut set = CuPathConstraintSet::new();
    set.push(CuPathConstraint::Orientation(
        CuOrientationConstraint::new(
            CuToolAxis::Z,
            [rotation[0][2], rotation[1][2], rotation[2][2]],
            Angle64::new::<degree>(18.0),
        )
        .unwrap(),
    ))
    .unwrap();
    set
}

/// Box around the straight-line tool path. Start and goal are inside;
/// the unconstrained detour swings out in x and z.
fn region_constraints() -> repose_motion_planning::CuPathConstraintSet {
    use repose_motion_planning::CuPathConstraint;
    use repose_motion_planning::CuPathConstraintSet;
    use repose_motion_planning::CuPositionRegionConstraint;
    let mut set = CuPathConstraintSet::new();
    set.push(CuPathConstraint::PositionRegion(
        CuPositionRegionConstraint::new(
            [0.2, -0.25, 0.7].map(Length::new::<meter>),
            [0.4, 0.25, 0.8].map(Length::new::<meter>),
        )
        .unwrap(),
    ))
    .unwrap();
    set
}

fn drive(
    planner: &mut CuJointRrtStar<6>,
    request: &CuJointPlanRequest<6>,
    seed: u64,
) -> (CuPlanStatus, CuJointPlanPath<6>) {
    let mut status = planner.begin(request, seed).unwrap();
    let mut steps = 0;
    while !status.is_final() && steps < 200 {
        status = planner.step(64).unwrap();
        steps += 1;
    }
    let mut path = CuJointPlanPath::<6>::default();
    planner.write_best(&mut path);
    (status, path)
}

/// Checks every path segment at eight times the planner's sampling density.
fn dense_violation(
    path: &CuJointPlanPath<6>,
    set: &repose_motion_planning::CuPathConstraintSet,
) -> (bool, usize, usize) {
    use repose_kinematics::CuJointResolution;
    let metric = CuJointResolution::default().metric();
    let mut bad = 0usize;
    let mut total = 0usize;
    for window in path.waypoints().windows(2) {
        let (a, b) = (window[0].positions, window[1].positions);
        let mut max_delta = 0.0_f64;
        for j in 0..6 {
            max_delta = max_delta.max(libm::fabs(
                metric.normalized(b[j]) - metric.normalized(a[j]),
            ));
        }
        let steps = (libm::ceil(max_delta) as usize).max(1) * 8;
        for s in 0..=steps {
            let q: [CuJointPosition; 6] =
                core::array::from_fn(|j| a[j].interpolate(b[j], s as f64 / steps as f64).unwrap());
            total += 1;
            if !set.is_satisfied_by_pose(&detour_tool_pose(&q)) {
                bad += 1;
            }
        }
    }
    (bad > 0, bad, total)
}

#[test]
fn test_orientation_rrt_star_stays_in_cone() {
    let chain = igus_rebel_chain();
    let model = igus_rebel_collision_model();
    let request = detour_request();
    let set = upright_constraints();
    let mut unconstrained =
        CuJointRrtStar::new(chain, model, CuJointRrtStarParams::default()).unwrap();
    let (status, path) = drive(&mut unconstrained, &request, DETOUR_SEED);
    assert!(status.has_path(), "unconstrained status: {status:?}");
    let (violated, bad, total) = dense_violation(&path, &set);
    assert!(
        violated,
        "unconstrained path stays in the cone ({bad}/{total}): the test proves nothing"
    );
    let mut constrained =
        CuJointRrtStar::new(chain, model, CuJointRrtStarParams::default()).unwrap();
    constrained.set_path_constraints(&set).unwrap();
    let (status, path) = drive(&mut constrained, &request, DETOUR_SEED);
    assert!(status.has_path(), "constrained status: {status:?}");
    let (violated, bad, total) = dense_violation(&path, &set);
    assert!(
        !violated,
        "constrained path leaves the cone ({bad}/{total})"
    );
}

#[test]
fn test_region_rrt_star_stays_in_box() {
    let chain = igus_rebel_chain();
    let model = igus_rebel_collision_model();
    let request = detour_request();
    let set = region_constraints();
    let mut unconstrained =
        CuJointRrtStar::new(chain, model, CuJointRrtStarParams::default()).unwrap();
    let (status, path) = drive(&mut unconstrained, &request, DETOUR_SEED);
    assert!(status.has_path(), "unconstrained status: {status:?}");
    let (violated, bad, total) = dense_violation(&path, &set);
    assert!(
        violated,
        "unconstrained path stays in the box ({bad}/{total}): the test proves nothing"
    );
    let mut constrained =
        CuJointRrtStar::new(chain, model, CuJointRrtStarParams::default()).unwrap();
    constrained.set_path_constraints(&set).unwrap();
    let (status, path) = drive(&mut constrained, &request, DETOUR_SEED);
    assert!(status.has_path(), "constrained status: {status:?}");
    let (violated, bad, total) = dense_violation(&path, &set);
    assert!(!violated, "constrained path leaves the box ({bad}/{total})");
}

#[test]
fn test_rrt_star_violating_endpoints_fail_with_invalid_start_or_goal() {
    use repose_motion_planning::CuOrientationConstraint;
    use repose_motion_planning::CuPathConstraint;
    use repose_motion_planning::CuPathConstraintSet;
    use repose_motion_planning::CuToolAxis;
    let chain = igus_rebel_chain();
    let model = igus_rebel_collision_model();
    let request = CuJointPlanRequest {
        start: detour_rad(DETOUR_START),
        goal: detour_rad(DETOUR_GOAL),
        ..Default::default()
    };
    // 10-degree cone around world up: the start (28.6 degrees) is out.
    let mut tight = CuPathConstraintSet::new();
    tight
        .push(CuPathConstraint::Orientation(
            CuOrientationConstraint::new(
                CuToolAxis::Z,
                [0.0, 0.0, 1.0],
                Angle64::new::<degree>(10.0),
            )
            .unwrap(),
        ))
        .unwrap();
    let mut planner = CuJointRrtStar::new(chain, model, CuJointRrtStarParams::default()).unwrap();
    planner.set_path_constraints(&tight).unwrap();
    assert_eq!(
        planner.begin(&request, DETOUR_SEED).unwrap(),
        CuPlanStatus::InvalidStart
    );
    // 10-degree cone around the start tool Z: the goal (31.3 degrees off) is out.
    let rotation = detour_tool_pose(&detour_rad(DETOUR_START)).rotation();
    let mut goal_out = CuPathConstraintSet::new();
    goal_out
        .push(CuPathConstraint::Orientation(
            CuOrientationConstraint::new(
                CuToolAxis::Z,
                [rotation[0][2], rotation[1][2], rotation[2][2]],
                Angle64::new::<degree>(10.0),
            )
            .unwrap(),
        ))
        .unwrap();
    let mut planner = CuJointRrtStar::new(chain, model, CuJointRrtStarParams::default()).unwrap();
    planner.set_path_constraints(&goal_out).unwrap();
    assert_eq!(
        planner.begin(&request, DETOUR_SEED).unwrap(),
        CuPlanStatus::InvalidGoal
    );
    // Clearing restores the unconstrained plan bit-identically.
    let mut planner = CuJointRrtStar::new(chain, model, CuJointRrtStarParams::default()).unwrap();
    let (before, path_before) = drive(&mut planner, &detour_request(), DETOUR_SEED);
    assert!(before.has_path());
    planner
        .set_path_constraints(&upright_constraints())
        .unwrap();
    let (status, path) = drive(&mut planner, &detour_request(), DETOUR_SEED);
    assert!(status.has_path());
    assert!(!dense_violation(&path, &upright_constraints()).0);
    planner.clear_path_constraints();
    let (after, path_after) = drive(&mut planner, &detour_request(), DETOUR_SEED);
    assert_eq!(after, before);
    assert_eq!(path_after.waypoints, path_before.waypoints);
    assert_eq!(path_after.len, path_before.len);
    assert_eq!(path_after.cost, path_before.cost);
}

#[test]
fn test_joint_distance_sq_matches_joint_distance_with_metric_and_fixed() {
    let a = [
        CuJointPosition::Revolute(Angle64::new::<radian>(0.4)),
        CuJointPosition::Prismatic(Length::new::<meter>(0.15)),
        CuJointPosition::Fixed,
        CuJointPosition::Revolute(Angle64::new::<radian>(-0.3)),
    ];
    let b = [
        CuJointPosition::Revolute(Angle64::new::<radian>(-0.8)),
        CuJointPosition::Prismatic(Length::new::<meter>(0.65)),
        CuJointPosition::Fixed,
        CuJointPosition::Revolute(Angle64::new::<radian>(0.9)),
    ];

    for metric in [
        CuJointMetric::default(),
        CuJointMetric {
            angular_scale: Angle64::new::<radian>(2.5),
            linear_scale: Length::new::<meter>(0.25),
        },
    ] {
        let d_sq = joint_distance_sq(&a, &b, metric);
        let d = joint_distance(&a, &b, metric);
        assert_eq!(libm::sqrt(d_sq).to_bits(), d.to_bits());
        assert!((d_sq - d * d).abs() < 1e-12);
        assert_eq!(d_sq, joint_distance_sq(&b, &a, metric));
        assert_eq!(joint_distance_sq(&a, &a, metric), 0.0);

        // Fixed joint contributes zero regardless of metric scaling.
        let a_3 = [a[0], a[1], a[3]];
        let b_3 = [b[0], b[1], b[3]];
        assert_eq!(d_sq, joint_distance_sq(&a_3, &b_3, metric));
    }
}

#[test]
fn test_nearest_node_uses_squared_distance_and_skips_goal() {
    let mut planner = CuJointRrtStar::new(
        igus_rebel_chain(),
        igus_rebel_collision_model(),
        CuJointRrtStarParams {
            metric: CuJointMetric {
                angular_scale: Angle64::new::<radian>(0.5),
                linear_scale: Length::new::<meter>(1.0),
            },
            ..Default::default()
        },
    )
    .unwrap();
    planner.nodes[0].q = detour_rad([0.0, 0.7, -0.2, 0.0, 0.0, 0.0]);
    planner.nodes[1].q = detour_rad([0.3, 0.7, -0.2, 0.0, 0.0, 0.0]);
    planner.nodes[2].q = detour_rad([0.31, 0.7, -0.2, 0.0, 0.0, 0.0]);
    planner.nodes[3].q = detour_rad([-0.5, 0.7, -0.2, 0.0, 0.0, 0.0]);
    planner.node_count = 4;
    planner.goal_node_idx = Some(1);

    let target = detour_rad([0.3, 0.7, -0.2, 0.0, 0.0, 0.0]);
    // Node 1 is exact match but marked as goal_node_idx, so node 2 must win.
    assert_eq!(planner.nearest_node(&target), 2);
}

#[test]
fn test_single_pass_neighborhood_parent_selection_and_rewire_propagation() {
    let metric = CuJointMetric::default();
    let params = CuJointRrtStarParams {
        step_size: 0.5,
        goal_bias: 1.0,
        goal_threshold: 0.05,
        rewire_radius: 0.7,
        max_nodes: 32,
        metric,
        ..Default::default()
    };
    let mut planner =
        CuJointRrtStar::new(igus_rebel_chain(), igus_rebel_collision_model(), params).unwrap();

    let pose = |j0: f64, j5: f64| detour_rad([j0, 0.7, -0.2, 0.0, 0.0, j5]);
    let req = CuJointPlanRequest {
        start: pose(0.0, 0.0),
        goal: pose(0.0, 0.9),
        ..Default::default()
    };
    planner.begin(&req, 1).unwrap();
    // Reset direct-line connection so we can inspect a single RRT* grow(1) step.
    planner.goal_node_idx = None;
    planner.best_cost = f64::INFINITY;
    planner.status = CuPlanStatus::Searching;

    let d25 = joint_distance(&pose(0.2, 0.7), &pose(0.0, 1.4), metric);
    let cost5 = 2.0 + d25;
    let cost4 = cost5 + 0.4;
    let cost3 = cost4 + 0.4;

    // Place child indices (3, 4) before their parent (5) so cost propagation
    // must execute multiple passes using cached `parent_dist`.
    planner.nodes[0] = RrtNode {
        q: pose(0.0, 0.0),
        parent: u16::MAX,
        parent_dist: 0.0,
        cost: 0.0,
    };
    planner.nodes[1] = RrtNode {
        q: pose(0.0, 0.4),
        parent: 0,
        parent_dist: 0.4,
        cost: 0.4,
    };
    planner.nodes[2] = RrtNode {
        q: pose(0.2, 0.7),
        parent: 0,
        parent_dist: 2.0,
        cost: 2.0,
    };
    planner.nodes[3] = RrtNode {
        q: pose(0.0, 2.2),
        parent: 4,
        parent_dist: 0.4,
        cost: cost3,
    };
    planner.nodes[4] = RrtNode {
        q: pose(0.0, 1.8),
        parent: 5,
        parent_dist: 0.4,
        cost: cost4,
    };
    planner.nodes[5] = RrtNode {
        q: pose(0.0, 1.4),
        parent: 2,
        parent_dist: d25,
        cost: cost5,
    };
    planner.node_count = 6;

    planner.grow(1);

    // Node 2 was nearest to goal (0.0, 0.9), but node 1 (dist 0.5 <= rewire_radius 0.7)
    // has lower cost (0.9 vs ~2.283) and must be selected as best_parent.
    // Because `q_new` reached `goal`, node 7 is also attached as `goal_node_idx`.
    assert_eq!(planner.node_count, 8);
    let new_idx = 6;
    assert_eq!(planner.nodes[new_idx].parent, 1);
    assert!((planner.nodes[new_idx].parent_dist - 0.5).abs() < 1e-12);
    assert!((planner.nodes[new_idx].cost - 0.9).abs() < 1e-12);
    assert_eq!(planner.goal_node_idx, Some(7));
    assert_eq!(planner.nodes[7].parent, new_idx as u16);
    assert_eq!(planner.nodes[7].parent_dist, 0.0);
    assert!((planner.nodes[7].cost - 0.9).abs() < 1e-12);

    // Node 5 (within rewire_radius 0.7) is rewired through node 6, updating parent_dist.
    assert_eq!(planner.nodes[5].parent, new_idx as u16);
    assert!((planner.nodes[5].parent_dist - 0.5).abs() < 1e-12);
    assert!((planner.nodes[5].cost - 1.4).abs() < 1e-12);

    // Multi-level descendants outside rewire_radius propagate costs via cached parent_dist.
    assert_eq!(planner.nodes[4].parent, 5);
    assert!((planner.nodes[4].cost - 1.8).abs() < 1e-12);
    assert_eq!(planner.nodes[3].parent, 4);
    assert!((planner.nodes[3].cost - 2.2).abs() < 1e-12);
}

#[test]
fn test_tree_parent_dist_and_cost_invariants_after_obstructed_planning() {
    let mut planner = CuJointRrtStar::new(
        igus_rebel_chain(),
        igus_rebel_collision_model(),
        CuJointRrtStarParams::default(),
    )
    .unwrap();
    let (status, _) = drive(&mut planner, &obstructed_request(), 7);
    assert!(status.has_path());
    let metric = planner.params().metric;

    for i in 0..planner.node_count {
        let node = planner.nodes[i];
        if node.parent == u16::MAX {
            assert_eq!(node.parent_dist, 0.0);
            assert_eq!(node.cost, 0.0);
        } else {
            let p = node.parent as usize;
            let expected_dist = joint_distance(&planner.nodes[p].q, &node.q, metric);
            assert!(
                (node.parent_dist - expected_dist).abs() < 1e-12,
                "node {i}: parent_dist={} expected={expected_dist}",
                node.parent_dist
            );
            let expected_cost = planner.nodes[p].cost + node.parent_dist;
            assert!(
                (node.cost - expected_cost).abs() < 1e-10,
                "node {i}: cost={} expected={expected_cost}",
                node.cost
            );
        }
    }
}
