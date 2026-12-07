//! Cross-checks of the mass matrix, Coriolis terms, forward dynamics, and
//! inertial regressor against recursive Newton-Euler inverse dynamics.

use super::CuChainInertia;
use super::CuForwardDynamicsInput;
use super::CuInverseDynamicsInput;
use super::CuLinkInertia;
use super::standard_gravity;
use crate::CuJointAcceleration;
use crate::CuJointAxis;
use crate::CuJointEffort;
use crate::CuJointLimits;
use crate::CuJointPosition;
use crate::CuJointSpec;
use crate::CuJointType;
use crate::CuJointVelocity;
use crate::CuKinematicChain;
use crate::igus_rebel_chain;
use core::f64::consts::FRAC_PI_2;
use cu29::units::si::acceleration::meter_per_second_squared;
use cu29::units::si::angle::radian;
use cu29::units::si::angular_velocity::radian_per_second;
use cu29::units::si::f64::Acceleration;
use cu29::units::si::f64::Angle;
use cu29::units::si::f64::AngularVelocity;
use cu29::units::si::f64::Length;
use cu29::units::si::f64::Mass;
use cu29::units::si::f64::MomentOfInertia;
use cu29::units::si::f64::Velocity;
use cu29::units::si::length::meter;
use cu29::units::si::mass::kilogram;
use cu29::units::si::moment_of_inertia::kilogram_square_meter;
use cu29::units::si::velocity::meter_per_second;

/// Cross-check tolerance demanded of the exact algorithms (relative to the
/// magnitude of the compared quantity when it exceeds one).
const TOL: f64 = 1e-11;

/// Deterministic xorshift generator for reproducible random states.
struct Rng(u64);

impl Rng {
    fn uniform(&mut self, lo: f64, hi: f64) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        lo + (hi - lo) * ((self.0 >> 11) as f64 / (1u64 << 53) as f64)
    }
}

fn m3(v: [f64; 3]) -> [Length; 3] {
    v.map(Length::new::<meter>)
}

fn rpy(v: [f64; 3]) -> [Angle; 3] {
    v.map(Angle::new::<radian>)
}

fn link(mass: f64, com: [f64; 3], tensor: [f64; 6]) -> CuLinkInertia {
    CuLinkInertia::new(
        Mass::new::<kilogram>(mass),
        m3(com),
        tensor.map(MomentOfInertia::new::<kilogram_square_meter>),
    )
    .unwrap()
}

fn rev_limits() -> CuJointLimits {
    CuJointLimits::revolute(
        Angle::new::<radian>(-core::f64::consts::PI),
        Angle::new::<radian>(core::f64::consts::PI),
        AngularVelocity::new::<radian_per_second>(10.0),
    )
}

fn zero_gravity() -> [Acceleration; 3] {
    [0.0; 3].map(Acceleration::new::<meter_per_second_squared>)
}

fn tilted_gravity() -> [Acceleration; 3] {
    [1.3, -2.1, -9.4].map(Acceleration::new::<meter_per_second_squared>)
}

/// Same inertias as the RNEA tests: plausible made-up values for the ReBeL.
fn rebel_inertia() -> CuChainInertia<6> {
    CuChainInertia::new([
        link(
            2.2,
            [0.0, 0.01, 0.05],
            [0.02, 0.022, 0.012, 1e-4, -2e-4, 1e-4],
        ),
        link(
            1.6,
            [0.0, -0.02, 0.04],
            [0.015, 0.012, 0.018, 2e-4, 1e-4, -1e-4],
        ),
        link(
            1.1,
            [0.0, 0.015, -0.03],
            [0.008, 0.009, 0.006, -1e-4, 1e-4, 2e-4],
        ),
        link(
            0.7,
            [0.01, 0.0, 0.02],
            [0.004, 0.0045, 0.003, 5e-5, -5e-5, 5e-5],
        ),
        link(
            0.4,
            [0.0, 0.005, 0.01],
            [0.0015, 0.0012, 0.0018, 2e-5, 1e-5, -2e-5],
        ),
        link(
            0.25,
            [0.0, 0.0, 0.03],
            [8e-4, 7e-4, 9e-4, 1e-5, -1e-5, 1e-5],
        ),
    ])
    .unwrap()
}

/// A 7-DOF arm with tilted joint origins and mixed and arbitrary axes.
fn arm7() -> (CuKinematicChain<7>, CuChainInertia<7>) {
    let joint = |xyz: [f64; 3], r: [f64; 3], axis| {
        CuJointSpec::revolute(m3(xyz), rpy(r), axis, rev_limits())
    };
    let chain = CuKinematicChain::new([
        joint([0.0, 0.0, 0.333], [0.0, 0.0, 0.0], CuJointAxis::PosZ),
        joint([0.0, 0.0, 0.0], [-FRAC_PI_2, 0.0, 0.0], CuJointAxis::PosZ),
        joint([0.0, -0.316, 0.0], [FRAC_PI_2, 0.0, 0.0], CuJointAxis::PosZ),
        joint([0.0825, 0.0, 0.0], [FRAC_PI_2, 0.1, 0.0], CuJointAxis::NegY),
        joint(
            [-0.0825, 0.384, 0.0],
            [-FRAC_PI_2, 0.0, 0.2],
            CuJointAxis::PosX,
        ),
        joint(
            [0.0, 0.0, 0.0],
            [FRAC_PI_2, 0.0, 0.0],
            CuJointAxis::Arbitrary([0.2, -0.3, 0.9]),
        ),
        joint([0.088, 0.0, 0.05], [0.3, -0.2, 0.1], CuJointAxis::PosZ),
    ]);
    let inertia = CuChainInertia::new([
        link(
            3.1,
            [0.003, -0.03, -0.07],
            [0.7, 0.7, 0.009, -1e-4, 6e-3, 1e-3],
        ),
        link(
            3.0,
            [-0.003, -0.03, 0.03],
            [0.008, 0.03, 0.03, -4e-3, 2e-3, -2e-3],
        ),
        link(
            2.6,
            [0.03, 0.04, -0.07],
            [0.04, 0.03, 0.02, -5e-3, -4e-3, -4e-3],
        ),
        link(
            2.4,
            [-0.05, 0.1, 0.03],
            [0.03, 0.03, 0.04, 7e-3, -2e-3, 1e-3],
        ),
        link(
            1.2,
            [-0.01, 0.04, -0.1],
            [0.03, 0.03, 0.005, -1e-3, -3e-3, 4e-4],
        ),
        link(
            1.7,
            [0.06, -0.01, 0.01],
            [0.002, 0.004, 0.005, 1e-4, -1e-3, -1e-4],
        ),
        link(
            0.7,
            [0.01, 0.005, 0.07],
            [0.01, 0.01, 0.005, -4e-4, -1e-3, -7e-4],
        ),
    ])
    .unwrap();
    (chain, inertia)
}

/// Revolute, prismatic, fixed, revolute: exercises every joint kind.
fn mixed4() -> (CuKinematicChain<4>, CuChainInertia<4>) {
    let chain = CuKinematicChain::new([
        CuJointSpec::revolute(
            m3([0.0, 0.0, 0.2]),
            rpy([0.0; 3]),
            CuJointAxis::PosZ,
            rev_limits(),
        ),
        CuJointSpec::prismatic(
            m3([0.1, 0.0, 0.0]),
            rpy([0.2, 0.0, -0.3]),
            CuJointAxis::Arbitrary([1.0, 0.2, -0.1]),
            CuJointLimits::prismatic(
                Length::new::<meter>(-0.5),
                Length::new::<meter>(0.5),
                Velocity::new::<meter_per_second>(1.0),
            ),
        ),
        CuJointSpec {
            joint_type: CuJointType::Fixed,
            origin_translation: m3([0.0, 0.05, 0.1]),
            origin_rpy: rpy([0.0, 0.4, 0.0]),
            ..Default::default()
        },
        CuJointSpec::revolute(
            m3([0.0, 0.0, 0.15]),
            rpy([0.1, 0.0, 0.0]),
            CuJointAxis::PosY,
            rev_limits(),
        ),
    ]);
    let inertia = CuChainInertia::new([
        link(
            1.5,
            [0.02, 0.0, 0.05],
            [0.01, 0.012, 0.008, 1e-4, 0.0, 2e-4],
        ),
        link(0.9, [0.0, 0.03, 0.0], [0.004, 0.003, 0.005, 0.0, 1e-4, 0.0]),
        link(0.3, [0.01, 0.0, 0.02], [5e-4, 6e-4, 4e-4, 0.0, 0.0, 1e-5]),
        link(0.5, [0.0, 0.0, 0.08], [0.002, 0.002, 6e-4, 0.0, 0.0, 0.0]),
    ])
    .unwrap();
    (chain, inertia)
}

/// A random state within limits: positions, velocities, and accelerations.
fn random_state<const N: usize>(
    chain: &CuKinematicChain<N>,
    rng: &mut Rng,
) -> (
    [CuJointPosition; N],
    [CuJointVelocity; N],
    [CuJointAcceleration; N],
) {
    let mut q = [CuJointPosition::Fixed; N];
    let mut qd = [CuJointVelocity::Fixed; N];
    let mut qdd = [CuJointAcceleration::Fixed; N];
    for (i, spec) in chain.joints().iter().enumerate() {
        q[i] = match spec.joint_type {
            CuJointType::Revolute => rev(rng.uniform(-3.0, 3.0)),
            CuJointType::Prismatic => {
                CuJointPosition::Prismatic(Length::new::<meter>(rng.uniform(-0.4, 0.4)))
            }
            CuJointType::Fixed => CuJointPosition::Fixed,
        };
        qd[i] = CuJointVelocity::from_coordinate(q[i], rng.uniform(-2.0, 2.0));
        qdd[i] = CuJointAcceleration::from_coordinate(q[i], rng.uniform(-5.0, 5.0));
    }
    (q, qd, qdd)
}

fn rev(q: f64) -> CuJointPosition {
    Angle::new::<radian>(q).into()
}

fn rnea<const N: usize>(
    chain: &CuKinematicChain<N>,
    inertia: &CuChainInertia<N>,
    q: &[CuJointPosition; N],
    qd: &[CuJointVelocity; N],
    qdd: &[CuJointAcceleration; N],
    gravity: [Acceleration; 3],
) -> [f64; N] {
    let mut efforts = [CuJointEffort::Fixed; N];
    chain
        .inverse_dynamics(
            inertia,
            &CuInverseDynamicsInput::new(q, qd, qdd, gravity),
            &mut efforts,
        )
        .unwrap();
    efforts.map(CuJointEffort::si_value)
}

fn zero_acc<const N: usize>(q: &[CuJointPosition; N]) -> [CuJointAcceleration; N] {
    q.map(|p| CuJointAcceleration::from_coordinate(p, 0.0))
}

fn zero_vel<const N: usize>(q: &[CuJointPosition; N]) -> [CuJointVelocity; N] {
    q.map(|p| CuJointVelocity::from_coordinate(p, 0.0))
}

fn assert_close(actual: f64, expected: f64, what: &str) {
    let scale = expected.abs().max(1.0);
    assert!(
        (actual - expected).abs() <= TOL * scale,
        "{what}: {actual} vs {expected} (diff {:e})",
        (actual - expected).abs()
    );
}

/// Solves `M x = b` for symmetric positive definite `M` by Cholesky,
/// skipping the zero rows and columns of fixed joints.
fn spd_solve<const N: usize>(m: &[[f64; N]; N], b: &[f64; N]) -> [f64; N] {
    let active: [bool; N] = core::array::from_fn(|i| m[i][i] != 0.0);
    let mut l = [[0.0; N]; N];
    for i in (0..N).filter(|&i| active[i]) {
        for j in (0..=i).filter(|&j| active[j]) {
            let mut sum = m[i][j];
            for k in (0..j).filter(|&k| active[k]) {
                sum -= l[i][k] * l[j][k];
            }
            l[i][j] = if i == j {
                libm::sqrt(sum)
            } else {
                sum / l[j][j]
            };
        }
    }
    let mut y = [0.0; N];
    for i in (0..N).filter(|&i| active[i]) {
        let mut sum = b[i];
        for k in (0..i).filter(|&k| active[k]) {
            sum -= l[i][k] * y[k];
        }
        y[i] = sum / l[i][i];
    }
    let mut x = [0.0; N];
    for i in (0..N).rev().filter(|&i| active[i]) {
        let mut sum = y[i];
        for k in (i + 1..N).filter(|&k| active[k]) {
            sum -= l[k][i] * x[k];
        }
        x[i] = sum / l[i][i];
    }
    x
}

/// Runs every cross-check on `samples` random states of one chain.
#[allow(clippy::needless_range_loop)]
fn cross_check<const N: usize>(
    chain: &CuKinematicChain<N>,
    inertia: &CuChainInertia<N>,
    seed: u64,
    samples: usize,
) {
    let mut rng = Rng(seed);
    let mut theta = [[0.0; 10]; N];
    inertia.write_parameters(&mut theta);
    for sample in 0..samples {
        let (q, qd, qdd) = random_state(chain, &mut rng);
        let gravity = if sample % 2 == 0 {
            standard_gravity()
        } else {
            tilted_gravity()
        };

        // M(q) against RNEA columns: unit acceleration, no velocity, no gravity.
        let mut mass = [[f64::NAN; N]; N];
        chain.mass_matrix(inertia, &q, &mut mass).unwrap();
        for j in 0..N {
            let unit: [CuJointAcceleration; N] = core::array::from_fn(|k| {
                CuJointAcceleration::from_coordinate(q[k], if k == j { 1.0 } else { 0.0 })
            });
            let column = rnea(chain, inertia, &q, &zero_vel(&q), &unit, zero_gravity());
            for i in 0..N {
                assert_close(mass[i][j], column[i], &alloc::format!("M[{i}][{j}]"));
                assert_eq!(mass[i][j], mass[j][i], "M must be exactly symmetric");
            }
        }

        // C(q, q̇)·q̇ against RNEA with no acceleration and no gravity.
        let coriolis_rnea = rnea(chain, inertia, &q, &qd, &zero_acc(&q), zero_gravity());
        let mut coriolis = [CuJointEffort::default(); N];
        chain
            .coriolis_vector(inertia, &q, &qd, &mut coriolis)
            .unwrap();
        let mut c_matrix = [[f64::NAN; N]; N];
        chain
            .coriolis_matrix(inertia, &q, &qd, &mut c_matrix)
            .unwrap();
        for i in 0..N {
            assert_close(coriolis[i].si_value(), coriolis_rnea[i], "C·q̇ vector");
            let product: f64 = (0..N).map(|j| c_matrix[i][j] * qd[j].si_value()).sum();
            assert_close(product, coriolis_rnea[i], "C matrix · q̇");
        }

        // Regressor: Y(q, q̇, q̈)·θ against RNEA with gravity.
        let tau = rnea(chain, inertia, &q, &qd, &qdd, gravity);
        let mut y = [[[f64::NAN; 10]; N]; N];
        chain
            .inertial_regressor(&CuInverseDynamicsInput::new(&q, &qd, &qdd, gravity), &mut y)
            .unwrap();
        for j in 0..N {
            let mut sum = 0.0;
            for i in 0..N {
                for k in 0..10 {
                    sum += y[j][i][k] * theta[i][k];
                }
                if i < j {
                    assert!(y[j][i].iter().all(|v| *v == 0.0), "Y[{j}][{i}] proximal");
                }
            }
            assert_close(sum, tau[j], &alloc::format!("Y·θ joint {j}"));
        }

        // ABA against M⁻¹(τ − RNEA(q, q̇, 0)) and against RNEA itself.
        let efforts: [CuJointEffort; N] =
            core::array::from_fn(|i| CuJointEffort::from_position(q[i], rng.uniform(-8.0, 8.0)));
        let mut qdd_aba = [CuJointAcceleration::default(); N];
        chain
            .forward_dynamics(
                inertia,
                &CuForwardDynamicsInput::new(&q, &qd, &efforts, gravity),
                &mut qdd_aba,
            )
            .unwrap();
        let bias = rnea(chain, inertia, &q, &qd, &zero_acc(&q), gravity);
        let rhs: [f64; N] = core::array::from_fn(|i| efforts[i].si_value() - bias[i]);
        let expected = spd_solve(&mass, &rhs);
        for i in 0..N {
            assert_eq!(
                core::mem::discriminant(&qdd_aba[i]),
                core::mem::discriminant(&CuJointAcceleration::from_coordinate(q[i], 0.0)),
                "acceleration kind of joint {i}"
            );
            assert_close(
                qdd_aba[i].si_value(),
                expected[i],
                &alloc::format!("ABA q̈[{i}]"),
            );
        }
        let roundtrip = rnea(chain, inertia, &q, &qd, &qdd_aba, gravity);
        for i in 0..N {
            assert_close(roundtrip[i], efforts[i].si_value(), "RNEA(ABA(τ))");
        }
    }
}

#[test]
fn rebel_dynamics_cross_check() {
    cross_check(&igus_rebel_chain(), &rebel_inertia(), 0x5eed_0006, 64);
}

#[test]
fn seven_dof_dynamics_cross_check() {
    let (chain, inertia) = arm7();
    cross_check(&chain, &inertia, 0x5eed_0007, 64);
}

#[test]
fn mixed_joint_dynamics_cross_check() {
    let (chain, inertia) = mixed4();
    cross_check(&chain, &inertia, 0x5eed_0004, 64);
}

#[test]
fn fixed_joint_rows_are_zero() {
    let (chain, inertia) = mixed4();
    let (q, qd, _) = random_state(&chain, &mut Rng(42));
    let mut mass = [[f64::NAN; 4]; 4];
    chain.mass_matrix(&inertia, &q, &mut mass).unwrap();
    let mut c = [[f64::NAN; 4]; 4];
    chain.coriolis_matrix(&inertia, &q, &qd, &mut c).unwrap();
    for k in 0..4 {
        assert_eq!(mass[2][k], 0.0);
        assert_eq!(mass[k][2], 0.0);
        assert_eq!(c[2][k], 0.0);
        assert_eq!(c[k][2], 0.0);
    }
    let mut coriolis = [CuJointEffort::default(); 4];
    chain
        .coriolis_vector(&inertia, &q, &qd, &mut coriolis)
        .unwrap();
    assert!(matches!(coriolis[1], CuJointEffort::Prismatic(_)));
    assert!(matches!(coriolis[2], CuJointEffort::Fixed));
}

/// Passivity: `Ṁ − 2C` is skew-symmetric, with `Ṁ` from central differences
/// of the mass matrix along the velocity.
#[test]
fn coriolis_matrix_makes_mass_rate_skew() {
    fn check<const N: usize>(chain: &CuKinematicChain<N>, inertia: &CuChainInertia<N>, seed: u64) {
        let mut rng = Rng(seed);
        for _ in 0..8 {
            let (q, qd, _) = random_state(chain, &mut rng);
            let h = 1e-6;
            let shift = |s: f64| -> [CuJointPosition; N] {
                core::array::from_fn(|i| q[i].with_si_value(q[i].si_value() + s * qd[i].si_value()))
            };
            let mut ahead = [[0.0; N]; N];
            let mut behind = [[0.0; N]; N];
            chain.mass_matrix(inertia, &shift(h), &mut ahead).unwrap();
            chain.mass_matrix(inertia, &shift(-h), &mut behind).unwrap();
            let mut c = [[0.0; N]; N];
            chain.coriolis_matrix(inertia, &q, &qd, &mut c).unwrap();
            for i in 0..N {
                for j in 0..N {
                    let n_ij = (ahead[i][j] - behind[i][j]) / (2.0 * h) - 2.0 * c[i][j];
                    let n_ji = (ahead[j][i] - behind[j][i]) / (2.0 * h) - 2.0 * c[j][i];
                    assert!(
                        (n_ij + n_ji).abs() < 1e-7,
                        "(Ṁ − 2C) not skew at [{i}][{j}]: {n_ij} vs {n_ji}"
                    );
                }
            }
        }
    }
    check(&igus_rebel_chain(), &rebel_inertia(), 11);
    let (chain, inertia) = arm7();
    check(&chain, &inertia, 12);
    let (chain, inertia) = mixed4();
    check(&chain, &inertia, 13);
}

#[test]
fn standard_parameters_round_trip() {
    let inertia = rebel_inertia();
    let mut theta = [[0.0; 10]; 6];
    inertia.write_parameters(&mut theta);
    let rebuilt = CuChainInertia::from_parameters(&theta).unwrap();
    for (a, b) in inertia.links().iter().zip(rebuilt.links()) {
        assert!((a.mass.get::<kilogram>() - b.mass.get::<kilogram>()).abs() < 1e-14);
        for k in 0..3 {
            assert!(
                (a.center_of_mass[k].get::<meter>() - b.center_of_mass[k].get::<meter>()).abs()
                    < 1e-14
            );
        }
        for k in 0..6 {
            assert!(
                (a.inertia[k].get::<kilogram_square_meter>()
                    - b.inertia[k].get::<kilogram_square_meter>())
                .abs()
                    < 1e-14
            );
        }
    }
    // Massless links round-trip; massless links with a first moment do not.
    assert_eq!(
        CuLinkInertia::from_parameters([0.0; 10]).unwrap(),
        CuLinkInertia::default()
    );
    let mut bad = [0.0; 10];
    bad[1] = 0.1;
    assert!(CuLinkInertia::from_parameters(bad).is_err());
    // A tensor that violates the triangle inequality about the centre of mass.
    assert!(
        CuLinkInertia::from_parameters([1.0, 0.0, 0.0, 0.0, 1.0, 0.1, 0.1, 0.0, 0.0, 0.0]).is_err()
    );
    let mut nan = theta[0];
    nan[4] = f64::NAN;
    assert!(CuLinkInertia::from_parameters(nan).is_err());
}

#[test]
fn forward_dynamics_rejects_bad_input_without_writing() {
    let chain = igus_rebel_chain();
    let q = [0.1; 6].map(rev);
    let qd = zero_vel(&q);
    let sentinel = CuJointAcceleration::from_coordinate(q[0], 123.0);
    let mut out = [sentinel; 6];

    // Effort kind mismatch.
    let mut efforts = [CuJointEffort::from_position(q[0], 0.0); 6];
    efforts[3] = CuJointEffort::Fixed;
    let input = CuForwardDynamicsInput::new(&q, &qd, &efforts, standard_gravity());
    assert!(
        chain
            .forward_dynamics(&rebel_inertia(), &input, &mut out)
            .is_err()
    );

    // Massless tip: the last joint has no inertia about its axis.
    let mut links = *rebel_inertia().links();
    links[5] = CuLinkInertia::default();
    let massless_tip = CuChainInertia::new(links).unwrap();
    let efforts = [CuJointEffort::from_position(q[0], 0.0); 6];
    let input = CuForwardDynamicsInput::new(&q, &qd, &efforts, standard_gravity());
    assert!(
        chain
            .forward_dynamics(&massless_tip, &input, &mut out)
            .is_err()
    );

    // Non-finite gravity.
    let mut gravity = standard_gravity();
    gravity[2] = Acceleration::new::<meter_per_second_squared>(f64::INFINITY);
    let input = CuForwardDynamicsInput::new(&q, &qd, &efforts, gravity);
    assert!(
        chain
            .forward_dynamics(&rebel_inertia(), &input, &mut out)
            .is_err()
    );
    assert!(out.iter().all(|a| *a == sentinel));
}

#[test]
fn regressor_and_mass_matrix_reject_bad_input() {
    let chain = igus_rebel_chain();
    let q = [0.1; 6].map(rev);
    let mut qd = zero_vel(&q);
    qd[2] = CuJointVelocity::Prismatic(Velocity::new::<meter_per_second>(0.1));
    let qdd = zero_acc(&q);
    let mut y = [[[7.0; 10]; 6]; 6];
    assert!(
        chain
            .inertial_regressor(
                &CuInverseDynamicsInput::new(&q, &qd, &qdd, standard_gravity()),
                &mut y,
            )
            .is_err()
    );
    assert!(y.iter().flatten().flatten().all(|v| *v == 7.0));
    let mut c = [[7.0; 6]; 6];
    assert!(
        chain
            .coriolis_matrix(&rebel_inertia(), &q, &qd, &mut c)
            .is_err()
    );
    // Invalid positions are rejected by the kinematic pass.
    let mut far = q;
    far[0] = rev(f64::NAN);
    let mut mass = [[7.0; 6]; 6];
    assert!(
        chain
            .mass_matrix(&rebel_inertia(), &far, &mut mass)
            .is_err()
    );
    assert!(mass.iter().flatten().all(|v| *v == 7.0));
}
