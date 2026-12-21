//! Finite-input, overflow and retry contracts for the lossy dense proposal engines.

use hyperreal::Real;
use hypersolve::{
    Constraint, ConvergenceReason, DenseLinearBackend, Expr, LinearBackend, LinearSolveError,
    Problem, ProposalEngineKind, SolverConfig, SolverState, SymbolId, solve_damped_least_squares,
};

/// Check each input position for NaN and both infinities, including empty systems.
/// Dimension mismatches take precedence for malformed matrix shapes.
#[test]
fn all_adapters_reject_nonfinite_inputs_before_success() {
    let b = DenseLinearBackend;
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        for (matrix, vector, parameter) in [
            (vec![vec![bad]], vec![1.0], 1.0),
            (vec![vec![1.0]], vec![bad], 1.0),
            (vec![vec![1.0]], vec![1.0], bad),
            (vec![], vec![], bad),
        ] {
            for result in [
                b.solve_damped_normal(&matrix, &vector, parameter),
                b.solve_dogleg(&matrix, &vector, parameter),
                b.solve_bfgs_direction(&matrix, &vector, parameter),
            ] {
                assert_eq!(result.unwrap_err(), LinearSolveError::NonFiniteInput);
            }
        }
        // Invalid dimensions retain their existing diagnostic priority.
        for result in [
            b.solve_damped_normal(&[vec![bad]], &[], bad),
            b.solve_dogleg(&[vec![bad]], &[], bad),
            b.solve_bfgs_direction(&[vec![bad]], &[], bad),
            b.solve_damped_normal(&[vec![], vec![bad]], &[0.0, 0.0], bad),
            b.solve_dogleg(&[vec![], vec![bad]], &[0.0, 0.0], bad),
        ] {
            assert_eq!(result.unwrap_err(), LinearSolveError::DimensionMismatch);
        }
    }
}

/// Exercise overflow in accumulation, damping and norm formation, then reuse
/// the same backend on a finite problem with known step and pivot.
#[test]
fn finite_overflow_is_distinct_from_invalid_input_and_singularity() {
    let b = DenseLinearBackend;
    for result in [
        b.solve_damped_normal(&[vec![1e308]], &[1e308], 0.0),
        b.solve_dogleg(&[vec![1e308]], &[1e308], 1.0),
        b.solve_bfgs_direction(&[vec![1e308]], &[2.0], 1.0),
        // The vector is finite, but its naive squared norm overflows. The
        // old clipping path returned a successful zero instead of a direction.
        b.solve_bfgs_direction(&[vec![1.0]], &[1e200], 1.0),
        // The normal system is finite; the Gauss-Newton norm overflows.
        b.solve_dogleg(&[vec![1.0]], &[1e200], 1.0),
        // Normal-matrix accumulation and damped addition overflow separately.
        b.solve_damped_normal(&[vec![1e154], vec![1e154]], &[1.0, 1.0], 0.0),
        b.solve_damped_normal(&[vec![1e154]], &[1.0], 1e308),
    ] {
        assert_eq!(result.unwrap_err(), LinearSolveError::NonFiniteArithmetic);
    }
    assert_eq!(
        b.solve_damped_normal(&[vec![0.0]], &[1.0], 0.0)
            .unwrap_err(),
        LinearSolveError::Singular
    );
    // Failure has no retained poison: the same backend accepts ordinary work.
    let (step, report) = b.solve_damped_normal(&[vec![2.0]], &[-5.0], 1.0).unwrap();
    assert_eq!(step, [2.0]);
    assert!(report.is_lossy());
    assert_eq!(report.min_abs_pivot, Some(5.0));
}

/// Check binary64 step bits, the lossy receipt and the epsilon floor used
/// for nonpositive trust radii.
#[test]
fn ordinary_directions_retain_their_values_and_receipts() {
    let b = DenseLinearBackend;
    for (result, expected) in [
        (b.solve_damped_normal(&[vec![2.0]], &[-4.0], 0.0), 2.0),
        (b.solve_dogleg(&[vec![2.0]], &[-4.0], 3.0), 2.0),
        (b.solve_dogleg(&[vec![2.0]], &[-4.0], 1.0), 1.0),
        (b.solve_bfgs_direction(&[vec![1.0]], &[-2.0], 1.0), 1.0),
    ] {
        let (step, report) = result.unwrap();
        assert_eq!(step[0].to_bits(), f64::to_bits(expected));
        assert!(report.is_lossy());
    }
    for parameter in [0.0, -1.0] {
        assert_eq!(
            b.solve_dogleg(&[vec![1.0]], &[-1.0], parameter).unwrap().0,
            [f64::EPSILON]
        );
        assert_eq!(
            b.solve_bfgs_direction(&[vec![1.0]], &[1.0], parameter)
                .unwrap()
                .0,
            [-f64::EPSILON]
        );
    }
}

/// A failed first linear proposal preserves the residual and its specific
/// convergence reason without reporting a completed iteration.
#[test]
fn nonlinear_reports_preserve_new_linear_failure_diagnostics() {
    let large = Real::try_from(1e200).unwrap();
    for (engine, offset, reason) in [
        (
            ProposalEngineKind::DampedLeastSquares,
            Real::one(),
            ConvergenceReason::NonFiniteLinearArithmetic,
        ),
        (
            ProposalEngineKind::Dogleg,
            Real::one(),
            ConvergenceReason::NonFiniteLinearArithmetic,
        ),
        (
            ProposalEngineKind::Bfgs,
            large.clone(),
            ConvergenceReason::NonFiniteLinearInput,
        ),
    ] {
        let mut problem = Problem::default();
        problem.add_variable("x", Real::zero());
        problem.add_constraint(Constraint::equality(
            "large affine row",
            Expr::real(large.clone()) * Expr::symbol(SymbolId(0), "x") + Expr::real(offset),
        ));
        let report = solve_damped_least_squares(SolverState {
            problem,
            config: SolverConfig {
                max_iterations: 1,
                proposal_engine: engine,
                ..SolverConfig::default()
            },
        });
        assert_eq!(report.reason, reason);
        assert_eq!(report.iterations, 0);
        assert!(report.linear_reports.is_empty());
        assert_eq!(report.residuals.len(), 1);
    }
}

/// With a single unit Jacobian entry the two legs coincide. A nonzero
/// gradient below sqrt(epsilon) still points to the trust boundary.
#[test]
fn dogleg_clips_a_small_nonzero_gradient_in_both_directions() {
    for sign in [-1.0, 1.0] {
        for radius in [f64::EPSILON, 2.0_f64.powi(-31)] {
            let (step, report) = DenseLinearBackend
                .solve_dogleg(&[vec![1.0]], &[-2.0 * sign * radius], radius)
                .unwrap();
            assert_eq!(step, [sign * radius]);
            assert!(report.is_lossy());
            assert_eq!(report.damping, radius);
            assert_eq!(report.pivot_count, 1);
        }
    }
    // A small pivot is still subject to the dense solver's independent
    // numerical rank cutoff. Here JᵀJ equals epsilon exactly.
    assert_eq!(
        DenseLinearBackend
            .solve_dogleg(&[vec![2.0_f64.powi(-26)]], &[1.0], 1.0)
            .unwrap_err(),
        LinearSolveError::Singular
    );
}

/// After dividing out the displacement scale, J = diag(1, 2) and
/// r = (-1, -1/2) give the Cauchy point (2/5, 2/5) and the Newton point
/// (1, 1/4). The second leg lies on x + 4y = 2. Its unique intersection
/// with the circle of radius 3/4 lies strictly between those points.
/// Scaling both residual rows and Jacobian rows leaves this model unchanged
/// up to a positive objective multiplier.
#[test]
fn dogleg_interpolates_the_second_leg_across_model_scales() {
    for (shift, weight) in [(0, 0), (-26, 0), (-30, 0), (-16, -4)] {
        let s = 2.0_f64.powi(shift);
        let w = 2.0_f64.powi(weight);
        let (step, report) = DenseLinearBackend
            .solve_dogleg(
                &[vec![w, 0.0], vec![0.0, 2.0 * w]],
                &[-s * w, -0.5 * s * w],
                0.75 * s,
            )
            .unwrap();
        assert!(report.is_lossy());
        assert_eq!(report.pivot_count, 2);
        let (x, y) = (step[0] / s, step[1] / s);
        assert!(x > 0.4 && x < 1.0 && y > 0.25 && y < 0.4, "{x}, {y}");
        assert!((x + 4.0 * y - 2.0).abs() <= 8.0 * f64::EPSILON);
        assert!((x.hypot(y) - 0.75).abs() <= 8.0 * f64::EPSILON);
    }
}
