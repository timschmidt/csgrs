//! Refuse component proof and reconstruction rows independently.
//! Retries must recover the exact factor and both residual equations.
use super::*;
use hypersolve::curve_resultant::{
    BivariatePolynomial as Poly, BivariatePolynomialComponentReport as Report,
    BivariatePolynomialComponentStatus as Status, CurveIntersectionResultantConfig as Config,
    CurveResultantParameter::{First, Second},
    parameter_component_bivariate_polynomial_system as project,
};
use num::BigInt;

/// Ordinary products and assignments have different zero and cache
/// behavior. Pin both routes when rescaling sampled GCDs and minors.
#[cfg(feature = "dispatch-trace")]
fn check_component_dispatch<T>(
    run: impl FnOnce() -> T,
    scales: u64,
    zeros: u64,
    ones: u64,
    products: u64,
    assignments: u64,
) {
    let trace = check_quotient_dispatch(run, scales, zeros, ones);
    assert_eq!(trace.path_count("real", "mul", "exact-rational"), products);
    assert_eq!(
        trace.path_count("real", "mul", "exact-rational-assign"),
        assignments
    );
}

/// No candidate map, component or residual may survive a refusal.
fn refused(report: Report) {
    assert_eq!(report.status, Status::StorageUnavailable);
    assert!(report.numerator_coefficients.is_empty());
    assert!(report.denominator_coefficients.is_empty());
    assert!(report.implicit_component.is_none());
    assert!(report.reduced_equations.is_none());
    assert!(report.determinant_error.is_none());
}

/// Separate the quotient table from its transpose. The same equations
/// then enter the topology GCD in reverse order. The common factor
/// becomes t − u in monic lexicographic order.
#[test]
fn linear_residual_and_gcd() {
    use hypersolve::bivariate_topology::{BivariateTopologyError, bivariate_polynomial_gcd};
    let a = Poly::new(vec![ints(&[0, 1]), ints(&[-1])]);
    let b = Poly::new(vec![
        ints(&[0, 1, 0, 0, 0, 0, 1]),
        ints(&[-1, 0, 0, 0, 0, -1]),
    ]);
    let run = || project(&a, &b, First, Config::default());
    for failed in [
        refuse_row::<Vec<Real>, _>(6, run),
        refuse_row::<Real, _>(6, run),
    ] {
        refused(failed);
        let retry = run();
        assert_eq!(retry.status, Status::Rational);
        assert_eq!(retry.numerator_coefficients, ints(&[0, 1]));
        assert_eq!(retry.denominator_coefficients, ints(&[1, 0]));
        let [one, other] = retry.reduced_equations.unwrap();
        assert_eq!(one.coefficients, [ints(&[1])]);
        assert_eq!(other.coefficients, [ints(&[1, 0, 0, 0, 0, 1])]);
    }
    let gcd = || bivariate_polynomial_gcd(&b, &a, Default::default());
    // Two canonicalizations per monic input precede the quotient proof.
    // A two-scalar row can also share this layout on some targets.
    for skip in 0..=4 {
        assert_eq!(
            refuse_matching_row::<Vec<Real>, _>(2, skip, gcd),
            Err(BivariateTopologyError::StorageUnavailable)
        );
    }
    assert_eq!(
        refuse_final_row::<Vec<Real>, _>(2, gcd),
        Err(BivariateTopologyError::StorageUnavailable)
    );
    assert_eq!(gcd().unwrap().coefficients, [ints(&[0, -1]), ints(&[1])]);
    #[cfg(feature = "dispatch-trace")]
    {
        check_component_dispatch(run, 2, 80, 0, 17, 0);
        check_component_dispatch(gcd, 0, 10, 2, 4, 16);
    }
}

/// Remove 1 + t from (1 + t)(u − t⁵) without losing the factor
/// in the residual. Both a denied seven-term row and the six-term
/// quotient stop before either equation is published.
#[test]
fn linear_content() {
    let a = Poly::new(vec![
        ints(&[0, 1]),
        ints(&[0, 1]),
        vec![],
        vec![],
        vec![],
        ints(&[-1]),
        ints(&[-1]),
    ]);
    let b = Poly::new(vec![
        ints(&[0, 1]),
        vec![],
        vec![],
        vec![],
        vec![],
        ints(&[-1]),
    ]);
    let run = || project(&a, &b, First, Config::default());
    for failed in [
        refuse_matching_row::<Real, _>(7, 2, run),
        refuse_row::<Real, _>(6, run),
    ] {
        refused(failed);
        let retry = run();
        assert_eq!(retry.status, Status::Rational);
        assert_eq!(retry.numerator_coefficients, ints(&[0, 0, 0, 0, 0, 1]));
        assert_eq!(retry.denominator_coefficients, ints(&[1]));
        let [content, one] = retry.reduced_equations.unwrap();
        assert_eq!(content.coefficients, [ints(&[1]), ints(&[1])]);
        assert_eq!(one.coefficients, [ints(&[1])]);
    }
    #[cfg(feature = "dispatch-trace")]
    check_component_dispatch(run, 2, 108, 0, 25, 0);
}

/// The irreducible fiber u² − t gives the monic grid t − u².
/// Refuse a sampled integer row, its reconstruction pairs, intermediate
/// coefficient rows, the content copy and the last division table.
#[test]
fn implicit_factor() {
    let a = Poly::new(vec![ints(&[0, 0, 1]), ints(&[-1])]);
    let b = Poly::new(vec![
        ints(&[0, 0, 1, 0, 0, 0, 0, 1]),
        ints(&[-1, 0, 0, 0, 0, -1]),
    ]);
    let run = || project(&a, &b, First, Config::default());
    for failed in [
        refuse_row::<BigInt, _>(3, run),
        refuse_row::<(BigInt, BigInt), _>(3, run),
        refuse_matching_row::<Vec<Real>, _>(2, 1, run),
        refuse_matching_row::<Vec<Real>, _>(2, 2, run),
        refuse_matching_row::<Vec<Real>, _>(2, 3, run),
        refuse_final_row::<Vec<Real>, _>(2, run),
    ] {
        refused(failed);
        let retry = run();
        assert_eq!(retry.status, Status::Implicit);
        assert_eq!(
            retry.implicit_component.unwrap().coefficients,
            [ints(&[0, 0, -1]), ints(&[1])]
        );
        let [one, other] = retry.reduced_equations.unwrap();
        assert_eq!(one.coefficients, [ints(&[-1])]);
        assert_eq!(other.coefficients, [ints(&[-1, 0, 0, 0, 0, -1])]);
    }
    #[cfg(feature = "dispatch-trace")]
    check_component_dispatch(run, 9, 107, 7, 70, 8);
}

/// Switching axes changes the leading scalar of the same system.
/// The residual 1 + t⁵ now has six first-axis rows with four gaps.
#[test]
fn transposed_implicit() {
    let a = Poly::new(vec![ints(&[0, -1]), vec![], ints(&[1])]);
    let b = Poly::new(vec![
        ints(&[0, -1]),
        vec![],
        ints(&[1]),
        vec![],
        vec![],
        ints(&[0, -1]),
        vec![],
        ints(&[1]),
    ]);
    let run = || project(&a, &b, Second, Config::default());
    refused(refuse_row::<BigInt, _>(3, run));
    let retry = run();
    assert_eq!(retry.status, Status::Implicit);
    assert_eq!(retry.implicit_component, Some(a.clone()));
    let [one, other] = retry.reduced_equations.unwrap();
    assert_eq!(one.coefficients, [ints(&[1])]);
    assert_eq!(
        other.coefficients,
        [ints(&[1]), vec![], vec![], vec![], vec![], ints(&[1])]
    );
    #[cfg(feature = "dispatch-trace")]
    check_component_dispatch(run, 9, 68, 7, 44, 4);
}

/// The two quadratic candidates of (u−t)² coincide. A rejected
/// proposal row must not continue to the other sign or implicit form.
#[test]
fn repeated_map() {
    let a = Poly::new(vec![ints(&[0, 0, 1]), ints(&[0, -2]), ints(&[1])]);
    let run = || project(&a, &a, First, Config::default());
    refused(refuse_final_row::<BigInt, _>(2, run));
    let retry = run();
    assert_eq!(retry.status, Status::Rational);
    assert_eq!(retry.numerator_coefficients, ints(&[0, 2]));
    assert_eq!(retry.denominator_coefficients, ints(&[2]));
    for residual in retry.reduced_equations.unwrap() {
        assert_eq!(
            residual.coefficients,
            [
                vec![Real::zero(), support::q(1, 2)],
                vec![support::q(-1, 2)]
            ]
        );
    }
    #[cfg(feature = "dispatch-trace")]
    check_component_dispatch(run, 11, 189, 8, 111, 9);
}

/// Against v² − 2, (v − t)² has resultant (t² − 2)² and first
/// subresultant 2tv − t² − 2. Both fixed-axis and system reports
/// must preserve refused interpolation storage.
#[test]
fn tangent_tensor() {
    use hypersolve::curve_resultant::*;
    let p = TrivariatePolynomial::new(vec![
        vec![ints(&[0, 0, 1])],
        vec![ints(&[0, -2])],
        vec![ints(&[1])],
    ]);
    let q = TrivariatePolynomial::new(vec![vec![ints(&[-2, 0, 1])]]);
    let c = ints(&[-2, 0, 1]);
    let z = TrivariatePolynomialAxis::Third;
    let grid =
        || resultant_trivariate_polynomial_univariate_constraint(&p, &c, z, Config::default());
    let minor = || {
        subresultant_trivariate_polynomial_univariate_constraint(&p, &c, z, 1, Config::default())
    };
    let system = || subresultant_trivariate_polynomial_system(&p, &q, z, 1, Config::default());
    let failed = refuse_final_row::<BigInt, _>(5, grid);
    assert_eq!(
        failed.status,
        TrivariateConstraintResultantStatus::StorageUnavailable
    );
    assert!(failed.resultant.is_none());
    let failed = refuse_final_row::<BigInt, _>(3, minor);
    assert_eq!(
        failed.status,
        TrivariateConstraintSubresultantStatus::StorageUnavailable
    );
    assert!(failed.coefficients.is_empty());
    let failed = refuse_final_row::<BigInt, _>(3, system);
    assert_eq!(
        failed.status,
        TrivariatePolynomialSystemSubresultantStatus::StorageUnavailable
    );
    assert!(failed.coefficients.is_empty());
    let output = grid();
    assert_eq!(
        output.status,
        TrivariateConstraintResultantStatus::Constructed
    );
    assert_eq!(
        output.resultant.unwrap().coefficients,
        [ints(&[4]), vec![], ints(&[-4]), vec![], ints(&[1])]
    );
    let constrained = minor();
    let pair = system();
    assert_eq!(
        constrained.status,
        TrivariateConstraintSubresultantStatus::Constructed
    );
    assert_eq!(
        pair.status,
        TrivariatePolynomialSystemSubresultantStatus::Constructed
    );
    for rows in [constrained.coefficients, pair.coefficients] {
        assert_eq!(
            rows,
            [
                Poly::new(vec![ints(&[-2]), vec![], ints(&[-1])]),
                Poly::new(vec![vec![], ints(&[2])])
            ]
        );
    }
    #[cfg(feature = "dispatch-trace")]
    {
        check_component_dispatch(grid, 6, 82, 22, 73, 30);
        check_component_dispatch(minor, 8, 71, 21, 45, 23);
        check_component_dispatch(system, 8, 80, 27, 60, 29);
    }
}

/// Recover 1 + x² with all four padding zeros after separate refusals of
/// the difference row, integer ordinates and power basis workspace.
#[test]
fn integer_nodes() {
    use hypersolve::curve_resultant::interpolate_integer_node_samples;
    let values = ints(&[1, 2, 5, 10, 17, 26, 37]);
    let run = || interpolate_integer_node_samples(&values);
    let refused = Classification::Uncertain(UncertaintyReason::StorageUnavailable);
    assert_eq!(refuse_row::<Real, _>(7, run), refused);
    assert_eq!(refuse_row::<BigInt, _>(7, run), refused);
    assert_eq!(refuse_matching_row::<Real, _>(7, 1, run), refused);
    assert_eq!(run(), Classification::Decided(ints(&[1, 0, 1, 0, 0, 0, 0])));
}
