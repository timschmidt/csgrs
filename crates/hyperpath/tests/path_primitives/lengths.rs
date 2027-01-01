//! Check extension bounds and the signed difference between axial route lengths.

use super::*;

/// Bind the first solver symbol to a 25-unit extension and replay 100 + 25 = 125.
#[test]
fn length_match_problem_certifies_exact_extension_candidate() {
    let model = length_match_problem(r(100), r(125), r(25));
    let report = certify_length_extension(&model);

    assert!(report.all_satisfied());
    assert_eq!(model.extra_length_symbol.0, 0);
    assert_eq!(report.certified_satisfied_rows, 2);
    assert_eq!(report.rows[0].signed_residual, Some(r(0)));
    assert_eq!(report.rows[1].signed_residual, Some(r(-25)));
}

/// A proposed extension of 20 falls five units short of the target. Require a certified
/// violation.
#[test]
fn length_match_problem_reports_wrong_extension_as_violation() {
    let model = length_match_problem(r(100), r(125), r(20));
    let report = certify_length_extension(&model);

    assert!(report.has_certified_violation());
    assert_eq!(report.rows[0].signed_residual, Some(r(-5)));
    assert!(report.rows[0].status.is_certified_violation());
    assert!(report.rows[1].status.is_certified_satisfied());
}

/// Sum the two axial legs before subtracting the other route's length. The signed skew
/// is three and a target of four fails replay.
#[test]
fn differential_pair_skew_replays_exact_axis_lengths() {
    let first = vec![
        strict_segment!(p(0, 0), p(10, 0)),
        strict_segment!(p(10, 0), p(10, 5)),
    ];
    let second = vec![strict_segment!(p(0, 2), p(12, 2))];
    let report =
        certify_differential_pair_skew(&first, &second, r(3), PredicatePolicy::STRICT).unwrap();

    assert_eq!(report.first_length, r(15));
    assert_eq!(report.second_length, r(12));
    assert_eq!(report.actual_skew, r(3));
    assert_eq!(report.target_skew, r(3));
    assert!(report.certification.all_satisfied());

    let wrong =
        certify_differential_pair_skew(&first, &second, r(4), PredicatePolicy::STRICT).unwrap();
    assert!(wrong.certification.has_certified_violation());
    assert_eq!(wrong.certification.rows[0].signed_residual, Some(r(-1)));
    let swapped =
        certify_differential_pair_skew(&second, &first, r(-3), PredicatePolicy::STRICT).unwrap();
    assert_eq!(swapped.actual_skew, r(-3));
    assert!(swapped.certification.all_satisfied());
}

/// Distinguish a missing route from a diagonal segment outside the axial skew model.
#[test]
fn differential_pair_skew_rejects_empty_and_unsupported_routes() {
    let axis = vec![strict_segment!(p(0, 0), p(10, 0))];
    let diagonal = vec![strict_segment!(p(0, 0), p(3, 4))];

    assert_eq!(
        certify_differential_pair_skew(&[], &axis, Real::zero(), PredicatePolicy::STRICT)
            .unwrap_err(),
        RouteCertificationError::EmptyRoute
    );
    assert_eq!(
        certify_differential_pair_skew(&axis, &diagonal, Real::zero(), PredicatePolicy::STRICT)
            .unwrap_err(),
        RouteCertificationError::UnsupportedRouteGeometry
    );
}

/// A negative extension can satisfy the length equality. The separate
/// nonnegativity row must still fail, even if the proposal bound is removed.
#[test]
fn shortening_fails_the_extension_row_alone() {
    let mut model = length_match_problem(r(100), r(95), r(-5));
    model.problem.variables[0].lower = None;
    let report = certify_length_extension(&model);
    assert_eq!(report.rows.len(), 2);
    assert_eq!(report.rows[0].signed_residual, Some(r(0)));
    assert!(report.rows[0].status.is_certified_satisfied());
    assert_eq!(report.rows[1].signed_residual, Some(r(5)));
    assert!(report.rows[1].status.is_certified_violation());
    assert_eq!(report.certified_violation_rows, 1);
}
