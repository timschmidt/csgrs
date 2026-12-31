//! Require every quadratic, linear or constant map of an integer point
//! to return the exact witness computed by integer arithmetic.

use hyperlimit::PredicatePolicy;
use hyperreal::Real;
use hypersolve::{
    AlgebraicRootPolynomialImageStatus, AlgebraicRootRepresentation, AlgebraicRootValidationReport,
    AlgebraicRootValidationStatus, IsolatedRootInterval, SymbolId,
    transform_algebraic_root_polynomial_image,
};

/// Embed a signed input integer exactly in a solver coefficient or expected value.
fn real(value: i64) -> Real {
    Real::from(value)
}

/// Use the point interval at the integer root of x − root and retain that exact witness.
fn represented_rational_root(root: i64) -> AlgebraicRootRepresentation {
    AlgebraicRootRepresentation {
        constraint_index: 0,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![real(-root), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(root),
            upper: real(root),
            exact_root: Some(real(root)),
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport {
            status: AlgebraicRootValidationStatus::Valid,
            message: None,
        },
    }
}

/// Check the exact integer witness for every polynomial, including the
/// zero map, degree drops and cancellation at the selected input.
pub(super) fn check(data: [i16; 4]) {
    let root = i64::from(data[0] % 24);
    let constant = i64::from(data[1] % 16);
    let linear = i64::from(data[2] % 16);
    let quadratic = i64::from(data[3] % 16);
    let report = transform_algebraic_root_polynomial_image(
        &represented_rational_root(root),
        &[real(constant), real(linear), real(quadratic)],
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        report.status,
        AlgebraicRootPolynomialImageStatus::Transformed
    );
    let expected = constant + linear * root + quadratic * root * root;
    let representation = report.representation.unwrap();
    assert!(representation.has_valid_local_evidence());
    assert_eq!(representation.exact_point_witness(), Some(&real(expected)));
}
