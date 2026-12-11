//! Apply integer Möbius coefficients to an exactly witnessed integer root.
//! Require the singular-map or pole status, or the exact witness given by direct division.

use hyperlimit::PredicatePolicy;
use hyperreal::Real;
use hypersolve::{
    AlgebraicRootMobiusTransformStatus, AlgebraicRootRepresentation, AlgebraicRootValidationReport,
    AlgebraicRootValidationStatus, IsolatedRootInterval, SymbolId, transform_algebraic_root_mobius,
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

/// Apply integer Möbius coefficients to an exactly witnessed integer root.
/// Require the singular-map or pole status, or the exact witness given by direct division.
pub(super) fn check(data: [i16; 5]) {
    let root = i64::from(data[0] % 32);
    let a = i64::from(data[1] % 16);
    let b = i64::from(data[2] % 16);
    let c = i64::from(data[3] % 16);
    let d = i64::from(data[4] % 16);
    let report = transform_algebraic_root_mobius(
        &represented_rational_root(root),
        real(a),
        real(b),
        real(c),
        real(d),
        PredicatePolicy::APPROXIMATE_512,
    );
    let expected_status = if a * d - b * c == 0 {
        AlgebraicRootMobiusTransformStatus::NonInvertible
    } else if c * root + d == 0 {
        AlgebraicRootMobiusTransformStatus::CertifiedZeroDenominator
    } else {
        AlgebraicRootMobiusTransformStatus::Transformed
    };
    assert_eq!(report.status, expected_status);
    if expected_status == AlgebraicRootMobiusTransformStatus::Transformed {
        let expected = (real(a * root + b) / real(c * root + d)).unwrap();
        let representation = report.representation.as_ref().unwrap();
        assert!(representation.is_valid());
        assert_eq!(representation.exact_point_witness(), Some(&expected));
    } else {
        assert!(report.representation.is_none());
    }
}
