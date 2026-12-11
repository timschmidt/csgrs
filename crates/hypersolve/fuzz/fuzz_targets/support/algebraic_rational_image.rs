//! Check the pole diagnostic and completed integer-root images of linear rational
//! functions. Also exercise a direct rational image of the positive square root
//! of two with a quadratic denominator.

use hyperlimit::PredicatePolicy;
use hyperreal::Real;
use hypersolve::{
    AlgebraicRootRationalImageStatus, AlgebraicRootRepresentation, AlgebraicRootValidationReport,
    AlgebraicRootValidationStatus, IsolatedRootInterval, SymbolId,
    transform_algebraic_root_rational_image,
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

/// Select the positive root of x² − 2 by its isolator between one and two.
fn sqrt_two_positive() -> AlgebraicRootRepresentation {
    AlgebraicRootRepresentation {
        constraint_index: 1,
        symbol: SymbolId(1),
        interval_index: 0,
        polynomial_coefficients: vec![real(-2), Real::zero(), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(1),
            upper: real(2),
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport {
            status: AlgebraicRootValidationStatus::Valid,
            message: None,
        },
    }
}

/// Check the pole diagnostic and completed integer-root images of linear rational
/// functions. Also exercise a direct rational image of the positive square root
/// of two with a quadratic denominator.
pub(super) fn check(data: [i16; 5]) {
    let root = i64::from(data[0] % 24);
    let numerator_constant = i64::from(data[1] % 16);
    let numerator_linear = i64::from(data[2] % 16);
    let denominator_constant = i64::from(data[3] % 16);
    let denominator_linear = i64::from(data[4] % 16);
    let denominator = denominator_constant + denominator_linear * root;
    let report = transform_algebraic_root_rational_image(
        &represented_rational_root(root),
        &[real(numerator_constant), real(numerator_linear)],
        &[real(denominator_constant), real(denominator_linear)],
        PredicatePolicy::APPROXIMATE_512,
    );

    if denominator == 0 {
        assert_eq!(
            report.status,
            AlgebraicRootRationalImageStatus::CertifiedZeroDenominator
        );
    } else if report.status == AlgebraicRootRationalImageStatus::Transformed {
        let expected =
            (real(numerator_constant + numerator_linear * root) / real(denominator)).unwrap();
        let representation = report.representation.as_ref().unwrap();
        assert!(representation.is_valid());
        assert_eq!(representation.exact_point_witness(), Some(&expected));
    }

    let positive_constant = i64::from(data[0].unsigned_abs() % 16) + 9;
    let direct = transform_algebraic_root_rational_image(
        &sqrt_two_positive(),
        &[Real::one(), Real::one()],
        &[real(positive_constant), real(-3), Real::one()],
        PredicatePolicy::APPROXIMATE_512,
    );
    if direct.status == AlgebraicRootRationalImageStatus::Transformed {
        assert!(direct.numerator_image.is_none());
        assert!(direct.denominator_image.is_none());
        assert!(direct.representation.as_ref().unwrap().is_valid());
    }
}
