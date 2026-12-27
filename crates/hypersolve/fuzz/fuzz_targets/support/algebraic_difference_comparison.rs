//! Compare positive square roots whose isolators coincide but whose radicands
//! are ordered. With refinement disabled, check every decided difference against
//! the integer ordering.

use hyperreal::Real;
use hypersolve::{
    AlgebraicRootComparisonStatus, AlgebraicRootRefinementComparisonConfig,
    AlgebraicRootRepresentation, AlgebraicRootValidationReport, AlgebraicRootValidationStatus,
    IsolatedRootInterval, SymbolId, compare_algebraic_root_representations_by_difference,
};

/// Embed a signed input integer exactly in a solver coefficient or expected value.
fn real(value: i64) -> Real {
    Real::from(value)
}

/// Select the positive root of x² − square in [1, 8]. Generated radicands
/// lie between 2 and 31 and the representation carries an isolator.
fn sqrt_root(square: i64) -> AlgebraicRootRepresentation {
    AlgebraicRootRepresentation {
        constraint_index: square as usize,
        symbol: SymbolId(square as u32),
        interval_index: 0,
        polynomial_coefficients: vec![-real(square), Real::zero(), Real::one()],
        interval: IsolatedRootInterval {
            lower: Real::one(),
            upper: real(8),
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport {
            status: AlgebraicRootValidationStatus::Valid,
            message: None,
        },
    }
}

/// Compare positive square roots whose isolators coincide but whose radicands
/// are ordered. With refinement disabled, check every decided difference against
/// the integer ordering.
pub(super) fn check(data: [u8; 2]) {
    let left_square = i64::from(data[0] % 15) + 2;
    let right_square = i64::from(data[1] % 15) + 17;
    let left = sqrt_root(left_square);
    let right = sqrt_root(right_square);
    let report = compare_algebraic_root_representations_by_difference(
        &left,
        &right,
        AlgebraicRootRefinementComparisonConfig {
            max_refinement_rounds: 0,
            ..AlgebraicRootRefinementComparisonConfig::default()
        },
    );
    if report.comparison.status == AlgebraicRootComparisonStatus::Compared {
        assert_eq!(
            report.comparison.ordering,
            Some(left_square.cmp(&right_square))
        );
    }
}
