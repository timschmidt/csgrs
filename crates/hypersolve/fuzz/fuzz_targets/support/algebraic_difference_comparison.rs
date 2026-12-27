//! Check both the difference fallback and guaranteed separation of two
//! positive square roots. The radicands give an independent order oracle.

use hyperlimit::PredicatePolicy;
use hyperreal::Real;
use hypersolve::{
    AlgebraicRootArithmeticStatus, AlgebraicRootComparisonStatus,
    AlgebraicRootRefinementComparisonConfig, AlgebraicRootRepresentation,
    AlgebraicRootValidationReport, AlgebraicRootValidationStatus, IsolatedRootInterval, SymbolId,
    compare_algebraic_root_representations_by_difference,
};

/// Embed a signed input integer exactly in a solver coefficient or expected value.
fn real(value: i64) -> Real {
    Real::from(value)
}

/// Select the positive root of x² − square in (1, 8]. Generated radicands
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

/// Select radicands in 2..=16 and 17..=31. Without bisection, subtraction
/// may be inconclusive. Check any certified order and reject spurious errors.
/// Seven halvings leave total interval width at most 7/64, less than the
/// smallest gap √17 − 4 since (4 + 7/64)² < 17. Even the closest pair must
/// then compare by refinement alone.
pub(super) fn check(data: [u8; 2]) {
    let left_square = i64::from(data[0] % 15) + 2;
    let right_square = i64::from(data[1] % 15) + 17;
    let left = sqrt_root(left_square);
    let right = sqrt_root(right_square);
    let expected = Some(left_square.cmp(&right_square));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let compare = |max_refinement_rounds| {
            compare_algebraic_root_representations_by_difference(
                &left,
                &right,
                AlgebraicRootRefinementComparisonConfig {
                    max_refinement_rounds,
                    steps_per_round: 1,
                    policy,
                },
            )
        };
        let direct = compare(0);
        if direct.comparison.status == AlgebraicRootComparisonStatus::Compared {
            assert_eq!(direct.comparison.ordering, expected);
        } else {
            assert_eq!(
                direct.comparison.status,
                AlgebraicRootComparisonStatus::Undecided
            );
            assert_eq!(direct.comparison.ordering, None);
            assert_eq!(
                direct.difference.unwrap().status,
                AlgebraicRootArithmeticStatus::Undecided
            );
        }

        let refined = compare(7);
        assert_eq!(
            refined.comparison.status,
            AlgebraicRootComparisonStatus::Compared
        );
        assert_eq!(refined.comparison.ordering, expected);
        assert_eq!(refined.refinement.comparison, refined.comparison);
        assert!(refined.difference.is_none());
    }
}
