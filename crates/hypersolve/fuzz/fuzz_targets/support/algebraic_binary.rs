//! Apply each binary arithmetic operation to selected positive square roots
//! with overlapping isolators. Inspect validity and witness representation on
//! completed transformations under the approximate-terminal policy.

use hyperlimit::PredicatePolicy;
use hyperreal::Real;
use hypersolve::{
    AlgebraicRootArithmeticOp, AlgebraicRootBinaryTransformStatus, AlgebraicRootRepresentation,
    AlgebraicRootValidationReport, AlgebraicRootValidationStatus, IsolatedRootInterval, SymbolId,
    transform_algebraic_roots_binary,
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

/// Apply each binary arithmetic operation to selected positive square roots
/// with overlapping isolators. Inspect validity and witness representation on
/// completed transformations under the approximate-terminal policy.
pub(super) fn check(data: [u8; 3]) {
    let left_square = i64::from(data[0] % 15) + 2;
    let right_square = i64::from(data[1] % 15) + 17;
    let operation = match data[2] % 4 {
        0 => AlgebraicRootArithmeticOp::Add,
        1 => AlgebraicRootArithmeticOp::Subtract,
        2 => AlgebraicRootArithmeticOp::Multiply,
        _ => AlgebraicRootArithmeticOp::Divide,
    };
    let report = transform_algebraic_roots_binary(
        &sqrt_root(left_square),
        &sqrt_root(right_square),
        operation,
        PredicatePolicy::APPROXIMATE_512,
    );
    if report.status == AlgebraicRootBinaryTransformStatus::Transformed {
        let representation = report.representation.as_ref().unwrap();
        assert!(representation.is_valid());
        assert!(representation.exact_point_witness().is_none());
    }
}
