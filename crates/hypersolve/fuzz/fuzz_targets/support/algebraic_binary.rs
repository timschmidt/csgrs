//! Check arithmetic on positive roots of x² − a and x² − b selected in (1, 8].
//! Require exact selection even when the broad starting box contains
//! competing conjugates. Verify the selected value and a defining factor.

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

/// Select a pair of positive radicals and check each image against
/// the independent radical expression and its polynomial identity.
pub(super) fn check(data: [u8; 3]) {
    let left_square = i64::from(data[0] % 15) + 2;
    let right_square = i64::from(data[1] % 15) + 17;
    let operation = match data[2] % 4 {
        0 => AlgebraicRootArithmeticOp::Add,
        1 => AlgebraicRootArithmeticOp::Subtract,
        2 => AlgebraicRootArithmeticOp::Multiply,
        _ => AlgebraicRootArithmeticOp::Divide,
    };
    let (a, b) = (left_square, right_square);
    // Subtraction owns both signs of √b − √a in (−7, 7]. Addition
    // owns the extra positive difference in (2, 16] exactly when
    // b − a − 4 > 4√a. Equality lies on the excluded lower boundary.
    let gap = b - a - 4;
    let competing = operation == AlgebraicRootArithmeticOp::Subtract
        || (operation == AlgebraicRootArithmeticOp::Add && gap > 0 && gap * gap > 16 * a);
    // For either sum or difference, (z² − a − b)² = 4ab. The product and quotient
    // select the positive root of z² = ab and bz² = a respectively.
    let (value, relation) = match operation {
        AlgebraicRootArithmeticOp::Add => (
            real(a).sqrt().unwrap() + real(b).sqrt().unwrap(),
            vec![(a - b).pow(2), 0, -2 * (a + b), 0, 1],
        ),
        AlgebraicRootArithmeticOp::Subtract => (
            real(a).sqrt().unwrap() - real(b).sqrt().unwrap(),
            vec![(a - b).pow(2), 0, -2 * (a + b), 0, 1],
        ),
        AlgebraicRootArithmeticOp::Multiply => (real(a * b).sqrt().unwrap(), vec![-a * b, 0, 1]),
        AlgebraicRootArithmeticOp::Divide => {
            ((real(a) / real(b)).unwrap().sqrt().unwrap(), vec![-a, 0, b])
        }
        _ => unreachable!("only binary operations are generated"),
    };
    let left = sqrt_root(a);
    let right = sqrt_root(b);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let report = transform_algebraic_roots_binary(&left, &right, operation, policy);
        assert_eq!(report.operation, operation);
        assert_eq!(
            report.status,
            AlgebraicRootBinaryTransformStatus::Transformed
        );
        let image = report.representation.unwrap();
        super::represented_roots::assert_selects_root_of(&image, &value, &relation);
        if operation == AlgebraicRootArithmeticOp::Add && (a, b) == (16, 25) {
            // The first midpoint is itself the selected sum.
            assert_eq!(image.exact_point_witness(), Some(&real(9)));
        } else if !competing {
            // Preserve the original bracket behavior on the already separated grid.
            assert!(image.exact_point_witness().is_none());
        }
    }
}
