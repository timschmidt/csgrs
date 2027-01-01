//! Refuse proof rows separately from optional explanations of a tensor failure.

use super::{ints, real_order, refuse_row, sqrt2};
use hyperreal::{Rational, Real};
use hypersolve::{
    AlgebraicFiberProjectionStatus, AlgebraicTensorImageStatus, DenseTensorPolynomial,
    IsolatedRootInterval, TensorConstraintResultantStatus,
    project_selected_tensor_fiber_via_tagged_norm, represent_algebraic_tensor_image,
    resultant_tensor_polynomial_univariate_constraint,
};
use num::BigInt;

/// Give 2(y − x) enough padding to distinguish the input scale rows
/// from the three coefficients of its quadratic norm.
fn padded() -> DenseTensorPolynomial {
    DenseTensorPolynomial::try_new(
        vec![2, 8],
        ints(&[0, 2, 0, 0, 0, 0, 0, 0, -2, 0, 0, 0, 0, 0, 0, 0]),
    )
    .unwrap()
}

/// Own the positive root of y² − 2, excluding its negative conjugate.
fn positive() -> IsolatedRootInterval {
    IsolatedRootInterval {
        lower: Real::one(),
        upper: Real::from(2),
        exact_root: None,
        distinct_root_count: 1,
    }
}

/// Both input rows are mandatory. Failure precedes any elimination.
/// A fresh selection must certify the positive branch independently.
fn refuse_input<T>() {
    let relation = padded();
    let sources = [sqrt2()];
    let interval = positive();
    let solve = || represent_algebraic_tensor_image(&relation, &sources, &interval);
    let failed = refuse_row::<T, _>(16, solve);
    assert_eq!(
        failed.status,
        AlgebraicTensorImageStatus::StorageUnavailable
    );
    assert_eq!(failed.elimination_count, 0);
    assert!(failed.failed_elimination.is_none());
    assert!(failed.representation.is_none());
    let retry = solve();
    assert_eq!(retry.status, AlgebraicTensorImageStatus::Transformed);
    assert_eq!(retry.elimination_count, 1);
    let root = retry.representation.unwrap();
    assert!(root.has_valid_local_evidence());
    assert_eq!(root.polynomial_coefficients, ints(&[-2, 0, 1]));
    let bracket = root.interval;
    assert_eq!(bracket.distinct_root_count, 1);
    assert!(real_order(&bracket.lower, &Real::zero()).is_gt());
    assert!(real_order(&(&bracket.lower * &bracket.lower), &Real::from(2)).is_lt());
    assert!(real_order(&(&bracket.upper * &bracket.upper), &Real::from(2)).is_gt());
}

/// Reject the borrowed rationals before computing their common denominator.
#[test]
fn references() {
    refuse_input::<&Rational>();
}

/// Reject the integer numerators after reading the whole relation.
#[test]
fn integers() {
    refuse_input::<BigInt>();
}

/// Reducing (z − x)² + (y − x)² modulo x² − 2 leaves 2 × 3 × 3 entries.
#[test]
fn tagged() {
    let sources = [sqrt2()];
    let relation = DenseTensorPolynomial::try_new(vec![2, 2], ints(&[0, 1, -1, 0])).unwrap();
    let solve = || project_selected_tensor_fiber_via_tagged_norm(&relation, &sources);
    let failed = refuse_row::<BigInt, _>(18, solve);
    assert_eq!(
        failed.status,
        AlgebraicFiberProjectionStatus::StorageUnavailable
    );
    assert!(failed.coefficients.is_empty());
    let retry = solve();
    assert_eq!(retry.status, AlgebraicFiberProjectionStatus::Constructed);
    assert!(retry.coefficients.iter().any(|c| !c.definitely_zero()));
    assert_eq!(
        Real::eval_poly(&retry.coefficients, &Real::from(2).sqrt().unwrap()),
        Real::zero()
    );
}

/// An unavailable diagnostic cannot turn an invalid axis into an allocation status.
#[test]
fn axis_diagnostic() {
    let relation = padded();
    let constraint = ints(&[-2, 0, 1]);
    let solve =
        || resultant_tensor_polynomial_univariate_constraint(&relation, &constraint, 2, -64);
    let message = "tensor resultant requires one valid eliminated axis";
    let failed = refuse_row::<u8, _>(message.len(), solve);
    assert_eq!(failed.status, TensorConstraintResultantStatus::InvalidAxis);
    assert!(failed.message.is_none());
    assert!(failed.resultant.is_none());
    assert_eq!(solve().message.as_deref(), Some(message));
}

/// A malformed image remains invalid even if its explanation cannot be stored.
#[test]
fn shape_diagnostic() {
    let relation = padded();
    let interval = positive();
    let solve = || represent_algebraic_tensor_image(&relation, &[], &interval);
    let message = "a correlated tensor image requires one source root per non-output axis";
    let failed = refuse_row::<u8, _>(message.len(), solve);
    assert_eq!(
        failed.status,
        AlgebraicTensorImageStatus::InvalidRelationShape
    );
    assert!(failed.message.is_none());
    assert!(failed.representation.is_none());
    assert_eq!(solve().message.as_deref(), Some(message));
}

/// Preserve positive scale conversions and exact comparisons on both routes.
#[cfg(feature = "dispatch-trace")]
#[test]
fn completed_dispatch() {
    let sources = [sqrt2()];
    let interval = positive();
    let relation = padded();
    let tagged = DenseTensorPolynomial::try_new(vec![2, 2], ints(&[0, 1, -1, 0])).unwrap();
    let image = super::check_quotient_dispatch(
        || represent_algebraic_tensor_image(&relation, &sources, &interval),
        10,
        29,
        3,
    );
    assert_eq!(
        image.path_count("hyperlimit", "compare_reals", "exact-rational"),
        15
    );
    let projection = super::check_quotient_dispatch(
        || project_selected_tensor_fiber_via_tagged_norm(&tagged, &sources),
        15,
        114,
        5,
    );
    assert_eq!(
        projection.path_count("hyperlimit", "compare_reals", "exact-rational"),
        12
    );
}

/// A completed rational substitution counts even if the first
/// eight-entry normalization before square-free extraction fails.
#[test]
fn after_substitution() {
    let sources = [super::support::exact(&Real::from(2))];
    let relation = padded();
    let interval = positive();
    let solve = || represent_algebraic_tensor_image(&relation, &sources, &interval);
    let failed = refuse_row::<BigInt, _>(8, solve);
    assert_eq!(
        failed.status,
        AlgebraicTensorImageStatus::StorageUnavailable
    );
    assert_eq!(failed.elimination_count, 1);
    assert!(failed.representation.is_none());
    assert!(failed.failed_elimination.is_none());
    let retry = solve();
    assert_eq!(retry.status, AlgebraicTensorImageStatus::Transformed);
    assert_eq!(retry.elimination_count, 1);
    let root = retry.representation.unwrap();
    assert!(root.has_valid_local_evidence());
    assert_eq!(root.interval.exact_root, Some(Real::from(2)));
    assert_eq!(root.polynomial_coefficients, ints(&[-2, 1]));
}

/// The first promotion admits the image, the second denies its norm.
/// Refuse just the outer copy. The nested report must still identify
/// the denied axis and the scope must withhold the image.
#[test]
fn nested_diagnostic() {
    use hypersolve::work_budget::{WorkBudget, WorkKind, with_budget};
    let sources = [sqrt2()];
    let relation = padded();
    let interval = positive();
    let solve = || {
        let mut image = None;
        let stopped = with_budget(
            WorkBudget {
                promotions: 1,
                ..WorkBudget::UNLIMITED
            },
            || {
                image = Some(represent_algebraic_tensor_image(
                    &relation, &sources, &interval,
                ));
            },
        );
        (image.unwrap(), stopped.result.unwrap_err())
    };
    let (image, denial) = solve();
    assert_eq!(denial.kind(), WorkKind::AlgebraicPromotion);
    let message = denial.to_string();
    assert_eq!(image.message.as_deref(), Some(message.as_str()));
    let (failed, receipt) = super::refuse_row_from_end::<u8, _>(message.len(), 0, solve);
    assert_eq!(receipt, denial);
    assert_eq!(failed.status, AlgebraicTensorImageStatus::BudgetExhausted);
    assert!(failed.message.is_none());
    assert!(failed.representation.is_none());
    assert_eq!(failed.elimination_count, 0);
    let nested = failed.failed_elimination.unwrap();
    assert_eq!(
        nested.status,
        TensorConstraintResultantStatus::BudgetExhausted
    );
    assert_eq!(nested.eliminated_axis, 0);
    assert_eq!(nested.message.as_deref(), Some(message.as_str()));
    assert!(nested.resultant.is_none());
    assert_eq!(
        represent_algebraic_tensor_image(&relation, &sources, &interval).status,
        AlgebraicTensorImageStatus::Transformed
    );
}

/// Cancellation while clearing the first row supersedes an image
/// and does not contaminate the same selection outside the scope.
#[test]
fn cancel_scale() {
    let sources = [sqrt2()];
    let relation = padded();
    let interval = positive();
    let solve = || represent_algebraic_tensor_image(&relation, &sources, &interval);
    super::cancel_row::<BigInt>(16, || {
        let stopped = solve();
        assert_eq!(stopped.status, AlgebraicTensorImageStatus::BudgetExhausted);
        assert_eq!(stopped.elimination_count, 0);
        assert!(stopped.representation.is_none());
    });
    assert_eq!(solve().status, AlgebraicTensorImageStatus::Transformed);
}
