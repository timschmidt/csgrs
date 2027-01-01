//! A proposed factor must survive exact division and cancellation checks
//! before a caller can replace the selected source with a point.

use super::{cancel_each, cancel_row, refuse_matching_row, refuse_row, support};
use hyperreal::Real;
use hypersolve::{
    AlgebraicRootRepresentation, compact_algebraic_root_low_degree_witness as compact,
};

/// (4x²−3)(x¹³+2) has just one root in (−1,−3/4]. Its midpoint
/// suggests the correct squared radius at denominator four.
fn factored() -> AlgebraicRootRepresentation {
    let mut coefficients = [0; 16];
    coefficients[0] = -6;
    coefficients[2] = 8;
    coefficients[13] = -3;
    coefficients[15] = 4;
    support::root(&coefficients, support::int(-1), support::q(-3, 4))
}

/// Replay the selected negative point and its smaller defining equation.
fn retry(source: &AlgebraicRootRepresentation) {
    let witness = compact(source).unwrap();
    assert_eq!(
        witness.polynomial_coefficients,
        [-support::q(3, 4), Real::zero(), Real::one()]
    );
    support::assert_equal(
        witness.exact_point_witness().unwrap(),
        &-support::q(3, 4).sqrt().unwrap(),
    );
}

/// Cancellation at any direct quadratic allocation suppresses the point.
#[test]
fn direct_cancellation() {
    let source = support::sqrt2();
    let retry = cancel_each(|| compact(&source), |answer| assert!(answer.is_none())).unwrap();
    support::assert_equal(retry.exact_point_witness().unwrap(), &support::sqrt(2));
}

/// Stop during exact division even if the proposed factor really divides.
#[test]
fn factor_cancellation() {
    let source = factored();
    cancel_row::<Real>(16, || assert!(compact(&source).is_none()));
    retry(&source);
}

/// Cancel when the three residues of the proposed quadratic are
/// reserved after reducing the degree-255 source. The source is
/// (4x²−3)(x²⁵³+2), with one root in (−1,−3/4]. Retry must still
/// certify the negative root and its smaller defining equation.
#[test]
fn modular_cancellation() {
    let mut coefficients = [0; 256];
    coefficients[0] = -6;
    coefficients[2] = 8;
    coefficients[253] = -3;
    coefficients[255] = 4;
    let source = support::root(&coefficients, support::int(-1), support::q(-3, 4));
    cancel_row::<u64>(3, || assert!(compact(&source).is_none()));
    retry(&source);
}

/// Refuse the exact dividend without affecting the original selector.
#[test]
fn exact_storage() {
    let source = factored();
    assert!(refuse_row::<Real, _>(16, || compact(&source)).is_none());
    retry(&source);
}

/// Refuse the shared floating screen and both modular rows in turn.
/// The two scalar layouts have equal size and alignment on these targets.
#[test]
fn screening_storage() {
    let source = factored();
    for skip in 0..2 {
        assert!(refuse_matching_row::<u64, _>(16, skip, || compact(&source)).is_none());
        retry(&source);
    }
    assert!(refuse_row::<u64, _>(3, || compact(&source)).is_none());
    retry(&source);
}

/// A source table must distinguish interrupted proof storage from a
/// genuine miss. A successful retry folds both copies onto one axis.
#[test]
fn union_receipts() {
    use super::UncertaintyReason::{BudgetExhausted, StorageUnavailable};
    use hypersolve::recursive_quadratic_field::recursive_quadratic_source_union;
    let sources = [factored()];
    let join = || recursive_quadratic_source_union(&sources, &sources);
    for result in [
        refuse_row::<f64, _>(16, join),
        refuse_matching_row::<u64, _>(16, 1, join),
        refuse_row::<Real, _>(16, join),
        refuse_row::<Real, _>(3, join),
    ] {
        assert_eq!(support::uncertain(result), StorageUnavailable);
    }
    cancel_row::<Real>(16, || {
        assert_eq!(support::uncertain(join()), BudgetExhausted)
    });
    let (roots, left, right) = support::decided(join());
    assert_eq!(left, [0]);
    assert_eq!(right, [0]);
    assert_eq!(roots, [compact(&sources[0]).unwrap()]);
}

/// Pin the strict comparisons and scalar constructors for a direct
/// quadratic, a proved factor, a rational and an unrecognized cubic.
#[cfg(feature = "dispatch-trace")]
#[test]
fn completed_dispatch() {
    let half = support::root(&[2, -4, -1, 2], support::q(3, 8), support::q(5, 8));
    for (source, zeros, ones, comparisons) in [
        (support::sqrt2(), 5, 0, 5),
        (factored(), 46, 6, 5),
        (half, 6, 2, 12),
        (support::cbrt2(), 2, 64, 0),
    ] {
        let trace = super::check_quotient_dispatch(|| compact(&source), 0, zeros, ones);
        assert_eq!(
            trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
            comparisons
        );
    }
}

/// The padded dyadic enclosure around √(2⁻⁴⁰¹) touches zero.
/// Compaction must respect the branch on both sides of that boundary.
#[test]
fn small_radical_replay() {
    use hypersolve::{AlgebraicRootSquareRootStatus, square_root_algebraic_root_representation};
    let value = Real::from(2).powi_i64(-401).unwrap();
    let source = support::exact(&value);
    for branch in [-1, 1] {
        let report = square_root_algebraic_root_representation(&source, branch);
        assert_eq!(report.status, AlgebraicRootSquareRootStatus::Transformed);
        let image = report.representation.unwrap();
        assert_eq!(image.interval.exact_root, None);
        let zero = if branch < 0 {
            &image.interval.upper
        } else {
            &image.interval.lower
        };
        assert_eq!(*zero, Real::zero());
        let selected = compact(&image).unwrap();
        let witness = selected.exact_point_witness().unwrap();
        support::assert_equal(&(witness * witness), &value);
        support::assert_equal(
            witness,
            &(Real::from(branch) * value.clone().sqrt().unwrap()),
        );
        assert_eq!(compact(&selected), Some(selected));
    }
}

/// The midpoint proposes the excluded root 1 of (x−1)(64x²−65).
/// Rebuild the screen for the selected positive quadratic root and
/// preserve its ownership even if that second reservation fails.
#[test]
fn excluded_rational_endpoint() {
    let source = support::root(&[65, -65, -64, 64], Real::one(), support::q(65, 64));
    assert!(refuse_matching_row::<f64, _>(4, 1, || compact(&source)).is_none());
    let witness = compact(&source).unwrap();
    assert_eq!(
        witness.polynomial_coefficients,
        [-support::q(65, 64), Real::zero(), Real::one()]
    );
    support::assert_equal(
        witness.exact_point_witness().unwrap(),
        &support::q(65, 64).sqrt().unwrap(),
    );
}

/// Square-free projection discards stale diagnostic text on an admitted
/// (x−1)³ selector. Observe the exact byte layout without refusing memory.
#[test]
fn tagged_validation_storage() {
    use super::WATCH;
    use hypersolve::{
        AlgebraicFiberProjectionStatus, DenseTensorPolynomial,
        project_selected_tensor_fiber_via_tagged_norm as project,
    };
    use std::alloc::Layout;
    let mut source = support::exact(&Real::one());
    source.polynomial_coefficients = support::ints(&[-1, 3, -3, 1]);
    let relation =
        DenseTensorPolynomial::try_new(vec![2, 2], support::ints(&[0, 1, -1, 0])).unwrap();
    let run =
        |source: &AlgebraicRootRepresentation| project(&relation, std::slice::from_ref(source));
    let expected = run(&source);
    assert_eq!(expected.status, AlgebraicFiberProjectionStatus::Constructed);
    assert!(expected.coefficients.iter().any(|c| !c.definitely_zero()));
    assert_eq!(
        Real::eval_poly(&expected.coefficients, &Real::one()),
        Real::zero()
    );
    source.validation.message = Some("x".repeat(1009));
    let layout = Layout::array::<u8>(1009).unwrap();
    WATCH.set(Some(layout));
    let actual = run(&source);
    let pending = WATCH.take();
    assert_eq!(actual, expected);
    assert_eq!(pending, Some(layout));
}
