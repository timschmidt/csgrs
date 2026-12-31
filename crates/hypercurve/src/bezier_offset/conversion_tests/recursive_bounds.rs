//! Enclose selected projective points using their shared weight.
//! Exercise both scalar replay and selected-field refinement, including
//! the radial orientation predicate that consumes two such enclosures.

use super::*;

/// Bound coordinates with a certified positive weight of `2⁻³⁰⁰⁰` hidden by a
/// trigonometric identity. The scalar zero classifier alone cannot verify the
/// denominator.
#[test]
fn recursive_projective_bounds_reuse_positive_denominator_certificate() {
    let one = DenseTensorPolynomial::try_new(vec![], vec![Real::one()]).unwrap();
    let field =
        crate::test_support::decided(RecursiveQuadraticField::base(vec![], one.clone(), one))
            .unwrap();
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    // sin(e)^2 + cos(e)^2 = 1 proves this denominator is 2^-3000.
    // This nonlinear identity remains outside the bounded affine scalar
    // normal form, so coordinate bounds must reuse the construction proof.
    let scale =
        &sine * &sine + &cosine * &cosine - Real::one() + Real::from(2_i8).powi_i64(-3000).unwrap();
    assert_eq!(scale.zero_status(), ZeroKnowledge::Unknown);
    let point = BezierRecursiveQuadraticProjectivePoint2 {
        x: field.constant(&scale * Real::from(3_i8)).unwrap(),
        y: field.constant(-scale.clone()).unwrap(),
        denominator: field.constant(scale).unwrap(),
    };
    assert_eq!(
        point
            .denominator
            .exact_real_value_with_retained_witnesses()
            .unwrap()
            .zero_status(),
        ZeroKnowledge::Unknown,
    );
    #[cfg(feature = "dispatch-trace")]
    hyperreal::dispatch_trace::reset();
    let bounds = || point.bounds_refined(0);
    #[cfg(feature = "dispatch-trace")]
    let bounds = hyperreal::dispatch_trace::with_recording(bounds);
    #[cfg(not(feature = "dispatch-trace"))]
    let bounds = bounds();
    let Classification::Decided(bounds) = bounds else {
        panic!("the retained nonzero proof must permit native coordinate bounds");
    };
    let expected = pt!(3, -1);
    let max_width = Real::from(2_i8).powi_i64(-60).unwrap();
    for (lower, value, upper) in [
        (bounds.min().x(), expected.x(), bounds.max().x()),
        (bounds.min().y(), expected.y(), bounds.max().y()),
    ] {
        assert!(
            crate::test_support::real_order(lower, value).is_le()
                && crate::test_support::real_order(value, upper).is_le()
        );
        assert!(crate::test_support::real_order(&(upper - lower), &max_width).is_le());
    }
    #[cfg(feature = "dispatch-trace")]
    assert_eq!(
        hyperreal::dispatch_trace::take_trace().path_count(
            "hypercurve",
            "recursive-projective-bounds",
            "retained-scalar",
        ),
        1,
    );
}

/// Enclose both sums and differences of nested radicals under rescaling. Check
/// containment at refinement depths from zero through 1024.
#[test]
fn recursive_projective_bounds_enclose_scaled_nested_radicals() {
    let half = r!(1 / 2);
    let source = bezier_parameter_root_representation(&algebraic_parameter(vec![
        -half.clone(),
        Real::zero(),
        Real::one(),
    ]))
    .unwrap();
    let one = DenseTensorPolynomial::try_new(vec![1], vec![Real::one()]).unwrap();
    let field = crate::test_support::decided(RecursiveQuadraticField::base(
        vec![source],
        one.clone(),
        one,
    ))
    .unwrap();
    let RecursiveQuadraticField::Base(base) = &field else {
        unreachable!();
    };
    assert!(base.source_real_witnesses()[0].is_some());
    let coordinate = recursive_quadratic_rational_value(
        base,
        DenseTensorPolynomial::try_new(vec![2], vec![Real::zero(), Real::one()]).unwrap(),
    )
    .unwrap();
    let radicand = coordinate
        .add(&field.constant(Real::from(3_i8)).unwrap())
        .unwrap();
    let extension = field.extension(radicand).unwrap();
    let x = extension
        .element(coordinate.clone(), field.constant(Real::one()).unwrap())
        .unwrap();
    let y = extension
        .element(coordinate, field.constant(Real::from(-1_i8)).unwrap())
        .unwrap();
    let denominator = extension.constant(Real::from(2_i8)).unwrap();
    let selected = half.sqrt().unwrap();
    let root = (&selected + Real::from(3_i8)).sqrt().unwrap();
    let expected_x = ((&selected + &root) / Real::from(2_i8)).unwrap();
    let expected_y = ((selected - root) / Real::from(2_i8)).unwrap();

    for scale in [
        -Real::from(2_i8).powi_i64(600).unwrap(),
        Real::from(-1_i8),
        Real::zero(),
        Real::from(2_i8).powi_i64(-600).unwrap(),
        Real::one(),
        Real::from(2_i8).powi_i64(600).unwrap(),
    ] {
        let point = BezierRecursiveQuadraticProjectivePoint2 {
            x: x.scale(&scale).unwrap(),
            y: y.scale(&scale).unwrap(),
            denominator: denominator.clone(),
        };
        let expected = [&expected_x * &scale, &expected_y * scale];
        let mut previous_widths: Option<[HyperRational; 2]> = None;
        for steps in [0_usize, 64, 256, 1024] {
            let Classification::Decided(bounds) = point.bounds_refined(steps) else {
                panic!("retained nested witnesses must enclose both coordinates");
            };
            let intervals = [
                [bounds.min().x(), bounds.max().x()],
                [bounds.min().y(), bounds.max().y()],
            ];
            let widths = std::array::from_fn(|axis| {
                // Native precision applies before the rational scale.
                // Compare against the exact coordinate, not another
                // representation's potentially wider dyadic certificate.
                assert!(
                    crate::test_support::real_order(intervals[axis][0], &expected[axis]).is_le(),
                    "axis {axis}, steps {steps}"
                );
                assert!(
                    crate::test_support::real_order(&expected[axis], intervals[axis][1]).is_le(),
                    "axis {axis}, steps {steps}"
                );
                let lower = intervals[axis][0].exact_rational_ref().unwrap();
                let upper = intervals[axis][1].exact_rational_ref().unwrap();
                upper - lower
            });
            if let Some(previous) = previous_widths {
                assert!(widths[0] <= previous[0] && widths[1] <= previous[1]);
            }
            previous_widths = Some(widths);
        }
    }
}

/// Enclose the selected cube root of one half without a scalar witness. Check the
/// interval against its defining cubic and unit range at each refinement.
#[test]
fn recursive_projective_bounds_keep_unwitnessed_source_fallback() {
    let half = r!(1 / 2);
    let source = bezier_parameter_root_representation(&algebraic_parameter(vec![
        -half.clone(),
        Real::zero(),
        Real::zero(),
        Real::one(),
    ]))
    .unwrap();
    let one = DenseTensorPolynomial::try_new(vec![1], vec![Real::one()]).unwrap();
    let field = crate::test_support::decided(RecursiveQuadraticField::base(
        vec![source],
        one.clone(),
        one,
    ))
    .unwrap();
    let RecursiveQuadraticField::Base(base) = &field else {
        unreachable!();
    };
    assert!(base.source_real_witnesses()[0].is_none());
    let point = BezierRecursiveQuadraticProjectivePoint2 {
        x: recursive_quadratic_rational_value(
            base,
            DenseTensorPolynomial::try_new(vec![2], vec![Real::zero(), Real::one()]).unwrap(),
        )
        .unwrap(),
        y: field.constant(Real::from(-1_i8)).unwrap(),
        denominator: field.constant(Real::one()).unwrap(),
    };
    assert!(point.x.exact_real_value_with_retained_witnesses().is_none());
    assert_eq!(
        point.exact_point_with_retained_witnesses(),
        Classification::Decided(None)
    );
    crate::test_support::after_denial(|| {
        assert_eq!(
            point.exact_point_with_retained_witnesses(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        );
        assert_eq!(
            point.bounds_refined(4),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        );
    });
    for skip in 0..2 {
        assert_eq!(
            Point2::refuse_storage(skip, || point.bounds_refined(4)),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
    }
    for steps in [0, 4, 8, 32] {
        let Classification::Decided(bounds) = point.bounds_refined(steps) else {
            panic!("a missing scalar witness must retain selected-root refinement");
        };
        assert!(crate::test_support::real_order(bounds.min().x(), &Real::zero()).is_ge());
        assert!(crate::test_support::real_order(bounds.max().x(), &Real::one()).is_le());
        assert!(
            crate::test_support::real_order(&bounds.min().x().clone().powi_i64(3).unwrap(), &half)
                .is_le()
        );
        assert!(
            crate::test_support::real_order(&bounds.max().x().clone().powi_i64(3).unwrap(), &half)
                .is_ge()
        );
        assert_eq!(bounds.min().y(), &Real::from(-1_i8));
        assert_eq!(bounds.max().y(), &Real::from(-1_i8));
    }
    let zero_denominator = BezierRecursiveQuadraticProjectivePoint2 {
        x: field.constant(Real::one()).unwrap(),
        y: field.constant(Real::zero()).unwrap(),
        denominator: field.constant(Real::zero()).unwrap(),
    };
    assert!(matches!(
        zero_denominator.bounds_refined(0),
        Classification::Uncertain(_)
    ));
}

/// The support center is (1/2,−√3/2) and its radius is 1/2.
/// The selected contact lies strictly between x = 0 and 1 on y = −1.
/// The directed diameter runs inward, so the left probe is on its
/// left. The contact and center boxes must both be available.
#[test]
fn recursive_radial_side_storage() {
    use crate::classify::LineSide::{Left, Right};
    use crate::test_support::decided_ok;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let circle = recursively_line_contact_radial_half(&policy);
        let [start, end] = [
            decided_ok(circle.start_point_evidence(&policy)),
            decided_ok(circle.end_point_evidence(&policy)),
        ]
        .map(|point| {
            let CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(point)) = point else {
                panic!("the diameter endpoints must retain the radial map");
            };
            point
        });
        for (x, side) in [(0, Left), (1, Right)] {
            let probe = CurvePoint2::from(Point2::from_values(x, -1));
            let query =
                || start.common_untranslated_radial_line_oriented_side(&end, &probe, &policy);
            assert_eq!(query().unwrap(), Some(side));
            for skip in 0..4 {
                let result = Point2::refuse_storage(skip, query);
                assert!(
                    matches!(
                        result,
                        Err(CurveError::UncertainFiniteCurveProjection {
                            reason: UncertaintyReason::StorageUnavailable
                        })
                    ),
                    "corner {skip}: {result:?}"
                );
                assert_eq!(query().unwrap(), Some(side));
            }
        }
    }
}
