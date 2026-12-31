//! Fixed scalar, determinant, and structural-metadata regression fixtures.
//!
//! Selected scalar controls, lifted queries and triangle regressions require certified
//! answers under both policies. Other fixtures use APPROXIMATE_512. The
//! batch comparison checks complete outcomes, including the escalation stage.
//! Metadata and schedule hints are checked separately from actual dispatch,
//! allocation, performance, or certainty claims.

use hyperlimit::{
    DeterminantScheduleHint, ExactPredicateKernel, Incircle2Evidence, Insphere3Evidence, LineSide,
    Plane3, PlaneSide, Point2, Point3, PredicatePolicy, RationalStorageClass,
    RealExactSetDenominatorKind, RealExactSetDyadicExponentClass, RealExactSetSignPattern, Sign,
    SymbolicDependencyMask, classify_point_line, classify_point_oriented_plane,
    classify_point_plane, classify_real_sign, compare_reals, incircle2, incircle2_evidence,
    incircle2_with_evidence, insphere3, insphere3_evidence, insphere3_with_evidence, orient2,
    orient2_batch, orient3,
};

/// Policy used by these fixtures; permits an approximate terminal without requiring it.
const APPROX: PredicatePolicy = PredicatePolicy::APPROXIMATE_512;

/// Exact scalar carrier used to retain imported binary values and constructed expressions.
type Real = hyperreal::Real;

/// Import the exact binary value of a finite `f64`; panic for NaN or infinity.
fn real(value: f64) -> Real {
    Real::try_from(value).expect("finite test scalar")
}

/// Build a planar point from exact binary imports; panic on any nonfinite coordinate.
fn p2(x: f64, y: f64) -> Point2 {
    Point2::new(real(x), real(y))
}

/// Build a spatial point from exact binary imports; panic on any nonfinite coordinate.
fn p3(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(real(x), real(y), real(z))
}

#[path = "support/certified.rs"]
mod receipt;
use receipt::certified;

/// Construct an exact fraction; panic when the denominator is zero.
fn rational(numerator: i64, denominator: u64) -> Real {
    hyperreal::Rational::fraction(numerator, denominator)
        .expect("valid test rational")
        .into()
}

/// Construct `sin(1)^2 + cos(1)^2 - 1` and require structurally unknown zero status.
///
/// The expression is mathematically zero. Structural uncertainty here does not
/// claim that a later policy-driven predicate cannot prove it.
fn unknown_zero() -> Real {
    let one = Real::from(1);
    let sine = one.clone().sin();
    let cosine = one.cos();
    let value = sine.clone() * sine + cosine.clone() * cosine - Real::from(1);
    assert_eq!(
        value.zero_status(),
        hyperreal::ZeroKnowledge::Unknown,
        "the unknown-zero fixture must remain structurally undecided",
    );
    value
}

/// Check rational signs/order and twice classify `pi - 103993/33102` as positive.
///
/// Require certified decisions for each policy with independently built operands.
#[test]
fn scalar_signs_and_ordering_are_certified_under_both_policies() {
    for policy in [PredicatePolicy::STRICT, APPROX] {
        let near_pi = Real::pi() - rational(103_993, 33_102);
        assert_eq!(
            certified(classify_real_sign(&rational(-7, 3), policy)),
            Sign::Negative
        );
        assert_eq!(
            certified(compare_reals(&rational(2, 3), &rational(5, 7), policy)),
            core::cmp::Ordering::Less
        );
        for _ in 0..2 {
            assert_eq!(
                certified(classify_real_sign(&near_pi, policy)),
                Sign::Positive
            );
        }
    }
}

/// Require `-2*atan(sqrt(2)-2) - pi/8 > 0` with a negative arctangent argument.
#[test]
fn scalar_ordering_accounts_for_inverse_atan_argument_signs() {
    let negative_argument = Real::from(2).sqrt().unwrap() - Real::from(2);
    let eighth_pi = (Real::pi() / Real::from(8)).unwrap();
    let value = Real::from(-2) * negative_argument.atan().unwrap() - eighth_pi;

    assert_eq!(
        compare_reals(&value, &Real::zero(), APPROX).value(),
        Some(core::cmp::Ordering::Greater)
    );
}

/// Require `sqrt(225/8) > 4`, supported by a positive certified interval lower bound.
///
/// The interval request uses precision -128; the comparison assertion itself
/// extracts only the decided ordering.
#[test]
fn scalar_ordering_does_not_treat_scaled_binade_estimates_as_exact() {
    let radius = rational(225, 8).sqrt().unwrap();
    let difference = &radius - &Real::from(4);
    let [lower, _] = difference.certified_rational_interval(-128).unwrap();
    assert!(lower > hyperreal::Rational::zero());

    assert_eq!(
        compare_reals(&radius, &Real::from(4), APPROX).value(),
        Some(core::cmp::Ordering::Greater)
    );
}

/// Compare 17 scalar fixtures pairwise against certified difference intervals.
///
/// Pairs whose interval fails or contains zero are skipped. This checks agreement
/// on separated pairs, not equality coverage, an independent arithmetic kernel,
/// or completion of every pair.
#[test]
fn scalar_comparison_cascade_matches_separated_full_evaluation_corpus() {
    /// Order a difference only when its precision -256 rational enclosure excludes zero.
    ///
    /// Return None on interval failure or zero containment, including exact equality.
    fn evaluated_order(left: &Real, right: &Real) -> Option<core::cmp::Ordering> {
        let difference = left - right;
        let [lower, upper] = difference.certified_rational_interval(-256)?;
        let zero = hyperreal::Rational::zero();
        if upper < zero {
            Some(core::cmp::Ordering::Less)
        } else if lower > zero {
            Some(core::cmp::Ordering::Greater)
        } else {
            None
        }
    }

    let pi = Real::pi();
    let root_two = Real::from(2).sqrt().unwrap();
    let atan_third = rational(1, 3).atan().unwrap();
    let values = [
        Real::zero(),
        Real::one(),
        -Real::one(),
        pi.clone(),
        -pi.clone(),
        Real::e(),
        -Real::e(),
        root_two.clone(),
        -root_two,
        pi.clone() + Real::one(),
        pi.clone() - Real::one(),
        -pi.clone() + Real::one(),
        -pi - Real::one(),
        atan_third.clone(),
        -atan_third,
        rational(225, 8).sqrt().unwrap(),
        Real::from(4),
    ];

    for left in &values {
        for right in &values {
            let Some(expected) = evaluated_order(left, right) else {
                continue;
            };
            assert_eq!(
                compare_reals(left, right, APPROX).value(),
                Some(expected),
                "predicate comparison disagreed with separated full evaluation"
            );
        }
    }
}

/// Check shared-denominator views, masks, storage classes, and schedule metadata.
///
/// Fifths, sevenths, zeros, and eighths exercise admitted views. Mixed denominators
/// and a symbolic coordinate must decline the view. The assertions inspect
/// reported metadata and a borrowed coordinate, not allocation or memory leaks.
#[test]
fn point_shared_scale_views_preserve_coordinate_facts_without_storage_leaks() {
    let point2 = Point2::new(rational(1, 5), rational(-2, 5));
    let view2 = point2
        .shared_scale_view()
        .expect("fifths should share a denominator");
    assert_eq!(view2.len(), 2);
    assert!(!view2.is_empty());
    assert_eq!(view2.exact.len, 2);
    assert!(view2.exact.has_shared_denominator_schedule());
    assert_eq!(
        view2.exact.shared_denominator_kind(),
        Some(RealExactSetDenominatorKind::SharedNonDyadic)
    );
    assert_eq!(
        view2.exact.max_rational_storage,
        Some(RationalStorageClass::WordSized)
    );
    assert_eq!(view2.exact.max_dyadic_exponent_class, None);
    assert_eq!(view2.exact.exact_integer_count, 0);
    assert!(!view2.exact.has_integer_grid_schedule());
    assert_eq!(view2.exact.known_positive_count, 1);
    assert_eq!(view2.exact.known_negative_count, 1);
    assert_eq!(
        view2.exact.sign_pattern(),
        RealExactSetSignPattern::MixedKnown
    );
    assert_eq!(view2.known_zero_mask, 0);
    assert_eq!(view2.known_nonzero_mask, 0b11);
    assert_eq!(view2.unknown_zero_mask, 0);
    assert_eq!(view2.known_zero_count(), 0);
    assert_eq!(view2.known_nonzero_count(), 2);
    assert_eq!(view2.unknown_zero_count(), 0);
    assert!(view2.is_known_dense());
    assert_eq!(view2.coordinates()[0], &rational(1, 5));

    let zero = Point2::new(Real::from(0), Real::from(0));
    let zero_view = zero
        .shared_scale_view()
        .expect("integer zeros share a denominator");
    assert_eq!(zero_view.known_zero_mask, 0b11);
    assert_eq!(zero_view.known_nonzero_mask, 0);
    assert_eq!(zero_view.known_zero_count(), 2);
    assert_eq!(zero_view.known_nonzero_count(), 0);
    assert!(zero_view.exact.has_integer_grid_schedule());
    assert!(zero_view.exact.has_signed_unit_schedule());
    assert_eq!(
        zero_view.exact.sign_pattern(),
        RealExactSetSignPattern::AllZero
    );
    assert!(zero_view.is_known_zero());

    let point3 = Point3::new(rational(1, 7), rational(2, 7), rational(3, 7));
    let view3 = point3
        .shared_scale_view()
        .expect("sevenths should share a denominator");
    assert_eq!(view3.known_nonzero_mask, 0b111);
    assert_eq!(view3.known_nonzero_count(), 3);
    assert_eq!(view3.known_zero_count(), 0);
    assert!(view3.exact.has_shared_denominator_schedule());
    assert!(!view3.exact.has_integer_grid_schedule());
    assert_eq!(
        view3.exact.sign_pattern(),
        RealExactSetSignPattern::AllPositive
    );

    let dyadic = Point3::new(rational(1, 8), rational(-3, 8), rational(5, 8));
    let dyadic_view = dyadic
        .shared_scale_view()
        .expect("eighths should share a dyadic denominator");
    assert_eq!(
        dyadic_view.exact.max_dyadic_exponent_class,
        Some(RealExactSetDyadicExponentClass::Small)
    );

    let mixed = Point3::new(rational(1, 2), rational(1, 3), rational(1, 6));
    assert!(mixed.shared_scale_view().is_none());

    let symbolic = Point2::new(Real::pi(), rational(1, 5));
    assert!(symbolic.shared_scale_view().is_none());
}

/// Check zero/unit/axis masks for sparse points and preserve an unknown-zero coordinate.
///
/// The unknown-zero fixture must not be promoted to known sparse support or a
/// shared-denominator schedule merely because its mathematical value is zero.
#[test]
fn point_structural_facts_preserve_sparse_coordinate_metadata() {
    let point2 = Point2::new(Real::from(0), Real::from(1));
    let facts2 = point2.structural_facts();
    assert_eq!(facts2.known_zero_mask, 0b01);
    assert_eq!(facts2.known_nonzero_mask, 0b10);
    assert_eq!(facts2.unknown_zero_mask, 0);
    assert_eq!(facts2.one_mask, 0b10);
    assert_eq!(facts2.known_axis_index, Some(1));
    assert_eq!(facts2.known_zero_count(), 1);
    assert_eq!(facts2.known_nonzero_count(), 1);
    assert_eq!(facts2.unknown_zero_count(), 0);
    assert!(!facts2.has_unknown_zero());
    assert!(facts2.is_one_hot());
    assert!(facts2.has_sparse_support());
    assert!(!facts2.known_zero);
    assert!(facts2.exact.has_integer_grid_schedule());
    assert!(facts2.exact.has_signed_unit_schedule());
    assert!(facts2.symbolic_dependencies.is_empty());

    let point3 = Point3::new(Real::from(0), Real::from(-1), Real::from(0));
    let facts3 = point3.structural_facts();
    assert_eq!(facts3.known_zero_mask, 0b101);
    assert_eq!(facts3.known_nonzero_mask, 0b010);
    assert_eq!(facts3.unknown_zero_mask, 0);
    assert_eq!(facts3.one_mask, 0);
    assert_eq!(facts3.known_axis_index, Some(1));
    assert_eq!(facts3.known_zero_count(), 2);
    assert_eq!(facts3.known_nonzero_count(), 1);
    assert_eq!(facts3.unknown_zero_count(), 0);
    assert!(!facts3.has_unknown_zero());
    assert!(facts3.is_one_hot());
    assert!(facts3.has_sparse_support());
    assert!(!facts3.known_zero);
    assert!(facts3.exact.has_signed_unit_schedule());
    assert!(facts3.symbolic_dependencies.is_empty());

    let symbolic = Point2::new(unknown_zero(), Real::from(0));
    let symbolic_facts = symbolic.structural_facts();
    assert_eq!(symbolic_facts.known_zero_mask, 0b10);
    assert_eq!(symbolic_facts.unknown_zero_mask, 0b01);
    assert_eq!(symbolic_facts.known_axis_index, None);
    assert!(symbolic_facts.has_unknown_zero());
    assert!(!symbolic_facts.is_one_hot());
    assert!(!symbolic_facts.has_sparse_support());
    assert!(!symbolic_facts.exact.has_shared_denominator_schedule());
}

/// Check selected PI/LOG/TRIG/EXP dependency flags for two symbolic points.
///
/// The assertions cover specified presence/absence bits rather than equality of
/// the complete dependency mask.
#[test]
fn point_structural_facts_summarize_symbolic_dependencies() {
    let point2 = Point2::new(Real::pi(), Real::from(2).ln().unwrap());
    let facts2 = point2.structural_facts();
    assert!(
        facts2
            .symbolic_dependencies
            .contains(SymbolicDependencyMask::PI)
    );
    assert!(
        facts2
            .symbolic_dependencies
            .contains(SymbolicDependencyMask::LOG)
    );
    assert!(
        !facts2
            .symbolic_dependencies
            .contains(SymbolicDependencyMask::TRIG)
    );

    let trig = (rational(1, 5) * Real::pi()).sin();
    let point3 = Point3::new(trig, Real::e(), Real::from(0));
    let facts3 = point3.structural_facts();
    assert!(
        facts3
            .symbolic_dependencies
            .contains(SymbolicDependencyMask::TRIG)
    );
    assert!(
        facts3
            .symbolic_dependencies
            .contains(SymbolicDependencyMask::PI)
    );
    assert!(
        facts3
            .symbolic_dependencies
            .contains(SymbolicDependencyMask::EXP)
    );
}

/// Check local denominator, sparsity, and symbolic metadata in retained predicate evidence.
///
/// Two points can each share a denominator without all fixed coordinates sharing
/// one. Line, incircle, and insphere constructions must retain the checked masks
/// and dependency flags; this fixture does not evaluate their query determinants.
#[test]
fn predicate_facts_preserve_point_local_shared_scales() {
    let a = Point2::new(rational(1, 3), rational(2, 3));
    let b = Point2::new(rational(1, 5), rational(2, 5));
    let orientation = hyperlimit::line2_orientation(&a, &b);
    let facts = orientation.facts();

    assert!(facts.fixed_coordinates_exact_rational);
    assert!(!facts.fixed_coordinates_dyadic);
    assert!(!facts.fixed_coordinates_shared_denominator);
    assert_eq!(facts.fixed_point_shared_scale_mask, 0b11);
    assert_eq!(facts.fixed_point_origin_mask, 0);
    assert_eq!(facts.fixed_point_one_hot_mask, 0);
    assert_eq!(facts.fixed_point_unknown_zero_mask, 0);
    assert_eq!(facts.fixed_point_shared_scale_count(), 2);
    assert_eq!(facts.fixed_point_origin_count(), 0);
    assert_eq!(facts.fixed_point_one_hot_count(), 0);
    assert_eq!(facts.fixed_point_unknown_zero_count(), 0);
    assert!(!facts.has_fixed_point_unknown_zero());
    assert_eq!(facts.fixed_point_sparse_support_mask(), 0);
    assert!(facts.fixed_symbolic_dependencies.is_empty());

    let c = Point2::new(Real::pi(), rational(3, 7));
    let incircle = incircle2_evidence(&a, &b, &c);
    let facts = incircle.facts();
    assert!(!facts.fixed_coordinates_exact_rational);
    assert_eq!(facts.fixed_point_shared_scale_mask, 0b011);
    assert_eq!(facts.fixed_point_unknown_zero_mask, 0);
    assert!(
        facts
            .fixed_symbolic_dependencies
            .contains(SymbolicDependencyMask::PI)
    );
    assert!(
        !facts
            .fixed_symbolic_dependencies
            .contains(SymbolicDependencyMask::LOG)
    );

    let trig = (rational(1, 5) * Real::pi()).sin();
    let symbolic3 = Point3::new(trig, Real::e(), Real::from(0));
    let origin3_symbolic = Point3::new(Real::from(0), Real::from(0), Real::from(0));
    let x_axis3_symbolic = Point3::new(Real::from(1), Real::from(0), Real::from(0));
    let y_axis3_symbolic = Point3::new(Real::from(0), Real::from(1), Real::from(0));
    let symbolic_insphere = insphere3_evidence(
        &origin3_symbolic,
        &x_axis3_symbolic,
        &y_axis3_symbolic,
        &symbolic3,
    );
    let facts = symbolic_insphere.facts();
    assert!(
        facts
            .fixed_symbolic_dependencies
            .contains(SymbolicDependencyMask::TRIG)
    );
    assert!(
        facts
            .fixed_symbolic_dependencies
            .contains(SymbolicDependencyMask::PI)
    );
    assert!(
        facts
            .fixed_symbolic_dependencies
            .contains(SymbolicDependencyMask::EXP)
    );

    let origin = Point2::new(Real::from(0), Real::from(0));
    let y_axis = Point2::new(Real::from(0), Real::from(5));
    let unknown = Point2::new(unknown_zero(), Real::from(0));
    let evidence = incircle2_evidence(&origin, &y_axis, &unknown);
    let facts = evidence.facts();
    assert_eq!(facts.fixed_point_origin_mask, 0b001);
    assert_eq!(facts.fixed_point_one_hot_mask, 0b010);
    assert_eq!(facts.fixed_point_unknown_zero_mask, 0b100);
    assert_eq!(facts.fixed_point_origin_count(), 1);
    assert_eq!(facts.fixed_point_one_hot_count(), 1);
    assert_eq!(facts.fixed_point_unknown_zero_count(), 1);
    assert!(facts.has_fixed_point_unknown_zero());
    assert_eq!(facts.fixed_point_sparse_support_mask(), 0b011);

    let origin3 = Point3::new(Real::from(0), Real::from(0), Real::from(0));
    let x_axis3 = Point3::new(Real::from(7), Real::from(0), Real::from(0));
    let y_axis3 = Point3::new(Real::from(0), Real::from(-1), Real::from(0));
    let unknown3 = Point3::new(Real::from(0), unknown_zero(), Real::from(0));
    let evidence = insphere3_evidence(&origin3, &x_axis3, &y_axis3, &unknown3);
    let facts = evidence.facts();
    assert_eq!(facts.fixed_point_origin_mask, 0b0001);
    assert_eq!(facts.fixed_point_one_hot_mask, 0b0110);
    assert_eq!(facts.fixed_point_unknown_zero_mask, 0b1000);
    assert_eq!(facts.fixed_point_origin_count(), 1);
    assert_eq!(facts.fixed_point_one_hot_count(), 2);
    assert_eq!(facts.fixed_point_unknown_zero_count(), 1);
    assert_eq!(facts.fixed_point_sparse_support_mask(), 0b0111);
}

/// Check sparse, shared-denominator, dyadic, rational, and generic schedule candidates.
///
/// Each fixture checks the advisory enum and its kernel/count payload where
/// present. No predicate execution or dispatch-trace count is asserted.
#[test]
fn predicate_facts_select_advisory_determinant_schedule_hints() {
    let origin = Point2::new(Real::from(0), Real::from(0));
    let axis = Point2::new(Real::from(3), Real::from(0));
    let sparse = hyperlimit::line2_orientation(&origin, &axis);
    assert_eq!(
        sparse.facts().determinant_schedule_hint(),
        DeterminantScheduleHint::SparseSupportCandidate {
            kernel: ExactPredicateKernel::Orient2RationalDet2,
            fixed_sparse_points: 2,
        }
    );

    let fifth_a = Point2::new(rational(1, 5), rational(2, 5));
    let fifth_b = Point2::new(rational(3, 5), rational(4, 5));
    let shared = hyperlimit::line2_orientation(&fifth_a, &fifth_b);
    assert_eq!(
        shared.facts().determinant_schedule_hint(),
        DeterminantScheduleHint::SharedDenominatorCandidate {
            kernel: ExactPredicateKernel::Orient2RationalDet2,
        }
    );

    let dyadic_a = Point2::new(rational(1, 2), rational(1, 4));
    let dyadic_b = Point2::new(rational(3, 8), rational(5, 16));
    let dyadic = hyperlimit::line2_orientation(&dyadic_a, &dyadic_b);
    assert_eq!(
        dyadic.facts().determinant_schedule_hint(),
        DeterminantScheduleHint::DyadicCandidate {
            kernel: ExactPredicateKernel::Orient2RationalDet2,
        }
    );

    let mixed_a = Point2::new(rational(1, 3), rational(2, 5));
    let mixed_b = Point2::new(rational(3, 7), rational(4, 11));
    let exact = hyperlimit::line2_orientation(&mixed_a, &mixed_b);
    assert_eq!(
        exact.facts().determinant_schedule_hint(),
        DeterminantScheduleHint::ExactRationalKernel {
            kernel: ExactPredicateKernel::Orient2RationalDet2,
        }
    );

    let symbolic = Point2::new(Real::pi(), rational(1, 7));
    let fallback = hyperlimit::line2_orientation(&mixed_a, &symbolic);
    assert_eq!(
        fallback.facts().determinant_schedule_hint(),
        DeterminantScheduleHint::GenericRealFallback
    );
}

/// Check signs above, below, and on an x-axis base, including a positive subnormal height.
#[test]
fn orient2d_handles_exact_degenerate_and_near_degenerate_cases() {
    let a = p2(0.0, 0.0);
    let b = p2(1.0, 0.0);

    assert_eq!(
        certified(orient2(&a, &b, &p2(0.0, 1.0), APPROX)),
        Sign::Positive
    );
    assert_eq!(
        certified(orient2(&a, &b, &p2(0.0, -1.0), APPROX)),
        Sign::Negative
    );
    assert_eq!(
        certified(orient2(&a, &b, &p2(0.5, 0.0), APPROX)),
        Sign::Zero
    );
    assert_eq!(
        certified(orient2(
            &a,
            &b,
            &Point2::new(real(0.5), real(f64::from_bits(1))),
            APPROX
        )),
        Sign::Positive
    );
}

/// Check cyclic vertex invariance, odd vertex-swap reversal, and the Left line-side label.
///
/// The permutations reorder points, not the x/y coordinate axes.
#[test]
fn orientation_sign_changes_under_coordinate_permutation() {
    let a = p2(-3.0, 2.0);
    let b = p2(5.0, -7.0);
    let c = p2(11.0, 13.0);

    assert_eq!(
        certified(orient2(&a, &b, &c, APPROX)),
        certified(orient2(&b, &c, &a, APPROX))
    );
    assert_eq!(
        certified(orient2(&a, &b, &c, APPROX)).reversed(),
        certified(orient2(&a, &c, &b, APPROX))
    );
    assert_eq!(
        certified(classify_point_line(&a, &b, &c, APPROX)),
        LineSide::Left
    );
}

/// Compare complete batch/scalar outcomes for near-collinear, collapsed, and tiny rows.
///
/// The `1e150 + 1` expressions round to `1e150` before import, so that row has
/// identical points. Agreement does not supply an independent determinant oracle.
#[test]
fn batch_predicates_match_scalar_predicates_on_hostile_rows() {
    let cases = vec![
        (p2(0.0, 0.0), p2(1.0, 1.0), p2(0.5, 0.5 + 1.0e-15)),
        (
            p2(1.0e150, 1.0e150),
            p2(1.0e150 + 1.0, 1.0e150),
            p2(1.0e150, 1.0e150 + 1.0),
        ),
        (p2(-1.0e-150, 0.0), p2(0.0, 1.0e-150), p2(1.0e-150, 0.0)),
    ];

    assert_eq!(
        orient2_batch(&cases, APPROX),
        cases
            .iter()
            .map(|(a, b, c)| orient2(a, b, c, APPROX))
            .collect::<Vec<_>>()
    );
}

/// Check signed z-side and coplanar orientation, then two plane-classification conventions.
///
/// The xy triangle gives negative orient3 above it and positive below. The
/// coefficient-plane control uses z = 2 and a point at z = 3.
#[test]
fn orient3d_and_plane_classification_agree_on_sides_and_degeneracy() {
    let a = p3(0.0, 0.0, 0.0);
    let b = p3(1.0, 0.0, 0.0);
    let c = p3(0.0, 1.0, 0.0);

    assert_eq!(
        certified(orient3(&a, &b, &c, &p3(0.0, 0.0, 1.0), APPROX)),
        Sign::Negative
    );
    assert_eq!(
        certified(orient3(&a, &b, &c, &p3(0.0, 0.0, -1.0), APPROX)),
        Sign::Positive
    );
    assert_eq!(
        certified(orient3(&a, &b, &c, &p3(0.25, 0.25, 0.0), APPROX)),
        Sign::Zero
    );

    assert_eq!(
        certified(classify_point_oriented_plane(
            &a,
            &b,
            &c,
            &p3(0.0, 0.0, 1.0),
            APPROX
        )),
        PlaneSide::Below
    );
    assert_eq!(
        certified(classify_point_plane(
            &p3(0.0, 0.0, 3.0),
            &Plane3::new(p3(0.0, 0.0, 1.0), real(-2.0)),
            APPROX
        )),
        PlaneSide::Above
    );
}

/// Require positive/negative/zero signs at the center, exterior, and boundary of a unit circle.
#[test]
fn incircle_detects_inside_outside_and_on_circle_cases() {
    let a = p2(1.0, 0.0);
    let b = p2(0.0, 1.0);
    let c = p2(-1.0, 0.0);

    assert_eq!(
        certified(incircle2(&a, &b, &c, &p2(0.0, 0.0), APPROX)),
        Sign::Positive
    );
    assert_eq!(
        certified(incircle2(&a, &b, &c, &p2(0.0, 2.0), APPROX)),
        Sign::Negative
    );
    assert_eq!(
        certified(incircle2(&a, &b, &c, &p2(0.0, -1.0), APPROX)),
        Sign::Zero
    );
}

/// The center of the circle through (0,0), (2,0), (0,2) has positive sign.
/// Swapping the last two rows reverses it. Collapsing the last row onto the
/// first makes every determinant zero, leaving an owned copy unaffected.
#[test]
fn retained_circle_preserves_site_order_across_edits() {
    let [a, b, mut c, p] = [p2(0., 0.), p2(2., 0.), p2(0., 2.), p2(1., 1.)];
    let original = Incircle2Evidence::from([a.clone(), b.clone(), c.clone()]);
    let swapped = incircle2_evidence(&a, &c, &b);
    assert_eq!(swapped.sites(), [&a, &c, &b]);
    for policy in [PredicatePolicy::STRICT, APPROX] {
        assert_eq!(certified(incircle2(&a, &c, &b, &p, policy)), Sign::Negative);
        assert_eq!(
            certified(incircle2_with_evidence(&swapped, &p, policy)),
            Sign::Negative
        );
    }
    c.y = Real::zero();
    let collapsed = incircle2_evidence(&a, &b, &c);
    assert_eq!(original.sites()[2].y, Real::from(2));
    for policy in [PredicatePolicy::STRICT, APPROX] {
        assert_eq!(
            certified(incircle2_with_evidence(&original, &p, policy)),
            Sign::Positive
        );
        assert_eq!(
            certified(incircle2_with_evidence(&collapsed, &p, policy)),
            Sign::Zero
        );
    }
}

/// The origin and the three positive axis sites have negative orientation.
/// Swapping b and c reverses the center sign. Replacing d with a makes
/// the lifted determinant identically zero without changing the owned tuple.
#[test]
fn retained_sphere_preserves_site_order_across_edits() {
    let [a, b, c, mut d, p] = [
        p3(0., 0., 0.),
        p3(2., 0., 0.),
        p3(0., 2., 0.),
        p3(0., 0., 2.),
        p3(1., 1., 1.),
    ];
    let original = Insphere3Evidence::from([a.clone(), b.clone(), c.clone(), d.clone()]);
    let swapped = insphere3_evidence(&a, &c, &b, &d);
    assert_eq!(swapped.sites(), [&a, &c, &b, &d]);
    for policy in [PredicatePolicy::STRICT, APPROX] {
        assert_eq!(
            certified(insphere3(&a, &c, &b, &d, &p, policy)),
            Sign::Positive
        );
        assert_eq!(
            certified(insphere3_with_evidence(&swapped, &p, policy)),
            Sign::Positive
        );
    }
    d.z = Real::zero();
    let collapsed = insphere3_evidence(&a, &b, &c, &d);
    assert_eq!(original.sites()[3].z, Real::from(2));
    for policy in [PredicatePolicy::STRICT, APPROX] {
        assert_eq!(
            certified(insphere3_with_evidence(&original, &p, policy)),
            Sign::Negative
        );
        assert_eq!(
            certified(insphere3_with_evidence(&collapsed, &p, policy)),
            Sign::Zero
        );
    }
}

/// An old or forged structural zero must not erase the strict interior.
/// A hint for a nondegenerate triangle cannot hide a later collapse either.
#[test]
fn stale_triangle_facts_require_a_current_proof() {
    use hyperlimit::{
        TriangleLocation, classify_point_triangle, classify_point_triangle_with_facts,
        triangle2_facts,
    };
    let [a, b, c, q] = [p2(0., 0.), p2(4., 0.), p2(0., 4.), p2(1., 1.)];
    let collapsed = triangle2_facts(&a, &b, &a);
    let live = triangle2_facts(&a, &b, &c);
    let mut forged = live;
    forged.known_degenerate = Some(true);
    for policy in [PredicatePolicy::STRICT, APPROX] {
        assert_eq!(
            certified(classify_point_triangle(&a, &b, &c, &q, policy)),
            TriangleLocation::Inside
        );
        for facts in [collapsed, forged] {
            assert_eq!(
                certified(classify_point_triangle_with_facts(
                    &a, &b, &c, &q, facts, policy
                )),
                TriangleLocation::Inside
            );
        }
        assert_eq!(
            certified(classify_point_triangle_with_facts(
                &a, &b, &a, &q, live, policy
            )),
            TriangleLocation::Degenerate
        );
    }
}

/// The right triangle contains (1,1) in either winding. Reversing the
/// winding reverses the turn and the spatial normal. Rebuild after an edit.
#[test]
fn retained_triangle_orientation_tracks_vertex_order() {
    use hyperlimit::{
        Triangle3Location, TriangleLocation, classify_point_triangle,
        classify_point_triangle_with_orientation, classify_point_triangle3,
        classify_point_triangle3_with_orientation, triangle2_orientation, triangle3_orientation,
    };
    let [a, b, mut c, x] = [p2(0., 0.), p2(4., 0.), p2(0., 4.), p2(1., 1.)];
    let [p, q, mut r, y] = [
        p3(0., 0., 0.),
        p3(4., 0., 0.),
        p3(0., 4., 0.),
        p3(1., 1., 0.),
    ];
    for build in [PredicatePolicy::STRICT, APPROX] {
        for (b, c, q, r, sign) in [
            (&b, &c, &q, &r, Sign::Positive),
            (&c, &b, &r, &q, Sign::Negative),
        ] {
            let planar = triangle2_orientation(&a, b, c, build);
            let spatial = triangle3_orientation(&p, q, r, build);
            assert_eq!(certified(planar.turn()), sign);
            assert_eq!(
                certified(spatial.normal_signs()),
                [Sign::Zero, Sign::Zero, sign]
            );
            for policy in [PredicatePolicy::STRICT, APPROX] {
                assert_eq!(
                    certified(classify_point_triangle(&a, b, c, &x, policy)),
                    TriangleLocation::Inside
                );
                assert_eq!(
                    certified(classify_point_triangle3(&p, q, r, &y, policy)),
                    Triangle3Location::Inside
                );
                assert_eq!(
                    certified(classify_point_triangle_with_orientation(
                        &planar, &x, policy
                    )),
                    TriangleLocation::Inside
                );
                assert_eq!(
                    certified(classify_point_triangle3_with_orientation(
                        &spatial, &y, policy
                    )),
                    Triangle3Location::Inside
                );
            }
        }
    }
    c.y = Real::zero();
    r.y = Real::zero();
    for policy in [PredicatePolicy::STRICT, APPROX] {
        let planar = triangle2_orientation(&a, &b, &c, policy);
        let spatial = triangle3_orientation(&p, &q, &r, policy);
        assert_eq!(
            certified(classify_point_triangle_with_orientation(
                &planar, &x, policy
            )),
            TriangleLocation::Degenerate
        );
        assert_eq!(
            certified(classify_point_triangle3_with_orientation(
                &spatial, &y, policy
            )),
            Triangle3Location::Degenerate
        );
    }
}

/// For z = 0 and z = x + 2 the vertical segment starts one unit
/// below the surface and ends two above. The oriented plane values
/// are 16 and -32 in forward winding. Both the outer and nested
/// reports must replay on the original sources.
#[test]
fn retained_triangle_crossing_replays_the_ordered_plane() {
    use hyperlimit::{SegmentTriangleIntersection, classify_segment_triangle3_intersection_report};
    for (z, slope) in [(0., 0.), (2., 1.)] {
        let a = p3(0., 0., z);
        let b = p3(4., 0., z + 4. * slope);
        let c = p3(0., 4., z);
        let h = z + slope;
        let p = p3(1., 1., h - 1.);
        let q = p3(1., 1., h + 2.);
        for (b, c, factor) in [(&b, &c, 1), (&c, &b, -1)] {
            for (p, q, first, last, t) in [(&p, &q, 16, -32, 1), (&q, &p, -32, 16, 2)] {
                for policy in [PredicatePolicy::STRICT, APPROX] {
                    let report = certified(classify_segment_triangle3_intersection_report(
                        p, q, &a, b, c, policy,
                    ))
                    .unwrap();
                    assert_eq!(report.relation, SegmentTriangleIntersection::Proper);
                    let event = &report.plane_event;
                    assert_eq!(
                        event.endpoint_sides.map(certified),
                        [first, last].map(|value| if value * factor > 0 {
                            PlaneSide::Above
                        } else {
                            PlaneSide::Below
                        })
                    );
                    assert_eq!(event.point.as_ref(), Some(&p3(1., 1., h)));
                    assert_eq!(event.parameter.as_ref(), Some(&rational(t, 3)));
                    let ratio = event.parameter_ratio.as_ref().unwrap();
                    assert_eq!(ratio.numerator, Real::from(first * factor));
                    assert_eq!(ratio.denominator, Real::from((first - last) * factor));
                    assert_eq!(
                        certified(report.validate_against_sources(p, q, &a, b, c, policy)),
                        Ok(())
                    );
                    assert_eq!(
                        certified(event.validate_against_sources(&a, b, c, p, q, policy)),
                        Ok(())
                    );
                }
            }
        }
    }
}

/// Count the three planar edges, spatial signs and plane event replay
/// separately from orientation preparation under both policies.
#[cfg(feature = "dispatch-trace")]
#[test]
fn retained_triangle_query_dispatch() {
    use hyperlimit::*;
    use hyperreal::dispatch_trace;
    let [a, b, c, x] = [p2(0., 0.), p2(4., 0.), p2(0., 4.), p2(1., 1.)];
    let [p, q, r, y] = [
        p3(0., 0., 0.),
        p3(4., 0., 0.),
        p3(0., 4., 0.),
        p3(1., 1., 0.),
    ];
    let collapse = triangle2_facts(&a, &b, &a);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let planar = triangle2_orientation(&a, &b, &c, policy);
        let spatial = triangle3_orientation(&p, &q, &r, policy);
        dispatch_trace::reset();
        let inside = dispatch_trace::with_recording(|| {
            classify_point_triangle_with_orientation(&planar, &x, policy)
        });
        assert_eq!(certified(inside), TriangleLocation::Inside);
        let trace = dispatch_trace::take_trace();
        assert_eq!(
            trace.path_count("hyperlimit", "orient2d", "certified-real-det2-filter"),
            3
        );
        assert_eq!(trace.layer_count("hyperlimit"), 3);
        let inside = dispatch_trace::with_recording(|| {
            classify_point_triangle3_with_orientation(&spatial, &y, policy)
        });
        assert_eq!(certified(inside), Triangle3Location::Inside);
        let trace = dispatch_trace::take_trace();
        assert_eq!(
            trace.path_count("hyperlimit", "orient3d", "exact-word-rational-det3-filter"),
            1
        );
        assert_eq!(trace.path_count("hyperlimit", "real_op", "add-ref"), 6);
        assert_eq!(trace.path_count("hyperlimit", "real_op", "mul-ref"), 27);
        assert_eq!(trace.path_count("hyperlimit", "real_op", "sub-ref"), 27);
        assert_eq!(
            trace.path_count(
                "hyperlimit",
                "resolve_real_sign_direct",
                "structural-real-facts"
            ),
            3
        );
        assert_eq!(trace.layer_count("hyperlimit"), 64);
        let stale = dispatch_trace::with_recording(|| {
            classify_point_triangle_with_facts(&a, &b, &c, &x, collapse, policy)
        });
        assert_eq!(certified(stale), TriangleLocation::Inside);
        let trace = dispatch_trace::take_trace();
        assert_eq!(
            trace.path_count("hyperlimit", "geometry_facts", "point2-displacement"),
            3
        );
        assert_eq!(
            trace.path_count("hyperlimit", "geometry_facts", "triangle2"),
            1
        );
        assert_eq!(
            trace.path_count("hyperlimit", "orient2d", "certified-real-det2-filter"),
            4
        );
        assert_eq!(trace.path_count("hyperlimit", "real_op", "sub-ref"), 6);
        assert_eq!(trace.layer_count("hyperlimit"), 14);
        let hit = dispatch_trace::with_recording(|| {
            classify_segment_triangle3_intersection_report(
                &p3(1., 1., -1.),
                &p3(1., 1., 2.),
                &p,
                &q,
                &r,
                policy,
            )
        });
        let hit = certified(hit).unwrap();
        assert_eq!(hit.relation, SegmentTriangleIntersection::Proper);
        let trace = dispatch_trace::take_trace();
        assert_eq!(
            trace.path_count("hyperlimit", "orient3d", "certified-real-det3-filter"),
            2
        );
        assert_eq!(
            trace.path_count("hyperlimit", "orient3d", "exact-word-rational-det3-filter"),
            1
        );
        assert_eq!(trace.path_count("hyperlimit", "real_op", "add-ref"), 6);
        assert_eq!(trace.path_count("hyperlimit", "real_op", "mul-ref"), 27);
        assert_eq!(trace.path_count("hyperlimit", "real_op", "sub-ref"), 40);
        assert_eq!(
            trace.path_count(
                "hyperlimit",
                "resolve_real_sign_direct",
                "structural-real-facts"
            ),
            7
        );
        assert_eq!(
            trace.path_count(
                "hyperlimit",
                "segment_triangle3_report",
                "plane-event-replay"
            ),
            1
        );
        assert_eq!(trace.layer_count("hyperlimit"), 84);

        let event = dispatch_trace::with_recording(|| {
            intersect_segment_with_oriented_plane(
                &p,
                &q,
                &r,
                &p3(1., 1., -1.),
                &p3(1., 1., 2.),
                policy,
            )
        });
        assert_eq!(event, hit.plane_event);
        let trace = dispatch_trace::take_trace();
        assert_eq!(
            trace.path_count("hyperlimit", "orient3d", "certified-real-det3-filter"),
            2
        );
        assert_eq!(trace.path_count("hyperlimit", "real_op", "sub-ref"), 7);
        assert_eq!(
            trace.path_count(
                "hyperlimit",
                "resolve_real_sign_direct",
                "structural-real-facts"
            ),
            1
        );
        assert_eq!(trace.layer_count("hyperlimit"), 10);
    }
}

/// Same-side values have a supporting-line root outside the closed segment.
/// Reversing both terms preserves a quotient but contradicts its first side.
#[test]
fn segment_plane_values_bind_sides_and_ratio_orientation() {
    use hyperlimit::{
        SegmentPlaneRelation, SegmentPlaneValidationError, interpolate_plane_root,
        intersect_segment_with_plane_values,
    };
    let (p, q) = (p3(0., 0., 1.), p3(0., 0., 2.));
    for policy in [PredicatePolicy::STRICT, APPROX] {
        let event = intersect_segment_with_plane_values(&p.z, &q.z, &p, &q, policy);
        assert_eq!(
            certified(event.relation),
            Ok(SegmentPlaneRelation::Disjoint)
        );
        assert_eq!(event.endpoint_sides.map(certified), [PlaneSide::Above; 2]);
        assert_eq!((event.parameter, event.point), (None, None));
        let (t, _, point) = certified(interpolate_plane_root(&p.z, &q.z, &p, &q, policy)).unwrap();
        assert_eq!((t, point), (real(-1.), p3(0., 0., 0.)));
        let r = p3(0., 0., -1.);
        let mut crossing = intersect_segment_with_plane_values(&p.z, &r.z, &p, &r, policy);
        assert_eq!(certified(crossing.validate(policy)), Ok(()));
        let ratio = crossing.parameter_ratio.as_mut().unwrap();
        ratio.numerator = -ratio.numerator.clone();
        ratio.denominator = -ratio.denominator.clone();
        assert_eq!(
            certified(crossing.validate(policy)),
            Err(SegmentPlaneValidationError::ProperCrossingRatioMismatch)
        );
    }
}

/// A positive exponential difference can round to terminal zero. Preserve the
/// strict refusal, the other side, and the qualification of every replay.
#[test]
fn segment_plane_unresolved_replay_and_terminal_contact() {
    use hyperlimit::{
        Certainty, Escalation, PredicateOutcome, SegmentPlaneRelation,
        classify_segment_triangle3_intersection_report, intersect_segment_with_oriented_plane,
        intersect_segment_with_plane,
    };
    let tiny = "1e-2000".parse::<Real>().unwrap();
    let left = (Real::pi() + tiny.clone() + tiny.clone()).exp().unwrap();
    let right = (Real::pi() + tiny).exp().unwrap();
    let p = Point3::new(real(0.), real(0.), left - right);
    let (a, b, c, q) = (
        p3(0., 0., 0.),
        p3(1., 0., 0.),
        p3(0., 1., 0.),
        p3(0., 0., 1.),
    );
    let plane = Plane3::new(q.clone(), Real::zero());
    let strict = PredicatePolicy::STRICT;
    for policy in [strict, APPROX, strict] {
        let event = intersect_segment_with_oriented_plane(&a, &b, &c, &p, &q, policy);
        let direct = intersect_segment_with_plane(&plane, &p, &q, policy);
        let report = classify_segment_triangle3_intersection_report(&p, &q, &a, &b, &c, policy);
        assert_eq!(certified(event.endpoint_sides[1]), PlaneSide::Below);
        assert_eq!(certified(direct.endpoint_sides[1]), PlaneSide::Above);
        let replay = event.validate_against_sources(&a, &b, &c, &p, &q, policy);
        if policy == strict {
            let PredicateOutcome::Unknown { needed, stage } = event.endpoint_sides[0] else {
                panic!("expected unresolved orientation")
            };
            assert_eq!(event.relation, PredicateOutcome::unknown(needed, stage));
            assert_eq!(
                event.validate(policy),
                PredicateOutcome::unknown(needed, stage)
            );
            assert_eq!(replay, PredicateOutcome::unknown(needed, stage));
            assert_eq!(report, PredicateOutcome::unknown(needed, stage));
            assert!(matches!(
                direct.validate(policy),
                PredicateOutcome::Unknown { .. }
            ));
        } else {
            for hit in [&event, &direct] {
                assert_eq!(
                    hit.relation,
                    PredicateOutcome::decided(
                        Ok(SegmentPlaneRelation::EndpointOnPlane),
                        Certainty::Approximate,
                        Escalation::Refined
                    )
                );
                assert_eq!(
                    hit.validate(strict),
                    PredicateOutcome::decided(Ok(()), Certainty::Approximate, Escalation::Refined)
                );
            }
            assert_eq!(
                replay,
                PredicateOutcome::decided(Ok(()), Certainty::Approximate, Escalation::Refined)
            );
            assert!(matches!(
                event.validate_against_sources(&a, &b, &c, &p, &q, strict),
                PredicateOutcome::Unknown { .. }
            ));
            let PredicateOutcome::Decided {
                value: Ok(hit),
                certainty: Certainty::Approximate,
                stage: Escalation::Refined,
            } = report
            else {
                panic!("expected qualified candidate, got {report:?}")
            };
            assert_eq!(hit.plane_event, event);
            assert_eq!(
                hit.validate(strict),
                PredicateOutcome::decided(Ok(()), Certainty::Approximate, Escalation::Refined)
            );
            assert_eq!(
                hit.validate_against_sources(&p, &q, &a, &b, &c, policy),
                PredicateOutcome::decided(Ok(()), Certainty::Approximate, Escalation::Refined)
            );
            assert!(matches!(
                hit.validate_against_sources(&p, &q, &a, &b, &c, strict),
                PredicateOutcome::Unknown { .. }
            ));
        }
    }
    let mut endpoint = intersect_segment_with_plane(&plane, &a, &q, strict);
    endpoint.parameter = Some(p.z);
    assert!(matches!(
        endpoint.validate(strict),
        PredicateOutcome::Unknown { .. }
    ));
    assert_eq!(
        endpoint.validate(APPROX),
        PredicateOutcome::decided(Ok(()), Certainty::Approximate, Escalation::Refined)
    );
}
