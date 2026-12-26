//! Vector regression witnesses for exact arithmetic, structural facts and scalar boundaries.
//!
//! The tests distinguish known zero from unknown, consume shared-scale outputs,
//! and compare selected owned layouts. Structural equality assertions are not a
//! universal scalar-value decision; finite float-export checks concern their named
//! fixtures, and inline type sizes do not measure retained expression heap.

/// Shared exact literals, cooperative signal and unresolved-zero fixtures used by these tests.
mod common;

use std::mem::{align_of, size_of};

use common::{abort_signal, frac, r, unknown_zero};
use hyperlattice::{
    Axis2, Problem, RationalStorageClass, Real, RealExactSetDenominatorKind,
    RealExactSetDyadicExponentClass, RealExactSetSignPattern, SharedScaleVec, SignedAxis2,
    SymbolicDependencyMask, UnitVector3, Vector2, Vector3, Vector4, Vector4HomogeneousKind,
    VectorSharedScaleFacts, ZeroKnowledge,
};

/// A small negative sine difference lacks a structural sign. Refinement
/// must preserve its direction, with no component on the other two axes.
#[test]
fn unit_direction_can_refine_after_an_unknown_norm() {
    let source = Vector3::new([unknown_zero(), r(0), r(0)]);
    assert_eq!(source.normalize_checked(), Err(Problem::UnknownZero));
    let unit = UnitVector3::from_direction(&source).unwrap();
    let coordinates = unit.as_vector();
    assert_eq!(
        coordinates[0].refine_sign_until(128),
        Some(hyperlattice::RealSign::Negative)
    );
    assert_eq!(coordinates[1], r(0));
    assert_eq!(coordinates[2], r(0));
}

/// Retry only an unknown structural guard. A proved zero length stops
/// before a second normalization or any alignment operation.
#[cfg(feature = "hyperreal-dispatch-trace")]
#[test]
fn unit_direction_retry_dispatch() {
    use hyperreal::dispatch_trace as trace;
    for (source, retries) in [
        (Vector3::zero(), 0),
        (Vector3::z(), 0),
        (Vector3::new([unknown_zero(), r(0), r(0)]), 1),
    ] {
        trace::reset();
        let result = trace::with_recording(|| UnitVector3::from_direction(&source));
        let counts = trace::take_trace();
        if source == Vector3::zero() {
            assert_eq!(result, Err(Problem::DivideByZero));
        } else {
            assert!(result.is_ok());
        }
        assert_eq!(
            counts.path_count("hyperlattice_vector", "method", "normalize-checked"),
            1
        );
        assert_eq!(
            counts.path_count("hyperlattice_vector", "method", "normalize"),
            retries
        );
    }
}

/// Check exact self-dot and unit normalization of (3,4,0), then ordinary/checked operations with an initially clear signal; this does not test a later cancellation transition.
#[test]
fn vector_dot_and_normalize() {
    let v = Vector3::new([r(3), r(4), r(0)]);
    assert_eq!(v.dot(&v), r(25));

    let normalized = v.normalize().unwrap();
    assert_eq!(normalized.dot(&normalized), Real::one());

    let signal = abort_signal();
    assert_eq!(v.dot_with_abort(&v, &signal), r(25));
    assert_eq!(v.magnitude_with_abort(&signal).unwrap(), r(5));
    assert_eq!(
        v.normalize_checked_with_abort(&signal)
            .unwrap()
            .dot(&normalized),
        Real::one()
    );
}

/// Inspect axis, signed-axis absence, zero masks/counts, dependency and exact-set facts for (5,0) and zero, without treating metadata as a topology predicate.
#[test]
fn vector2_structural_facts_expose_zero_mask_without_topology() {
    let x_axis = Vector2::new([r(5), r(0)]);
    let zero_vector: Vector2 = Vector2::zero();

    let x_axis_facts = x_axis.structural_facts();
    assert_eq!(
        x_axis_facts.component_zero,
        [ZeroKnowledge::NonZero, ZeroKnowledge::Zero]
    );
    assert_eq!(Axis2::X.index(), 0);
    assert_eq!(Axis2::Y.bit(), 0b10);
    assert_eq!(
        x_axis_facts.component_zero(Axis2::X),
        ZeroKnowledge::NonZero
    );
    assert_eq!(x_axis_facts.known_axis, Some(Axis2::X));
    assert_eq!(x_axis_facts.known_signed_axis, None);
    assert!(!x_axis_facts.is_signed_unit_axis());
    assert_eq!(x_axis_facts.known_zero_mask(), 0b10);
    assert_eq!(x_axis_facts.known_nonzero_mask(), 0b01);
    assert_eq!(x_axis_facts.unknown_zero_mask(), 0);
    assert_eq!(x_axis_facts.known_zero_count(), 1);
    assert_eq!(x_axis_facts.known_nonzero_count(), 1);
    assert_eq!(x_axis_facts.unknown_zero_count(), 0);
    assert!(x_axis_facts.symbolic_dependencies.is_empty());
    assert_eq!(
        x_axis_facts.squared_norm_zero_status(),
        ZeroKnowledge::NonZero
    );
    assert!(!x_axis_facts.has_unknown_zero());
    assert!(!x_axis_facts.known_zero);
    assert!(x_axis_facts.exact.is_nonempty_exact_rational());
    assert!(x_axis_facts.exact.has_dyadic_schedule());

    let zero_facts = zero_vector.structural_facts();
    assert_eq!(
        zero_facts.component_zero,
        [ZeroKnowledge::Zero, ZeroKnowledge::Zero]
    );
    assert_eq!(zero_facts.known_axis, None);
    assert_eq!(zero_facts.known_signed_axis, None);
    assert_eq!(zero_facts.known_zero_mask(), 0b11);
    assert_eq!(zero_facts.known_nonzero_mask(), 0);
    assert_eq!(zero_facts.known_zero_count(), 2);
    assert_eq!(zero_facts.squared_norm_zero_status(), ZeroKnowledge::Zero);
    assert!(zero_facts.known_zero);
}

/// Check selected PI/LOG/TRIG family bits on 2D/3D/4D fixtures; the dependency mask is not an expression graph or exhaustive representation test.
#[test]
fn vector_structural_facts_summarize_symbolic_dependencies() {
    let vector2 = Vector2::new([Real::pi(), frac(1, 5) * Real::pi().sin()]);
    let facts2 = vector2.structural_facts();
    assert!(
        facts2
            .symbolic_dependencies
            .contains(SymbolicDependencyMask::PI)
    );
    assert!(
        !facts2
            .symbolic_dependencies
            .contains(SymbolicDependencyMask::LOG)
    );

    let log_two = r(2).ln().unwrap();
    let vector3 = Vector3::new([log_two, Real::zero(), r(7)]);
    let facts3 = vector3.structural_facts();
    assert!(
        facts3
            .symbolic_dependencies
            .contains(SymbolicDependencyMask::LOG)
    );
    assert!(
        !facts3
            .symbolic_dependencies
            .contains(SymbolicDependencyMask::TRIG)
    );

    let trig = (frac(1, 5) * Real::pi()).sin();
    let vector4 = Vector4::new([trig, Real::zero(), r(1), Real::zero()]);
    let facts4 = vector4.structural_facts();
    assert!(
        facts4
            .symbolic_dependencies
            .contains(SymbolicDependencyMask::TRIG)
    );
    assert!(
        facts4
            .symbolic_dependencies
            .contains(SymbolicDependencyMask::PI)
    );
}

/// Require a known nonzero lane to dominate an earlier unknown, while unknown-only and all-zero vectors retain UnknownZero/DivideByZero checked-normalization errors.
#[test]
fn vector_facts_classify_squared_norm_zero_status_without_self_dot() {
    let vector3 = Vector3::new([unknown_zero(), r(4), r(0)]);
    let vector3_facts = vector3.structural_facts();
    assert_eq!(vector3_facts.known_nonzero_count(), 1);
    assert_eq!(vector3_facts.unknown_zero_count(), 1);
    assert_eq!(
        vector3_facts.squared_norm_zero_status(),
        ZeroKnowledge::NonZero
    );
    assert!(vector3.normalize_checked().is_ok());

    let unknown_vector = Vector4::new([unknown_zero(), r(0), r(0), r(0)]);
    let unknown_facts = unknown_vector.structural_facts();
    assert_eq!(
        unknown_facts.squared_norm_zero_status(),
        ZeroKnowledge::Unknown
    );
    assert_eq!(
        unknown_vector.normalize_checked(),
        Err(Problem::UnknownZero)
    );

    let zero_vector = Vector4::zero();
    assert_eq!(
        zero_vector.structural_facts().squared_norm_zero_status(),
        ZeroKnowledge::Zero
    );
    assert_eq!(zero_vector.normalize_checked(), Err(Problem::DivideByZero));
}

/// Certify positive X and negative Y signed unit axes and distinguish the scaled (5,0) axis; this finite selection does not enumerate all four signed axes.
#[test]
fn vector2_structural_facts_certify_signed_unit_axes() {
    let pos_x = Vector2::new([Real::one(), Real::zero()]);
    let neg_y = Vector2::new([Real::zero(), -Real::one()]);
    let scaled_axis = Vector2::new([r(5), Real::zero()]);

    let pos_x_facts = pos_x.structural_facts();
    assert_eq!(pos_x_facts.known_axis, Some(Axis2::X));
    assert_eq!(pos_x_facts.known_signed_axis, Some(SignedAxis2::PosX));
    assert!(pos_x_facts.is_signed_unit_axis());
    assert_eq!(pos_x_facts.known_signed_axis.unwrap().axis(), Axis2::X);
    assert!(!pos_x_facts.known_signed_axis.unwrap().is_negative());
    assert_eq!(
        pos_x_facts.known_signed_axis.unwrap().sign_real(),
        Real::one()
    );

    let neg_y_facts = neg_y.structural_facts();
    assert_eq!(neg_y_facts.known_axis, Some(Axis2::Y));
    assert_eq!(neg_y_facts.known_signed_axis, Some(SignedAxis2::NegY));
    assert_eq!(neg_y_facts.known_signed_axis.unwrap().axis(), Axis2::Y);
    assert!(neg_y_facts.known_signed_axis.unwrap().is_negative());
    assert_eq!(
        neg_y_facts.known_signed_axis.unwrap().sign_real(),
        -Real::one()
    );

    let scaled_facts = scaled_axis.structural_facts();
    assert_eq!(scaled_facts.known_axis, Some(Axis2::X));
    assert_eq!(scaled_facts.known_signed_axis, None);
}

/// Check thirds, signed quarters and an unresolved symbolic lane for exact counts, sign patterns and denominator schedules; quarters explicitly satisfy both dyadic and shared-denominator queries.
#[test]
fn vector_exact_facts_carry_common_scale_without_denominator_access() {
    let vector2 = Vector2::new([frac(1, 3), frac(2, 3)]);
    let vector2_facts = vector2.structural_facts().exact;
    assert!(vector2_facts.is_nonempty_exact_rational());
    assert!(!vector2_facts.has_dyadic_schedule());
    assert!(vector2_facts.has_shared_denominator_schedule());
    assert!(!vector2_facts.has_integer_grid_schedule());
    assert_eq!(vector2_facts.known_positive_count, 2);
    assert_eq!(
        vector2_facts.sign_pattern(),
        RealExactSetSignPattern::AllPositive
    );

    let vector3 = Vector3::new([frac(1, 4), frac(3, 4), frac(-5, 4)]);
    let vector3_facts = vector3.exact_facts();
    assert_eq!(vector3_facts.len, 3);
    assert!(vector3_facts.has_dyadic_schedule());
    assert!(vector3_facts.has_shared_denominator_schedule());
    assert_eq!(vector3_facts.exact_integer_count, 0);
    assert_eq!(
        vector3_facts.sign_pattern(),
        RealExactSetSignPattern::MixedKnown
    );

    let symbolic = Vector4::new([unknown_zero(), r(1), r(2), r(3)]);
    let symbolic_facts = symbolic.exact_facts();
    assert_eq!(symbolic_facts.exact_rational_count, 3);
    assert_eq!(symbolic_facts.exact_integer_count, 3);
    assert_eq!(symbolic_facts.unknown_zero_count, 1);
    assert_eq!(
        symbolic_facts.sign_pattern(),
        RealExactSetSignPattern::Unknown
    );
    assert!(!symbolic_facts.all_exact_rational);
    assert!(!symbolic_facts.has_shared_denominator_schedule());
}

/// Check sparse support/counts and one bits, plus w=1, w=0 and w=-1 classification; a known axis denotes one nonzero coordinate, not necessarily a unit vector.
#[test]
fn vector3_and_vector4_structural_facts_expose_sparse_masks_and_homogeneous_kind() {
    let vector3 = Vector3::new([Real::zero(), r(5), Real::zero()]);
    let facts3 = vector3.structural_facts();
    assert_eq!(
        facts3.component_zero,
        [
            ZeroKnowledge::Zero,
            ZeroKnowledge::NonZero,
            ZeroKnowledge::Zero
        ]
    );
    assert_eq!(facts3.known_zero_mask, 0b101);
    assert_eq!(facts3.known_nonzero_mask, 0b010);
    assert_eq!(facts3.unknown_zero_mask, 0);
    assert_eq!(facts3.one_mask, 0);
    assert_eq!(facts3.known_axis_index, Some(1));
    assert_eq!(facts3.known_zero_count(), 2);
    assert_eq!(facts3.known_nonzero_count(), 1);
    assert_eq!(facts3.unknown_zero_count(), 0);
    assert!(!facts3.known_zero);
    assert!(facts3.exact.has_integer_grid_schedule());

    let point = Vector4::new([r(3), Real::zero(), r(4), Real::one()]);
    let point_facts = point.structural_facts();
    assert_eq!(point_facts.homogeneous, Vector4HomogeneousKind::Point);
    assert_eq!(point_facts.known_zero_mask, 0b0010);
    assert_eq!(point_facts.one_mask, 0b1000);
    assert_eq!(point_facts.known_axis_index, None);
    assert_eq!(point_facts.known_zero_count(), 1);

    let direction = Vector4::new([Real::zero(), Real::one(), Real::zero(), Real::zero()]);
    let direction_facts = direction.structural_facts();
    assert_eq!(
        direction_facts.homogeneous,
        Vector4HomogeneousKind::Direction
    );
    assert_eq!(direction_facts.known_axis_index, Some(1));
    assert_eq!(direction_facts.known_zero_mask, 0b1101);
    assert_eq!(direction_facts.one_mask, 0b0010);

    let negative_weight = Vector4::new([Real::zero(), Real::zero(), Real::zero(), -Real::one()]);
    let negative_facts = negative_weight.structural_facts();
    assert_eq!(negative_facts.homogeneous, Vector4HomogeneousKind::Unknown);
    assert_eq!(negative_facts.known_axis_index, Some(3));
    assert_eq!(negative_facts.one_mask, 0);
}

/// Check borrowed equal-denominator metadata, sign/storage classes and coordinate access for thirds, zero, fifths and quarters; reject mixed denominators and an unresolved symbolic coordinate.
#[test]
fn vector_shared_scale_views_preserve_borrowed_common_scale_facts() {
    let vector2 = Vector2::new([frac(1, 3), frac(2, 3)]);
    let view2 = vector2
        .shared_scale_view()
        .expect("thirds share a denominator");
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
    assert!(!view2.exact.has_integer_grid_schedule());
    assert_eq!(
        view2.exact.sign_pattern(),
        RealExactSetSignPattern::AllPositive
    );
    assert_eq!(view2.known_zero_mask, 0);
    assert_eq!(view2.known_nonzero_mask, 0b11);
    assert_eq!(view2.unknown_zero_mask, 0);
    assert_eq!(view2.known_zero_count(), 0);
    assert_eq!(view2.known_nonzero_count(), 2);
    assert_eq!(view2.unknown_zero_count(), 0);
    let view2_facts = view2.facts();
    assert_eq!(view2_facts.exact, view2.exact);
    assert!(view2_facts.has_shared_denominator_schedule());
    assert!(!view2_facts.has_dyadic_schedule());
    assert!(view2_facts.is_known_dense());
    assert_eq!(view2_facts.known_nonzero_count(), 2);
    assert_eq!(view2.components()[0], &frac(1, 3));

    let zero_vector = Vector2::zero();
    let zero_view = zero_vector
        .shared_scale_view()
        .expect("zero coordinates share the integer denominator");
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

    let vector3 = Vector3::new([frac(1, 5), frac(-2, 5), frac(3, 5)]);
    let view3 = vector3
        .shared_scale_view()
        .expect("fifths share a denominator");
    assert_eq!(view3.known_zero_mask, 0);
    assert_eq!(view3.known_nonzero_mask, 0b111);
    assert_eq!(view3.known_zero_count(), 0);
    assert_eq!(view3.known_nonzero_count(), 3);
    assert_eq!(view3.exact.known_negative_count, 1);
    assert_eq!(
        view3.exact.sign_pattern(),
        RealExactSetSignPattern::MixedKnown
    );
    assert!(view3.is_known_dense());

    let dyadic = Vector3::new([frac(1, 4), frac(-3, 4), frac(5, 4)]);
    let dyadic_view = dyadic
        .shared_scale_view()
        .expect("quarters share a dyadic denominator");
    assert_eq!(
        dyadic_view.exact.max_dyadic_exponent_class,
        Some(RealExactSetDyadicExponentClass::Small)
    );

    let vector4 = Vector4::new([unknown_zero(), frac(1, 7), frac(2, 7), frac(3, 7)]);
    assert!(vector4.shared_scale_view().is_none());

    let mixed_denominators = Vector3::new([frac(1, 2), frac(1, 3), frac(1, 6)]);
    assert!(mixed_denominators.shared_scale_view().is_none());
}

/// Construct owned rational carriers, borrow fact-preserving views, recover exact coordinates, and reject mixed/symbolic inputs; no serialization or fresh-process lifetime test occurs.
#[test]
fn owned_shared_scale_vectors_preserve_common_scale_across_lifetimes() {
    let owned = SharedScaleVec::from_components([frac(1, 9), frac(-2, 9), frac(4, 9)])
        .expect("ninths share a reduced denominator");
    assert_eq!(owned.len(), 3);
    assert!(!owned.is_empty());
    assert_eq!(owned.known_zero_count(), 0);
    assert_eq!(owned.known_nonzero_count(), 3);
    assert_eq!(owned.unknown_zero_count(), 0);
    let owned_facts = owned.facts();
    assert_eq!(owned_facts, owned.as_view().facts());
    assert!(owned_facts.is_known_dense());
    assert_eq!(owned_facts.known_nonzero_count(), 3);
    assert!(owned.facts().exact.has_shared_denominator_schedule());
    assert!(!owned.facts().exact.has_integer_grid_schedule());
    assert_eq!(
        owned.facts().exact.shared_denominator_kind(),
        Some(RealExactSetDenominatorKind::SharedNonDyadic)
    );
    assert_eq!(
        owned.facts().exact.sign_pattern(),
        RealExactSetSignPattern::MixedKnown
    );
    assert_eq!(owned.components()[0], frac(1, 9));

    let view = owned.as_view();
    assert_eq!(view.known_zero_mask, 0);
    assert_eq!(view.known_nonzero_mask, 0b111);
    assert_eq!(view.components()[1], &frac(-2, 9));

    let from_vector = Vector3::new([frac(1, 4), frac(3, 4), frac(-5, 4)])
        .into_shared_scale()
        .expect("quarters share a reduced denominator");
    assert!(from_vector.facts().exact.has_dyadic_schedule());
    assert_eq!(
        from_vector.facts().exact.max_dyadic_exponent_class,
        Some(RealExactSetDyadicExponentClass::Small)
    );
    assert_eq!(
        from_vector.into_components(),
        [frac(1, 4), frac(3, 4), frac(-5, 4)]
    );

    let zero_units = Vector4::new([Real::zero(), Real::one(), -Real::one(), Real::zero()])
        .into_shared_scale()
        .expect("signed unit coordinates are integer-grid shared scale");
    assert!(zero_units.facts().exact.has_integer_grid_schedule());
    assert!(zero_units.facts().exact.has_signed_unit_schedule());
    assert!(zero_units.facts().has_integer_grid_schedule());
    assert!(zero_units.facts().has_signed_unit_schedule());
    assert_eq!(zero_units.facts().known_zero_count(), 2);

    assert!(SharedScaleVec::from_components([frac(1, 2), frac(1, 3)]).is_none());
    assert!(
        Vector4::new([unknown_zero(), frac(1, 7), frac(2, 7), frac(3, 7)])
            .into_shared_scale()
            .is_none()
    );
}

/// Compare current-target inline sizes against one coordinate array plus one fact packet and a hypothetical duplicated layout.
///
/// Allow bounded alignment padding and require at least one exact-set summary's
/// inline savings. This is not a stable ABI, total-heap, allocation or peak-memory
/// measurement; the fixture type is not instantiated.
#[test]
fn owned_shared_scale_vector_retains_one_fact_packet() {
    /// Local size-only comparison type containing both a standalone exact summary and a fact packet that already includes that summary.
    #[allow(dead_code)]
    struct DuplicatedSharedScaleVec<const N: usize> {
        /// Stored coordinates in the hypothetical duplicated layout.
        components: [hyperlattice::Real; N],
        /// Extra exact-set summary whose inline cost the fixture compares.
        exact: hyperlattice::RealExactSetFacts,
        /// Combined fact packet, already containing an exact-set summary.
        facts: VectorSharedScaleFacts<N>,
    }

    let retained_payload =
        size_of::<[hyperlattice::Real; 3]>() + size_of::<VectorSharedScaleFacts<3>>();
    let maximum_alignment_padding = align_of::<VectorSharedScaleFacts<3>>() - 1;

    assert!(
        size_of::<SharedScaleVec<3>>() <= retained_payload + maximum_alignment_padding,
        "owned shared-scale vectors must not duplicate their exact-set summary"
    );
    assert!(
        size_of::<DuplicatedSharedScaleVec<3>>() - size_of::<SharedScaleVec<3>>()
            >= size_of::<hyperlattice::RealExactSetFacts>(),
        "consolidation should save at least one complete exact-set summary"
    );
}

/// Consume owned/borrowed rational carriers in dot and squared norm, with independent -23/60 and 51/36 expectations, zero, and a dyadic comparison to ordinary Vector4 dispatch.
#[test]
fn shared_scale_vectors_use_known_exact_dot_products() {
    let left = SharedScaleVec::from_components([frac(1, 6), frac(-5, 6), frac(5, 6)])
        .expect("sixths share a reduced denominator");
    let right = SharedScaleVec::from_components([frac(7, 10), frac(3, 10), frac(-3, 10)])
        .expect("tenths share a reduced denominator");

    let expected =
        Vector3::new(left.components().clone()).dot(&Vector3::new(right.components().clone()));
    assert_eq!(left.dot(&right), expected);
    assert_eq!(left.as_view().dot(right.as_view()), -frac(23, 60));
    assert_eq!(left.squared_norm(), frac(51, 36));
    assert_eq!(left.as_view().squared_norm(), frac(51, 36));

    let zeros =
        SharedScaleVec::from_components([Real::zero(), Real::zero()]).expect("zero grid is shared");
    assert_eq!(zeros.dot(&zeros), Real::zero());
    assert!(zeros.facts().exact.has_signed_unit_schedule());

    let dyadic_left =
        SharedScaleVec::from_components([frac(1, 8), frac(3, 8), frac(-5, 8), frac(7, 8)])
            .expect("eighths share a dyadic denominator");
    let dyadic_right =
        SharedScaleVec::from_components([frac(3, 8), frac(-5, 8), frac(7, 8), frac(-1, 8)])
            .expect("eighths share a dyadic denominator");
    assert!(dyadic_left.facts().exact.has_dyadic_schedule());
    assert_eq!(
        dyadic_left.dot(&dyadic_right),
        Vector4::new(dyadic_left.components().clone())
            .dot(&Vector4::new(dyadic_right.components().clone()))
    );
}

/// Compare retained/ordinary 2D wedge paths, require the independent 34/135 determinant, and exercise parallel and dyadic operands.
#[test]
fn shared_scale_vectors_use_known_exact_wedge_products() {
    let left = SharedScaleVec::from_components([frac(2, 9), frac(5, 9)])
        .expect("ninths share a reduced denominator");
    let right = SharedScaleVec::from_components([frac(-4, 15), frac(7, 15)])
        .expect("fifteenths share a reduced denominator");

    let expected =
        Vector2::new(left.components().clone()).wedge(&Vector2::new(right.components().clone()));
    assert_eq!(left.wedge(&right), expected);
    assert_eq!(left.as_view().wedge(right.as_view()), frac(34, 135));

    let parallel_left = SharedScaleVec::from_components([frac(3, 11), frac(6, 11)])
        .expect("elevenths share a reduced denominator");
    let parallel_right = SharedScaleVec::from_components([frac(-5, 13), frac(-10, 13)])
        .expect("thirteenths share a reduced denominator");
    assert_eq!(parallel_left.wedge(&parallel_right), Real::zero());

    let dyadic_left = SharedScaleVec::from_components([frac(3, 8), frac(-5, 8)])
        .expect("eighths share a dyadic denominator");
    let dyadic_right = SharedScaleVec::from_components([frac(7, 8), frac(1, 8)])
        .expect("eighths share a dyadic denominator");
    assert!(dyadic_left.facts().exact.has_dyadic_schedule());
    assert_eq!(
        dyadic_left.wedge(&dyadic_right),
        Vector2::new(dyadic_left.components().clone())
            .wedge(&Vector2::new(dyadic_right.components().clone()))
    );
}

/// Compare retained/ordinary 3D cross paths with an independent rational vector, then consume zero and basis-axis cross results in another shared-scale admission.
#[test]
fn shared_scale_vectors_use_known_exact_cross_products() {
    let left = SharedScaleVec::from_components([frac(1, 6), frac(5, 6), frac(-7, 6)])
        .expect("sixths share a reduced denominator");
    let right = SharedScaleVec::from_components([frac(3, 10), frac(-7, 10), frac(9, 10)])
        .expect("tenths share a reduced denominator");

    let expected =
        Vector3::new(left.components().clone()).cross(&Vector3::new(right.components().clone()));
    assert_eq!(left.cross(&right), expected);
    assert_eq!(
        left.as_view().cross(right.as_view()),
        Vector3::new([-frac(1, 15), -frac(1, 2), -frac(11, 30)])
    );

    let parallel_left = SharedScaleVec::from_components([frac(2, 9), frac(4, 9), frac(8, 9)])
        .expect("ninths share a reduced denominator");
    let parallel_right =
        SharedScaleVec::from_components([frac(-3, 11), frac(-6, 11), frac(-12, 11)])
            .expect("elevenths share a reduced denominator");
    assert_eq!(parallel_left.cross(&parallel_right), Vector3::zero());
    assert!(
        parallel_left
            .cross(&parallel_right)
            .into_shared_scale()
            .is_some()
    );

    let axis_left = SharedScaleVec::from_components([Real::one(), Real::zero(), Real::zero()])
        .expect("integer axis vector has shared scale");
    let axis_right = SharedScaleVec::from_components([Real::zero(), Real::one(), Real::zero()])
        .expect("integer axis vector has shared scale");
    let axis_cross = axis_left.cross(&axis_right);
    assert_eq!(
        axis_cross,
        Vector3::new([Real::zero(), Real::zero(), Real::one()])
    );
    assert!(axis_cross.into_shared_scale().is_some());
}

/// Require independently specified integer coordinates after scalar addition and subtraction in Vector4.
#[test]
fn vector_scalar_add_and_subtract_are_componentwise() {
    let vector = Vector4::new([r(1), r(2), r(3), r(4)]);

    assert_eq!(
        vector.clone() + r(10),
        Vector4::new([r(11), r(12), r(13), r(14)])
    );
    assert_eq!(vector - r(1), Vector4::new([r(0), r(1), r(2), r(3)]));
}

/// Check exact ordinary and alternate strings for three simple rational coordinates; the name does not establish forwarding of every outer format flag.
#[test]
fn vector_display_forwards_real_formatting() {
    let vector = Vector3::new([frac(1, 2), r(2), frac(3, 4)]);

    assert_eq!(format!("{vector}"), "[1/2, 2, 3/4]");
    assert_eq!(format!("{vector:#}"), "[0.5, 2, 0.75]");
}

/// Check finite binary64/binary32 ingress and selected export values, rejecting NaN and infinity; these exact fixture round trips do not certify arbitrary lossy export fidelity.
#[test]
fn finite_f64_array_boundary_is_checked_and_lossy_export_is_explicit() {
    let vector = Vector3::try_from_f64_array([3.0, 4.0, 12.0])
        .expect("finite primitive boundary values should lift");

    assert_eq!(vector.dot(&vector), r(169));
    assert_eq!(vector.to_f64_array_lossy(), Some([3.0, 4.0, 12.0]));
    assert!(Vector3::try_from_f64_array([1.0, f64::NAN, 2.0]).is_err());
    assert!(Vector4::try_from_f64_array([1.0, 2.0, f64::INFINITY, 4.0]).is_err());

    let vector = Vector2::try_from_f32_array([1.5, -2.25])
        .expect("finite f32 primitive boundary values should lift");
    assert_eq!(vector.to_f32_array_lossy(), Some([1.5, -2.25]));
    assert!(Vector2::try_from_f32_array([1.0, f32::NAN]).is_err());
}

/// Exercise lerp, unnormalized step, mean and weighted sum on integer fixtures using selected lossy exports; also require None for an empty mean and mismatched weights.
#[test]
fn vector_affine_aggregate_helpers_keep_components_in_hyperreal_space() {
    let origin = Vector3::zero();
    let target = Vector3::new([r(4), r(8), r(12)]);
    let half = frac(1, 2);

    assert_eq!(
        origin.lerp(&target, &half).to_f64_array_lossy(),
        Some([2.0, 4.0, 6.0])
    );
    assert_eq!(
        origin.step(&target, &half).to_f64_array_lossy(),
        Some([2.0, 4.0, 6.0])
    );
    assert_eq!(
        Vector3::mean(&[origin.clone(), target.clone()])
            .unwrap()
            .to_f64_array_lossy(),
        Some([2.0, 4.0, 6.0])
    );
    assert_eq!(
        Vector3::weighted_sum(&[origin, target], &[Real::one(), r(2)])
            .unwrap()
            .to_f64_array_lossy(),
        Some([8.0, 16.0, 24.0])
    );
    assert!(Vector3::mean(&[]).is_none());
    assert!(Vector3::weighted_sum(&[Vector3::zero()], &[]).is_none());
}

/// Require exact basis orthogonality, unit norms and handedness for the X axis, plus parallel/zero DivideByZero cases; no general conditioning or basis-selection search is tested.
#[test]
fn vector3_checked_basis_and_unit_cross_are_owned_lattice_helpers() {
    let x = Vector3::new([Real::one(), Real::zero(), Real::zero()]);
    let y = Vector3::new([Real::zero(), Real::one(), Real::zero()]);
    let z = Vector3::new([Real::zero(), Real::zero(), Real::one()]);

    assert_eq!(x.unit_cross_checked(&y).unwrap(), z);
    assert_eq!(x.unit_cross_checked(&x), Err(Problem::DivideByZero));

    let (u, v) = x.orthonormal_basis_checked().unwrap();
    assert_eq!(u.dot(&x), Real::zero());
    assert_eq!(v.dot(&x), Real::zero());
    assert_eq!(u.dot(&v), Real::zero());
    assert_eq!(u.dot(&u), Real::one());
    assert_eq!(v.dot(&v), Real::one());
    assert_eq!(u.cross(&v), x);
    assert_eq!(
        Vector3::zero().orthonormal_basis_checked(),
        Err(Problem::DivideByZero)
    );
}

/// Require the independently computed exact squared distance six for two rational 3D vectors.
#[test]
fn vector3_squared_distance_stays_in_hyperreal_space() {
    let left = Vector3::new([frac(1, 3), frac(2, 3), r(1)]);
    let right = Vector3::new([frac(4, 3), frac(-1, 3), r(3)]);

    assert_eq!(left.squared_distance(&right), r(6));
}

/// Require DivideByZero for zero normalization and scalar division, and exact halved coordinates for a valid checked divisor.
#[test]
fn checked_vector_operations_reject_zero_divisors() {
    let vector = Vector3::new([r(1), r(2), r(3)]);
    let zero_vector: Vector3 = Vector3::zero();

    assert_eq!(zero_vector.clone().normalize(), Err(Problem::DivideByZero));
    assert_eq!(vector.clone() / Real::zero(), Err(Problem::DivideByZero));
    assert_eq!(zero_vector.normalize_checked(), Err(Problem::DivideByZero));
    assert_eq!(
        vector.clone().div_scalar_checked(Real::zero()),
        Err(Problem::DivideByZero)
    );
    assert_eq!(
        vector.div_scalar_checked(r(2)).unwrap(),
        Vector3::new([frac(1, 2), r(1), frac(3, 2)])
    );
}

/// Require UnknownZero from checked scalar division and checked normalization when only unresolved-zero knowledge is available, including initially clear abort-signal variants.
#[test]
fn checked_vector_operations_reject_unknown_zero_divisors() {
    let vector = Vector3::new([r(1), r(2), r(3)]);
    let signal = abort_signal();

    assert_eq!(
        vector.clone().div_scalar_checked(unknown_zero()),
        Err(Problem::UnknownZero)
    );
    assert_eq!(
        vector.div_scalar_checked_with_abort(unknown_zero(), &signal),
        Err(Problem::UnknownZero)
    );

    let unknown_vector = Vector3::new([unknown_zero(), r(0), r(0)]);
    assert_eq!(
        unknown_vector.normalize_checked_with_abort(&signal),
        Err(Problem::UnknownZero)
    );
}

/// At either nearest-even overflow midpoint, reject the entire array,
/// including after a point-to-vector conversion. One integer step toward
/// zero still rounds to the largest finite magnitude of the target format.
#[test]
fn rational_overflow_rejects_point_and_vector_exports() {
    use hyperlattice::{Point2, Point3};

    let power = |e| r(2).powi_i64(e).unwrap();
    for sign in [-1, 1] {
        for attached in [false, true] {
            let mut tie32 = (power(128) - power(103)) * r(sign);
            let mut tie64 = (power(1024) - power(970)) * r(sign);
            if attached {
                tie32.abort(abort_signal());
                tie64.abort(abort_signal());
            }
            let near32 = Point2::new(&tie32 - r(sign), r(1));
            let near64 = Point3::new(r(1), r(0), &tie64 - r(sign));
            let limit32 = Some([sign as f32 * f32::MAX, 1.0]);
            let limit64 = Some([1.0, 0.0, f64::from(sign) * f64::MAX]);
            assert_eq!(near32.to_f32_array_lossy(), limit32);
            assert_eq!(near32.into_vector().to_f32_array_lossy(), limit32);
            assert_eq!(near64.to_f64_array_lossy(), limit64);
            assert_eq!(near64.into_vector().to_f64_array_lossy(), limit64);

            let overflow32 = Point2::new(tie32, r(1));
            let overflow64 = Point3::new(r(1), r(0), tie64);
            assert_eq!(overflow32.to_f32_array_lossy(), None);
            assert_eq!(overflow32.into_vector().to_f32_array_lossy(), None);
            assert_eq!(overflow64.to_f64_array_lossy(), None);
            assert_eq!(overflow64.into_vector().to_f64_array_lossy(), None);
        }
    }
}

/// A small rational Y and an even less accessible Z can exhaust the X
/// projection on the first call. Refining Z must preserve the rational tangent.
#[test]
fn mixed_basis_keeps_roll_after_refinement() {
    let direction = |x| {
        let tiny = r(2).powi_i64(-1100).unwrap();
        let delta = r(1).sin() - (r(1) + &tiny).sin();
        Vector3::new([x, tiny, delta])
    };
    let normalized = direction(r(1)).normalize_checked().unwrap();
    assert_eq!(
        Vector3::x().cross(&normalized).normalize_checked(),
        Err(Problem::Exhausted)
    );
    let axis = direction(r(1));
    let first = axis.orthonormal_basis_checked().unwrap().0;
    assert_eq!(first[2], r(0));
    assert!(axis[2].refine_sign_until(-1400).is_some());
    assert_eq!(axis.orthonormal_basis_checked().unwrap().0, first);

    // Replacing X with π leaves no two-coordinate rational projection.
    // An exhausted X projection must still permit another exact construction.
    let symbolic = direction(Real::pi());
    let axis = symbolic.normalize_checked().unwrap();
    assert_eq!(
        Vector3::x().cross(&axis).normalize_checked(),
        Err(Problem::Exhausted)
    );
    assert_eq!(
        symbolic.orthonormal_basis_checked().unwrap().0,
        Vector3::y().cross(&axis).normalize_checked().unwrap()
    );
}

/// The positive coordinate seed omitting the symbolic lane gives the
/// signed 3-4-5 tangent for each cyclic permutation with an unresolved lane.
#[test]
fn mixed_basis_orients_the_rational_projection() {
    for (axis, tangent) in [
        (
            [unknown_zero(), r(3), r(4)],
            [r(0), frac(-4, 5), frac(3, 5)],
        ),
        (
            [r(4), unknown_zero(), r(3)],
            [frac(3, 5), r(0), frac(-4, 5)],
        ),
        (
            [r(3), r(4), unknown_zero()],
            [frac(-4, 5), frac(3, 5), r(0)],
        ),
    ] {
        let axis = Vector3::new(axis);
        let (u, v) = axis.orthonormal_basis_checked().unwrap();
        assert_eq!(u, Vector3::new(tangent));
        assert_eq!(v, axis.normalize_checked().unwrap().cross(&u));
    }
}

/// The X candidate remains unresolved before frame selection. The Y
/// projection is still available without requiring either small sign.
#[test]
fn basis_avoids_an_unresolved_projection() {
    let axis = Vector3::new([r(1), unknown_zero(), unknown_zero()]);
    let normalized = axis.normalize_checked().unwrap();
    assert_eq!(
        Vector3::x().cross(&normalized).normalize_checked(),
        Err(Problem::UnknownZero)
    );
    assert_eq!(
        axis.orthonormal_basis_checked().unwrap().0,
        Vector3::y().cross(&normalized).normalize_checked().unwrap()
    );
}

/// Count the failed X projection, ordinary X success and direct rational tangent separately.
#[cfg(feature = "hyperreal-dispatch-trace")]
#[test]
fn basis_dispatch_counts_guard_seed_selection() {
    use hyperreal::dispatch_trace;
    for (axis, crosses, normalizations) in [
        (Vector3::x(), 3, 4),
        (Vector3::z(), 2, 3),
        (Vector3::new([r(3), r(4), unknown_zero()]), 2, 2),
        (Vector3::new([Real::pi(), Real::e(), r(0)]), 2, 2),
        (Vector3::new([Real::e(), Real::pi(), r(0)]), 2, 2),
    ] {
        dispatch_trace::reset();
        dispatch_trace::with_recording(|| axis.orthonormal_basis_checked()).unwrap();
        let trace = dispatch_trace::take_trace();
        for (path, expected) in [
            ("orthonormal-basis-checked", 1),
            ("cross3", crosses),
            ("normalize-checked", normalizations),
        ] {
            assert_eq!(
                trace.path_count("hyperlattice_vector", "method", path),
                expected
            );
        }
    }
}
/// Preserve the same roll for nearly X-aligned named, rational and opaque
/// leading terms, including when only the small terms gain a sign proof.
#[test]
fn symbolic_basis_survives_refinement_in_every_coordinate_order() {
    for leading in [
        Real::pi(),
        r(1),
        r(1).sin(),
        Real::pi() - r(3),
        r(1).cos() + r(1).sin(),
    ] {
        for shift in 0..3 {
            for both_opaque in [false, true] {
                let tiny = r(2).powi_i64(-1100).unwrap();
                let delta = r(1).sin() - (r(1) + &tiny).sin();
                let small = if both_opaque { unknown_zero() } else { tiny };
                let mut coordinates = [leading.clone(), small, delta];
                // Single symbolic directions have their own exact rational projection.
                if !both_opaque && leading.exact_rational_ref().is_some() {
                    continue;
                }
                coordinates.rotate_left(shift);
                let axis = Vector3::new(coordinates);
                let seed = if shift == 0 {
                    Vector3::y()
                } else {
                    Vector3::x()
                };
                for warm in [false, true] {
                    if warm {
                        for value in &axis.0 {
                            assert!(value.refine_sign_until(-1400).is_some());
                        }
                    }
                    let (first, second) = axis.orthonormal_basis_checked().unwrap();
                    let unit = axis.normalize_checked().unwrap();
                    let expected = seed.cross(&unit).normalize_checked().unwrap();
                    assert!(
                        first == expected,
                        "shift {shift}, warm {warm}, both opaque {both_opaque}"
                    );
                    assert!(second == unit.cross(&expected));
                }
            }
        }
    }
}

/// Select Y on strict X dominance even when X cross the direction is
/// already provably nonzero. Mutating the dominant lane must reselect.
/// The 2⁻¹² cases straddle the switch inside the coarse enclosures.
#[test]
fn symbolic_basis_uses_a_well_separated_projection() {
    let mut axis = Vector3::new([Real::pi(), Real::e(), r(0)]);
    // Each candidate is a unit vector perpendicular to the XY plane.
    // Its two zero lanes and the sign of Z identify it uniquely, even
    // when scalar storage does not reduce a quotient to literal ±1.
    let check = |axis: &Vector3, sign| {
        let u = axis.orthonormal_basis_checked().unwrap().0;
        assert_eq!(u[0], r(0));
        assert_eq!(u[1], r(0));
        assert_eq!(u[2].refine_sign_until(-64), Some(sign));
    };
    check(&axis, hyperreal::RealSign::Negative);
    axis.0.swap(0, 1);
    check(&axis, hyperreal::RealSign::Positive);
    axis[0] = Real::pi();
    check(&axis, hyperreal::RealSign::Positive);
    axis[0] = -Real::pi();
    check(&axis, hyperreal::RealSign::Positive);
    let step = frac(1, 4096);
    axis[0] = Real::pi() + &step;
    check(&axis, hyperreal::RealSign::Negative);
    axis[0] = Real::pi() - &step;
    check(&axis, hyperreal::RealSign::Positive);
    axis[0] = -Real::pi() - step;
    check(&axis, hyperreal::RealSign::Positive);
    axis[1] = -Real::e();
    check(&axis, hyperreal::RealSign::Positive);
}

/// Poll every original lane before normalization can discard a signal, and
/// allow retry on the same inputs once cancellation is cleared.
#[test]
fn basis_does_not_publish_a_cancelled_frame() {
    use std::sync::atomic::Ordering;
    for index in 0..3 {
        let mut axis = Vector3::new([Real::pi(), Real::e(), r(0)]);
        let signal = abort_signal();
        axis[index].abort(signal.clone());
        signal.store(true, Ordering::Relaxed);
        assert_eq!(
            axis.orthonormal_basis_checked().err(),
            Some(Problem::Cancelled)
        );
        signal.store(false, Ordering::Relaxed);
        let first = axis.orthonormal_basis_checked().unwrap().0;
        assert_eq!(
            first[2].refine_sign_until(-64),
            Some(hyperreal::RealSign::Negative)
        );
    }
}
