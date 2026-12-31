//! Exact arithmetic, support, error and presentation checks across Hyperlattice.
//!
//! Integer and fractional fixtures use exact expectations. For several irrational
//! results we check certified enclosures against independent rational bounds.
//! These checks can detect discrepancies without proving exact symbolic equality.
//! Active flags request cooperative cancellation. Exact arithmetic may complete.
//!
//! The common near-zero sine expression is mathematically nonzero but initially
//! has Unknown cheap zero knowledge. Manually fabricated fact packets test accessors,
//! not consistency with coordinates. No geometry policy or certainty receipt is used.

/// Shared exact literals, initially unknown nonzero expressions, and abort flags.
mod common;

use std::array::from_fn;
use std::sync::atomic::Ordering;

use common::{abort_signal, frac, r, unknown_zero};
use hyperlattice::{
    Axis2, Complex, Displacement2Facts, HomogeneousPoint3, Point2, Point3, PointSharedScaleFacts,
    PointSharedScaleView, Problem, ProductSum2Facts, Rational, Real, SharedScaleVec, SignedAxis2,
    Vector2, Vector3, Vector4, VectorSharedScaleFacts, VectorSharedScaleView, ZeroKnowledge,
    displacement2, displacement2_facts, dot2, orient2_expr, orient2_expr_facts,
    positive_product_sum2, product_sum2_facts, product_term2_facts, signed_product_sum2,
    squared_distance2, squared_norm2, wedge2,
};

/// Change only the final term in a nonempty packet of zeros.
/// Counts include that term even when prefix masks omit it.
fn check_final_term<const N: usize>(packet: &mut ProductSum2Facts<N>) {
    use ZeroKnowledge::{NonZero, Unknown, Zero};
    for status in [Zero, NonZero, Unknown] {
        packet.term_zero[N - 1] = status;
        assert_eq!(packet.term_zero(N - 1), status);
        assert_eq!(packet.known_zero_count(), N - usize::from(status != Zero));
        assert_eq!(packet.known_nonzero_count(), usize::from(status == NonZero));
        assert_eq!(packet.unknown_zero_count(), usize::from(status == Unknown));
        assert_eq!(
            packet.all_terms_known_zero(),
            status == Zero,
            "{N} terms ending in {status:?}"
        );
    }
}

/// Cover vacuous truth and a term outside the 64-bit support mask on every build.
#[test]
fn all_zero_terms_include_the_unmasked_tail() {
    let empty = product_sum2_facts([]);
    assert!(empty.all_terms_known_zero());
    assert_eq!(empty.known_zero_count(), 0);
    assert_eq!(empty.known_nonzero_count(), 0);
    assert_eq!(empty.unknown_zero_count(), 0);
    assert_eq!(empty.known_zero_prefix_mask(), 0);
    assert_eq!(empty.known_nonzero_prefix_mask(), 0);
    assert_eq!(empty.unknown_zero_prefix_mask(), 0);
    let mut packet = ProductSum2Facts::new([ZeroKnowledge::Zero; 65]);
    check_final_term(&mut packet);
    assert_eq!(packet.known_zero_prefix_mask(), u64::MAX);
    assert_eq!(packet.unknown_zero_prefix_mask(), 0);
    assert_eq!(packet.unknown_zero_count(), 1);
}

/// Pass only the box to a worker whose requested stack is smaller
/// than the array. All queries must borrow the existing allocation.
#[test]
fn product_status_queries_borrow_the_packet() {
    let mut packet = Box::new(ProductSum2Facts {
        term_zero: [ZeroKnowledge::Zero; 256 << 10],
    });
    std::thread::Builder::new()
        .stack_size(128 << 10)
        .spawn(move || {
            check_final_term(std::hint::black_box(&mut *packet));
            assert_eq!(packet.known_zero_prefix_mask(), u64::MAX);
            assert_eq!(packet.known_nonzero_prefix_mask(), 0);
            assert_eq!(packet.unknown_zero_prefix_mask(), 0);
        })
        .unwrap()
        .join()
        .unwrap();
}

/// Exercise the first length above u32::MAX. Keep the large stack
/// reservation for by-value construction only. Run all queries on
/// the ordinary test thread after joining the builder.
#[cfg(all(target_pointer_width = "64", not(debug_assertions)))]
#[test]
#[ignore = "requires 4 GiB of heap and over 8 GiB of address space for construction"]
fn all_zero_terms_beyond_u32_count() {
    use ZeroKnowledge::{NonZero, Unknown, Zero};
    /// First term count outside the u32 range.
    const TERMS: usize = u32::MAX as usize + 1;
    let mut packet = std::thread::Builder::new()
        .stack_size(2 * size_of::<ProductSum2Facts<TERMS>>() + (4 << 20))
        .spawn(|| {
            Box::new(ProductSum2Facts {
                term_zero: [Zero; TERMS],
            })
        })
        .expect("reserve the wide-packet stack")
        .join()
        .expect("construct the wide packet");
    check_final_term(std::hint::black_box(&mut *packet));
    packet.term_zero.fill(NonZero);
    assert_eq!(std::hint::black_box(&*packet).known_nonzero_count(), TERMS);
    packet.term_zero.fill(Unknown);
    assert_eq!(std::hint::black_box(&*packet).unknown_zero_count(), TERMS);
}

/// Preserve supplied endpoints even when inverted on two axes. Coincident
/// origin corners are a valid stored pair. No consumer order test runs here.
#[test]
fn raw_box_stores_unsorted_and_coincident_corners() {
    let mins = Point3::new(r(2), r(-1), r(4));
    let maxs = Point3::new(r(1), r(3), r(-3));
    let bounds = hyperlattice::Aabb::new(mins.clone(), maxs.clone());
    assert_eq!(bounds.mins, mins);
    assert_eq!(bounds.maxs, maxs);
    assert_eq!(
        hyperlattice::Aabb::origin(),
        hyperlattice::Aabb::new(Point3::origin(), Point3::origin())
    );
}

/// Cover all 81 four-factor support patterns. The table rows and columns
/// are zero, nonzero and unresolved in that order. Two nonzero products
/// leave cancellation open, even for identical displacements.
#[test]
fn orientation_support_uses_both_factors_of_each_product() {
    use ZeroKnowledge::{NonZero, Unknown, Zero};
    let values = [r(0), r(1), unknown_zero()];
    let product = [
        [Zero; 3],
        [Zero, NonZero, Unknown],
        [Zero, Unknown, Unknown],
    ];
    #[cfg(feature = "hyperreal-dispatch-trace")]
    let recording = {
        hyperreal::dispatch_trace::reset();
        hyperreal::dispatch_trace::recording_scope()
    };

    for pattern in 0..81 {
        let [x, y, u, v] = [1, 3, 9, 27].map(|divisor| pattern / divisor % 3);
        let facts = hyperlattice::Orient2Facts::from_displacements(
            [&values[x], &values[y]],
            [&values[u], &values[v]],
        );
        let terms = [product[x][v], product[y][u]];
        let zero = match terms {
            [Zero, Zero] => Some(true),
            [NonZero, Zero] | [Zero, NonZero] => Some(false),
            _ => None,
        };
        assert_eq!(facts.determinant_terms.term_zero, terms);
        assert_eq!(facts.known_zero(), zero);
        assert_eq!(facts.known_nonzero(), zero.map(|value| !value));
    }

    #[cfg(feature = "hyperreal-dispatch-trace")]
    {
        drop(recording);
        let counts = hyperreal::dispatch_trace::take_trace();
        assert_eq!(counts.operation_count("real", "zero_status"), 81 * 8);
        assert_eq!(
            counts.path_count("real", "zero_status", "scaled-computable"),
            27 * 8
        );
        assert_eq!(
            counts.path_count("hyperlattice_algebra2", "helper", "product-term2-facts"),
            81 * 2
        );
        assert_eq!(
            counts.path_count("hyperlattice_algebra2", "helper", "product-sum2-facts"),
            81
        );
    }
}

/// Only a fresh snapshot can consume the proof learned after refinement.
/// The first product changes from unknown to nonzero. A zero factor
/// decides the second product even before that proof becomes available.
#[test]
fn product_status_snapshot_survives_scalar_refinement() {
    use ZeroKnowledge::{NonZero, Unknown, Zero};
    let value = unknown_zero();
    let (one, zero) = (r(1), r(0));
    let terms = [[&one, &value], [&value, &zero]];
    let before = product_sum2_facts(terms);
    assert_eq!(before.term_zero, [Unknown, Zero]);
    assert_eq!(
        value.refine_sign_until(-128),
        Some(hyperlattice::RealSign::Negative)
    );
    let after = product_sum2_facts(terms);
    assert_eq!(after.term_zero, [NonZero, Zero]);
    assert_eq!(before.term_zero, [Unknown, Zero]);
}

/// Check product/support fact truth tables, truncated masks, and fixed exact 2D expressions.
///
/// A 65-term packet includes two zeros, 62 nonzeros, and one unknown: masks expose
/// only the first 64 entries while counts include entry 64. Axis and zero-displacement
/// fixtures have definite orientation facts; collinear `(1,1)` and `(2,2)` remain
/// unresolved by this support-only query, not mathematically undecidable.
///
/// For points `(1,2)`, `(4,6)`, `(7,3)`, assert displacement `(3,4)`, dot 16, wedge -2,
/// squared norm 5, squared distance 25, and orientation -21. Signed and positive
/// product sums give zero and eight. Both determinant products are nonzero,
/// so their difference remains unresolved by the support query.
#[test]
fn algebra_fact_packets_cover_zero_nonzero_unknown_and_large_masks() {
    let zero = r(0);
    let one = r(1);
    let two = r(2);
    let unknown = unknown_zero();

    let zero_term = product_term2_facts([&zero, &one]);
    assert!(zero_term.known_zero());
    assert!(!zero_term.known_nonzero());
    assert!(!zero_term.unknown_zero());

    let nonzero_term = product_term2_facts([&one, &two]);
    assert!(!nonzero_term.known_zero());
    assert!(nonzero_term.known_nonzero());
    assert!(!nonzero_term.unknown_zero());

    let unknown_term = product_term2_facts([&unknown, &one]);
    assert!(!unknown_term.known_zero());
    assert!(!unknown_term.known_nonzero());
    assert!(unknown_term.unknown_zero());

    let product_facts = product_sum2_facts([[&zero, &two], [&one, &two], [&unknown, &two]]);
    assert_eq!(product_facts.term_zero(0), ZeroKnowledge::Zero);
    assert_eq!(product_facts.term_zero(1), ZeroKnowledge::NonZero);
    assert_eq!(product_facts.term_zero(2), ZeroKnowledge::Unknown);
    assert_eq!(product_facts.known_zero_prefix_mask(), 0b001);
    assert_eq!(product_facts.known_nonzero_prefix_mask(), 0b010);
    assert_eq!(product_facts.unknown_zero_prefix_mask(), 0b100);
    assert_eq!(product_facts.known_zero_count(), 1);
    assert_eq!(product_facts.known_nonzero_count(), 1);
    assert_eq!(product_facts.unknown_zero_count(), 1);
    assert!(!product_facts.all_terms_known_zero());

    let mut statuses = [ZeroKnowledge::NonZero; 65];
    statuses[0] = ZeroKnowledge::Zero;
    statuses[63] = ZeroKnowledge::Unknown;
    statuses[64] = ZeroKnowledge::Zero;
    let large = ProductSum2Facts::new(statuses);
    assert_eq!(large.known_zero_prefix_mask(), 1);
    assert_eq!(
        large.known_nonzero_prefix_mask(),
        u64::MAX ^ 1 ^ (1_u64 << 63)
    );
    assert_eq!(large.unknown_zero_prefix_mask(), 1_u64 << 63);
    assert_eq!(large.known_zero_count(), 2);
    assert_eq!(large.known_nonzero_count(), 62);
    assert_eq!(large.unknown_zero_count(), 1);

    let x_displacement = Displacement2Facts::from_components([&one, &zero]);
    assert_eq!(
        x_displacement.component_zero(Axis2::X),
        ZeroKnowledge::NonZero
    );
    assert_eq!(x_displacement.component_zero(Axis2::Y), ZeroKnowledge::Zero);
    assert_eq!(x_displacement.known_zero_mask(), Axis2::Y.bit());
    assert_eq!(x_displacement.known_nonzero_mask(), Axis2::X.bit());
    assert_eq!(x_displacement.unknown_zero_mask(), 0);
    assert_eq!(x_displacement.known_zero_count(), 1);
    assert_eq!(x_displacement.known_nonzero_count(), 1);
    assert_eq!(x_displacement.unknown_zero_count(), 0);

    let y_displacement = Displacement2Facts::from_components([&zero, &one]);
    assert_eq!(y_displacement.known_nonzero_mask(), Axis2::Y.bit());

    let unknown_displacement = Displacement2Facts::from_components([&unknown, &unknown]);
    assert_eq!(unknown_displacement.unknown_zero_mask(), 0b11);
    assert_eq!(unknown_displacement.unknown_zero_count(), 2);

    let perpendicular =
        hyperlattice::Orient2Facts::from_displacements([&one, &zero], [&zero, &one]);
    assert_eq!(perpendicular.known_zero(), Some(false));
    assert_eq!(perpendicular.known_nonzero(), Some(true));
    assert_eq!(perpendicular.known_axis_pair(), Some((Axis2::X, Axis2::Y)));

    let degenerate = hyperlattice::Orient2Facts::from_displacements([&zero, &zero], [&zero, &zero]);
    assert_eq!(degenerate.known_zero(), Some(true));
    assert_eq!(degenerate.known_nonzero(), Some(false));
    assert_eq!(degenerate.known_axis_pair(), None);

    let unresolved = hyperlattice::Orient2Facts::from_displacements([&one, &one], [&two, &two]);
    assert_eq!(unresolved.known_zero(), None);
    assert_eq!(unresolved.known_nonzero(), None);

    let a = [r(1), r(2)];
    let b = [r(4), r(6)];
    let c = [r(7), r(3)];
    assert_eq!(displacement2([&a[0], &a[1]], [&b[0], &b[1]]), [r(3), r(4)]);
    let delta = displacement2_facts([&a[0], &a[1]], [&b[0], &b[1]]);
    assert_eq!(delta.component_zero, [ZeroKnowledge::NonZero; 2]);
    assert_eq!(delta.known_axis, None);
    assert!(!delta.known_zero);
    let orientation = orient2_expr_facts([&a[0], &a[1]], [&b[0], &b[1]], [&c[0], &c[1]]);
    assert_eq!(orientation.ab, delta);
    assert_eq!(orientation.ac, delta);
    assert_eq!(
        orientation.determinant_terms.term_zero,
        [ZeroKnowledge::NonZero; 2]
    );
    assert_eq!(orientation.known_zero(), None);
    assert_eq!(dot2([&a[0], &a[1]], [&b[0], &b[1]]), r(16));
    assert_eq!(wedge2([&a[0], &a[1]], [&b[0], &b[1]]), r(-2));
    assert_eq!(squared_norm2([&a[0], &a[1]]), r(5));
    assert_eq!(squared_distance2([&a[0], &a[1]], [&b[0], &b[1]]), r(25));
    assert_eq!(
        orient2_expr([&a[0], &a[1]], [&b[0], &b[1]], [&c[0], &c[1]]),
        r(-21)
    );
    assert_eq!(
        signed_product_sum2(
            [true, false, true],
            [[&one, &two], [&two, &two], [&two, &one]],
        ),
        r(0)
    );
    assert_eq!(
        positive_product_sum2([[&one, &two], [&two, &two], [&two, &one]]),
        r(8)
    );
}

/// Exercise point views, selected conversions, collection operations and ownership forms.
///
/// Thirds have equal reduced denominators; a 128-coordinate zero view fills its mask,
/// and a view containing the unknown sine expression is rejected. A manually edited
/// fact packet checks mask accessors without validating consistency with its exact facts.
/// Finite dyadic float examples roundtrip through lossy export, and selected NaN/infinity
/// slots fail import; no general float error bound or exact decimal conversion is tested.
///
/// Assert vector conversion, a 2D midpoint, centroid and unnormalized weighted sum,
/// plus selected empty/mismatched collection failures. Check support counts for
/// zero, unit-axis and unknown points and all sixteen translation/difference results.
#[test]
fn point_views_facts_conversions_collections_and_ownership_forms_are_covered() {
    let one_third = frac(1, 3);
    let two_thirds = frac(2, 3);
    let view = PointSharedScaleView::from_coordinates([&one_third, &two_thirds])
        .expect("thirds have a shared denominator");
    assert_eq!(view.coordinates(), [&one_third, &two_thirds]);
    assert_eq!(view.len(), 2);
    assert!(!view.is_empty());
    assert!(!view.is_known_zero());
    assert!(view.is_known_dense());
    assert_eq!(view.known_zero_count(), 0);
    assert_eq!(view.known_nonzero_count(), 2);
    assert_eq!(view.unknown_zero_count(), 0);
    let facts = view.facts();
    assert!(!facts.is_known_zero());
    assert!(facts.is_known_dense());
    assert_eq!(facts.known_zero_count(), 0);
    assert_eq!(facts.known_nonzero_count(), 2);
    assert_eq!(facts.unknown_zero_count(), 0);

    let fabricated_unknown = PointSharedScaleFacts::<2> {
        exact: facts.exact,
        known_zero_mask: 0,
        known_nonzero_mask: 0b01,
        unknown_zero_mask: 0b10,
    };
    assert!(!fabricated_unknown.is_known_zero());
    assert!(!fabricated_unknown.is_known_dense());
    assert_eq!(fabricated_unknown.known_zero_count(), 0);
    assert_eq!(fabricated_unknown.known_nonzero_count(), 1);
    assert_eq!(fabricated_unknown.unknown_zero_count(), 1);

    let zeros: [Real; 128] = from_fn(|_| r(0));
    let zero_refs: [&Real; 128] = from_fn(|index| &zeros[index]);
    let wide = PointSharedScaleView::from_coordinates(zero_refs)
        .expect("integer zeros have a shared denominator");
    assert_eq!(wide.len(), 128);
    assert!(wide.is_known_zero());
    assert_eq!(wide.known_zero_count(), 128);
    assert_eq!(wide.facts().known_zero_mask, u128::MAX);
    assert!(PointSharedScaleView::from_coordinates([&one_third, &unknown_zero()]).is_none());

    let origin2 = Point2::origin();
    let origin3 = Point3::origin();
    assert_eq!(origin2.to_f64_array_lossy(), Some([0.0, 0.0]));
    assert_eq!(origin3.to_f32_array_lossy(), Some([0.0, 0.0, 0.0]));

    let p2 = Point2::try_from_f64_array([1.5, -2.25]).unwrap();
    assert_eq!(p2.to_f64_array_lossy(), Some([1.5, -2.25]));
    let p2_f32 = Point2::try_from_f32_array([1.25, -2.5]).unwrap();
    assert_eq!(p2_f32.to_f32_array_lossy(), Some([1.25, -2.5]));
    assert_eq!(
        Point2::try_from_f64_array([f64::NAN, 0.0]),
        Err(Problem::NotANumber)
    );
    assert_eq!(
        Point2::try_from_f64_array([0.0, f64::INFINITY]),
        Err(Problem::Infinity)
    );
    assert_eq!(
        Point2::try_from_f32_array([f32::NAN, 0.0]),
        Err(Problem::NotANumber)
    );
    assert_eq!(
        Point2::try_from_f32_array([0.0, f32::INFINITY]),
        Err(Problem::Infinity)
    );

    let p3 = Point3::try_from_f64_array([1.0, 2.0, 3.0]).unwrap();
    assert_eq!(p3.to_f64_array_lossy(), Some([1.0, 2.0, 3.0]));
    let p3_f32 = Point3::try_from_f32_array([1.0, 2.0, 3.0]).unwrap();
    assert_eq!(p3_f32.to_f32_array_lossy(), Some([1.0, 2.0, 3.0]));
    for index in 0..3 {
        let mut f64_values = [0.0_f64; 3];
        f64_values[index] = f64::NAN;
        assert_eq!(
            Point3::try_from_f64_array(f64_values),
            Err(Problem::NotANumber)
        );
        let mut f32_values = [0.0_f32; 3];
        f32_values[index] = f32::INFINITY;
        assert_eq!(
            Point3::try_from_f32_array(f32_values),
            Err(Problem::Infinity)
        );
    }

    assert_eq!(p2.to_vector(), Vector2::new([p2.x.clone(), p2.y.clone()]));
    assert_eq!(p2.clone().into_vector(), Vector2::from(p2.clone()));
    assert_eq!(
        p3.to_vector(),
        Vector3::new([p3.x.clone(), p3.y.clone(), p3.z.clone()])
    );
    assert_eq!(p3.clone().into_vector(), Vector3::from(p3.clone()));

    let p2_other = Point2::new(r(5), r(7));
    assert_eq!(
        p2.lerp(&p2_other, &frac(1, 2)),
        Point2::new(frac(13, 4), frac(19, 8))
    );
    assert!(Point2::centroid(&[]).is_none());
    assert_eq!(
        Point2::centroid(&[Point2::new(r(1), r(3)), Point2::new(r(3), r(5))]),
        Some(Point2::new(r(2), r(4)))
    );
    assert!(Point2::weighted_sum(&[], &[]).is_none());
    assert!(Point2::weighted_sum(std::slice::from_ref(&p2), &[]).is_none());
    assert_eq!(
        Point2::weighted_sum(&[Point2::new(r(1), r(2))], &[r(3)]),
        Some(Point2::new(r(3), r(6)))
    );

    assert!(Point3::centroid(&[]).is_none());
    assert!(Point3::weighted_sum(&[], &[]).is_none());
    assert!(Point3::weighted_sum(std::slice::from_ref(&p3), &[]).is_none());
    let view = p3
        .shared_scale_view()
        .expect("integers share a denominator");
    assert_eq!(view.coordinates(), [&r(1), &r(2), &r(3)]);
    assert_eq!(view.known_nonzero_count(), 3);

    for (point, zeros, nonzero, unknown) in [
        (Point2::origin(), 2, 0, 0),
        (Point2::new(r(1), r(0)), 1, 1, 0),
        (Point2::new(unknown_zero(), r(0)), 1, 0, 1),
    ] {
        let facts = point.structural_facts();
        assert_eq!(facts.known_zero_count(), zeros);
        assert_eq!(facts.known_nonzero_count(), nonzero);
        assert_eq!(facts.unknown_zero_count(), unknown);
        assert_eq!(facts.has_unknown_zero(), unknown != 0);
        assert_eq!(facts.is_one_hot(), nonzero == 1);
        assert_eq!(facts.has_sparse_support(), unknown == 0);
    }
    for (point, zeros, nonzero, unknown) in [
        (Point3::origin(), 3, 0, 0),
        (Point3::new(r(0), r(1), r(0)), 2, 1, 0),
        (Point3::new(r(0), unknown_zero(), r(0)), 2, 0, 1),
    ] {
        let facts = point.structural_facts();
        assert_eq!(facts.known_zero_count(), zeros);
        assert_eq!(facts.known_nonzero_count(), nonzero);
        assert_eq!(facts.unknown_zero_count(), unknown);
        assert_eq!(facts.has_unknown_zero(), unknown != 0);
        assert_eq!(facts.is_one_hot(), nonzero == 1);
        assert_eq!(facts.has_sparse_support(), unknown == 0);
    }

    let d2 = Vector2::new([r(2), r(3)]);
    let q2 = Point2::new(r(5), r(7));
    assert_eq!(q2.clone() + d2.clone(), Point2::new(r(7), r(10)));
    assert_eq!(q2.clone() + &d2, Point2::new(r(7), r(10)));
    assert_eq!(q2.clone() - d2.clone(), Point2::new(r(3), r(4)));
    assert_eq!(q2.clone() - &d2, Point2::new(r(3), r(4)));
    assert_eq!(q2.clone() - Point2::origin(), Vector2::new([r(5), r(7)]));
    assert_eq!(q2.clone() - &Point2::origin(), Vector2::new([r(5), r(7)]));
    assert_eq!(&q2 - Point2::origin(), Vector2::new([r(5), r(7)]));
    assert_eq!(&q2 - &Point2::origin(), Vector2::new([r(5), r(7)]));

    let d3 = Vector3::new([r(2), r(3), r(4)]);
    let q3 = Point3::new(r(5), r(7), r(11));
    assert_eq!(q3.clone() + d3.clone(), Point3::new(r(7), r(10), r(15)));
    assert_eq!(q3.clone() + &d3, Point3::new(r(7), r(10), r(15)));
    assert_eq!(q3.clone() - d3.clone(), Point3::new(r(3), r(4), r(7)));
    assert_eq!(q3.clone() - &d3, Point3::new(r(3), r(4), r(7)));
    assert_eq!(
        q3.clone() - Point3::origin(),
        Vector3::new([r(5), r(7), r(11)])
    );
    assert_eq!(
        q3.clone() - &Point3::origin(),
        Vector3::new([r(5), r(7), r(11)])
    );
    assert_eq!(&q3 - Point3::origin(), Vector3::new([r(5), r(7), r(11)]));
    assert_eq!(&q3 - &Point3::origin(), Vector3::new([r(5), r(7), r(11)]));
}

/// Compare eighteen operator forms and two checked divisions with integer lane arithmetic.
/// The small positive integer fixtures fit i32. Division retains exact halves.
macro_rules! exercise_vector_operators {
    ($vector:ident, $input:expr, $a:expr, $b:expr) => {{
        let left = $input;
        let a: [i32; _] = $a;
        let b: [i32; _] = $b;
        let right = $vector::new(b.map(r));
        let scalar = r(2);
        let sum = $vector::new(from_fn(|i| r(a[i] + b[i])));
        let difference = $vector::new(from_fn(|i| r(a[i] - b[i])));
        assert_eq!(left.clone() + right.clone(), sum);
        assert_eq!(left.clone() + &right, sum);
        assert_eq!(&left + right.clone(), sum);
        assert_eq!(&left + &right, sum);
        assert_eq!(left.clone() - right.clone(), difference);
        assert_eq!(left.clone() - &right, difference);
        assert_eq!(&left - right.clone(), difference);
        assert_eq!(&left - &right, difference);
        let shifted = $vector::new(a.map(|x| r(x + 2)));
        assert_eq!(left.clone() + scalar.clone(), shifted);
        assert_eq!(left.clone() + &scalar, shifted);
        let reduced = $vector::new(a.map(|x| r(x - 2)));
        assert_eq!(left.clone() - scalar.clone(), reduced);
        assert_eq!(left.clone() - &scalar, reduced);
        let negative = $vector::new(a.map(|x| r(-x)));
        assert_eq!(-left.clone(), negative);
        assert_eq!(-&left, negative);
        let double = $vector::new(a.map(|x| r(2 * x)));
        assert_eq!(left.clone() * scalar.clone(), double);
        assert_eq!(left.clone() * &scalar, double);
        let half = $vector::new(a.map(|x| frac(i64::from(x), 2)));
        assert_eq!((left.clone() / scalar.clone()).unwrap(), half);
        assert_eq!((left.clone() / &scalar).unwrap(), half);
        assert_eq!(left.clone().div_scalar_checked(r(2)).unwrap(), half);
        assert_eq!(
            left.clone()
                .div_scalar_checked_with_abort(r(2), &abort_signal())
                .unwrap(),
            half
        );
    }};
}

/// Compute the integer squared norm of lanes selected by a four-bit mask.
/// The four possible nonzero coordinates are 2, 3, 4 and 5 in that order.
fn masked_norm_squared(mask: u8) -> Real {
    r([4, 9, 16, 25]
        .into_iter()
        .enumerate()
        .filter(|(index, _)| mask & (1 << index) != 0)
        .map(|(_, square)| square)
        .sum())
}

/// Exercise vector constructors, arithmetic, facts, conversions, collections and checked errors.
///
/// Assert selected axis, norm, dot/wedge/cross, interpolation, step, mean, weighted-sum,
/// index and display results. Finite integer float fixtures roundtrip;
/// Vector4 rejects NaN in each coordinate. Unknown scalar division and normalization,
/// and zero-vector normalization, have explicit error assertions. Check all
/// 4+8+16 integer self-dot masks with the signal set. These exact results
/// establish neither a cancellation deadline nor a dispatch count.
#[test]
fn vector_public_surface_and_all_abort_sparse_masks_are_covered() {
    let v2 = Vector2::from_xy(r(3), r(4));
    assert_eq!(Vector2::x(), Vector2::new([r(1), r(0)]));
    assert_eq!(Vector2::y(), Vector2::new([r(0), r(1)]));
    assert_eq!(v2.magnitude(), Ok(r(5)));
    assert_eq!(v2.norm_squared(), r(25));
    assert_eq!(v2.squared_distance(&Vector2::zero()), r(25));
    assert_eq!(v2.wedge(&Vector2::x()), r(-4));
    exercise_vector_operators!(Vector2, v2.clone(), [3, 4], [5, 6]);

    let v3 = Vector3::from_xyz(r(2), r(3), r(6));
    assert_eq!(Vector3::x(), Vector3::new([r(1), r(0), r(0)]));
    assert_eq!(Vector3::y(), Vector3::new([r(0), r(1), r(0)]));
    assert_eq!(Vector3::z(), Vector3::new([r(0), r(0), r(1)]));
    assert_eq!(v3.norm_squared(), r(49));
    assert_eq!(v3.squared_distance(&Vector3::zero()), r(49));
    assert_eq!(Vector3::x().cross(&Vector3::y()), Vector3::z());
    assert_eq!(
        Vector3::x().unit_cross_checked(&Vector3::y()).unwrap(),
        Vector3::z()
    );
    let (first, second) = Vector3::x().orthonormal_basis_checked().unwrap();
    assert_eq!(first, Vector3::new([r(0), r(0), r(-1)]));
    assert_eq!(second, Vector3::new([r(0), r(1), r(0)]));
    assert_eq!(Vector3::x().angle_to(&Vector3::x()).unwrap(), r(0));
    exercise_vector_operators!(Vector3, v3.clone(), [2, 3, 6], [5, 7, 11]);

    let v4 = Vector4::from_xyzw(r(1), r(2), r(3), r(4));
    assert_eq!(v4.dot(&v4), r(30));
    exercise_vector_operators!(Vector4, v4.clone(), [1, 2, 3, 4], [5, 7, 11, 13]);

    let inactive = abort_signal();
    for (vector, expected) in [(v2.clone(), 25), (Vector2::zero(), 0)] {
        assert_eq!(vector.dot_with_abort(&vector, &inactive), r(expected));
    }
    assert_eq!(v3.dot_with_abort(&v3, &inactive), r(49));
    assert_eq!(v4.dot_with_abort(&v4, &inactive), r(30));
    assert_eq!(v2.magnitude_with_abort(&inactive).unwrap(), r(5));
    assert_eq!(
        v3.normalize_checked_with_abort(&inactive).unwrap().0,
        [frac(2, 7), frac(3, 7), frac(6, 7)]
    );
    let normalized = v4.normalize_checked_with_abort(&inactive).unwrap();
    let length = Real::sqrt(r(30)).unwrap();
    assert_eq!(
        normalized.0.map(|lane| lane * &length),
        [r(1), r(2), r(3), r(4)]
    );

    let active = abort_signal();
    active.store(true, Ordering::Relaxed);
    for mask in 0_u8..4 {
        let vector = Vector2::new(from_fn(|index| {
            if mask & (1 << index) != 0 {
                r(index as i32 + 2)
            } else {
                r(0)
            }
        }));
        assert_eq!(
            vector.dot_with_abort(&vector, &active),
            masked_norm_squared(mask)
        );
    }
    for mask in 0_u8..8 {
        let vector = Vector3::new(from_fn(|index| {
            if mask & (1 << index) != 0 {
                r(index as i32 + 2)
            } else {
                r(0)
            }
        }));
        assert_eq!(
            vector.dot_with_abort(&vector, &active),
            masked_norm_squared(mask)
        );
    }
    for mask in 0_u8..16 {
        let vector = Vector4::new(from_fn(|index| {
            if mask & (1 << index) != 0 {
                r(index as i32 + 2)
            } else {
                r(0)
            }
        }));
        assert_eq!(
            vector.dot_with_abort(&vector, &active),
            masked_norm_squared(mask)
        );
    }

    assert_eq!(
        Vector2::try_from_f64_array([1.0, 2.0])
            .unwrap()
            .to_f64_array_lossy(),
        Some([1.0, 2.0])
    );
    assert_eq!(
        Vector2::try_from_f32_array([1.0, 2.0])
            .unwrap()
            .to_f32_array_lossy(),
        Some([1.0, 2.0])
    );
    assert_eq!(
        Vector3::try_from_f64_array([1.0, 2.0, 3.0])
            .unwrap()
            .to_f64_array_lossy(),
        Some([1.0, 2.0, 3.0])
    );
    assert_eq!(
        Vector3::try_from_f32_array([1.0, 2.0, 3.0])
            .unwrap()
            .to_f32_array_lossy(),
        Some([1.0, 2.0, 3.0])
    );
    assert_eq!(
        Vector4::try_from_f64_array([1.0, 2.0, 3.0, 4.0])
            .unwrap()
            .to_f64_array_lossy(),
        Some([1.0, 2.0, 3.0, 4.0])
    );
    assert_eq!(
        Vector4::try_from_f32_array([1.0, 2.0, 3.0, 4.0])
            .unwrap()
            .to_f32_array_lossy(),
        Some([1.0, 2.0, 3.0, 4.0])
    );
    for index in 0..4 {
        let mut values = [0.0_f64; 4];
        values[index] = f64::NAN;
        assert_eq!(
            Vector4::try_from_f64_array(values),
            Err(Problem::NotANumber)
        );
    }

    let mut indexed = Vector4::zero();
    indexed[0] = r(9);
    assert_eq!(indexed[0], r(9));
    assert_eq!(format!("{indexed}"), "[9, 0, 0, 0]");
    assert_eq!(format!("{indexed:#}"), "[9, 0e0, 0e0, 0e0]");

    assert_eq!(
        v2.lerp(&Vector2::new([r(5), r(8)]), &frac(1, 2)),
        Vector2::new([r(4), r(6)])
    );
    assert_eq!(v2.step(&Vector2::x(), &r(2)), Vector2::new([r(5), r(4)]));
    assert!(Vector2::mean(&[]).is_none());
    assert!(Vector3::mean(&[]).is_none());
    assert!(Vector4::mean(&[]).is_none());
    assert!(Vector2::weighted_sum(&[], &[]).is_none());
    assert!(Vector3::weighted_sum(&[Vector3::zero()], &[]).is_none());
    assert!(Vector4::weighted_sum(&[Vector4::zero()], &[]).is_none());
    assert_eq!(
        Vector2::mean(&[Vector2::x(), Vector2::y()]),
        Some(Vector2::new([frac(1, 2), frac(1, 2)]))
    );
    assert_eq!(
        Vector4::weighted_sum(std::slice::from_ref(&v4), &[r(2)]),
        Some(v4.clone() * r(2))
    );

    assert_eq!(
        v2.clone().div_scalar_checked(unknown_zero()),
        Err(Problem::UnknownZero)
    );
    assert_eq!(
        Vector3::zero().normalize_checked(),
        Err(Problem::DivideByZero)
    );
    assert_eq!(
        Vector3::new([unknown_zero(), r(0), r(0)]).normalize_checked(),
        Err(Problem::UnknownZero)
    );
    assert!(v2.clone().into_shared_scale().is_some());
    let mixed_unknown = Vector2::new([r(0), unknown_zero()]).structural_facts();
    assert_eq!(mixed_unknown.unknown_zero_mask(), Axis2::Y.bit());
}

/// Check signed axis recognition and squared norm knowledge against explicit
/// support patterns. An unknown lane beside zeros must remain undecided.
/// In three and four dimensions, compare the exact integer counts separately
/// before checking consistency between the two exact-set query paths.
#[test]
fn vector_support_preserves_unknown_lanes_and_signed_axes() {
    use ZeroKnowledge::{NonZero, Unknown, Zero};
    for (vector, components, axis, norm) in [
        (Vector2::zero(), [Zero, Zero], None, Zero),
        (
            Vector2::new([r(1), r(0)]),
            [NonZero, Zero],
            Some(SignedAxis2::PosX),
            NonZero,
        ),
        (
            Vector2::new([r(-1), r(0)]),
            [NonZero, Zero],
            Some(SignedAxis2::NegX),
            NonZero,
        ),
        (
            Vector2::new([r(0), r(1)]),
            [Zero, NonZero],
            Some(SignedAxis2::PosY),
            NonZero,
        ),
        (
            Vector2::new([r(0), r(-1)]),
            [Zero, NonZero],
            Some(SignedAxis2::NegY),
            NonZero,
        ),
        (
            Vector2::new([unknown_zero(), r(0)]),
            [Unknown, Zero],
            None,
            Unknown,
        ),
    ] {
        let facts = vector.structural_facts();
        let mask =
            |status| u8::from(components[0] == status) + 2 * u8::from(components[1] == status);
        assert_eq!(facts.component_zero(Axis2::X), components[0]);
        assert_eq!(facts.component_zero(Axis2::Y), components[1]);
        assert_eq!(facts.known_zero_mask(), mask(Zero));
        assert_eq!(facts.known_nonzero_mask(), mask(NonZero));
        assert_eq!(facts.unknown_zero_mask(), mask(Unknown));
        assert_eq!(facts.has_unknown_zero(), norm == Unknown);
        assert_eq!(facts.known_zero_count(), mask(Zero).count_ones());
        assert_eq!(facts.known_nonzero_count(), mask(NonZero).count_ones());
        assert_eq!(facts.unknown_zero_count(), mask(Unknown).count_ones());
        assert_eq!(facts.squared_norm_zero_status(), norm);
        assert_eq!(facts.known_signed_axis, axis);
        assert_eq!(facts.is_signed_unit_axis(), axis.is_some());
    }
    assert_eq!(
        Vector2::new([r(-1), r(0)])
            .structural_facts()
            .known_signed_axis,
        Some(SignedAxis2::NegX)
    );
    assert_eq!(
        Vector2::new([r(0), r(1)])
            .structural_facts()
            .known_signed_axis,
        Some(SignedAxis2::PosY)
    );

    for (vector, zeros, nonzeros, unknown, norm) in [
        (Vector3::zero(), 3, 0, 0, Zero),
        (Vector3::x(), 2, 1, 0, NonZero),
        (Vector3::new([unknown_zero(), r(0), r(0)]), 2, 0, 1, Unknown),
    ] {
        let facts = vector.structural_facts();
        assert_eq!(facts.known_zero_count(), zeros);
        assert_eq!(facts.known_nonzero_count(), nonzeros);
        assert_eq!(facts.unknown_zero_count(), unknown);
        assert_eq!(facts.squared_norm_zero_status(), norm);
        let exact = vector.exact_facts();
        assert_eq!(exact.exact_integer_count, 3 - unknown as usize);
        assert_eq!(exact, facts.exact);
    }
    for (vector, zeros, nonzeros, unknown, norm) in [
        (Vector4::zero(), 4, 0, 0, Zero),
        (Vector4::from_xyzw(r(1), r(2), r(3), r(4)), 0, 4, 0, NonZero),
        (
            Vector4::new([unknown_zero(), r(0), r(0), r(0)]),
            3,
            0,
            1,
            Unknown,
        ),
    ] {
        let facts = vector.structural_facts();
        assert_eq!(facts.known_zero_count(), zeros);
        assert_eq!(facts.known_nonzero_count(), nonzeros);
        assert_eq!(facts.unknown_zero_count(), unknown);
        assert_eq!(facts.squared_norm_zero_status(), norm);
        let exact = vector.exact_facts();
        assert_eq!(exact.exact_integer_count, 4 - unknown as usize);
        assert_eq!(exact, facts.exact);
    }
}

/// Check selected shared-scale eligibility, scheduling facts and two-dimensional arithmetic.
///
/// Empty owned/borrowed constructors return None. Thirds give dot and squared norm
/// 5/9, wedge zero, and an equal-denominator schedule without dyadic/integer/unit
/// schedules. Manually supplied unknown-mask facts exercise accessors only. A zero
/// view of dimension 128 uses all mask bits. A 129th lane prevents admission.
///
/// The mixed reduced denominators of `(1/2,1/3)` are rejected by this constructor,
/// although a mathematical common denominator exists. Consuming the owned components
/// preserves coordinate order. The three-dimensional self-cross product is zero.
#[test]
fn generic_shared_scale_surfaces_cover_empty_wide_and_schedule_queries() {
    assert!(SharedScaleVec::<0>::from_components([]).is_none());
    assert!(VectorSharedScaleView::<0>::from_components([]).is_none());

    let thirds = SharedScaleVec::from_components([frac(1, 3), frac(2, 3)]).unwrap();
    assert_eq!(thirds.len(), 2);
    assert!(!thirds.is_empty());
    assert_eq!(thirds.known_zero_count(), 0);
    assert_eq!(thirds.known_nonzero_count(), 2);
    assert_eq!(thirds.unknown_zero_count(), 0);
    assert_eq!(thirds.dot(&thirds), frac(5, 9));
    assert_eq!(thirds.squared_norm(), frac(5, 9));
    assert_eq!(thirds.wedge(&thirds), r(0));
    assert_eq!(thirds.clone().into_components(), [frac(1, 3), frac(2, 3)]);

    let vector3 = SharedScaleVec::from_components([frac(1, 5), frac(2, 5), frac(3, 5)]).unwrap();
    assert_eq!(vector3.cross(&vector3), Vector3::zero());

    let view = thirds.as_view();
    assert_eq!(view.components(), [&frac(1, 3), &frac(2, 3)]);
    assert_eq!(view.len(), 2);
    assert!(!view.is_empty());
    assert!(!view.is_known_zero());
    assert!(view.is_known_dense());
    assert_eq!(view.known_zero_count(), 0);
    assert_eq!(view.known_nonzero_count(), 2);
    assert_eq!(view.unknown_zero_count(), 0);
    let facts = view.facts();
    assert!(!facts.is_known_zero());
    assert!(facts.is_known_dense());
    assert_eq!(facts.known_zero_count(), 0);
    assert_eq!(facts.known_nonzero_count(), 2);
    assert_eq!(facts.unknown_zero_count(), 0);
    assert!(!facts.has_dyadic_schedule());
    assert!(facts.has_shared_denominator_schedule());
    assert!(!facts.has_integer_grid_schedule());
    assert!(!facts.has_signed_unit_schedule());

    let fabricated_unknown = VectorSharedScaleFacts::<2> {
        exact: facts.exact,
        known_zero_mask: 0,
        known_nonzero_mask: 1,
        unknown_zero_mask: 2,
    };
    assert!(!fabricated_unknown.is_known_zero());
    assert!(!fabricated_unknown.is_known_dense());
    assert_eq!(fabricated_unknown.known_zero_count(), 0);
    assert_eq!(fabricated_unknown.known_nonzero_count(), 1);
    assert_eq!(fabricated_unknown.unknown_zero_count(), 1);

    let zeros: [Real; 128] = from_fn(|_| r(0));
    let refs: [&Real; 128] = from_fn(|index| &zeros[index]);
    let wide = VectorSharedScaleView::from_components(refs).unwrap();
    assert_eq!(wide.known_zero_count(), 128);
    assert!(wide.is_known_zero());
    assert_eq!(wide.facts().known_zero_mask, u128::MAX);
    assert!(VectorSharedScaleView::from_components([&zeros[0]; 129]).is_none());
    assert!(PointSharedScaleView::from_coordinates([&zeros[0]; 129]).is_none());
    assert!(SharedScaleVec::from_components(from_fn::<_, 129, _>(|_| r(0))).is_none());
    assert!(VectorSharedScaleView::from_components([&frac(1, 2), &frac(1, 3)]).is_none());
}

/// Require the entire certified enclosure to lie in one open decimal interval.
/// The fixture supplies the floor of 10^8 times the result, including for negative values. Bounds for
/// pi, e and sqrt(2) come from Machin's formula, factorial sums and integer
/// square root, respectively. This checks eight decimal places of the result.
fn assert_decimal_interval(value: &Real, floor: i64) {
    let [lower, upper] = value
        .certified_rational_interval(-128)
        .expect("fixture has an enclosure");
    assert!(Rational::fraction(floor, 100_000_000).unwrap() < lower);
    assert!(lower <= upper);
    assert!(upper < Rational::fraction(floor + 1, 100_000_000).unwrap());
}

/// Check zero-power domain errors, exact Gaussian integer powers and ownership forms.
///
/// The recurrence (x,y) -> (2x-y,x+2y) gives the positive powers of 2+i.
/// The reciprocal square is (3-4i)/25. Rational operations use exact results.
/// For (pi+i sqrt(2)) and (e+i(pi+1)), check bounded product and quotient
/// components separately, including both ordinary and checked division.
#[test]
fn complex_power_status_ownership_and_symbolic_fallbacks_are_covered() {
    let zero = Complex::zero();
    assert_eq!(zero.clone().powi(0), Err(Problem::NotANumber));

    let base = Complex::new(r(2), r(1));
    assert_eq!(base.clone().powi(0).unwrap(), Complex::one());
    assert_eq!(base.clone().powi_checked(0).unwrap(), Complex::one());
    for (exponent, re, im) in [
        (1, 2, 1),
        (2, 3, 4),
        (3, 2, 11),
        (4, -7, 24),
        (5, -38, 41),
        (6, -117, 44),
        (7, -278, -29),
    ] {
        let expected = Complex::new(r(re), r(im));
        assert_eq!(base.clone().powi(exponent).unwrap(), expected);
        assert_eq!(base.clone().powi_checked(exponent).unwrap(), expected);
    }
    let reciprocal_square = Complex::new(frac(3, 25), frac(-4, 25));
    assert_eq!(base.clone().powi(-2).unwrap(), reciprocal_square);
    assert_eq!(base.clone().powi_checked(-2).unwrap(), reciprocal_square);

    let imaginary = Complex::i();
    assert_eq!(imaginary.clone().powi(0).unwrap(), Complex::one());
    let symbolic_nonzero = Complex::new(Real::pi(), r(0));
    assert_eq!(symbolic_nonzero.clone().powi(0).unwrap(), Complex::one());
    let unknown_real_nonzero_imaginary = Complex::new(unknown_zero(), r(1));
    assert_eq!(
        unknown_real_nonzero_imaginary.powi(0).unwrap(),
        Complex::one()
    );
    let unknown_complex = Complex::new(unknown_zero(), r(0));
    assert_eq!(unknown_complex.powi(0), Err(Problem::UnknownZero));

    let rhs = Complex::new(r(3), r(-4));
    let sum = Complex::new(r(5), r(-3));
    let difference = Complex::new(r(-1), r(5));
    assert_eq!(base.clone() + rhs.clone(), sum);
    assert_eq!(base.clone() + &rhs, sum);
    assert_eq!(&base + rhs.clone(), sum);
    assert_eq!(&base + &rhs, sum);
    assert_eq!(base.clone() - rhs.clone(), difference);
    assert_eq!(base.clone() - &rhs, difference);
    assert_eq!(&base - rhs.clone(), difference);
    assert_eq!(&base - &rhs, difference);
    assert_eq!(-base.clone(), Complex::new(r(-2), r(-1)));
    assert_eq!(-&base, Complex::new(r(-2), r(-1)));
    assert_eq!(base.clone().conjugate(), Complex::new(r(2), r(-1)));
    assert_eq!(base.norm_squared(), r(5));
    let real: Complex = r(4).into();
    assert_eq!(real, Complex::new(r(4), r(0)));
    assert_eq!(format!("{base}"), "(2 + 1i)");
    assert_eq!(format!("{base:#}"), "(2 + 1i)");
    assert_eq!((base.clone() ^ 6).unwrap(), Complex::new(r(-117), r(44)));
    let half = Complex::new(r(1), frac(1, 2));
    assert_eq!((base.clone() / r(2)).unwrap(), half);
    assert_eq!((base.clone() / &r(2)).unwrap(), half);

    let symbolic_left = Complex::new(Real::pi(), Real::sqrt(r(2)).unwrap());
    let symbolic_right = Complex::new(Real::e(), Real::pi() + r(1));
    let product = &symbolic_left * &symbolic_right;
    let quotient = (&symbolic_left / &symbolic_right).unwrap();
    let checked = symbolic_left
        .clone()
        .div_checked(symbolic_right.clone())
        .unwrap();
    let scaled = symbolic_left.div_real_checked(Real::pi()).unwrap();
    assert_decimal_interval(&product.re, 268_263_772);
    assert_decimal_interval(&product.im, 1_685_542_808);
    for value in [quotient, checked] {
        assert_decimal_interval(&value.re, 58_662_379);
        assert_decimal_interval(&value.im, -37_352_391);
    }
    assert_eq!(scaled.re, r(1));
    assert_decimal_interval(&scaled.im, 45_015_815);

    let negative_first = signed_product_sum2([false], [[&Real::pi(), &r(1)]]);
    assert_eq!(negative_first, -Real::pi());
}

/// Exercise active-flag scalar calls and selected homogeneous-to-affine conversions.
///
/// The near-zero sine difference is negative. Its sign is initially unknown
/// and the active request prevents the logarithm from deciding it. The two
/// inverse trigonometric constructions succeed. Check their ranges after
/// clearing the request, then retry the logarithm for the actual domain error.
/// Check the symbolic point against direct divisions and independent bounds.
/// The rational tuple (1/3,2/3,4/3,2/3) must give (1/2,1,2).
/// No dispatch-count assertion proves which internal conversion path was used.
#[test]
fn scalar_unknown_domain_active_abort_and_projective_general_path_are_covered() {
    let mut unknown = unknown_zero();
    let active = abort_signal();
    active.store(true, Ordering::Relaxed);
    unknown.abort(active.clone());
    assert_eq!(unknown.zero_status(), ZeroKnowledge::Unknown);

    let asin = Real::asin(unknown.clone()).unwrap();
    let acos = Real::acos(unknown.clone()).unwrap();
    assert_eq!(Real::ln(unknown.clone()), Err(Problem::Exhausted));
    active.store(false, Ordering::Relaxed);
    assert_decimal_interval(&asin, -1);
    assert_decimal_interval(&acos, 157_079_632);
    assert_eq!(Real::ln(unknown), Err(Problem::NotANumber));

    let homogeneous = HomogeneousPoint3::new(
        Real::pi(),
        Real::sqrt(r(2)).unwrap(),
        Real::e(),
        Real::pi() + r(1),
    );
    let affine = homogeneous.to_affine_point().unwrap();
    assert_eq!(affine.x, (&homogeneous.x / &homogeneous.w).unwrap());
    assert_eq!(affine.y, (&homogeneous.y / &homogeneous.w).unwrap());
    assert_eq!(affine.z, (&homogeneous.z / &homogeneous.w).unwrap());

    assert_decimal_interval(&affine.x, 75_854_699);
    assert_decimal_interval(&affine.y, 34_146_611);
    assert_decimal_interval(&affine.z, 65_633_732);

    let nondyadic = HomogeneousPoint3::new(frac(1, 3), frac(2, 3), frac(4, 3), frac(2, 3));
    assert_eq!(
        nondyadic.to_affine_point().unwrap(),
        Point3::new(frac(1, 2), r(1), r(2))
    );
}
