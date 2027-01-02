//! Exercise regularized regions built from authored and generated supports.
//! These fixtures require the stated exact decisions and panic on unexpected
//! blockers. Some install known topology directly to isolate a consumer.
//! Reversing such a fixture also exchanges its filled side.

use super::*;

mod filled_area;
mod filled_sides;
mod line_traversal;
mod loop_roles;
mod query_bounds;
mod rational_winding;
mod span_storage;
use std::cmp::Ordering;

use crate::{
    BezierAlgebraicParameter2, BezierParameterInterval, BezierParameterPolynomial, CurveCertainty,
};
use crate::{
    CircularArc2, CubicBezier2, Curve2, CurvePath2, QuadraticBezier2, RationalQuadraticBezier2,
};

/// Build an exact lattice point without passing through floating point.
fn p(x: i32, y: i32) -> Point2 {
    Point2::new(Real::from(x), Real::from(y))
}

/// Form a rational fixture coordinate. A zero denominator fails the test.
fn q(numerator: i32, denominator: i32) -> Real {
    (Real::from(numerator) / Real::from(denominator)).unwrap()
}

/// Check affine quadratics and rational images after trimming, reversal and
/// another parallel. The native contour keeps the offset relation and a
/// line just 10⁻¹² farther away stays disjoint.
#[test]
fn retained_affine_line_materialization_preserves_signed_offsets() {
    let policy = CurveContext::STRICT;
    let center = Point2::new(Real::from(2).sqrt().unwrap(), Real::from(3).sqrt().unwrap());
    let base = LineSeg2::try_new(
        center.clone(),
        center.translated(Real::from(5), Real::from(-3)),
    )
    .unwrap();
    let half = q(1, 2);
    let quarter = q(1, 4);
    let offset = base.offset_left(half.clone()).unwrap();
    let quadratic = QuadraticBezier2::from_line_segment(offset).unwrap();
    let sources = [
        BezierSubcurve2::Quadratic(quadratic.clone()),
        BezierSubcurve2::Rational(
            RationalBezier2::try_from_subcurve(&BezierSubcurve2::Quadratic(quadratic)).unwrap(),
        ),
    ];
    let start = (Real::one() / Real::from(3).sqrt().unwrap()).unwrap();
    let end = q(3, 4);
    for source in sources {
        let parallel = match &source {
            BezierSubcurve2::Quadratic(curve) => curve.parallel_left(quarter.clone()).unwrap(),
            BezierSubcurve2::Rational(curve) => curve.parallel_left(quarter.clone()).unwrap(),
            _ => unreachable!(),
        };
        let Classification::Decided(parallel) = crate::BezierParallelFragment2::try_new(
            parallel,
            BezierParameterRange2::from_exact(start.clone(), end.clone()),
            &policy,
        )
        .unwrap() else {
            panic!("a regular affine parallel");
        };
        let fragments = [
            (
                BezierSplitFragment2::Materialized {
                    start: BezierParameter2::Exact(Real::zero()),
                    end: BezierParameter2::Exact(Real::one()),
                    curve: source.clone(),
                },
                Real::zero(),
                Real::one(),
                half.clone(),
            ),
            (
                BezierSplitFragment2::RetainedBezier {
                    reversed: false,
                    start: BezierParameter2::Exact(start.clone()),
                    end: BezierParameter2::Exact(end.clone()),
                    source_curve: source,
                    start_image: None,
                    end_image: None,
                },
                start.clone(),
                end.clone(),
                half.clone(),
            ),
            (
                BezierSplitFragment2::AnalyticParallel(parallel),
                start.clone(),
                end.clone(),
                &half + &quarter,
            ),
        ];
        for (fragment, start, end, distance) in fragments {
            for reversed in [false, true] {
                let fragment = if reversed {
                    fragment.reversed().unwrap()
                } else {
                    fragment.clone()
                };
                let Classification::Decided(line) =
                    retained_line_fragment_segment(&fragment, &policy).unwrap()
                else {
                    panic!("a native line materialization");
                };
                let expected = base.offset_left(distance.clone()).unwrap();
                let (start, end) = if reversed {
                    (&end, &start)
                } else {
                    (&start, &end)
                };
                for (actual, parameter) in [(line.start(), start), (line.end(), end)] {
                    assert_eq!(
                        CurvePoint2::from(actual.clone()).same_point(
                            &expected.point_at(parameter.clone()).unwrap().into(),
                            &policy
                        ),
                        Classification::Decided(true)
                    );
                }
                assert_eq!(
                    line.retained_offset_relation(&expected, &policy),
                    Some(crate::segment::RetainedLineRelation2::Coincident)
                );
                let corner = line.start().translated(Real::zero(), Real::from(2));
                let closing = |a, b| BezierSplitFragment2::Materialized {
                    start: BezierParameter2::Exact(Real::zero()),
                    end: BezierParameter2::Exact(Real::one()),
                    curve: BezierSubcurve2::Quadratic(
                        QuadraticBezier2::from_line_segment(LineSeg2::try_new(a, b).unwrap())
                            .unwrap(),
                    ),
                };
                let boundary = CurveRegionBoundaryLoop2::try_new_from_certified_connected_chain(
                    vec![
                        fragment.clone(),
                        closing(line.end().clone(), corner.clone()),
                        closing(corner, line.start().clone()),
                    ],
                    None,
                    &policy,
                )
                .unwrap();
                let Classification::Decided(contour) =
                    retained_line_loop_to_contour(&boundary, &policy).unwrap()
                else {
                    panic!("an exact native contour");
                };
                let Segment2::Line(first) = &contour.segments()[0] else {
                    panic!("the original line fragment");
                };
                assert_eq!(
                    first.retained_offset_relation(&expected, &policy),
                    Some(crate::segment::RetainedLineRelation2::Coincident)
                );
                let gap = (Real::one() / Real::from(1_000_000_000_000_i64)).unwrap();
                let distinct = base.offset_left(&distance + gap).unwrap();
                assert_eq!(
                    line.retained_offset_relation(&distinct, &policy),
                    Some(crate::segment::RetainedLineRelation2::ParallelDistinct)
                );
                let intersections = Curve2::try_from(line.clone())
                    .unwrap()
                    .intersect_curve(&Curve2::try_from(distinct).unwrap())
                    .unwrap();
                assert!(
                    intersections.is_complete()
                        && intersections.contacts().is_empty()
                        && intersections.overlaps().is_empty()
                );
                let repeated = line.offset_left(q(1, 8)).unwrap();
                let expected = base
                    .offset_left(if reversed {
                        &distance - q(1, 8)
                    } else {
                        &distance + q(1, 8)
                    })
                    .unwrap();
                assert_eq!(
                    repeated.retained_offset_relation(&expected, &policy),
                    Some(crate::segment::RetainedLineRelation2::Coincident)
                );
            }
        }
    }
}

/// Share equal vertices written as different radical expressions. The
/// quadratic control and support must survive substitution, with a further
/// left shift landing at 3/8 or 5/8 according to traversal.
#[test]
fn shared_line_vertices_keep_support_offset_and_traversal() {
    let policy = CurveContext::STRICT;
    let root = Real::from(3).sqrt().unwrap();
    let center = Point2::new(Real::from(2).sqrt().unwrap(), root.clone());
    let source = LineSeg2::try_new(
        center.clone(),
        center.translated(Real::from(5), Real::from(-3)),
    )
    .unwrap();
    let offset = source.offset_left(q(1, 2)).unwrap();
    let other = source.offset_left(q(-1, 2)).unwrap();
    for reversed in [false, true] {
        let line = if reversed {
            offset.reversed()
        } else {
            offset.clone()
        };
        let x = line.start().x();
        // (x+b)(x-b)/(x-b)-b = x, with the nonzero denominator checked by
        // exact division. This identity needs the strict equality predicate;
        // Point2's cheaper equality still sees different representations.
        let endpoint = Point2::new(
            (((x + &root) * (x - &root)) / (x - &root)).unwrap() - &root,
            line.start().y().clone(),
        );
        assert!(
            &endpoint != line.start(),
            "the exact equal endpoint expressions differ"
        );
        assert_eq!(
            crate::CurvePoint2::from(endpoint.clone())
                .same_point(&line.start().clone().into(), &policy),
            Classification::Decided(true)
        );
        let corner = center.translated(Real::from(6), Real::from(2));
        let fragment = |line| BezierSplitFragment2::Materialized {
            start: BezierParameter2::Exact(Real::zero()),
            end: BezierParameter2::Exact(Real::one()),
            curve: BezierSubcurve2::Quadratic(QuadraticBezier2::from_line_segment(line).unwrap()),
        };
        let mut fragments = [
            fragment(LineSeg2::try_new(corner.clone(), endpoint.clone()).unwrap()),
            fragment(line),
            fragment(
                LineSeg2::try_new(
                    if reversed {
                        offset.start().clone()
                    } else {
                        offset.end().clone()
                    },
                    corner,
                )
                .unwrap(),
            ),
        ];
        share_line_image_vertices(&mut fragments, &policy);
        let BezierSplitFragment2::Materialized {
            curve: BezierSubcurve2::Quadratic(curve),
            ..
        } = &fragments[1]
        else {
            panic!("a native affine line");
        };
        let image = curve.retained_exact_line_image().unwrap();
        assert_eq!(image.start(), &endpoint);
        assert_eq!(
            curve.control(),
            &QuadraticBezier2::from_line_segment(if reversed {
                offset.reversed()
            } else {
                offset.clone()
            })
            .unwrap()
            .control()
            .clone()
        );
        assert!(image.shares_support_line(&offset));
        assert_eq!(
            image.retained_offset_relation(&other, &policy),
            Some(crate::segment::RetainedLineRelation2::ParallelDistinct)
        );
        let repeated = image.offset_left(q(1, 8)).unwrap();
        let expected = source
            .offset_left(if reversed { q(3, 8) } else { q(5, 8) })
            .unwrap();
        assert_eq!(
            repeated.retained_offset_relation(&expected, &policy),
            Some(crate::segment::RetainedLineRelation2::Coincident)
        );
    }
}

/// R(t)=(t,t²) touches the unit circle about (0,1) at t=0 with
/// multiplicity two. Supply that construction evidence to its consumers.
fn parabola_circle_contact() -> (
    BezierParallel2,
    triomphe::Arc<crate::rational_bezier::RationalQuadraticCircle2>,
) {
    use crate::rational_bezier::{
        RationalQuadraticCircle2, RationalQuadraticCircleTangentContact2 as Contact,
        RationalQuadraticParallelCircleContact2,
    };
    let source = QuadraticBezier2::new(p(0, 0), Point2::new(q(1, 2), Real::zero()), p(1, 1));
    let parallel = source.parallel_left(Real::zero()).unwrap();
    let circle = triomphe::Arc::new(RationalQuadraticCircle2 {
        center: p(0, 1),
        radius_squared: Real::one(),
        tangent_contacts: Some(crate::test_support::decided(crate::storage::share_slice([
            Contact::Parallel(RationalQuadraticParallelCircleContact2 {
                parallel: parallel.clone(),
                parameter: Real::zero(),
                point: p(0, 0),
                eliminant_root_multiplicity: 2,
            }),
        ]))),
    });
    (parallel, circle)
}

/// Encode the radial image (0, 1−s) without storing scalar coordinates.
/// The positive root u of 2u²−1 selects x=2u²−1=0, with denominator one.
fn selected_radial_image(scale: &Real) -> CurvePoint2 {
    let root = crate::test_support::sqrt_half_parameter();
    let representation =
        crate::bezier_algebraic_image::parameter_representation(&root, &CurveContext::STRICT)
            .unwrap();
    crate::RationalBezierAlgebraicPointImage2::from_retained_expression(
        root,
        representation,
        vec![r!(-1), r!(0), r!(2)],
        vec![Real::one() - scale],
        vec![r!(1)],
        "radial image of the tangent at the parabola vertex",
    )
    .unwrap()
    .into()
}

/// Pair the circle at its transported contact with the incident normal
/// parallel. The selected short source range stays on one regular sheet.
fn selected_circle_tangents(
    scale: &Real,
    clockwise: bool,
    direction: RealSign,
) -> (CurveTangent2, CurveTangent2) {
    let (parallel, circle) = parabola_circle_contact();
    let point = selected_radial_image(scale);
    assert!(point.coordinates().is_none());
    let circular = CurveTangent2::CircularPoint {
        point,
        circle: crate::rational_bezier::RationalQuadraticCircle2::concentric_image(&circle, scale)
            .unwrap(),
        clockwise,
    };
    let tangent = CurveTangent2::RetainedParallel {
        parallel: parallel.with_distance(Real::one() - scale).unwrap(),
        source_parallel: parallel,
        source_range: CurveParameterRange2::new_validated(r!(0).into(), r!(1 / 8).into()),
        parameter: BezierParameter2::Exact(r!(0)),
        selected_source_parameter: None,
        source_direction: direction,
    };
    (circular, tangent)
}

/// Refuse the three-term x or constant y comparison, including on the
/// second lookup for opposition. Both operand orders and the downstream
/// filled-left turn must preserve the refusal and allow a fresh retry.
#[test]
fn selected_circle_contact_storage_refusal_reaches_turn_order() {
    use crate::storage::with_refused_workspace;
    use UncertaintyReason::StorageUnavailable;
    let scale = r!(3 / 4);
    let (circle, tangent) = selected_circle_tangents(&scale, false, RealSign::Positive);
    let down = CurveTangent2::RepresentedDirection((r!(0), -r!(1)));
    let point = selected_radial_image(&scale);
    let target = Point2::new(r!(0), r!(1 / 4)).into();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let lookup = || circle.circle_parallel_tangent_witness(&tangent, &policy);
        crate::test_support::after_denial(|| {
            assert_eq!(
                lookup(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        for slots in [3, 1] {
            assert_eq!(
                with_refused_workspace(slots, 0, lookup),
                Classification::Uncertain(StorageUnavailable)
            );
            assert_eq!(
                lookup(),
                Classification::Decided(Some(Point2::new(r!(0), r!(1 / 4))))
            );
            let equality = || point.same_point(&target, &policy);
            assert_eq!(
                with_refused_workspace(slots, 0, equality),
                Classification::Uncertain(StorageUnavailable)
            );
            assert_eq!(equality(), Classification::Decided(true));
            for (a, b) in [(&circle, &tangent), (&tangent, &circle)] {
                let cross = || curve_tangent_cross_sign(a, b, &policy);
                let opposite = || curve_tangents_are_opposite(a, b, &policy);
                assert_eq!(
                    with_refused_workspace(slots, 0, cross),
                    Classification::Uncertain(StorageUnavailable)
                );
                assert_eq!(
                    with_refused_workspace(slots, 0, opposite),
                    Classification::Uncertain(StorageUnavailable)
                );
                assert_eq!(cross(), Classification::Decided(RealSign::Zero));
                assert_eq!(opposite(), Classification::Decided(false));
            }
            for (first, second, order) in [
                (&circle, &down, Ordering::Less),
                (&down, &circle, Ordering::Greater),
            ] {
                let turn = || tangent.compare_filled_left_turn(first, second, &policy);
                assert_eq!(
                    with_refused_workspace(slots, 0, turn),
                    Classification::Uncertain(StorageUnavailable)
                );
                assert_eq!(
                    with_refused_workspace(slots, 1, turn),
                    Classification::Uncertain(StorageUnavailable)
                );
                assert_eq!(turn(), Classification::Decided(order));
            }
        }
    }
}

/// The counterclockwise tangent is (s, 0) at the radial image (0, 1−s).
/// Reversing either traversal negates the dot sign. The cross remains
/// zero even when the circle point has no stored Cartesian coordinates.
#[test]
fn selected_circle_contact_reuses_witness_for_opposition() {
    for scale in [r!(1), r!(3 / 4), -r!(3 / 4)] {
        for clockwise in [false, true] {
            for direction in [RealSign::Positive, RealSign::Negative] {
                let (circle, tangent) = selected_circle_tangents(&scale, clockwise, direction);
                let reversed =
                    (scale == -r!(3 / 4)) ^ clockwise ^ (direction == RealSign::Negative);
                for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
                    crate::evaluate_under(policy.predicate_policy(), || {
                        for (a, b) in [(&circle, &tangent), (&tangent, &circle)] {
                            assert_eq!(
                                curve_tangent_cross_sign(a, b, &policy),
                                Classification::Decided(RealSign::Zero)
                            );
                            assert_eq!(
                                curve_tangents_are_opposite(a, b, &policy),
                                Classification::Decided(reversed)
                            );
                        }
                    })
                    .certified()
                    .unwrap();
                }
            }
        }
    }
}

/// Transport a parabola’s tangent through signed concentric scaling and similarities.
/// Only the parallel at distance 1 minus the scale inherits the double contact. Check
/// direction separately on both sides of normal reversal and through a native arc
/// offset.
#[test]
fn concentric_circle_contacts_keep_directions_without_false_incidence() {
    use crate::rational_bezier::RationalQuadraticCircleTangentContact2 as Contact;
    use crate::test_support::decided;
    let (parallel, circle) = parabola_circle_contact();
    let policy = &CurveContext::STRICT;
    for scale in [q(3, 4), q(-3, 4), Real::one()] {
        let image =
            crate::rational_bezier::RationalQuadraticCircle2::concentric_image(&circle, &scale)
                .unwrap();
        let point = Point2::new(Real::zero(), Real::one() - &scale);
        assert_eq!(point.distance_squared(&image.center), image.radius_squared);
        // These different parallel distances preserve direction. Their
        // t=0 points lie off every circle image tested here.
        // Direction evidence is relative to the source tangent on either
        // side of a parallel's normal reversal (at q = 1/2 here).
        for query_distance in [q(1, 8), q(3, 4)] {
            let query = parallel.with_distance(query_distance).unwrap();
            assert_ne!(
                query
                    .point_at(&Real::zero())
                    .unwrap()
                    .distance_squared(&image.center),
                image.radius_squared
            );
            assert!(decided(image.parallel_tangent_contacts_for(&query, policy)).is_empty());
            // The concentric image is incident to the shifted parallel at
            // q' = 1-s, including continuation across the circle center.
            let incident = parallel.with_distance(Real::one() - &scale).unwrap();
            let contacts = decided(image.parallel_tangent_contacts_for(&incident, policy));
            let [contact] = contacts.as_slice() else {
                panic!("one transported tangent incidence");
            };
            assert_eq!(contact.parameter, Real::zero());
            assert_eq!(contact.point, point);
            assert_eq!(contact.eliminant_root_multiplicity, 2);
            assert_eq!(incident.point_at(&Real::zero()).unwrap(), point);
            for clockwise in [false, true] {
                let tangent = CurveTangent2::CircularPoint {
                    point: point.clone().into(),
                    circle: triomphe::Arc::clone(&image),
                    clockwise,
                };
                for direction in [RealSign::Positive, RealSign::Negative] {
                    let other = CurveTangent2::RetainedParallel {
                        parallel: query.clone(),
                        source_parallel: parallel.clone(),
                        source_range: CurveParameterRange2::unit(),
                        parameter: BezierParameter2::Exact(Real::zero()),
                        selected_source_parameter: None,
                        source_direction: direction,
                    };
                    for (first, second) in [(&tangent, &other), (&other, &tangent)] {
                        assert_eq!(
                            curve_tangent_cross_sign(first, second, policy),
                            Classification::Decided(RealSign::Zero)
                        );
                        let opposite =
                            (scale == q(-3, 4)) ^ clockwise ^ (direction == RealSign::Negative);
                        assert_eq!(
                            curve_tangents_are_opposite(first, second, policy),
                            Classification::Decided(opposite)
                        );
                    }
                }
            }
            assert_eq!(
                decided(image.parallel_tangent_direction_witness(
                    &point.clone().into(),
                    &query,
                    &BezierParameter2::Exact(q(1, 2)),
                    policy,
                )),
                None
            );
            let changed = QuadraticBezier2::new(p(0, 0), Point2::new(q(1, 2), q(1, 2)), p(1, 2))
                .parallel_left(q(1, 8))
                .unwrap();
            assert_eq!(
                decided(image.parallel_tangent_direction_witness(
                    &point.clone().into(),
                    &changed,
                    &BezierParameter2::Exact(Real::zero()),
                    policy,
                )),
                None
            );
            let distinct_point = image.center.translated(scale.clone(), Real::zero());
            assert_eq!(
                decided(image.parallel_tangent_direction_witness(
                    &distinct_point.into(),
                    &query,
                    &BezierParameter2::Exact(Real::zero()),
                    policy,
                )),
                None
            );
            for entries in [[3, -4, 4, 3, 7, -2], [3, 4, 4, -3, 1, 5]] {
                let [a, b, c, d, x, y] = entries.map(Real::from);
                let transform = crate::Similarity2::try_from_real_affine(a, b, c, d, x, y).unwrap();
                let transformed = image.transform_similarity(&transform).unwrap();
                let mapped_incident = incident.transform_similarity(&transform).unwrap();
                let mapped_contacts =
                    decided(transformed.parallel_tangent_contacts_for(&mapped_incident, policy));
                let [mapped_contact] = mapped_contacts.as_slice() else {
                    panic!("similarity must preserve the transported tangent incidence");
                };
                assert_eq!(
                    mapped_contact.point,
                    point.transform_similarity(&transform).unwrap()
                );
                assert_eq!(mapped_contact.parameter, Real::zero());
                assert_eq!(
                    decided(transformed.parallel_tangent_direction_witness(
                        &point.transform_similarity(&transform).unwrap().into(),
                        &query.transform_similarity(&transform).unwrap(),
                        &BezierParameter2::Exact(Real::zero()),
                        policy,
                    )),
                    Some(point.transform_similarity(&transform).unwrap())
                );
            }
        }
    }
    let first =
        crate::rational_bezier::RationalQuadraticCircle2::concentric_image(&circle, &q(3, 4))
            .unwrap();
    let repeated =
        crate::rational_bezier::RationalQuadraticCircle2::concentric_image(&first, &Real::from(-2))
            .unwrap();
    let Some([Contact::Concentric { source, scale }]) = repeated.tangent_contacts.as_deref() else {
        panic!("one normalized concentric construction edge");
    };
    assert!(triomphe::Arc::ptr_eq(source, &circle));
    assert_eq!(scale, &q(-3, 2));
    assert_eq!(
        decided(repeated.parallel_tangent_direction_witness(
            &Point2::new(Real::zero(), q(5, 2)).into(),
            &parallel,
            &BezierParameter2::Exact(Real::zero()),
            policy,
        )),
        Some(Point2::new(Real::zero(), q(5, 2)))
    );

    let arc = CircularArc2::new_with_certified_radius(
        p(0, 0),
        p(1, 1),
        p(0, 1),
        Real::one(),
        false,
        None,
    )
    .unwrap()
    .with_retained_circular_conic(Some(circle));
    let source = BezierSubcurve2::RationalQuadratic(
        arc.rational_bezier_decomposition().unwrap().spans()[0]
            .curve()
            .clone(),
    );
    let Classification::Decided(offset) =
        exact_offset_span_from_native_arc(&source, &arc, &q(1, 4), policy).unwrap()
    else {
        panic!("native circle offset");
    };
    let Some(CurveTangent2::CircularPoint { point, circle, .. }) = offset.start_tangent else {
        panic!("native offset must retain its circle contact");
    };
    assert_eq!(
        point.coordinates(),
        Some(&Point2::new(Real::zero(), q(1, 4)))
    );
    assert_eq!(
        decided(circle.parallel_tangent_direction_witness(
            &point,
            &parallel,
            &BezierParameter2::Exact(Real::zero()),
            policy
        )),
        point.coordinates().cloned()
    );
}

/// Check exact normalization of the sine and cosine square identity, then
/// return a different zero whose sign still needs the terminal policy.
fn terminally_unresolved_zero() -> Real {
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    let original = &sine * &sine + &cosine * &cosine - Real::one();
    // Preserve the original identity as a newly certified proof case.
    assert_eq!(
        original.exact_rational_normal_form(),
        Some(hyperreal::Rational::zero())
    );
    // A separate angle-addition identity retains the terminal-policy control.
    crate::test_support::terminally_unresolved_zero()
}

/// On the exterior chart starting at 3, certify the negative denominator and incidence
/// at √10. A rightward ray from (−4, −44/5) crosses once. Reversing the span reverses
/// that winding for both scalar and selected query points.
#[test]
fn algebraic_ray_queries_keep_exterior_roots_and_denominator_orientation() {
    use crate::test_support::{decided, decided_ok};

    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        policy.strict_predicate_pass(|| {
            let root = |coefficients: &[i32], lower, upper| {
                let polynomial = decided(
                    BezierParameterPolynomial::try_new_power_basis_with_policy(
                        coefficients.iter().copied().map(Real::from).collect(),
                        &policy,
                    )
                    .unwrap(),
                );
                let interval = decided(
                    BezierParameterInterval::try_new_with_policy(lower, upper, &policy).unwrap(),
                );
                decided(
                    BezierAlgebraicParameter2::try_isolate_with_policy(
                        polynomial, interval, &policy,
                    )
                    .unwrap(),
                )
            };
            // C(t)=(t/(2-t),t²/(2-t)). All authored control weights
            // are positive, but its denominator is negative after t=2.
            let curve = RationalBezier2::try_new(
                vec![p(0, 0), Point2::new(q(1, 3), Real::zero()), p(1, 1)],
                vec![Real::one(), q(3, 4), q(1, 2)],
            )
            .unwrap();
            let selected_end = root(&[-10, 0, 1], q(31, 10), q(16, 5));
            let boundary = crate::tests::decided(
                curve
                    .point_at_algebraic_parameter(&selected_end, &policy)
                    .unwrap(),
            );
            let boundary = decided_ok(boundary.predicate_evaluator(&policy));
            for end in [
                BezierParameter2::Exact(q(16, 5)),
                BezierParameter2::Algebraic(selected_end.clone()),
            ] {
                let range = CurveParameterRange2::new_validated(
                    BezierParameter2::Exact(Real::from(3)).into(),
                    end.into(),
                );
                assert_eq!(
                    curve.denominator_sign(&range),
                    Classification::Decided(RealSign::Negative)
                );
                for reversed in [false, true] {
                    let source = CurveSupport2::Bezier(BezierSubcurve2::Rational(curve.clone()))
                        .restrict_certified(range.clone(), None, reversed, &policy)
                        .unwrap();
                    let fragment =
                        decided_ok(retained_fragment_algebraic_ray_curve(&source, &policy));
                    assert_eq!(
                        algebraic_point_on_rational_fragment(&fragment, &boundary, &policy)
                            .unwrap(),
                        Classification::Decided(true),
                        "incidence must retain the exterior selected endpoint"
                    );
                    // The rightward ray from (-4,-44/5) crosses once at
                    // t=(22-2sqrt(11))/5, strictly between 3 and sqrt(10).
                    // The linear owner refines to an Exact scalar; the
                    // quadratic owner exercises selected-fiber replay.
                    for equation in [&[-3, 4][..], &[-1, 0, 2][..]] {
                        let parameter = root(equation, q(1, 2), Real::one());
                        let point = RationalBezierAlgebraicPointImage2::from_retained_expression(
                            parameter.clone(),
                            crate::bezier_algebraic_image::parameter_representation(
                                &parameter, &policy,
                            )
                            .unwrap(),
                            vec![Real::from(-4)],
                            vec![q(-44, 5)],
                            vec![Real::one()],
                            "exact constant query in a selected field",
                        )
                        .unwrap();
                        let predicate = decided_ok(point.predicate_evaluator(&policy));
                        assert_eq!(
                            algebraic_point_rational_curve_ray_winding(
                                &fragment,
                                &predicate,
                                &Real::one(),
                                &Real::zero(),
                                &policy,
                            )
                            .unwrap(),
                            Classification::Decided(if reversed { -1 } else { 1 }),
                            "the retained span owns one crossing with its actual denominator sign"
                        );
                    }
                }
            }
        });
    }
}

/// Even with certified joins, both constructors reject empty chains, mismatched counts
/// and repeated graph indices. Distinct pieces of one source survive in traversal order.
#[test]
fn certified_boundary_constructors_validate_arrangement_sources() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let fragments = [(p(0, 0), p(1, 0)), (p(1, 0), p(0, 0))]
            .into_iter()
            .map(|(start, end)| BezierSplitFragment2::Materialized {
                start: BezierParameter2::Exact(Real::zero()),
                end: BezierParameter2::Exact(Real::one()),
                curve: BezierSubcurve2::Quadratic(QuadraticBezier2::new(
                    start.clone(),
                    start.lerp(&end, q(1, 2)),
                    end,
                )),
            })
            .collect();
        let boundary = CurveRegionBoundaryLoop2::new(fragments, &policy).unwrap();
        for sources in [
            Vec::new(),
            vec![CurveRegionFragmentSource2::new(0, 0, 0)],
            vec![
                CurveRegionFragmentSource2::new(0, 0, 0),
                CurveRegionFragmentSource2::new(0, 1, 0),
            ],
        ] {
            assert!(matches!(
                CurveRegionBoundaryLoop2::try_new_from_certified_arrangement_chain(
                    boundary.fragments.clone(),
                    sources.clone(),
                    &policy
                ),
                Err(CurveError::Topology(_))
            ));
            assert!(matches!(
                CurveRegionBoundaryLoop2::try_new_from_certified_connected_chain(
                    boundary.fragments.clone(),
                    Some(sources),
                    &policy
                ),
                Err(CurveError::Topology(_))
            ));
        }
        let sources = vec![
            CurveRegionFragmentSource2::new(7, 3, 0),
            CurveRegionFragmentSource2::new(8, 3, 1),
        ];
        for result in [
            CurveRegionBoundaryLoop2::try_new_from_certified_arrangement_chain(
                boundary.fragments.clone(),
                sources.clone(),
                &policy,
            ),
            CurveRegionBoundaryLoop2::try_new_from_certified_connected_chain(
                boundary.fragments.clone(),
                Some(sources.clone()),
                &policy,
            ),
        ] {
            let result = result.unwrap();
            assert_eq!(result.len(), 2);
            assert_eq!(result.arrangement_sources(), Some(sources.as_slice()));
        }
        assert!(matches!(
            CurveRegionBoundaryLoop2::try_new_from_certified_arrangement_chain(
                Vec::new(),
                Vec::new(),
                &policy
            ),
            Err(CurveError::Topology(_))
        ));
        assert!(matches!(
            CurveRegionBoundaryLoop2::try_new_from_certified_connected_chain(
                Vec::new(),
                Some(Vec::new()),
                &policy
            ),
            Err(CurveError::Topology(_))
        ));
    }
}

/// Two nested squares cannot claim the same graph fragment, even when their source
/// curves differ and each loop passes local validation.
#[test]
fn retained_region_constructor_rejects_reused_arrangement_sources_across_loops() {
    let boundary = |vertices: &[Point2], sources| {
        let fragments = (0..vertices.len())
            .map(|i| {
                let start = &vertices[i];
                let end = &vertices[(i + 1) % vertices.len()];
                BezierSplitFragment2::Materialized {
                    start: BezierParameter2::Exact(Real::zero()),
                    end: BezierParameter2::Exact(Real::one()),
                    curve: BezierSubcurve2::Quadratic(QuadraticBezier2::new(
                        start.clone(),
                        start.lerp(end, q(1, 2)),
                        end.clone(),
                    )),
                }
            })
            .collect();
        let boundary = CurveRegionBoundaryLoop2::new(fragments, &CurveContext::STRICT).unwrap();
        CurveRegionBoundaryLoop2::try_new_from_certified_arrangement_chain(
            boundary.fragments,
            sources,
            &CurveContext::STRICT,
        )
        .unwrap()
    };
    let outer = boundary(
        &[p(0, 0), p(6, 0), p(6, 6), p(0, 6)],
        vec![
            CurveRegionFragmentSource2::new(0, 0, 0),
            CurveRegionFragmentSource2::new(1, 0, 1),
            CurveRegionFragmentSource2::new(2, 0, 2),
            CurveRegionFragmentSource2::new(3, 0, 3),
        ],
    );
    let inner = boundary(
        &[p(2, 2), p(4, 2), p(4, 4), p(2, 4)],
        vec![
            CurveRegionFragmentSource2::new(0, 1, 0),
            CurveRegionFragmentSource2::new(4, 1, 1),
            CurveRegionFragmentSource2::new(5, 1, 2),
            CurveRegionFragmentSource2::new(6, 1, 3),
        ],
    );
    assert!(matches!(
        CurveRegion2::new(vec![outer, inner]),
        Err(CurveError::Topology(_))
    ));
}

/// Convert a two-arc quadratic lens and check that unified admission rejects a second
/// copy of the same boundary.
#[test]
fn native_boundary_loops_convert_into_unified_region_validation() {
    let boundary = BezierBoundaryLoop2 {
        fragments: vec![
            BezierSubcurve2::Quadratic(QuadraticBezier2::new(p(0, 0), p(1, 1), p(2, 0))),
            BezierSubcurve2::Quadratic(QuadraticBezier2::new(p(2, 0), p(1, -1), p(0, 0))),
        ],
    };
    let boundary: CurveRegionBoundaryLoop2 = boundary.into();
    assert!(matches!(
        CurveRegion2::new(vec![boundary.clone(), boundary]),
        Err(CurveError::Topology(_))
    ));
}

/// Two copies of the same closed chord walk must fail admission even without graph
/// indices to expose the duplication.
#[test]
fn retained_region_constructor_rejects_duplicate_boundary_loops() {
    let chord = |start: Point2, end: Point2| {
        let Classification::Decided(chord) =
            crate::BezierAlgebraicChord2::try_new(start.into(), end.into(), &CurveContext::STRICT)
                .unwrap()
        else {
            panic!("an exact chord is represented");
        };
        BezierSplitFragment2::AlgebraicChord(chord)
    };
    let boundary = CurveRegionBoundaryLoop2::new(
        vec![chord(p(0, 0), p(1, 0)), chord(p(1, 0), p(0, 0))],
        &CurveContext::STRICT,
    )
    .unwrap();
    assert!(matches!(
        CurveRegion2::new(vec![boundary.clone(), boundary]),
        Err(CurveError::Topology(_))
    ));
}

/// Trim the affine quadratic at √2/2 and recover the selected endpoint (√2, 0) directly.
/// Reversing the fragment exchanges the endpoints.
#[test]
fn selected_fiber_line_images_reuse_exact_real_endpoints_in_both_directions() {
    let half_root_two = (Real::from(2).sqrt().unwrap() / Real::from(2)).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let Classification::Decided(polynomial) =
            BezierParameterPolynomial::try_new_power_basis_with_policy(
                vec![-&half_root_two, Real::one()],
                &policy,
            )
            .unwrap()
        else {
            panic!("exact scalar-tower polynomial");
        };
        let Classification::Decided(interval) =
            BezierParameterInterval::try_new_with_policy(q(1, 2), Real::one(), &policy).unwrap()
        else {
            panic!("ordered root interval");
        };
        let Classification::Decided(parameter) =
            BezierAlgebraicParameter2::try_isolate_with_policy(polynomial, interval, &policy)
                .unwrap()
        else {
            panic!("unique exact scalar root");
        };
        let curve = Curve2::try_from(QuadraticBezier2::new(p(0, 0), p(1, 0), p(2, 0)))
            .unwrap()
            .subcurve_with_policy(
                Real::zero().into(),
                BezierParameter2::Algebraic(parameter).into(),
                &policy,
            )
            .unwrap()
            .into_value();
        let spans = curve
            .source_spans(&policy, CurveOperation2::Subdivision)
            .unwrap();
        assert_eq!(spans.len(), 1);
        assert!(matches!(
            spans[0].fragment,
            BezierSplitFragment2::SelectedFiber(_)
        ));
        let expected = (
            p(0, 0),
            Point2::new(Real::from(2) * &half_root_two, Real::zero()),
        );
        assert_eq!(
            retained_line_fragment_endpoints(&spans[0].fragment, &policy).unwrap(),
            Classification::Decided(expected.clone())
        );
        assert_eq!(
            retained_line_fragment_endpoints(&spans[0].fragment.reversed().unwrap(), &policy)
                .unwrap(),
            Classification::Decided((expected.1, expected.0))
        );
    }
}

/// The quartic fits its full line segment but leaves the segment spanned by its values
/// at 1/5 and 4/5. Decline native reconstruction on that trim.
#[test]
fn selected_fiber_line_image_fit_rejects_nonmonotone_subrange_excursions() {
    // x(t)=4t(1-t)^3+t^4 stays in [0,1] on the full source chart,
    // but its [1/5,4/5] restriction leaves the interval of its endpoints.
    let source = RationalBezier2::try_new(
        vec![p(0, 0), p(1, 0), p(0, 0), p(0, 0), p(1, 0)],
        vec![Real::one(); 5],
    )
    .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let start = q(1, 5);
        let end = q(4, 5);
        let Classification::Decided(first) = source.point_at_classified(&start, &policy) else {
            panic!("finite start");
        };
        let Classification::Decided(last) = source.point_at_classified(&end, &policy) else {
            panic!("finite end");
        };
        let fragment = BezierSplitFragment2::SelectedFiber(
            crate::bezier_split::BezierSelectedFiberFragment2::new(
                BezierSelectedFiberSource2::Rational(source.clone()),
                CurveParameterRange2::new_validated(start.into(), end.into()),
                first.into(),
                last.into(),
            ),
        );
        assert!(matches!(
            source.fit_exact_line_image_with_policy(&policy).unwrap(),
            Classification::Decided(BezierLineImageFitRelation::Fit(_))
        ));
        assert_eq!(
            retained_line_fragment_endpoints(&fragment, &policy).unwrap(),
            Classification::Uncertain(UncertaintyReason::Unsupported)
        );
    }
}

/// A line fit on the original chart cannot bound an arbitrary trim by its endpoints.
/// The same source also has a monotone trim with an exactly recoverable line image.
#[test]
fn retained_line_reconstruction_checks_the_consumed_range() {
    let source = RationalBezier2::try_new(
        vec![p(0, 0), p(2, 0), p(1, 0), p(0, 0), p(2, 0)],
        vec![Real::one(); 5],
    )
    .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (a, b, expected) in [
            (q(1, 4), q(3, 4), None),
            (
                Real::zero(),
                q(1, 4),
                Some((p(0, 0), Point2::new(q(17, 16), Real::zero()))),
            ),
        ] {
            let range = BezierParameterRange2::new_validated(
                BezierParameter2::Exact(a),
                BezierParameter2::Exact(b),
            );
            let retained = BezierSplitFragment2::RetainedBezier {
                source_curve: BezierSubcurve2::Rational(source.clone()),
                reversed: false,
                start: range.start().clone(),
                end: range.end().clone(),
                start_image: None,
                end_image: None,
            };
            let parallel = BezierSplitFragment2::AnalyticParallel(
                crate::BezierParallelFragment2::from_certified_range(
                    source.parallel_left(Real::zero()).unwrap(),
                    range,
                    false,
                ),
            );
            for fragment in [retained, parallel] {
                for reversed in [false, true] {
                    let fragment = if reversed {
                        fragment.reversed().unwrap()
                    } else {
                        fragment.clone()
                    };
                    let expected = match expected.clone() {
                        Some((start, end)) if reversed => Classification::Decided((end, start)),
                        Some(points) => Classification::Decided(points),
                        None => Classification::Uncertain(UncertaintyReason::Unsupported),
                    };
                    assert_eq!(
                        retained_line_fragment_endpoints(&fragment, &policy).unwrap(),
                        expected
                    );
                    assert_eq!(
                        retained_native_fragment_segment(&fragment, &policy)
                            .unwrap()
                            .map(|segment| { (segment.start().clone(), segment.end().clone()) }),
                        expected,
                    );
                    let curve = Curve2::from_retained_fragment(fragment).unwrap();
                    match expected {
                        Classification::Decided((start, end)) => {
                            let native = curve.native_segment().unwrap();
                            assert_eq!(native.segment().start(), &start);
                            assert_eq!(native.segment().end(), &end);
                        }
                        Classification::Uncertain(reason) => assert!(matches!(
                            curve.native_segment(), Err(ExactCurveError::Blocked(blocker)) if blocker.reason() == reason
                        )),
                    }
                }
            }
        }
    }
}

/// Extract the sole material component of a square sixteen times. Each result must stay
/// certified and share the original region storage.
#[test]
fn material_component_reentry_shares_single_region_evidence() {
    let vertices = [p(0, 0), p(4, 0), p(4, 4), p(0, 4)];
    let path = CurvePath2::try_new(
        (0..4)
            .map(|i| {
                LineSeg2::try_new(vertices[i].clone(), vertices[(i + 1) % 4].clone())
                    .unwrap()
                    .try_into()
                    .unwrap()
            })
            .collect(),
    )
    .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let region = CurveRegion2::try_from_boundary_paths_with_policy(
            std::slice::from_ref(&path),
            crate::FillRule::EvenOdd,
            &policy,
        )
        .unwrap()
        .into_value();
        let mut current = region.clone();
        for _ in 0..16 {
            let outcome = current.material_components_with_policy(&policy).unwrap();
            assert_eq!(outcome.certainty, CurveCertainty::Certified);
            assert_eq!(outcome.value.len(), 1);
            current = outcome.into_value().pop().unwrap();
            assert!(Shared::ptr_eq(&region.data, &current.data));
        }
    }
}

/// A materialized cubic turns left in its local chart. Retained, parallel and selected
/// spans on the exterior interval from 2 to 3 turn right until reversed.
#[test]
fn retained_fragment_turn_certificates_own_the_consumed_range() {
    // P(t)=(t,t²-t³/3) has turning polynomial 2-2t and nonzero
    // x derivative. It turns left on [0,1] and right on [2,3].
    let source = CubicBezier2::new(
        p(0, 0),
        Point2::new(q(1, 3), Real::zero()),
        Point2::new(q(2, 3), q(1, 3)),
        Point2::new(Real::one(), q(2, 3)),
    );
    let rational =
        RationalBezier2::try_from_subcurve(&BezierSubcurve2::Cubic(source.clone())).unwrap();
    let native = BezierSplitFragment2::Materialized {
        start: BezierParameter2::Exact(Real::from(2)),
        end: BezierParameter2::Exact(Real::from(3)),
        curve: BezierSubcurve2::Cubic(source.clone()),
    };
    let range = BezierParameterRange2::new_validated(
        BezierParameter2::Exact(Real::from(2)),
        BezierParameter2::Exact(Real::from(3)),
    );
    let fragments = [
        BezierSplitFragment2::RetainedBezier {
            reversed: false,
            start: range.start().clone(),
            end: range.end().clone(),
            source_curve: BezierSubcurve2::Cubic(source.clone()),
            start_image: None,
            end_image: None,
        },
        BezierSplitFragment2::AnalyticParallel(
            crate::BezierParallelFragment2::from_certified_range(
                source.parallel_left(Real::zero()).unwrap(),
                range.clone(),
                false,
            ),
        ),
        BezierSplitFragment2::SelectedFiber(
            crate::bezier_split::BezierSelectedFiberFragment2::new(
                BezierSelectedFiberSource2::Rational(rational),
                CurveParameterRange2::from_bezier_range(range),
                Point2::new(Real::from(2), q(4, 3)).into(),
                p(3, 0).into(),
            ),
        ),
    ];
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        // Materialized provenance bounds do not replace its own local chart.
        assert!(fragment_certifies_nonnegative_turn(&native, &policy).unwrap());
        for fragment in &fragments {
            assert!(
                !fragment_certifies_nonnegative_turn(fragment, &policy).unwrap(),
                "the exterior fragment turns strictly right"
            );
            assert!(
                fragment_certifies_nonnegative_turn(&fragment.reversed().unwrap(), &policy)
                    .unwrap(),
                "reversing the exterior range makes its turning positive"
            );
        }
    }
}

/// The opposite weights give a pole at 1/2. Both evaluation and admission across that
/// pole must report a boundary blocker even at zero distance.
#[test]
fn zero_distance_parallel_admission_excludes_source_poles() {
    let source =
        RationalBezier2::try_new(vec![p(0, 0), p(1, 1)], vec![Real::one(), -Real::one()]).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let parallel = source.parallel_left(Real::zero()).unwrap();
        assert_eq!(
            parallel.point_at_with_policy(&q(1, 2), &policy).unwrap(),
            Classification::Uncertain(UncertaintyReason::Boundary)
        );
        let range = BezierParameterRange2::new_validated(
            BezierParameter2::Exact(Real::zero()),
            BezierParameter2::Exact(Real::one()),
        );
        assert!(
            matches!(
                crate::BezierParallelFragment2::try_new(parallel, range, &policy).unwrap(),
                Classification::Uncertain(UncertaintyReason::Boundary)
            ),
            "a zero-distance fragment still needs a finite source throughout its range"
        );
    }
}

/// Admit finite trims beyond a pole in either direction. Zero distance keeps stationary
/// and constant images without a normal. A unit parabola offset requires splitting at
/// both interior cusps and retains each selected endpoint.
#[test]
fn finite_parallel_admission_preserves_regular_and_zero_distance_images() {
    let range = |start: Real, end: Real| {
        BezierParameterRange2::new_validated(
            BezierParameter2::Exact(start),
            BezierParameter2::Exact(end),
        )
    };
    let rational =
        RationalBezier2::try_new(vec![p(0, 0), p(1, 1)], vec![Real::one(), -Real::one()]).unwrap();
    let stationary = QuadraticBezier2::new(p(4, 0), p(2, 0), p(1, 0));
    let constant =
        RationalBezier2::try_new(vec![p(3, 7), p(3, 7)], vec![Real::one(), Real::from(2)]).unwrap();
    let parabola = QuadraticBezier2::new(p(0, 4), Point2::new(q(1, 2), Real::from(2)), p(1, 1));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reverse in [false, true] {
            for distance in [Real::zero(), q(1, 10)] {
                let parallel = rational.parallel_left(distance).unwrap();
                let range = if reverse {
                    range(Real::from(3), Real::from(2))
                } else {
                    range(Real::from(2), Real::from(3))
                };
                let Classification::Decided(fragment) =
                    crate::BezierParallelFragment2::try_new(parallel, range, &policy).unwrap()
                else {
                    panic!("a pole outside the finite range cannot block admission")
                };
                assert_eq!(fragment.is_reversed(), reverse);
                assert_eq!(
                    fragment.range().scalar_endpoints(),
                    Some((&Real::from(2), &Real::from(3)))
                );
                assert!(matches!(
                    fragment.representative_point(&policy).unwrap(),
                    Classification::Decided(_)
                ));
            }
        }
        let Classification::Decided(fragment) = crate::BezierParallelFragment2::try_new(
            stationary.parallel_left(Real::zero()).unwrap(),
            range(Real::one(), Real::from(3)),
            &policy,
        )
        .unwrap() else {
            panic!("zero distance preserves a stationary source")
        };
        assert_eq!(
            fragment
                .parallel()
                .point_at_with_policy(&Real::from(2), &policy)
                .unwrap(),
            Classification::Decided(p(0, 0))
        );
        assert!(
            !fragment_certifies_nonnegative_turn(
                &BezierSplitFragment2::AnalyticParallel(fragment),
                &policy
            )
            .unwrap(),
            "source stationarity in the active range prevents a convexity shortcut"
        );
        assert!(matches!(
            crate::BezierParallelFragment2::try_new(
                stationary.parallel_left(Real::one()).unwrap(),
                range(Real::one(), Real::from(3)),
                &policy,
            ),
            Err(CurveError::Topology(_))
        ));
        let Classification::Decided(fragment) = crate::BezierParallelFragment2::try_new(
            constant.parallel_left(Real::zero()).unwrap(),
            range(Real::from(2), Real::from(3)),
            &policy,
        )
        .unwrap() else {
            panic!("zero distance preserves a finite constant image")
        };
        assert_eq!(
            fragment.representative_point(&policy).unwrap(),
            Classification::Decided(p(3, 7))
        );
        assert!(matches!(
            crate::BezierParallelFragment2::try_new(
                constant.parallel_left(Real::one()).unwrap(),
                range(Real::from(2), Real::from(3)),
                &policy,
            )
            .unwrap(),
            Classification::Uncertain(UncertaintyReason::Boundary)
        ));

        let parallel = parabola.parallel_left(Real::one()).unwrap();
        let active_range = range(Real::one(), Real::from(3));
        assert!(
            matches!(
                crate::BezierParallelFragment2::try_new(
                    parallel.clone(),
                    active_range.clone(),
                    &policy,
                ),
                Err(CurveError::Topology(_))
            ),
            "interior cusps still require splitting"
        );
        let Classification::Decided(analysis) = parallel
            .singularity_analysis_with_policy(
                &CurveParameterRange2::from_bezier_range(active_range),
                &policy,
            )
            .unwrap()
        else {
            panic!("finite cusp analysis")
        };
        assert_eq!(analysis.parallel_cusps().len(), 2);
        let parameters = [
            BezierParameter2::Exact(Real::one()),
            analysis.parallel_cusps()[0].clone(),
            analysis.parallel_cusps()[1].clone(),
            BezierParameter2::Exact(Real::from(3)),
        ];
        for endpoints in parameters.windows(2) {
            let Classification::Decided(fragment) = crate::BezierParallelFragment2::try_new(
                parallel.clone(),
                BezierParameterRange2::new_validated(endpoints[0].clone(), endpoints[1].clone()),
                &policy,
            )
            .unwrap() else {
                panic!("cusp endpoints retain their exact boundary authority")
            };
            assert_eq!(fragment.range().start(), &endpoints[0]);
            assert_eq!(fragment.range().end(), &endpoints[1]);
            assert!(matches!(
                fragment.representative_point(&policy).unwrap(),
                Classification::Decided(_)
            ));
        }
    }
}

/// Cast rays from both sides of a circular boundary in materialized and retained charts.
/// Reversal flips the interior winding while the exterior winding stays zero.
#[test]
fn boundary_side_rays_preserve_winding_through_reversed_source_charts() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let arc = Curve2::try_from(
            CircularArc2::try_from_center(p(1, 0), p(0, 1), p(0, 0), false).unwrap(),
        )
        .unwrap();
        let spans = arc
            .native_bezier_fragments_with_policy(&policy)
            .unwrap()
            .value;
        let source = RationalBezier2::try_from_subcurve(spans[0].native_curve()).unwrap();
        let parameter = q(1, 4);
        let Classification::Decided(point) = source.point_at_classified(&parameter, &policy) else {
            panic!("exact circle representative");
        };
        let Classification::Decided(other) = source.point_at_classified(&q(3, 4), &policy) else {
            panic!("exact second circle point");
        };
        let materialized = |curve| BezierSplitFragment2::Materialized {
            start: BezierParameter2::Exact(Real::zero()),
            end: BezierParameter2::Exact(Real::one()),
            curve,
        };
        let line = |start, end| {
            materialized(BezierSubcurve2::Quadratic(
                QuadraticBezier2::from_line_segment(LineSeg2::try_new(start, end).unwrap())
                    .unwrap(),
            ))
        };
        for retained in [false, true] {
            for reversed in [false, true] {
                let mut circle = if retained {
                    BezierSplitFragment2::SelectedFiber(
                        crate::bezier_split::BezierSelectedFiberFragment2::new(
                            BezierSelectedFiberSource2::Rational(source.clone()),
                            CurveParameterRange2::unit(),
                            p(1, 0).into(),
                            p(0, 1).into(),
                        ),
                    )
                } else {
                    materialized(BezierSubcurve2::Rational(source.clone()))
                };
                if reversed {
                    circle = circle.reversed().unwrap();
                }
                let (start, end) = if reversed {
                    (p(0, 1), p(1, 0))
                } else {
                    (p(1, 0), p(0, 1))
                };
                let boundary = CurveRegionBoundaryLoop2::new(
                    vec![circle, line(end, p(0, 0)), line(p(0, 0), start)],
                    &policy,
                )
                .unwrap();
                let region = CurveRegion2::try_new_with_loop_topology(
                    vec![boundary],
                    vec![CurveRegionLoopRole::Material],
                    vec![FillRule::NonZero],
                    vec![if reversed {
                        CurveBoundaryInteriorSide2::Right
                    } else {
                        CurveBoundaryInteriorSide2::Left
                    }],
                )
                .unwrap();
                let source_parameter = CurveParameter2::from(if reversed && !retained {
                    Real::one() - &parameter
                } else {
                    parameter.clone()
                });
                for inside in [false, true] {
                    let sign = if inside { Real::one() } else { -Real::one() };
                    let crossing = if inside != reversed {
                        BezierLineCrossingDirection::PositiveToNegative
                    } else {
                        BezierLineCrossingDirection::NegativeToPositive
                    };
                    let result = region
                        .loop_windings_from_boundary_side_ray(
                            &point,
                            (other.x() - point.x()) * &sign,
                            (other.y() - point.y()) * sign,
                            true,
                            crossing,
                            0,
                            0,
                            Some(&source_parameter),
                            &policy,
                        )
                        .unwrap();
                    let result = result.map(|windings| {
                        let location = region
                            .region_location_from_loop_windings(&windings)
                            .unwrap();
                        (windings, location)
                    });
                    assert_eq!(
                        result,
                        Classification::Decided((
                            vec![if inside {
                                if reversed { -1 } else { 1 }
                            } else {
                                0
                            }],
                            if inside {
                                RegionPointLocation::Inside
                            } else {
                                RegionPointLocation::Outside
                            },
                        )),
                        "retained={retained}, reversed={reversed}, inside={inside}, policy={policy:?}"
                    );
                }
            }
        }
    }
}

/// Compare represented directions and translated chord tangents through four rotations.
/// The return ray comes last in filled-face order and tied directions compare equal.
#[test]
fn retained_and_represented_tangents_share_filled_face_order() {
    // Clockwise order from the reverse of the incoming +X ray. A return
    // along -X is last; equal directions still need higher-order evidence.
    let directions = [
        (-1, 1),
        (0, 1),
        (1, 1),
        (1, 0),
        (1, -1),
        (0, -1),
        (-1, -1),
        (-1, 0),
    ];
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for turns in 0..4 {
            let rotate = |mut x: i32, mut y: i32| {
                for _ in 0..turns {
                    (x, y) = (-y, x);
                }
                (x, y)
            };
            let (x, y) = rotate(1, 0);
            let base = CurveTangent2::RepresentedDirection((Real::from(x), Real::from(y)));
            let tangents = directions
                .iter()
                .enumerate()
                .map(|(index, &(x, y))| {
                    let (x, y) = rotate(x, y);
                    if index % 2 == 0 {
                        CurveTangent2::RepresentedDirection((Real::from(x * 3), Real::from(y * 3)))
                    } else {
                        let Classification::Decided(chord) = crate::BezierAlgebraicChord2::try_new(
                            CurvePoint2::from(p(7, -4)),
                            CurvePoint2::from(p(7 + 5 * x, -4 + 5 * y)),
                            &policy,
                        )
                        .unwrap() else {
                            panic!("the independently translated tangent chord is nonzero");
                        };
                        let Classification::Decided(tangent) = CurveTangent2::at_boundary_endpoint(
                            &BezierSplitFragment2::AlgebraicChord(chord),
                            true,
                            &policy,
                        )
                        .unwrap() else {
                            panic!("the endpoint retains the chord traversal direction");
                        };
                        tangent
                    }
                })
                .collect::<Vec<_>>();
            for (first_index, first) in tangents.iter().enumerate() {
                for (second_index, second) in tangents.iter().enumerate() {
                    let outcome = crate::policy::resolve_certified_value(&policy, |policy| {
                        base.compare_filled_left_turn(first, second, policy)
                    });
                    assert_eq!(outcome.certainty, CurveCertainty::Certified);
                    assert_eq!(
                        outcome.value,
                        Classification::Decided(first_index.cmp(&second_index))
                    );
                }
            }
        }
    }
}

/// Reversing the quadratic exchanges the stationary and regular ends. Only the regular
/// derivative supplies a tangent.
#[test]
fn boundary_tangent_does_not_assign_a_direction_to_a_stationary_endpoint() {
    let source = BezierSplitFragment2::Materialized {
        start: BezierParameter2::Exact(Real::zero()),
        end: BezierParameter2::Exact(Real::one()),
        curve: BezierSubcurve2::Quadratic(QuadraticBezier2::new(p(0, 0), p(0, 0), p(1, 1))),
    };
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let fragment = if reversed {
                source.reversed().unwrap()
            } else {
                source.clone()
            };
            assert!(matches!(
                CurveTangent2::at_boundary_endpoint(&fragment, !reversed, &policy).unwrap(),
                Classification::Uncertain(UncertaintyReason::Boundary)
            ));
            assert!(matches!(
                CurveTangent2::at_boundary_endpoint(&fragment, reversed, &policy).unwrap(),
                Classification::Decided(_)
            ));
        }
    }
}

/// The negative middle weight selects the clockwise three-quarter
/// turn from (1,0) to (0,1) on the unit circle.
fn clockwise_major_arc_chart() -> BezierSubcurve2 {
    BezierSubcurve2::RationalQuadratic(
        RationalQuadraticBezier2::try_unit_end_weights(
            p(1, 0),
            p(1, 1),
            p(0, 1),
            -Real::from(2).sqrt().unwrap() * q(1, 2),
        )
        .unwrap(),
    )
}

/// Mixed weights decline the line hull proof but admit a clockwise major circle.
/// A denied promotion in the same operation must survive both the recognizer
/// and its materialized offset consumer. A fresh budget recovers radius two.
#[test]
fn native_circle_fallback_preserves_exhaustion_and_recovers_the_major_arc() {
    use hypersolve::work_budget::{consume, with_budget};
    let curve = clockwise_major_arc_chart();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let denied = with_budget(crate::WorkBudget::ZERO, || {
            consume(crate::WorkKind::AlgebraicPromotion, 1).unwrap_err();
            assert!(matches!(
                materialized_native_subcurve_segment(&curve, &policy).unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            ));
            assert!(matches!(
                exact_offset_spans_from_materialized_curve(&curve, &Real::one(), &policy).unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            ));
        });
        assert_eq!(
            denied.result.unwrap_err().kind(),
            crate::WorkKind::AlgebraicPromotion
        );
        let Classification::Decided(Segment2::Arc(arc)) =
            materialized_native_subcurve_segment(&curve, &policy).unwrap()
        else {
            panic!("expected a major arc");
        };
        assert_eq!(arc.center(), &p(0, 0));
        assert_eq!(arc.radius_squared_ref(), &Real::one());
        assert!(arc.is_clockwise());
        let Classification::Decided(spans) =
            exact_offset_spans_from_materialized_curve(&curve, &Real::one(), &policy).unwrap()
        else {
            panic!("expected the concentric offset");
        };
        let [span] = spans.as_slice() else {
            panic!("expected one span");
        };
        assert_eq!(span.fragments.len(), 3);
        assert_eq!(
            span.offset_start.same_point(&p(2, 0).into(), &policy),
            Classification::Decided(true)
        );
        assert_eq!(
            span.offset_end.same_point(&p(0, 2).into(), &policy),
            Classification::Decided(true)
        );
    }
}

/// A native line needs one fragment and one span. A clockwise major
/// arc needs three rows for its promoted controls, weights and homogeneous
/// controls. Refuse the three-piece fragment list independently after
/// recognition so that earlier rows cannot mask the final reservation.
#[test]
fn regular_offset_native_fragments_require_storage() {
    let source = LineSeg2::try_new(p(0, 0), p(2, 0)).unwrap();
    let line = BezierSubcurve2::Quadratic(QuadraticBezier2::from_line_segment(source).unwrap());
    let arc = clockwise_major_arc_chart();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (curve, slots, skip, count) in [
            (&line, 1, 0, 1),
            (&line, 1, 1, 1),
            (&arc, 3, 0, 3),
            (&arc, 3, 1, 3),
            (&arc, 3, 2, 3),
        ] {
            let query = || exact_offset_spans_from_materialized_curve(curve, &r!(1), &policy);
            assert!(matches!(
                crate::storage::with_refused_workspace(slots, skip, query),
                Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable
                ))
            ));
            let spans = crate::test_support::decided_ok(query());
            let [span] = spans.as_slice() else {
                panic!("one native offset span")
            };
            assert_eq!(span.fragments.len(), count);
            let (start, end) = if count == 1 {
                (p(0, 1), p(2, 1))
            } else {
                (p(2, 0), p(0, 2))
            };
            assert_eq!(span.offset_start.coordinates(), Some(&start));
            assert_eq!(span.offset_end.coordinates(), Some(&end));
        }
        let Segment2::Arc(native) =
            crate::test_support::decided_ok(materialized_native_subcurve_segment(&arc, &policy))
        else {
            panic!("expected a clockwise major arc")
        };
        let query = || exact_offset_span_from_native_arc(&arc, &native, &r!(1), &policy);
        assert!(matches!(
            crate::storage::with_refused_workspace(3, 0, query),
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        ));
        let retry = crate::test_support::decided_ok(query());
        assert_eq!(retry.fragments.len(), 3);
        assert_eq!(retry.offset_start.coordinates(), Some(&p(2, 0)));
        assert_eq!(retry.offset_end.coordinates(), Some(&p(0, 2)));
    }
}

/// The cubic (3t−t³,3t²) has speed 3(1+t²) and minimum curvature
/// radius 3/2. Its unit left parallel is regular on the full chart.
fn regular_ph_cubic() -> CubicBezier2 {
    CubicBezier2::new(p(0, 0), p(1, 0), p(2, 1), p(2, 3))
}

/// A failed degree-five control net must not populate the distance
/// cache. Retry the same parallel and compare its midpoint with the
/// cubic point (11/8,3/4) translated by the unit normal (−4/5,3/5).
#[test]
fn regular_offset_ph_public_retry() {
    for skip in [0, 9] {
        let parallel = regular_ph_cubic().parallel_left(r!(1)).unwrap();
        let query = || parallel.exact_pythagorean_hodograph_offset();
        let refused = crate::storage::with_refused_workspace(6, skip, query);
        assert!(matches!(
            refused,
            Err(ExactCurveError::Blocked(blocker))
                if blocker.operation() == CurveOperation2::Offset
                    && blocker.family() == Some(CurveFamily2::AnalyticParallel)
                    && blocker.reason() == UncertaintyReason::StorageUnavailable
        ));
        let retry = query().unwrap().unwrap();
        assert_eq!(retry.speed_polynomial(), &[r!(3), r!(0), r!(3)]);
        assert_eq!(
            retry
                .curve()
                .point_at_affine_classified(&r!(1 / 2), &CurveContext::STRICT),
            Classification::Decided(Point2::new(r!(23 / 40), r!(27 / 20)))
        );
    }
}

/// Refuse a six-slot Bernstein workspace and, separately, the degree-five
/// control net. Neither refusal may publish an analytic fallback.
#[test]
fn regular_offset_ph_refusal_blocks_fallback() {
    let curve = BezierSubcurve2::Cubic(regular_ph_cubic());
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || exact_offset_spans_from_materialized_curve(&curve, &r!(1), &policy);
        for refused in [
            crate::storage::with_refused_workspace(6, 9, query),
            crate::storage::refuse_workspace_for::<crate::HomogeneousControl2, _>(6, query),
        ] {
            assert!(matches!(
                refused,
                Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable
                ))
            ));
        }
        let spans = crate::test_support::decided_ok(
            crate::evaluate_under(policy.predicate_policy(), query)
                .certified()
                .unwrap(),
        );
        let [span] = spans.as_slice() else {
            panic!("one regular span")
        };
        let [
            BezierSplitFragment2::Materialized {
                curve: BezierSubcurve2::Rational(offset),
                ..
            },
        ] = span.fragments.as_slice()
        else {
            panic!("one exact rational PH offset")
        };
        assert_eq!(offset.start(), &p(0, 1));
        assert_eq!(offset.end(), &p(1, 3));
        assert_eq!(
            offset.point_at_affine_classified(&r!(1 / 2), &policy),
            Classification::Decided(Point2::new(r!(23 / 40), r!(27 / 20)))
        );
    }
}

/// A path and a loop with the same four source fragments both need
/// space for their runs. Retry preserves traversal and loop accounting.
#[test]
fn regular_offset_run_lists_require_storage() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let region = selected_fillet_disjoint_square(&policy);
        let boundary = &region.boundary_loops()[0];
        let open = || exact_offset_span_runs_from_open_path(boundary.fragments(), &r!(1), &policy);
        let closed = || exact_offset_span_runs_from_boundary_loop(boundary, &r!(1), &policy);
        assert!(matches!(
            crate::storage::with_refused_workspace(4, 0, open),
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        ));
        assert!(matches!(
            crate::storage::with_refused_workspace(4, 0, closed),
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        ));
        let spans = crate::test_support::decided_ok(open());
        let runs = crate::test_support::decided_ok(closed());
        assert_eq!(spans.len(), 4);
        assert_eq!(runs.len(), 4);
        for ((span, (cyclic, consumed)), (start, end)) in spans.iter().zip(&runs).zip([
            (p(4, 5), p(6, 5)),
            (p(5, 4), p(5, 6)),
            (p(6, 5), p(4, 5)),
            (p(5, 6), p(5, 4)),
        ]) {
            assert_eq!(*consumed, 1);
            for piece in [span, cyclic] {
                assert_eq!(piece.offset_start.coordinates(), Some(&start));
                assert_eq!(piece.offset_end.coordinates(), Some(&end));
            }
        }
    }
}

/// The first signed side of a butt-capped stroke needs both Bernstein
/// rows and six homogeneous controls. Either refusal must name the cubic.
#[test]
fn regular_offset_ph_stroke_reports_storage() {
    let path = CurvePath2::try_new(vec![Curve2::try_from(regular_ph_cubic()).unwrap()]).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || {
            CurveRegion2::stroke_path_with_policy(
                &path,
                r!(1),
                &OffsetCornerStyle2::Bevel,
                OffsetCap::Butt,
                &policy,
            )
        };
        for refused in [
            crate::storage::with_refused_workspace(6, 9, query),
            crate::storage::refuse_workspace_for::<crate::HomogeneousControl2, _>(6, query),
        ] {
            assert!(matches!(
                refused,
                Err(ExactCurveError::Blocked(blocker))
                    if blocker.operation() == CurveOperation2::Offset
                        && blocker.family() == Some(CurveFamily2::CubicBezier)
                        && blocker.reason() == UncertaintyReason::StorageUnavailable
            ));
        }
        let retry = crate::test_support::certified(query().unwrap());
        assert_eq!(retry.boundary_loops().len(), 1);
    }
}

/// The retained line translates by (0,1). Either the control or weight
/// allocation may be refused before publishing the speed certificate.
#[test]
fn regular_offset_ph_line_requires_both_arrays() {
    for skip in [0, 1] {
        let line = LineSeg2::try_new(p(0, 0), p(2, 0)).unwrap();
        let parallel = QuadraticBezier2::from_line_segment(line)
            .unwrap()
            .parallel_left(r!(1))
            .unwrap();
        let query = || parallel.exact_pythagorean_hodograph_offset();
        assert!(matches!(
            crate::storage::with_refused_workspace(3, skip, query),
            Err(ExactCurveError::Blocked(blocker))
                if blocker.reason() == UncertaintyReason::StorageUnavailable
        ));
        let offset = query().unwrap().unwrap();
        assert_eq!(offset.curve().start(), &p(0, 1));
        assert_eq!(offset.curve().end(), &p(2, 1));
        assert_eq!(offset.speed_polynomial(), &[r!(2)]);
    }
}

/// The parabola (t,t²) has squared speed 1+4t², so a polynomial
/// speed certificate cannot exist. Its analytic parallel stays exact.
/// At distance √2 the cusp at t=1/2 splits two oriented fragments.
#[test]
fn regular_offset_analytic_decline_and_cusp_storage() {
    use crate::test_support::{decided, decided_ok};
    let parabola = QuadraticBezier2::new(p(0, 0), Point2::new(r!(1 / 2), r!(0)), p(1, 1));
    let curve = BezierSubcurve2::Quadratic(parabola.clone());
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let low = parabola.parallel_left(r!(1 / 4)).unwrap();
        assert!(decided_ok(low.exact_pythagorean_hodograph_offset_with_policy(&policy)).is_none());
        let spans = decided_ok(exact_offset_spans_from_materialized_curve(
            &curve,
            &r!(1 / 4),
            &policy,
        ));
        let [span] = spans.as_slice() else {
            panic!("one regular span")
        };
        let [BezierSplitFragment2::AnalyticParallel(image)] = span.fragments.as_slice() else {
            panic!("analytic fallback")
        };
        assert_eq!(image.parallel(), &low);
        assert_eq!(image.range().start(), &BezierParameter2::Exact(r!(0)));
        assert_eq!(image.range().end(), &BezierParameter2::Exact(r!(1)));
        assert_eq!(
            span.offset_start.coordinates(),
            Some(&Point2::new(r!(0), r!(1 / 4)))
        );
        let distance = r!(2).sqrt().unwrap();
        let split = parabola.parallel_left(distance.clone()).unwrap();
        let cuts = [r!(0), r!(1 / 2), r!(1)].map(BezierParameter2::Exact);
        for reversed in [false, true] {
            let query = || exact_parallel_fragments(&split, &cuts, reversed);
            assert!(matches!(
                crate::storage::with_refused_workspace(2, 0, query),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            ));
            crate::test_support::after_denial(|| {
                assert!(matches!(
                    query(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                ))
            });
            let fragments = decided(query());
            assert_eq!(fragments.len(), 2);
            for (index, piece) in fragments.iter().enumerate() {
                let BezierSplitFragment2::AnalyticParallel(piece) = piece else {
                    panic!("retained split")
                };
                let i = if reversed { 1 - index } else { index };
                assert_eq!(piece.range().start(), &cuts[i]);
                assert_eq!(piece.range().end(), &cuts[i + 1]);
                assert_eq!(piece.is_reversed(), reversed);
            }
        }
        let split_spans = decided_ok(exact_offset_spans_from_materialized_curve(
            &curve, &distance, &policy,
        ));
        assert_eq!(split_spans.len(), 1);
        assert_eq!(split_spans[0].fragments.len(), 2);
    }
}

/// A reversing chart has three output spans and consumes a single
/// source slot. Refuse growth after partitioning. On retry the cyclic
/// walk charges only the first branch for the source.
#[test]
fn regular_offset_run_growth_is_transactional() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let boundary = CurveRegionBoundaryLoop2::new(
            vec![
                materialized_offset_fragment(BezierSubcurve2::Rational(reversing_line_quartic())),
                quadratic_fragment(p(2, 0), p(1, 2), p(0, 0)),
            ],
            &policy,
        )
        .unwrap();
        let open = || exact_offset_span_runs_from_open_path(boundary.fragments(), &r!(1), &policy);
        let closed = || exact_offset_span_runs_from_boundary_loop(&boundary, &r!(1), &policy);
        // Refuse the merged branch list, then the separate reservation
        // that appends all three spans to the two-slot caller buffer.
        for skip in [2, 3] {
            assert!(matches!(
                crate::storage::with_refused_workspace(3, skip, open),
                Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable
                ))
            ));
            assert!(matches!(
                crate::storage::with_refused_workspace(3, skip, closed),
                Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable
                ))
            ));
        }
        let spans = crate::test_support::decided_ok(open());
        assert_eq!(spans.len(), 4);
        let runs = crate::test_support::decided_ok(closed());
        assert_eq!(
            runs.iter().map(|(_, count)| *count).collect::<Vec<_>>(),
            [1, 0, 0, 1]
        );
        for (i, y) in [1, -1, 1].into_iter().enumerate() {
            for span in [&spans[i], &runs[i].0] {
                assert_eq!(span.offset_start.coordinates().unwrap().y(), &Real::from(y));
                assert_eq!(span.offset_end.coordinates().unwrap().y(), &Real::from(y));
            }
        }
    }
}

/// The two cusps of the unit parabola parallel need three regular
/// cells. Denying the partition or the span list must leave no prefix.
/// A fresh attempt recovers the opposite sign on the middle branch.
#[test]
fn retained_run_cusp_storage() {
    use crate::test_support::{after_denial, decided_ok};
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (parallel, fragment) =
            selected_cusp_parabola_range(CurveParameterRange2::unit(), &policy);
        let analysis = decided_ok(
            parallel.singularity_analysis_with_policy(&CurveParameterRange2::unit(), &policy),
        );
        // A refused isolation list during coalescing must not let
        // the caller proceed with only the first half of this source.
        let halves = [(r!(0), r!(1 / 2)), (r!(1 / 2), r!(1))].map(|(start, end)| {
            selected_cusp_parabola_range(
                CurveParameterRange2::new_validated(start.into(), end.into()),
                &policy,
            )
            .1
        });
        let query = || exact_offset_span_from_source_run(&halves, 0, 2, &r!(1 / 16), &policy);
        assert!(matches!(
            crate::storage::with_refused_workspace(2, 0, query),
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        ));
        let (first, consumed) = decided_ok(query());
        assert_eq!((first.len(), consumed), (2, 1));
        let partition = || analysis.regular_subranges(&policy).unwrap();
        assert!(matches!(
            crate::storage::with_refused_workspace(3, 0, partition),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        ));
        after_denial(|| {
            assert!(matches!(
                partition(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            ))
        });
        assert_eq!(crate::test_support::decided(partition()).len(), 3);
        for reversed in [false, true] {
            let run = [if reversed {
                fragment.reversed().unwrap()
            } else {
                fragment.clone()
            }];
            let query = || exact_offset_span_from_source_run(&run, 0, 1, &r!(1 / 16), &policy);
            for skip in 0..2 {
                assert!(matches!(
                    crate::storage::with_refused_workspace(3, skip, query),
                    Ok(Classification::Uncertain(
                        UncertaintyReason::StorageUnavailable
                    ))
                ));
            }
            // Distinguish the partition and output tables from earlier
            // three-coefficient rows in the speed calculation.
            for outcome in [
                crate::storage::refuse_workspace_for::<CurveParameterRange2, _>(3, query),
                crate::storage::refuse_workspace_for::<ExactOffsetSpan2, _>(3, query),
            ] {
                assert!(matches!(
                    outcome,
                    Ok(Classification::Uncertain(
                        UncertaintyReason::StorageUnavailable
                    ))
                ));
            }
            let (spans, consumed) = decided_ok(query());
            assert_eq!((spans.len(), consumed), (3, 1));
            for (index, span) in spans.iter().enumerate() {
                let expected = if (index == 1) != reversed {
                    r!(15 / 16)
                } else {
                    r!(17 / 16)
                };
                assert!(!span.fragments.is_empty());
                for part in &span.fragments {
                    let view = RetainedParallelOffsetFragmentRef2::from_fragment(part).unwrap();
                    assert_eq!(view.parallel().unwrap().distance(), &expected);
                    assert_eq!(view.is_reversed(), reversed);
                }
            }
        }
    }
}

/// Two halves of a regular parabola coalesce before offsetting. At √2
/// the composed derivative changes sign at 1/2. The emitted fragments
/// must select opposite normal corrections when used again.
#[test]
fn retained_run_coalescing_and_new_cusp() {
    use crate::test_support::decided_ok;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let parallel = QuadraticBezier2::new(p(0, 0), Point2::new(r!(1 / 2), r!(0)), p(1, 1))
            .parallel_left(r!(0))
            .unwrap();
        let distance = r!(2).sqrt().unwrap();
        let cuts = [r!(0), r!(1 / 2), r!(1)].map(BezierParameter2::Exact);
        for reversed in [false, true] {
            let run =
                crate::test_support::decided(exact_parallel_fragments(&parallel, &cuts, reversed));
            let signed = if reversed {
                -distance.clone()
            } else {
                distance.clone()
            };
            let query = || exact_offset_span_from_source_run(&run, 0, 2, &signed, &policy);
            // Coalesced cell, composed cells and emitted fragments.
            for (len, skip) in [(1, 0), (2, 0), (2, 1)] {
                assert!(matches!(
                    crate::storage::with_refused_workspace(len, skip, query),
                    Ok(Classification::Uncertain(
                        UncertaintyReason::StorageUnavailable
                    ))
                ));
            }
            let (spans, consumed) = decided_ok(query());
            assert_eq!((spans.len(), consumed), (1, 2));
            let pieces = &spans[0].fragments;
            assert_eq!(pieces.len(), 2);
            for (index, part) in pieces.iter().enumerate() {
                let BezierSplitFragment2::AnalyticParallel(piece) = part else {
                    panic!("expected an analytic cut")
                };
                let i = if reversed { 1 - index } else { index };
                assert_eq!(piece.range().start(), &cuts[i]);
                assert_eq!(piece.range().end(), &cuts[i + 1]);
                assert_eq!(piece.is_reversed(), reversed);
                let (next, consumed) = decided_ok(exact_offset_span_from_source_run(
                    std::slice::from_ref(part),
                    0,
                    1,
                    &r!(1 / 16),
                    &policy,
                ));
                assert_eq!((next.len(), consumed), (1, 1));
                let expected = if index == 0 {
                    &distance - r!(1 / 16)
                } else {
                    &distance + r!(1 / 16)
                };
                assert!(!next[0].fragments.is_empty());
                for fragment in &next[0].fragments {
                    let view = RetainedParallelOffsetFragmentRef2::from_fragment(fragment).unwrap();
                    assert_eq!(view.parallel().unwrap().distance(), &expected);
                    assert_eq!(view.is_reversed(), reversed);
                }
            }
        }
    }
}

/// The degree-135 endpoint can stay selected when bounded projection
/// declines. Denying the promotion itself must stop fillet preparation
/// and tangent construction before either publishes a fallback.
#[test]
fn retained_run_selected_promotion() {
    use hypersolve::work_budget::{WorkBudget, WorkKind, with_budget};
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let selected = crate::bezier_offset::degree_nine_selected_fiber_parameter_for_test(
            r!(1 / 3),
            64,
            &policy,
        );
        let parallel = QuadraticBezier2::new(p(4, 0), p(4, 4), p(0, 4))
            .parallel_left(r!(0))
            .unwrap();
        let end = crate::BezierAnalyticParallelPoint2::new_selected_fiber(
            parallel.clone(),
            selected.clone(),
            &policy,
        );
        let range = CurveParameterRange2::new_validated(
            r!(0).into(),
            CurveParameter2::from_selected_fiber(selected),
        );
        let fragment = BezierSplitFragment2::SelectedFiber(
            crate::bezier_split::BezierSelectedFiberFragment2::new(
                BezierSelectedFiberSource2::AnalyticParallel(parallel.clone()),
                range.clone(),
                p(4, 0).into(),
                end.into(),
            ),
        );
        let mut corner =
            CornerCarrierPreparation2::admit(&fragment, CurveOperation2::Fillet).unwrap();
        let budget = WorkBudget {
            promotions: 0,
            ..WorkBudget::UNLIMITED
        };
        let refused = with_budget(budget, || {
            assert!(matches!(
                corner.prepare(CurveOperation2::Fillet, &policy),
                Err(ExactCurveError::Blocked(blocker))
                    if blocker.operation() == CurveOperation2::Fillet
                        && blocker.family() == Some(CurveFamily2::RationalBezier)
                        && blocker.reason() == UncertaintyReason::BudgetExhausted
            ));
        });
        assert_eq!(
            refused.result.unwrap_err().kind(),
            WorkKind::AlgebraicPromotion
        );
        let tangent = || {
            exact_parallel_region_endpoint_tangent(
                &parallel,
                &parallel,
                &range,
                range.end(),
                RealSign::Positive,
                false,
                &policy,
            )
        };
        let refused = with_budget(budget, || {
            assert!(matches!(
                tangent(),
                Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            ));
        });
        assert_eq!(
            refused.result.unwrap_err().kind(),
            WorkKind::AlgebraicPromotion
        );
        corner.prepare(CurveOperation2::Fillet, &policy).unwrap();
        assert!(matches!(
            corner
                .exact_carrier(false, CurveOperation2::Fillet, &policy)
                .unwrap(),
            crate::curve::ExactCornerCarrier2::SelectedFiber(_)
        ));
        assert!(matches!(
            tangent(),
            Ok(Classification::Decided(CurveTangent2::AlgebraicChord(_)))
        ));
    }
}

/// At t=1/2 the parabola has curvature 1/√2. Both distances
/// satisfy the squared equation there, but only the positive sheet
/// has a cusp. A refused event slot cannot certify a regular sheet.
#[test]
fn retained_run_public_cusp_inventory() {
    let source = QuadraticBezier2::new(p(0, 0), Point2::new(r!(1 / 2), r!(0)), p(1, 1));
    let distance = r!(2).sqrt().unwrap();
    let parallel = source.parallel_left(distance.clone()).unwrap();
    let range = CurveParameterRange2::unit();
    let query = || parallel.singularity_analysis(&range);
    // Refuse the isolated candidate first, then the accepted cusp.
    for skip in 0..2 {
        assert!(matches!(
            crate::storage::with_refused_workspace(1, skip, query),
            Err(ExactCurveError::Blocked(blocker))
                if blocker.operation() == CurveOperation2::Classification
                    && blocker.family() == Some(CurveFamily2::AnalyticParallel)
                    && blocker.reason() == UncertaintyReason::StorageUnavailable
        ));
    }
    crate::test_support::after_denial(|| {
        assert!(matches!(
            query(),
            Err(ExactCurveError::Blocked(blocker))
                if blocker.reason() == UncertaintyReason::BudgetExhausted
        ))
    });
    let analysis = query().unwrap();
    assert_eq!(analysis.range(), &range);
    assert!(analysis.source_is_regular());
    assert_eq!(
        analysis.parallel_cusps(),
        &[BezierParameter2::Exact(r!(1 / 2))]
    );
    let opposite = source
        .parallel_left(-distance)
        .unwrap()
        .singularity_analysis(&range)
        .unwrap();
    assert!(opposite.source_is_regular() && opposite.parallel_is_cusp_free());
}

/// Cancelling the offset of (t²,0) restores the source. Its tangent
/// at zero is a one-sided limit. Losing the root inventory to a storage
/// refusal cannot silently switch to an unanchored endpoint.
#[test]
fn retained_run_zero_distance_frame() {
    use crate::test_support::decided_ok;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let parallel = QuadraticBezier2::new(p(0, 0), p(0, 0), p(1, 0))
            .parallel_left(r!(1))
            .unwrap();
        for reversed in [false, true] {
            let distance = if reversed { r!(1) } else { r!(-1) };
            let query = || {
                exact_offset_span_from_regular_parallel_range(
                    &parallel,
                    &CurveParameterRange2::unit(),
                    reversed,
                    None,
                    &distance,
                    &policy,
                )
            };
            assert!(matches!(
                crate::storage::with_refused_workspace(1, 0, query),
                Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable
                ))
            ));
            let span = decided_ok(query());
            let (start, tangent) = if reversed {
                (&span.offset_end, span.end_tangent)
            } else {
                (&span.offset_start, span.start_tangent)
            };
            assert_eq!(
                start.same_point(&p(0, 0).into(), &policy),
                Classification::Decided(true)
            );
            let Some(CurveTangent2::AlgebraicChord(chord)) = tangent else {
                panic!("missing one-sided limit")
            };
            assert_eq!(
                chord.start().same_point(&p(0, 1).into(), &policy),
                Classification::Decided(true)
            );
            let x = if reversed { -1 } else { 1 };
            assert_eq!(
                chord.end().same_point(&p(x, 1).into(), &policy),
                Classification::Decided(true)
            );
            let [BezierSplitFragment2::SelectedFiber(image)] = span.fragments.as_slice() else {
                panic!("missing stationary endpoint evidence")
            };
            assert_eq!(image.is_reversed(), reversed);
            assert_eq!(image.parallel_carrier().unwrap().distance(), &r!(0));
        }
    }
}

/// A unit-weight line chart with two simple stationary parameters.
/// The middle interval traverses the line in the opposite direction.
fn reversing_line_quartic() -> RationalBezier2 {
    RationalBezier2::try_new(
        vec![p(0, 0), p(2, 0), p(1, 0), p(0, 0), p(2, 0)],
        vec![Real::one(); 5],
    )
    .unwrap()
}

/// The line image changes traversal at 1/3 and 2/3. A zero displacement
/// makes adjacent endpoints equal but leaves both tangent reversals intact.
/// No prefix of the three spans is a completed result.
#[test]
fn stationary_branches_require_storage_and_preserve_reversals() {
    use crate::test_support::decided_ok;
    let source = reversing_line_quartic();
    let curve = BezierSubcurve2::Rational(source.clone());
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for distance in [r!(0), r!(1)] {
            let parallel = BezierParallel2::from_source(
                BezierParallelSource2::Rational(source.clone()),
                distance.clone(),
            )
            .unwrap();
            let analysis = decided_ok(
                parallel.singularity_analysis_with_policy(&CurveParameterRange2::unit(), &policy),
            );
            assert_eq!(analysis.source_singularities().len(), 2);
            let query = || {
                exact_offset_spans_from_source_singular_parallel(
                    &curve, &parallel, &analysis, &policy,
                )
            };
            // Boundaries, branch slots, the first pair of limits, endpoint
            // evidence, the first fragment and the final span list.
            for (slots, skip) in [(4, 0), (3, 0), (2, 0), (2, 1), (1, 0), (3, 1)] {
                assert!(matches!(
                    crate::storage::with_refused_workspace(slots, skip, query),
                    Ok(Classification::Uncertain(
                        UncertaintyReason::StorageUnavailable
                    ))
                ));
            }
            let spans = decided_ok(query());
            assert_eq!(spans.len(), 3);
            for pair in spans.windows(2) {
                assert_eq!(
                    pair[0]
                        .offset_end
                        .same_point(&pair[1].offset_start, &policy),
                    Classification::Decided(distance == r!(0))
                );
                assert!(decided_ok(exact_offset_spans_form_reversal(
                    &pair[0], &pair[1], &policy
                )));
            }
        }
    }
}

/// The unit-weight quartic represents x(t) = 12t³ − 18t² + 8t on the x-axis.
/// All controls lie between its endpoints. Its derivative changes sign at
/// 1/3 and 2/3, so the middle third selects the opposite offset line.
#[test]
fn materialized_line_image_offset_preserves_both_normal_reversals() {
    let source = reversing_line_quartic();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reverse in [false, true] {
            let curve = BezierSubcurve2::Rational(if reverse {
                source.reversed().unwrap()
            } else {
                source.clone()
            });
            let Classification::Decided(Segment2::Line(line)) =
                materialized_native_subcurve_segment(&curve, &policy).unwrap()
            else {
                panic!("the full image is a segment");
            };
            assert_eq!(line.start(), curve.start());
            assert_eq!(line.end(), curve.end());
            let Classification::Decided(spans) =
                exact_offset_spans_from_materialized_curve(&curve, &Real::one(), &policy).unwrap()
            else {
                panic!("expected three regular offset branches");
            };
            assert_eq!(spans.len(), 3);
            let xs = [Real::zero(), q(10, 9), q(8, 9), Real::from(2)];
            for (i, span) in spans.iter().enumerate() {
                let (start, end) = if reverse { (3 - i, 2 - i) } else { (i, i + 1) };
                let y = Real::from(if (i == 1) ^ reverse { -1 } else { 1 });
                let [fragment] = span.fragments.as_slice() else {
                    panic!("expected one regular interval");
                };
                let midpoint = [q(1, 6), q(1, 2), q(5, 6)];
                let mid_x = [q(8, 9), Real::one(), q(10, 9)];
                let curve = Curve2::from_retained_fragment(fragment.clone()).unwrap();
                let middle = curve
                    .point_at_with_policy(&midpoint[i].clone().into(), &policy)
                    .unwrap();
                assert_eq!(middle.certainty, CurveCertainty::Certified);
                let expected =
                    Point2::new(mid_x[if reverse { 2 - i } else { i }].clone(), y.clone());
                assert_eq!(
                    middle.value.same_point(&expected.into(), &policy),
                    Classification::Decided(true)
                );
                for (point, x) in [
                    (&span.offset_start, &xs[start]),
                    (&span.offset_end, &xs[end]),
                ] {
                    let expected = CurvePoint2::from(Point2::new(x.clone(), y.clone()));
                    assert_eq!(
                        point.same_point(&expected, &policy),
                        Classification::Decided(true)
                    );
                }
            }
        }
    }
}

/// The selected endpoint (0, 0) equals the represented vertex. Storage
/// denial in this comparison must stop coalescing even if the two unit
/// directions would otherwise join.
#[test]
fn stationary_join_requires_the_endpoint_proof() {
    let endpoint = selected_radial_image(&r!(1));
    let vertex = p(0, 0).into();
    let right = CurveTangent2::RepresentedDirection((r!(1), r!(0)));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let join =
            || offset_continues_smoothly(&endpoint, &vertex, Some((&right, &right)), &policy);
        for slots in [3, 1] {
            assert_eq!(
                crate::storage::with_refused_workspace(slots, 0, join),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            assert_eq!(join(), Classification::Decided(true));
        }
        crate::test_support::after_denial(|| {
            assert_eq!(
                join(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        assert_eq!(join(), Classification::Decided(true));
    }
}

/// Compare the selected circle tangent with the incident parabola at the
/// origin. Refuse each strict match in turn, first for the cross and then
/// for opposition. A genuine reversal remains a separate branch.
#[test]
fn stationary_join_requires_both_direction_proofs() {
    let vertex = p(0, 0).into();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for clockwise in [false, true] {
            let (a, b) = selected_circle_tangents(&r!(1), clockwise, RealSign::Positive);
            for pair in [(&a, &b), (&b, &a)] {
                let join = || offset_continues_smoothly(&vertex, &vertex, Some(pair), &policy);
                for skip in [0, 1] {
                    assert_eq!(
                        crate::storage::with_refused_workspace(3, skip, join),
                        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
                    );
                    assert_eq!(join(), Classification::Decided(!clockwise));
                }
            }
        }
    }
}

/// Both one-sided chords run from (1, 0) to (0, 1). To cancel
/// their common origin the cross test compares the two far endpoints.
/// The second one is selected and needs a coordinate workspace.
#[test]
fn stationary_join_keeps_shared_chord_refusal() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let vertex = CurvePoint2::from(p(1, 0));
        let tangent = |tip| {
            CurveTangent2::AlgebraicChord(crate::test_support::decided_ok(
                crate::BezierAlgebraicChord2::try_new(vertex.clone(), tip, &policy),
            ))
        };
        let first = tangent(p(0, 1).into());
        let second = tangent(selected_radial_image(&r!(0)));
        for pair in [(&first, &second), (&second, &first)] {
            let join = || offset_continues_smoothly(&vertex, &vertex, Some(pair), &policy);
            assert_eq!(
                crate::storage::with_refused_workspace(3, 0, join),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            assert_eq!(join(), Classification::Decided(true));
        }
    }
}

/// An exhausted work scope cannot turn a missing tangent or a distinct
/// endpoint into permission to publish a second span.
#[test]
fn stationary_join_preserves_denial_on_a_miss() {
    let end = p(0, 0).into();
    for start in [p(0, 0).into(), p(1, 0).into()] {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let query = || offset_continues_smoothly(&end, &start, None, &policy);
            crate::test_support::after_denial(|| {
                assert_eq!(
                    query(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                );
            });
            assert_eq!(query(), Classification::Decided(false));
        }
    }
}

/// With s=2u−1 the source (s³,s⁴) has derivative s²(6,8s).
/// Removing the even factor preserves the normal across u=1/2.
fn stationary_quartic() -> BezierSubcurve2 {
    BezierSubcurve2::Rational(
        RationalBezier2::try_new(
            vec![
                p(-1, 1),
                Point2::new(q(1, 2), Real::from(-1_i8)),
                p(0, 1),
                Point2::new(q(-1, 2), Real::from(-1_i8)),
                p(1, 1),
            ],
            vec![Real::one(); 5],
        )
        .unwrap(),
    )
}

/// Each side of the stationary point contains a cusp at this distance.
/// After the span list and two pairs of boundary and fragment arrays,
/// refuse the merged span list and the growth from two fragments to
/// four. The caller must receive no band for either partial construction.
#[test]
fn stationary_merge_requires_all_fragments() {
    let source = [materialized_offset_fragment(stationary_quartic())];
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || exact_offset_span_runs_from_open_path(&source, &r!(1 / 8), &policy);
        for skip in [5, 6] {
            assert!(matches!(
                crate::storage::with_refused_workspace(2, skip, query),
                Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable
                ))
            ));
        }
        let spans = crate::test_support::decided_ok(
            crate::evaluate_under(policy.predicate_policy(), query)
                .certified()
                .unwrap(),
        );
        let [span] = spans.as_slice() else {
            panic!("the split source retains one smooth sheet")
        };
        assert_eq!(span.fragments.len(), 4);
        for pair in span.fragments.windows(2) {
            let left = Curve2::from_retained_fragment(pair[0].clone()).unwrap();
            let right = Curve2::from_retained_fragment(pair[1].clone()).unwrap();
            assert_eq!(
                left.end().same_point(&right.start(), &policy),
                Classification::Decided(true)
            );
        }
    }
}

/// The common squared derivative factor vanishes without reversing the normal. Keep the
/// split fragments of (s³, s⁴) together in one offset span.
#[test]
fn even_multiplicity_stationary_source_coalesces_one_offset_span() {
    let curve = stationary_quartic();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let spans = exact_offset_spans_from_materialized_curve(&curve, &q(1, 8), &policy).unwrap();
        let Classification::Decided(spans) = spans else {
            panic!("the even stationary source must split exactly");
        };
        let [span] = spans.as_slice() else {
            panic!("the even stationary source must coalesce to one span");
        };
        assert!(span.fragments.len() >= 2);
        assert_eq!(
            span.fragments
                .iter()
                .filter(|fragment| matches!(fragment, BezierSplitFragment2::SelectedFiber(_)))
                .count(),
            2,
        );
    }
}

/// Retain the whole closed cubic as one selected rational fragment. Both
/// ends carry the origin, so editing its seam must trim the same carrier twice.
fn one_fragment_selected_corner_region(reversed: bool, policy: &CurveContext) -> CurveRegion2 {
    let seam = p(0, 0);
    let source = RationalBezier2::try_new(
        vec![seam.clone(), p(4, 0), p(0, 4), seam.clone()],
        vec![Real::one(); 4],
    )
    .expect("the closed cubic selected source is finite");
    let range = CurveParameterRange2::new_validated(
        CurveParameter2::from(BezierParameter2::Exact(Real::zero())),
        CurveParameter2::from(BezierParameter2::Exact(Real::one())),
    );
    let mut fragment = BezierSplitFragment2::SelectedFiber(
        crate::bezier_split::BezierSelectedFiberFragment2::new(
            BezierSelectedFiberSource2::Rational(source),
            range,
            CurvePoint2::from(seam.clone()),
            CurvePoint2::from(seam),
        ),
    );
    if reversed {
        fragment = fragment
            .reversed()
            .expect("the selected closed cubic reverses exactly");
    }
    let boundary = CurveRegionBoundaryLoop2::new(vec![fragment], policy)
        .expect("the selected one-fragment loop closes exactly");
    CurveRegion2::try_new_with_loop_topology(
        vec![boundary],
        vec![CurveRegionLoopRole::Material],
        vec![FillRule::NonZero],
        vec![if reversed {
            CurveBoundaryInteriorSide2::Right
        } else {
            CurveBoundaryInteriorSide2::Left
        }],
    )
    .expect("the selected one-fragment loop has authored topology")
}

/// Order three degree-nine selections without promoting their parameters. A chamfer cut
/// must retain the original start and the selected cut in their own fields.
#[test]
fn retained_selected_corner_trim_keeps_distinct_bounded_fields_local() {
    let half = r!(1 / 2);
    let third = r!(1 / 3);
    let quarter = r!(1 / 4);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let start = crate::bezier_offset::degree_nine_selected_fiber_parameter_for_test(
            half.clone(),
            32_768,
            &policy,
        );
        let cut = crate::bezier_offset::degree_nine_selected_fiber_parameter_for_test(
            quarter.clone(),
            1_024,
            &policy,
        );
        let end = crate::bezier_offset::degree_nine_selected_fiber_parameter_for_test(
            third.clone(),
            64,
            &policy,
        );
        assert_eq!(
            start.cmp_by_refinement(&cut, &policy).unwrap(),
            Classification::Decided(std::cmp::Ordering::Less),
        );
        assert_eq!(
            cut.cmp_by_refinement(&end, &policy).unwrap(),
            Classification::Decided(std::cmp::Ordering::Less),
        );
        for parameter in [&start, &cut, &end] {
            assert!(matches!(
                parameter.promoted_bezier_parameter(&policy).unwrap(),
                Classification::Uncertain(_)
            ));
        }

        let source =
            QuadraticBezier2::from_line_segment(LineSeg2::try_new(p(0, 0), p(2, 0)).unwrap())
                .unwrap()
                .parallel_left(Real::zero())
                .unwrap();
        let point = |parameter| {
            CurvePoint2::from(crate::BezierAnalyticParallelPoint2::new_selected_fiber(
                source.clone(),
                parameter,
                &policy,
            ))
        };
        let fragment = BezierSplitFragment2::SelectedFiber(
            crate::bezier_split::BezierSelectedFiberFragment2::new(
                BezierSelectedFiberSource2::AnalyticParallel(source.clone()),
                CurveParameterRange2::new_validated(
                    CurveParameter2::from_selected_fiber(start.clone()),
                    CurveParameter2::from_selected_fiber(end.clone()),
                ),
                point(start.clone()),
                point(end.clone()),
            ),
        );
        let cut_point = point(cut.clone());
        let trimmed = retained_corner_fragment_trim(
            &fragment,
            CurveParameter2::from_selected_fiber(cut.clone()),
            &cut_point,
            None,
            true,
            CurveOperation2::Chamfer,
            &policy,
        )
        .expect("distinct selected fields must trim without globalizing either endpoint")
        .expect("the strictly interior cut retains a nonempty range");
        let BezierSplitFragment2::SelectedFiber(trimmed) = trimmed else {
            panic!("the compact selected carrier must survive corner reconstruction");
        };
        assert_eq!(trimmed.range().start().as_selected_fiber(), Some(&start));
        assert_eq!(trimmed.range().end().as_selected_fiber(), Some(&cut));
    }
}

/// Repeatedly shorten a parabola parallel in either direction. Reuse the original source
/// and untouched endpoint while replaying every new selected endpoint exactly.
#[test]
fn analytic_corner_restrictions_keep_common_scalar_cuts_and_one_source() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = QuadraticBezier2::new(p(0, 0), p(1, 0), p(2, 2))
            .parallel_left(q(1, 8))
            .unwrap();
        let Classification::Decided(original) = crate::BezierParallelFragment2::try_new(
            source.clone(),
            BezierParameterRange2::new_validated(
                BezierParameter2::Exact(Real::zero()),
                BezierParameter2::Exact(Real::one()),
            ),
            &policy,
        )
        .unwrap() else {
            panic!("the source parallel is regular");
        };
        let parameters =
            [(q(1, 3), 64), (q(1, 4), 1_024), (q(1, 2), 32_768)].map(|(constant, scale)| {
                crate::bezier_offset::degree_nine_selected_fiber_parameter_for_test(
                    constant, scale, &policy,
                )
            });
        for reversed in [false, true] {
            let original = BezierSplitFragment2::AnalyticParallel(if reversed {
                original.reversed()
            } else {
                original.clone()
            });
            let source_curve = Curve2::from_retained_fragment(original.clone()).unwrap();
            let mut fragment = original;
            let mut retained_outer = None;
            for root in &parameters {
                assert!(matches!(
                    root.promoted_bezier_parameter(&policy).unwrap(),
                    Classification::Uncertain(_)
                ));
                let parameter = CurveParameter2::from_selected_fiber(root.clone());
                let point = source_curve
                    .point_at_with_policy(&parameter, &policy)
                    .unwrap();
                assert_eq!(point.certainty, CurveCertainty::Certified);
                fragment = retained_corner_fragment_trim(
                    &fragment,
                    parameter.clone(),
                    &point.value,
                    None,
                    !reversed,
                    CurveOperation2::Chamfer,
                    &policy,
                )
                .expect("common scalar cuts stay in the original analytic chart")
                .expect("the strictly interior cut retains a nonempty range");
                let BezierSplitFragment2::SelectedFiber(selected) = &fragment else {
                    panic!("the common scalar needs its retained point authority");
                };
                assert_eq!(selected.analytic_parallel(), Some(&source));
                assert_eq!(selected.range().end(), &parameter);
                let outer = if reversed {
                    selected.end_point()
                } else {
                    selected.start_point()
                };
                if let Some(retained) = &retained_outer {
                    assert!(
                        outer.shares_storage(retained),
                        "repeated cuts reuse the untouched endpoint image"
                    );
                } else {
                    retained_outer = Some(outer.clone());
                }
                let replay = Curve2::from_retained_fragment(fragment.clone())
                    .unwrap()
                    .point_at_with_policy(&parameter, &policy)
                    .unwrap();
                let equality = replay
                    .value
                    .coincides_with_with_policy(&point.value, &policy);
                assert_eq!(equality.certainty, CurveCertainty::Certified);
                assert_eq!(equality.value, Classification::Decided(true));
            }
        }
    }
}

/// Trim four native Bézier families between scalar or selected cuts. Check the original
/// rational chart and endpoint storage through interior evaluation, a further cut and
/// reversal.
#[test]
fn native_corner_intervals_retain_general_cuts_and_replay_after_trimming() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let selected =
            [(q(1, 2), 32_768), (q(1, 4), 1_024), (q(1, 3), 64)].map(|(constant, scale)| {
                let root = crate::bezier_offset::degree_nine_selected_fiber_parameter_for_test(
                    constant, scale, &policy,
                );
                assert!(matches!(
                    root.promoted_bezier_parameter(&policy).unwrap(),
                    Classification::Uncertain(_)
                ));
                CurveParameter2::from_selected_fiber(root)
            });
        let sources = [
            BezierSubcurve2::Quadratic(QuadraticBezier2::new(p(0, 0), p(1, 0), p(2, 2))),
            BezierSubcurve2::Cubic(CubicBezier2::new(p(0, 0), p(1, 0), p(2, 1), p(3, 3))),
            BezierSubcurve2::RationalQuadratic(
                RationalQuadraticBezier2::try_new(
                    p(0, 0),
                    p(1, 0),
                    p(2, 2),
                    Real::one(),
                    Real::from(2),
                    Real::one(),
                )
                .unwrap(),
            ),
            BezierSubcurve2::Rational(
                RationalBezier2::try_new(
                    vec![p(0, 0), p(1, 0), p(2, 1), p(3, 3), p(4, 4)],
                    vec![
                        Real::one(),
                        Real::from(2),
                        Real::from(3),
                        Real::from(2),
                        Real::one(),
                    ],
                )
                .unwrap(),
            ),
        ];
        let sqrt_half = (Real::from(2).sqrt().unwrap() / Real::from(2)).unwrap();
        for source in sources {
            for reversed in [false, true] {
                let original = BezierSplitFragment2::Materialized {
                    start: BezierParameter2::Exact(Real::zero()),
                    end: BezierParameter2::Exact(Real::one()),
                    curve: source.clone(),
                };
                let original = if reversed {
                    original.reversed().unwrap()
                } else {
                    original
                };
                let source_curve = Curve2::from_retained_fragment(original.clone()).unwrap();
                let BezierSplitFragment2::Materialized { curve, .. } = &original else {
                    unreachable!();
                };
                let rational = RationalBezier2::try_from_subcurve(curve).unwrap();
                for [start, probe, end] in [
                    selected.clone(),
                    [
                        Real::zero().into(),
                        selected[1].clone(),
                        selected[2].clone(),
                    ],
                    [selected[0].clone(), selected[1].clone(), Real::one().into()],
                    [q(1, 4).into(), q(1, 2).into(), sqrt_half.clone().into()],
                ] {
                    let cut = |parameter: CurveParameter2| {
                        let point = source_curve
                            .point_at_with_policy(&parameter, &policy)
                            .unwrap();
                        assert_eq!(point.certainty, CurveCertainty::Certified);
                        CornerTrimCut2 {
                            parameter,
                            point: point.value,
                            placement: CornerPlacement2::Trim,
                            replacement: None,
                        }
                    };
                    let next = cut(start);
                    let previous = cut(end);
                    assert!(
                        retained_single_fragment_corner_cuts_are_separated(
                            &original,
                            &previous,
                            &next,
                            CurveOperation2::Chamfer,
                            &policy,
                        )
                        .unwrap()
                    );
                    let retained = retained_corner_fragment_between_cuts(
                        &original,
                        &previous,
                        &next,
                        CurveOperation2::Chamfer,
                        &policy,
                    )
                    .expect("both native cuts retain their common parameter authority");
                    let BezierSplitFragment2::SelectedFiber(selected) = &retained else {
                        panic!("nonrational cuts keep the original source chart");
                    };
                    assert_eq!(selected.rational_curve(), Some(&rational));
                    assert_eq!(selected.range().start(), &next.parameter);
                    assert_eq!(selected.range().end(), &previous.parameter);
                    assert!(selected.start_point().shares_storage(&next.point));
                    assert!(selected.end_point().shares_storage(&previous.point));
                    let expected = source_curve.point_at_with_policy(&probe, &policy).unwrap();
                    let actual = Curve2::from_retained_fragment(retained.clone())
                        .unwrap()
                        .point_at_with_policy(&probe, &policy)
                        .unwrap();
                    let equality = actual
                        .value
                        .coincides_with_with_policy(&expected.value, &policy);
                    assert_eq!(actual.certainty, CurveCertainty::Certified);
                    assert_eq!(equality.certainty, CurveCertainty::Certified);
                    assert_eq!(equality.value, Classification::Decided(true));
                    let trimmed = retained_corner_fragment_trim(
                        &retained,
                        probe.clone(),
                        &expected.value,
                        None,
                        true,
                        CurveOperation2::Chamfer,
                        &policy,
                    )
                    .expect("the selected interval accepts another exact cut")
                    .expect("the strictly interior cut retains a nonempty range");
                    let BezierSplitFragment2::SelectedFiber(trimmed_source) = &trimmed else {
                        panic!("repeated trimming preserves its selected source");
                    };
                    assert_eq!(trimmed_source.source(), selected.source());
                    assert_eq!(trimmed_source.range().end(), &probe);
                    assert!(trimmed_source.start_point().shares_storage(&next.point));
                    let reversed_trim =
                        Curve2::from_retained_fragment(trimmed.reversed().unwrap()).unwrap();
                    assert!(reversed_trim.start().shares_storage(&expected.value));
                    assert!(reversed_trim.end().shares_storage(&next.point));
                }
            }
        }
    }
}

/// A cut at the retained limit consumes the range. Cutting the cubic at 1/2 leaves a
/// closed trace with both endpoints at the origin and an interior point at (21/32,
/// 27/32).
#[test]
fn corner_trims_drop_consumed_ranges_without_dropping_closed_traces() {
    // P(0) = P(1/2) = (0, 0), but P(1/4) = (21/32, 27/32).
    // The first half is a nonempty closed trace, not a consumed span.
    let polynomial = CubicBezier2::new(p(0, 0), p(2, 3), p(-1, -3), p(-3, 0));
    let rational =
        RationalBezier2::try_from_subcurve(&BezierSubcurve2::Cubic(polynomial.clone())).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for retained in [false, true] {
            for reversed in [false, true] {
                let fragment = if retained {
                    BezierSplitFragment2::SelectedFiber(
                        crate::bezier_split::BezierSelectedFiberFragment2::new(
                            BezierSelectedFiberSource2::Rational(rational.clone()),
                            CurveParameterRange2::unit(),
                            p(0, 0).into(),
                            p(-3, 0).into(),
                        ),
                    )
                } else {
                    BezierSplitFragment2::Materialized {
                        // Source provenance does not change the local unit chart.
                        start: BezierParameter2::Exact(q(1, 5)),
                        end: BezierParameter2::Exact(q(4, 5)),
                        curve: BezierSubcurve2::Cubic(polynomial.clone()),
                    }
                };
                let fragment = if reversed {
                    fragment.reversed().unwrap()
                } else {
                    fragment
                };
                let source = Curve2::from_retained_fragment(fragment.clone()).unwrap();
                for keep_before in [false, true] {
                    let boundary =
                        CurveParameter2::from(if keep_before != fragment.source_is_reversed() {
                            Real::zero()
                        } else {
                            Real::one()
                        });
                    let point = source.point_at_with_policy(&boundary, &policy).unwrap();
                    assert_eq!(point.certainty, CurveCertainty::Certified);
                    assert!(
                        retained_corner_fragment_trim(
                            &fragment,
                            boundary,
                            &point.value,
                            None,
                            keep_before,
                            CurveOperation2::Chamfer,
                            &policy,
                        )
                        .unwrap()
                        .is_none()
                    );
                }
                let closed = retained_corner_fragment_trim(
                    &fragment,
                    CurveParameter2::from(q(1, 2)),
                    &p(0, 0).into(),
                    None,
                    !reversed,
                    CurveOperation2::Chamfer,
                    &policy,
                )
                .unwrap()
                .expect("a nonempty closed trace survives trimming");
                let closed = Curve2::from_retained_fragment(closed).unwrap();
                for endpoint in [closed.start(), closed.end()] {
                    let equality = endpoint.coincides_with_with_policy(&p(0, 0).into(), &policy);
                    assert_eq!(equality.certainty, CurveCertainty::Certified);
                    assert_eq!(equality.value, Classification::Decided(true));
                }
                let probe = CurveParameter2::from(if retained { q(1, 4) } else { q(1, 2) });
                let actual = closed.point_at_with_policy(&probe, &policy).unwrap();
                let expected = Point2::new(q(21, 32), q(27, 32)).into();
                let equality = actual.value.coincides_with_with_policy(&expected, &policy);
                assert_eq!(actual.certainty, CurveCertainty::Certified);
                assert_eq!(equality.certainty, CurveCertainty::Certified);
                assert_eq!(equality.value, Classification::Decided(true));
            }
        }
    }
}

/// After each of two cuts on a selected semicircle, keep the tangency certificate only
/// at the uncut endpoint, in either traversal direction.
#[test]
fn repeated_circle_corner_restrictions_preserve_only_outer_tangency() {
    use crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = crate::BezierAlgebraicCuspSemicircleFragment2::full(
            selected_parallel_normal_circle(&policy),
            &policy,
        )
        .unwrap()
        .with_certified_tangent_endpoints()
        .unwrap();
        for reversed in [false, true] {
            for keep_before in [false, true] {
                let mut fragment = BezierSplitFragment2::AlgebraicCuspSemicircle(if reversed {
                    source.reversed().unwrap()
                } else {
                    source.clone()
                });
                let original = Curve2::from_retained_fragment(fragment.clone()).unwrap();
                let second = if keep_before != reversed {
                    q(1, 4)
                } else {
                    q(3, 4)
                };
                for value in [q(1, 2), second] {
                    let parameter = CurveParameter2::from_algebraic_cusp(
                        BezierAlgebraicCuspSemicircleParameter2::Exact(value),
                    );
                    let point = original.point_at_with_policy(&parameter, &policy).unwrap();
                    assert_eq!(point.certainty, CurveCertainty::Certified);
                    fragment = retained_corner_fragment_trim(
                        &fragment,
                        parameter,
                        &point.value,
                        None,
                        keep_before,
                        CurveOperation2::Chamfer,
                        &policy,
                    )
                    .unwrap()
                    .expect("the strictly interior cut retains a nonempty circle range");
                    let BezierSplitFragment2::AlgebraicCuspSemicircle(retained) = &fragment else {
                        panic!("circle restriction preserves its exact support");
                    };
                    assert_eq!(retained.certified_tangent_endpoint(true), keep_before);
                    assert_eq!(retained.certified_tangent_endpoint(false), !keep_before);
                    let curve = Curve2::from_retained_fragment(fragment.clone()).unwrap();
                    let (outer, expected) = if keep_before {
                        (curve.start(), original.start())
                    } else {
                        (curve.end(), original.end())
                    };
                    let equality = outer.coincides_with_with_policy(&expected, &policy);
                    assert_eq!(equality.certainty, CurveCertainty::Certified);
                    assert_eq!(equality.value, Classification::Decided(true));
                }
            }
        }
    }
}

/// Feed a selected horizontal interval directly to the unit fillet solver against x = 7.
/// Endpoint promotion stays undecided. Extending must yield more solutions than trimming
/// alone.
#[test]
fn resource_blocked_selected_range_enters_shared_fillet_kernel_directly() {
    let half = r!(1 / 2);
    let third = r!(1 / 3);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let start = crate::bezier_offset::degree_nine_selected_fiber_parameter_for_test(
            half.clone(),
            32_768,
            &policy,
        );
        let end = crate::bezier_offset::degree_nine_selected_fiber_parameter_for_test(
            third.clone(),
            64,
            &policy,
        );
        for parameter in [&start, &end] {
            assert!(matches!(
                parameter.promoted_bezier_parameter(&policy).unwrap(),
                Classification::Uncertain(_)
            ));
        }

        let parallel =
            QuadraticBezier2::from_line_segment(LineSeg2::try_new(p(0, 0), p(10, 0)).unwrap())
                .unwrap()
                .parallel_left(Real::zero())
                .unwrap();
        let point = |parameter| {
            CurvePoint2::from(crate::BezierAnalyticParallelPoint2::new_selected_fiber(
                parallel.clone(),
                parameter,
                &policy,
            ))
        };
        let fragment = BezierSplitFragment2::SelectedFiber(
            crate::bezier_split::BezierSelectedFiberFragment2::new(
                BezierSelectedFiberSource2::AnalyticParallel(parallel.clone()),
                CurveParameterRange2::new_validated(
                    CurveParameter2::from_selected_fiber(start.clone()),
                    CurveParameter2::from_selected_fiber(end.clone()),
                ),
                point(start),
                point(end),
            ),
        );
        let mut admitted =
            CornerCarrierPreparation2::admit(&fragment, CurveOperation2::Fillet).unwrap();
        admitted
            .prepare(CurveOperation2::Fillet, &policy)
            .expect("selected carrier admission must not require global projection");
        assert!(admitted.promoted_parallel().is_none());
        assert!(matches!(
            admitted
                .exact_carrier(true, CurveOperation2::Fillet, &policy)
                .unwrap(),
            crate::curve::ExactCornerCarrier2::SelectedFiber(_)
        ));
        let vertical = LineSeg2::try_new(p(7, 0), p(7, 10)).unwrap();
        let solve = |mode| {
            crate::curve::solve_exact_fillet_corner(
                admitted
                    .exact_carrier(true, CurveOperation2::Fillet, &policy)
                    .unwrap(),
                crate::curve::ExactCornerCarrier2::Line(&vertical),
                &Real::one(),
                RealSign::Positive,
                mode,
                false,
                CurveFamily2::RationalBezier,
                CurveFamily2::Line,
                None,
                &policy,
            )
            .unwrap_or_else(|error| {
                panic!(
                    "resource-blocked selected carrier must fillet in its local chart: policy={policy:?}, mode={mode:?}, error={error:?}"
                )
            })
        };
        let trim = solve(CurveCornerMode2::TrimOnly);
        let extended = solve(CurveCornerMode2::TrimOrExtend);
        assert!({ trim.solutions().len() } > 0);
        assert!({ extended.solutions().len() } > { trim.solutions().len() });
    }
}

/// Offset the selected straight interval by 1/4 despite an unresolved endpoint
/// promotion. The single resulting span keeps a start chord certified along positive x.
#[test]
fn resource_blocked_selected_offset_span_completes_its_cold_projection() {
    let half = r!(1 / 2);
    let end = q(3, 4);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let start = crate::bezier_offset::degree_nine_selected_fiber_parameter_for_test(
            half.clone(),
            32_768,
            &policy,
        );
        assert!(matches!(
            start.promoted_bezier_parameter(&policy).unwrap(),
            Classification::Uncertain(_)
        ));
        let parallel =
            QuadraticBezier2::from_line_segment(LineSeg2::try_new(p(0, 0), p(10, 0)).unwrap())
                .unwrap()
                .parallel_left(Real::zero())
                .unwrap();
        let start_point =
            CurvePoint2::from(crate::BezierAnalyticParallelPoint2::new_selected_fiber(
                parallel.clone(),
                start.clone(),
                &policy,
            ));
        let fragment = crate::bezier_split::BezierSelectedFiberFragment2::new(
            BezierSelectedFiberSource2::AnalyticParallel(parallel.clone()),
            CurveParameterRange2::new_validated(
                CurveParameter2::from_selected_fiber(start.clone()),
                CurveParameter2::from(BezierParameter2::Exact(end.clone())),
            ),
            start_point,
            CurvePoint2::from(Point2::new(Real::from(10_i8) * &end, Real::zero())),
        );
        let Classification::Decided(span) = exact_offset_spans_from_retained_parallel_fragment(
            RetainedParallelOffsetFragmentRef2::Selected(&fragment),
            &q(1, 4),
            &policy,
        )
        .unwrap() else {
            panic!("a genuine offset carrier switch must complete selected projection");
        };
        let [span]: [ExactOffsetSpan2; 1] = span
            .try_into()
            .unwrap_or_else(|_| panic!("this regular source range must produce one offset span"));
        assert!(!span.fragments.is_empty());
        let Some(CurveTangent2::AlgebraicChord(retained)) = span.start_tangent else {
            panic!("the offset span must retain its compact local tangent chord");
        };
        assert_eq!(
            retained.certified_axis_direction(),
            Some(BezierAlgebraicChordAxisDirection2::PositiveX),
        );
    }
}

/// Chamfer the selected triangle with equal setbacks. At 1/4, extension adds candidates.
/// A setback of six must retain an exterior parameter on the original parallel.
#[test]
fn resource_blocked_selected_corner_chamfers_in_its_affine_fiber() {
    let half = r!(1 / 2);
    let third = r!(1 / 3);
    let setback = q(1, 4);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let start = crate::bezier_offset::degree_nine_selected_fiber_parameter_for_test(
            half.clone(),
            32_768,
            &policy,
        );
        let end = crate::bezier_offset::degree_nine_selected_fiber_parameter_for_test(
            third.clone(),
            64,
            &policy,
        );
        for parameter in [&start, &end] {
            assert!(matches!(
                parameter.promoted_bezier_parameter(&policy).unwrap(),
                Classification::Uncertain(_)
            ));
        }

        let parallel =
            QuadraticBezier2::from_line_segment(LineSeg2::try_new(p(0, 0), p(10, 0)).unwrap())
                .unwrap()
                .parallel_left(Real::zero())
                .unwrap();
        let point = |parameter| {
            CurvePoint2::from(crate::BezierAnalyticParallelPoint2::new_selected_fiber(
                parallel.clone(),
                parameter,
                &policy,
            ))
        };
        let start_point = point(start.clone());
        let end_point = point(end.clone());
        let selected = BezierSplitFragment2::SelectedFiber(
            crate::bezier_split::BezierSelectedFiberFragment2::new(
                BezierSelectedFiberSource2::AnalyticParallel(parallel.clone()),
                CurveParameterRange2::new_validated(
                    CurveParameter2::from_selected_fiber(start.clone()),
                    CurveParameter2::from_selected_fiber(end.clone()),
                ),
                start_point.clone(),
                end_point.clone(),
            ),
        );
        let apex = match crate::BezierAlgebraicChord2::translated_endpoint(
            &end_point,
            &Real::zero(),
            &Real::from(5_i8),
            &policy,
        )
        .unwrap()
        {
            Classification::Decided(point) => point,
            Classification::Uncertain(reason) => {
                panic!("selected loop apex must translate: {reason:?}")
            }
        };
        let vertical = BezierSplitFragment2::AlgebraicChord(
            crate::BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
                end_point,
                apex.clone(),
                crate::bezier_offset::BezierAlgebraicChordAxisDirection2::PositiveY,
                &policy,
            )
            .unwrap(),
        );
        let closing =
            match crate::BezierAlgebraicChord2::try_new(apex, start_point, &policy).unwrap() {
                Classification::Decided(chord) => BezierSplitFragment2::AlgebraicChord(chord),
                Classification::Uncertain(reason) => {
                    panic!("selected loop closing chord must construct: {reason:?}")
                }
            };
        let boundary = CurveRegionBoundaryLoop2::new(vec![selected, vertical, closing], &policy)
            .expect("the selected affine triangle must close");
        let region = CurveRegion2::try_new_with_loop_topology(
            vec![boundary],
            vec![CurveRegionLoopRole::Material],
            vec![FillRule::NonZero],
            vec![CurveBoundaryInteriorSide2::Left],
        )
        .unwrap();
        let chamfer = |mode| {
            region
                .chamfer_loop_vertex_by_setbacks_with_policy(
                    0,
                    1,
                    setback.clone(),
                    setback.clone(),
                    mode,
                    &policy,
                )
                .unwrap_or_else(|error| {
                    panic!(
                        "resource-blocked selected endpoint must chamfer in its local affine fiber: policy={policy:?}, mode={mode:?}, error={error:?}"
                    )
                })
        };
        let chamfers = chamfer(CurveCornerMode2::TrimOnly);
        let extended = chamfer(CurveCornerMode2::TrimOrExtend);
        assert_eq!(chamfers.certainty, CurveCertainty::Certified);
        assert_eq!(extended.certainty, CurveCertainty::Certified);
        assert!(chamfers.value.candidate_count() > 0);
        assert!(extended.value.candidate_count() > chamfers.value.candidate_count());
        let mut retained_local_boundary = false;
        for_each_corner_region(corner_regions(&chamfers.value), |edited| {
            retained_local_boundary |= edited.boundary_loops()[0]
                .fragments()
                .iter()
                .any(|fragment| matches!(fragment, BezierSplitFragment2::SelectedFiber(_)));
        });
        assert!(retained_local_boundary);

        let projective = region
            .chamfer_loop_vertex_by_setbacks_with_policy(
                0,
                1,
                Real::from(6_i8),
                Real::from(6_i8),
                CurveCornerMode2::TrimOrExtend,
                &policy,
            )
            .unwrap_or_else(|error| {
                panic!(
                    "resource-blocked selected cuts must extend their authored range exactly: policy={policy:?}, error={error:?}"
                )
            });
        assert_eq!(projective.certainty, CurveCertainty::Certified);
        let authored_source = BezierSelectedFiberSource2::AnalyticParallel(parallel);
        let mut retained_exterior_source = false;
        for_each_corner_region(corner_regions(&projective.value), |edited| {
            retained_exterior_source |=
                edited.boundary_loops()
                    .iter()
                    .flat_map(CurveRegionBoundaryLoop2::fragments)
                    .any(|fragment| {
                        matches!(
                            fragment,
                            BezierSplitFragment2::SelectedFiber(fragment)
                                if fragment.source() == &authored_source
                                    && (fragment.range().start().is_retained_scalar()
                                        || fragment.range().end().is_retained_scalar())
                                    && (matches!(
                                        fragment.range().start().cmp_by_refinement(&CurveParameter2::from_selected_fiber(start.clone()), &policy).unwrap(),
                                        Classification::Decided(std::cmp::Ordering::Less)
                                    ) || matches!(
                                        fragment.range().end().cmp_by_refinement(&CurveParameter2::from_selected_fiber(end.clone()), &policy).unwrap(),
                                        Classification::Decided(std::cmp::Ordering::Greater)
                                    ))
                        )
                    });
        });
        assert!(
            retained_exterior_source,
            "an exterior selected cut must retain its original support and exact source range"
        );
    }
}

/// A 1/10 chamfer on the nonlinear selected side leaves both lobes after regularization.
/// Check interior and removed points, the local cut and, with tracing, the absence of
/// global center fallback.
#[test]
fn nonlinear_selected_corner_chamfers_through_retained_fixed_distance_image() {
    let half = q(1, 2);
    let start = Real::zero();
    let setback = q(1, 10);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let center = crate::bezier_offset::high_degree_quadratic_selected_fiber_parameter_for_test(
            half.clone(),
            &policy,
        );
        assert!(matches!(
            center.promoted_bezier_parameter(&policy).unwrap(),
            Classification::Uncertain(_)
        ));
        let parallel =
            QuadraticBezier2::new(p(0, 0), Point2::new(Real::zero(), half.clone()), p(2, 1))
                .parallel_left(Real::zero())
                .unwrap();
        let start_point = CurvePoint2::from(p(0, 0));
        let end_point = CurvePoint2::from(crate::BezierAnalyticParallelPoint2::new_selected_fiber(
            parallel.clone(),
            center.clone(),
            &policy,
        ));
        let selected = BezierSplitFragment2::SelectedFiber(
            crate::bezier_split::BezierSelectedFiberFragment2::new(
                BezierSelectedFiberSource2::AnalyticParallel(parallel),
                CurveParameterRange2::new_validated(
                    CurveParameter2::from(BezierParameter2::Exact(start.clone())),
                    CurveParameter2::from_selected_fiber(center.clone()),
                ),
                start_point.clone(),
                end_point.clone(),
            ),
        );
        let apex = match crate::BezierAlgebraicChord2::translated_endpoint(
            &end_point,
            &Real::zero(),
            &Real::from(5_i8),
            &policy,
        )
        .unwrap()
        {
            Classification::Decided(point) => point,
            Classification::Uncertain(reason) => {
                panic!("the nonlinear selected apex must translate: {reason:?}")
            }
        };
        let vertical = BezierSplitFragment2::AlgebraicChord(
            crate::BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
                end_point,
                apex.clone(),
                crate::bezier_offset::BezierAlgebraicChordAxisDirection2::PositiveY,
                &policy,
            )
            .unwrap(),
        );
        let closing =
            match crate::BezierAlgebraicChord2::try_new(apex, start_point, &policy).unwrap() {
                Classification::Decided(chord) => BezierSplitFragment2::AlgebraicChord(chord),
                Classification::Uncertain(reason) => {
                    panic!("the nonlinear selected closing chord must construct: {reason:?}")
                }
            };
        let boundary = CurveRegionBoundaryLoop2::new(vec![selected, vertical, closing], &policy)
            .expect("the nonlinear selected triangle must close");
        let region = CurveRegion2::try_new_with_loop_topology(
            vec![boundary],
            vec![CurveRegionLoopRole::Material],
            vec![FillRule::NonZero],
            vec![CurveBoundaryInteriorSide2::Left],
        )
        .unwrap();
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::reset();
        let work = || {
            region.chamfer_loop_vertex_by_setbacks_with_policy(
                0,
                1,
                setback.clone(),
                setback.clone(),
                CurveCornerMode2::TrimOnly,
                &policy,
            )
        };
        #[cfg(feature = "dispatch-trace")]
        let chamfers = hyperreal::dispatch_trace::with_recording(work);
        #[cfg(not(feature = "dispatch-trace"))]
        let chamfers = work();
        #[cfg(feature = "dispatch-trace")]
        let trace = hyperreal::dispatch_trace::take_trace();
        let chamfers = chamfers.unwrap_or_else(|error| {
            panic!(
                "the nonlinear selected endpoint must chamfer in its retained fiber: policy={policy:?}, error={error:?}"
            )
        });
        assert_eq!(chamfers.certainty, CurveCertainty::Certified);
        assert!(chamfers.value.candidate_count() > 0);
        let mut retained_local_cut = false;
        for_each_corner_region(corner_regions(&chamfers.value), |edited| {
            assert!(edited.has_regularized_filled_left_topology(&policy));
            // The closing chord crosses the source again, so exact
            // regularization can place the chamfer on a later loop.
            retained_local_cut |= edited
                .boundary_loops()
                .iter()
                .flat_map(|boundary| boundary.fragments())
                .filter_map(|fragment| match fragment {
                    BezierSplitFragment2::SelectedFiber(fragment) => Some(fragment.range()),
                    _ => None,
                })
                .flat_map(|range| [range.start(), range.end()])
                .filter_map(CurveParameter2::as_selected_fiber)
                .any(|parameter| {
                    parameter.order_to_real(&Real::zero(), &policy).unwrap()
                        == Classification::Decided(std::cmp::Ordering::Greater)
                        && parameter.cmp_by_refinement(&center, &policy).unwrap()
                            == Classification::Decided(std::cmp::Ordering::Less)
                });
            for (point, expected) in [
                // Both lobes survive the contact split. The small lobe
                // is between y=sqrt(x/2) and the original closing chord.
                (
                    Point2::new(q(1, 1000), q(3, 200)),
                    RegionPointLocation::Inside,
                ),
                (
                    Point2::new(q(1, 5), Real::one()),
                    RegionPointLocation::Inside,
                ),
                // This point lies in the corner removed by the chamfer.
                (
                    Point2::new(q(12, 25), half.clone()),
                    RegionPointLocation::Outside,
                ),
                (p(1, 1), RegionPointLocation::Outside),
            ] {
                let location = edited
                    .classify_point_with_policy(&point.clone().into(), &policy)
                    .unwrap();
                assert_eq!(location.certainty, CurveCertainty::Certified);
                assert_eq!(location.value, Classification::Decided(expected));
            }
        });
        assert!(retained_local_cut);
        #[cfg(feature = "dispatch-trace")]
        {
            assert!(
                trace.path_count(
                    "hypercurve",
                    "selected-fiber-fixed-distance",
                    "retained-local-image",
                ) > 0,
                "the nonlinear chamfer must enter the retained image kernel: {trace:?}",
            );
            assert_eq!(
                trace.path_count(
                    "hypercurve",
                    "selected-fiber-fixed-distance",
                    "global-center-degenerate-fallback",
                ),
                0,
                "the supported nonlinear center must not promote globally: {trace:?}",
            );
        }
    }
}

/// Extend both ends of a selected interval by 1/4 within its chart. Compare both rebuilt
/// parameters to the translated selections in either traversal direction.
#[test]
fn one_fragment_selected_native_extensions_keep_the_local_fiber() {
    let half = r!(1 / 2);
    let third = r!(1 / 3);
    let setback = q(1, 4);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let start = crate::bezier_offset::degree_nine_selected_fiber_parameter_for_test(
            half.clone(),
            32_768,
            &policy,
        );
        let end = crate::bezier_offset::degree_nine_selected_fiber_parameter_for_test(
            third.clone(),
            64,
            &policy,
        );
        let parallel =
            QuadraticBezier2::from_line_segment(LineSeg2::try_new(p(0, 0), p(10, 0)).unwrap())
                .unwrap()
                .parallel_left(Real::zero())
                .unwrap();
        let translated = |center| {
            let Classification::Decided(Some(parameters)) = parallel
                .affine_fixed_distance_parameters_from_selected_parameter(center, &setback, &policy)
                .unwrap()
            else {
                panic!("the affine selected parameter must translate exactly")
            };
            parameters
        };
        let [start_extension, _] = translated(&start);
        let [_, end_extension] = translated(&end);
        for parameter in [&start_extension, &end_extension] {
            assert!(matches!(
                parameter.promoted_bezier_parameter(&policy).unwrap(),
                Classification::Uncertain(_)
            ));
        }
        let point = |parameter| {
            CurvePoint2::from(crate::BezierAnalyticParallelPoint2::new_selected_fiber(
                parallel.clone(),
                parameter,
                &policy,
            ))
        };

        for reversed in [false, true] {
            let mut fragment = BezierSplitFragment2::SelectedFiber(
                crate::bezier_split::BezierSelectedFiberFragment2::new(
                    BezierSelectedFiberSource2::AnalyticParallel(parallel.clone()),
                    CurveParameterRange2::new_validated(
                        CurveParameter2::from_selected_fiber(start.clone()),
                        CurveParameter2::from_selected_fiber(end.clone()),
                    ),
                    point(start.clone()),
                    point(end.clone()),
                ),
            );
            if reversed {
                fragment = fragment.reversed().unwrap();
            }
            let cut = |parameter: &crate::bezier_offset::BezierAlgebraicSelectedFiberParameter2| {
                CornerTrimCut2 {
                    parameter: CurveParameter2::from_selected_fiber(parameter.clone()),
                    point: point(parameter.clone()),
                    placement: CornerPlacement2::Extension,
                    replacement: None,
                }
            };
            let (mut previous_cut, mut next_cut) = if reversed {
                (cut(&start_extension), cut(&end_extension))
            } else {
                (cut(&end_extension), cut(&start_extension))
            };
            CurveCornerChain2::retain_single_fragment_extension_cuts(
                &fragment,
                &mut previous_cut,
                &mut next_cut,
                CurveOperation2::Chamfer,
                &policy,
            )
            .expect("native selected cuts must keep their source chart");
            assert!(previous_cut.parameter.is_retained_scalar());
            assert!(next_cut.parameter.is_retained_scalar());
            let retained = retained_corner_fragment_between_cuts(
                &fragment,
                &previous_cut,
                &next_cut,
                CurveOperation2::Chamfer,
                &policy,
            )
            .expect("one selected extension interval must rebuild in its native chart");
            let BezierSplitFragment2::SelectedFiber(retained) = retained else {
                panic!("one selected extension interval must remain selected")
            };
            assert_eq!(retained.is_reversed(), reversed);
            assert_eq!(
                retained
                    .range()
                    .start()
                    .cmp_by_refinement(
                        &CurveParameter2::from_selected_fiber(start_extension.clone(),),
                        &policy,
                    )
                    .unwrap(),
                Classification::Decided(std::cmp::Ordering::Equal),
            );
            assert_eq!(
                retained
                    .range()
                    .end()
                    .cmp_by_refinement(
                        &CurveParameter2::from_selected_fiber(end_extension.clone()),
                        &policy,
                    )
                    .unwrap(),
                Classification::Decided(std::cmp::Ordering::Equal),
            );
        }
    }
}

/// Extend one or both cuts beyond the unit chart by a setback of six. Rebuild on one
/// finite source range and share the cut points and any untouched endpoint through
/// reversal.
#[test]
fn one_fragment_selected_projective_extensions_keep_the_local_fiber() {
    let half = q(1, 2);
    let third = q(1, 3);
    let setback = Real::from(6_i8);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let start = crate::bezier_offset::degree_nine_selected_fiber_parameter_for_test(
            half.clone(),
            32_768,
            &policy,
        );
        let end = crate::bezier_offset::degree_nine_selected_fiber_parameter_for_test(
            third.clone(),
            64,
            &policy,
        );
        let parallel =
            QuadraticBezier2::from_line_segment(LineSeg2::try_new(p(0, 0), p(10, 0)).unwrap())
                .unwrap()
                .parallel_left(Real::zero())
                .unwrap();
        let translated = |center| {
            let Classification::Decided(Some(parameters)) = parallel
                .affine_fixed_distance_parameters_from_selected_parameter(center, &setback, &policy)
                .unwrap()
            else {
                panic!("the affine selected parameter must translate exactly")
            };
            parameters
        };
        let [start_extension, _] = translated(&start);
        let [_, end_extension] = translated(&end);
        assert_eq!(
            start_extension
                .order_to_real(&Real::zero(), &policy)
                .unwrap(),
            Classification::Decided(std::cmp::Ordering::Less),
        );
        assert_eq!(
            end_extension.order_to_real(&Real::one(), &policy).unwrap(),
            Classification::Decided(std::cmp::Ordering::Greater),
        );
        for parameter in [&start_extension, &end_extension] {
            assert!(matches!(
                parameter.promoted_bezier_parameter(&policy).unwrap(),
                Classification::Uncertain(_)
            ));
        }
        let point = |parameter| {
            CurvePoint2::from(crate::BezierAnalyticParallelPoint2::new_selected_fiber(
                parallel.clone(),
                parameter,
                &policy,
            ))
        };

        for reversed in [false, true] {
            let mut fragment = BezierSplitFragment2::SelectedFiber(
                crate::bezier_split::BezierSelectedFiberFragment2::new(
                    BezierSelectedFiberSource2::AnalyticParallel(parallel.clone()),
                    CurveParameterRange2::new_validated(
                        CurveParameter2::from_selected_fiber(start.clone()),
                        CurveParameter2::from_selected_fiber(end.clone()),
                    ),
                    point(start.clone()),
                    point(end.clone()),
                ),
            );
            if reversed {
                fragment = fragment.reversed().unwrap();
            }
            let cut = |parameter: &crate::bezier_offset::BezierAlgebraicSelectedFiberParameter2| {
                CornerTrimCut2 {
                    parameter: CurveParameter2::from_selected_fiber(parameter.clone()),
                    point: point(parameter.clone()),
                    placement: CornerPlacement2::Extension,
                    replacement: None,
                }
            };
            let (mut previous_cut, mut next_cut) = if reversed {
                (cut(&start_extension), cut(&end_extension))
            } else {
                (cut(&end_extension), cut(&start_extension))
            };
            CurveCornerChain2::retain_single_fragment_extension_cuts(
                &fragment,
                &mut previous_cut,
                &mut next_cut,
                CurveOperation2::Chamfer,
                &policy,
            )
            .expect("selected cuts beyond the native chart need no global projection");
            let replacement = previous_cut
                .replacement
                .as_deref()
                .expect("an exterior interval must retain one finite source range");
            assert!(next_cut.replacement.as_deref() == Some(replacement));
            let BezierSplitFragment2::SelectedFiber(replacement_fragment) = replacement else {
                panic!("selected source boundaries must retain their local fibers")
            };
            assert_eq!(replacement_fragment.is_reversed(), reversed);
            assert!(
                replacement_fragment
                    .start_point()
                    .shares_storage(&next_cut.point)
            );
            assert!(
                replacement_fragment
                    .end_point()
                    .shares_storage(&previous_cut.point)
            );
            for parameter in [
                replacement_fragment.range().start(),
                replacement_fragment.range().end(),
            ] {
                let selected = parameter
                    .as_selected_fiber()
                    .expect("the resource-blocked cut must remain selected");
                assert!(matches!(
                    selected.promoted_bezier_parameter(&policy).unwrap(),
                    Classification::Uncertain(_)
                ));
            }
            assert!(replacement_fragment.parallel_carrier().unwrap() == parallel);
            for (retained, original) in [
                (replacement_fragment.range().start(), &start_extension),
                (replacement_fragment.range().end(), &end_extension),
            ] {
                assert!(retained == &CurveParameter2::from_selected_fiber(original.clone()));
            }
            let retained = retained_corner_fragment_between_cuts(
                &fragment,
                &previous_cut,
                &next_cut,
                CurveOperation2::Chamfer,
                &policy,
            )
            .expect("the selected finite envelope must reconstruct authoritatively");
            let BezierSplitFragment2::SelectedFiber(retained) = retained else {
                panic!("the projective replacement must remain a selected fragment")
            };
            assert!(retained == *replacement_fragment);

            for previous in [false, true] {
                let exterior = match (previous, reversed) {
                    (true, false) | (false, true) => &end_extension,
                    (true, true) | (false, false) => &start_extension,
                };
                let mut one_cut = cut(exterior);
                CurveCornerChain2::retain_corner_cut(
                    &fragment,
                    &mut one_cut,
                    previous,
                    CurveOperation2::Chamfer,
                    &policy,
                )
                .expect("one exterior selected cut must retain a finite envelope");
                assert!(matches!(
                    one_cut.replacement.as_deref(),
                    Some(BezierSplitFragment2::SelectedFiber(_))
                ));
                let rebuilt = retained_corner_fragment_extension(
                    &fragment,
                    one_cut.parameter.clone(),
                    &one_cut.point,
                    one_cut.replacement.as_deref(),
                    previous,
                    CurveOperation2::Chamfer,
                    &policy,
                )
                .expect("one exterior selected extension must reconstruct");
                let [BezierSplitFragment2::SelectedFiber(rebuilt)] = rebuilt.as_slice() else {
                    panic!("one projective extension must remain a selected fragment")
                };
                assert_eq!(rebuilt.is_reversed(), reversed);
                let BezierSplitFragment2::SelectedFiber(original) = &fragment else {
                    unreachable!()
                };
                if previous {
                    assert!(rebuilt.start_point().shares_storage(original.start_point()));
                    assert!(rebuilt.end_point().shares_storage(&one_cut.point));
                } else {
                    assert!(rebuilt.start_point().shares_storage(&one_cut.point));
                    assert!(rebuilt.end_point().shares_storage(original.end_point()));
                }
            }
        }
    }
}

/// A trim-only fillet of radius 1/4 between two selected sides must leave both selected
/// fragments and insert a circular fragment in each returned region.
#[test]
fn selected_parallel_companion_fillets_without_range_promotion() {
    let half = q(1, 2);
    let third = q(1, 3);
    let radius = q(1, 4);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let horizontal_start = crate::bezier_offset::degree_nine_selected_fiber_parameter_for_test(
            half.clone(),
            32_768,
            &policy,
        );
        let curved_end = crate::bezier_offset::degree_nine_selected_fiber_parameter_for_test(
            third.clone(),
            64,
            &policy,
        );
        for parameter in [&horizontal_start, &curved_end] {
            assert!(matches!(
                parameter.promoted_bezier_parameter(&policy).unwrap(),
                Classification::Uncertain(_)
            ));
        }

        let corner = p(4, 0);
        let horizontal =
            QuadraticBezier2::from_line_segment(LineSeg2::try_new(p(0, 0), p(4, 0)).unwrap())
                .unwrap()
                .parallel_left(Real::zero())
                .unwrap();
        let curved = QuadraticBezier2::new(corner.clone(), p(4, 4), p(0, 4))
            .parallel_left(Real::zero())
            .unwrap();
        let selected_point = |parallel: &BezierParallel2, parameter| {
            CurvePoint2::from(crate::BezierAnalyticParallelPoint2::new_selected_fiber(
                parallel.clone(),
                parameter,
                &policy,
            ))
        };
        let horizontal_start_point = selected_point(&horizontal, horizontal_start.clone());
        let curved_end_point = selected_point(&curved, curved_end.clone());
        let previous = BezierSplitFragment2::SelectedFiber(
            crate::bezier_split::BezierSelectedFiberFragment2::new(
                BezierSelectedFiberSource2::AnalyticParallel(horizontal),
                CurveParameterRange2::new_validated(
                    CurveParameter2::from_selected_fiber(horizontal_start),
                    CurveParameter2::from(BezierParameter2::Exact(Real::one())),
                ),
                horizontal_start_point.clone(),
                CurvePoint2::from(corner.clone()),
            ),
        );
        let next = BezierSplitFragment2::SelectedFiber(
            crate::bezier_split::BezierSelectedFiberFragment2::new(
                BezierSelectedFiberSource2::AnalyticParallel(curved),
                CurveParameterRange2::new_validated(
                    CurveParameter2::from(BezierParameter2::Exact(Real::zero())),
                    CurveParameter2::from_selected_fiber(curved_end),
                ),
                CurvePoint2::from(corner),
                curved_end_point.clone(),
            ),
        );
        let closing = match crate::BezierAlgebraicChord2::try_new(
            curved_end_point,
            horizontal_start_point,
            &policy,
        )
        .unwrap()
        {
            Classification::Decided(chord) => BezierSplitFragment2::AlgebraicChord(chord),
            Classification::Uncertain(reason) => {
                panic!("the selected closing chord must construct: {reason:?}")
            }
        };
        let boundary = CurveRegionBoundaryLoop2::new(vec![previous, next, closing], &policy)
            .expect("the two-selected-carrier triangle must close");
        let region = CurveRegion2::try_new_with_loop_topology(
            vec![boundary],
            vec![CurveRegionLoopRole::Material],
            vec![FillRule::NonZero],
            vec![CurveBoundaryInteriorSide2::Left],
        )
        .unwrap();
        let fillets = region
            .fillet_loop_vertex_with_policy(
                0,
                1,
                &crate::CurveFillet2::new(radius.clone()),
                CurveCornerMode2::TrimOnly,
                &policy,
            )
            .unwrap_or_else(|error| {
                panic!(
                    "a selected parallel companion must fillet without promotion: policy={policy:?}, error={error:?}"
                )
            });
        assert_eq!(fillets.certainty, CurveCertainty::Certified);
        assert!(!fillets.value.solutions().is_empty());
        for_each_corner_region(fillet_regions(&fillets.value), |edited| {
            assert!(
                edited.boundary_loops()[0]
                    .fragments()
                    .iter()
                    .any(|fragment| matches!(
                        fragment,
                        BezierSplitFragment2::AlgebraicCuspSemicircle(_)
                    ))
            );
            assert_eq!(
                edited.boundary_loops()[0]
                    .fragments()
                    .iter()
                    .filter(|fragment| {
                        matches!(fragment, BezierSplitFragment2::SelectedFiber(_))
                    })
                    .count(),
                2,
            );
        });
    }
}

/// Chamfer and fillet a triangle with an unpromoted selected range. Check certified
/// candidates, retention of the selected side and additional solutions when extension is
/// allowed.
#[test]
fn resource_blocked_selected_boundary_fillets_and_reconstructs_in_place() {
    let half = r!(1 / 2);
    let radius = r!(1 / 4);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let start = crate::bezier_offset::degree_nine_selected_fiber_parameter_for_test(
            half.clone(),
            32_768,
            &policy,
        );
        assert!(matches!(
            start.promoted_bezier_parameter(&policy).unwrap(),
            Classification::Uncertain(_)
        ));
        let end = q(3, 4);
        let parallel =
            QuadraticBezier2::from_line_segment(LineSeg2::try_new(p(0, 0), p(10, 0)).unwrap())
                .unwrap()
                .parallel_left(Real::zero())
                .unwrap();
        let point = |parameter| {
            CurvePoint2::from(crate::BezierAnalyticParallelPoint2::new_selected_fiber(
                parallel.clone(),
                parameter,
                &policy,
            ))
        };
        let start_point = point(start.clone());
        let end_point = CurvePoint2::from(Point2::new(q(15, 2), Real::zero()));
        let selected = BezierSplitFragment2::SelectedFiber(
            crate::bezier_split::BezierSelectedFiberFragment2::new(
                BezierSelectedFiberSource2::AnalyticParallel(parallel),
                CurveParameterRange2::new_validated(
                    CurveParameter2::from_selected_fiber(start),
                    CurveParameter2::from(BezierParameter2::Exact(end)),
                ),
                start_point.clone(),
                end_point.clone(),
            ),
        );
        let apex = match crate::BezierAlgebraicChord2::translated_endpoint(
            &end_point,
            &Real::zero(),
            &Real::from(5_i8),
            &policy,
        )
        .unwrap()
        {
            Classification::Decided(point) => point,
            Classification::Uncertain(reason) => {
                panic!("selected loop apex must translate: {reason:?}")
            }
        };
        let chord = |start, end| match crate::BezierAlgebraicChord2::try_new(start, end, &policy)
            .unwrap()
        {
            Classification::Decided(chord) => BezierSplitFragment2::AlgebraicChord(chord),
            Classification::Uncertain(reason) => {
                panic!("selected loop chord must construct: {reason:?}")
            }
        };
        let vertical = BezierSplitFragment2::Materialized {
            start: BezierParameter2::Exact(Real::zero()),
            end: BezierParameter2::Exact(Real::one()),
            curve: BezierSubcurve2::Quadratic(
                QuadraticBezier2::from_line_segment(
                    LineSeg2::try_new(
                        end_point
                            .coordinates()
                            .expect("the selected corner endpoint is represented")
                            .clone(),
                        apex.coordinates()
                            .expect("the translated represented apex stays represented")
                            .clone(),
                    )
                    .unwrap(),
                )
                .unwrap(),
            ),
        };
        let boundary = CurveRegionBoundaryLoop2::new(
            vec![selected, vertical, chord(apex, start_point)],
            &policy,
        )
        .expect("the selected triangle must close with shared endpoint evidence");
        let region = CurveRegion2::try_new_with_loop_topology(
            vec![boundary],
            vec![CurveRegionLoopRole::Material],
            vec![FillRule::NonZero],
            vec![CurveBoundaryInteriorSide2::Left],
        )
        .unwrap();
        let chamfers = region
            .chamfer_loop_vertex_by_setbacks_with_policy(
                0,
                1,
                radius.clone(),
                radius.clone(),
                CurveCornerMode2::TrimOnly,
                &policy,
            )
            .unwrap_or_else(|error| {
                panic!(
                    "resource-blocked selected boundary must chamfer and rebuild: policy={policy:?}, error={error:?}"
                )
            });
        assert_eq!(chamfers.certainty, CurveCertainty::Certified);
        assert!(chamfers.value.candidate_count() > 0);
        let fillets = region
            .fillet_loop_vertex_with_policy(
                0,
                1,
                &crate::CurveFillet2::new(radius.clone()),
                CurveCornerMode2::TrimOnly,
                &policy,
            )
            .unwrap_or_else(|error| {
                panic!(
                    "resource-blocked selected boundary must fillet and rebuild: policy={policy:?}, error={error:?}"
                )
            });
        assert_eq!(fillets.certainty, CurveCertainty::Certified);
        assert!(!fillets.value.solutions().is_empty());
        let extended_fillets = region
            .fillet_loop_vertex_with_policy(
                0,
                1,
                &crate::CurveFillet2::new(radius.clone()),
                CurveCornerMode2::TrimOrExtend,
                &policy,
            )
            .unwrap_or_else(|error| {
                panic!(
                    "resource-blocked selected boundary must extend and rebuild: policy={policy:?}, error={error:?}"
                )
            });
        assert_eq!(extended_fillets.certainty, CurveCertainty::Certified);
        assert!(
            extended_fillets.value.solutions().len() > fillets.value.solutions().len(),
            "the selected incident chart must contribute exterior fillet candidates"
        );
        let mut retained_local_boundary = false;
        for_each_corner_region(fillet_regions(&fillets.value), |edited| {
            retained_local_boundary |= edited.boundary_loops()[0]
                .fragments()
                .iter()
                .any(|fragment| matches!(fragment, BezierSplitFragment2::SelectedFiber(_)));
        });
        assert!(retained_local_boundary);
    }
}

/// Materialize the closed cubic with controls (4, 0) and (0, 4) between
/// two visits to the origin. Use either traversal to edit its single seam.
fn one_fragment_materialized_corner_region(reversed: bool, policy: &CurveContext) -> CurveRegion2 {
    let seam = p(0, 0);
    let mut fragment = BezierSplitFragment2::Materialized {
        start: BezierParameter2::Exact(Real::zero()),
        end: BezierParameter2::Exact(Real::one()),
        curve: BezierSubcurve2::Cubic(CubicBezier2::new(seam.clone(), p(4, 0), p(0, 4), seam)),
    };
    if reversed {
        fragment = fragment
            .reversed()
            .expect("the materialized closed cubic reverses exactly");
    }
    let boundary = CurveRegionBoundaryLoop2::new(vec![fragment], policy)
        .expect("the materialized one-fragment loop closes exactly");
    CurveRegion2::try_new_with_loop_topology(
        vec![boundary],
        vec![CurveRegionLoopRole::Material],
        vec![FillRule::NonZero],
        vec![if reversed {
            CurveBoundaryInteriorSide2::Right
        } else {
            CurveBoundaryInteriorSide2::Left
        }],
    )
    .expect("the materialized one-fragment loop has authored topology")
}

/// Use the rectangle with x in `[1/√2, 2]` and y in `[0, 2]`. Three
/// chords retain the selected lower-left point or its vertical translation.
/// The right edge is an ordinary line represented by a quadratic.
fn retained_straight_extension_region(reversed: bool, policy: &CurveContext) -> CurveRegion2 {
    let parameter = positive_inverse_sqrt_parameter(2, policy);
    let source = RationalBezier2::try_new(vec![p(0, 0), p(1, 0)], vec![Real::one(), Real::one()])
        .expect("the algebraic endpoint source is finite");
    let lower_left = crate::tests::decided(
        crate::rational_bezier_general::exact_contact_point_evidence(&source, &parameter, policy)
            .expect("the algebraic endpoint has exact evidence"),
    );
    let upper_left = match crate::BezierAlgebraicChord2::translated_endpoint(
        &lower_left,
        &Real::zero(),
        &Real::from(2_i8),
        policy,
    )
    .expect("the retained endpoint translates exactly")
    {
        Classification::Decided(point) => point,
        Classification::Uncertain(reason) => {
            panic!("the retained endpoint translation must be decided: {reason:?}")
        }
    };
    let exact = |point: Point2| CurvePoint2::from(point);
    let chord = |start, end| match crate::BezierAlgebraicChord2::try_new(start, end, policy)
        .expect("the retained straight support is valid")
    {
        Classification::Decided(chord) => BezierSplitFragment2::AlgebraicChord(chord),
        Classification::Uncertain(reason) => {
            panic!("the retained straight support must be decided: {reason:?}")
        }
    };
    let mut fragments = vec![
        chord(lower_left.clone(), exact(p(2, 0))),
        BezierSplitFragment2::Materialized {
            start: BezierParameter2::Exact(Real::zero()),
            end: BezierParameter2::Exact(Real::one()),
            curve: BezierSubcurve2::Quadratic(
                QuadraticBezier2::from_line_segment(LineSeg2::try_new(p(2, 0), p(2, 2)).unwrap())
                    .unwrap(),
            ),
        },
        chord(exact(p(2, 2)), upper_left.clone()),
        chord(upper_left, lower_left),
    ];
    if reversed {
        fragments = fragments
            .into_iter()
            .rev()
            .map(|fragment| {
                fragment
                    .reversed()
                    .expect("the retained rectangle reverses")
            })
            .collect();
    }
    let boundary = CurveRegionBoundaryLoop2::new(fragments, policy)
        .expect("the retained straight loop closes exactly");
    CurveRegion2::try_new_with_loop_topology(
        vec![boundary],
        vec![CurveRegionLoopRole::Material],
        vec![FillRule::NonZero],
        vec![if reversed {
            CurveBoundaryInteriorSide2::Right
        } else {
            CurveBoundaryInteriorSide2::Left
        }],
    )
    .expect("the retained straight loop has authored topology")
}

/// End the parabola (t − 1, (t − 1)²) at the origin beside a vertical
/// line. Extending past t = 1 can require a selected setback parameter.
fn retained_nonlinear_extension_region(reversed: bool, policy: &CurveContext) -> CurveRegion2 {
    let materialized = |curve| BezierSplitFragment2::Materialized {
        start: BezierParameter2::Exact(Real::zero()),
        end: BezierParameter2::Exact(Real::one()),
        curve,
    };
    // B(t) = (t - 1, (t - 1)^2). Its endpoint is the edited corner and
    // the increasing exterior ray has both rational and irrational fixed-
    // distance contacts used below.
    let mut fragments = vec![
        materialized(BezierSubcurve2::Quadratic(QuadraticBezier2::new(
            p(-1, 1),
            Point2::new(r!(-1 / 2), Real::zero()),
            p(0, 0),
        ))),
        materialized(BezierSubcurve2::Quadratic(
            QuadraticBezier2::from_line_segment(LineSeg2::try_new(p(0, 0), p(0, 3)).unwrap())
                .unwrap(),
        )),
        materialized(BezierSubcurve2::Quadratic(
            QuadraticBezier2::from_line_segment(LineSeg2::try_new(p(0, 3), p(-3, 3)).unwrap())
                .unwrap(),
        )),
        materialized(BezierSubcurve2::Quadratic(
            QuadraticBezier2::from_line_segment(LineSeg2::try_new(p(-3, 3), p(-1, 1)).unwrap())
                .unwrap(),
        )),
    ];
    if reversed {
        fragments = fragments
            .into_iter()
            .rev()
            .map(|fragment| fragment.reversed().expect("the nonlinear loop reverses"))
            .collect();
    }
    let boundary = CurveRegionBoundaryLoop2::new(fragments, policy)
        .expect("the nonlinear extension loop closes exactly");
    CurveRegion2::try_new_with_loop_topology(
        vec![boundary],
        vec![CurveRegionLoopRole::Material],
        vec![FillRule::NonZero],
        vec![if reversed {
            CurveBoundaryInteriorSide2::Right
        } else {
            CurveBoundaryInteriorSide2::Left
        }],
    )
    .expect("the nonlinear extension loop has authored topology")
}

/// Join the rational parabola x = t/(2 − t), y = x² to a line at (1, 1).
/// Exterior cuts must stay on the finite branch before the pole at t = 2.
fn retained_rational_extension_region(reversed: bool, policy: &CurveContext) -> CurveRegion2 {
    let materialized = |curve| BezierSplitFragment2::Materialized {
        start: BezierParameter2::Exact(Real::zero()),
        end: BezierParameter2::Exact(Real::one()),
        curve,
    };
    let half = r!(1 / 2);
    let quarter = r!(1 / 4);
    // R(t) = (t / (2 - t), (t / (2 - t))^2). The edited endpoint is
    // R(1) = (1, 1), and its increasing incident cell ends at the pole
    // t = 2. Setback sqrt(68) has the represented exterior contact
    // R(3/2) = (3, 9); setback one has an algebraic exterior contact whose
    // first coarse isolator reaches the pole and therefore exercises exact
    // finite-envelope refinement.
    let rational = RationalBezier2::try_new(
        vec![p(0, 0), Point2::new(half.clone(), Real::zero()), p(1, 1)],
        vec![Real::one(), half, quarter],
    )
    .unwrap();
    let mut fragments = vec![
        materialized(BezierSubcurve2::Rational(rational)),
        materialized(BezierSubcurve2::Quadratic(
            QuadraticBezier2::from_line_segment(LineSeg2::try_new(p(1, 1), p(1, 12)).unwrap())
                .unwrap(),
        )),
        materialized(BezierSubcurve2::Quadratic(
            QuadraticBezier2::from_line_segment(LineSeg2::try_new(p(1, 12), p(-3, 12)).unwrap())
                .unwrap(),
        )),
        materialized(BezierSubcurve2::Quadratic(
            QuadraticBezier2::from_line_segment(LineSeg2::try_new(p(-3, 12), p(0, 0)).unwrap())
                .unwrap(),
        )),
    ];
    if reversed {
        fragments = fragments
            .into_iter()
            .rev()
            .map(|fragment| fragment.reversed().expect("the rational loop reverses"))
            .collect();
    }
    let boundary = CurveRegionBoundaryLoop2::new(fragments, policy)
        .expect("the rational extension loop closes exactly");
    CurveRegion2::try_new_with_loop_topology(
        vec![boundary],
        vec![CurveRegionLoopRole::Material],
        vec![FillRule::NonZero],
        vec![if reversed {
            CurveBoundaryInteriorSide2::Right
        } else {
            CurveBoundaryInteriorSide2::Left
        }],
    )
    .expect("the rational extension loop has authored topology")
}

/// Meet the line to `line_end` at (1, 1) on (t, t²). Use either a selected
/// unit-weight rational span or a zero-distance parallel for the parabola,
/// then close with straight edges and optionally reverse the walk.
fn retained_analytic_parabola_extension_region(
    selected: bool,
    reversed: bool,
    line_end: Point2,
    policy: &CurveContext,
) -> CurveRegion2 {
    let start = p(0, 0);
    let corner = p(1, 1);
    let source = QuadraticBezier2::new(
        start.clone(),
        Point2::new(q(1, 2), Real::zero()),
        corner.clone(),
    );
    let first = if selected {
        let rational = RationalBezier2::try_new(
            source.control_points().into_iter().cloned().collect(),
            vec![Real::one(); 3],
        )
        .expect("the selected parabola is finite");
        BezierSplitFragment2::SelectedFiber(crate::bezier_split::BezierSelectedFiberFragment2::new(
            BezierSelectedFiberSource2::Rational(rational),
            CurveParameterRange2::new_validated(
                CurveParameter2::from(BezierParameter2::Exact(Real::zero())),
                CurveParameter2::from(BezierParameter2::Exact(Real::one())),
            ),
            CurvePoint2::from(start.clone()),
            CurvePoint2::from(corner.clone()),
        ))
    } else {
        let Classification::Decided(fragment) = crate::BezierParallelFragment2::try_new(
            source.parallel_left(Real::zero()).unwrap(),
            BezierParameterRange2::from_exact(Real::zero(), Real::one()),
            policy,
        )
        .expect("the analytic parabola range is valid") else {
            panic!("the complete analytic parabola range must be decided");
        };
        BezierSplitFragment2::AnalyticParallel(fragment)
    };
    let line = |start, end| BezierSplitFragment2::Materialized {
        start: BezierParameter2::Exact(Real::zero()),
        end: BezierParameter2::Exact(Real::one()),
        curve: BezierSubcurve2::Quadratic(
            QuadraticBezier2::from_line_segment(LineSeg2::try_new(start, end).unwrap()).unwrap(),
        ),
    };
    let mut fragments = vec![
        first,
        line(corner, line_end.clone()),
        line(line_end, p(-2, 3)),
        line(p(-2, 3), p(-2, -2)),
        line(p(-2, -2), p(0, -2)),
        line(p(0, -2), start),
    ];
    if reversed {
        fragments = fragments
            .into_iter()
            .rev()
            .map(|fragment| fragment.reversed().expect("the analytic loop reverses"))
            .collect();
    }
    let boundary = CurveRegionBoundaryLoop2::new(fragments, policy)
        .expect("the retained analytic parabola loop closes exactly");
    CurveRegion2::try_new_with_loop_topology(
        vec![boundary],
        vec![CurveRegionLoopRole::Material],
        vec![FillRule::NonZero],
        vec![if reversed {
            CurveBoundaryInteriorSide2::Right
        } else {
            CurveBoundaryInteriorSide2::Left
        }],
    )
    .expect("the retained analytic parabola loop has authored topology")
}

/// Accept either endpoint only on a certified strict coincidence. Missing
/// evidence, a failed evaluation or uncertainty supplies no match.
fn retained_fragment_has_exact_endpoint(
    fragment: &BezierSplitFragment2,
    expected: &Point2,
) -> bool {
    let expected = CurvePoint2::from(expected.clone());
    [true, false].into_iter().any(|start| {
        let Ok(Classification::Decided(Some(point))) =
            curve_fragment_endpoint_point(fragment, start, &CurveContext::STRICT)
        else {
            return false;
        };
        let equality = point.coincides_with_with_policy(&expected, &CurveContext::STRICT);
        equality.certainty == CurveCertainty::Certified
            && equality.value == Classification::Decided(true)
    })
}

/// Detect a selected rational source with at least one algebraic Bézier
/// parameter. Other retained point representations do not pass this check.
fn retained_rational_fragment_has_algebraic_endpoint(fragment: &BezierSplitFragment2) -> bool {
    let BezierSplitFragment2::SelectedFiber(fragment) = fragment else {
        return false;
    };
    fragment.rational_curve().is_some()
        && [fragment.range().start(), fragment.range().end()]
            .into_iter()
            .any(|parameter| {
                matches!(
                    parameter.as_bezier_parameter(),
                    Some(BezierParameter2::Algebraic(_))
                )
            })
}

/// Borrow every isolated edit, treating a unique result as a singleton.
/// Panic on an explicit no-solution outcome and report its reason.
fn corner_regions(solutions: &CurveCornerSolutions2<CurveRegion2>) -> &[CurveRegion2] {
    match solutions {
        CurveCornerSolutions2::NoSolution(reason) => panic!("no exact corner edit: {reason:?}"),
        CurveCornerSolutions2::Unique(region) => std::slice::from_ref(region),
        CurveCornerSolutions2::Multiple(regions) => regions,
    }
}

/// Require a nonempty slice of isolated fillet regions, reporting the
/// construction's no-solution reason if there are none.
fn fillet_regions(solutions: &CurveCornerSolutions2<CurveRegion2>) -> &[CurveRegion2] {
    assert!(
        !solutions.solutions().is_empty(),
        "no isolated fillets: {:?}",
        solutions.no_solution_reason()
    );
    solutions.solutions()
}

/// Visit every isolated edit in order and reject a vacuous test run.
fn for_each_corner_region(solutions: &[CurveRegion2], visit: impl FnMut(&CurveRegion2)) {
    assert!(!solutions.is_empty());
    solutions.iter().for_each(visit);
}

/// Require one loop per candidate, the specified number of selected trims
/// and at least the requested number of other pieces after a seam edit.
fn assert_one_fragment_edit_shape(
    solutions: &[CurveRegion2],
    selected_fragment_count: usize,
    minimum_inserted_fragment_count: usize,
) {
    for_each_corner_region(solutions, |region| {
        assert_eq!(region.boundary_loops().len(), 1);
        let fragments = region.boundary_loops()[0].fragments();
        assert_eq!(
            fragments
                .iter()
                .filter(|fragment| matches!(fragment, BezierSplitFragment2::SelectedFiber(_)))
                .count(),
            selected_fragment_count,
        );
        assert!(
            fragments.len() >= selected_fragment_count + minimum_inserted_fragment_count,
            "the edit must retain its seam-side trims and inserted carrier: {fragments:?}"
        );
    });
}

/// Chamfer the selected cubic seam with setbacks of 1/2 in either traversal. Each
/// certified solution retains one source interval and one connector.
#[test]
fn one_fragment_selected_loop_chamfers_from_one_interval() {
    let setback = r!(1 / 2);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let region = one_fragment_selected_corner_region(reversed, &policy);
            let result = region
                .chamfer_loop_vertex_by_setbacks_with_policy(
                    0,
                    0,
                    setback.clone(),
                    setback.clone(),
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
                .unwrap_or_else(|error| {
                    panic!(
                        "the one-fragment selected loop must chamfer: policy={policy:?}, reversed={reversed}, error={error:?}"
                    )
                });
            assert_eq!(result.certainty, CurveCertainty::Certified);
            assert!(
                result.value.candidate_count() > 0,
                "the authored seam has an admissible chamfer: policy={policy:?}, reversed={reversed}, result={:?}",
                result.value
            );
            assert_one_fragment_edit_shape(corner_regions(&result.value), 1, 1);
        }
    }
}

/// On a rectangle with algebraic chord endpoints, extension adds both chamfer and fillet
/// solutions. Require regularized material beyond both incident edges in an extended
/// candidate.
#[test]
fn retained_algebraic_straights_trim_or_extend_chamfer_and_fillet() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let region = retained_straight_extension_region(reversed, &policy);
            let corner = if reversed { 3 } else { 1 };
            let trim_chamfers = region
                .chamfer_loop_vertex_by_setbacks_with_policy(
                    0,
                    corner,
                    Real::one(),
                    Real::one(),
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
                .expect("the retained straight corner trims exactly");
            assert_eq!(trim_chamfers.certainty, CurveCertainty::Certified);
            let trim_chamfers = trim_chamfers.into_value();
            let extended_chamfers = region
                .chamfer_loop_vertex_by_setbacks_with_policy(
                    0,
                    corner,
                    Real::one(),
                    Real::one(),
                    CurveCornerMode2::TrimOrExtend,
                    &policy,
                )
                .expect("the retained straight corner extends exactly");
            assert_eq!(extended_chamfers.certainty, CurveCertainty::Certified);
            let extended_chamfers = extended_chamfers.into_value();
            assert!(
                extended_chamfers.candidate_count() > trim_chamfers.candidate_count(),
                "extension must publish the exterior-ray chamfer branches"
            );

            let trim_fillets = region
                .fillet_loop_vertex_with_policy(
                    0,
                    corner,
                    &crate::CurveFillet2::new(Real::one()),
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
                .expect("the retained straight corner fillets exactly");
            assert_eq!(trim_fillets.certainty, CurveCertainty::Certified);
            let trim_fillets = trim_fillets.into_value();
            let extended_fillets = region
                .fillet_loop_vertex_with_policy(
                    0,
                    corner,
                    &crate::CurveFillet2::new(Real::one()),
                    CurveCornerMode2::TrimOrExtend,
                    &policy,
                )
                .expect("the retained straight fillet extends exactly");
            assert_eq!(extended_fillets.certainty, CurveCertainty::Certified);
            let extended_fillets = extended_fillets.into_value();
            assert!(
                { extended_fillets.solutions().len() } > { trim_fillets.solutions().len() },
                "extension must publish the exterior-ray fillet branch"
            );

            for solutions in [
                corner_regions(&extended_chamfers),
                fillet_regions(&extended_fillets),
            ] {
                let mut found_both_extensions = false;
                for_each_corner_region(solutions, |edited| {
                    assert!(edited.has_regularized_filled_left_topology(&policy));
                    let has_endpoint = |point: &Point2| {
                        edited.boundary_loops().iter().any(|boundary| {
                            boundary.fragments().iter().any(|fragment| {
                                retained_fragment_has_exact_endpoint(fragment, point)
                            })
                        })
                    };
                    let both_extensions = has_endpoint(&p(3, 0)) && has_endpoint(&p(2, -1));
                    found_both_extensions |= both_extensions;
                    for (point, expected) in [
                        (p(1, 1), RegionPointLocation::Inside),
                        (p(5, 5), RegionPointLocation::Outside),
                    ] {
                        let location = edited
                            .classify_point_with_policy(&point.clone().into(), &policy)
                            .unwrap();
                        assert_eq!(location.certainty, CurveCertainty::Certified);
                        assert_eq!(location.value, Classification::Decided(expected));
                    }
                    if both_extensions {
                        // Both exterior cuts enclose material below and to
                        // the right of the old corner, possibly on a second
                        // normalized loop touching the rectangle at (2,0).
                        let exterior = Point2::new(q(17, 8), -q(1, 8));
                        let location = edited
                            .classify_point_with_policy(&exterior.clone().into(), &policy)
                            .unwrap();
                        assert_eq!(location.certainty, CurveCertainty::Certified);
                        assert_eq!(
                            location.value,
                            Classification::Decided(RegionPointLocation::Inside)
                        );
                    }
                });
                assert!(
                    found_both_extensions,
                    "one candidate must extend both incident straight carriers"
                );
            }
        }
    }
}

/// Extend the polynomial side through rational and algebraic cuts. For the unit setback
/// verify the added lobe and the filled sectors at the parabola’s original corner.
#[test]
fn retained_polynomial_chamfer_extends_exact_and_algebraic_incident_roots() {
    use RegionPointLocation::{Boundary, Inside, Outside};

    let sqrt_two = Real::from(2_i8).sqrt().unwrap();
    let added_material = Point2::new(q(1, 2), q(3, 10));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let region = retained_nonlinear_extension_region(reversed, &policy);
            assert_eq!(
                region
                    .classify_point_with_policy(&added_material.clone().into(), &policy)
                    .unwrap()
                    .value,
                Classification::Decided(Outside)
            );
            let corner = if reversed { 3 } else { 1 };
            let setbacks = |setback| {
                if reversed {
                    (Real::zero(), setback)
                } else {
                    (setback, Real::zero())
                }
            };
            for (setback, exact_endpoint) in
                [(sqrt_two.clone(), Some(p(1, 1))), (Real::one(), None)]
            {
                let (previous_setback, next_setback) = setbacks(setback.clone());
                let trim = region
                    .chamfer_loop_vertex_by_setbacks_with_policy(
                        0,
                        corner,
                        previous_setback.clone(),
                        next_setback.clone(),
                        CurveCornerMode2::TrimOnly,
                        &policy,
                    )
                    .expect("the nonlinear corner has an interior setback")
                    .into_value();
                let extended = region
                    .chamfer_loop_vertex_by_setbacks_with_policy(
                        0,
                        corner,
                        previous_setback,
                        next_setback,
                        CurveCornerMode2::TrimOrExtend,
                        &policy,
                    )
                    .unwrap_or_else(|error| {
                        panic!(
                            "the nonlinear incident ray must extend: policy={policy:?}, reversed={reversed}, setback={setback:?}, error={error:?}"
                        )
                    });
                assert_eq!(extended.certainty, CurveCertainty::Certified);
                let extended = extended.into_value();
                assert!(extended.candidate_count() > trim.candidate_count());
                let mut found_extension = false;
                let mut found_added_material = false;
                for_each_corner_region(corner_regions(&extended), |edited| {
                    assert!(matches!(
                        edited
                            .classify_point_with_policy(&p(10, 10).into(), &policy)
                            .expect("the canonicalized extension remains classifiable")
                            .into_value(),
                        Classification::Decided(_)
                    ));
                    found_extension |= edited
                        .boundary_loops()
                        .iter()
                        .flat_map(CurveRegionBoundaryLoop2::fragments)
                        .any(|fragment| match &exact_endpoint {
                            Some(endpoint) => {
                                retained_fragment_has_exact_endpoint(fragment, endpoint)
                            }
                            None => retained_rational_fragment_has_algebraic_endpoint(fragment),
                        });
                    if exact_endpoint.is_none()
                        && edited
                            .classify_point_with_policy(&added_material.clone().into(), &policy)
                            .unwrap()
                            .value
                            == Classification::Decided(Inside)
                    {
                        found_added_material = true;
                        // For setback one, the added lobe lies between
                        // y=x^2 and y=a*x, a=sqrt((sqrt(5)-1)/2). It only
                        // touches the original material at the corner.
                        for (point, location) in [
                            (Point2::new(q(-1, 2), Real::one()), Inside),
                            (Point2::new(q(1, 2), q(1, 4)), Boundary),
                            (Point2::new(q(1, 2), q(1, 2)), Outside),
                            (p(0, 0), Boundary),
                        ] {
                            assert_eq!(
                                edited
                                    .classify_point_with_policy(&point.clone().into(), &policy)
                                    .unwrap()
                                    .value,
                                Classification::Decided(location),
                                "the extended corner must preserve the intended filled sectors"
                            );
                        }
                    }
                });
                assert!(
                    found_extension,
                    "an edited candidate must retain the exterior nonlinear carrier"
                );
                assert!(exact_endpoint.is_some() || found_added_material);
            }
        }
    }
}

/// Extend the rational side in its incident pole-free cell. Require extra candidates and
/// the expected exact or algebraic endpoint in a classifiable result.
#[test]
fn retained_rational_chamfer_extends_exact_and_algebraic_pre_pole_roots() {
    let sqrt_sixty_eight = Real::from(68_i8).sqrt().unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let region = retained_rational_extension_region(reversed, &policy);
            let corner = if reversed { 3 } else { 1 };
            let setbacks = |setback| {
                if reversed {
                    (Real::zero(), setback)
                } else {
                    (setback, Real::zero())
                }
            };
            for (setback, exact_endpoint) in [
                (sqrt_sixty_eight.clone(), Some(p(3, 9))),
                (Real::one(), None),
            ] {
                let (previous_setback, next_setback) = setbacks(setback.clone());
                let trim = region
                    .chamfer_loop_vertex_by_setbacks_with_policy(
                        0,
                        corner,
                        previous_setback.clone(),
                        next_setback.clone(),
                        CurveCornerMode2::TrimOnly,
                        &policy,
                    )
                    .expect("the rational corner has a decided trim result")
                    .into_value();
                let extended = region
                    .chamfer_loop_vertex_by_setbacks_with_policy(
                        0,
                        corner,
                        previous_setback,
                        next_setback,
                        CurveCornerMode2::TrimOrExtend,
                        &policy,
                    )
                    .unwrap_or_else(|error| {
                        panic!(
                            "the rational incident cell must extend: policy={policy:?}, reversed={reversed}, setback={setback:?}, error={error:?}"
                        )
                    });
                assert_eq!(extended.certainty, CurveCertainty::Certified);
                let extended = extended.into_value();
                assert!(extended.candidate_count() > trim.candidate_count());
                let mut found_extension = false;
                for_each_corner_region(corner_regions(&extended), |edited| {
                    assert!(matches!(
                        edited
                            .classify_point_with_policy(&p(20, 20).into(), &policy)
                            .expect("the pole-free rational extension remains classifiable")
                            .into_value(),
                        Classification::Decided(_)
                    ));
                    found_extension |= edited
                        .boundary_loops()
                        .iter()
                        .flat_map(CurveRegionBoundaryLoop2::fragments)
                        .any(|fragment| match &exact_endpoint {
                            Some(endpoint) => {
                                retained_fragment_has_exact_endpoint(fragment, endpoint)
                            }
                            None => retained_rational_fragment_has_algebraic_endpoint(fragment),
                        });
                });
                assert!(
                    found_extension,
                    "an edited candidate must retain the pre-pole rational extension"
                );
            }
        }
    }
}

/// Check the regularized sets of parabola edits in both retained representations. A
/// crossing can hide a construction cut or an entire fillet, while an exposed major arc
/// adds material.
#[test]
fn retained_analytic_corners_preserve_normalized_sets() {
    use RegionPointLocation::{Boundary, Inside, Outside};

    let exact_line_end = Point2::new(Real::one() + q(38280, 91901), Real::one() + q(83549, 91901));
    let algebraic_line_end = Point2::new(q(23, 13), q(37, 13));
    let exact_cut = Point2::new(q(6, 5), q(36, 25));
    let chamfer_setback = (Real::from(146_i16).sqrt().unwrap() / Real::from(25_i8)).unwrap();
    // P(t)=(t,t^2) meets the outgoing line again at t=m-1. This
    // crossing precedes the construction cut t=6/5, so normalization
    // consumes that cut and the straight connector inside old material.
    let crossing_parameter = q(83549, 38280) - Real::one();
    let crossing = Point2::new(
        crossing_parameter.clone(),
        &crossing_parameter * &crossing_parameter,
    );
    let chamfer_samples = [
        (
            "exposed parabola",
            Point2::new(q(11, 10), q(121, 100)),
            Boundary,
        ),
        (
            "added material",
            Point2::new(q(11, 10), q(243, 200)),
            Inside,
        ),
        ("source/line crossing", crossing.clone(), Boundary),
        ("consumed construction cut", exact_cut.clone(), Inside),
    ];
    // For r=299/125 the exterior circle has center (-126/125,59/25).
    // Its CCW continuation is the major arc, adding material beyond the
    // original x=-2 wall. The source residual factors as
    // (t-6/5)^2 * (t^2+(12/5)t+3/5), whose other roots are negative.
    let exact_fillet_samples = [
        (
            "exposed parabola",
            Point2::new(q(11, 10), q(121, 100)),
            Boundary,
        ),
        (
            "added source lobe",
            Point2::new(q(11, 10), q(243, 200)),
            Inside,
        ),
        ("source/line crossing", crossing, Boundary),
        ("consumed tangent contact", exact_cut, Inside),
        (
            "circle extreme",
            Point2::new(q(-17, 5), q(59, 25)),
            Boundary,
        ),
        ("added circle interior", p(-3, 2), Inside),
    ];
    // For slope 12/5 and r=1/2 the exterior source contact lies in
    // (7/5,141/100). Its entire tangent disk is inside old material:
    // x>1/5, x<23/13, y>1 and y<37/13, on the material side of the
    // outgoing line. Normalization consumes the algebraic contact and
    // arc, leaving the visible rational crossing P(7/5).
    let algebraic_fillet_samples = [
        (
            "exposed parabola",
            Point2::new(q(13, 10), q(169, 100)),
            Boundary,
        ),
        (
            "added material",
            Point2::new(q(13, 10), q(341, 200)),
            Inside,
        ),
        (
            "source/line crossing",
            Point2::new(q(7, 5), q(49, 25)),
            Boundary,
        ),
    ];
    let common_samples = [
        ("original interior", p(-1, 0), Inside),
        ("far exterior", p(10, 10), Outside),
    ];

    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            for selected in [false, true] {
                let assert_extended_set =
                    |solutions: &[CurveRegion2],
                     operation: &str,
                     samples: &[(&str, Point2, RegionPointLocation)]| {
                        let mut found = false;
                        let mut observations = Vec::new();
                        for_each_corner_region(solutions, |edited| {
                            assert!(edited.has_regularized_filled_left_topology(&policy));
                            let observed: Vec<_> = samples
                                .iter()
                                .chain(&common_samples)
                                .map(|(label, point, _)| {
                                    let location = edited.classify_point_with_policy(&point.clone().into(), &policy).unwrap();
                                    assert_eq!(
                                        location.certainty,
                                        CurveCertainty::Certified,
                                        "{operation}: {label}, policy={policy:?}, reversed={reversed}, selected={selected}",
                                    );
                                    match location.value {
                                        Classification::Decided(location) => location,
                                        Classification::Uncertain(reason) => panic!(
                                            "{operation}: {label} remained {reason:?}, policy={policy:?}, reversed={reversed}, selected={selected}"
                                        ),
                                    }
                                })
                                .collect();
                            found |= observed
                                .iter()
                                .zip(samples.iter().chain(&common_samples))
                                .all(|(actual, (_, _, expected))| actual == expected);
                            observations.push(observed);
                        });
                        assert!(
                            found,
                            "{operation}: the exact extended set was lost, policy={policy:?}, reversed={reversed}, selected={selected}, locations={observations:?}",
                        );
                    };
                let corner = if reversed { 5 } else { 1 };
                let region = retained_analytic_parabola_extension_region(
                    selected,
                    reversed,
                    exact_line_end.clone(),
                    &policy,
                );
                let (previous_setback, next_setback) = if reversed {
                    (Real::zero(), chamfer_setback.clone())
                } else {
                    (chamfer_setback.clone(), Real::zero())
                };
                let chamfers = region
                    .chamfer_loop_vertex_by_setbacks_with_policy(
                        0,
                        corner,
                        previous_setback,
                        next_setback,
                        CurveCornerMode2::TrimOrExtend,
                        &policy,
                    )
                    .unwrap_or_else(|error| {
                        panic!(
                            "the retained analytic chamfer must extend: policy={policy:?}, reversed={reversed}, selected={selected}, error={error:?}"
                        )
                    });
                assert_eq!(chamfers.certainty, CurveCertainty::Certified);
                assert_extended_set(corner_regions(&chamfers.value), "chamfer", &chamfer_samples);

                let fillets = region
                    .fillet_loop_vertex_with_policy(
                        0,
                        corner,
                        &crate::CurveFillet2::new(q(299, 125)),
                        CurveCornerMode2::TrimOrExtend,
                        &policy,
                    )
                    .unwrap_or_else(|error| {
                        panic!(
                            "the retained analytic fillet must extend: policy={policy:?}, reversed={reversed}, selected={selected}, error={error:?}"
                        )
                    });
                assert_eq!(fillets.certainty, CurveCertainty::Certified);
                assert_extended_set(
                    fillet_regions(&fillets.value),
                    "exact fillet",
                    &exact_fillet_samples,
                );

                let algebraic = retained_analytic_parabola_extension_region(
                    selected,
                    reversed,
                    algebraic_line_end.clone(),
                    &policy,
                )
                .fillet_loop_vertex_with_policy(
                    0,
                    corner,
                    &crate::CurveFillet2::new(q(1, 2)),
                    CurveCornerMode2::TrimOrExtend,
                    &policy,
                )
                .unwrap_or_else(|error| {
                    panic!(
                        "the algebraic retained fillet must extend: policy={policy:?}, reversed={reversed}, selected={selected}, error={error:?}"
                    )
                });
                assert_eq!(algebraic.certainty, CurveCertainty::Certified);
                assert_extended_set(
                    fillet_regions(&algebraic.value),
                    "algebraic fillet",
                    &algebraic_fillet_samples,
                );
            }
        }
    }
}

/// Chamfer both ends of the same materialized cubic at distance 1/2. The rebuilt loop
/// has two fragments for either traversal.
#[test]
fn one_fragment_materialized_loop_chamfers_to_one_middle_interval() {
    let setback = r!(1 / 2);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let region = one_fragment_materialized_corner_region(reversed, &policy);
            let result = region
                .chamfer_loop_vertex_by_setbacks_with_policy(
                    0,
                    0,
                    setback.clone(),
                    setback.clone(),
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
                .unwrap_or_else(|error| {
                    panic!(
                        "the materialized one-fragment loop must chamfer: policy={policy:?}, reversed={reversed}, error={error:?}"
                    )
                });
            assert_eq!(result.certainty, CurveCertainty::Certified);
            for_each_corner_region(corner_regions(&result.value), |edited| {
                assert_eq!(
                    edited.boundary_loops()[0].fragments().len(),
                    2,
                    "two nonzero cuts must retain one middle source interval and one chamfer"
                );
            });
        }
    }
}

/// Extending the closed cubic adds chamfer solutions. Reevaluate the source at both
/// selected cuts, accounting for the difference between parameter order and traversal.
#[test]
fn one_fragment_materialized_loop_extends_algebraic_chamfer_cuts_once() {
    let setback = r!(1 / 2);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let region = one_fragment_materialized_corner_region(reversed, &policy);
            let trimmed = region
                .chamfer_loop_vertex_by_setbacks_with_policy(
                    0,
                    0,
                    setback.clone(),
                    setback.clone(),
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
                .expect("the one-fragment cubic has interior chamfer cuts")
                .into_value();
            let extended = region
                .chamfer_loop_vertex_by_setbacks_with_policy(
                    0,
                    0,
                    setback.clone(),
                    setback.clone(),
                    CurveCornerMode2::TrimOrExtend,
                    &policy,
                )
                .unwrap_or_else(|error| {
                    panic!(
                        "the algebraic one-fragment chamfer must extend: policy={policy:?}, reversed={reversed}, error={error:?}"
                    )
                });
            assert_eq!(extended.certainty, CurveCertainty::Certified);
            assert!(
                extended.value.candidate_count() > trimmed.candidate_count(),
                "the incident rays must add projective chamfer candidates"
            );
            let mut retained_algebraic_interval = false;
            for_each_corner_region(corner_regions(&extended.value), |edited| {
                for fragment in edited.boundary_loops()[0].fragments() {
                    let BezierSplitFragment2::SelectedFiber(selected) = fragment else {
                        continue;
                    };
                    retained_algebraic_interval |=
                        [selected.range().start(), selected.range().end()]
                            .into_iter()
                            .all(corner_parameter_needs_retained_source);
                    let source = selected
                        .rational_curve()
                        .expect("the retained cubic source")
                        .parallel_left(Real::zero())
                        .unwrap();
                    // The range stays ordered in the source chart, while
                    // endpoint evidence follows the fragment's traversal.
                    let (start, end) = if selected.is_reversed() {
                        (selected.range().end(), selected.range().start())
                    } else {
                        (selected.range().start(), selected.range().end())
                    };
                    for (parameter, point) in
                        [(start, selected.start_point()), (end, selected.end_point())]
                    {
                        // Evaluate the support independently of its stored endpoints.
                        // The exact source parameter may lie outside [0, 1].
                        let replay = CurvePoint2::from(
                            crate::BezierAnalyticParallelPoint2::new_with_region_parameter_and_tangent_distance(
                                source.clone(), parameter, Real::zero(), &policy,
                            ).expect("a cubic source accepts each retained scalar")
                        );
                        let equality = replay.coincides_with_with_policy(point, &policy);
                        assert_eq!(equality.certainty, CurveCertainty::Certified);
                        assert_eq!(
                            equality.value,
                            Classification::Decided(true),
                            "endpoint replay must respect traversal: input_reversed={reversed}, fragment_reversed={}",
                            selected.is_reversed(),
                        );
                    }
                }
            });
            assert!(
                retained_algebraic_interval,
                "one source range must retain its two algebraic cuts"
            );
        }
    }
}

/// Compare trim-only and extended chamfers at the selected cubic seam. Require an
/// exterior interval that still identifies the original support.
#[test]
fn one_fragment_selected_loop_extends_chamfer_cuts_on_its_analytic_carrier() {
    let setback = r!(1 / 2);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let region = one_fragment_selected_corner_region(reversed, &policy);
            let trimmed = region
                .chamfer_loop_vertex_by_setbacks_with_policy(
                    0,
                    0,
                    setback.clone(),
                    setback.clone(),
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
                .expect("the retained closed cubic has interior chamfer cuts")
                .into_value();
            let extended = region
                .chamfer_loop_vertex_by_setbacks_with_policy(
                    0,
                    0,
                    setback.clone(),
                    setback.clone(),
                    CurveCornerMode2::TrimOrExtend,
                    &policy,
                )
                .unwrap_or_else(|error| {
                    panic!(
                        "the retained one-fragment chamfer must extend: policy={policy:?}, reversed={reversed}, error={error:?}"
                    )
                });
            assert_eq!(extended.certainty, CurveCertainty::Certified);
            assert!(extended.value.candidate_count() > trimmed.candidate_count());
            let original_support =
                CurveSupport2::from_fragment(&region.boundary_loops()[0].fragments()[0]);
            let unit = CurveParameterRange2::unit();
            let mut found_extension = false;
            for_each_corner_region(corner_regions(&extended.value), |edited| {
                found_extension |= edited.boundary_loops()[0]
                    .fragments()
                    .iter()
                    .any(|fragment| {
                        let same_support =
                            match (CurveSupport2::from_fragment(fragment), &original_support) {
                                (
                                    CurveSupport2::Bezier(retained),
                                    CurveSupport2::Bezier(original),
                                ) => &retained == original,
                                (
                                    CurveSupport2::Parallel(retained),
                                    CurveSupport2::Parallel(original),
                                ) => &retained == original,
                                _ => false,
                            };
                        same_support
                            && matches!(
                                crate::bezier_split::CurveParameterDomain2::new(&unit, None)
                                    .contains_finite_range(
                                        &fragment.curve_region_parameter_range(),
                                        &policy
                                    )
                                    .unwrap(),
                                Classification::Decided(false),
                            )
                    });
            });
            assert!(
                found_extension,
                "the exterior interval must retain its original support"
            );
        }
    }
}

/// Chamfer a closed quartic parallel at distance 1/4 from its source. Extension adds
/// candidates and the trace must record use of the certified cut chord.
#[test]
fn one_fragment_nonzero_parallel_loop_extends_chamfer_cuts_on_one_finite_envelope() {
    let setback = r!(1 / 2);
    let distance = r!(1 / 4);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let seam = p(0, 0);
            let source = RationalBezier2::try_new(
                vec![seam.clone(), p(3, 0), p(0, 3), p(-3, 0), seam.clone()],
                vec![Real::one(); 5],
            )
            .unwrap();
            let parallel = BezierParallel2::from_source(
                BezierParallelSource2::Rational(source),
                distance.clone(),
            )
            .unwrap();
            let range = BezierParameterRange2::from_exact(Real::zero(), Real::one());
            let Classification::Decided(fragment) =
                crate::BezierParallelFragment2::try_new(parallel, range, &policy).unwrap()
            else {
                panic!("the quartic parallel must have one regular authored span");
            };
            let mut fragment = BezierSplitFragment2::AnalyticParallel(fragment);
            if reversed {
                fragment = fragment.reversed().unwrap();
            }
            let boundary = CurveRegionBoundaryLoop2::new(vec![fragment], &policy).unwrap();
            let region = CurveRegion2::try_new_with_loop_topology(
                vec![boundary],
                vec![CurveRegionLoopRole::Material],
                vec![FillRule::NonZero],
                vec![if reversed {
                    CurveBoundaryInteriorSide2::Right
                } else {
                    CurveBoundaryInteriorSide2::Left
                }],
            )
            .unwrap();
            let trimmed = region
                .chamfer_loop_vertex_by_setbacks_with_policy(
                    0,
                    0,
                    setback.clone(),
                    setback.clone(),
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
                .unwrap()
                .into_value();
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::reset();
            let extended_work = || {
                region.chamfer_loop_vertex_by_setbacks_with_policy(
                    0,
                    0,
                    setback.clone(),
                    setback.clone(),
                    CurveCornerMode2::TrimOrExtend,
                    &policy,
                )
            };
            #[cfg(feature = "dispatch-trace")]
            let extended = hyperreal::dispatch_trace::with_recording(extended_work);
            #[cfg(not(feature = "dispatch-trace"))]
            let extended = extended_work();
            #[cfg(feature = "dispatch-trace")]
            let trace = hyperreal::dispatch_trace::take_trace();
            let extended = extended.unwrap();
            assert_eq!(extended.certainty, CurveCertainty::Certified);
            assert!(extended.value.candidate_count() > trimmed.candidate_count());
            #[cfg(feature = "dispatch-trace")]
            assert!(
                trace.path_count(
                    "hypercurve",
                    "curve-region-retained-chamfer",
                    "certified-cut-chord",
                ) > 0,
                "the finite envelope must retain the original cut-chord certificate: {trace:?}",
            );
        }
    }
}

/// Set one setback to zero at either end of a selected cubic seam. Each candidate must
/// contain exactly one copy of the surviving span and its connector.
#[test]
fn one_fragment_selected_loop_one_sided_chamfers_do_not_duplicate_the_source() {
    let setback = r!(1 / 2);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            for (previous_setback, next_setback) in [
                (Real::zero(), setback.clone()),
                (setback.clone(), Real::zero()),
            ] {
                let region = one_fragment_selected_corner_region(reversed, &policy);
                let result = region
                    .chamfer_loop_vertex_by_setbacks_with_policy(
                        0,
                        0,
                        previous_setback,
                        next_setback,
                        CurveCornerMode2::TrimOnly,
                        &policy,
                    )
                    .unwrap_or_else(|error| {
                        panic!(
                            "the one-sided selected seam must chamfer: policy={policy:?}, reversed={reversed}, error={error:?}"
                        )
                    });
                assert_eq!(result.certainty, CurveCertainty::Certified);
                assert_one_fragment_edit_shape(corner_regions(&result.value), 1, 1);
                for_each_corner_region(corner_regions(&result.value), |edited| {
                    assert_eq!(
                        edited.boundary_loops()[0].fragments().len(),
                        2,
                        "a one-sided chamfer must not retain a second copy of its only source fragment"
                    );
                });
            }
        }
    }
}

/// Fillet the selected cubic seam with radius 1/4 in both directions. Keep one source
/// interval and a circular connector.
#[test]
fn one_fragment_selected_loop_fillets_from_one_interval() {
    let radius = r!(1 / 4);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let region = one_fragment_selected_corner_region(reversed, &policy);
            let result = region
                .fillet_loop_vertex_with_policy(
                    0,
                    0,
                    &crate::CurveFillet2::new(radius.clone()),
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
                .unwrap_or_else(|error| {
                    panic!(
                        "the one-fragment selected loop must fillet: policy={policy:?}, reversed={reversed}, error={error:?}"
                    )
                });
            assert_eq!(result.certainty, CurveCertainty::Certified);
            assert!(
                !result.value.solutions().is_empty(),
                "the authored seam has an admissible fillet: policy={policy:?}, reversed={reversed}, result={:?}",
                result.value
            );
            assert_one_fragment_edit_shape(fillet_regions(&result.value), 1, 1);
            for_each_corner_region(fillet_regions(&result.value), |edited| {
                assert!(
                    edited.boundary_loops()[0]
                        .fragments()
                        .iter()
                        .any(|fragment| {
                            matches!(fragment, BezierSplitFragment2::AlgebraicCuspSemicircle(_))
                        })
                );
            });
        }
    }
}

/// Use the rational self-contact of a closed Pythagorean-hodograph cubic to fillet its
/// seam at radius 7√3/768. Verify the retained interval and connector.
#[test]
fn one_fragment_ph_loop_fillets_through_rational_self_contact() {
    let root_three = Real::from(3_i8).sqrt().unwrap();
    let control_x = r!(1 / 18);
    let control_y = -((Real::one() / (&root_three * Real::from(6_i8))).unwrap());
    let radius = ((Real::from(7_i8) * &root_three) / Real::from(768_i16)).unwrap();
    let seam = p(0, 0);
    let source = RationalBezier2::try_new(
        vec![
            seam.clone(),
            Point2::new(control_x.clone(), control_y.clone()),
            Point2::new(-control_x, control_y),
            seam.clone(),
        ],
        vec![Real::one(); 4],
    )
    .expect("the closed cubic PH source is finite");

    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let range = CurveParameterRange2::new_validated(
                CurveParameter2::from(BezierParameter2::Exact(Real::zero())),
                CurveParameter2::from(BezierParameter2::Exact(Real::one())),
            );
            let mut fragment = BezierSplitFragment2::SelectedFiber(
                crate::bezier_split::BezierSelectedFiberFragment2::new(
                    BezierSelectedFiberSource2::Rational(source.clone()),
                    range,
                    CurvePoint2::from(seam.clone()),
                    CurvePoint2::from(seam.clone()),
                ),
            );
            if reversed {
                fragment = fragment
                    .reversed()
                    .expect("the selected closed PH cubic reverses exactly");
            }
            let boundary = CurveRegionBoundaryLoop2::new(vec![fragment], &policy)
                .expect("the selected one-fragment PH loop closes exactly");
            let region = CurveRegion2::try_new_with_loop_topology(
                vec![boundary],
                vec![CurveRegionLoopRole::Material],
                vec![FillRule::NonZero],
                vec![if reversed {
                    CurveBoundaryInteriorSide2::Left
                } else {
                    CurveBoundaryInteriorSide2::Right
                }],
            )
            .expect("the selected PH loop has authored topology");
            let result = region
                .fillet_loop_vertex_with_policy(
                    0,
                    0,
                    &crate::CurveFillet2::new(radius.clone()),
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
                .unwrap_or_else(|error| {
                    panic!(
                        "the exact PH self-contact must fillet: policy={policy:?}, reversed={reversed}, error={error:?}"
                    )
                });
            assert_eq!(result.certainty, CurveCertainty::Certified);
            assert!(!result.value.solutions().is_empty());
            assert_one_fragment_edit_shape(fillet_regions(&result.value), 1, 1);
        }
    }
}

/// Extend a closed Pythagorean-hodograph cubic to parameters −1/2 and 3/2. Check both
/// lobes and their boundary samples after a fillet and a chamfer, allowing the
/// arrangement to split the trace.
#[test]
fn closed_ph_corner_edits_preserve_both_normalized_source_lobes() {
    // This is the regular closed PH cubic used by the direct projective
    // self-contact regression: P(t)=(t(1-t)(1-2t), -sqrt(3)t(1-t))/6.
    // The exterior cuts at -1/2 and 3/2 enclose two source lobes touching
    // at P(0)=P(1). Regularization may split that interval across loops.
    let root_three = Real::from(3_i8).sqrt().unwrap();
    let control_x = r!(1 / 18);
    let control_y = -((&root_three / Real::from(18_i8)).unwrap());
    let radius = ((Real::from(13_i8) * &root_three) / Real::from(48_i8)).unwrap();
    let setback = (Real::from(7_i8).sqrt().unwrap() / Real::from(8_i8)).unwrap();
    let previous_cut = Point2::new(r!(1 / 4), (&root_three / Real::from(8_i8)).unwrap());
    let next_cut = Point2::new(-r!(1 / 4), (&root_three / Real::from(8_i8)).unwrap());
    let source = CubicBezier2::new(
        p(0, 0),
        Point2::new(control_x.clone(), control_y.clone()),
        Point2::new(-control_x, control_y),
        p(0, 0),
    );
    // Independent samples P(-1/4), P(1/4), P(3/4), P(5/4) require
    // both exterior source arms and the original lower lobe to survive.
    // The selected fillet circle has center (0,17sqrt(3)/48), and
    // |P(t)-center|^2-r^2=(s^2-1)^2(4s^2+9)/36 for s=t-1/2.
    // Thus it has no additional source crossing. Its lowest point is
    // sqrt(3)/12; the chamfer lies at sqrt(3)/8. Both lie above the
    // upper interior sample, while the lower lobe reaches -sqrt(3)/24.
    let boundary_samples = [
        Point2::new(-q(5, 64), &root_three * q(5, 96)),
        Point2::new(q(1, 64), -(&root_three * q(1, 32))),
        Point2::new(-q(1, 64), -(&root_three * q(1, 32))),
        Point2::new(q(5, 64), &root_three * q(5, 96)),
    ];

    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let mut fragment = BezierSplitFragment2::Materialized {
                start: BezierParameter2::Exact(Real::zero()),
                end: BezierParameter2::Exact(Real::one()),
                curve: BezierSubcurve2::Cubic(source.clone()),
            };
            if reversed {
                fragment = fragment
                    .reversed()
                    .expect("the materialized closed PH cubic reverses exactly");
            }
            let boundary = CurveRegionBoundaryLoop2::new(vec![fragment], &policy)
                .expect("the one-fragment PH loop closes exactly");
            let region = CurveRegion2::try_new_with_loop_topology(
                vec![boundary],
                vec![CurveRegionLoopRole::Material],
                vec![FillRule::NonZero],
                vec![if reversed {
                    CurveBoundaryInteriorSide2::Left
                } else {
                    CurveBoundaryInteriorSide2::Right
                }],
            )
            .expect("the one-fragment PH loop has authored topology");
            let fillets = region
                .fillet_loop_vertex_with_policy(
                    0,
                    0,
                    &crate::CurveFillet2::new(radius.clone()),
                    CurveCornerMode2::TrimOrExtend,
                    &policy,
                )
                .unwrap_or_else(|error| {
                    panic!(
                        "the one-fragment projective fillet must rebuild: policy={policy:?}, reversed={reversed}, error={error:?}"
                    )
                });
            assert_eq!(fillets.certainty, CurveCertainty::Certified);
            let assert_extended_set = |solutions: &[CurveRegion2]| {
                let mut found = false;
                for_each_corner_region(solutions, |edited| {
                    assert!(edited.has_regularized_filled_left_topology(&policy));
                    let has_cut = |cut: &Point2| {
                        edited.boundary_loops().iter().any(|boundary| {
                            boundary
                                .fragments()
                                .iter()
                                .any(|fragment| retained_fragment_has_exact_endpoint(fragment, cut))
                        })
                    };
                    if !has_cut(&next_cut) || !has_cut(&previous_cut) {
                        return;
                    }
                    for (index, point) in boundary_samples.iter().enumerate() {
                        let location = edited
                            .classify_point_with_policy(&point.clone().into(), &policy)
                            .unwrap();
                        assert_eq!(location.certainty, CurveCertainty::Certified);
                        assert_eq!(
                            location.value,
                            Classification::Decided(RegionPointLocation::Boundary),
                            "source sample {index}, reversed={reversed}, policy={policy:?}",
                        );
                    }
                    for (point, expected) in [
                        (
                            Point2::new(Real::zero(), -q(1, 24)),
                            RegionPointLocation::Inside,
                        ),
                        (
                            Point2::new(Real::zero(), q(1, 24)),
                            RegionPointLocation::Inside,
                        ),
                        (p(1, 1), RegionPointLocation::Outside),
                    ] {
                        let location = edited
                            .classify_point_with_policy(&point.clone().into(), &policy)
                            .unwrap();
                        assert_eq!(location.certainty, CurveCertainty::Certified);
                        assert_eq!(location.value, Classification::Decided(expected));
                    }
                    found = true;
                });
                assert!(found, "the exact extended source lobes were lost");
            };
            assert_extended_set(fillet_regions(&fillets.value));

            let chamfers = region
                .chamfer_loop_vertex_by_setbacks_with_policy(
                    0,
                    0,
                    setback.clone(),
                    setback.clone(),
                    CurveCornerMode2::TrimOrExtend,
                    &policy,
                )
                .unwrap_or_else(|error| {
                    panic!(
                        "the one-fragment projective chamfer must rebuild: policy={policy:?}, reversed={reversed}, error={error:?}"
                    )
                });
            assert_eq!(chamfers.certainty, CurveCertainty::Certified);
            assert_extended_set(corner_regions(&chamfers.value));
        }
    }
}

/// Extend the closed Pythagorean-hodograph cubic with a fillet of radius 13√3/48. Both
/// analytic and selected spans must retain the source beyond the unit domain.
#[test]
fn one_fragment_retained_ph_loop_extends_fillet_on_one_analytic_carrier() {
    let root_three = Real::from(3_i8).sqrt().unwrap();
    let control_x = r!(1 / 18);
    let control_y = -((&root_three / Real::from(18_i8)).unwrap());
    let radius = ((Real::from(13_i8) * &root_three) / Real::from(48_i8)).unwrap();
    let source = CubicBezier2::new(
        p(0, 0),
        Point2::new(control_x.clone(), control_y.clone()),
        Point2::new(-control_x, control_y),
        p(0, 0),
    );
    let selected_source = RationalBezier2::try_new(
        source.control_points().into_iter().cloned().collect(),
        vec![Real::one(); 4],
    )
    .expect("the closed cubic PH source is finite");

    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            for selected in [false, true] {
                let mut fragment = if selected {
                    let seam = p(0, 0);
                    BezierSplitFragment2::SelectedFiber(
                        crate::bezier_split::BezierSelectedFiberFragment2::new(
                            BezierSelectedFiberSource2::Rational(selected_source.clone()),
                            CurveParameterRange2::new_validated(
                                CurveParameter2::from(BezierParameter2::Exact(Real::zero())),
                                CurveParameter2::from(BezierParameter2::Exact(Real::one())),
                            ),
                            CurvePoint2::from(seam.clone()),
                            CurvePoint2::from(seam),
                        ),
                    )
                } else {
                    let parallel = source.parallel_left(Real::zero()).unwrap();
                    let Classification::Decided(fragment) =
                        crate::BezierParallelFragment2::try_new(
                            parallel,
                            BezierParameterRange2::from_exact(Real::zero(), Real::one()),
                            &policy,
                        )
                        .unwrap()
                    else {
                        panic!("the complete PH analytic span must be regular");
                    };
                    BezierSplitFragment2::AnalyticParallel(fragment)
                };
                if reversed {
                    fragment = fragment.reversed().unwrap();
                }
                let boundary = CurveRegionBoundaryLoop2::new(vec![fragment], &policy).unwrap();
                let region = CurveRegion2::try_new_with_loop_topology(
                    vec![boundary],
                    vec![CurveRegionLoopRole::Material],
                    vec![FillRule::NonZero],
                    vec![if reversed {
                        CurveBoundaryInteriorSide2::Left
                    } else {
                        CurveBoundaryInteriorSide2::Right
                    }],
                )
                .unwrap();
                let extended = region
                    .fillet_loop_vertex_with_policy(
                        0,
                        0,
                        &crate::CurveFillet2::new(radius.clone()),
                        CurveCornerMode2::TrimOrExtend,
                        &policy,
                    )
                    .unwrap_or_else(|error| {
                        panic!(
                            "the retained projective fillet must rebuild: policy={policy:?}, reversed={reversed}, selected={selected}, error={error:?}"
                        )
                    });
                assert_eq!(extended.certainty, CurveCertainty::Certified);
                let original_support =
                    CurveSupport2::from_fragment(&region.boundary_loops()[0].fragments()[0]);
                let unit = CurveParameterRange2::unit();
                let mut found_extension = false;
                for_each_corner_region(fillet_regions(&extended.value), |edited| {
                    found_extension |=
                        edited.boundary_loops()[0]
                            .fragments()
                            .iter()
                            .any(|fragment| {
                                let same_support = match (
                                    CurveSupport2::from_fragment(fragment),
                                    &original_support,
                                ) {
                                    (
                                        CurveSupport2::Bezier(retained),
                                        CurveSupport2::Bezier(original),
                                    ) => &retained == original,
                                    (
                                        CurveSupport2::Parallel(retained),
                                        CurveSupport2::Parallel(original),
                                    ) => &retained == original,
                                    _ => false,
                                };
                                same_support
                                    && matches!(
                                        crate::bezier_split::CurveParameterDomain2::new(
                                            &unit, None
                                        )
                                        .contains_finite_range(
                                            &fragment.curve_region_parameter_range(),
                                            &policy
                                        )
                                        .unwrap(),
                                        Classification::Decided(false),
                                    )
                            });
                });
                assert!(
                    found_extension,
                    "the exterior interval must retain its original support"
                );
            }
        }
    }
}

/// Independently encode the legs of a right triangle at (4, 0) as zero
/// parallels or materialized quadratics. Choose the carriers before reversal
/// so the fillet exercises both incident orders.
fn parallel_pair_fillet_region(
    previous_retained: bool,
    next_retained: bool,
    reversed: bool,
    policy: &CurveContext,
) -> CurveRegion2 {
    let fragment = |start: Point2, end: Point2, retained: bool| {
        let half = r!(1 / 2);
        let curve = QuadraticBezier2::new(start.clone(), start.lerp(&end, half), end.clone());
        if retained {
            let parallel = curve
                .parallel_left(Real::zero())
                .expect("the exact-line analytic parallel is valid");
            let range = BezierParameterRange2::new_validated(
                BezierParameter2::Exact(Real::zero()),
                BezierParameter2::Exact(Real::one()),
            );
            let Classification::Decided(fragment) =
                crate::BezierParallelFragment2::try_new(parallel, range, policy)
                    .expect("the complete analytic range is valid")
            else {
                panic!("the exact analytic range must be decided");
            };
            BezierSplitFragment2::AnalyticParallel(fragment)
        } else {
            BezierSplitFragment2::Materialized {
                start: BezierParameter2::Exact(Real::zero()),
                end: BezierParameter2::Exact(Real::one()),
                curve: BezierSubcurve2::Quadratic(curve),
            }
        }
    };
    let mut fragments = vec![
        fragment(p(0, 0), p(4, 0), previous_retained),
        fragment(p(4, 0), p(4, 4), next_retained),
        fragment(p(4, 4), p(0, 0), false),
    ];
    let interior_side = if reversed {
        fragments = fragments
            .iter()
            .rev()
            .map(|fragment| fragment.reversed().expect("the exact fixture reverses"))
            .collect();
        CurveBoundaryInteriorSide2::Right
    } else {
        CurveBoundaryInteriorSide2::Left
    };
    let boundary = CurveRegionBoundaryLoop2::new(fragments, policy)
        .expect("the parallel-pair fixture closes exactly");
    CurveRegion2::try_new_with_loop_topology(
        vec![boundary],
        vec![CurveRegionLoopRole::Material],
        vec![FillRule::NonZero],
        vec![interior_side],
    )
    .expect("the parallel-pair fixture has authored topology")
}

/// Mix direct and retained parallel sides in either orientation. Each trim must yield
/// one certified fillet whose material still contains (3, 1).
#[test]
fn direct_mixed_and_retained_parallel_pairs_share_the_fillet_kernel() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (previous_retained, next_retained) in [(false, true), (true, false), (true, true)] {
            for reversed in [false, true] {
                let region = parallel_pair_fillet_region(
                    previous_retained,
                    next_retained,
                    reversed,
                    &policy,
                );
                let corner = if reversed { 2 } else { 1 };
                let result = region
                    .fillet_loop_vertex_with_policy(
                        0,
                        corner,
                        &crate::CurveFillet2::new(Real::one()),
                        CurveCornerMode2::TrimOnly,
                        &policy,
                    )
                    .unwrap_or_else(|error| {
                        panic!(
                            "the unified parallel pair must fillet: policy={policy:?}, previous_retained={previous_retained}, next_retained={next_retained}, reversed={reversed}, error={error:?}"
                        )
                    });
                assert_eq!(result.certainty, CurveCertainty::Certified);
                let filleted = {
                    let solutions = result.value;
                    let mut candidates = solutions.into_solutions();
                    assert_eq!(candidates.len(), 1, "expected one isolated fillet");
                    candidates.pop().unwrap()
                };
                assert_eq!(
                    filleted
                        .classify_point_with_policy(&p(3, 1).into(), &policy)
                        .expect("the unified parallel-pair fillet remains classifiable")
                        .into_value(),
                    Classification::Decided(RegionPointLocation::Inside),
                );
            }
        }
    }
}

/// Isolate the positive root of 2t² − 1 between 2/3 and 3/4 under the requested policy.
fn sqrt_half_algebraic_parameter(policy: &CurveContext) -> BezierParameter2 {
    let polynomial = BezierParameterPolynomial::try_new_power_basis_with_policy(
        vec![Real::from(-1_i8), Real::zero(), Real::from(2_i8)],
        policy,
    )
    .expect("the quadratic parameter polynomial is valid");
    let Classification::Decided(polynomial) = polynomial else {
        panic!("the exact polynomial must be decided");
    };
    let interval = BezierParameterInterval::try_new_with_policy(r!(2 / 3), r!(3 / 4), policy)
        .expect("the isolating interval is valid");
    let Classification::Decided(interval) = interval else {
        panic!("the exact interval must be decided");
    };
    let parameter =
        BezierAlgebraicParameter2::try_isolate_with_policy(polynomial, interval, policy)
            .expect("sqrt(1/2) has one root in the supplied interval");
    let Classification::Decided(parameter) = parameter else {
        panic!("the exact algebraic parameter must be decided");
    };
    BezierParameter2::Algebraic(parameter)
}

/// Isolate the positive root of 3t² − 1 in `[1/2, 2/3]` and retain the
/// selector for a center independent of the first circle's quadratic field.
fn sqrt_third_algebraic_parameter(policy: &CurveContext) -> BezierParameter2 {
    let polynomial = BezierParameterPolynomial::try_new_power_basis_with_policy(
        vec![Real::from(-1_i8), Real::zero(), Real::from(3_i8)],
        policy,
    )
    .expect("the quadratic parameter polynomial is valid");
    let Classification::Decided(polynomial) = polynomial else {
        panic!("the exact polynomial must be decided");
    };
    let interval = BezierParameterInterval::try_new_with_policy(r!(1 / 2), r!(2 / 3), policy)
        .expect("the isolating interval is valid");
    let Classification::Decided(interval) = interval else {
        panic!("the exact interval must be decided");
    };
    let parameter =
        BezierAlgebraicParameter2::try_isolate_with_policy(polynomial, interval, policy)
            .expect("sqrt(1/3) has one root in the supplied interval");
    let Classification::Decided(parameter) = parameter else {
        panic!("the exact algebraic parameter must be decided");
    };
    BezierParameter2::Algebraic(parameter)
}

/// Outgoing carrier at the left end of the selected lower semicircle.
#[derive(Clone, Copy)]
enum SelectedCircleFilletNeighbor2 {
    /// Minor circular conic with the supplied nonzero homogeneous scale.
    RationalArc(
        /// Common scale of the three conic weights.
        i8,
    ),
    /// The minor conic elevated exactly to degree five at the given scale.
    ElevatedRationalArc(
        /// Common weight scale before degree elevation.
        i8,
    ),
    /// Complementary major arc using the opposite middle weight sign.
    MajorRationalArc(
        /// Scale applied to both end weights and the opposite-signed middle weight.
        i8,
    ),
    /// The scaled major conic after exact elevation to degree five.
    ElevatedMajorRationalArc(
        /// Common scale of the signed weights before degree elevation.
        i8,
    ),
    /// Quarter arc on the incoming support, making the join smooth.
    ConcentricRationalArc,
    /// Independently selected circular neighbor with its own center.
    SelectedCircle,
    /// Zero offset of a curved quadratic when true or an affine one when false.
    AnalyticParallel(
        /// True selects the curved source and false selects the straight source.
        bool,
    ),
    /// Segment represented by an affine quadratic.
    DirectLine,
    /// The same segment with nonuniform quadratic speed.
    DirectBezier,
}

/// Evaluate the rational quadratic (t², 0) at the positive root of 2t² − 1.
/// Keep the selector alongside the exact center (1/2, 0) for related constructions.
fn selected_circle_fixture_center(policy: &CurveContext) -> (BezierParameter2, CurvePoint2) {
    let center_parameter = sqrt_half_algebraic_parameter(policy);
    let BezierParameter2::Algebraic(parameter) = &center_parameter else {
        panic!("sqrt(1/2) must remain an isolated algebraic parameter");
    };
    let center_source = RationalBezier2::try_new(
        vec![p(0, 0), p(0, 0), p(1, 0)],
        vec![Real::one(), Real::one(), Real::one()],
    )
    .expect("the selected center source is a valid rational quadratic");
    let center = CurvePoint2::from(crate::tests::decided(
        center_source
            .point_at_algebraic_parameter(parameter, policy)
            .expect("the selected center has an exact rational image"),
    ));
    (center_parameter, center)
}

/// Close the clockwise lower unit semicircle and its specified neighbor
/// with a straight return. Reversal also exchanges the material side.
fn selected_circle_neighbor_region(
    policy: &CurveContext,
    neighbor: SelectedCircleFilletNeighbor2,
    reversed: bool,
) -> CurveRegion2 {
    let (center_parameter, center) = selected_circle_fixture_center(policy);
    let BezierParameter2::Algebraic(center_parameter) = &center_parameter else {
        panic!("sqrt(1/2) must remain an isolated algebraic parameter");
    };
    let Classification::Decided(Some(support)) =
        crate::bezier_offset::BezierAlgebraicCuspSemicircle2::from_retained_axis_aligned_center(
            &center,
            (1, 0),
            Real::one(),
            true,
            policy,
        )
        .expect("the selected center defines an exact clockwise semicircle")
    else {
        panic!("the nonzero selected semicircle must be decided");
    };

    let alpha = r!(1 / 2);
    let half_sqrt_two = alpha.clone().sqrt().unwrap();
    let start = Point2::new(&alpha + Real::one(), Real::zero());
    let join = Point2::new(&alpha - Real::one(), Real::zero());
    let arc_end = Point2::new(alpha.clone(), Real::one());
    let neighbor = match neighbor {
        SelectedCircleFilletNeighbor2::RationalArc(homogeneous_scale)
        | SelectedCircleFilletNeighbor2::ElevatedRationalArc(homogeneous_scale)
        | SelectedCircleFilletNeighbor2::MajorRationalArc(homogeneous_scale)
        | SelectedCircleFilletNeighbor2::ElevatedMajorRationalArc(homogeneous_scale) => {
            let scale = Real::from(homogeneous_scale);
            let major = matches!(
                neighbor,
                SelectedCircleFilletNeighbor2::MajorRationalArc(_)
                    | SelectedCircleFilletNeighbor2::ElevatedMajorRationalArc(_)
            );
            let arc = RationalQuadraticBezier2::try_new(
                join.clone(),
                Point2::new(alpha.clone(), Real::zero()),
                arc_end.clone(),
                scale.clone(),
                if major {
                    -(&scale * half_sqrt_two)
                } else {
                    &scale * half_sqrt_two
                },
                scale,
            )
            .expect("the retained quarter circle has a valid homogeneous gauge");
            assert!(
                matches!(
                    crate::arc_bezier::rational_quadratic_circular_arc(&arc, policy),
                    Ok(Classification::Decided(Some(_)))
                ),
                "the authored exact quarter circle must promote as circular"
            );
            let curve = if matches!(
                neighbor,
                SelectedCircleFilletNeighbor2::ElevatedRationalArc(_)
                    | SelectedCircleFilletNeighbor2::ElevatedMajorRationalArc(_)
            ) {
                BezierSubcurve2::Rational(
                    RationalBezier2::try_from(&arc)
                        .unwrap()
                        .elevated_to_degree(5)
                        .expect("the circular conic elevates exactly"),
                )
            } else {
                BezierSubcurve2::RationalQuadratic(arc)
            };
            BezierSplitFragment2::Materialized {
                start: BezierParameter2::Exact(Real::zero()),
                end: BezierParameter2::Exact(Real::one()),
                curve,
            }
        }
        SelectedCircleFilletNeighbor2::ConcentricRationalArc => {
            let arc = RationalQuadraticBezier2::try_new(
                join.clone(),
                Point2::new(&alpha - Real::one(), Real::one()),
                arc_end.clone(),
                Real::one(),
                half_sqrt_two,
                Real::one(),
            )
            .expect("the concentric quarter circle has a valid homogeneous gauge");
            assert!(matches!(
                crate::arc_bezier::rational_quadratic_circular_arc(&arc, policy),
                Ok(Classification::Decided(Some(_)))
            ));
            BezierSplitFragment2::Materialized {
                start: BezierParameter2::Exact(Real::zero()),
                end: BezierParameter2::Exact(Real::one()),
                curve: BezierSubcurve2::RationalQuadratic(arc),
            }
        }
        SelectedCircleFilletNeighbor2::SelectedCircle => {
            let neighbor_center_source = RationalBezier2::try_new(
                vec![p(0, 1), p(0, 1), p(-1, 1)],
                vec![Real::one(), Real::one(), Real::one()],
            )
            .expect("the neighboring selected center source is a valid rational quadratic");
            let neighbor_center = CurvePoint2::from(crate::tests::decided(
                neighbor_center_source
                    .point_at_algebraic_parameter(center_parameter, policy)
                    .expect("the neighboring center has an exact rational image"),
            ));
            let Classification::Decided(Some(neighbor_support)) =
                crate::bezier_offset::BezierAlgebraicCuspSemicircle2::from_retained_axis_aligned_center(
                    &neighbor_center,
                    (0, -1),
                    Real::one(),
                    false,
                    policy,
                )
                .expect("the neighboring selected center defines an exact semicircle")
            else {
                panic!("the neighboring selected semicircle must be decided");
            };
            let half = r!(1 / 2);
            let Classification::Decided(neighbor_fragment) =
                crate::BezierAlgebraicCuspSemicircleFragment2::try_new(
                    neighbor_support,
                    crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2::Exact(
                        Real::zero(),
                    ),
                    crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2::Exact(half),
                    false,
                    policy,
                )
                .expect("the neighboring selected quarter has a valid range")
            else {
                panic!("the neighboring selected quarter must be decided");
            };
            BezierSplitFragment2::AlgebraicCuspSemicircle(neighbor_fragment)
        }
        SelectedCircleFilletNeighbor2::AnalyticParallel(curved) => {
            let analytic = if curved {
                QuadraticBezier2::new(
                    join.clone(),
                    Point2::new(alpha.clone(), Real::zero()),
                    arc_end.clone(),
                )
                .parallel_left(Real::zero())
                .expect("the neighboring curved analytic parallel is valid")
            } else {
                let half = r!(1 / 2);
                QuadraticBezier2::new(join.clone(), join.lerp(&arc_end, half), arc_end.clone())
                    .parallel_left(Real::zero())
                    .expect("the neighboring exact-line parallel is valid")
            };
            let range = BezierParameterRange2::new_validated(
                BezierParameter2::Exact(Real::zero()),
                BezierParameter2::Exact(Real::one()),
            );
            let Classification::Decided(analytic) =
                crate::BezierParallelFragment2::try_new(analytic, range, policy)
                    .expect("the neighboring analytic range is valid")
            else {
                panic!("the neighboring analytic fragment must be decided");
            };
            BezierSplitFragment2::AnalyticParallel(analytic)
        }
        SelectedCircleFilletNeighbor2::DirectBezier => {
            let one_quarter = r!(1 / 4);
            BezierSplitFragment2::Materialized {
                start: BezierParameter2::Exact(Real::zero()),
                end: BezierParameter2::Exact(Real::one()),
                curve: BezierSubcurve2::Quadratic(QuadraticBezier2::new(
                    join.clone(),
                    join.lerp(&arc_end, one_quarter),
                    arc_end.clone(),
                )),
            }
        }
        SelectedCircleFilletNeighbor2::DirectLine => BezierSplitFragment2::Materialized {
            start: BezierParameter2::Exact(Real::zero()),
            end: BezierParameter2::Exact(Real::one()),
            curve: BezierSubcurve2::Quadratic(
                QuadraticBezier2::from_line_segment(
                    LineSeg2::try_new(join.clone(), arc_end.clone())
                        .expect("the neighboring exact line is nondegenerate"),
                )
                .unwrap(),
            ),
        },
    };
    let mut fragments = vec![
        BezierSplitFragment2::AlgebraicCuspSemicircle(
            crate::BezierAlgebraicCuspSemicircleFragment2::full(support, policy).unwrap(),
        ),
        neighbor,
        quadratic_fragment(arc_end, Point2::new(&alpha + r!(1 / 2), r!(1 / 2)), start),
    ];
    let interior_side = if reversed {
        fragments = fragments
            .iter()
            .rev()
            .map(|fragment| fragment.reversed().expect("the exact fixture reverses"))
            .collect();
        CurveBoundaryInteriorSide2::Left
    } else {
        CurveBoundaryInteriorSide2::Right
    };
    let boundary = CurveRegionBoundaryLoop2::new(fragments, policy)
        .expect("mixed selected-circle/rational-arc endpoints close exactly");
    CurveRegion2::try_new_with_loop_topology(
        vec![boundary],
        vec![CurveRegionLoopRole::Material],
        vec![FillRule::NonZero],
        vec![interior_side],
    )
    .expect("the mixed exact loop has authored topology")
}

/// Split the first forward semicircle of a clockwise, single-loop fixture
/// at an interior parameter. Keep the other pieces and optionally reverse
/// the complete loop, giving the corner solver a seam on one support.
fn split_selected_circle_region(
    policy: &CurveContext,
    region: &CurveRegion2,
    split: crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2,
    reversed: bool,
) -> CurveRegion2 {
    let source = region.boundary_loops()[0].fragments();
    let BezierSplitFragment2::AlgebraicCuspSemicircle(circle) = &source[0] else {
        panic!("the mixed fixture starts on its selected circle")
    };
    assert!(!circle.is_reversed());
    let fragment = |start, end| match crate::BezierAlgebraicCuspSemicircleFragment2::try_new(
        circle.semicircle().clone(),
        start,
        end,
        false,
        policy,
    )
    .expect("the authored selected-circle split is exact")
    {
        Classification::Decided(fragment) => {
            BezierSplitFragment2::AlgebraicCuspSemicircle(fragment)
        }
        Classification::Uncertain(reason) => {
            panic!("the authored selected-circle split must decide: {reason:?}")
        }
    };
    let mut fragments = vec![
        fragment(circle.start_parameter().clone(), split.clone()),
        fragment(split, circle.end_parameter().clone()),
    ];
    fragments.extend(source[1..].iter().cloned());
    let interior_side = if reversed {
        fragments = fragments
            .into_iter()
            .rev()
            .map(|fragment| {
                fragment
                    .reversed()
                    .expect("the split fixture reverses exactly")
            })
            .collect();
        CurveBoundaryInteriorSide2::Left
    } else {
        CurveBoundaryInteriorSide2::Right
    };
    let boundary = CurveRegionBoundaryLoop2::new(fragments, policy)
        .expect("the split selected-circle fixture closes exactly");
    CurveRegion2::try_new_with_loop_topology(
        vec![boundary],
        vec![CurveRegionLoopRole::Material],
        vec![FillRule::NonZero],
        vec![interior_side],
    )
    .expect("the split selected-circle fixture has authored topology")
}

/// Construct the requested neighbor in forward order before splitting
/// its incident semicircle. Apply reversal only after both trims exist.
fn split_selected_circle_neighbor_region(
    policy: &CurveContext,
    neighbor: SelectedCircleFilletNeighbor2,
    split: crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2,
    reversed: bool,
) -> CurveRegion2 {
    split_selected_circle_region(
        policy,
        &selected_circle_neighbor_region(policy, neighbor, false),
        split,
        reversed,
    )
}

/// Split the first selected arc inside the overlap with a second
/// cardinal frame. Map the tail through exact circle overlap and verify
/// the supports cannot use the shared-frame shortcut. Reverse only after
/// assembling the complete boundary.
fn independently_reframed_selected_circle_region(
    policy: &CurveContext,
    region: &CurveRegion2,
    split: crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2,
    reversed: bool,
) -> CurveRegion2 {
    let source = region.boundary_loops()[0].fragments();
    let BezierSplitFragment2::AlgebraicCuspSemicircle(circle) = &source[0] else {
        panic!("the reframed fixture starts on its selected circle")
    };
    let Classification::Decided(center) = circle
        .semicircle()
        .center_point_evidence(policy)
        .expect("the selected center remains exact")
    else {
        panic!("the selected center must remain representable")
    };
    let Classification::Decided(Some(reframed)) =
        crate::bezier_offset::BezierAlgebraicCuspSemicircle2::from_retained_axis_aligned_center(
            &center,
            (0, -1),
            circle.semicircle().radial_distance().clone(),
            circle.semicircle().is_clockwise(),
            policy,
        )
        .expect("the independent cardinal frame is exact")
    else {
        panic!("the independent selected-circle frame must be decided")
    };
    assert_eq!(
        circle
            .semicircle()
            .shared_frame_chart_relation(&reframed, policy),
        Classification::Decided(None),
        "the fixture must not use shared-frame run evidence"
    );
    let relation = policy
        .strict_predicate_pass(|| circle.semicircle().pair_intersections(&reframed, policy))
        .expect("the equal supporting circles compare exactly");
    let Classification::Decided(
        crate::bezier_offset::BezierAlgebraicCuspSemicirclePairIntersections2::Overlap(overlap),
    ) = relation
    else {
        panic!("the independently framed half circles must publish their exact overlap")
    };
    let mapped_split = overlap.map_parameter(&split, true);
    let mapped_end = overlap.map_parameter(circle.end_parameter(), true);
    let fragment =
        |support, start, end| match crate::BezierAlgebraicCuspSemicircleFragment2::try_new(
            support, start, end, false, policy,
        )
        .expect("the independently framed selected-circle range is exact")
        {
            Classification::Decided(fragment) => {
                BezierSplitFragment2::AlgebraicCuspSemicircle(fragment)
            }
            Classification::Uncertain(reason) => {
                panic!("the independently framed range must decide: {reason:?}")
            }
        };
    let mut fragments = vec![
        fragment(
            circle.semicircle().clone(),
            circle.start_parameter().clone(),
            split,
        ),
        fragment(reframed, mapped_split, mapped_end),
    ];
    fragments.extend(source[1..].iter().cloned());
    let interior_side = if reversed {
        fragments = fragments
            .into_iter()
            .rev()
            .map(|fragment| {
                fragment
                    .reversed()
                    .expect("the independently framed fixture reverses exactly")
            })
            .collect();
        CurveBoundaryInteriorSide2::Left
    } else {
        CurveBoundaryInteriorSide2::Right
    };
    let boundary = CurveRegionBoundaryLoop2::new(fragments, policy)
        .expect("the independently framed selected-circle fixture closes exactly");
    CurveRegion2::try_new_with_loop_topology(
        vec![boundary],
        vec![CurveRegionLoopRole::Material],
        vec![FillRule::NonZero],
        vec![interior_side],
    )
    .expect("the independently framed selected-circle fixture has authored topology")
}

/// Recover the unique radius-1/10 trim on the unsplit original chart.
/// This supplies the seam location for independent subdivision tests.
fn selected_circle_direct_line_fillet_cut(
    source: &CurveRegion2,
    policy: &CurveContext,
) -> crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2 {
    let BezierSplitFragment2::AlgebraicCuspSemicircle(source_circle) =
        &source.boundary_loops()[0].fragments()[0]
    else {
        panic!("the endpoint fixture starts on its selected circle")
    };
    let baseline = source
        .fillet_loop_vertex_with_policy(
            0,
            1,
            &crate::CurveFillet2::new(q(1, 10)),
            CurveCornerMode2::TrimOnly,
            policy,
        )
        .expect("the unsplit selected-circle/line fillet is exact");
    let baseline = {
        let solutions = baseline.value;
        let mut candidates = solutions.into_solutions();
        assert_eq!(candidates.len(), 1, "expected one isolated fillet");
        candidates.pop().unwrap()
    };
    let retained_source = baseline
        .boundary_loops()
        .iter()
        .flat_map(|boundary| boundary.fragments())
        .filter_map(|fragment| {
            let BezierSplitFragment2::AlgebraicCuspSemicircle(fragment) = fragment else {
                return None;
            };
            match source_circle
                .semicircle()
                .shared_frame_chart_relation(fragment.semicircle(), policy)
            {
                Classification::Decided(Some(false)) => Some(fragment),
                Classification::Decided(Some(true) | None) => None,
                Classification::Uncertain(reason) => {
                    panic!("the retained source circle relation must decide: {reason:?}")
                }
            }
        })
        .collect::<Vec<_>>();
    let [retained_source] = retained_source.as_slice() else {
        panic!("the baseline fillet must retain one exact source-circle range")
    };
    // Normalization may reverse traversal. The ascending source range
    // still owns the untouched start and the exact interior fillet cut.
    assert_eq!(
        retained_source
            .start_parameter()
            .cmp_by_refinement(source_circle.start_parameter(), policy)
            .unwrap(),
        Classification::Decided(std::cmp::Ordering::Equal),
    );
    assert_eq!(
        source_circle
            .contains_parameter(retained_source.end_parameter(), false, false, policy)
            .unwrap(),
        Classification::Decided(true),
    );
    retained_source.end_parameter().clone()
}

/// Close the supplied lower unit semicircle from (3/2, 0) to (−1/2, 0)
/// with two straight quadratics through (1/2, 1). The caller supplies a
/// support with those endpoints for the certified chain constructor.
fn selected_circle_direct_line_region_from_support(
    support: crate::bezier_offset::BezierAlgebraicCuspSemicircle2,
    policy: &CurveContext,
    reversed: bool,
) -> CurveRegion2 {
    let alpha = q(1, 2);
    let start = Point2::new(&alpha + Real::one(), Real::zero());
    let join = Point2::new(&alpha - Real::one(), Real::zero());
    let end = Point2::new(alpha.clone(), Real::one());
    let mut fragments = vec![
        BezierSplitFragment2::AlgebraicCuspSemicircle(
            crate::BezierAlgebraicCuspSemicircleFragment2::full(support, policy).unwrap(),
        ),
        quadratic_fragment(join.clone(), join.lerp(&end, q(1, 2)), end.clone()),
        quadratic_fragment(end, Point2::new(&alpha + q(1, 2), q(1, 2)), start),
    ];
    let interior_side = if reversed {
        fragments = fragments
            .iter()
            .rev()
            .map(|fragment| fragment.reversed().expect("the exact fixture reverses"))
            .collect();
        CurveBoundaryInteriorSide2::Left
    } else {
        CurveBoundaryInteriorSide2::Right
    };
    let boundary =
        CurveRegionBoundaryLoop2::try_new_from_certified_connected_chain(fragments, None, policy)
            .expect("the selected-frame circle/line fixture closes exactly");
    CurveRegion2::try_new_with_loop_topology(
        vec![boundary],
        vec![CurveRegionLoopRole::Material],
        vec![FillRule::NonZero],
        vec![interior_side],
    )
    .expect("the selected-frame circle/line fixture has authored topology")
}

/// Use the left normal of a downward chord ending at the selected
/// center (1/2, 0) as the initial radius of a clockwise unit semicircle.
fn selected_chord_normal_circle(
    policy: &CurveContext,
) -> crate::bezier_offset::BezierAlgebraicCuspSemicircle2 {
    let (_, center) = selected_circle_fixture_center(policy);
    let anchor_start = match crate::BezierAlgebraicChord2::translated_endpoint(
        &center,
        &Real::zero(),
        &Real::one(),
        policy,
    )
    .expect("the chord-normal anchor translation is exact")
    {
        Classification::Decided(point) => point,
        Classification::Uncertain(reason) => {
            panic!("the chord-normal anchor must remain exact: {reason:?}")
        }
    };
    let anchor = crate::BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
        anchor_start,
        center.clone(),
        crate::bezier_offset::BezierAlgebraicChordAxisDirection2::NegativeY,
        policy,
    )
    .unwrap();
    match crate::bezier_offset::BezierAlgebraicCuspSemicircle2::from_retained_center_and_chord_normal(
        center,
        anchor,
        Real::one(),
        true,
        policy,
    )
    .expect("the retained chord-normal circle is exact")
    {
        Classification::Decided(Some(circle)) => circle,
        result => panic!("the nonzero chord-normal circle must construct: {result:?}"),
    }
}

/// Intersect unit left parallels of two chords on y = −1 and x = 1.
/// Keep the origin as a chord-pair center and reuse the horizontal chord
/// for the initial normal of a clockwise unit semicircle.
fn correlated_chord_pair_normal_circle(
    policy: &CurveContext,
) -> crate::bezier_offset::BezierAlgebraicCuspSemicircle2 {
    let selected_point = |start: Point2, end: Point2, denominator| {
        let source = RationalBezier2::try_new(vec![start, end], vec![Real::one(), Real::one()])
            .expect("the selected chord endpoint source is finite");
        crate::tests::decided(
            crate::rational_bezier_general::exact_contact_point_evidence(
                &source,
                &positive_inverse_sqrt_parameter(denominator, policy),
                policy,
            )
            .expect("the selected chord endpoint has exact evidence"),
        )
    };
    let chord = |start, end| match crate::BezierAlgebraicChord2::try_new(start, end, policy)
        .expect("the retained center support is valid")
    {
        Classification::Decided(chord) => chord,
        Classification::Uncertain(reason) => {
            panic!("the retained center support must decide: {reason:?}")
        }
    };
    let horizontal = chord(
        selected_point(p(0, -1), p(-1, -1), 2),
        selected_point(p(0, -1), p(1, -1), 3),
    );
    let vertical = chord(
        selected_point(p(1, 0), p(1, -1), 5),
        selected_point(p(1, 0), p(1, 1), 7),
    );
    let first = horizontal
        .parallel_left_retained(Real::one(), policy)
        .expect("the horizontal center support offsets exactly");
    let second = vertical
        .parallel_left_retained(Real::one(), policy)
        .expect("the vertical center support offsets exactly");
    let center = match first
        .supporting_line_intersection(&second, policy)
        .expect("the retained center supports intersect exactly")
    {
        Classification::Decided(Some(
            center @ CurvePoint2(CurvePointData2::AlgebraicChordPair(_)),
        )) => center,
        result => panic!("the selected center must retain its chord pair: {result:?}"),
    };
    match crate::bezier_offset::BezierAlgebraicCuspSemicircle2::from_retained_center_and_chord_normal(
        center,
        horizontal,
        Real::one(),
        true,
        policy,
    )
    .expect("the chord-pair-normal circle is exact")
    {
        Classification::Decided(Some(circle)) => circle,
        result => panic!("the chord-pair-normal circle must construct: {result:?}"),
    }
}

/// Check both vertical diameter endpoints of the chord-pair circle before
/// joining it to a zero parallel and a quadratic return. Exercise collapse
/// with the same center evidence in either traversal.
fn correlated_chord_pair_collapse_region(policy: &CurveContext, reversed: bool) -> CurveRegion2 {
    let circle = correlated_chord_pair_normal_circle(policy);
    let start = p(0, 1);
    let join = p(0, -1);
    assert_eq!(
        circle
            .start_point_evidence(policy)
            .expect("the selected start point is exact")
            .map(|point| point.same_point(&start.clone().into(), policy)),
        Classification::Decided(Classification::Decided(true)),
    );
    assert_eq!(
        circle
            .end_point_evidence(policy)
            .expect("the selected end point is exact")
            .map(|point| point.same_point(&join.clone().into(), policy)),
        Classification::Decided(Classification::Decided(true)),
    );
    let line_end = p(-2, -1);
    let parallel = QuadraticBezier2::from_line_segment(
        LineSeg2::try_new(join.clone(), line_end.clone()).unwrap(),
    )
    .unwrap()
    .parallel_left(Real::zero())
    .expect("the incident analytic line is regular");
    let range = BezierParameterRange2::new_validated(
        BezierParameter2::Exact(Real::zero()),
        BezierParameter2::Exact(Real::one()),
    );
    let Classification::Decided(parallel) =
        crate::BezierParallelFragment2::try_new(parallel, range, policy)
            .expect("the incident analytic line range is valid")
    else {
        panic!("the incident analytic line must construct");
    };
    let mut fragments = vec![
        BezierSplitFragment2::AlgebraicCuspSemicircle(
            crate::BezierAlgebraicCuspSemicircleFragment2::full(circle, policy).unwrap(),
        ),
        BezierSplitFragment2::AnalyticParallel(parallel),
        quadratic_fragment(line_end, p(-2, 1), start),
    ];
    if reversed {
        fragments = fragments
            .into_iter()
            .rev()
            .map(|fragment| fragment.reversed().expect("the retained loop reverses"))
            .collect();
    }
    let boundary = CurveRegionBoundaryLoop2::new(fragments, policy)
        .expect("the chord-pair/parallel loop closes exactly");
    CurveRegion2::try_new_with_loop_topology(
        vec![boundary],
        vec![CurveRegionLoopRole::Material],
        vec![FillRule::NonZero],
        vec![if reversed {
            CurveBoundaryInteriorSide2::Left
        } else {
            CurveBoundaryInteriorSide2::Right
        }],
    )
    .expect("the chord-pair/parallel loop has authored topology")
}

/// Select t = 1/√2 on the zero parallel of (1/2, 1/2 − t²). Its downward
/// tangent supplies the normal for a unit semicircle centered at (1/2, 0).
fn selected_parallel_normal_circle(
    policy: &CurveContext,
) -> crate::bezier_offset::BezierAlgebraicCuspSemicircle2 {
    let half = q(1, 2);
    let center_support = QuadraticBezier2::new(
        Point2::new(half.clone(), half.clone()),
        Point2::new(half.clone(), half.clone()),
        Point2::new(half.clone(), -half),
    )
    .parallel_left(Real::zero())
    .expect("the selected vertical center support is regular");
    match crate::bezier_offset::BezierAlgebraicCuspSemicircle2::from_selected_parallel_normal(
        center_support,
        sqrt_half_algebraic_parameter(policy).into(),
        Real::one(),
        true,
        policy,
    )
    .expect("the retained parallel-normal circle is exact")
    {
        Classification::Decided(Some(circle)) => circle,
        result => panic!("the nonzero parallel-normal circle must construct: {result:?}"),
    }
}

/// Close the distant square `[4,6] × [4,6]` with four affine quadratics
/// for Boolean replay of edited regions near the origin.
fn selected_fillet_disjoint_square(policy: &CurveContext) -> CurveRegion2 {
    CurveRegion2::new(vec![
        CurveRegionBoundaryLoop2::new(
            vec![
                quadratic_fragment(p(4, 4), p(5, 4), p(6, 4)),
                quadratic_fragment(p(6, 4), p(6, 5), p(6, 6)),
                quadratic_fragment(p(6, 6), p(5, 6), p(4, 6)),
                quadratic_fragment(p(4, 6), p(4, 5), p(4, 4)),
            ],
            policy,
        )
        .expect("the disjoint exact loop closes"),
    ])
    .expect("one disjoint exact loop")
}

/// Find the first join between two retained semicircle fragments in the
/// first loop, including its seam. Panic if the fixture lost that pairing.
fn selected_circle_pair_corner(region: &CurveRegion2) -> usize {
    let fragments = region.boundary_loops()[0].fragments();
    (0..fragments.len())
        .find(|index| {
            matches!(
                (
                    &fragments[(index + fragments.len() - 1) % fragments.len()],
                    &fragments[*index],
                ),
                (
                    BezierSplitFragment2::AlgebraicCuspSemicircle(_),
                    BezierSplitFragment2::AlgebraicCuspSemicircle(_)
                )
            )
        })
        .expect("the fixture retains its selected-circle pair corner")
}

/// Find the first join of a selected circle and a materialized rational
/// span in either order. The fixture supplies circularity of the span.
/// Panic if no such join survives in the first loop.
fn selected_circle_rational_arc_corner(region: &CurveRegion2) -> usize {
    let fragments = region.boundary_loops()[0].fragments();
    (0..fragments.len())
        .find(|index| {
            let previous = &fragments[(index + fragments.len() - 1) % fragments.len()];
            let next = &fragments[*index];
            let is_rational_arc = |fragment: &BezierSplitFragment2| {
                matches!(
                    fragment,
                    BezierSplitFragment2::Materialized {
                        curve: BezierSubcurve2::RationalQuadratic(_) | BezierSubcurve2::Rational(_),
                        ..
                    }
                )
            };
            (matches!(previous, BezierSplitFragment2::AlgebraicCuspSemicircle(_))
                && is_rational_arc(next))
                || (is_rational_arc(previous)
                    && matches!(next, BezierSplitFragment2::AlgebraicCuspSemicircle(_)))
        })
        .expect("the fixture retains its mixed circular corner")
}

/// Join a radius-two selected semicircle to a unit circular conic and
/// close by a straight segment. A unit inward offset can collapse the
/// conic while leaving a nonzero incident support.
fn selected_circle_collapsed_arc_offset_region(
    policy: &CurveContext,
    reversed: bool,
) -> CurveRegion2 {
    let center_parameter = sqrt_half_algebraic_parameter(policy);
    let BezierParameter2::Algebraic(center_parameter) = &center_parameter else {
        unreachable!("the selected center parameter is algebraic")
    };
    let center_source =
        RationalBezier2::try_new(vec![p(0, 0), p(0, 0), p(1, 0)], vec![Real::one(); 3]).unwrap();
    let center = CurvePoint2::from(crate::tests::decided(
        center_source
            .point_at_algebraic_parameter(center_parameter, policy)
            .unwrap(),
    ));
    let Classification::Decided(Some(circle)) =
        crate::bezier_offset::BezierAlgebraicCuspSemicircle2::from_retained_axis_aligned_center(
            &center,
            (1, 0),
            Real::from(2_i8),
            true,
            policy,
        )
        .unwrap()
    else {
        panic!("the radius-two selected circle must construct");
    };
    let selected_start = Point2::new(q(5, 2), Real::zero());
    let join = Point2::new(q(-3, 2), Real::zero());
    let arc_end = Point2::new(q(-1, 2), Real::one());
    let half_sqrt_two = q(1, 2).sqrt().unwrap();
    let arc = RationalQuadraticBezier2::try_new(
        join.clone(),
        Point2::new(q(-3, 2), Real::one()),
        arc_end.clone(),
        Real::one(),
        half_sqrt_two,
        Real::one(),
    )
    .unwrap();
    assert!(matches!(
        crate::arc_bezier::rational_quadratic_circular_arc(&arc, policy),
        Ok(Classification::Decided(Some(_)))
    ));
    let mut fragments = vec![
        BezierSplitFragment2::AlgebraicCuspSemicircle(
            crate::BezierAlgebraicCuspSemicircleFragment2::full(circle, policy).unwrap(),
        ),
        BezierSplitFragment2::Materialized {
            start: BezierParameter2::Exact(Real::zero()),
            end: BezierParameter2::Exact(Real::one()),
            curve: BezierSubcurve2::RationalQuadratic(arc),
        },
        quadratic_fragment(
            arc_end.clone(),
            arc_end.lerp(&selected_start, q(1, 2)),
            selected_start,
        ),
    ];
    if reversed {
        fragments = fragments
            .into_iter()
            .rev()
            .map(|fragment| fragment.reversed().unwrap())
            .collect();
    }
    CurveRegion2::try_new_with_loop_topology(
        vec![CurveRegionBoundaryLoop2::new(fragments, policy).unwrap()],
        vec![CurveRegionLoopRole::Material],
        vec![FillRule::NonZero],
        vec![if reversed {
            CurveBoundaryInteriorSide2::Left
        } else {
            CurveBoundaryInteriorSide2::Right
        }],
    )
    .unwrap()
}

/// Compare the oriented loops and roles shared by the three nonempty
/// Boolean results. Only union and XOR add the distant material square.
/// The probes compare the edited input with its regularization locally.
fn assert_disjoint_square_replay(
    source: &CurveRegion2,
    result: &crate::CurveRegionBooleanResults2,
    policy: &CurveContext,
) {
    // Regularization may split an extended self-touching walk into
    // several loops. The distant square contributes one additional loop.
    assert_eq!(
        result.union().boundary_loops().len(),
        result.difference().boundary_loops().len() + 1
    );
    assert!(result.intersection().is_empty());
    let roles = |region: &CurveRegion2| {
        let outcome = region.loop_roles_with_policy(policy).unwrap();
        assert_eq!(outcome.certainty, CurveCertainty::Certified);
        let roles = crate::test_support::decided(outcome.value);
        assert_eq!(roles.len(), region.boundary_loops().len());
        roles
    };
    let difference = result.difference();
    let retained_roles = roles(difference);
    for combined in [result.union(), result.xor()] {
        let mut remaining: Vec<_> = combined
            .boundary_loops()
            .iter()
            .zip(roles(combined))
            .collect();
        for retained in difference
            .boundary_loops()
            .iter()
            .zip(retained_roles.iter().copied())
        {
            let index = remaining
                .iter()
                .position(|pair| *pair == retained)
                .expect("each oriented difference loop must survive with its role");
            remaining.swap_remove(index);
        }
        let [(square, CurveRegionLoopRole::Material)] = remaining.as_slice() else {
            panic!("only one extra material loop may remain");
        };
        // A regularized loop can start at any vertex. Require four exact
        // segments in cyclic order, accepting native lines or retained chords.
        let corners = [p(4, 4), p(6, 4), p(6, 6), p(4, 6)];
        let edges: Vec<_> = square
            .fragments()
            .iter()
            .map(|edge| {
                exact_rational_line_endpoints(edge).expect("the square keeps its straight edges")
            })
            .collect();
        assert_eq!(edges.len(), corners.len());
        assert!(
            (0..4).any(|start| edges.iter().enumerate().all(|(i, &edge)| {
                edge == (&corners[(start + i) % 4], &corners[(start + i + 1) % 4])
            }))
        );
    }
    for point in [p(0, 0), p(-1, 0), p(1, 0), p(0, 1), p(-10, -10)] {
        let expected = source
            .classify_point_with_policy(&point.clone().into(), policy)
            .unwrap();
        assert_eq!(expected.certainty, CurveCertainty::Certified);
        let Classification::Decided(expected) = expected.value else {
            panic!("the authored region must classify the independent replay probe");
        };
        for region in [result.union(), result.difference(), result.xor()] {
            let outcome = region
                .classify_point_with_policy(&point.clone().into(), policy)
                .unwrap();
            assert_eq!(outcome.certainty, CurveCertainty::Certified);
            assert_eq!(outcome.value, Classification::Decided(expected));
        }
    }
    for (region, expected) in [
        (result.union(), RegionPointLocation::Inside),
        (result.xor(), RegionPointLocation::Inside),
        (result.difference(), RegionPointLocation::Outside),
    ] {
        let center = region
            .classify_point_with_policy(&p(5, 5).into(), policy)
            .unwrap();
        assert_eq!(center.certainty, CurveCertainty::Certified);
        assert_eq!(center.value, Classification::Decided(expected));
    }
}

/// Regularize chamfered circle walks that touch themselves at a vertex. Require a split
/// into filled loops and compare point classifications before and after the split.
#[test]
fn regularization_orders_retained_circle_branches_at_shared_vertices() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = selected_circle_neighbor_region(
            &policy,
            SelectedCircleFilletNeighbor2::RationalArc(1),
            false,
        );
        let candidates = source
            .chamfer_loop_vertex_by_setbacks_with_policy(
                0,
                selected_circle_rational_arc_corner(&source),
                q(1, 10),
                q(1, 10),
                CurveCornerMode2::TrimOrExtend,
                &policy,
            )
            .unwrap();
        assert_eq!(candidates.certainty, CurveCertainty::Certified);
        let mut split_walks = 0;
        for_each_corner_region(corner_regions(&candidates.value), |authored| {
            let normalized = authored.regularized_region_with_policy(&policy).unwrap();
            assert_eq!(normalized.certainty, CurveCertainty::Certified);
            if normalized.value.boundary_loops().len() == 2 {
                split_walks += 1;
            }
            for point in [p(0, 0), p(-1, 0), p(1, 0), p(0, 1), p(-10, -10)] {
                let expected = authored
                    .classify_point_with_policy(&point.clone().into(), &policy)
                    .unwrap()
                    .value;
                assert!(matches!(expected, Classification::Decided(_)));
                let actual = normalized
                    .value
                    .classify_point_with_policy(&point.clone().into(), &policy)
                    .unwrap();
                assert_eq!(actual.certainty, CurveCertainty::Certified);
                assert_eq!(actual.value, expected);
            }
        });
        assert!(
            split_walks > 0,
            "a self-touching authored walk separates into filled loops"
        );
    }
}

/// Rescale the rational arc’s homogeneous coordinates with either sign. Each traversal
/// yields one fillet with two circular fragments and supports a disjoint Boolean replay.
#[test]
fn selected_circle_and_retained_rational_arc_fillet_exactly() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for homogeneous_scale in [-2_i8, -1_i8, 1_i8, 2_i8] {
            for reversed in [false, true] {
                let region = selected_circle_neighbor_region(
                    &policy,
                    SelectedCircleFilletNeighbor2::RationalArc(homogeneous_scale),
                    reversed,
                );
                let corner = selected_circle_rational_arc_corner(&region);
                let result = region
                    .fillet_loop_vertex_with_policy(
                        0,
                        corner,
                        &crate::CurveFillet2::new(r!(1 / 10)),
                        CurveCornerMode2::TrimOnly,
                        &policy,
                    )
                    .unwrap_or_else(|error| {
                        panic!(
                            "the mixed circular corner must fillet exactly: policy={policy:?}, scale={homogeneous_scale}, reversed={reversed}, error={error:?}"
                        )
                    });
                assert_eq!(result.certainty, CurveCertainty::Certified);
                let filleted = {
                    let solutions = result.value;
                    let mut candidates = solutions.into_solutions();
                    assert_eq!(candidates.len(), 1, "expected one isolated fillet");
                    candidates.pop().unwrap()
                };
                assert_eq!(
                    filleted.boundary_loops()[0]
                        .fragments()
                        .iter()
                        .filter(|fragment| matches!(
                            fragment,
                            BezierSplitFragment2::AlgebraicCuspSemicircle(_)
                        ))
                        .count(),
                    2,
                );
                assert_eq!(
                    filleted
                        .classify_point_with_policy(&p(0, 0).into(), &policy)
                        .expect("the retained fillet remains classifiable")
                        .into_value(),
                    Classification::Decided(RegionPointLocation::Inside),
                );
                let disjoint = selected_fillet_disjoint_square(&policy);
                let replay = filleted
                    .boolean_regions_with_policy(&disjoint, &policy)
                    .expect("the mixed retained fillet re-enters the Boolean kernel");
                assert_eq!(replay.certainty, CurveCertainty::Certified);
                assert_eq!(replay.value.union().boundary_loops().len(), 2);
                assert!(replay.value.intersection().is_empty());
            }
        }
    }
}

/// Fillet a selected circle against a major rational arc in either orientation. Degree
/// elevation must leave solutions available in both corner modes.
#[test]
fn selected_circle_and_major_retained_rational_arc_fillet_exactly() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for elevated in [false, true] {
            for reversed in [false, true] {
                let neighbor = if elevated {
                    SelectedCircleFilletNeighbor2::ElevatedMajorRationalArc(1)
                } else {
                    SelectedCircleFilletNeighbor2::MajorRationalArc(1)
                };
                let region = selected_circle_neighbor_region(&policy, neighbor, reversed);
                let corner = selected_circle_rational_arc_corner(&region);
                for mode in [CurveCornerMode2::TrimOnly, CurveCornerMode2::TrimOrExtend] {
                    let result = region
                        .fillet_loop_vertex_with_policy(0, corner, &crate::CurveFillet2::new(q(1, 10)), mode, &policy)
                        .unwrap_or_else(|error| {
                            panic!(
                                "the selected-circle/major-conic fillet must complete: policy={policy:?}, elevated={elevated}, reversed={reversed}, mode={mode:?}, error={error:?}"
                            )
                        });
                    assert_eq!(result.certainty, CurveCertainty::Certified);
                    assert!(!result.value.solutions().is_empty());
                }
            }
        }
    }
}

/// Extend the setback onto major and minor circular supports. Check the
/// exterior contact through scale, elevation and reversal and replay the
/// forward unit-scale candidates against a disjoint square.
#[test]
fn selected_circle_and_retained_rational_arc_chamfer_extend_exactly() {
    let rational_extension = Point2::new(
        q(-1, 2) - (Real::from(399_i16).sqrt().unwrap() / Real::from(200_i16)).unwrap(),
        q(1, 200),
    );
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for homogeneous_scale in [1_i8, 2_i8] {
            for major in [false, true] {
                for elevated in [false, true] {
                    for reversed in [false, true] {
                        let neighbor = match (major, elevated) {
                            (false, false) => {
                                SelectedCircleFilletNeighbor2::RationalArc(homogeneous_scale)
                            }
                            (false, true) => SelectedCircleFilletNeighbor2::ElevatedRationalArc(
                                homogeneous_scale,
                            ),
                            (true, false) => {
                                SelectedCircleFilletNeighbor2::MajorRationalArc(homogeneous_scale)
                            }
                            (true, true) => {
                                SelectedCircleFilletNeighbor2::ElevatedMajorRationalArc(
                                    homogeneous_scale,
                                )
                            }
                        };
                        let region = selected_circle_neighbor_region(&policy, neighbor, reversed);
                        if major && homogeneous_scale == 1 && !reversed {
                            let authored_replay = region
                                .boolean_regions_with_policy(
                                    &selected_fillet_disjoint_square(&policy),
                                    &policy,
                                )
                                .unwrap_or_else(|error| {
                                    panic!(
                                        "the authored major circular region must enter the Boolean kernel: policy={policy:?}, elevated={elevated}, error={error:?}"
                                    )
                                });
                            assert_eq!(authored_replay.certainty, CurveCertainty::Certified);
                            assert_eq!(authored_replay.value.union().boundary_loops().len(), 2);
                            assert!(authored_replay.value.intersection().is_empty());
                        }
                        let corner = selected_circle_rational_arc_corner(&region);
                        let trim = region
                            .chamfer_loop_vertex_by_setbacks_with_policy(
                                0,
                                corner,
                                q(1, 10),
                                q(1, 10),
                                CurveCornerMode2::TrimOnly,
                                &policy,
                            )
                            .unwrap_or_else(|error| {
                                panic!(
                                    "the mixed circular corner has a finite chamfer: policy={policy:?}, scale={homogeneous_scale}, major={major}, elevated={elevated}, reversed={reversed}, error={error:?}"
                                )
                            });
                        let extended = region
                        .chamfer_loop_vertex_by_setbacks_with_policy(
                            0,
                            corner,
                            q(1, 10),
                            q(1, 10),
                            CurveCornerMode2::TrimOrExtend,
                            &policy,
                        )
                        .unwrap_or_else(|error| {
                            panic!(
                                "the mixed circular chamfer must extend exactly: policy={policy:?}, scale={homogeneous_scale}, major={major}, elevated={elevated}, reversed={reversed}, error={error:?}"
                            )
                        });
                        assert_eq!(extended.certainty, CurveCertainty::Certified);
                        assert!(
                            extended.value.candidate_count() > trim.value.candidate_count(),
                            "both full circular supports must contribute exterior chamfer cuts"
                        );
                        let mut retained_rational_extension = false;
                        let mut candidate_index = 0;
                        for_each_corner_region(corner_regions(&extended.value), |chamfered| {
                            if !major {
                                assert_eq!(
                                    chamfered
                                        .classify_point_with_policy(&p(0, 0).into(), &policy)
                                        .expect("the extended mixed chamfer remains classifiable",)
                                        .into_value(),
                                    Classification::Decided(RegionPointLocation::Inside),
                                    "policy={policy:?}, scale={homogeneous_scale}, major={major}, elevated={elevated}, reversed={reversed}, candidate={candidate_index}",
                                );
                            }
                            assert!(
                                chamfered.boundary_loops()[0]
                                    .fragments()
                                    .iter()
                                    .any(|fragment| match fragment {
                                        BezierSplitFragment2::Materialized {
                                            curve: BezierSubcurve2::RationalQuadratic(curve),
                                            ..
                                        } => curve.retained_circular_conic().is_some(),
                                        BezierSplitFragment2::SelectedFiber(fragment) => {
                                            fragment.rational_curve().is_some_and(|curve| {
                                                curve.retained_circular_conic().is_some()
                                            })
                                        }
                                        _ => false,
                                    }),
                                "the canonical chamfer must retain exact circle provenance: policy={policy:?}, scale={homogeneous_scale}, major={major}, elevated={elevated}, reversed={reversed}, candidate={candidate_index}",
                            );
                            retained_rational_extension |= chamfered.boundary_loops()[0]
                                .fragments()
                                .iter()
                                .any(|fragment| {
                                    let endpoints = match fragment {
                                        BezierSplitFragment2::Materialized { curve, .. } => {
                                            [Some(curve.start()), Some(curve.end())]
                                        }
                                        BezierSplitFragment2::SelectedFiber(fragment) => [
                                            fragment.start_point().coordinates(),
                                            fragment.end_point().coordinates(),
                                        ],
                                        _ => return false,
                                    };
                                    endpoints.into_iter().flatten().any(|point| {
                                        point
                                            .distance_squared(&rational_extension)
                                            .certified_eq_until(&Real::zero(), -4096)
                                            .as_bool()
                                            == Some(true)
                                    })
                                });
                            if homogeneous_scale == 1 && !reversed {
                                if major {
                                    for probe in [p(5, 4), p(6, 5), p(5, 6), p(4, 5)] {
                                        assert_eq!(
                                            chamfered
                                                .classify_point_with_policy(
                                                    &probe.clone().into(),
                                                    &policy
                                                )
                                                .expect("the distant Boolean probe is finite")
                                                .into_value(),
                                            Classification::Decided(RegionPointLocation::Outside,),
                                            "policy={policy:?}, elevated={elevated}, candidate={candidate_index}, probe={probe:?}",
                                        );
                                    }
                                }
                                let replay = chamfered
                                    .boolean_regions_with_policy(
                                        &selected_fillet_disjoint_square(&policy),
                                    &policy,
                                )
                                .unwrap_or_else(|error| {
                                    panic!(
                                        "the retained circular chamfer must re-enter the Boolean kernel: policy={policy:?}, major={major}, elevated={elevated}, candidate={candidate_index}, error={error:?}"
                                    )
                                });
                                assert_eq!(
                                    replay.certainty,
                                    CurveCertainty::Certified,
                                    "policy={policy:?}, scale={homogeneous_scale}, major={major}, elevated={elevated}, reversed={reversed}, candidate={candidate_index}",
                                );
                                assert_disjoint_square_replay(chamfered, &replay.value, &policy);
                                assert!(replay.value.intersection().is_empty());
                            }
                            candidate_index += 1;
                        });
                        assert!(
                            retained_rational_extension,
                            "an exact candidate must retain the rational-circle extension"
                        );
                    }
                }
            }
        }
    }
}

/// The quartic quarter circle reaches (3/5, 4/5) at the positive root of s² + s − 1.
/// Retain the algebraic source cut and check both chamfer and fillet contacts after
/// reconstruction.
#[test]
fn nonlinear_retained_rational_circle_corner_edits_keep_algebraic_source_cuts() {
    // Compose the unit quarter circle's tan-half-angle parameter with the
    // regular nonlinear bijection t=(s+s^2)/2.  Its homogeneous power
    // basis is (1-t^2, 2t, 1+t^2), so this degree-four carrier is neither
    // an affine/Mobius reparameterization nor a homogeneous degree
    // elevation of the canonical conic.  The point (3/5, 4/5) has t=1/2
    // and native parameter s^2+s-1=0, which must remain an isolated exact
    // parameter until the retained circle sweep is rebuilt.
    let support = CircularArc2::try_from_center(p(1, 0), p(0, 1), p(0, 0), false)
        .expect("the unit quarter circle is valid");
    let (implicit, circular) = crate::arc_bezier::circular_conic_provenance(&support).unwrap();
    let nonlinear = RationalBezier2::try_new(
        vec![
            p(1, 0),
            Point2::new(Real::one(), q(1, 4)),
            Point2::new(q(23, 25), q(16, 25)),
            Point2::new(q(3, 5), Real::one()),
            p(0, 1),
        ],
        vec![
            Real::one(),
            Real::one(),
            q(25, 24),
            q(5, 4),
            Real::from(2_i8),
        ],
    )
    .map(|curve| curve.with_implicit_quadratic_conic(implicit, Some(circular)))
    .expect("the nonlinear quarter-circle chart is finite");
    let nonlinear = Curve2::try_from(nonlinear).unwrap();
    let next_line = Curve2::try_from(LineSeg2::try_new(p(0, 1), p(0, 0)).unwrap()).unwrap();
    let path = CurvePath2::try_new(vec![
        nonlinear.clone(),
        next_line.clone(),
        Curve2::try_from(LineSeg2::try_new(p(0, 0), p(1, 0)).unwrap()).unwrap(),
    ])
    .expect("the nonlinear quarter-disk boundary closes");
    let arc_setback = (Real::from(10_i8).sqrt().unwrap() / Real::from(5_i8)).unwrap();
    let line_setback = q(1, 5);
    let fillet_radius = q(3, 8);
    let arc_cut = Point2::new(q(3, 5), q(4, 5));
    let line_cut = Point2::new(Real::zero(), q(4, 5));
    let line_fillet_cut = Point2::new(Real::zero(), q(1, 2));

    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let previous_carrier =
            crate::curve::exact_corner_carrier(&nonlinear, true, CurveOperation2::Chamfer, &policy)
                .unwrap()
                .unwrap();
        assert!(matches!(
            &previous_carrier,
            crate::curve::ExactCornerCarrier2::RetainedRationalArc(_)
        ));
        let direct = crate::curve::solve_exact_chamfer_corner(
            previous_carrier,
            crate::curve::exact_corner_carrier(
                &next_line,
                false,
                CurveOperation2::Chamfer,
                &policy,
            )
            .unwrap()
            .unwrap(),
            &arc_setback,
            &line_setback,
            RealSign::Positive,
            RealSign::Positive,
            CurveCornerMode2::TrimOnly,
            false,
            false,
            CurveFamily2::RationalBezier,
            CurveFamily2::Line,
            &policy,
        )
        .unwrap_or_else(|error| panic!("the shared carrier solve failed: {error:?}"));
        let CurveCornerSolutions2::Unique(direct) = direct else {
            panic!("the direct retained-circle chamfer solve must be unique");
        };
        let (direct_arc_cut, direct_line_cut) = direct
            .into_retained_cut_evidence()
            .expect("both direct chamfer cuts retain their parameters");
        assert!(matches!(
            direct_arc_cut.parameter.as_bezier_parameter(),
            Some(BezierParameter2::Algebraic(_))
        ));
        assert!(matches!(
            direct_line_cut.parameter.as_bezier_parameter(),
            Some(BezierParameter2::Exact(_))
        ));
        for reversed in [false, true] {
            let source_path = if reversed {
                path.reversed_with_policy(&policy)
                    .expect("the nonlinear circle boundary reverses")
                    .into_value()
            } else {
                path.clone()
            };
            let region = CurveRegion2::try_from_boundary_paths_with_loop_semantics_with_policy(
                std::slice::from_ref(&source_path),
                &[CurveRegionLoopRole::Material],
                &[FillRule::NonZero],
                &policy,
            )
            .expect("the nonlinear retained circle enters CurveRegion2")
            .into_value();
            assert!(
                region.boundary_loops()[0]
                    .fragments()
                    .iter()
                    .any(|fragment| matches!(
                        fragment,
                        BezierSplitFragment2::Materialized {
                            curve: BezierSubcurve2::Rational(curve),
                            ..
                        } if curve.degree() == 4 && curve.retained_circular_conic().is_some()
                    ))
            );

            let corner = region.boundary_loops()[0]
                .fragments()
                .iter()
                .position(|fragment| {
                    Curve2::from_retained_fragment(fragment.clone())
                        .unwrap()
                        .start()
                        .same_point(&CurvePoint2::from(p(0, 1)), &policy)
                        == Classification::Decided(true)
                })
                .expect("the normalized quarter disk retains its arc-line corner");
            let (previous_setback, next_setback) = (arc_setback.clone(), line_setback.clone());
            let edited = region
                .chamfer_loop_vertex_by_setbacks_with_policy(
                    0,
                    corner,
                    previous_setback,
                    next_setback,
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
                .unwrap_or_else(|error| {
                    panic!(
                        "the nonlinear retained-circle chamfer must retain its algebraic source cut: policy={policy:?}, reversed={reversed}, error={error:?}"
                    )
                });
            assert_eq!(edited.certainty, CurveCertainty::Certified);
            let CurveCornerSolutions2::Unique(edited) = edited.value else {
                panic!(
                    "the nonlinear retained-circle corner must have one chamfer: policy={policy:?}, reversed={reversed}"
                );
            };
            let has_endpoint = |edited: &CurveRegion2, expected: &Point2| {
                let expected = CurvePoint2::from(expected.clone());
                edited.boundary_loops()[0]
                    .fragments()
                    .iter()
                    .any(|fragment| {
                        [true, false].into_iter().any(|start_endpoint| {
                            matches!(
                                curve_fragment_endpoint_point(fragment, start_endpoint, &policy),
                                Ok(Classification::Decided(Some(point)))
                                    if point.same_point(&expected, &policy)
                                        == Classification::Decided(true)
                            )
                        })
                    })
            };
            assert!(
                has_endpoint(&edited, &arc_cut),
                "the rebuilt circular sweep must end at the algebraic source cut"
            );
            assert!(
                has_endpoint(&edited, &line_cut),
                "the chamfer must meet the exact line setback"
            );
            assert_eq!(
                edited
                    .classify_point_with_policy(&Point2::new(q(1, 10), q(1, 10)).into(), &policy)
                    .expect("the rebuilt nonlinear-circle chamfer remains classifiable")
                    .into_value(),
                Classification::Decided(RegionPointLocation::Inside),
            );

            let filleted = region
                .fillet_loop_vertex_with_policy(
                    0,
                    corner,
                    &crate::CurveFillet2::new(fillet_radius.clone()),
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
                .unwrap_or_else(|error| {
                    panic!(
                        "the nonlinear retained-circle fillet must retain its algebraic source cut: policy={policy:?}, reversed={reversed}, error={error:?}"
                    )
                });
            assert_eq!(filleted.certainty, CurveCertainty::Certified);
            let mut found_expected_fillet = false;
            for_each_corner_region(fillet_regions(&filleted.value), |candidate| {
                found_expected_fillet |=
                    has_endpoint(candidate, &arc_cut) && has_endpoint(candidate, &line_fillet_cut);
                assert_eq!(
                    candidate
                        .classify_point_with_policy(
                            &Point2::new(q(1, 10), q(1, 10)).into(),
                            &policy
                        )
                        .expect("the rebuilt nonlinear-circle fillet remains classifiable")
                        .into_value(),
                    Classification::Decided(RegionPointLocation::Inside),
                );
            });
            assert!(
                found_expected_fillet,
                "one retained fillet must meet both exact algebraic-source contacts"
            );
        }
    }
}

/// When the rational offset collapses, the selected circle only meets its center at the
/// excluded corner. Report a solution outside the trim domain.
#[test]
fn collapsed_rational_arc_offset_tests_selected_circle_incidence_exactly() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let region = selected_circle_collapsed_arc_offset_region(&policy, reversed);
            let corner = selected_circle_rational_arc_corner(&region);
            let result = region
                .fillet_loop_vertex_with_policy(
                    0,
                    corner,
                    &crate::CurveFillet2::new(Real::one()),
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
                .unwrap_or_else(|error| {
                    panic!(
                        "the collapsed arc offset must classify against the selected circle: policy={policy:?}, reversed={reversed}, error={error:?}"
                    )
            });
            assert_eq!(result.certainty, CurveCertainty::Certified);
            // The collapsed circle leaves its contact free; the other
            // contact meets the known center only at the excluded corner
            // endpoint, which does not prove that the inserted arc collapses.
            assert_eq!(
                (result.value).no_solution_reason(),
                Some(crate::CurveCornerNoSolution2::OutsideTrimDomain)
            );
        }
    }
}

/// A collapsed selected circle fixes the center exactly. The neighboring carrier cannot
/// supply a tangent circle in either traversal.
#[test]
fn collapsed_selected_circle_offset_retains_its_exact_center() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let region = selected_circle_neighbor_region(
                &policy,
                SelectedCircleFilletNeighbor2::RationalArc(1),
                reversed,
            );
            let corner = selected_circle_rational_arc_corner(&region);
            let result = region
                .fillet_loop_vertex_with_policy(
                    0,
                    corner,
                    &crate::CurveFillet2::new(Real::one()),
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
                .unwrap_or_else(|error| {
                    panic!(
                        "the collapsed selected circle must retain its center: policy={policy:?}, reversed={reversed}, error={error:?}"
                    )
                });
            assert_eq!(result.certainty, CurveCertainty::Certified);
            assert_eq!(
                (result.value).no_solution_reason(),
                Some(crate::CurveCornerNoSolution2::NoTangentCircle,)
            );
        }
    }
}

/// Coincident collapsed centers leave a family of possible contacts. Require an explicit
/// fillet constraint for both orientations.
#[test]
fn collapsed_concentric_offsets_compare_retained_and_represented_centers() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let region = selected_circle_neighbor_region(
                &policy,
                SelectedCircleFilletNeighbor2::ConcentricRationalArc,
                reversed,
            );
            let corner = selected_circle_rational_arc_corner(&region);
            // Both offsets collapse to the common center, so every contact
            // on the shared circle is admissible: the family needs an
            // exact contact constraint rather than an arbitrary choice.
            let result = region.fillet_loop_vertex_with_policy(
                0,
                corner,
                &crate::CurveFillet2::new(Real::one()),
                CurveCornerMode2::TrimOnly,
                &policy,
            );
            assert!(
                matches!(
                    result,
                    Err(crate::ExactCurveError::Invalid {
                        cause: CurveError::FilletConstraintRequired,
                        ..
                    })
                ),
                "policy={policy:?}, reversed={reversed}, result={result:?}"
            );
        }
    }
}

/// Test the fixed center after collapse against a selected circle, parallel, line and
/// Bézier neighbor. Each trim must certify the absence of a tangent circle.
#[test]
fn collapsed_selected_circle_center_classifies_every_neighbor_carrier() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (name, neighbor) in [
            (
                "selected-circle",
                SelectedCircleFilletNeighbor2::SelectedCircle,
            ),
            (
                "retained-parallel",
                SelectedCircleFilletNeighbor2::AnalyticParallel(true),
            ),
            ("line", SelectedCircleFilletNeighbor2::DirectLine),
            ("direct-bezier", SelectedCircleFilletNeighbor2::DirectBezier),
        ] {
            for reversed in [false, true] {
                let region = selected_circle_neighbor_region(&policy, neighbor, reversed);
                let corner = if reversed { 2 } else { 1 };
                let result = region
                    .fillet_loop_vertex_with_policy(
                        0,
                        corner,
                        &crate::CurveFillet2::new(Real::one()),
                        CurveCornerMode2::TrimOnly,
                        &policy,
                    )
                    .unwrap_or_else(|error| {
                        panic!(
                            "the collapsed selected-circle center must classify against {name}: policy={policy:?}, reversed={reversed}, error={error:?}"
                        )
                    });
                assert_eq!(
                    result.certainty,
                    CurveCertainty::Certified,
                    "policy={policy:?}, reversed={reversed}, neighbor={name}"
                );
                assert_eq!(
                    (result.value).no_solution_reason(),
                    Some(crate::CurveCornerNoSolution2::NoTangentCircle,),
                    "policy={policy:?}, reversed={reversed}, neighbor={name}"
                );
            }
        }
    }
}

/// Recover the collapsed center in chord-normal, parallel-normal and transformed frames.
/// Check each center representation before ruling out a tangent circle.
#[test]
fn collapsed_general_selected_frames_retain_exact_centers() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let chord_region = selected_circle_direct_line_region_from_support(
                selected_chord_normal_circle(&policy),
                &policy,
                reversed,
            );
            let parallel_region = selected_circle_direct_line_region_from_support(
                selected_parallel_normal_circle(&policy),
                &policy,
                reversed,
            );
            let transform = crate::Similarity2::try_from_real_affine(
                Real::zero(),
                Real::from(-2_i8),
                Real::from(2_i8),
                Real::zero(),
                Real::from(5_i8),
                Real::from(-7_i8),
            )
            .expect("the scaled quarter turn is a similarity");
            let transformed = chord_region
                .transform_similarity_with_policy(&transform, &policy)
                .expect("the chord-normal fixture transforms exactly");
            assert_eq!(transformed.certainty, CurveCertainty::Certified);

            for (name, region) in [
                ("chord-normal", chord_region),
                ("parallel-normal", parallel_region),
                ("similarity", transformed.value),
            ] {
                let circle = region.boundary_loops()[0]
                    .fragments()
                    .iter()
                    .find_map(|fragment| match fragment {
                        BezierSplitFragment2::AlgebraicCuspSemicircle(fragment) => {
                            Some(fragment.semicircle())
                        }
                        _ => None,
                    })
                    .expect("the selected-frame fixture retains its circle");
                match name {
                    "chord-normal" => {
                        assert!(circle.uses_selected_chord_normal_frame());
                        assert!(matches!(
                            circle.center_point_evidence(&policy).unwrap(),
                            Classification::Decided(CurvePoint2(CurvePointData2::Algebraic(_)))
                        ));
                    }
                    "parallel-normal" => {
                        assert!(circle.uses_selected_parallel_normal_frame());
                        assert!(matches!(
                            circle.center_point_evidence(&policy).unwrap(),
                            Classification::Decided(CurvePoint2(
                                CurvePointData2::AnalyticParallel(_)
                            ))
                        ));
                    }
                    "similarity" => {
                        assert!(circle.uses_selected_chord_normal_frame());
                        assert!(matches!(
                            circle.center_point_evidence(&policy).unwrap(),
                            Classification::Decided(CurvePoint2(CurvePointData2::Similarity(_)))
                        ));
                    }
                    _ => unreachable!(),
                }
                let result = region
                    .fillet_loop_vertex_with_policy(
                        0,
                        if reversed { 2 } else { 1 },
                        &crate::CurveFillet2::new(circle.radial_distance().abs()),
                        CurveCornerMode2::TrimOnly,
                        &policy,
                    )
                    .unwrap_or_else(|error| {
                        panic!(
                            "the collapsed {name} center must remain exact: policy={policy:?}, reversed={reversed}, error={error:?}"
                        )
                    });
                assert_eq!(result.certainty, CurveCertainty::Certified);
                assert_eq!(
                    (result.value).no_solution_reason(),
                    Some(crate::CurveCornerNoSolution2::NoTangentCircle)
                );
            }
        }
    }
}

/// The analytic parallel meets the collapsed chord-pair center only at the excluded
/// corner. Require the trim-domain diagnostic in both orientations.
#[test]
fn collapsed_chord_pair_center_classifies_an_analytic_parallel() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let region = correlated_chord_pair_collapse_region(&policy, reversed);
            let fragments = region.boundary_loops()[0].fragments();
            let corner = (0..fragments.len())
                .find(|index| {
                    matches!(
                        (
                            &fragments[(index + fragments.len() - 1) % fragments.len()],
                            &fragments[*index],
                        ),
                        (
                            BezierSplitFragment2::AlgebraicCuspSemicircle(_),
                            BezierSplitFragment2::AnalyticParallel(_),
                        ) | (
                            BezierSplitFragment2::AnalyticParallel(_),
                            BezierSplitFragment2::AlgebraicCuspSemicircle(_),
                        )
                    )
                })
                .expect("the retained circle/parallel corner is present");
            let result = region
                .fillet_loop_vertex_with_policy(
                    0,
                    corner,
                    &crate::CurveFillet2::new(Real::one()),
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
                .unwrap_or_else(|error| {
                    panic!(
                        "the collapsed chord-pair center must classify against its analytic parallel: policy={policy:?}, reversed={reversed}, error={error:?}"
                    )
                });
            assert_eq!(result.certainty, CurveCertainty::Certified);
            // The collapsed circle leaves its contact free; the other
            // contact meets the known center only at the excluded corner
            // endpoint, which does not prove that the inserted arc collapses.
            assert_eq!(
                (result.value).no_solution_reason(),
                Some(crate::CurveCornerNoSolution2::OutsideTrimDomain)
            );
        }
    }
}

/// Keep the recursive contact between a selected parallel-normal circle and a line. When
/// tracing, require the direct quadratic solve and zero calls to the general projective
/// path.
#[test]
fn selected_parallel_normal_circle_and_line_fillet_retains_recursive_contact() {
    let half = r!(1 / 2);
    let three_halves = r!(3 / 2);
    let upper = Point2::new(Real::zero(), half.clone());
    let lower = Point2::new(Real::zero(), -half.clone());

    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let center_support = QuadraticBezier2::from_line_segment(
            crate::LineSeg2::try_new(p(0, 0), p(2, 0)).unwrap(),
        )
        .unwrap()
        .parallel_left(Real::zero())
        .unwrap();
        let Classification::Decided(Some(circle)) =
            crate::bezier_offset::BezierAlgebraicCuspSemicircle2::from_selected_parallel_normal(
                center_support,
                sqrt_half_algebraic_parameter(&policy).into(),
                three_halves.clone(),
                false,
                &policy,
            )
            .unwrap()
        else {
            panic!("the selected source circle must construct");
        };
        let vertical =
            RationalBezier2::try_new(vec![p(0, -1), p(0, 1)], vec![Real::one(), Real::one()])
                .unwrap();
        let Classification::Decided((intersections, parameter_map)) = circle
            .rational_intersections_with_parameter_map(
                &vertical,
                &crate::CurveParameterRange2::unit(),
                &policy,
            )
            .unwrap()
        else {
            panic!("the source-circle endpoint cuts must be exact");
        };
        let contacts = match intersections {
            crate::bezier_offset::BezierAlgebraicCuspSemicircleRationalIntersections2::Mapped { contacts, overlaps: unexpected_overlaps } if unexpected_overlaps.is_empty() => {
                let parameter_map = parameter_map
                    .as_ref()
                    .expect("ordinary interior contacts retain their circle map");
                contacts
                    .iter()
                    .map(|contact| {
                        (
                            parameter_map.contact_parameter(contact),
                            contact.point.clone(),
                        )
                    })
                    .collect::<Vec<_>>()
            }
            crate::bezier_offset::BezierAlgebraicCuspSemicircleRationalIntersections2::SelectedFiber { contacts, overlaps: unexpected_overlaps } if unexpected_overlaps.is_empty() => contacts
                .iter()
                .map(|contact| (contact.cusp_parameter(), contact.point_evidence().unwrap()))
                .collect::<Vec<_>>(),
            other => panic!("the transverse source line must have isolated contacts: {other:?}"),
        };
        let parameter_at = |point: &Point2| {
            contacts
                .iter()
                .find(|(_, evidence)| {
                    evidence.same_point(&CurvePoint2::from(point.clone()), &policy)
                        == Classification::Decided(true)
                })
                .map(|(parameter, _)| parameter.clone())
                .expect("the represented source-circle endpoint must be retained")
        };
        let upper_parameter = parameter_at(&upper);
        let lower_parameter = parameter_at(&lower);
        let order = match upper_parameter
            .cmp_by_refinement(&lower_parameter, &policy)
            .unwrap()
        {
            Classification::Decided(order) => order,
            Classification::Uncertain(reason) => {
                panic!("the source-circle endpoint order must decide: {reason:?}")
            }
        };
        let (start, end, reversed) = if order.is_lt() {
            (upper_parameter, lower_parameter, false)
        } else {
            (lower_parameter, upper_parameter, true)
        };
        let Classification::Decided(circle_fragment) =
            crate::BezierAlgebraicCuspSemicircleFragment2::try_new(
                circle, start, end, reversed, &policy,
            )
            .unwrap()
        else {
            panic!("the selected source-circle interval must construct");
        };
        let right_lower = Point2::new(Real::from(4_i8), -half.clone());
        let boundary = CurveRegionBoundaryLoop2::new(
            vec![
                BezierSplitFragment2::AlgebraicCuspSemicircle(circle_fragment),
                BezierSplitFragment2::Materialized {
                    start: BezierParameter2::Exact(Real::zero()),
                    end: BezierParameter2::Exact(Real::one()),
                    curve: BezierSubcurve2::Quadratic(
                        QuadraticBezier2::from_line_segment(
                            crate::LineSeg2::try_new(lower.clone(), right_lower.clone()).unwrap(),
                        )
                        .unwrap(),
                    ),
                },
                quadratic_fragment(right_lower, p(2, 0), upper.clone()),
            ],
            &policy,
        )
        .expect("the selected-circle/line fixture closes exactly");
        let region = CurveRegion2::try_new_with_loop_topology(
            vec![boundary],
            vec![CurveRegionLoopRole::Material],
            vec![FillRule::NonZero],
            vec![CurveBoundaryInteriorSide2::Left],
        )
        .unwrap();
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::reset();
        let fillet_work = || {
            region.fillet_loop_vertex_with_policy(
                0,
                1,
                &crate::CurveFillet2::new(half.clone()),
                CurveCornerMode2::TrimOnly,
                &policy,
            )
        };
        #[cfg(feature = "dispatch-trace")]
        let result = hyperreal::dispatch_trace::with_recording(fillet_work);
        #[cfg(not(feature = "dispatch-trace"))]
        let result = fillet_work();
        #[cfg(feature = "dispatch-trace")]
        let trace = hyperreal::dispatch_trace::take_trace();
        let result = result
            .unwrap_or_else(|error| {
                panic!(
                    "the selected-center circle/line contact must fillet: policy={policy:?}, error={error:?}"
                )
            });
        assert_eq!(result.certainty, CurveCertainty::Certified);
        let mut retained_recursive_cut = false;
        for_each_corner_region(fillet_regions(&result.value), |filleted| {
            retained_recursive_cut |=
                filleted.boundary_loops()[0]
                    .fragments()
                    .iter()
                    .any(|fragment| {
                        let BezierSplitFragment2::SelectedFiber(fragment) = fragment else {
                            return false;
                        };
                        fragment.range().start().as_recursive_projective().is_some()
                            || fragment.range().end().as_recursive_projective().is_some()
                    });
        });
        assert!(retained_recursive_cut);
        #[cfg(feature = "dispatch-trace")]
        {
            assert!(
                trace.path_count(
                    "hypercurve",
                    "algebraic-circle-chord-kernel",
                    "selected-parallel-normal-recursive-line",
                ) > 0,
                "an authored exact line must keep the compact recursive quadratic kernel: {trace:?}",
            );
            assert_eq!(
                trace.path_count(
                    "hypercurve",
                    "algebraic-circle-chord-kernel",
                    "recursive-projective-retained-chord",
                ),
                0,
                "the general recursive bridge must not preempt the direct selected-center line solve: {trace:?}",
            );
        }
    }
}

/// Require more fillet centers on complete supports than on finite trims.
/// Check retained arcs and replay the original forward conic cases.
#[test]
fn selected_circle_and_retained_rational_arc_extend_on_full_supports() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for homogeneous_scale in [1_i8, 2_i8] {
            for elevated in [false, true] {
                for reversed in [false, true] {
                    let neighbor = if elevated {
                        SelectedCircleFilletNeighbor2::ElevatedRationalArc(homogeneous_scale)
                    } else {
                        SelectedCircleFilletNeighbor2::RationalArc(homogeneous_scale)
                    };
                    let region = selected_circle_neighbor_region(&policy, neighbor, reversed);
                    let corner = selected_circle_rational_arc_corner(&region);
                    let trim = region
                        .fillet_loop_vertex_with_policy(
                            0,
                            corner,
                            &crate::CurveFillet2::new(q(1, 10)),
                            CurveCornerMode2::TrimOnly,
                            &policy,
                        )
                        .expect("the finite mixed circular corner remains supported");
                    let extended = region
                        .fillet_loop_vertex_with_policy(
                            0,
                            corner,
                            &crate::CurveFillet2::new(q(1, 10)),
                            CurveCornerMode2::TrimOrExtend,
                            &policy,
                        )
                        .unwrap_or_else(|error| {
                            panic!(
                                "the mixed circular supports must extend exactly: policy={policy:?}, scale={homogeneous_scale}, elevated={elevated}, reversed={reversed}, error={error:?}"
                            )
                        });
                    assert_eq!(extended.certainty, CurveCertainty::Certified);
                    assert!(
                        extended.value.solutions().len() > trim.value.solutions().len(),
                        "both full circular supports must contribute exterior centers"
                    );
                    for_each_corner_region(fillet_regions(&extended.value), |filleted| {
                        assert!(
                            filleted.boundary_loops()[0].fragments().iter().any(
                                |fragment| matches!(
                                    fragment,
                                    BezierSplitFragment2::AlgebraicCuspSemicircle(_)
                                )
                            ),
                            "the inserted fillet remains an exact selected circle"
                        );
                        assert_eq!(
                            filleted
                                .classify_point_with_policy(&p(0, 0).into(), &policy)
                                .expect("the extended circular fillet remains classifiable")
                                .into_value(),
                            Classification::Decided(RegionPointLocation::Inside),
                        );
                        if homogeneous_scale == 1 && !elevated && !reversed {
                            let replay = filleted
                                .boolean_regions_with_policy(
                                    &selected_fillet_disjoint_square(&policy),
                                    &policy,
                                )
                                .expect(
                                    "the extended circular fillet re-enters the Boolean kernel",
                                );
                            assert_eq!(replay.certainty, CurveCertainty::Certified);
                            assert_disjoint_square_replay(filleted, &replay.value, &policy);
                            assert!(replay.value.intersection().is_empty());
                        }
                    });
                }
            }
        }
    }
}

/// Compare a promoted line and its retained chord on both rays. Each must enumerate the
/// same number of extensions and retain a circular boundary.
#[test]
fn selected_circle_and_promoted_line_extend_through_the_chord_support_cell() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let promoted_line = selected_circle_neighbor_region(
                &policy,
                SelectedCircleFilletNeighbor2::DirectLine,
                reversed,
            );
            let retained_line = selected_circle_neighbor_region(
                &policy,
                SelectedCircleFilletNeighbor2::AnalyticParallel(false),
                reversed,
            );
            let corner = if reversed { 2 } else { 1 };
            let solve = |region: &CurveRegion2, mode| {
                region
                    .fillet_loop_vertex_with_policy(
                        0,
                        corner,
                        &crate::CurveFillet2::new(q(1, 10)),
                        mode,
                        &policy,
                    )
                    .expect("the selected-circle/line support must extend exactly")
            };
            let promoted_extension = solve(&promoted_line, CurveCornerMode2::TrimOrExtend);
            let retained_extension = solve(&retained_line, CurveCornerMode2::TrimOrExtend);
            assert_eq!(promoted_extension.certainty, CurveCertainty::Certified);
            assert_eq!(retained_extension.certainty, CurveCertainty::Certified);
            assert_eq!(
                promoted_extension.value.solutions().len(),
                retained_extension.value.solutions().len(),
                "the represented fast path must enumerate both circle charts and both affine rays",
            );
            assert!(promoted_extension.value.solutions().len() > 1);
            for_each_corner_region(fillet_regions(&promoted_extension.value), |filleted| {
                assert!(
                    filleted.boundary_loops()[0]
                        .fragments()
                        .iter()
                        .any(|fragment| matches!(
                            fragment,
                            BezierSplitFragment2::AlgebraicCuspSemicircle(_)
                        ))
                );
            });
        }
    }
}

/// A fillet against a line, rational arc, parallel or Bézier neighbor can consume the
/// seam between two pieces of one selected circle. Check the resulting material in
/// either traversal.
#[test]
fn selected_circle_mixed_fillet_crosses_one_sided_smooth_run_seam() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (name, neighbor) in [
            ("line", SelectedCircleFilletNeighbor2::DirectLine),
            ("arc", SelectedCircleFilletNeighbor2::RationalArc(1)),
            (
                "analytic-parallel",
                SelectedCircleFilletNeighbor2::AnalyticParallel(true),
            ),
            ("bezier", SelectedCircleFilletNeighbor2::DirectBezier),
        ] {
            for reversed in [false, true] {
                let region = split_selected_circle_neighbor_region(
                    &policy,
                    neighbor,
                    crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2::Exact(q(
                        99, 100,
                    )),
                    reversed,
                );
                let source_fragments = region.boundary_loops()[0].fragments();
                let source_circle_fragments = source_fragments
                    .iter()
                    .filter(|fragment| {
                        matches!(fragment, BezierSplitFragment2::AlgebraicCuspSemicircle(_))
                    })
                    .collect::<Vec<_>>();
                assert_eq!(source_circle_fragments.len(), 2);
                let result = region
                .fillet_loop_vertex_with_policy(
                    0,
                    2,
                    &crate::CurveFillet2::new(q(1, 10)),
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
                .unwrap_or_else(|error| {
                    panic!(
                            "the selected-circle/{name} fillet must cross its authored smooth seam: policy={policy:?}, reversed={reversed}, error={error:?}"
                    )
                });
                assert_eq!(result.certainty, CurveCertainty::Certified);
                let consumes_seam = |filleted: &CurveRegion2| {
                    !source_circle_fragments.iter().any(|source| {
                        filleted.boundary_loops()[0]
                            .fragments()
                            .iter()
                            .any(|fragment| fragment == *source)
                    })
                };
                assert!(
                    { result.value.solutions().iter().any(consumes_seam) },
                    "at least one exact mixed-family candidate must consume the selected-circle seam"
                );
                for_each_corner_region(fillet_regions(&result.value), |filleted| {
                    assert_eq!(
                        filleted
                            .classify_point_with_policy(&p(0, 0).into(), &policy)
                            .expect("the one-sided smooth-run fillet remains classifiable")
                            .into_value(),
                        Classification::Decided(RegionPointLocation::Inside),
                    );
                });
            }
        }
    }
}

/// Chamfer across a selected circle seam with shared or independently constructed
/// frames. Both corner modes must yield a candidate that consumes the seam.
#[test]
fn selected_circle_chamfer_crosses_one_sided_smooth_run_seam() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = selected_circle_neighbor_region(
            &policy,
            SelectedCircleFilletNeighbor2::DirectLine,
            false,
        );
        let split =
            crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2::Exact(q(99, 100));
        for independently_reframed in [false, true] {
            for reversed in [false, true] {
                let region = if independently_reframed {
                    independently_reframed_selected_circle_region(
                        &policy,
                        &source,
                        split.clone(),
                        reversed,
                    )
                } else {
                    split_selected_circle_region(&policy, &source, split.clone(), reversed)
                };
                let source_circle_fragments = region.boundary_loops()[0]
                    .fragments()
                    .iter()
                    .filter(|fragment| {
                        matches!(fragment, BezierSplitFragment2::AlgebraicCuspSemicircle(_))
                    })
                    .collect::<Vec<_>>();
                assert_eq!(source_circle_fragments.len(), 2);
                let (previous_setback, next_setback) = if reversed {
                    (q(1, 10), q(1, 2))
                } else {
                    (q(1, 2), q(1, 10))
                };
                for mode in [CurveCornerMode2::TrimOnly, CurveCornerMode2::TrimOrExtend] {
                    let result = region
                        .chamfer_loop_vertex_by_setbacks_with_policy(
                            0,
                            2,
                            previous_setback.clone(),
                            next_setback.clone(),
                            mode,
                            &policy,
                        )
                        .unwrap_or_else(|error| {
                            panic!(
                                "the selected-circle chamfer must cross its authored smooth seam: policy={policy:?}, independently_reframed={independently_reframed}, reversed={reversed}, mode={mode:?}, error={error:?}"
                            )
                        });
                    assert_eq!(result.certainty, CurveCertainty::Certified);
                    let retained_count = |chamfered: &CurveRegion2| {
                        source_circle_fragments
                            .iter()
                            .filter(|source| {
                                chamfered.boundary_loops()[0]
                                    .fragments()
                                    .iter()
                                    .any(|fragment| fragment == **source)
                            })
                            .count()
                    };
                    assert!(
                        match &result.value {
                            CurveCornerSolutions2::Unique(chamfered) => {
                                retained_count(chamfered) == 0
                            }
                            CurveCornerSolutions2::Multiple(chamfered) => chamfered
                                .iter()
                                .any(|candidate| retained_count(candidate) == 0),
                            CurveCornerSolutions2::NoSolution(_) => false,
                        },
                        "the exact chamfer must consume the selected-circle seam"
                    );
                    for_each_corner_region(corner_regions(&result.value), |chamfered| {
                        assert_eq!(
                            chamfered
                                .classify_point_with_policy(&p(0, 0).into(), &policy)
                                .expect("the smooth-run chamfer remains classifiable")
                                .into_value(),
                            Classification::Decided(RegionPointLocation::Inside),
                            "policy={policy:?}, independently_reframed={independently_reframed}, reversed={reversed}, mode={mode:?}",
                        );
                    });
                }
            }
        }
    }
}

/// When the fillet contact lands exactly on the smooth seam, require the surviving
/// circle range to own that endpoint independently of normalized traversal.
#[test]
fn selected_circle_fillet_owns_exact_smooth_run_seam_endpoint() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = selected_circle_neighbor_region(
            &policy,
            SelectedCircleFilletNeighbor2::DirectLine,
            false,
        );
        let BezierSplitFragment2::AlgebraicCuspSemicircle(source_circle) =
            &source.boundary_loops()[0].fragments()[0]
        else {
            panic!("the endpoint fixture starts on its selected circle")
        };
        let split = selected_circle_direct_line_fillet_cut(&source, &policy);
        assert_eq!(
            source_circle
                .contains_parameter(&split, false, false, &policy)
                .expect("the baseline cut compares to its source range"),
            Classification::Decided(true),
        );

        for reversed in [false, true] {
            let region = split_selected_circle_region(&policy, &source, split.clone(), reversed);
            let source_circle_fragments = region.boundary_loops()[0]
                .fragments()
                .iter()
                .filter(|fragment| {
                    matches!(fragment, BezierSplitFragment2::AlgebraicCuspSemicircle(_))
                })
                // Compare retained support/range evidence independently of
                // the orientation chosen for the normalized boundary.
                .map(|fragment| {
                    [
                        fragment.clone(),
                        fragment.reversed().expect("the exact range reverses"),
                    ]
                })
                .collect::<Vec<_>>();
            assert_eq!(source_circle_fragments.len(), 2);
            let result = region
                .fillet_loop_vertex_with_policy(
                    0,
                    2,
                    &crate::CurveFillet2::new(q(1, 10)),
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
                .unwrap_or_else(|error| {
                    panic!(
                        "the exact selected-circle seam endpoint must remain admissible: policy={policy:?}, reversed={reversed}, error={error:?}"
                    )
                });
            // The recursive selected-field authority now proves this seam
            // exactly under either policy; APPROXIMATE_512 need not consume
            // its terminal equality allowance when an exact proof succeeds.
            assert_eq!(result.certainty, CurveCertainty::Certified);
            let owns_seam_endpoint = |filleted: &CurveRegion2| {
                source_circle_fragments
                    .iter()
                    .filter(|source| {
                        filleted
                            .boundary_loops()
                            .iter()
                            .flat_map(|boundary| boundary.fragments())
                            .any(|fragment| source.contains(fragment))
                    })
                    .count()
                    == 1
            };
            assert!(
                { result.value.solutions().iter().any(owns_seam_endpoint) },
                "one retained-side fragment must own the exact seam endpoint"
            );
            for_each_corner_region(fillet_regions(&result.value), |filleted| {
                assert_eq!(
                    filleted
                        .classify_point_with_policy(&p(0, 0).into(), &policy)
                        .expect("the seam-endpoint fillet remains classifiable")
                        .into_value(),
                    Classification::Decided(RegionPointLocation::Inside),
                );
            });
        }
    }
}

/// A short final chart on the lower unit semicircle starts after the
/// circle/line fillet contact. The incoming trim lies strictly inside the
/// original chart. It must consume the *entire* independently mapped tail.
#[test]
fn selected_circle_fillet_trims_the_ancestor_before_a_reframed_seam() {
    use crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2 as Parameter;

    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = selected_circle_neighbor_region(
            &policy,
            SelectedCircleFilletNeighbor2::DirectLine,
            false,
        );
        let cut = selected_circle_direct_line_fillet_cut(&source, &policy);
        let split = Parameter::Exact(q(99, 100));
        assert_eq!(
            cut.cmp_by_refinement(&split, &policy).unwrap(),
            Classification::Decided(Ordering::Less),
        );
        for reversed in [false, true] {
            let region = independently_reframed_selected_circle_region(
                &policy,
                &source,
                split.clone(),
                reversed,
            );
            let result = region
                .fillet_loop_vertex_with_policy(
                    0,
                    2,
                    &crate::CurveFillet2::new(q(1, 10)),
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
                .unwrap_or_else(|error| {
                    panic!("reversed={reversed}, policy={policy:?}: {error:?}")
                });
            assert_eq!(result.certainty, CurveCertainty::Certified);
            let [filleted] = result.value.solutions() else {
                panic!("the same unique trim must survive subdivision")
            };
            let [boundary] = filleted.boundary_loops() else {
                panic!("the rounded corner preserves a single loop")
            };
            assert_eq!(boundary.fragments().len(), 4);
            // The left center solves (x−1/2)²+y²=(9/10)² and
            // y=x+1/2−√2/10. Its radius-1/10 arc crosses the x-axis
            // between these probes, cutting away the old left tip.
            for (x, expected) in [
                (q(-4999, 10000), RegionPointLocation::Outside),
                (q(-9, 20), RegionPointLocation::Inside),
            ] {
                let probe = Point2::new(x, Real::zero());
                let location = filleted
                    .classify_point_with_policy(&probe.into(), &policy)
                    .unwrap();
                assert_eq!(location.certainty, CurveCertainty::Certified);
                assert_eq!(location.value, Classification::Decided(expected));
            }
        }
    }
}

/// A trim at the seam or inside the new tail must preserve the original
/// support ranges that survive rounding in either boundary direction.
#[test]
fn selected_circle_fillet_crosses_an_independently_reframed_run() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = selected_circle_neighbor_region(
            &policy,
            SelectedCircleFilletNeighbor2::DirectLine,
            false,
        );
        let seam_split = selected_circle_direct_line_fillet_cut(&source, &policy);
        for (cut_location, split) in [
            ("seam", seam_split),
            (
                "reframed interior",
                crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2::Exact(q(1, 2)),
            ),
        ] {
            for reversed in [false, true] {
                let region = independently_reframed_selected_circle_region(
                    &policy,
                    &source,
                    split.clone(),
                    reversed,
                );
                let source_circle_fragments = region.boundary_loops()[0]
                    .fragments()
                    .iter()
                    .filter(|fragment| {
                        matches!(fragment, BezierSplitFragment2::AlgebraicCuspSemicircle(_))
                    })
                    // Compare retained support/range evidence independently of
                    // the orientation chosen for the normalized boundary.
                    .map(|fragment| {
                        [
                            fragment.clone(),
                            fragment.reversed().expect("the exact range reverses"),
                        ]
                    })
                    .collect::<Vec<_>>();
                assert_eq!(source_circle_fragments.len(), 2);
                let result = region
                .fillet_loop_vertex_with_policy(
                    0,
                    2,
                    &crate::CurveFillet2::new(q(1, 10)),
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
                .unwrap_or_else(|error| {
                    panic!(
                        "the independently reframed circle run must fillet: policy={policy:?}, cut_location={cut_location}, reversed={reversed}, error={error:?}"
                    )
                });
                if policy == CurveContext::STRICT {
                    assert_eq!(result.certainty, CurveCertainty::Certified);
                }
                let owns_one_run_fragment = |filleted: &CurveRegion2| {
                    source_circle_fragments
                        .iter()
                        .filter(|source| {
                            filleted
                                .boundary_loops()
                                .iter()
                                .flat_map(|boundary| boundary.fragments())
                                .any(|fragment| source.contains(fragment))
                        })
                        .count()
                        == 1
                };
                assert!(
                    { result.value.solutions().iter().any(owns_one_run_fragment) },
                    "one independently framed run fragment must own the exact {cut_location} cut"
                );
                for_each_corner_region(fillet_regions(&result.value), |filleted| {
                    assert_eq!(
                        filleted
                            .classify_point_with_policy(&p(0, 0).into(), &policy)
                            .expect("the independently reframed fillet remains classifiable")
                            .into_value(),
                        Classification::Decided(RegionPointLocation::Inside),
                    );
                });
            }
        }
    }
}

/// A rationalizable pair of selected circles gives one fillet and three circular
/// fragments. Reuse the result in a disjoint union and intersection in either
/// orientation.
#[test]
fn selected_circle_pair_with_rationalizable_support_fillet_exactly() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let region = selected_circle_neighbor_region(
                &policy,
                SelectedCircleFilletNeighbor2::SelectedCircle,
                reversed,
            );
            let corner = selected_circle_pair_corner(&region);
            let result = region
                .fillet_loop_vertex_with_policy(
                    0,
                    corner,
                    &crate::CurveFillet2::new(r!(1 / 10)),
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
                .unwrap_or_else(|error| {
                    panic!(
                        "the selected-circle pair must fillet exactly: policy={policy:?}, reversed={reversed}, error={error:?}"
                    )
                });
            assert_eq!(result.certainty, CurveCertainty::Certified);
            let filleted = {
                let solutions = result.value;
                let mut candidates = solutions.into_solutions();
                assert_eq!(candidates.len(), 1, "expected one isolated fillet");
                candidates.pop().unwrap()
            };
            assert_eq!(
                filleted.boundary_loops()[0]
                    .fragments()
                    .iter()
                    .filter(|fragment| matches!(
                        fragment,
                        BezierSplitFragment2::AlgebraicCuspSemicircle(_)
                    ))
                    .count(),
                3,
                "policy={policy:?}, reversed={reversed}",
            );
            assert_eq!(
                filleted
                    .classify_point_with_policy(&p(0, 0).into(), &policy)
                    .expect("the selected-circle pair fillet remains classifiable")
                    .into_value(),
                Classification::Decided(RegionPointLocation::Inside),
            );
            if !reversed {
                let replay = filleted
                    .boolean_regions_with_policy(&selected_fillet_disjoint_square(&policy), &policy)
                    .expect("the selected-circle pair fillet re-enters the Boolean kernel");
                assert_eq!(replay.certainty, CurveCertainty::Certified);
                assert_eq!(replay.value.union().boundary_loops().len(), 2);
                assert!(replay.value.intersection().is_empty());
            }
        }
    }
}

/// Compare trimming with extension over both full circles. Require additional solutions
/// and keep the two incident circles and inserted fillet in the boundary.
#[test]
fn selected_circle_pair_fillets_extend_over_both_full_supports() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let region = selected_circle_neighbor_region(
                &policy,
                SelectedCircleFilletNeighbor2::SelectedCircle,
                reversed,
            );
            let corner = selected_circle_pair_corner(&region);
            let trim = region
                .fillet_loop_vertex_with_policy(
                    0,
                    corner,
                    &crate::CurveFillet2::new(q(1, 10)),
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
                .expect("the finite selected-circle pair remains supported");
            let extended = region
                .fillet_loop_vertex_with_policy(
                    0,
                    corner,
                    &crate::CurveFillet2::new(q(1, 10)),
                    CurveCornerMode2::TrimOrExtend,
                    &policy,
                )
                .unwrap_or_else(|error| {
                    panic!(
                        "the selected-circle pair must extend exactly: policy={policy:?}, reversed={reversed}, error={error:?}"
                    )
                });
            assert_eq!(extended.certainty, CurveCertainty::Certified);
            assert!(
                extended.value.solutions().len() > trim.value.solutions().len(),
                "full circular supports must retain an exterior center"
            );
            for_each_corner_region(fillet_regions(&extended.value), |filleted| {
                assert!(filleted.has_regularized_filled_left_topology(&policy));
                assert!(
                    filleted
                        .boundary_loops()
                        .iter()
                        .flat_map(|boundary| boundary.fragments())
                        .filter(|fragment| matches!(
                            fragment,
                            BezierSplitFragment2::AlgebraicCuspSemicircle(_)
                        ))
                        .count()
                        >= 3,
                    "both extended sources and the fillet remain exact selected circles"
                );
            });
        }
    }
}

/// Trim two unit semicircles to their single shared contact and close
/// by a chord. Their centers retain independent selections at (1/√2, 0)
/// and (0, 1/√3) even when the whole traversal reverses.
fn independent_selected_circle_pair_region(policy: &CurveContext, reversed: bool) -> CurveRegion2 {
    let first_parameter = sqrt_half_algebraic_parameter(policy);
    let second_parameter = sqrt_third_algebraic_parameter(policy);
    let BezierParameter2::Algebraic(first_parameter) = first_parameter else {
        panic!("sqrt(1/2) must remain algebraic");
    };
    let BezierParameter2::Algebraic(second_parameter) = second_parameter else {
        panic!("sqrt(1/3) must remain algebraic");
    };
    let first_source =
        RationalBezier2::try_new(vec![p(0, 0), p(1, 0)], vec![Real::one(), Real::one()])
            .expect("the first selected center source is valid");
    let second_source =
        RationalBezier2::try_new(vec![p(0, 0), p(0, 1)], vec![Real::one(), Real::one()])
            .expect("the second selected center source is valid");
    let first_center = CurvePoint2::from(crate::tests::decided(
        first_source
            .point_at_algebraic_parameter(&first_parameter, policy)
            .expect("the first selected center image is exact"),
    ));
    let second_center = CurvePoint2::from(crate::tests::decided(
        second_source
            .point_at_algebraic_parameter(&second_parameter, policy)
            .expect("the second selected center image is exact"),
    ));
    let Classification::Decided(Some(first_circle)) =
        crate::bezier_offset::BezierAlgebraicCuspSemicircle2::from_retained_axis_aligned_center(
            &first_center,
            (1, 0),
            Real::one(),
            false,
            policy,
        )
        .expect("the first selected circle is valid")
    else {
        panic!("the first nonzero selected circle must be decided");
    };
    let Classification::Decided(Some(second_circle)) =
        crate::bezier_offset::BezierAlgebraicCuspSemicircle2::from_retained_axis_aligned_center(
            &second_center,
            (0, -1),
            Real::one(),
            false,
            policy,
        )
        .expect("the second selected circle is valid")
    else {
        panic!("the second nonzero selected circle must be decided");
    };
    assert!(
        first_circle
            .center_point_image(policy)
            .expect("the first center image remains exact")
            .exact_point(&CurveContext::STRICT)
            .unwrap()
            .is_none(),
        "the first support center must retain its selected field"
    );
    assert!(
        second_circle
            .center_point_image(policy)
            .expect("the second center image remains exact")
            .exact_point(&CurveContext::STRICT)
            .unwrap()
            .is_none(),
        "the second support center must retain its independent selected field"
    );
    let intersections = match first_circle
        .pair_intersections(&second_circle, policy)
        .expect("the independent selected circles have an exact pair relation")
    {
        Classification::Decided(intersections) => intersections,
        Classification::Uncertain(reason) => {
            panic!("the independent selected-circle contact must be decided: {reason:?}")
        }
    };
    let crate::bezier_offset::BezierAlgebraicCuspSemicirclePairIntersections2::Contacts {
        mut contacts,
        parameter_map,
    } = intersections
    else {
        panic!("the independent selected semicircles must meet transversely");
    };
    assert_eq!(contacts.len(), 1, "the selected halves retain one contact");
    let contact = contacts.pop().expect("one pair contact was certified");
    let first_contact = parameter_map.first_contact_parameter(&contact);
    let second_contact = parameter_map.second_contact_parameter(&contact);
    let Classification::Decided(first_fragment) =
        crate::BezierAlgebraicCuspSemicircleFragment2::try_new(
            first_circle.clone(),
            crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2::Exact(Real::zero()),
            first_contact,
            false,
            policy,
        )
        .expect("the first selected contact range is valid")
    else {
        panic!("the first selected contact range must be decided");
    };
    let Classification::Decided(second_fragment) =
        crate::BezierAlgebraicCuspSemicircleFragment2::try_new(
            second_circle.clone(),
            second_contact,
            crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2::Exact(Real::one()),
            false,
            policy,
        )
        .expect("the second selected contact range is valid")
    else {
        panic!("the second selected contact range must be decided");
    };
    let Classification::Decided(first_endpoint) = first_circle
        .start_point_evidence(policy)
        .expect("the first selected endpoint is exact")
    else {
        panic!("the first selected endpoint must be decided");
    };
    let Classification::Decided(second_endpoint) = second_circle
        .end_point_evidence(policy)
        .expect("the second selected endpoint is exact")
    else {
        panic!("the second selected endpoint must be decided");
    };
    let Classification::Decided(closing_chord) =
        crate::BezierAlgebraicChord2::try_new(second_endpoint, first_endpoint, policy)
            .expect("the independent selected endpoints define a chord")
    else {
        panic!("the independent selected endpoint chord must be decided");
    };
    let mut fragments = vec![
        BezierSplitFragment2::AlgebraicCuspSemicircle(first_fragment),
        BezierSplitFragment2::AlgebraicCuspSemicircle(second_fragment),
        BezierSplitFragment2::AlgebraicChord(closing_chord),
    ];
    let interior_side = if reversed {
        fragments = fragments
            .iter()
            .rev()
            .map(|fragment| fragment.reversed().expect("the exact fixture reverses"))
            .collect();
        CurveBoundaryInteriorSide2::Left
    } else {
        CurveBoundaryInteriorSide2::Right
    };
    let boundary = CurveRegionBoundaryLoop2::new(fragments, policy)
        .expect("the independent selected-circle loop closes exactly");
    CurveRegion2::try_new_with_loop_topology(
        vec![boundary],
        vec![CurveRegionLoopRole::Material],
        vec![FillRule::NonZero],
        vec![interior_side],
    )
    .expect("the independent selected-circle loop has authored topology")
}

/// Independent selected circles gain fillet centers outside their trims. Preserve the
/// shared radial construction of the inserted circle and both source circles.
#[test]
fn independent_selected_circle_pair_fillets_extend_over_both_full_supports() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let region = independent_selected_circle_pair_region(&policy, reversed);
            let corner = selected_circle_pair_corner(&region);
            let trim = region
                .fillet_loop_vertex_with_policy(
                    0,
                    corner,
                    &crate::CurveFillet2::new(q(1, 10)),
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
                .expect("the finite independent selected-circle pair remains supported");
            let extended = region
                .fillet_loop_vertex_with_policy(
                    0,
                    corner,
                    &crate::CurveFillet2::new(q(1, 10)),
                    CurveCornerMode2::TrimOrExtend,
                    &policy,
                )
                .unwrap_or_else(|error| {
                    panic!(
                        "the independent selected-circle pair must extend exactly: policy={policy:?}, reversed={reversed}, error={error:?}"
                    )
                });
            assert_eq!(extended.certainty, CurveCertainty::Certified);
            assert!(
                extended.value.solutions().len() > trim.value.solutions().len(),
                "both full selected supports must contribute exterior centers"
            );
            for_each_corner_region(fillet_regions(&extended.value), |filleted| {
                assert!(filleted.has_regularized_filled_left_topology(&policy));
                let selected_circles = filleted
                    .boundary_loops()
                    .iter()
                    .flat_map(|boundary| boundary.fragments())
                    .filter_map(|fragment| match fragment {
                        BezierSplitFragment2::AlgebraicCuspSemicircle(fragment) => {
                            Some(fragment.semicircle())
                        }
                        _ => None,
                    })
                    .collect::<Vec<_>>();
                assert!(
                    selected_circles.len() >= 3,
                    "both extended sources and the fillet remain exact selected circles"
                );
                assert!(
                    selected_circles
                        .iter()
                        .any(|circle| circle.uses_selected_radial_frame()),
                    "the independent pair correlation remains the fillet radial authority"
                );
            });
        }
    }
}

/// Trim two independently selected circles with radius 1/10. The fixture
/// requires a certified result and exactly one isolated solution.
fn independent_pair_native_fillet(policy: &CurveContext, reversed: bool) -> CurveRegion2 {
    let region = independent_selected_circle_pair_region(policy, reversed);
    let corner = selected_circle_pair_corner(&region);
    let result = region
        .fillet_loop_vertex_with_policy(
            0,
            corner,
            &crate::CurveFillet2::new(q(1, 10)),
            CurveCornerMode2::TrimOnly,
            policy,
        )
        .unwrap_or_else(|error| {
            panic!(
                "the independent selected-circle pair must fillet: policy={policy:?}, reversed={reversed}, error={error:?}"
            )
        });
    assert_eq!(result.certainty, CurveCertainty::Certified);
    {
        let solutions = result.value;
        let mut candidates = solutions.into_solutions();
        assert_eq!(candidates.len(), 1, "expected one isolated fillet");
        candidates.pop().unwrap()
    }
}

/// Offset an independently selected fillet by 1/200 of its radius in both
/// traversals. Require the cross at every available junction and an
/// opposition decision for each parallel pair, including circle pairs.
#[test]
fn pair_native_offset_join_tangents_remain_exact() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let region = independent_pair_native_fillet(&policy, reversed);
            let distance = (pair_radial_corner(&region).1 / Real::from(200_i16)).unwrap();
            let signed_left_distance = if reversed { -distance } else { distance };
            let spans = match exact_offset_span_runs_from_boundary_loop(
                &region.boundary_loops()[0],
                &signed_left_distance,
                &policy,
            )
            .expect("the pair-native offset spans are valid")
            {
                Classification::Decided(spans) => {
                    spans.into_iter().map(|(span, _)| span).collect::<Vec<_>>()
                }
                Classification::Uncertain(reason) => panic!(
                    "the pair-native offset spans must decide: policy={policy:?}, reversed={reversed}, reason={reason:?}"
                ),
            };
            let mut selected_circle_pairs = 0;
            for span_index in 0..spans.len() {
                let next_index = (span_index + 1) % spans.len();
                let Some((previous, next)) = spans[span_index]
                    .end_tangent
                    .as_ref()
                    .zip(spans[next_index].start_tangent.as_ref())
                else {
                    continue;
                };
                let selected_circle_pair = matches!(
                    (previous, next),
                    (
                        CurveTangent2::SelectedCircularEndpoint { .. },
                        CurveTangent2::SelectedCircularEndpoint { .. }
                    )
                );
                if selected_circle_pair {
                    selected_circle_pairs += 1;
                }
                let cross = curve_tangent_cross_sign(previous, next, &policy);
                let Classification::Decided(cross) = cross else {
                    panic!(
                        "every pair-native offset join cross sign must decide: policy={policy:?}, reversed={reversed}, span={span_index}, selected_circle_pair={selected_circle_pair}, result={cross:?}"
                    );
                };
                if cross == RealSign::Zero {
                    let opposite = curve_tangents_are_opposite(previous, next, &policy);
                    assert!(
                        matches!(opposite, Classification::Decided(_)),
                        "every smooth pair-native offset join dot sign must decide: policy={policy:?}, reversed={reversed}, span={span_index}, selected_circle_pair={selected_circle_pair}, result={opposite:?}"
                    );
                }
            }
            assert!(
                selected_circle_pairs > 0,
                "the recursive fillet must exercise a selected-circle pair join"
            );
        }
    }
}

/// Find the first incident selected radial frame on the outer fixture loop
/// and return the corner index and unsigned radius used for subsequent edits.
fn pair_radial_corner(region: &CurveRegion2) -> (usize, Real) {
    let fragments = region.boundary_loops()[0].fragments();
    (0..fragments.len())
        .find_map(|index| {
            let previous = &fragments[(index + fragments.len() - 1) % fragments.len()];
            let next = &fragments[index];
            let radial = |fragment: &BezierSplitFragment2| match fragment {
                BezierSplitFragment2::AlgebraicCuspSemicircle(fragment)
                    if fragment.semicircle().uses_selected_radial_frame() =>
                {
                    Some(fragment.semicircle().radial_distance().abs())
                }
                _ => None,
            };
            radial(previous)
                .or_else(|| radial(next))
                .map(|radius| (index, radius))
        })
        .expect("the first fillet retains one pair-radial circle")
}

/// Search all loops for adjacent selected radial halves whose supports
/// report a transverse contact. Skip undecided pairs and panic if none
/// qualifies. This search does not identify a particular contact root.
fn pair_radial_crossing_corner(region: &CurveRegion2, policy: &CurveContext) -> (usize, usize) {
    for (loop_index, boundary) in region.boundary_loops().iter().enumerate() {
        let fragments = boundary.fragments();
        for corner in 0..fragments.len() {
            let (
                BezierSplitFragment2::AlgebraicCuspSemicircle(previous),
                BezierSplitFragment2::AlgebraicCuspSemicircle(next),
            ) = (
                &fragments[(corner + fragments.len() - 1) % fragments.len()],
                &fragments[corner],
            )
            else {
                continue;
            };
            if !previous.semicircle().uses_selected_radial_frame()
                || !next.semicircle().uses_selected_radial_frame()
            {
                continue;
            }
            let crossing = match previous
                .semicircle()
                .pair_intersections(next.semicircle(), policy)
                .expect("adjacent pair-native supports compare exactly")
            {
                Classification::Decided(
                    crate::bezier_offset::BezierAlgebraicCuspSemicirclePairIntersections2::Contacts {
                        contacts,
                        ..
                    },
                )
                | Classification::Decided(
                    crate::bezier_offset::BezierAlgebraicCuspSemicirclePairIntersections2::EndpointContacts(contacts),
                ) => contacts
                    .iter()
                    .any(|contact| contact.tangent_cross_sign != RealSign::Zero),
                Classification::Decided(
                    crate::bezier_offset::BezierAlgebraicCuspSemicirclePairIntersections2::NoContacts
                    | crate::bezier_offset::BezierAlgebraicCuspSemicirclePairIntersections2::Overlap(_),
                )
                | Classification::Uncertain(_) => false,
            };
            if crossing {
                return (loop_index, corner);
            }
        }
    }
    panic!("the lens retains one pair-native/pair-native corner");
}

/// One radial offset collapses and the other admits its center only outside the strict
/// trim. Report the excluded domain in either orientation.
#[test]
fn collapsed_pair_radial_fillet_rejects_the_excluded_contact() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let filleted = independent_pair_native_fillet(&policy, reversed);
            let (corner, radius) = pair_radial_corner(&filleted);
            let result = filleted
                .fillet_loop_vertex_with_policy(
                    0,
                    corner,
                    &crate::CurveFillet2::new(radius),
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
                .unwrap_or_else(|error| {
                    panic!(
                        "the collapsed pair-radial fillet must retain its recursive center: policy={policy:?}, reversed={reversed}, error={error:?}"
                    )
                });
            assert_eq!(result.certainty, CurveCertainty::Certified);
            // The collapsed source leaves a free contact, but the other
            // offset meets this center only outside its strict trim domain.
            // That exclusion does not prove that the inserted arc collapses.
            assert_eq!(
                (result.value).no_solution_reason(),
                Some(crate::CurveCornerNoSolution2::OutsideTrimDomain,)
            );
        }
    }
}

/// Fillet a previously constructed radial circle again at half the parent radius.
/// Require a certified exclusion by the trim domain for the tested frames.
#[test]
fn noncollapsed_pair_radial_fillet_reenters_the_corner_kernel() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let filleted = independent_pair_native_fillet(&policy, reversed);
            let transform = crate::Similarity2::try_from_real_affine(
                Real::zero(),
                Real::from(-2_i8),
                Real::from(2_i8),
                Real::zero(),
                Real::from(5_i8),
                Real::from(-7_i8),
            )
            .expect("the scaled quarter turn is a similarity");
            let reflected = crate::Similarity2::try_from_real_affine(
                Real::from(-3_i8),
                Real::zero(),
                Real::zero(),
                Real::from(3_i8),
                Real::from(2_i8),
                Real::from(3_i8),
            )
            .expect("the scaled reflection is a similarity");
            let transformed = filleted
                .transform_similarity_with_policy(&transform, &policy)
                .expect("the pair-radial fixture transforms exactly");
            assert_eq!(transformed.certainty, CurveCertainty::Certified);
            let reflected = filleted
                .transform_similarity_with_policy(&reflected, &policy)
                .expect("the pair-radial fixture reflects exactly");
            assert_eq!(reflected.certainty, CurveCertainty::Certified);

            for (name, region) in [
                ("direct", filleted),
                ("rotated", transformed.value),
                ("reflected", reflected.value),
            ] {
                let (corner, parent_radius) = pair_radial_corner(&region);
                let radius = (parent_radius / Real::from(2_i8)).unwrap();
                let result = region
                    .fillet_loop_vertex_with_policy(
                        0,
                        corner,
                        &crate::CurveFillet2::new(radius),
                        CurveCornerMode2::TrimOnly,
                        &policy,
                    )
                    .unwrap_or_else(|error| {
                        panic!(
                            "the noncollapsed {name} pair-radial fillet must remain in the exact kernel: policy={policy:?}, reversed={reversed}, error={error:?}"
                        )
                    });
                assert_eq!(
                    result.certainty,
                    CurveCertainty::Certified,
                    "the noncollapsed {name} result must not consume the approximate terminal: policy={policy:?}, reversed={reversed}"
                );
                assert_eq!(
                    (result.value).no_solution_reason(),
                    Some(crate::CurveCornerNoSolution2::OutsideTrimDomain,),
                    "the noncollapsed {name} contact lies outside its trim domain: policy={policy:?}, reversed={reversed}"
                );
            }
        }
    }
}

/// Retain the correlated radial frame and line-contact parameter map through
/// similarities. Check parameter identity, reflection of crossing signs and disjoint
/// Boolean reuse.
#[test]
fn independent_selected_circle_pair_fillet_retains_pair_native_circle() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let filleted = independent_pair_native_fillet(&policy, reversed);
            let selected_radial = filleted.boundary_loops()[0]
                .fragments()
                .iter()
                .find_map(|fragment| match fragment {
                    BezierSplitFragment2::AlgebraicCuspSemicircle(fragment)
                        if fragment.semicircle().uses_selected_radial_frame() =>
                    {
                        Some(fragment)
                    }
                    _ => None,
                })
                .expect("the fillet retains its pair-radial carrier");
            let center = match selected_radial
                .semicircle()
                .center_point_evidence(&policy)
                .expect("the pair-radial center evidence is exact")
            {
                Classification::Decided(center) => center,
                Classification::Uncertain(reason) => {
                    panic!("the pair-radial center must be decided: {reason:?}")
                }
            };
            let center_bounds = match crate::bezier_offset::algebraic_chord_endpoint_bounds_refined(
                &center, 8, &policy,
            ) {
                Classification::Decided(bounds) => bounds,
                Classification::Uncertain(reason) => {
                    panic!("the pair-radial center must refine: {reason:?}")
                }
            };
            let two = Real::from(2_i8);
            let y = ((center_bounds.min().y() + center_bounds.max().y()) / &two)
                .expect("the center bracket midpoint is rational");
            let margin = selected_radial.semicircle().radial_distance().abs() * &two + Real::one();
            let line = RationalBezier2::try_new(
                vec![
                    Point2::new(center_bounds.min().x() - &margin, y.clone()),
                    Point2::new(center_bounds.max().x() + &margin, y),
                ],
                vec![Real::one(), Real::one()],
            )
            .expect("the pair-radial probe is a finite rational line");
            let (contacts, parameter_map) = match selected_radial
                .semicircle()
                .rational_intersections_with_parameter_map(&line, &crate::CurveParameterRange2::unit(), &policy)
                .expect("the pair-radial/rational kernel is exact")
            {
                Classification::Decided((
                    crate::bezier_offset::BezierAlgebraicCuspSemicircleRationalIntersections2::Mapped { contacts, overlaps: unexpected_overlaps },
                    parameter_map,
                )) if unexpected_overlaps.is_empty() => (contacts, parameter_map),
                Classification::Decided((intersections, _)) => {
                    panic!("the finite probe must produce contacts, got {intersections:?}")
                }
                Classification::Uncertain(reason) => {
                    panic!("the pair-radial/rational kernel must decide: {reason:?}")
                }
            };
            assert!(
                !contacts.is_empty(),
                "a center-straddling line meets the selected half circle"
            );
            assert!(
                parameter_map.is_some(),
                "an interior pair-radial contact retains one shared parameter map"
            );
            assert!(
                filleted.boundary_loops()[0]
                    .fragments()
                    .iter()
                    .any(|fragment| matches!(
                        fragment,
                        BezierSplitFragment2::AlgebraicCuspSemicircle(fragment)
                            if fragment.semicircle().uses_selected_radial_frame()
                    ))
            );
            for transform in [
                crate::Similarity2::try_from_real_affine(
                    Real::zero(),
                    Real::from(-2_i8),
                    Real::from(2_i8),
                    Real::zero(),
                    Real::from(5_i8),
                    Real::from(-7_i8),
                )
                .expect("the scaled quarter turn is a similarity"),
                crate::Similarity2::try_from_real_affine(
                    Real::from(-3_i8),
                    Real::zero(),
                    Real::zero(),
                    Real::from(3_i8),
                    Real::from(2_i8),
                    Real::from(3_i8),
                )
                .expect("the scaled reflection is a similarity"),
            ] {
                let transformed = filleted
                    .transform_similarity_with_policy(&transform, &policy)
                    .unwrap_or_else(|error| {
                        panic!(
                            "the pair-native fillet must retain its exact similarity: policy={policy:?}, reversed={reversed}, error={error:?}"
                        )
                });
                assert_eq!(transformed.certainty, CurveCertainty::Certified);
                let transformed_selected_radial = transformed.value.boundary_loops()[0]
                    .fragments()
                    .iter()
                    .find_map(|fragment| match fragment {
                        BezierSplitFragment2::AlgebraicCuspSemicircle(fragment)
                            if fragment.semicircle().uses_selected_radial_frame() =>
                        {
                            Some(fragment)
                        }
                        _ => None,
                    })
                    .expect("the transformed fillet retains its pair-radial carrier");
                let transformed_line = line.transform_similarity(&transform).unwrap();
                let (transformed_contacts, transformed_parameter_map) =
                    match transformed_selected_radial
                        .semicircle()
                        .rational_intersections_with_parameter_map(
                            &transformed_line, &crate::CurveParameterRange2::unit(),
                            &policy,
                        )
                        .expect("the transformed pair-radial/rational kernel is exact")
                    {
                        Classification::Decided((
                            crate::bezier_offset::BezierAlgebraicCuspSemicircleRationalIntersections2::Mapped { contacts, overlaps: unexpected_overlaps },
                            parameter_map,
                        )) if unexpected_overlaps.is_empty() => (contacts, parameter_map),
                        Classification::Decided((intersections, _)) => panic!(
                            "the transformed finite probe must produce contacts, got {intersections:?}"
                        ),
                        Classification::Uncertain(reason) => panic!(
                            "the transformed pair-radial/rational kernel must decide: {reason:?}"
                        ),
                    };
                assert_eq!(transformed_contacts.len(), contacts.len());
                assert!(
                    transformed_parameter_map.is_some(),
                    "the transported interior contact retains one shared parameter map"
                );
                for (source, transported) in contacts.iter().zip(&transformed_contacts) {
                    assert_eq!(source.location, transported.location);
                    assert!(
                        source.other_parameter.as_bezier_parameter().is_none()
                            && transported.other_parameter.as_bezier_parameter().is_none(),
                        "the line contacts must retain the compact recursive scalar instead of promoting a global root"
                    );
                    assert_eq!(
                        source
                            .other_parameter
                            .cmp_by_refinement(&transported.other_parameter, &policy)
                            .expect("transported target parameters remain comparable"),
                        Classification::Decided(std::cmp::Ordering::Equal),
                    );
                    let expected_cross = if transform.reverses_orientation() {
                        match source.tangent_cross_sign {
                            RealSign::Negative => RealSign::Positive,
                            RealSign::Zero => RealSign::Zero,
                            RealSign::Positive => RealSign::Negative,
                        }
                    } else {
                        source.tangent_cross_sign
                    };
                    assert_eq!(transported.tangent_cross_sign, expected_cross);
                }
                if policy == CurveContext::STRICT && !reversed && !transform.reverses_orientation()
                {
                    let nested_reflection = crate::Similarity2::try_from_real_affine(
                        Real::from(-1_i8),
                        Real::zero(),
                        Real::zero(),
                        Real::one(),
                        Real::from(11_i8),
                        Real::from(-13_i8),
                    )
                    .expect("the nested reflection is a similarity");
                    let nested_circle = transformed_selected_radial
                        .semicircle()
                        .transform_similarity(&nested_reflection)
                        .expect("a second exact similarity retains pair provenance");
                    let nested_line = transformed_line
                        .transform_similarity(&nested_reflection)
                        .unwrap();
                    let nested_contacts = match nested_circle
                        .rational_intersections_with_parameter_map(&nested_line, &crate::CurveParameterRange2::unit(), &policy)
                        .expect("the nested pair-radial/rational system remains exact")
                    {
                        Classification::Decided((
                            crate::bezier_offset::BezierAlgebraicCuspSemicircleRationalIntersections2::Mapped { contacts, overlaps: unexpected_overlaps },
                            Some(_),
                        )) if unexpected_overlaps.is_empty() => contacts,
                        result => panic!(
                            "the nested transformed probe must retain contacts and a map, got {result:?}"
                        ),
                    };
                    assert_eq!(nested_contacts.len(), contacts.len());
                }
                if !reversed {
                    let transformed_square = selected_fillet_disjoint_square(&policy)
                        .transform_similarity_with_policy(&transform, &policy)
                        .expect("the disjoint Boolean fixture retains the same similarity");
                    let replay = transformed
                        .value
                        .boolean_regions_with_policy(&transformed_square.value, &policy)
                        .expect("the transformed pair-native fillet re-enters the Boolean kernel");
                    assert_eq!(replay.certainty, CurveCertainty::Certified);
                    assert_eq!(replay.value.union().boundary_loops().len(), 2);
                    assert!(replay.value.intersection().is_empty());
                }
            }
            if !reversed {
                let replay = filleted
                    .boolean_regions_with_policy(&selected_fillet_disjoint_square(&policy), &policy)
                    .expect("the pair-native fillet re-enters the Boolean kernel");
                assert_eq!(replay.certainty, CurveCertainty::Certified);
                assert_eq!(replay.value.union().boundary_loops().len(), 2);
                assert!(replay.value.intersection().is_empty());
            }
        }
    }
}

/// Cross the first retained radial arc with a straight edge represented
/// as a quadratic or its zero-distance analytic parallel.
fn pair_native_crossing_cutter(
    filleted: &CurveRegion2,
    analytic_bottom: bool,
    policy: &CurveContext,
) -> CurveRegion2 {
    selected_radial_crossing_cutter(filleted, None, analytic_bottom, false, policy)
}

/// Find a selected radial span of the requested absolute radius, or the
/// first such span if no radius is specified. Separate two interior points
/// by an axis cut using at most 128 refinement steps per attempt. Panic
/// if separation fails. Optionally bend the crossing edge by moving its
/// control by radius/1000 or retain the edge as a zero parallel.
fn selected_radial_crossing_cutter(
    filleted: &CurveRegion2,
    selected_radius: Option<&Real>,
    analytic_bottom: bool,
    curved_crossing: bool,
    policy: &CurveContext,
) -> CurveRegion2 {
    let pair_fragment = filleted.boundary_loops()[0]
        .fragments()
        .iter()
        .find_map(|fragment| match fragment {
            BezierSplitFragment2::AlgebraicCuspSemicircle(fragment)
                if fragment.semicircle().uses_selected_radial_frame() =>
            {
                selected_radius
                    .is_none_or(|radius| fragment.semicircle().radial_distance().abs() == *radius)
                    .then_some(fragment)
            }
            _ => None,
        })
        .expect("the fillet retains the requested selected-radial circle");
    let pair_circle = pair_fragment.semicircle();
    let parameter_bounds =
        |parameter: &crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2,
         refinement_steps| {
            let bracket = retained_corner_decision(
                parameter
                    .parameter_bracket(refinement_steps, policy)
                    .expect("the pair-native parameter refines exactly"),
                CurveOperation2::Boolean,
            )
            .unwrap();
            match bracket {
                crate::bezier_offset::BezierAlgebraicCuspSemicircleParameterBracket2::Exact(
                    parameter,
                ) => (parameter.clone(), parameter),
                crate::bezier_offset::BezierAlgebraicCuspSemicircleParameterBracket2::Interval(
                    interval,
                ) => (interval.start().clone(), interval.end().clone()),
            }
        };
    let interior_window = [8_usize, 16, 32, 64, 128]
        .into_iter()
        .find_map(|refinement_steps| {
            let (_, start_upper) =
                parameter_bounds(pair_fragment.start_parameter(), refinement_steps);
            let (end_lower, _) = parameter_bounds(pair_fragment.end_parameter(), refinement_steps);
            (compare_reals(&start_upper, &end_lower, &CurveContext::STRICT) == Some(Ordering::Less))
                .then_some((start_upper, end_lower))
        })
        .expect("the pair-native fragment has a separated exact interior");
    let third = Real::from(3_i8);
    let first_parameter =
        ((Real::from(2_i8) * &interior_window.0 + &interior_window.1) / &third).unwrap();
    let second_parameter =
        ((&interior_window.0 + Real::from(2_i8) * &interior_window.1) / third).unwrap();
    let point_at = |parameter: &Real| {
        retained_corner_decision(
            pair_circle
                .point_evidence_at(parameter, policy)
                .expect("an interior pair-native point remains exact"),
            CurveOperation2::Boolean,
        )
        .unwrap()
    };
    let first_point = point_at(&first_parameter);
    let second_point = point_at(&second_parameter);
    let crossing_axis = [8_usize, 16, 32, 64, 128]
        .into_iter()
        .find_map(|refinement_steps| {
            let first = retained_corner_decision(
                crate::bezier_offset::algebraic_chord_endpoint_bounds_refined(
                    &first_point,
                    refinement_steps,
                    policy,
                ),
                CurveOperation2::Boolean,
            )
            .unwrap();
            let second = retained_corner_decision(
                crate::bezier_offset::algebraic_chord_endpoint_bounds_refined(
                    &second_point,
                    refinement_steps,
                    policy,
                ),
                CurveOperation2::Boolean,
            )
            .unwrap();
            let separated_coordinate =
                |first_upper: &Real,
                 first_lower: &Real,
                 second_upper: &Real,
                 second_lower: &Real| {
                    if compare_reals(first_upper, second_lower, &CurveContext::STRICT)
                        == Some(Ordering::Less)
                    {
                        Some(((first_upper + second_lower) / Real::from(2_i8)).unwrap())
                    } else if compare_reals(second_upper, first_lower, &CurveContext::STRICT)
                        == Some(Ordering::Less)
                    {
                        Some(((second_upper + first_lower) / Real::from(2_i8)).unwrap())
                    } else {
                        None
                    }
                };
            separated_coordinate(
                first.max().x(),
                first.min().x(),
                second.max().x(),
                second.min().x(),
            )
            .map(|coordinate| (true, coordinate))
            .or_else(|| {
                separated_coordinate(
                    first.max().y(),
                    first.min().y(),
                    second.max().y(),
                    second.min().y(),
                )
                .map(|coordinate| (false, coordinate))
            })
        })
        .expect("two distinct interior circle points separate on one exact axis");
    let center = retained_corner_decision(
        pair_circle
            .center_point_evidence(policy)
            .expect("the pair-native center remains exact"),
        CurveOperation2::Boolean,
    )
    .unwrap();
    let bounds = retained_corner_decision(
        crate::bezier_offset::algebraic_chord_endpoint_bounds_refined(&center, 8, policy),
        CurveOperation2::Boolean,
    )
    .unwrap();
    let two = Real::from(2_i8);
    let margin = pair_circle.radial_distance().abs() * &two + Real::one();
    let left = bounds.min().x() - &margin;
    let right = bounds.max().x() + &margin;
    let bottom = bounds.min().y() - &margin;
    let top = bounds.max().y() + &margin;
    let line = |start, end| BezierSplitFragment2::Materialized {
        start: BezierParameter2::Exact(Real::zero()),
        end: BezierParameter2::Exact(Real::one()),
        curve: BezierSubcurve2::Quadratic(
            QuadraticBezier2::from_line_segment(LineSeg2::try_new(start, end).unwrap()).unwrap(),
        ),
    };
    let vertices = if crossing_axis.0 {
        [
            Point2::new(crossing_axis.1.clone(), top.clone()),
            Point2::new(crossing_axis.1, bottom.clone()),
            Point2::new(right.clone(), bottom),
            Point2::new(right, top),
        ]
    } else {
        [
            Point2::new(left.clone(), crossing_axis.1.clone()),
            Point2::new(right.clone(), crossing_axis.1),
            Point2::new(right, top.clone()),
            Point2::new(left, top),
        ]
    };
    let crossing_source = if curved_crossing {
        let half = q(1, 2);
        let bend = (pair_circle.radial_distance().abs() / Real::from(1000_i16)).unwrap();
        let midpoint = Point2::new(
            (vertices[0].x() + vertices[1].x()) * &half,
            (vertices[0].y() + vertices[1].y()) * half,
        );
        let control = if crossing_axis.0 {
            midpoint.translated(bend, Real::zero())
        } else {
            midpoint.translated(Real::zero(), bend)
        };
        QuadraticBezier2::new(vertices[0].clone(), control, vertices[1].clone())
    } else {
        QuadraticBezier2::from_line_segment(
            LineSeg2::try_new(vertices[0].clone(), vertices[1].clone()).unwrap(),
        )
        .unwrap()
    };
    let crossing = if analytic_bottom {
        let Classification::Decided(crossing) = crate::BezierParallelFragment2::try_new(
            crossing_source.parallel_left(Real::zero()).unwrap(),
            BezierParameterRange2::from_exact(Real::zero(), Real::one()),
            policy,
        )
        .unwrap() else {
            panic!("the retained line cutter has a decided range");
        };
        BezierSplitFragment2::AnalyticParallel(crossing)
    } else {
        BezierSplitFragment2::Materialized {
            start: BezierParameter2::Exact(Real::zero()),
            end: BezierParameter2::Exact(Real::one()),
            curve: BezierSubcurve2::Quadratic(crossing_source),
        }
    };
    CurveRegion2::try_new_with_loop_topology(
        vec![
            CurveRegionBoundaryLoop2::new(
                vec![
                    crossing,
                    line(vertices[1].clone(), vertices[2].clone()),
                    line(vertices[2].clone(), vertices[3].clone()),
                    line(vertices[3].clone(), vertices[0].clone()),
                ],
                policy,
            )
            .expect("the crossing cutter closes exactly"),
        ],
        vec![CurveRegionLoopRole::Material],
        vec![FillRule::NonZero],
        vec![CurveBoundaryInteriorSide2::Left],
    )
    .expect("the crossing cutter has authored topology")
}

/// Complete a selected radial semicircle with its complementary half.
/// Use its traversal to assign the material side of the disk.
fn selected_radial_disk(
    semicircle: crate::bezier_offset::BezierAlgebraicCuspSemicircle2,
    policy: &CurveContext,
) -> CurveRegion2 {
    assert!(semicircle.uses_selected_radial_frame());
    let interior_side = if semicircle.is_clockwise() {
        CurveBoundaryInteriorSide2::Right
    } else {
        CurveBoundaryInteriorSide2::Left
    };
    let boundary = CurveRegionBoundaryLoop2::new(
        vec![
            BezierSplitFragment2::AlgebraicCuspSemicircle(
                crate::BezierAlgebraicCuspSemicircleFragment2::full(semicircle.clone(), policy)
                    .unwrap(),
            ),
            BezierSplitFragment2::AlgebraicCuspSemicircle(
                crate::BezierAlgebraicCuspSemicircleFragment2::full(
                    semicircle.complementary_half().unwrap(),
                    policy,
                )
                .unwrap(),
            ),
        ],
        policy,
    )
    .expect("the selected-radial disk closes exactly");
    CurveRegion2::try_new_with_loop_topology(
        vec![boundary],
        vec![CurveRegionLoopRole::Material],
        vec![FillRule::NonZero],
        vec![interior_side],
    )
    .expect("the selected-radial disk has authored topology")
}

/// Close a selected radial half with a diameter joining its retained
/// endpoints. The fixture assigns the material to the left of the walk.
fn selected_radial_cap(
    semicircle: crate::bezier_offset::BezierAlgebraicCuspSemicircle2,
    policy: &CurveContext,
) -> CurveRegion2 {
    assert!(semicircle.uses_selected_radial_frame());
    assert!(
        !semicircle.is_clockwise(),
        "the cap fixture requires material on the left"
    );
    let arc = crate::BezierAlgebraicCuspSemicircleFragment2::full(semicircle, policy).unwrap();
    let Classification::Decided(Some(start)) = arc.endpoint_point_evidence(true, policy).unwrap()
    else {
        panic!("the selected-radial cap start must retain exact point evidence");
    };
    let Classification::Decided(Some(end)) = arc.endpoint_point_evidence(false, policy).unwrap()
    else {
        panic!("the selected-radial cap end must retain exact point evidence");
    };
    let Classification::Decided(chord) =
        crate::bezier_offset::BezierAlgebraicChord2::try_new(end, start, policy).unwrap()
    else {
        panic!("the selected-radial cap diameter must retain an exact chord");
    };
    let boundary = CurveRegionBoundaryLoop2::new(
        vec![
            BezierSplitFragment2::AlgebraicCuspSemicircle(arc),
            BezierSplitFragment2::AlgebraicChord(chord),
        ],
        policy,
    )
    .expect("the selected-radial cap closes exactly");
    CurveRegion2::try_new_with_loop_topology(
        vec![boundary],
        vec![CurveRegionLoopRole::Material],
        vec![FillRule::NonZero],
        vec![CurveBoundaryInteriorSide2::Left],
    )
    .expect("the selected-radial cap has authored topology")
}

/// Close a clockwise cutter down to y = −2. Its upper quadratic runs
/// from (−1, −1) to (2, −1) and rises to −19/20 at the midpoint.
fn recursive_selected_radial_nonlinear_cutter(policy: &CurveContext) -> CurveRegion2 {
    let start = pt!(-1, -1);
    let end = pt!(2, -1);
    let bottom_right = pt!(2, -2);
    let bottom_left = pt!(-1, -2);
    let fragment = |curve| BezierSplitFragment2::Materialized {
        start: BezierParameter2::Exact(Real::zero()),
        end: BezierParameter2::Exact(Real::one()),
        curve: BezierSubcurve2::Quadratic(curve),
    };
    let line = |start, end| {
        fragment(
            QuadraticBezier2::from_line_segment(LineSeg2::try_new(start, end).unwrap()).unwrap(),
        )
    };
    let crossing = fragment(QuadraticBezier2::new(
        start.clone(),
        Point2::new(q(1, 2), -q(9, 10)),
        end.clone(),
    ));
    let boundary = CurveRegionBoundaryLoop2::new(
        vec![
            crossing,
            line(end, bottom_right.clone()),
            line(bottom_right, bottom_left.clone()),
            line(bottom_left, start),
        ],
        policy,
    )
    .expect("the rational nonlinear cutter closes exactly");
    CurveRegion2::try_new_with_loop_topology(
        vec![boundary],
        vec![CurveRegionLoopRole::Material],
        vec![FillRule::NonZero],
        vec![CurveBoundaryInteriorSide2::Right],
    )
    .expect("the rational nonlinear cutter has authored topology")
}

/// Find a join between the requested selected radius and a chord or
/// materialized piece in either order. The cutter fixtures supply the
/// line geometry. Panic if the expected adjacency is absent.
fn selected_radial_linear_corner(region: &CurveRegion2, selected_radius: &Real) -> (usize, usize) {
    let selected_circle = |fragment: &BezierSplitFragment2| {
        matches!(
            fragment,
            BezierSplitFragment2::AlgebraicCuspSemicircle(fragment)
                if fragment.semicircle().uses_selected_radial_frame()
                    && fragment.semicircle().radial_distance().abs() == *selected_radius
        )
    };
    let retained_line = |fragment: &BezierSplitFragment2| {
        matches!(
            fragment,
            BezierSplitFragment2::AlgebraicChord(_) | BezierSplitFragment2::Materialized { .. }
        )
    };
    region
        .boundary_loops()
        .iter()
        .enumerate()
        .find_map(|(loop_index, boundary)| {
            let fragments = boundary.fragments();
            (0..fragments.len()).find_map(|corner| {
                let previous = &fragments[(corner + fragments.len() - 1) % fragments.len()];
                let next = &fragments[corner];
                ((selected_circle(previous) && retained_line(next))
                    || (retained_line(previous) && selected_circle(next)))
                .then_some((loop_index, corner))
            })
        })
        .expect("the clipped region retains the requested selected-radial/line corner")
}

/// Clip across the selected arc and fillet the new line corner at one
/// hundredth of the incoming radius. Return the first candidate retaining
/// that selected radius for another generation. Require certified clipping and filleting.
fn next_selected_radial_boolean_fillet_generation(
    source: &CurveRegion2,
    source_radius: &Real,
    policy: &CurveContext,
) -> (CurveRegion2, Real) {
    let cutter = selected_radial_crossing_cutter(source, Some(source_radius), false, false, policy);
    #[cfg(feature = "dispatch-trace")]
    hyperreal::dispatch_trace::reset();
    let boolean_work = || source.boolean_regions_with_policy(&cutter, policy);
    #[cfg(feature = "dispatch-trace")]
    let booleans = hyperreal::dispatch_trace::with_recording(boolean_work);
    #[cfg(not(feature = "dispatch-trace"))]
    let booleans = boolean_work();
    let booleans = booleans
        .unwrap_or_else(|error| {
            #[cfg(feature = "dispatch-trace")]
            panic!(
                "the recursive selected-radial cutter must publish exact topology: {error:?}; trace={:?}",
                hyperreal::dispatch_trace::take_trace()
            );
            #[cfg(not(feature = "dispatch-trace"))]
            panic!("the recursive selected-radial cutter must publish exact topology: {error:?}");
        });
    assert_eq!(booleans.certainty, CurveCertainty::Certified);
    let clipped = booleans.value.intersection();
    let (loop_index, corner) = selected_radial_linear_corner(clipped, source_radius);
    let radius = (source_radius / Real::from(100_i16)).unwrap();
    let result = clipped
        .fillet_loop_vertex_with_policy(
            loop_index,
            corner,
            &crate::CurveFillet2::new(radius.clone()),
            CurveCornerMode2::TrimOnly,
            policy,
        )
        .expect("the recursive selected-radial/line corner must fillet exactly");
    assert_eq!(result.certainty, CurveCertainty::Certified);
    let candidates = {
        let solutions = result.value;
        let candidates = solutions.into_solutions();
        assert!(
            !candidates.is_empty(),
            "expected at least one isolated fillet"
        );
        candidates
    };
    let candidate = candidates
        .into_iter()
        .find(|candidate| {
            candidate
                .boundary_loops()
                .iter()
                .flat_map(|boundary| boundary.fragments())
                .any(|fragment| match fragment {
                    BezierSplitFragment2::AlgebraicCuspSemicircle(fragment)
                        if fragment.semicircle().uses_selected_radial_frame() =>
                    {
                        fragment.semicircle().radial_distance().abs() == radius
                    }
                    _ => false,
                })
        })
        .expect("the recursive fillet retains its selected-radial circle");
    (candidate, radius)
}

/// Start from the independent pair fillet and clip and fillet twice more.
/// Return the last region and radius for the next offset.
fn fourth_selected_radial_boolean_fillet_generation(policy: &CurveContext) -> (CurveRegion2, Real) {
    let source = independent_pair_native_fillet(policy, false);
    let source_radius = pair_radial_corner(&source).1;
    let (third_generation, third_radius) =
        next_selected_radial_boolean_fillet_generation(&source, &source_radius, policy);
    next_selected_radial_boolean_fillet_generation(&third_generation, &third_radius, policy)
}

/// Assemble bevel offsets before regularization using each loop's filled
/// side. Count joins of selected circular and chord tangents, checking
/// cross-sign antisymmetry and symmetric opposition for collinear pairs.
fn exact_raw_bevel_offset_loops(
    source: &CurveRegion2,
    distance: &Real,
    policy: &CurveContext,
) -> (Vec<CurveRegionBoundaryLoop2>, usize) {
    let filled_sides = match source
        .filled_side_is_left_raw(policy)
        .expect("the recursive filled sides remain exact")
    {
        Classification::Decided(sides) => sides,
        Classification::Uncertain(reason) => {
            panic!("the recursive filled sides must decide: {reason:?}")
        }
    };
    let mut offset_loops = Vec::with_capacity(source.boundary_loops().len());
    let mut mixed_tangent_joins = 0;
    for (loop_index, boundary) in source.boundary_loops().iter().enumerate() {
        let signed_left_distance = if filled_sides[loop_index] {
            -distance.clone()
        } else {
            distance.clone()
        };
        let spans = match exact_offset_span_runs_from_boundary_loop(
            boundary,
            &signed_left_distance,
            policy,
        )
        .expect("the recursive offset spans remain valid")
        {
            Classification::Decided(spans) => {
                spans.into_iter().map(|(span, _)| span).collect::<Vec<_>>()
            }
            Classification::Uncertain(reason) => panic!(
                "the recursive offset spans must decide: loop={loop_index}, reason={reason:?}"
            ),
        };
        let mut fragments = Vec::new();
        for span_index in 0..spans.len() {
            fragments.extend(spans[span_index].fragments.iter().cloned());
            let next_index = (span_index + 1) % spans.len();
            if let Some((first, second)) = spans[span_index]
                .end_tangent
                .as_ref()
                .zip(spans[next_index].start_tangent.as_ref())
                && matches!(
                    (first, second),
                    (
                        CurveTangent2::SelectedCircularEndpoint { .. },
                        CurveTangent2::ChordContact { .. }
                    ) | (
                        CurveTangent2::ChordContact { .. },
                        CurveTangent2::SelectedCircularEndpoint { .. }
                    )
                )
            {
                mixed_tangent_joins += 1;
                let Classification::Decided(forward) =
                    curve_tangent_cross_sign(first, second, policy)
                else {
                    panic!(
                        "the mixed circular tangent cross must decide: loop={loop_index}, span={span_index}"
                    );
                };
                let Classification::Decided(reverse) =
                    curve_tangent_cross_sign(second, first, policy)
                else {
                    panic!(
                        "the reversed mixed circular tangent cross must decide: loop={loop_index}, span={span_index}"
                    );
                };
                assert_eq!(reverse, exact_sign_reverse(forward));
                if forward == RealSign::Zero {
                    let opposite = curve_tangents_are_opposite(first, second, policy);
                    assert!(matches!(opposite, Classification::Decided(_)));
                    assert_eq!(opposite, curve_tangents_are_opposite(second, first, policy),);
                }
            }
            match append_exact_offset_join(
                &mut fragments,
                &spans[span_index],
                &spans[next_index],
                &signed_left_distance,
                &OffsetCornerStyle2::Bevel,
                policy,
            )
            .expect("the recursive offset join remains valid")
            {
                Classification::Decided(()) => {}
                Classification::Uncertain(reason) => panic!(
                    "the recursive offset join must decide: loop={loop_index}, span={span_index}, reason={reason:?}"
                ),
            }
        }
        offset_loops.push(
            CurveRegionBoundaryLoop2::try_new_from_certified_connected_chain(
                fragments, None, policy,
            )
            .expect("the recursive offset chain closes exactly"),
        );
    }
    (offset_loops, mixed_tangent_joins)
}

/// Carry nested radial fillets through a fourth generation, offsets and a chamfer.
/// Verify adjacent tangencies, mixed joins, retained trim evidence and Boolean reuse.
#[test]
fn recursively_nested_selected_radial_operations_remain_exact() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (fourth_generation, fourth_radius) =
            fourth_selected_radial_boolean_fillet_generation(&policy);
        let replay = fourth_generation
            .boolean_regions_with_policy(&selected_fillet_disjoint_square(&policy), &policy)
            .expect("the fourth-generation fillet re-enters the Boolean kernel");
        assert_eq!(replay.certainty, CurveCertainty::Certified);
        assert!(replay.value.intersection().is_empty());
        assert_eq!(replay.value.union().boundary_loops().len(), 2);

        let offset_distance = (fourth_radius.clone() / Real::from(20_i8)).unwrap();
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::reset();
        let assembly_work =
            || exact_raw_bevel_offset_loops(&fourth_generation, &offset_distance, &policy);
        #[cfg(feature = "dispatch-trace")]
        let (offset_loops, mixed_tangent_joins) =
            hyperreal::dispatch_trace::with_recording(assembly_work);
        #[cfg(not(feature = "dispatch-trace"))]
        let (offset_loops, mixed_tangent_joins) = assembly_work();
        #[cfg(feature = "dispatch-trace")]
        let trace = hyperreal::dispatch_trace::take_trace();
        assert_eq!(offset_loops.len(), fourth_generation.boundary_loops().len());
        assert!(mixed_tangent_joins > 0);
        #[cfg(feature = "dispatch-trace")]
        assert!(
            trace.path_count(
                "hypercurve",
                "curve-region-exact-offset-tangent-cross",
                "selected-circle-chord-contact",
            ) > 0,
            "the recursive offset must use its retained circular tangent chords: {trace:?}",
        );
        #[cfg(feature = "dispatch-trace")]
        assert!(
            trace.path_count(
                "hypercurve",
                "curve-region-exact-offset-selected-circle-pair-tangent",
                "retained-pair",
            ) > 0,
            "the recursive offset must replay retained pair provenance before chord refinement: {trace:?}",
        );

        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::reset();
        let adjacency_work = || {
            let mut adjacent_cusp_pairs = 0_usize;
            let mut retained_tangent_pairs = 0_usize;
            for boundary in &offset_loops {
                let fragments = boundary.fragments();
                for index in 0..fragments.len() {
                    let next = (index + 1) % fragments.len();
                    let (
                        BezierSplitFragment2::AlgebraicCuspSemicircle(first),
                        BezierSplitFragment2::AlgebraicCuspSemicircle(second),
                    ) = (&fragments[index], &fragments[next])
                    else {
                        continue;
                    };
                    adjacent_cusp_pairs += 1;
                    if matches!(
                        first
                            .unique_shared_tangent_endpoint_contact(second, &policy)
                            .expect("adjacent recursive endpoint tangency remains valid"),
                        Classification::Decided(Some(_)),
                    ) {
                        retained_tangent_pairs += 1;
                        continue;
                    }
                    let pair = first
                        .semicircle()
                        .pair_intersections(second.semicircle(), &policy)
                        .expect("adjacent recursive offset circles remain valid");
                    assert!(
                        matches!(pair, Classification::Decided(_)),
                        "policy {policy:?}, boundary pair {index}->{next}: {pair:?}",
                    );
                }
            }
            (adjacent_cusp_pairs, retained_tangent_pairs)
        };
        #[cfg(feature = "dispatch-trace")]
        let (adjacent_cusp_pairs, retained_tangent_pairs) =
            hyperreal::dispatch_trace::with_recording(adjacency_work);
        #[cfg(not(feature = "dispatch-trace"))]
        let (adjacent_cusp_pairs, retained_tangent_pairs) = adjacency_work();
        assert!(adjacent_cusp_pairs > 0);
        assert!(retained_tangent_pairs > 0);
        #[cfg(feature = "dispatch-trace")]
        let adjacent_pair_trace = hyperreal::dispatch_trace::take_trace();
        #[cfg(feature = "dispatch-trace")]
        assert!(
            adjacent_pair_trace.path_count(
                "hypercurve",
                "algebraic-circle-pair-kernel",
                "retained-pair-endpoint-tangent",
            ) > 0,
            "the fourth-generation offset must replay its retained adjacent circle tangency: {adjacent_pair_trace:?}",
        );

        let (loop_index, corner) =
            selected_radial_linear_corner(&fourth_generation, &fourth_radius);
        let setback = (fourth_radius / Real::from(10_i8)).unwrap();
        assert_eq!(real_sign(&setback, &policy), Some(RealSign::Positive));
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::reset();
        let chamfer_work = || {
            fourth_generation.chamfer_loop_vertex_by_setbacks_with_policy(
                loop_index,
                corner,
                setback.clone(),
                setback.clone(),
                CurveCornerMode2::TrimOnly,
                &policy,
            )
        };
        #[cfg(feature = "dispatch-trace")]
        let chamfer = hyperreal::dispatch_trace::with_recording(chamfer_work);
        #[cfg(not(feature = "dispatch-trace"))]
        let chamfer = chamfer_work();
        #[cfg(feature = "dispatch-trace")]
        let chamfer_trace = hyperreal::dispatch_trace::take_trace();
        let chamfer = chamfer.unwrap_or_else(|error| {
            #[cfg(feature = "dispatch-trace")]
            panic!(
                "the fourth-generation retained corner chamfers exactly: {error:?}; {chamfer_trace:?}"
            );
            #[cfg(not(feature = "dispatch-trace"))]
            panic!("the fourth-generation retained corner chamfers exactly: {error:?}");
        });
        #[cfg(feature = "dispatch-trace")]
        assert!(
            chamfer_trace.path_count(
                "hypercurve",
                "selected-circle-chamfer-chart",
                "inward-fragment",
            ) > 0,
            "the recursive chamfer must retain its current semicircle chart: {chamfer_trace:?}",
        );
        #[cfg(feature = "dispatch-trace")]
        assert!(
            chamfer_trace.path_count(
                "hypercurve",
                "selected-circle-chamfer-trim-domain",
                "endpoint-chord-distance",
            ) > 0,
            "the recursive chamfer must certify its trim domain by endpoint chord distance: {chamfer_trace:?}",
        );
        assert_eq!(chamfer.certainty, CurveCertainty::Certified);
        for_each_corner_region(corner_regions(&chamfer.value), |chamfered| {
            let replay = chamfered
                .boolean_regions_with_policy(&selected_fillet_disjoint_square(&policy), &policy)
                .expect("the fourth-generation chamfer re-enters the Boolean kernel");
            assert_eq!(replay.certainty, CurveCertainty::Certified);
            assert!(replay.value.intersection().is_empty());
        });
    }
}

/// Intersect the recursive disk with a quadratic cutter. Check complete
/// contacts and nonempty clipped and remaining material under both policies.
#[test]
fn recursive_selected_radial_crosses_a_nonlinear_quadratic() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let recursive = crate::bezier_offset::recursively_line_contact_radial_half(&policy);
        let recursive_radius = recursive.radial_distance().abs();
        let recursive_disk = selected_radial_disk(recursive, &policy);
        assert_eq!(recursive_radius, q(1, 4));
        let cutter = recursive_selected_radial_nonlinear_cutter(&policy);
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::reset();
        let intersection_work =
            || recursive_disk.intersect_boundaries_with_policy(&cutter, &policy);
        #[cfg(feature = "dispatch-trace")]
        let intersections = hyperreal::dispatch_trace::with_recording(intersection_work);
        #[cfg(not(feature = "dispatch-trace"))]
        let intersections = intersection_work();
        #[cfg(feature = "dispatch-trace")]
        let trace = hyperreal::dispatch_trace::take_trace();
        let intersections = intersections.unwrap_or_else(|error| {
            #[cfg(feature = "dispatch-trace")]
            panic!(
                "the recursive selected-radial/nonlinear crossing must decide: policy={policy:?}, error={error:?}, trace={trace:?}"
            );
            #[cfg(not(feature = "dispatch-trace"))]
            panic!(
                "the recursive selected-radial/nonlinear crossing must decide: policy={policy:?}, error={error:?}"
            );
        });
        #[cfg(feature = "dispatch-trace")]
        assert!(
            trace.path_count(
                "hypercurve",
                "algebraic-circle-rational-kernel",
                "recursive-quadratic",
            ) > 0,
            "the deep selected-radial crossing must stay in the recursive projective rational kernel: {trace:?}",
        );
        #[cfg(feature = "dispatch-trace")]
        assert!(
            trace.path_count(
                "hypercurve",
                "recursive-polynomial-roots",
                "local-bernstein",
            ) > 0,
            "the deep selected-radial crossing must isolate its target roots in the retained coefficient field: {trace:?}",
        );
        #[cfg(feature = "dispatch-trace")]
        assert_eq!(
            trace.path_count(
                "hypercurve",
                "recursive-polynomial-roots",
                "projected-replay",
            ),
            0,
            "the transverse recursive quartic must not construct a dense global norm: {trace:?}",
        );
        #[cfg(feature = "dispatch-trace")]
        assert_eq!(
            trace.path_count(
                "hypercurve",
                "algebraic-circle-rational-kernel",
                "represented",
            ),
            0,
            "the deep selected-radial crossing must not materialize a represented Cartesian frame: {trace:?}",
        );
        assert_eq!(intersections.certainty, CurveCertainty::Certified);
        assert!(
            intersections.value.is_complete(),
            "the recursive nonlinear crossing must retain complete intersection evidence: policy={policy:?}, blockers={:?}",
            intersections.value.blockers(),
        );
        assert!(!intersections.value.contacts().is_empty());
        let booleans = recursive_disk
            .boolean_regions_with_policy(&cutter, &policy)
            .unwrap_or_else(|error| {
                panic!(
                    "the recursive selected-radial/nonlinear crossing must publish Boolean topology: policy={policy:?}, error={error:?}"
                )
            });
        assert_eq!(booleans.certainty, CurveCertainty::Certified);
        assert!(!booleans.value.intersection().is_empty());
        assert!(!booleans.value.difference().is_empty());
    }
}

/// Exercise the retained diameter in the recursive projective kernel.
/// Require certified contacts, intersection and remaining cap material.
#[test]
fn recursive_selected_radial_cap_crosses_a_nonlinear_quadratic() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let recursive = crate::bezier_offset::recursively_line_contact_radial_half(&policy);
        let recursive_cap = selected_radial_cap(recursive, &policy);
        let cutter = recursive_selected_radial_nonlinear_cutter(&policy);
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::reset();
        let intersection_work = || recursive_cap.intersect_boundaries_with_policy(&cutter, &policy);
        #[cfg(feature = "dispatch-trace")]
        let intersections = hyperreal::dispatch_trace::with_recording(intersection_work);
        #[cfg(not(feature = "dispatch-trace"))]
        let intersections = intersection_work();
        #[cfg(feature = "dispatch-trace")]
        let trace = hyperreal::dispatch_trace::take_trace();
        let intersections = intersections.unwrap_or_else(|error| {
            #[cfg(feature = "dispatch-trace")]
            panic!(
                "the recursive selected-radial cap/nonlinear crossing must decide: policy={policy:?}, error={error:?}, trace={trace:?}"
            );
            #[cfg(not(feature = "dispatch-trace"))]
            panic!(
                "the recursive selected-radial cap/nonlinear crossing must decide: policy={policy:?}, error={error:?}"
            );
        });
        #[cfg(feature = "dispatch-trace")]
        assert!(
            trace.path_count(
                "hypercurve",
                "algebraic-chord-rational-kernel",
                "recursive-projective",
            ) > 0,
            "the recursive cap diameter must use the shared projective rational kernel: {trace:?}",
        );
        assert_eq!(intersections.certainty, CurveCertainty::Certified);
        assert!(
            intersections.value.is_complete(),
            "the recursive cap crossing must retain complete intersection evidence: policy={policy:?}, blockers={:?}",
            intersections.value.blockers(),
        );
        assert!(!intersections.value.contacts().is_empty());
        let booleans = recursive_cap
            .boolean_regions_with_policy(&cutter, &policy)
            .unwrap_or_else(|error| {
                panic!(
                    "the recursive selected-radial cap/nonlinear crossing must publish Boolean topology: policy={policy:?}, error={error:?}"
                )
            });
        assert_eq!(booleans.certainty, CurveCertainty::Certified);
        assert!(!booleans.value.intersection().is_empty());
        assert!(!booleans.value.difference().is_empty());
    }
}

/// Extend a recursive radial chamfer, then chamfer and fillet again at a mapped
/// endpoint. Trace the endpoint order, tangent map and unit bounds used during replay.
#[test]
fn recursive_selected_radial_projective_chamfer_reenters_corner_kernel() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = independent_pair_native_fillet(&policy, false);
        let source_radius = pair_radial_corner(&source).1;
        let (third_generation, third_radius) =
            next_selected_radial_boolean_fillet_generation(&source, &source_radius, &policy);
        let (loop_index, corner) = selected_radial_linear_corner(&third_generation, &third_radius);
        let edit_radius = (third_radius / Real::from(10_i8)).unwrap();

        let trim_chamfer = third_generation
            .chamfer_loop_vertex_by_setbacks_with_policy(
                loop_index,
                corner,
                edit_radius.clone(),
                edit_radius.clone(),
                CurveCornerMode2::TrimOnly,
                &policy,
            )
            .expect("the recursive selected-radial/line trim chamfer remains exact");
        let extended_chamfer = third_generation
            .chamfer_loop_vertex_by_setbacks_with_policy(
                loop_index,
                corner,
                edit_radius.clone(),
                edit_radius.clone(),
                CurveCornerMode2::TrimOrExtend,
                &policy,
            )
            .unwrap_or_else(|error| {
                panic!(
                    "the recursive selected-radial/line chamfer must extend exactly: policy={policy:?}, error={error:?}"
                )
            });
        assert_eq!(trim_chamfer.certainty, CurveCertainty::Certified);
        assert_eq!(extended_chamfer.certainty, CurveCertainty::Certified);
        assert!(
            extended_chamfer.value.candidate_count() > trim_chamfer.value.candidate_count(),
            "the incident carrier rays must contribute an exterior chamfer: trim={}, extended={}",
            trim_chamfer.value.candidate_count(),
            extended_chamfer.value.candidate_count(),
        );

        let candidates = match extended_chamfer.value {
            CurveCornerSolutions2::Unique(candidate) => vec![candidate],
            CurveCornerSolutions2::Multiple(candidates) => candidates,
            CurveCornerSolutions2::NoSolution(reason) => {
                panic!("the projective chamfer must have a solution: {reason:?}")
            }
        };
        let chamfer_parameter =
            |parameter: &crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2| {
                matches!(
                    parameter,
                    crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2::Mapped(data)
                        if matches!(
                            data.as_ref(),
                            crate::bezier_offset::BezierAlgebraicCuspSemicircleMappedParameterData2::Chamfer { .. }
                        )
                )
            };
        let mut reentered = false;
        for candidate in candidates {
            let nested_corner =
                candidate
                    .boundary_loops()
                    .iter()
                    .enumerate()
                    .find_map(|(loop_index, boundary)| {
                        let fragments = boundary.fragments();
                        (0..fragments.len()).find_map(|corner| {
                            let previous =
                                &fragments[(corner + fragments.len() - 1) % fragments.len()];
                            let next = &fragments[corner];
                            let mapped_circle = match previous {
                                BezierSplitFragment2::AlgebraicCuspSemicircle(fragment) => {
                                    chamfer_parameter(fragment.endpoint_parameter(false))
                                }
                                _ => false,
                            } || match next {
                                BezierSplitFragment2::AlgebraicCuspSemicircle(fragment) => {
                                    chamfer_parameter(fragment.endpoint_parameter(true))
                                }
                                _ => false,
                            };
                            mapped_circle.then_some((loop_index, corner))
                        })
                    });
            let Some((nested_loop, nested_corner)) = nested_corner else {
                continue;
            };
            let nested_setback = (&edit_radius / Real::from(4_i8)).unwrap();
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::reset();
            let nested_chamfer_work = || {
                candidate.chamfer_loop_vertex_by_setbacks_with_policy(
                    nested_loop,
                    nested_corner,
                    nested_setback.clone(),
                    nested_setback,
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
            };
            #[cfg(feature = "dispatch-trace")]
            let nested = hyperreal::dispatch_trace::with_recording(nested_chamfer_work);
            #[cfg(not(feature = "dispatch-trace"))]
            let nested = nested_chamfer_work();
            #[cfg(feature = "dispatch-trace")]
            let nested_chamfer_trace = hyperreal::dispatch_trace::take_trace();
            let nested = nested.unwrap_or_else(|error| {
                panic!(
                    "the recursively mapped projective chamfer endpoint must re-enter the corner kernel: policy={policy:?}, error={error:?}"
                )
            });
            assert_eq!(nested.certainty, CurveCertainty::Certified);
            assert!(nested.value.candidate_count() > 0);
            #[cfg(feature = "dispatch-trace")]
            assert!(
                nested_chamfer_trace.path_count(
                    "hypercurve",
                    "recursive-projective-axis-order",
                    "interval-separated",
                ) > 0
                    || nested_chamfer_trace.path_count(
                        "hypercurve",
                        "algebraic-chord-point-axis-order",
                        "interval-separated",
                    ) > 0,
                "the nested chamfer must order its transported endpoint in a retained recursive chart: {nested_chamfer_trace:?}",
            );
            let nested_fillet_radius = (&edit_radius / Real::from(16_i8)).unwrap();
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::reset();
            let nested_fillet_work = || {
                candidate.fillet_loop_vertex_with_policy(
                    nested_loop,
                    nested_corner,
                    &crate::CurveFillet2::new(nested_fillet_radius),
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
            };
            #[cfg(feature = "dispatch-trace")]
            let nested_fillet = hyperreal::dispatch_trace::with_recording(nested_fillet_work);
            #[cfg(not(feature = "dispatch-trace"))]
            let nested_fillet = nested_fillet_work();
            #[cfg(feature = "dispatch-trace")]
            let nested_fillet_trace = hyperreal::dispatch_trace::take_trace();
            let nested_fillet = nested_fillet.unwrap_or_else(|error| {
                panic!(
                    "the recursively mapped projective chamfer endpoint must fillet exactly: policy={policy:?}, error={error:?}"
                )
            });
            assert_eq!(nested_fillet.certainty, CurveCertainty::Certified);
            assert!(!nested_fillet.value.solutions().is_empty());
            #[cfg(feature = "dispatch-trace")]
            assert!(
                nested_fillet_trace.path_count(
                    "hypercurve",
                    "algebraic-circle-chord-tangent-dot",
                    "retained-contact-map",
                ) > 0,
                "the nested fillet must replay the retained circle/chord tangent dot: {nested_fillet_trace:?}",
            );
            #[cfg(feature = "dispatch-trace")]
            assert!(
                nested_fillet_trace.path_count(
                    "hypercurve",
                    "recursive-projective-parameter",
                    "certified-unit-bounds",
                ) > 0,
                "the finite recursive contact must reuse its constructed unit bounds: {nested_fillet_trace:?}",
            );
            reentered = true;
            break;
        }
        assert!(
            reentered,
            "one exterior recursive chamfer must retain its mapped circle endpoint"
        );
    }
}

/// Offset the fourth radial generation by one twentieth of its radius under the preview
/// policy. Require a decision for every nonadjacent pair of circular fragments.
#[test]
fn fourth_selected_radial_approximate_nonadjacent_circle_pairs_decide() {
    let policy = CurveContext::APPROXIMATE_512;
    let (fourth_generation, fourth_radius) =
        fourth_selected_radial_boolean_fillet_generation(&policy);
    let distance = (fourth_radius / Real::from(20_i8)).unwrap();
    let (offset_loops, _) = exact_raw_bevel_offset_loops(&fourth_generation, &distance, &policy);
    let mut circles = Vec::new();
    for (loop_index, boundary) in offset_loops.iter().enumerate() {
        for (fragment_index, fragment) in boundary.fragments().iter().enumerate() {
            if let BezierSplitFragment2::AlgebraicCuspSemicircle(circle) = fragment {
                circles.push((
                    loop_index,
                    fragment_index,
                    boundary.fragments().len(),
                    circle,
                ));
            }
        }
    }
    let mut nonadjacent_pairs = 0_usize;
    for first_index in 0..circles.len() {
        for second_index in (first_index + 1)..circles.len() {
            let (first_loop, first_fragment, first_count, first) = circles[first_index];
            let (second_loop, second_fragment, second_count, second) = circles[second_index];
            let adjacent = first_loop == second_loop
                && first_count == second_count
                && ((first_fragment + 1) % first_count == second_fragment
                    || (second_fragment + 1) % second_count == first_fragment);
            if adjacent {
                continue;
            }
            nonadjacent_pairs += 1;
            if matches!(
                first
                    .unique_shared_tangent_endpoint_contact(second, &policy)
                    .expect("a retained nonadjacent tangent remains valid"),
                Classification::Decided(Some(_)),
            ) {
                continue;
            }
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::reset();
            let pair_work = || {
                first
                    .semicircle()
                    .pair_intersections(second.semicircle(), &policy)
                    .expect("a nonadjacent recursive circle pair remains valid")
            };
            #[cfg(feature = "dispatch-trace")]
            let result = hyperreal::dispatch_trace::with_recording(pair_work);
            #[cfg(not(feature = "dispatch-trace"))]
            let result = pair_work();
            #[cfg(feature = "dispatch-trace")]
            let pair_trace = hyperreal::dispatch_trace::take_trace()
                .dispatch
                .into_iter()
                .filter(|entry| entry.layer == "hypercurve")
                .collect::<Vec<_>>();
            #[cfg(not(feature = "dispatch-trace"))]
            let pair_trace: Vec<()> = Vec::new();
            assert!(
                matches!(result, Classification::Decided(_)),
                "nonadjacent recursive circle pair ({first_loop},{first_fragment})/({second_loop},{second_fragment}) must decide: {result:?}; frames selected=({}, {}), chord=({}, {}), parallel=({}, {}); trace={pair_trace:?}",
                first.semicircle().uses_selected_radial_frame(),
                second.semicircle().uses_selected_radial_frame(),
                first.semicircle().uses_selected_chord_normal_frame(),
                second.semicircle().uses_selected_chord_normal_frame(),
                first.semicircle().uses_selected_parallel_normal_frame(),
                second.semicircle().uses_selected_parallel_normal_frame(),
            );
        }
    }
    assert!(nonadjacent_pairs > 0);
}

/// Bevel-offset the fourth-generation boundary by one twentieth of its
/// latest fillet radius. Require a certified, nonempty regularization.
fn assert_fourth_selected_radial_public_offset_regularizes(policy: CurveContext) {
    let (fourth_generation, fourth_radius) =
        fourth_selected_radial_boolean_fillet_generation(&policy);
    let distance = (fourth_radius / Real::from(20_i8)).unwrap();
    #[cfg(feature = "dispatch-trace")]
    hyperreal::dispatch_trace::reset();
    let offset_work =
        || fourth_generation.offset_with_policy(distance, &OffsetCornerStyle2::Bevel, &policy);
    #[cfg(feature = "dispatch-trace")]
    let offset = hyperreal::dispatch_trace::with_recording(offset_work);
    #[cfg(not(feature = "dispatch-trace"))]
    let offset = offset_work();
    #[cfg(feature = "dispatch-trace")]
    let trace = hyperreal::dispatch_trace::take_trace();
    let offset = offset.unwrap_or_else(|error| {
        #[cfg(feature = "dispatch-trace")]
        {
            let hypercurve_trace = trace
                .dispatch
                .iter()
                .filter(|entry| entry.layer == "hypercurve")
                .collect::<Vec<_>>();
            panic!(
                "the fourth-generation public offset must regularize exactly: {error:?}; hypercurve trace: {hypercurve_trace:?}"
            );
        }
        #[cfg(not(feature = "dispatch-trace"))]
        panic!("the fourth-generation public offset must regularize exactly: {error:?}");
    });
    assert_eq!(offset.certainty, CurveCertainty::Certified);
    assert!(!offset.value.is_empty());
}

/// Require strict regularization after two further rounds of clipping and filleting.
#[test]
fn recursively_nested_selected_radial_public_offset_regularizes_strict() {
    assert_fourth_selected_radial_public_offset_regularizes(CurveContext::STRICT);
}

/// Permit the terminal policy and verify that this nested offset still finishes certified.
#[test]
fn recursively_nested_selected_radial_public_offset_regularizes_approximate_512() {
    assert_fourth_selected_radial_public_offset_regularizes(CurveContext::APPROXIMATE_512);
}

/// For both traversals and cutter representations, require complete pair evidence
/// and a certified Boolean batch with material both inside and outside the cutter.
#[test]
fn independent_pair_native_fillet_crosses_a_boolean_cutter() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let filleted = independent_pair_native_fillet(&policy, reversed);
            for analytic_bottom in [false, true] {
                let cutter = pair_native_crossing_cutter(&filleted, analytic_bottom, &policy);
                let evidence = filleted
                    .intersect_boundaries_with_policy(&cutter, &policy)
                    .expect("the crossing carrier pairs return retained evidence");
                assert!(
                    evidence.value.is_complete(),
                    "the crossing carrier pairs must complete: policy={policy:?}, reversed={reversed}, analytic_bottom={analytic_bottom}, blockers={:?}",
                    evidence.value.blockers()
                );
                let booleans = filleted
                    .boolean_regions_with_policy(&cutter, &policy)
                    .unwrap_or_else(|error| {
                        panic!(
                            "the pair-native fillet must cross the Boolean cutter: policy={policy:?}, reversed={reversed}, analytic_bottom={analytic_bottom}, error={error:?}"
                        )
                    });
                assert_eq!(booleans.certainty, CurveCertainty::Certified);
                assert!(!booleans.value.intersection().is_empty());
                assert!(!booleans.value.difference().is_empty());
            }
        }
    }
}

/// Find the selected circle in the clipped boundary and offset by 1/200 of
/// its radius. The forward trace must use a face or connectivity certificate
/// and avoid rebuilding tangent order. Both traversals must stay certified.
fn assert_pair_native_boolean_boundary_offsets_exactly(policy: CurveContext, reversed: bool) {
    let pair_native = independent_pair_native_fillet(&policy, reversed);
    let cutter = pair_native_crossing_cutter(&pair_native, false, &policy);
    let booleans = pair_native
        .boolean_regions_with_policy(&cutter, &policy)
        .expect("the pair-native cutter publishes one exact intersection");
    let clipped = booleans.value.intersection();
    let parent_radius = clipped
        .boundary_loops()
        .iter()
        .flat_map(|boundary| boundary.fragments())
        .find_map(|fragment| match fragment {
            BezierSplitFragment2::AlgebraicCuspSemicircle(fragment)
                if fragment.semicircle().uses_selected_radial_frame() =>
            {
                Some(fragment.semicircle().radial_distance().abs())
            }
            _ => None,
        })
        .expect("the Boolean boundary retains its pair-native circle");
    let distance = (parent_radius / Real::from(200_i16)).unwrap();
    #[cfg(feature = "dispatch-trace")]
    hyperreal::dispatch_trace::reset();
    let offset_work = || clipped.offset_with_policy(distance, &OffsetCornerStyle2::Bevel, &policy);
    #[cfg(feature = "dispatch-trace")]
    let offset = hyperreal::dispatch_trace::with_recording(offset_work);
    #[cfg(not(feature = "dispatch-trace"))]
    let offset = offset_work();
    #[cfg(feature = "dispatch-trace")]
    let trace = hyperreal::dispatch_trace::take_trace();
    let offset = offset.unwrap_or_else(|error| {
        #[cfg(feature = "dispatch-trace")]
        {
            let hypercurve_trace = trace
                .dispatch
                .iter()
                .filter(|entry| entry.layer == "hypercurve")
                .collect::<Vec<_>>();
            panic!(
                "the Boolean-fragmented pair-native boundary must offset: {error:?}; hypercurve trace: {hypercurve_trace:?}"
            );
        }
        #[cfg(not(feature = "dispatch-trace"))]
        panic!("the Boolean-fragmented pair-native boundary must offset: {error:?}");
    });
    #[cfg(feature = "dispatch-trace")]
    if !reversed {
        assert!(
            trace.path_count("hypercurve", "regularization-successor", "face-sector")
                + trace.path_count("hypercurve", "regularization-successor", "forced-bijection")
                > 0,
            "the endpoint crossing must reuse certified sector or connectivity topology: {trace:?}",
        );
        assert_eq!(
            trace.path_count(
                "hypercurve",
                "retained-endpoint-scope",
                "tangent-order-rebuild",
            ),
            0,
            "topology-only algebraic chords must not require coordinate tangent reconstruction: {trace:?}",
        );
    }
    assert_eq!(
        offset.certainty,
        CurveCertainty::Certified,
        "strict-compatible retained evidence must not consume the approximate terminal"
    );
    assert!(!offset.value.is_empty());
}

/// Check that the forward intersection can be offset using strict proofs.
#[test]
fn pair_native_boolean_boundary_offsets_exactly_strict_forward() {
    assert_pair_native_boolean_boundary_offsets_exactly(CurveContext::STRICT, false);
}

/// Repeat the strict offset with the original pair traversed in reverse.
#[test]
fn pair_native_boolean_boundary_offsets_exactly_strict_reversed() {
    assert_pair_native_boolean_boundary_offsets_exactly(CurveContext::STRICT, true);
}

/// Check that the forward offset consumes no approximate terminal decision.
#[test]
fn pair_native_boolean_boundary_offset_remains_certified_under_approximate_policy_forward() {
    assert_pair_native_boolean_boundary_offsets_exactly(CurveContext::APPROXIMATE_512, false);
}

/// Require the same certified bevel offset after reversing the input pair
/// under the permissive policy.
#[test]
fn pair_native_boolean_boundary_offset_remains_certified_under_approximate_policy_reversed() {
    assert_pair_native_boolean_boundary_offsets_exactly(CurveContext::APPROXIMATE_512, true);
}

/// Exercise chamfer, offset and fillet on the clipped circle boundary.
/// Check retained circle evidence and replay the corner results against a
/// disjoint region in both orientations.
#[test]
fn pair_native_boolean_corner_publishes_a_third_generation_fillet() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let pair_native = independent_pair_native_fillet(&policy, reversed);
            let cutter = pair_native_crossing_cutter(&pair_native, false, &policy);
            let booleans = pair_native
                .boolean_regions_with_policy(&cutter, &policy)
                .unwrap_or_else(|error| {
                    panic!(
                        "the pair-native cutter must publish its retained corner: policy={policy:?}, reversed={reversed}, error={error:?}"
                    )
                });
            assert_eq!(booleans.certainty, CurveCertainty::Certified);
            let clipped = booleans.value.intersection();
            let fragment_kinds = clipped
                .boundary_loops()
                .iter()
                .map(|boundary| {
                    boundary
                        .fragments()
                        .iter()
                        .map(|fragment| match fragment {
                            BezierSplitFragment2::Materialized { .. } => "materialized",
                            BezierSplitFragment2::RetainedBezier { .. } => "endpoint-images",
                            BezierSplitFragment2::AnalyticParallel(_) => "parallel",
                            BezierSplitFragment2::AlgebraicChord(_) => "chord",
                            BezierSplitFragment2::AlgebraicCuspSemicircle(fragment)
                                if fragment.semicircle().uses_selected_radial_frame() =>
                            {
                                "pair-circle"
                            }
                            BezierSplitFragment2::AlgebraicCuspSemicircle(_) => "circle",
                            BezierSplitFragment2::SelectedFiber(_) => "selected-fiber",
                            BezierSplitFragment2::Polynomial(_) => "polynomial",
                        })
                        .collect::<Vec<_>>()
                })
                .collect::<Vec<_>>();
            let (loop_index, corner, parent_radius) = clipped
                .boundary_loops()
                .iter()
                .enumerate()
                .find_map(|(loop_index, boundary)| {
                    let fragments = boundary.fragments();
                    (0..fragments.len()).find_map(|corner| {
                        let previous = &fragments[(corner + fragments.len() - 1) % fragments.len()];
                        let next = &fragments[corner];
                        let pair_radius = |fragment: &BezierSplitFragment2| match fragment {
                            BezierSplitFragment2::AlgebraicCuspSemicircle(fragment)
                                if fragment.semicircle().uses_selected_radial_frame() =>
                            {
                                Some(fragment.semicircle().radial_distance().abs())
                            }
                            _ => None,
                        };
                        let retained_line = |fragment: &BezierSplitFragment2| {
                            matches!(
                                fragment,
                                BezierSplitFragment2::AlgebraicChord(_)
                                    | BezierSplitFragment2::Materialized { .. }
                            )
                        };
                        if retained_line(previous) {
                            pair_radius(next)
                        } else if retained_line(next) {
                            pair_radius(previous)
                        } else {
                            None
                        }
                        .map(|radius| (loop_index, corner, radius))
                    })
                })
                .unwrap_or_else(|| {
                    panic!(
                        "the clipped region retains a pair-radial/line corner: {fragment_kinds:?}"
                    )
                });
            let radius = (parent_radius / Real::from(100_i16)).unwrap();
            let chamfer = clipped
                .chamfer_loop_vertex_by_setbacks_with_policy(
                    loop_index,
                    corner,
                    radius.clone(),
                    radius.clone(),
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
                .unwrap_or_else(|error| {
                    panic!(
                        "the retained pair-radial/line corner must chamfer exactly: policy={policy:?}, reversed={reversed}, error={error:?}"
                    )
                });
            assert_eq!(chamfer.certainty, CurveCertainty::Certified);
            for_each_corner_region(corner_regions(&chamfer.value), |chamfered| {
                assert!(
                    chamfered
                        .boundary_loops()
                        .iter()
                        .flat_map(|boundary| boundary.fragments())
                        .any(|fragment| matches!(
                            fragment,
                            BezierSplitFragment2::AlgebraicCuspSemicircle(fragment)
                                if fragment.semicircle().uses_selected_radial_frame()
                        )),
                    "the chamfer must retain its pair-native circular parent"
                );
                let replay = chamfered
                    .boolean_regions_with_policy(&selected_fillet_disjoint_square(&policy), &policy)
                    .expect("the third-generation chamfer re-enters the Boolean kernel");
                assert_eq!(replay.certainty, CurveCertainty::Certified);
                assert!(replay.value.intersection().is_empty());
                assert_eq!(replay.value.union().boundary_loops().len(), 2);
            });
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::reset();
            let offset_distance = (radius.clone() / Real::from(2_i8)).unwrap();
            #[cfg(feature = "dispatch-trace")]
            let offset_result = hyperreal::dispatch_trace::with_recording(|| {
                clipped.offset_with_policy(offset_distance, &OffsetCornerStyle2::Bevel, &policy)
            });
            #[cfg(not(feature = "dispatch-trace"))]
            let offset_result =
                clipped.offset_with_policy(offset_distance, &OffsetCornerStyle2::Bevel, &policy);
            #[cfg(feature = "dispatch-trace")]
            if let Err(error) = &offset_result {
                panic!(
                    "the retained pair-native Boolean boundary must offset exactly: policy={policy:?}, reversed={reversed}, error={error:?}, trace={:?}",
                    hyperreal::dispatch_trace::take_trace(),
                );
            }
            let offset = offset_result.unwrap_or_else(|error| {
                    panic!(
                        "the retained pair-native Boolean boundary must offset exactly: policy={policy:?}, reversed={reversed}, error={error:?}"
                    )
                });
            assert_eq!(
                offset.certainty,
                CurveCertainty::Certified,
                "strict-compatible retained evidence must not consume the approximate terminal"
            );
            assert!(!offset.value.is_empty());
            assert!(
                offset
                    .value
                    .boundary_loops()
                    .iter()
                    .flat_map(|boundary| boundary.fragments())
                    .any(|fragment| matches!(
                        fragment,
                        BezierSplitFragment2::AlgebraicCuspSemicircle(fragment)
                            if fragment.semicircle().uses_selected_radial_frame()
                    )),
                "the offset must retain its pair-native circular authority"
            );
            let result = clipped
                .fillet_loop_vertex_with_policy(
                    loop_index,
                    corner,
                    &crate::CurveFillet2::new(radius),
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
                .unwrap_or_else(|error| {
                    panic!(
                        "the retained pair-radial/line corner must fillet exactly: policy={policy:?}, reversed={reversed}, error={error:?}"
                    )
                });
            assert_eq!(result.certainty, CurveCertainty::Certified);
            for_each_corner_region(fillet_regions(&result.value), |filleted| {
                let fragments = filleted
                    .boundary_loops()
                    .iter()
                    .flat_map(|boundary| boundary.fragments());
                assert!(
                    fragments
                        .clone()
                        .filter(|fragment| matches!(
                            fragment,
                            BezierSplitFragment2::AlgebraicCuspSemicircle(_)
                        ))
                        .count()
                        >= 2,
                    "the recursively authored fillet and its circular parent must both remain exact"
                );
                assert!(
                    fragments
                        .filter(|fragment| matches!(
                            fragment,
                            BezierSplitFragment2::AlgebraicCuspSemicircle(fragment)
                                if fragment.semicircle().uses_selected_radial_frame()
                        ))
                        .count()
                        >= 1,
                    "the original pair-native carrier must retain its pair-contact authority"
                );
                let replay = filleted
                    .boolean_regions_with_policy(&selected_fillet_disjoint_square(&policy), &policy)
                    .expect("the third-generation fillet re-enters the Boolean kernel");
                assert_eq!(replay.certainty, CurveCertainty::Certified);
                assert!(replay.value.intersection().is_empty());
                assert_eq!(replay.value.union().boundary_loops().len(), 2);
            });
        }
    }
}

/// Fillet the clipped junction of a selected circle and an analytic parallel
/// at 1/100 of the parent radius. Replay each solution in a strict Boolean batch.
#[test]
fn pair_native_boolean_analytic_corner_publishes_a_third_generation_fillet() {
    for reversed in [false, true] {
        let construction_policy = CurveContext::STRICT;
        let pair_native = independent_pair_native_fillet(&construction_policy, reversed);
        let cutter = pair_native_crossing_cutter(&pair_native, true, &construction_policy);
        let clipped = pair_native
            .boolean_regions_with_policy(&cutter, &construction_policy)
            .expect("the analytic cutter must publish its retained corner")
            .into_value()
            .intersection()
            .clone();
        let (loop_index, corner, parent_radius) = clipped
            .boundary_loops()
            .iter()
            .enumerate()
            .find_map(|(loop_index, boundary)| {
                let fragments = boundary.fragments();
                (0..fragments.len()).find_map(|corner| {
                    let previous = &fragments[(corner + fragments.len() - 1) % fragments.len()];
                    let next = &fragments[corner];
                    let pair_radius = |fragment: &BezierSplitFragment2| match fragment {
                        BezierSplitFragment2::AlgebraicCuspSemicircle(fragment)
                            if fragment.semicircle().uses_selected_radial_frame() =>
                        {
                            Some(fragment.semicircle().radial_distance().abs())
                        }
                        _ => None,
                    };
                    let analytic = |fragment: &BezierSplitFragment2| {
                        matches!(fragment, BezierSplitFragment2::AnalyticParallel(_))
                            || matches!(
                                fragment,
                                BezierSplitFragment2::SelectedFiber(fragment)
                                    if fragment.analytic_parallel().is_some()
                            )
                    };
                    if analytic(previous) {
                        pair_radius(next)
                    } else if analytic(next) {
                        pair_radius(previous)
                    } else {
                        None
                    }
                    .map(|radius| (loop_index, corner, radius))
                })
            })
            .expect("the clipped region retains a pair-radial/analytic corner");
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let result = clipped
                .fillet_loop_vertex_with_policy(
                    loop_index,
                    corner,
                    &crate::CurveFillet2::new(
                        (parent_radius.clone() / Real::from(100_i16)).unwrap(),
                    ),
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
                .expect("the pair-radial/analytic corner must fillet exactly");
            assert_eq!(result.certainty, CurveCertainty::Certified);
            assert!(!result.value.solutions().is_empty());
            for_each_corner_region(fillet_regions(&result.value), |filleted| {
                let replay = filleted
                    .boolean_regions_with_policy(
                        &selected_fillet_disjoint_square(&CurveContext::STRICT),
                        &CurveContext::STRICT,
                    )
                    .expect("a certified pair-radial/analytic fillet re-enters the strict Boolean kernel");
                assert_eq!(replay.certainty, CurveCertainty::Certified);
                assert_eq!(
                    replay.value.union().boundary_loops().len(),
                    filleted.boundary_loops().len() + 1
                );
                assert!(replay.value.intersection().is_empty());
            });
        }
    }
}

/// Translate the cutter vertices from a shared visit at 1/√2 and connect
/// them by retained chords. Fillet the clipped circle and chord, then check
/// the disjoint union and empty intersection of each solution.
#[test]
fn pair_native_boolean_algebraic_chord_corner_publishes_a_third_generation_fillet() {
    for reversed in [false, true] {
        let construction_policy = CurveContext::STRICT;
        let pair_native = independent_pair_native_fillet(&construction_policy, reversed);
        let exact_cutter = pair_native_crossing_cutter(&pair_native, false, &construction_policy);
        let exact_fragments = exact_cutter.boundary_loops()[0].fragments();
        let vertices = exact_fragments
            .iter()
            .map(|fragment| {
                let Classification::Decided(Some(point)) =
                    curve_fragment_endpoint_point(fragment, true, &construction_policy)
                        .expect("the reference cutter endpoint is exact")
                else {
                    panic!("the reference cutter endpoint has exact evidence");
                };
                let Classification::Decided(point) =
                    retained_native_line_point(&point, &construction_policy)
                        .expect("the reference cutter endpoint projects exactly")
                else {
                    panic!("the reference cutter endpoint is represented");
                };
                point
            })
            .collect::<Vec<_>>();
        let parameter = positive_inverse_sqrt_parameter(2, &construction_policy);
        let BezierParameter2::Algebraic(parameter) = parameter else {
            panic!("the translated cutter parameter remains algebraic");
        };
        let source = RationalBezier2::try_new(
            vec![
                vertices[0].clone(),
                vertices[0].translated(Real::zero(), Real::one()),
            ],
            vec![Real::one(); 2],
        )
        .expect("the translated cutter point source is rational");
        let selected = CurvePoint2::from(crate::tests::decided(
            source
                .point_at_algebraic_parameter(&parameter, &construction_policy)
                .expect("the translated cutter point is exact"),
        ));
        let selected_vertices = vertices
            .iter()
            .map(|vertex| {
                retained_corner_decision(
                    crate::BezierAlgebraicChord2::translated_endpoint(
                        &selected,
                        &(vertex.x() - vertices[0].x()),
                        &(vertex.y() - vertices[0].y()),
                        &construction_policy,
                    )
                    .expect("the selected cutter vertex translates exactly"),
                    CurveOperation2::Boolean,
                )
                .expect("the selected cutter vertex is decided")
            })
            .collect::<Vec<_>>();
        let fragments = (0..selected_vertices.len())
            .map(|index| {
                let chord = retained_corner_decision(
                    crate::BezierAlgebraicChord2::try_new(
                        selected_vertices[index].clone(),
                        selected_vertices[(index + 1) % selected_vertices.len()].clone(),
                        &construction_policy,
                    )
                    .expect("the selected cutter chord is valid"),
                    CurveOperation2::Boolean,
                )
                .expect("the selected cutter chord is decided");
                BezierSplitFragment2::AlgebraicChord(chord)
            })
            .collect();
        let cutter = CurveRegion2::try_new_with_loop_topology(
            vec![
                CurveRegionBoundaryLoop2::new(fragments, &construction_policy)
                    .expect("the selected cutter closes exactly"),
            ],
            vec![CurveRegionLoopRole::Material],
            vec![FillRule::NonZero],
            vec![CurveBoundaryInteriorSide2::Left],
        )
        .expect("the selected cutter has authored topology");
        let clipped = pair_native
            .boolean_regions_with_policy(&cutter, &construction_policy)
            .expect("the selected cutter must publish its retained corner")
            .into_value()
            .intersection()
            .clone();
        let (loop_index, corner, parent_radius) = clipped
            .boundary_loops()
            .iter()
            .enumerate()
            .find_map(|(loop_index, boundary)| {
                let fragments = boundary.fragments();
                (0..fragments.len()).find_map(|corner| {
                    let previous = &fragments[(corner + fragments.len() - 1) % fragments.len()];
                    let next = &fragments[corner];
                    let pair_radius = |fragment: &BezierSplitFragment2| match fragment {
                        BezierSplitFragment2::AlgebraicCuspSemicircle(fragment)
                            if fragment.semicircle().uses_selected_radial_frame() =>
                        {
                            Some(fragment.semicircle().radial_distance().abs())
                        }
                        _ => None,
                    };
                    let chord = |fragment: &BezierSplitFragment2| {
                        matches!(fragment, BezierSplitFragment2::AlgebraicChord(_))
                    };
                    if chord(previous) {
                        pair_radius(next)
                    } else if chord(next) {
                        pair_radius(previous)
                    } else {
                        None
                    }
                    .map(|radius| (loop_index, corner, radius))
                })
            })
            .expect("the clipped region retains a pair-radial/algebraic-chord corner");
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let result = clipped
                .fillet_loop_vertex_with_policy(
                    loop_index,
                    corner,
                    &crate::CurveFillet2::new(
                        (parent_radius.clone() / Real::from(100_i16)).unwrap(),
                    ),
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
                .expect("the pair-radial/algebraic-chord corner must fillet exactly");
            assert_eq!(result.certainty, CurveCertainty::Certified);
            assert!(!result.value.solutions().is_empty());
            for_each_corner_region(fillet_regions(&result.value), |filleted| {
                let replay = filleted
                    .boolean_regions_with_policy(&selected_fillet_disjoint_square(&policy), &policy)
                    .expect("the pair-radial/algebraic-chord fillet re-enters the Boolean kernel");
                assert_eq!(replay.certainty, CurveCertainty::Certified);
                assert_eq!(
                    replay.value.union().boundary_loops().len(),
                    filleted.boundary_loops().len() + 1
                );
                assert!(replay.value.intersection().is_empty());
            });
        }
    }
}

/// Intersect a selected disk with its half-radius translation. Require a
/// fillet that consumes a smooth chart seam and strict Boolean replay
/// of the returned lens edits.
#[test]
fn translated_pair_native_circles_fillet_after_boolean_crossing() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let filleted = independent_pair_native_fillet(&policy, reversed);
            let circle = filleted.boundary_loops()[0]
                .fragments()
                .iter()
                .find_map(|fragment| match fragment {
                    BezierSplitFragment2::AlgebraicCuspSemicircle(fragment)
                        if fragment.semicircle().uses_selected_radial_frame() =>
                    {
                        Some(fragment.semicircle().clone())
                    }
                    _ => None,
                })
                .expect("the source fillet retains its pair-native circle");
            let radius = circle.radial_distance().abs();
            let boundary = CurveRegionBoundaryLoop2::new(
                vec![
                    BezierSplitFragment2::AlgebraicCuspSemicircle(
                        crate::BezierAlgebraicCuspSemicircleFragment2::full(
                            circle.clone(),
                            &policy,
                        )
                        .unwrap(),
                    ),
                    BezierSplitFragment2::AlgebraicCuspSemicircle(
                        crate::BezierAlgebraicCuspSemicircleFragment2::full(
                            circle.complementary_half().unwrap(),
                            &policy,
                        )
                        .unwrap(),
                    ),
                ],
                &policy,
            )
            .expect("the pair-native disk closes exactly");
            let disk = CurveRegion2::try_new_with_loop_topology(
                vec![boundary],
                vec![CurveRegionLoopRole::Material],
                vec![FillRule::NonZero],
                vec![if circle.is_clockwise() {
                    CurveBoundaryInteriorSide2::Right
                } else {
                    CurveBoundaryInteriorSide2::Left
                }],
            )
            .expect("the pair-native disk has authored topology");
            let transform = crate::Similarity2::try_from_real_affine(
                Real::one(),
                Real::zero(),
                Real::zero(),
                Real::one(),
                (&radius / Real::from(2_i8)).unwrap(),
                Real::zero(),
            )
            .expect("the pair-native disk translation is a similarity");
            let shifted = disk
                .transform_similarity_with_policy(&transform, &policy)
                .expect("the second pair-native disk translates exactly")
                .into_value();
            let lens = disk
                .boolean_region_with_policy(&shifted, BooleanOp::Intersection, &policy)
                .expect("translated pair-native disks must intersect exactly")
                .into_value();
            let (loop_index, corner) = pair_radial_crossing_corner(&lens, &policy);
            let result = lens
                .fillet_loop_vertex_with_policy(
                    loop_index,
                    corner,
                    &crate::CurveFillet2::new((radius / Real::from(10_i8)).unwrap()),
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
                .expect("the translated pair-native circle corner must fillet exactly");
            assert_eq!(result.certainty, CurveCertainty::Certified);
            assert!(
                !result.value.solutions().is_empty(),
                "the crossing pair-native circles must fillet across their smooth chart seam: {:?}",
                result.value
            );
            let source_fragments = lens.boundary_loops()[loop_index].fragments();
            let consumes_smooth_seam = |filleted: &CurveRegion2| {
                let retained = source_fragments
                    .iter()
                    .filter(|source| {
                        filleted.boundary_loops().iter().any(|boundary| {
                            boundary
                                .fragments()
                                .iter()
                                .any(|fragment| fragment == *source)
                        })
                    })
                    .count();
                retained < source_fragments.len() - 2
            };
            assert!(
                { result.value.solutions().iter().any(consumes_smooth_seam) },
                "at least one exact candidate must consume more than the two incident fragments"
            );
            for_each_corner_region(fillet_regions(&result.value), |filleted| {
                let replay = filleted
                    .boolean_regions_with_policy(
                        &selected_fillet_disjoint_square(&CurveContext::STRICT),
                        &CurveContext::STRICT,
                    )
                    .expect("a certified translated pair-radial fillet re-enters the strict Boolean kernel");
                assert_eq!(replay.certainty, CurveCertainty::Certified);
                assert_eq!(
                    replay.value.union().boundary_loops().len(),
                    filleted.boundary_loops().len() + 1
                );
                assert!(replay.value.intersection().is_empty());
            });
        }
    }
}

/// A selected circle and an analytic parallel yield one fillet. Count both circular
/// fragments, check material and exterior points and reuse the region in disjoint
/// Booleans.
#[test]
fn selected_circle_and_analytic_parallel_fillet_exactly() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (curved, reversed) in [false, true]
            .into_iter()
            .flat_map(|curved| [false, true].map(|reversed| (curved, reversed)))
        {
            let region = selected_circle_neighbor_region(
                &policy,
                SelectedCircleFilletNeighbor2::AnalyticParallel(curved),
                reversed,
            );
            let fragments = region.boundary_loops()[0].fragments();
            let corner = (0..fragments.len())
                .find(|index| {
                    let previous = &fragments[(index + fragments.len() - 1) % fragments.len()];
                    let next = &fragments[*index];
                    matches!(
                        (previous, next),
                        (
                            BezierSplitFragment2::AlgebraicCuspSemicircle(_),
                            BezierSplitFragment2::AnalyticParallel(_)
                        ) | (
                            BezierSplitFragment2::AnalyticParallel(_),
                            BezierSplitFragment2::AlgebraicCuspSemicircle(_)
                        )
                    )
                })
                .expect("the fixture retains its selected-circle/analytic corner");
            let result = region
                .fillet_loop_vertex_with_policy(
                    0,
                    corner,
                    &crate::CurveFillet2::new(r!(1 / 10)),
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
                .unwrap_or_else(|error| {
                    panic!(
                        "the selected-circle/analytic corner must fillet exactly: policy={policy:?}, reversed={reversed}, error={error:?}"
                    )
                });
            assert_eq!(result.certainty, CurveCertainty::Certified);
            let filleted = {
                let solutions = result.value;
                let mut candidates = solutions.into_solutions();
                assert_eq!(candidates.len(), 1, "expected one isolated fillet");
                candidates.pop().unwrap()
            };
            assert_eq!(
                filleted.boundary_loops()[0]
                    .fragments()
                    .iter()
                    .filter(|fragment| matches!(
                        fragment,
                        BezierSplitFragment2::AlgebraicCuspSemicircle(_)
                    ))
                    .count(),
                2,
            );
            assert_eq!(
                filleted
                    .classify_point_with_policy(&p(0, 0).into(), &policy)
                    .expect("the selected-circle/analytic fillet remains classifiable")
                    .into_value(),
                Classification::Decided(RegionPointLocation::Inside),
            );
            assert_eq!(
                filleted
                    .classify_point_with_policy(&p(-1, 0).into(), &policy)
                    .expect("the selected-circle/analytic exterior remains classifiable")
                    .into_value(),
                Classification::Decided(RegionPointLocation::Outside),
            );
            if !curved {
                let replay = filleted
                    .boolean_regions_with_policy(&selected_fillet_disjoint_square(&policy), &policy)
                    .expect("the selected-circle/analytic fillet re-enters the Boolean kernel");
                assert_eq!(replay.certainty, CurveCertainty::Certified);
                assert_eq!(replay.value.union().boundary_loops().len(), 2);
                assert!(replay.value.intersection().is_empty());
            }
        }
    }
}

/// A chord closes three quarters of the unit circle about (−1, 0). Check zero winding on
/// the exterior ray, an interior center and ownership of the origin in both traversals.
#[test]
fn selected_parallel_ray_vertices_use_spatial_endpoint_ownership() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let center_support =
            QuadraticBezier2::from_line_segment(LineSeg2::try_new(p(-1, 0), p(-1, -1)).unwrap())
                .unwrap()
                .parallel_left(Real::zero())
                .unwrap();
        let Classification::Decided(Some(circle)) =
            crate::bezier_offset::BezierAlgebraicCuspSemicircle2::from_selected_parallel_normal(
                center_support,
                BezierParameter2::Exact(Real::zero()).into(),
                Real::one(),
                false,
                &policy,
            )
            .unwrap()
        else {
            panic!("the regular exact circle frame must construct")
        };
        let Classification::Decided(quarter) =
            crate::BezierAlgebraicCuspSemicircleFragment2::try_new(
                circle.complementary_half().unwrap(),
                crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2::Exact(Real::zero()),
                crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2::Exact(q(1, 2)),
                false,
                &policy,
            )
            .unwrap()
        else {
            panic!("the lower-left quarter must construct")
        };
        let parallel =
            QuadraticBezier2::from_line_segment(LineSeg2::try_new(p(-1, -1), p(0, 0)).unwrap())
                .unwrap()
                .parallel_left(Real::zero())
                .unwrap();
        let selected = BezierSplitFragment2::SelectedFiber(
            crate::bezier_split::BezierSelectedFiberFragment2::new(
                crate::bezier_split::BezierSelectedFiberSource2::AnalyticParallel(parallel),
                CurveParameterRange2::unit(),
                p(-1, -1).into(),
                p(0, 0).into(),
            ),
        );
        // Three quarters of the unit circle centered at (-1,0), closed
        // by its diagonal chord. The entire boundary lies at x <= 0.
        let fragments = vec![
            BezierSplitFragment2::AlgebraicCuspSemicircle(
                crate::BezierAlgebraicCuspSemicircleFragment2::full(circle, &policy).unwrap(),
            ),
            BezierSplitFragment2::AlgebraicCuspSemicircle(quarter),
            selected,
        ];
        for reversed in [false, true] {
            let fragments = if reversed {
                fragments
                    .iter()
                    .rev()
                    .map(|fragment| fragment.reversed().unwrap())
                    .collect()
            } else {
                fragments.clone()
            };
            let boundary = CurveRegionBoundaryLoop2::new(fragments, &policy).unwrap();
            let origin = p(1, 0);
            let ray = crate::test_support::decided(ray_candidates(&origin)).remove(0);
            assert_eq!(
                classify_point_with_retained_ray_skipping_origin(
                    &boundary, &origin, &ray, None, &policy
                )
                .unwrap(),
                Classification::Decided(RetainedRayWinding::Winding(0)),
                "the left ray crosses both the arc and closing chord: reversed={reversed}, policy={policy:?}"
            );
            for (point, expected) in [
                (origin, ContourPointLocation::Outside),
                (p(-1, 0), ContourPointLocation::Inside),
                (p(0, 0), ContourPointLocation::Boundary),
            ] {
                assert_eq!(
                    boundary.classify_point_raw(&point, &policy).unwrap(),
                    Classification::Decided(expected)
                );
            }
        }
    }
}

/// Exercise both incident orders for a selected circle and an analytic
/// parallel. Replay the extended straight-source fillets against a square.
#[test]
fn selected_circle_and_analytic_parallel_extend_on_full_supports() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for curved in [false, true] {
            for reversed in [false, true] {
                let region = selected_circle_neighbor_region(
                    &policy,
                    SelectedCircleFilletNeighbor2::AnalyticParallel(curved),
                    reversed,
                );
                let fragments = region.boundary_loops()[0].fragments();
                let corner = (0..fragments.len())
                    .find(|index| {
                        let previous = &fragments[(index + fragments.len() - 1) % fragments.len()];
                        let next = &fragments[*index];
                        matches!(
                            (previous, next),
                            (
                                BezierSplitFragment2::AlgebraicCuspSemicircle(_),
                                BezierSplitFragment2::AnalyticParallel(_)
                            ) | (
                                BezierSplitFragment2::AnalyticParallel(_),
                                BezierSplitFragment2::AlgebraicCuspSemicircle(_)
                            )
                        )
                    })
                    .expect("the fixture retains its selected-circle/analytic corner");
                let trim = region
                    .fillet_loop_vertex_with_policy(
                        0,
                        corner,
                        &crate::CurveFillet2::new(q(1, 10)),
                        CurveCornerMode2::TrimOnly,
                        &policy,
                    )
                    .expect("the finite selected-circle/analytic corner remains supported");
                let extended = region
                    .fillet_loop_vertex_with_policy(
                        0,
                        corner,
                        &crate::CurveFillet2::new(q(1, 10)),
                        CurveCornerMode2::TrimOrExtend,
                        &policy,
                    )
                    .unwrap_or_else(|error| {
                        panic!(
                            "the selected-circle/analytic supports must extend exactly: policy={policy:?}, curved={curved}, reversed={reversed}, error={error:?}"
                        )
                    });
                assert_eq!(extended.certainty, CurveCertainty::Certified);
                assert!(
                    extended.value.solutions().len() > trim.value.solutions().len(),
                    "the full circle and analytic incident ray must add exterior centers"
                );
                for_each_corner_region(fillet_regions(&extended.value), |filleted| {
                    assert!(filleted.boundary_loops().iter().any(|boundary| {
                        boundary.fragments().iter().any(|fragment| {
                            matches!(fragment, BezierSplitFragment2::AlgebraicCuspSemicircle(_))
                        })
                    }));
                    assert_eq!(
                        filleted
                            .classify_point_with_policy(&p(0, 0).into(), &policy)
                            .expect("the extended analytic fillet remains classifiable")
                            .into_value(),
                        Classification::Decided(RegionPointLocation::Inside),
                    );
                    if !curved && !reversed {
                        let replay = filleted
                            .boolean_regions_with_policy(
                                &selected_fillet_disjoint_square(&policy),
                                &policy,
                            )
                            .expect("the extended analytic fillet re-enters the Boolean kernel");
                        assert_eq!(replay.certainty, CurveCertainty::Certified);
                        assert_disjoint_square_replay(filleted, &replay.value, &policy);
                    }
                });
            }
        }
    }
}

/// Fillet a selected circle against a materialized quadratic in either order. The
/// isolated solution must keep two circular pieces and a rational span with an algebraic
/// cut.
#[test]
fn selected_circle_and_direct_bezier_share_the_parallel_fillet_kernel() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let region = selected_circle_neighbor_region(
                &policy,
                SelectedCircleFilletNeighbor2::DirectBezier,
                reversed,
            );
            let fragments = region.boundary_loops()[0].fragments();
            let corner = if reversed { 2 } else { 1 };
            let previous = &fragments[(corner + fragments.len() - 1) % fragments.len()];
            let next = &fragments[corner];
            assert!(matches!(
                (previous, next),
                (
                    BezierSplitFragment2::AlgebraicCuspSemicircle(_),
                    BezierSplitFragment2::Materialized {
                        curve: BezierSubcurve2::Quadratic(_),
                        ..
                    }
                ) | (
                    BezierSplitFragment2::Materialized {
                        curve: BezierSubcurve2::Quadratic(_),
                        ..
                    },
                    BezierSplitFragment2::AlgebraicCuspSemicircle(_)
                )
            ));
            let result = region
                .fillet_loop_vertex_with_policy(
                    0,
                    corner,
                    &crate::CurveFillet2::new(r!(1 / 10)),
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
                .unwrap_or_else(|error| {
                    panic!(
                        "the selected-circle/direct-Bezier corner must fillet exactly: policy={policy:?}, reversed={reversed}, error={error:?}"
                    )
                });
            assert_eq!(result.certainty, CurveCertainty::Certified);
            let filleted = {
                let solutions = result.value;
                let mut candidates = solutions.into_solutions();
                assert_eq!(candidates.len(), 1, "expected one isolated fillet");
                candidates.pop().unwrap()
            };
            assert_eq!(
                filleted.boundary_loops()[0]
                    .fragments()
                    .iter()
                    .filter(|fragment| matches!(
                        fragment,
                        BezierSplitFragment2::AlgebraicCuspSemicircle(_)
                    ))
                    .count(),
                2,
            );
            assert!(
                filleted.boundary_loops()[0]
                    .fragments()
                    .iter()
                    .any(retained_rational_fragment_has_algebraic_endpoint)
            );
            if policy == CurveContext::STRICT && !reversed {
                assert_eq!(
                    filleted
                        .classify_point_with_policy(&p(0, 0).into(), &policy)
                        .expect("the retained direct-Bezier fillet remains classifiable")
                        .into_value(),
                    Classification::Decided(RegionPointLocation::Inside),
                );
            }
        }
    }
}

/// For a positive integer d, require a single unit-interval root of
/// d t² − 1. Keep the isolator's exact or algebraic parameter unchanged.
fn positive_inverse_sqrt_parameter(denominator: i8, policy: &CurveContext) -> BezierParameter2 {
    let polynomial = match BezierParameterPolynomial::try_new_power_basis_with_policy(
        vec![-Real::one(), Real::zero(), Real::from(denominator)],
        policy,
    )
    .unwrap()
    {
        Classification::Decided(polynomial) => polynomial,
        Classification::Uncertain(reason) => panic!("inverse-square polynomial: {reason:?}"),
    };
    let roots = match polynomial
        .isolate_unit_interval_roots_with_policy(policy)
        .unwrap()
    {
        Classification::Decided(roots) => roots,
        Classification::Uncertain(reason) => panic!("inverse-square root: {reason:?}"),
    };
    let [parameter] = roots.as_slice() else {
        panic!("one positive inverse-square root must lie in the unit interval");
    };
    parameter.clone()
}

/// Mix a nonrational parabola parallel with native fragments. Verify the algebraic query
/// misses the boundary, admits a vertical ray and has zero horizontal winding.
#[test]
fn algebraic_query_winding_mixes_genuine_parallel_and_native_fragments() {
    let half = r!(1 / 2);
    let quarter = r!(1 / 4);
    let source = QuadraticBezier2::new(p(0, 0), Point2::new(half, Real::zero()), p(1, 1));
    let parallel = source.parallel_left(quarter).unwrap();
    let query_curve =
        RationalBezier2::try_new(vec![p(0, 0), p(0, 1)], vec![Real::one(), Real::one()]).unwrap();

    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        assert!(matches!(
            parallel.exact_rational_parallel_component(&policy).unwrap(),
            Classification::Decided(None)
        ));
        let parameter = sqrt_half_algebraic_parameter(&policy);
        let BezierParameter2::Algebraic(parameter) = parameter else {
            panic!("sqrt(1/2) must remain algebraic");
        };
        let query = crate::tests::decided(
            query_curve
                .point_at_algebraic_parameter(&parameter, &policy)
                .unwrap(),
        );
        let Classification::Decided(query) = query.predicate_evaluator(&policy).unwrap() else {
            panic!("the algebraic query predicate must construct");
        };
        let zero = Real::zero();
        let one = Real::one();
        let Classification::Decided(start) = parallel.point_at_with_policy(&zero, &policy).unwrap()
        else {
            panic!("the genuine parallel start must evaluate");
        };
        let Classification::Decided(end) = parallel.point_at_with_policy(&one, &policy).unwrap()
        else {
            panic!("the genuine parallel end must evaluate");
        };
        let range = BezierParameterRange2::new_validated(
            BezierParameter2::Exact(zero.clone()),
            BezierParameter2::Exact(one.clone()),
        );
        let Classification::Decided(analytic) =
            crate::BezierParallelFragment2::try_new(parallel.clone(), range, &policy).unwrap()
        else {
            panic!("the genuine parallel fragment must construct");
        };
        let corner = p(2, 0);
        let closure = |start: Point2, end: Point2| BezierSplitFragment2::Materialized {
            start: BezierParameter2::Exact(zero.clone()),
            end: BezierParameter2::Exact(one.clone()),
            curve: BezierSubcurve2::Quadratic(
                QuadraticBezier2::from_line_segment(LineSeg2::try_new(start, end).unwrap())
                    .unwrap(),
            ),
        };
        let boundary = CurveRegionBoundaryLoop2::new(
            vec![
                BezierSplitFragment2::AnalyticParallel(analytic),
                closure(end, corner.clone()),
                closure(corner, start),
            ],
            &policy,
        )
        .unwrap();
        let Classification::Decided(fragments) =
            prepare_algebraic_ray_retained_fragments(&boundary, None, &policy).unwrap()
        else {
            panic!("the mixed algebraic ray fragments must prepare");
        };
        let [
            AlgebraicRayRetainedFragment2::AnalyticParallel(analytic),
            AlgebraicRayRetainedFragment2::Rational(first_closure),
            AlgebraicRayRetainedFragment2::Rational(second_closure),
        ] = fragments.as_slice()
        else {
            panic!("the mixed loop must retain analytic and rational evaluators");
        };
        assert_eq!(
            analytic.contains_point(&query, None, &policy).unwrap(),
            Classification::Decided(false),
        );
        assert_eq!(
            algebraic_point_on_rational_fragment(first_closure, &query, &policy).unwrap(),
            Classification::Decided(false),
        );
        assert_eq!(
            algebraic_point_on_rational_fragment(second_closure, &query, &policy).unwrap(),
            Classification::Decided(false),
        );
        assert_eq!(
            algebraic_ray_retained_fragments_admit_direction(
                &fragments,
                &query,
                &Real::zero(),
                &Real::one(),
                &policy,
            )
            .unwrap(),
            Classification::Decided(true),
        );
        assert_eq!(
            algebraic_ray_retained_fragments_winding(
                &fragments,
                &query,
                &Real::one(),
                &Real::zero(),
                None,
                false,
                &policy,
            )
            .unwrap(),
            Classification::Decided(0),
        );
        assert_eq!(
            classify_algebraic_point_against_retained_loop(
                &boundary,
                &query,
                FillRule::NonZero,
                true,
                &policy,
            )
            .unwrap(),
            Classification::Decided(ContourPointLocation::Outside),
        );
    }
}

/// Two coincident segments straddle the selected origin. Ordinary
/// winding detects a boundary. The side query removes both transverse
/// origin contacts even though only one segment is the named source.
#[test]
fn algebraic_side_ray_skips_coincident_chords_across_loops() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let alpha = sqrt_half_algebraic_parameter(&policy);
        let BezierParameter2::Algebraic(alpha_root) = &alpha else {
            panic!("sqrt(1/2) must remain algebraic");
        };
        let quarter = q(1, 4);
        let image = |start_x: Real, end_x: Real| {
            crate::tests::decided(
                RationalBezier2::try_new(
                    vec![
                        Point2::new(start_x, Real::zero()),
                        Point2::new(end_x, Real::zero()),
                    ],
                    vec![Real::one(); 2],
                )
                .expect("the affine algebraic point carrier is finite")
                .point_at_algebraic_parameter(alpha_root, &policy)
                .expect("the affine algebraic point image is exact"),
            )
        };
        let start = CurvePoint2::from(image(-quarter.clone(), Real::from(3_i8) * &quarter));
        let query_image = image(Real::zero(), Real::one());
        let end = CurvePoint2::from(image(quarter.clone(), Real::from(5_i8) * &quarter));
        let Classification::Decided(query) = query_image.predicate_evaluator(&policy).unwrap()
        else {
            panic!("the algebraic side-ray origin predicate must construct");
        };
        let Classification::Decided(chord) =
            crate::BezierAlgebraicChord2::try_new(start, end, &policy).unwrap()
        else {
            panic!("the straddling algebraic chord must construct");
        };
        assert_eq!(
            chord.contains_algebraic_point(&query, &policy).unwrap(),
            Classification::Decided(true),
        );
        let fragments = vec![
            AlgebraicRayRetainedFragment2::AlgebraicChord(chord.clone()),
            AlgebraicRayRetainedFragment2::AlgebraicChord(chord),
        ];
        assert_eq!(
            algebraic_ray_retained_fragments_admit_direction(
                &fragments,
                &query,
                &-Real::one(),
                &Real::zero(),
                &policy,
            )
            .unwrap(),
            Classification::Decided(true),
        );
        assert_eq!(
            algebraic_ray_retained_fragments_winding(
                &fragments,
                &query,
                &Real::zero(),
                &Real::one(),
                Some(0),
                false,
                &policy,
            )
            .unwrap(),
            Classification::Uncertain(UncertaintyReason::Boundary),
        );
        assert_eq!(
            algebraic_ray_retained_fragments_winding(
                &fragments,
                &query,
                &Real::zero(),
                &Real::one(),
                Some(0),
                true,
                &policy,
            )
            .unwrap(),
            Classification::Decided(0),
        );
    }
}

/// Skip a certified incident rational contact at the origin of an algebraic side ray.
/// The upward ray contributes zero winding after that exclusion.
#[test]
fn algebraic_side_ray_skips_retained_rational_contacts_across_loops() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let alpha = sqrt_half_algebraic_parameter(&policy);
        let BezierParameter2::Algebraic(alpha_root) = &alpha else {
            panic!("sqrt(1/2) must remain algebraic");
        };
        let line = RationalBezier2::try_new(vec![p(0, 0), p(1, 0)], vec![Real::one(), Real::one()])
            .unwrap();
        let query_image = crate::tests::decided(
            line.point_at_algebraic_parameter(alpha_root, &policy)
                .unwrap(),
        );
        let Classification::Decided(query) = query_image.predicate_evaluator(&policy).unwrap()
        else {
            panic!("the algebraic side-ray origin predicate must construct");
        };
        let fragment = AlgebraicRayRationalFragment2 {
            curve: line,
            retained_range: Some(CurveParameterRange2::from_bezier_range(
                BezierParameterRange2::from_exact(Real::zero(), Real::one()),
            )),
            reversed: false,
        };
        assert_eq!(
            algebraic_point_on_rational_fragment(&fragment, &query, &policy).unwrap(),
            Classification::Decided(true),
        );
        assert_eq!(
            algebraic_point_rational_curve_ray_winding(
                &fragment,
                &query,
                &Real::zero(),
                &Real::one(),
                &policy,
            )
            .unwrap(),
            Classification::Uncertain(UncertaintyReason::Boundary),
        );
        assert_eq!(
            algebraic_point_rational_curve_ray_winding_skipping_incident_origin(
                &fragment,
                &query,
                &Real::zero(),
                &Real::one(),
                &policy,
            )
            .unwrap(),
            Classification::Decided(Some(0)),
        );
    }
}

/// Skip only the origin on the parabola parallel at distance √3. The upward contribution
/// vanishes while the downward ray still counts a negative crossing.
#[test]
fn algebraic_side_ray_skips_genuine_parallel_contacts_across_loops() {
    let half = r!(1 / 2);
    let source = QuadraticBezier2::new(p(0, 0), Point2::new(half.clone(), Real::zero()), p(1, 1));
    let distance = Real::from(3_i8).sqrt().unwrap();
    let parallel = source.parallel_left(distance).unwrap();
    let query_curve = RationalBezier2::try_new(
        vec![p(0, 1), Point2::new(-half, Real::one()), p(-1, 2)],
        vec![Real::one(); 3],
    )
    .unwrap();

    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        assert_eq!(
            parallel.exact_rational_parallel_component(&policy).unwrap(),
            Classification::Decided(None),
        );
        let alpha = sqrt_half_algebraic_parameter(&policy);
        let BezierParameter2::Algebraic(alpha_root) = &alpha else {
            panic!("sqrt(1/2) must remain algebraic");
        };
        let query_image = crate::tests::decided(
            query_curve
                .point_at_algebraic_parameter(alpha_root, &policy)
                .unwrap(),
        );
        let Classification::Decided(query) = query_image.predicate_evaluator(&policy).unwrap()
        else {
            panic!("the genuine-parallel side-ray predicate must construct");
        };
        let endpoint = |parameter: Real| {
            let Classification::Decided(point) =
                parallel.point_at_with_policy(&parameter, &policy).unwrap()
            else {
                panic!("the genuine parallel endpoint must evaluate");
            };
            CurvePoint2::from(point)
        };
        let Classification::Decided(evaluator) =
            crate::bezier_offset::BezierParallelAlgebraicRay2::try_new(
                parallel.clone(),
                CurveParameterRange2::from_bezier_range(BezierParameterRange2::from_exact(
                    Real::zero(),
                    Real::one(),
                )),
                false,
                [endpoint(Real::zero()), endpoint(Real::one())],
                &policy,
            )
            .unwrap()
        else {
            panic!("the genuine-parallel algebraic ray must construct");
        };
        assert_eq!(
            evaluator.contains_point(&query, None, &policy).unwrap(),
            Classification::Decided(true),
        );
        assert_eq!(
            evaluator
                .forward_ray_winding_delta(&query, &Real::zero(), &Real::one(), &policy)
                .unwrap(),
            Classification::Uncertain(UncertaintyReason::Boundary),
        );
        assert_eq!(
            evaluator
                .forward_ray_winding_delta_skipping_incident_origin(
                    &query,
                    &Real::zero(),
                    &Real::one(),
                    &policy,
                )
                .unwrap(),
            Classification::Decided(Some(0)),
        );
        assert_eq!(
            evaluator
                .forward_ray_winding_delta_skipping_incident_origin(
                    &query,
                    &Real::zero(),
                    &Real::from(-1_i8),
                    &policy,
                )
                .unwrap(),
            Classification::Decided(Some(-1)),
        );
        assert_eq!(
            algebraic_ray_retained_fragments_winding(
                &[AlgebraicRayRetainedFragment2::AnalyticParallel(evaluator)],
                &query,
                &Real::zero(),
                &Real::from(-1_i8),
                None,
                true,
                &policy,
            )
            .unwrap(),
            Classification::Decided(-1),
        );
    }
}

/// Compare represented and algebraic cusp contacts. Skip the incident origin, retain the
/// oblique negative crossing and decline the same shortcut on the complementary arc.
#[test]
fn boundary_side_rays_skip_retained_cusp_contacts_across_loops() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (_, represented_center) = selected_circle_fixture_center(&policy);
        let Classification::Decided(Some(represented_support)) =
            crate::bezier_offset::BezierAlgebraicCuspSemicircle2::from_retained_axis_aligned_center(
                &represented_center,
                (1, 0),
                Real::one(),
                true,
                &policy,
            )
            .unwrap()
        else {
            panic!("the represented selected semicircle must construct");
        };
        let represented = crate::BezierAlgebraicCuspSemicircleFragment2::full(
            represented_support.clone(),
            &policy,
        )
        .unwrap();
        let query = Point2::new(r!(1 / 2), Real::from(-1_i8));
        assert_eq!(
            represented
                .contains_point(&CurvePoint2::from(query.clone()), &policy)
                .unwrap(),
            Classification::Decided(true),
        );
        assert_eq!(
            represented
                .forward_ray_winding_delta(&query, &Real::zero(), &Real::one(), &policy,)
                .unwrap(),
            Classification::Uncertain(UncertaintyReason::Boundary),
        );
        assert_eq!(
            represented
                .forward_ray_winding_delta_skipping_incident_origin(
                    &query,
                    &Real::zero(),
                    &Real::one(),
                    &policy,
                )
                .unwrap(),
            Classification::Decided(Some(0)),
        );
        assert_eq!(
            represented
                .forward_ray_winding_delta_skipping_incident_origin(
                    &query,
                    &Real::from(2_i8),
                    &Real::one(),
                    &policy,
                )
                .unwrap(),
            Classification::Decided(Some(-1)),
        );
        assert_eq!(
            represented
                .forward_ray_winding_delta_skipping_incident_origin(
                    &query,
                    &Real::zero(),
                    &Real::from(-1_i8),
                    &policy,
                )
                .unwrap(),
            Classification::Decided(Some(0)),
        );
        let represented_complement = crate::BezierAlgebraicCuspSemicircleFragment2::full(
            represented_support.complementary_half().unwrap(),
            &policy,
        )
        .unwrap();
        assert_eq!(
            represented_complement
                .contains_point(&CurvePoint2::from(query.clone()), &policy)
                .unwrap(),
            Classification::Decided(false),
        );
        assert_eq!(
            represented_complement
                .forward_ray_winding_delta_skipping_incident_origin(
                    &query,
                    &Real::zero(),
                    &Real::one(),
                    &policy,
                )
                .unwrap(),
            Classification::Decided(None),
        );
        let boundary = CurveRegionBoundaryLoop2::new(
            vec![
                BezierSplitFragment2::AlgebraicCuspSemicircle(represented),
                BezierSplitFragment2::AlgebraicCuspSemicircle(represented_complement),
            ],
            &policy,
        )
        .unwrap();
        let ray = BezierRay2 {
            line: LineSeg2::try_new(query.clone(), Point2::new(query.x().clone(), Real::zero()))
                .unwrap(),
            direction_x: Real::zero(),
            direction_y: Real::one(),
        };
        assert_eq!(
            classify_point_with_retained_ray_skipping_origin(
                &boundary,
                &query,
                &ray,
                Some(RetainedRayOriginContact {
                    fragment_index: None,
                    parameter: None,
                    crossing_direction: BezierLineCrossingDirection::PositiveToNegative,
                    tangent_contacts: None,
                }),
                &policy,
            )
            .unwrap(),
            Classification::Decided(RetainedRayWinding::Winding(-1)),
        );
        let source_parameter = CurveParameter2::from_algebraic_cusp(
            crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2::Exact(r!(1 / 2)),
        );
        let oblique_ray = BezierRay2 {
            line: LineSeg2::try_new(
                query.clone(),
                Point2::new(query.x() + Real::from(2_i8), Real::zero()),
            )
            .unwrap(),
            direction_x: Real::from(2_i8),
            direction_y: Real::one(),
        };
        assert_eq!(
            classify_point_with_retained_ray_skipping_origin(
                &boundary,
                &query,
                &oblique_ray,
                Some(RetainedRayOriginContact {
                    fragment_index: Some(0),
                    parameter: Some(&source_parameter),
                    crossing_direction: BezierLineCrossingDirection::NegativeToPositive,
                    tangent_contacts: None,
                }),
                &policy,
            )
            .unwrap(),
            Classification::Decided(RetainedRayWinding::Winding(-1)),
        );

        let alpha = sqrt_half_algebraic_parameter(&policy);
        let BezierParameter2::Algebraic(alpha_root) = &alpha else {
            panic!("sqrt(1/2) must remain algebraic");
        };
        let image = |height: i8| {
            crate::tests::decided(
                RationalBezier2::try_new(
                    vec![p(0, i32::from(height)), p(1, i32::from(height))],
                    vec![Real::one(), Real::one()],
                )
                .unwrap()
                .point_at_algebraic_parameter(alpha_root, &policy)
                .unwrap(),
            )
        };
        let center = CurvePoint2::from(image(0));
        let query_image = image(-1);
        let Classification::Decided(query) = query_image.predicate_evaluator(&policy).unwrap()
        else {
            panic!("the algebraic cusp query predicate must construct");
        };
        let Classification::Decided(Some(support)) =
            crate::bezier_offset::BezierAlgebraicCuspSemicircle2::from_retained_axis_aligned_center(
                &center,
                (1, 0),
                Real::one(),
                true,
                &policy,
            )
            .unwrap()
        else {
            panic!("the algebraic selected semicircle must construct");
        };
        // The complementary half intersects the northward ray at the top.
        // It cannot certify the bottom point as its own origin.
        let opposite = crate::BezierAlgebraicCuspSemicircleFragment2::full(
            support.complementary_half().unwrap(),
            &policy,
        )
        .unwrap();
        let arcs = [AlgebraicRayRetainedFragment2::AlgebraicCusp(
            crate::test_support::decided_ok(opposite.algebraic_ray_evaluator(&policy)),
        )];
        let north = |source| {
            algebraic_ray_retained_fragments_winding(
                &arcs,
                &query,
                &Real::zero(),
                &Real::one(),
                source,
                true,
                &policy,
            )
        };
        assert_eq!(crate::test_support::decided_ok(north(None)), -1);
        assert!(matches!(north(Some(0)), Err(CurveError::Topology(_))));
        let fragment =
            crate::BezierAlgebraicCuspSemicircleFragment2::full(support, &policy).unwrap();
        let Classification::Decided(evaluator) = fragment.algebraic_ray_evaluator(&policy).unwrap()
        else {
            panic!("the algebraic selected semicircle ray must construct");
        };
        assert_eq!(
            evaluator.contains_point(&query, &policy).unwrap(),
            Classification::Decided(true),
        );
        assert_eq!(
            evaluator
                .forward_ray_winding_delta_skipping_incident_origin(
                    &query,
                    &Real::zero(),
                    &Real::one(),
                    &policy,
                )
                .unwrap(),
            Classification::Decided(Some(0)),
        );
        assert_eq!(
            evaluator
                .forward_ray_winding_delta_skipping_incident_origin(
                    &query,
                    &Real::from(2_i8),
                    &Real::one(),
                    &policy,
                )
                .unwrap(),
            Classification::Decided(Some(-1)),
        );
        assert_eq!(
            evaluator
                .forward_ray_winding_delta_skipping_incident_origin(
                    &query,
                    &Real::zero(),
                    &Real::from(-1_i8),
                    &policy,
                )
                .unwrap(),
            Classification::Decided(Some(0)),
        );
        assert_eq!(
            evaluator
                .forward_ray_winding_delta_skipping_incident_origin(
                    &query,
                    &Real::one(),
                    &Real::zero(),
                    &policy,
                )
                .unwrap(),
            Classification::Uncertain(UncertaintyReason::Boundary),
        );
        assert_eq!(
            algebraic_ray_retained_fragments_winding(
                &[AlgebraicRayRetainedFragment2::AlgebraicCusp(evaluator)],
                &query,
                &Real::from(2_i8),
                &Real::one(),
                Some(0),
                true,
                &policy,
            )
            .unwrap(),
            Classification::Decided(-1),
        );
    }
}

/// Check winding from a selected query on a leftward ray. Vary traversal,
/// weight sign and policy for the requested chart representation. Confirm
/// that the two crossings cancel and compare selected and scalar queries
/// inside, outside and on the closing chord.
fn assert_algebraic_ray_spatial_endpoint_ownership(retained: bool) {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let alpha = sqrt_half_algebraic_parameter(&policy);
        let BezierParameter2::Algebraic(alpha_root) = &alpha else {
            panic!("sqrt(1/2) must remain algebraic");
        };
        let image = |end: Point2| {
            crate::tests::decided(
                RationalBezier2::try_new(vec![p(0, 0), end], vec![Real::one(); 2])
                    .unwrap()
                    .point_at_algebraic_parameter(alpha_root, &policy)
                    .unwrap(),
            )
        };
        let outside_image = image(p(1, 0));
        let Classification::Decided(query) = outside_image.predicate_evaluator(&policy).unwrap()
        else {
            panic!("the query must keep its selected algebraic root");
        };
        // Every control is at x <= 0, so the left ray from (alpha,0)
        // meets every y=0 contact ahead of its origin. The arch crosses
        // downwards once; its start has no positive (lower) interior side.
        // The tangent start and closing chord own opposite endpoint sides.
        let arch = vec![p(0, 0), p(-4, 2), p(-1, -1)];
        let tangent = vec![p(0, 0), p(-1, 0), p(-2, -1)];
        let chord = vec![p(-1, -1), p(0, 0)];
        // y=(t-1/4)(t-1/2)(t-3/4), x=2-4t. Only the
        // final two roots lie ahead; their opposite crossings cancel.
        // Subdivision cuts exactly through the middle contact.
        let subdivided = vec![
            Point2::new(Real::from(2_i8), q(-3, 32)),
            Point2::new(q(2, 3), q(13, 96)),
            Point2::new(q(-2, 3), q(-13, 96)),
            Point2::new(Real::from(-2_i8), q(3, 32)),
        ];
        for gauge in [Real::one(), -Real::one()] {
            for (controls, expected) in [(&arch, 1), (&tangent, 1), (&chord, -1), (&subdivided, 0)]
            {
                let curve =
                    RationalBezier2::try_new(controls.clone(), vec![gauge.clone(); controls.len()])
                        .unwrap();
                for reversed in [false, true] {
                    let fragment = AlgebraicRayRationalFragment2 {
                        curve: curve.clone(),
                        retained_range: retained.then(CurveParameterRange2::unit),
                        reversed,
                    };
                    assert_eq!(
                        algebraic_point_rational_curve_ray_winding(
                            &fragment,
                            &query,
                            &-Real::one(),
                            &Real::zero(),
                            &policy,
                        )
                        .unwrap(),
                        Classification::Decided(if reversed { -expected } else { expected }),
                        "spatial endpoint ownership: retained={retained}, reversed={reversed}, degree={}, policy={policy:?}",
                        curve.degree(),
                    );
                }
            }
        }
        for reversed in [false, true] {
            let fragments = [arch.clone(), chord.clone()]
                .into_iter()
                .map(|controls| {
                    let curve = BezierSubcurve2::Rational(
                        RationalBezier2::try_new(
                            controls.clone(),
                            vec![Real::one(); controls.len()],
                        )
                        .unwrap(),
                    );
                    if retained {
                        BezierSplitFragment2::RetainedBezier {
                            source_curve: curve,
                            start: BezierParameter2::Exact(Real::zero()),
                            end: BezierParameter2::Exact(Real::one()),
                            start_image: None,
                            end_image: None,
                            reversed: false,
                        }
                    } else {
                        BezierSplitFragment2::Materialized {
                            curve,
                            start: BezierParameter2::Exact(Real::zero()),
                            end: BezierParameter2::Exact(Real::one()),
                        }
                    }
                })
                .collect::<Vec<_>>();
            let fragments = if reversed {
                fragments
                    .into_iter()
                    .rev()
                    .map(|fragment| fragment.reversed().unwrap())
                    .collect()
            } else {
                fragments
            };
            let boundary = CurveRegionBoundaryLoop2::new(fragments, &policy).unwrap();
            let Classification::Decided(prepared) =
                prepare_algebraic_ray_retained_fragments(&boundary, None, &policy).unwrap()
            else {
                panic!("the polynomial loop must prepare")
            };
            assert_eq!(
                algebraic_ray_retained_fragments_winding(
                    &prepared,
                    &query,
                    &-Real::one(),
                    &Real::zero(),
                    None,
                    false,
                    &policy,
                )
                .unwrap(),
                Classification::Decided(0),
                "the left-ray endpoint and interior crossings cancel",
            );
            let region = CurveRegion2::try_new_with_loop_topology(
                vec![boundary],
                vec![CurveRegionLoopRole::Material],
                vec![FillRule::NonZero],
                vec![if reversed {
                    CurveBoundaryInteriorSide2::Right
                } else {
                    CurveBoundaryInteriorSide2::Left
                }],
            )
            .unwrap();
            let value = q(1, 2).sqrt().unwrap();
            for (image, exact, expected) in [
                (
                    outside_image.clone(),
                    Point2::new(value.clone(), Real::zero()),
                    RegionPointLocation::Outside,
                ),
                (
                    image(p(-1, 0)),
                    Point2::new(-value.clone(), Real::zero()),
                    RegionPointLocation::Inside,
                ),
                (
                    image(p(-1, -1)),
                    Point2::new(-value.clone(), -value),
                    RegionPointLocation::Boundary,
                ),
            ] {
                assert_eq!(
                    region
                        .classify_point_with_policy(&image.clone().into(), &policy)
                        .unwrap()
                        .into_value(),
                    Classification::Decided(expected)
                );
                assert_eq!(
                    region
                        .classify_point_with_policy(&exact.clone().into(), &policy)
                        .unwrap()
                        .into_value(),
                    Classification::Decided(expected)
                );
            }
        }
    }
}

/// Test spatial crossing ownership on full materialized rational spans.
#[test]
fn algebraic_native_ray_vertices_use_spatial_endpoint_ownership() {
    assert_algebraic_ray_spatial_endpoint_ownership(false);
}

/// Repeat the endpoint and winding checks with explicit retained ranges.
#[test]
fn algebraic_retained_ray_vertices_use_spatial_endpoint_ownership() {
    assert_algebraic_ray_spatial_endpoint_ownership(true);
}

/// Check half-open crossing ownership at a selected trim endpoint under reversal and either weight gauge.
#[test]
fn algebraic_ray_retains_selected_endpoint_ownership() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let alpha = sqrt_half_algebraic_parameter(&policy);
        let BezierParameter2::Algebraic(alpha_root) = &alpha else {
            panic!("sqrt(1/2) must remain algebraic");
        };
        for y_sign in [-1, 1] {
            let query_image = crate::tests::decided(
                RationalBezier2::try_new(vec![p(-1, 0), p(-1, y_sign)], vec![Real::one(); 2])
                    .unwrap()
                    .point_at_algebraic_parameter(alpha_root, &policy)
                    .unwrap(),
            );
            let Classification::Decided(query) = query_image.predicate_evaluator(&policy).unwrap()
            else {
                panic!("the query keeps its selected height")
            };
            for gauge in [Real::one(), -Real::one()] {
                let curve =
                    RationalBezier2::try_new(vec![p(0, 0), p(0, y_sign)], vec![gauge; 2]).unwrap();
                for at_start in [false, true] {
                    let range = if at_start {
                        CurveParameterRange2::new_validated(
                            alpha.clone().into(),
                            Real::one().into(),
                        )
                    } else {
                        CurveParameterRange2::new_validated(
                            Real::zero().into(),
                            alpha.clone().into(),
                        )
                    };
                    // The upward segment owns the positive side after
                    // alpha; the downward segment owns it before alpha.
                    let expected = match (y_sign, at_start) {
                        (1, true) => 1,
                        (-1, false) => -1,
                        _ => 0,
                    };
                    for reversed in [false, true] {
                        let fragment = AlgebraicRayRationalFragment2 {
                            curve: curve.clone(),
                            retained_range: Some(range.clone()),
                            reversed,
                        };
                        assert_eq!(
                            algebraic_point_rational_curve_ray_winding(
                                &fragment,
                                &query,
                                &Real::one(),
                                &Real::zero(),
                                &policy,
                            )
                            .unwrap(),
                            Classification::Decided(if reversed { -expected } else { expected }),
                            "selected endpoint: at_start={at_start}, y_sign={y_sign}, reversed={reversed}, policy={policy:?}",
                        );
                    }
                }
            }
        }
    }
}

/// A horizontal ray at (1/√2, 0) misses y=6(t−1/2)²+1/2.
/// Eight center bisections leave the sign split outstanding. A denied
/// split must not publish zero winding, even on a reversed fragment.
#[test]
fn retained_ray_winding_bernstein_sign_retry() {
    use hypersolve::work_budget::{WorkBudget, WorkKind, with_budget};
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let BezierParameter2::Algebraic(root) = sqrt_half_algebraic_parameter(&policy) else {
            panic!("the ray origin needs a selected abscissa");
        };
        let carrier =
            RationalBezier2::try_new(vec![p(0, 0), p(1, 0)], vec![Real::one(); 2]).unwrap();
        let image =
            RationalBezierAlgebraicPointImage2::from_parametric_source(carrier, root, &policy)
                .unwrap();
        let query = crate::tests::decided(image.predicate_evaluator(&policy).unwrap());
        assert!(matches!(
            query.retained_parameter(),
            BezierParameter2::Algebraic(_)
        ));
        for reversed in [false, true] {
            let fragment = AlgebraicRayRationalFragment2 {
                curve: RationalBezier2::try_new(
                    vec![p(2, 2), p(3, -1), p(4, 2)],
                    vec![Real::one(); 3],
                )
                .unwrap(),
                retained_range: Some(CurveParameterRange2::unit()),
                reversed,
            };
            let winding = || {
                algebraic_point_rational_curve_ray_winding(
                    &fragment,
                    &query,
                    &Real::one(),
                    &Real::zero(),
                    &policy,
                )
                .unwrap()
            };
            let limit = |refinements| WorkBudget {
                refinements,
                promotions: 0,
            };
            let denied = with_budget(limit(8), || {
                assert_eq!(
                    winding(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                );
            });
            assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
            assert_eq!(denied.usage.refinements, 8);
            let retry = with_budget(limit(9), winding);
            assert_eq!(retry.result.unwrap(), Classification::Decided(0));
            assert_eq!(retry.usage.refinements, 9);
        }
    }
}

/// A double contact contributes zero on the retained interval. A triple crossing changes sign under reversal.
#[test]
fn algebraic_retained_range_ray_winding_handles_crossing_multiplicity() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let alpha = sqrt_half_algebraic_parameter(&policy);
        let BezierParameter2::Algebraic(alpha_root) = &alpha else {
            panic!("sqrt(1/2) must remain algebraic");
        };
        let half = r!(1 / 2);
        let eighth = r!(1 / 8);
        let query_curve = RationalBezier2::try_new(
            vec![
                Point2::new(Real::zero(), half.clone()),
                Point2::new(Real::one(), half.clone()),
            ],
            vec![Real::one(); 2],
        )
        .expect("valid query carrier");
        let query = crate::tests::decided(
            query_curve
                .point_at_algebraic_parameter(alpha_root, &policy)
                .expect("selected query point"),
        );
        let query = match query.predicate_evaluator(&policy).unwrap() {
            Classification::Decided(query) => query,
            Classification::Uncertain(reason) => {
                panic!("selected query predicate: {reason:?}")
            }
        };
        let range = BezierParameterRange2::new_validated(
            alpha.clone().unit_complement().unwrap(),
            alpha.clone(),
        );
        let rational = |points: Vec<Point2>| {
            RationalBezier2::try_new(points.clone(), vec![Real::one(); points.len()])
                .expect("valid polynomial rational carrier")
        };
        let x = Real::from(2_i8);
        let double = rational(vec![
            Point2::new(x.clone(), Real::from(6_i8) * &eighth),
            Point2::new(x.clone(), Real::from(2_i8) * &eighth),
            Point2::new(x.clone(), Real::from(6_i8) * &eighth),
        ]);
        let triple = rational(vec![
            Point2::new(x.clone(), Real::from(3_i8) * &eighth),
            Point2::new(x.clone(), Real::from(5_i8) * &eighth),
            Point2::new(x.clone(), Real::from(3_i8) * &eighth),
            Point2::new(x.clone(), Real::from(5_i8) * &eighth),
        ]);
        let outside = rational(vec![
            Point2::new(x.clone(), Real::from(2_i8) * &eighth),
            Point2::new(x, Real::from(10_i8) * &eighth),
        ]);
        let winding = |curve: RationalBezier2, reversed: bool| {
            let fragment = AlgebraicRayRationalFragment2 {
                curve,
                retained_range: Some(CurveParameterRange2::from_bezier_range(range.clone())),
                reversed,
            };
            algebraic_point_rational_curve_ray_winding(
                &fragment,
                &query,
                &Real::one(),
                &Real::zero(),
                &policy,
            )
            .expect("exact retained-range winding")
        };
        assert_eq!(winding(double, false), Classification::Decided(0));
        assert_eq!(winding(triple.clone(), false), Classification::Decided(1));
        assert_eq!(winding(triple, true), Classification::Decided(-1));
        assert_eq!(winding(outside, false), Classification::Decided(0));
    }
}

/// Join the ends of two axis trims at 1/√2 and 1/√3 by a chord.
/// Retain both independent endpoint images in a reversible triangle.
fn independent_field_algebraic_chord_region(policy: &CurveContext, reversed: bool) -> CurveRegion2 {
    let x_parameter = positive_inverse_sqrt_parameter(2, policy);
    let y_parameter = positive_inverse_sqrt_parameter(3, policy);
    let x_source = BezierSubcurve2::Quadratic(
        QuadraticBezier2::from_line_segment(LineSeg2::try_new(p(0, 0), p(1, 0)).unwrap()).unwrap(),
    );
    let y_source = BezierSubcurve2::Quadratic(
        QuadraticBezier2::from_line_segment(LineSeg2::try_new(p(0, 0), p(0, 1)).unwrap()).unwrap(),
    );
    let endpoint_image = |source: &BezierSubcurve2, parameter: &BezierParameter2| {
        let BezierParameter2::Algebraic(parameter) = parameter else {
            panic!("the selected endpoint must remain algebraic");
        };
        crate::tests::decided(
            BezierAlgebraicEndpointImage2::from_source_curve(source, parameter, policy).unwrap(),
        )
    };
    let x_fragment = BezierSplitFragment2::RetainedBezier {
        reversed: false,
        start: BezierParameter2::Exact(Real::zero()),
        end: x_parameter.clone(),
        source_curve: x_source.clone(),
        start_image: None,
        end_image: Some(endpoint_image(&x_source, &x_parameter)),
    };
    let y_fragment = BezierSplitFragment2::RetainedBezier {
        reversed: true,
        start: BezierParameter2::Exact(Real::zero()),
        end: y_parameter.clone(),
        source_curve: y_source.clone(),
        start_image: None,
        end_image: Some(endpoint_image(&y_source, &y_parameter)),
    };
    let point_evidence = |source: &BezierSubcurve2, parameter: &BezierParameter2| {
        let source = RationalBezier2::try_from_subcurve(source).unwrap();
        crate::tests::decided(
            crate::rational_bezier_general::exact_contact_point_evidence(
                &source, parameter, policy,
            )
            .unwrap(),
        )
    };
    let chord = match crate::BezierAlgebraicChord2::try_new(
        point_evidence(&x_source, &x_parameter),
        point_evidence(&y_source, &y_parameter),
        policy,
    )
    .unwrap()
    {
        Classification::Decided(chord) => chord,
        Classification::Uncertain(reason) => {
            panic!("independent algebraic chord: {reason:?}")
        }
    };
    let mut fragments = vec![
        x_fragment,
        BezierSplitFragment2::AlgebraicChord(chord),
        y_fragment,
    ];
    let interior_side = if reversed {
        fragments = fragments
            .into_iter()
            .rev()
            .map(|fragment| fragment.reversed().expect("the exact triangle reverses"))
            .collect();
        CurveBoundaryInteriorSide2::Right
    } else {
        CurveBoundaryInteriorSide2::Left
    };
    let boundary = CurveRegionBoundaryLoop2::new(fragments, policy)
        .expect("the retained triangle must close by exact endpoint evidence");
    CurveRegion2::try_new_with_loop_topology(
        vec![boundary],
        vec![CurveRegionLoopRole::Material],
        vec![FillRule::NonZero],
        vec![interior_side],
    )
    .unwrap()
}

/// Use independent algebraic intercepts to construct exterior cuts on a triangle. Verify
/// the original edges, new lobe and connector for both a chamfer and a major-arc fillet.
#[test]
fn independent_field_corner_edits_preserve_normalized_sets() {
    let x_leg = q(1, 2).sqrt().unwrap();
    let y_leg = q(1, 3).sqrt().unwrap();
    let hypotenuse = q(5, 6).sqrt().unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let region = independent_field_algebraic_chord_region(&policy, reversed);
            // Vertex one is A=(sqrt(1/2),0) in forward order, and
            // B=(0,sqrt(1/3)) after reversal. Exchange axes so the
            // independent construction below uses V=(a,0) in both cases.
            let (a, b) = if reversed {
                (&y_leg, &x_leg)
            } else {
                (&x_leg, &y_leg)
            };
            let point = |x, y| {
                if reversed {
                    Point2::new(y, x)
                } else {
                    Point2::new(x, y)
                }
            };
            let direction_x = (a / &hypotenuse).unwrap();
            let direction_y = (b / &hypotenuse).unwrap();
            let assert_extended_set =
                |solutions: &[CurveRegion2],
                 operation: &str,
                 setback: &Real,
                 connector_sample: &Point2,
                 added_interior: &Point2| {
                    // The independent exterior contacts are V+L*e and V-L*d,
                    // where e=(1,0) and d=(-a,b)/sqrt(a^2+b^2).
                    let first_cut = point(a + setback, Real::zero());
                    let second_cut = point(a + setback * &direction_x, -(setback * &direction_y));
                    let mut found = false;
                    for_each_corner_region(solutions, |edited| {
                        assert!(edited.has_regularized_filled_left_topology(&policy));
                        let assert_location = |sample: &Point2, expected, label| {
                            let location = edited
                                .classify_point_with_policy(&sample.clone().into(), &policy)
                                .unwrap();
                            assert_eq!(location.certainty, CurveCertainty::Certified);
                            assert_eq!(
                                location.value,
                                Classification::Decided(expected),
                                "{operation}: {label}, reversed={reversed}, policy={policy:?}",
                            );
                        };
                        // Every candidate keeps these portions of the original
                        // triangle, regardless of how its boundary is split.
                        assert_location(
                            &Point2::new(q(1, 8), q(1, 8)),
                            RegionPointLocation::Inside,
                            "original interior",
                        );
                        assert_location(&p(2, 2), RegionPointLocation::Outside, "exterior");
                        assert_location(
                            &Point2::new(q(1, 8), Real::zero()),
                            RegionPointLocation::Boundary,
                            "original x axis",
                        );
                        assert_location(
                            &Point2::new(Real::zero(), q(1, 8)),
                            RegionPointLocation::Boundary,
                            "original y axis",
                        );
                        let has_cut = |cut: &Point2| {
                            edited.boundary_loops().iter().any(|boundary| {
                                boundary.fragments().iter().any(|fragment| {
                                    retained_fragment_has_exact_endpoint(fragment, cut)
                                })
                            })
                        };
                        if !has_cut(&first_cut) || !has_cut(&second_cut) {
                            return;
                        }
                        assert_location(&first_cut, RegionPointLocation::Boundary, "first cut");
                        assert_location(&second_cut, RegionPointLocation::Boundary, "second cut");
                        assert_location(
                            connector_sample,
                            RegionPointLocation::Boundary,
                            "connector",
                        );
                        assert_location(
                            added_interior,
                            RegionPointLocation::Inside,
                            "added interior",
                        );
                        found = true;
                    });
                    assert!(found, "the exact exterior corner lobe was lost");
                };
            let trim_chamfers = region
                .chamfer_loop_vertex_by_setbacks_with_policy(
                    0,
                    1,
                    q(1, 10),
                    q(1, 10),
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
                .expect("the endpoint-image/chord trim chamfer must decide")
                .into_value();
            let extended_chamfers = region
                .chamfer_loop_vertex_by_setbacks_with_policy(
                    0,
                    1,
                    q(1, 10),
                    q(1, 10),
                    CurveCornerMode2::TrimOrExtend,
                    &policy,
                )
                .expect("the endpoint-image/chord extension chamfer must decide");
            assert_eq!(extended_chamfers.certainty, CurveCertainty::Certified);
            assert!(
                extended_chamfers.value.candidate_count() > trim_chamfers.candidate_count(),
                "the promoted endpoint carrier must retain its incident ray"
            );
            // Midpoint of the two contacts, and centroid of their triangle
            // with V, certify the new straight connector and filled lobe.
            assert_extended_set(
                corner_regions(&extended_chamfers.value),
                "chamfer",
                &q(1, 10),
                &point(
                    a + (Real::one() + &direction_x) * q(1, 20),
                    -&direction_y * q(1, 20),
                ),
                &point(
                    a + (Real::one() + &direction_x) * q(1, 30),
                    -&direction_y * q(1, 30),
                ),
            );

            let radius = q(1, 100);
            let fillets = region
                .fillet_loop_vertex_with_policy(
                    0,
                    1,
                    &crate::CurveFillet2::new(radius.clone()),
                    CurveCornerMode2::TrimOrExtend,
                    &policy,
                )
                .expect("the endpoint-image/chord fillet must decide");
            assert_eq!(fillets.certainty, CurveCertainty::Certified);
            // The exterior circle has center (a+L,-r), with
            // L=r*(sqrt(a^2+b^2)+a)/b. Traversal requires its major arc,
            // which contains the far axis point (a+L+r,-r). One quarter
            // of the way from V to its center lies inside the new lobe.
            let tangent_setback = (&radius * (&hypotenuse + a) / b).unwrap();
            assert_extended_set(
                fillet_regions(&fillets.value),
                "fillet",
                &tangent_setback,
                &point(a + &tangent_setback + &radius, -&radius),
                &point(a + &tangent_setback * q(1, 4), -&radius * q(1, 4)),
            );
        }
    }
}

/// Follow a chord from the origin to (1/2, 1/√2), continue along (t², t)
/// to (1, 1) and close along the diagonal. Both incident pieces keep the
/// same selected corner when traversal reverses.
fn nonlinear_algebraic_endpoint_region(policy: &CurveContext, reversed: bool) -> CurveRegion2 {
    let alpha = positive_inverse_sqrt_parameter(2, policy);
    let BezierParameter2::Algebraic(alpha_root) = &alpha else {
        panic!("sqrt(1/2) must remain algebraic");
    };
    // P(t)=(t^2,t), represented as a quadratic Bezier. The retained span
    // starts at alpha, while its regular decreasing support contains
    // -alpha at exact squared distance 2 from the corner.
    let source = BezierSubcurve2::Quadratic(QuadraticBezier2::new(
        p(0, 0),
        Point2::new(Real::zero(), q(1, 2)),
        p(1, 1),
    ));
    let rational = RationalBezier2::try_from_subcurve(&source).unwrap();
    let corner = crate::tests::decided(
        crate::rational_bezier_general::exact_contact_point_evidence(&rational, &alpha, policy)
            .unwrap(),
    );
    let chord = match crate::BezierAlgebraicChord2::try_new(
        CurvePoint2::from(p(0, 0)),
        corner.clone(),
        policy,
    )
    .unwrap()
    {
        Classification::Decided(chord) => chord,
        Classification::Uncertain(reason) => panic!("endpoint chord: {reason:?}"),
    };
    let nonlinear = BezierSplitFragment2::RetainedBezier {
        reversed: false,
        start: alpha.clone(),
        end: BezierParameter2::Exact(Real::one()),
        source_curve: source.clone(),
        start_image: Some(crate::tests::decided(
            BezierAlgebraicEndpointImage2::from_source_curve(&source, alpha_root, policy).unwrap(),
        )),
        end_image: None,
    };
    let closure = BezierSplitFragment2::Materialized {
        start: BezierParameter2::Exact(Real::zero()),
        end: BezierParameter2::Exact(Real::one()),
        curve: BezierSubcurve2::Quadratic(
            QuadraticBezier2::from_line_segment(LineSeg2::try_new(p(1, 1), p(0, 0)).unwrap())
                .unwrap(),
        ),
    };
    let mut fragments = vec![
        BezierSplitFragment2::AlgebraicChord(chord),
        nonlinear,
        closure,
    ];
    let interior_side = if reversed {
        fragments = fragments
            .into_iter()
            .rev()
            .map(|fragment| fragment.reversed().expect("the endpoint loop reverses"))
            .collect();
        CurveBoundaryInteriorSide2::Left
    } else {
        CurveBoundaryInteriorSide2::Right
    };
    let boundary = CurveRegionBoundaryLoop2::new(fragments, policy)
        .expect("the nonlinear algebraic endpoint loop closes");
    CurveRegion2::try_new_with_loop_topology(
        vec![boundary],
        vec![CurveRegionLoopRole::Material],
        vec![FillRule::NonZero],
        vec![interior_side],
    )
    .unwrap()
}

/// With a √2 setback, extending a nonlinear side adds chamfer candidates. Check
/// retention of the side and trace reuse of the correlated chord certificate.
#[test]
fn nonlinear_algebraic_endpoint_chamfer_uses_complete_incident_ray() {
    let setback = Real::from(2_i8).sqrt().unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let region = nonlinear_algebraic_endpoint_region(&policy, reversed);
            let corner = if reversed { 2 } else { 1 };
            let (previous_setback, next_setback) = if reversed {
                (setback.clone(), Real::zero())
            } else {
                (Real::zero(), setback.clone())
            };
            let trim = region
                .chamfer_loop_vertex_by_setbacks_with_policy(
                    0,
                    corner,
                    previous_setback.clone(),
                    next_setback.clone(),
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
                .expect("the finite nonlinear endpoint search must decide")
                .into_value();
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::reset();
            let extended_work = || {
                region.chamfer_loop_vertex_by_setbacks_with_policy(
                    0,
                    corner,
                    previous_setback,
                    next_setback,
                    CurveCornerMode2::TrimOrExtend,
                    &policy,
                )
            };
            #[cfg(feature = "dispatch-trace")]
            let extended = hyperreal::dispatch_trace::with_recording(extended_work);
            #[cfg(not(feature = "dispatch-trace"))]
            let extended = extended_work();
            #[cfg(feature = "dispatch-trace")]
            let trace = hyperreal::dispatch_trace::take_trace();
            let extended = extended
                .unwrap_or_else(|error| {
                    panic!(
                        "the nonlinear algebraic endpoint ray must extend: policy={policy:?}, reversed={reversed}, error={error:?}"
                    )
                });
            assert_eq!(extended.certainty, CurveCertainty::Certified);
            assert!(extended.value.candidate_count() > trim.candidate_count());
            #[cfg(feature = "dispatch-trace")]
            assert!(
                trace.path_count(
                    "hypercurve",
                    "curve-region-retained-chamfer",
                    "certified-cut-chord",
                ) > 0,
                "the chamfer must reuse its original correlated cut evidence: {trace:?}",
            );
            for_each_corner_region(corner_regions(&extended.value), |edited| {
                assert!(
                    edited.boundary_loops()[0]
                        .fragments()
                        .iter()
                        .any(|fragment| {
                            matches!(
                                fragment,
                                BezierSplitFragment2::RetainedBezier { .. }
                                    | BezierSplitFragment2::AnalyticParallel(_)
                                    | BezierSplitFragment2::SelectedFiber(_)
                            )
                        })
                );
            });
        }
    }
}

/// Extend a radius-1/10 fillet past algebraic endpoints. Check the surviving parabola by
/// its homogeneous identity XW = Y² and locate material in the exterior lobe.
#[test]
fn nonlinear_algebraic_endpoint_fillet_uses_complete_incident_domain() {
    let radius = q(1, 10);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let region = nonlinear_algebraic_endpoint_region(&policy, reversed);
            let corner = if reversed { 2 } else { 1 };
            let trim_work = || {
                region.fillet_loop_vertex_with_policy(
                    0,
                    corner,
                    &crate::CurveFillet2::new(radius.clone()),
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
            };
            #[cfg(feature = "dispatch-trace")]
            let trim = hyperreal::dispatch_trace::with_recording(trim_work);
            #[cfg(not(feature = "dispatch-trace"))]
            let trim = trim_work();
            let trim = trim
                .unwrap_or_else(|error| {
                    #[cfg(feature = "dispatch-trace")]
                    eprintln!(
                        "nonlinear endpoint fillet dispatch: {:?}",
                        hyperreal::dispatch_trace::take_trace()
                    );
                    panic!("the finite nonlinear endpoint fillet must decide: {error:?}");
                })
                .into_value();
            let extended = region
                .fillet_loop_vertex_with_policy(
                    0,
                    corner,
                    &crate::CurveFillet2::new(radius.clone()),
                    CurveCornerMode2::TrimOrExtend,
                    &policy,
                )
                .unwrap_or_else(|error| {
                    panic!(
                        "the nonlinear algebraic endpoint fillet domain must decide: policy={policy:?}, reversed={reversed}, error={error:?}"
                    )
                });
            assert_eq!(extended.certainty, CurveCertainty::Certified);
            assert!(extended.value.solutions().len() > { trim.solutions().len() });
            let mut found_exterior_lobe = false;
            for_each_corner_region(fillet_regions(&extended.value), |edited| {
                assert!(edited.has_regularized_filled_left_topology(&policy));
                let fragments = edited
                    .boundary_loops()
                    .iter()
                    .flat_map(|boundary| boundary.fragments())
                    .collect::<Vec<_>>();
                // The incident parabola may now retain local selected
                // cuts. Its carrier spelling is immaterial: verify the
                // homogeneous identity X*W = Y^2 on the surviving source.
                assert!(
                    fragments.iter().any(|fragment| {
                        let parallel = match fragment {
                            BezierSplitFragment2::RetainedBezier { source_curve, .. } => {
                                BezierParallel2::from_source(
                                    BezierParallelSource2::Rational(
                                        RationalBezier2::try_from_subcurve(source_curve).unwrap(),
                                    ),
                                    Real::zero(),
                                )
                                .unwrap()
                            }
                            BezierSplitFragment2::AnalyticParallel(fragment) => {
                                fragment.parallel().clone()
                            }
                            BezierSplitFragment2::SelectedFiber(fragment) => {
                                fragment.parallel_carrier().unwrap()
                            }
                            _ => return false,
                        };
                        if is_zero(parallel.distance(), &CurveContext::STRICT) != Some(true) {
                            return false;
                        }
                        let source = match parallel.source() {
                            BezierParallelSource2::Quadratic(source) => {
                                RationalBezier2::try_from_subcurve(&BezierSubcurve2::Quadratic(
                                    source.clone(),
                                ))
                                .unwrap()
                            }
                            BezierParallelSource2::Rational(source) => source.clone(),
                            BezierParallelSource2::Cubic(_) => return false,
                        };
                        let power = source.homogeneous_power_basis().unwrap();
                        if source.degree() != 2
                            || power
                                .weight
                                .iter()
                                .skip(1)
                                .any(|weight| is_zero(weight, &CurveContext::STRICT) != Some(true))
                            || !matches!(
                                power.y_numerator.get(1).and_then(|coefficient| {
                                    real_sign(coefficient, &CurveContext::STRICT)
                                }),
                                Some(RealSign::Positive | RealSign::Negative)
                            )
                        {
                            return false;
                        }
                        let mut equation = vec![Real::zero(); 2 * source.degree() + 1];
                        for (i, x) in power.x_numerator.iter().enumerate() {
                            for (j, weight) in power.weight.iter().enumerate() {
                                equation[i + j] += x * weight;
                            }
                        }
                        for (i, y) in power.y_numerator.iter().enumerate() {
                            for (j, other_y) in power.y_numerator.iter().enumerate() {
                                equation[i + j] -= y * other_y;
                            }
                        }
                        equation
                            .iter()
                            .all(|value| is_zero(value, &CurveContext::STRICT) == Some(true))
                    }),
                    "the exact incident parabola must survive the edit"
                );
                assert!(
                    fragments.iter().any(|fragment| matches!(
                        fragment,
                        BezierSplitFragment2::AlgebraicCuspSemicircle(_)
                            | BezierSplitFragment2::Materialized {
                                curve: BezierSubcurve2::RationalQuadratic(_),
                                ..
                            }
                    )),
                    "the normalized candidate must retain its fillet: policy={policy:?}, reversed={reversed}, loops={}",
                    edited.boundary_loops().len(),
                );
                let classify = |point: Point2| {
                    let outcome = edited
                        .classify_point_with_policy(&point.clone().into(), &policy)
                        .unwrap();
                    assert_eq!(outcome.certainty, CurveCertainty::Certified);
                    outcome.into_value()
                };
                // The radius-1/10 circle on the left of both supports
                // has a unique contact 69/100 < t < 7/10 < alpha. Its
                // line contact lies beyond alpha, so both incident ends
                // extend. The CCW exterior lobe meets the original CW
                // region at the corner; nonzero fill must retain both.
                // The first fixed witness lies strictly inside this disk.
                match classify(Point2::new(q(9, 20), q(3, 4))) {
                    Classification::Decided(RegionPointLocation::Inside) => {
                        found_exterior_lobe = true;
                        for (point, expected) in [
                            (
                                Point2::new(q(49, 100), q(7, 10)),
                                RegionPointLocation::Boundary,
                            ),
                            (
                                Point2::new(q(9, 16), q(3, 4)),
                                RegionPointLocation::Boundary,
                            ),
                            (Point2::new(q(1, 2), q(3, 5)), RegionPointLocation::Inside),
                            (
                                Point2::new(q(197, 400), q(7, 10)),
                                RegionPointLocation::Outside,
                            ),
                        ] {
                            assert_eq!(classify(point), Classification::Decided(expected));
                        }
                    }
                    Classification::Decided(
                        RegionPointLocation::Boundary | RegionPointLocation::Outside,
                    ) => {}
                    Classification::Uncertain(reason) => {
                        panic!("the exact exterior-lobe witness must classify: {reason:?}")
                    }
                }
            });
            assert!(
                found_exterior_lobe,
                "the admissible exterior fillet lobe must survive"
            );
        }
    }
}

/// Offset a boundary with nonlinear algebraic endpoints by 1/100 in either traversal.
/// Require a nonempty classified result containing an analytic parallel.
#[test]
fn nonlinear_algebraic_endpoint_images_reenter_exact_offset_kernel() {
    let distance = q(1, 100);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let region = nonlinear_algebraic_endpoint_region(&policy, reversed);
            let offset =
                region.offset_with_policy(distance.clone(), &OffsetCornerStyle2::Bevel, &policy);
            let offset = offset.unwrap_or_else(|error| {
                panic!(
                    "the nonlinear algebraic-endpoint offset must decide: policy={policy:?}, reversed={reversed}, error={error:?}"
                )
            });
            assert_eq!(offset.certainty, CurveCertainty::Certified);
            assert!(!offset.value.is_empty());
            assert_eq!(
                offset
                    .value
                    .classify_point_with_policy(&p(2, 2).into(), &policy)
                    .unwrap()
                    .value,
                Classification::Decided(RegionPointLocation::Outside),
            );
            assert!(offset.value.boundary_loops().iter().any(|boundary| {
                boundary
                    .fragments()
                    .iter()
                    .any(|fragment| matches!(fragment, BezierSplitFragment2::AnalyticParallel(_)))
            }));
        }
    }
}

/// Close the region with a chord joining independent algebraic fields. Check interior,
/// exterior and boundary classifications against exact points.
#[test]
fn independent_field_algebraic_chord_closes_and_classifies_a_region() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let region = independent_field_algebraic_chord_region(&policy, false);
        let tenth = r!(1 / 10);
        assert_eq!(
            region
                .classify_point_with_policy(&Point2::new(tenth.clone(), tenth).into(), &policy)
                .unwrap()
                .into_value(),
            Classification::Decided(RegionPointLocation::Inside)
        );
        assert_eq!(
            region
                .classify_point_with_policy(&p(1, 1).into(), &policy)
                .unwrap()
                .into_value(),
            Classification::Decided(RegionPointLocation::Outside)
        );
        assert_eq!(
            region
                .classify_point_with_policy(&p(0, 0).into(), &policy)
                .unwrap()
                .into_value(),
            Classification::Decided(RegionPointLocation::Boundary)
        );
    }
}

/// Certify a collinear overlap with a nonzero parallel in either traversal. Require
/// complete evidence and trace use of the regular rational component.
#[test]
fn independent_field_chord_publishes_nonzero_parallel_line_overlap() {
    let tenth = r!(1 / 10);
    let high = r!(2 / 3);
    let low = r!(3 / 5);
    let independent_parallel = QuadraticBezier2::from_line_segment(
        LineSeg2::try_new(
            Point2::new(-tenth.clone(), r!(1 / 2).sqrt().unwrap()),
            Point2::new(-tenth.clone(), r!(1 / 3).sqrt().unwrap()),
        )
        .unwrap(),
    )
    .unwrap()
    .parallel_left(tenth.clone())
    .unwrap();
    let parallel = QuadraticBezier2::from_line_segment(
        LineSeg2::try_new(
            Point2::new(-tenth.clone(), high.clone()),
            Point2::new(-tenth.clone(), low.clone()),
        )
        .unwrap(),
    )
    .unwrap()
    .parallel_left(tenth.clone())
    .unwrap();
    let Classification::Decided(parallel_start) = parallel
        .point_at_with_policy(&Real::zero(), &CurveContext::STRICT)
        .unwrap()
    else {
        panic!("the retained source line must have an exact parallel start");
    };
    let Classification::Decided(parallel_end) = parallel
        .point_at_with_policy(&Real::one(), &CurveContext::STRICT)
        .unwrap()
    else {
        panic!("the retained source line must have an exact parallel end");
    };
    let outer_start = Point2::new(tenth.clone(), high);
    let outer_end = Point2::new(tenth.clone(), low);
    let line = |start, end| BezierSplitFragment2::Materialized {
        start: BezierParameter2::Exact(Real::zero()),
        end: BezierParameter2::Exact(Real::one()),
        curve: BezierSubcurve2::Quadratic(
            QuadraticBezier2::from_line_segment(LineSeg2::try_new(start, end).unwrap()).unwrap(),
        ),
    };
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        assert!(matches!(
            independent_parallel
                .exact_rational_parallel_component(&policy)
                .unwrap(),
            Classification::Decided(Some(_))
        ));
        let Classification::Decided(analysis) = independent_parallel
            .singularity_analysis_with_policy(&CurveParameterRange2::unit(), &policy)
            .unwrap()
        else {
            panic!("retained line provenance must certify constant nonzero speed");
        };
        assert!(analysis.source_singularities().is_empty());
        assert!(analysis.parallel_cusps().is_empty());
        let y_source = BezierSubcurve2::Quadratic(
            QuadraticBezier2::from_line_segment(LineSeg2::try_new(p(0, 0), p(0, 1)).unwrap())
                .unwrap(),
        );
        let y_rational = RationalBezier2::try_from_subcurve(&y_source).unwrap();
        let lower_parameter = positive_inverse_sqrt_parameter(3, &policy);
        let upper_parameter = positive_inverse_sqrt_parameter(2, &policy);
        let algebraic_point = |parameter: &BezierParameter2| {
            crate::tests::decided(
                crate::rational_bezier_general::exact_contact_point_evidence(
                    &y_rational,
                    parameter,
                    &policy,
                )
                .unwrap(),
            )
        };
        let vertices = [
            algebraic_point(&lower_parameter),
            CurvePoint2::from(p(1, 0)),
            CurvePoint2::from(p(1, 1)),
            algebraic_point(&upper_parameter),
        ];
        let region_fragments = (0..vertices.len())
            .map(|index| {
                let next = (index + 1) % vertices.len();
                let Classification::Decided(chord) = crate::BezierAlgebraicChord2::try_new(
                    vertices[index].clone(),
                    vertices[next].clone(),
                    &policy,
                )
                .unwrap() else {
                    panic!("the independent-field polygon chord must construct");
                };
                BezierSplitFragment2::AlgebraicChord(chord)
            })
            .collect::<Vec<_>>();
        assert!(matches!(
            parallel
                .exact_rational_parallel_component(&CurveContext::STRICT)
                .unwrap(),
            Classification::Decided(Some(_))
        ));
        let Classification::Decided(parallel_fragment) = crate::BezierParallelFragment2::try_new(
            parallel.clone(),
            BezierParameterRange2::from_exact(Real::zero(), Real::one()),
            &policy,
        )
        .unwrap() else {
            panic!("the exact PH parallel span must remain regular");
        };
        let cutter = CurveRegion2::try_new_with_loop_topology(
            vec![
                CurveRegionBoundaryLoop2::new(
                    vec![
                        BezierSplitFragment2::AnalyticParallel(parallel_fragment),
                        line(parallel_end.clone(), outer_end.clone()),
                        line(outer_end.clone(), outer_start.clone()),
                        line(outer_start.clone(), parallel_start.clone()),
                    ],
                    &policy,
                )
                .expect("the exact parallel strip closes"),
            ],
            vec![CurveRegionLoopRole::Material],
            vec![FillRule::NonZero],
            vec![CurveBoundaryInteriorSide2::Left],
        )
        .expect("the exact parallel strip has authored topology");
        for reversed in [false, true] {
            let (fragments, interior_side) = if reversed {
                (
                    region_fragments
                        .clone()
                        .into_iter()
                        .rev()
                        .map(|fragment| fragment.reversed().unwrap())
                        .collect(),
                    CurveBoundaryInteriorSide2::Right,
                )
            } else {
                (region_fragments.clone(), CurveBoundaryInteriorSide2::Left)
            };
            let region = CurveRegion2::try_new_with_loop_topology(
                vec![CurveRegionBoundaryLoop2::new(fragments, &policy).unwrap()],
                vec![CurveRegionLoopRole::Material],
                vec![FillRule::NonZero],
                vec![interior_side],
            )
            .unwrap();
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::reset();
            let work = || region.intersect_boundaries_with_policy(&cutter, &policy);
            #[cfg(feature = "dispatch-trace")]
            let evidence = hyperreal::dispatch_trace::with_recording(work);
            #[cfg(not(feature = "dispatch-trace"))]
            let evidence = work();
            #[cfg(feature = "dispatch-trace")]
            let trace = hyperreal::dispatch_trace::take_trace();
            #[cfg(feature = "dispatch-trace")]
            let evidence = evidence.unwrap_or_else(|error| {
                panic!("the coincident chord/parallel relation is exact: {error:?}; {trace:?}")
            });
            #[cfg(not(feature = "dispatch-trace"))]
            let evidence = evidence.expect("the coincident chord/parallel relation is exact");
            #[cfg(feature = "dispatch-trace")]
            assert!(
                evidence.value.is_complete(),
                "{:?}; {trace:?}",
                evidence.value.blockers()
            );
            #[cfg(not(feature = "dispatch-trace"))]
            assert!(
                evidence.value.is_complete(),
                "{:?}",
                evidence.value.blockers()
            );
            assert!(!evidence.value.overlaps().is_empty());
            #[cfg(feature = "dispatch-trace")]
            assert!(
                trace.path_count(
                    "hypercurve",
                    "algebraic-chord-pair",
                    "analytic-parallel-strict-rational-component",
                ) > 0,
                "the exact analytic component must reuse rational overlap authority: {trace:?}",
            );
            #[cfg(feature = "dispatch-trace")]
            assert!(
                trace.path_count(
                    "hypercurve",
                    "algebraic-chord-pair",
                    "collinear-overlap-complete",
                ) > 0,
                "the positive-dimensional support must be certified before overlap mapping: {trace:?}",
            );
            let booleans = region
                .boolean_regions_with_policy(&cutter, &policy)
                .expect("the shared chord/parallel boundary must regularize");
            assert_eq!(booleans.certainty, CurveCertainty::Certified);
        }
    }
}

/// Intersect a chord without a represented line with a nonrational parallel. Verify a
/// transverse contact, complete evidence and nonempty Boolean intersection and
/// difference.
#[test]
fn independent_field_chord_crosses_a_genuine_analytic_parallel_boolean() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let triangle = independent_field_algebraic_chord_region(&policy, reversed);
            let chord = triangle.boundary_loops()[0]
                .fragments()
                .iter()
                .find_map(|fragment| match fragment {
                    BezierSplitFragment2::AlgebraicChord(chord) => Some(chord),
                    _ => None,
                })
                .expect("the retained triangle has one algebraic chord");
            assert!(chord.exact_line().is_none());
            assert!(
                chord
                    .strict_provenance_support_line(&policy)
                    .unwrap()
                    .is_none()
            );

            let quarter = r!(1 / 4);
            let twentieth = r!(1 / 20);
            let source = QuadraticBezier2::new(
                p(-1, 0),
                Point2::new(Real::zero(), -quarter),
                Point2::new(Real::one(), r!(1 / 2)),
            );
            let parallel = source
                .parallel_left(twentieth)
                .expect("the regular non-PH source has an exact analytic parallel");
            assert!(matches!(
                parallel
                    .exact_rational_parallel_component(&CurveContext::STRICT)
                    .unwrap(),
                Classification::Decided(None)
            ));
            let contacts = match chord.parallel_intersections(&parallel, &policy).unwrap() {
                Classification::Decided(
                    crate::bezier_offset::BezierAlgebraicChordParallelIntersections2::Contacts(
                        contacts,
                    ),
                ) => contacts,
                result => panic!("the retained chord/parallel solve must complete: {result:?}"),
            };
            assert!(!contacts.is_empty());
            assert!(
                contacts
                    .iter()
                    .any(|candidate| candidate.tangent_cross_sign() != RealSign::Zero)
            );

            let endpoint =
                |parameter: Real| match parallel.point_at_with_policy(&parameter, &policy).unwrap()
                {
                    Classification::Decided(point) => point,
                    Classification::Uncertain(reason) => {
                        panic!("an exact analytic endpoint must evaluate: {reason:?}")
                    }
                };
            let lower_left = endpoint(Real::zero());
            let lower_right = endpoint(Real::one());
            let top = if compare_reals(lower_left.y(), lower_right.y(), &policy)
                == Some(std::cmp::Ordering::Greater)
            {
                lower_left.y() + Real::from(2_i8)
            } else {
                lower_right.y() + Real::from(2_i8)
            };
            let upper_left = Point2::new(lower_left.x().clone(), top.clone());
            let upper_right = Point2::new(lower_right.x().clone(), top);
            let Classification::Decided(bottom) = crate::BezierParallelFragment2::try_new(
                parallel,
                BezierParameterRange2::from_exact(Real::zero(), Real::one()),
                &policy,
            )
            .unwrap() else {
                panic!("the complete analytic cutter span must be regular");
            };
            let line = |start, end| BezierSplitFragment2::Materialized {
                start: BezierParameter2::Exact(Real::zero()),
                end: BezierParameter2::Exact(Real::one()),
                curve: BezierSubcurve2::Quadratic(
                    QuadraticBezier2::from_line_segment(LineSeg2::try_new(start, end).unwrap())
                        .unwrap(),
                ),
            };
            let cutter = CurveRegion2::try_new_with_loop_topology(
                vec![
                    CurveRegionBoundaryLoop2::new(
                        vec![
                            BezierSplitFragment2::AnalyticParallel(bottom),
                            line(lower_right.clone(), upper_right.clone()),
                            line(upper_right, upper_left.clone()),
                            line(upper_left, lower_left),
                        ],
                        &policy,
                    )
                    .expect("the analytic cutter closes exactly"),
                ],
                vec![CurveRegionLoopRole::Material],
                vec![FillRule::NonZero],
                vec![CurveBoundaryInteriorSide2::Left],
            )
            .expect("the analytic cutter has authored topology");
            let evidence = triangle
                .intersect_boundaries_with_policy(&cutter, &policy)
                .expect("the retained chord/analytic carrier pair remains exact");
            assert!(
                evidence.value.is_complete(),
                "the retained chord/analytic intersection must complete: {:?}",
                evidence.value.blockers()
            );
            let booleans = triangle
                .boolean_regions_with_policy(&cutter, &policy)
                .expect("the retained chord/analytic Boolean must complete");
            assert_eq!(booleans.certainty, CurveCertainty::Certified);
            assert!(!booleans.value.intersection().is_empty());
            assert!(!booleans.value.difference().is_empty());
        }
    }
}

/// Recover a transverse endpoint contact with a nonrational parallel. Check its exact
/// chord parameter again after reversal.
#[test]
fn independent_field_chord_replays_a_genuine_parallel_endpoint_contact() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let parallel_parameter = positive_inverse_sqrt_parameter(2, &policy);
        let independent_parameter = positive_inverse_sqrt_parameter(3, &policy);
        let half = r!(1 / 2);
        let three_quarters = r!(3 / 4);
        let endpoint_source = RationalBezier2::try_new(
            vec![
                Point2::new(Real::zero(), half.clone()),
                Point2::new(three_quarters, half.clone()),
            ],
            vec![Real::one(); 2],
        )
        .expect("the selected parallel endpoint source is valid");
        let independent_source =
            RationalBezier2::try_new(vec![p(0, 0), p(0, 1)], vec![Real::one(); 2])
                .expect("the independent selected endpoint source is valid");
        let selected_point = |source: &RationalBezier2, parameter: &BezierParameter2| {
            let BezierParameter2::Algebraic(parameter) = parameter else {
                panic!("the selected endpoint parameter must remain algebraic");
            };
            CurvePoint2::from(crate::tests::decided(
                source
                    .point_at_algebraic_parameter(parameter, &policy)
                    .expect("the selected endpoint image is exact"),
            ))
        };
        let chord = match crate::BezierAlgebraicChord2::try_new(
            selected_point(&endpoint_source, &parallel_parameter),
            selected_point(&independent_source, &independent_parameter),
            &policy,
        )
        .unwrap()
        {
            Classification::Decided(chord) => chord,
            Classification::Uncertain(reason) => {
                panic!("the independent endpoint chord must construct: {reason:?}")
            }
        };

        let three_halves = r!(3 / 2);
        let distance = (three_halves.sqrt().unwrap() / Real::from(4_i8)).unwrap();
        let source = QuadraticBezier2::new(
            p(0, 0),
            Point2::new(half.clone(), Real::zero()),
            Point2::new(Real::one(), half),
        );
        let parallel = source
            .parallel_left(distance)
            .expect("the regular quadratic has an exact analytic parallel");
        assert!(matches!(
            parallel
                .exact_rational_parallel_component(&CurveContext::STRICT)
                .unwrap(),
            Classification::Decided(None)
        ));

        for reversed in [false, true] {
            let chord = if reversed {
                chord.reversed().unwrap()
            } else {
                chord.clone()
            };
            assert!(chord.exact_line().is_none());
            assert!(
                chord
                    .strict_provenance_support_line(&policy)
                    .unwrap()
                    .is_none()
            );
            let contacts = match chord.parallel_intersections(&parallel, &policy).unwrap() {
                Classification::Decided(
                    crate::bezier_offset::BezierAlgebraicChordParallelIntersections2::Contacts(
                        contacts,
                    ),
                ) => contacts,
                result => panic!("the endpoint chord/parallel solve must complete: {result:?}"),
            };
            let contact = contacts
                .iter()
                .find(|contact| {
                    contact
                        .parallel_parameter()
                        .cmp_by_refinement(&parallel_parameter.clone().into(), &policy)
                        .unwrap()
                        == Classification::Decided(std::cmp::Ordering::Equal)
                })
                .expect("the exact parallel parameter reaches the chord endpoint");
            let endpoint = if reversed {
                chord.end_parameter()
            } else {
                chord.start_parameter()
            };
            assert_eq!(
                contact
                    .chord_parameter()
                    .cmp_by_refinement(&endpoint, &policy)
                    .unwrap(),
                Classification::Decided(std::cmp::Ordering::Equal),
            );
            assert_ne!(contact.tangent_cross_sign(), RealSign::Zero);
        }
    }
}

/// End the zero parallel of (t, t²/2) at t = 1/2. Connect to (0, 1/√3)
/// by a chord with neither a scalar line nor a provenance support line,
/// then close back to the parallel's start.
fn nonrepresented_chord_parallel_corner_region(
    policy: &CurveContext,
    reversed: bool,
) -> CurveRegion2 {
    let half = r!(1 / 2);
    let parallel_parameter = BezierParameter2::Exact(half.clone());
    let independent_parameter = positive_inverse_sqrt_parameter(3, policy);
    let source = QuadraticBezier2::new(
        p(0, 0),
        Point2::new(half.clone(), Real::zero()),
        Point2::new(Real::one(), half.clone()),
    );
    let parallel = source.parallel_left(Real::zero()).unwrap();
    let parallel_endpoint = match parallel.point_at_with_policy(&half, policy).unwrap() {
        Classification::Decided(point) => CurvePoint2::from(point),
        Classification::Uncertain(reason) => panic!("parallel endpoint: {reason:?}"),
    };
    let independent_source =
        RationalBezier2::try_new(vec![p(0, 0), p(0, 1)], vec![Real::one(); 2]).unwrap();
    let independent_point = {
        let BezierParameter2::Algebraic(parameter) = &independent_parameter else {
            panic!("the independent endpoint parameter must remain algebraic");
        };
        CurvePoint2::from(crate::tests::decided(
            independent_source
                .point_at_algebraic_parameter(parameter, policy)
                .unwrap(),
        ))
    };
    let chord =
        match crate::BezierAlgebraicChord2::try_new(parallel_endpoint, independent_point, policy)
            .unwrap()
        {
            Classification::Decided(chord) => chord,
            Classification::Uncertain(reason) => panic!("independent chord: {reason:?}"),
        };
    assert!(chord.exact_line().is_none());
    assert!(
        chord
            .strict_provenance_support_line(policy)
            .unwrap()
            .is_none()
    );
    let range = match BezierParameterRange2::try_new_with_policy(
        BezierParameter2::Exact(Real::zero()),
        parallel_parameter.clone(),
        policy,
    )
    .unwrap()
    {
        Classification::Decided(range) => range,
        Classification::Uncertain(reason) => panic!("parallel range: {reason:?}"),
    };
    let parallel_fragment =
        match crate::BezierParallelFragment2::try_new(parallel.clone(), range, policy).unwrap() {
            Classification::Decided(fragment) => fragment,
            Classification::Uncertain(reason) => panic!("parallel fragment: {reason:?}"),
        };
    let parallel_start =
        CurvePoint2::from(crate::bezier_offset::BezierAnalyticParallelPoint2::new(
            parallel,
            BezierParameter2::Exact(Real::zero()),
            policy,
        ));
    let closing =
        match crate::BezierAlgebraicChord2::try_new(chord.end().clone(), parallel_start, policy)
            .unwrap()
        {
            Classification::Decided(chord) => chord,
            Classification::Uncertain(reason) => panic!("closing chord: {reason:?}"),
        };
    let mut fragments = vec![
        BezierSplitFragment2::AnalyticParallel(parallel_fragment),
        BezierSplitFragment2::AlgebraicChord(chord),
        BezierSplitFragment2::AlgebraicChord(closing),
    ];
    let interior_side = if reversed {
        fragments = fragments
            .into_iter()
            .rev()
            .map(|fragment| fragment.reversed().unwrap())
            .collect();
        CurveBoundaryInteriorSide2::Right
    } else {
        CurveBoundaryInteriorSide2::Left
    };
    CurveRegion2::try_new_with_loop_topology(
        vec![
            CurveRegionBoundaryLoop2::try_new_from_certified_connected_chain(
                fragments, None, policy,
            )
            .unwrap(),
        ],
        vec![CurveRegionLoopRole::Material],
        vec![FillRule::NonZero],
        vec![interior_side],
    )
    .unwrap()
}

/// Meet the incoming horizontal line at the origin with a chord to
/// (1/√2, 1/2). Require the selected endpoint to prevent both scalar
/// and provenance line shortcuts.
fn nonrepresented_chord_line_corner_region(policy: &CurveContext, reversed: bool) -> CurveRegion2 {
    let half = r!(1 / 2);
    let selected_parameter = positive_inverse_sqrt_parameter(2, policy);
    let source = RationalBezier2::try_new(
        vec![p(0, 0), Point2::new(half, Real::zero()), p(1, 1)],
        vec![Real::one(); 3],
    )
    .unwrap();
    let selected_point = crate::tests::decided(
        crate::rational_bezier_general::exact_contact_point_evidence(
            &source,
            &selected_parameter,
            policy,
        )
        .unwrap(),
    );
    let corner = CurvePoint2::from(p(0, 0));
    let chord =
        match crate::BezierAlgebraicChord2::try_new(corner.clone(), selected_point.clone(), policy)
            .unwrap()
        {
            Classification::Decided(chord) => chord,
            Classification::Uncertain(reason) => panic!("independent corner chord: {reason:?}"),
        };
    assert!(chord.exact_line().is_none());
    assert!(
        chord
            .strict_provenance_support_line(policy)
            .unwrap()
            .is_none()
    );
    let line = LineSeg2::try_new(p(-1, 0), p(0, 0)).unwrap();
    let closing = match crate::BezierAlgebraicChord2::try_new(
        selected_point,
        CurvePoint2::from(p(-1, 0)),
        policy,
    )
    .unwrap()
    {
        Classification::Decided(chord) => chord,
        Classification::Uncertain(reason) => panic!("independent closing chord: {reason:?}"),
    };
    let mut fragments = vec![
        BezierSplitFragment2::Materialized {
            start: BezierParameter2::Exact(Real::zero()),
            end: BezierParameter2::Exact(Real::one()),
            curve: BezierSubcurve2::Quadratic(QuadraticBezier2::from_line_segment(line).unwrap()),
        },
        BezierSplitFragment2::AlgebraicChord(chord),
        BezierSplitFragment2::AlgebraicChord(closing),
    ];
    let interior_side = if reversed {
        fragments = fragments
            .into_iter()
            .rev()
            .map(|fragment| fragment.reversed().unwrap())
            .collect();
        CurveBoundaryInteriorSide2::Right
    } else {
        CurveBoundaryInteriorSide2::Left
    };
    CurveRegion2::try_new_with_loop_topology(
        vec![
            CurveRegionBoundaryLoop2::try_new_from_certified_connected_chain(
                fragments, None, policy,
            )
            .unwrap(),
        ],
        vec![CurveRegionLoopRole::Material],
        vec![FillRule::NonZero],
        vec![interior_side],
    )
    .unwrap()
}

/// Translate a selected diagonal point by unit axis steps to make a
/// right angle. Keep certified unit directions without scalar support
/// lines, then close the triangle with an oblique chord.
fn nonrepresented_cardinal_chord_pair_corner_region(
    policy: &CurveContext,
    reversed: bool,
) -> CurveRegion2 {
    let selected_parameter = positive_inverse_sqrt_parameter(2, policy);
    let diagonal = RationalBezier2::try_new(vec![p(0, 0), p(1, 1)], vec![Real::one(); 2]).unwrap();
    let corner = crate::tests::decided(
        crate::rational_bezier_general::exact_contact_point_evidence(
            &diagonal,
            &selected_parameter,
            policy,
        )
        .unwrap(),
    );
    let translated =
        |point: &CurvePoint2, x, y| match crate::BezierAlgebraicChord2::translated_endpoint(
            point,
            &Real::from(x),
            &Real::from(y),
            policy,
        )
        .unwrap()
        {
            Classification::Decided(point) => point,
            Classification::Uncertain(reason) => {
                panic!("the selected corner translation must remain exact: {reason:?}")
            }
        };
    let chord = |start, end, direction| {
        let chord = crate::BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
            start, end, direction, policy,
        )
        .unwrap();
        assert!(chord.exact_line().is_none());
        assert!(
            chord
                .strict_provenance_support_line(policy)
                .unwrap()
                .is_none()
        );
        assert!(chord.certified_unit_tangent().is_some());
        chord
    };
    let previous = chord(
        translated(&corner, 0, -1),
        corner.clone(),
        crate::bezier_offset::BezierAlgebraicChordAxisDirection2::PositiveY,
    );
    let next = chord(
        corner,
        translated(previous.end(), 1, 0),
        crate::bezier_offset::BezierAlgebraicChordAxisDirection2::PositiveX,
    );
    let Classification::Decided(closing) =
        crate::BezierAlgebraicChord2::try_new(next.end().clone(), previous.start().clone(), policy)
            .unwrap()
    else {
        panic!("the closing chord must construct");
    };
    let mut fragments = vec![
        BezierSplitFragment2::AlgebraicChord(previous),
        BezierSplitFragment2::AlgebraicChord(next),
        BezierSplitFragment2::AlgebraicChord(closing),
    ];
    let interior_side = if reversed {
        fragments = fragments
            .into_iter()
            .rev()
            .map(|fragment| fragment.reversed().unwrap())
            .collect();
        CurveBoundaryInteriorSide2::Left
    } else {
        CurveBoundaryInteriorSide2::Right
    };
    CurveRegion2::try_new_with_loop_topology(
        vec![
            CurveRegionBoundaryLoop2::try_new_from_certified_connected_chain(
                fragments, None, policy,
            )
            .unwrap(),
        ],
        vec![CurveRegionLoopRole::Material],
        vec![FillRule::NonZero],
        vec![interior_side],
    )
    .unwrap()
}

/// Form a triangle with independent selections at (0, 1/√3), (1/√2, 0)
/// and (1, 1/√5). Neither incident oblique chord at the middle vertex
/// supplies a scalar line or a certified unit tangent.
fn independent_oblique_chord_pair_corner_region(
    policy: &CurveContext,
    reversed: bool,
) -> CurveRegion2 {
    let selected = |start: Point2, end: Point2, radicand| {
        let source = RationalBezier2::try_new(vec![start, end], vec![Real::one(); 2]).unwrap();
        crate::tests::decided(
            crate::rational_bezier_general::exact_contact_point_evidence(
                &source,
                &positive_inverse_sqrt_parameter(radicand, policy),
                policy,
            )
            .unwrap(),
        )
    };
    let previous_start = selected(p(0, 0), p(0, 1), 3);
    let corner = selected(p(0, 0), p(1, 0), 2);
    let next_end = selected(p(1, 0), p(1, 1), 5);
    let chord =
        |start, end| match crate::BezierAlgebraicChord2::try_new(start, end, policy).unwrap() {
            Classification::Decided(chord) => chord,
            Classification::Uncertain(reason) => {
                panic!("the independent oblique chord must construct: {reason:?}")
            }
        };
    let previous = chord(previous_start.clone(), corner.clone());
    let next = chord(corner, next_end.clone());
    for incident in [&previous, &next] {
        assert!(incident.exact_line().is_none());
        assert!(
            incident
                .strict_provenance_support_line(policy)
                .unwrap()
                .is_none()
        );
        assert!(incident.certified_unit_tangent().is_none());
    }
    let closing = chord(next_end, previous_start);
    let mut fragments = vec![
        BezierSplitFragment2::AlgebraicChord(previous),
        BezierSplitFragment2::AlgebraicChord(next),
        BezierSplitFragment2::AlgebraicChord(closing),
    ];
    let interior_side = if reversed {
        fragments = fragments
            .into_iter()
            .rev()
            .map(|fragment| fragment.reversed().unwrap())
            .collect();
        CurveBoundaryInteriorSide2::Right
    } else {
        CurveBoundaryInteriorSide2::Left
    };
    CurveRegion2::try_new_with_loop_topology(
        vec![
            CurveRegionBoundaryLoop2::try_new_from_certified_connected_chain(
                fragments, None, policy,
            )
            .unwrap(),
        ],
        vec![CurveRegionLoopRole::Material],
        vec![FillRule::NonZero],
        vec![interior_side],
    )
    .unwrap()
}

/// Connect a vertical selected chord to a circular conic at (1/√2, 1/√2).
/// Choose the major or minor arc by the middle weight sign, optionally
/// elevate to degree five and preserve the shared corner under reversal.
fn nonrepresented_chord_rational_arc_corner_region(
    policy: &CurveContext,
    reversed: bool,
    major_arc: bool,
    elevated: bool,
) -> CurveRegion2 {
    let selected_parameter = positive_inverse_sqrt_parameter(2, policy);
    let diagonal = RationalBezier2::try_new(vec![p(0, 0), p(1, 1)], vec![Real::one(); 2]).unwrap();
    let corner = crate::tests::decided(
        crate::rational_bezier_general::exact_contact_point_evidence(
            &diagonal,
            &selected_parameter,
            policy,
        )
        .unwrap(),
    );
    let translated =
        |point: &CurvePoint2, x, y| match crate::BezierAlgebraicChord2::translated_endpoint(
            point,
            &Real::from(x),
            &Real::from(y),
            policy,
        )
        .unwrap()
        {
            Classification::Decided(point) => point,
            Classification::Uncertain(reason) => {
                panic!("the selected chord/arc translation must remain exact: {reason:?}")
            }
        };
    let previous = crate::BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
        translated(&corner, 0, -4),
        corner,
        crate::bezier_offset::BezierAlgebraicChordAxisDirection2::PositiveY,
        policy,
    )
    .unwrap();
    assert!(previous.exact_line().is_none());
    assert!(
        previous
            .strict_provenance_support_line(policy)
            .unwrap()
            .is_none()
    );

    let half = r!(1 / 2);
    let selected_coordinate = half.sqrt().unwrap();
    let arc_start = Point2::new(selected_coordinate.clone(), selected_coordinate.clone());
    let arc_control = Point2::new(
        &selected_coordinate + Real::one(),
        selected_coordinate.clone(),
    );
    let arc_end = Point2::new(
        &selected_coordinate + Real::one(),
        &selected_coordinate + Real::one(),
    );
    let arc = RationalQuadraticBezier2::try_new(
        arc_start,
        arc_control,
        arc_end.clone(),
        Real::one(),
        if major_arc {
            -selected_coordinate
        } else {
            selected_coordinate
        },
        Real::one(),
    )
    .unwrap();
    let Classification::Decided(Some(recognized)) =
        crate::arc_bezier::rational_quadratic_circular_arc(&arc, policy).unwrap()
    else {
        panic!("the pole-free authored circular conic must retain arc support")
    };
    if major_arc {
        assert_eq!(
            recognized
                .rational_bezier_decomposition_with_policy(policy)
                .unwrap()
                .into_value()
                .spans()
                .len(),
            3,
        );
    }
    let Classification::Decided(closing) = crate::BezierAlgebraicChord2::try_new(
        CurvePoint2::from(arc_end),
        previous.start().clone(),
        policy,
    )
    .unwrap() else {
        panic!("the selected chord/arc closing chord must construct");
    };
    let arc = if elevated {
        BezierSubcurve2::Rational(
            RationalBezier2::try_from(&arc)
                .unwrap()
                .elevated_to_degree(5)
                .expect("the authored circular conic elevates exactly"),
        )
    } else {
        BezierSubcurve2::RationalQuadratic(arc)
    };
    let mut fragments = vec![
        BezierSplitFragment2::AlgebraicChord(previous),
        BezierSplitFragment2::Materialized {
            start: BezierParameter2::Exact(Real::zero()),
            end: BezierParameter2::Exact(Real::one()),
            curve: arc,
        },
        BezierSplitFragment2::AlgebraicChord(closing),
    ];
    let interior_side = if reversed {
        fragments = fragments
            .into_iter()
            .rev()
            .map(|fragment| fragment.reversed().unwrap())
            .collect();
        CurveBoundaryInteriorSide2::Left
    } else {
        CurveBoundaryInteriorSide2::Right
    };
    CurveRegion2::try_new_with_loop_topology(
        vec![
            CurveRegionBoundaryLoop2::try_new_from_certified_connected_chain(
                fragments, None, policy,
            )
            .unwrap(),
        ],
        vec![CurveRegionLoopRole::Material],
        vec![FillRule::NonZero],
        vec![interior_side],
    )
    .unwrap()
}

/// Connect a unit semicircle centered at (1/√2, 0) to a chord with an
/// independent point selected at t = 1/√3. Retain the chord's zero
/// parallel endpoints without a scalar support or a known unit tangent.
fn nonrepresented_chord_selected_circle_corner_region(
    policy: &CurveContext,
    reversed: bool,
) -> CurveRegion2 {
    let center_source =
        RationalBezier2::try_new(vec![p(0, 0), p(1, 0)], vec![Real::one(); 2]).unwrap();
    let center_parameter = positive_inverse_sqrt_parameter(2, policy);
    let center = crate::tests::decided(
        crate::rational_bezier_general::exact_contact_point_evidence(
            &center_source,
            &center_parameter,
            policy,
        )
        .unwrap(),
    );
    let circle = match crate::bezier_offset::BezierAlgebraicCuspSemicircle2::from_retained_axis_aligned_center(
        &center,
        (1, 0),
        Real::one(),
        false,
        policy,
    )
    .unwrap()
    {
        Classification::Decided(Some(circle)) => circle,
        result => panic!("the selected circle must construct: {result:?}"),
    };
    let start = match circle.start_point_evidence(policy).unwrap() {
        Classification::Decided(point) => point,
        Classification::Uncertain(reason) => panic!("selected circle start: {reason:?}"),
    };
    let end = match circle.end_point_evidence(policy).unwrap() {
        Classification::Decided(point) => point,
        Classification::Uncertain(reason) => panic!("selected circle end: {reason:?}"),
    };

    // Keep the incident chord's second endpoint in an independent exact
    // field. Its support cannot collapse to a represented line or retain
    // a represented unit tangent, so the fillet must exercise the general
    // selected-circle/chord kernel and selected-concentric frame.
    let independent_source =
        RationalBezier2::try_new(vec![p(0, 0), p(1, -1), p(2, -3)], vec![Real::one(); 3]).unwrap();
    let independent_parameter = positive_inverse_sqrt_parameter(3, policy);
    let independent = crate::tests::decided(
        crate::rational_bezier_general::exact_contact_point_evidence(
            &independent_source,
            &independent_parameter,
            policy,
        )
        .unwrap(),
    );
    let source_chord =
        match crate::BezierAlgebraicChord2::try_new(independent.clone(), start.clone(), policy)
            .unwrap()
        {
            Classification::Decided(chord) => chord,
            Classification::Uncertain(reason) => panic!("the source chord: {reason:?}"),
        };
    let (parallel_start, parallel_end) =
        crate::bezier_offset::BezierAlgebraicChordParallelPoint2::new_pair(
            source_chord,
            Real::zero(),
            Real::zero(),
            Real::zero(),
            policy,
        )
        .unwrap();
    let previous = match crate::BezierAlgebraicChord2::try_new_from_certified_distinct_endpoints(
        CurvePoint2::from(parallel_start),
        CurvePoint2::from(parallel_end),
        policy,
    )
    .unwrap()
    {
        Classification::Decided(chord) => chord,
        Classification::Uncertain(reason) => panic!("the incident chord: {reason:?}"),
    };
    assert!(previous.exact_line().is_none());
    assert!(
        previous
            .strict_provenance_support_line(policy)
            .unwrap()
            .is_none()
    );
    assert!(previous.certified_unit_tangent().is_none());
    let closing = match crate::BezierAlgebraicChord2::try_new(end, independent, policy).unwrap() {
        Classification::Decided(chord) => chord,
        Classification::Uncertain(reason) => panic!("the closing chord: {reason:?}"),
    };
    let mut fragments = vec![
        BezierSplitFragment2::AlgebraicChord(previous),
        BezierSplitFragment2::AlgebraicCuspSemicircle(
            crate::BezierAlgebraicCuspSemicircleFragment2::full(circle, policy).unwrap(),
        ),
        BezierSplitFragment2::AlgebraicChord(closing),
    ];
    let interior_side = if reversed {
        fragments = fragments
            .into_iter()
            .rev()
            .map(|fragment| fragment.reversed().unwrap())
            .collect();
        CurveBoundaryInteriorSide2::Right
    } else {
        CurveBoundaryInteriorSide2::Left
    };
    CurveRegion2::try_new_with_loop_topology(
        vec![
            CurveRegionBoundaryLoop2::try_new_from_certified_connected_chain(
                fragments, None, policy,
            )
            .unwrap(),
        ],
        vec![CurveRegionLoopRole::Material],
        vec![FillRule::NonZero],
        vec![interior_side],
    )
    .unwrap()
}

/// Fillet perpendicular algebraic chords at radius 1/100. Both incident chords must meet
/// the inserted arc only at their shared endpoint, in either traversal.
#[test]
fn nonrepresented_cardinal_chord_pair_fillets_through_shared_carriers() {
    let radius = r!(1 / 100);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let region = nonrepresented_cardinal_chord_pair_corner_region(&policy, reversed);
            let outcome = region
                .fillet_loop_vertex_with_policy(
                    0,
                    if reversed { 2 } else { 1 },
                    &crate::CurveFillet2::new(radius.clone()),
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
                .unwrap_or_else(|error| {
                    panic!(
                        "nonrepresented chord/chord fillet: policy={policy:?}, reversed={reversed}, error={error:?}"
                    )
                });
            assert_eq!(outcome.certainty, CurveCertainty::Certified);
            assert!(!outcome.value.solutions().is_empty());
            for_each_corner_region(fillet_regions(&outcome.value), |filleted| {
                let fragments = filleted.boundary_loops()[0].fragments();
                let mut chord_adjacencies = 0;
                for (index, fragment) in fragments.iter().enumerate() {
                    let BezierSplitFragment2::AlgebraicCuspSemicircle(fillet) = fragment else {
                        continue;
                    };
                    for (adjacent, shared_circle_start) in [
                        (
                            &fragments[(index + fragments.len() - 1) % fragments.len()],
                            true,
                        ),
                        (&fragments[(index + 1) % fragments.len()], false),
                    ] {
                        let BezierSplitFragment2::AlgebraicChord(chord) = adjacent else {
                            continue;
                        };
                        assert_eq!(
                            fillet.certified_adjacent_chord_is_endpoint_only(
                                chord,
                                shared_circle_start,
                                &policy,
                            ),
                            Ok(Classification::Decided(true))
                        );
                        chord_adjacencies += 1;
                    }
                }
                assert_eq!(chord_adjacencies, 2);
                assert!(
                    fragments
                        .iter()
                        .filter(|fragment| matches!(
                            fragment,
                            BezierSplitFragment2::AlgebraicChord(_)
                        ))
                        .count()
                        >= 2
                );
            });
        }
    }
}

/// Extending oblique chords on independent supports adds solutions. Retain both source
/// tangencies and check that adjacent chords have no further contact with the arc.
#[test]
fn independent_oblique_chord_pair_fillets_extend_on_infinite_supports() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let region = independent_oblique_chord_pair_corner_region(&policy, reversed);
            let corner = if reversed { 2 } else { 1 };
            let incident_supports = [corner - 1, corner].map(|index| {
                let BezierSplitFragment2::AlgebraicChord(chord) =
                    &region.boundary_loops()[0].fragments()[index]
                else {
                    panic!("both incident supports are retained chords")
                };
                chord.retained_support()
            });
            let trim = region
                .fillet_loop_vertex_with_policy(
                    0,
                    corner,
                    &crate::CurveFillet2::new(Real::one()),
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
                .unwrap_or_else(|error| {
                    panic!(
                        "independent chord/chord trim: policy={policy:?}, reversed={reversed}, error={error:?}"
                    )
                });
            assert_eq!(trim.certainty, CurveCertainty::Certified);
            let extended = region
                .fillet_loop_vertex_with_policy(
                    0,
                    corner,
                    &crate::CurveFillet2::new(Real::one()),
                    CurveCornerMode2::TrimOrExtend,
                    &policy,
                )
                .unwrap_or_else(|error| {
                    panic!(
                        "independent chord/chord extension: policy={policy:?}, reversed={reversed}, error={error:?}"
                    )
                });
            assert_eq!(extended.certainty, CurveCertainty::Certified);
            assert!(
                extended.value.solutions().len() > trim.value.solutions().len(),
                "extension must publish the supporting-line contact: policy={policy:?}, reversed={reversed}, trim={:?}, extended={:?}",
                trim.value,
                extended.value,
            );
            for_each_corner_region(fillet_regions(&extended.value), |filleted| {
                assert!(filleted.has_regularized_filled_left_topology(&policy));
                let mut retained_incident_tangencies = [false; 2];
                let mut chord_adjacencies = 0;
                for boundary in filleted.boundary_loops() {
                    let fragments = boundary.fragments();
                    for (index, fragment) in fragments.iter().enumerate() {
                        let BezierSplitFragment2::AlgebraicCuspSemicircle(fillet) = fragment else {
                            continue;
                        };
                        for endpoint in [true, false] {
                            if let Ok(Classification::Decided(Some((
                                tangent,
                                RealSign::Zero,
                                Some(RealSign::Positive | RealSign::Negative),
                            )))) = fillet.endpoint_chord_tangent_relation(endpoint, &policy)
                            {
                                let tangent = tangent.retained_support();
                                for (index, source) in incident_supports.iter().enumerate() {
                                    retained_incident_tangencies[index] |= tangent.start()
                                        == source.start()
                                        && tangent.end() == source.end()
                                        || tangent.start() == source.end()
                                            && tangent.end() == source.start();
                                }
                            }
                        }
                        for (adjacent, shared_circle_start) in [
                            (
                                &fragments[(index + fragments.len() - 1) % fragments.len()],
                                true,
                            ),
                            (&fragments[(index + 1) % fragments.len()], false),
                        ] {
                            let BezierSplitFragment2::AlgebraicChord(chord) = adjacent else {
                                continue;
                            };
                            assert_eq!(
                                fillet.certified_adjacent_chord_is_endpoint_only(
                                    chord,
                                    shared_circle_start,
                                    &policy,
                                ),
                                Ok(Classification::Decided(true))
                            );
                            chord_adjacencies += 1;
                        }
                    }
                }
                assert!(chord_adjacencies >= 2);
                assert!(
                    retained_incident_tangencies
                        .into_iter()
                        .all(|retained| retained),
                    "the exact tangent evidence must still identify both incident supports",
                );
                assert_eq!(
                    filleted
                        .classify_point_with_policy(&p(10, 10).into(), &policy)
                        .expect("the chord-normal fillet remains classifiable")
                        .into_value(),
                    Classification::Decided(RegionPointLocation::Outside),
                );
                let replay = filleted
                    .boolean_regions_with_policy(&selected_fillet_disjoint_square(&policy), &policy)
                    .expect("the chord-normal fillet re-enters the Boolean kernel");
                assert_eq!(replay.certainty, CurveCertainty::Certified);
                assert!(replay.value.intersection().is_empty());
                assert_eq!(
                    replay.value.union().boundary_loops().len(),
                    filleted.boundary_loops().len() + 1,
                );
                assert_eq!(
                    replay
                        .value
                        .union()
                        .classify_point_with_policy(&p(5, 5).into(), &policy)
                        .unwrap()
                        .into_value(),
                    Classification::Decided(RegionPointLocation::Inside),
                );
            });
        }
    }
}

/// Cross the fillet of two oblique algebraic chords with a rational line. Every contact
/// must be transverse and evaluable through the retained parameter map.
#[test]
fn independent_oblique_chord_pair_fillet_crosses_a_rational_line_exactly() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let region = independent_oblique_chord_pair_corner_region(&policy, false);
        let extended = region
            .fillet_loop_vertex_with_policy(
                0,
                1,
                &crate::CurveFillet2::new(Real::one()),
                CurveCornerMode2::TrimOrExtend,
                &policy,
            )
            .expect("the independent chord pair has exact extended fillets");
        let mut exercised = 0;
        for_each_corner_region(fillet_regions(&extended.value), |filleted| {
            assert!(filleted.has_regularized_filled_left_topology(&policy));
            let Some(circle) = filleted
                .boundary_loops()
                .iter()
                .flat_map(|boundary| boundary.fragments())
                .find_map(|fragment| match fragment {
                    BezierSplitFragment2::AlgebraicCuspSemicircle(fragment)
                        if fragment.semicircle().uses_selected_chord_normal_frame() =>
                    {
                        Some(fragment.semicircle())
                    }
                    _ => None,
                })
            else {
                return;
            };
            exercised += 1;
            let center = match circle.center_point_evidence(&policy).unwrap() {
                Classification::Decided(center) => center,
                Classification::Uncertain(reason) => {
                    panic!("the chord-normal center must be exact: {reason:?}")
                }
            };
            let bounds = match crate::bezier_offset::algebraic_chord_endpoint_bounds_refined(
                &center, 8, &policy,
            ) {
                Classification::Decided(bounds) => bounds,
                Classification::Uncertain(reason) => {
                    panic!("the chord-pair center must refine: {reason:?}")
                }
            };
            let interior_dyadic = |lower: &Real, upper: &Real| {
                let approximate = ((lower.to_f64_lossy().unwrap() + upper.to_f64_lossy().unwrap())
                    * 0.5)
                    .clamp(-1.0e6, 1.0e6);
                (0..=32)
                    .find_map(|power| {
                        let denominator = 1_i64 << power;
                        let numerator = (approximate * denominator as f64).round() as i64;
                        let candidate = (Real::from(numerator) / Real::from(denominator)).ok()?;
                        (crate::classify::compare_reals(lower, &candidate, &CurveContext::STRICT)
                            == Some(std::cmp::Ordering::Less)
                            && crate::classify::compare_reals(
                                &candidate,
                                upper,
                                &CurveContext::STRICT,
                            ) == Some(std::cmp::Ordering::Less))
                        .then_some(candidate)
                    })
                    .expect("a refined center interval contains a rational dyadic")
            };
            let x = interior_dyadic(bounds.min().x(), bounds.max().x());
            let y = interior_dyadic(bounds.min().y(), bounds.max().y());
            let margin = circle.radial_distance().abs() * Real::from(2_i8) + Real::one();
            let line = RationalBezier2::try_new(
                vec![
                    Point2::new(&x - &margin, y.clone()),
                    Point2::new(&x + &margin, y),
                ],
                vec![Real::one(), Real::one()],
            )
            .unwrap();
            let (contacts, map) = match circle
                .rational_intersections_with_parameter_map(&line, &crate::CurveParameterRange2::unit(), &policy)
                .unwrap()
            {
                Classification::Decided((
                    crate::bezier_offset::BezierAlgebraicCuspSemicircleRationalIntersections2::Mapped { contacts, overlaps: unexpected_overlaps },
                    map,
                )) if unexpected_overlaps.is_empty() => (contacts, map),
                Classification::Decided((intersections, _)) => {
                    panic!("the chord-normal probe must cross: {intersections:?}")
                }
                Classification::Uncertain(reason) => {
                    panic!("the chord-normal rational kernel must decide: {reason:?}")
                }
            };
            assert!(!contacts.is_empty());
            let map = map.expect("an interior chord-normal contact retains its angular map");
            for contact in &contacts {
                assert_ne!(contact.tangent_cross_sign, RealSign::Zero);
                assert!(matches!(
                    map.contact_parameter(contact)
                        .parameter_bracket(16, &policy)
                        .unwrap(),
                    Classification::Decided(_)
                ));
            }
        });
        assert!(exercised > 0);
    }
}

/// Cross a chord-pair fillet with algebraic chords from two fields. Trace the quadratic
/// solve in the chord-normal frame and exclude the general projective fallback.
#[test]
fn independent_oblique_chord_pair_fillet_crosses_algebraic_chords_exactly() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let region = independent_oblique_chord_pair_corner_region(&policy, false);
        let extended = region
            .fillet_loop_vertex_with_policy(
                0,
                1,
                &crate::CurveFillet2::new(Real::one()),
                CurveCornerMode2::TrimOrExtend,
                &policy,
            )
            .expect("the independent chord pair has exact extended fillets");
        let mut exercised = 0;
        let mut crossings = 0;
        for_each_corner_region(fillet_regions(&extended.value), |filleted| {
            assert!(filleted.has_regularized_filled_left_topology(&policy));
            let Some(circle) = filleted
                .boundary_loops()
                .iter()
                .flat_map(|boundary| boundary.fragments())
                .find_map(|fragment| match fragment {
                    BezierSplitFragment2::AlgebraicCuspSemicircle(fragment)
                        if fragment.semicircle().uses_selected_chord_normal_frame() =>
                    {
                        Some(fragment.semicircle())
                    }
                    _ => None,
                })
            else {
                return;
            };
            exercised += 1;
            let bounds = |point| match crate::bezier_offset::algebraic_chord_endpoint_bounds_refined(
                &point, 16, &policy,
            ) {
                Classification::Decided(bounds) => bounds,
                Classification::Uncertain(reason) => {
                    panic!("the projective chord fixture must refine: {reason:?}")
                }
            };
            let center = match circle.center_point_evidence(&policy).unwrap() {
                Classification::Decided(center) => bounds(center),
                Classification::Uncertain(reason) => {
                    panic!("the chord-normal center must be exact: {reason:?}")
                }
            };
            let selected_midpoint = match circle.point_evidence_at(&r!(1 / 2), &policy).unwrap() {
                Classification::Decided(point) => bounds(point),
                Classification::Uncertain(reason) => {
                    panic!("the selected-half midpoint must be exact: {reason:?}")
                }
            };
            let midpoint = |lower: &Real, upper: &Real| {
                (lower.to_f64_lossy().unwrap() + upper.to_f64_lossy().unwrap()) * 0.5
            };
            let center_x = midpoint(center.min().x(), center.max().x());
            let center_y = midpoint(center.min().y(), center.max().y());
            let selected_y = midpoint(selected_midpoint.min().y(), selected_midpoint.max().y());
            for target_radicand in [3_i8, 7_i8] {
                let parameter = positive_inverse_sqrt_parameter(target_radicand, &policy);
                let endpoint = |x: Real, y: Real| {
                    let source = RationalBezier2::try_new(
                        vec![
                            Point2::new(x.clone(), y.clone()),
                            Point2::new(x, y + Real::one()),
                        ],
                        vec![Real::one(); 2],
                    )
                    .unwrap();
                    crate::tests::decided(
                        crate::rational_bezier_general::exact_contact_point_evidence(
                            &source, &parameter, &policy,
                        )
                        .unwrap(),
                    )
                };
                let target_root = 1.0 / f64::from(target_radicand).sqrt();
                let quarter_grid = (center_y - target_root) * 4.0;
                let y_numerator = if selected_y >= center_y {
                    quarter_grid.ceil() as i64
                } else {
                    quarter_grid.floor() as i64
                };
                let y = (Real::from(y_numerator) / Real::from(4_i8)).unwrap();
                let x = center_x.round() as i64;
                let chord = match crate::BezierAlgebraicChord2::try_new(
                    endpoint(Real::from(x - 2), y.clone()),
                    endpoint(Real::from(x + 2), y),
                    &policy,
                )
                .unwrap()
                {
                    Classification::Decided(chord) => chord,
                    Classification::Uncertain(reason) => {
                        panic!("the horizontal algebraic chord must construct: {reason:?}")
                    }
                };
                assert!(chord.exact_line().is_none());
                assert!(
                    chord
                        .strict_provenance_support_line(&policy)
                        .unwrap()
                        .is_none()
                );
                let carrier = if policy == CurveContext::APPROXIMATE_512 {
                    chord.reversed().unwrap()
                } else {
                    chord
                };
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::reset();
                let intersection_work = || circle.chord_intersections(&carrier, &policy);
                #[cfg(feature = "dispatch-trace")]
                let intersections = hyperreal::dispatch_trace::with_recording(intersection_work);
                #[cfg(not(feature = "dispatch-trace"))]
                let intersections = intersection_work();
                #[cfg(feature = "dispatch-trace")]
                let trace = hyperreal::dispatch_trace::take_trace();
                let contacts = match intersections.unwrap() {
                    Classification::Decided(contacts) if contacts.is_empty() => {
                        panic!("the selected-side chord must cross the chord-normal circle")
                    }
                    Classification::Decided(contacts) => contacts,
                    result => {
                        panic!("the chord-normal circle must meet its algebraic chord: {result:?}")
                    }
                };
                #[cfg(feature = "dispatch-trace")]
                {
                    assert!(
                        trace.path_count(
                            "hypercurve",
                            "algebraic-circle-chord-kernel",
                            "chord-normal-recursive-quadratic",
                        ) > 0,
                        "the algebraic line must remain quadratic over the retained chord-normal field: {trace:?}",
                    );
                    assert_eq!(
                        trace.path_count(
                            "hypercurve",
                            "algebraic-circle-chord-kernel",
                            "recursive-projective-retained-chord",
                        ),
                        0,
                        "the chord-normal authority must precede the generic recursive bridge: {trace:?}",
                    );
                }
                crossings += 1;
                assert!(!contacts.is_empty());
                for contact in contacts {
                    assert_ne!(contact.tangent_cross_sign, RealSign::Zero);
                    assert_eq!(
                        contact
                            .chord_parameter
                            .cmp_by_refinement(&carrier.start_parameter(), &policy)
                            .unwrap(),
                        Classification::Decided(std::cmp::Ordering::Greater)
                    );
                    assert_eq!(
                        contact
                            .chord_parameter
                            .cmp_by_refinement(&carrier.end_parameter(), &policy)
                            .unwrap(),
                        Classification::Decided(std::cmp::Ordering::Less)
                    );
                    let CurvePoint2(CurvePointData2::AlgebraicCuspChord(point)) = &contact.point
                    else {
                        panic!("the contact must retain its correlated chord map")
                    };
                    assert!(matches!(
                        point.conservative_bounds_refined(16, &policy),
                        Classification::Decided(_)
                    ));
                    assert_eq!(
                        carrier.contains_point(&contact.point, &policy).unwrap(),
                        Classification::Decided(true),
                    );
                    assert_eq!(
                        crate::bezier_offset::BezierAlgebraicCuspSemicircleFragment2::full(
                            circle.clone(),
                            &policy,
                        )
                        .unwrap()
                        .contains_point(&contact.point, &policy)
                        .unwrap(),
                        Classification::Decided(true),
                    );
                }
            }
        });
        assert!(exercised > 0);
        assert_eq!(crossings, exercised * 2);
    }
}

/// Fillet a chord and rational arc at radii 1/100 and 3/2. Inspect surviving arcs across
/// all loops and check the radius directly at each end and the midpoint.
#[test]
fn nonrepresented_chord_and_retained_rational_arc_share_the_fillet_kernel() {
    for radius in [r!(1 / 100), r!(3 / 2)] {
        let radius_squared = &radius * &radius;
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for reversed in [false, true] {
                let region = nonrepresented_chord_rational_arc_corner_region(
                    &policy, reversed, false, false,
                );
                let mut trim_count = None;
                for mode in [CurveCornerMode2::TrimOnly, CurveCornerMode2::TrimOrExtend] {
                    let outcome = region
                        .fillet_loop_vertex_with_policy(
                            0,
                            if reversed { 2 } else { 1 },
                            &crate::CurveFillet2::new(radius.clone()),
                            mode,
                            &policy,
                        )
                        .unwrap_or_else(|error| {
                            panic!(
                                "nonrepresented chord/rational-arc fillet: policy={policy:?}, reversed={reversed}, mode={mode:?}, error={error:?}"
                            )
                        });
                    assert_eq!(outcome.certainty, CurveCertainty::Certified);
                    assert!(
                        !outcome.value.solutions().is_empty(),
                        "policy={policy:?}, reversed={reversed}, radius={radius:?}, mode={mode:?}, outcome={:?}",
                        outcome.value,
                    );
                    if mode == CurveCornerMode2::TrimOnly {
                        trim_count = Some(outcome.value.solutions().len());
                    } else {
                        assert!(
                            outcome.value.solutions().len()
                                >= trim_count.expect("the trim result runs first"),
                            "extension cannot discard a finite-support candidate"
                        );
                    }
                    for_each_corner_region(fillet_regions(&outcome.value), |filleted| {
                        assert!(filleted.has_regularized_filled_left_topology(&policy));
                        let mut fillet_spans = 0;
                        let mut chord_adjacencies = 0;
                        // Regularization can move a fillet to another boundary loop.
                        for boundary in filleted.boundary_loops() {
                            let fragments = boundary.fragments();
                            for (index, fragment) in fragments.iter().enumerate() {
                                let BezierSplitFragment2::Materialized {
                                    curve: BezierSubcurve2::RationalQuadratic(curve),
                                    ..
                                } = fragment
                                else {
                                    continue;
                                };
                                let Ok(Classification::Decided(Some(arc))) =
                                    crate::arc_bezier::rational_quadratic_circular_arc(
                                        curve, &policy,
                                    )
                                else {
                                    continue;
                                };
                                if crate::classify::is_zero(
                                    &(arc.radius_squared_ref() - &radius_squared),
                                    &CurveContext::STRICT,
                                ) != Some(true)
                                {
                                    continue;
                                }
                                fillet_spans += 1;
                                // Check the actual curve, independently of the
                                // retained circle provenance and radius tag.
                                for parameter in [Real::zero(), r!(1 / 2), Real::one()] {
                                    let Classification::Decided(point) =
                                        curve.point_at_with_policy(parameter, &policy)
                                    else {
                                        panic!("the exact fillet chart evaluates");
                                    };
                                    assert_eq!(
                                        crate::classify::real_sign(
                                            &(point.distance_squared(arc.center())
                                                - &radius_squared),
                                            &CurveContext::STRICT
                                        ),
                                        Some(RealSign::Zero)
                                    );
                                }
                                for (adjacent_index, contact, chord_at_end) in [
                                    (
                                        (index + fragments.len() - 1) % fragments.len(),
                                        arc.start(),
                                        true,
                                    ),
                                    ((index + 1) % fragments.len(), arc.end(), false),
                                ] {
                                    let BezierSplitFragment2::AlgebraicChord(chord) =
                                        &fragments[adjacent_index]
                                    else {
                                        continue;
                                    };
                                    let chord_point = if chord_at_end {
                                        chord.end()
                                    } else {
                                        chord.start()
                                    };
                                    assert_eq!(
                                        chord_point.same_point(
                                            &CurvePoint2::from(contact.clone(),),
                                            &CurveContext::STRICT,
                                        ),
                                        Classification::Decided(true)
                                    );
                                    let (tangent_x, tangent_y) =
                                        chord.certified_unit_tangent().expect(
                                            "the retained cardinal chord keeps its unit tangent",
                                        );
                                    let radial = contact.delta_from(arc.center());
                                    assert_eq!(
                                        crate::classify::real_sign(
                                            &(&tangent_x * &radial.0 + &tangent_y * &radial.1),
                                            &CurveContext::STRICT,
                                        ),
                                        Some(RealSign::Zero)
                                    );
                                    chord_adjacencies += 1;
                                }
                            }
                        }
                        assert!(fillet_spans >= 1);
                        assert!(chord_adjacencies >= 1);
                    });
                }
            }
        }
    }
}

/// Recover curves and paths from retained boundaries. Check that clones reuse the curve
/// slice, replay shares parameter domains and endpoint evidence survives.
#[test]
fn boundary_curve_views_share_retained_domains_and_endpoint_evidence() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let region = nonrepresented_chord_rational_arc_corner_region(&policy, false, false, false);
        let paths = region.boundary_paths_with_policy(&policy).unwrap();
        assert_eq!(paths.certainty, CurveCertainty::Certified);
        let Classification::Decided(paths) = paths.value else {
            panic!("retained boundary curves must remain exact connected paths");
        };
        assert_eq!(paths.len(), region.boundary_loops().len());
        for (boundary, path) in region.boundary_loops().iter().zip(&paths) {
            let curves = boundary.curves().unwrap();
            assert!(curves.iter().any(|curve| curve.geometry().is_none()));
            assert!(std::ptr::eq(curves, boundary.curves().unwrap()));
            let cloned_boundary = boundary.clone();
            assert!(std::ptr::eq(curves, cloned_boundary.curves().unwrap()));
            assert_eq!(curves.len(), path.curves().len());
            for (curve, replay) in curves.iter().zip(path.curves()) {
                assert!(std::ptr::eq(
                    curve.parameter_domain(),
                    replay.parameter_domain()
                ));
                assert_eq!(curve.start(), replay.start());
                assert_eq!(curve.end(), replay.end());
            }
        }
    }
}

/// Regularize extended chord and arc fillet candidates with their retained contacts.
/// Require a nonempty filled-left result that stays unchanged on a second pass.
#[test]
fn selected_corner_candidates_reenter_normalization_with_retained_contacts() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let cases = [
            (
                nonrepresented_chord_rational_arc_corner_region(&policy, false, false, false),
                2,
                q(1, 100),
            ),
            (
                nonrepresented_chord_rational_arc_corner_region(&policy, true, false, false),
                1,
                q(1, 100),
            ),
            (
                independent_oblique_chord_pair_corner_region(&policy, false),
                1,
                Real::one(),
            ),
        ];
        for (source, corner, radius) in cases {
            let outcome = source
                .fillet_loop_vertex_with_policy(
                    0,
                    corner,
                    &crate::CurveFillet2::new(radius),
                    CurveCornerMode2::TrimOrExtend,
                    &policy,
                )
                .unwrap();
            assert_eq!(outcome.certainty, CurveCertainty::Certified);
            assert!(!outcome.value.solutions().is_empty());
            for_each_corner_region(fillet_regions(&outcome.value), |candidate| {
                let normalized = candidate
                    .regularized_region_raw(&policy)
                    .expect("retained corner contacts must replay without a new coordinate field");
                assert!(normalized.has_regularized_filled_left_topology(&policy));
                assert!(!normalized.is_empty());
                assert_eq!(
                    normalized.regularized_region_raw(&policy).unwrap(),
                    normalized
                );
            });
        }
    }
}

/// Extend an oblique chord and rational arc beyond their trims. Require additional
/// fillet solutions and replay of tangency and endpoint-only chord contacts.
#[test]
fn general_nonrepresented_chord_and_retained_rational_arc_complete_the_fillet_kernel() {
    let radius = r!(1 / 100);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let region =
                nonrepresented_chord_rational_arc_corner_region(&policy, reversed, false, false);
            let mut trim_count = None;
            for mode in [CurveCornerMode2::TrimOnly, CurveCornerMode2::TrimOrExtend] {
                let outcome = region
                    .fillet_loop_vertex_with_policy(
                        0,
                        if reversed { 1 } else { 2 },
                        &crate::CurveFillet2::new(radius.clone()),
                        mode,
                        &policy,
                    )
                    .unwrap_or_else(|error| {
                        panic!(
                            "general chord/rational-arc fillet: policy={policy:?}, reversed={reversed}, mode={mode:?}, error={error:?}"
                        )
                    });
                assert_eq!(outcome.certainty, CurveCertainty::Certified);
                assert!(!outcome.value.solutions().is_empty());
                if mode == CurveCornerMode2::TrimOnly {
                    trim_count = Some(outcome.value.solutions().len());
                } else {
                    assert!(
                        outcome.value.solutions().len()
                            > trim_count.expect("the trim result runs first"),
                        "extension must retain an exterior rational-arc/chord-support branch"
                    );
                }
                for_each_corner_region(fillet_regions(&outcome.value), |filleted| {
                    assert!(filleted.has_regularized_filled_left_topology(&policy));
                    let mut chord_adjacencies = 0;
                    let mut retained_tangent_relations = 0;
                    for boundary in filleted.boundary_loops() {
                        let fragments = boundary.fragments();
                        for (index, fragment) in fragments.iter().enumerate() {
                            let BezierSplitFragment2::AlgebraicCuspSemicircle(fillet) = fragment
                            else {
                                continue;
                            };
                            for endpoint in [true, false] {
                                if matches!(
                                    fillet.endpoint_chord_tangent_relation(endpoint, &policy),
                                    Ok(Classification::Decided(Some((
                                        _,
                                        RealSign::Zero,
                                        Some(RealSign::Positive | RealSign::Negative)
                                    ))))
                                ) {
                                    retained_tangent_relations += 1;
                                }
                            }
                            for (adjacent, shared_circle_start) in [
                                (
                                    &fragments[(index + fragments.len() - 1) % fragments.len()],
                                    true,
                                ),
                                (&fragments[(index + 1) % fragments.len()], false),
                            ] {
                                let BezierSplitFragment2::AlgebraicChord(chord) = adjacent else {
                                    continue;
                                };
                                assert_eq!(
                                    fillet.certified_adjacent_chord_is_endpoint_only(
                                        chord,
                                        shared_circle_start,
                                        &policy,
                                    ),
                                    Ok(Classification::Decided(true)),
                                    "policy={policy:?}, reversed={reversed}, mode={mode:?}"
                                );
                                chord_adjacencies += 1;
                            }
                        }
                    }
                    assert!(chord_adjacencies > 0);
                    assert!(retained_tangent_relations > 0);
                });
            }
        }
    }
}

/// Pair an oblique chord with a major rational arc. A radius-1/100 fillet must remain
/// available after degree elevation or reversal, with or without extension.
#[test]
fn major_retained_rational_arc_and_general_chord_share_the_fillet_kernel() {
    let radius = r!(1 / 100);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            for elevated in [false, true] {
                let region = nonrepresented_chord_rational_arc_corner_region(
                    &policy, reversed, true, elevated,
                );
                for mode in [CurveCornerMode2::TrimOnly, CurveCornerMode2::TrimOrExtend] {
                    let outcome = region
                        .fillet_loop_vertex_with_policy(
                            0,
                            if reversed { 1 } else { 2 },
                            &crate::CurveFillet2::new(radius.clone()),
                            mode,
                            &policy,
                        )
                        .unwrap_or_else(|error| {
                            panic!(
                                "major rational-arc/chord fillet: policy={policy:?}, reversed={reversed}, elevated={elevated}, mode={mode:?}, error={error:?}"
                            )
                        });
                    assert_eq!(outcome.certainty, CurveCertainty::Certified);
                    assert!(
                        !outcome.value.solutions().is_empty(),
                        "policy={policy:?}, reversed={reversed}, elevated={elevated}, mode={mode:?}, outcome={:?}",
                        outcome.value,
                    );
                }
            }
        }
    }
}

/// Extending the chord and selected circle exposes a complementary branch. Check
/// surviving fillets across all regularized loops, including results split by the edit.
#[test]
fn nonrepresented_chord_and_selected_circle_complete_the_fillet_kernel() {
    let radius = r!(1 / 10);
    let radius_squared = &radius * &radius;
    let interior = Point2::new(q(1, 2).sqrt().unwrap(), q(1, 2));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let region = nonrepresented_chord_selected_circle_corner_region(&policy, reversed);
            let mut trim_count = None;
            for mode in [CurveCornerMode2::TrimOnly, CurveCornerMode2::TrimOrExtend] {
                let outcome = region
                    .fillet_loop_vertex_with_policy(
                        0,
                        if reversed { 2 } else { 1 },
                        &crate::CurveFillet2::new(radius.clone()),
                        mode,
                        &policy,
                    )
                    .unwrap_or_else(|error| {
                        panic!(
                            "nonrepresented chord/selected-circle fillet: policy={policy:?}, reversed={reversed}, mode={mode:?}, error={error:?}"
                        )
                    });
                assert_eq!(outcome.certainty, CurveCertainty::Certified);
                assert!(
                    !outcome.value.solutions().is_empty(),
                    "policy={policy:?}, reversed={reversed}, mode={mode:?}, outcome={:?}",
                    outcome.value
                );
                if mode == CurveCornerMode2::TrimOnly {
                    trim_count = Some(outcome.value.solutions().len());
                } else {
                    assert!(
                        outcome.value.solutions().len()
                            > trim_count.expect("the trim result runs first"),
                        "extension must retain the complementary selected-circle branch"
                    );
                }
                let mut retained_fillet_spans = 0;
                for_each_corner_region(fillet_regions(&outcome.value), |filleted| {
                    assert!(filleted.has_regularized_filled_left_topology(&policy));
                    // Extension can split the walk into separate material
                    // loops, or regularization can consume the fillet.
                    // Inspect every surviving boundary in the exact set.
                    let mut source_spans = 0;
                    let mut chord_adjacencies = 0;
                    for boundary in filleted.boundary_loops() {
                        let fragments = boundary.fragments();
                        for (index, fragment) in fragments.iter().enumerate() {
                            let BezierSplitFragment2::AlgebraicCuspSemicircle(circle) = fragment
                            else {
                                continue;
                            };
                            let radial = circle.semicircle().radial_distance();
                            if crate::classify::is_zero(
                                &(radial * radial - &radius_squared),
                                &CurveContext::STRICT,
                            ) == Some(true)
                            {
                                retained_fillet_spans += 1;
                            } else {
                                assert_eq!(
                                    crate::classify::is_zero(
                                        &(radial * radial - Real::one()),
                                        &CurveContext::STRICT,
                                    ),
                                    Some(true),
                                );
                                source_spans += 1;
                            }
                            for (adjacent, shared_circle_start) in [
                                (
                                    &fragments[(index + fragments.len() - 1) % fragments.len()],
                                    true,
                                ),
                                (&fragments[(index + 1) % fragments.len()], false),
                            ] {
                                let BezierSplitFragment2::AlgebraicChord(chord) = adjacent else {
                                    continue;
                                };
                                if circle.certified_adjacent_chord_is_endpoint_only(
                                    chord,
                                    shared_circle_start,
                                    &policy,
                                ) == Ok(Classification::Decided(true))
                                {
                                    chord_adjacencies += 1;
                                }
                            }
                        }
                    }
                    assert!(source_spans > 0);
                    assert!(chord_adjacencies > 0);
                    for (point, expected) in [
                        (&interior, RegionPointLocation::Inside),
                        (&p(4, 4), RegionPointLocation::Outside),
                    ] {
                        let location = filleted
                            .classify_point_with_policy(&point.clone().into(), &policy)
                            .unwrap();
                        assert_eq!(location.certainty, CurveCertainty::Certified);
                        assert_eq!(location.value, Classification::Decided(expected));
                    }
                });
                assert!(retained_fillet_spans > 0);
            }
        }
    }
}

/// The fixed center of a collapsed selected circle rules out a tangent fillet against
/// the algebraic chord in both orientations.
#[test]
fn collapsed_selected_circle_center_classifies_nonrepresented_chord() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let region = nonrepresented_chord_selected_circle_corner_region(&policy, reversed);
            let outcome = region
                .fillet_loop_vertex_with_policy(
                    0,
                    if reversed { 2 } else { 1 },
                    &crate::CurveFillet2::new(Real::one()),
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
                .unwrap_or_else(|error| {
                    panic!(
                        "the collapsed selected center must classify on the retained chord: policy={policy:?}, reversed={reversed}, error={error:?}"
                    )
                });
            assert_eq!(outcome.certainty, CurveCertainty::Certified);
            assert_eq!(
                (outcome.value).no_solution_reason(),
                Some(crate::CurveCornerNoSolution2::NoTangentCircle,)
            );
        }
    }
}

/// Follow both semicircle charts through one-, two- and three-piece extensions. Check
/// cyclic chart joins, replay the terminal point from angular cuts and
/// split the rebuilt opposite half at a strictly interior scalar.
#[test]
fn selected_circle_extension_reconstructs_every_half_chart_path() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let center_source =
            RationalBezier2::try_new(vec![p(0, 0), p(1, 0)], vec![Real::one(); 2]).unwrap();
        let center_parameter = positive_inverse_sqrt_parameter(2, &policy);
        let center = crate::tests::decided(
            crate::rational_bezier_general::exact_contact_point_evidence(
                &center_source,
                &center_parameter,
                &policy,
            )
            .unwrap(),
        );
        let Classification::Decided(Some(circle)) =
            crate::bezier_offset::BezierAlgebraicCuspSemicircle2::from_retained_axis_aligned_center(
                &center,
                (1, 0),
                Real::one(),
                false,
                &policy,
            )
            .unwrap()
        else {
            panic!("the selected reconstruction circle must construct");
        };
        let parameter = |numerator, denominator| {
            crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2::Exact(
                (Real::from(numerator) / Real::from(denominator)).unwrap(),
            )
        };
        let endpoint = |fragment: &BezierSplitFragment2, start| {
            let BezierSplitFragment2::AlgebraicCuspSemicircle(fragment) = fragment else {
                panic!("a selected-circle extension must remain on selected circles");
            };
            match fragment.endpoint_point_evidence(start, &policy).unwrap() {
                Classification::Decided(Some(point)) => point,
                result => panic!("selected-circle endpoint evidence: {result:?}"),
            }
        };
        for reversed in [false, true] {
            let Classification::Decided(source) =
                crate::BezierAlgebraicCuspSemicircleFragment2::try_new(
                    circle.clone(),
                    parameter(1, 4),
                    parameter(3, 4),
                    reversed,
                    &policy,
                )
                .unwrap()
            else {
                panic!("the selected source span must construct");
            };
            for keep_before_cut in [false, true] {
                let mut base_counts = Vec::new();
                for cut in [parameter(1, 8), parameter(7, 8)] {
                    let expected_cut =
                        match cut.coincident_point_evidence(&circle, &policy).unwrap() {
                            Classification::Decided(Some(point)) => point,
                            result => panic!("base cut evidence: {result:?}"),
                        };
                    // A base cut can wrap through the complement. Refuse
                    // the three-piece workspace before checking the retry.
                    let refused =
                        crate::storage::refuse_workspace_for::<BezierSplitFragment2, _>(3, || {
                            retained_cusp_fragment_extension(
                                &source,
                                CurveParameter2::from_algebraic_cusp(cut.clone()),
                                keep_before_cut,
                                CurveOperation2::Fillet,
                                &policy,
                            )
                        });
                    assert_eq!(
                        refused.err(),
                        Some(ExactCurveError::blocked_unattributed(
                            CurveOperation2::Fillet,
                            UncertaintyReason::StorageUnavailable,
                        ))
                    );
                    let fragments = retained_cusp_fragment_extension(
                        &source,
                        CurveParameter2::from_algebraic_cusp(cut),
                        keep_before_cut,
                        CurveOperation2::Fillet,
                        &policy,
                    )
                    .unwrap();
                    base_counts.push(fragments.len());
                    for pair in fragments.windows(2) {
                        assert_eq!(
                            endpoint(&pair[0], false)
                                .same_point(&endpoint(&pair[1], true), &policy),
                            Classification::Decided(true),
                        );
                    }
                    let terminal = if keep_before_cut {
                        endpoint(fragments.last().unwrap(), false)
                    } else {
                        endpoint(fragments.first().unwrap(), true)
                    };
                    assert_eq!(
                        terminal.same_point(&expected_cut, &policy),
                        Classification::Decided(true),
                    );
                }
                base_counts.sort_unstable();
                assert_eq!(base_counts, vec![1, 3]);

                let complement = circle.complementary_half().unwrap();
                let cut = parameter(1, 2);
                // The same local number on opposite halves identifies
                // different points. Only the solver uses the temporary flag.
                let temporary = CurveParameter2::from_algebraic_cusp_complement(cut.clone());
                let local = CurveParameter2::from_algebraic_cusp(cut.clone());
                assert!(matches!(
                    temporary.compare(&local),
                    Err(ExactCurveError::Invalid {
                        cause: CurveError::Topology(_),
                        ..
                    })
                ));
                let expected_cut =
                    match cut.coincident_point_evidence(&complement, &policy).unwrap() {
                        Classification::Decided(Some(point)) => point,
                        result => panic!("complement cut evidence: {result:?}"),
                    };
                let fragments = retained_cusp_fragment_extension(
                    &source,
                    temporary,
                    keep_before_cut,
                    CurveOperation2::Fillet,
                    &policy,
                )
                .unwrap();
                assert_eq!(fragments.len(), 2);
                let arc =
                    Curve2::from_retained_fragment(fragments[usize::from(keep_before_cut)].clone())
                        .unwrap();
                let (a, b) = arc.parameter_endpoints();
                let (tip, join) = if keep_before_cut { (b, a) } else { (a, b) };
                assert_eq!(tip, &local);
                assert!(!tip.is_algebraic_cusp_complement());
                let reversed_arc = arc.reversed().unwrap();
                assert_eq!(reversed_arc.parameter_endpoints(), (b, a));
                let image = reversed_arc.point_at(tip).unwrap();
                assert!(image.coincides_with(&expected_cut).unwrap());
                assert_eq!(
                    image
                        .compare_coordinate(&p(0, -1).into(), crate::Axis2::Y)
                        .unwrap(),
                    Ordering::Equal
                );
                let range = crate::CurveParameterRange2::try_new(
                    tip.clone(),
                    join.scalar().unwrap().clone().into(),
                )
                .unwrap();
                let sample = range.interior_scalar().unwrap().into();
                let expected = arc.point_at(&sample).unwrap();
                let (left, right) = reversed_arc.split_at(sample).unwrap();
                assert!(left.end().coincides_with(&expected).unwrap());
                assert!(right.start().coincides_with(&expected).unwrap());
                assert_eq!(
                    endpoint(&fragments[0], false)
                        .same_point(&endpoint(&fragments[1], true), &policy),
                    Classification::Decided(true),
                );
                let terminal = if keep_before_cut {
                    endpoint(fragments.last().unwrap(), false)
                } else {
                    endpoint(fragments.first().unwrap(), true)
                };
                assert_eq!(
                    terminal.same_point(&expected_cut, &policy),
                    Classification::Decided(true),
                );
            }

            // Generate the same extension cuts through the corner
            // solver's compact angular transport. Small setbacks remain
            // on the authored half, larger setbacks cross the chart
            // boundary, and a diameter setback lands at the antipode.
            for start_endpoint in [false, true] {
                let trim = source
                    .endpoint_chord_setback_cut(start_endpoint, &r!(1 / 10), false, &policy)
                    .unwrap();
                let Classification::Decided(Some((_, _, false))) = trim else {
                    panic!(
                        "the inward selected-circle setback must be a base-chart trim: policy={policy:?}, reversed={reversed}, start={start_endpoint}, result={trim:?}"
                    );
                };
                for (setback, expected_complement) in [
                    (r!(1 / 10), false),
                    (Real::one(), true),
                    (Real::from(2_i8), true),
                ] {
                    let result = source
                        .endpoint_chord_setback_cut(start_endpoint, &setback, true, &policy)
                        .unwrap();
                    let Classification::Decided(Some((cut, point, complementary))) = result else {
                        panic!(
                            "the selected-circle extension cut must construct: policy={policy:?}, reversed={reversed}, start={start_endpoint}, setback={setback:?}, result={result:?}"
                        );
                    };
                    assert_eq!(complementary, expected_complement);
                    let target = if complementary {
                        circle.complementary_half().unwrap()
                    } else {
                        circle.clone()
                    };
                    let replay = match cut.coincident_point_evidence(&target, &policy).unwrap() {
                        Classification::Decided(Some(point)) => point,
                        result => panic!("extension point replay: {result:?}"),
                    };
                    assert_eq!(
                        replay.same_point(&point, &policy),
                        Classification::Decided(true),
                    );
                    let parameter = if complementary {
                        CurveParameter2::from_algebraic_cusp_complement(cut)
                    } else {
                        CurveParameter2::from_algebraic_cusp(cut)
                    };
                    let keep_before_cut = !start_endpoint;
                    let fragments = retained_cusp_fragment_extension(
                        &source,
                        parameter,
                        keep_before_cut,
                        CurveOperation2::Chamfer,
                        &policy,
                    )
                    .unwrap();
                    let terminal = if keep_before_cut {
                        endpoint(fragments.last().unwrap(), false)
                    } else {
                        endpoint(fragments.first().unwrap(), true)
                    };
                    assert_eq!(
                        terminal.same_point(&point, &policy),
                        Classification::Decided(true),
                    );
                }
            }
        }
    }
}

/// Extend an algebraic chord and line to recover a second fillet branch. Verify retained
/// tangencies and endpoint-only chord contacts across the output loops.
#[test]
fn nonrepresented_chord_line_corner_fillets_through_shared_carriers() {
    let radius = r!(1 / 100);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let region = nonrepresented_chord_line_corner_region(&policy, reversed);
            let vertex = if reversed { 2 } else { 1 };
            let mut trim_count = None;
            for mode in [CurveCornerMode2::TrimOnly, CurveCornerMode2::TrimOrExtend] {
                let outcome = region
                    .fillet_loop_vertex_with_policy(
                        0,
                        vertex,
                        &crate::CurveFillet2::new(radius.clone()),
                        mode,
                        &policy,
                    )
                    .unwrap_or_else(|error| {
                        panic!(
                            "nonrepresented chord/line fillet: policy={policy:?}, reversed={reversed}, mode={mode:?}, error={error:?}"
                        )
                    });
                assert_eq!(outcome.certainty, CurveCertainty::Certified);
                assert!(
                    !outcome.value.solutions().is_empty(),
                    "policy={policy:?}, reversed={reversed}, mode={mode:?}, outcome={:?}",
                    outcome.value
                );
                if mode == CurveCornerMode2::TrimOnly {
                    trim_count = Some(outcome.value.solutions().len());
                } else {
                    assert!(
                        outcome.value.solutions().len()
                            > trim_count.expect("the trim result runs first"),
                        "extension must retain the second infinite-support fillet branch"
                    );
                }
                for_each_corner_region(fillet_regions(&outcome.value), |filleted| {
                    assert!(filleted.has_regularized_filled_left_topology(&policy));
                    let mut chord_adjacencies = 0;
                    let mut retained_tangent_relations = 0;
                    for boundary in filleted.boundary_loops() {
                        let fragments = boundary.fragments();
                        for (index, fragment) in fragments.iter().enumerate() {
                            let BezierSplitFragment2::AlgebraicCuspSemicircle(fillet) = fragment
                            else {
                                continue;
                            };
                            for endpoint in [true, false] {
                                if matches!(
                                    fillet.endpoint_chord_tangent_relation(endpoint, &policy),
                                    Ok(Classification::Decided(Some((
                                        _,
                                        RealSign::Zero,
                                        Some(RealSign::Positive | RealSign::Negative)
                                    ))))
                                ) {
                                    retained_tangent_relations += 1;
                                }
                            }
                            for (adjacent_index, shared_circle_start) in [
                                ((index + fragments.len() - 1) % fragments.len(), true),
                                ((index + 1) % fragments.len(), false),
                            ] {
                                let adjacent = &fragments[adjacent_index];
                                let BezierSplitFragment2::AlgebraicChord(chord) = adjacent else {
                                    continue;
                                };
                                assert_eq!(
                                    fillet.certified_adjacent_chord_is_endpoint_only(
                                        chord,
                                        shared_circle_start,
                                        &policy,
                                    ),
                                    Ok(Classification::Decided(true)),
                                    "policy={policy:?}, reversed={reversed}, mode={mode:?}, fillet={index}, adjacent={adjacent_index}"
                                );
                                chord_adjacencies += 1;
                            }
                        }
                    }
                    assert!(chord_adjacencies > 0);
                    assert!(retained_tangent_relations > 0);
                });
            }
        }
    }
}

/// Fillet an algebraic chord and analytic parallel, allowing extension to add solutions.
/// Check retained circular contacts and the adjacent chord’s endpoint proof.
#[test]
fn nonrepresented_chord_parallel_corner_fillets_without_reintersection() {
    let radius = r!(1 / 100);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let region = nonrepresented_chord_parallel_corner_region(&policy, reversed);
            let vertex = if reversed { 2 } else { 1 };
            let mut trim_count = None;
            for mode in [CurveCornerMode2::TrimOnly, CurveCornerMode2::TrimOrExtend] {
                let outcome = region
                    .fillet_loop_vertex_with_policy(
                        0,
                        vertex,
                        &crate::CurveFillet2::new(radius.clone()),
                        mode,
                        &policy,
                    )
                    .unwrap_or_else(|error| {
                        panic!(
                            "nonrepresented chord/parallel fillet: policy={policy:?}, reversed={reversed}, mode={mode:?}, error={error:?}"
                        )
                    });
                assert_eq!(outcome.certainty, CurveCertainty::Certified);
                assert!(!outcome.value.solutions().is_empty());
                if mode == CurveCornerMode2::TrimOnly {
                    trim_count = Some(outcome.value.solutions().len());
                } else {
                    assert!(
                        outcome.value.solutions().len()
                            > trim_count.expect("the trim result runs first"),
                        "extension must retain an exterior analytic-support fillet branch"
                    );
                }
                for_each_corner_region(fillet_regions(&outcome.value), |filleted| {
                    assert!(filleted.has_regularized_filled_left_topology(&policy));
                    assert!(
                        filleted
                            .boundary_loops()
                            .iter()
                            .flat_map(|boundary| boundary.fragments())
                            .any(|fragment| matches!(
                                fragment,
                                BezierSplitFragment2::AlgebraicCuspSemicircle(_)
                            ))
                    );
                    if policy != CurveContext::STRICT || reversed {
                        return;
                    }
                    let mut chord_adjacencies = 0;
                    let mut retained_tangent_relations = 0;
                    for boundary in filleted.boundary_loops() {
                        let fragments = boundary.fragments();
                        for (index, fragment) in fragments.iter().enumerate() {
                            let BezierSplitFragment2::AlgebraicCuspSemicircle(fillet) = fragment
                            else {
                                continue;
                            };
                            for endpoint in [true, false] {
                                if matches!(
                                    fillet.endpoint_chord_tangent_relation(endpoint, &policy),
                                    Ok(Classification::Decided(Some((
                                        _,
                                        RealSign::Zero,
                                        Some(RealSign::Positive | RealSign::Negative)
                                    ))))
                                ) {
                                    retained_tangent_relations += 1;
                                }
                            }
                            for (adjacent, shared_circle_start) in [
                                (
                                    &fragments[(index + fragments.len() - 1) % fragments.len()],
                                    true,
                                ),
                                (&fragments[(index + 1) % fragments.len()], false),
                            ] {
                                let BezierSplitFragment2::AlgebraicChord(chord) = adjacent else {
                                    continue;
                                };
                                assert_eq!(
                                    fillet.certified_adjacent_chord_is_endpoint_only(
                                        chord,
                                        shared_circle_start,
                                        &policy,
                                    ),
                                    Ok(Classification::Decided(true)),
                                    "policy={policy:?}, reversed={reversed}, mode={mode:?}"
                                );
                                chord_adjacencies += 1;
                            }
                        }
                    }
                    assert!(chord_adjacencies > 0);
                    assert!(retained_tangent_relations > 0);
                });
            }
        }
    }
}

/// An offset chord keeps both endpoints as chord-parallel images. Cross a nonrational
/// parallel transversely in each direction without a represented line.
#[test]
fn retained_offset_independent_chord_crosses_a_genuine_analytic_parallel() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let triangle = independent_field_algebraic_chord_region(&policy, false);
        let chord = triangle.boundary_loops()[0]
            .fragments()
            .iter()
            .find_map(|fragment| match fragment {
                BezierSplitFragment2::AlgebraicChord(chord) => Some(chord.clone()),
                _ => None,
            })
            .expect("the retained triangle has one algebraic chord");
        let twentieth = r!(1 / 20);
        let offset = chord
            .parallel_left_retained(twentieth.clone(), &policy)
            .expect("the independent chord has an exact retained parallel");
        let translation_x = Real::from(2_i8);
        let translation_y = -Real::one();
        let offset = match offset
            .translated(&translation_x, &translation_y, &policy)
            .expect("the retained parallel chord translation is exact")
        {
            Classification::Decided(offset) => offset,
            Classification::Uncertain(reason) => {
                panic!("the retained parallel chord must translate: {reason:?}")
            }
        };
        assert!(matches!(
            (offset.start(), offset.end()),
            (
                CurvePoint2(CurvePointData2::AlgebraicChordParallel(_)),
                CurvePoint2(CurvePointData2::AlgebraicChordParallel(_)),
            )
        ));
        assert!(offset.exact_line().is_none());
        assert!(
            offset
                .strict_provenance_support_line(&policy)
                .unwrap()
                .is_none()
        );

        let quarter = r!(1 / 4);
        let translated =
            |point: Point2| point.translated(translation_x.clone(), translation_y.clone());
        let source = QuadraticBezier2::new(
            translated(p(-1, 0)),
            translated(Point2::new(Real::zero(), -quarter)),
            translated(Point2::new(Real::one(), r!(1 / 2))),
        );
        let parallel = source
            .parallel_left(twentieth)
            .expect("the regular non-PH source has an exact analytic parallel");
        assert!(matches!(
            parallel
                .exact_rational_parallel_component(&CurveContext::STRICT)
                .unwrap(),
            Classification::Decided(None)
        ));

        for offset in [offset.clone(), offset.reversed().unwrap()] {
            let contacts = match offset.parallel_intersections(&parallel, &policy).unwrap() {
                Classification::Decided(
                    crate::bezier_offset::BezierAlgebraicChordParallelIntersections2::Contacts(
                        contacts,
                    ),
                ) => contacts,
                result => {
                    panic!("the retained-offset chord/parallel solve must complete: {result:?}")
                }
            };
            assert!(!contacts.is_empty());
            assert!(
                contacts
                    .iter()
                    .any(|candidate| candidate.tangent_cross_sign() != RealSign::Zero)
            );
        }
    }
}

/// Compose signed offsets at a stationary endpoint. Locate the new endpoint at the total
/// distance and keep the tangent chord anchored at the previous image through reversal.
#[test]
fn retained_stationary_endpoint_composition_keeps_source_and_tangent_anchor() {
    let source = RationalBezier2::try_new(
        vec![
            p(0, 0),
            p(0, 0),
            p(0, 0),
            Point2::new(q(1, 30), Real::zero()),
            Point2::new(q(2, 15), q(1, 10)),
            Point2::new(q(2, 15), q(1, 2)),
        ],
        vec![Real::one(); 6],
    )
    .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let initial_distance = q(-1, 20);
        assert!(matches!(
            source
                .parallel_left(initial_distance.clone())
                .unwrap()
                .point_at_with_policy(&Real::zero(), &policy)
                .unwrap(),
            Classification::Uncertain(UncertaintyReason::Boundary)
        ));
        for reversed in [false, true] {
            let Classification::Decided(spans) = exact_offset_spans_from_materialized_curve(
                &BezierSubcurve2::Rational(source.clone()),
                &initial_distance,
                &policy,
            )
            .unwrap() else {
                panic!("the stationary PH source has an exact one-sided offset")
            };
            let mut fragment = spans[0].fragments[0].clone();
            if reversed {
                fragment = fragment.reversed().unwrap();
            }
            let mut total_distance = initial_distance.clone();
            for increment in [q(-1, 40), q(-1, 80), q(7, 80)] {
                let old_distance = total_distance.clone();
                total_distance = &total_distance + &increment;
                let distance = if reversed { -increment } else { increment };
                let Classification::Decided(span) =
                    exact_offset_spans_from_retained_parallel_fragment(
                        RetainedParallelOffsetFragmentRef2::from_fragment(&fragment).unwrap(),
                        &distance,
                        &policy,
                    )
                    .unwrap()
                else {
                    panic!("the one-sided endpoint must compose and cancel exactly")
                };
                let [span]: [ExactOffsetSpan2; 1] = span.try_into().unwrap_or_else(|_| {
                    panic!("this regular source range must produce one offset span")
                });
                let (point, tangent) = if reversed {
                    (&span.offset_end, span.end_tangent.as_ref().unwrap())
                } else {
                    (&span.offset_start, span.start_tangent.as_ref().unwrap())
                };
                assert_eq!(
                    point.same_point(
                        &CurvePoint2::from(Point2::new(Real::zero(), total_distance.clone())),
                        &policy
                    ),
                    Classification::Decided(true)
                );
                let CurveTangent2::AlgebraicChord(tangent) = tangent else {
                    panic!("the stationary endpoint must retain its limiting tangent")
                };
                assert_eq!(
                    tangent.start().same_point(
                        &CurvePoint2::from(Point2::new(Real::zero(), old_distance.clone())),
                        &policy
                    ),
                    Classification::Decided(true)
                );
                assert_eq!(
                    tangent.end().same_point(
                        &CurvePoint2::from(Point2::new(
                            if reversed { -Real::one() } else { Real::one() },
                            old_distance.clone()
                        )),
                        &policy
                    ),
                    Classification::Decided(true)
                );
                let source_end = if reversed {
                    Point2::new(Real::zero(), old_distance)
                } else {
                    Point2::new(q(2, 15) - old_distance, q(1, 2))
                };
                assert_eq!(
                    span.source_end.same_point(&source_end.into(), &policy),
                    Classification::Decided(true)
                );
                assert_eq!(span.fragments.len(), 1);
                fragment = span.fragments[0].clone();
                let carrier = RetainedParallelOffsetFragmentRef2::from_fragment(&fragment)
                    .unwrap()
                    .parallel()
                    .unwrap();
                assert_eq!(carrier.source_degree(), 5);
                assert_eq!(
                    carrier.source(),
                    &BezierParallelSource2::Rational(source.clone())
                );
                assert_eq!(carrier.distance(), &total_distance);
            }
            assert_eq!(total_distance, Real::zero());
        }
    }
}

/// Restrict the unit left parallel of y = x², −1 ≤ x ≤ 1, with exact
/// endpoint evidence. Return the parallel and its selected fragment so
/// cusp events can be checked against the supplied chart range.
fn selected_cusp_parabola_range(
    range: CurveParameterRange2,
    policy: &CurveContext,
) -> (BezierParallel2, BezierSplitFragment2) {
    // P(u)=(2u-1,(2u-1)^2), d=1. Its derivative scale is
    // positive at both endpoints and negative at u=1/2, with two cusps.
    let parallel = QuadraticBezier2::new(p(-1, 1), p(0, -1), p(1, 1))
        .parallel_left(Real::one())
        .unwrap();
    let point = |parameter: &CurveParameter2| {
        let Classification::Decided(point) =
            exact_parallel_region_point_evidence(&parallel, parameter, policy).unwrap()
        else {
            panic!("the selected range has exact endpoints")
        };
        point
    };
    let points = [point(range.start()), point(range.end())];
    let fragment = CurveSupport2::Parallel(parallel.clone())
        .restrict_certified(range, Some(points), false, policy)
        .unwrap();
    assert!(matches!(fragment, BezierSplitFragment2::SelectedFiber(_)));
    (parallel, fragment)
}

/// Two existing cusps split one selected input into three spans. Check the middle
/// branch’s opposite distance correction and the endpoints in traversal order.
#[test]
fn selected_parallel_offset_partitions_existing_cusps_before_composition() {
    let distance = r!(1 / 16);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (parallel, fragment) =
            selected_cusp_parabola_range(CurveParameterRange2::unit(), &policy);
        let Classification::Decided(analysis) = parallel
            .singularity_analysis_with_policy(&CurveParameterRange2::unit(), &policy)
            .unwrap()
        else {
            panic!("the parabola has an exact cusp partition");
        };
        assert_eq!(analysis.parallel_cusps().len(), 2);
        let mut boundaries = vec![CurveParameter2::from(Real::zero())];
        boundaries.extend(
            analysis
                .parallel_cusps()
                .iter()
                .cloned()
                .map(CurveParameter2::from),
        );
        boundaries.push(Real::one().into());
        for reversed in [false, true] {
            let fragment = if reversed {
                fragment.reversed().unwrap()
            } else {
                fragment.clone()
            };
            let Classification::Decided((spans, consumed)) =
                exact_offset_span_from_source_run(&[fragment], 0, 1, &distance, &policy).unwrap()
            else {
                panic!("each regular source branch must offset exactly")
            };
            assert_eq!(
                consumed, 1,
                "branch partitioning preserves authored indexing"
            );
            assert_eq!(
                spans.len(),
                3,
                "the two old cusps separate three oriented spans"
            );
            let delta = if reversed {
                -distance.clone()
            } else {
                distance.clone()
            };
            for (index, span) in spans.iter().enumerate() {
                let expected = if index == 1 {
                    Real::one() - &delta
                } else {
                    Real::one() + &delta
                };
                assert!(!span.fragments.is_empty());
                for part in &span.fragments {
                    let CurveSupport2::Parallel(composed) = CurveSupport2::from_fragment(part)
                    else {
                        panic!("a parabola offset retains its analytic support");
                    };
                    assert_eq!(composed.distance(), &expected);
                }
                let source_index = if reversed { 2 - index } else { index };
                let first = span
                    .fragments
                    .first()
                    .unwrap()
                    .curve_region_parameter_range();
                let last = span
                    .fragments
                    .last()
                    .unwrap()
                    .curve_region_parameter_range();
                let endpoints = if reversed {
                    [last.start(), first.end()]
                } else {
                    [first.start(), last.end()]
                };
                for (actual, expected) in endpoints
                    .into_iter()
                    .zip(&boundaries[source_index..=source_index + 1])
                {
                    assert_eq!(
                        actual.same_value(expected, &policy).unwrap(),
                        Classification::Decided(true)
                    );
                }
            }
        }
    }
}

/// Reject coalescing across cusps even when the two midpoint signs agree. Repeat with
/// the traversal reversed.
#[test]
fn selected_parallel_coalescing_requires_regular_cells() {
    let half = r!(1 / 2);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (_, first) = selected_cusp_parabola_range(
            CurveParameterRange2::new_validated(Real::zero().into(), half.clone().into()),
            &policy,
        );
        let (_, second) = selected_cusp_parabola_range(
            CurveParameterRange2::new_validated(half.clone().into(), Real::one().into()),
            &policy,
        );
        for reversed in [false, true] {
            let fragments = if reversed {
                vec![second.reversed().unwrap(), first.reversed().unwrap()]
            } else {
                vec![first.clone(), second.clone()]
            };
            let Classification::Decided(coalesced) =
                coalesced_retained_parallel_offset_run(&fragments, 0, 2, &policy).unwrap()
            else {
                panic!("the exact cusp exclusion must decide")
            };
            assert!(
                coalesced.is_none(),
                "equal midpoint signs do not prove regularity across either cusp"
            );
        }
    }
}

/// Use the incident branch to sign the horizontal tangent at each selected endpoint. The
/// offset scale changes sign between the outer endpoints and the midpoint.
#[test]
fn selected_parallel_endpoint_tangents_use_the_incident_branch() {
    let vertical = CurveTangent2::RepresentedDirection((Real::zero(), Real::one()));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (start, end, signs) in [
            (
                Real::zero(),
                Real::one(),
                [RealSign::Positive, RealSign::Positive],
            ),
            (
                Real::zero(),
                q(1, 2),
                [RealSign::Positive, RealSign::Negative],
            ),
            (
                q(1, 2),
                Real::one(),
                [RealSign::Negative, RealSign::Positive],
            ),
        ] {
            let (_, fragment) = selected_cusp_parabola_range(
                CurveParameterRange2::new_validated(start.into(), end.into()),
                &policy,
            );
            for reversed in [false, true] {
                let fragment = if reversed {
                    fragment.reversed().unwrap()
                } else {
                    fragment.clone()
                };
                for at_start in [false, true] {
                    let Classification::Decided(tangent) =
                        CurveTangent2::at_boundary_endpoint(&fragment, at_start, &policy).unwrap()
                    else {
                        panic!("each endpoint has a regular one-sided tangent");
                    };
                    // P'_x=2. Its offset scale is positive at 0 and 1,
                    // negative at 1/2, independently of an interior sample.
                    let sign = signs[usize::from(at_start == reversed)];
                    let expected = if reversed {
                        match sign {
                            RealSign::Positive => RealSign::Negative,
                            RealSign::Negative => RealSign::Positive,
                            RealSign::Zero => unreachable!(),
                        }
                    } else {
                        sign
                    };
                    assert_eq!(
                        curve_tangent_cross_sign(&tangent, &vertical, &policy),
                        Classification::Decided(expected)
                    );
                }
            }
        }
    }
}

/// The cubic’s derivative vanishes at 1/2 without reversing. Preserve two regular spans
/// meeting at the same point and check their tangent signs in both traversals.
#[test]
fn selected_parallel_offset_preserves_stationary_branch_frames() {
    // P(u)=((2u-1)^3,0). The derivative vanishes at 1/2 without
    // reversing its direction. A regularity proof must retain that cut.
    let parallel = CubicBezier2::new(p(-1, 0), p(1, 0), p(-1, 0), p(1, 0))
        .parallel_left(Real::zero())
        .unwrap();
    let vertical = CurveTangent2::RepresentedDirection((Real::zero(), Real::one()));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let selected = |start: Real, end: Real| {
            let range = CurveParameterRange2::new_validated(start.into(), end.into());
            let point = |parameter| {
                let Classification::Decided(point) =
                    exact_parallel_region_point_evidence(&parallel, parameter, &policy).unwrap()
                else {
                    panic!("zero displacement retains the stationary source point")
                };
                point
            };
            let points = [point(range.start()), point(range.end())];
            CurveSupport2::Parallel(parallel.clone())
                .restrict_certified(range, Some(points), false, &policy)
                .unwrap()
        };
        let first = selected(Real::zero(), q(1, 2));
        let second = selected(q(1, 2), Real::one());
        let whole = selected(Real::zero(), Real::one());
        for reversed in [false, true] {
            let split = if reversed {
                vec![second.reversed().unwrap(), first.reversed().unwrap()]
            } else {
                vec![first.clone(), second.clone()]
            };
            let Classification::Decided(coalesced) =
                coalesced_retained_parallel_offset_run(&split, 0, 2, &policy).unwrap()
            else {
                panic!("stationary-source admission must decide")
            };
            assert!(
                coalesced.is_none(),
                "a stationary point is not a regular interior"
            );
            let whole = if reversed {
                whole.reversed().unwrap()
            } else {
                whole.clone()
            };
            let Classification::Decided((spans, consumed)) =
                exact_offset_span_from_source_run(&[whole], 0, 1, &q(1, 16), &policy).unwrap()
            else {
                panic!("both stationary branches have exact offset frames")
            };
            assert_eq!(consumed, 1);
            assert_eq!(spans.len(), 2);
            let height = if reversed { q(-1, 16) } else { q(1, 16) };
            assert_eq!(
                spans[0]
                    .offset_end
                    .same_point(&Point2::new(Real::zero(), height.clone()).into(), &policy),
                Classification::Decided(true)
            );
            assert_eq!(
                spans[1]
                    .offset_start
                    .same_point(&Point2::new(Real::zero(), height).into(), &policy),
                Classification::Decided(true)
            );
            assert_eq!(
                spans[0].source_end.same_point(&p(0, 0).into(), &policy),
                Classification::Decided(true)
            );
            let expected = if reversed {
                RealSign::Negative
            } else {
                RealSign::Positive
            };
            for span in spans {
                for tangent in [span.start_tangent, span.end_tangent] {
                    assert_eq!(
                        curve_tangent_cross_sign(&tangent.unwrap(), &vertical, &policy),
                        Classification::Decided(expected)
                    );
                }
            }
        }
    }
}

/// Compose the second signed distance in the retained quadratic’s traversal direction.
/// Keep a single parallel with the expected reversal flag.
#[test]
fn retained_parallel_offset_composition_respects_traversal_orientation() {
    let policy = CurveContext::STRICT;
    let tenth = r!(1 / 10);
    let fifth = r!(1 / 5);
    let source = QuadraticBezier2::new(p(1, 0), p(1, 1), p(0, 1));
    let parallel = source.parallel_left(-tenth.clone()).unwrap();
    let range = BezierParameterRange2::new_validated(
        BezierParameter2::Exact(Real::zero()),
        BezierParameter2::Exact(Real::one()),
    );

    for (reversed, next_distance, expected_distance) in [
        (false, -fifth.clone(), -Real::from(3_i8) * tenth.clone()),
        (true, fifth, -Real::from(3_i8) * tenth),
    ] {
        let fragment = crate::BezierParallelFragment2::from_certified_range(
            parallel.clone(),
            range.clone(),
            reversed,
        );
        let Classification::Decided(span) = exact_offset_spans_from_retained_parallel_fragment(
            RetainedParallelOffsetFragmentRef2::Analytic(&fragment),
            &next_distance,
            &policy,
        )
        .unwrap() else {
            panic!("regular retained parallel composition must be decided");
        };
        let [span]: [ExactOffsetSpan2; 1] = span
            .try_into()
            .unwrap_or_else(|_| panic!("this regular source range must produce one offset span"));
        assert_eq!(span.fragments.len(), 1);
        let BezierSplitFragment2::AnalyticParallel(composed) = &span.fragments[0] else {
            panic!("a non-PH quadratic composition remains analytic");
        };
        assert_eq!(composed.is_reversed(), reversed);
        assert_eq!(composed.parallel().distance(), &expected_distance);
    }
}

/// The new parabola offset has a cusp at 1/2. Split the source there and exchange the
/// two ranges when the input traversal reverses.
#[test]
fn retained_parallel_offset_composition_splits_new_cusps_in_traversal_order() {
    let policy = CurveContext::STRICT;
    let half = r!(1 / 2);
    let source = QuadraticBezier2::new(p(0, 0), Point2::new(half.clone(), Real::zero()), p(1, 1));
    let parallel = source.parallel_left(Real::zero()).unwrap();
    let range = BezierParameterRange2::new_validated(
        BezierParameter2::Exact(Real::zero()),
        BezierParameter2::Exact(Real::one()),
    );
    let cusp_distance = Real::from(2_i8).sqrt().unwrap();

    for (reversed, distance) in [(false, cusp_distance.clone()), (true, -cusp_distance)] {
        let fragment = crate::BezierParallelFragment2::from_certified_range(
            parallel.clone(),
            range.clone(),
            reversed,
        );
        let Classification::Decided(span) = exact_offset_spans_from_retained_parallel_fragment(
            RetainedParallelOffsetFragmentRef2::Analytic(&fragment),
            &distance,
            &policy,
        )
        .unwrap() else {
            panic!("the represented composed cusp must split exactly");
        };
        let [span]: [ExactOffsetSpan2; 1] = span
            .try_into()
            .unwrap_or_else(|_| panic!("this regular source range must produce one offset span"));
        assert_eq!(span.fragments.len(), 2);
        let composed = span
            .fragments
            .iter()
            .map(|fragment| {
                let BezierSplitFragment2::AnalyticParallel(fragment) = fragment else {
                    panic!("a general quadratic cusp split remains analytic");
                };
                assert_eq!(fragment.is_reversed(), reversed);
                fragment.range()
            })
            .collect::<Vec<_>>();
        if reversed {
            assert_eq!(composed[0].start(), &BezierParameter2::Exact(half.clone()));
            assert_eq!(composed[0].end(), &BezierParameter2::Exact(Real::one()));
            assert_eq!(composed[1].start(), &BezierParameter2::Exact(Real::zero()));
            assert_eq!(composed[1].end(), &BezierParameter2::Exact(half.clone()));
        } else {
            assert_eq!(composed[0].start(), &BezierParameter2::Exact(Real::zero()));
            assert_eq!(composed[0].end(), &BezierParameter2::Exact(half.clone()));
            assert_eq!(composed[1].start(), &BezierParameter2::Exact(half.clone()));
            assert_eq!(composed[1].end(), &BezierParameter2::Exact(Real::one()));
        }
    }
}

/// Merge two regular pieces split only by an algebraic arrangement parameter. Recover
/// the unit interval and retain traversal through another offset.
#[test]
fn retained_parallel_offset_coalesces_non_cusp_algebraic_arrangement_partitions() {
    let construction_policy = CurveContext::STRICT;
    let algebraic = sqrt_half_algebraic_parameter(&construction_policy);
    let zero = BezierParameter2::Exact(Real::zero());
    let one = BezierParameter2::Exact(Real::one());
    let range = |start: BezierParameter2, end: BezierParameter2| {
        let range = BezierParameterRange2::try_new_with_policy(start, end, &construction_policy)
            .expect("the retained parameter range is valid");
        let Classification::Decided(range) = range else {
            panic!("the isolated range ordering must be decided");
        };
        range
    };
    let parallel = QuadraticBezier2::new(p(0, 0), p(1, 2), p(2, 0))
        .parallel_left(Real::zero())
        .expect("the source has an exact analytic parallel");
    let fragment = |range| {
        let fragment =
            crate::BezierParallelFragment2::try_new(parallel.clone(), range, &construction_policy)
                .expect("the regular parallel range is valid");
        let Classification::Decided(fragment) = fragment else {
            panic!("the regular parallel range must be decided");
        };
        fragment
    };
    let first = fragment(range(zero.clone(), algebraic.clone()));
    let second = fragment(range(algebraic, one.clone()));
    assert!(matches!(
        exact_offset_spans_from_retained_parallel_fragment(
            RetainedParallelOffsetFragmentRef2::Analytic(&first),
            &r!(1 / 10),
            &construction_policy,
        ),
        Ok(Classification::Decided(_))
    ));

    let split_fragments = vec![
        BezierSplitFragment2::AnalyticParallel(first.clone()),
        BezierSplitFragment2::AnalyticParallel(second.clone()),
    ];
    let Classification::Decided(Some((coalesced, consumed))) =
        coalesced_retained_parallel_offset_run(
            &split_fragments,
            0,
            split_fragments.len(),
            &construction_policy,
        )
        .expect("the arrangement-only partition is exactly coalescible")
    else {
        panic!("the arrangement-only partition must coalesce");
    };
    assert_eq!(consumed, 2);
    assert!(!coalesced.is_reversed());
    assert_eq!(
        coalesced.range().scalar_endpoints(),
        Some((&Real::zero(), &Real::one()))
    );

    let reversed_split_fragments = vec![
        BezierSplitFragment2::AnalyticParallel(second.reversed()),
        BezierSplitFragment2::AnalyticParallel(first.reversed()),
    ];
    let Classification::Decided(Some((coalesced_reversed, consumed))) =
        coalesced_retained_parallel_offset_run(
            &reversed_split_fragments,
            0,
            reversed_split_fragments.len(),
            &construction_policy,
        )
        .expect("the reversed arrangement-only partition is exactly coalescible")
    else {
        panic!("the reversed arrangement-only partition must coalesce");
    };
    assert_eq!(consumed, 2);
    assert!(coalesced_reversed.is_reversed());
    assert_eq!(
        coalesced_reversed.range().scalar_endpoints(),
        Some((&Real::zero(), &Real::one()))
    );

    let closed_loop =
        |mut fragments: Vec<BezierSplitFragment2>, reversed: bool, cyclic_seam: bool| {
            fragments.push(if reversed {
                quadratic_fragment(p(0, 0), p(1, 0), p(2, 0))
            } else {
                quadratic_fragment(p(2, 0), p(1, 0), p(0, 0))
            });
            if cyclic_seam {
                fragments.rotate_left(1);
                assert!(matches!(
                    fragments.first(),
                    Some(BezierSplitFragment2::AnalyticParallel(first))
                        if analytic_parallel_traversal_start(first).scalar().is_none()
                ));
            }
            CurveRegion2::try_new_with_loop_topology(
                vec![
                    CurveRegionBoundaryLoop2::new(fragments, &construction_policy)
                        .expect("the algebraic partition retains exact connectivity"),
                ],
                vec![CurveRegionLoopRole::Material],
                vec![FillRule::NonZero],
                vec![if reversed {
                    CurveBoundaryInteriorSide2::Left
                } else {
                    CurveBoundaryInteriorSide2::Right
                }],
            )
            .expect("the exact cap topology is authored")
        };
    let unsplit = fragment(range(zero, one));
    let region_pairs = [
        (
            closed_loop(split_fragments.clone(), false, false),
            closed_loop(
                vec![BezierSplitFragment2::AnalyticParallel(unsplit.clone())],
                false,
                false,
            ),
        ),
        (
            closed_loop(split_fragments, false, true),
            closed_loop(
                vec![BezierSplitFragment2::AnalyticParallel(unsplit.clone())],
                false,
                false,
            ),
        ),
        (
            closed_loop(reversed_split_fragments.clone(), true, false),
            closed_loop(
                vec![BezierSplitFragment2::AnalyticParallel(unsplit.reversed())],
                true,
                false,
            ),
        ),
        (
            closed_loop(reversed_split_fragments, true, true),
            closed_loop(
                vec![BezierSplitFragment2::AnalyticParallel(unsplit.reversed())],
                true,
                false,
            ),
        ),
    ];
    let distance = r!(1 / 10);
    for (split_region, unsplit_region) in region_pairs {
        let mut reference = None;
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let split_offset = split_region
                .offset_with_policy(distance.clone(), &OffsetCornerStyle2::Round, &policy)
                .expect("the algebraically partitioned exact offset must complete");
            let unsplit_offset = unsplit_region
                .offset_with_policy(distance.clone(), &OffsetCornerStyle2::Round, &policy)
                .expect("the equivalent unsplit exact offset must complete");
            assert_eq!(split_offset.certainty, unsplit_offset.certainty);
            if policy == CurveContext::STRICT {
                assert_eq!(split_offset.certainty, CurveCertainty::Certified);
            }
            assert_eq!(split_offset.value, unsplit_offset.value);
            if let Some(reference) = &reference {
                assert_eq!(&split_offset.value, reference);
            } else {
                reference = Some(split_offset.value);
            }
        }
    }
}

/// Reject a merge across a selected algebraic cusp. Its two incident ranges have
/// different offset scale signs.
#[test]
fn retained_parallel_offset_preserves_algebraic_cusp_partition() {
    let construction_policy = CurveContext::STRICT;
    let half = r!(1 / 2);
    let parallel = CubicBezier2::new(p(0, 0), p(0, 4), p(4, -4), p(4, 0))
        .parallel_left(half)
        .expect("the source has an exact analytic parallel");
    let analysis = parallel
        .singularity_analysis_with_policy(&CurveParameterRange2::unit(), &construction_policy)
        .expect("the parallel cusp analysis is valid");
    let Classification::Decided(analysis) = analysis else {
        panic!("the exact cusp analysis must be decided");
    };
    let [cusp, next_cusp] = analysis.parallel_cusps() else {
        panic!("the selected parallel must have two cusps");
    };
    assert!(cusp.scalar().is_none());
    let make_fragment = |start: BezierParameter2, end: BezierParameter2| {
        let range = BezierParameterRange2::try_new_with_policy(start, end, &construction_policy)
            .expect("the cusp range is valid");
        let Classification::Decided(range) = range else {
            panic!("the cusp range ordering must be decided");
        };
        let fragment =
            crate::BezierParallelFragment2::try_new(parallel.clone(), range, &construction_policy)
                .expect("a cusp is permitted at a retained range endpoint");
        let Classification::Decided(fragment) = fragment else {
            panic!("the cusp-bounded regular fragment must be decided");
        };
        fragment
    };
    let first = make_fragment(BezierParameter2::Exact(Real::zero()), cusp.clone());
    let second = make_fragment(cusp.clone(), next_cusp.clone());
    let fragments = vec![
        BezierSplitFragment2::AnalyticParallel(first.clone()),
        BezierSplitFragment2::AnalyticParallel(second.clone()),
    ];

    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let first_scale = first
            .parallel()
            .regular_fragment_derivative_scale_sign(first.range(), &policy)
            .expect("the first limiting branch scale is valid");
        let second_scale = second
            .parallel()
            .regular_fragment_derivative_scale_sign(second.range(), &policy)
            .expect("the second limiting branch scale is valid");
        let (Classification::Decided(first_scale), Classification::Decided(second_scale)) =
            (first_scale, second_scale)
        else {
            panic!("both cusp-side derivative scales must be decided");
        };
        assert_ne!(first_scale, second_scale);
        assert_eq!(
            coalesced_retained_parallel_offset_run(&fragments, 0, fragments.len(), &policy)
                .expect("the cusp partition decision is exact"),
            Classification::Decided(None),
        );
    }
}

/// Prove material and hole roles for nested and disjoint quadratic loops on their
/// zero-distance parallels. A failed separation attempt remains retryable.
/// Four connected quadratic arcs with distinct arrangement indices and certified traversal.
fn analytic_loop(
    radius: i32,
    center_x: i32,
    source_base: usize,
    policy: &CurveContext,
) -> CurveRegionBoundaryLoop2 {
    let sources = [
        QuadraticBezier2::new(
            p(center_x + radius, 0),
            p(center_x + radius, radius),
            p(center_x, radius),
        ),
        QuadraticBezier2::new(
            p(center_x, radius),
            p(center_x - radius, radius),
            p(center_x - radius, 0),
        ),
        QuadraticBezier2::new(
            p(center_x - radius, 0),
            p(center_x - radius, -radius),
            p(center_x, -radius),
        ),
        QuadraticBezier2::new(
            p(center_x, -radius),
            p(center_x + radius, -radius),
            p(center_x + radius, 0),
        ),
    ];
    let range = BezierParameterRange2::new_validated(
        BezierParameter2::Exact(Real::zero()),
        BezierParameter2::Exact(Real::one()),
    );
    let fragments = sources
        .into_iter()
        .map(|source| {
            BezierSplitFragment2::AnalyticParallel(
                crate::BezierParallelFragment2::from_certified_range(
                    source.parallel_left(Real::zero()).unwrap(),
                    range.clone(),
                    false,
                ),
            )
        })
        .collect::<Vec<_>>();
    let boundary = CurveRegionBoundaryLoop2::new(fragments, policy).unwrap();
    CurveRegionBoundaryLoop2::try_new_from_certified_arrangement_chain(
        boundary.fragments,
        (0..4)
            .map(|index| {
                CurveRegionFragmentSource2::new(source_base + index, source_base + index, 0)
            })
            .collect(),
        policy,
    )
    .unwrap()
}

/// A normalized pair of disjoint analytic loops can be shared by
/// the caller and an in-progress Boolean reconstruction.
fn shared_disjoint_loops() -> CurveRegion2 {
    let policy = CurveContext::STRICT;
    CurveRegion2::new(vec![
        analytic_loop(4, 0, 0, &policy),
        analytic_loop(2, 10, 4, &policy),
    ])
    .unwrap()
    .with_regularized_filled_left_topology(&policy)
    .unwrap()
}

/// Check that only the returned handle gains roles and that its
/// topology still certifies both left sides under the same policy.
fn assert_shared_roles(original: &CurveRegion2, result: CurveRegion2) {
    assert!(original.data.certified_loop_roles.is_none());
    assert!(!Shared::ptr_eq(&original.data, &result.data));
    assert_eq!(result.data.state, original.data.state);
    assert_eq!(result.filled_side_is_left().unwrap(), &[true, true]);
    assert_eq!(
        result.data.certified_loop_roles.as_deref(),
        Some([CurveRegionLoopRole::Material; 2].as_slice())
    );
    let replay = result
        .clone()
        .with_certified_all_material_loop_roles(2)
        .unwrap();
    assert!(Shared::ptr_eq(&result.data, &replay.data));
}

/// Explicit role lists must match the number of retained boundaries.
#[test]
fn shared_region_role_list() {
    let original = shared_disjoint_loops();
    assert!(matches!(
        original.clone().with_certified_loop_roles(vec![]),
        Err(CurveError::Topology(_))
    ));
    assert_shared_roles(
        &original,
        original
            .clone()
            .with_certified_loop_roles(vec![CurveRegionLoopRole::Material; 2])
            .unwrap(),
    );
}

/// A known material count may be published on a shared result.
#[test]
fn shared_region_role_count() {
    let original = shared_disjoint_loops();
    assert!(matches!(
        original.clone().with_certified_all_material_loop_roles(1),
        Err(CurveError::Topology(_))
    ));
    assert_shared_roles(
        &original,
        original
            .clone()
            .with_certified_all_material_loop_roles(2)
            .unwrap(),
    );
}

/// The bounds proof must leave a previously queried alias unchanged.
#[test]
fn shared_region_role_bounds() {
    let original = shared_disjoint_loops();
    let sides = original.filled_side_is_left().unwrap();
    assert_shared_roles(
        &original,
        original
            .clone()
            .with_pairwise_disjoint_material_loop_roles(&CurveContext::STRICT)
            .unwrap(),
    );
    assert!(std::ptr::eq(sides, original.filled_side_is_left().unwrap()));
}

/// Nested loops alternate roles. A refused disjointness proof can be retried.
#[test]
fn regularized_analytic_loop_roles_follow_exact_nesting() {
    let policy = CurveContext::STRICT;
    let nested = CurveRegion2::new(vec![
        analytic_loop(4, 0, 0, &policy),
        analytic_loop(2, 0, 4, &policy),
    ])
    .unwrap()
    .with_regularized_filled_left_topology(&policy)
    .unwrap();
    assert_eq!(
        nested.loop_roles_raw(&policy),
        Ok(Classification::Decided(vec![
            CurveRegionLoopRole::Material,
            CurveRegionLoopRole::Hole,
        ]))
    );

    let disjoint = CurveRegion2::new(vec![
        analytic_loop(4, 0, 0, &policy),
        analytic_loop(2, 10, 4, &policy),
    ])
    .unwrap()
    .with_regularized_filled_left_topology(&policy)
    .unwrap();
    let denied = hypersolve::work_budget::with_budget(crate::WorkBudget::ZERO, || {
        hypersolve::work_budget::consume(crate::WorkKind::AlgebraicPromotion, 1).unwrap_err();
        assert!(
            matches!(disjoint.loop_roles(), Err(ExactCurveError::Blocked(blocker)) if blocker.reason() == UncertaintyReason::BudgetExhausted)
        );
        assert!(matches!(
            disjoint
                .clone()
                .with_pairwise_disjoint_material_loop_roles(&policy),
            Err(CurveError::Blocked {
                reason: UncertaintyReason::BudgetExhausted
            })
        ));
    });
    assert!(denied.result.is_err());
    assert_eq!(
        disjoint.loop_roles_raw(&policy),
        Ok(Classification::Decided(vec![
            CurveRegionLoopRole::Material,
            CurveRegionLoopRole::Material,
        ]))
    );
    assert_eq!(
        disjoint
            .with_pairwise_disjoint_material_loop_roles(&policy)
            .unwrap()
            .data
            .certified_loop_roles
            .as_deref(),
        Some([CurveRegionLoopRole::Material; 2].as_slice()),
    );
}

/// Nest three scaled triangles with algebraic chords. Preserve material, hole and island
/// roles and assign the hole only to the outer profile.
#[test]
fn regularized_composite_chord_roles_preserve_nested_islands_and_profiles() {
    for (policy, reversed) in [
        (CurveContext::STRICT, false),
        (CurveContext::STRICT, true),
        (CurveContext::APPROXIMATE_512, false),
        (CurveContext::APPROXIMATE_512, true),
    ] {
        let base = independent_oblique_chord_pair_corner_region(&policy, reversed);
        let center_x = ((&q(1, 2).sqrt().unwrap() + Real::one()) / Real::from(3_i8)).unwrap();
        let center_y = (&q(1, 3).sqrt().unwrap() + q(1, 5).sqrt().unwrap()) / Real::from(3_i8);
        let center_y = center_y.unwrap();
        let nested_loop = |scale: i32| {
            let scale = Real::from(scale);
            let transformed = base
                .transform_affine_with_policy(
                    &scale,
                    &Real::zero(),
                    &Real::zero(),
                    &scale,
                    &-(&scale * &center_x),
                    &-(&scale * &center_y),
                    &policy,
                )
                .expect("a homothetic retained chord loop must transform exactly");
            assert_eq!(transformed.certainty, CurveCertainty::Certified);
            let [boundary] = transformed
                .value
                .into_boundary_loops()
                .try_into()
                .expect("the transformed triangle retains one loop");
            let sample = retained_loop_sample_point_evidence(&boundary, &policy)
                .expect("the transformed loop has exact sample evidence");
            assert!(matches!(
                sample,
                Classification::Decided(
                    CurvePoint2(CurvePointData2::AlgebraicChordPair(_))
                        | CurvePoint2(CurvePointData2::AlgebraicCuspChord(_))
                        | CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(_))
                        | CurvePoint2(CurvePointData2::AlgebraicChordParallel(_))
                        | CurvePoint2(CurvePointData2::AnalyticParallel(_))
                        | CurvePoint2(CurvePointData2::Similarity(_))
                )
            ));
            boundary
        };
        let region = CurveRegion2::new(vec![nested_loop(3), nested_loop(2), nested_loop(1)])
            .expect("homothetic triangles are valid retained loops");
        let expected = vec![
            CurveRegionLoopRole::Material,
            CurveRegionLoopRole::Hole,
            CurveRegionLoopRole::Material,
        ];
        assert_eq!(
            region.regularized_retained_loop_roles_raw(&policy),
            Ok(Classification::Decided(expected.clone()))
        );
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::reset();
        let regularize = || region.regularized_region_with_policy(&policy);
        #[cfg(feature = "dispatch-trace")]
        let regularized = hyperreal::dispatch_trace::with_recording(regularize);
        #[cfg(not(feature = "dispatch-trace"))]
        let regularized = regularize();
        #[cfg(feature = "dispatch-trace")]
        let trace = hyperreal::dispatch_trace::take_trace();
        let regularized = regularized
            .expect("nested composite chord loops must regularize without materialization");
        assert_eq!(regularized.certainty, CurveCertainty::Certified);
        #[cfg(feature = "dispatch-trace")]
        assert!(
            trace.path_count(
                "hypercurve",
                "curve-region-regularization-chord-side",
                "retained-endpoint-winding-probe",
            ) > 0,
            "composite chord regularization must retain the endpoint winding theorem: {trace:?}",
        );
        assert_eq!(regularized.value.boundary_loops().len(), 3);
        assert!(regularized.value.boundary_loops().iter().all(|boundary| {
            boundary
                .fragments()
                .iter()
                .all(|fragment| matches!(fragment, BezierSplitFragment2::AlgebraicChord(_)))
        }));
        assert_eq!(
            regularized.value.loop_roles_raw(&policy),
            Ok(Classification::Decided(expected.clone()))
        );
        let profiled = region
            .with_certified_loop_roles(expected)
            .expect("the exact nesting roles match the retained loops");
        let profiles = profiled
            .boundary_profiles_with_policy(&policy)
            .expect("composite point evidence must assign hole ownership");
        assert_eq!(profiles.certainty, CurveCertainty::Certified);
        let Classification::Decided(profiles) = profiles.value else {
            panic!("composite hole ownership must be decided");
        };
        assert_eq!(profiles.len(), 2);
        assert_eq!(profiles[0].material_loop_index(), 0);
        assert_eq!(profiles[0].hole_loop_indices(), &[1]);
        assert_eq!(profiles[1].material_loop_index(), 2);
        assert!(profiles[1].hole_loop_indices().is_empty());
    }
}

/// Both coordinates vanish at an irrational split of the cubic (2t² − 1, 2t³ − t).
/// Reject a line replacement despite the simple endpoint.
#[test]
fn exact_line_fragment_lowering_rejects_nonlinear_algebraic_source() {
    let policy = CurveContext::STRICT;
    let polynomial = BezierParameterPolynomial::try_new_power_basis_with_policy(
        vec![Real::from(-1_i8), Real::zero(), Real::from(2_i8)],
        &policy,
    )
    .expect("the quadratic parameter polynomial is valid");
    let Classification::Decided(polynomial) = polynomial else {
        panic!("the exact polynomial must be decided");
    };
    let interval = BezierParameterInterval::try_new_with_policy(r!(2 / 3), r!(3 / 4), &policy)
        .expect("the isolating interval is valid");
    let Classification::Decided(interval) = interval else {
        panic!("the exact interval must be decided");
    };
    let parameter =
        BezierAlgebraicParameter2::try_isolate_with_policy(polynomial, interval, &policy)
            .expect("sqrt(1/2) has one root in the supplied interval");
    let Classification::Decided(parameter) = parameter else {
        panic!("the exact algebraic parameter must be decided");
    };

    // In power form this is `(x, y) = (2t^2 - 1, 2t^3 - t)`.
    // Both coordinates are exactly zero at the irrational split while the
    // source image itself is not a line.
    let source = RationalBezier2::try_new(
        vec![
            Point2::new(Real::from(-1_i8), Real::zero()),
            Point2::new(Real::from(-1_i8), r!(-1 / 3)),
            Point2::new(r!(-1 / 3), r!(-2 / 3)),
            Point2::new(Real::one(), Real::one()),
        ],
        vec![Real::one(); 4],
    )
    .expect("the polynomial cubic has a rational Bezier representation");
    let split = source
        .split_at_parameters(&[BezierParameter2::Algebraic(parameter)], &policy)
        .expect("the exact algebraic split is constructible");
    let Classification::Decided(split) = split else {
        panic!("the exact algebraic split must be decided");
    };
    assert!(matches!(
        retained_line_fragment_segment(&split.fragments()[0], &policy),
        Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
    ));
}

/// Sharing a parameter cannot certify a finite junction at a pole. Check both simple and
/// double denominator zeros at 1/2 and compare with finite ranges.
#[test]
fn retained_boundary_identity_requires_finite_affine_endpoints() {
    // The line has W(t)=1-2t; the conic has W(t)=(1-2t)^2.
    // Their homogeneous numerators are nonzero at t=1/2, so that
    // parameter is a true pole, even when both fragments share it.
    let sources = [
        BezierSubcurve2::Rational(
            RationalBezier2::try_new(vec![p(0, 0), p(2, 0)], vec![Real::one(), -Real::one()])
                .unwrap(),
        ),
        BezierSubcurve2::RationalQuadratic(
            RationalQuadraticBezier2::try_new(
                p(0, 0),
                p(1, 1),
                p(2, 0),
                Real::one(),
                -Real::one(),
                Real::one(),
            )
            .unwrap(),
        ),
    ];
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (family, source) in sources.iter().enumerate() {
            for (range, (start, end, finite)) in [
                (Real::zero(), q(1, 4), true),
                (q(3, 4), Real::one(), true),
                (Real::zero(), q(1, 2), false),
                (q(1, 2), Real::one(), false),
            ]
            .into_iter()
            .enumerate()
            {
                let fragments =
                    [false, true].map(|reversed| BezierSplitFragment2::RetainedBezier {
                        source_curve: source.clone(),
                        start: BezierParameter2::Exact(start.clone()),
                        end: BezierParameter2::Exact(end.clone()),
                        reversed,
                        start_image: None,
                        end_image: None,
                    });
                assert_eq!(
                    CurveRegionBoundaryLoop2::new(fragments.into(), &policy).is_ok(),
                    finite,
                    "shared parameter identity needs affine endpoints: policy={policy:?}, family={family}, range={range}",
                );
            }
        }
    }
}

/// Bound the cache overhead, require a one-word region handle and check that canonical
/// empty handles share storage even when a clone is consumed.
#[test]
fn curve_region_is_one_word_and_empty_data_is_process_shared() {
    assert!(
        core::mem::size_of::<PolicyEvaluationCache<Option<Real>>>()
            <= core::mem::size_of::<OnceLock<CurveResult<Option<Real>>>>()
                + core::mem::size_of::<usize>(),
        "policy-aware signed-area caching must add at most one alignment word"
    );
    let first = CurveRegion2::empty();
    let second = CurveRegion2::default();

    assert_eq!(
        core::mem::size_of::<CurveRegion2>(),
        core::mem::size_of::<usize>()
    );
    assert!(Shared::ptr_eq(&first.data, &second.data));
    assert!(first.clone().into_boundary_loops().is_empty());
}

/// Normalize an authored region through two handles. The certified image must be shared
/// and remain queryable after the original storage is released.
#[test]
fn authored_region_clones_share_certified_normalization_without_retaining_the_input() {
    let path = CurvePath2::try_new(vec![
        Curve2::try_from(QuadraticBezier2::new(p(0, 0), p(1, 2), p(2, 0))).unwrap(),
        Curve2::try_from(LineSeg2::try_new(p(2, 0), p(0, 0)).unwrap()).unwrap(),
    ])
    .unwrap();
    for first_policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let authored = CurveRegion2::try_from_boundary_paths_raw(
            std::slice::from_ref(&path),
            &CurveContext::STRICT,
        )
        .unwrap();
        let cloned = authored.clone();
        let normalized = authored
            .regularized_region_with_policy(&first_policy)
            .unwrap();
        assert_eq!(normalized.certainty, CurveCertainty::Certified);
        assert!(!Shared::ptr_eq(&normalized.value.data, &authored.data));
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let replay = cloned.regularized_region_with_policy(&policy).unwrap();
            assert_eq!(replay.certainty, CurveCertainty::Certified);
            assert!(Shared::ptr_eq(&normalized.value.data, &replay.value.data));
        }
        drop(cloned);
        assert!(
            Shared::try_unwrap(authored.data).is_ok(),
            "normalization must not retain its input region"
        );
        assert_eq!(
            normalized
                .value
                .classify_point_with_policy(
                    &Point2::new(Real::one(), r!(1 / 2)).into(),
                    &CurveContext::STRICT,
                )
                .unwrap()
                .value,
            Classification::Decided(RegionPointLocation::Inside),
        );
    }
}

/// An unarranged rational boundary crosses a rectangle. Require a boundary blocker for
/// both native nesting and loop-role assignment.
#[test]
fn raw_crossing_loops_need_arrangement_before_nesting() {
    let curved = CurvePath2::try_new(vec![
        Curve2::try_from(
            RationalBezier2::try_new(
                vec![p(-2, 0), p(0, 4), p(2, 0)],
                vec![Real::one(), Real::from(2), Real::one()],
            )
            .unwrap(),
        )
        .unwrap(),
        Curve2::try_from(LineSeg2::try_new(p(2, 0), p(2, -2)).unwrap()).unwrap(),
        Curve2::try_from(LineSeg2::try_new(p(2, -2), p(-2, -2)).unwrap()).unwrap(),
        Curve2::try_from(LineSeg2::try_new(p(-2, -2), p(-2, 0)).unwrap()).unwrap(),
    ])
    .unwrap();
    let corners = [p(-1, 2), p(1, 2), p(1, 5), p(-1, 5), p(-1, 2)];
    let cutter = CurvePath2::try_new(
        corners
            .windows(2)
            .map(|edge| {
                Curve2::try_from(LineSeg2::try_new(edge[0].clone(), edge[1].clone()).unwrap())
                    .unwrap()
            })
            .collect(),
    )
    .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let raw =
            CurveRegion2::try_from_boundary_paths_raw(&[curved.clone(), cutter.clone()], &policy)
                .unwrap();
        assert!(matches!(
            raw.native_loop_nesting_raw(&policy).unwrap(),
            Classification::Uncertain(UncertaintyReason::Boundary)
        ));
        assert_eq!(
            raw.loop_roles_raw(&policy).unwrap(),
            Classification::Uncertain(UncertaintyReason::Boundary)
        );
    }
}

/// Strict construction blocks on an unresolved closure. Check the preview receipt on the
/// empty result separately from a strictly certified empty control.
#[test]
fn boundary_path_construction_obeys_selected_terminal_policy() {
    let start = Point2::new(Real::e().sin(), Real::zero());
    let end = Point2::new(Real::e().sin() + terminally_unresolved_zero(), Real::zero());
    let path = CurvePath2::try_new(vec![
        Curve2::try_from(QuadraticBezier2::new(start, p(0, 1), end)).unwrap(),
    ])
    .expect("one-curve path construction has no adjacency decision");

    let strict = CurveRegion2::try_from_boundary_paths_with_policy(
        std::slice::from_ref(&path),
        crate::FillRule::EvenOdd,
        &CurveContext::STRICT,
    )
    .expect_err("strict construction must preserve an undecidable closure");
    assert!(matches!(
        strict,
        ExactCurveError::Blocked(blocker)
            if blocker.operation() == CurveOperation2::Construction
                && blocker.reason() == UncertaintyReason::RealSign
    ));

    let approximate = CurveRegion2::try_from_boundary_paths_with_policy(
        std::slice::from_ref(&path),
        crate::FillRule::EvenOdd,
        &CurveContext::APPROXIMATE_512,
    )
    .expect("the authorized terminal equality must close the path");
    assert_eq!(
        approximate.certainty,
        CurveCertainty::Approximate512Consumed
    );
    assert!(approximate.value.is_empty());

    let exact_start = p(0, 0);
    let exact_path = CurvePath2::try_new(vec![
        Curve2::try_from(QuadraticBezier2::new(
            exact_start.clone(),
            p(1, 1),
            exact_start,
        ))
        .unwrap(),
    ])
    .unwrap();
    let exact = CurveRegion2::try_from_boundary_paths_with_policy(
        &[exact_path],
        crate::FillRule::EvenOdd,
        &CurveContext::STRICT,
    )
    .unwrap()
    .into_value();
    assert!(exact.is_empty());
    assert!(exact.data.strict_materialized_connectivity_certified);
}

/// Measure an unresolved rational line and its enclosing loop. Verify the qualified area
/// and moments, then check that a strict query cannot inherit the preview decision.
#[test]
fn rational_line_measurements_obey_policy_and_isolate_cached_certainty() {
    let undecidable_zero = terminally_unresolved_zero();
    let line_y = || Real::one() + &undecidable_zero;
    let rational = RationalBezier2::try_new(
        vec![
            p(1, 1),
            Point2::new(Real::from(2_i8), line_y()),
            Point2::new(Real::from(3_i8), line_y()),
            Point2::new(Real::from(4_i8), line_y()),
            p(5, 1),
        ],
        vec![
            Real::one(),
            Real::from(2_i8),
            Real::from(3_i8),
            Real::from(5_i8),
            Real::from(10_i8),
        ],
    )
    .expect("positive weights define a finite rational curve");
    assert_eq!(rational.signed_area_contribution().unwrap(), None);
    assert_eq!(rational.area_moments_contribution().unwrap(), None);

    let curve = BezierSubcurve2::Rational(rational);
    let strict_area = curve
        .signed_area_contribution(&CurveContext::STRICT)
        .unwrap();
    assert_eq!(strict_area.certainty, CurveCertainty::Certified);
    assert_eq!(
        strict_area.value,
        Classification::Uncertain(UncertaintyReason::RealSign)
    );
    let approximate_area = curve
        .signed_area_contribution(&CurveContext::APPROXIMATE_512)
        .unwrap();
    assert_eq!(
        approximate_area.certainty,
        CurveCertainty::Approximate512Consumed
    );
    assert_eq!(
        approximate_area.value,
        Classification::Decided(Some(Real::from(-2_i8)))
    );

    let strict_moments = curve
        .area_moments_contribution(&CurveContext::STRICT)
        .unwrap();
    assert_eq!(strict_moments.certainty, CurveCertainty::Certified);
    assert_eq!(
        strict_moments.value,
        Classification::Uncertain(UncertaintyReason::RealSign)
    );
    let expected_moments = BezierAreaMoments2::line_contribution(&p(1, 1), &p(5, 1)).unwrap();
    let approximate_moments = curve
        .area_moments_contribution(&CurveContext::APPROXIMATE_512)
        .unwrap();
    assert_eq!(
        approximate_moments.certainty,
        CurveCertainty::Approximate512Consumed
    );
    assert_eq!(
        approximate_moments.value,
        Classification::Decided(Some(expected_moments))
    );

    let loop_ = CurveRegionBoundaryLoop2::new(
        vec![
            BezierSplitFragment2::Materialized {
                start: BezierParameter2::Exact(Real::zero()),
                end: BezierParameter2::Exact(Real::one()),
                curve,
            },
            quadratic_fragment(p(5, 1), p(5, 2), p(5, 3)),
            quadratic_fragment(p(5, 3), p(3, 3), p(1, 3)),
            quadratic_fragment(p(1, 3), p(1, 2), p(1, 1)),
        ],
        &CurveContext::STRICT,
    )
    .expect("exact endpoints close the retained loop");
    let region = CurveRegion2::new(vec![loop_]).expect("one retained loop");

    let approximate = region
        .signed_area_with_policy(&CurveContext::APPROXIMATE_512)
        .unwrap();
    assert_eq!(
        approximate.certainty,
        CurveCertainty::Approximate512Consumed
    );
    assert_eq!(
        approximate.value,
        Classification::Decided(Some(Real::from(8_i8)))
    );
    let strict = region
        .signed_area_with_policy(&CurveContext::STRICT)
        .unwrap();
    assert_eq!(strict.certainty, CurveCertainty::Certified);
    assert_eq!(
        strict.value,
        Classification::Uncertain(UncertaintyReason::RealSign)
    );
    assert_eq!(
        region
            .signed_area_with_policy(&CurveContext::APPROXIMATE_512)
            .unwrap()
            .certainty,
        CurveCertainty::Approximate512Consumed
    );
}

/// Check the transformed control point and certainty of region edits. Strict
/// segmentation and offset stay blocked where the preview policy consumes its terminal.
#[test]
fn curve_region_mutations_report_selected_terminal_policy() {
    let undecidable_zero = terminally_unresolved_zero();
    let region = single_quadratic_loop_region(false);

    let scale = Real::one() + &undecidable_zero;
    let strict_transform = region
        .transform_affine_with_policy(
            &scale,
            &Real::zero(),
            &Real::zero(),
            &Real::one(),
            &Real::zero(),
            &Real::zero(),
            &CurveContext::STRICT,
        )
        .expect("the determinant is certified positive without deciding the symbolic zero");
    assert_eq!(strict_transform.certainty, CurveCertainty::Certified);
    let approximate_transform = region
        .transform_affine_with_policy(
            &scale,
            &Real::zero(),
            &Real::zero(),
            &Real::one(),
            &Real::zero(),
            &Real::zero(),
            &CurveContext::APPROXIMATE_512,
        )
        .expect("the same certified determinant is valid under the broader policy");
    assert_eq!(approximate_transform.certainty, CurveCertainty::Certified);
    let BezierSplitFragment2::Materialized {
        curve: BezierSubcurve2::Quadratic(first),
        ..
    } = &approximate_transform.value.boundary_loops()[0].fragments()[0]
    else {
        panic!("the transformed quadratic boundary must remain materialized");
    };
    let expected_control = Point2::new(scale.clone(), Real::zero());
    assert_eq!(
        first.control(),
        &expected_control,
        "the terminal policy must not replace transformed coordinates"
    );

    let identity = crate::Similarity2::try_from_real_affine(
        Real::one(),
        Real::zero(),
        Real::zero(),
        Real::one(),
        Real::zero(),
        Real::zero(),
    )
    .unwrap();
    assert_eq!(
        region
            .transform_similarity_with_policy(&identity, &CurveContext::APPROXIMATE_512)
            .unwrap()
            .certainty,
        CurveCertainty::Certified
    );

    let bent = CurveRegion2::new(vec![
        CurveRegionBoundaryLoop2::new(
            vec![
                quadratic_fragment(
                    p(0, 0),
                    Point2::new(Real::one(), Real::one() + &undecidable_zero),
                    p(2, 0),
                ),
                quadratic_fragment(p(2, 0), p(2, 1), p(2, 2)),
                quadratic_fragment(p(2, 2), p(1, 2), p(0, 2)),
                quadratic_fragment(p(0, 2), p(0, 1), p(0, 0)),
            ],
            &CurveContext::STRICT,
        )
        .unwrap(),
    ])
    .unwrap();
    let flattening =
        BezierFlatteningOptions::try_new_with_policy(Real::one(), 4, &CurveContext::STRICT)
            .unwrap();
    let strict_segmentation = bent
        .segment_certified_with_policy(&flattening, &CurveContext::STRICT)
        .unwrap();
    assert_eq!(strict_segmentation.certainty, CurveCertainty::Certified);
    assert!(matches!(
        strict_segmentation.value,
        Classification::Uncertain(UncertaintyReason::Ordering)
    ));
    let approximate_segmentation = bent
        .segment_certified_with_policy(&flattening, &CurveContext::APPROXIMATE_512)
        .unwrap();
    assert_eq!(
        approximate_segmentation.certainty,
        CurveCertainty::Approximate512Consumed
    );
    assert!(matches!(
        approximate_segmentation.value,
        Classification::Decided(_)
    ));

    let collapse_distance = -Real::one() + &undecidable_zero;
    let strict_offset = region.offset_with_policy(
        collapse_distance.clone(),
        &OffsetCornerStyle2::Round,
        &CurveContext::STRICT,
    );
    assert!(matches!(strict_offset, Err(ExactCurveError::Blocked(_))));
    let approximate_offset = region
        .offset_with_policy(
            collapse_distance,
            &OffsetCornerStyle2::Round,
            &CurveContext::APPROXIMATE_512,
        )
        .unwrap();
    assert_eq!(
        approximate_offset.certainty,
        CurveCertainty::Approximate512Consumed
    );
}

/// Keep the full polynomial chart and its original unit parameters as a fragment.
fn quadratic_fragment(start: Point2, control: Point2, end: Point2) -> BezierSplitFragment2 {
    BezierSplitFragment2::Materialized {
        start: BezierParameter2::Exact(Real::zero()),
        end: BezierParameter2::Exact(Real::one()),
        curve: BezierSubcurve2::Quadratic(QuadraticBezier2::new(start, control, end)),
    }
}

/// Use the complete unit chart of a materialized rational quadratic
/// with weights (1, 1/2, 1), retaining its nonuniform parameterization.
fn rational_quadratic_fragment(
    start: Point2,
    control: Point2,
    end: Point2,
) -> BezierSplitFragment2 {
    let half = r!(1 / 2);
    BezierSplitFragment2::Materialized {
        start: BezierParameter2::Exact(Real::zero()),
        end: BezierParameter2::Exact(Real::one()),
        curve: BezierSubcurve2::RationalQuadratic(
            RationalQuadraticBezier2::try_new(start, control, end, Real::one(), half, Real::one())
                .unwrap(),
        ),
    }
}

/// Trace the square `[0,2] × [0,2]` with four collinear rational
/// quadratics. Construct the loop under strict predicates.
fn single_rational_quadratic_loop_region() -> CurveRegion2 {
    let fragments = vec![
        rational_quadratic_fragment(p(0, 0), p(1, 0), p(2, 0)),
        rational_quadratic_fragment(p(2, 0), p(2, 1), p(2, 2)),
        rational_quadratic_fragment(p(2, 2), p(1, 2), p(0, 2)),
        rational_quadratic_fragment(p(0, 2), p(0, 1), p(0, 0)),
    ];
    CurveRegion2::new(vec![
        CurveRegionBoundaryLoop2::new(fragments, &CurveContext::STRICT)
            .expect("closed retained rational-quadratic loop"),
    ])
    .expect("one retained rational-quadratic loop")
}

/// Square `[0,2]²` with one materialized quadratic per edge in the requested orientation.
fn single_quadratic_loop_region(clockwise: bool) -> CurveRegion2 {
    let fragments = if clockwise {
        vec![
            quadratic_fragment(p(0, 0), p(0, 1), p(0, 2)),
            quadratic_fragment(p(0, 2), p(1, 2), p(2, 2)),
            quadratic_fragment(p(2, 2), p(2, 1), p(2, 0)),
            quadratic_fragment(p(2, 0), p(1, 0), p(0, 0)),
        ]
    } else {
        vec![
            quadratic_fragment(p(0, 0), p(1, 0), p(2, 0)),
            quadratic_fragment(p(2, 0), p(2, 1), p(2, 2)),
            quadratic_fragment(p(2, 2), p(1, 2), p(0, 2)),
            quadratic_fragment(p(0, 2), p(0, 1), p(0, 0)),
        ]
    };
    CurveRegion2::new(vec![
        CurveRegionBoundaryLoop2::new(fragments, &CurveContext::STRICT)
            .expect("closed retained quadratic loop"),
    ])
    .expect("one retained loop")
}

/// A clone shares the region and warms the original signed-area cache. Consuming the
/// clone leaves the original loop available.
#[test]
fn curve_region_clones_share_geometry_and_lazy_caches() {
    let region = single_quadratic_loop_region(false);
    let clone = region.clone();
    let policy = CurveContext::STRICT;

    assert!(Shared::ptr_eq(&region.data, &clone.data));
    assert!(region.data.signed_area_cache.is_empty());
    let clone_area = clone
        .signed_area_with_policy(&policy)
        .expect("clone area")
        .into_value();
    assert!(matches!(clone_area, Classification::Decided(Some(_))));
    assert!(!region.data.signed_area_cache.is_empty());
    assert_eq!(
        clone_area,
        region
            .signed_area_with_policy(&policy)
            .expect("source area")
            .into_value()
    );

    let cloned_loops = clone.into_boundary_loops();
    assert_eq!(cloned_loops, region.boundary_loops());
    assert_eq!(region.len(), 1);
}

/// Read the filled side from a single square’s signed area in either orientation. The
/// nesting bounds must stay uninitialized.
#[test]
fn single_loop_filled_side_uses_area_without_constructing_nesting_bounds() {
    let policy = CurveContext::STRICT;
    for (clockwise, expected) in [(false, true), (true, false)] {
        let region = single_quadratic_loop_region(clockwise);
        assert!(region.data.native_boundary_bounds.is_empty());
        assert!(matches!(
            region.filled_side_is_left_with_policy(&policy),
            Ok(CurveOutcome {
                value: Classification::Decided(sides),
                ..
            }) if sides == [expected]
        ));
        assert!(region.data.native_boundary_bounds.is_empty());
    }
}

/// Compare the native query box to the exact control hull and check containment at the
/// nine eighth-step parameters.
#[test]
fn native_query_bounds_use_exact_conservative_control_hulls() {
    let policy = CurveContext::STRICT;
    let cubic = CubicBezier2::new(p(0, 0), p(0, 6), p(4, 6), p(4, 0));
    let curve = BezierSubcurve2::Cubic(cubic.clone());
    let query_bounds = match subcurve_query_bounds(&curve, &policy) {
        Classification::Decided(bounds) => bounds,
        Classification::Uncertain(reason) => {
            panic!("polynomial control hull unexpectedly uncertain: {reason:?}")
        }
    };
    let control_hull = match Aabb2::from_points(cubic.control_points()) {
        Classification::Decided(bounds) => bounds,
        Classification::Uncertain(reason) => {
            panic!("polynomial control hull unexpectedly uncertain: {reason:?}")
        }
    };
    let tight_bounds = match cubic.certified_bounds() {
        Classification::Decided(bounds) => bounds,
        Classification::Uncertain(reason) => {
            panic!("cubic tight bounds unexpectedly uncertain: {reason:?}")
        }
    };

    assert_eq!(query_bounds, control_hull);
    assert_eq!(
        compare_reals(query_bounds.max().y(), tight_bounds.max().y(), &policy),
        Some(Ordering::Greater)
    );
    for numerator in 0_i32..=8 {
        let parameter = (Real::from(numerator) / Real::from(8_i32)).unwrap();
        assert_eq!(
            query_bounds.contains_point_with_policy(&cubic.point_at(parameter).unwrap(), &policy),
            Classification::Decided(true)
        );
    }
}

/// Require left-side material for two independently constructed squares with
/// rational quadratic edges and one shared integral after both strict decisions.
#[test]
fn independent_region_orientations_share_equal_conic_area_kernels() {
    let policy = CurveContext::STRICT;
    let first = single_rational_quadratic_loop_region();
    let second = single_rational_quadratic_loop_region();
    let mut cache = RationalQuadraticAreaIntegralCache::default();

    assert!(matches!(
        first.filled_side_is_left_with_area_cache(&policy, &mut cache),
        Ok(Classification::Decided([true]))
    ));
    assert_eq!(cache.retained_integral_count(), 1);
    assert!(matches!(
        second.filled_side_is_left_with_area_cache(&policy, &mut cache),
        Ok(Classification::Decided([true]))
    ));
    assert_eq!(cache.retained_integral_count(), 1);
}

/// A conic with weights 1, −1, 1 has a projective singularity. Even a distant point
/// query must preserve the boundary blocker.
#[test]
fn retained_subcurve_point_query_preserves_projective_denominator_uncertainty() {
    let conic = RationalQuadraticBezier2::try_new(
        p(0, 0),
        p(1, 0),
        p(2, 0),
        1.into(),
        (-1).into(),
        1.into(),
    )
    .unwrap();
    let subcurve = BezierSubcurve2::RationalQuadratic(conic);

    assert_eq!(
        subcurve_contains_point(&subcurve, &p(100, 0), &CurveContext::STRICT),
        Classification::Uncertain(UncertaintyReason::Boundary)
    );
}

/// Recover native circular geometry from rational semicircle spans with irrational
/// weights. Verify interior, boundary and exterior classifications and the cached
/// specialization.
#[test]
fn irrational_weight_semicircle_region_recovers_exact_native_accelerator() {
    let policy = CurveContext::STRICT;
    let arcs = [
        CircularArc2::try_from_center(p(0, 0), p(2, 0), p(1, 0), true).unwrap(),
        CircularArc2::try_from_center(p(2, 0), p(0, 0), p(1, 0), true).unwrap(),
    ];
    let mut curves = Vec::with_capacity(4);
    for arc in arcs {
        for span in arc
            .rational_bezier_decomposition_with_policy(&policy)
            .unwrap()
            .into_value()
            .spans()
        {
            let curve = span.curve();
            let controls = curve.control_points();
            let weights = curve.weights();
            curves.push(
                Curve2::try_from(
                    RationalQuadraticBezier2::try_new(
                        controls[0].clone(),
                        controls[1].clone(),
                        controls[2].clone(),
                        weights[0].clone(),
                        weights[1].clone(),
                        weights[2].clone(),
                    )
                    .unwrap(),
                )
                .unwrap(),
            );
        }
    }
    let region = CurveRegion2::try_from_boundary_paths_with_policy(
        &[CurvePath2::try_new(curves).unwrap()],
        crate::FillRule::EvenOdd,
        &policy,
    )
    .unwrap()
    .into_value();
    let point = Point2::new(Real::one(), r!(1 / 2));
    assert_eq!(
        region
            .classify_point_with_policy(&point.clone().into(), &policy)
            .map(CurveOutcome::into_value),
        Ok(Classification::Decided(RegionPointLocation::Inside))
    );
    assert_eq!(
        region
            .classify_point_with_policy(&p(1, 1).into(), &policy)
            .map(CurveOutcome::into_value),
        Ok(Classification::Decided(RegionPointLocation::Boundary))
    );
    assert_eq!(
        region
            .classify_point_with_policy(&p(1, 2).into(), &policy)
            .map(CurveOutcome::into_value),
        Ok(Classification::Decided(RegionPointLocation::Outside))
    );
    assert!(matches!(
        region.data.line_image_region.certified(),
        Some(Some(_))
    ));
}

/// Compare the moments of nonuniform rational line parameterizations with the exact line
/// integral from (2, 0) to (4, 2).
#[test]
fn nonuniform_rational_line_images_use_exact_geometric_moments() {
    let expected = BezierAreaMoments2::line_contribution(&p(2, 0), &p(4, 2)).unwrap();
    let quadratic = BezierSubcurve2::RationalQuadratic(
        RationalQuadraticBezier2::try_new(
            p(2, 0),
            p(3, 1),
            p(4, 2),
            Real::one(),
            Real::from(2),
            Real::from(3),
        )
        .unwrap(),
    );
    assert_eq!(
        quadratic
            .area_moments_contribution(&CurveContext::STRICT)
            .unwrap()
            .into_value(),
        Classification::Decided(Some(expected.clone()))
    );

    let rational = BezierSubcurve2::Rational(
        RationalBezier2::try_new(
            vec![p(2, 0), p(3, 1), p(4, 2)],
            vec![Real::one(), Real::from(3), Real::from(5)],
        )
        .unwrap(),
    );
    assert_eq!(
        rational
            .area_moments_contribution(&CurveContext::STRICT)
            .unwrap()
            .into_value(),
        Classification::Decided(Some(expected))
    );
}

/// Regularize overlapping material and hole rectangles with nonzero fill. The left probe
/// stays inside and the right probe lies outside.
#[test]
fn explicit_signed_loops_classify_after_regularization() {
    /// Close four line segments counterclockwise for increasing x limits
    /// and fixed horizontal sides at y = −3 and 3.
    fn rectangle(min_x: i32, max_x: i32) -> CurvePath2 {
        let corners = [p(min_x, -3), p(max_x, -3), p(max_x, 3), p(min_x, 3)];
        CurvePath2::try_new(
            (0..4)
                .map(|index| {
                    Curve2::try_from(
                        LineSeg2::try_new(corners[index].clone(), corners[(index + 1) % 4].clone())
                            .unwrap(),
                    )
                    .unwrap()
                })
                .collect(),
        )
        .unwrap()
    }

    use crate::test_support::certified;
    let policy = CurveContext::STRICT;
    let region = certified(
        CurveRegion2::try_from_boundary_paths_with_loop_semantics_with_policy(
            &[rectangle(-3, 3), rectangle(1, 7)],
            &[CurveRegionLoopRole::Material, CurveRegionLoopRole::Hole],
            &[FillRule::NonZero, FillRule::NonZero],
            &policy,
        )
        .unwrap(),
    );
    assert_eq!(
        region
            .classify_point_with_policy(&p(-2, 0).into(), &policy)
            .map(certified),
        Ok(Classification::Decided(RegionPointLocation::Inside))
    );
    assert_eq!(
        region
            .classify_point_with_policy(&p(2, 0).into(), &policy)
            .map(certified),
        Ok(Classification::Decided(RegionPointLocation::Outside))
    );
}

/// Compare both operand orders under quarter turns, reflection and
/// reversal. The endpoint curvature fixes the expected traversal,
/// including the one-sided direction at the initial cusp.
#[test]
fn parallel_vector_opposition_preserves_ordered_signs_and_policy() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for turns in 0..4 {
            for reflected in [false, true] {
                let rotate = |mut x: i32, mut y: i32| {
                    if reflected {
                        y = -y;
                    }
                    for _ in 0..turns {
                        (x, y) = (-y, x);
                    }
                    (x, y)
                };
                let point = |x, y| {
                    let (x, y) = rotate(x, y);
                    p(x, y)
                };
                let source = QuadraticBezier2::new(point(0, 0), point(1, 0), point(2, 1));
                for distance in [-8, -3, -2, 0, 2, 3, 8] {
                    let parallel = source.parallel_left(Real::from(distance)).unwrap();
                    for end in [false, true] {
                        for reversed in [false, true] {
                            // The source curvature is ±1/(2(1+t²)^(3/2)).
                            // Thus the parallel scale changes sign at distance 2
                            // at t=0 and 4√2 at t=1; no scalar predicate is the oracle.
                            let signed_distance = if reflected { -distance } else { distance };
                            let scale = if end {
                                if signed_distance > 0 && signed_distance * signed_distance > 32 {
                                    -1
                                } else {
                                    1
                                }
                            } else {
                                match signed_distance.cmp(&2) {
                                    std::cmp::Ordering::Less => 1,
                                    std::cmp::Ordering::Equal => 1, // one-sided interior scale at the endpoint cusp
                                    std::cmp::Ordering::Greater => -1,
                                }
                            };
                            let direction = scale * if reversed { -1 } else { 1 };
                            let (dx, dy) =
                                rotate(2 * direction, if end { 2 * direction } else { 0 });
                            let Classification::Decided(tangent) = exact_parallel_endpoint_tangent(
                                &parallel,
                                &parallel,
                                &if end {
                                    CurveParameterRange2::try_new(
                                        q(9, 10).into(),
                                        Real::one().into(),
                                    )
                                    .unwrap()
                                } else {
                                    CurveParameterRange2::try_new(
                                        Real::zero().into(),
                                        q(1, 10).into(),
                                    )
                                    .unwrap()
                                },
                                &BezierParameter2::Exact(Real::from(i32::from(end))),
                                if scale > 0 {
                                    RealSign::Positive
                                } else {
                                    RealSign::Negative
                                },
                                reversed,
                            )
                            .unwrap() else {
                                panic!("the regular parallel owns a tangent")
                            };
                            for (vx, vy) in [
                                (1, 0),
                                (-1, 0),
                                (0, 1),
                                (0, -1),
                                (1, 1),
                                (-1, -1),
                                (1, -1),
                                (-1, 1),
                                (0, 0),
                            ] {
                                let (vx, vy) = rotate(vx, vy);
                                let vector =
                                    CurveTangent2::RepresentedDirection((vx.into(), vy.into()));
                                let expected = if dx * vy - dy * vx != 0 {
                                    Classification::Decided(false)
                                } else {
                                    match (dx * vx + dy * vy).cmp(&0) {
                                        std::cmp::Ordering::Less => Classification::Decided(true),
                                        std::cmp::Ordering::Greater => {
                                            Classification::Decided(false)
                                        }
                                        std::cmp::Ordering::Equal => {
                                            Classification::Uncertain(UncertaintyReason::Boundary)
                                        }
                                    }
                                };
                                for (first, second) in [(&tangent, &vector), (&vector, &tangent)] {
                                    let outcome = crate::policy::resolve_certified_value(
                                        &policy,
                                        |attempt| {
                                            curve_tangents_are_opposite(first, second, attempt)
                                        },
                                    );
                                    assert_eq!(outcome.certainty, CurveCertainty::Certified);
                                    assert_eq!(
                                        outcome.value, expected,
                                        "distance={distance}, end={end}, reflected={reflected}, reversed={reversed}, vector=({vx},{vy})"
                                    );
                                }
                            }
                        }
                    }
                }
            }
        }
    }
    let z = (Real::e() + Real::one()).sin()
        - Real::e().sin() * Real::one().cos()
        - Real::e().cos() * Real::one().sin();
    let parallel = QuadraticBezier2::new(p(0, 0), p(1, 0), p(2, 1))
        .parallel_left(Real::zero())
        .unwrap();
    let Classification::Decided(tangent) = exact_parallel_endpoint_tangent(
        &parallel,
        &parallel,
        &CurveParameterRange2::unit(),
        &BezierParameter2::Exact(Real::zero()),
        RealSign::Positive,
        false,
    )
    .unwrap() else {
        panic!("the nonstationary endpoint owns a tangent")
    };
    for sign in [-1, 1] {
        let vector = CurveTangent2::RepresentedDirection((Real::from(sign), z.clone()));
        for (first, second) in [(&tangent, &vector), (&vector, &tangent)] {
            for policy in [
                CurveContext::STRICT,
                CurveContext::APPROXIMATE_512,
                CurveContext::STRICT,
            ] {
                let outcome = crate::policy::resolve_certified_value(&policy, |attempt| {
                    curve_tangents_are_opposite(first, second, attempt)
                });
                if policy == CurveContext::STRICT {
                    assert_eq!(outcome.certainty, CurveCertainty::Certified);
                    assert!(matches!(outcome.value, Classification::Uncertain(_)));
                } else {
                    assert_eq!(outcome.certainty, CurveCertainty::Approximate512Consumed);
                    assert_eq!(outcome.value, Classification::Decided(sign < 0));
                }
            }
        }
    }
}

/// An unresolved dot must not qualify the represented transverse decision.
/// The parallel kernel currently requests both signs. Check its strict
/// decline and qualified result, then restore the strict requirement.
#[test]
fn joint_tangent_query_preserves_cross_only_certainty() {
    let z = (Real::e() + Real::one()).sin()
        - Real::e().sin() * Real::one().cos()
        - Real::e().cos() * Real::one().sin();
    let represented = CurveTangent2::RepresentedDirection((Real::one(), Real::zero()));
    let parallel = QuadraticBezier2::new(p(0, 0), p(1, 0), p(2, 1))
        .parallel_left(Real::zero())
        .unwrap();
    let Classification::Decided(retained) = exact_parallel_endpoint_tangent(
        &parallel,
        &parallel,
        &CurveParameterRange2::unit(),
        &BezierParameter2::Exact(Real::zero()),
        RealSign::Positive,
        false,
    )
    .unwrap() else {
        panic!("regular source tangent")
    };
    drop(parallel);
    let vector = CurveTangent2::RepresentedDirection((z, Real::one()));
    for policy in [
        CurveContext::STRICT,
        CurveContext::APPROXIMATE_512,
        CurveContext::STRICT,
    ] {
        for (first, second) in [(&represented, &vector), (&vector, &represented)] {
            let outcome = crate::policy::resolve_certified_value(&policy, |attempt| {
                curve_tangents_are_opposite(first, second, attempt)
            });
            assert_eq!(outcome.certainty, CurveCertainty::Certified);
            assert_eq!(outcome.value, Classification::Decided(false));
        }
        // This existing pair kernel requires both signs, including on its
        // cross-only entry point. Reuse must preserve that current contract.
        for (first, second) in [(&retained, &vector), (&vector, &retained)] {
            let outcome = crate::policy::resolve_certified_value(&policy, |attempt| {
                curve_tangents_are_opposite(first, second, attempt)
            });
            if policy == CurveContext::STRICT {
                assert_eq!(outcome.certainty, CurveCertainty::Certified);
                assert_eq!(
                    outcome.value,
                    Classification::Uncertain(UncertaintyReason::RealSign)
                );
            } else {
                assert_eq!(outcome.certainty, CurveCertainty::Approximate512Consumed);
                assert_eq!(outcome.value, Classification::Decided(false));
            }
        }
    }
}

/// Construct one of six traversal witnesses along a signed coordinate axis.
/// Use a vector, source parallel, chord, radial tangent, selected circle or
/// chord-normal contact. The selected cases use the same algebraic center.
fn tangent_family_with_cardinal_direction(
    family: u8,
    dx: i32,
    dy: i32,
    policy: &CurveContext,
) -> CurveTangent2 {
    match family {
        0 => CurveTangent2::RepresentedDirection((dx.into(), dy.into())),
        1 => {
            let parallel = QuadraticBezier2::new(p(0, 0), p(dx, dy), p(2 * dx + dy, 2 * dy - dx))
                .parallel_left(Real::zero())
                .unwrap();
            let Classification::Decided(tangent) = exact_parallel_endpoint_tangent(
                &parallel,
                &parallel,
                &CurveParameterRange2::unit(),
                &BezierParameter2::Exact(Real::zero()),
                RealSign::Positive,
                false,
            )
            .unwrap() else {
                panic!("regular cardinal tangent")
            };
            tangent
        }
        2 => {
            let Classification::Decided(chord) =
                crate::BezierAlgebraicChord2::try_new(p(0, 0).into(), p(dx, dy).into(), policy)
                    .unwrap()
            else {
                panic!("nonzero cardinal chord")
            };
            CurveTangent2::AlgebraicChord(chord)
        }
        3 => CurveTangent2::CircularPoint {
            point: p(-dy, dx).into(),
            circle: triomphe::Arc::new(crate::rational_bezier::RationalQuadraticCircle2 {
                center: p(0, 0),
                radius_squared: Real::one(),
                tangent_contacts: None,
            }),
            clockwise: true,
        },
        4 => {
            let (_, center) = selected_circle_fixture_center(policy);
            let Classification::Decided(Some(circle)) =
                crate::bezier_offset::BezierAlgebraicCuspSemicircle2::from_retained_axis_aligned_center(
                    &center, (-dy as i8,dx as i8), Real::one(), true, policy,
                ).unwrap() else { panic!("selected cardinal frame") };
            let fragment =
                crate::BezierAlgebraicCuspSemicircleFragment2::full(circle, policy).unwrap();
            CurveTangent2::SelectedCircularEndpoint {
                source_fragment: fragment.clone(),
                fragment,
                at_start: true,
            }
        }
        5 => {
            let (_, center) = selected_circle_fixture_center(policy);
            let Classification::Decided(start) = crate::BezierAlgebraicChord2::translated_endpoint(
                &center,
                &Real::from(-dx),
                &Real::from(-dy),
                policy,
            )
            .unwrap() else {
                panic!("translated selected center")
            };
            let Classification::Decided(chord) =
                crate::BezierAlgebraicChord2::try_new(start, center.clone(), policy).unwrap()
            else {
                panic!("nonzero selected chord")
            };
            let Classification::Decided(Some(circle)) =
                crate::bezier_offset::BezierAlgebraicCuspSemicircle2::from_retained_center_and_chord_normal(
                    center, chord, Real::one(), true, policy,
                ).unwrap() else { panic!("selected chord normal frame") };
            let fragment =
                crate::BezierAlgebraicCuspSemicircleFragment2::full(circle, policy).unwrap();
            let Classification::Decided(Some(tangent @ CurveTangent2::ChordContact { .. })) =
                selected_circle_endpoint_tangent(&fragment, &fragment, true, policy).unwrap()
            else {
                panic!("the chord contact route must be retained")
            };
            tangent
        }
        _ => unreachable!(),
    }
}

/// Exercise both orders of every cardinal family pair. Compare with the
/// integer cross and dot signs and preserve the known unsupported parallel
/// and contact pair and the boundary case for transverse chord contacts.
#[test]
fn ordered_tangent_families_preserve_opposition_frontier() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let tangents = (0..6)
            .flat_map(|family| {
                [(1, 0), (0, 1), (-1, 0), (0, -1)]
                    .into_iter()
                    .map(move |(dx, dy)| {
                        (
                            family,
                            dx,
                            dy,
                            tangent_family_with_cardinal_direction(family, dx, dy, &policy),
                        )
                    })
            })
            .collect::<Vec<_>>();
        for (a, ax, ay, first) in &tangents {
            for (b, bx, by, second) in &tangents {
                let outcome = crate::policy::resolve_certified_value(&policy, |attempt| {
                    curve_tangents_are_opposite(first, second, attempt)
                });
                assert_eq!(outcome.certainty, CurveCertainty::Certified);
                let cross = ax * by - ay * bx;
                // Represented circular tangents now use their exact radial
                // rotation; their cardinal expectations require a decision.
                let expected = if matches!((a, b), (1, 5) | (5, 1)) {
                    Classification::Uncertain(UncertaintyReason::Unsupported)
                } else if *a == 5 && *b == 5 && cross != 0 {
                    Classification::Uncertain(UncertaintyReason::Boundary)
                } else {
                    Classification::Decided(cross == 0 && ax * bx + ay * by < 0)
                };
                assert_eq!(
                    outcome.value, expected,
                    "families {a}/{b}, directions ({ax},{ay})/({bx},{by})"
                );
            }
        }
    }
}

/// At a line-to-circle junction, replace the procedural endpoint by the
/// circle’s point only for matching tangents. Opposite offsets remain
/// twice the absolute distance apart, even at 10⁻⁹. Retry after denial.
#[test]
fn offset_band_endpoints_share_only_certified_smooth_circle_contacts() {
    for opposite in [false, true] {
        for distance in [q(1, 4), q(-1, 4), q(1, 1_000_000_000), q(-1, 1_000_000_000)] {
            let line_start = if opposite { p(1, 0) } else { p(-1, 0) };
            let line = crate::LineSeg2::try_new(line_start.clone(), p(0, 0)).unwrap();
            let linear = QuadraticBezier2::from_line_segment(line).unwrap();
            let circle = CircularArc2::try_from_center(p(0, 0), p(1, 1), p(0, 1), false).unwrap();
            let mut fragments = vec![materialized_offset_fragment(BezierSubcurve2::Quadratic(
                linear.clone(),
            ))];
            fragments.extend(
                circle
                    .rational_bezier_decomposition()
                    .unwrap()
                    .spans()
                    .iter()
                    .map(|span| {
                        materialized_offset_fragment(BezierSubcurve2::RationalQuadratic(
                            span.curve().clone(),
                        ))
                    }),
            );
            fragments.push(materialized_offset_fragment(BezierSubcurve2::Quadratic(
                QuadraticBezier2::from_line_segment(
                    crate::LineSeg2::try_new(p(1, 1), line_start).unwrap(),
                )
                .unwrap(),
            )));
            let policy = CurveContext::STRICT;
            let boundary = CurveRegionBoundaryLoop2::new(fragments, &policy).unwrap();
            let Classification::Decided(runs) =
                exact_offset_span_runs_from_boundary_loop(&boundary, &distance, &policy).unwrap()
            else {
                panic!("the line/circle source has exact offset spans");
            };
            let mut spans = runs.into_iter().map(|(span, _)| span).collect::<Vec<_>>();
            let parallel = linear.parallel_left(distance.clone()).unwrap();
            let retained = CurvePoint2::from(crate::BezierAnalyticParallelPoint2::new(
                parallel,
                BezierParameter2::Exact(Real::one()),
                &policy,
            ));
            // This is the same generated line endpoint with a retained normal
            // definition instead of independent represented coordinates.
            assert_eq!(
                retained.same_point(&spans[0].offset_end, &policy),
                Classification::Decided(true)
            );
            spans[0].offset_end = retained.clone();
            let circle_start = spans[1].offset_start.clone();
            assert_ne!(retained, circle_start);
            crate::test_support::after_denial(|| {
                assert_eq!(
                    share_exact_offset_band_endpoints(&mut spans, &distance, &policy),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                );
            });
            assert_eq!(spans[0].offset_end, retained);
            assert_eq!(spans[1].offset_start, circle_start);
            crate::test_support::decided(share_exact_offset_band_endpoints(
                &mut spans, &distance, &policy,
            ));
            if opposite {
                // The common source point has opposite tangents. The offsets
                // stay 2d apart even for a very small positive distance.
                assert_eq!(spans[0].offset_end, retained);
                assert_eq!(spans[1].offset_start, circle_start);
                assert_eq!(
                    spans[0].offset_end.same_point(&circle_start, &policy),
                    Classification::Decided(false)
                );
            } else {
                assert_eq!(spans[0].offset_end, circle_start);
                assert_eq!(spans[1].offset_start, circle_start);
                assert_eq!(
                    circle_start.coordinates(),
                    Some(&Point2::new(Real::zero(), distance))
                );
            }
        }
    }
}

/// A retained horizontal fragment along the query ray requires a boundary
/// decision even when the ordinate of the selected query point simplifies to zero.
#[test]
fn retained_ray_winding_preserves_an_identically_zero_incidence_fiber() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let root = BezierAlgebraicParameter2::try_isolate(
            BezierParameterPolynomial::try_new_power_basis(vec![(-1).into(), 0.into(), 16.into()])
                .unwrap(),
            BezierParameterInterval::try_new(Real::zero(), Real::one()).unwrap(),
        )
        .unwrap();
        let carrier =
            RationalBezier2::try_new(vec![p(-1, 1), p(-1, 1), p(-1, -15)], vec![Real::one(); 3])
                .unwrap();
        // The query height is 1 - 16t². One refinement in the predicate
        // evaluator leaves t=1/4 isolated, so the winding path sees a selected fiber.
        let image =
            RationalBezierAlgebraicPointImage2::from_parametric_source(carrier, root, &policy)
                .unwrap();
        let query = crate::tests::decided(image.predicate_evaluator(&policy).unwrap());
        assert!(matches!(
            query.retained_parameter(),
            BezierParameter2::Algebraic(_)
        ));
        let fragment = AlgebraicRayRationalFragment2 {
            curve: RationalBezier2::try_new(
                vec![p(0, 0), p(1, 0)],
                vec![Real::one(), Real::from(2)],
            )
            .unwrap(),
            retained_range: Some(CurveParameterRange2::unit()),
            reversed: false,
        };
        assert_eq!(
            algebraic_point_rational_curve_ray_winding(
                &fragment,
                &query,
                &Real::one(),
                &Real::zero(),
                &policy
            )
            .unwrap(),
            Classification::Uncertain(UncertaintyReason::Boundary)
        );
    }
}

/// A simple loop surrounds the origin once and places a radial edge on each
/// of the preferred rays. Its connectors run through disjoint angular sectors.
/// Traversing that loop twice distinguishes parity fill from nonzero fill.
#[test]
fn point_location_finds_a_ray_beyond_the_fixed_directions() {
    let directions = [
        (1, 0),
        (2, 1),
        (1, 2),
        (1, 3),
        (1, 4),
        (0, 1),
        (-1, 1),
        (-1, 0),
        (-2, -1),
        (-1, -2),
        (0, -1),
        (1, -1),
    ];
    let vertices: Vec<_> = directions
        .into_iter()
        .flat_map(|(x, y)| [p(x, y), p(2 * x, 2 * y)])
        .collect();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let native = BezierBoundaryLoop2 {
            fragments: vertices
                .iter()
                .zip(vertices.iter().cycle().skip(1))
                .map(|(a, b)| {
                    BezierSubcurve2::Quadratic(
                        QuadraticBezier2::from_line_segment(
                            LineSeg2::try_new(a.clone(), b.clone()).unwrap(),
                        )
                        .unwrap(),
                    )
                })
                .collect(),
        };
        let doubled = BezierBoundaryLoop2 {
            fragments: [native.fragments(), native.fragments()].concat(),
        };
        for (boundary, parity_inside) in [(&native, true), (&doubled, false)] {
            let retained = CurveRegionBoundaryLoop2::from(boundary.clone());
            for fill in [FillRule::NonZero, FillRule::EvenOdd] {
                let center = if parity_inside || fill == FillRule::NonZero {
                    ContourPointLocation::Inside
                } else {
                    ContourPointLocation::Outside
                };
                for (query, expected) in [
                    (p(0, 0), center),
                    (p(1, 2), ContourPointLocation::Boundary),
                    (p(3, 7), ContourPointLocation::Outside),
                ] {
                    assert_eq!(
                        classify_point_against_native_loop_after_bounds_with_fill_rule(
                            boundary, &query, fill, &policy
                        )
                        .unwrap(),
                        Classification::Decided(expected)
                    );
                    assert_eq!(
                        classify_point_against_retained_loop_with_fill_rule(
                            &retained, &query, fill, &policy
                        )
                        .unwrap(),
                        Classification::Decided(expected)
                    );
                }
            }
        }
    }
}

/// A denied search terminates on the failing direction. Storage failure and
/// an exhausted shared scope both take precedence over trying another ray.
#[test]
fn point_location_ray_search_preserves_resource_failures() {
    use hypersolve::work_budget::{consume, with_budget};
    let origin = p(0, 0);
    let rays = crate::test_support::decided(ray_candidates(&origin));
    for reason in [
        UncertaintyReason::StorageUnavailable,
        UncertaintyReason::BudgetExhausted,
    ] {
        let mut count = 0;
        let answer = classify_with_ray_candidates(&origin, 1, &rays, |_| {
            count += 1;
            Ok(Classification::Uncertain(if count == 1 {
                UncertaintyReason::Boundary
            } else {
                reason
            }))
        })
        .unwrap();
        assert_eq!(answer, Classification::Uncertain(reason));
        assert_eq!(count, 2);
    }
    let denied = with_budget(
        crate::WorkBudget {
            refinements: 0,
            promotions: 0,
        },
        || {
            let result = classify_with_ray_candidates(&origin, 1, &rays, |_| {
                consume(crate::WorkKind::RootRefinement, 1).unwrap_err();
                Ok(Classification::Decided(ContourPointLocation::Outside))
            })
            .unwrap();
            assert_eq!(
                result,
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
            let already_denied = classify_with_ray_candidates(&origin, 1, &rays, |_| {
                panic!("a denied scope must not start another direction")
            })
            .unwrap();
            assert_eq!(already_denied, result);
        },
    );
    assert_eq!(
        denied.result.unwrap_err().kind(),
        crate::WorkKind::RootRefinement
    );
    assert_eq!(
        classify_with_ray_candidates(&origin, 1, &rays, |_| {
            Ok(Classification::Decided(ContourPointLocation::Inside))
        })
        .unwrap(),
        Classification::Decided(ContourPointLocation::Inside)
    );
}

/// Loop-box rejection and exact vertex incidence must preserve an outstanding
/// work refusal. The same loop and queries remain usable after the scope ends.
#[test]
fn point_location_fast_paths_preserve_denial_and_retry() {
    use hypersolve::work_budget::{consume, with_budget};
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let region = selected_fillet_disjoint_square(&policy);
        for (query, expected) in [
            (p(0, 0), ContourPointLocation::Outside),
            (p(4, 4), ContourPointLocation::Boundary),
        ] {
            let query = CurvePoint2::from(query);
            let locate = || {
                classify_point_evidence_against_retained_loop(&region, 0, &query, &policy).unwrap()
            };
            let denied = with_budget(
                crate::WorkBudget {
                    refinements: 0,
                    promotions: 0,
                },
                || {
                    consume(crate::WorkKind::RootRefinement, 1).unwrap_err();
                    assert_eq!(
                        locate(),
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    );
                },
            );
            assert_eq!(
                denied.result.unwrap_err().kind(),
                crate::WorkKind::RootRefinement
            );
            assert_eq!(locate(), Classification::Decided(expected));
        }
    }
}

/// Winding addition accepts both representable endpoints and diagnoses a
/// crossing beyond either endpoint before a wrapped value reaches fill rules.
#[test]
fn point_location_winding_checks_both_counter_limits() {
    for (start, delta, expected) in [
        (i32::MAX - 1, 1, i32::MAX),
        (i32::MIN + 1, -1, i32::MIN),
        (i32::MAX, i32::MIN, -1),
    ] {
        assert_eq!(add_ray_winding(start, delta).unwrap(), expected);
    }
    for (start, delta) in [(i32::MAX, 1), (i32::MIN, -1)] {
        assert!(matches!(
            add_ray_winding(start, delta),
            Err(CurveError::Topology(_))
        ));
    }
}

/// Check policy replay and atomic publication of offset connectors.
mod chord_joins;

/// Miter thresholds, retained anchors, reversal and work refusal.
mod miter_joins;

/// Retained direction replay for offset turn and opposition decisions.
mod tangent_joins;

/// Boundary side rays through retained straight segments.
mod chord_winding;

/// The controls lie on y = 1. With middle weight −1 the x coordinate
/// 2t/(2t−1) has a pole at the midpoint. With −1/2 the denominator stays
/// positive and the chord integral is valid even when the image retraces.
#[test]
fn rational_line_measures_require_a_finite_chart() {
    let line = LineSeg2::try_new(p(0, 1), p(2, 1)).unwrap();
    let chart = |middle| {
        RationalBezier2::try_new(vec![p(0, 1), p(1, 1), p(2, 1)], vec![r!(1), middle, r!(1)])
            .unwrap()
    };
    let pole = chart(r!(-1));
    let finite = chart(-r!(1 / 2));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let blocked = Classification::Uncertain(UncertaintyReason::Boundary);
        let actual = pole.relation_to_line_with_contacts(&line, &policy);
        let curve = BezierSubcurve2::Rational(pole.clone());
        let area = crate::test_support::certified(curve.signed_area_contribution(&policy).unwrap());
        let moments =
            crate::test_support::certified(curve.area_moments_contribution(&policy).unwrap());
        assert_eq!(
            (actual, area, moments),
            (
                blocked,
                Classification::Uncertain(UncertaintyReason::Boundary),
                Classification::Uncertain(UncertaintyReason::Boundary)
            )
        );
        assert_eq!(
            finite.relation_to_line_with_contacts(&line, &policy),
            Classification::Decided(BezierLineContactRelation::OnSupportingLine)
        );
        let valid = BezierSubcurve2::Rational(finite.clone());
        assert_eq!(
            crate::test_support::certified(valid.signed_area_contribution(&policy).unwrap()),
            Classification::Decided(Some(r!(-1)))
        );
        assert_eq!(
            crate::test_support::certified(valid.area_moments_contribution(&policy).unwrap()),
            Classification::Decided(Some(
                BezierAreaMoments2::line_contribution(line.start(), line.end()).unwrap()
            ))
        );
    }
}

/// Both the control hull and exact collinearity must preserve an existing
/// work refusal. Reusing the same net after the refusal must still decide.
#[test]
fn rational_line_shortcuts_respect_work_refusal() {
    let curve = RationalBezier2::try_new(vec![p(0, 1), p(1, 1), p(2, 1)], vec![r!(1); 3]).unwrap();
    let axis = LineSeg2::try_new(p(0, 0), p(2, 0)).unwrap();
    let line = LineSeg2::try_new(p(0, 1), p(2, 1)).unwrap();
    let policy = &CurveContext::STRICT;
    crate::test_support::after_denial(|| {
        for query in [&axis, &line] {
            assert_eq!(
                curve.relation_to_line_with_contacts(query, policy),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        }
    });
    assert_eq!(
        curve.relation_to_line_with_contacts(&line, policy),
        Classification::Decided(BezierLineContactRelation::OnSupportingLine)
    );
    assert!(matches!(
        curve.relation_to_line_with_contacts(&axis, policy),
        Classification::Decided(BezierLineContactRelation::ControlHullDisjoint { .. })
    ));
}

/// Check refusal before a warm signed-area cache or an empty-loop shortcut
/// can publish a result. Reusing the same square must recover all three
/// integrals and its material area after the work scope ends.
#[test]
fn cached_and_empty_region_measures_respect_work_refusal() {
    let square = single_quadratic_loop_region(false);
    let boundary = &square.boundary_loops()[0];
    let empty = CurveRegion2::empty();
    for policy in [
        crate::PredicatePolicy::STRICT,
        crate::PredicatePolicy::APPROXIMATE_512,
    ] {
        assert_eq!(
            crate::evaluate_under(policy, || square.signed_area()).certified(),
            Some(Ok(Some(r!(4))))
        );
        crate::test_support::after_denial(|| {
            crate::evaluate_under(policy, || {
                for result in [
                    square.signed_area(),
                    empty.signed_area(),
                    empty.filled_area(),
                    square.filled_area(),
                    boundary.signed_area(),
                    boundary
                        .area_moments()
                        .map(|m| m.map(|triple| triple.signed_area().clone())),
                ] {
                    assert!(
                        matches!(result, Err(crate::ExactCurveError::Blocked(blocker))
                        if blocker.reason() == UncertaintyReason::BudgetExhausted),
                        "{result:?}"
                    );
                }
            })
            .certified()
            .unwrap();
        });
        crate::evaluate_under(policy, || {
            assert_eq!(square.signed_area(), Ok(Some(r!(4))));
            assert_eq!(square.filled_area(), Ok(Some(r!(4))));
            assert_eq!(empty.signed_area(), Ok(Some(r!(0))));
            assert_eq!(empty.filled_area(), Ok(Some(r!(0))));
            assert_eq!(boundary.signed_area(), Ok(Some(r!(4))));
            let moments = boundary.area_moments().unwrap().unwrap();
            assert_eq!(moments.signed_area(), &r!(4));
            assert_eq!(moments.x_moment(), &r!(4));
            assert_eq!(moments.y_moment(), &r!(4));
        })
        .certified()
        .unwrap();
    }
}

/// Reject a retained loop before canonicalizing its rational edges when
/// work is already refused. Reuse the same inputs for a certified retry.
#[test]
fn retained_loop_canonicalization_preserves_refusal() {
    let square = single_rational_quadratic_loop_region();
    let fragments = square.boundary_loops()[0].fragments();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let build = || CurveRegionBoundaryLoop2::new(fragments.to_vec(), &policy);
        crate::test_support::after_denial(|| {
            assert!(matches!(
                build(),
                Err(CurveError::Blocked {
                    reason: UncertaintyReason::BudgetExhausted
                })
            ));
        });
        assert_eq!(build().unwrap().signed_area(), Ok(Some(r!(4))));
    }
}

/// A certified join supplies connectivity only. It cannot authorize the
/// remaining provenance checks once the work scope has been denied.
#[test]
fn certified_chain_refusal_keeps_work_and_source_identity() {
    let square = single_quadratic_loop_region(false);
    let fragments = square.boundary_loops()[0].fragments();
    let sources = (0..4)
        .map(|i| CurveRegionFragmentSource2::new(7 + i, i, 0))
        .collect::<Vec<_>>();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let build = || {
            [
                CurveRegionBoundaryLoop2::try_new_from_certified_arrangement_chain(
                    fragments.to_vec(),
                    sources.clone(),
                    &policy,
                ),
                CurveRegionBoundaryLoop2::try_new_from_certified_connected_chain(
                    fragments.to_vec(),
                    Some(sources.clone()),
                    &policy,
                ),
            ]
        };
        let check = || {
            for result in build() {
                let boundary = result.unwrap();
                assert_eq!(boundary.fragments(), fragments);
                assert_eq!(boundary.arrangement_sources(), Some(sources.as_slice()));
                assert_eq!(boundary.signed_area(), Ok(Some(r!(4))));
            }
        };
        check();
        crate::test_support::after_denial(|| {
            assert_eq!(
                build().map(|result| matches!(
                    result,
                    Err(CurveError::Blocked {
                        reason: UncertaintyReason::BudgetExhausted
                    })
                )),
                [true; 2]
            );
        });
        check();
    }
}

/// A refused range proof must not turn a valid increasing interval into
/// invalid topology. A genuinely reversed interval still fails after retry.
#[test]
fn retained_range_keeps_refusal_distinct_from_bad_order() {
    let start = BezierParameter2::Exact(r!(0));
    let end = BezierParameter2::Exact(r!(1));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let order = || validate_retained_fragment_parameter_order(&start, &end, &policy);
        order().unwrap();
        crate::test_support::after_denial(|| {
            let result = order();
            assert!(
                matches!(
                    result,
                    Err(CurveError::Blocked {
                        reason: UncertaintyReason::BudgetExhausted
                    })
                ),
                "{result:?}"
            );
        });
        order().unwrap();
        assert!(matches!(
            validate_retained_fragment_parameter_order(&end, &start, &policy),
            Err(CurveError::Topology(_))
        ));
    }
}

/// Replaying a closed graph still consumes the work scope even when there
/// are no fragments. A retry restores source order under either validation path.
#[test]
fn retained_traversal_refusal_includes_empty_and_certified_chains() {
    let square = single_quadratic_loop_region(false);
    let fragments = square.boundary_loops()[0].fragments();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for pieces in [&fragments[..0], fragments] {
            let graph = BezierArrangementGraph2::from_certified_fragments(
                pieces
                    .iter()
                    .cloned()
                    .enumerate()
                    .map(|(i, f)| crate::BezierArrangementFragment2::new(i, 0, f))
                    .collect(),
            );
            let Classification::Decided(walk) = graph.traverse_retained_with_tangent_order(&policy)
            else {
                panic!("closed graph")
            };
            let build = || {
                [
                    CurveRegion2::from_certified_arrangement_traversal(&graph, &walk, &policy),
                    CurveRegion2::from_arrangement_traversal_raw(&graph, &walk, &policy, true),
                ]
            };
            crate::test_support::after_denial(|| {
                assert_eq!(
                    build().map(|value| matches!(
                        value,
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    )),
                    [true; 2]
                );
            });
            for result in build() {
                let Classification::Decided(region) = result else {
                    panic!("retry must assemble the retained chain")
                };
                assert_eq!(region.is_empty(), pieces.is_empty());
                if !pieces.is_empty() {
                    let [boundary] = region.boundary_loops() else {
                        panic!("one square")
                    };
                    assert_eq!(boundary.fragments(), pieces);
                    let sources = (0..4)
                        .map(|i| CurveRegionFragmentSource2::new(i, i, 0))
                        .collect::<Vec<_>>();
                    assert_eq!(boundary.arrangement_sources(), Some(sources.as_slice()));
                }
            }
        }
    }
}

/// Even an exact parameter needs a finite source image. Work denial
/// during that check or a cyclic endpoint comparison must remain typed.
#[test]
fn retained_source_and_join_validation_preserve_refusal() {
    let source = BezierSubcurve2::Quadratic(QuadraticBezier2::new(p(0, 0), p(1, 0), p(2, 0)));
    let square = single_quadratic_loop_region(false);
    let fragments = square.boundary_loops()[0].fragments();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let validate = || {
            [
                validate_retained_source_endpoint_image(
                    &BezierParameter2::Exact(r!(0)),
                    &source,
                    None,
                    &policy,
                ),
                validate_retained_boundary_loop_connectivity(fragments, &policy),
            ]
        };
        crate::test_support::after_denial(|| {
            assert_eq!(
                validate().map(|result| matches!(
                    result,
                    Err(CurveError::Blocked {
                        reason: UncertaintyReason::BudgetExhausted
                    })
                )),
                [true; 2]
            );
        });
        for result in validate() {
            result.unwrap();
        }
        assert!(matches!(
            validate_retained_boundary_loop_connectivity(&fragments[..3], &policy),
            Err(CurveError::Topology(_))
        ));
    }
}

/// The sampling adapter must observe a refusal even when the loop already
/// has a compatible connectivity proof. Recheck the same proof on retry.
#[test]
fn retained_connectivity_replay_respects_work_refusal() {
    let square = single_quadratic_loop_region(false);
    let boundary = &square.boundary_loops()[0];
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        boundary.replay_connectivity(&policy).unwrap();
        crate::test_support::after_denial(|| {
            let result = boundary.replay_connectivity(&policy);
            assert!(
                matches!(&result,Err(ExactCurveError::Blocked(blocker))
                if blocker.reason()==UncertaintyReason::BudgetExhausted
                    && blocker.operation()==CurveOperation2::Evaluation && blocker.family().is_none()),
                "{result:?}"
            );
        });
        boundary.replay_connectivity(&policy).unwrap();
    }
}

/// A storage refusal is independent of the ambient work budget. Only
/// geometric declines use the validation diagnostic.
#[test]
fn retained_evidence_preserves_explicit_resource_errors() {
    for reason in [
        UncertaintyReason::StorageUnavailable,
        UncertaintyReason::BudgetExhausted,
    ] {
        assert!(
            matches!(require_retained_proof::<()>(Classification::Uncertain(reason), |_| panic!("unexpected topology error")),
            Err(CurveError::Blocked { reason: actual }) if actual == reason)
        );
    }
    assert!(
        matches!(require_retained_proof::<()>(Classification::Uncertain(UncertaintyReason::Boundary), |_| "missing join".into()),
        Err(CurveError::Topology(message)) if message=="missing join")
    );
}

/// Check the signed line determinant, including the odd stationary root
/// for which the first derivative alone cannot prove a crossing.
fn assert_midpoint_crossing(relation: Classification<BezierLineContactRelation>) {
    let BezierLineContactRelation::Contacts { contacts } = crate::test_support::decided(relation)
    else {
        panic!("expected an isolated crossing")
    };
    assert_eq!(contacts.len(), 1);
    assert_eq!(contacts[0].parameter(), &BezierParameter2::Exact(q(1, 2)));
    assert_eq!(contacts[0].kind(), BezierLineContactKind::Crossing);
    assert_eq!(
        contacts[0].crossing_direction(),
        Some(BezierLineCrossingDirection::PositiveToNegative)
    );
}

/// The left edge crosses the negative x ray at t=1/2. Its ordinate
/// is 4t²−1 or (2t−1)³, so even the stationary cubic crosses upwards.
/// Both closed loops contain the origin exactly once.
#[test]
fn polynomial_ray_preserves_storage_refusal_and_retries() {
    use crate::storage::with_refused_workspace;
    use crate::test_support::{after_denial, certified};
    let refused = UncertaintyReason::StorageUnavailable;
    let origin = p(0, 0);
    let ray = &crate::test_support::decided(ray_candidates(&origin))[0];
    let edge = |a, b| {
        BezierSubcurve2::Quadratic(
            QuadraticBezier2::from_line_segment(LineSeg2::try_new(a, b).unwrap()).unwrap(),
        )
    };
    for (first, height, slots, skip) in [
        (
            BezierSubcurve2::Quadratic(QuadraticBezier2::new(p(-2, -1), p(-3, -1), p(-2, 3))),
            3,
            1,
            0,
        ),
        (
            BezierSubcurve2::Cubic(CubicBezier2::new(p(-2, -1), p(-3, 1), p(-3, -1), p(-2, 1))),
            1,
            4,
            1,
        ),
    ] {
        let native = BezierBoundaryLoop2 {
            fragments: vec![
                first,
                edge(p(-2, height), p(2, height)),
                edge(p(2, height), p(2, -1)),
                edge(p(2, -1), p(-2, -1)),
            ],
        };
        let retained = CurveRegionBoundaryLoop2::from(native.clone());
        let region = CurveRegion2::new(vec![retained.clone()]).unwrap();
        let query = CurvePoint2::from(origin.clone());
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let contact = |direction| {
                subcurve_relation_to_line_with_contacts(
                    &native.fragments()[0],
                    &ray.line,
                    direction,
                    &policy,
                )
            };
            let directed = || contact(Some((&ray.direction_x, &ray.direction_y)));
            let locate = || region.classify_point_with_policy(&query, &policy);

            // Deny the single ordered root or the cubic coefficient workspace.
            assert_eq!(
                with_refused_workspace(slots, skip, directed),
                Classification::Uncertain(refused)
            );
            assert_eq!(
                with_refused_workspace(slots, skip, || contact(None)),
                Classification::Uncertain(refused)
            );
            // The separate direction route must also preserve a refusal.
            let projected = |controls: &[&Point2]| {
                crate::bezier_topology::exact_polynomial_line_contact_relation_from_direction(
                    controls,
                    &origin,
                    &ray.direction_x,
                    &ray.direction_y,
                    &policy,
                )
            };
            let controls = match &native.fragments()[0] {
                BezierSubcurve2::Quadratic(curve) => curve.control_points().to_vec(),
                BezierSubcurve2::Cubic(curve) => curve.control_points().to_vec(),
                _ => unreachable!(),
            };
            let retry = || projected(&controls);
            assert_eq!(
                with_refused_workspace(slots, skip, retry),
                Classification::Uncertain(refused)
            );
            assert_eq!(
                with_refused_workspace(controls.len(), 0, retry),
                Classification::Uncertain(refused)
            );
            if controls.len() == 3 {
                // The direct quadratic route reserves the isolated root
                // before the low-degree contact list.
                assert_eq!(
                    with_refused_workspace(1, 1, retry),
                    Classification::Uncertain(refused)
                );
            }
            assert_midpoint_crossing(retry());
            // Refuse contact collection after isolation, then the initial distances.
            assert_eq!(
                with_refused_workspace(1, 1, directed),
                Classification::Uncertain(refused)
            );
            assert_eq!(
                with_refused_workspace(controls.len(), 0, directed),
                Classification::Uncertain(refused)
            );
            after_denial(|| {
                assert_eq!(
                    directed(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                )
            });
            assert_midpoint_crossing(directed());
            let plain = || {
                classify_point_with_ray(&native, &origin, ray, FillRule::NonZero, &policy).unwrap()
            };
            let retained_ray = || {
                classify_point_with_retained_ray(
                    &retained,
                    &origin,
                    ray,
                    FillRule::NonZero,
                    &policy,
                )
                .unwrap()
            };
            for classify in [&plain as &dyn Fn() -> _, &retained_ray] {
                assert_eq!(
                    with_refused_workspace(slots, skip, classify),
                    Classification::Uncertain(refused)
                );
                assert_eq!(
                    classify(),
                    Classification::Decided(ContourPointLocation::Inside)
                );
            }
            assert_eq!(
                certified(with_refused_workspace(slots, skip, locate).unwrap()),
                Classification::Uncertain(refused)
            );
            assert_eq!(
                certified(locate().unwrap()),
                Classification::Decided(RegionPointLocation::Inside)
            );

            crate::evaluate_under(policy.predicate_policy(), || {
                let batch = [p(5, 5).into(), query.clone()];
                let blocked = crate::ExactCurveError::blocked_unattributed(
                    crate::CurveOperation2::Classification,
                    refused,
                );
                assert_eq!(
                    with_refused_workspace(slots, skip, || region.classify_point(&query)),
                    Err(blocked.clone())
                );
                assert_eq!(
                    with_refused_workspace(slots, skip, || region.classify_points(&batch)),
                    Err(blocked)
                );
                assert_eq!(
                    region.classify_point(&query),
                    Ok(RegionPointLocation::Inside)
                );
                assert_eq!(
                    region.classify_points(&batch),
                    Ok(vec![
                        RegionPointLocation::Outside,
                        RegionPointLocation::Inside
                    ])
                );
            })
            .certified()
            .unwrap();
        }
    }
}

/// A cubic ordinate proportional to (2t−1)³ crosses y=0 once.
/// Reversing the homogeneous gauge leaves both the root and direction unchanged.
#[test]
fn rational_ray_coefficient_refusal_survives_restriction() {
    let ray = &crate::test_support::decided(ray_candidates(&p(0, 0)))[0];
    for gauge in [Real::one(), -Real::one()] {
        let span = RationalBezier2::try_new(
            vec![p(-2, -1), p(-3, 1), p(-3, -1), p(-2, 1)],
            vec![gauge; 4],
        )
        .unwrap();
        let range = CurveParameterRange2::new_validated(q(1, 4).into(), q(3, 4).into());
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let full = || span.relation_to_line_with_contacts(&ray.line, &policy);
            let trim = || span.relation_to_line_on_range(&ray.line, &range, &policy);

            // The full chart checks the control hull first. Both charts
            // then reserve distances and the converted power coefficients.
            for (query, last) in [(&full as &dyn Fn() -> _, 2), (&trim, 1)] {
                for skip in 0..=last {
                    assert_eq!(
                        crate::storage::with_refused_workspace(4, skip, query),
                        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
                    );
                }
                assert_midpoint_crossing(query());
            }
        }
    }
}

/// A blocked unit-weight promotion proves neither that the tangent direction
/// is missing nor that the concentric image has lost its double contact.
#[test]
fn cross_family_concentric_contact_retries() {
    use crate::storage::with_refused_workspace;
    use crate::test_support::decided;
    let (_, circle) = parabola_circle_contact();
    let image =
        crate::rational_bezier::RationalQuadraticCircle2::concentric_image(&circle, &q(3, 4))
            .unwrap();
    let point = Point2::new(Real::zero(), q(1, 4));
    let rational = RationalBezier2::try_new(
        vec![p(0, 0), Point2::new(q(1, 2), Real::zero()), p(1, 1)],
        vec![Real::one(); 3],
    )
    .unwrap()
    .parallel_left(q(1, 4))
    .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let witness = || {
            image.parallel_tangent_direction_witness(
                &point.clone().into(),
                &rational,
                &BezierParameter2::Exact(Real::zero()),
                &policy,
            )
        };
        let contacts = || image.parallel_tangent_contacts_for(&rational, &policy);
        for skip in 0..3 {
            let direction = with_refused_workspace(3, skip, witness);
            let incidence = with_refused_workspace(3, skip, contacts);
            assert!(
                matches!(
                    incidence,
                    Classification::Uncertain(UncertaintyReason::StorageUnavailable)
                ),
                "{incidence:?}, {direction:?}"
            );
            assert_eq!(
                direction,
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
        }
        assert_eq!(decided(witness()), Some(point.clone()));
        let contacts = decided(contacts());
        assert_eq!(contacts.len(), 1);
        assert_eq!(contacts[0].point, point);
        assert_eq!(contacts[0].parameter, Real::zero());
        assert_eq!(contacts[0].eliminant_root_multiplicity, 2);
    }
}

/// Polynomial trims and reversed unit-weight parallels share the zero
/// parameter. Do not replace refused provenance checks by point projection.
#[test]
fn cross_family_endpoint_retries() {
    use crate::test_support::decided_ok;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for source in [
            BezierSubcurve2::Quadratic(QuadraticBezier2::new(p(0, 0), p(1, 0), p(2, 1))),
            BezierSubcurve2::Cubic(CubicBezier2::new(p(0, 0), p(1, 0), p(2, 1), p(3, 2))),
        ] {
            let rational = RationalBezier2::try_from_subcurve(&source).unwrap();
            let count = rational.degree() + 1;
            let fragment = |parallel| {
                BezierSplitFragment2::AnalyticParallel(decided_ok(
                    crate::BezierParallelFragment2::try_new(
                        parallel,
                        BezierParameterRange2::from_exact(Real::zero(), q(1, 8)),
                        &policy,
                    ),
                ))
            };
            let a = fragment(retained_subcurve_parallel(&source, q(1, 4)).unwrap());
            let b = fragment(rational.parallel_left(q(1, 4)).unwrap())
                .reversed()
                .unwrap();
            let shifted = fragment(rational.parallel_right(q(1, 4)).unwrap());
            assert_eq!(
                curve_fragment_endpoints_equal(&a, true, &shifted, true, &policy),
                Classification::Decided(false)
            );
            for (first, second, start) in [(&a, &b, true), (&b, &a, false)] {
                let compare =
                    || curve_fragment_endpoints_equal(first, start, second, !start, &policy);
                for skip in 0..3 {
                    assert_eq!(
                        crate::storage::with_refused_workspace(count, skip, compare),
                        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
                    );
                }
                assert_eq!(compare(), Classification::Decided(true));
            }
        }
    }
}

/// Both normal directions and a retained endpoint must report refusal of
/// any conic promotion row. A retry recovers the original start contact.
#[test]
fn cross_family_retained_conic_retries() {
    let conic = RationalQuadraticBezier2::try_new(
        p(0, 0),
        p(1, 0),
        p(2, 2),
        Real::one(),
        q(1, 2),
        Real::one(),
    )
    .unwrap();
    let retained = BezierSplitFragment2::RetainedBezier {
        source_curve: BezierSubcurve2::RationalQuadratic(conic.clone()),
        start: BezierParameter2::Exact(Real::zero()),
        end: BezierParameter2::Exact(q(1, 2)),
        reversed: false,
        start_image: None,
        end_image: None,
    };
    let other = BezierSplitFragment2::Materialized {
        start: BezierParameter2::Exact(Real::zero()),
        end: BezierParameter2::Exact(Real::one()),
        curve: BezierSubcurve2::Quadratic(QuadraticBezier2::new(p(0, 0), p(0, 1), p(2, 1))),
    };
    for skip in 0..3 {
        for (build, height) in [
            RationalQuadraticBezier2::parallel_left,
            RationalQuadraticBezier2::parallel_right,
        ]
        .into_iter()
        .zip([q(1, 4), q(-1, 4)])
        {
            assert!(matches!(
                crate::storage::with_refused_workspace(3, skip, || build(&conic, q(1, 4))),
                Err(CurveError::StorageUnavailable)
            ));
            let parallel = build(&conic, q(1, 4)).unwrap();
            assert_eq!(
                parallel.point_at(&Real::zero()).unwrap(),
                Point2::new(Real::zero(), height)
            );
        }
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let project = || curve_fragment_endpoint_point(&retained, true, &policy).unwrap();
            assert_eq!(
                crate::storage::with_refused_workspace(3, skip, project),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            let equal = || curve_fragment_endpoints_equal(&retained, true, &other, true, &policy);
            assert_eq!(
                crate::storage::with_refused_workspace(3, skip, equal),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            assert_eq!(equal(), Classification::Decided(true));
        }
    }
}

/// The incident graph already has the exact selected branch needed
/// by the corner solver. Preserve its family and borrow the same branch.
#[test]
fn polynomial_corner_borrows_branch() {
    let curve = crate::test_support::polynomial_diagonal();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for operation in [CurveOperation2::Chamfer, CurveOperation2::Fillet] {
            let spans = curve.source_spans(&policy, operation).unwrap();
            let fragment = &spans[0].fragment;
            let BezierSplitFragment2::Polynomial(branch) = fragment else {
                panic!("lost selected branch")
            };
            let mut corner = CornerCarrierPreparation2::admit(fragment, operation).unwrap();
            assert_eq!(corner.family(), curve.family());
            corner.prepare(operation, &policy).unwrap();
            let crate::curve::ExactCornerCarrier2::Polynomial(selected) =
                corner.exact_carrier(true, operation, &policy).unwrap()
            else {
                panic!("lost selected corner")
            };
            assert!(std::ptr::eq(selected, branch.as_ref()));
        }
    }
}

/// A full disk needs both directed semicircles and one material contour.
/// Refusal at either handoff must leave the same center usable for retry.
/// Cap-local indices cannot describe sources in the combined stroke.
#[test]
fn round_cap_splice() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let center = p(3, 4);
        let run = || exact_round_path_cap_band(&center, &Real::from(2), &policy);
        let verify = || {
            let cap = run().unwrap();
            assert!(cap.arrangement_sources().is_none());
            let curves = cap.curves().unwrap();
            assert!(!curves.is_empty());
            for (index, curve) in curves.iter().enumerate() {
                crate::test_support::assert_same_point(
                    &curve.end(),
                    &curves[(index + 1) % curves.len()].start(),
                    &policy,
                );
            }
            for expected in [p(1, 4), p(5, 4)] {
                assert!(curves.iter().any(|curve| {
                    curve.start().same_point(&expected.clone().into(), &policy)
                        == Classification::Decided(true)
                }));
            }
        };
        let blocker = ExactCurveError::blocked_unattributed(
            CurveOperation2::Offset,
            UncertaintyReason::StorageUnavailable,
        );
        verify();
        assert_eq!(
            crate::storage::refuse_workspace_for::<Segment2, _>(2, run).err(),
            Some(blocker.clone())
        );
        verify();
        assert_eq!(
            crate::storage::refuse_workspace_for::<Contour2, _>(1, run).err(),
            Some(blocker)
        );
        verify();
    }
}

/// A nonzero radial scaling retains one link to the original tangent.
/// Failure to store the link must not turn the image into a bare circle.
#[test]
fn concentric_witness_storage() {
    use crate::rational_bezier::{
        RationalQuadraticCircle2 as Circle, RationalQuadraticCircleTangentContact2 as Contact,
    };
    let (parallel, source) = parabola_circle_contact();
    let scale = q(-1, 2);
    let run = || Circle::concentric_image(&source, &scale);
    assert_eq!(
        crate::storage::interrupt_owner::<[Contact], _>(0, None, run),
        Err(CurveError::StorageUnavailable)
    );
    let image = run().unwrap();
    let Some(
        [
            Contact::Concentric {
                source: base,
                scale: radial,
            },
        ],
    ) = image.tangent_contacts.as_deref()
    else {
        panic!("one concentric link")
    };
    assert!(triomphe::Arc::ptr_eq(base, &source));
    assert_eq!(radial, &scale);
    let [a, b, c, d, x, y] = [2, 0, 0, -2, 1, 3].map(Real::from);
    let transform = crate::Similarity2::try_from_real_affine(a, b, c, d, x, y).unwrap();
    let map = || image.transform_similarity(&transform);
    for skip in 0..2 {
        assert_eq!(
            crate::storage::interrupt_owner::<[Contact], _>(skip, None, map),
            Err(CurveError::StorageUnavailable)
        );
    }
    let mapped = map().unwrap();
    let incident = parallel
        .with_distance(q(3, 2))
        .unwrap()
        .transform_similarity(&transform)
        .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let contacts =
            crate::test_support::decided(mapped.parallel_tangent_contacts_for(&incident, &policy));
        assert_eq!(contacts.len(), 1);
        assert_eq!(contacts[0].point, p(1, 0));
        assert_eq!(contacts[0].parameter, Real::zero());
        assert_eq!(contacts[0].eliminant_root_multiplicity, 2);
    }
}

/// Round the outer corner of an eastbound then northbound path.
/// Both tangent records must reach the unit quarter circle or neither
/// the chart nor a partial contact table may reach the destination.
/// Replacing the outgoing line by (t², 2t) keeps its contact at (1, 0).
/// Its analytic parallel must precede the incoming line in the table.
#[test]
fn round_join_witness_storage() {
    use crate::rational_bezier::RationalQuadraticCircleTangentContact2 as Contact;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let span = |start, end, from, to| {
            let source = BezierSubcurve2::Quadratic(
                QuadraticBezier2::from_line_segment(LineSeg2::try_new(start, end).unwrap())
                    .unwrap(),
            );
            let offset = Segment2::Line(LineSeg2::try_new(from, to).unwrap());
            crate::test_support::decided(
                exact_offset_span_from_native_segment(&source, &offset, &policy).unwrap(),
            )
        };
        let previous = span(p(-2, 0), p(0, 0), p(-2, -1), p(0, -1));
        let next = span(p(0, 0), p(0, 2), p(1, 0), p(1, 2));
        let mut fragments = Vec::new();
        let run = |out: &mut Vec<_>| {
            append_exact_round_join(
                out,
                &previous,
                &next,
                &r!(-1),
                crate::arc_bezier::ArcSweepKind::Minor,
                &policy,
            )
        };
        assert_eq!(
            crate::storage::interrupt_owner::<[Contact], _>(0, None, || run(&mut fragments)),
            Err(CurveError::StorageUnavailable)
        );
        assert!(fragments.is_empty());
        assert_eq!(
            crate::storage::interrupt_growth::<BezierSplitFragment2, _>(0, None, || run(
                &mut fragments
            )),
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        );
        assert!(fragments.is_empty());
        crate::test_support::decided(run(&mut fragments).unwrap());
        assert_eq!(fragments.len(), 1);
        let Some(
            [
                Contact::Line { point: a, .. },
                Contact::Line { point: b, .. },
            ],
        ) = retained_circle_tangent_contacts(&fragments[0])
        else {
            panic!("two tangent lines")
        };
        assert_eq!(a, &p(0, -1));
        assert_eq!(b, &p(1, 0));

        let source = BezierSubcurve2::Quadratic(QuadraticBezier2::new(p(0, 0), p(0, 1), p(1, 2)));
        let outgoing = crate::test_support::decided_ok(exact_offset_spans_from_materialized_curve(
            &source,
            &r!(-1),
            &policy,
        ));
        let [next] = outgoing.as_slice() else {
            panic!("one regular parabola offset")
        };
        fragments.clear();
        crate::test_support::decided_ok(append_exact_round_join(
            &mut fragments,
            &previous,
            next,
            &r!(-1),
            crate::arc_bezier::ArcSweepKind::Minor,
            &policy,
        ));
        assert_eq!(fragments.len(), 1);
        let Some([Contact::Parallel(contact), Contact::Line { point, .. }]) =
            retained_circle_tangent_contacts(&fragments[0])
        else {
            panic!("parallel before line")
        };
        assert_eq!(point, &p(0, -1));
        assert_eq!(contact.point, p(1, 0));
        assert_eq!(contact.parameter, Real::zero());
        assert_eq!(contact.eliminant_root_multiplicity, 2);
        assert_eq!(
            contact.parallel.point_at(&contact.parameter).unwrap(),
            contact.point
        );
    }
}

/// A denied shared-chart query cannot establish seam ownership. Reuse
/// the same halves after retry and distinguish the opposite diameter
/// from the original orientation under both corner operations.
#[test]
fn retained_half_relation_refusal() {
    use crate::test_support::{after_denial, decided_ok};
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (_, center) = selected_circle_fixture_center(&policy);
        let circle = decided_ok(
            crate::bezier_offset::BezierAlgebraicCuspSemicircle2::from_retained_axis_aligned_center(
                &center,
                (1, 0),
                Real::one(),
                true,
                &policy,
            ),
        )
        .unwrap();
        for (target, opposite) in [
            (circle.clone(), false),
            (circle.complementary_half().unwrap(), true),
        ] {
            for operation in [CurveOperation2::Fillet, CurveOperation2::Chamfer] {
                let query = || retained_cusp_half_relation(&circle, &target, operation, &policy);
                after_denial(|| {
                    let Err(ExactCurveError::Blocked(blocker)) = query() else {
                        panic!("denied seam comparison must block")
                    };
                    assert_eq!(blocker.operation(), operation);
                    assert_eq!(blocker.family(), Some(CurveFamily2::CircularArc));
                    assert_eq!(blocker.reason(), UncertaintyReason::BudgetExhausted);
                });
                assert!(
                    matches!(query().unwrap(),Some(RetainedCuspHalfRelation2::Shared {complementary}) if complementary==opposite)
                );
            }
        }
    }
}

/// A selected graph needs a similarity here. A known shear lacks
/// support, while an unknown shear needs a sign proof. The cached
/// decision must preserve the distinction for every fragment.
#[test]
fn polynomial_region_similarity_preserves_undecided_shear() {
    let curve = crate::test_support::polynomial_diagonal();
    let op = CurveOperation2::Transformation;
    let z = crate::test_support::terminally_unresolved_zero();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let spans = curve.source_spans(&policy, op).unwrap();
        let fragment = &spans[0].fragment;
        let check = |shear: Real, reason| {
            let decision = std::cell::OnceCell::new();
            for _ in 0..2 {
                let result = transform_retained_region_fragment(
                    fragment,
                    &Real::one(),
                    &shear,
                    &Real::zero(),
                    &Real::one(),
                    &Real::zero(),
                    &Real::zero(),
                    &decision,
                    &mut BezierAlgebraicCuspSemicircleSimilarityCache2::default(),
                    &policy,
                );
                assert_eq!(
                    result.unwrap_err(),
                    ExactCurveError::blocked(op, curve.family(), reason)
                );
            }
        };
        crate::test_support::after_denial(|| {
            check(Real::zero(), UncertaintyReason::BudgetExhausted)
        });
        check(z.clone(), UncertaintyReason::RealSign);
        check(Real::one(), UncertaintyReason::Unsupported);
    }
}

/// Refuse each transport row on a certified square. A reflection must
/// reverse both traversal and source order, keeping material on the left.
#[test]
fn affine_region_rows_retry_with_their_source_order() {
    use crate::storage::refuse_workspace_for;
    use crate::test_support::{assert_storage_blocker, certified};
    let square = single_quadratic_loop_region(false);
    let sources = (0..4)
        .map(|i| CurveRegionFragmentSource2::new(7 + i, i, 0))
        .collect::<Vec<_>>();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let boundary = CurveRegionBoundaryLoop2::try_new_from_certified_arrangement_chain(
            square.boundary_loops()[0].fragments().to_vec(),
            sources.clone(),
            &policy,
        )
        .unwrap();
        let region = CurveRegion2::new(vec![boundary])
            .unwrap()
            .with_regularized_filled_left_topology(&policy)
            .unwrap();
        for sx in [2, -2] {
            let map = || {
                region.transform_affine_with_policy(
                    &Real::from(sx),
                    &r!(0),
                    &r!(0),
                    &r!(3),
                    &r!(1),
                    &r!(2),
                    &policy,
                )
            };
            for blocked in [
                refuse_workspace_for::<CurveRegionBoundaryLoop2, _>(1, map),
                refuse_workspace_for::<BezierSplitFragment2, _>(4, map),
                refuse_workspace_for::<CurveRegionFragmentSource2, _>(4, map),
            ] {
                assert_storage_blocker(blocked, CurveOperation2::Transformation);
            }
            let moved = certified(map().unwrap());
            assert!(moved.has_regularized_filled_left_topology(&policy));
            let mut expected = sources.clone();
            if sx < 0 {
                expected.reverse();
            }
            assert_eq!(
                moved.boundary_loops()[0].arrangement_sources(),
                Some(expected.as_slice())
            );
            assert_eq!(
                region.boundary_loops()[0].arrangement_sources(),
                Some(sources.as_slice())
            );
            assert_eq!(moved.boundary_loops()[0].signed_area(), Ok(Some(r!(24))));
            assert_eq!(
                moved.classify_point(&p(1 + sx, 5).into()).unwrap(),
                crate::RegionPointLocation::Inside
            );
        }
    }
}

/// Each mapped control owns a point. Refusal at any position must keep
/// the original support family and allow the same nonsimilarity again.
#[test]
fn affine_region_controls_retry_without_changing_family() {
    let cubic = BezierSubcurve2::Cubic(CubicBezier2::new(p(0, 0), p(1, 2), p(2, 1), p(3, 0)));
    let conic = BezierSubcurve2::RationalQuadratic(
        RationalQuadraticBezier2::try_new(p(0, 0), p(1, 2), p(3, 0), r!(1), r!(2), r!(1)).unwrap(),
    );
    for (source, count, family) in [
        (&cubic, 4, CurveFamily2::CubicBezier),
        (&conic, 3, CurveFamily2::RationalQuadraticBezier),
    ] {
        let map = || {
            transform_region_subcurve(
                source,
                &r!(2),
                &r!(0),
                &r!(0),
                &r!(3),
                &r!(1),
                &r!(-1),
                None,
            )
        };
        for skip in 0..count {
            assert!(
                matches!(Point2::refuse_storage(skip,map),Err(ExactCurveError::Blocked(b))
                if b.operation()==CurveOperation2::Transformation && b.family()==Some(family)
                    && b.reason()==UncertaintyReason::StorageUnavailable)
            );
            match map().unwrap() {
                BezierSubcurve2::Cubic(image) => {
                    assert_eq!(image.start(), &p(1, -1));
                    assert_eq!(image.control1(), &p(3, 5));
                    assert_eq!(image.control2(), &p(5, 2));
                    assert_eq!(image.end(), &p(7, -1));
                }
                BezierSubcurve2::RationalQuadratic(image) => {
                    assert_eq!(image.control_points(), [&p(1, -1), &p(3, 5), &p(7, -1)]);
                    assert_eq!(image.control_weight(), &r!(2));
                }
                _ => panic!("unexpected transformed carrier"),
            }
        }
    }
}

/// A clockwise unit half with center (1/2,0) runs from (3/2,0) to
/// (−1/2,0). Both parameter identities must respect a refused work
/// scope, including the first endpoint after reversing the traversal.
#[test]
fn retained_seam_endpoint_refusal() {
    use crate::bezier_offset::BezierAlgebraicCuspSemicircleIncidentLocation2::{End, Start};
    use crate::test_support::{after_denial, decided_ok};
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (_, center) = selected_circle_fixture_center(&policy);
        let circle = decided_ok(
            crate::bezier_offset::BezierAlgebraicCuspSemicircle2::from_retained_axis_aligned_center(
                &center,
                (1, 0),
                Real::one(),
                true,
                &policy,
            ),
        )
        .unwrap();
        let fragment =
            crate::BezierAlgebraicCuspSemicircleFragment2::full(circle.clone(), &policy).unwrap();
        for half in [fragment.clone(), fragment.reversed().unwrap()] {
            for (east, x) in [(true, r!(3 / 2)), (false, r!(-1 / 2))] {
                let point = Point2::new(x, r!(0)).into();
                let first = east != half.is_reversed();
                let query = || {
                    half.certified_incident_point_evidence_location(
                        half.endpoint_parameter(first),
                        &point,
                        &policy,
                    )
                };
                let expected = if first { Start } else { End };
                assert_eq!(decided_ok(query()), expected);
                after_denial(|| {
                    assert_eq!(
                        query().unwrap(),
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    )
                });
                assert_eq!(decided_ok(query()), expected);
            }
        }
        if policy.permits_approximate_512() {
            let qualified = crate::policy::resolve_certified_operation(&policy, |context| {
                context.observe_approximate_512();
                Ok::<_, CurveError>(
                    crate::BezierAlgebraicCuspSemicircleFragment2::full(circle, context).unwrap(),
                )
            })
            .unwrap()
            .into_value();
            let point = Point2::new(r!(3 / 2), r!(0)).into();
            let location = crate::test_support::qualified_replay(|| {
                qualified.certified_incident_point_evidence_location(
                    qualified.endpoint_parameter(true),
                    &point,
                    &policy,
                )
            });
            assert_eq!(location, Start);
        }
    }
}
