//! Exact point incidence and transport of retained circle supports, charts and tangent contacts.

use super::*;

/// Construct an exact rational fixture coordinate with a nonzero denominator.
fn q(n: i32, d: i32) -> Real {
    (Real::from(n) / Real::from(d)).unwrap()
}

/// The point (5,0) satisfies the full circle equation but lies outside every
/// selected span of this clockwise arc. Check the native location query too.
#[test]
fn cone_arc_excludes_other_points_on_its_circle() {
    let angle = q(1, 2) * (q(3, 4).atan().unwrap() - q(1, 2) * Real::pi());
    let arc = crate::CircularArc2::try_from_center(
        pt!(-4, 3),
        Point2::new(
            Real::from(5) * angle.clone().sin(),
            Real::from(5) * angle.cos(),
        ),
        pt!(0, 0),
        true,
    )
    .unwrap();
    let query = pt!(5, 0);
    for span in arc.rational_bezier_decomposition().unwrap().spans() {
        let curve = RationalBezier2::try_from(span.curve()).unwrap();
        assert!(!curve.contains_point(&query).unwrap());
    }
    let curve = crate::Curve2::try_from(arc).unwrap();
    let crate::CurvePointLocations2::Locations(locations) =
        curve.point_locations(&query.into()).unwrap()
    else {
        panic!("finite arc");
    };
    assert!(locations.is_empty());
}

/// Translate the unit quarter-circle chart and apply a common nonzero homogeneous
/// weight. Retain the implicit equation and circular support from the native arc.
fn circle_source(center: &Point2, weight: i32) -> RationalBezier2 {
    let arc = crate::CircularArc2::try_from_center(
        center.translated(Real::one(), Real::zero()),
        center.translated(Real::zero(), Real::one()),
        center.clone(),
        false,
    )
    .unwrap();
    let (implicit, circle) = crate::arc_bezier::circular_conic_provenance(&arc).unwrap();
    // Homogeneous coordinates (1-t^2, 2t, 1+t^2).
    RationalBezier2::try_new(
        vec![
            arc.start().clone(),
            center.translated(Real::one(), Real::one()),
            arc.end().clone(),
        ],
        vec![weight.into(), weight.into(), (2 * weight).into()],
    )
    .unwrap()
    .with_implicit_quadratic_conic(implicit, Some(circle))
}

/// Evaluate the translated unit circle at any real parameter using the explicit
/// rational chart with denominator 1 + t².
fn oracle_point(center: &Point2, t: &Real) -> Point2 {
    let square = t * t;
    center.translated(
        ((Real::one() - &square) / (Real::one() + &square)).unwrap(),
        ((Real::from(2) * t) / (Real::one() + square)).unwrap(),
    )
}

/// Require a decided finite list of parameters on the supplied range. A constant
/// image or an undecided query fails this nonconstant-curve fixture.
fn parameters(
    curve: &RationalBezier2,
    point: &Point2,
    range: &CurveParameterRange2,
    policy: &CurveContext,
) -> Vec<BezierParameter2> {
    let Classification::Decided(RationalBezierPointIncidence2::Parameters(parameters)) = curve
        .point_incidence_on_range(point, range, policy)
        .unwrap()
    else {
        panic!("nonconstant circle incidence must decide");
    };
    parameters
}

/// Require an explicit scalar inverse and prove its difference from the reference
/// parameter is zero under strict policy.
fn parameter_equals(actual: &BezierParameter2, expected: &Real) {
    let BezierParameter2::Exact(actual) = actual else {
        panic!("represented circle inverse");
    };
    assert_eq!(
        is_zero(&(actual - expected), &CurveContext::STRICT),
        Some(true)
    );
}

/// Check the transformed center and squared radius, then recover parameters
/// on restricted and reversed charts after direct and reflected similarities.
#[test]
fn similarity_preserves_retained_circle_and_selected_chart() {
    let center = Point2::new(Real::from(2).sqrt().unwrap(), Real::from(3).sqrt().unwrap());
    for degree in [2, 5] {
        let source = circle_source(&center, -3)
            .elevated_to_degree(degree)
            .unwrap()
            .subcurve_between_exact(&q(1, 4), &q(3, 4))
            .unwrap();
        for reversed in [false, true] {
            let source = if reversed {
                source.reversed().unwrap()
            } else {
                source.clone()
            };
            for entries in [[3, -4, 4, 3, 7, -2], [3, 4, 4, -3, 1, 5]] {
                let [a, b, c, d, x, y] = entries.map(Real::from);
                let transform = crate::Similarity2::try_from_real_affine(a, b, c, d, x, y).unwrap();
                let image = source.transform_similarity(&transform).unwrap();
                let circle = image
                    .retained_circular_conic()
                    .expect("similarity retains the circle definition");
                assert_eq!(
                    circle.center,
                    center.transform_similarity(&transform).unwrap()
                );
                assert_eq!(
                    is_zero(
                        &(&circle.radius_squared - Real::from(25)),
                        &CurveContext::STRICT
                    ),
                    Some(true)
                );
                for t in [q(1, 4), q(1, 2), q(3, 4)] {
                    let expected = oracle_point(&center, &t)
                        .transform_similarity(&transform)
                        .unwrap();
                    let local = if reversed {
                        (q(3, 4) - &t) * Real::from(2)
                    } else {
                        (&t - q(1, 4)) * Real::from(2)
                    };
                    let found = parameters(
                        &image,
                        &expected,
                        &CurveParameterRange2::unit(),
                        &CurveContext::STRICT,
                    );
                    assert_eq!(found.len(), 1);
                    parameter_equals(&found[0], &local);
                }
            }
        }
    }
}

/// Follow line and parallel contact records through native promotion, splitting,
/// restriction and similarity. Arc membership follows the selected sweep even
/// when both subarcs retain the same supporting-circle contact evidence.
#[test]
fn native_arc_reconstruction_preserves_circle_tangent_contacts() {
    use crate::rational_bezier::{
        RationalQuadraticCircleTangentContact2 as Contact, RationalQuadraticParallelCircleContact2,
    };
    let policy = CurveContext::STRICT;
    let center = Point2::new(Real::from(2).sqrt().unwrap(), Real::from(3).sqrt().unwrap());
    let point = center.translated(Real::one(), Real::zero());
    let line = LineSeg2::try_new(
        center.translated(Real::one(), -Real::one()),
        center.translated(Real::one(), Real::one()),
    )
    .unwrap();
    let parallel = crate::QuadraticBezier2::from_line_segment(line.clone())
        .unwrap()
        .parallel_left(Real::zero())
        .unwrap();
    let source = circle_source(&center, -3);
    let mut circle = source.retained_circular_conic().unwrap().as_ref().clone();
    circle.tangent_contacts = Some(crate::test_support::decided(crate::storage::share_slice([
        Contact::Line {
            line,
            point: point.clone(),
        },
        Contact::Parallel(RationalQuadraticParallelCircleContact2 {
            parallel,
            parameter: q(1, 2),
            point: point.clone(),
            eliminant_root_multiplicity: 2,
        }),
    ])));
    let circle = triomphe::Arc::new(circle);
    let source = RationalBezier2::try_new(
        vec![
            point.clone(),
            center.translated(Real::one(), Real::one()),
            center.translated(Real::zero(), Real::one()),
        ],
        vec![Real::from(-3), Real::from(-3), Real::from(-6)],
    )
    .unwrap()
    .with_implicit_quadratic_conic(
        circle.implicit_coefficients().unwrap(),
        Some(triomphe::Arc::clone(&circle)),
    );
    assert_eq!(source.retained_circular_conic(), Some(&circle));
    let Classification::Decided(Some(native)) =
        crate::arc_bezier::rational_bezier_circular_arc(&source, &policy).unwrap()
    else {
        panic!("the retained circle has one native arc");
    };
    let (_, promoted_circle) = crate::arc_bezier::circular_conic_provenance(&native).unwrap();
    assert_eq!(
        promoted_circle, circle,
        "native promotion keeps both contact proofs"
    );
    let Classification::Decided(Some(quadratic)) = source
        .materialized_quadratic_representative(&policy)
        .unwrap()
    else {
        panic!("the rational quadratic has a native representative");
    };
    let Classification::Decided(Some(quadratic_arc)) =
        crate::arc_bezier::rational_quadratic_circular_arc(&quadratic, &policy).unwrap()
    else {
        panic!("the quadratic retains its circle");
    };
    let elevated = source.elevated_to_degree(5).unwrap();
    let Classification::Decided(Some(elevated_arc)) =
        crate::arc_bezier::rational_bezier_circular_arc(&elevated, &policy).unwrap()
    else {
        panic!("degree elevation retains the selected circular chart");
    };
    let midpoint = q(1, 2).sqrt().unwrap();
    let (first, second) = native
        .split_at_retained_sweep_point(&q(1, 2), center.translated(midpoint.clone(), midpoint))
        .unwrap();
    for (arc, contains_contact) in [
        (native.clone(), true),
        (native.reversed().unwrap(), true),
        (quadratic_arc, true),
        (elevated_arc, true),
        (first, true),
        (second, false),
    ] {
        let (_, support) = crate::arc_bezier::circular_conic_provenance(&arc).unwrap();
        assert_eq!(support, circle);
        assert_eq!(arc.contains_point(&point).unwrap(), contains_contact);
        for span in arc.rational_bezier_decomposition().unwrap().spans() {
            assert_eq!(span.curve().retained_circular_conic(), Some(&circle));
        }
        let selected = crate::Curve2::try_from(arc.clone())
            .unwrap()
            .subcurve(q(1, 4).into(), q(3, 4).into())
            .unwrap();
        let Some(crate::CurveGeometry2::CircularArc(selected)) = selected.geometry() else {
            panic!("a native scalar restriction stays circular");
        };
        assert_eq!(selected.retained_circular_conic(), Some(&circle));
        assert!(!selected.contains_point(&point).unwrap());
        for entries in [[3, -4, 4, 3, 7, -2], [3, 4, 4, -3, 1, 5]] {
            let [a, b, c, d, x, y] = entries.map(Real::from);
            let transform = crate::Similarity2::try_from_real_affine(a, b, c, d, x, y).unwrap();
            let image = arc.transform_similarity(&transform).unwrap();
            assert_eq!(
                image.is_clockwise(),
                arc.is_clockwise() ^ transform.reverses_orientation()
            );
            let expected = circle.transform_similarity(&transform).unwrap();
            let (_, image_circle) = crate::arc_bezier::circular_conic_provenance(&image).unwrap();
            assert_eq!(image_circle.as_ref(), &expected);
            assert_eq!(
                is_zero(
                    &(image.radius_squared() - &expected.radius_squared),
                    &policy
                ),
                Some(true)
            );
            assert_eq!(
                image
                    .contains_point(&point.transform_similarity(&transform).unwrap())
                    .unwrap(),
                contains_contact
            );
        }
    }
}

/// Check transformed incidence, orthogonality, signed parallel distance and
/// root multiplicity for both circle carriers and through top-level curve
/// dispatch. Shearing clears metric evidence on the general rational image.
#[test]
fn similarity_transports_circle_tangent_relations_and_invalidates_affine_metric() {
    use crate::rational_bezier::{
        RationalQuadraticCircle2, RationalQuadraticCircleTangentContact2 as Contact,
        RationalQuadraticParallelCircleContact2,
    };
    let center = Point2::new(Real::from(2).sqrt().unwrap(), Real::from(3).sqrt().unwrap());
    let point = center.translated(Real::one(), Real::zero());
    let support = LineSeg2::try_new(
        center.translated(Real::one(), Real::from(-2)),
        center.translated(Real::one(), Real::from(2)),
    )
    .unwrap();
    let line = support.fragment_between_after_distinct_endpoints(
        center.translated(Real::one(), Real::from(-1)),
        center.translated(Real::one(), Real::one()),
        support.fragment_support().unwrap(),
    );
    let source = crate::QuadraticBezier2::from_line_segment(
        LineSeg2::try_new(
            center.translated(Real::from(2), Real::from(-1)),
            center.translated(Real::from(2), Real::one()),
        )
        .unwrap(),
    )
    .unwrap();
    let parallel = crate::BezierParallel2::from_source(
        crate::BezierParallelSource2::Quadratic(source),
        Real::one(),
    )
    .unwrap();
    assert_eq!(parallel.point_at(&q(1, 2)).unwrap(), point);
    let circle = triomphe::Arc::new(RationalQuadraticCircle2 {
        center: center.clone(),
        radius_squared: Real::one(),
        tangent_contacts: Some(crate::test_support::decided(crate::storage::share_slice([
            Contact::Line {
                line,
                point: point.clone(),
            },
            Contact::Parallel(RationalQuadraticParallelCircleContact2 {
                parallel,
                parameter: q(1, 2),
                point: point.clone(),
                eliminant_root_multiplicity: 2,
            }),
        ]))),
    });
    let conic = crate::RationalQuadraticBezier2::try_new(
        point.clone(),
        center.translated(Real::one(), Real::one()),
        center.translated(Real::zero(), Real::one()),
        Real::one(),
        Real::one(),
        Real::from(2),
    )
    .unwrap()
    .with_retained_conic_provenance(Some(circle.implicit_coefficients().unwrap()), Some(circle));
    let rational = RationalBezier2::try_from(&conic).unwrap();
    for entries in [[3, -4, 4, 3, 7, -2], [3, 4, 4, -3, 1, 5]] {
        let [a, b, c, d, x, y] = entries.map(Real::from);
        let transform = crate::Similarity2::try_from_real_affine(a, b, c, d, x, y).unwrap();
        let map_contacts = || conic.transform_similarity_with_retained_provenance(&transform);
        assert_eq!(
            crate::storage::refuse_workspace_for::<Contact, _>(2, map_contacts).err(),
            Some(CurveError::StorageUnavailable)
        );
        assert_eq!(
            crate::storage::interrupt_owner::<[Contact], _>(0, None, map_contacts).err(),
            Some(CurveError::StorageUnavailable)
        );
        let conic_image = conic
            .transform_similarity_with_retained_provenance(&transform)
            .unwrap();
        let rational_image = rational.transform_similarity(&transform).unwrap();
        let mapped = crate::Curve2::try_from(conic.clone())
            .unwrap()
            .transform_similarity(&transform)
            .unwrap();
        let Some(crate::CurveGeometry2::RationalQuadraticBezier(mapped)) = mapped.geometry() else {
            panic!("a native rational quadratic must retain its chart");
        };
        assert_eq!(mapped, &conic_image);
        let retained = mapped
            .retained_circular_conic()
            .expect("curve dispatch must transport circular contact evidence");
        assert_eq!(
            mapped.retained_implicit_quadratic_conic(),
            Some(&retained.implicit_coefficients().unwrap())
        );
        for circle in [
            retained,
            conic_image.retained_circular_conic().unwrap(),
            rational_image.retained_circular_conic().unwrap(),
        ] {
            let contacts = circle.tangent_contacts.as_ref().unwrap();
            assert_eq!(contacts.len(), 2);
            for contact in contacts.iter() {
                let (contact_point, tangent) = match contact {
                    Contact::Concentric { .. } => panic!("this fixture has no concentric image"),
                    Contact::Line { line, point } => {
                        assert!(line.has_retained_support());
                        (point, line.directed_support_delta())
                    }
                    Contact::Parallel(contact) => {
                        assert_eq!(contact.parameter, q(1, 2));
                        assert_eq!(contact.eliminant_root_multiplicity, 2);
                        let expected_distance = Real::from(if transform.reverses_orientation() {
                            -5
                        } else {
                            5
                        });
                        assert_eq!(contact.parallel.distance(), &expected_distance);
                        assert_eq!(
                            contact.parallel.point_at(&contact.parameter).unwrap(),
                            contact.point
                        );
                        (
                            &contact.point,
                            transform.transform_vector_coordinates(&Real::zero(), &Real::one()),
                        )
                    }
                };
                assert_eq!(
                    contact_point,
                    &point.transform_similarity(&transform).unwrap()
                );
                let radial = contact_point.delta_from(&circle.center);
                assert_eq!(
                    is_zero(
                        &(radial.0 * tangent.0 + radial.1 * tangent.1),
                        &CurveContext::STRICT
                    ),
                    Some(true)
                );
                assert_eq!(
                    is_zero(
                        &(contact_point.distance_squared(&circle.center) - &circle.radius_squared),
                        &CurveContext::STRICT
                    ),
                    Some(true)
                );
            }
        }
    }
    // A nonuniform affine map preserves the conic but cannot retain a circle's metric.
    let [a, b, c, d, x, y] = [2, 1, 0, 3, 0, 0].map(Real::from);
    let sheared = rational
        .transformed_affine([&a, &b, &c, &d, &x, &y])
        .unwrap();
    assert!(sheared.retained_circular_conic().is_none());
    assert!(sheared.retained_implicit_quadratic_conic().is_none());
}

/// Compare local inverses against the original rational chart across gauges,
/// degrees, ranges and traversal. Check the certified public midpoint before,
/// during and after the approximate policy selection.
#[test]
fn circle_incidence_preserves_subranges_reversal_elevation_and_certainty() {
    for center in [pt!(0, 0), Point2::new(Real::pi(), Real::e())] {
        for weight in [1, -3] {
            for degree in [2, 5] {
                for (sn, en) in [(0, 4), (1, 3)] {
                    for reverse in [false, true] {
                        let source = circle_source(&center, weight)
                            .elevated_to_degree(degree)
                            .unwrap();
                        let mut curve =
                            source.subcurve_between_exact(&q(sn, 4), &q(en, 4)).unwrap();
                        if reverse {
                            curve = curve.reversed().unwrap();
                        }
                        for (rn, re) in [(0, 4), (1, 3), (3, 1)] {
                            let range = CurveParameterRange2::new_validated(
                                q(rn, 4).into(),
                                q(re, 4).into(),
                            );
                            for n in [-4, 0, 1, 2, 3, 4, 8] {
                                let numerator = if reverse { en - n } else { n - sn };
                                let denominator = en - sn;
                                let inside = 4 * numerator >= rn.min(re) * denominator
                                    && 4 * numerator <= rn.max(re) * denominator;
                                let point = oracle_point(&center, &q(n, 4));
                                for policy in [
                                    CurveContext::STRICT,
                                    CurveContext::APPROXIMATE_512,
                                    CurveContext::STRICT,
                                ] {
                                    let found = parameters(&curve, &point, &range, &policy);
                                    assert_eq!(
                                        found.len(),
                                        usize::from(inside),
                                        "degree={degree}, subrange={sn}..{en}, reverse={reverse}, range={rn}..{re}, t={n}/4"
                                    );
                                    if inside {
                                        parameter_equals(&found[0], &q(numerator, denominator));
                                    }
                                }
                            }
                        }
                        let point = oracle_point(&center, &q(1, 2));
                        let public = crate::Curve2::try_from(curve).unwrap();
                        for policy in [
                            CurveContext::STRICT,
                            CurveContext::APPROXIMATE_512,
                            CurveContext::STRICT,
                        ] {
                            let outcome = public
                                .point_locations_with_policy(&point.clone().into(), &policy)
                                .unwrap();
                            assert_eq!(outcome.certainty, crate::CurveCertainty::Certified);
                            let crate::CurvePointLocations2::Locations(found) = outcome.value
                            else {
                                panic!("nonconstant circle");
                            };
                            assert_eq!(found.len(), 1);
                            let parameter = found[0].parameter().unwrap();
                            assert_eq!(
                                is_zero(
                                    &(parameter.scalar().unwrap() - q(1, 2)),
                                    &CurveContext::STRICT
                                ),
                                Some(true)
                            );
                        }
                    }
                }
            }
        }
    }
}

/// Distinguish nearby off-circle points, an exterior parameter, a collapsed
/// whole-chart match and a denominator zero that blocks incidence.
#[test]
fn circle_incidence_keeps_near_points_extrapolation_constants_and_poles() {
    let center = pt!(0, 0);
    let source = circle_source(&center, 1);
    let unit = CurveParameterRange2::unit();
    let delta = q(1, 1_000_000) * q(1, 1_000_000);
    for sign in [-1, 1] {
        let point = Point2::new(Real::one() + Real::from(sign) * &delta, Real::zero());
        assert!(parameters(&source, &point, &unit, &CurveContext::STRICT).is_empty());
    }
    let exterior =
        CurveParameterRange2::new_validated(Real::from(-2).into(), Real::from(-1).into());
    let found = parameters(
        &source,
        &oracle_point(&center, &Real::from(-1)),
        &exterior,
        &CurveContext::STRICT,
    );
    assert_eq!(found.len(), 1);
    parameter_equals(&found[0], &Real::from(-1));

    for degree in [2, 5] {
        let collapsed = source
            .elevated_to_degree(degree)
            .unwrap()
            .subcurve_between_exact(&q(1, 2), &q(1, 2))
            .unwrap();
        assert!(collapsed.retained_circular_conic().is_some());
        assert_eq!(
            collapsed
                .point_incidence_on_range(
                    &oracle_point(&center, &q(1, 2)),
                    &unit,
                    &CurveContext::STRICT
                )
                .unwrap(),
            Classification::Decided(RationalBezierPointIncidence2::EntireCurve)
        );
    }
    let pole = RationalBezier2::try_new(
        vec![pt!(1, 0); 3],
        vec![Real::one(), -Real::one(), Real::one()],
    )
    .unwrap()
    .with_implicit_quadratic_conic(
        source.retained_implicit_quadratic_conic().unwrap().clone(),
        source.retained_circular_conic().cloned(),
    );
    for point in [pt!(1, 0), pt!(2, 0)] {
        assert_eq!(
            pole.point_incidence_on_range(&point, &unit, &CurveContext::STRICT)
                .unwrap(),
            Classification::Uncertain(UncertaintyReason::Boundary)
        );
    }
}

/// Trace the first quadrant twice without retaining a quadratic inverse frame.
fn retracing_quarter() -> RationalBezier2 {
    let source = circle_source(&pt!(0, 0), 1);
    // Compose the independent circle oracle with s=4*t*(1-t). Its
    // homogeneous power coordinates are (1-s^2, 2*s, 1+s^2).
    let retracing = RationalBezier2::try_new(
        vec![
            pt!(1, 0),
            pt!(1, 2),
            Point2::new(q(-5, 11), q(8, 11)),
            pt!(1, 2),
            pt!(1, 0),
        ],
        vec![Real::one(), Real::one(), q(11, 3), Real::one(), Real::one()],
    )
    .unwrap()
    .with_implicit_quadratic_conic(
        source.retained_implicit_quadratic_conic().unwrap().clone(),
        source.retained_circular_conic().cloned(),
    );
    assert!(
        retracing
            .data
            .lineage
            .root
            .quadratic_conic_parameter_frame
            .get()
            .is_none()
    );
    retracing
}

/// The quartic chart follows the circle at 4t(1−t). The inverse of (7/25,24/25)
/// must return both 1/4 and 3/4 even though they select the same point.
#[test]
fn circular_support_alone_does_not_erase_repeated_visits() {
    let retracing = retracing_quarter();
    let found = parameters(
        &retracing,
        &Point2::new(q(7, 25), q(24, 25)),
        &CurveParameterRange2::unit(),
        &CurveContext::STRICT,
    );
    assert_eq!(found.len(), 2);
    parameter_equals(&found[0], &q(1, 4));
    parameter_equals(&found[1], &q(3, 4));
}

/// Restricting the chart to [0,3/4] moves one visit to the end.
/// Reversal moves it to the start. Neither endpoint is a uniqueness proof.
#[test]
fn retained_circle_inverse_includes_the_interior_return_to_an_endpoint() {
    let trimmed = retracing_quarter()
        .subcurve_between_exact(&Real::zero(), &q(3, 4))
        .unwrap();
    let point = Point2::new(q(7, 25), q(24, 25));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (curve, expected) in [
            (trimmed.clone(), [q(1, 3), Real::one()]),
            (trimmed.reversed().unwrap(), [Real::zero(), q(2, 3)]),
        ] {
            let Classification::Decided(found) = curve
                .retained_circle_point_parameters(&point, &policy)
                .unwrap()
            else {
                panic!("both visits are rational");
            };
            assert_eq!(found.len(), 2);
            for (parameter, reference) in found.iter().zip(expected) {
                parameter_equals(parameter, &reference);
            }
        }
    }
}

/// Two quadrants on secant circles share (1,0). Its two distinct visits
/// pair with the other chart's end in either operand order.
#[test]
fn retained_circle_contacts_keep_both_ends_of_a_retraced_chart() {
    let retracing = retracing_quarter();
    let other = circle_source(&pt!(1, -1), 1);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (first, second, swapped) in [(&retracing, &other, false), (&other, &retracing, true)] {
            let Some(Classification::Decided(RationalBezierIntersectionContacts2::Contacts(found))) =
                first
                    .circular_conic_intersection_contacts(second, &policy, None, None, None)
                    .unwrap()
            else {
                panic!("expected paired endpoint visits");
            };
            assert_eq!(found.len(), 2);
            for (contact, reference) in found.iter().zip([Real::zero(), Real::one()]) {
                let (a, b) = (&contact.first_parameter, &contact.second_parameter);
                let (visit, end) = if swapped { (b, a) } else { (a, b) };
                parameter_equals(visit, &reference);
                parameter_equals(end, &Real::one());
                assert!(contact.certified_transverse);
            }
        }
    }
}

/// A collapsed chart has a continuum of parameters at its image. The
/// contact consumer's finite list cannot encode that result.
#[test]
fn retained_circle_inverse_declines_an_entire_fiber() {
    let source = circle_source(&pt!(0, 0), 1);
    for degree in [2, 5] {
        let collapsed = source
            .elevated_to_degree(degree)
            .unwrap()
            .subcurve_between_exact(&q(1, 2), &q(1, 2))
            .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            assert_eq!(
                collapsed
                    .retained_circle_point_parameters(collapsed.start(), &policy)
                    .unwrap(),
                Classification::Uncertain(UncertaintyReason::Unsupported)
            );
        }
    }
}

/// A refused inverse slot must reach the caller even when general
/// elimination could rediscover the point. Retrying must recover its visit.
#[test]
fn retained_circle_incidence_propagates_refused_parameter_storage() {
    let source = circle_source(&pt!(0, 0), 1);
    let unit = CurveParameterRange2::unit();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for t in [Real::zero(), q(1, 2), Real::one()] {
            let point = oracle_point(&pt!(0, 0), &t);
            let query = || {
                source
                    .point_incidence_on_range(&point, &unit, &policy)
                    .unwrap()
            };
            let expected =
                Classification::Decided(RationalBezierPointIncidence2::Parameters(vec![
                    BezierParameter2::Exact(t),
                ]));
            assert_eq!(query(), expected);
            assert_eq!(
                crate::storage::with_refused_workspace(1, 0, query),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            assert_eq!(query(), expected);
        }
    }
}

/// Reflect the retraced quadrant across x = 1. Both charts visit the
/// tangency twice. Refuse the four-pair output, then replay every pair.
#[test]
fn retained_circle_contacts_reserve_the_complete_tangent_product() {
    let first = retracing_quarter();
    let [a, b, c, d, x, y] = [-1, 0, 0, 1, 2, 0].map(Real::from);
    let second = first
        .transform_similarity(&crate::Similarity2::try_from_real_affine(a, b, c, d, x, y).unwrap())
        .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let visits = [Classification::Decided(Shared::<[BezierParameter2]>::from(
            Vec::from([
                BezierParameter2::Exact(Real::zero()),
                BezierParameter2::Exact(Real::one()),
            ]),
        ))];
        let tangent = CircleCircleRelation::Tangent { point: pt!(1, 0) };
        let query = || {
            first
                .circular_conic_intersection_contacts(
                    &second,
                    &policy,
                    Some(&tangent),
                    Some(&visits),
                    Some(&visits),
                )
                .unwrap()
                .unwrap()
        };
        let check = |result| {
            let Classification::Decided(RationalBezierIntersectionContacts2::Contacts(contacts)) =
                result
            else {
                panic!("expected the full product of tangent visits");
            };
            assert_eq!(contacts.len(), 4);
            for (i, contact) in contacts.iter().enumerate() {
                parameter_equals(&contact.first_parameter, &Real::from((i / 2) as i32));
                parameter_equals(&contact.second_parameter, &Real::from((i % 2) as i32));
                assert!(!contact.certified_transverse);
            }
        };
        check(
            first
                .circular_conic_intersection_contacts(&second, &policy, None, None, None)
                .unwrap()
                .unwrap(),
        );
        check(query());
        // Refuse first the product buffer, then its immutable owner.
        for skip in 0..2 {
            assert!(matches!(
                crate::storage::with_refused_workspace(4, skip, query),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            ));
            check(query());
        }
    }
}

/// A secant has two supporting-line roots. Only the upper intersection
/// belongs to the quadrant. Refusing the contact buffer must stop replay.
#[test]
fn retained_circle_secant_refusal_precedes_fallback() {
    let source = circle_source(&pt!(0, 0), 1);
    let line = LineSeg2::try_new(
        Point2::new(q(3, 5), Real::from(-1)),
        Point2::new(q(3, 5), Real::one()),
    )
    .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || source.relation_to_line_with_contacts(&line, &policy);
        assert!(matches!(
            crate::storage::with_refused_workspace(2, 0, query),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        ));
        let Classification::Decided(BezierLineContactRelation::Contacts { contacts }) = query()
        else {
            panic!("expected the upper circle intersection");
        };
        assert_eq!(contacts.len(), 1);
        parameter_equals(contacts[0].parameter(), &q(1, 2));
    }
}

/// The general injective-axis shortcut must use the same fallible output
/// as the circle inverse. Unit weights make this line's inverse explicit.
#[test]
fn injective_axis_endpoint_storage_refusal_is_retryable() {
    let source =
        RationalBezier2::try_new(vec![pt!(0, 0), pt!(1, 1)], vec![Real::one(); 2]).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || {
            source
                .point_incidence_on_range(source.end(), &CurveParameterRange2::unit(), &policy)
                .unwrap()
        };
        let expected = Classification::Decided(RationalBezierPointIncidence2::Parameters(vec![
            BezierParameter2::Exact(Real::one()),
        ]));
        assert_eq!(query(), expected);
        assert_eq!(
            crate::storage::with_refused_workspace(1, 0, query),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(query(), expected);
    }
}

/// A quarter circle remains circular under a scaled reflection. Refuse
/// the six implicit coefficients at the public curve boundary and retry
/// from the original chart. The image of (3/5, 4/5) is (1/5, 2/5).
#[test]
fn circle_image_storage() {
    let source = circle_source(&pt!(0, 0), 1);
    let curve = crate::Curve2::try_from(source).unwrap();
    let [a, b, c, d, x, y] = [2, 0, 0, -2, -1, 2].map(Real::from);
    let transform = crate::Similarity2::try_from_real_affine(a, b, c, d, x, y).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let run = || curve.transform_similarity_with_policy(&transform, &policy);
        assert_eq!(
            crate::storage::interrupt_owner::<[Real; 6], _>(0, None, run).err(),
            Some(ExactCurveError::blocked(
                CurveOperation2::Transformation,
                CurveFamily2::RationalBezier,
                UncertaintyReason::StorageUnavailable
            ))
        );
        let image = crate::test_support::certified(run().unwrap());
        let Some(crate::CurveGeometry2::RationalBezier(span)) = image.geometry() else {
            panic!("native rational span")
        };
        let circle = span.retained_circular_conic().unwrap();
        assert_eq!(circle.center, pt!(-1, 2));
        assert_eq!(circle.radius_squared, r!(4));
        assert_eq!(
            span.point_at(&q(1, 2)).unwrap(),
            Point2::new(q(1, 5), q(2, 5))
        );
    }
}

/// Only a complete image may reuse the parent parameter frame. Refuse
/// each owner and row independently, cancel the final equation allocation,
/// then invert a point on the original and the retried reflected chart.
#[test]
fn circle_chart_storage() {
    use crate::storage::{interrupt_owner, refuse_workspace_for};
    let source = circle_source(&pt!(0, 0), 1);
    source
        .retain_quadratic_conic_parameter_frame(&CurveContext::STRICT)
        .unwrap();
    let [a, b, c, d, x, y] = [0, 1, 1, 0, 0, 0].map(Real::from);
    let map = crate::Similarity2::try_from_real_affine(a, b, c, d, x, y).unwrap();
    let run = || source.transform_similarity(&map);
    for result in [
        refuse_workspace_for::<HomogeneousControl2, _>(3, run),
        refuse_workspace_for::<Point2, _>(3, run),
        interrupt_owner::<RationalBezierLineageRoot, _>(0, None, run),
        interrupt_owner::<RationalBezierData, _>(0, None, run),
        interrupt_owner::<[HomogeneousControl2; 3], _>(0, None, run),
        interrupt_owner::<crate::rational_bezier::RationalQuadraticCircle2, _>(0, None, run),
        interrupt_owner::<[Real; 6], _>(0, None, run),
    ] {
        assert_eq!(result.unwrap_err(), CurveError::StorageUnavailable);
    }
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let token = crate::CancellationToken::new();
        let attempt = crate::evaluate_with_cancellable_budget(
            policy.predicate_policy(),
            crate::WorkBudget::UNLIMITED,
            &token,
            || {
                let cancelled = interrupt_owner::<[Real; 6], _>(0, Some(token.clone()), run);
                assert_eq!(
                    cancelled.unwrap_err(),
                    CurveError::Blocked {
                        reason: UncertaintyReason::BudgetExhausted
                    }
                );
            },
        );
        assert_eq!(
            attempt.result.unwrap_err().kind(),
            crate::WorkKind::Cancellation
        );
        let image = run().unwrap();
        assert!(!Shared::ptr_eq(
            &image.data.lineage.root,
            &source.data.lineage.root
        ));
        for (chart, n, m) in [(&source, 3, 4), (&image, 4, 3)] {
            let visits = parameters(
                chart,
                &Point2::new(q(n, 5), q(m, 5)),
                &CurveParameterRange2::unit(),
                &policy,
            );
            assert_eq!(visits.len(), 1);
            parameter_equals(&visits[0], &q(1, 2));
        }
    }
}

/// The ray from (3/5,4/5) outward along its radius intersects this
/// quadrant only at t=1/2. A refused initial visit cannot be retried
/// internally and replaced by the same geometric answer.
#[test]
fn circle_line_endpoint_refusal() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let arc = circle_source(&pt!(0, 0), 1);
        let point = oracle_point(&pt!(0, 0), &r!(1 / 2));
        let line = RationalBezier2::try_new(vec![point, pt!(3, 4)], vec![r!(1); 2]).unwrap();
        let query = || {
            arc.intersection_contacts_classified(&line, &policy)
                .unwrap()
        };
        let answer = query();
        let Classification::Decided(RationalBezierIntersectionContacts2::Contacts(contacts)) =
            &answer
        else {
            panic!("expected one crossing")
        };
        assert_eq!(contacts.len(), 1);
        assert_eq!(contacts[0].first_parameter().scalar(), Some(&r!(1 / 2)));
        assert_eq!(contacts[0].second_parameter().scalar(), Some(&r!(0)));
        assert!(contacts[0].is_certified_transverse());
        assert_eq!(
            crate::storage::refuse_workspace_for::<BezierParameter2, _>(1, query),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(query(), answer);
    }
}

/// A rejected radius still requires permission to classify a proposed
/// support. Retry the same decoded coordinates outside the denied scope.
#[cfg(feature = "svg")]
#[test]
fn decoded_circle_denial() {
    let arc = circle_source(&pt!(0, 0), 1);
    let query = || arc.checked_circle_support(pt!(0, 0), r!(0)).unwrap();
    crate::test_support::after_denial(|| {
        assert!(matches!(
            query(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        ))
    });
    assert!(matches!(query(), Classification::Decided(None)));
}

/// A retained support equation does not supply an inverse for a
/// retracing quartic. The parabola (7/25+s,24/25+s²) starts on
/// the unit circle and stays strictly outside for positive s.
/// Its unique endpoint pairs with both visits to the same point.
#[test]
fn retraced_circle_meets_parabola_twice() {
    let circle = retracing_quarter();
    let p = Point2::new(q(7, 25), q(24, 25));
    let parabola = RationalBezier2::try_new(
        vec![
            p.clone(),
            p.translated(q(1, 2), r!(0)),
            p.translated(r!(1), r!(1)),
        ],
        vec![r!(1); 3],
    )
    .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (first, second, swapped) in [(&circle, &parabola, false), (&parabola, &circle, true)] {
            let result = first.intersection_contacts(second, &policy).unwrap();
            let context =
                RationalBezierIntersectionContext::try_new(first, second, &policy).unwrap();
            assert_eq!(context.try_contacts().unwrap().as_ref(), &result);
            let RationalBezierIntersectionContacts2::Contacts(contacts) = result else {
                panic!("expected isolated contacts")
            };
            assert_eq!(contacts.len(), 2);
            for t in [q(1, 4), q(3, 4)] {
                let contact = contacts
                    .iter()
                    .find(|contact| {
                        let visit = if swapped {
                            contact.second_parameter()
                        } else {
                            contact.first_parameter()
                        };
                        crate::test_support::decided_ok(
                            visit.same_value(&BezierParameter2::Exact(t.clone()), &policy),
                        )
                    })
                    .expect("each quartic visit");
                let other = if swapped {
                    contact.first_parameter()
                } else {
                    contact.second_parameter()
                };
                parameter_equals(other, &r!(0));
                assert!(contact.is_certified_transverse());
            }
        }
    }
}

/// Only the first translated quadrant contains the tangent point.
/// Either chart's certified exclusion settles the pair, unless the
/// other inverse was refused resources while building its row.
#[test]
fn prepared_regression_excluded_inverse() {
    let a = circle_source(&pt!(0, 0), 1);
    let b = circle_source(&pt!(2, 0), 1);
    let empty = [Classification::Decided(Shared::<[BezierParameter2]>::from(
        Vec::new(),
    ))];
    let unknown = [Classification::Uncertain(UncertaintyReason::Ordering)];
    let tangent = CircleCircleRelation::Tangent { point: pt!(1, 0) };
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (first, second, x, y) in [(&a, &b, &unknown, &empty), (&b, &a, &empty, &unknown)] {
            let result = first
                .circular_conic_intersection_contacts(
                    second,
                    &policy,
                    Some(&tangent),
                    Some(x),
                    Some(y),
                )
                .unwrap();
            assert!(
                matches!(
                    result,
                    Some(Classification::Decided(
                        RationalBezierIntersectionContacts2::NoIntersection
                    ))
                ),
                "{result:?}"
            );
        }
    }
}

/// A resource refusal in a prepared inverse must survive an empty
/// visit list in the opposite chart, independent of operand order.
#[test]
fn prepared_regression_refused_inverse() {
    let a = circle_source(&pt!(0, 0), 1);
    let b = circle_source(&pt!(2, 0), 1);
    let empty = [Classification::Decided(Shared::<[BezierParameter2]>::from(
        Vec::new(),
    ))];
    let tangent = CircleCircleRelation::Tangent { point: pt!(1, 0) };
    for reason in [
        UncertaintyReason::StorageUnavailable,
        UncertaintyReason::BudgetExhausted,
    ] {
        let refused = [Classification::Uncertain(reason)];
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (first, second, x, y) in [(&b, &a, &empty, &refused), (&a, &b, &refused, &empty)] {
                let result = first
                    .circular_conic_intersection_contacts(
                        second,
                        &policy,
                        Some(&tangent),
                        Some(x),
                        Some(y),
                    )
                    .unwrap();
                assert_eq!(result, Some(Classification::Uncertain(reason)));
            }
        }
    }
}

/// A tangent point at an unresolved ordinate has no visit on the
/// opposite quadrant. Do not consume a terminal to repeat that miss.
#[test]
fn prepared_regression_uncached_inverse() {
    let a = circle_source(&pt!(0, 0), 1);
    // Rotate a quarter turn and translate by two. The tangent has
    // finite parameter -1 outside this chart.
    let [xx, xy, yx, yy, dx, dy] = [0, 1, -1, 0, 2, 0].map(Real::from);
    let b = a
        .transform_similarity(
            &crate::Similarity2::try_from_real_affine(xx, xy, yx, yy, dx, dy).unwrap(),
        )
        .unwrap();
    let point = Point2::new(
        Real::one(),
        crate::test_support::terminally_unresolved_zero(),
    );
    assert!(
        a.retained_circle_point_parameters(&point, &CurveContext::STRICT)
            .unwrap()
            .is_uncertain()
    );
    assert!(
        matches!(b.retained_circle_point_parameters(&point, &CurveContext::STRICT).unwrap(),
                Classification::Decided(v) if v.is_empty())
    );
    let tangent = CircleCircleRelation::Tangent { point };
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (first, second) in [(&a, &b), (&b, &a)] {
            let result = crate::evaluate_under(policy.predicate_policy(), || {
                first
                    .circular_conic_intersection_contacts(
                        second,
                        &policy,
                        Some(&tangent),
                        None,
                        None,
                    )
                    .unwrap()
            });
            assert!(matches!(
                result.certified(),
                Some(Some(Classification::Decided(
                    RationalBezierIntersectionContacts2::NoIntersection
                )))
            ));
        }
    }
}

/// The translated quarter misses (1,0), the point at infinity of
/// its parameter chart. Strictly disjoint x bounds suffice when a
/// symbolic zero prevents proving the inverse denominator vanishes.
#[test]
fn prepared_regression_omitted_point() {
    let a = circle_source(&pt!(0, 0), 1);
    let b = circle_source(&pt!(2, 0), 1);
    let point = Point2::new(
        Real::one(),
        crate::test_support::terminally_unresolved_zero(),
    );
    let tangent = CircleCircleRelation::Tangent {
        point: point.clone(),
    };
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let outcome = crate::evaluate_under(policy.predicate_policy(), || {
            b.retained_circle_point_parameters(&point, &policy).unwrap()
        });
        assert!(matches!(outcome.certified(), Some(Classification::Decided(v)) if v.is_empty()));
        for (first, second) in [(&a, &b), (&b, &a)] {
            let result = crate::evaluate_under(policy.predicate_policy(), || {
                first
                    .circular_conic_intersection_contacts(
                        second,
                        &policy,
                        Some(&tangent),
                        None,
                        None,
                    )
                    .unwrap()
            });
            assert!(matches!(
                result.certified(),
                Some(Some(Classification::Decided(
                    RationalBezierIntersectionContacts2::NoIntersection
                )))
            ));
        }
    }
}

/// At a shared endpoint neither chart excludes the point. Only an
/// allowed terminal can resolve its ordinate. A provisional retry must
/// leave the original strict rows and their uncertainty intact.
#[test]
fn prepared_regression_required_inverse() {
    let a = circle_source(&pt!(0, 0), 1);
    let [xx, xy, yx, yy, dx, dy] = [-1, 0, 0, 1, 2, 0].map(Real::from);
    let b = a
        .transform_similarity(
            &crate::Similarity2::try_from_real_affine(xx, xy, yx, yy, dx, dy).unwrap(),
        )
        .unwrap();
    let tangent = CircleCircleRelation::Tangent {
        point: Point2::new(
            Real::one(),
            crate::test_support::terminally_unresolved_zero(),
        ),
    };
    let unknown = [Classification::Uncertain(UncertaintyReason::Ordering)];
    for rows in [None, Some(unknown.as_slice())] {
        for policy in [
            CurveContext::STRICT,
            CurveContext::APPROXIMATE_512,
            CurveContext::STRICT,
        ] {
            let result = crate::evaluate_under(policy.predicate_policy(), || {
                a.circular_conic_intersection_contacts(&b, &policy, Some(&tangent), rows, rows)
                    .unwrap()
            });
            if policy == CurveContext::STRICT {
                assert!(matches!(
                    result.certified(),
                    Some(Some(Classification::Uncertain(_)))
                ));
                continue;
            }
            assert!(!result.is_certified());
            let Some(Classification::Decided(RationalBezierIntersectionContacts2::Contacts(found))) =
                result.into_unverified()
            else {
                panic!("expected one provisional contact")
            };
            assert_eq!(found.len(), 1);
            for param in [found[0].first_parameter(), found[0].second_parameter()] {
                let compare = |p| {
                    param
                        .cmp_by_refinement_with_policy(&BezierParameter2::Exact(Real::zero()), p)
                        .unwrap()
                };
                assert!(compare(&CurveContext::STRICT).is_uncertain());
                let compared =
                    crate::evaluate_under(policy.predicate_policy(), || compare(&policy));
                assert!(!compared.is_certified());
                assert_eq!(
                    compared.into_unverified(),
                    Classification::Decided(std::cmp::Ordering::Equal)
                );
            }
        }
    }
}
