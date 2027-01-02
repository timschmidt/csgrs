//! Reuse the recovered point or tangent outside the operation that selected it.

use super::chord_contact_replay::check_optional_contact;
use super::overlap_replay::{circle_pair_overlap, quadrant_pair, qualified_overlap};
use super::*;
use crate::test_support::{after_denial, decided_ok};
use crate::{PredicatePolicy, evaluate_under};
use BezierAlgebraicCuspSemicircleMappedParameterData2 as Map;
use BezierAlgebraicCuspSemicircleParameter2 as Cut;

/// Allow a previously qualified selection to contribute to this query.
const PERMIT: CurveContext = CurveContext::APPROXIMATE_512;

/// Require the original chart and visit to remain available.
fn mapped(cut: Cut) -> Arc<Map> {
    let Cut::Mapped(data) = cut else {
        panic!("expected a mapped visit")
    };
    data
}

/// The analytic quarter at u=1/2 visits (3/5,4/5). Its map alone
/// carries the qualification in this fixture.
fn parallel_cut() -> Arc<Map> {
    let overlap = qualified_overlap();
    mapped(qualified_replay(|| {
        overlap.cusp_parameter_for_other(&r!(1 / 2).into(), &PERMIT)
    }))
}

/// The cut starts certified. Only the proof that the two halves agree
/// on this quadrant was obtained in a qualified observation.
fn pair_cut(swapped: bool) -> Arc<Map> {
    let (first, second, quarter) = quadrant_pair(&CurveContext::STRICT);
    let cut =
        decided_ok(quarter.cusp_parameter_for_other(&r!(1 / 2).into(), &CurveContext::STRICT));
    assert_eq!(cut.evidence_policy(), Some(CurveContext::STRICT));
    let pair = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        PERMIT.observe_approximate_512();
        if swapped {
            circle_pair_overlap(&second, &first, &PERMIT)
        } else {
            circle_pair_overlap(&first, &second, &PERMIT)
        }
    })
    .into_unverified();
    assert_eq!(pair.data.policy, PERMIT);
    let cut = pair.map_parameter(&cut, !swapped);
    assert_eq!(cut.evidence_policy(), Some(PERMIT));
    mapped(cut)
}

/// The selected quarter centered at (1/2,0) passes through (−3/10,3/5)
/// at u=1/2. Use a certified root with a separately qualified map.
fn selected_cut() -> Arc<Map> {
    let overlap = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        PERMIT.observe_approximate_512();
        selected_fiber_rational_quarter_overlap(&PERMIT).2
    })
    .into_unverified();
    let root = BezierAlgebraicSelectedFiberAuthority2::exact_parameter(
        overlap
            .other_start
            .data
            .authority
            .data
            .retained_parameter
            .clone(),
        r!(1 / 2),
        &CurveContext::STRICT,
    )
    .unwrap();
    let cut = qualified_replay(|| overlap.cusp_parameter_for_other(&root, &PERMIT));
    let data = mapped(cut);
    assert!(matches!(data.as_ref(), Map::SelectedFiberRational { .. }));
    data
}

/// Recover the source, then evaluate it in another observation.
fn check_point(data: &Arc<Map>, point: Point2) {
    let source = qualified_replay(|| data.mapped_point_source(&PERMIT)).unwrap();
    assert_eq!(source.policy(), PERMIT);
    assert_eq!(
        qualified_replay(|| source.exact_point(&PERMIT)),
        Some(point)
    );
    assert!(matches!(
        source.exact_point(&CurveContext::STRICT),
        Err(CurveError::IncompatiblePredicatePolicy)
    ));
}

/// Recovering a direct map already uses its retained selection.
#[test]
fn parallel_source() {
    check_point(&parallel_cut(), Point2::new(r!(3 / 5), r!(4 / 5)));
}

/// The same point has a different angular chart in the other half.
/// Both enumeration orders depend on the correspondence.
#[test]
fn pair_source() {
    for swapped in [false, true] {
        check_point(&pair_cut(swapped), Point2::new(r!(3 / 5), r!(4 / 5)));
    }
}

/// The map can impose a stronger permission requirement than its root.
#[test]
fn selected_source() {
    check_point(&selected_cut(), Point2::new(r!(-3 / 10), r!(3 / 5)));
}

/// A zero-distance analytic view must retain the selected map's receipt
/// even when the parameter itself has a certified scalar witness.
#[test]
fn analytic_view() {
    let data = selected_cut();
    check_optional_contact(
        || {
            Ok(data
                .selected_fiber_analytic_point(&PERMIT)?
                .map(|point| point.data.policy))
        },
        PERMIT,
    );
}

/// An incompatible map is a policy error even for a valid ordinary cut.
#[test]
fn direct_policy() {
    assert!(matches!(
        parallel_cut().mapped_point_source(&CurveContext::STRICT),
        Err(CurveError::IncompatiblePredicatePolicy)
    ));
}

/// A strict consumer cannot bypass the overlap using the inner carrier.
#[test]
fn pair_policy() {
    assert!(matches!(
        pair_cut(false).mapped_point_source(&CurveContext::STRICT),
        Err(CurveError::IncompatiblePredicatePolicy)
    ));
}

/// The borrowed view has no caller context. Pass both receipts to
/// whichever operation eventually consumes the tangent.
#[test]
fn borrowed_tangent() {
    let data = pair_cut(true);
    let source = data.coincident_tangent_source().unwrap();
    assert_eq!(source.policy(), PERMIT);
    assert_eq!(source.parameter(), &BezierParameter2::Exact(r!(1 / 2)));
}

/// The radius and source tangent are orthogonal. A recovered oriented
/// tangent must be a positive multiple of (−4,3).
fn check_tangent(data: &Map) {
    check_optional_contact(
        || {
            Ok(data
                .coincident_tangent_power_source(&PERMIT)?
                .map(|(_, xy, policy)| {
                    let [x, y] = xy.map(|p| Real::eval_poly(&p, &r!(1 / 2)));
                    (
                        r!(3) * &x + r!(4) * &y,
                        real_sign(&y, &CurveContext::STRICT),
                        policy,
                    )
                }))
        },
        (r!(0), Some(RealSign::Positive), PERMIT),
    );
}

/// A retained zero tangent cross sign still relies on the qualified map.
#[test]
fn parallel_tangent() {
    check_tangent(&parallel_cut());
}

/// The first quadrant correspondence changes the chart, preserving the
/// tangent line and both construction dependencies.
#[test]
fn pair_tangent() {
    check_tangent(&pair_cut(false));
}

/// Admit the ordinary map before reusing a stored zero cross sign.
#[test]
fn parallel_cross() {
    let data = parallel_cut();
    assert_eq!(
        qualified_replay(|| Ok(data.ordinary_carrier_tangent_cross_sign(&PERMIT)?.unwrap())),
        RealSign::Zero
    );
}

/// Reuse the selected carrier's cross sign without demoting the map.
#[test]
fn selected_cross() {
    let data = selected_cut();
    assert_eq!(
        qualified_replay(|| Ok(data.ordinary_carrier_tangent_cross_sign(&PERMIT)?.unwrap())),
        RealSign::Zero
    );
}

/// The cross sign must retain work denial before following the pair.
#[test]
fn pair_cross() {
    let data = pair_cut(false);
    let query = || data.ordinary_carrier_tangent_cross_sign(&PERMIT);
    after_denial(|| {
        assert!(matches!(
            query(),
            Ok(Some(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted
            )))
        ))
    });
    assert_eq!(qualified_replay(|| Ok(query()?.unwrap())), RealSign::Zero);
}

/// Build a reflection and scale about the origin followed by translation.
/// The image of the certified source point is (19/5,−27/5). Qualify the
/// transport alone, independently of both the source and the caller.
fn reflected() -> Arc<Map> {
    let policy = CurveContext::STRICT;
    let (circle, _, quarter) = general_analytic_circle_overlap(&policy);
    let source = decided_ok(quarter.cusp_parameter_for_other(&r!(1 / 2).into(), &policy));
    let point = decided_ok(source.coincident_point_evidence(&circle, &policy)).unwrap();
    let transform =
        Similarity2::try_from_real_affine(r!(-2), r!(0), r!(0), r!(2), r!(5), r!(-7)).unwrap();
    Arc::new(Map::SimilarityTransport {
        semicircle: circle.transform_similarity(&transform).unwrap(),
        source,
        point: BezierSimilarityPoint2::from_retained_policy(point, transform, &PERMIT)
            .unwrap()
            .into(),
        policy: PERMIT,
    })
}

/// Transport must survive another observation after recovering the
/// untransformed source parameter.
#[test]
fn reflected_source() {
    check_point(&reflected(), Point2::new(r!(19 / 5), r!(-27 / 5)));
}

/// Reflection changes the tangent by its linear part alone.
#[test]
fn reflected_tangent() {
    let data = reflected();
    check_optional_contact(
        || {
            Ok(data
                .coincident_tangent_power_source(&PERMIT)?
                .map(|(_, xy, policy)| {
                    let [x, y] = xy.map(|p| Real::eval_poly(&p, &r!(1 / 2)));
                    (
                        r!(3) * &x - r!(4) * &y,
                        real_sign(&y, &CurveContext::STRICT),
                        policy,
                    )
                }))
        },
        (r!(0), Some(RealSign::Positive), PERMIT),
    );
}

/// The mismatch is in the outer transport. The inner map is certified.
#[test]
fn reflected_policy() {
    assert!(matches!(
        reflected().mapped_point_source(&CurveContext::STRICT),
        Err(CurveError::IncompatiblePredicatePolicy)
    ));
}

/// Retain the rotation with tangent half-angle −1/3 explicitly, even
/// though this example also has a scalar chart. Its cosine and sine
/// are 4/5 and −3/5. Rotating (3/5,4/5) gives (24/25,7/25).
fn rotated() -> Arc<Map> {
    let policy = CurveContext::STRICT;
    let (semicircle, _, quarter) = general_analytic_circle_overlap(&policy);
    let source = decided_ok(quarter.cusp_parameter_for_other(&r!(1 / 2).into(), &policy));
    let point = decided_ok(source.coincident_point_evidence(&semicircle, &policy)).unwrap();
    let point = BezierAlgebraicCuspChordDerivedPoint2::rotated_from_mapped_source(
        mapped(source.clone()),
        point,
        r!(4 / 5),
        r!(-3 / 5),
    )
    .unwrap();
    Arc::new(Map::Chamfer {
        semicircle,
        source,
        half_angle: r!(-1 / 3),
        point: point.into(),
        policy: PERMIT,
    })
}

/// The rotated carrier still uses the original chart parameter.
#[test]
fn rotated_source() {
    check_point(&rotated(), Point2::new(r!(24 / 25), r!(7 / 25)));
}

/// Replaying the chord rotation at an ordinary source visit
/// requires the rotation receipt on both the fast and retry paths.
#[test]
fn rotated_point() {
    let data = rotated();
    assert_eq!(
        qualified_replay(|| data.chamfer_exact_point(&PERMIT)),
        Some(Point2::new(r!(24 / 25), r!(7 / 25)))
    );
}

/// The rotation carries the original tangent into the line orthogonal
/// to the new radius. Its positive y component fixes oriented traversal.
#[test]
fn rotated_tangent() {
    let data = rotated();
    check_optional_contact(
        || {
            Ok(data
                .coincident_tangent_power_source(&PERMIT)?
                .map(|(_, xy, policy)| {
                    let [x, y] = xy.map(|p| Real::eval_poly(&p, &r!(1 / 2)));
                    (
                        r!(24) * &x + r!(7) * &y,
                        real_sign(&y, &CurveContext::STRICT),
                        policy,
                    )
                }))
        },
        (r!(0), Some(RealSign::Positive), PERMIT),
    );
}

/// A projection over a qualified rotation can decline in a strict pass.
/// The classified carrier query must still distinguish denial of work.
#[test]
fn rotated_denial() {
    let data = rotated();
    after_denial(|| {
        assert!(matches!(
            data.mapped_point_source(&PERMIT),
            Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted
            ))
        ))
    });
}

/// A recovered box still fixes the very same point on the common circle.
#[test]
fn paired_bounds() {
    let data = pair_cut(false);
    let bounds = qualified_replay(|| {
        Ok(data
            .coincident_parallel_point_bounds_refined(4, &PERMIT)
            .unwrap())
    });
    assert_eq!(
        bounds,
        Aabb2::new_unchecked(
            Point2::new(r!(3 / 5), r!(4 / 5)),
            Point2::new(r!(3 / 5), r!(4 / 5))
        )
    );
}

/// On the same chart, a qualified point and its ordinary tangent must
/// both reject a strict request before returning any geometric result.
#[test]
fn tangent_policy() {
    for data in [
        parallel_cut(),
        pair_cut(false),
        reflected(),
        rotated(),
        selected_cut(),
    ] {
        assert!(matches!(
            data.coincident_tangent_power_source(&CurveContext::STRICT),
            Err(CurveError::IncompatiblePredicatePolicy)
        ));
    }
}

/// The unit left offset of this parabola at 1/2 has position
/// (3/10,−3/5)+(−4/5,3/5)=(−1/2,0). Restrict the parallel to the
/// closed range ending at that transverse visit.
fn transverse_inputs() -> (
    BezierAlgebraicCuspSemicircle2,
    BezierParallel2,
    CurveParameterRange2,
) {
    let (circle, _) = selected_fiber_rational_quarter(false, &CurveContext::STRICT);
    let target = QuadraticBezier2::new(
        Point2::new(r!(-7 / 10), r!(-13 / 5)),
        Point2::new(r!(-1 / 5), r!(-3 / 5)),
        Point2::new(r!(23 / 10), r!(7 / 5)),
    )
    .parallel_left(r!(1))
    .unwrap();
    let interval = CurveParameterRange2::new_validated(r!(0).into(), r!(1 / 2).into());
    (circle, target, interval)
}

/// Obtain the incidence map from the actual intersection and replay it
/// at the certified scalar root.
fn transverse() -> Arc<Map> {
    let (circle, target, interval) = transverse_inputs();
    let visit = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        PERMIT.observe_approximate_512();
        let BezierAlgebraicCuspSemicircleParallelIntersections2::SelectedFiber {
            contacts,
            overlaps,
        } = decided_ok(circle.parallel_intersections(&target, &interval, None, &PERMIT))
        else {
            panic!("expected a two-normal contact")
        };
        assert!(overlaps.is_empty());
        contacts
            .iter()
            .find(|point| {
                decided_ok(point.other_parameter().order_to_real(&r!(1 / 2), &PERMIT)).is_eq()
            })
            .unwrap()
            .cusp_parameter()
    })
    .into_unverified();
    let cut = mapped(visit);
    let Map::SelectedFiberParallel {
        map,
        other_parameter,
        location,
        tangent_cross_sign,
    } = cut.as_ref()
    else {
        panic!("expected an analytic visit")
    };
    assert_eq!(map.data.policy, PERMIT);
    assert_eq!(*tangent_cross_sign, RealSign::Positive);
    let root = BezierAlgebraicSelectedFiberAuthority2::exact_parameter(
        other_parameter
            .data
            .authority
            .data
            .retained_parameter
            .clone(),
        r!(1 / 2),
        &CurveContext::STRICT,
    )
    .unwrap();
    map.mapped_data(root, *location, *tangent_cross_sign)
}

/// A selected analytic parameter keeps the carrier even when it has
/// an exact scalar witness and admits an elementary normal.
#[test]
fn transverse_source() {
    check_point(&transverse(), Point2::new(r!(-1 / 2), r!(0)));
}

/// A nonzero cross product prevents tangent-only inversion.
#[test]
fn transverse_cross() {
    let data = transverse();
    assert_eq!(
        qualified_replay(|| Ok(data.ordinary_carrier_tangent_cross_sign(&PERMIT)?.unwrap())),
        RealSign::Positive
    );
    let replay = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        data.coincident_tangent_power_source(&PERMIT)
    });
    assert_eq!(replay.certainty(), CurveCertainty::Approximate512Consumed);
    assert!(replay.into_unverified().unwrap().is_none());
}

/// The tangent dot sign is positive on the rational quarter and negative
/// at the analytic crossing. Both map receipts survive direct replay.
#[test]
fn selected_dot() {
    for (data, expected) in [
        (selected_cut(), RealSign::Positive),
        (transverse(), RealSign::Negative),
    ] {
        let contact = BezierAlgebraicCuspSemicircleSelectedFiberContact2 { data };
        assert_eq!(
            qualified_replay(|| contact.tangent_dot_sign(&PERMIT)),
            expected
        );
    }
}

/// The rational and analytic visits both have interior circle parameters.
/// The stored location suffices to compare against zero once admitted.
#[test]
fn selected_order() {
    for data in [selected_cut(), transverse()] {
        let query = || match data.as_ref() {
            Map::SelectedFiberParallel {
                map,
                other_parameter,
                location,
                ..
            } => map.contact_order_to_real(other_parameter, *location, &r!(0), &PERMIT),
            Map::SelectedFiberRational {
                map,
                other_parameter,
                location,
                ..
            } => map.contact_order_to_real(other_parameter, *location, &r!(0), &PERMIT),
            _ => unreachable!(),
        };
        assert_eq!(qualified_replay(query), std::cmp::Ordering::Greater);
    }
}

/// Enclose a represented rational visit independently of the map's
/// original construction. The retained field has no interval width.
#[test]
fn selected_bounds() {
    let data = selected_cut();
    let bounds = qualified_replay(|| {
        Ok(data
            .selected_fiber_point_bounds_refined(4, &PERMIT)
            .unwrap())
    });
    let point = Point2::new(r!(-3 / 10), r!(3 / 5));
    assert_eq!(bounds, Aabb2::new_unchecked(point.clone(), point));
}

/// The transverse root has exact speed five, so the box is a singleton.
#[test]
fn transverse_bounds() {
    let data = transverse();
    let bounds = qualified_replay(|| {
        Ok(data
            .selected_fiber_point_bounds_refined(4, &PERMIT)
            .unwrap())
    });
    let point = Point2::new(r!(-1 / 2), r!(0));
    assert_eq!(bounds, Aabb2::new_unchecked(point.clone(), point));
}

/// Both coordinate predicates use the contact map even when the
/// submitted coordinate is equal to a rational value.
#[test]
fn selected_coordinates() {
    for (data, expected) in [(selected_cut(), r!(-3 / 10)), (transverse(), r!(-1 / 2))] {
        let contact = BezierAlgebraicCuspSemicircleSelectedFiberContact2 { data };
        assert_eq!(
            qualified_replay(|| contact.point_coordinate_order_to_real(
                Axis2::X,
                &expected,
                &PERMIT
            )),
            std::cmp::Ordering::Equal
        );
    }
}

/// Permission by itself must leave a certified pair and its source
/// available for subsequent strict evaluation.
#[test]
fn certified_pair() {
    let (first, second, quarter) = quadrant_pair(&CurveContext::STRICT);
    let cut =
        decided_ok(quarter.cusp_parameter_for_other(&r!(1 / 2).into(), &CurveContext::STRICT));
    let pair = circle_pair_overlap(&first, &second, &CurveContext::STRICT);
    let data = mapped(pair.map_parameter(&cut, true));
    let replay = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        data.mapped_point_source(&PERMIT)
    });
    assert_eq!(replay.certainty(), CurveCertainty::Certified);
    let source = decided_ok(replay.into_unverified()).unwrap();
    assert_eq!(source.policy(), CurveContext::STRICT);
    assert_eq!(
        decided_ok(source.exact_point(&CurveContext::STRICT)),
        Some(Point2::new(r!(3 / 5), r!(4 / 5)))
    );
}

/// Reverse the two policy roles used in selected_cut. Only the
/// independently selected target root was previously qualified.
pub(super) fn qualified_root() -> Arc<Map> {
    let (_, _, quarter) = selected_fiber_rational_quarter_overlap(&CurveContext::STRICT);
    let root = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        PERMIT.observe_approximate_512();
        BezierAlgebraicSelectedFiberAuthority2::exact_parameter(
            quarter
                .other_start
                .data
                .authority
                .data
                .retained_parameter
                .clone(),
            r!(1 / 2),
            &PERMIT,
        )
        .unwrap()
    })
    .into_unverified();
    assert_eq!(root.data.authority.data.policy, PERMIT);
    assert_eq!(quarter.map.data.policy, CurveContext::STRICT);
    mapped(qualified_replay(|| {
        quarter.cusp_parameter_for_other(&root, &PERMIT)
    }))
}

/// A certified map cannot upgrade an already qualified parameter, even
/// if its singleton isolator supplies an exact real value.
#[test]
fn root_source() {
    check_point(&qualified_root(), Point2::new(r!(-3 / 10), r!(3 / 5)));
}

/// The cut's evidence is reusable only where its root is admissible.
#[test]
fn root_policy() {
    let data = qualified_root();
    let cut = Cut::Mapped(data.clone());
    assert_eq!(cut.evidence_policy(), Some(PERMIT));
    assert!(matches!(
        cut.validate_policy(&CurveContext::STRICT),
        Err(CurveError::IncompatiblePredicatePolicy)
    ));
    assert!(matches!(
        data.mapped_point_source(&CurveContext::STRICT),
        Err(CurveError::IncompatiblePredicatePolicy)
    ));
}

/// Replaying the parameter to build an analytic point charges the
/// original selection even when no radial sign is requested.
#[test]
fn root_view() {
    let data = qualified_root();
    check_optional_contact(
        || {
            Ok(data
                .selected_fiber_analytic_point(&PERMIT)?
                .map(|point| point.data.policy))
        },
        PERMIT,
    );
}

/// Treat the tangent at the selected root as qualified on every use.
#[test]
fn root_tangent() {
    let data = qualified_root();
    check_optional_contact(
        || {
            Ok(data
                .coincident_tangent_power_source(&PERMIT)?
                .map(|(_, _, receipt)| receipt))
        },
        PERMIT,
    );
}

/// The retained zero cross sign belongs to the same root.
#[test]
fn root_cross() {
    let data = qualified_root();
    assert_eq!(
        qualified_replay(|| Ok(data.ordinary_carrier_tangent_cross_sign(&PERMIT)?.unwrap())),
        RealSign::Zero
    );
}

/// A certified map and a qualified root determine one symbolic cut.
/// Even the order against an endpoint depends on its selection.
#[test]
fn root_order() {
    let cut = Cut::Mapped(qualified_root());
    assert_eq!(
        qualified_replay(|| cut.order_to_real(&r!(0), &PERMIT)),
        std::cmp::Ordering::Greater
    );
}

/// Solve the positive rational quarter as an ordinary one-field map
/// with the same visit (3/5,4/5) as the analytic parallel.
fn rational_cut() -> Arc<Map> {
    let circle = general_analytic_circle_overlap(&CurveContext::STRICT).0;
    let quarter = finite_chart_unit_quarter();
    let overlap = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        PERMIT.observe_approximate_512();
        let BezierAlgebraicCuspSemicircleRationalIntersections2::Mapped { contacts, overlaps } =
            decided_ok(circle.rational_intersections(
                &quarter,
                &CurveParameterRange2::unit(),
                &PERMIT,
            ))
        else {
            panic!("expected a rational map")
        };
        assert!(contacts.is_empty());
        assert_eq!(overlaps.len(), 1);
        overlaps[0].clone()
    })
    .into_unverified();
    mapped(qualified_replay(|| {
        overlap.cusp_parameter_for_other(&r!(1 / 2).into(), &PERMIT)
    }))
}

/// The rational image also retains its map when the visit is scalar.
#[test]
fn rational_source() {
    check_point(&rational_cut(), Point2::new(r!(3 / 5), r!(4 / 5)));
}

/// Both coordinate intervals at the retained rational visit are points.
#[test]
fn rational_bounds() {
    let data = rational_cut();
    let bounds = qualified_replay(|| {
        Ok(data
            .coincident_rational_point_bounds_refined(4, &PERMIT)
            .unwrap())
    });
    let point = Point2::new(r!(3 / 5), r!(4 / 5));
    assert_eq!(bounds, Aabb2::new_unchecked(point.clone(), point));
}

/// Comparing directly against a chart endpoint still needs the rational
/// map, even if the stored contact location decides the result.
#[test]
fn rational_order() {
    let data = rational_cut();
    let Map::Rational { map, contact } = data.as_ref() else {
        panic!("expected rational contact")
    };
    assert_eq!(
        qualified_replay(|| map.mapped_contact_order_to_real(contact, &r!(0), &PERMIT)),
        std::cmp::Ordering::Greater
    );
}

/// Direct replay of the ordinary rational tangent yields zero cross
/// and positive dot in the first quadrant.
#[test]
fn rational_signs() {
    let data = rational_cut();
    let Map::Rational { map, contact } = data.as_ref() else {
        panic!("expected rational contact")
    };
    for (cross, dot, expected) in [
        (r!(1), r!(0), RealSign::Zero),
        (r!(0), r!(1), RealSign::Positive),
    ] {
        assert_eq!(
            qualified_replay(
                || map.tangent_cross_dot_linear_combination_sign(contact, &cross, &dot, &PERMIT)
            ),
            expected
        );
    }
}

/// Refuse the two-normal map before contact publication and again under
/// reflection. The visit at (−1/2,0) maps to (1/2,0) with opposite cross
/// sign and the same parameter on the parallel.
#[test]
fn transverse_storage() {
    use BezierAlgebraicCuspSemicircleSelectedFiberParallelParameterMapData2 as Equations;
    let (circle, target, interval) = transverse_inputs();
    let reflection = chord_builders::reflect(0);
    for policy in [CurveContext::STRICT, PERMIT] {
        let query = || circle.parallel_intersections(&target, &interval, None, &policy);
        assert!(matches!(
            crate::storage::interrupt_owner::<Equations, _>(0, None, query),
            Err(CurveError::StorageUnavailable)
        ));
        assert!(matches!(
            crate::storage::refuse_workspace_for::<
                BezierAlgebraicCuspSemicircleSelectedFiberContact2,
                _,
            >(1, query),
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        ));
        let BezierAlgebraicCuspSemicircleParallelIntersections2::SelectedFiber {
            contacts,
            overlaps,
        } = decided_ok(query())
        else {
            panic!("expected the two-normal map")
        };
        assert!(overlaps.is_empty());
        let [contact] = contacts.as_slice() else {
            panic!("expected one transverse contact")
        };
        assert_eq!(contact.tangent_cross_sign(), RealSign::Positive);
        let cut = contact.cusp_parameter();
        let mut cache = BezierAlgebraicCuspSemicircleSimilarityCache2::default();
        let image = || cache.parameter(&cut, &circle, &reflection);
        assert!(matches!(
            crate::storage::interrupt_owner::<Equations, _>(0, None, image),
            Err(CurveError::StorageUnavailable)
        ));
        assert!(cache.parameters.is_empty());
        let mapped = cache.parameter(&cut, &circle, &reflection).unwrap();
        let Cut::Mapped(data) = mapped else {
            panic!("the visit must keep its map")
        };
        let reflected = BezierAlgebraicCuspSemicircleSelectedFiberContact2 { data };
        assert_eq!(reflected.tangent_cross_sign(), RealSign::Negative);
        assert_eq!(
            decided_ok(
                reflected
                    .other_parameter()
                    .order_to_real(&r!(1 / 2), &policy)
            ),
            std::cmp::Ordering::Equal
        );
        for (axis, value) in [(Axis2::X, r!(1 / 2)), (Axis2::Y, r!(0))] {
            assert_eq!(
                decided_ok(reflected.point_coordinate_order_to_real(axis, &value, &policy)),
                std::cmp::Ordering::Equal
            );
        }
    }
}
