//! Exact source charts and their consumers in intersection, subdivision, corner editing and region operations.

use super::*;
use crate::{CurveCertainty, PolynomialSplineCurve2};

/// Embed a rational fixture coordinate exactly. All denominators in this module are
/// nonzero.
fn q(numerator: i32, denominator: i32) -> Real {
    (Real::from(numerator) / Real::from(denominator)).unwrap()
}

/// Construct a Cartesian fixture point from two exact integers.
fn p(x: i32, y: i32) -> Point2 {
    Point2::from_values(x, y)
}

/// Build three ordered degree-nine selected-fiber parameters, including a scaled lower cut.
/// Verify that ordinary Bézier-parameter promotion is undecided for each original fiber.
fn selected_parameters(policy: &CurveContext) -> [CurveParameter2; 3] {
    let mut parameters =
        [(q(1, 2), 32_768), (q(1, 4), 1_024), (q(1, 3), 64)].map(|(constant, scale)| {
            let selected = crate::bezier_offset::degree_nine_selected_fiber_parameter_for_test(
                constant, scale, policy,
            );
            assert!(matches!(
                selected.promoted_bezier_parameter(policy).unwrap(),
                Classification::Uncertain(_)
            ));
            CurveParameter2::from_selected_fiber(selected)
        });
    parameters[0] = decided(
        parameters[0]
            .affine_image_unbounded(&q(1, 2), &Real::zero(), policy)
            .unwrap(),
        CurveFamily2::RationalBezier,
    )
    .unwrap();
    parameters
}

/// Require certified point coincidence under the active policy, including for endpoints
/// with no scalar coordinate view.
fn assert_same(actual: &CurvePoint2, expected: &CurvePoint2, policy: &CurveContext) {
    let equality = actual.coincides_with_with_policy(expected, policy);
    assert_eq!(equality.certainty, CurveCertainty::Certified);
    assert_eq!(equality.value, Classification::Decided(true));
}

/// One midpoint supplied twice makes two pieces. Refuse its first
/// insertion and the completed piece table separately, then check the
/// shared endpoint and traversal on the same input after each retry.
#[test]
fn subdivision_retries_cut_and_piece_storage() {
    let line = Curve2::try_from(crate::LineSeg2::try_new(p(0, 0), p(2, 0)).unwrap()).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let split = || line.split_at_parameters([q(1, 2).into(), q(1, 2).into()], &policy);
        for slots in [1, 2] {
            let refused = crate::storage::with_refused_workspace(slots, 0, split);
            assert!(matches!(refused, Err(ExactCurveError::Blocked(b))
                if b.operation() == CurveOperation2::Subdivision && b.family() == Some(line.family())
                && b.reason() == UncertaintyReason::StorageUnavailable));
            let pieces = split().unwrap();
            let [(_, first), (_, second)] = pieces.as_slice() else {
                panic!("one distinct interior cut")
            };
            assert_eq!(first.start(), line.start());
            assert_eq!(first.end(), CurvePoint2::from(p(1, 0)));
            assert_eq!(second.start(), first.end());
            assert_eq!(second.end(), line.end());
        }
    }
}

/// Publish native spans from the middle three quarters of eight authored curves in both
/// traversals. Check point evaluation, local-to-root parameters and continued subdivision
/// after publication, and release the former curve owner.
#[test]
fn native_span_publication_preserves_geometry_and_parameter_lineage() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for original in authored_sources(&policy) {
            for reversed in [false, true] {
                let domain = original.native_parameter_domain().unwrap();
                let parameter =
                    |unit: Real| domain.start() + (domain.end() - domain.start()) * unit;
                let source = original
                    .subcurve_with_policy(
                        parameter(q(1, 8)).into(),
                        parameter(q(7, 8)).into(),
                        &policy,
                    )
                    .unwrap()
                    .value;
                let source = if reversed {
                    source.reversed_with_policy(&policy).unwrap().value
                } else {
                    source
                };
                let owner = Shared::clone(&source.data);
                let source_lineage = source.data.lineage.as_ref().unwrap();
                let spans = source.native_bezier_fragments_with_policy(&policy).unwrap();
                assert_eq!(spans.certainty, CurveCertainty::Certified);
                let prepared = source
                    .source_spans(&policy, CurveOperation2::Subdivision)
                    .unwrap();
                assert_eq!(prepared.len(), spans.value.len());
                let mut published = Vec::new();
                for (span, prepared) in spans.value.iter().cloned().zip(prepared.iter()) {
                    let prepared_curve =
                        prepared.curve(crate::CurveOperation2::Evaluation).unwrap();
                    assert!(Shared::ptr_eq(
                        &prepared_curve.data.lineage.as_ref().unwrap().root,
                        &source_lineage.root,
                    ));
                    let (start, end) = span.parameter_range();
                    let (start, end) = (start.clone(), end.clone());
                    let curve = span.into_curve().unwrap();
                    assert!(Shared::ptr_eq(
                        &curve.data.lineage.as_ref().unwrap().root,
                        &source_lineage.root
                    ));
                    assert_eq!(
                        curve.parameter_domain().scalar_endpoints(),
                        Some((&Real::zero(), &Real::one()))
                    );
                    for unit in [Real::zero(), q(1, 4), q(1, 2), q(3, 4), Real::one()] {
                        let parameter = &start + (&end - &start) * &unit;
                        assert_eq!(
                            prepared_curve.lineage_parameter_at(&unit).unwrap(),
                            source.lineage_parameter_at(&parameter).unwrap()
                        );
                        assert_eq!(
                            curve.lineage_parameter_at(&unit).unwrap(),
                            source.lineage_parameter_at(&parameter).unwrap()
                        );
                        assert_same(
                            &curve
                                .point_at_with_policy(&unit.into(), &policy)
                                .unwrap()
                                .value,
                            &source
                                .point_at_with_policy(&parameter.into(), &policy)
                                .unwrap()
                                .value,
                            &policy,
                        );
                    }
                    let middle = curve
                        .subcurve_with_policy(q(1, 4).into(), q(3, 4).into(), &policy)
                        .unwrap()
                        .value;
                    assert!(Shared::ptr_eq(
                        &middle.data.lineage.as_ref().unwrap().root,
                        &source_lineage.root
                    ));
                    assert_same(
                        &middle
                            .point_at_with_policy(&q(1, 2).into(), &policy)
                            .unwrap()
                            .value,
                        &curve
                            .point_at_with_policy(&q(1, 2).into(), &policy)
                            .unwrap()
                            .value,
                        &policy,
                    );
                    published.push(curve);
                }
                drop(source);
                drop(
                    Shared::try_unwrap(owner)
                        .expect("span publication must not retain its former curve owner"),
                );
                assert!(!published.is_empty());
            }
        }
    }
}

/// Native span publication and reversal must retain the authored expressions of both end
/// knots and their common seam, even when the knots belong to different quadratic fields.
#[test]
fn published_spline_span_lineage_keeps_each_radical_knot() {
    let knots = [2, 3, 5].map(|n| Real::from(n).sqrt().unwrap());
    let [a, b, c] = &knots;
    let source = Curve2::try_from(
        NurbsCurve2::try_new(
            1,
            vec![p(0, 0), p(1, 0), p(1, 1)],
            vec![Real::one(); 3],
            vec![a.clone(), a.clone(), b.clone(), c.clone(), c.clone()],
        )
        .unwrap(),
    )
    .unwrap();
    let spans = source.native_bezier_fragments().unwrap();
    assert_eq!(spans.len(), 2);
    for (span, ends) in spans.iter().zip(knots.windows(2)) {
        assert_eq!(span.parameter_range(), (&ends[0], &ends[1]));
        let curve = span.clone().into_curve().unwrap();
        for (oriented, lo, hi) in [
            (curve.clone(), &ends[0], &ends[1]),
            (curve.reversed().unwrap(), &ends[1], &ends[0]),
        ] {
            assert_eq!(&oriented.lineage_parameter_at(&Real::zero()).unwrap(), lo);
            assert_eq!(&oriented.lineage_parameter_at(&Real::one()).unwrap(), hi);
            let republished = oriented.native_bezier_fragments().unwrap()[0]
                .clone()
                .into_curve()
                .unwrap();
            assert_eq!(
                &republished.lineage_parameter_at(&Real::zero()).unwrap(),
                lo
            );
            assert_eq!(&republished.lineage_parameter_at(&Real::one()).unwrap(), hi);
        }
    }
}

/// Separate translated parabolas with overlapping boxes. Equivalent composed maps must
/// retain the shared image, both endpoint inclusions and the local parameter correspondence
/// after clipping.
#[test]
fn transformed_parameter_lineage_does_not_certify_unrelated_curve_overlap() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = Curve2::try_from(QuadraticBezier2::new(p(0, 0), p(1, 1), p(2, 0))).unwrap();
        let restricted = source
            .subcurve_with_policy(q(1, 8).into(), q(7, 8).into(), &policy)
            .unwrap()
            .value;
        let translation = Similarity2::try_from_real_affine(
            Real::one(),
            Real::zero(),
            Real::zero(),
            Real::one(),
            Real::zero(),
            q(1, 10),
        )
        .unwrap();
        let translated = restricted
            .transform_similarity_with_policy(&translation, &policy)
            .unwrap()
            .value;
        // Both are graphs over the same x interval, separated everywhere
        // by exactly 1/10. Their bounding boxes overlap.
        let intersections = restricted
            .intersect_curve_with_policy(&translated, &policy)
            .unwrap();
        assert_eq!(intersections.certainty, CurveCertainty::Certified);
        assert!(intersections.value.blockers().is_empty());
        assert!(intersections.value.contacts().is_empty());
        assert!(
            intersections.value.overlaps().is_empty(),
            "a shared parameter source is not a shared geometric image"
        );

        let half_translation = Similarity2::try_from_real_affine(
            Real::one(),
            Real::zero(),
            Real::zero(),
            Real::one(),
            Real::zero(),
            q(1, 20),
        )
        .unwrap();
        let composed = restricted
            .transform_similarity_with_policy(&half_translation, &policy)
            .unwrap()
            .value
            .transform_similarity_with_policy(&half_translation, &policy)
            .unwrap()
            .value;
        let rotation = Similarity2::try_from_real_affine(
            Real::zero(),
            -Real::one(),
            Real::one(),
            Real::zero(),
            Real::zero(),
            Real::zero(),
        )
        .unwrap();
        let rotated = translated
            .transform_similarity_with_policy(&rotation, &policy)
            .unwrap()
            .value;
        let direct = restricted
            .transform_similarity_with_policy(&translation.then(&rotation), &policy)
            .unwrap()
            .value;
        for (first, second) in [(&translated, &composed), (&rotated, &direct)] {
            assert!(first.shares_certified_parameter_lineage(second));
            let span = first
                .native_bezier_fragments_with_policy(&policy)
                .unwrap()
                .value[0]
                .clone()
                .into_curve()
                .unwrap();
            assert!(span.shares_certified_parameter_lineage(second));
            for reversed in [false, true] {
                let other = if reversed {
                    second.reversed_with_policy(&policy).unwrap().value
                } else {
                    second.clone()
                };
                let overlap = span.intersect_curve_with_policy(&other, &policy).unwrap();
                assert_eq!(overlap.certainty, CurveCertainty::Certified);
                assert!(overlap.value.blockers().is_empty());
                let [component] = overlap.value.overlaps() else {
                    panic!("expected one overlap covering both transformed spans");
                };
                let orientation = if reversed {
                    crate::CurveOverlapOrientation2::Reversed
                } else {
                    crate::CurveOverlapOrientation2::Same
                };
                assert_eq!(component.orientation(), orientation);
                assert!(component.includes_start() && component.includes_end());
                let clipped = component
                    .restrict(
                        [q(1, 8).into(), q(3, 4).into()],
                        [q(1, 8).into(), q(1, 2).into()],
                    )
                    .unwrap()
                    .unwrap();
                let (first, second) = if reversed {
                    ([q(1, 2), q(3, 4)], [q(1, 2), q(1, 4)])
                } else {
                    ([q(1, 8), q(1, 2)], [q(1, 8), q(1, 2)])
                };
                assert_eq!(
                    clipped.first_range().scalar_endpoints(),
                    Some((&first[0], &first[1]))
                );
                assert_eq!(
                    clipped.second_range().scalar_endpoints(),
                    Some((&second[0], &second[1]))
                );
                assert_eq!(clipped.orientation(), orientation);
                assert!(clipped.includes_start() && clipped.includes_end());
            }
        }
    }
}

/// Build a line, a clockwise major arc, four Bézier families and two quadratic splines on
/// knots from three to seven.
fn authored_sources(policy: &CurveContext) -> [Curve2; 8] {
    let controls = vec![p(0, 0), p(0, 1), p(1, 2), p(3, 3)];
    let knots = [3, 3, 3, 5, 7, 7, 7]
        .into_iter()
        .map(Real::from)
        .collect::<Vec<_>>();
    [
        Curve2::try_from(LineSeg2::try_new(p(0, 0), p(4, 0)).unwrap()).unwrap(),
        Curve2::try_from(CircularArc2::try_from_center(p(1, 0), p(0, 1), p(0, 0), true).unwrap())
            .unwrap(),
        Curve2::try_from(QuadraticBezier2::new(p(0, 0), p(1, 1), p(2, 0))).unwrap(),
        Curve2::try_from(CubicBezier2::new(p(0, 0), p(1, 1), p(2, -1), p(3, 0))).unwrap(),
        Curve2::try_from(
            RationalQuadraticBezier2::try_new(
                p(0, 0),
                p(1, 1),
                p(2, 0),
                Real::one(),
                Real::from(2),
                Real::one(),
            )
            .unwrap(),
        )
        .unwrap(),
        Curve2::try_from(
            RationalBezier2::try_new(
                vec![p(0, 0), p(1, 1), p(2, 2), p(3, 1), p(4, 0)],
                vec![
                    Real::one(),
                    Real::from(2),
                    Real::from(3),
                    Real::from(2),
                    Real::one(),
                ],
            )
            .unwrap(),
        )
        .unwrap(),
        Curve2::try_from(
            PolynomialSplineCurve2::try_new_with_policy(2, controls.clone(), knots.clone(), policy)
                .unwrap()
                .value,
        )
        .unwrap(),
        Curve2::try_from(
            NurbsCurve2::try_new_with_policy(
                2,
                controls,
                vec![Real::one(), Real::from(2), Real::from(3), Real::one()],
                knots,
                policy,
            )
            .unwrap()
            .value,
        )
        .unwrap(),
    ]
}

/// Cut all eight authored families at selected parameters. Check endpoint sharing, span
/// evaluation and the original chart after reversal, another split and a similarity.
#[test]
fn selected_subdivision_keeps_all_authored_families_and_flat_source_charts() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let unit_parameters = selected_parameters(&policy);
        let sources = authored_sources(&policy);
        for source in sources {
            let domain = source.native_parameter_domain().unwrap();
            let [start, probe, end] = unit_parameters.clone().map(|parameter| {
                decided(
                    parameter
                        .affine_image_unbounded(
                            &(domain.end() - domain.start()),
                            domain.start(),
                            &policy,
                        )
                        .unwrap(),
                    source.family(),
                )
                .unwrap()
            });
            let restricted = source
                .subcurve_with_policy(start.clone(), end.clone(), &policy)
                .unwrap();
            assert_eq!(restricted.certainty, CurveCertainty::Certified);
            let restricted = restricted.value;
            assert_eq!(restricted.family(), source.family());
            assert_eq!(restricted.parameter_domain().start(), &start);
            assert_eq!(restricted.parameter_domain().end(), &end);
            assert!(Shared::ptr_eq(
                &restricted.source_range().unwrap().source.data,
                &source.data
            ));
            let expected = source.point_at_with_policy(&probe, &policy).unwrap().value;
            for reversed in [false, true] {
                let restricted = if reversed {
                    restricted.reversed_with_policy(&policy).unwrap().value
                } else {
                    restricted.clone()
                };
                assert_same(
                    &restricted
                        .point_at_with_policy(&probe, &policy)
                        .unwrap()
                        .value,
                    &expected,
                    &policy,
                );
                let (first, second) = restricted
                    .split_at_with_policy(probe.clone(), &policy)
                    .unwrap()
                    .value;
                assert_same(&first.start(), &restricted.start(), &policy);
                assert_same(&first.end(), &expected, &policy);
                assert_same(&second.start(), &expected, &policy);
                assert_same(&second.end(), &restricted.end(), &policy);
                for part in [&first, &second] {
                    assert!(Shared::ptr_eq(
                        &part.source_range().unwrap().source.data,
                        &source.data
                    ));
                    assert!(part.source_range().unwrap().source.source_range().is_none());
                }
                let repeated = restricted
                    .subcurve_with_policy(start.clone(), probe.clone(), &policy)
                    .unwrap()
                    .value;
                assert!(
                    repeated.source_range().unwrap().endpoints[0]
                        .shares_storage(&restricted.source_range().unwrap().endpoints[0])
                );
                let spans = restricted
                    .restricted_source_spans(&policy, CurveOperation2::Subdivision)
                    .unwrap()
                    .unwrap();
                if source.family() == CurveFamily2::CircularArc {
                    assert_eq!(
                        spans.len(),
                        3,
                        "the complete major-arc chart cover survives"
                    );
                }
                if matches!(
                    source.family(),
                    CurveFamily2::PolynomialBSpline | CurveFamily2::Nurbs
                ) {
                    assert_eq!(spans.len(), 2, "both authored spline spans survive");
                }
                for span in spans {
                    let curve = Curve2::from_retained_fragment(span.fragment.clone()).unwrap();
                    let local = decided(
                        curve
                            .parameter_domain()
                            .start()
                            .strict_scalar_between_ordered(curve.parameter_domain().end(), &policy)
                            .unwrap(),
                        source.family(),
                    )
                    .unwrap();
                    let (scale, offset) = span.source_affine();
                    let authored = scale * &local + offset;
                    let actual = curve
                        .point_at_with_policy(&local.into(), &policy)
                        .unwrap()
                        .value;
                    let expected = source
                        .point_at_with_policy(&authored.into(), &policy)
                        .unwrap()
                        .value;
                    assert_same(&actual, &expected, &policy);
                    if let BezierSplitFragment2::SelectedFiber(fragment) = &span.fragment {
                        let root =
                            Curve2::try_from(fragment.rational_curve().unwrap().clone()).unwrap();
                        let points = if fragment.is_reversed() {
                            [fragment.end_point(), fragment.start_point()]
                        } else {
                            [fragment.start_point(), fragment.end_point()]
                        };
                        for (parameter, point) in [fragment.range().start(), fragment.range().end()]
                            .into_iter()
                            .zip(points)
                        {
                            assert_same(
                                &root.point_at_with_policy(parameter, &policy).unwrap().value,
                                point,
                                &policy,
                            );
                        }
                    }
                }
                restricted.bounds().unwrap();
                let transform = Similarity2::try_from_real_affine(
                    Real::zero(),
                    Real::from(-2),
                    Real::from(2),
                    Real::zero(),
                    Real::from(3),
                    Real::from(-1),
                )
                .unwrap();
                let transformed = restricted
                    .transform_similarity_with_policy(&transform, &policy)
                    .unwrap()
                    .value;
                assert_eq!(
                    transformed.parameter_domain(),
                    restricted.parameter_domain()
                );
                assert_eq!(transformed.family(), source.family());
                let expected = CurvePoint2::from(
                    crate::BezierSimilarityPoint2::new(expected.clone(), transform, &policy)
                        .unwrap(),
                );
                assert_same(
                    &transformed
                        .point_at_with_policy(&probe, &policy)
                        .unwrap()
                        .value,
                    &expected,
                    &policy,
                );
                let translated = transformed
                    .transform_similarity_with_policy(
                        &Similarity2::try_from_real_affine(
                            Real::one(),
                            Real::zero(),
                            Real::zero(),
                            Real::one(),
                            Real::from(100),
                            Real::zero(),
                        )
                        .unwrap(),
                        &policy,
                    )
                    .unwrap()
                    .value;
                assert_eq!(
                    translated
                        .point_at_with_policy(&probe, &policy)
                        .unwrap()
                        .value
                        .coincides_with_with_policy(&expected, &policy)
                        .value,
                    Classification::Decided(false)
                );
            }
        }
    }
}

/// Split the selected interval of a quadratic normal parallel and verify both children
/// retain its exact defining parallel in either traversal.
#[test]
fn selected_analytic_subdivision_reuses_the_original_parallel() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let parallel = QuadraticBezier2::new(p(0, 0), p(1, 0), p(2, 2))
            .parallel_left(q(1, 8))
            .unwrap();
        let original = decided(
            crate::BezierParallelFragment2::try_new(
                parallel.clone(),
                BezierParameterRange2::new_validated(
                    BezierParameter2::Exact(Real::zero()),
                    BezierParameter2::Exact(Real::one()),
                ),
                &policy,
            )
            .unwrap(),
            CurveFamily2::AnalyticParallel,
        )
        .unwrap();
        let [start, probe, end] = selected_parameters(&policy);
        for reversed in [false, true] {
            let source = Curve2::from_retained_fragment(BezierSplitFragment2::AnalyticParallel(
                if reversed {
                    original.reversed()
                } else {
                    original.clone()
                },
            ))
            .unwrap();
            let restricted = source
                .subcurve_with_policy(start.clone(), end.clone(), &policy)
                .unwrap()
                .value;
            let expected = source.point_at_with_policy(&probe, &policy).unwrap().value;
            let (first, second) = restricted
                .split_at_with_policy(probe.clone(), &policy)
                .unwrap()
                .value;
            assert_same(&first.end(), &expected, &policy);
            assert_same(&second.start(), &expected, &policy);
            for part in [first, second] {
                let Some(BezierSplitFragment2::SelectedFiber(fragment)) = part.retained_fragment()
                else {
                    panic!("analytic restrictions keep common selected parameters");
                };
                assert_eq!(fragment.analytic_parallel(), Some(&parallel));
            }
        }
    }
}

/// Split polynomial and rational splines at a full-multiplicity knot. Verify the adjacent
/// one-sided values and reject a closed path whose boundary crosses that jump.
#[test]
fn selected_spline_subdivision_preserves_jumps_and_one_sided_cuts() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let controls = vec![p(0, 0), p(1, 1), p(2, 0), p(10, 0), p(11, 1), p(12, 0)];
        let knots = [-2, -1, 0, 1, 1, 1, 2, 3, 4]
            .into_iter()
            .map(Real::from)
            .collect::<Vec<_>>();
        let polynomial = PolynomialSplineCurve2::try_new_with_policy(
            2,
            controls.clone(),
            knots.clone(),
            &policy,
        )
        .unwrap()
        .value;
        let rational = NurbsCurve2::try_new_with_policy(
            2,
            controls,
            [1, 2, 3, 5, 7, 11].into_iter().map(Real::from).collect(),
            knots,
            &policy,
        )
        .unwrap()
        .value;
        let [start, _, end] = selected_parameters(&policy).map(|parameter| {
            decided(
                parameter
                    .affine_image_unbounded(&Real::from(2), &Real::zero(), &policy)
                    .unwrap(),
                CurveFamily2::Nurbs,
            )
            .unwrap()
        });
        for source in [
            Curve2::try_from(polynomial).unwrap(),
            Curve2::try_from(rational).unwrap(),
        ] {
            let restricted = source
                .subcurve_with_policy(start.clone(), end.clone(), &policy)
                .unwrap()
                .value;
            let left = source
                .point_at_side_with_policy(&Real::one().into(), CurveParameterSide2::Left, &policy)
                .unwrap()
                .value;
            let right = source
                .point_at_side_with_policy(&Real::one().into(), CurveParameterSide2::Right, &policy)
                .unwrap()
                .value;
            assert_eq!(
                left.coincides_with_with_policy(&right, &policy).value,
                Classification::Decided(false)
            );
            for reversed in [false, true] {
                let restricted = if reversed {
                    restricted.reversed_with_policy(&policy).unwrap().value
                } else {
                    restricted.clone()
                };
                assert!(
                    matches!(restricted.point_at_with_policy(&Real::one().into(), &policy),
                    Err(ExactCurveError::Blocked(blocker)) if blocker.reason() == UncertaintyReason::Boundary)
                );
                let (first, second) = restricted
                    .split_at_with_policy(Real::one().into(), &policy)
                    .unwrap()
                    .value;
                assert_same(&first.end(), if reversed { &right } else { &left }, &policy);
                assert_same(
                    &second.start(),
                    if reversed { &left } else { &right },
                    &policy,
                );
                for part in [&first, &second] {
                    assert_eq!(
                        part.restricted_source_spans(&policy, CurveOperation2::Subdivision)
                            .unwrap()
                            .unwrap()
                            .len(),
                        1
                    );
                }
                // Both endpoints are selected, but their x envelopes lie
                // on opposite sides of the jump, certifying distinctness.
                let closing = decided(
                    crate::BezierAlgebraicChord2::try_new_from_certified_distinct_endpoints(
                        restricted.end(),
                        restricted.start(),
                        &policy,
                    )
                    .unwrap(),
                    CurveFamily2::Line,
                )
                .unwrap();
                let path = CurvePath2::try_new(vec![
                    restricted,
                    Curve2::from_retained_fragment(BezierSplitFragment2::AlgebraicChord(closing))
                        .unwrap(),
                ])
                .unwrap();
                assert!(matches!(
                    path.boundary_loop_with_policy(&policy),
                    Err(ExactCurveError::Invalid {
                        cause: CurveError::DisconnectedCurvePath,
                        ..
                    })
                ));
            }
        }
    }
}

/// Chamfer or fillet a junction of selected line and quadratic ranges, then chamfer the
/// resulting path again and check each shared endpoint.
#[test]
fn selected_source_ranges_reenter_public_path_corner_operations() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let [start, _, end] = selected_parameters(&policy);
        let previous = Curve2::try_from(LineSeg2::try_new(p(-4, 0), p(0, 0)).unwrap())
            .unwrap()
            .subcurve_with_policy(start, Real::one().into(), &policy)
            .unwrap()
            .value;
        let next = Curve2::try_from(QuadraticBezier2::new(p(0, 0), p(0, 1), p(1, 2)))
            .unwrap()
            .subcurve_with_policy(Real::zero().into(), end, &policy)
            .unwrap()
            .value;
        let path = CurvePath2::try_new(vec![previous, next]).unwrap();
        for reversed in [false, true] {
            let path = if reversed {
                path.reversed_with_policy(&policy).unwrap().value
            } else {
                path.clone()
            };
            let chamfer = path
                .chamfer_vertex_by_setbacks_with_policy(
                    1,
                    Real::one(),
                    Real::one(),
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
                .unwrap();
            let fillet = path
                .fillet_vertex_with_policy(
                    1,
                    &crate::CurveFillet2::new(Real::one()),
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
                .unwrap();
            assert_eq!(chamfer.certainty, CurveCertainty::Certified);
            assert_eq!(fillet.certainty, CurveCertainty::Certified);
            let CurveCornerSolutions2::Unique(chamfer) = chamfer.value else {
                panic!("one exact chamfer");
            };
            let fillets = fillet.value.into_solutions();
            assert_eq!(fillets.len(), 1);
            for (operation, edited) in std::iter::once(chamfer).chain(fillets).enumerate() {
                assert_same(&edited.start(), &path.start(), &policy);
                assert_same(&edited.end(), &path.end(), &policy);
                for pair in edited.curves().windows(2) {
                    assert_same(&pair[0].end(), &pair[1].start(), &policy);
                }
                let again = edited
                    .chamfer_vertex_by_setbacks_with_policy(
                        1,
                        q(1, 64),
                        q(1, 64),
                        CurveCornerMode2::TrimOnly,
                        &policy,
                    )
                    .unwrap_or_else(|error| panic!("second chamfer after operation {operation}, reversed={reversed}, policy={policy:?}: {error:?}"));
                assert_eq!(again.certainty, CurveCertainty::Certified);
                let CurveCornerSolutions2::Unique(again) = again.value else {
                    panic!("the selected result supports another corner edit")
                };
                assert_same(&again.start(), &path.start(), &policy);
                assert_same(&again.end(), &path.end(), &policy);
                for pair in again.curves().windows(2) {
                    assert_same(&pair[0].end(), &pair[1].start(), &policy);
                }
            }
        }
    }
}

/// Recover both unit-chord solutions and the diameter contact on a selected major arc,
/// preserving the outer endpoints in either traversal.
#[test]
fn source_domain_chamfers_preserve_all_selected_major_arc_contacts() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let end = decided(
            selected_parameters(&policy)[0]
                .affine_image_unbounded(&q(1, 64), &q(63, 64), &policy)
                .unwrap(),
            CurveFamily2::CircularArc,
        )
        .unwrap();
        let arc = Curve2::try_from(
            CircularArc2::try_from_center(p(1, 0), Point2::new(q(3, 5), q(4, 5)), p(0, 0), true)
                .unwrap(),
        )
        .unwrap()
        .subcurve_with_policy(Real::zero().into(), end, &policy)
        .unwrap()
        .value;
        let path = CurvePath2::try_new(vec![
            Curve2::try_from(LineSeg2::try_new(p(1, -2), p(1, 0)).unwrap()).unwrap(),
            arc,
        ])
        .unwrap();
        for reversed in [false, true] {
            let path = if reversed {
                path.reversed_with_policy(&policy).unwrap().value
            } else {
                path.clone()
            };
            for setback in [1, 2] {
                let setbacks = if reversed { [setback, 1] } else { [1, setback] };
                let outcome = path
                    .chamfer_vertex_by_setbacks_with_policy(
                        1,
                        Real::from(setbacks[0]),
                        Real::from(setbacks[1]),
                        CurveCornerMode2::TrimOnly,
                        &policy,
                    )
                    .unwrap();
                assert_eq!(outcome.certainty, CurveCertainty::Certified);
                let candidates = match outcome.value {
                    CurveCornerSolutions2::Unique(candidate) => vec![candidate],
                    CurveCornerSolutions2::Multiple(candidates) => candidates,
                    CurveCornerSolutions2::NoSolution(reason) => {
                        panic!("lost selected major-arc contacts: {reason:?}")
                    }
                };
                assert_eq!(candidates.len(), if setback == 1 { 2 } else { 1 });
                let expected = if setback == 2 {
                    vec![p(-1, 0)]
                } else {
                    let y = (Real::from(3).sqrt().unwrap() / Real::from(2)).unwrap();
                    vec![Point2::new(q(1, 2), y.clone()), Point2::new(q(1, 2), -y)]
                };
                for candidate in &candidates {
                    assert_same(&candidate.start(), &path.start(), &policy);
                    assert_same(&candidate.end(), &path.end(), &policy);
                    for pair in candidate.curves().windows(2) {
                        assert_same(&pair[0].end(), &pair[1].start(), &policy);
                    }
                }
                for point in expected {
                    assert!(
                        candidates.iter().any(|candidate| {
                            candidate.curves().windows(2).any(|pair| {
                                pair[0].end().same_point(&point.clone().into(), &policy)
                                    == Classification::Decided(true)
                            })
                        }),
                        "missing {point:?}, reversed={reversed}, policy={policy:?}"
                    );
                }
            }
        }
    }
}

/// Match the oriented pairs of chamfer endpoints on a native circle and its selected trim,
/// requiring a single owner for each pair.
#[test]
fn source_domain_circle_extensions_do_not_republish_authored_chamfer_contacts() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = Curve2::try_from(
            CircularArc2::try_from_center(p(1, 0), Point2::new(q(3, 5), q(4, 5)), p(0, 0), true)
                .unwrap(),
        )
        .unwrap();
        let end = decided(
            selected_parameters(&policy)[0]
                .affine_image_unbounded(&q(1, 64), &q(63, 64), &policy)
                .unwrap(),
            source.family(),
        )
        .unwrap();
        let selected = source
            .subcurve_with_policy(Real::zero().into(), end, &policy)
            .unwrap()
            .value;
        for reversed in [false, true] {
            let solve = |arc: Curve2| {
                let path = CurvePath2::try_new(vec![
                    Curve2::try_from(LineSeg2::try_new(p(1, -2), p(1, 0)).unwrap()).unwrap(),
                    arc,
                ])
                .unwrap();
                let path = if reversed {
                    path.reversed_with_policy(&policy).unwrap().value
                } else {
                    path
                };
                let outcome = path
                    .chamfer_vertex_by_setbacks_with_policy(
                        1,
                        Real::one(),
                        Real::one(),
                        CurveCornerMode2::TrimOrExtend,
                        &policy,
                    )
                    .unwrap();
                assert_eq!(outcome.certainty, CurveCertainty::Certified);
                let candidates = match outcome.value {
                    CurveCornerSolutions2::Unique(candidate) => vec![candidate],
                    CurveCornerSolutions2::Multiple(candidates) => candidates,
                    CurveCornerSolutions2::NoSolution(reason) => {
                        panic!("the authored circular contacts were lost: {reason:?}")
                    }
                };
                candidates
                    .into_iter()
                    .map(|candidate| {
                        assert_same(&candidate.start(), &path.start(), &policy);
                        assert_same(&candidate.end(), &path.end(), &policy);
                        for pair in candidate.curves().windows(2) {
                            assert_same(&pair[0].end(), &pair[1].start(), &policy);
                        }
                        let index = if reversed {
                            candidate.curves().len() - 2
                        } else {
                            1
                        };
                        let chamfer = &candidate.curves()[index];
                        [chamfer.start(), chamfer.end()]
                    })
                    .collect::<Vec<_>>()
            };
            let direct = solve(source.clone());
            let retained = solve(selected.clone());
            assert_eq!(
                retained.len(),
                direct.len(),
                "reversed={reversed}, policy={policy:?}"
            );
            for expected in &direct {
                assert_eq!(
                    retained
                        .iter()
                        .filter(|actual| {
                            actual.iter().zip(expected).all(|(actual, expected)| {
                                actual.same_point(expected, &policy)
                                    == Classification::Decided(true)
                            })
                        })
                        .count(),
                    1,
                    "each authored circle contact must have one owner",
                );
            }
        }
    }
}

/// Distinguish a closed circular spline endpoint from a point newly exposed to extension
/// after trimming, including the reversed path.
#[test]
fn circular_spline_extensions_preserve_complements_and_closed_endpoint_ownership() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let weight = q(1, 2).sqrt().unwrap();
        let source = Curve2::try_from(
            NurbsCurve2::try_new_with_policy(
                2,
                vec![
                    p(1, 0),
                    p(1, -1),
                    p(0, -1),
                    p(-1, -1),
                    p(-1, 0),
                    p(-1, 1),
                    p(0, 1),
                ],
                vec![
                    Real::one(),
                    weight.clone(),
                    Real::one(),
                    weight.clone(),
                    Real::one(),
                    weight,
                    Real::one(),
                ],
                [0, 0, 0, 1, 1, 2, 2, 3, 3, 3]
                    .into_iter()
                    .map(Real::from)
                    .collect(),
                &policy,
            )
            .unwrap()
            .value,
        )
        .unwrap();
        let end = decided(
            selected_parameters(&policy)[0]
                .affine_image_unbounded(&q(3, 64), &q(189, 64), &policy)
                .unwrap(),
            source.family(),
        )
        .unwrap();
        let selected_source = source
            .subcurve_with_policy(Real::zero().into(), end, &policy)
            .unwrap()
            .value;
        for selected in [false, true] {
            for reversed in [false, true] {
                let path = CurvePath2::try_new(vec![
                    Curve2::try_from(LineSeg2::try_new(p(1, -2), p(1, 0)).unwrap()).unwrap(),
                    if selected {
                        selected_source.clone()
                    } else {
                        source.clone()
                    },
                ])
                .unwrap();
                let path = if reversed {
                    path.reversed_with_policy(&policy).unwrap().value
                } else {
                    path
                };
                for endpoint_contact in [false, true] {
                    let arc_setback = if endpoint_contact {
                        Real::from(2).sqrt().unwrap()
                    } else {
                        Real::one()
                    };
                    let setbacks = if reversed {
                        [arc_setback, Real::one()]
                    } else {
                        [Real::one(), arc_setback]
                    };
                    let [first_setback, second_setback] = setbacks;
                    let outcome = path.chamfer_vertex_by_setbacks_with_policy(
                        1, first_setback, second_setback, CurveCornerMode2::TrimOrExtend, &policy,
                    ).unwrap_or_else(|error| panic!("selected={selected}, reversed={reversed}, endpoint_contact={endpoint_contact}: {error:?}"));
                    assert_eq!(outcome.certainty, CurveCertainty::Certified);
                    let candidates = match outcome.value {
                        CurveCornerSolutions2::Unique(candidate) => vec![candidate],
                        CurveCornerSolutions2::Multiple(candidates) => candidates,
                        CurveCornerSolutions2::NoSolution(reason) => {
                            panic!("circular spline contacts were lost: {reason:?}")
                        }
                    };
                    // North is the untrimmed spline's far endpoint. It
                    // becomes a valid complementary extension only after
                    // the selected trim removes it from the authored set.
                    assert_eq!(
                        candidates.len(),
                        if endpoint_contact && !selected { 2 } else { 4 }
                    );
                    let y = (Real::from(3).sqrt().unwrap() / Real::from(2)).unwrap();
                    let expected = if endpoint_contact {
                        [p(0, -1), p(0, 1)]
                    } else {
                        [Point2::new(q(1, 2), -&y), Point2::new(q(1, 2), y)]
                    };
                    let contacts = candidates
                        .into_iter()
                        .map(|candidate| {
                            assert_same(&candidate.start(), &path.start(), &policy);
                            assert_same(&candidate.end(), &path.end(), &policy);
                            for pair in candidate.curves().windows(2) {
                                assert_same(&pair[0].end(), &pair[1].start(), &policy);
                            }
                            let index = if reversed {
                                candidate.curves().len() - 2
                            } else {
                                1
                            };
                            if reversed {
                                candidate.curves()[index].start()
                            } else {
                                candidate.curves()[index].end()
                            }
                        })
                        .collect::<Vec<_>>();
                    for (index, point) in expected.into_iter().enumerate() {
                        let comparisons = contacts
                            .iter()
                            .map(|contact| contact.same_point(&point.clone().into(), &policy))
                            .collect::<Vec<_>>();
                        assert_eq!(
                            comparisons
                                .iter()
                                .filter(|result| **result == Classification::Decided(true))
                                .count(),
                            if index == 1 && endpoint_contact && !selected {
                                0
                            } else {
                                2
                            },
                            "selected={selected}, reversed={reversed}, endpoint_contact={endpoint_contact}, expected_index={index}, comparisons={comparisons:?}",
                        );
                    }
                }
            }
        }
    }
}

/// Locate the three finite radius-quarter contacts and the fourth extension contact on a
/// major arc or circular spline. A finite trim must remove the original corner.
#[test]
fn source_domain_fillets_preserve_all_selected_major_arc_contacts() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let native = Curve2::try_from(
            CircularArc2::try_from_center(p(1, 0), Point2::new(q(3, 5), q(4, 5)), p(0, 0), true)
                .unwrap(),
        )
        .unwrap();
        let weight = q(1, 2).sqrt().unwrap();
        let spline = Curve2::try_nurbs_with_policy(
            2,
            vec![
                p(1, 0),
                p(1, -1),
                p(0, -1),
                p(-1, -1),
                p(-1, 0),
                p(-1, 1),
                p(0, 1),
            ],
            vec![
                Real::one(),
                weight.clone(),
                Real::one(),
                weight.clone(),
                Real::one(),
                weight,
                Real::one(),
            ],
            [0, 0, 0, 1, 1, 2, 2, 3, 3, 3]
                .into_iter()
                .map(Real::from)
                .collect(),
            &policy,
        )
        .unwrap()
        .value;
        for source in [native, spline] {
            let source_end = source.parameter_domain().end().scalar().unwrap();
            let end = decided(
                selected_parameters(&policy)[0]
                    .affine_image_unbounded(
                        &(source_end * q(1, 64)),
                        &(source_end * q(63, 64)),
                        &policy,
                    )
                    .unwrap(),
                source.family(),
            )
            .unwrap();
            let selected_source = source
                .subcurve_with_policy(Real::zero().into(), end, &policy)
                .unwrap()
                .value;
            for selected in [false, true] {
                let arc = if selected {
                    selected_source.clone()
                } else {
                    source.clone()
                };
                let path = CurvePath2::try_new(vec![
                    Curve2::try_from(LineSeg2::try_new(p(-3, 0), p(1, 0)).unwrap()).unwrap(),
                    arc,
                ])
                .unwrap();
                for reversed in [false, true] {
                    let path = if reversed {
                        path.reversed_with_policy(&policy).unwrap().value
                    } else {
                        path.clone()
                    };
                    for mode in [CurveCornerMode2::TrimOnly, CurveCornerMode2::TrimOrExtend] {
                        let result = path.fillet_vertex_with_policy(1, &crate::CurveFillet2::new(q(1, 4)), mode, &policy)
                    .unwrap_or_else(|error| panic!("selected={selected}, reversed={reversed}, mode={mode:?}, policy={policy:?}: {error:?}"));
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
                        assert_eq!(
                            candidates.len(),
                            if mode == CurveCornerMode2::TrimOnly {
                                3
                            } else {
                                4
                            },
                            "selected={selected}, reversed={reversed}, mode={mode:?}, policy={policy:?}"
                        );
                        let inward = q(1, 2).sqrt().unwrap();
                        let outward = q(3, 2).sqrt().unwrap();
                        let finite_contacts = [
                            Point2::new(q(4, 3) * &inward, -q(1, 3)),
                            Point2::new(-q(4, 3) * &inward, -q(1, 3)),
                            Point2::new(-q(4, 5) * &outward, q(1, 5)),
                        ];
                        for expected in &finite_contacts {
                            assert!(
                                candidates.iter().any(|candidate| candidate
                                    .curves()
                                    .windows(2)
                                    .any(|pair| {
                                        pair[0].end().same_point(&expected.clone().into(), &policy)
                                            == Classification::Decided(true)
                                    })),
                                "missing exact arc contact {expected:?}: family={:?}, selected={selected}, reversed={reversed}, mode={mode:?}, policy={policy:?}",
                                source.family(),
                            );
                        }
                        for candidate in candidates {
                            assert_same(&candidate.start(), &path.start(), &policy);
                            assert_same(&candidate.end(), &path.end(), &policy);
                            for pair in candidate.curves().windows(2) {
                                assert_same(&pair[0].end(), &pair[1].start(), &policy);
                            }
                            let has_finite_contact = finite_contacts.iter().any(|expected| {
                                candidate.curves().windows(2).any(|pair| {
                                    pair[0].end().same_point(&expected.clone().into(), &policy)
                                        == Classification::Decided(true)
                                })
                            });
                            if has_finite_contact {
                                // A finite trim removes the authored corner. An
                                // incident-chart extension would retain it and
                                // traverse an extra circular sweep before the
                                // original source, despite finding the right point.
                                for curve in candidate.curves() {
                                    for endpoint in [curve.start(), curve.end()] {
                                        assert_eq!(
                                            endpoint.same_point(&p(1, 0).into(), &policy),
                                            Classification::Decided(false),
                                            "finite contact was extended: selected={selected}, reversed={reversed}, mode={mode:?}, policy={policy:?}"
                                        );
                                    }
                                }
                            } else {
                                assert_eq!(mode, CurveCornerMode2::TrimOrExtend);
                                let expected = Point2::new(q(4, 5) * &outward, q(1, 5));
                                assert!(candidate.curves().windows(2).any(|pair| {
                                    pair[0].end().same_point(&expected.clone().into(), &policy)
                                        == Classification::Decided(true)
                                }));
                            }
                        }
                    }
                }
            }
        }
    }
}

/// Recover radius-12/25 contacts between an affine Bézier and a circular spline, including
/// an extension contact across a pole of the incident chart.
#[test]
fn source_domain_fillets_continue_circular_splines_across_projective_infinity() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let native = Curve2::try_from(
            CircularArc2::try_from_center(p(1, 0), p(-1, 0), p(0, 0), false).unwrap(),
        )
        .unwrap();
        let weight = q(1, 2).sqrt().unwrap();
        let splines = [
            [2, 1, 1, 1, 2].into_iter().map(Real::from).collect(),
            vec![
                Real::one(),
                weight.clone(),
                Real::one(),
                weight,
                Real::one(),
            ],
        ]
        .map(|weights| {
            Curve2::try_nurbs_with_policy(
                2,
                vec![p(1, 0), p(1, 1), p(0, 1), p(-1, 1), p(-1, 0)],
                weights,
                [0, 0, 0, 1, 1, 2, 2, 2]
                    .into_iter()
                    .map(Real::from)
                    .collect(),
                &policy,
            )
            .unwrap()
            .value
        });
        // The unmarked affine Bezier enters the common parallel solver.
        // The southwest extension contact is beyond the incident circle
        // chart's affine infinity, but lies on its regular circular support.
        for circle in std::iter::once(native).chain(splines) {
            let family = circle.family();
            let path = CurvePath2::try_new(vec![
                Curve2::try_from(QuadraticBezier2::new(p(-3, 0), p(-1, 0), p(1, 0))).unwrap(),
                circle,
            ])
            .unwrap();
            for reversed in [false, true] {
                let path = if reversed {
                    path.reversed_with_policy(&policy).unwrap().value
                } else {
                    path.clone()
                };
                for mode in [CurveCornerMode2::TrimOnly, CurveCornerMode2::TrimOrExtend] {
                    let result = path
                        .fillet_vertex_with_policy(1, &crate::CurveFillet2::new(q(12, 25)), mode, &policy)
                        .unwrap_or_else(|error| panic!("family={family:?}, reversed={reversed}, mode={mode:?}, policy={policy:?}: {error:?}"));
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
                    let expected = [
                        Point2::new(q(5, 13), q(12, 13)),
                        Point2::new(-q(5, 13), q(12, 13)),
                        Point2::new(q(35, 37), -q(12, 37)),
                        Point2::new(-q(35, 37), -q(12, 37)),
                    ];
                    let count = if mode == CurveCornerMode2::TrimOnly {
                        2
                    } else {
                        4
                    };
                    assert_eq!(
                        candidates.len(),
                        count,
                        "family={family:?}, reversed={reversed}, mode={mode:?}, policy={policy:?}"
                    );
                    for point in &expected[..count] {
                        assert!(
                            candidates
                                .iter()
                                .any(|candidate| candidate.curves().windows(2).any(|pair| {
                                    pair[0].end().same_point(&point.clone().into(), &policy)
                                        == Classification::Decided(true)
                                })),
                            "missing circular contact: family={family:?}, reversed={reversed}, mode={mode:?}, policy={policy:?}"
                        );
                    }
                    for candidate in candidates {
                        assert_same(&candidate.start(), &path.start(), &policy);
                        assert_same(&candidate.end(), &path.end(), &policy);
                        for pair in candidate.curves().windows(2) {
                            assert_same(&pair[0].end(), &pair[1].start(), &policy);
                        }
                    }
                }
            }
        }
    }
}

/// Check the prescribed finite subset and all four extension contacts against exact points
/// on the unit circle, with and without a selected upper trim.
fn assert_selected_circular_chart_fillets(
    circle: Curve2,
    clockwise: bool,
    finite_contacts: usize,
    policy: &CurveContext,
) {
    for selected in [true, false] {
        let domain = circle.parameter_domain();
        let start = domain.start().scalar().unwrap();
        let span = domain.end().scalar().unwrap() - start;
        let end = decided(
            selected_parameters(policy)[0]
                .affine_image_unbounded(&(&span * q(1, 64)), &(start + &span * q(63, 64)), policy)
                .unwrap(),
            circle.family(),
        )
        .unwrap();
        let circle = if selected {
            circle
                .subcurve_with_policy(domain.start().clone(), end, policy)
                .unwrap()
                .value
        } else {
            circle.clone()
        };
        let path = CurvePath2::try_new(vec![
            Curve2::try_from(QuadraticBezier2::new(p(-3, 0), p(-1, 0), p(1, 0))).unwrap(),
            circle,
        ])
        .unwrap();
        for reversed in [false, true] {
            let path = if reversed {
                path.reversed_with_policy(policy).unwrap().value
            } else {
                path.clone()
            };
            for mode in [CurveCornerMode2::TrimOnly, CurveCornerMode2::TrimOrExtend] {
                let result = path
                .fillet_vertex_with_policy(1, &crate::CurveFillet2::new(q(12, 25)), mode, policy)
                .unwrap_or_else(|error| {
                    panic!(
                        "clockwise={clockwise}, reversed={reversed}, mode={mode:?}, policy={policy:?}: {error:?}"
                    )
                });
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
                let expected = if clockwise {
                    [
                        Point2::new(q(5, 13), -q(12, 13)),
                        Point2::new(-q(5, 13), -q(12, 13)),
                        Point2::new(-q(35, 37), q(12, 37)),
                        Point2::new(q(35, 37), q(12, 37)),
                    ]
                } else {
                    [
                        Point2::new(q(5, 13), q(12, 13)),
                        Point2::new(-q(5, 13), q(12, 13)),
                        Point2::new(q(35, 37), -q(12, 37)),
                        Point2::new(-q(35, 37), -q(12, 37)),
                    ]
                };
                let count = if mode == CurveCornerMode2::TrimOnly {
                    finite_contacts
                } else {
                    4
                };
                assert_eq!(
                    candidates.len(),
                    count,
                    "clockwise={clockwise}, reversed={reversed}, mode={mode:?}, policy={policy:?}"
                );
                for point in &expected[..count] {
                    assert!(candidates.iter().any(|candidate| {
                        candidate.curves().windows(2).any(|pair| {
                            pair[0].end().same_point(&point.clone().into(), policy)
                                == Classification::Decided(true)
                        })
                    }));
                }
                for candidate in candidates {
                    assert_same(&candidate.start(), &path.start(), policy);
                    assert_same(&candidate.end(), &path.end(), policy);
                    for pair in candidate.curves().windows(2) {
                        assert_same(&pair[0].end(), &pair[1].start(), policy);
                    }
                }
            }
        }
    }
}

/// Exercise clockwise and counterclockwise rational charts of a circle, including uniformly
/// negative weights, against the exact fillet contacts.
#[test]
fn selected_circular_chart_fillets_continue_across_projective_infinity() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let weight = q(1, 2).sqrt().unwrap();
        for (weights, clockwise) in [
            ([Real::from(2), Real::one(), Real::one()], false),
            ([Real::one(), weight, Real::one()], false),
            ([Real::from(-2), Real::from(-1), Real::from(-1)], false),
            ([Real::from(2), Real::from(-1), Real::one()], true),
        ] {
            let [first_weight, middle_weight, last_weight] = weights;
            let circle = Curve2::try_from(
                RationalQuadraticBezier2::try_new(
                    p(1, 0),
                    p(1, 1),
                    p(0, 1),
                    first_weight,
                    middle_weight,
                    last_weight,
                )
                .unwrap(),
            )
            .unwrap();
            assert_selected_circular_chart_fillets(
                circle,
                clockwise,
                if clockwise { 3 } else { 1 },
                &policy,
            );
        }
    }
}

/// Retain the left normal parallel of a scaled rational quadratic circle chart on its unit
/// parameter interval.
fn circular_parallel_chart(weights: [Real; 3], source_scale: i32, distance: i32) -> Curve2 {
    let [first_weight, middle_weight, last_weight] = weights;
    let source = RationalQuadraticBezier2::try_new(
        p(source_scale, 0),
        p(source_scale, source_scale),
        p(0, source_scale),
        first_weight,
        middle_weight,
        last_weight,
    )
    .unwrap();
    let parallel = crate::BezierParallel2::from_source(
        crate::BezierParallelSource2::Rational(crate::RationalBezier2::try_from(&source).unwrap()),
        Real::from(distance),
    )
    .unwrap();
    Curve2::from_retained_fragment(BezierSplitFragment2::AnalyticParallel(
        crate::BezierParallelFragment2::from_certified_range(
            parallel,
            BezierParameterRange2::from_exact(Real::zero(), Real::one()),
            false,
        ),
    ))
    .unwrap()
}

/// Check the same unit-circle fillet contacts on zero-distance, shrinking and normal-
/// reversing analytic parallels.
#[test]
fn selected_circular_parallel_charts_continue_across_projective_infinity() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let weight = q(1, 2).sqrt().unwrap();
        for (weights, clockwise) in [
            ([Real::from(2), Real::one(), Real::one()], false),
            ([Real::one(), weight, Real::one()], false),
            ([Real::from(-2), Real::from(-1), Real::from(-1)], false),
            ([Real::from(2), Real::from(-1), Real::one()], true),
        ] {
            // Each analytic construction has the same final unit circle
            // and parameterization as the direct fixture. The last case
            // crosses zero radius and preserves the resulting exact sheet.
            for (source_scale, distance) in [(1, 0), (2, 1), (-1, 2)] {
                let circle = circular_parallel_chart(
                    weights.clone(),
                    source_scale,
                    if clockwise { -distance } else { distance },
                );
                assert_selected_circular_chart_fillets(
                    circle,
                    clockwise,
                    if clockwise { 3 } else { 1 },
                    &policy,
                );
            }
        }
    }
}

/// Recover the radius-5/8 fillet of two parabola halves at abscissae ±3/8 in three
/// translated parameter charts.
#[test]
fn finite_parallel_pair_fillets_keep_exterior_source_domains() {
    // P(x)=(x,x^2). At radius 5/8 the two left normals at x=+-3/8
    // meet at (0,41/64). Both contacts are interior to the retained
    // halves, independently of where their source chart was authored.
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for shift in [0, 2, -3] {
            let shift = Real::from(shift);
            let end_x = Real::one() - &shift;
            let source = RationalBezier2::try_new(
                vec![
                    Point2::new(-&shift, &shift * &shift),
                    Point2::new(q(1, 2) - &shift, &shift * &shift - &shift),
                    Point2::new(end_x.clone(), &end_x * &end_x),
                ],
                vec![Real::one(); 3],
            )
            .unwrap();
            let fragment = |lower: i32, upper: i32| {
                Curve2::from_retained_fragment(BezierSplitFragment2::SelectedFiber(
                    crate::bezier_split::BezierSelectedFiberFragment2::new(
                        crate::bezier_split::BezierSelectedFiberSource2::Rational(source.clone()),
                        CurveParameterRange2::new_validated(
                            (Real::from(lower) + &shift).into(),
                            (Real::from(upper) + &shift).into(),
                        ),
                        p(lower, lower * lower).into(),
                        p(upper, upper * upper).into(),
                    ),
                ))
                .unwrap()
            };
            let path = CurvePath2::try_new(vec![fragment(-1, 0), fragment(0, 1)]).unwrap();
            for reversed in [false, true] {
                let path = if reversed {
                    path.reversed_with_policy(&policy).unwrap().value
                } else {
                    path.clone()
                };
                let result = path
                    .fillet_vertex_with_policy(
                        1,
                        &crate::CurveFillet2::new(q(5, 8)),
                        CurveCornerMode2::TrimOnly,
                        &policy,
                    )
                    .unwrap_or_else(|error| {
                        panic!("shift={shift:?}, reversed={reversed}, policy={policy:?}: {error:?}")
                    });
                assert_eq!(result.certainty, CurveCertainty::Certified);
                let candidate = {
                    let solutions = result.value;
                    let mut candidates = solutions.into_solutions();
                    assert_eq!(candidates.len(), 1, "expected one isolated fillet");
                    candidates.pop().unwrap()
                };
                let sign = if reversed { 1 } else { -1 };
                assert_same(
                    &candidate.curves()[0].end(),
                    &Point2::new(q(sign * 3, 8), q(9, 64)).into(),
                    &policy,
                );
                assert_same(
                    &candidate.curves().last().unwrap().start(),
                    &Point2::new(q(-sign * 3, 8), q(9, 64)).into(),
                    &policy,
                );
                assert_same(&candidate.start(), &path.start(), &policy);
                assert_same(&candidate.end(), &path.end(), &policy);
                for adjacent in candidate.curves().windows(2) {
                    assert_same(&adjacent[0].end(), &adjacent[1].start(), &policy);
                }
            }
        }
    }
}

/// Move the parameter intervals of circular sources and their parallels outside the unit
/// chart and recover their finite and extended fillets.
#[test]
fn exterior_circular_intervals_retain_complete_corner_contacts() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for shift in [2, -3] {
            for span in [1, 2] {
                for (source_scale, distance) in
                    [(1, None), (1, Some(0)), (2, Some(1)), (-1, Some(2))]
                {
                    let base = RationalBezier2::try_from(
                        &RationalQuadraticBezier2::try_new(
                            p(source_scale, 0),
                            p(source_scale, source_scale),
                            p(0, source_scale),
                            Real::from(2),
                            Real::one(),
                            Real::one(),
                        )
                        .unwrap(),
                    )
                    .unwrap();
                    let source = decided(
                        base.subcurve_between_affine_exact(
                            &Real::from(-shift),
                            &Real::from(1 - shift),
                            &policy,
                        )
                        .unwrap(),
                        CurveFamily2::RationalBezier,
                    )
                    .unwrap();
                    let source = if let Some(distance) = distance {
                        crate::bezier_split::BezierSelectedFiberSource2::AnalyticParallel(
                            crate::BezierParallel2::from_source(
                                crate::BezierParallelSource2::Rational(source),
                                Real::from(distance),
                            )
                            .unwrap(),
                        )
                    } else {
                        crate::bezier_split::BezierSelectedFiberSource2::Rational(source)
                    };
                    // The affine source is P(t-shift); this retained range
                    // and its two exact endpoint witnesses describe the same
                    // quarter or semicircle as the unshifted fixture.
                    let circle =
                        Curve2::from_retained_fragment(BezierSplitFragment2::SelectedFiber(
                            crate::bezier_split::BezierSelectedFiberFragment2::new(
                                source,
                                CurveParameterRange2::new_validated(
                                    Real::from(shift).into(),
                                    Real::from(shift + span).into(),
                                ),
                                p(1, 0).into(),
                                if span == 1 { p(0, 1) } else { p(-1, 0) }.into(),
                            ),
                        ))
                        .unwrap();
                    assert_selected_circular_chart_fillets(circle, false, span as usize, &policy);
                }
            }
        }
    }
}

/// Recover a fillet whose circle contact lies at the parent endpoint beyond the selected
/// trim. That point belongs to the extension.
#[test]
fn selected_circular_chart_extensions_own_parent_endpoints() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = Curve2::try_from(
            RationalQuadraticBezier2::try_new(
                p(1, 0),
                p(1, 1),
                p(0, 1),
                Real::from(2),
                Real::one(),
                Real::one(),
            )
            .unwrap(),
        )
        .unwrap();
        let end = decided(
            selected_parameters(&policy)[0]
                .affine_image_unbounded(&q(1, 64), &q(63, 64), &policy)
                .unwrap(),
            source.family(),
        )
        .unwrap();
        let source = source
            .subcurve_with_policy(Real::zero().into(), end, &policy)
            .unwrap()
            .value;
        let path = CurvePath2::try_new(vec![
            Curve2::try_from(QuadraticBezier2::new(p(-3, 0), p(-1, 0), p(1, 0))).unwrap(),
            source,
        ])
        .unwrap();
        for reversed in [false, true] {
            let path = if reversed {
                path.reversed_with_policy(&policy).unwrap().value
            } else {
                path.clone()
            };
            // The radius-one-half contact is the parent's t=1 endpoint,
            // strictly outside the actual selected interval. It belongs
            // to the circular extension even though the parent owns it.
            // The extension may cross both unused parent intervals
            // and the complementary circle. A missing cell list
            // cannot exclude a valid parent endpoint.
            let refused = crate::storage::refuse_workspace_for::<
                crate::bezier_split::BezierSelectedFiberFragment2,
                _,
            >(6, || {
                path.fillet_vertex_with_policy(
                    1,
                    &crate::CurveFillet2::new(q(1, 2)),
                    CurveCornerMode2::TrimOrExtend,
                    &policy,
                )
            });
            assert_eq!(
                refused.err(),
                Some(crate::ExactCurveError::blocked(
                    crate::CurveOperation2::Fillet,
                    crate::CurveFamily2::CircularArc,
                    crate::UncertaintyReason::StorageUnavailable
                ))
            );
            let result = path
                .fillet_vertex_with_policy(
                    1,
                    &crate::CurveFillet2::new(q(1, 2)),
                    CurveCornerMode2::TrimOrExtend,
                    &policy,
                )
                .unwrap();
            assert_eq!(result.certainty, CurveCertainty::Certified);
            let candidates = {
                let solutions = result.value;
                let candidates = solutions.into_solutions();
                assert!(candidates.len() > 1, "expected multiple isolated fillets");
                candidates
            };
            assert_eq!(candidates.len(), 3);
            assert!(candidates.iter().any(|candidate| {
                candidate.curves().windows(2).any(|pair| {
                    pair[0].end().same_point(&p(0, 1).into(), &policy)
                        == Classification::Decided(true)
                })
            }));
            for candidate in candidates {
                assert_same(&candidate.start(), &path.start(), &policy);
                assert_same(&candidate.end(), &path.end(), &policy);
                for pair in candidate.curves().windows(2) {
                    assert_same(&pair[0].end(), &pair[1].start(), &policy)
                }
            }
        }
    }
}

/// Start a chord at a selected circle endpoint. Check short setbacks, the exact antipode
/// and the no-solution case beyond the diameter.
#[test]
fn selected_circular_corner_chamfers_retain_the_incident_point_field() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = Curve2::try_from(
            RationalQuadraticBezier2::try_new(
                p(1, 0),
                p(1, 1),
                p(0, 1),
                Real::from(2),
                Real::one(),
                Real::one(),
            )
            .unwrap(),
        )
        .unwrap();
        let weights = [Real::from(2), Real::one(), Real::one()];
        for source in [
            source,
            circular_parallel_chart(weights.clone(), 1, 0),
            circular_parallel_chart(weights.clone(), 2, 1),
            circular_parallel_chart(weights, -1, 2),
        ] {
            let source = source
                .subcurve_with_policy(
                    selected_parameters(&policy)[0].clone(),
                    Real::one().into(),
                    &policy,
                )
                .unwrap()
                .value;
            let antipode = decided(
                crate::BezierAlgebraicChord2::scaled_about_point_endpoint(
                    &source.start(),
                    &p(0, 0),
                    &Real::from(-1),
                    &policy,
                )
                .unwrap(),
                source.family(),
            )
            .unwrap();
            let chord = decided(
                crate::BezierAlgebraicChord2::try_new(p(-2, 0).into(), source.start(), &policy)
                    .unwrap(),
                CurveFamily2::Line,
            )
            .unwrap();
            let path = CurvePath2::try_new(vec![
                Curve2::from_retained_fragment(BezierSplitFragment2::AlgebraicChord(chord))
                    .unwrap(),
                source,
            ])
            .unwrap();
            for reversed in [false, true] {
                let path = if reversed {
                    path.reversed_with_policy(&policy).unwrap().value
                } else {
                    path.clone()
                };
                for mode in [CurveCornerMode2::TrimOnly, CurveCornerMode2::TrimOrExtend] {
                    for (setback, expected_count) in [
                        (
                            q(1, 64),
                            if mode == CurveCornerMode2::TrimOnly {
                                1
                            } else {
                                2
                            },
                        ),
                        (
                            Real::from(2),
                            if mode == CurveCornerMode2::TrimOnly {
                                0
                            } else {
                                1
                            },
                        ),
                        (Real::from(3), 0),
                    ] {
                        let setbacks = if reversed {
                            [setback.clone(), Real::zero()]
                        } else {
                            [Real::zero(), setback.clone()]
                        };
                        let result = path
                            .chamfer_vertex_by_setbacks_with_policy(
                                1,
                                setbacks[0].clone(),
                                setbacks[1].clone(),
                                mode,
                                &policy,
                            )
                            .unwrap();
                        assert_eq!(result.certainty, CurveCertainty::Certified);
                        let candidates = match result.value {
                            CurveCornerSolutions2::Unique(candidate) => vec![candidate],
                            CurveCornerSolutions2::Multiple(candidates) => candidates,
                            CurveCornerSolutions2::NoSolution(reason) => {
                                assert_eq!(
                                    expected_count, 0,
                                    "selected circular setback lost: {reason:?}"
                                );
                                Vec::new()
                            }
                        };
                        assert_eq!(candidates.len(), expected_count);
                        for candidate in candidates {
                            if setback == Real::from(2) {
                                assert!(
                                    candidate
                                        .curves()
                                        .windows(2)
                                        .any(|pair| pair[0].end().same_point(&antipode, &policy)
                                            == Classification::Decided(true))
                                );
                            }
                            assert_same(&candidate.start(), &path.start(), &policy);
                            assert_same(&candidate.end(), &path.end(), &policy);
                            for pair in candidate.curves().windows(2) {
                                assert_same(&pair[0].end(), &pair[1].start(), &policy)
                            }
                        }
                    }
                }
            }
        }
    }
}

/// Find the radius-12/25 contact of a parabola and a circular extension, then chamfer the
/// recovered junction in either traversal.
#[test]
fn source_domain_nonlinear_fillet_crosses_circular_chart_infinity() {
    let expected = Point2::new(-q(35, 37), -q(12, 37));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let spline = Curve2::try_nurbs_with_policy(
            2,
            vec![p(1, 0), p(1, 1), p(0, 1), p(-1, 1), p(-1, 0)],
            [2, 1, 1, 1, 2].into_iter().map(Real::from).collect(),
            [0, 0, 0, 1, 1, 2, 2, 2]
                .into_iter()
                .map(Real::from)
                .collect(),
            &policy,
        )
        .unwrap()
        .value;
        // At t=1/2 this parabola has contact (-139/125,-12/125)
        // and tangent (4,-3). Its right offset of radius 12/25 is
        // (-7/5,-12/25), tangent to the circle at the expected point.
        let path = CurvePath2::try_new(vec![
            Curve2::try_from(QuadraticBezier2::new(
                p(-3, 3),
                Point2::new(-q(153, 125), -q(423, 250)),
                p(1, 0),
            ))
            .unwrap(),
            spline,
        ])
        .unwrap();
        for reversed in [false, true] {
            let path = if reversed {
                path.reversed_with_policy(&policy).unwrap().value
            } else {
                path.clone()
            };
            let result = path
                .fillet_vertex_with_policy(
                    1,
                    &crate::CurveFillet2::new(q(12, 25)),
                    CurveCornerMode2::TrimOrExtend,
                    &policy,
                )
                .unwrap_or_else(|error| {
                    panic!("reversed={reversed}, policy={policy:?}: {error:?}")
                });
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
            let (selected, vertex) = candidates
                .iter()
                .find_map(|candidate| {
                    candidate
                        .curves()
                        .windows(2)
                        .position(|pair| {
                            pair[0].end().same_point(&expected.clone().into(), &policy)
                                == Classification::Decided(true)
                        })
                        .map(|index| (candidate, index + 1))
                })
                .unwrap_or_else(|| panic!("reversed={reversed}, policy={policy:?}"));
            let chamfer = selected
                .chamfer_vertex_by_setbacks_with_policy(
                    vertex,
                    q(1, 256),
                    q(1, 256),
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
                .unwrap();
            assert_eq!(chamfer.certainty, CurveCertainty::Certified);
            let chamfers = match chamfer.value {
                CurveCornerSolutions2::Unique(candidate) => vec![candidate],
                CurveCornerSolutions2::Multiple(candidates) => candidates,
                CurveCornerSolutions2::NoSolution(reason) => {
                    panic!("the circular extension lost its next chamfer: {reason:?}")
                }
            };
            for candidate in &chamfers {
                assert_same(&candidate.start(), &path.start(), &policy);
                assert_same(&candidate.end(), &path.end(), &policy);
                for pair in candidate.curves().windows(2) {
                    assert_same(&pair[0].end(), &pair[1].start(), &policy);
                }
            }
            for candidate in candidates {
                assert_same(&candidate.start(), &path.start(), &policy);
                assert_same(&candidate.end(), &path.end(), &policy);
                for pair in candidate.curves().windows(2) {
                    assert_same(&pair[0].end(), &pair[1].start(), &policy);
                }
            }
        }
    }
}

/// Compare a smooth spline knot with a sharp turn. Only the surviving incident tangents can
/// supply a fillet, and every accepted path supports another chamfer.
#[test]
fn source_domain_fillets_own_surviving_spline_tangents_and_reenter_chamfers() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for rational in [false, true] {
            for sharp_knot in [false, true] {
                // The unit fillet touches (0,1) exactly at a knot. A
                // smooth partition owns it once. Turning right at that
                // knot discards the vertical tangent, so that circle is
                // inadmissible. The later contact (-3,1) always survives.
                let controls = if sharp_knot {
                    vec![p(0, 0), p(0, 1), p(2, 1), p(2, 3), p(-3, 3), p(-3, 0)]
                } else {
                    vec![p(0, 0), p(0, 1), p(0, 3), p(-3, 3), p(-3, 0)]
                };
                let last = controls.len() as i32 + 2;
                let knots = std::iter::once(3)
                    .chain(3..=last)
                    .chain(std::iter::once(last))
                    .map(Real::from)
                    .collect();
                let weights = (0..controls.len())
                    .map(|index| Real::from(1 + (index % 3) as i32))
                    .collect();
                let source = if rational {
                    Curve2::try_nurbs_with_policy(1, controls, weights, knots, &policy)
                } else {
                    Curve2::try_polynomial_bspline_with_policy(1, controls, knots, &policy)
                }
                .unwrap()
                .value;
                for selected in [false, true] {
                    let source = if selected {
                        let end = decided(
                            selected_parameters(&policy)[0]
                                .affine_image_unbounded(
                                    &q(1, 64),
                                    &(Real::from(last) - q(1, 16)),
                                    &policy,
                                )
                                .unwrap(),
                            source.family(),
                        )
                        .unwrap();
                        source
                            .subcurve_with_policy(Real::from(3).into(), end, &policy)
                            .unwrap()
                            .value
                    } else {
                        source.clone()
                    };
                    let path = CurvePath2::try_new(vec![
                        Curve2::try_from(LineSeg2::try_new(p(-4, 0), p(0, 0)).unwrap()).unwrap(),
                        source,
                    ])
                    .unwrap();
                    for reversed in [false, true] {
                        let path = if reversed {
                            path.reversed_with_policy(&policy).unwrap().value
                        } else {
                            path.clone()
                        };
                        let outcome = path.fillet_vertex_with_policy(1, &crate::CurveFillet2::new(Real::one()), CurveCornerMode2::TrimOnly, &policy)
                            .unwrap_or_else(|error| panic!("rational={rational}, selected={selected}, sharp={sharp_knot}, reversed={reversed}, policy={policy:?}: {error:?}"));
                        assert_eq!(outcome.certainty, CurveCertainty::Certified);
                        let candidates = {
                            let solutions = outcome.value;
                            let candidates = solutions.into_solutions();
                            assert!(
                                !candidates.is_empty(),
                                "expected at least one isolated fillet"
                            );
                            candidates
                        };
                        assert_eq!(candidates.len(), if sharp_knot { 1 } else { 2 });
                        let expected = if sharp_knot {
                            vec![p(-3, 1)]
                        } else {
                            vec![p(0, 1), p(-3, 1)]
                        };
                        for point in expected {
                            assert!(
                                candidates.iter().any(|candidate| candidate
                                    .curves()
                                    .windows(2)
                                    .any(|pair| pair[0]
                                        .end()
                                        .same_point(&point.clone().into(), &policy)
                                        == Classification::Decided(true))),
                                "missing {point:?}"
                            );
                        }
                        for candidate in candidates {
                            assert_same(&candidate.start(), &path.start(), &policy);
                            assert_same(&candidate.end(), &path.end(), &policy);
                            for pair in candidate.curves().windows(2) {
                                assert_same(&pair[0].end(), &pair[1].start(), &policy);
                            }
                            let edited = candidate
                                .chamfer_vertex_by_setbacks_with_policy(
                                    1,
                                    q(1, 64),
                                    q(1, 64),
                                    CurveCornerMode2::TrimOnly,
                                    &policy,
                                )
                                .unwrap();
                            assert_eq!(edited.certainty, CurveCertainty::Certified);
                            let CurveCornerSolutions2::Unique(edited) = edited.value else {
                                panic!("a spline fillet must reenter chamfering")
                            };
                            assert_same(&edited.start(), &path.start(), &policy);
                            assert_same(&edited.end(), &path.end(), &policy);
                            for pair in edited.curves().windows(2) {
                                assert_same(&pair[0].end(), &pair[1].start(), &policy);
                            }
                        }
                    }
                }
            }
        }
    }
}

/// Fillet the seam of a single closed polynomial or rational square spline. Require four
/// closed two-curve solutions in both traversals.
#[test]
fn source_domain_fillets_preserve_one_closed_authored_interval() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for rational in [false, true] {
            let controls = vec![p(0, 0), p(4, 0), p(4, 4), p(0, 4), p(0, 0)];
            let knots = [3, 3, 4, 5, 6, 7, 7].into_iter().map(Real::from).collect();
            let source = if rational {
                Curve2::try_nurbs_with_policy(1, controls, vec![Real::one(); 5], knots, &policy)
            } else {
                Curve2::try_polynomial_bspline_with_policy(1, controls, knots, &policy)
            }
            .unwrap()
            .value;
            let path = CurvePath2::try_new(vec![source]).unwrap();
            for reversed in [false, true] {
                let path = if reversed {
                    path.reversed_with_policy(&policy).unwrap().value
                } else {
                    path.clone()
                };
                let result = path
                    .fillet_vertex_with_policy(
                        0,
                        &crate::CurveFillet2::new(Real::one()),
                        CurveCornerMode2::TrimOnly,
                        &policy,
                    )
                    .unwrap();
                assert_eq!(result.certainty, CurveCertainty::Certified);
                let candidates = {
                    let solutions = result.value;
                    let candidates = solutions.into_solutions();
                    assert!(candidates.len() > 1, "expected multiple isolated fillets");
                    candidates
                };
                assert_eq!(candidates.len(), 4);
                for candidate in candidates {
                    assert_same(&candidate.start(), &candidate.end(), &policy);
                    for pair in candidate.curves().windows(2) {
                        assert_same(&pair[0].end(), &pair[1].start(), &policy);
                    }
                    assert_eq!(candidate.curves().len(), 2);
                }
            }
        }
    }
}

/// Check the three trim-only radius-1/4 fillets between y = 0 and the major unit arc.
/// Their centers have ordinate ±1/4 and distance 3/4 or 5/4 from the origin.
/// Projection onto the line and radial projection onto the circle give the two contacts.
fn assert_finite_line_circle_fillets(
    candidates: &[CurvePath2],
    reversed: bool,
    policy: &CurveContext,
) {
    let inside_x = q(1, 2).sqrt().unwrap();
    let outside_x = q(3, 2).sqrt().unwrap();
    for (x, circle_scale, circle_y, center_y) in [
        (inside_x.clone(), q(4, 3), -q(1, 3), -q(1, 4)),
        (-inside_x, q(4, 3), -q(1, 3), -q(1, 4)),
        (-outside_x, q(4, 5), q(1, 5), q(1, 4)),
    ] {
        let line_contact = CurvePoint2::from(Point2::new(x.clone(), Real::zero()));
        let circle_contact = CurvePoint2::from(Point2::new(&x * circle_scale, circle_y));
        let (start, end) = if reversed {
            (&circle_contact, &line_contact)
        } else {
            (&line_contact, &circle_contact)
        };
        let center = CurvePoint2::from(Point2::new(x, center_y));
        let mut matches = 0;
        for path in candidates {
            let pieces = path.curves();
            let Some(first) = pieces.iter().position(|curve| {
                curve.start().same_point(start, policy) == Classification::Decided(true)
            }) else {
                continue;
            };
            let Some(last) = pieces[first..].iter().position(|curve| {
                curve.end().same_point(end, policy) == Classification::Decided(true)
            }) else {
                continue;
            };
            for piece in &pieces[first..=first + last] {
                if let Some(BezierSplitFragment2::AlgebraicCuspSemicircle(arc)) =
                    piece.retained_fragment()
                {
                    let circle = arc.semicircle();
                    let actual =
                        crate::test_support::decided_ok(circle.center_point_evidence(policy));
                    assert_same(&actual, &center, policy);
                    let radius = circle.radial_distance();
                    assert_eq!(
                        crate::classify::compare_reals(&(radius * radius), &q(1, 16), policy),
                        Some(Ordering::Equal)
                    );
                } else {
                    let image = piece.native_segment().unwrap();
                    let crate::Segment2::Arc(arc) = image.segment() else {
                        panic!("fillet must lie on its circle")
                    };
                    assert_same(&arc.center().clone().into(), &center, policy);
                    assert_eq!(
                        crate::classify::compare_reals(&arc.radius_squared(), &q(1, 16), policy),
                        Some(Ordering::Equal)
                    );
                }
            }
            matches += 1;
        }
        assert_eq!(
            matches, 1,
            "each paired contact must bound exactly one fillet"
        );
    }
}

/// Use an ordinary midpoint-control quadratic as the straight operand and check each paired
/// line and circle contact of the three finite fillets.
#[test]
fn source_domain_fillets_preserve_unmarked_affine_bezier_contacts() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let arc = Curve2::try_from(
            CircularArc2::try_from_center(p(1, 0), Point2::new(q(3, 5), q(4, 5)), p(0, 0), true)
                .unwrap(),
        )
        .unwrap();
        let end = decided(
            selected_parameters(&policy)[0]
                .affine_image_unbounded(&q(1, 64), &q(63, 64), &policy)
                .unwrap(),
            arc.family(),
        )
        .unwrap();
        let arc = arc
            .subcurve_with_policy(Real::zero().into(), end, &policy)
            .unwrap()
            .value;
        // No line-construction witness: these ordinary Bezier controls
        // must describe the same exact path as the native line above.
        let path = CurvePath2::try_new(vec![
            Curve2::try_from(QuadraticBezier2::new(p(-3, 0), p(-1, 0), p(1, 0))).unwrap(),
            arc,
        ])
        .unwrap();
        for reversed in [false, true] {
            let path = if reversed {
                path.reversed_with_policy(&policy).unwrap().value
            } else {
                path.clone()
            };
            let outcome = path
                .fillet_vertex_with_policy(
                    1,
                    &crate::CurveFillet2::new(q(1, 4)),
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
                .unwrap();
            assert_eq!(outcome.certainty, CurveCertainty::Certified);
            let candidates = {
                let solutions = outcome.value;
                let candidates = solutions.into_solutions();
                assert!(candidates.len() > 1, "expected multiple isolated fillets");
                candidates
            };
            assert_eq!(candidates.len(), 3);
            assert_finite_line_circle_fillets(&candidates, reversed, &policy);
            for candidate in candidates {
                assert_same(&candidate.start(), &path.start(), &policy);
                assert_same(&candidate.end(), &path.end(), &policy);
                for pair in candidate.curves().windows(2) {
                    assert_same(&pair[0].end(), &pair[1].start(), &policy);
                }
            }
        }
    }
}

/// Use a straight spline with unequal span speeds and verify both tangent points of each
/// finite fillet against their Cartesian values.
#[test]
fn source_domain_fillets_map_selected_line_contacts_into_spline_charts() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let arc = Curve2::try_from(
            CircularArc2::try_from_center(p(1, 0), Point2::new(q(3, 5), q(4, 5)), p(0, 0), true)
                .unwrap(),
        )
        .unwrap();
        let end = decided(
            selected_parameters(&policy)[0]
                .affine_image_unbounded(&q(1, 64), &q(63, 64), &policy)
                .unwrap(),
            arc.family(),
        )
        .unwrap();
        let arc = arc
            .subcurve_with_policy(Real::zero().into(), end, &policy)
            .unwrap()
            .value;
        let line = Curve2::try_polynomial_bspline_with_policy(
            1,
            vec![p(-4, 0), p(-3, 0), p(1, 0)],
            [3, 3, 4, 5, 5].into_iter().map(Real::from).collect(),
            &policy,
        )
        .unwrap()
        .value;
        let path = CurvePath2::try_new(vec![line, arc]).unwrap();
        for reversed in [false, true] {
            let path = if reversed {
                path.reversed_with_policy(&policy).unwrap().value
            } else {
                path.clone()
            };
            let outcome = path
                .fillet_vertex_with_policy(
                    1,
                    &crate::CurveFillet2::new(q(1, 4)),
                    CurveCornerMode2::TrimOnly,
                    &policy,
                )
                .unwrap();
            assert_eq!(outcome.certainty, CurveCertainty::Certified);
            let candidates = {
                let solutions = outcome.value;
                let candidates = solutions.into_solutions();
                assert!(candidates.len() > 1, "expected multiple isolated fillets");
                candidates
            };
            assert_eq!(candidates.len(), 3);
            assert_finite_line_circle_fillets(&candidates, reversed, &policy);
            for candidate in candidates {
                assert_same(&candidate.start(), &path.start(), &policy);
                assert_same(&candidate.end(), &path.end(), &policy);
                for pair in candidate.curves().windows(2) {
                    assert_same(&pair[0].end(), &pair[1].start(), &policy);
                }
            }
        }
    }
}

/// Give each knot contact one owner while retaining separate path suffixes at distinct
/// parameters with the same Cartesian contact.
#[test]
fn source_domain_chamfers_cover_spline_knots_and_distinct_source_locations() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for rational in [false, true] {
            // The setback circle meets both the first and last spans.
            // At distance two its contacts are internal knots; each knot
            // must be published once, on the side retained by the trim.
            let controls = vec![p(0, 0), p(2, 0), p(2, 2), p(0, 2), p(0, 0)];
            let knots = [3, 3, 4, 5, 6, 7, 7].into_iter().map(Real::from).collect();
            let source = if rational {
                Curve2::try_nurbs_with_policy(
                    1,
                    controls,
                    vec![
                        Real::one(),
                        Real::from(2),
                        Real::from(3),
                        Real::from(2),
                        Real::one(),
                    ],
                    knots,
                    &policy,
                )
            } else {
                Curve2::try_polynomial_bspline_with_policy(1, controls, knots, &policy)
            }
            .unwrap()
            .value;
            for selected in [false, true] {
                let source = if selected {
                    let end = decided(
                        selected_parameters(&policy)[0]
                            .affine_image_unbounded(&q(1, 16), &q(111, 16), &policy)
                            .unwrap(),
                        source.family(),
                    )
                    .unwrap();
                    source
                        .subcurve_with_policy(Real::from(3).into(), end, &policy)
                        .unwrap()
                        .value
                } else {
                    source.clone()
                };
                let path = CurvePath2::try_new(vec![
                    Curve2::try_from(LineSeg2::try_new(p(0, -3), p(0, 0)).unwrap()).unwrap(),
                    source,
                ])
                .unwrap();
                for reversed in [false, true] {
                    let path = if reversed {
                        path.reversed_with_policy(&policy).unwrap().value
                    } else {
                        path.clone()
                    };
                    for setback in [1, 2] {
                        let setbacks = if reversed { [setback, 1] } else { [1, setback] };
                        let result = path
                            .chamfer_vertex_by_setbacks_with_policy(
                                1,
                                Real::from(setbacks[0]),
                                Real::from(setbacks[1]),
                                CurveCornerMode2::TrimOnly,
                                &policy,
                            )
                            .unwrap();
                        assert_eq!(result.certainty, CurveCertainty::Certified);
                        let CurveCornerSolutions2::Multiple(candidates) = result.value else {
                            panic!(
                                "both spline contacts must survive, rational={rational}, selected={selected}, reversed={reversed}, setback={setback}"
                            )
                        };
                        assert_eq!(candidates.len(), 2);
                        for expected in [p(setback, 0), p(0, setback)] {
                            assert!(candidates.iter().any(|candidate| {
                                candidate.curves().windows(2).any(|pair| {
                                    pair[0].end().same_point(&expected.clone().into(), &policy)
                                        == Classification::Decided(true)
                                })
                            }));
                        }
                        for candidate in candidates {
                            assert_same(&candidate.start(), &path.start(), &policy);
                            assert_same(&candidate.end(), &path.end(), &policy);
                            for pair in candidate.curves().windows(2) {
                                assert_same(&pair[0].end(), &pair[1].start(), &policy);
                            }
                        }
                    }
                }
            }
        }
        // The same Cartesian contact at three distinct source locations
        // represents three different surviving path suffixes.
        let source = Curve2::try_polynomial_bspline_with_policy(
            1,
            vec![p(0, 0), p(2, 0), p(0, 0), p(2, 0)],
            [0, 0, 1, 2, 3, 3].into_iter().map(Real::from).collect(),
            &policy,
        )
        .unwrap()
        .value;
        let path = CurvePath2::try_new(vec![
            Curve2::try_from(LineSeg2::try_new(p(0, -2), p(0, 0)).unwrap()).unwrap(),
            source,
        ])
        .unwrap();
        let result = path
            .chamfer_vertex_by_setbacks_with_policy(
                1,
                Real::one(),
                Real::one(),
                CurveCornerMode2::TrimOnly,
                &policy,
            )
            .unwrap();
        assert_eq!(result.certainty, CurveCertainty::Certified);
        let CurveCornerSolutions2::Multiple(candidates) = result.value else {
            panic!("three distinct source locations")
        };
        assert_eq!(candidates.len(), 3);
        for start in [q(1, 2), q(3, 2), q(5, 2)] {
            assert!(candidates.iter().any(|candidate| {
                let range = candidate.curves().last().unwrap().parameter_domain();
                range
                    .start()
                    .cmp_by_refinement(&start.clone().into(), &policy)
                    .unwrap()
                    == Classification::Decided(Ordering::Equal)
            }));
        }
    }
}

/// Certify the tangent unit-setback parameter α/2 on a second chart with twice the speed,
/// and exclude a shorter setback.
#[test]
fn source_domain_chamfers_retain_selected_centers_across_different_charts() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let center =
            QuadraticBezier2::from_line_segment(LineSeg2::try_new(p(0, 0), p(2, 0)).unwrap())
                .unwrap()
                .parallel_left(Real::zero())
                .unwrap();
        let candidate =
            QuadraticBezier2::from_line_segment(LineSeg2::try_new(p(0, 1), p(4, 1)).unwrap())
                .unwrap()
                .parallel_left(Real::zero())
                .unwrap();
        let parameter = selected_parameters(&policy)[0].clone();
        // P(alpha)=(2 alpha,0), Q(v)=(4v,1). Unit distance
        // is tangent at v=alpha/2. Applying a same-chart translation
        // shortcut would return alpha +/- 1/4 and lose this contact.
        let expected = decided(
            parameter
                .affine_image_unbounded(&q(1, 2), &Real::zero(), &policy)
                .unwrap(),
            CurveFamily2::RationalBezier,
        )
        .unwrap();
        let result = resolve_certified_operation(&policy, |attempt| {
            decided(
                candidate
                    .fixed_distance_incidence(
                        &center,
                        &parameter,
                        &Real::one(),
                        &CurveParameterRange2::new_validated(
                            Real::zero().into(),
                            Real::one().into(),
                        ),
                        None,
                        attempt,
                    )
                    .unwrap(),
                CurveFamily2::RationalBezier,
            )
        })
        .unwrap();
        assert_eq!(result.certainty, CurveCertainty::Certified);
        assert_eq!(result.value.len(), 1);
        let actual = result.value.into_iter().next().unwrap();
        assert_eq!(
            actual.cmp_by_refinement(&expected, &policy).unwrap(),
            Classification::Decided(Ordering::Equal)
        );
        // A smaller radius misses the other support entirely.
        let result = resolve_certified_operation(&policy, |attempt| {
            decided(
                candidate
                    .fixed_distance_incidence(
                        &center,
                        &parameter,
                        &q(1, 2),
                        &CurveParameterRange2::new_validated(
                            Real::zero().into(),
                            Real::one().into(),
                        ),
                        None,
                        attempt,
                    )
                    .unwrap(),
                CurveFamily2::RationalBezier,
            )
        })
        .unwrap();
        assert_eq!(result.certainty, CurveCertainty::Certified);
        assert!(result.value.is_empty());
    }
}

/// Join a chord at a selected spline endpoint and check candidate counts and path
/// continuity after chamfering in both traversals.
#[test]
fn source_domain_chamfers_reenter_paths_with_a_selected_spline_corner() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = Curve2::try_polynomial_bspline_with_policy(
            1,
            vec![p(0, 0), p(2, 0), p(2, 2), p(0, 2), p(0, 0)],
            [3, 3, 4, 5, 6, 7, 7].into_iter().map(Real::from).collect(),
            &policy,
        )
        .unwrap()
        .value;
        let start = decided(
            selected_parameters(&policy)[0]
                .affine_image_unbounded(&Real::one(), &Real::from(3), &policy)
                .unwrap(),
            source.family(),
        )
        .unwrap();
        let source = source
            .subcurve_with_policy(start, Real::from(7).into(), &policy)
            .unwrap()
            .value;
        let chord = decided(
            crate::BezierAlgebraicChord2::try_new(p(-2, 0).into(), source.start(), &policy)
                .unwrap(),
            CurveFamily2::Line,
        )
        .unwrap();
        let path = CurvePath2::try_new(vec![
            Curve2::from_retained_fragment(BezierSplitFragment2::AlgebraicChord(chord)).unwrap(),
            source,
        ])
        .unwrap();
        for reversed in [false, true] {
            let path = if reversed {
                path.reversed_with_policy(&policy).unwrap().value
            } else {
                path.clone()
            };
            for (setback, expected_count) in [(Real::one(), 2), (q(1, 4), 1)] {
                let setbacks = if reversed {
                    [setback, Real::zero()]
                } else {
                    [Real::zero(), setback]
                };
                let result = path
                    .chamfer_vertex_by_setbacks_with_policy(
                        1,
                        setbacks[0].clone(),
                        setbacks[1].clone(),
                        CurveCornerMode2::TrimOnly,
                        &policy,
                    )
                    .unwrap();
                assert_eq!(result.certainty, CurveCertainty::Certified);
                let candidates = match result.value {
                    CurveCornerSolutions2::Unique(candidate) => vec![candidate],
                    CurveCornerSolutions2::Multiple(candidates) => candidates,
                    CurveCornerSolutions2::NoSolution(reason) => {
                        panic!("selected spline corner lost its contacts: {reason:?}")
                    }
                };
                assert_eq!(candidates.len(), expected_count);
                for candidate in candidates {
                    assert_same(&candidate.start(), &path.start(), &policy);
                    assert_same(&candidate.end(), &path.end(), &policy);
                    for pair in candidate.curves().windows(2) {
                        assert_same(&pair[0].end(), &pair[1].start(), &policy);
                    }
                }
            }
        }
    }
}

/// Split a selected semicircle range while retaining its circle frame, outer endpoint
/// evidence and chord-setback queries.
#[test]
fn selected_circle_subdivision_preserves_frame_and_outer_tangency() {
    use crate::bezier_offset::{
        BezierAlgebraicCuspSemicircle2, BezierAlgebraicCuspSemicircleFragment2,
    };
    use crate::{BezierAlgebraicParameter2, BezierParameterInterval, BezierParameterPolynomial};

    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let family = CurveFamily2::CircularArc;
        let polynomial = decided(
            BezierParameterPolynomial::try_new_power_basis_with_policy(
                vec![Real::from(-1), Real::zero(), Real::from(2)],
                &policy,
            )
            .unwrap(),
            family,
        )
        .unwrap();
        let interval = decided(
            BezierParameterInterval::try_new_with_policy(q(2, 3), q(3, 4), &policy).unwrap(),
            family,
        )
        .unwrap();
        let parameter = decided(
            BezierAlgebraicParameter2::try_isolate_with_policy(polynomial, interval, &policy)
                .unwrap(),
            family,
        )
        .unwrap();
        let half = q(1, 2);
        let support = QuadraticBezier2::new(
            Point2::new(half.clone(), half.clone()),
            Point2::new(half.clone(), half.clone()),
            Point2::new(half.clone(), -half),
        )
        .parallel_left(Real::zero())
        .unwrap();
        let circle = decided(
            BezierAlgebraicCuspSemicircle2::from_selected_parallel_normal(
                support,
                BezierParameter2::Algebraic(parameter).into(),
                Real::one(),
                true,
                &policy,
            )
            .unwrap(),
            family,
        )
        .unwrap()
        .unwrap();
        let full = BezierAlgebraicCuspSemicircleFragment2::full(circle.clone(), &policy)
            .unwrap()
            .with_certified_tangent_endpoints()
            .unwrap();
        for reversed in [false, true] {
            let original = if reversed {
                full.reversed().unwrap()
            } else {
                full.clone()
            };
            let source = Curve2::from_retained_fragment(
                BezierSplitFragment2::AlgebraicCuspSemicircle(original.clone()),
            )
            .unwrap();
            let (first, second) = source
                .split_at_with_policy(q(1, 2).into(), &policy)
                .unwrap()
                .value;
            let expected =
                decided(circle.point_evidence_at(&q(1, 2), &policy).unwrap(), family).unwrap();
            assert_same(&first.end(), &expected, &policy);
            assert_same(&second.start(), &expected, &policy);
            for (part, tangency) in [(&first, [true, false]), (&second, [false, true])] {
                let Some(BezierSplitFragment2::AlgebraicCuspSemicircle(fragment)) =
                    part.retained_fragment()
                else {
                    panic!("retained circle")
                };
                assert_eq!(fragment.semicircle(), &circle);
                assert_eq!(
                    [
                        fragment.certified_tangent_endpoint(true),
                        fragment.certified_tangent_endpoint(false)
                    ],
                    tangency
                );
            }
            let middle = source
                .subcurve_with_policy(q(1, 4).into(), q(3, 4).into(), &policy)
                .unwrap()
                .value;
            assert_same(
                &middle
                    .point_at_with_policy(&q(1, 2).into(), &policy)
                    .unwrap()
                    .value,
                &expected,
                &policy,
            );
            // Setback points at represented angular parameters need the
            // same general frame as selected angular endpoints.
            for endpoint in [true, false] {
                assert!(matches!(
                    original
                        .endpoint_chord_setback_cut(endpoint, &q(1, 64), false, &policy)
                        .unwrap(),
                    Classification::Decided(Some(_))
                ));
            }
        }
    }
}

/// Split and trim a chord with selected endpoint evidence, checking exact incidence and the
/// order of both children.
#[test]
fn selected_chord_subdivision_reuses_incidence_and_traversal() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let line = Curve2::try_from(LineSeg2::try_new(p(0, 0), p(4, 0)).unwrap()).unwrap();
        let chord = decided(
            crate::BezierAlgebraicChord2::try_new_from_certified_distinct_endpoints(
                line.start(),
                line.end(),
                &policy,
            )
            .unwrap(),
            CurveFamily2::Line,
        )
        .unwrap();
        for reversed in [false, true] {
            let chord = if reversed {
                chord.reversed().unwrap()
            } else {
                chord.clone()
            };
            let source =
                Curve2::from_retained_fragment(BezierSplitFragment2::AlgebraicChord(chord.clone()))
                    .unwrap();
            let [start, probe, end] = selected_parameters(&policy).map(|parameter| {
                let point = line
                    .point_at_with_policy(&parameter, &policy)
                    .unwrap()
                    .value;
                CurveParameter2::from_algebraic_chord(
                    chord.parameter_at_certified_interior_point(point).unwrap(),
                )
            });
            let view = || probe.point_ordered_line_definition();
            crate::test_support::assert_storage_blocker(
                crate::storage::interrupt_owner::<crate::curve::CurveRestrictedCarrier2, _>(
                    0, None, view,
                ),
                CurveOperation2::Evaluation,
            );
            let (chart, point) = view().unwrap().unwrap();
            assert_eq!(chart, source);
            assert_eq!(&point, probe.as_algebraic_chord().unwrap().point());
            assert!(
                CurveParameter2::from(Real::zero())
                    .point_ordered_line_definition()
                    .unwrap()
                    .is_none()
            );
            let (start, end) = if reversed { (end, start) } else { (start, end) };
            let restricted = source
                .subcurve_with_policy(start.clone(), end.clone(), &policy)
                .unwrap()
                .value;
            let expected = source.point_at_with_policy(&probe, &policy).unwrap().value;
            let (first, second) = restricted
                .split_at_with_policy(probe.clone(), &policy)
                .unwrap()
                .value;
            assert_same(&first.start(), &restricted.start(), &policy);
            assert_same(&first.end(), &expected, &policy);
            assert_same(&second.start(), &expected, &policy);
            assert_same(&second.end(), &restricted.end(), &policy);
            let repeated = restricted
                .subcurve_with_policy(start, probe, &policy)
                .unwrap()
                .value;
            assert_same(&repeated.start(), &restricted.start(), &policy);
            assert_same(&repeated.end(), &expected, &policy);
        }
    }
}

/// Close an algebraically trimmed parabola with its chord. Classify probes after four
/// Booleans, a round offset of the difference and a further intersection.
#[test]
fn selected_source_range_regions_close_through_boolean_offset_and_boolean() {
    use crate::{
        BezierAlgebraicParameter2, BezierParameterInterval, BezierParameterPolynomial,
        CurveRegion2, OffsetCornerStyle2, RegionPointLocation,
    };

    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let family = CurveFamily2::QuadraticBezier;
        let polynomial = decided(
            BezierParameterPolynomial::try_new_power_basis_with_policy(
                vec![Real::from(-1), Real::zero(), Real::from(2)],
                &policy,
            )
            .unwrap(),
            family,
        )
        .unwrap();
        let interval = decided(
            BezierParameterInterval::try_new_with_policy(q(2, 3), q(3, 4), &policy).unwrap(),
            family,
        )
        .unwrap();
        let parameter = decided(
            BezierAlgebraicParameter2::try_isolate_with_policy(polynomial, interval, &policy)
                .unwrap(),
            family,
        )
        .unwrap();
        let start = decided(
            CurveParameter2::from(BezierParameter2::Algebraic(parameter))
                .affine_image_unbounded(&q(1, 4), &Real::zero(), &policy)
                .unwrap(),
            family,
        )
        .unwrap();
        let end = decided(
            start
                .affine_image_unbounded(&Real::from(-1), &Real::one(), &policy)
                .unwrap(),
            family,
        )
        .unwrap();
        let source = Curve2::try_from(QuadraticBezier2::new(p(0, 0), p(2, 4), p(4, 0)))
            .unwrap()
            .subcurve_with_policy(start, end, &policy)
            .unwrap()
            .value;
        assert!(source.source_range().is_some());
        let closing = decided(
            crate::BezierAlgebraicChord2::try_new_from_certified_distinct_endpoints(
                source.end(),
                source.start(),
                &policy,
            )
            .unwrap(),
            CurveFamily2::Line,
        )
        .unwrap();
        let path = CurvePath2::try_new(vec![
            source,
            Curve2::from_retained_fragment(BezierSplitFragment2::AlgebraicChord(closing)).unwrap(),
        ])
        .unwrap();
        let region = CurveRegion2::try_from_boundary_paths_with_policy(
            &[path],
            crate::FillRule::EvenOdd,
            &policy,
        )
        .unwrap()
        .value;
        let corners = [p(2, 0), p(4, 0), p(4, 3), p(2, 3)];
        let cutter = CurvePath2::try_new(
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
        .unwrap();
        let cutter = CurveRegion2::try_from_boundary_paths_with_policy(
            &[cutter],
            crate::FillRule::EvenOdd,
            &policy,
        )
        .unwrap()
        .value;
        let result = region
            .boolean_regions_with_policy(&cutter, &policy)
            .unwrap();
        assert_eq!(result.certainty, CurveCertainty::Certified);
        for (region, expected) in [
            (result.value.union(), [true, true, true, false]),
            (result.value.intersection(), [false, true, false, false]),
            (result.value.difference(), [true, false, false, false]),
            (result.value.xor(), [true, false, true, false]),
        ] {
            for (query, inside) in [
                Point2::new(q(3, 2), q(3, 2)),
                Point2::new(q(5, 2), q(3, 2)),
                p(3, 1),
                p(0, 0),
            ]
            .into_iter()
            .zip(expected)
            {
                let actual = region
                    .classify_point_with_policy(&query.clone().into(), &policy)
                    .unwrap();
                assert_eq!(actual.certainty, CurveCertainty::Certified);
                assert_eq!(
                    actual.value,
                    Classification::Decided(if inside {
                        RegionPointLocation::Inside
                    } else {
                        RegionPointLocation::Outside
                    })
                );
            }
        }
        #[cfg(feature = "dispatch-trace")]
        let _trace = hyperreal::dispatch_trace::recording_scope();
        let expanded = result
            .value
            .difference()
            .offset_with_policy(q(1, 16), &OffsetCornerStyle2::Round, &policy)
            .unwrap_or_else(|error| {
                #[cfg(feature = "dispatch-trace")]
                for entry in hyperreal::dispatch_trace::take()
                    .into_iter()
                    .filter(|entry| entry.layer == "hypercurve")
                {
                    eprintln!("{entry:?}");
                }
                panic!("offset after selected subdivision and Boolean: {error:?}");
            });
        assert_eq!(expanded.certainty, CurveCertainty::Certified);
        let final_result = expanded
            .value
            .boolean_regions_with_policy(&cutter, &policy)
            .unwrap();
        assert_eq!(final_result.certainty, CurveCertainty::Certified);
        for (query, expected) in [
            (Point2::new(q(65, 32), q(3, 2)), RegionPointLocation::Inside),
            (Point2::new(q(3, 2), q(3, 2)), RegionPointLocation::Outside),
        ] {
            let actual = final_result
                .value
                .intersection()
                .classify_point_with_policy(&query.clone().into(), &policy)
                .unwrap();
            assert_eq!(actual.certainty, CurveCertainty::Certified);
            assert_eq!(actual.value, Classification::Decided(expected));
        }
    }
}
