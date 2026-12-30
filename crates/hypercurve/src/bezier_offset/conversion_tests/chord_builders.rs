//! Chord construction, restriction, and transport across evidence scopes.

use super::chord_pair_replay::{crossing, qualified_horizontal};
use super::*;
use crate::test_support::{after_denial, decided_ok};
use crate::{CurveCertainty, PredicatePolicy, evaluate_under};

/// A permitted pass, denied work, strict withdrawal and a fresh retry
/// for builders reporting uncertainty on the error channel.
pub(super) fn required_replay<T>(build: impl Fn() -> CurveResult<T>) -> T {
    qualified_replay(|| match build() {
        Ok(value) => Ok(Classification::Decided(value)),
        Err(CurveError::UncertainFiniteCurveProjection { reason }) => {
            Ok(Classification::Uncertain(reason))
        }
        Err(error) => Err(error),
    })
}

/// The eastward witness at y=1 has exact endpoints.
pub(super) fn horizontal(lo: i32, hi: i32) -> BezierAlgebraicChord2 {
    BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
        Point2::from_values(lo, 1).into(),
        Point2::from_values(hi, 1).into(),
        BezierAlgebraicChordAxisDirection2::PositiveX,
        &CurveContext::STRICT,
    )
    .unwrap()
}

/// Reflect x across the y axis, then add a horizontal translation.
pub(super) fn reflect(dx: i32) -> Similarity2 {
    Similarity2::try_from_real_affine(
        Real::from(-1),
        Real::zero(),
        Real::zero(),
        Real::one(),
        Real::from(dx),
        Real::zero(),
    )
    .unwrap()
}

/// Reusing a known x direction consumes the chord even for a constant sign.
#[test]
fn cardinal_sign_replays_source() {
    let source = qualified_horizontal();
    for (axis, expected) in [(Axis2::X, RealSign::Positive), (Axis2::Y, RealSign::Zero)] {
        assert_eq!(
            qualified_replay(|| source.tangent_axis_sign(axis, &CurveContext::APPROXIMATE_512)),
            expected
        );
    }
}

/// Comparing identical and different charts must check both policies.
#[test]
fn chart_comparison_replays_source() {
    let qualified = qualified_horizontal();
    let exact = horizontal(-3, 3);
    for (other, expected) in [(&exact, true), (&exact.reversed().unwrap(), false)] {
        for (a, b) in [(&qualified, other), (other, &qualified)] {
            assert_eq!(
                qualified_replay(|| a.same_point_order_chart(b, &CurveContext::APPROXIMATE_512)),
                expected
            );
        }
    }
}

/// Shared support identity is already a collinearity certificate.
#[test]
fn collinearity_replays_support() {
    let source = qualified_horizontal();
    assert!(qualified_replay(|| source.support_collinearity(
        &source.reversed().unwrap(),
        &CurveContext::APPROXIMATE_512
    )));
}

/// An affine surrogate still uses the original chart's direction proof.
#[test]
fn represented_line_replays_chart() {
    let source = qualified_horizontal();
    let line = horizontal(1, 2).exact_line().unwrap();
    let adapted = required_replay(|| {
        source.adapt_to_certified_affine_support_line(&line, &CurveContext::APPROXIMATE_512)
    });
    assert_eq!(adapted.policy(), CurveContext::APPROXIMATE_512);
    assert_eq!(adapted.exact_line(), Some(line));
}

/// Either fragment can own the only qualified direction proof.
#[test]
fn forward_merge_replays_both_fragments() {
    let qualified = qualified_horizontal();
    for (first, second) in [
        (horizontal(-5, -3), qualified.clone()),
        (qualified, horizontal(3, 6)),
    ] {
        let merged = required_replay(|| {
            first.merge_certified_collinear_forward(&second, &CurveContext::APPROXIMATE_512)
        })
        .unwrap();
        assert_eq!(merged.policy(), CurveContext::APPROXIMATE_512);
        assert_eq!(merged.start(), first.start());
        assert_eq!(merged.end(), second.end());
    }
}

/// Reusing a known order must consume the support without re-solving incidence.
#[test]
fn ordered_piece_replays_support() {
    let source = qualified_horizontal();
    let piece = required_replay(|| {
        source.chord_between_certified_ordered_support_points(
            pt!(-1, 1).into(),
            pt!(4, 1).into(),
            &CurveContext::APPROXIMATE_512,
        )
    });
    assert_eq!(piece.policy(), CurveContext::APPROXIMATE_512);
    assert!(piece.shares_retained_support(&source));
}

/// A qualified crossing can be the only dependency of an ordered segment.
#[test]
fn ordered_piece_replays_cut() {
    let point = CurvePoint2::from(crossing(1, false, true));
    let source = horizontal(-3, 3);
    for (a, b) in [(source.start(), &point), (&point, source.end())] {
        let piece = required_replay(|| {
            source.chord_between_certified_ordered_support_points(
                a.clone(),
                b.clone(),
                &CurveContext::APPROXIMATE_512,
            )
        });
        assert_eq!(piece.policy(), CurveContext::APPROXIMATE_512);
    }
}

/// The chart is strict but the interior cut carries a selected crossing.
#[test]
fn ordered_range_replays_cut() {
    let source = horizontal(-3, 3);
    let cut = source
        .parameter_on_retained_support(crossing(1, false, true).into())
        .unwrap();
    for (start, end) in [
        (&source.start_parameter(), &cut),
        (&cut, &source.end_parameter()),
    ] {
        let piece = required_replay(|| {
            BezierAlgebraicChord2::from_certified_ordered_parameter_range(
                &source,
                start,
                end,
                &CurveContext::APPROXIMATE_512,
            )
        });
        assert_eq!(piece.policy(), CurveContext::APPROXIMATE_512);
    }
}

/// Translation cannot certify the original segment anew.
#[test]
fn translation_replays_source() {
    let source = qualified_horizontal();
    let image = qualified_replay(|| {
        source.translated(&Real::one(), &Real::from(2), &CurveContext::APPROXIMATE_512)
    });
    assert_eq!(image.policy(), CurveContext::APPROXIMATE_512);
    assert_eq!(image.start().coordinates(), Some(&pt!(-2, 3)));
    assert_eq!(image.end().coordinates(), Some(&pt!(4, 3)));
}

/// A reflected horizontal segment runs from right to left.
#[test]
fn affine_replays_source() {
    let source = qualified_horizontal();
    let transform = reflect(2);
    let (a, b, d, e, x, y) = transform.affine_components();
    let image = qualified_replay(|| {
        source.transform_affine(a, b, d, e, x, y, &CurveContext::APPROXIMATE_512)
    });
    assert_eq!(image.policy(), CurveContext::APPROXIMATE_512);
    assert_eq!(image.start().coordinates(), Some(&pt!(5, 1)));
    assert_eq!(image.end().coordinates(), Some(&pt!(-1, 1)));
}

/// Directly build two restrictions, the second on a reversed first
/// piece. The shear (x,y) ↦ (x,2x+y) preserves the decreasing x order.
#[test]
fn affine_transports_nested_supports() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let root = horizontal(-5, 5);
        let outer = root
            .chord_between_certified_ordered_support_points(
                pt!(-4, 1).into(),
                pt!(4, 1).into(),
                &policy,
            )
            .unwrap()
            .reversed()
            .unwrap();
        let inner = outer
            .chord_between_certified_ordered_support_points(
                pt!(3, 1).into(),
                pt!(-1, 1).into(),
                &policy,
            )
            .unwrap();
        let transformed = decided_ok(inner.transform_affine(
            &Real::one(),
            &Real::zero(),
            &Real::from(2),
            &Real::one(),
            &Real::zero(),
            &Real::zero(),
            &policy,
        ));
        assert_eq!(transformed.start().coordinates(), Some(&pt!(3, 7)));
        assert_eq!(transformed.end().coordinates(), Some(&pt!(-1, -1)));
        for axis in [Axis2::X, Axis2::Y] {
            assert_eq!(
                decided_ok(transformed.tangent_axis_sign(axis, &policy)),
                RealSign::Negative
            );
        }
        let parent = transformed.retained_support();
        assert_eq!(parent.start().coordinates(), Some(&pt!(4, 9)));
        assert_eq!(
            parent.retained_support().start().coordinates(),
            Some(&pt!(-5, -9))
        );
        assert!(parent.retained_support_orientation_is_reversed());
        assert!(!transformed.retained_support_orientation_is_reversed());
    }
}

/// Selecting an axis from known endpoints does not bypass work refusal.
#[test]
fn construction_refuses_denied_work() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let build = || BezierAlgebraicChord2::try_new(pt!(0, 1).into(), pt!(1, 1).into(), &policy);
        after_denial(|| {
            assert!(matches!(
                build(),
                Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            ))
        });
        assert_eq!(
            decided_ok(build()).exact_line(),
            horizontal(0, 1).exact_line()
        );
    }
}

/// A previously failed comparison cannot be replaced by a fresh axis proof.
#[test]
fn construction_retains_resource_refusal() {
    for reason in [
        UncertaintyReason::BudgetExhausted,
        UncertaintyReason::StorageUnavailable,
    ] {
        let result = BezierAlgebraicChord2::try_new_with_endpoint_equality(
            pt!(0, 1).into(),
            pt!(1, 1).into(),
            Classification::Uncertain(reason),
            true,
            &CurveContext::STRICT,
        );
        assert_eq!(result, Ok(Classification::Uncertain(reason)));
    }
}

/// A cached transformed chord still needs admission in every consumer.
#[test]
fn cached_similarity_replays_source() {
    let source = qualified_horizontal();
    let transform = reflect(0);
    let cache = std::cell::RefCell::new(BezierAlgebraicCuspSemicircleSimilarityCache2::default());
    let image = qualified_replay(|| {
        cache
            .borrow_mut()
            .chord(&source, &transform, &CurveContext::APPROXIMATE_512)
    });
    assert_eq!(image.policy(), CurveContext::APPROXIMATE_512);
    assert_eq!(
        cache
            .borrow_mut()
            .chord(&source, &transform, &CurveContext::STRICT),
        Err(CurveError::IncompatiblePredicatePolicy)
    );
}

/// Strict replay can reconstruct a strict source even if a prior pass
/// already consumed another terminal before transforming it.
#[test]
fn cached_similarity_rebuilds_strict_image() {
    let mut cache = BezierAlgebraicCuspSemicircleSimilarityCache2::default();
    let source = horizontal(-3, 3);
    let transform = reflect(0);
    let first = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        let policy = CurveContext::APPROXIMATE_512;
        policy.observe_approximate_512();
        decided_ok(cache.chord(&source, &transform, &policy))
    });
    assert_eq!(first.certainty(), CurveCertainty::Approximate512Consumed);
    let strict = decided_ok(cache.chord(&source, &transform, &CurveContext::STRICT));
    assert_eq!(strict.policy(), CurveContext::STRICT);
    assert_eq!(strict.start().coordinates(), Some(&pt!(3, 1)));
    assert!(triomphe::Arc::ptr_eq(
        &strict.data,
        &decided_ok(cache.chord(&source, &transform, &CurveContext::STRICT)).data
    ));
}

/// A warm hit cannot publish geometry in a denied scope.
#[test]
fn cached_similarity_refuses_denied_work() {
    let source = horizontal(-3, 3);
    let transform = reflect(2);
    let mut cache = BezierAlgebraicCuspSemicircleSimilarityCache2::default();
    let mut query = || cache.chord(&source, &transform, &CurveContext::STRICT);
    let first = decided_ok(query());
    after_denial(|| {
        assert!(matches!(
            query(),
            Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted
            ))
        ))
    });
    assert!(triomphe::Arc::ptr_eq(
        &first.data,
        &decided_ok(query()).data
    ));
}

/// A different translation must invalidate every transported chord.
#[test]
fn cache_separates_transforms() {
    let source = horizontal(-3, 3);
    let mut cache = BezierAlgebraicCuspSemicircleSimilarityCache2::default();
    let transforms = [reflect(0), reflect(5)];
    for (dx, transform) in [
        (0, &transforms[0]),
        (5, &transforms[1]),
        (0, &transforms[0]),
    ] {
        let result = decided_ok(cache.chord(&source, transform, &CurveContext::STRICT));
        assert_eq!(
            result.start().coordinates(),
            Some(&Point2::from_values(dx + 3, 1))
        );
        assert_eq!(
            result.end().coordinates(),
            Some(&Point2::from_values(dx - 3, 1))
        );
    }
}

/// A second reflection can use the same source allocation. The unit
/// circle's first endpoint maps to (dx−1,0), including on a return visit.
#[test]
fn circle_cache_separates_transforms() {
    let policy = CurveContext::STRICT;
    let source = synthetic_independent_unit_cusp_semicircle(&policy);
    let transforms = [reflect(0), reflect(5)];
    let mut cache = BezierAlgebraicCuspSemicircleSimilarityCache2::default();
    for (index, x) in [(0, -1), (1, 4), (0, -1)] {
        let result = cache.semicircle(&source, &transforms[index]).unwrap();
        let endpoint = decided_ok(result.point_at(&Real::zero(), &policy));
        assert_eq!(
            decided_ok(endpoint.coordinate_order_to_real(true, &Real::from(x), &policy)),
            std::cmp::Ordering::Equal
        );
    }
}

/// The shared point of the two unit halves has x=1/2. A transformed
/// cut must be attached to the current image of the first half.
#[test]
fn mapped_cut_cache_separates_transforms() {
    let policy = CurveContext::STRICT;
    let (map, contact) = pair_contact_replay::upper_contact(&policy);
    let source = &map.data.first_semicircle;
    let cut = map.first_contact_parameter(&contact);
    let transforms = [reflect(0), reflect(5)];
    let mut cache = BezierAlgebraicCuspSemicircleSimilarityCache2::default();
    for index in [0, 1, 0] {
        let transform = &transforms[index];
        let image = cache.parameter(&cut, source, transform).unwrap();
        let carrier = source.transform_similarity(transform).unwrap();
        let point = decided_ok(image.coincident_point_evidence(&carrier, &policy)).unwrap();
        let x = if index == 0 { -r!(1 / 2) } else { r!(9 / 2) };
        assert_eq!(
            decided_ok(BezierAlgebraicChord2::point_axis_order_to_real(
                &point,
                Axis2::X,
                &x,
                &policy
            )),
            std::cmp::Ordering::Equal
        );
    }
}

/// Warm frame and carrier hits must honor a refused work scope.
#[test]
fn cached_frame_refuses_denied_work() {
    let policy = CurveContext::STRICT;
    let source = dense_chord_normal_unit_semicircle(&policy);
    let transform = reflect(2);
    let mut cache = BezierAlgebraicCuspSemicircleSimilarityCache2::default();
    let first = cache.semicircle(&source, &transform).unwrap();
    after_denial(|| {
        assert!(matches!(
            cache.semicircle(&source, &transform),
            Err(CurveError::UncertainFiniteCurveProjection {
                reason: UncertaintyReason::BudgetExhausted
            })
        ));
        assert!(matches!(
            cache.frame(&source.data.frame, &transform),
            Err(CurveError::UncertainFiniteCurveProjection {
                reason: UncertaintyReason::BudgetExhausted
            })
        ));
    });
    assert!(triomphe::Arc::ptr_eq(
        &first.data,
        &cache.semicircle(&source, &transform).unwrap().data
    ));
}

/// Neither overlap transport nor a mapped parameter may escape a
/// refused scope just because both source references are cached.
#[test]
fn cached_overlap_refuses_denied_work() {
    let policy = CurveContext::STRICT;
    let source = synthetic_independent_unit_cusp_semicircle(&policy);
    let BezierAlgebraicCuspSemicirclePairIntersections2::Overlap(pair) =
        decided_ok(source.pair_intersections(&source, &policy))
    else {
        panic!("expected the common half")
    };
    let transform = reflect(0);
    let cut = pair.map_parameter(
        &BezierAlgebraicCuspSemicircleParameter2::Exact(r!(1 / 2)),
        true,
    );
    let mut cache = BezierAlgebraicCuspSemicircleSimilarityCache2::default();
    let first = cache.overlap(&pair, &transform).unwrap();
    let mapped = cache.parameter(&cut, &source, &transform).unwrap();
    after_denial(|| {
        assert!(matches!(
            cache.overlap(&pair, &transform),
            Err(CurveError::UncertainFiniteCurveProjection {
                reason: UncertaintyReason::BudgetExhausted
            })
        ));
        assert!(matches!(
            cache.parameter(&cut, &source, &transform),
            Err(CurveError::UncertainFiniteCurveProjection {
                reason: UncertaintyReason::BudgetExhausted
            })
        ));
    });
    assert!(triomphe::Arc::ptr_eq(
        &first.data,
        &cache.overlap(&pair, &transform).unwrap().data
    ));
    assert!(mapped.shares_exact_evidence(&cache.parameter(&cut, &source, &transform).unwrap()));
}

/// Translating a selected circle contact still uses the selected branch.
#[test]
fn translated_endpoint_replays_cut() {
    let policy = CurveContext::APPROXIMATE_512;
    let point = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        policy.observe_approximate_512();
        CurvePoint2::from(cusp_contact::vertical_contact(2, &policy))
    })
    .into_unverified();
    let image = qualified_replay(|| {
        BezierAlgebraicChord2::translated_endpoint(&point, &Real::one(), &Real::one(), &policy)
    });
    assert!(qualified_replay(|| Ok(
        image.same_point(&pt!(1, 2).into(), &policy)
    )));
}

/// Scaling about (1,0) by two sends the qualified crossing (0,1)
/// to (−1,2), and must not make its stored selection strict.
#[test]
fn scaled_endpoint_replays_cut() {
    let point = CurvePoint2::from(crossing(1, false, true));
    let policy = CurveContext::APPROXIMATE_512;
    let image = qualified_replay(|| {
        BezierAlgebraicChord2::scaled_about_point_endpoint(
            &point,
            &pt!(1, 0),
            &Real::from(2),
            &policy,
        )
    });
    assert!(qualified_replay(|| Ok(
        image.same_point(&pt!(-1, 2).into(), &policy)
    )));
}

/// A procedural parallel transfers the supporting chord's proof,
/// even when the requested shift is zero.
#[test]
fn parallel_replays_support() {
    let source = qualified_horizontal();
    for chord in [&source, &source.reversed().unwrap()] {
        for distance in [Real::one(), Real::zero()] {
            let parallel = required_replay(|| {
                chord.parallel_left_retained(distance.clone(), &CurveContext::APPROXIMATE_512)
            });
            assert_eq!(parallel.policy(), CurveContext::APPROXIMATE_512);
            assert_eq!(parallel.is_reversed(), chord.is_reversed());
        }
    }
}

/// The image of the eastward chord from (−3,1) to (3,1) has
/// endpoints (5,1) and (−1,1). Refusal must precede cache insertion.
#[test]
fn similarity_chord_growth() {
    let source = horizontal(-3, 3);
    let transform = reflect(2);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let mut cache = BezierAlgebraicCuspSemicircleSimilarityCache2::default();
        interrupt_cache_growth::<(BezierAlgebraicChord2, BezierAlgebraicChord2), _>(|| {
            crate::storage::require_slots(cache.chord(&source, &transform, &policy)?)
        });
        assert!(cache.chords.is_empty());
        let image = decided_ok(cache.chord(&source, &transform, &policy));
        assert_eq!(image.start().coordinates(), Some(&pt!(5, 1)));
        assert_eq!(image.end().coordinates(), Some(&pt!(-1, 1)));
        assert_eq!(cache.chords.len(), 1);
    }
}

/// A complete frame can survive failure to install its circle. After
/// retry the transformed unit half starts at (4,0) and turns clockwise.
#[test]
fn similarity_frame_growth() {
    let strict = CurveContext::STRICT;
    let source = synthetic_independent_unit_cusp_semicircle(&strict);
    let transform = reflect(5);
    let mut cache = BezierAlgebraicCuspSemicircleSimilarityCache2::default();
    interrupt_cache_growth::<(BezierSelectedCircleFrame2, BezierSelectedCircleFrame2), _>(|| {
        cache.semicircle(&source, &transform)
    });
    assert!(cache.frames.is_empty());
    assert!(cache.semicircles.is_empty());
    interrupt_cache_growth::<
        (
            BezierAlgebraicCuspSemicircle2,
            BezierAlgebraicCuspSemicircle2,
        ),
        _,
    >(|| cache.semicircle(&source, &transform));
    assert_eq!(cache.frames.len(), 1);
    assert!(cache.semicircles.is_empty());
    let result = cache.semicircle(&source, &transform).unwrap();
    assert!(result.is_clockwise());
    let point = decided_ok(result.point_at(&Real::zero(), &strict));
    assert_eq!(
        decided_ok(point.coordinate_order_to_real(true, &r!(4), &strict)),
        std::cmp::Ordering::Equal
    );
}

/// A failed overlap owner or cache must preserve both transported halves
/// for a later attempt on the same chart correspondence.
#[test]
fn similarity_overlap_growth() {
    let strict = CurveContext::STRICT;
    let source = synthetic_independent_unit_cusp_semicircle(&strict);
    let pair = || source.pair_intersections(&source, &strict);
    assert!(matches!(
        crate::storage::interrupt_owner::<BezierAlgebraicCuspSemicirclePairOverlapData2, _>(
            0, None, pair
        ),
        Err(CurveError::StorageUnavailable)
    ));
    let BezierAlgebraicCuspSemicirclePairIntersections2::Overlap(pair) = decided_ok(pair()) else {
        panic!("expected the common half")
    };
    let transform = reflect(5);
    let mut cache = BezierAlgebraicCuspSemicircleSimilarityCache2::default();
    assert!(matches!(
        crate::storage::interrupt_owner::<BezierAlgebraicCuspSemicirclePairOverlapData2, _>(
            0,
            None,
            || cache.overlap(&pair, &transform)
        ),
        Err(CurveError::StorageUnavailable)
    ));
    assert!(cache.overlaps.is_empty());
    interrupt_cache_growth::<
        (
            BezierAlgebraicCuspSemicirclePairOverlap2,
            BezierAlgebraicCuspSemicirclePairOverlap2,
        ),
        _,
    >(|| cache.overlap(&pair, &transform));
    assert!(cache.overlaps.is_empty());
    let image = cache.overlap(&pair, &transform).unwrap();
    assert!(image.has_exact_endpoint_map());
    assert_eq!(image.data.orientation, CurveOverlapOrientation2::Same);
    assert_eq!(image.data.first_boundaries, pair.data.first_boundaries);
    assert_eq!(image.data.second_boundaries, pair.data.second_boundaries);
}

/// Transport the upper unit-circle crossing with abscissa 1/2. Its
/// reflected image has abscissa −1/2 and keeps the same visit on reuse.
#[test]
fn similarity_mapped_growth() {
    let policy = CurveContext::STRICT;
    let (map, contact) = pair_contact_replay::upper_contact(&policy);
    let source = &map.data.first_semicircle;
    let cut = map.first_contact_parameter(&contact);
    let transform = reflect(0);
    let mut cache = BezierAlgebraicCuspSemicircleSimilarityCache2::default();
    interrupt_cache_growth::<
        (
            Arc<BezierAlgebraicCuspSemicircleMappedParameterData2>,
            BezierAlgebraicCuspSemicircle2,
            BezierAlgebraicCuspSemicircleParameter2,
        ),
        _,
    >(|| cache.parameter(&cut, source, &transform));
    assert!(cache.parameters.is_empty());
    let image = cache.parameter(&cut, source, &transform).unwrap();
    assert!(image.shares_exact_evidence(&cache.parameter(&cut, source, &transform).unwrap()));
    let carrier = cache.semicircle(source, &transform).unwrap();
    let point = decided_ok(image.coincident_point_evidence(&carrier, &policy)).unwrap();
    assert_eq!(
        decided_ok(BezierAlgebraicChord2::point_axis_order_to_real(
            &point,
            Axis2::X,
            &r!(-1 / 2),
            &policy
        )),
        std::cmp::Ordering::Equal
    );
}

/// Merging two incident tangents preserves both original endpoint
/// parameters and orientations. Every failed attempt leaves both sources
/// intact. Reversal must swap their incident ends without losing the chart.
#[test]
fn chord_evidence_storage_retry() {
    use crate::BezierEndpoint::{End, Start};
    use crate::bezier::BezierParallelLineTangentContact2 as Contact;
    use crate::storage::{interrupt_owner, refuse_workspace_for};
    let p = Point2::from_values;
    let start = QuadraticBezier2::new(p(0, 1), p(1, 1), p(2, 2))
        .parallel_left(Real::zero())
        .unwrap();
    let end = QuadraticBezier2::new(p(0, 2), p(1, 1), p(2, 1))
        .parallel_left(Real::zero())
        .unwrap();
    let a = Contact::new(start, Real::zero(), Start, false);
    let b = Contact::new(end, Real::one(), End, false);
    let bare = horizontal(0, 1);
    let attach = || {
        bare.clone()
            .with_parallel_tangent_contacts(Contact::share([a.clone()])?)
    };
    assert_eq!(
        interrupt_owner::<[Contact], _>(0, None, attach),
        Err(CurveError::StorageUnavailable)
    );
    assert_eq!(refuse_chord(0, attach), Err(CurveError::StorageUnavailable));
    let left = attach().unwrap();
    assert!(bare.parallel_tangent_contacts().is_empty());
    let right = horizontal(1, 2)
        .with_parallel_tangent_contacts(Contact::share([b.clone()]).unwrap())
        .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let merge = || left.merge_certified_collinear_forward(&right, &policy);
        assert_eq!(
            refuse_workspace_for::<Contact, _>(2, merge),
            Err(CurveError::StorageUnavailable)
        );
        assert_eq!(
            interrupt_owner::<[Contact], _>(0, None, merge),
            Err(CurveError::StorageUnavailable)
        );
        assert_eq!(refuse_chord(0, merge), Err(CurveError::StorageUnavailable));
        let merged = merge().unwrap().unwrap();
        assert_eq!(merged.start(), left.start());
        assert_eq!(merged.end(), right.end());
        assert_eq!(merged.parallel_tangent_contacts(), &[a.clone(), b.clone()]);
        let reverse = || merged.reversed();
        assert_eq!(
            interrupt_owner::<[Contact], _>(0, None, reverse),
            Err(CurveError::StorageUnavailable)
        );
        assert_eq!(
            refuse_chord(0, reverse),
            Err(CurveError::StorageUnavailable)
        );
        let reversed = crate::test_support::check_rational_dispatch((0, 0), || {
            evaluate_under(policy.predicate_policy(), || reverse().unwrap())
        })
        .certified()
        .unwrap();
        assert!(reversed.shares_retained_support(&merged));
        assert_eq!(reversed.start(), right.end());
        assert_eq!(reversed.end(), left.start());
        let [first, last] = reversed.parallel_tangent_contacts() else {
            panic!("expected two witnesses")
        };
        assert_eq!(first.line_endpoint(), End);
        assert_eq!(last.line_endpoint(), Start);
        assert_eq!(first.parameter(), &Real::zero());
        assert_eq!(last.parameter(), &Real::one());
        assert!(first.parallel_fragment_reversed() && last.parallel_fragment_reversed());
        assert_eq!(
            reversed.reversed().unwrap().parallel_tangent_contacts(),
            merged.parallel_tangent_contacts()
        );
        assert_eq!(left.parallel_tangent_contacts(), std::slice::from_ref(&a));
        assert_eq!(right.parallel_tangent_contacts(), std::slice::from_ref(&b));
    }
}

/// A failed parameter, directed tangent or child chord cannot replace
/// an exterior support interval by a clipped, empty or forward one.
#[test]
fn chord_cut_storage_retry() {
    use crate::storage::interrupt_owner;
    let unit = crate::direction::UnitDirection2::from_certified_components((r!(3 / 5), r!(4 / 5)));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let build = || BezierAlgebraicChord2::from_unit_direction(&unit, &policy);
        assert_eq!(refuse_chord(0, build), Err(CurveError::StorageUnavailable));
        assert_eq!(
            interrupt_owner::<ChordTangent2, _>(0, None, build),
            Err(CurveError::StorageUnavailable)
        );
        let chord = decided_ok(build());
        let cut = || {
            chord.chord_between_certified_support_points(
                pt!(3, 4).into(),
                pt!(0, 0).into(),
                &policy,
            )
        };
        for skip in 0..2 {
            assert_eq!(
                interrupt_owner::<BezierAlgebraicChordParameterData2, _>(skip, None, cut),
                Err(CurveError::StorageUnavailable)
            );
        }
        assert_eq!(
            interrupt_owner::<ChordTangent2, _>(0, None, cut),
            Err(CurveError::StorageUnavailable)
        );
        assert_eq!(refuse_chord(0, cut), Err(CurveError::StorageUnavailable));
        assert_eq!(
            interrupt_owner::<ChordTangent2, _>(0, None, || chord.reversed()),
            Err(CurveError::StorageUnavailable)
        );
        let piece = decided_ok(cut()).unwrap();
        assert_eq!(piece.start().coordinates(), Some(&pt!(3, 4)));
        assert_eq!(piece.end().coordinates(), Some(&pt!(0, 0)));
        assert!(piece.shares_retained_support(&chord));
        assert_eq!(
            piece.certified_unit_tangent(),
            Some((r!(-3 / 5), r!(-4 / 5)))
        );
        assert_eq!(chord.certified_unit_tangent(), Some((r!(3 / 5), r!(4 / 5))));
    }
}

/// A cached reflection keeps both the transformed limiting tangent and
/// the certified traversal-end relation on subsequent lookups.
#[test]
fn cached_chord_contact_reflection() {
    use crate::bezier::BezierParallelLineTangentContact2 as Contact;
    let p = Point2::from_values;
    let parallel = QuadraticBezier2::new(p(0, 1), p(1, 1), p(2, 2))
        .parallel_left(Real::zero())
        .unwrap();
    let contact = Contact::new(parallel, Real::zero(), crate::BezierEndpoint::Start, false);
    let source = horizontal(0, 2)
        .with_parallel_tangent_contacts(Contact::share([contact.clone()]).unwrap())
        .unwrap();
    let reflection = reflect(5);
    let expected = contact.transform_similarity(&reflection).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let mut cache = BezierAlgebraicCuspSemicircleSimilarityCache2::default();
        let mut query = || cache.chord(&source, &reflection, &policy);
        assert_eq!(
            crate::storage::refuse_workspace_for::<Contact, _>(1, &mut query),
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        );
        assert_eq!(
            crate::storage::interrupt_owner::<[Contact], _>(0, None, &mut query),
            Err(CurveError::StorageUnavailable)
        );
        assert_eq!(
            refuse_chord(0, &mut query),
            Err(CurveError::StorageUnavailable)
        );
        assert!(cache.chords.is_empty());
        for _ in 0..2 {
            let image = decided_ok(cache.chord(&source, &reflection, &policy));
            assert_eq!(cache.chords.len(), 1);
            assert_eq!(image.start().coordinates(), Some(&p(5, 1)));
            assert_eq!(image.end().coordinates(), Some(&p(3, 1)));
            assert_eq!(
                image.parallel_tangent_contacts(),
                std::slice::from_ref(&expected)
            );
        }
    }
}

/// Refuse the shared record, then the explicit contact. Transport a
/// successful displacement through a shift and a reflection. The cached
/// support alone cannot supply a missing origin or displacement record.
#[test]
fn chord_displacement_owner_retry() {
    use crate::storage::interrupt_owner;
    use crate::test_support::assert_same_point;
    use BezierAlgebraicChordParallelData2 as Record;
    use BezierAlgebraicChordParallelPoint2 as Displacement;

    let source = horizontal(0, 2);
    let reflection = reflect(0);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let pair =
            || Displacement::new_pair(source.clone(), 5.into(), 2.into(), (-1).into(), &policy);
        assert_eq!(
            interrupt_owner::<Record, _>(0, None, pair),
            Err(CurveError::StorageUnavailable)
        );
        let (a, b) = pair().unwrap();
        assert_same_point(&a.into(), &pt!(2, 5).into(), &policy);
        assert_same_point(&b.into(), &pt!(4, 5).into(), &policy);

        let end = || Displacement::tangent_endpoint(source.clone(), true, (-1).into(), &policy);
        assert_eq!(
            interrupt_owner::<Record, _>(0, None, end),
            Err(CurveError::StorageUnavailable)
        );
        assert_same_point(&end().unwrap().into(), &pt!(1, 1).into(), &policy);

        for (normal, x, y) in [(true, 7, 16), (false, 12, 11)] {
            let build = if normal {
                Displacement::normal_displaced_point
            } else {
                Displacement::tangent_displaced_point
            };
            let contact = || build(source.clone(), pt!(7, 11).into(), 5.into(), &policy);
            assert_eq!(
                interrupt_owner::<CurvePoint2, _>(0, None, contact),
                Err(CurveError::StorageUnavailable)
            );
            assert_eq!(
                interrupt_owner::<Record, _>(0, None, contact),
                Err(CurveError::StorageUnavailable)
            );
            let point = contact().unwrap();
            let shift = || point.translated(&2.into(), &(-1).into(), &policy);
            after_denial(|| {
                assert_eq!(
                    shift(),
                    Err(CurveError::UncertainFiniteCurveProjection {
                        reason: UncertaintyReason::BudgetExhausted,
                    })
                )
            });
            assert_eq!(
                interrupt_owner::<Record, _>(0, None, shift),
                Err(CurveError::StorageUnavailable)
            );
            let shifted = shift().unwrap();
            let mut cache = BezierAlgebraicCuspSemicircleSimilarityCache2::default();
            let mut mirror =
                || shifted.transform_similarity_cached(&reflection, &policy, &mut cache);
            assert_eq!(
                interrupt_owner::<
                    crate::bezier_offset::similarity_point::BezierSimilarityPointData2,
                    _,
                >(0, None, &mut mirror),
                Err(CurveError::StorageUnavailable)
            );
            assert_eq!(
                interrupt_owner::<CurvePoint2, _>(0, None, &mut mirror),
                Err(CurveError::StorageUnavailable)
            );
            assert_eq!(
                interrupt_owner::<Record, _>(0, None, &mut mirror),
                Err(CurveError::StorageUnavailable)
            );
            let image = CurvePoint2::from(decided_ok(mirror()));
            assert_same_point(&image, &Point2::from_values(-x - 2, y - 1).into(), &policy);
            assert_same_point(&point.into(), &Point2::from_values(x, y).into(), &policy);
        }
    }
}

/// Rational support signs need no metric evaluation. Translation changes
/// the line constant, reversal changes the sign, and optional cache refusal
/// must preserve the Euclidean unit vector and leave a fresh retry.
#[test]
fn rational_chord_keeps_direction_until_metric_use() {
    use crate::classify::LineSide;
    use crate::storage::interrupt_owner;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let chord = |a: Point2, b: Point2| {
            decided_ok(BezierAlgebraicChord2::try_new(a.into(), b.into(), &policy))
        };
        let first = chord(pt!(0, 0), pt!(3, 4));
        let second = chord(pt!(5, 1), pt!(1, 4));
        let Some(ChordTangent2::Rational { unit, .. }) = first.data.certified_tangent.as_deref()
        else {
            panic!("expected rational direction")
        };
        let point = pt!(3, 5).into();
        after_denial(|| {
            assert_eq!(
                first.tangent_cross_sign(&second, &policy).unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
            assert_eq!(
                first.certified_tangent_side(&point, &policy),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        let query = || {
            assert_eq!(
                decided_ok(first.tangent_cross_sign(&second, &policy)),
                RealSign::Positive
            );
            assert_eq!(
                first.certified_tangent_side(&point, &policy),
                Classification::Decided(LineSide::Left)
            );
        };
        #[cfg(feature = "dispatch-trace")]
        {
            use hyperreal::dispatch_trace as trace;
            trace::reset();
            trace::with_recording(query);
            let result = trace::take_trace();
            assert_eq!(
                result.path_count(
                    "hypercurve",
                    "algebraic-chord-tangent-relation",
                    "unscaled-rational-cross"
                ),
                1
            );
            assert_eq!(
                result.path_count(
                    "hypercurve",
                    "algebraic-chord-side-kernel",
                    "unscaled-rational-side"
                ),
                1
            );
            assert_eq!(result.correlation_summary().approximation_events, 0);
        }
        #[cfg(not(feature = "dispatch-trace"))]
        query();
        let reversed = first.reversed().unwrap();
        assert_eq!(
            decided_ok(reversed.tangent_cross_sign(&second, &policy)),
            RealSign::Negative
        );
        assert_eq!(
            reversed.certified_tangent_side(&point, &policy),
            Classification::Decided(LineSide::Right)
        );
        assert_eq!(
            first.certified_tangent_side(&pt!(6, 8).into(), &policy),
            Classification::Decided(LineSide::On)
        );
        assert!(unit.get().is_none());
        let direction = || first.certified_unit_tangent().unwrap();
        let expected = (r!(3 / 5), r!(4 / 5));
        assert_eq!(
            interrupt_owner::<[Real; 2], _>(0, None, direction),
            expected
        );
        assert!(unit.get().is_none());
        assert_eq!(direction(), expected);
        assert!(unit.get().is_some());
        assert_eq!(
            reversed.certified_unit_tangent(),
            Some((r!(-3 / 5), r!(-4 / 5)))
        );
        let translated = decided_ok(first.translated(&Real::zero(), &Real::from(2), &policy));
        assert_eq!(
            translated.certified_tangent_side(&point, &policy),
            Classification::Decided(LineSide::Right)
        );
        assert_eq!(translated.certified_unit_tangent(), Some(expected));
    }
}

/// The displacements (1,8) and (2,3) have cross −13 and dot 26.
/// Their lengths involve different radicals. A sign proof, including
/// exact cancellation, must leave both metric caches untouched.
#[test]
fn weighted_rational_tangents_do_not_normalize() {
    use RealSign::{Negative, Positive, Zero};
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let chord = |a: Point2, b: Point2| {
            decided_ok(BezierAlgebraicChord2::try_new(a.into(), b.into(), &policy))
        };
        let first = chord(pt!(0, 0), pt!(1, 8));
        let second = chord(pt!(3, 5), pt!(5, 8));
        let axis = horizontal(7, 9);
        let weighted = |left: &BezierAlgebraicChord2, right: &BezierAlgebraicChord2, x, y| {
            left.tangent_cross_dot_linear_combination_sign(right, &x, &y, &policy)
        };
        let linear = |x, y| first.tangent_linear_form_sign(&x, &y, &policy);
        let check_cold = || {
            for chord in [&first, &second] {
                let Some(ChordTangent2::Rational { unit, .. }) =
                    chord.data.certified_tangent.as_deref()
                else {
                    panic!("expected retained direction");
                };
                assert!(unit.get().is_none(), "a sign query forced a metric owner");
            }
        };
        after_denial(|| {
            for result in [
                weighted(&first, &second, r!(2), r!(1)),
                first.tangent_dot_sign(&axis, &policy),
                linear(r!(8), r!(-1)),
            ] {
                assert_eq!(
                    result.unwrap(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                );
            }
        });
        check_cold();
        let (cross, dot) = (r!(2 / 3), r!(1 / 3));
        let query = || {
            assert_eq!(
                decided_ok(first.tangent_dot_sign(&second, &policy)),
                Positive
            );
            assert_eq!(
                decided_ok(weighted(&first, &second, cross.clone(), dot.clone())),
                Zero
            );
            assert_eq!(decided_ok(linear(r!(8), r!(-1))), Zero);
            assert_eq!(
                decided_ok(axis.tangent_cross_sign(&first, &policy)),
                Positive
            );
        };
        let before = crate::bezier_offset::allocations();
        query();
        assert_eq!(crate::bezier_offset::allocations(), before);
        #[cfg(feature = "dispatch-trace")]
        {
            use hyperreal::dispatch_trace as trace;
            trace::reset();
            trace::with_recording(query);
            let result = trace::take_trace();
            for (operation, path, count) in [
                (
                    "algebraic-chord-tangent-relation",
                    "unscaled-rational-cross-dot",
                    2,
                ),
                (
                    "algebraic-chord-tangent-relation",
                    "unscaled-rational-cross",
                    1,
                ),
                (
                    "algebraic-chord-tangent-linear-form",
                    "unscaled-rational-projection",
                    1,
                ),
            ] {
                assert_eq!(
                    result.path_count("hypercurve", operation, path),
                    count,
                    "{path}"
                );
            }
            assert_eq!(result.correlation_summary().approximation_events, 0);
        }
        check_cold();
        assert_eq!(
            decided_ok(weighted(&first, &second, r!(3 / 5), r!(2 / 7))),
            Negative
        );
        assert_eq!(
            decided_ok(weighted(&second, &first, r!(3 / 5), r!(2 / 7))),
            Positive
        );
        assert_eq!(decided_ok(weighted(&first, &second, r!(0), r!(0))), Zero);
        assert_eq!(decided_ok(first.tangent_dot_sign(&axis, &policy)), Positive);
        assert_eq!(decided_ok(weighted(&first, &axis, r!(1), r!(8))), Zero);
        assert_eq!(decided_ok(linear(r!(-9), r!(1))), Negative);
        let reversed = first.reversed().unwrap();
        assert_eq!(
            decided_ok(reversed.tangent_dot_sign(&second, &policy)),
            Negative
        );
        assert_eq!(
            decided_ok(reversed.tangent_dot_vector_sign(&(r!(-2), r!(1)), &policy)),
            Negative
        );
        check_cold();
        // An unsupported scale must still reach the represented predicate.
        // After it warms the metric cache, the exact signs must agree.
        assert_eq!(decided_ok(linear(Real::pi(), r!(0))), Positive);
        query();
        after_denial(|| {
            assert_eq!(
                first.tangent_dot_sign(&second, &policy).unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
    }
}

/// Rotating (65,3) would require a private negative owner. The turn
/// against (1,8) is −517. In anchor-first order it is +517 and the
/// dot is 89, so weights (89,−517) cancel exactly.
#[test]
fn rational_vector_signs_do_not_materialize_coefficients() {
    use crate::bezier_offset::allocations;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let chord = decided_ok(BezierAlgebraicChord2::try_new(
            pt!(0, 0).into(),
            pt!(1, 8).into(),
            &policy,
        ));
        let anchor = (r!(65), r!(3));
        let (cross, dot) = (r!(89), r!(-517));
        let turn = || chord.tangent_cross_vector_sign(&anchor, &policy);
        let weighted = || {
            chord.tangent_cross_dot_vector_linear_combination_sign(&anchor, &cross, &dot, &policy)
        };
        after_denial(|| {
            let before = allocations();
            for result in [turn(), weighted()] {
                assert_eq!(
                    result.unwrap(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                );
            }
            assert_eq!(allocations(), before, "denied vector work allocated");
        });
        let query = || {
            assert_eq!(decided_ok(turn()), RealSign::Negative);
            assert_eq!(decided_ok(weighted()), RealSign::Zero);
        };
        let before = allocations();
        query();
        assert_eq!(allocations(), before, "vector sign allocated");
        #[cfg(feature = "dispatch-trace")]
        {
            use hyperreal::dispatch_trace as trace;
            trace::reset();
            trace::with_recording(query);
            let result = trace::take_trace();
            for path in [
                "unscaled-rational-vector-cross",
                "unscaled-rational-anchor-cross-dot",
            ] {
                assert_eq!(
                    result.path_count("hypercurve", "algebraic-chord-tangent-linear-form", path),
                    1
                );
            }
            assert_eq!(result.correlation_summary().approximation_events, 0);
        }
        let zero = (Real::zero(), Real::zero());
        assert_eq!(
            decided_ok(chord.tangent_cross_vector_sign(&zero, &policy)),
            RealSign::Zero
        );
        assert_eq!(
            decided_ok(
                chord
                    .tangent_cross_dot_vector_linear_combination_sign(&zero, &cross, &dot, &policy)
            ),
            RealSign::Zero
        );
        let reversed = chord.reversed().unwrap();
        assert_eq!(
            decided_ok(reversed.tangent_cross_vector_sign(&anchor, &policy)),
            RealSign::Positive
        );
        assert_eq!(
            decided_ok(chord.tangent_cross_vector_sign(&(Real::pi(), Real::zero()), &policy)),
            RealSign::Negative
        );
    }
}
