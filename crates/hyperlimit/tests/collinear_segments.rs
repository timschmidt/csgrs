//! Endpoint incidence on closed collinear segments and the storage used
//! while deduplicating them. Integer interval bounds give an independent
//! oracle. The allocation check targets one layout on warmed fixtures.

use hyperlimit::{
    Certainty, Escalation, Point2, Point3, PredicateOutcome, PredicatePolicy, Segment3Intersection,
    SegmentIntersection, Sign, classify_segment_intersection,
    classify_segment_intersection_with_facts,
    classify_segment_intersection_with_known_orientations, classify_segment3_intersection,
    segment2_facts,
};
use std::alloc::Layout;

/// Confine one failed request to the calling test thread.
#[path = "../../hypermesh/src/test_allocation.rs"]
mod test_allocation;

/// Small rational inputs must certify even when a terminal is permitted.
const POLICIES: [PredicatePolicy; 2] = [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512];

/// Embed an integer on the horizontal axis used by the allocation and dispatch probes.
fn planar(t: i64) -> Point2 {
    Point2::new(t.into(), 0.into())
}

/// Embed the same parameter on the spatial x axis.
fn spatial(t: i64) -> Point3 {
    Point3::new(t.into(), 0.into(), 0.into())
}

/// Compare unordered integer intervals before embedding them on a line.
/// Equal point intervals are identical and a point in a longer interval
/// gives a single contact. Positive length requires a strict interior gap.
fn expected([a, b, c, d]: [i64; 4]) -> (SegmentIntersection, Segment3Intersection) {
    let first = (a.min(b), a.max(b));
    let second = (c.min(d), c.max(d));
    let lo = first.0.max(second.0);
    let hi = first.1.min(second.1);
    if first == second {
        (
            SegmentIntersection::Identical,
            Segment3Intersection::Identical,
        )
    } else if lo > hi {
        (
            SegmentIntersection::Disjoint,
            Segment3Intersection::CoplanarDisjoint,
        )
    } else if lo == hi {
        (
            SegmentIntersection::EndpointTouch,
            Segment3Intersection::EndpointTouch,
        )
    } else {
        (
            SegmentIntersection::CollinearOverlap,
            Segment3Intersection::CollinearOverlap,
        )
    }
}

/// Require a certified result without constraining the stage of a fact shortcut.
#[path = "support/certified.rs"]
mod receipt;

/// Five sites include separation, containment, partial overlap, coincidence
/// and collapsed inputs in every order. Constant leading coordinates force
/// equality checks to reach the last axis. Oblique lines exercise reversed
/// bounds. The four supplied zero orientations follow from the embeddings.
/// Also substitute every pair of collapse flags independently of the inputs.
#[test]
fn closed_interval_oracle_covers_direct_and_retained_inputs() {
    let zeros = [PredicateOutcome::decided(Sign::Zero, Certainty::Exact, Escalation::Exact); 4];
    let singleton = segment2_facts(&planar(0), &planar(0));
    let span = segment2_facts(&planar(0), &planar(1));
    for row in 0..625 {
        let scalars = [1, 5, 25, 125].map(|k| (row / k) % 5 - 2);
        let (xy, xyz) = expected(scalars);
        for vertical in [true, false] {
            let [a, b, c, d] = scalars.map(|t| {
                if vertical {
                    Point2::new(2.into(), t.into())
                } else {
                    Point2::new(t.into(), (1 - 2 * t).into())
                }
            });
            let [u, v, w, z] = scalars.map(|t| {
                if vertical {
                    Point3::new(2.into(), 3.into(), t.into())
                } else {
                    Point3::new(t.into(), (1 - 2 * t).into(), (3 * t).into())
                }
            });
            let first = segment2_facts(&a, &b);
            let second = segment2_facts(&c, &d);
            for policy in POLICIES {
                let direct = classify_segment_intersection(&a, &b, &c, &d, policy);
                assert_eq!(
                    direct,
                    PredicateOutcome::decided(xy, Certainty::Exact, Escalation::Exact),
                    "{scalars:?}"
                );
                assert_eq!(
                    classify_segment_intersection_with_known_orientations(
                        &a, &b, &c, &d, zeros, policy
                    ),
                    direct
                );
                for (left, right) in [
                    (first, second),
                    (singleton, singleton),
                    (singleton, span),
                    (span, singleton),
                    (span, span),
                ] {
                    assert_eq!(
                        receipt::certified(classify_segment_intersection_with_facts(
                            &a, &b, &c, &d, left, right, policy
                        )),
                        xy,
                        "{scalars:?} {left:?} {right:?}"
                    );
                }
                assert_eq!(
                    classify_segment3_intersection(&u, &v, &w, &z, policy),
                    PredicateOutcome::decided(xyz, Certainty::Exact, Escalation::Exact),
                    "{scalars:?}"
                );
            }
        }
    }
}

/// Deny the former four-reference allocation in both dimensions. First
/// calibrate the refusal with a fallible reservation of that exact layout.
/// Scalar arithmetic can still allocate using other layouts.
#[test]
fn collinear_contacts_survive_endpoint_storage_refusal() {
    let layout = Layout::array::<&Point2>(4).unwrap();
    assert_eq!(layout, Layout::array::<&Point3>(4).unwrap());
    assert!(
        test_allocation::refuse(Some(layout), 0, || Vec::<&Point2>::new()
            .try_reserve_exact(4))
        .is_err()
    );
    for policy in POLICIES {
        for row in [[0, 4, 2, 6], [0, 4, 4, 6], [0, 4, 1, 3], [4, 0, -1, 2]] {
            let [a, b, c, d] = row.map(planar);
            let [u, v, w, z] = row.map(spatial);
            let (xy, xyz) = expected(row);
            let two = || classify_segment_intersection(&a, &b, &c, &d, policy);
            let three = || classify_segment3_intersection(&u, &v, &w, &z, policy);
            let planar_result = PredicateOutcome::decided(xy, Certainty::Exact, Escalation::Exact);
            let spatial_result =
                PredicateOutcome::decided(xyz, Certainty::Exact, Escalation::Exact);
            assert_eq!(two(), planar_result);
            assert_eq!(three(), spatial_result);
            assert_eq!(
                test_allocation::try_refuse(Some(layout), 0, two),
                (planar_result, None)
            );
            assert_eq!(
                test_allocation::try_refuse(Some(layout), 0, three),
                (spatial_result, None)
            );
        }
    }
}

/// Pin the comparison counts for different candidate orders, duplicate
/// contact, separation and the identity shortcut in each dimension.
#[cfg(feature = "dispatch-trace")]
#[test]
fn collinear_dispatch_keeps_membership_and_equality_work() {
    use hyperreal::dispatch_trace as trace;
    for policy in POLICIES {
        for (row, planar_count, spatial_count) in [
            ([0, 4, 2, 6], 19, 25),
            ([0, 4, 4, 6], 21, 30),
            ([0, 4, 1, 3], 19, 25),
            ([0, 4, 5, 9], 10, 12),
            ([0, 4, 4, 0], 5, 9),
            ([4, 0, -1, 2], 19, 25),
        ] {
            let [a, b, c, d] = row.map(planar);
            let [u, v, w, z] = row.map(spatial);
            let (xy, xyz) = expected(row);
            trace::reset();
            let two =
                trace::with_recording(|| classify_segment_intersection(&a, &b, &c, &d, policy));
            let calls = trace::take_trace();
            assert_eq!(receipt::certified(two), xy);
            assert_eq!(
                calls.path_count("hyperlimit", "compare_reals", "exact-rational"),
                planar_count
            );
            assert_eq!(
                calls.path_count("hyperlimit", "orient2d", "exact-word-rational-det2-filter"),
                4
            );
            assert_eq!(calls.layer_count("hyperlimit"), planar_count + 4);
            let three =
                trace::with_recording(|| classify_segment3_intersection(&u, &v, &w, &z, policy));
            let calls = trace::take_trace();
            assert_eq!(receipt::certified(three), xyz);
            for (op, path, count) in [
                ("compare_reals", "exact-rational", spatial_count),
                ("real_op", "mul-ref", 12),
                ("real_op", "sub-ref", 15),
                ("resolve_real_sign_direct", "structural-real-facts", 6),
            ] {
                assert_eq!(
                    calls.path_count("hyperlimit", op, path),
                    count,
                    "{row:?} {op}/{path}"
                );
            }
            assert_eq!(calls.layer_count("hyperlimit"), spatial_count + 33);
        }
    }
}

/// The identity label groups both traversals and both dimensions. Only
/// the source facts distinguish a common singleton from a common interval.
#[test]
fn identical_pairs_retain_length_only_in_their_sources() {
    for (row, collapsed) in [([2, 2, 2, 2], true), ([0, 1, 1, 0], false)] {
        let [a, b, c, d] = row.map(planar);
        let first = segment2_facts(&a, &b);
        let second = segment2_facts(&c, &d);
        assert_eq!(first.known_degenerate(), Some(collapsed));
        assert_eq!(second.known_degenerate(), Some(collapsed));
        for policy in POLICIES {
            let query = || classify_segment_intersection(&a, &b, &c, &d, policy);
            let direct = query();
            assert_eq!(
                direct,
                PredicateOutcome::decided(
                    SegmentIntersection::Identical,
                    Certainty::Exact,
                    Escalation::Exact
                )
            );
            assert!(receipt::certified(direct).is_collinear_overlap_or_identical());
            assert_eq!(
                receipt::certified(classify_segment_intersection_with_facts(
                    &a, &b, &c, &d, first, second, policy,
                )),
                SegmentIntersection::Identical
            );
            #[cfg(feature = "dispatch-trace")]
            {
                use hyperreal::dispatch_trace as trace;
                trace::reset();
                let grouped = trace::with_recording(|| {
                    receipt::certified(query()).is_collinear_overlap_or_identical()
                });
                let calls = trace::take_trace();
                assert!(grouped);
                let comparisons = if collapsed { 4 } else { 5 };
                assert_eq!(
                    calls.path_count("hyperlimit", "compare_reals", "exact-rational"),
                    comparisons
                );
                assert_eq!(calls.layer_count("hyperlimit"), comparisons + 4);

                let checked = trace::with_recording(|| {
                    classify_segment_intersection_with_facts(&a, &b, &c, &d, first, second, policy)
                });
                let calls = trace::take_trace();
                assert_eq!(checked, direct);
                let expected_calls = if collapsed { 2 } else { comparisons + 4 };
                assert_eq!(calls.layer_count("hyperlimit"), expected_calls);
                assert_eq!(
                    calls.path_count("hyperlimit", "compare_reals", "exact-rational"),
                    if collapsed { 2 } else { comparisons }
                );
            }
        }
    }
}

/// Moving one endpoint turns a cached point into a span with an interior.
#[test]
fn stale_point_hint_preserves_interior() {
    let a = planar(0);
    let mut b = a.clone();
    let stale = segment2_facts(&a, &b);
    b.x = 4.into();
    for policy in POLICIES {
        assert_eq!(
            receipt::certified(hyperlimit::classify_point_segment_with_facts(
                &a,
                &b,
                &planar(2),
                stale,
                policy
            )),
            hyperlimit::PointSegmentLocation::OnSegment
        );
    }
}

/// The Boolean projection must also retain the newly admitted midpoint.
#[test]
fn stale_point_hint_preserves_membership() {
    let a = planar(0);
    let mut b = a.clone();
    let stale = segment2_facts(&a, &b);
    b.x = 4.into();
    for policy in POLICIES {
        assert!(receipt::certified(hyperlimit::point_on_segment_with_facts(
            &a,
            &b,
            &planar(2),
            stale,
            policy
        )));
    }
}

/// A perpendicular through the midpoint crosses both interiors after the move.
#[test]
fn stale_point_hint_preserves_crossing() {
    let a = planar(0);
    let mut b = a.clone();
    let stale = segment2_facts(&a, &b);
    b.x = 4.into();
    let [c, d] = [-1, 1].map(|y| Point2::new(2.into(), y.into()));
    for policy in POLICIES {
        assert_eq!(
            receipt::certified(classify_segment_intersection_with_facts(
                &a,
                &b,
                &c,
                &d,
                stale,
                segment2_facts(&c, &d),
                policy
            )),
            SegmentIntersection::Proper
        );
    }
}

/// Two perpendicular spans with a common start only share that one endpoint.
#[test]
fn stale_pair_of_hints_cannot_establish_identity() {
    let a = planar(0);
    let b = planar(4);
    let d = Point2::new(0.into(), 4.into());
    let stale = segment2_facts(&a, &a);
    for policy in POLICIES {
        assert_eq!(
            receipt::certified(classify_segment_intersection_with_facts(
                &a, &b, &a, &d, stale, stale, policy
            )),
            SegmentIntersection::EndpointTouch
        );
    }
}

/// A stale nonzero displacement must not turn equal points into a single touch.
#[test]
fn stale_nonzero_hint_preserves_point_identity() {
    let a = planar(0);
    let collapsed = segment2_facts(&a, &a);
    let stale = segment2_facts(&a, &planar(4));
    for policy in POLICIES {
        for (first, second) in [(collapsed, stale), (stale, collapsed)] {
            assert_eq!(
                receipt::certified(classify_segment_intersection_with_facts(
                    &a, &a, &a, &a, first, second, policy
                )),
                SegmentIntersection::Identical
            );
        }
    }
}

/// Reversal must change the side. Moving the original endpoints after
/// their last borrow cannot affect the separate owned line.
#[test]
fn retained_line_order_survives_reversal_and_source_edits() {
    let a = planar(0);
    let mut b = planar(2);
    let q = Point2::new(1.into(), 1.into());
    let owned = hyperlimit::Line2Orientation::from([a.clone(), b.clone()]);
    let reversed = hyperlimit::line2_orientation(&b, &a);
    for policy in POLICIES {
        assert_eq!(
            receipt::certified(hyperlimit::classify_point_line_with_orientation(
                &reversed, &q, policy
            )),
            hyperlimit::LineSide::Right
        );
    }
    b.x = (-2).into();
    let edited = hyperlimit::line2_orientation(&a, &b);
    for policy in POLICIES {
        assert_eq!(
            receipt::certified(hyperlimit::classify_point_line_with_orientation(
                &owned, &q, policy
            )),
            hyperlimit::LineSide::Left
        );
        assert_eq!(
            receipt::certified(hyperlimit::classify_point_line_with_orientation(
                &edited, &q, policy
            )),
            hyperlimit::LineSide::Right
        );
    }
}

/// Both points lie in the diagonal's box. Only the first is collinear.
/// The replacement ordinate forces the homogeneous word path.
#[test]
fn retained_query_uses_the_same_point_for_orientation_and_bounds() {
    let a = planar(0);
    let b = Point2::new(2.into(), 2.into());
    let line = hyperlimit::line2_orientation(&a, &b);
    let mut q = Point2::new(1.into(), 1.into());
    let on = hyperlimit::line2_orientation_query(&q);
    for policy in POLICIES {
        assert!(receipt::certified(
            hyperlimit::point_on_segment_with_orientation_and_query(&line, &on, policy)
        ));
    }
    q.y = hyperreal::Rational::fraction(1, 3).unwrap().into();
    let off = hyperlimit::line2_orientation_query(&q);
    for policy in POLICIES {
        assert_eq!(
            receipt::certified(hyperlimit::classify_point_line_with_orientation_and_query(
                &line, &off, policy
            )),
            hyperlimit::LineSide::Right
        );
        assert_eq!(
            receipt::certified(
                hyperlimit::classify_point_segment_with_orientation_and_query(&line, &off, policy)
            ),
            hyperlimit::PointSegmentLocation::OffLine
        );
        let classify =
            || hyperlimit::point_on_segment_with_orientation_and_query(&line, &off, policy);
        assert!(!receipt::certified(classify()));
        #[cfg(feature = "dispatch-trace")]
        {
            use hyperreal::dispatch_trace as trace;
            trace::reset();
            assert!(!receipt::certified(trace::with_recording(classify)));
            let calls = trace::take_trace();
            assert_eq!(
                calls.path_count(
                    "hyperlimit",
                    "line2_orientation",
                    "exact-word-homogeneous-det2"
                ),
                1
            );
            assert_eq!(calls.layer_count("hyperlimit"), 1);
        }
    }
}
