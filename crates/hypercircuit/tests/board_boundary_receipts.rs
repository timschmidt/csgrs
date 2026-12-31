//! Check local certainty, substrate semantics and policy isolation on retained board boundaries.

#![cfg(feature = "layout")]

#[path = "support/symbolic.rs"]
mod symbolic;
use symbolic::symbolic_zero;

use hypercircuit::{
    BoardBoundaryGeometry, BoardBoundaryGeometryError, BoardContour, BoardOutline, Real,
};
use hypercurve::{Classification, CurveCertainty, RegionPointLocation, evaluate_under};
use hyperlattice::Point2;
use hyperlimit::PredicatePolicy;
use hyperpath::{ArcDirection, ExplicitCircularArc, LinePathSegment};

/// Construct an exact integer point in the board frame.
fn p(x: i64, y: i64) -> Point2 {
    Point2::new(x.into(), y.into())
}

/// Return an owned 10-by-10 substrate after dropping the source outline.
fn board() -> BoardBoundaryGeometry {
    // The authored outline drops before any query uses the retained geometry.
    BoardOutline::rectangle(10.into(), 10.into())
        .unwrap()
        .boundary_geometry(PredicatePolicy::STRICT)
        .certified()
        .unwrap()
        .unwrap()
}

/// Exercise five queries at an unresolved boundary under strict, approximate, then strict policies.
#[test]
fn all_five_queries_retain_terminal_receipts_and_strict_retries() {
    let board = board();
    let z = symbolic_zero();
    let boundary = Point2::new(z.clone(), 5.into());
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        // Mapping only interprets the returned values; it must preserve the
        // original receipt, including the nested classification in each query.
        let outcomes = [
            board.classify_point(&boundary, policy).map(|result| {
                result.map(|value| value.map(|location| location == RegionPointLocation::Boundary))
            }),
            board
                .contains_disc(&boundary, 0.into(), policy)
                .map(|result| result.map(|value| value.map(|inside| !inside))),
            board
                .contains_segment(&boundary, &p(5, 5), 0.into(), policy)
                .map(|result| result.map(|value| value.map(|inside| !inside))),
            board
                .contains_axis_aligned_box(&Point2::new(z.clone(), 3.into()), &p(7, 7), policy)
                .map(|result| result.map(|value| value.map(|inside| !inside))),
            board.inset(z.clone(), policy).map(|result| {
                result.map(|value| {
                    value.map(|inset| inset.exterior_bounds() == Ok((p(0, 0), p(10, 10))))
                })
            }),
        ];
        for outcome in outcomes {
            if policy == PredicatePolicy::STRICT {
                assert_eq!(outcome.certainty(), CurveCertainty::Certified);
                assert!(matches!(
                    outcome.certified().unwrap().unwrap(),
                    Classification::Uncertain(_)
                ));
            } else {
                assert_eq!(outcome.certainty(), CurveCertainty::Approximate512Consumed);
                assert!(outcome.clone().certified().is_none());
                assert_eq!(
                    outcome.into_unverified().unwrap(),
                    Classification::Decided(true)
                );
            }
        }
    }
}

/// Require rational containment and a one-unit inset to certify under both policies, then reuse the inset.
#[test]
fn choosing_approximate_policy_keeps_exact_queries_certified() {
    #[cfg(feature = "dispatch-trace")]
    let _recording = {
        hyperreal::dispatch_trace::reset();
        hyperreal::dispatch_trace::recording_scope()
    };
    let board = board();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let point = board.classify_point(&p(5, 5), policy);
        assert_eq!(
            point.certified().unwrap().unwrap(),
            Classification::Decided(RegionPointLocation::Inside)
        );
        for outcome in [
            board.contains_disc(&p(5, 5), 1.into(), policy),
            board.contains_segment(&p(4, 5), &p(6, 5), 1.into(), policy),
            board.contains_axis_aligned_box(&p(3, 3), &p(7, 7), policy),
        ] {
            assert_eq!(
                outcome.certified().unwrap().unwrap(),
                Classification::Decided(true)
            );
        }
        let inset = board.inset(1.into(), policy).certified().unwrap().unwrap();
        let Classification::Decided(inset) = inset else {
            panic!("exact inset must complete")
        };
        assert_eq!(inset.exterior_bounds().unwrap(), (p(1, 1), p(9, 9)));
        assert_eq!(
            inset
                .classify_point(&p(5, 5), PredicatePolicy::STRICT)
                .certified()
                .unwrap()
                .unwrap(),
            Classification::Decided(RegionPointLocation::Inside),
        );
    }
    #[cfg(feature = "dispatch-trace")]
    {
        let trace = hyperreal::dispatch_trace::snapshot_trace();
        assert_eq!(
            trace.path_count("real", "certified_sign_until", "structural-facts"),
            77
        );
        assert_eq!(trace.correlation_summary().approximation_events, 0);
    }
}

/// Check the inner strict refusal, enclosing approximate receipt and strict retry on the same carrier.
#[test]
fn nested_policy_scopes_report_consumption_and_restore_the_caller() {
    let board = board();
    let boundary = Point2::new(symbolic_zero(), 5.into());
    let outer = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        let strict = board.classify_point(&boundary, PredicatePolicy::STRICT);
        assert!(matches!(
            strict.certified().unwrap().unwrap(),
            Classification::Uncertain(_)
        ));
        board.contains_disc(&boundary, 0.into(), PredicatePolicy::APPROXIMATE_512)
    });
    assert_eq!(outer.certainty(), CurveCertainty::Approximate512Consumed);
    let inner = outer.into_unverified();
    assert_eq!(inner.certainty(), CurveCertainty::Approximate512Consumed);
    assert_eq!(
        inner.into_unverified().unwrap(),
        Classification::Decided(false)
    );
    assert!(matches!(
        board
            .classify_point(&boundary, PredicatePolicy::STRICT)
            .certified()
            .unwrap()
            .unwrap(),
        Classification::Uncertain(_),
    ));
}

/// Reject a zero-length query segment, then certify a valid disc on the same board.
#[test]
fn malformed_query_is_an_error_and_does_not_contaminate_later_receipts() {
    let board = board();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let outcome = board.contains_segment(&p(5, 5), &p(5, 5), 0.into(), policy);
        assert!(outcome.certified().unwrap().is_err());
        assert_eq!(
            board
                .contains_disc(&p(5, 5), 1.into(), policy)
                .certified()
                .unwrap()
                .unwrap(),
            Classification::Decided(true),
        );
    }
}

/// Exercise crossings and clearance against a square hole and semicircular cap using independent inside and outside cases.
#[test]
fn mixed_boundary_queries_preserve_holes_and_exact_receipts() {
    let policy = PredicatePolicy::STRICT;
    let line = |a, b| LinePathSegment::new(a, b, policy).unwrap().into();
    let board = BoardOutline {
        // A 10 by 10 rectangle capped by the upper radius-five semicircle.
        exterior: BoardContour::from_segments(vec![
            line(p(0, 0), p(10, 0)),
            line(p(10, 0), p(10, 10)),
            ExplicitCircularArc::new(
                p(5, 10),
                5.into(),
                p(10, 10),
                p(0, 10),
                ArcDirection::Ccw,
                policy,
            )
            .unwrap()
            .into(),
            line(p(0, 10), p(0, 0)),
        ]),
        cutouts: vec![BoardContour::polygon(vec![p(2, 2), p(4, 2), p(4, 4), p(2, 4)]).unwrap()],
    }
    .boundary_geometry(policy)
    .certified()
    .unwrap()
    .unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        assert_eq!(
            board
                .classify_point(&p(3, 3), policy)
                .certified()
                .unwrap()
                .unwrap(),
            Classification::Decided(RegionPointLocation::Outside),
        );
        for (outcome, expected) in [
            (board.contains_disc(&p(5, 14), 2.into(), policy), false),
            (board.contains_disc(&p(6, 6), 1.into(), policy), true),
            (
                board.contains_segment(&p(1, 3), &p(5, 3), 0.into(), policy),
                false,
            ),
            (
                board.contains_axis_aligned_box(&p(1, 1), &p(5, 5), policy),
                false,
            ),
            (
                board.contains_axis_aligned_box(&p(5, 5), &p(7, 7), policy),
                true,
            ),
        ] {
            assert_eq!(
                outcome.certified().unwrap().unwrap(),
                Classification::Decided(expected)
            );
        }
    }
}

/// Distinguish points one trillionth of a unit to either side of the left edge in both policies.
#[test]
fn exact_near_boundary_queries_are_not_merged_by_approximate_policy() {
    let board = board();
    let epsilon = (Real::one() / Real::from(1_000_000_000_000_i64)).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (x, expected) in [
            (epsilon.clone(), RegionPointLocation::Inside),
            (-epsilon.clone(), RegionPointLocation::Outside),
        ] {
            assert_eq!(
                board
                    .classify_point(&Point2::new(x, 5.into()), policy)
                    .certified()
                    .unwrap()
                    .unwrap(),
                Classification::Decided(expected),
            );
        }
    }
}

/// A malformed cutout identifies its authored index and retains the path constructor's cause.
#[test]
fn cutout_failure_exposes_curve_construction_source() {
    use std::error::Error;
    let mut outline = BoardOutline::rectangle(10.into(), 10.into()).unwrap();
    outline.cutouts.push(BoardContour::default());
    let error = outline
        .boundary_geometry(PredicatePolicy::STRICT)
        .certified()
        .unwrap()
        .unwrap_err();
    assert!(error.to_string().contains("board cutout 0"));
    let cause = error
        .source()
        .unwrap()
        .downcast_ref::<hypercurve::ExactCurveError>()
        .unwrap();
    assert!(matches!(
        cause,
        hypercurve::ExactCurveError::Invalid {
            operation: hypercurve::CurveOperation2::Construction,
            cause: hypercurve::CurveError::EmptyCurvePath,
            ..
        }
    ));
    assert!(!error.is_policy_blocked());
}

/// A zero-length segment has the same construction error inside and outside the substrate.
#[test]
fn invalid_segment_precedes_membership_and_retains_cause() {
    use std::error::Error;
    let board = board();
    for point in [p(20, 20), p(5, 5)] {
        let error = board
            .contains_segment(&point, &point, 0.into(), PredicatePolicy::STRICT)
            .certified()
            .unwrap()
            .unwrap_err();
        assert_eq!(
            error
                .source()
                .and_then(|e| e.downcast_ref::<hypercurve::CurveError>()),
            Some(&hypercurve::CurveError::ZeroLengthLine)
        );
    }
}

/// A negative radius cannot enlarge an inset or masquerade as positive squared clearance.
#[test]
fn negative_clearance_is_invalid_for_every_board_query() {
    let board = board();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        assert!(matches!(
            board.inset((-1).into(), policy).certified().unwrap(),
            Err(BoardBoundaryGeometryError::NegativeClearance)
        ));
        assert_eq!(
            board
                .contains_disc(&p(5, 5), (-1).into(), policy)
                .certified()
                .unwrap(),
            Err(BoardBoundaryGeometryError::NegativeClearance)
        );
        assert_eq!(
            board
                .contains_segment(&p(1, 1), &p(2, 2), (-1).into(), policy)
                .certified()
                .unwrap(),
            Err(BoardBoundaryGeometryError::NegativeClearance)
        );
    }
}

/// Rectangle corners declared as minimum and maximum must be ordered on both axes.
#[test]
fn reversed_box_cannot_hide_an_enclosed_cutout() {
    let mut outline = BoardOutline::rectangle(10.into(), 10.into()).unwrap();
    outline
        .cutouts
        .push(BoardContour::polygon(vec![p(3, 3), p(4, 3), p(4, 4), p(3, 4)]).unwrap());
    let board = outline
        .boundary_geometry(PredicatePolicy::STRICT)
        .certified()
        .unwrap()
        .unwrap();
    for (min, max) in [
        (p(8, 1), p(1, 8)),
        (p(1, 8), p(8, 1)),
        (p(20, 20), p(20, 21)),
    ] {
        assert_eq!(
            board
                .contains_axis_aligned_box(&min, &max, PredicatePolicy::STRICT)
                .certified()
                .unwrap(),
            Err(BoardBoundaryGeometryError::InvalidBox)
        );
    }
}

/// Eroding a square to zero area returns a usable empty region.
#[test]
fn collapsed_inset_stays_a_queryable_empty_substrate() {
    let Classification::Decided(empty) = board()
        .inset(5.into(), PredicatePolicy::STRICT)
        .certified()
        .unwrap()
        .unwrap()
    else {
        panic!("the exact square collapse must be decided");
    };
    assert!(empty.region().is_empty());
    assert!(
        matches!(empty.inset(1.into(), PredicatePolicy::STRICT).certified().unwrap(), Ok(Classification::Decided(next)) if next.region().is_empty())
    );
    assert!(matches!(
        empty
            .inset((-1).into(), PredicatePolicy::STRICT)
            .certified()
            .unwrap(),
        Err(BoardBoundaryGeometryError::NegativeClearance)
    ));
    assert!(empty.contour_paths().is_empty());
    assert_eq!(
        empty.exterior_bounds(),
        Err(hypercircuit::BoardBoundaryGeometryError::EmptyBounds)
    );
    assert_eq!(
        empty
            .contains_disc(&p(5, 5), 1.into(), PredicatePolicy::STRICT)
            .certified()
            .unwrap()
            .unwrap(),
        Classification::Decided(false)
    );
    assert_eq!(
        empty
            .classify_point(&p(5, 5), PredicatePolicy::STRICT)
            .certified()
            .unwrap()
            .unwrap(),
        Classification::Decided(RegionPointLocation::Outside)
    );
}

/// Bounds after eroding a two-lobed substrate include both surviving components.
#[test]
fn disconnected_inset_bounds_enclose_both_lobes() {
    let points = [
        (0, 0),
        (8, 0),
        (8, 3),
        (12, 3),
        (12, 0),
        (20, 0),
        (20, 8),
        (12, 8),
        (12, 5),
        (8, 5),
        (8, 8),
        (0, 8),
    ];
    let substrate = BoardOutline {
        exterior: BoardContour::polygon(points.map(|(x, y)| p(x, y)).into()).unwrap(),
        cutouts: vec![],
    }
    .boundary_geometry(PredicatePolicy::STRICT)
    .certified()
    .unwrap()
    .unwrap();
    let Classification::Decided(inset) = substrate
        .inset(2.into(), PredicatePolicy::STRICT)
        .certified()
        .unwrap()
        .unwrap()
    else {
        panic!("the fixture must produce an exact inset");
    };
    assert_eq!(inset.contour_paths().len(), 2);
    for (point, expected) in [
        (p(4, 4), RegionPointLocation::Inside),
        (p(16, 4), RegionPointLocation::Inside),
        (p(10, 4), RegionPointLocation::Outside),
    ] {
        assert_eq!(
            inset
                .classify_point(&point, PredicatePolicy::STRICT)
                .certified()
                .unwrap()
                .unwrap(),
            Classification::Decided(expected)
        );
    }
    assert_eq!(inset.exterior_bounds().unwrap(), (p(2, 2), p(18, 6)));
}

/// The caller's ambient policy cannot silently qualify a strict board construction.
#[test]
fn boundary_construction_scopes_path_joins_and_reports_consumption() {
    let policy = PredicatePolicy::STRICT;
    let line = |a, b| LinePathSegment::new(a, b, policy).unwrap().into();
    let outline = BoardOutline {
        exterior: BoardContour::from_segments(vec![
            line(p(0, 0), p(10, 0)),
            line(p(10, 0), p(10, 10)),
            line(p(10, 10), p(0, 10)),
            line(
                Point2::new(0.into(), Real::from(10) + symbolic_zero()),
                p(0, 0),
            ),
        ]),
        cutouts: vec![],
    };
    let nested = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        outline.boundary_geometry(policy)
    });
    let error = nested
        .certified()
        .unwrap()
        .certified()
        .unwrap()
        .unwrap_err();
    assert!(error.is_policy_blocked(), "{error:?}");
    let approximate = outline.boundary_geometry(PredicatePolicy::APPROXIMATE_512);
    assert_eq!(
        approximate.certainty(),
        CurveCertainty::Approximate512Consumed
    );
    // The terminal resolves the join. Region admission can still require an
    // exact sign, and that later blocker must retain the earlier receipt.
    match approximate.into_unverified() {
        Ok(board) => assert_eq!(
            board
                .classify_point(&p(5, 5), policy)
                .certified()
                .unwrap()
                .unwrap(),
            Classification::Decided(RegionPointLocation::Inside),
        ),
        Err(BoardBoundaryGeometryError::Exact {
            context,
            source: hypercurve::ExactCurveError::Blocked(blocker),
        }) => {
            assert_eq!(context, "board outline");
            assert_eq!(
                blocker.operation(),
                hypercurve::CurveOperation2::Construction
            );
            assert_eq!(blocker.reason(), hypercurve::UncertaintyReason::RealSign);
        }
        Err(error) => panic!("unexpected board admission error {error:?}"),
    }
    let exact = BoardOutline::rectangle(10.into(), 10.into()).unwrap();
    for policy in [policy, PredicatePolicy::APPROXIMATE_512] {
        let geometry = exact
            .boundary_geometry(policy)
            .certified()
            .unwrap()
            .unwrap();
        assert_eq!(geometry.exterior_bounds().unwrap(), (p(0, 0), p(10, 10)));
    }
}

/// A later exact point query cannot upgrade an inset admitted using a terminal
/// decision. The outer receipt keeps the dependency even after the source drops.
#[test]
fn inset_chain_keeps_the_original_qualification() {
    let chain = board()
        .inset(symbolic_zero(), PredicatePolicy::APPROXIMATE_512)
        .map(|result| {
            let Classification::Decided(inset) = result.unwrap() else {
                panic!("the zero inset should retain the original square");
            };
            inset.classify_point(&p(5, 5), PredicatePolicy::STRICT)
        });
    assert_eq!(chain.certainty(), CurveCertainty::Approximate512Consumed);
    let query = chain.as_unverified();
    assert!(query.is_certified());
    assert_eq!(
        query.as_unverified(),
        &Ok(Classification::Decided(RegionPointLocation::Inside))
    );
    assert!(chain.certified().is_none());
}

/// Check both strict order constraints before declaring the box domain undecided.
/// A certified reversal or collapse of either axis is sufficient for rejection.
#[test]
fn boundary_invalid_extent_overrides_unresolved_axis() {
    let board = board();
    let x = Real::from(5) + symbolic_zero();
    for policy in [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT] {
        for y in [5, 6] {
            let min = Point2::new(x.clone(), Real::from(y));
            assert_eq!(
                board
                    .contains_axis_aligned_box(&min, &p(5, 5), policy)
                    .certified()
                    .unwrap(),
                Err(BoardBoundaryGeometryError::InvalidBox)
            );
        }
        let min = Point2::new(x.clone(), Real::from(4));
        assert_eq!(
            board
                .contains_axis_aligned_box(&min, &p(5, 5), policy)
                .certified()
                .unwrap(),
            Ok(Classification::Uncertain(
                hypercurve::UncertaintyReason::Ordering
            ))
        );
    }
}

/// Hyperpath admits point segments, so collapsed dimensions survive authoring.
/// Both the structural check and promotion to a filled board must still reject them.
#[test]
fn boundary_zero_dimensions_retain_collapsed_edges() {
    for (w, h) in [(0, 5), (5, 0), (0, 0)] {
        let outline = BoardOutline::rectangle(Real::from(w), Real::from(h)).unwrap();
        assert_eq!(outline.exterior.segments().len(), 4);
        assert!(!outline.exterior.is_valid());
        let failed = outline
            .boundary_geometry(PredicatePolicy::STRICT)
            .certified()
            .unwrap()
            .unwrap_err();
        assert!(matches!(
            failed,
            BoardBoundaryGeometryError::Primitive {
                source: hypercurve::CurveError::ZeroLengthLine,
                ..
            }
        ));
    }
}
