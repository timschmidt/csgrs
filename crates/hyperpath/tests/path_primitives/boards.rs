//! Check trace containment and clearance to straight and curved board edges.

use super::*;

/// Retain rational opposite corners and distinguish reversed horizontal and vertical
/// bounds.
#[test]
fn pcb_board_outline_rejects_reversed_bounds() {
    use hyperpath::BoardBoundsError;

    let board = strict_new!(PcbBoardOutline; p(0, 0), p(20, 10)).unwrap();

    assert_eq!(board.min(), &p(0, 0));
    assert_eq!(board.max(), &p(20, 10));
    assert!(board.exact_facts().all_exact_rational);
    assert_eq!(
        strict_new!(PcbBoardOutline; p(10, 0), p(0, 10)).unwrap_err(),
        BoardBoundsError::Reversed(Axis::X)
    );
    assert_eq!(
        strict_new!(PcbBoardOutline; p(0, 10), p(10, 0)).unwrap_err(),
        BoardBoundsError::Reversed(Axis::Y)
    );
}

/// The slanted board has four rational vertices and counterclockwise orientation. Reject
/// short, flat and concave contours.
#[test]
fn pcb_convex_board_outline_validates_orientation_and_convexity() {
    let board =
        strict_new!(PcbConvexBoardOutline; vec![p(0, 0), p(20, 0), p(25, 10), p(0, 10)]).unwrap();

    assert_eq!(board.vertices().len(), 4);
    assert_eq!(
        board.orientation(),
        BoardContourOrientation::CounterClockwise
    );
    assert!(board.exact_facts().all_exact_rational);
    assert_eq!(
        strict_new!(PcbConvexBoardOutline; vec![p(0, 0), p(1, 0)]).unwrap_err(),
        BoardContourError::TooFewVertices
    );
    assert_eq!(
        strict_new!(PcbConvexBoardOutline; vec![p(0, 0), p(1, 0), p(2, 0)]).unwrap_err(),
        BoardContourError::DegenerateArea
    );
    assert_eq!(
        strict_new!(PcbConvexBoardOutline; vec![p(0, 0), p(2, 0), p(1, 1), p(2, 2), p(0, 2)])
            .unwrap_err(),
        BoardContourError::NonConvex
    );
}

/// Retain an eight-vertex notched board with rational coordinates. Reject a diagonal and
/// a crossing with distinct contour errors.
#[test]
fn pcb_orthogonal_board_outline_validates_nonconvex_simple_contours() {
    let board = strict_new!(PcbOrthogonalBoardOutline; vec![
        p(0, 0),
        p(20, 0),
        p(20, 10),
        p(12, 10),
        p(12, 4),
        p(8, 4),
        p(8, 10),
        p(0, 10),
    ])
    .unwrap();

    assert_eq!(board.vertices().len(), 8);
    assert_eq!(
        board.orientation(),
        BoardContourOrientation::CounterClockwise
    );
    assert!(board.exact_facts().all_exact_rational);
    assert_eq!(
        strict_new!(PcbOrthogonalBoardOutline; vec![p(0, 0), p(2, 0), p(3, 1), p(0, 1)])
            .unwrap_err(),
        BoardContourError::NonOrthogonal
    );
    assert_eq!(
        strict_new!(PcbOrthogonalBoardOutline; vec![
            p(0, 0),
            p(4, 0),
            p(4, 4),
            p(2, 4),
            p(2, -1),
            p(0, -1),
        ])
        .unwrap_err(),
        BoardContourError::SelfIntersecting
    );
}

/// A central trace fits the slanted board. Reject insufficient bottom clearance and a
/// zero-width segment extending past the sloping boundary.
#[test]
fn pcb_trace_convex_board_clearance_certifies_slanted_edge_gap() {
    let board =
        strict_new!(PcbConvexBoardOutline; vec![p(0, 0), p(20, 0), p(25, 10), p(0, 10)]).unwrap();
    let centered = trace(1, 0, p(5, 5), p(10, 5), 2);
    let near_bottom = trace(1, 0, p(5, 1), p(10, 1), 2);
    let outside_slant = trace(1, 0, p(24, 9), p(25, 9), 0);

    assert_eq!(
        check_trace_convex_board_clearance(&centered, &board, &r(1), PredicatePolicy::STRICT)
            .status,
        ClearanceStatus::CertifiedClear
    );
    assert_eq!(
        check_trace_convex_board_clearance(&near_bottom, &board, &r(1), PredicatePolicy::STRICT)
            .status,
        ClearanceStatus::ClearanceViolation
    );
    assert_eq!(
        check_trace_convex_board_clearance(&outside_slant, &board, &r(0), PredicatePolicy::STRICT)
            .status,
        ClearanceStatus::ClearanceViolation
    );
}

/// Check clearance below a notch. Reject a nearby wide trace, a crossing with both ends
/// inside and a segment entirely in the cutout.
#[test]
fn pcb_trace_orthogonal_board_clearance_handles_nonconvex_notches_exactly() {
    let board = strict_new!(PcbOrthogonalBoardOutline; vec![
        p(0, 0),
        p(20, 0),
        p(20, 10),
        p(12, 10),
        p(12, 4),
        p(8, 4),
        p(8, 10),
        p(0, 10),
    ])
    .unwrap();
    let clear = trace(1, 0, p(2, 2), p(18, 2), 2);
    let near_notch = trace(1, 0, p(6, 5), p(7, 5), 2);
    let crossing_notch = trace(1, 0, p(6, 5), p(14, 5), 0);
    let outside_notch = trace(1, 0, p(9, 6), p(11, 6), 0);

    assert_eq!(
        check_trace_orthogonal_board_clearance(&clear, &board, &r(1), PredicatePolicy::STRICT)
            .status,
        ClearanceStatus::CertifiedClear
    );
    assert_eq!(
        check_trace_orthogonal_board_clearance(&near_notch, &board, &r(1), PredicatePolicy::STRICT)
            .status,
        ClearanceStatus::ClearanceViolation
    );
    assert_eq!(
        check_trace_orthogonal_board_clearance(
            &crossing_notch,
            &board,
            &r(0),
            PredicatePolicy::STRICT
        )
        .status,
        ClearanceStatus::ClearanceViolation
    );
    assert_eq!(
        check_trace_orthogonal_board_clearance(
            &outside_notch,
            &board,
            &r(0),
            PredicatePolicy::STRICT
        )
        .status,
        ClearanceStatus::ClearanceViolation
    );
}

/// Retain signed axis gaps of three, one and minus one while distinguishing sufficient
/// space, copper at the edge and a centerline outside.
#[test]
fn pcb_trace_board_clearance_certifies_inside_gap_and_edge_violation() {
    let board = strict_new!(PcbBoardOutline; p(0, 0), p(20, 10)).unwrap();
    let centered = trace(1, 0, p(3, 5), p(17, 5), 2);
    let near_edge = trace(1, 0, p(1, 5), p(17, 5), 2);
    let outside = trace(1, 0, p(-1, 5), p(17, 5), 2);

    let clear = check_trace_board_clearance(&centered, &board, &r(2), PredicatePolicy::STRICT);
    assert_eq!(clear.status, ClearanceStatus::CertifiedClear);
    assert_eq!(clear.axis_gap, Some(r(3)));

    let violation = check_trace_board_clearance(&near_edge, &board, &r(1), PredicatePolicy::STRICT);
    assert_eq!(violation.status, ClearanceStatus::ClearanceViolation);
    assert_eq!(violation.axis_gap, Some(r(1)));

    let outside_report =
        check_trace_board_clearance(&outside, &board, &r(0), PredicatePolicy::STRICT);
    assert_eq!(outside_report.status, ClearanceStatus::ClearanceViolation);
    assert_eq!(outside_report.axis_gap, Some(r(-1)));
}

/// Reject a negative board radius before testing trace or pad containment.
#[test]
fn pcb_circular_board_outline_rejects_negative_radius() {
    let error = strict_new!(PcbCircularBoardOutline; p(0, 0), r(-1))
        .expect_err("negative circular board radius must be rejected");
    assert_eq!(error, hyperpath::DimensionError::Negative);
}

/// Both diagonal endpoints lie at radius five. A width-two trace inside radius ten
/// leaves exactly four units of clearance.
#[test]
fn pcb_trace_circular_board_clearance_certifies_diagonal_endpoint_radius() {
    let board = strict_new!(PcbCircularBoardOutline; p(0, 0), r(10)).unwrap();
    let trace = trace(1, 0, p(-3, -4), p(3, 4), 2);

    let tangent =
        check_trace_circular_board_clearance(&trace, &board, &r(4), PredicatePolicy::STRICT);
    assert_eq!(tangent.status, ClearanceStatus::CertifiedClear);

    let violation =
        check_trace_circular_board_clearance(&trace, &board, &r(5), PredicatePolicy::STRICT);
    assert_eq!(violation.status, ClearanceStatus::ClearanceViolation);
}

/// A point trace of radius four exceeds a radius-three board. Squaring the negative
/// allowance must never admit it.
#[test]
fn pcb_trace_circular_board_clearance_rejects_impossible_allowance_before_squaring() {
    let board = strict_new!(PcbCircularBoardOutline; p(0, 0), r(3)).unwrap();
    let trace = trace(1, 0, p(0, 0), p(0, 0), 8);

    let report =
        check_trace_circular_board_clearance(&trace, &board, &r(0), PredicatePolicy::STRICT);
    assert_eq!(report.status, ClearanceStatus::ClearanceViolation);
}

/// A pad centered five units from the disk center leaves clearance three after
/// subtracting its radius. The predicate omits a numeric gap.
#[test]
fn pcb_circular_pad_circular_board_clearance_uses_exact_center_radius_sum() {
    let board = strict_new!(PcbCircularBoardOutline; p(0, 0), r(10)).unwrap();
    let pad = strict_new!(PcbCircularPad; NetId(1), TraceLayer(0), p(3, 4), r(4)).unwrap();

    let tangent =
        check_circular_pad_circular_board_clearance(&pad, &board, &r(3), PredicatePolicy::STRICT);
    assert_eq!(tangent.status, ClearanceStatus::CertifiedClear);
    assert_eq!(tangent.copper_gap, None);

    let violation =
        check_circular_pad_circular_board_clearance(&pad, &board, &r(4), PredicatePolicy::STRICT);
    assert_eq!(violation.status, ClearanceStatus::ClearanceViolation);
}

/// Reject a negative diameter. A positive capsule retains both spine endpoints, its
/// diameter and rational nondegeneracy facts.
#[test]
fn pcb_obround_board_outline_rejects_negative_diameter_and_retains_facts() {
    let spine = strict_segment!(p(0, 0), p(20, 0));
    let error = strict_new!(PcbObroundBoardOutline; spine.clone(), r(-1))
        .expect_err("negative obround board diameter must be rejected");
    assert_eq!(error, hyperpath::DimensionError::Negative);

    let board = strict_new!(PcbObroundBoardOutline; spine, r(10)).unwrap();
    assert_eq!(board.spine().start(), &p(0, 0));
    assert_eq!(board.spine().end(), &p(20, 0));
    assert_eq!(board.diameter(), &r(10));
    assert!(board.facts().exact.all_exact_rational);
    assert_eq!(board.facts().degenerate_spine, Some(false));
}

/// Erode the capsule by the required gap and trace radius. Check equality along the side
/// and at both caps, then exceed the side allowance.
#[test]
fn pcb_trace_obround_board_clearance_uses_exact_capsule_erosion() {
    let board =
        strict_new!(PcbObroundBoardOutline; strict_segment!(p(0, 0), p(20, 0)), r(10)).unwrap();
    let centered = trace(1, 0, p(2, 1), p(18, 1), 2);
    let cap_inside = trace(1, 0, p(-2, 0), p(22, 0), 0);
    let outside_side = trace(1, 0, p(2, 2), p(18, 2), 2);

    let tangent =
        check_trace_obround_board_clearance(&centered, &board, &r(3), PredicatePolicy::STRICT);
    assert_eq!(tangent.status, ClearanceStatus::CertifiedClear);
    assert_eq!(tangent.axis_gap, None);

    let cap_tangent =
        check_trace_obround_board_clearance(&cap_inside, &board, &r(3), PredicatePolicy::STRICT);
    assert_eq!(cap_tangent.status, ClearanceStatus::CertifiedClear);

    let violation =
        check_trace_obround_board_clearance(&outside_side, &board, &r(3), PredicatePolicy::STRICT);
    assert_eq!(violation.status, ClearanceStatus::ClearanceViolation);
}

/// A point trace wider than the capsule fails even on the spine. The available radius is
/// negative before squaring.
#[test]
fn pcb_obround_board_rejects_impossible_allowance_before_squaring() {
    let board =
        strict_new!(PcbObroundBoardOutline; strict_segment!(p(0, 0), p(20, 0)), r(4)).unwrap();
    let trace = trace(1, 0, p(10, 0), p(10, 0), 6);

    let report =
        check_trace_obround_board_clearance(&trace, &board, &r(0), PredicatePolicy::STRICT);
    assert_eq!(report.status, ClearanceStatus::ClearanceViolation);
}

/// A pad one unit in radius touches the capsule side four units from the spine. Only
/// zero clearance passes and the gap remains absent.
#[test]
fn pcb_circular_pad_obround_board_clearance_uses_exact_center_to_spine_distance() {
    let board =
        strict_new!(PcbObroundBoardOutline; strict_segment!(p(0, 0), p(20, 0)), r(10)).unwrap();
    let pad = strict_new!(PcbCircularPad; NetId(1), TraceLayer(0), p(10, 4), r(2)).unwrap();

    let tangent =
        check_circular_pad_obround_board_clearance(&pad, &board, &r(0), PredicatePolicy::STRICT);
    assert_eq!(tangent.status, ClearanceStatus::CertifiedClear);
    assert_eq!(tangent.copper_gap, None);

    let violation =
        check_circular_pad_obround_board_clearance(&pad, &board, &r(1), PredicatePolicy::STRICT);
    assert_eq!(violation.status, ClearanceStatus::ClearanceViolation);
}

/// Collapsing a capsule spine to a point must agree with a disk at the exact pad
/// clearance and one unit beyond it.
#[test]
fn degenerate_obround_board_matches_circular_board_for_exact_pad_clearance() {
    let obround =
        strict_new!(PcbObroundBoardOutline; strict_segment!(p(0, 0), p(0, 0)), r(20)).unwrap();
    let circular = strict_new!(PcbCircularBoardOutline; p(0, 0), r(10)).unwrap();
    let pad = strict_new!(PcbCircularPad; NetId(1), TraceLayer(0), p(3, 4), r(4)).unwrap();

    assert_eq!(obround.facts().degenerate_spine, Some(true));
    for (rule, expected) in [
        (3, ClearanceStatus::CertifiedClear),
        (4, ClearanceStatus::ClearanceViolation),
    ] {
        let capsule = check_circular_pad_obround_board_clearance(
            &pad,
            &obround,
            &r(rule),
            PredicatePolicy::STRICT,
        );
        let disk = check_circular_pad_circular_board_clearance(
            &pad,
            &circular,
            &r(rule),
            PredicatePolicy::STRICT,
        );
        assert_eq!(disk.status, expected);
        assert_eq!(capsule.status, expected);
        assert_eq!(disk.copper_gap, None);
        assert_eq!(capsule.copper_gap, None);
    }
}

/// Propagate a failed board construction through the standard error trait.
/// Keep invalid geometry distinguishable from a missing contour proof.
#[test]
fn contour_errors_preserve_their_variants_across_boxed_results() {
    use std::error::Error;

    let build = || -> Result<PcbConvexBoardOutline, Box<dyn Error>> {
        Ok(strict_new!(PcbConvexBoardOutline; vec![p(0, 0), p(1, 0), p(2, 0)])?)
    };
    let failure = build().unwrap_err();
    assert_eq!(
        failure.downcast_ref::<BoardContourError>(),
        Some(&BoardContourError::DegenerateArea)
    );
    assert_eq!(failure.to_string(), "contour has zero signed area");
    let unresolved: Box<dyn Error> = BoardContourError::UnknownOrientation.into();
    assert_eq!(
        unresolved.downcast_ref::<BoardContourError>(),
        Some(&BoardContourError::UnknownOrientation)
    );
    assert_eq!(unresolved.to_string(), "contour validation is unresolved");
}

/// The triangle lies below 3x + 4y = 120. The line through (13, 14)
/// and (17, 11) sits exactly five units inside. Move one endpoint a
/// fifth of a unit closer in perpendicular distance and check both
/// windings and traversals. The other two sides have slack throughout.
#[test]
fn convex_board_slope_uses_signed_distance_and_half_the_trace_width() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for corners in [
            vec![p(0, 0), p(40, 0), p(0, 30)],
            vec![p(0, 30), p(40, 0), p(0, 0)],
        ] {
            let board = PcbConvexBoardOutline::new(corners, policy).unwrap();
            for (end, rule, expected) in [
                (p(17, 11), r(4), ClearanceStatus::CertifiedClear),
                (
                    p(17, 11),
                    rq(4001, 1000),
                    ClearanceStatus::ClearanceViolation,
                ),
                (p(16, 12), rq(19, 5), ClearanceStatus::CertifiedClear),
                (p(16, 12), r(4), ClearanceStatus::ClearanceViolation),
                (p(32, 12), r(0), ClearanceStatus::ClearanceViolation),
            ] {
                for (a, b) in [(p(13, 14), end.clone()), (end, p(13, 14))] {
                    let wire = trace(1, 0, a, b, 2);
                    let report = check_trace_convex_board_clearance(&wire, &board, &rule, policy);
                    assert_eq!(report.status, expected);
                    assert_eq!(report.axis_gap, None);
                    assert_eq!(report.centerline_intersection, None);
                }
            }
        }
    }
}
