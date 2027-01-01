//! Check trace clearance to curved, polygonal and rotated pad footprints.

use super::*;

/// The lower pad edge lies five units above the centerline. After accounting for trace
/// width the largest admissible gap is four.
#[test]
fn pcb_trace_rect_pad_clearance_certifies_non_circular_pad_gap() {
    let trace = trace(1, 0, p(0, 0), p(10, 0), 2);
    let pad = strict_new!(PcbRectPad; NetId(2), TraceLayer(0), p(5, 6), r(4), r(2)).unwrap();

    let clear = check_trace_rect_pad_clearance(&trace, &pad, &r(4), PredicatePolicy::STRICT);
    assert_eq!(clear.status, ClearanceStatus::CertifiedClear);

    let violation = check_trace_rect_pad_clearance(&trace, &pad, &r(5), PredicatePolicy::STRICT);
    assert_eq!(violation.status, ClearanceStatus::ClearanceViolation);
}

/// A rectangular pad reaching the trace centerline violates the no-short rule even at
/// zero clearance.
#[test]
fn pcb_trace_rect_pad_clearance_reports_overlap() {
    let trace = trace(1, 0, p(0, 0), p(10, 0), 2);
    let pad = strict_new!(PcbRectPad; NetId(2), TraceLayer(0), p(5, 1), r(4), r(2)).unwrap();

    let report = check_trace_rect_pad_clearance(&trace, &pad, &r(0), PredicatePolicy::STRICT);
    assert_eq!(report.status, ClearanceStatus::NoShortViolation);
}

/// Compare the five-unit gap along the flat side with a three-unit gap at the rounded
/// corner, where the nearest centerline point is a trace endpoint.
#[test]
fn pcb_trace_rounded_rect_pad_clearance_certifies_corner_radius_gap() {
    let trace = trace(1, 0, p(0, 0), p(10, 0), 2);
    let pad =
        strict_new!(PcbRoundedRectPad; NetId(2), TraceLayer(0), p(5, 8), r(6), r(4), r(1)).unwrap();

    let tangent =
        check_trace_rounded_rect_pad_clearance(&trace, &pad, &r(5), PredicatePolicy::STRICT);
    assert_eq!(tangent.status, ClearanceStatus::CertifiedClear);

    let violation =
        check_trace_rounded_rect_pad_clearance(&trace, &pad, &r(6), PredicatePolicy::STRICT);
    assert_eq!(violation.status, ClearanceStatus::ClearanceViolation);

    // The nearest point on the inner rectangle is (3, 7). The endpoint
    // distance is five, leaving three after subtracting both unit radii.
    let corner = self::trace(1, 0, p(-5, 3), p(0, 3), 2);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let gap = |d| check_trace_rounded_rect_pad_clearance(&corner, &pad, &r(d), policy).status;
        assert_eq!(gap(3), ClearanceStatus::CertifiedClear);
        assert_eq!(gap(4), ClearanceStatus::ClearanceViolation);
    }
}

/// Check copper overlap both under the flat edge and diagonally across the lower-left
/// corner of the rounded pad.
#[test]
fn pcb_trace_rounded_rect_pad_clearance_reports_corner_overlap() {
    let trace = trace(1, 0, p(0, 0), p(10, 0), 2);
    let pad =
        strict_new!(PcbRoundedRectPad; NetId(2), TraceLayer(0), p(5, 2), r(6), r(4), r(1)).unwrap();

    let report =
        check_trace_rounded_rect_pad_clearance(&trace, &pad, &r(0), PredicatePolicy::STRICT);
    assert_eq!(report.status, ClearanceStatus::NoShortViolation);

    // The endpoint (2, 0) is √2 from the corner center (3, 1).
    let corner = self::trace(1, 0, p(-5, 0), p(2, 0), 2);
    assert_eq!(
        check_trace_rounded_rect_pad_clearance(&corner, &pad, &r(0), PredicatePolicy::STRICT)
            .status,
        ClearanceStatus::NoShortViolation
    );
}

/// With zero corner radius the rounded and sharp rectangles give the same status at
/// their exact spacing threshold.
#[test]
fn pcb_rounded_rect_pad_zero_radius_matches_rect_pad_predicate() {
    let trace = trace(1, 0, p(0, 0), p(10, 0), 2);
    let rect = strict_new!(PcbRectPad; NetId(2), TraceLayer(0), p(5, 6), r(4), r(2)).unwrap();
    let rounded =
        strict_new!(PcbRoundedRectPad; NetId(2), TraceLayer(0), p(5, 6), r(4), r(2), r(0)).unwrap();

    let rect_report = check_trace_rect_pad_clearance(&trace, &rect, &r(4), PredicatePolicy::STRICT);
    let rounded_report =
        check_trace_rounded_rect_pad_clearance(&trace, &rounded, &r(4), PredicatePolicy::STRICT);
    assert_eq!(rect_report.status, pad_spacing::spacing(0, 10, 2, 4));
    assert_eq!(rounded_report.status, rect_report.status);
}

/// A four-unit square with radius-two corners gives the same clearance status as a disk
/// of diameter four.
#[test]
fn pcb_rounded_square_with_half_radius_matches_circular_pad_predicate() {
    let trace = trace(1, 0, p(0, 0), p(10, 0), 2);
    let circular = strict_new!(PcbCircularPad; NetId(2), TraceLayer(0), p(5, 6), r(4)).unwrap();
    let rounded =
        strict_new!(PcbRoundedRectPad; NetId(2), TraceLayer(0), p(5, 6), r(4), r(4), r(2)).unwrap();

    let circular_report =
        check_trace_pad_clearance(&trace, &circular, &r(3), PredicatePolicy::STRICT);
    let rounded_report =
        check_trace_rounded_rect_pad_clearance(&trace, &rounded, &r(3), PredicatePolicy::STRICT);
    assert_eq!(circular_report.status, pad_spacing::spacing(0, 12, 6, 3));
    assert_eq!(rounded_report.status, circular_report.status);
}

/// Reject both a negative corner radius and a radius exceeding half the shorter side.
#[test]
fn pcb_rounded_rect_pad_rejects_invalid_radius() {
    let negative =
        strict_new!(PcbRoundedRectPad; NetId(1), TraceLayer(0), p(0, 0), r(4), r(2), r(-1))
            .expect_err("negative rounded rectangular pad radius must be rejected");
    assert_eq!(negative, RectPadError::Invalid(RectPadCheck::CornerRadius));

    let too_large =
        strict_new!(PcbRoundedRectPad; NetId(1), TraceLayer(0), p(0, 0), r(4), r(2), r(2))
            .expect_err("radius larger than half of a pad extent must be rejected");
    assert_eq!(
        too_large,
        RectPadError::Invalid(RectPadCheck::CornerFitsHeight)
    );
}

/// Two parallel spines eight units apart leave six units after subtracting both radii.
/// Check the threshold and a stricter rule.
#[test]
fn pcb_trace_obround_pad_clearance_certifies_general_spine_gap() {
    let trace = trace(1, 0, p(0, 8), p(10, 8), 2);
    let pad = strict_new!(PcbObroundPad;
        NetId(2),
        TraceLayer(0),
        strict_segment!(p(0, 0), p(10, 0)),
        r(2),
    )
    .unwrap();

    let tangent = check_trace_obround_pad_clearance(&trace, &pad, &r(6), PredicatePolicy::STRICT);
    assert_eq!(tangent.status, ClearanceStatus::CertifiedClear);

    let violation = check_trace_obround_pad_clearance(&trace, &pad, &r(7), PredicatePolicy::STRICT);
    assert_eq!(violation.status, ClearanceStatus::ClearanceViolation);
}

/// A vertical spine and a diagonal spine each cross the horizontal trace. Both must
/// report a short.
#[test]
fn pcb_trace_obround_pad_clearance_reports_diagonal_spine_overlap() {
    let trace = trace(1, 0, p(0, 0), p(10, 0), 2);
    let pad = strict_new!(PcbObroundPad;
        NetId(2),
        TraceLayer(0),
        strict_segment!(p(5, -5), p(5, 5)),
        r(2),
    )
    .unwrap();

    let report = check_trace_obround_pad_clearance(&trace, &pad, &r(0), PredicatePolicy::STRICT);
    assert_eq!(report.status, ClearanceStatus::NoShortViolation);

    let diagonal = strict_new!(PcbObroundPad;
        NetId(2), TraceLayer(0), strict_segment!(p(0, -5), p(10, 5)), r(2)
    )
    .unwrap();
    assert_eq!(
        check_trace_obround_pad_clearance(&trace, &diagonal, &r(0), PredicatePolicy::STRICT).status,
        ClearanceStatus::NoShortViolation
    );
}

/// A point spine yields a circular footprint. Verify the degeneracy fact and compare
/// clearance at the three-unit boundary and one unit beyond it.
#[test]
fn pcb_degenerate_obround_pad_matches_circular_pad_predicate() {
    let trace = trace(1, 0, p(0, 6), p(10, 6), 2);
    let circular = strict_new!(PcbCircularPad; NetId(2), TraceLayer(0), p(5, 0), r(4)).unwrap();
    let obround = strict_new!(PcbObroundPad;
        NetId(2),
        TraceLayer(0),
        strict_segment!(p(5, 0), p(5, 0)),
        r(4),
    )
    .unwrap();

    assert_eq!(obround.facts().degenerate_spine, Some(true));
    for rule in [3, 4] {
        let expected = pad_spacing::spacing(0, 12, 6, rule);
        let capsule =
            check_trace_obround_pad_clearance(&trace, &obround, &r(rule), PredicatePolicy::STRICT);
        let disk = check_trace_pad_clearance(&trace, &circular, &r(rule), PredicatePolicy::STRICT);
        assert_eq!(capsule.status, expected);
        assert_eq!(disk.status, expected);
    }
}

/// Even a valid spine cannot admit a negative sweep diameter.
#[test]
fn pcb_obround_pad_rejects_negative_diameter() {
    let error = strict_new!(PcbObroundPad;
        NetId(2),
        TraceLayer(0),
        strict_segment!(p(0, 0), p(1, 0)),
        r(-1),
    )
    .expect_err("negative obround pad diameter must be rejected");
    assert_eq!(error, hyperpath::DimensionError::Negative);
}

/// Preserve a clockwise diamond. Distinguish insufficient vertices, collinearity and a
/// concave turn.
#[test]
fn pcb_convex_pad_validates_strict_convexity() {
    let diamond = strict_new!(PcbConvexPad;
        NetId(2),
        TraceLayer(0),
        vec![p(0, 5), p(5, 0), p(0, -5), p(-5, 0)],
    )
    .unwrap();
    assert_eq!(diamond.orientation(), BoardContourOrientation::Clockwise);
    assert_eq!(diamond.vertices(), &[p(0, 5), p(5, 0), p(0, -5), p(-5, 0)]);

    let too_few = strict_new!(PcbConvexPad; NetId(2), TraceLayer(0), vec![p(0, 0), p(1, 0)])
        .expect_err("two vertices cannot define a convex pad");
    assert_eq!(too_few, BoardContourError::TooFewVertices);

    let collinear =
        strict_new!(PcbConvexPad; NetId(2), TraceLayer(0), vec![p(0, 0), p(1, 0), p(2, 0)])
            .expect_err("zero-area pad must be rejected");
    assert_eq!(collinear, BoardContourError::DegenerateArea);

    let nonconvex = strict_new!(PcbConvexPad;
        NetId(2),
        TraceLayer(0),
        vec![p(0, 0), p(4, 0), p(1, 1), p(0, 4)],
    )
    .expect_err("concave pad must be rejected");
    assert_eq!(nonconvex, BoardContourError::NonConvex);
}

/// The top vertex of the diamond is five units from the trace axis. Its clearance after
/// the sweep is four.
#[test]
fn pcb_trace_convex_pad_clearance_certifies_polygon_gap() {
    let trace = trace(1, 0, p(-2, 10), p(2, 10), 2);
    let pad = strict_new!(PcbConvexPad;
        NetId(2),
        TraceLayer(0),
        vec![p(0, 5), p(5, 0), p(0, -5), p(-5, 0)],
    )
    .unwrap();

    let tangent = check_trace_convex_pad_clearance(&trace, &pad, &r(4), PredicatePolicy::STRICT);
    assert_eq!(tangent.status, ClearanceStatus::CertifiedClear);

    let violation = check_trace_convex_pad_clearance(&trace, &pad, &r(5), PredicatePolicy::STRICT);
    assert_eq!(violation.status, ClearanceStatus::ClearanceViolation);
}

/// A trace through the diamond shorts across nets. The same crossing on the pad's own
/// net is exempt.
#[test]
fn pcb_trace_convex_pad_clearance_reports_overlap_and_not_applicable() {
    let crossing_trace = trace(1, 0, p(-10, 0), p(10, 0), 2);
    let same_net = trace(2, 0, p(-10, 0), p(10, 0), 2);
    let pad = strict_new!(PcbConvexPad;
        NetId(2),
        TraceLayer(0),
        vec![p(0, 5), p(5, 0), p(0, -5), p(-5, 0)],
    )
    .unwrap();

    let report =
        check_trace_convex_pad_clearance(&crossing_trace, &pad, &r(0), PredicatePolicy::STRICT);
    assert_eq!(report.status, ClearanceStatus::NoShortViolation);

    let skipped = check_trace_convex_pad_clearance(&same_net, &pad, &r(0), PredicatePolicy::STRICT);
    assert_eq!(skipped.status, ClearanceStatus::NotApplicable);
}

/// Retain the six rational corners and counterclockwise winding of an L-shaped pad.
/// Reject diagonal and self-crossing edges separately.
#[test]
fn pcb_orthogonal_pad_validates_nonconvex_simple_footprints() {
    let pad = strict_new!(PcbOrthogonalPad;
        NetId(2),
        TraceLayer(0),
        vec![p(0, 0), p(6, 0), p(6, 2), p(2, 2), p(2, 6), p(0, 6)],
    )
    .unwrap();
    assert_eq!(
        pad.vertices(),
        &[p(0, 0), p(6, 0), p(6, 2), p(2, 2), p(2, 6), p(0, 6)]
    );
    assert_eq!(pad.orientation(), BoardContourOrientation::CounterClockwise);
    assert!(pad.facts().exact.all_exact_rational);

    let diagonal = strict_new!(PcbOrthogonalPad;
        NetId(2),
        TraceLayer(0),
        vec![p(0, 0), p(4, 2), p(4, 4), p(0, 4)],
    )
    .expect_err("diagonal orthogonal pad edge must be rejected");
    assert_eq!(diagonal, BoardContourError::NonOrthogonal);

    let bowtie = strict_new!(PcbOrthogonalPad;
        NetId(2),
        TraceLayer(0),
        vec![
            p(0, 0),
            p(4, 0),
            p(4, 4),
            p(2, 4),
            p(2, -1),
            p(1, -1),
            p(1, 4),
            p(0, 4),
        ],
    )
    .expect_err("self-intersecting orthogonal pad must be rejected");
    assert_eq!(bowtie, BoardContourError::SelfIntersecting);
}

/// Distinguish copper in the lower leg from free space in the notch, insufficient
/// spacing to its wall and a same-net exemption.
#[test]
fn pcb_trace_orthogonal_pad_clearance_handles_nonconvex_notches_exactly() {
    let pad = strict_new!(PcbOrthogonalPad;
        NetId(2),
        TraceLayer(0),
        vec![p(0, 0), p(6, 0), p(6, 2), p(2, 2), p(2, 6), p(0, 6)],
    )
    .unwrap();
    let through_copper = trace(1, 0, p(1, 1), p(5, 1), 1);
    let through_notch = trace(1, 0, p(3, 4), p(6, 4), 1);
    let near_notch_wall = trace(1, 0, p(3, 3), p(6, 3), 1);

    assert_eq!(
        check_trace_orthogonal_pad_clearance(&through_copper, &pad, &r(0), PredicatePolicy::STRICT)
            .status,
        ClearanceStatus::NoShortViolation
    );
    assert_eq!(
        check_trace_orthogonal_pad_clearance(&through_notch, &pad, &r(0), PredicatePolicy::STRICT)
            .status,
        ClearanceStatus::CertifiedClear
    );
    assert_eq!(
        check_trace_orthogonal_pad_clearance(
            &near_notch_wall,
            &pad,
            &r(2),
            PredicatePolicy::STRICT
        )
        .status,
        ClearanceStatus::ClearanceViolation
    );

    let same_net = trace(2, 0, p(1, 1), p(5, 1), 1);
    assert_eq!(
        check_trace_orthogonal_pad_clearance(&same_net, &pad, &r(0), PredicatePolicy::STRICT)
            .status,
        ClearanceStatus::NotApplicable
    );
}

/// Reject negative width before deriving the rectangular copper bounds.
#[test]
fn pcb_rect_pad_rejects_negative_extent() {
    let error = strict_new!(PcbRectPad; NetId(1), TraceLayer(0), p(0, 0), r(-1), r(1))
        .expect_err("negative rectangular pad width must be rejected");
    assert_eq!(error, RectPadError::Invalid(RectPadCheck::Width));
}

/// A quarter turn swaps the effective dimensions of an eight-by-two pad while retaining
/// the supplied rotation.
#[test]
fn pcb_cardinal_rect_pad_swaps_effective_extents_exactly() {
    let pad = strict_new!(PcbCardinalRectPad;
        NetId(2),
        TraceLayer(0),
        p(5, 6),
        r(8),
        r(2),
        CardinalRotation::Deg90,
    )
    .unwrap();
    let effective = pad.effective_rect(PredicatePolicy::STRICT).unwrap();

    assert_eq!(effective.width(), &r(2));
    assert_eq!(effective.height(), &r(8));
    assert_eq!(pad.rotation(), CardinalRotation::Deg90);
}

/// Turning the long side toward the trace reduces the available gap from six to three,
/// crossing the required four-unit threshold. Check a diagonal trace against the rotated
/// corner too.
#[test]
fn pcb_trace_cardinal_rect_pad_clearance_uses_rotated_extents() {
    let trace = trace(1, 0, p(0, 0), p(10, 0), 2);
    let wide_horizontal = strict_new!(PcbCardinalRectPad;
        NetId(2),
        TraceLayer(0),
        p(5, 8),
        r(8),
        r(2),
        CardinalRotation::Deg0,
    )
    .unwrap();
    let wide_vertical = strict_new!(PcbCardinalRectPad;
        NetId(2),
        TraceLayer(0),
        p(5, 8),
        r(8),
        r(2),
        CardinalRotation::Deg90,
    )
    .unwrap();

    assert_eq!(
        check_trace_cardinal_rect_pad_clearance(
            &trace,
            &wide_horizontal,
            &r(4),
            PredicatePolicy::STRICT
        )
        .status,
        ClearanceStatus::CertifiedClear
    );
    assert_eq!(
        check_trace_cardinal_rect_pad_clearance(
            &trace,
            &wide_vertical,
            &r(4),
            PredicatePolicy::STRICT
        )
        .status,
        ClearanceStatus::ClearanceViolation
    );

    // The closest rotated corner (3, 7) has squared distance eight
    // from y = x. A width-two trace leaves between one and two units.
    let diagonal = self::trace(1, 0, p(0, 0), p(10, 10), 2);
    let turned = strict_new!(PcbCardinalRectPad;
        NetId(2), TraceLayer(0), p(2, 9), r(4), r(2), CardinalRotation::Deg90
    )
    .unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let gap =
            |d| check_trace_cardinal_rect_pad_clearance(&diagonal, &turned, &r(d), policy).status;
        assert_eq!(gap(1), ClearanceStatus::CertifiedClear);
        assert_eq!(gap(2), ClearanceStatus::ClearanceViolation);
    }
}

/// A negative height is invalid even with the identity rotation.
#[test]
fn pcb_cardinal_rect_pad_rejects_negative_extent() {
    let error = strict_new!(PcbCardinalRectPad;
        NetId(1),
        TraceLayer(0),
        p(0, 0),
        r(1),
        r(-1),
        CardinalRotation::Deg0,
    )
    .expect_err("negative cardinal rectangular pad height must be rejected");

    assert_eq!(error, RectPadError::Invalid(RectPadCheck::Height));
}

/// The local x axis (3/5, 4/5) has unit squared length and determines a counterclockwise
/// perpendicular local y axis.
#[test]
fn pcb_oriented_rect_pad_accepts_exact_pythagorean_axis() {
    let pad = PcbOrientedRectPad::new(
        NetId(2),
        TraceLayer(0),
        p(0, 0),
        r(10),
        r(4),
        Point2::new(rq(3, 5), rq(4, 5)),
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(pad.local_x(), &Point2::new(rq(3, 5), rq(4, 5)));
    assert_eq!(pad.local_y(), Point2::new(rq(-4, 5), rq(3, 5)));
    assert_eq!(pad.facts().local_x_length_squared, r(1));
}

/// Reject an unnormalized diagonal direction separately from a negative width in an
/// otherwise valid frame.
#[test]
fn pcb_oriented_rect_pad_rejects_non_unit_axis_and_negative_extent() {
    let non_unit = PcbOrientedRectPad::new(
        NetId(2),
        TraceLayer(0),
        p(0, 0),
        r(10),
        r(4),
        Point2::new(r(1), r(1)),
        PredicatePolicy::STRICT,
    )
    .expect_err("non-unit orientation must not be normalized silently");
    assert_eq!(non_unit, RectPadError::Invalid(RectPadCheck::UnitAxis));

    let negative = PcbOrientedRectPad::new(
        NetId(2),
        TraceLayer(0),
        p(0, 0),
        r(-10),
        r(4),
        Point2::new(r(1), r(0)),
        PredicatePolicy::STRICT,
    )
    .expect_err("negative oriented pad width must be rejected");
    assert_eq!(negative, RectPadError::Invalid(RectPadCheck::Width));
}

/// In the pad frame the trace lies at y = 7. Subtracting half the pad height and half
/// the trace width leaves clearance four.
#[test]
fn pcb_trace_oriented_rect_pad_clearance_certifies_rotated_gap() {
    let pad = PcbOrientedRectPad::new(
        NetId(2),
        TraceLayer(0),
        p(0, 0),
        r(10),
        r(4),
        Point2::new(rq(3, 5), rq(4, 5)),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let trace = strict_new!(PcbTrace;
        NetId(1),
        TraceLayer(0),
        strict_new!(SweptLineSegment;
            strict_segment!(pq(-58, 5, -19, 5), pq(2, 5, 61, 5)),
            r(2),
        )
        .unwrap(),
    );

    let tangent =
        check_trace_oriented_rect_pad_clearance(&trace, &pad, &r(4), PredicatePolicy::STRICT);
    assert_eq!(tangent.status, ClearanceStatus::CertifiedClear);

    let violation =
        check_trace_oriented_rect_pad_clearance(&trace, &pad, &r(5), PredicatePolicy::STRICT);
    assert_eq!(violation.status, ClearanceStatus::ClearanceViolation);
}

/// A centerline on the rotated pad edge produces copper overlap despite zero requested
/// spacing.
#[test]
fn pcb_trace_oriented_rect_pad_clearance_reports_rotated_overlap() {
    let pad = PcbOrientedRectPad::new(
        NetId(2),
        TraceLayer(0),
        p(0, 0),
        r(10),
        r(4),
        Point2::new(rq(3, 5), rq(4, 5)),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let trace = strict_new!(PcbTrace;
        NetId(1),
        TraceLayer(0),
        strict_new!(SweptLineSegment;
            strict_segment!(pq(-38, 5, -34, 5), pq(22, 5, 46, 5)),
            r(2),
        )
        .unwrap(),
    );

    let report =
        check_trace_oriented_rect_pad_clearance(&trace, &pad, &r(0), PredicatePolicy::STRICT);
    assert_eq!(report.status, ClearanceStatus::NoShortViolation);
}
