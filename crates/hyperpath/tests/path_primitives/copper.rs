//! Check contact precedence, spacing thresholds and exemptions for straight copper.

use super::*;

/// A centerline gap of five between width-two traces leaves three units of clearance.
/// Require equality to pass and four to fail.
#[test]
fn pcb_clearance_certifies_same_layer_parallel_gap() {
    let first = trace(1, 0, p(0, 0), p(10, 0), 2);
    let second = trace(2, 0, p(0, 5), p(10, 5), 2);

    let clear = check_trace_clearance(&first, &second, &r(3), PredicatePolicy::STRICT);
    assert_eq!(clear.status, ClearanceStatus::CertifiedClear);
    assert_eq!(clear.axis_gap, Some(r(5)));
    assert_eq!(
        clear.centerline_intersection,
        Some(SegmentIntersection::Disjoint)
    );
    assert!(clear.is_certified_clear());

    let violation = check_trace_clearance(&first, &second, &r(4), PredicatePolicy::STRICT);
    assert_eq!(violation.status, ClearanceStatus::ClearanceViolation);
    assert_eq!(violation.axis_gap, Some(r(5)));
    assert_eq!(
        violation.centerline_intersection,
        Some(SegmentIntersection::Disjoint)
    );
    assert!(!violation.is_certified_clear());
}

/// A crossing between different nets on the same layer must report a short before
/// testing the requested spacing.
#[test]
fn pcb_clearance_reports_no_short_before_spacing() {
    let first = trace(1, 0, p(0, 0), p(10, 0), 1);
    let second = trace(2, 0, p(5, -5), p(5, 5), 1);

    let report = check_trace_clearance(&first, &second, &r(1), PredicatePolicy::STRICT);
    assert_eq!(report.status, ClearanceStatus::NoShortViolation);
    assert_eq!(
        report.centerline_intersection,
        Some(SegmentIntersection::Proper)
    );
    assert_eq!(report.axis_gap, Some(r(0)));
    assert!(!report.is_certified_clear());
}

/// Identical crossing geometry is exempt when the nets agree or the layers differ.
#[test]
fn pcb_clearance_ignores_same_net_and_different_layer_pairs() {
    let first = trace(1, 0, p(0, 0), p(10, 0), 1);
    let same_net = trace(1, 0, p(5, -5), p(5, 5), 1);
    let other_layer = trace(2, 1, p(5, -5), p(5, 5), 1);

    for exempt in [same_net, other_layer] {
        let report = check_trace_clearance(&first, &exempt, &r(1), PredicatePolicy::STRICT);
        assert_eq!(report.status, ClearanceStatus::NotApplicable);
        assert_eq!(report.axis_gap, None);
        assert_eq!(report.centerline_intersection, None);
        assert!(report.is_certified_clear());
    }
}

/// A round pad and trace with unit radii leave three units of free space at center
/// distance five.
#[test]
fn pcb_trace_pad_clearance_certifies_round_pad_gap() {
    let trace = trace(1, 0, p(0, 0), p(10, 0), 2);
    let pad = strict_new!(PcbCircularPad; NetId(2), TraceLayer(0), p(5, 5), r(2)).unwrap();

    let clear = check_trace_pad_clearance(&trace, &pad, &r(3), PredicatePolicy::STRICT);
    assert_eq!(clear.status, ClearanceStatus::CertifiedClear);

    let violation = check_trace_pad_clearance(&trace, &pad, &r(4), PredicatePolicy::STRICT);
    assert_eq!(violation.status, ClearanceStatus::ClearanceViolation);
}

/// Copper overlap is a short even when the spacing requirement is zero.
#[test]
fn pcb_trace_pad_clearance_reports_copper_overlap() {
    let trace = trace(1, 0, p(0, 0), p(10, 0), 2);
    let pad = strict_new!(PcbCircularPad; NetId(2), TraceLayer(0), p(5, 1), r(2)).unwrap();

    let report = check_trace_pad_clearance(&trace, &pad, &r(0), PredicatePolicy::STRICT);
    assert_eq!(report.status, ClearanceStatus::NoShortViolation);
}

/// Reject a negative circular pad diameter and preserve the constructor diagnostic.
#[test]
fn pcb_pad_rejects_negative_diameter() {
    let error = strict_new!(PcbCircularPad; NetId(1), TraceLayer(0), p(0, 0), r(-1))
        .expect_err("negative pad diameter must be rejected");
    assert_eq!(error, hyperpath::DimensionError::Negative);
}

/// Reject a negative sweep width even on a valid unit segment and retain the
/// constructor's diagnostic.
#[test]
fn swept_segment_rejects_negative_width() {
    let error = strict_new!(SweptLineSegment; strict_segment!(p(0, 0), p(1, 0)), r(-1))
        .expect_err("negative trace/cutter width must be rejected");
    assert_eq!(error, hyperpath::DimensionError::Negative);
}

/// Widths one and two put tangency at centerline separation 3/2.
/// Distinguish it from the half-unit gap at separation two. Reverse
/// traversal and swap operands without changing the retained gap.
#[test]
fn parallel_trace_tangency_is_a_short_even_with_disjoint_centerlines() {
    let first = trace(1, 0, p(0, 0), p(10, 0), 1);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (y, rule, status) in [
            (rq(3, 2), r(0), ClearanceStatus::NoShortViolation),
            (rq(3, 2), r(2), ClearanceStatus::NoShortViolation),
            (r(2), rq(1, 2), ClearanceStatus::CertifiedClear),
            (r(2), rq(501, 1000), ClearanceStatus::ClearanceViolation),
        ] {
            for (x0, x1) in [(2, 8), (8, 2)] {
                let second = trace(
                    2,
                    0,
                    Point2::new(r(x0), y.clone()),
                    Point2::new(r(x1), y.clone()),
                    2,
                );
                for (left, right) in [(&first, &second), (&second, &first)] {
                    let report = check_trace_clearance(left, right, &rule, policy);
                    assert_eq!(report.status, status);
                    assert_eq!(
                        report.centerline_intersection,
                        Some(SegmentIntersection::Disjoint)
                    );
                    assert_eq!(report.axis_gap.as_ref(), Some(&y));
                }
            }
        }
    }
}
