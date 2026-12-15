//! IPC-D-356 field boundaries, units and preservation of electrical evidence.

use super::*;
use crate::scalar::scalar;

/// Keep source lines and counts in all parser assertions.
fn read(text: &str) -> Ipc356Report {
    parse_ipc356_report(text, Path::new("fixture.ipc"))
}

/// Marker-shaped net, component and pin labels cannot supply measurements.
#[test]
fn identifiers_never_furnish_geometry() {
    let report = read("327 X1Y2 D1 D2 X030000Y040000 D000600\n327 /D99 D7 D8 X010000Y020000\n");
    assert!(report.issues.is_empty());
    assert_eq!(report.points.len(), 2);
    let first = &report.points[0];
    assert_eq!(first.net, "X1Y2");
    assert_eq!(first.location, [Scalar::from(3), Scalar::from(4)]);
    assert_eq!(first.diameter, Some(scalar("0.06")));
    assert_eq!(first.reference.as_deref(), Some("D1"));
    assert_eq!(first.pin.as_deref(), Some("D2"));
    assert_eq!(report.points[1].diameter, None);
    assert_eq!(report.diameter_stats.missing_diameter_records, 1);
}

/// No optional reference or pin can be inferred from a later coordinate.
#[test]
fn missing_identifiers_remain_absent() {
    let report =
        read("327 /A X1000Y2000\n317 /B U1 X000100Y000200D000300\n367 /C U2 2 X1000Y2000\n");
    assert_eq!(report.points.len(), 3);
    assert_eq!(report.points[0].reference, None);
    assert_eq!(report.points[0].pin, None);
    assert_eq!(report.points[1].pin, None);
    assert_eq!(report.component_stats.reference_records, 2);
    assert_eq!(report.component_stats.pin_records, 1);
    assert_eq!(report.component_stats.reference_pin_records, 1);
    assert_eq!(report.component_stats.unique_references, 2);
}

/// Access, feature and mask words in positional fields are identifiers.
#[test]
fn hints_only_follow_the_measurements() {
    let report = read("327 TOP VIA OPEN X1Y2\n327 /B U1 T X1Y2 SIDE=bottom F=via SM=masked\n");
    assert_eq!(report.points.len(), 2);
    let p = &report.points[0];
    assert_eq!(p.access_side, None);
    assert_eq!(p.feature_type, None);
    assert_eq!(p.soldermask, None);
    let p = &report.points[1];
    assert_eq!(p.access_side, Some(Ipc356AccessSide::Bottom));
    assert_eq!(p.feature_type, Some(Ipc356FeatureType::Via));
    assert_eq!(p.soldermask, Some(Ipc356Soldermask::Covered));
}

/// Reject malformed mandatory fields and present but invalid or
/// conflicting diameters. Long loose lines must not fall back to columns.
#[test]
fn malformed_fields_do_not_publish_partial_points() {
    for tail in [
        "X--1Y2",
        "X--1.2Y2",
        "X1Y2D-+1.2",
        "X+-1Y2",
        "X1Y++2",
        "X1Y-+2",
        "X1Y2D--3",
        "X1Y2D",
        "X1Y2 Dbad",
        "X1Y2D3 D4",
        "X1Y2D3garbage",
        "X1Y2X3Y4",
        "X1Y2bad",
    ] {
        let text =
            format!("327 /ABCDEFGHIJKLMN U123 1 {tail} ACCESS=TOP\n317 /GOOD U1 2 X0.1Y0.2\n");
        let report = read(&text);
        assert_eq!(report.points.len(), 1, "{tail}: {report:?}");
        assert_eq!(report.points[0].net, "GOOD");
        assert_eq!(report.issues.len(), 1);
        assert_eq!(report.issues[0].line, 1);
        assert_eq!(report.issues[0].detail, text.lines().next().unwrap());
        assert_eq!(report.record_stats.malformed, 1);
        assert_eq!(report.issue_stats.total_issues, 1);
        assert_eq!(report.geometry_stats.point_records, 1);
        assert_eq!(report.metadata_stats.access_side_records, 0);
    }
}

/// Preserve the two original minimized proptest failures and an escaped
/// control. Strip at most one syntax slash. Decode exactly once.
#[test]
fn minimized_net_tokens_preserve_identity() {
    for (net, expected) in [
        ("XY", "XY"),
        ("/", "/"),
        ("HYPERHEX_2f", "/"),
        ("HYPERHEX_48595045524845585f3431", "HYPERHEX_41"),
        ("HYPERHEX_ff", "HYPERHEX_ff"),
    ] {
        let points = parse_ipc356(&format!("327 /{net} U1 1 X000000Y000000D000000\n"));
        assert_eq!(points.len(), 1);
        assert_eq!(points[0].net, expected);
        assert_eq!(points[0].location, [Scalar::from(0), Scalar::from(0)]);
        assert_eq!(points[0].diameter, Some(Scalar::from(0)));
    }
}

/// The historical compact fixture attaches its net to the code.
#[test]
fn compact_record_does_not_consume_xy_as_the_net() {
    let p = parse_ipc356("327/GND          X010000Y020000D000600\n");
    assert_eq!(p.len(), 1);
    assert_eq!(p[0].net, "GND");
    assert_eq!(p[0].reference, None);
    assert_eq!(p[0].pin, None);
    assert_eq!(p[0].location, [Scalar::from(1), Scalar::from(2)]);
    assert_eq!(p[0].diameter, Some(scalar("0.06")));
}

/// KiCad 9.0.2 export of the companion board. Location fields use
/// decimils relative to the auxiliary origin with positive Y upward.
/// Later X/Y fields give pad sizes and must not move the point.
#[test]
fn kicad_fields_and_declared_units() {
    let report = read(include_str!("../../tests/fixtures/ipc356/offset.d356"));
    assert!(report.issues.is_empty(), "{report:?}");
    assert_eq!(report.points.len(), 5);
    for (p, (net, reference, pin, x, y, diameter)) in report.points.iter().zip([
        ("GND", "VIA", None, "5.08", "-5.08", Some("0.635")),
        ("GND", "D1", Some("1"), "22.86", "-7.62", Some("1.27")),
        ("X1Y2", "D1", Some("2"), "0", "10.16", None),
        ("D99", "D1", Some("3"), "-2.54", "5.08", None),
        ("", "D1", Some("4"), "2.54", "5.08", None),
    ]) {
        assert_eq!(p.net, net);
        assert_eq!(p.reference.as_deref(), Some(reference));
        assert_eq!(p.pin.as_deref(), pin);
        assert_eq!(p.location, [scalar(x), scalar(y)]);
        assert_eq!(p.diameter, diameter.map(scalar));
    }
    assert_eq!(report.geometry_stats.min_x, Some(scalar("-2.54")));
    assert_eq!(report.geometry_stats.max_y, Some(scalar("10.16")));
    assert_eq!(
        report.geometry_stats.min_positive_diameter,
        Some(scalar("0.635"))
    );
    assert_eq!(
        report.geometry_stats.max_positive_diameter,
        Some(scalar("1.27"))
    );
    assert_eq!(report.net_stats.unique_nets, 3);
    assert_eq!(report.net_stats.blank_records, 1);
    assert_eq!(report.component_stats.pin_records, 4);
    assert_eq!(report.diameter_stats.diameter_records, 2);
}

/// A malformed coordinate or drill cannot be repaired with the following
/// pad size, or with a marker in the net or reference.
#[test]
fn fixed_fields_do_not_borrow_neighboring_digits() {
    let text = include_str!("../../tests/fixtures/ipc356/offset.d356");
    for (before, after, line) in [
        ("X+009000", "X+00900?", 5),
        ("D0500", "D0X00", 5),
        ("Y+004000", "Y++04000", 6),
        ("Y+004000", "Y0004000", 6),
        ("Y+004000", "Y+0040000", 6),
        ("D1    -2", "D1    ?2", 6),
        ("D1    -2", "D1    2", 6),
        ("X1Y2             ", "X1Y2          !!!", 6),
        ("-2          A01", "-2   D      A01", 6),
    ] {
        let report = read(&text.replace(before, after));
        assert_eq!(report.points.len(), 4, "{before}: {report:?}");
        assert_eq!(report.issues.len(), 1);
        assert_eq!(report.issues[0].line, line);
    }
}

/// Tab-separated records use the same unheaded implied-decimal rule.
/// Positive diameter extrema exclude signed zero and negative values.
#[test]
fn exact_short_long_and_explicit_decimals() {
    let report = read(
        "317\t/A\tU1\t1\tX+1Y-0010D-1\n327 /B U2 1 X10000Y0.000000000000001D+0001\n367 /C U3 1 X-00001Y+1.25D-0\n",
    );
    assert_eq!(report.points.len(), 3);
    assert_eq!(
        report.points[0].location,
        [scalar("0.001"), scalar("-0.01")]
    );
    assert_eq!(
        report.points[1].location,
        [Scalar::from(1), scalar("1e-15")]
    );
    assert_eq!(
        report.points[2].location,
        [scalar("-0.0001"), scalar("1.25")]
    );
    assert_eq!(
        report.geometry_stats.min_positive_diameter,
        Some(scalar("0.001"))
    );
    assert_eq!(
        report.geometry_stats.max_positive_diameter,
        Some(scalar("0.001"))
    );
    assert_eq!(report.diameter_stats.non_positive_diameter_records, 2);
}

/// A conflicting declaration applies even before its line. Neither it
/// nor an unknown scale permits publishing guessed coordinates.
#[test]
fn unsupported_units_are_diagnosed_per_row() {
    for declaration in ["P UNITS CUST 1", "P UNITS", "P UNITS CUST 0 extra"] {
        let text = format!(
            "{}{}\n",
            include_str!("../../tests/fixtures/ipc356/offset.d356"),
            declaration
        );
        let r = read(&text);
        assert_eq!(r.points.len(), 0);
        assert_eq!(r.issues.len(), 5);
        assert_eq!(r.issue_stats.total_issues, 5);
        assert_eq!(r.record_stats.malformed, 0);
        for (line, issue) in (4..=8).zip(r.issues) {
            assert_eq!(issue.line, line);
            assert!(matches!(issue.kind, Ipc356IssueKind::UnsupportedUnits));
            assert!(issue.message().contains("units"));
        }
    }
}

/// An undecided last comparison cannot publish earlier extrema from
/// the same point. Use a value outside STRICT's admitted normal form.
#[test]
fn unresolved_diameter_preserves_the_entire_envelope() {
    let mut r = read("327 /A X1Y2D3\n");
    let original = r.geometry_stats.clone();
    let mut point = r.points.pop().unwrap();
    point.location = [Scalar::from(1), Scalar::from(-1)];
    point.diameter = Some(crate::test_support::terminal_zero(Scalar::zero()));
    assert_eq!(r.geometry_stats.count_point(&point), None);
    assert_eq!(r.geometry_stats, original);
}
