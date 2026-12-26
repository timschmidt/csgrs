//! Consumer controls for retained support bounds and promoted planar mesh helpers.
//!
//! Small integer/rational fixtures exercise witness indices, a changed-vertex
//! refresh, source replay, projected constructions, and selected contact labels.
//! The support fixture requires certified construction, refresh and replay;
//! policy permission alone is not evidence of terminal approximation.

use hyperlimit::{
    CoplanarProjection, PlaneSide, Point2, Point3, SupportDopAxis3, SupportDopValidationError,
    TriangleLocation, TrianglePlaneRelation, WitnessedSupportDop3, ccw_projected_turn_less,
    classify_point_projected_triangle3, classify_triangle_against_oriented_plane,
    intersect_segment_with_projected_line3, midpoint3, projected_polygon_area2_abs_value,
    projected_vector3,
};
use hyperreal::{Rational, Real};

/// Shared assertion for decisions discharged without terminal approximation.
#[path = "support/certified.rs"]
mod receipt;
use receipt::certified;

/// Approximation-permitted policy shared by the finite helper fixtures.
const APPROX: hyperlimit::PredicatePolicy = hyperlimit::PredicatePolicy::APPROXIMATE_512;

/// Convert an integer fixture coordinate exactly to Real.
fn r(value: i64) -> Real {
    Real::from(value)
}

/// Construct an exact rational fixture value, requiring a nonzero denominator.
fn q(num: i64, den: u64) -> Real {
    Real::from(Rational::fraction(num, den).expect("test rational denominator is nonzero"))
}

/// Build a spatial fixture point from exact integer coordinates.
fn p3(x: i64, y: i64, z: i64) -> Point3 {
    Point3::new(r(x), r(y), r(z))
}

/// Build a planar fixture point from exact integer coordinates.
fn p2(x: i64, y: i64) -> Point2 {
    Point2::new(r(x), r(y))
}

/// Check orthogonal support witnesses, conversion, one vertex refresh, and zero-axis rejection.
///
/// The three-point fixture asserts x/y witness indices, converted x witnesses,
/// changed-vertex/axis counts, and the refreshed x maximum at six, with source
/// validation before and after mutation. It does not assert all z ties, the
/// number of scanned vertices or refresh complexity.
#[test]
fn witnessed_support_dop_builds_replays_and_refreshes() {
    let mut points = vec![p3(0, 0, 0), p3(4, 1, 0), p3(-2, 3, 0)];
    let axes = SupportDopAxis3::orthogonal_axes();

    let mut dop = certified(WitnessedSupportDop3::build(&points, &axes, None, APPROX)).unwrap();

    assert_eq!(dop.vertex_count, points.len());
    assert_eq!(dop.slabs[0].min.vertex, 2);
    assert_eq!(dop.slabs[0].max.vertex, 1);
    assert_eq!(dop.slabs[1].min.vertex, 0);
    assert_eq!(dop.slabs[1].max.vertex, 2);
    certified(dop.replay(&points, APPROX)).unwrap();

    let classifier = dop.to_support_dop3().unwrap();
    assert_eq!(classifier.slabs()[0].min_witness, Some(2));
    assert_eq!(classifier.slabs()[0].max_witness, Some(1));

    points[1] = p3(6, 1, 0);
    let report = certified(dop.refresh(&points, &[1], APPROX)).unwrap();

    assert_eq!(report.changed_vertices, 1);
    assert_eq!(report.axis_count, axes.len());
    assert_eq!(dop.slabs[0].max.vertex, 1);
    assert_eq!(dop.slabs[0].max.distance, r(6));
    certified(dop.replay(&points, APPROX)).unwrap();

    assert_eq!(
        certified(WitnessedSupportDop3::build(
            &points,
            &[SupportDopAxis3::new([0, 0, 0])],
            None,
            APPROX
        ))
        .unwrap_err(),
        SupportDopValidationError::ZeroAxis
    );
}

/// Check oriented-plane side labels, indexed replay, and a mixed-side query.
///
/// For the authored XY plane order, positive z is Below under the orientation
/// convention. The second query retains On/Below/Above and reduces to Straddling;
/// only the first query receives indexed source replay.
#[test]
fn triangle_plane_classifier_retains_sides_and_replays_sources() {
    let points = [
        p3(0, 0, 0),
        p3(1, 0, 0),
        p3(0, 1, 0),
        p3(0, 0, 2),
        p3(1, 0, 2),
        p3(0, 1, 2),
        p3(0, 0, -1),
    ];

    let above_query = classify_triangle_against_oriented_plane(
        [&points[0], &points[1], &points[2]],
        [&points[3], &points[4], &points[5]],
        APPROX,
    );
    assert_eq!(above_query.relation, TrianglePlaneRelation::StrictlyBelow);
    assert_eq!(above_query.vertex_sides, [Some(PlaneSide::Below); 3]);
    above_query.validate().unwrap();
    above_query
        .validate_against_sources(&points, [0, 1, 2], [3, 4, 5], APPROX)
        .unwrap();

    let straddling = classify_triangle_against_oriented_plane(
        [&points[0], &points[1], &points[2]],
        [&points[0], &points[3], &points[6]],
        APPROX,
    );
    assert_eq!(straddling.relation, TrianglePlaneRelation::Straddling);
    assert_eq!(
        straddling.vertex_sides,
        [
            Some(PlaneSide::On),
            Some(PlaneSide::Below),
            Some(PlaneSide::Above)
        ]
    );
    straddling.validate().unwrap();
}

/// Check exact rational expectations for a rectangle and selected projected queries.
///
/// Assert doubled XY area 24, diagonal midpoint `(2, 3/2, 0)`, vector `(4, 3)`,
/// an inside point label, a crossing at `(2, 0, 0)`, and upper-before-lower CCW turn
/// order. These value assertions do not inspect the point-location receipt or
/// cover skew 3D geometry and unresolved decisions.
#[test]
fn projected_planar_helpers_cover_area_turns_and_intersections() {
    let square = vec![p3(0, 0, 0), p3(4, 0, 0), p3(4, 3, 0), p3(0, 3, 0)];
    assert_eq!(
        projected_polygon_area2_abs_value(&square, CoplanarProjection::Xy, APPROX),
        Some(r(24))
    );

    let midpoint = midpoint3(&square[0], &square[2]);
    assert_eq!(midpoint, Point3::new(r(2), q(3, 2), r(0)));
    assert_eq!(
        projected_vector3(&square[0], &square[2], CoplanarProjection::Xy),
        p2(4, 3)
    );
    assert_eq!(
        classify_point_projected_triangle3(
            &Point3::new(r(2), r(1), r(0)),
            [&square[0], &square[1], &square[2]],
            CoplanarProjection::Xy,
            APPROX
        )
        .value(),
        Some(TriangleLocation::Inside)
    );

    let intersection = intersect_segment_with_projected_line3(
        &p3(0, 0, 0),
        &p3(4, 0, 0),
        &p3(2, -1, 0),
        &p3(2, 1, 0),
        CoplanarProjection::Xy,
        APPROX,
    )
    .unwrap();
    assert_eq!(intersection, p3(2, 0, 0));

    assert_eq!(
        ccw_projected_turn_less(&p2(1, 0), &p2(0, 1), &p2(0, -1), APPROX),
        Some(true)
    );
}
